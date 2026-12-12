using System;
using System.Collections.Generic;
using System.IO.Ports;
using System.Text;
using System.Threading;
using System.Xml.Serialization;
using Microsoft.Win32;

namespace robotics_control
{
    /// <summary>
    /// Serial transport for the tagged ASCII protocol.
    ///   Angle packet: &lt;A,SEQ,SCOPE,MASKLO,MASKHI,A0..A16,CS&gt;\n
    ///   Config packet: &lt;C,S0,A0,T0,MIN0,MAX0,...,S18,A18,T18,MIN18,MAX18,CS&gt;\n
    ///   Safety packet: &lt;S,MINPARK,ACCELPCT,TIMEOUT,CS&gt;\n
    ///   Neutral packet: &lt;R,MASKLO,MASKHI,N0..N18,CS&gt;\n
    ///   Release packet: &lt;X,1,CS&gt;\n
    /// CS is (sum of all integer fields) &amp; 0xFF.
    /// The mask tells the Arduino which of the 19 angle slots are active.
    /// MIN/MAX are the per-servo mechanical limits the Arduino clamps against.
    /// N is a raw servo degree, not a joint angle, so the remap never touches it.
    /// The sketch still clamps it to MIN/MAX and reaches it through the same
    /// speed/acceleration ramp as an angle frame, and holds that channel until
    /// its next angle frame. The board ignores every motion frame until the first
    /// config packet has delivered the limits.
    /// </summary>
    public sealed class SerialLink : IDisposable
    {
        private readonly object _sync = new object();
        private readonly Queue<string> _queue = new Queue<string>();
        private readonly AutoResetEvent _signal = new AutoResetEvent(false);
        private SerialPort _port;
        private Thread _writer;
        private Thread _reader;
        private volatile bool _running;
        // The sketch prints a boot banner from setup(). Its arrival is the only
        // proof that the board has left its bootloader and is reading frames, so
        // the handshake waits for it instead of guessing a delay.
        private bool _boardReady;
        private int _boots;
        private DateTime _lastBootUtc = DateTime.MinValue;
        private readonly StringBuilder _rx = new StringBuilder();
        private string _status = "Disconnected";
        private DateTime _armedAt = DateTime.MinValue;
        private string _portName = "";
        private int _baud;
        private int _failures;
        private int _sentFrames;
        private bool _boardConfigOk;
        private bool _boardLocked;
        private int _boardHeld;
        private int _boardAttached;
        private int _boardConfigCount;
        private DateTime _connectedUtc = DateTime.MinValue;
        private double _lastLinkSeconds;
        // The board's own view of the link, taken from its status lines rather
        // than assumed from a successful write. Protocol 2 added the arming
        // handshake: the sketch answers <H,2,1,CS> once it has attached every
        // masked channel on its neutral, which is the first moment the arm is
        // really under control and not just receiving bytes.
        private int _boardProtocol;
        private bool _boardArmed;
        private bool _releaseRequested;

        /// <summary>
        /// Fallback wait for a sketch that never sends the boot banner (an older
        /// build, or a board whose DTR is not wired). A sketch that does send it
        /// arms on the banner instead, which is the only reliable moment.
        /// </summary>
        public const int ArmingDelayMs = 2500;

        /// <summary>
        /// Largest single device write. A Mega's USB-serial bridge accepts a small
        /// burst into its own buffer and NAKs the rest until the sketch drains it;
        /// one large Write (a config frame is ~400 bytes) has been observed to wedge
        /// that path permanently - ERROR_SEM_TIMEOUT on every write afterwards,
        /// surviving port close/reopen until the cable is replugged. Frames are
        /// therefore written in small pieces with a gap, at 32 bytes per 4 ms the
        /// bridge drains as fast as it fills.
        /// </summary>
        public const int WriteChunkBytes = 32;

        /// <summary>Gap between write chunks, milliseconds.</summary>
        public const int WriteChunkGapMs = 4;

        /// <summary>Device write timeout; a chunk is 32 bytes, so this is generous.</summary>
        public const int WriteTimeoutMs = 500;

        public bool IsOpen
        {
            get
            {
                lock (_sync)
                    return _port != null && _port.IsOpen;
            }
        }

        /// <summary>
        /// True once the post-connect arming delay has elapsed. Opening the port
        /// asserts DTR and resets the Arduino, so frames written during boot are
        /// lost; the periodic sender waits for this before streaming.
        /// </summary>
        public bool IsArmed
        {
            get
            {
                lock (_sync)
                {
                    return _port != null && _port.IsOpen &&
                           (_boardReady || DateTime.UtcNow >= _armedAt);
                }
            }
        }

        public string Status
        {
            get
            {
                lock (_sync)
                    return _status;
            }
        }

        /// <summary>
        /// Protocol revision the board reported in its boot banner. 0 means no
        /// banner has arrived yet, 1 is a sketch that predates the arming
        /// handshake, 2 is the current one.
        /// </summary>
        public int BoardProtocol
        {
            get
            {
                lock (_sync)
                    return _boardProtocol;
            }
        }

        /// <summary>
        /// True once the board has confirmed the handshake: it accepted the
        /// config and attached every masked channel on its neutral. Angle
        /// frames before this are ignored by the sketch, so the UI must not
        /// claim the arm is under control either.
        /// </summary>
        public bool BoardArmed
        {
            get
            {
                lock (_sync)
                    return _boardArmed;
            }
        }

        /// <summary>
        /// Boot banners seen on this link. One on connect is normal; a second one
        /// means the board restarted underneath the PC, so everything sent to it
        /// has to be sent again.
        /// </summary>
        public int BootCount
        {
            get
            {
                lock (_sync)
                    return _boots;
            }
        }

        /// <summary>
        /// One short, already-conditioned phrase for the header: what the link and the
        /// board are doing right now, in the operator's words rather than a field
        /// dump. It folds the boot banner, the arming answer, the once-a-second
        /// <c>&lt;K&gt;</c> frame and the two failure statuses into one line; the
        /// terminal's <c>serial</c> line keeps the raw detail.
        /// </summary>
        public string Summary
        {
            get
            {
                lock (_sync)
                {
                    if (_port == null || !_port.IsOpen)
                    {
                        if (_status != null &&
                            _status.StartsWith("Device removed", StringComparison.Ordinal))
                            return "device removed";
                        if (_status != null &&
                            _status.StartsWith("Link lost", StringComparison.Ordinal))
                            return "link lost";
                        if (_status != null &&
                            _status.StartsWith("Connect failed", StringComparison.Ordinal))
                            return "connect failed";
                        if (_releaseRequested)
                            return "released - safe disconnect";
                        // Not a failure and not a state change: the link simply is not
                        // open yet. The header puts the auto-matched board's name in
                        // front of this, so "waiting" reads as "waiting for that board".
                        return "waiting";
                    }

                    if (!_boardReady)
                        return "handshake - waiting for boot";

                    if (_boardArmed)
                    {
                        int channels = _boardAttached > 0
                            ? _boardAttached
                            : RobotConfig.ServoCount;
                        return "armed - " + _boardHeld + "/" + channels + " held" +
                               (_sentFrames > 0 ? ", " + _sentFrames + " frames" : "");
                    }

                    if (_boardProtocol == 1)
                        return "older sketch - re-upload";

                    return "handshake - waiting for neutral";
                }
            }
        }

        /// <summary>The port this link is (or was last) attached to.</summary>
        public string PortName
        {
            get
            {
                lock (_sync)
                    return _portName;
            }
        }

        /// <summary>
        /// Called when Windows no longer lists the port we are attached to. That is
        /// a different failure from a stalled write: the device left the USB bus.
        /// It still ends the link, because nothing can be sent to a port that is
        /// gone, but the status says which one it was so the operator does not go
        /// looking for a firmware bug.
        /// </summary>
        public void ReportDeviceRemoved()
        {
            string port = _portName;
            FailLink("Device removed: " + (string.IsNullOrEmpty(port) ? "port" : port) +
                     " left the USB bus. Check the cable and the servo supply, then reconnect.");
        }

        /// <summary>
        /// One line for the terminal channel: which port, whether it is open and
        /// armed, how much is queued, how many consecutive writes have failed and
        /// the last status. Read-only and never blocks on the device.
        /// </summary>
        public string Describe()
        {
            lock (_sync)
            {
                bool open = _port != null && _port.IsOpen;
                bool armed = open && DateTime.UtcNow >= _armedAt;
                string port = string.IsNullOrEmpty(_portName)
                    ? "(none)"
                    : _portName + " @" + _baud;
                string boot = !open
                    ? "boots " + _boots
                    : (_boardReady
                        ? "boots " + _boots + ", last " +
                          Math.Max(0, (int)(DateTime.UtcNow - _lastBootUtc).TotalSeconds) + "s ago"
                        : "booting");
                return port + " | " + (open ? "open" : "closed") +
                       " | " + (armed ? "armed" : "disarmed") +
                       " | " + boot +
                       " | frames " + _sentFrames +
                       " | queue " + _queue.Count +
                       " | write failures " + _failures +
                       " | board cfg " + (_boardConfigOk ? "ok" : "none") +
                       ", proto " + _boardProtocol +
                       (_releaseRequested ? ", released" : "") +
                       (_boardArmed ? ", armed" : ", not armed") +
                       ", held " + _boardHeld +
                       (_boardLocked ? ", locked" : "") +
                       (_lastLinkSeconds > 0
                           ? " | last link " + _lastLinkSeconds.ToString("0.0") + "s"
                           : "") +
                       " | " + _status;
            }
        }

        public bool Connect(string portName, int baud)
        {
            Disconnect();
            try
            {
                SerialPort port = new SerialPort(portName, baud, Parity.None, 8, StopBits.One);
                port.WriteTimeout = WriteTimeoutMs;
                port.ReadTimeout = 200;
                port.DtrEnable = true;
                port.RtsEnable = true;
                port.Open();

                lock (_sync)
                {
                    _port = port;
                    _portName = portName;
                    _baud = baud;
                    _failures = 0;
                    _sentFrames = 0;
                    _lastLinkSeconds = 0;
                    _connectedUtc = DateTime.UtcNow;
                    _boardReady = false;
                    _boots = 0;
                    _lastBootUtc = DateTime.MinValue;
                    _boardProtocol = 0;
                    _boardArmed = false;
                    _releaseRequested = false;
                    _armedAt = DateTime.UtcNow.AddMilliseconds(ArmingDelayMs);
                    _status = "Connected " + portName + " @" + baud;
                }

                _running = true;
                _writer = new Thread(WriterLoop);
                _writer.IsBackground = true;
                _writer.Start();
                _reader = new Thread(ReaderLoop);
                _reader.IsBackground = true;
                _reader.Start();
                return true;
            }
            catch (Exception ex)
            {
                lock (_sync)
                    _status = "Connect failed: " + ex.Message;
                return false;
            }
        }

        public void Disconnect()
        {
            _running = false;
            _signal.Set();

            JoinThread(_writer);
            JoinThread(_reader);
            _writer = null;
            _reader = null;

            SerialPort port;
            lock (_sync)
            {
                port = _port;
                _port = null;
                _queue.Clear();
                _armedAt = DateTime.MinValue;
                _status = "Disconnected";
            }

            // Closing a wedged USB-serial port can block for seconds, so it never
            // happens under the lock the UI thread needs to enqueue.
            ClosePort(port);
        }

        public void EnqueueAngles(float[] angles, int sequence, DemoScope scope)
        {
            EnqueueAngles(angles, sequence, DemoScopes.Get(scope));
        }

        /// <summary>
        /// Sends an angle frame for the supplied runtime profile. The integrated
        /// build passes its current selection so excluded channels are omitted
        /// from the active mask.
        /// </summary>
        public void EnqueueAngles(float[] angles, int sequence, ScopeProfile profile)
        {
            if (angles == null || angles.Length < RobotConfig.ServoCount || profile == null)
                return;

            int seq = sequence & 0xFF;
            int scopeId = (int)profile.Scope;
            int maskLo = profile.MaskLo;
            int maskHi = profile.MaskHi;
            int checksum = (seq + scopeId + maskLo + maskHi) & 0xFF;

            StringBuilder sb = new StringBuilder();
            sb.Append("<A,").Append(seq).Append(',')
              .Append(scopeId).Append(',')
              .Append(maskLo).Append(',')
              .Append(maskHi).Append(',');

            for (int i = 0; i < RobotConfig.ServoCount; i++)
            {
                int angle = (int)Math.Round(angles[i]);
                if (angle < 0) angle = 0;
                if (angle > 180) angle = 180;
                sb.Append(angle).Append(',');
                checksum = (checksum + angle) & 0xFF;
            }
            sb.Append(checksum).Append(">\n");
            Enqueue(sb.ToString());
        }

        public void EnqueueConfig(ServoConfig[] configs)
        {
            if (configs == null || configs.Length < RobotConfig.ServoCount)
                return;

            StringBuilder sb = new StringBuilder();
            int checksum = 0;
            sb.Append("<C,");
            for (int i = 0; i < RobotConfig.ServoCount; i++)
            {
                int speed = ClampInt(configs[i].SpeedDegPerSec, 0, 1000);
                int accel = ClampInt(configs[i].AccelDegPerSec2, 0, 10000);
                int tau = ClampInt(configs[i].TauMs, 0, 5000);
                // The soft travel is what the Arduino enforces per joint; the
                // remap already happened on this side.
                int min = ClampInt(configs[i].ServoMin, 0, 180);
                int max = ClampInt(configs[i].ServoMax, 0, 180);
                if (min > max)
                {
                    int swap = min;
                    min = max;
                    max = swap;
                }
                sb.Append(speed).Append(',').Append(accel).Append(',').Append(tau).Append(',')
                  .Append(min).Append(',').Append(max).Append(',');
                checksum = (checksum + speed + accel + tau + min + max) & 0xFF;
            }
            sb.Append(checksum).Append(">\n");
            Enqueue(sb.ToString());
        }

        /// <summary>
        /// The stop that also lets go: <c>&lt;R&gt;</c> sends each channel's Servo
        /// neutral angle, then <c>&lt;X,1&gt;</c> walks every masked channel to it and
        /// detaches it on arrival. It has to be one call because
        /// <see cref="EnqueueRelease"/> clears the queue - a neutral frame queued just
        /// before it would be dropped, and the arm would release wherever it was.
        /// Anything queued before the stop is a stale angle frame that would only fight
        /// the park, so it is dropped first.
        /// </summary>
        public void EnqueueNeutralAndRelease(ServoConfig[] configs, ScopeProfile profile)
        {
            if (configs == null || configs.Length < RobotConfig.ServoCount || profile == null)
                return;

            lock (_sync)
            {
                _queue.Clear();
                _releaseRequested = true;
            }

            EnqueueNeutral(configs, profile);
            Enqueue(ReleaseFrame());
        }

        /// <summary>
        /// Sends each channel's Servo neutral angle, a raw servo degree. The sketch
        /// clamps it to the channel's soft travel and parks through the normal
        /// speed/acceleration ramp, then holds that channel until its next angle
        /// frame, so this is the E-STOP pose and the launch pose sent once when a
        /// port connects. Only the channels in the mask are touched; the rest keep
        /// their last target.
        /// </summary>
        public void EnqueueNeutral(ServoConfig[] configs, ScopeProfile profile)
        {
            if (configs == null || configs.Length < RobotConfig.ServoCount || profile == null)
                return;


            int maskLo = profile.MaskLo;
            int maskHi = profile.MaskHi;
            int checksum = (maskLo + maskHi) & 0xFF;

            StringBuilder sb = new StringBuilder();
            sb.Append("<R,").Append(maskLo).Append(',').Append(maskHi).Append(',');
            for (int i = 0; i < RobotConfig.ServoCount; i++)
            {
                // The neutral that leaves the PC is the one S6 serves: already
                // inside the channel's Servo min/max and 0..180, so the board's own
                // clamp is a backstop, never the place the limit is decided.
                int neutral = ClampInt(RobotConfig.NeutralServo(configs[i]), 0, 180);
                sb.Append(neutral).Append(',');
                checksum = (checksum + neutral) & 0xFF;
            }
            sb.Append(checksum).Append(">\n");
            Enqueue(sb.ToString());
        }

        /// <summary>
        /// Freezes or releases the arm. Locked, the sketch ignores angle frames,
        /// suspends its park watchdog and holds every channel's last pulse, so the
        /// pose cannot be dragged out of place during a measurement. The neutral
        /// frame (E-STOP) always clears the lock.
        /// </summary>
        /// <summary>
        /// Parks the active mask and then lets go of it: the sketch walks every
        /// masked channel to its neutral through the normal ramp and detaches
        /// each one as it arrives. This is the safe release before the laptop or
        /// the servo supply is switched off - the arm ends up parked and limp at
        /// the same pose a launch would use, instead of holding torque until the
        /// power is cut. The board finishes the job on its own, so the caller
        /// only has to get the frame out.
        /// </summary>
        public void EnqueueRelease()
        {
            lock (_sync)
            {
                // A release is the last thing this session sends. Anything still
                // queued is a stale angle frame that would only fight the park.
                _queue.Clear();
                _releaseRequested = true;
            }
            Enqueue(ReleaseFrame());
        }

        /// <summary>The release frame, byte for byte.</summary>
        private static string ReleaseFrame()
        {
            return "<X,1,1>\n";
        }

        /// <summary>
        /// Waits for the queue to drain, bounded. Used only on a deliberate
        /// close, so the release frame is on the wire before the port shuts.
        /// </summary>
        public bool WaitForQueueEmpty(int timeoutMs)
        {
            int waited = 0;
            while (waited < timeoutMs)
            {
                lock (_sync)
                {
                    if (_queue.Count == 0)
                        return true;
                }
                Thread.Sleep(10);
                waited += 10;
            }
            lock (_sync)
                return _queue.Count == 0;
        }

        /// <summary>
        /// The deliberate close: park-and-release if a port is open, wait for
        /// that frame to go out, then drop the link. A link that is already gone
        /// is simply closed.
        /// </summary>
        public void CloseSafely(int drainMs)
        {
            bool open;
            lock (_sync)
                open = _port != null && _port.IsOpen;

            if (open)
            {
                EnqueueRelease();
                WaitForQueueEmpty(drainMs);
            }
            Disconnect();
        }

        public void EnqueueLock(bool locked)
        {
            int value = locked ? 1 : 0;
            StringBuilder sb = new StringBuilder();
            sb.Append("<L,").Append(value).Append(',')
              .Append(value & 0xFF).Append(">\n");
            Enqueue(sb.ToString());
        }

        /// <summary>
        /// Sends the servo safety frame: the floor the park speed may not go below,
        /// the share of the channel acceleration a park may use, and the silence
        /// after which the sketch parks the last mask. Sent once per connection and
        /// whenever one of the three Advanced parameters changes.
        /// </summary>
        public void EnqueueServoSafety(float parkMinSpeed, float parkAccelPercent,
                                       int linkTimeoutMs)
        {
            int minSpeed = ClampInt(parkMinSpeed, 0, 1000);
            int accelPercent = ClampInt(parkAccelPercent, 10, 400);
            int timeout = ClampInt(linkTimeoutMs, 200, 5000);
            int checksum = (minSpeed + accelPercent + timeout) & 0xFF;

            StringBuilder sb = new StringBuilder();
            sb.Append("<S,").Append(minSpeed).Append(',')
              .Append(accelPercent).Append(',')
              .Append(timeout).Append(',')
              .Append(checksum).Append(">\n");
            Enqueue(sb.ToString());
        }

        public void Dispose()
        {
            Disconnect();
            _signal.Dispose();
        }

        private void Enqueue(string line)
        {
            lock (_sync)
            {
                if (_port == null || !_port.IsOpen)
                    return;
                if (_queue.Count > 8)
                    _queue.Dequeue();
                _queue.Enqueue(line);
            }
            _signal.Set();
        }

        private void WriterLoop()
        {
            int failures = 0;
            while (_running)
            {
                _signal.WaitOne();
                while (_running)
                {
                    string line = null;
                    SerialPort port;
                    lock (_sync)
                    {
                        if (_queue.Count > 0)
                            line = _queue.Dequeue();
                        port = _port;
                    }
                    if (line == null || port == null)
                        break;

                    try
                    {
                        // Written OUTSIDE the lock, in small chunks. A USB-serial
                        // device that has stopped draining reports "the semaphore
                        // timeout period has expired" and can block far longer than
                        // WriteTimeout; the 25 Hz sender runs on the UI thread and
                        // needs this lock, so writing under it freezes the window.
                        WriteChunked(port, line);
                        failures = 0;
                        lock (_sync)
                        {
                            _failures = 0;
                            _sentFrames++;
                        }
                    }
                    catch (Exception ex)
                    {
                        failures++;
                        lock (_sync)
                        {
                            _failures = failures;
                            _status = "Write error: " + ex.Message;
                        }
                        if (failures >= 3)
                        {
                            FailLink("Link lost: " + ex.Message + " Reconnect.");
                            break;
                        }
                    }
                }
            }
        }

        /// <summary>
        /// Writes one frame in small pieces so the bridge never has to absorb a
        /// burst. See <see cref="WriteChunkBytes"/> for why.
        /// </summary>
        private static void WriteChunked(SerialPort port, string line)
        {
            byte[] bytes = Encoding.ASCII.GetBytes(line);
            int offset = 0;
            while (offset < bytes.Length)
            {
                int count = Math.Min(WriteChunkBytes, bytes.Length - offset);
                port.Write(bytes, offset, count);
                offset += count;
                if (offset < bytes.Length)
                    Thread.Sleep(WriteChunkGapMs);
            }
        }

        /// <summary>
        /// Drops a link that keeps failing to write. The port is unlatched under
        /// the lock and closed outside it, so the UI thread keeps running and
        /// <see cref="Enqueue"/> simply discards frames. Without this the writer
        /// retried every frame forever, each attempt burning the driver timeout.
        /// </summary>
        private void FailLink(string reason)
        {
            SerialPort port;
            lock (_sync)
            {
                _running = false;
                _status = reason;
                _queue.Clear();
                _lastLinkSeconds = _connectedUtc == DateTime.MinValue
                    ? 0
                    : (DateTime.UtcNow - _connectedUtc).TotalSeconds;
                port = _port;
                _port = null;
                _armedAt = DateTime.MinValue;
                _portName = "";
                _failures = 0;
            }
            ClosePort(port);
        }

        private static void JoinThread(Thread thread)
        {
            if (thread == null || !thread.IsAlive ||
                thread.ManagedThreadId == Thread.CurrentThread.ManagedThreadId)
            {
                return;
            }
            try { thread.Join(500); }
            catch (ThreadStateException) { }
        }

        /// <summary>
        /// Reads what the board sends. Today that is only the boot banner, which
        /// is what tells the host the sketch is running and lets it count resets:
        /// a banner that repeats while connected means the board restarted, not
        /// that the driver failed.
        /// </summary>
        private void ReaderLoop()
        {
            char[] buffer = new char[128];
            while (_running)
            {
                SerialPort port;
                lock (_sync)
                    port = _port;
                if (port == null)
                {
                    Thread.Sleep(50);
                    continue;
                }

                try
                {
                    int count = port.Read(buffer, 0, buffer.Length);
                    for (int i = 0; i < count; i++)
                        FeedRx(buffer[i]);
                }
                catch (TimeoutException) { }
                catch (Exception)
                {
                    Thread.Sleep(50);
                }
            }
        }

        private void FeedRx(char c)
        {
            if (c == '\n')
            {
                string line = _rx.ToString().TrimEnd('\r');
                _rx.Length = 0;
                if (line.StartsWith("<B,", StringComparison.Ordinal))
                {
                    // <B,PROTO,1,CS>. The banner is the bootloader's exit and the
                    // protocol number is the only way the host can tell a current
                    // sketch from one that predates the arming handshake.
                    string[] boot = line.TrimEnd('>').Split(',');
                    int proto = 0;
                    if (boot.Length >= 2)
                        int.TryParse(boot[1], out proto);

                    lock (_sync)
                    {
                        _boardReady = true;
                        _boots++;
                        _lastBootUtc = DateTime.UtcNow;
                        _boardProtocol = proto;
                        // A banner under a live link means the board restarted,
                        // so every previous arming is void.
                        _boardArmed = false;
                        _releaseRequested = false;
                    }
                    return;
                }

                // <H,PROTO,ARMED,CS>: the handshake answer. It arrives once per
                // arming, after the sketch has attached every masked channel on
                // its neutral, so this is the moment the arm is really live.
                if (line.StartsWith("<H,", StringComparison.Ordinal))
                {
                    string[] f = line.TrimEnd('>').Split(',');
                    int proto, armed;
                    if (f.Length >= 3 &&
                        int.TryParse(f[1], out proto) &&
                        int.TryParse(f[2], out armed))
                    {
                        lock (_sync)
                        {
                            _boardProtocol = proto;
                            _boardArmed = armed != 0;
                        }
                    }
                    return;
                }

                // <K,cfg,lock,held,lastCfgCount,lastCfgOk,cs> once a second. The
                // board's own view: whether it has a config, whether a freeze is
                // holding it, and how many channels are parked.
                if (line.StartsWith("<K,", StringComparison.Ordinal))
                {
                    string[] f = line.TrimEnd('>').Split(',');
                    int cfg, lockFlags, held, cfgCount, cfgOk;
                    if (f.Length >= 6 &&
                        int.TryParse(f[1], out cfg) &&
                        int.TryParse(f[2], out lockFlags) &&
                        int.TryParse(f[3], out held) &&
                        int.TryParse(f[4], out cfgCount) &&
                        int.TryParse(f[5], out cfgOk))
                    {
                        // Fields 6 and 7 are appended for the arming handshake.
                        // A host that predates them stops reading after 5.
                        int armed = 0;
                        bool haveArmed = f.Length >= 7 && int.TryParse(f[6], out armed);
                        int attached = 0;
                        bool haveAttached = f.Length >= 8 && int.TryParse(f[7], out attached);

                        lock (_sync)
                        {
                            _boardConfigOk = cfg != 0;
                            _boardLocked = lockFlags != 0;
                            _boardHeld = held;
                            _boardConfigCount = cfgCount;
                            if (haveAttached)
                                _boardAttached = attached;
                            // The once-a-second status line is the fallback for a
                            // dropped <H>: it says the same thing one second later.
                            if (haveArmed)
                                _boardArmed = armed != 0;
                        }
                    }
                }
                return;
            }

            if (_rx.Length < 256)
                _rx.Append(c);
            else
                _rx.Length = 0;
        }

        private static void ClosePort(SerialPort port)
        {
            if (port == null)
                return;
            try
            {
                if (port.IsOpen)
                    port.Close();
            }
            catch (Exception) { }
            try { port.Dispose(); }
            catch (Exception) { }
        }

        private static int ClampInt(float value, int min, int max)
        {
            int v = (int)Math.Round(value);
            if (v < min) v = min;
            if (v > max) v = max;
            return v;
        }
    }

    /// <summary>
    /// One COM port Windows lists, with the name the device advertises.
    /// </summary>
    public sealed class McuPort
    {
        /// <summary>"COM3".</summary>
        public string Port;

        /// <summary>"Arduino Mega 2560 (COM3)", or empty when unknown.</summary>
        public string Description;

        /// <summary>
        /// What the priority match searches, built once per port so a scan with
        /// several names does not rebuild it per name. Lower case, so the
        /// comparison is a plain ordinal IndexOf.
        /// </summary>
        internal string Haystack;

        /// <summary>
        /// The board model with the port suffix removed: "Arduino Mega 2560". This
        /// is the key a servo config's pin map is filed under, so it has to stay
        /// stable when the board lands on a different COM number.
        /// </summary>
        public string ModelName
        {
            get
            {
                if (string.IsNullOrEmpty(Description))
                    return Port;

                string suffix = " (" + Port + ")";
                if (Description.EndsWith(suffix, StringComparison.OrdinalIgnoreCase))
                    return Description.Substring(0, Description.Length - suffix.Length).Trim();
                return Description.Trim();
            }
        }

        public override string ToString()
        {
            if (string.IsNullOrEmpty(Description))
                return Port;
            return Port + " - " + ModelName;
        }
    }

    /// <summary>
    /// Finds the microcontroller's port by matching the ordered Advanced list
    /// against the descriptions Windows reports for each COM port.
    ///
    /// Cost: the USB enumeration tree is walked once per scan and each port gets
    /// one prepared haystack. A scan with N ports and M names is then N*M short
    /// ordinal IndexOf calls with an early exit and no further registry access,
    /// which is what keeps a rescan at a few milliseconds. The outer loop is the
    /// name list because priority order is the whole point: the first name that
    /// matches anything wins.
    /// </summary>
    internal static class McuPortScanner
    {
        public static McuPort[] Enumerate()
        {
            string[] names;
            try
            {
                names = SerialPort.GetPortNames();
            }
            catch (Exception)
            {
                return new McuPort[0];
            }

            if (names.Length == 0)
                return new McuPort[0];

            Dictionary<string, string> described = DescribePorts(names.Length);

            McuPort[] ports = new McuPort[names.Length];
            for (int i = 0; i < names.Length; i++)
            {
                string description;
                described.TryGetValue(names[i], out description);
                ports[i] = new McuPort();
                ports[i].Port = names[i];
                ports[i].Description = description ?? string.Empty;
                ports[i].Haystack =
                    (ports[i].Description + "\n" + names[i]).ToLowerInvariant();
            }

            Array.Sort(ports, delegate(McuPort a, McuPort b)
            {
                return string.Compare(a.Port, b.Port, StringComparison.OrdinalIgnoreCase);
            });
            return ports;
        }

        /// <summary>
        /// The first port whose description - or, failing that, whose port name -
        /// contains one of the names, tried in list order. Null when nothing
        /// matches, which is not an error: the operator can still pick a port by
        /// hand in Servo Config.
        /// </summary>
        public static McuPort FindByPriority(McuPort[] ports, string[] match)
        {
            if (ports == null || ports.Length == 0 || match == null)
                return null;

            for (int m = 0; m < match.Length; m++)
            {
                string needle = Normalize(match[m]);
                if (needle.Length == 0)
                    continue;

                for (int p = 0; p < ports.Length; p++)
                {
                    if (ports[p] != null && ports[p].Haystack != null &&
                        ports[p].Haystack.IndexOf(needle, StringComparison.Ordinal) >= 0)
                        return ports[p];
                }
            }
            return null;
        }

        internal static string Normalize(string value)
        {
            return string.IsNullOrEmpty(value) ? string.Empty : value.Trim().ToLowerInvariant();
        }

        /// <summary>
        /// COM port -> the name the device advertises, read from
        /// HKLM\SYSTEM\CurrentControlSet\Enum\USB. That key is not redirected
        /// for a 32-bit process, so no RegistryView juggling is needed.
        /// </summary>
        private static Dictionary<string, string> DescribePorts(int expected)
        {
            Dictionary<string, string> map = new Dictionary<string, string>(
                StringComparer.OrdinalIgnoreCase);
            try
            {
                using (RegistryKey usb = Registry.LocalMachine.OpenSubKey(
                           @"SYSTEM\CurrentControlSet\Enum\USB"))
                {
                    if (usb == null)
                        return map;

                    string[] devices = usb.GetSubKeyNames();
                    for (int i = 0; i < devices.Length && map.Count < expected; i++)
                    {
                        using (RegistryKey device = usb.OpenSubKey(devices[i]))
                        {
                            if (device == null)
                                continue;
                            string[] instances = device.GetSubKeyNames();
                            for (int j = 0; j < instances.Length && map.Count < expected; j++)
                                ReadInstance(device, instances[j], map);
                        }
                    }
                }
            }
            catch (Exception)
            {
                // No registry access: the list still works, it just matches on the
                // port name alone.
            }
            return map;
        }

        private static void ReadInstance(RegistryKey device, string instance,
                                         Dictionary<string, string> map)
        {
            try
            {
                using (RegistryKey parameters =
                       device.OpenSubKey(instance + @"\Device Parameters"))
                {
                    if (parameters == null)
                        return;

                    string port = parameters.GetValue("PortName") as string;
                    if (string.IsNullOrEmpty(port) || map.ContainsKey(port))
                        return;

                    using (RegistryKey key = device.OpenSubKey(instance))
                    {
                        if (key == null)
                            return;
                        // FriendlyName is "Arduino Mega 2560 (COM3)" and carries
                        // the board model; DeviceDesc is the driver's own string,
                        // the fallback for a device that publishes no friendly one.
                        string name = key.GetValue("FriendlyName") as string;
                        if (string.IsNullOrEmpty(name))
                            name = key.GetValue("DeviceDesc") as string;
                        map[port] = name ?? string.Empty;
                    }
                }
            }
            catch (Exception)
            {
            }
        }
    }

    /// <summary>
    /// The ordered list of microcontroller match strings, stored as the "devices"
    /// section of this build's app-settings.xml. Order is priority: the scan tries
    /// entry 1 against every port, then entry 2, and so on, so a rig with a Mega
    /// and an ESP on the desk picks whichever the operator put first.
    /// </summary>
    [XmlRoot("devices")]
    public sealed class McuDeviceConfig
    {
        public const int CurrentVersion = 1;

        public int Version = CurrentVersion;

        /// <summary>The match strings, highest priority first.</summary>
        public string[] Match;

        public static string[] Defaults()
        {
            // The official Arduino Mega 2560 name. A clone usually advertises its
            // USB bridge instead ("CH340", "CP2102"), and that is exactly what the
            // list is for: add the string that board reports.
            return new string[] { "Arduino Mega 2560" };
        }

        /// <summary>
        /// Trims, drops blanks and duplicates, and never returns an empty list -
        /// a scan with no names at all would connect to nothing for no reason.
        /// </summary>
        public static string[] Clean(string[] raw)
        {
            if (raw == null)
                return Defaults();

            List<string> kept = new List<string>(raw.Length);
            for (int i = 0; i < raw.Length; i++)
            {
                string name = raw[i] == null ? string.Empty : raw[i].Trim();
                if (name.Length == 0)
                    continue;

                bool duplicate = false;
                for (int k = 0; k < kept.Count; k++)
                {
                    if (string.Equals(kept[k], name, StringComparison.OrdinalIgnoreCase))
                    {
                        duplicate = true;
                        break;
                    }
                }
                if (!duplicate)
                    kept.Add(name);
            }
            return kept.Count == 0 ? Defaults() : kept.ToArray();
        }

        /// <summary>Reads this build's list, or the compiled-in default.</summary>
        public static McuDeviceConfig Load()
        {
            McuDeviceConfig config = AppStore.ReadSection<McuDeviceConfig>("devices");
            if (config == null)
                config = new McuDeviceConfig();
            config.Version = CurrentVersion;
            config.Match = Clean(config.Match);
            return config;
        }

        public static void Save(string[] match)
        {
            McuDeviceConfig config = new McuDeviceConfig();
            config.Match = Clean(match);
            AppStore.WriteSection("devices", config);
        }
    }
}
