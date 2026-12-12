using System;
using System.Collections.Generic;
using System.IO.Ports;
using System.Text;
using System.Threading;

namespace head_control
{
    /// <summary>
    /// Serial transport for the tagged ASCII protocol.
    ///   Angle packet: &lt;A,SEQ,SCOPE,MASKLO,MASKHI,A0..A16,CS&gt;\n
    ///   Config packet: &lt;C,S0,A0,T0..S16,A16,T16,CS&gt;\n
    /// CS is (sum of all integer fields) &amp; 0xFF.
    /// The mask tells the Arduino which of the 17 angle slots are active.
    /// </summary>
    public sealed class SerialLink : IDisposable
    {
        private readonly object _sync = new object();
        private readonly Queue<string> _queue = new Queue<string>();
        private readonly AutoResetEvent _signal = new AutoResetEvent(false);
        private SerialPort _port;
        private Thread _writer;
        private volatile bool _running;
        private string _status = "Disconnected";

        public bool IsOpen
        {
            get
            {
                lock (_sync)
                    return _port != null && _port.IsOpen;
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

        public bool Connect(string portName, int baud)
        {
            Disconnect();
            try
            {
                SerialPort port = new SerialPort(portName, baud, Parity.None, 8, StopBits.One);
                port.WriteTimeout = 200;
                port.ReadTimeout = 200;
                port.DtrEnable = false;
                port.RtsEnable = false;
                port.Open();

                lock (_sync)
                {
                    _port = port;
                    _status = "Connected " + portName + " @" + baud;
                }

                _running = true;
                _writer = new Thread(WriterLoop);
                _writer.IsBackground = true;
                _writer.Start();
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

            Thread writer = _writer;
            if (writer != null && writer.IsAlive &&
                writer.ManagedThreadId != Thread.CurrentThread.ManagedThreadId)
            {
                try { writer.Join(500); }
                catch (ThreadStateException) { }
            }
            _writer = null;

            lock (_sync)
            {
                if (_port != null)
                {
                    try
                    {
                        if (_port.IsOpen)
                            _port.Close();
                    }
                    catch (Exception) { }
                    try { _port.Dispose(); }
                    catch (Exception) { }
                    _port = null;
                }
                _queue.Clear();
                _status = "Disconnected";
            }
        }

        public void EnqueueAngles(float[] angles, int sequence, DemoScope scope)
        {
            if (angles == null || angles.Length < RobotConfig.ServoCount)
                return;

            ScopeProfile profile = DemoScopes.Current;
            int seq = sequence & 0xFF;
            int scopeId = (int)scope;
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
                int angle = ToWireAngle(angles[i]);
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
                sb.Append(speed).Append(',').Append(accel).Append(',').Append(tau).Append(',');
                checksum = (checksum + speed + accel + tau) & 0xFF;
            }
            sb.Append(checksum).Append(">\n");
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
            var timer = System.Diagnostics.Stopwatch.StartNew();
            long nextProbe = 0;
            long lastReply = -1;
            string reply = "";
            string pending = "";
            int sent = 0;
            while (_running)
            {
                _signal.WaitOne(100);
                lock (_sync)
                {
                    if (!_running || _port == null || !_port.IsOpen) continue;
                    try
                    {
                        while (_queue.Count > 0)
                        {
                            string line = _queue.Dequeue();
                            _port.Write(line);
                            if (line.StartsWith("<A,")) sent++;
                        }
                        if (timer.ElapsedMilliseconds >= nextProbe)
                        {
                            _port.Write("<WRIST?>\n");
                            nextProbe = timer.ElapsedMilliseconds + 1000;
                        }
                        pending += _port.ReadExisting();
                        int end;
                        while ((end = pending.IndexOf('\n')) >= 0)
                        {
                            string line = pending.Substring(0, end).TrimEnd('\r');
                            pending = pending.Substring(end + 1);
                            if (line == "WRIST IDLE" || line == "WRIST TIMEOUT" || line == "WRIST PWM ERROR" ||
                                line.StartsWith("WRIST RX P", StringComparison.Ordinal))
                            {
                                reply = line;
                                lastReply = timer.ElapsedMilliseconds;
                            }
                        }
                        if (pending.Length > 128) pending = "";
                        bool fresh = lastReply >= 0 && timer.ElapsedMilliseconds - lastReply < 3000;
                        _status = _port.PortName + " TX " + sent + " | " +
                            (fresh ? reply : "Awaiting wrist reply");
                    }
                    catch (Exception ex)
                    {
                        _status = "Serial error: " + ex.Message;
                    }
                }
            }
        }
        internal static int ToWireAngle(float angle)
        {
            return ClampInt(angle, 0, 180);
        }

        private static int ClampInt(float value, int min, int max)
        {
            int v = (int)Math.Round(value);
            if (v < min) v = min;
            if (v > max) v = max;
            return v;
        }
    }
}
