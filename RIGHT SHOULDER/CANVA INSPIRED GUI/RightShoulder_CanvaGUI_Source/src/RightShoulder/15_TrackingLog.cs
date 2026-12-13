// System: S4 Kinect Sensing & Body Model
using System;
using System.Globalization;
using System.IO;
using System.Text;

namespace robotics_control
{
    /// <summary>
    /// An opt-in, edge-triggered record of the moments tracking is lost and found.
    ///
    /// Nothing is written per frame. A row appears only when the body, or one
    /// joint, changes between detected and undetected, and a joint change is
    /// written only once it has survived <see cref="JointDwellMs"/>, so a wrist
    /// flickering in and out of Tracked cannot flood the file. A detection row
    /// carries the interval since the matching loss, which is the number worth
    /// having: which joint went away, when, and for how long.
    ///
    /// Recording is off until `log activate` and stops on `log deactivate`. It is
    /// a file, not a UI surface, so the terminal is the only control. The file is
    /// this build's own test\tracking\track-yyyyMMdd-HHmmss.csv beside the EXE,
    /// and it stops at <see cref="MaxBytes"/> rather than growing without bound.
    ///
    /// The caller is the acquisition path on the UI thread, and every method is
    /// safe with the log off: an inactive log is a no-op, so nothing here can
    /// change what the pipeline does.
    /// </summary>
    internal sealed class TrackingEventLog
    {
        /// <summary>Settled time before a joint change is written, milliseconds.</summary>
        public const int JointDwellMs = 100;

        /// <summary>Size at which the recording stops, bytes.</summary>
        public const long MaxBytes = 2L * 1024 * 1024;

        /// <summary>Joints in <see cref="JointPoseMemory"/> order.</summary>
        public const int JointCount = JointPoseMemory.Count;

        private const string Header = "timestamp,tick_ms,kind,subject,event,missing_ms,detail";

        /// <summary>Names in <see cref="JointPoseMemory"/> index order.</summary>
        private static readonly string[] JointNames =
        {
            "spine_shoulder", "neck", "head",
            "shoulder_l", "elbow_l", "wrist_l", "hand_l",
            "shoulder_r", "elbow_r", "wrist_r", "hand_r",
            "spine_mid", "hand_tip_l", "thumb_l", "hand_tip_r", "thumb_r"
        };

        private StreamWriter _writer;
        private string _path;
        private long _bytes;
        private int _events;
        private bool _full;
        private bool _seeded;

        private readonly bool[] _jointLogged = new bool[JointCount];
        private readonly bool[] _jointPending = new bool[JointCount];
        private readonly DateTime[] _jointPendingAt = new DateTime[JointCount];
        private readonly bool[] _jointMissing = new bool[JointCount];
        private readonly int[] _jointPendingSince = new int[JointCount];
        private readonly int[] _jointLostAt = new int[JointCount];

        private bool _bodyLogged;
        private bool _bodyMissing;
        private int _bodyLostAt;

        /// <summary>True while a recording is open.</summary>
        public bool IsActive
        {
            get { return _writer != null; }
        }

        /// <summary>The open file, or null when the log is off.</summary>
        public string FilePath
        {
            get { return _path; }
        }

        /// <summary>Rows written to the open file.</summary>
        public int Events
        {
            get { return _events; }
        }

        /// <summary>True once the size cap stopped the recording.</summary>
        public bool IsFull
        {
            get { return _full; }
        }

        /// <summary>
        /// Opens a new recording. The file name is the launch time, so a session
        /// never appends to an older one and two sessions cannot interleave.
        /// </summary>
        public string Activate(int nowTick)
        {
            if (_writer != null)
                return "log: already active -> " + _path;

            try
            {
                string folder = Path.Combine(AppPaths.DataFolder, "test", "tracking");
                Directory.CreateDirectory(folder);

                _path = Path.Combine(folder, "track-" +
                    DateTime.Now.ToString("yyyyMMdd-HHmmss", CultureInfo.InvariantCulture) + ".csv");
                _writer = new StreamWriter(_path, false, new UTF8Encoding(false));

                _bytes = 0;
                _events = 0;
                _full = false;
                _seeded = false;

                for (int i = 0; i < JointCount; i++)
                {
                    _jointLogged[i] = false;
                    _jointPending[i] = false;
                    _jointMissing[i] = false;
                    _jointPendingSince[i] = 0;
                    _jointLostAt[i] = 0;
                }

                _bodyLogged = false;
                _bodyMissing = false;
                _bodyLostAt = 0;

                WriteRaw(Header);
                WriteEvent(nowTick, DateTime.Now, "log", "session", "start", null,
                           "exe=" + AppDomain.CurrentDomain.FriendlyName +
                           " dwell_ms=" + JointDwellMs.ToString(CultureInfo.InvariantCulture));

                return "log active -> " + _path;
            }
            catch (Exception ex)
            {
                Close();
                return "log: cannot start (" + ex.Message + ")";
            }
        }

        /// <summary>Closes the recording. Safe when nothing is open.</summary>
        public string Deactivate()
        {
            if (_writer == null)
                return "log: not active";

            string path = _path;
            int events = _events;
            WriteEvent(Environment.TickCount, DateTime.Now, "log", "session", "stop", null,
                       events.ToString(CultureInfo.InvariantCulture) + " event(s)");
            Close();
            return "log stopped -> " + path + " (" + events.ToString(CultureInfo.InvariantCulture) + " event(s))";
        }

        /// <summary>
        /// Records that the body is tracked. Idempotent: the acquisition path calls
        /// it on every frame and only the change is written.
        /// </summary>
        public void BodyDetected(int nowTick, string detail)
        {
            if (_writer == null || _bodyLogged)
                return;

            int? missing = null;
            if (_bodyMissing)
                missing = Elapsed(_bodyLostAt, nowTick);

            WriteEvent(nowTick, DateTime.Now, "body", "body", "detected", missing, detail);
            _bodyLogged = true;
            _bodyMissing = false;
            _bodyLostAt = 0;
        }

        /// <summary>Records that the body is no longer tracked. Idempotent.</summary>
        public void BodyLost(int nowTick, string reason)
        {
            if (_writer == null || !_bodyLogged)
                return;

            WriteEvent(nowTick, DateTime.Now, "body", "body", "undetected", null, reason);
            _bodyLogged = false;
            _bodyMissing = true;
            _bodyLostAt = nowTick;
        }

        /// <summary>
        /// Compares one frame's measured flags with what the recording last wrote,
        /// and writes the joints that actually changed after the dwell. The first
        /// frame after activation only seeds the state, so a session does not open
        /// with sixteen rows.
        /// </summary>
        public void ObserveJoints(bool[] measured, int nowTick)
        {
            if (_writer == null || measured == null)
                return;

            int count = Math.Min(JointCount, measured.Length);
            if (!_seeded)
            {
                for (int i = 0; i < count; i++)
                    _jointLogged[i] = measured[i];
                _seeded = true;
                return;
            }

            for (int i = 0; i < count; i++)
            {
                bool now = measured[i];
                if (now == _jointLogged[i])
                {
                    _jointPending[i] = false;
                    continue;
                }

                if (!_jointPending[i])
                {
                    _jointPending[i] = true;
                    _jointPendingSince[i] = nowTick;
                    _jointPendingAt[i] = DateTime.Now;
                    continue;
                }

                if (unchecked(nowTick - _jointPendingSince[i]) < JointDwellMs)
                    continue;

                // The row is stamped with the frame the joint really changed, not
                // the frame the dwell expired, so the interval stays honest.
                int changedAt = _jointPendingSince[i];
                DateTime changedWall = _jointPendingAt[i];
                if (now)
                {
                    int? missing = null;
                    string detail = null;
                    if (_jointMissing[i])
                        missing = Elapsed(_jointLostAt[i], changedAt);
                    else
                        detail = "from-start";
                    WriteEvent(changedAt, changedWall, "joint", JointNames[i], "detected", missing, detail);
                    _jointMissing[i] = false;
                    _jointLostAt[i] = 0;
                }
                else
                {
                    WriteEvent(changedAt, changedWall, "joint", JointNames[i], "undetected", null, null);
                    _jointMissing[i] = true;
                    _jointLostAt[i] = changedAt;
                }

                _jointLogged[i] = now;
                _jointPending[i] = false;
            }
        }

        /// <summary>Milliseconds between two tick counts, never negative.</summary>
        private static int Elapsed(int from, int to)
        {
            int delta = unchecked(to - from);
            return delta < 0 ? 0 : delta;
        }

        /// <summary>
        /// Writes one row. <paramref name="at"/> is the wall time of the frame the
        /// event belongs to, not the time this line was written: a joint change is
        /// held for <see cref="JointDwellMs"/> before it is committed, and during a
        /// body loss the commit can be seconds later, so taking DateTime.Now here
        /// would put the timestamp and <paramref name="tick"/> on different frames.
        /// </summary>
        private void WriteEvent(int tick, DateTime at, string kind, string subject, string evt,
                                int? missingMs, string detail)
        {
            if (_writer == null || _full)
                return;

            string line =
                at.ToString("yyyy-MM-dd HH:mm:ss.fff", CultureInfo.InvariantCulture) + "," +
                tick.ToString(CultureInfo.InvariantCulture) + "," +
                Csv(kind) + "," + Csv(subject) + "," + Csv(evt) + "," +
                (missingMs.HasValue ? missingMs.Value.ToString(CultureInfo.InvariantCulture) : string.Empty) + "," +
                Csv(detail);

            WriteRaw(line);
            _events++;

            if (_bytes < MaxBytes)
                return;

            // The cap is reached: close the recording with one marker row rather
            // than rotating or trimming, so the file's last line says why it ends
            // and no event is ever silently dropped.
            _full = true;
            WriteRaw(
                DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss.fff", CultureInfo.InvariantCulture) + "," +
                tick.ToString(CultureInfo.InvariantCulture) +
                ",log,session,full,,cap=" + MaxBytes.ToString(CultureInfo.InvariantCulture) + " bytes");
        }

        private void WriteRaw(string line)
        {
            if (_writer == null)
                return;

            try
            {
                _writer.WriteLine(line);
                _writer.Flush();
                _bytes += Encoding.UTF8.GetByteCount(line) + 2;
            }
            catch (Exception)
            {
                Close();
            }
        }

        private void Close()
        {
            if (_writer != null)
            {
                try
                {
                    _writer.Flush();
                    _writer.Dispose();
                }
                catch (Exception)
                {
                }
            }

            _writer = null;
            _path = null;
        }

        private static string Csv(string value)
        {
            if (string.IsNullOrEmpty(value))
                return string.Empty;
            if (value.IndexOf(',') >= 0 || value.IndexOf('"') >= 0 || value.IndexOf('\n') >= 0)
                return "\"" + value.Replace("\"", "\"\"") + "\"";
            return value;
        }
    }
}
