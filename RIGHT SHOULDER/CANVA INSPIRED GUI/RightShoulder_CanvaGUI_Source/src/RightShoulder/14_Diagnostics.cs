// System: S3 Operator Console & Diagnostics - the diagnostic row and probe.
// One CSV contract for every producer: the placeholder's synthetic poses and the
// main build's live capture write the same columns, so the Python oracle scores
// one shape. The probe is the single measurement - body in, solved angles, the
// shipping forward rebuild, the neck and the row's classification out - so a
// synthetic row and a live row cannot drift apart.
using System;
using System.Globalization;
using System.IO;
using System.Numerics;
using System.Text;

namespace robotics_control
{
    /// <summary>
    /// One recorded diagnostic row. Every input the probe saw and every output it
    /// produced, in the order `DiagnosticsCsv` writes them. The expected angles
    /// are null on a live frame: a real body carries no intended pose, so only the
    /// oracle-agreement and forward-rebuild legs apply to it.
    /// </summary>
    internal sealed class DiagnosticsRow
    {
        public int Index;
        public string Name;
        public string Kind;
        public float NoiseMetres;

        /// <summary>The sixteen tracking joints, in `DiagnosticsCsv.JointNames` order.</summary>
        public Vector3[] Joints;

        public float[] ExpectedLeft;
        public float[] ExpectedRight;
        public float[] ExpectedNeck;

        /// <summary>Nine link lengths, metres, in `DiagnosticsCsv.LengthNames` order.</summary>
        public float[] Lengths;

        /// <summary>All nineteen channels, absolute `ServoIndex`.</summary>
        public float[] Angles;
        public bool[] Solved;

        public float[] NeckChannels;
        public float[] NeckAngles;
        public bool NeckOk;

        /// <summary>Head direction + angle round-trip error, degrees; 0 without a pose.</summary>
        public float NeckDirection;

        /// <summary>Eleven points: the chain indices `ArmGeometry.ForwardArm` fills.</summary>
        public Vector3[] Forward;

        public float ModelDiff;
        public int ModelState;

        /// <summary>
        /// Per-channel gap between the loaded equation model and the compiled part
        /// modules, degrees: left 0..6 then right 0..6, in ArmChannels order.
        /// ModelDiff is only the maximum of these; the block tables stack all of
        /// them, so a regression names the channel instead of one number.
        /// </summary>
        public float[] ModelGap;
    }

    /// <summary>What one probe produced, for the caller that scores or stores it.</summary>
    internal sealed class DiagnosticsOutcome
    {
        public DiagnosticsRow Row;
        public IkResult Result;
        public Vector3[] Joints;
        public Vector3[] Forward;
        public MainJoints Body;

        /// <summary>Head direction and neck round-trip error, degrees; 0 without a pose.</summary>
        public float NeckDirection;
        public bool NeckOk;
        public bool Held;
        public string Kind;
        public float ModelDiff;
        public int ModelState;
        public bool ReachOk;
    }

    /// <summary>
    /// The CSV contract. Column names and order live here once; the placeholder's
    /// `PlaceholderVerification` and the main build's live recorder both call it,
    /// and `placeholder_sweep_check.py` reads the same names.
    /// </summary>
    internal static class DiagnosticsCsv
    {
        /// <summary>
        /// The sixteen joints in body order: the eleven chain points the solver and
        /// the forward walk use, then spine mid and the four hand ends.
        /// </summary>
        internal static readonly string[] JointNames = new string[]
        {
            "spine_shoulder", "neck", "head",
            "shoulder_l", "elbow_l", "wrist_l", "hand_l",
            "shoulder_r", "elbow_r", "wrist_r", "hand_r",
            "spine_mid", "hand_tip_l", "thumb_l", "hand_tip_r", "thumb_r"
        };

        /// <summary>The nine link lengths the pose files name.</summary>
        internal static readonly string[] LengthNames = new string[]
        {
            "torso", "shoulder_line", "upper_arm", "lower_arm", "wrist_hand",
            "hand_tip", "hand_thumb", "shoulder_neck", "neck_head"
        };

        /// <summary>Seven arm angles in part order, degrees.</summary>
        internal static readonly string[] AngleNames = new string[]
        {
            "p", "y", "r", "ep", "er", "wp", "wy"
        };

        internal static void WriteHeader(TextWriter writer)
        {
            StringBuilder line = new StringBuilder(4096);
            bool first = true;
            Text(line, ref first, "case");
            Text(line, ref first, "kind");
            Text(line, ref first, "noise_mm");

            for (int i = 0; i < JointNames.Length; i++)
            {
                Text(line, ref first, JointNames[i] + "_x");
                Text(line, ref first, JointNames[i] + "_y");
                Text(line, ref first, JointNames[i] + "_z");
            }

            for (int i = 0; i < AngleNames.Length; i++)
                Text(line, ref first, "exp_l_" + AngleNames[i]);
            for (int i = 0; i < AngleNames.Length; i++)
                Text(line, ref first, "exp_r_" + AngleNames[i]);
            Text(line, ref first, "exp_neck_yaw");
            Text(line, ref first, "exp_neck_pitch");
            Text(line, ref first, "exp_neck_roll");

            for (int i = 0; i < LengthNames.Length; i++)
                Text(line, ref first, "len_" + LengthNames[i]);

            for (int i = 0; i < AngleNames.Length; i++)
                Text(line, ref first, "l_" + AngleNames[i]);
            for (int i = 0; i < AngleNames.Length; i++)
                Text(line, ref first, "r_" + AngleNames[i]);
            for (int i = 0; i < 5; i++)
                Text(line, ref first, "neck_" + i.ToString(CultureInfo.InvariantCulture));
            Text(line, ref first, "neck_ang_yaw");
            Text(line, ref first, "neck_ang_pitch");
            Text(line, ref first, "neck_ang_roll");

            Text(line, ref first, "l_pitch_held");
            Text(line, ref first, "l_roll_held");
            Text(line, ref first, "l_wrist_solved");
            Text(line, ref first, "r_pitch_held");
            Text(line, ref first, "r_roll_held");
            Text(line, ref first, "r_wrist_solved");

            Text(line, ref first, "fw_le_x");
            Text(line, ref first, "fw_le_y");
            Text(line, ref first, "fw_le_z");
            Text(line, ref first, "fw_lw_x");
            Text(line, ref first, "fw_lw_y");
            Text(line, ref first, "fw_lw_z");
            Text(line, ref first, "fw_lh_x");
            Text(line, ref first, "fw_lh_y");
            Text(line, ref first, "fw_lh_z");
            Text(line, ref first, "fw_re_x");
            Text(line, ref first, "fw_re_y");
            Text(line, ref first, "fw_re_z");
            Text(line, ref first, "fw_rw_x");
            Text(line, ref first, "fw_rw_y");
            Text(line, ref first, "fw_rw_z");
            Text(line, ref first, "fw_rh_x");
            Text(line, ref first, "fw_rh_y");
            Text(line, ref first, "fw_rh_z");

            Text(line, ref first, "model_diff");
            Text(line, ref first, "model_state");

            // The per-channel parity reading, in ArmChannels order per side, so the
            // block tables can stack a named channel instead of one maximum. These
            // and the rebuilt head are appended, never inserted: an older reader that
            // walks the header by name keeps working.
            for (int i = 0; i < AngleNames.Length; i++)
                Text(line, ref first, "gap_l_" + AngleNames[i]);
            for (int i = 0; i < AngleNames.Length; i++)
                Text(line, ref first, "gap_r_" + AngleNames[i]);

            Text(line, ref first, "fw_head_x");
            Text(line, ref first, "fw_head_y");
            Text(line, ref first, "fw_head_z");
            Text(line, ref first, "neck_ok");
            Text(line, ref first, "neck_dir");

            line.Append('\n');
            writer.Write(line.ToString());
        }

        internal static void WriteRow(TextWriter writer, DiagnosticsRow row)
        {
            StringBuilder line = new StringBuilder(4096);
            bool first = true;
            Text(line, ref first, row.Index.ToString(CultureInfo.InvariantCulture));
            Text(line, ref first, row.Kind ?? string.Empty);
            Number(line, ref first, row.NoiseMetres * 1000f);

            for (int i = 0; i < row.Joints.Length; i++)
            {
                Number(line, ref first, row.Joints[i].X);
                Number(line, ref first, row.Joints[i].Y);
                Number(line, ref first, row.Joints[i].Z);
            }

            Expected(line, ref first, row.ExpectedLeft, DiagnosticsCsv.AngleNames.Length);
            Expected(line, ref first, row.ExpectedRight, DiagnosticsCsv.AngleNames.Length);
            Expected(line, ref first, row.ExpectedNeck, 3);

            // Link lengths are a property of the synthesised body; a captured frame
            // has none, and an empty cell says so instead of inventing a zero.
            for (int i = 0; i < LengthNames.Length; i++)
            {
                if (row.Lengths == null || i >= row.Lengths.Length)
                    Text(line, ref first, string.Empty);
                else
                    Number(line, ref first, row.Lengths[i]);
            }

            int[] leftMap = ArmChannels.Left;
            int[] rightMap = ArmChannels.Right;
            for (int i = 0; i < leftMap.Length; i++)
                Number(line, ref first, row.Angles[leftMap[i]]);
            for (int i = 0; i < rightMap.Length; i++)
                Number(line, ref first, row.Angles[rightMap[i]]);

            for (int i = 0; i < 5; i++)
                Number(line, ref first, row.NeckOk ? row.NeckChannels[i] : 0f);
            Number(line, ref first, row.NeckOk ? row.NeckAngles[0] : 0f);
            Number(line, ref first, row.NeckOk ? row.NeckAngles[1] : 0f);
            Number(line, ref first, row.NeckOk ? row.NeckAngles[2] : 0f);

            Text(line, ref first, row.Solved[leftMap[0]] ? "0" : "1");
            Text(line, ref first, row.Solved[leftMap[2]] ? "0" : "1");
            Text(line, ref first, row.Solved[leftMap[5]] && row.Solved[leftMap[6]] ? "1" : "0");
            Text(line, ref first, row.Solved[rightMap[0]] ? "0" : "1");
            Text(line, ref first, row.Solved[rightMap[2]] ? "0" : "1");
            Text(line, ref first, row.Solved[rightMap[5]] && row.Solved[rightMap[6]] ? "1" : "0");

            // The forward rebuild: elbow, wrist and hand per arm.
            for (int i = 4; i <= 6; i++)
            {
                Number(line, ref first, row.Forward[i].X);
                Number(line, ref first, row.Forward[i].Y);
                Number(line, ref first, row.Forward[i].Z);
            }
            for (int i = 8; i <= 10; i++)
            {
                Number(line, ref first, row.Forward[i].X);
                Number(line, ref first, row.Forward[i].Y);
                Number(line, ref first, row.Forward[i].Z);
            }

            Number(line, ref first, row.ModelDiff);
            Text(line, ref first, row.ModelState.ToString(CultureInfo.InvariantCulture));

            for (int i = 0; i < 14; i++)
            {
                if (row.ModelGap == null || i >= row.ModelGap.Length)
                    Number(line, ref first, 0f);
                else
                    Number(line, ref first, row.ModelGap[i]);
            }

            Vector3 head = row.Forward != null && row.Forward.Length > 2
                ? row.Forward[2] : Vector3.Zero;
            Number(line, ref first, head.X);
            Number(line, ref first, head.Y);
            Number(line, ref first, head.Z);
            Text(line, ref first, row.NeckOk ? "1" : "0");
            Number(line, ref first, row.NeckDirection);

            line.Append('\n');
            writer.Write(line.ToString());
        }

        /// <summary>The sixteen joints of a tracked body, in contract order.</summary>
        internal static Vector3[] Points(MainJoints b)
        {
            return new Vector3[]
            {
                b.SpineShoulder, b.Neck, b.Head,
                b.ShoulderL, b.ElbowL, b.WristL, b.HandL,
                b.ShoulderR, b.ElbowR, b.WristR, b.HandR,
                b.SpineMid, b.HandTipL, b.ThumbL, b.HandTipR, b.ThumbR
            };
        }

        private static void Expected(StringBuilder line, ref bool first, float[] values,
                                      int count)
        {
            if (values == null)
            {
                // A live frame has no intended pose. Empty, not zero: zero would read
                // as a real expectation and score the solver against a made-up pose.
                for (int i = 0; i < count; i++)
                    Text(line, ref first, string.Empty);
                return;
            }
            for (int i = 0; i < count; i++)
                Number(line, ref first, values[i]);
        }

        private static void Text(StringBuilder line, ref bool first, string text)
        {
            if (!first)
                line.Append(',');
            line.Append(text);
            first = false;
        }

        private static void Number(StringBuilder line, ref bool first, float value)
        {
            Text(line, ref first, value.ToString("R", CultureInfo.InvariantCulture));
        }
    }

    /// <summary>
    /// One body through the shipping pipeline: the live `IkSolver`, the optional
    /// compiled-module parity solve, the forward chain, the neck read and the
    /// five-channel map. Both producers call it, so a live row is measured exactly
    /// the way a synthetic row is.
    /// </summary>
    internal static class DiagnosticsProbe
    {
        /// <summary>
        /// How far the head bone leans forward at a zero neck angle, as a fraction
        /// of its length (about five degrees). A perfectly vertical head sits on the
        /// yaw pole, where the neck inverse refuses to name a yaw, so the canonical
        /// body - and every pose built on it - leans the head the way a person holds
        /// it. The Python oracle carries the same number as `HEAD_LEAN`.
        /// </summary>
        internal const float HeadLeanFraction = 0.09f;

        /// <summary>The head direction a zero neck angle means.</summary>
        internal static Vector3 NeutralHeadDirection(NeckFrame frame)
        {
            Vector3 d = frame.Up + frame.Front * HeadLeanFraction;
            return d.LengthSquared() < 1e-8f ? frame.Up : Vector3.Normalize(d);
        }

        /// <summary>Circular angle on -180..180 degrees: 181 reads as -179.</summary>
        internal static float Wrap180(float degrees)
        {
            if (float.IsNaN(degrees) || float.IsInfinity(degrees))
                return degrees;
            while (degrees > 180f)
                degrees -= 360f;
            while (degrees < -180f)
                degrees += 360f;
            return degrees;
        }

        /// <summary>
        /// Measure one body. `expectedLeft/Right/Neck` are the pose it was built
        /// from, or null for a live frame; `kindHint` is the producer's label and
        /// `Classify` may override it with a gate, a band or a hold.
        /// </summary>
        public static DiagnosticsOutcome Measure(
            IkSolver solver, ScopeProfile profile, MainJoints current,
            Vector3[] joints, string name, int index, string kindHint, float noiseMetres,
            float[] expectedLeft, float[] expectedRight, float[] expectedNeck,
            float[] lengths, bool compareModel, IkResult preset = null)
        {
            DiagnosticsOutcome outcome = new DiagnosticsOutcome();
            outcome.Body = current;
            outcome.Joints = joints;

            // A live frame has already been solved by the frame pipeline; measuring
            // it must not solve it a second time. A synthetic pose has no result yet,
            // so the probe solves it here.
            bool reachOk = true;
            float[] previous = new float[RobotConfig.ServoCount];
            IkResult result = preset;
            if (result == null)
                result = solver.Solve(current, previous, profile, out reachOk);
            else
            {
                reachOk = preset.ReachOk;
            }
            outcome.Result = result;
            outcome.ReachOk = reachOk;

            // Optional parity reading: the same body through the compiled part
            // modules, which are the oracle for the equation model. One extra
            // solve per row, and it is what makes a partial test worth pressing
            // after an IK-tab edit.
            float modelDiff = 0f;
            int modelState = 0;
            float[] modelGap = new float[14];
            if (compareModel)
            {
                bool compiledReach;
                IkResult compiled = solver.SolveCompiled(current, previous, profile,
                                                         out compiledReach);
                int[] leftCmp = ArmChannels.Left;
                int[] rightCmp = ArmChannels.Right;
                for (int i = 0; i < leftCmp.Length; i++)
                {
                    float leftGap = Math.Abs(Wrap180(
                        result.Angles[leftCmp[i]] - compiled.Angles[leftCmp[i]]));
                    float rightGap = Math.Abs(Wrap180(
                        result.Angles[rightCmp[i]] - compiled.Angles[rightCmp[i]]));
                    modelGap[i] = leftGap;
                    modelGap[i + 7] = rightGap;
                    modelDiff = Math.Max(modelDiff, Math.Max(leftGap, rightGap));
                    if (result.SolvedChannels[leftCmp[i]] != compiled.SolvedChannels[leftCmp[i]] ||
                        result.SolvedChannels[rightCmp[i]] != compiled.SolvedChannels[rightCmp[i]])
                        modelState++;
                }
            }
            outcome.ModelDiff = modelDiff;
            outcome.ModelState = modelState;

            // Forward leg: the same rebuild the 3D view draws, taken from the
            // solve itself. A reference frame that could not be built leaves it
            // null, and an empty array keeps the row well formed.
            Vector3[] forward = result.SolvedPoints;
            if (forward == null)
            {
                forward = new Vector3[11];
                forward[0] = current.SpineShoulder;
                forward[1] = current.Neck;
                forward[2] = current.Head;
            }
            outcome.Forward = forward;

            // Neck: this build solves the right shoulder only, so the neck leg is
            // not scored. The fields stay in the row so the CSV contract is stable.
            bool neckOk = false;
            float neckDirection = 0f;
            float[] neckChannels = new float[5];
            bool[] neckSolved = new bool[5];

            bool held = Held(result);
            outcome.Held = held;
            outcome.NeckOk = neckOk;
            outcome.NeckDirection = neckDirection;
            outcome.Kind = Classify(kindHint, expectedLeft, expectedRight, held);

            DiagnosticsRow row = new DiagnosticsRow();
            row.Index = index;
            row.Name = name;
            row.Kind = outcome.Kind;
            row.NoiseMetres = noiseMetres;
            row.Joints = joints;
            row.ExpectedLeft = expectedLeft;
            row.ExpectedRight = expectedRight;
            row.ExpectedNeck = expectedNeck;
            row.Lengths = lengths;
            row.Angles = result.Angles;
            row.Solved = result.SolvedChannels;
            row.NeckChannels = neckChannels;
            row.NeckAngles = new float[3];
            row.NeckOk = neckOk;
            row.NeckDirection = neckDirection;
            row.Forward = forward;
            row.ModelDiff = modelDiff;
            row.ModelState = modelState;
            row.ModelGap = modelGap;
            outcome.Row = row;
            return outcome;
        }

        /// <summary>
        /// The row's own classification. A banded wrist and a gated roll are
        /// documented behaviour, so they are reported by count and never scored;
        /// everything else is a statement about the solver. A live frame carries
        /// no intended pose, so it is its own kind and only the oracle-agreement
        /// and forward-rebuild legs apply to it.
        /// </summary>
        private static string Classify(string kindHint, float[] left, float[] right, bool held)
        {
            if (string.Equals(kindHint, "guard", StringComparison.Ordinal))
                return "guard";

            // A live frame is its own kind before anything else: it carries no
            // intended pose, so a held channel on a captured frame is still a
            // captured frame, not a refused test pose.
            if (left == null || right == null)
                return "live";

            // A channel the solver kept from the previous frame has no solution to
            // compare. It gets its own kind so a refused pose is never mistaken for
            // a documented gate: "held" is the solver's own decision, and the count
            // is the number of poses it declined.
            if (held)
                return "held";

            bool gated = false;
            for (int side = 0; side < 2; side++)
            {
                float[] a = side == 0 ? left : right;
                if (a[3] < 30f || a[3] > 170f)
                    gated = true;
                if (Math.Abs(a[1]) >= 85f)
                    gated = true;
            }
            if (gated)
                return "guard";

            bool banded = Math.Abs(left[5]) >= 80f || Math.Abs(left[6]) >= 80f ||
                          Math.Abs(right[5]) >= 80f || Math.Abs(right[6]) >= 80f;
            if (banded)
                return "band";

            if (!string.IsNullOrEmpty(kindHint))
                return kindHint;
            return "ideal";
        }

        /// <summary>True when the solver kept a previous value on any arm channel.</summary>
        private static bool Held(IkResult result)
        {
            int[] left = ArmChannels.Left;
            int[] right = ArmChannels.Right;
            for (int i = 0; i < left.Length; i++)
            {
                if (!result.SolvedChannels[left[i]] || !result.SolvedChannels[right[i]])
                    return true;
            }
            return false;
        }

    }

    /// <summary>
    /// The final build's producer: every tenth solved frame becomes one "live" row,
    /// measured by the same probe the synthetic suite uses. A real body carries no
    /// intended pose, so the row has no expected angles and the analyser scores only
    /// the loaded-model-versus-compiled-modules leg on it. Nothing here reads or
    /// changes the angles the frame pipeline already solved.
    /// </summary>
    internal static class DiagnosticsCapture
    {
        /// <summary>One row per this many solved frames, about three per second.</summary>
        public const int Every = 10;

        private static StreamWriter _writer;
        private static string _filePath;
        private static int _seen;
        private static int _rows;
        private static int _budget;
        private static DateTime _deadline;
        private static DateTime _started;
        private static int _seconds;
        private static bool _compareModel;

        /// <summary>
        /// Raised when the recorder closes itself, on whichever thread filled the
        /// last row. The subscriber marshals: the GUI analysis is a UI action.
        /// </summary>
        public static event EventHandler Completed;

        public static bool Armed
        {
            get { return _writer != null; }
        }

        public static string FilePath
        {
            get { return _filePath; }
        }

        public static int Rows
        {
            get { return _rows; }
        }

        /// <summary>One line for the tab's status pane.</summary>
        public static string Summary
        {
            get
            {
                if (_writer == null)
                    return _filePath == null ? "no capture" : "captured " + _rows + " row(s)";
                return "capturing " + _rows + "/" + _budget + " into " +
                       System.IO.Path.GetFileName(_filePath);
            }
        }

        /// <summary>
        /// Arms the recorder and returns the file it will write. The frame budget is
        /// derived from the 30 Hz sensor, so "capture 10" means about ten seconds of
        /// real frames rather than a count that changes with the display rate.
        /// </summary>
        public static string Start(int seconds, bool compareModel)
        {
            if (_writer != null)
                return "capture: already running (" + Summary + ")";
            if (seconds < 1)
                seconds = 1;
            if (seconds > 120)
                seconds = 120;

            string folder = System.IO.Path.Combine(AppPaths.DataFolder, "test", "verify");
            try
            {
                Directory.CreateDirectory(folder);
            }
            catch (Exception ex)
            {
                return "capture: cannot create " + folder + ": " + ex.Message;
            }

            _filePath = System.IO.Path.Combine(
                folder, "live-" + DateTime.Now.ToString("yyyyMMdd_HHmmss",
                    CultureInfo.InvariantCulture) + ".csv");
            try
            {
                _writer = new StreamWriter(new FileStream(_filePath, FileMode.Create,
                                                          FileAccess.Write, FileShare.Read));
                DiagnosticsCsv.WriteHeader(_writer);
                _writer.Flush();
            }
            catch (Exception ex)
            {
                _writer = null;
                return "capture: cannot write " + _filePath + ": " + ex.Message;
            }

            _seen = 0;
            _rows = 0;
            _budget = Math.Max(1, seconds * 30 / Every);
            // The row budget is a frame count, so a session with nobody in front of
            // the sensor would never reach it. The wall clock ends it instead, and it
            // is exactly the length the button asked for: a 10 second capture records
            // ten seconds of body values and then closes itself.
            _started = DateTime.UtcNow;
            _seconds = seconds;
            _deadline = _started.AddSeconds(seconds);
            _compareModel = compareModel;
            return "capture -> " + _filePath + " (" +
                   seconds.ToString(CultureInfo.InvariantCulture) + " s of body values)";
        }

        /// <summary>
        /// Called once per solved frame from the tracking pipeline. Cheap when it is
        /// not armed: one null test. When it is armed, only every tenth frame pays for
        /// the measurement, and the solved result is reused rather than solved again.
        /// </summary>
        public static void Frame(IkSolver solver, ScopeProfile profile, MainJoints current,
                                 IkResult solved)
        {
            if (_writer == null || current == null || solved == null)
                return;

            _seen++;
            if (_seen % Every != 0)
                return;

            try
            {
                Vector3[] joints = DiagnosticsCsv.Points(current);
                string name = DateTime.Now.ToString("HH:mm:ss.fff", CultureInfo.InvariantCulture);
                DiagnosticsOutcome outcome = DiagnosticsProbe.Measure(
                    solver, profile, current, joints, name, _rows, "live", 0f,
                    null, null, null, null, _compareModel, solved);
                DiagnosticsCsv.WriteRow(_writer, outcome.Row);
                _rows++;
            }
            catch (Exception)
            {
                // A measurement that throws must never take the tracking loop with
                // it: the arm is being commanded from the same frame.
                Stop();
                return;
            }

            if (_rows >= _budget)
                Stop();
        }

        /// <summary>Seconds the running capture has left; 0 when it is not running.</summary>
        public static int SecondsLeft
        {
            get
            {
                if (_writer == null)
                    return 0;
                double left = (_deadline - DateTime.UtcNow).TotalSeconds;
                return left <= 0.0 ? 0 : (int)Math.Ceiling(left);
            }
        }

        /// <summary>The wall-clock length the running capture was given.</summary>
        public static int TargetSeconds
        {
            get { return _seconds; }
        }

        /// <summary>
        /// Called from the UI tick: closes a capture that has run past its wall-clock
        /// budget. Returns true when it closed one, so the caller can score it.
        /// </summary>
        public static bool Tick()
        {
            if (_writer == null)
                return false;
            if (DateTime.UtcNow < _deadline)
                return false;
            Stop();
            return true;
        }

        /// <summary>Closes the file. Safe to call when it is not running.</summary>
        public static string Stop()
        {
            if (_writer == null)
            {
                if (_filePath == null || _rows == 0)
                    return "capture: nothing recorded";
                return "capture: " + _rows + " row(s) in " + _filePath;
            }
            try
            {
                _writer.Flush();
                _writer.Dispose();
            }
            catch (Exception)
            {
            }
            _writer = null;

            string answer;
            _seconds = 0;
            if (_rows == 0)
            {
                // An empty CSV is not a recording: it would fail every later analyse
                // that reads the folder, so a capture that saw no body leaves nothing.
                try
                {
                    System.IO.File.Delete(_filePath);
                }
                catch (Exception)
                {
                }
                answer = "capture: nothing recorded - nobody in front of the sensor";
            }
            else
            {
                answer = "capture -> " + _filePath + " (" + _rows + " rows)";
            }

            EventHandler handler = Completed;
            if (handler != null)
                handler(null, EventArgs.Empty);
            return answer;
        }
    }
}
