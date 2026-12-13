// System: S4 Kinect Sensing & Body Model - placeholder pose files.
#if DEMO_PLACEHOLDER
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Numerics;
using System.Text;

namespace robotics_control
{
    /// <summary>Which pipeline a stored placeholder pose feeds.</summary>
    internal enum PlaceholderPoseKind
    {
        /// <summary>Joint angles in, body out, angles straight to the servo map.</summary>
        Forward = 0,

        /// <summary>Joint coordinates in, the ordinary IkSolver path out.</summary>
        Inverse = 1,

        /// <summary>
        /// Every channel at its own Servo neutral angle. Not a joint pose: the
        /// neutral belongs to the servo, so the angles behind it are whatever
        /// remaps onto each channel's neutral degree.
        /// </summary>
        ServoNeutral = 2
    }

    /// <summary>
    /// One entry in the placeholder's pose list. It is one of three things: one of
    /// the two built-in poses (the rest pose and the arms-forward pose), the
    /// built-in angle sweep, or a file.
    ///
    /// A forward-kinematics pose carries the seven joint angles of each arm and
    /// the nine link lengths of the rig; the placeholder builds the body from
    /// them with the same chain the sweep uses, and the form sends those angles
    /// to the servo map without asking IkSolver. An inverse-kinematics pose
    /// carries the sixteen joint coordinates and is only a body: the ordinary
    /// solver path runs off it.
    /// </summary>
    internal sealed class PlaceholderPose
    {
        public PlaceholderPoseKind Kind;
        public string Name;
        public string FileName;
        public string Path;
        public bool IsSweep;
        public bool IsNoisySweep;
        public string Error;
        public string[] Warnings;

        /// <summary>The free-form note line, carried through an edit-and-save.</summary>
        public string Note;

        /// <summary>Seven joint angles per side, degrees: p, y, r, ep, er, wp, wy.</summary>
        public float[] Left = new float[PlaceholderPoseFormat.AngleCount];
        public float[] Right = new float[PlaceholderPoseFormat.AngleCount];

        /// <summary>Nine link lengths in metres.</summary>
        public float[] Lengths = PlaceholderPoseFormat.DefaultLengths();

        /// <summary>
        /// Three neck angles in degrees, yaw then pitch then roll. A forward pose
        /// carries them and the head joint is built from them; an inverse pose
        /// leaves them zero because its head coordinates already say where the
        /// head is.
        /// </summary>
        public float[] Neck = new float[PlaceholderPoseFormat.NeckCount];

        /// <summary>Sixteen joint positions in metres. Inverse poses only.</summary>
        public Vector3[] Joints;

        public bool Loaded
        {
            get { return Error == null; }
        }

        /// <summary>True when the entry animates the body by itself.</summary>
        public bool IsAnimation
        {
            get { return IsSweep; }
        }

        /// <summary>The short form that names the pipeline in the header line.</summary>
        public string Tag
        {
            get
            {
                if (Kind == PlaceholderPoseKind.Forward)
                    return "FK";
                if (Kind == PlaceholderPoseKind.Inverse)
                    return "IK";
                return "neutral";
            }
        }

        /// <summary>The two lists show the entry name and nothing else.</summary>
        public override string ToString()
        {
            return Name ?? string.Empty;
        }
    }

    /// <summary>
    /// The pose file format, shared by both folders. A file is plain text,
    /// one <c>key = value</c> per line, <c>#</c> or <c>;</c> starts a comment.
    /// Angles are degrees, every length and coordinate is metres. Keys are
    /// matched case-insensitively, so a hand-edited file needs no exact casing.
    /// </summary>
    internal static class PlaceholderPoseFormat
    {
        public const int AngleCount = 7;
        public const int LengthCount = 9;
        public const int JointCount = 16;
        public const int NeckCount = 3;

        /// <summary>The three neck keys a forward pose may add. Optional.</summary>
        public static readonly string[] NeckKeys = new string[]
        {
            "neck_yaw", "neck_pitch", "neck_roll"
        };

        public static readonly string[] NeckLabels = new string[]
        {
            "neck yaw", "neck pitch", "neck roll"
        };

        /// <summary>Joint angle order inside one arm, the order the parts use.</summary>
        public static readonly string[] AngleKeys = new string[]
        {
            "shoulder_pitch", "shoulder_yaw", "shoulder_roll",
            "elbow_pitch", "elbow_roll", "wrist_pitch", "wrist_yaw"
        };

        public static readonly string[] AngleLabels = new string[]
        {
            "shoulder pitch", "shoulder yaw", "shoulder roll",
            "elbow pitch", "elbow roll", "wrist pitch", "wrist yaw"
        };

        /// <summary>
        /// Channel order is fixed and shared with the Arduino (AGENTS.md section 9):
        /// per part pitch, then yaw, then roll.
        /// </summary>
        // Physical-layout order: right arm first, then left.
        public static readonly int[] LeftChannels = ArmChannels.Left;
        public static readonly int[] RightChannels = ArmChannels.Right;

        // One name list for the pose files and the diagnostic CSV.
        public static readonly string[] LengthKeys = DiagnosticsCsv.LengthNames;

        public static readonly string[] LengthLabels = new string[]
        {
            "torso", "shoulder line", "upper arm", "lower arm", "wrist-hand",
            "hand tip", "hand thumb", "shoulder-neck", "neck-head"
        };

        // Indices into Lengths, so the builder reads a name and not a magic number.
        public const int Torso = 0;
        public const int ShoulderLine = 1;
        public const int UpperArm = 2;
        public const int LowerArm = 3;
        public const int WristHand = 4;
        public const int HandTip = 5;
        public const int HandThumb = 6;
        public const int ShoulderNeck = 7;
        public const int NeckHead = 8;

        /// <summary>
        /// The canonical body the sweep and tools\math\ideal_poses.py share:
        /// spine shoulder at the origin, spine mid 0.20 m below it, shoulders
        /// 0.36 m apart, links 0.28 / 0.26 / 0.09 m.
        /// </summary>
        public static float[] DefaultLengths()
        {
            return new float[]
            {
                0.20f, 0.36f, 0.28f, 0.26f, 0.09f, 0.07f, 0.05f, 0.07f, 0.14f
            };
        }

        /// <summary>
        /// The built-in `neutral` pose, and the launch selection. Neutral is the
        /// servo's neutral, not the joint's zero: every channel is asked for its own
        /// `Servo neutral angle`, the same degree the E-STOP and the once-per-launch
        /// frame ask for. It is not a file, so deleting a folder cannot remove it.
        /// </summary>
        public static PlaceholderPose Neutral()
        {
            PlaceholderPose pose = new PlaceholderPose();
            pose.Kind = PlaceholderPoseKind.ServoNeutral;
            pose.Name = "neutral";
            pose.FileName = null;
            pose.Path = null;
            RefreshNeutral(pose);
            return pose;
        }

        /// <summary>
        /// The built-in `arms-forward` pose: every joint angle zero, which is the
        /// joint's own zero - arms level, straight ahead, straight elbows. This is
        /// the pose that used to be called neutral.
        /// </summary>
        public static PlaceholderPose ArmsForward()
        {
            PlaceholderPose pose = new PlaceholderPose();
            pose.Kind = PlaceholderPoseKind.Forward;
            pose.Name = "arms-forward";
            pose.FileName = null;
            pose.Path = null;
            return pose;
        }

        /// <summary>
        /// The joint angle whose remap lands on a given servo degree. Neutral is a
        /// servo command, so it is expressed as the angle that remaps onto each
        /// channel's Servo neutral angle; the ordinary pipeline then remaps it back
        /// and the channel holds exactly that degree. One conversion still owns the
        /// angle-to-servo rule - this is its inverse, used only to name a servo
        /// degree in joint space.
        /// </summary>
        public static float AngleForServo(ServoConfig c, float servoDegrees)
        {
            if (c == null)
                return 0f;
            float span = c.RemapMax - c.RemapMin;
            if (Math.Abs(span) < 1e-3f)
                return 0f;
            return c.RemapMin + servoDegrees / RobotConfig.ServoTravel * span;
        }

        /// <summary>
        /// Re-reads every channel's Servo neutral angle, so the entry follows a
        /// changed servo config instead of remembering the launch values.
        /// </summary>
        public static void RefreshNeutral(PlaceholderPose pose)
        {
            if (pose == null)
                return;

            for (int i = 0; i < AngleCount; i++)
            {
                ServoConfig left = RobotConfig.Servos[LeftChannels[i]];
                ServoConfig right = RobotConfig.Servos[RightChannels[i]];
                pose.Left[i] = AngleForServo(left, left.NeutralDeg);
                pose.Right[i] = AngleForServo(right, right.NeutralDeg);
            }
        }

        /// <summary>
        /// The built-in angle sweep, listed in the forward-kinematics section
        /// because that is what it is: joint angles walked through the forward
        /// chain. The ideal sweep moves one joint at a time; the noisy one adds
        /// 3 mm of joint noise for the estimator path.
        /// </summary>
        public static PlaceholderPose Sweep(bool noisy)
        {
            PlaceholderPose pose = new PlaceholderPose();
            pose.Kind = PlaceholderPoseKind.Forward;
            pose.Name = noisy ? "sweep noise" : "sweep ideal";
            pose.FileName = null;
            pose.Path = null;
            pose.IsSweep = true;
            pose.IsNoisySweep = noisy;
            return pose;
        }

        /// <summary>Filename without its extension; that stem is the pose name.</summary>
        public static string Stem(string fileName)
        {
            if (string.IsNullOrEmpty(fileName))
                return string.Empty;
            int dot = fileName.LastIndexOf('.');
            return dot > 0 ? fileName.Substring(0, dot) : fileName;
        }

        /// <summary>
        /// Reads one pose file. A forward pose defaults anything the file omits,
        /// because zero is a meaningful angle; an inverse pose has no such
        /// default and must carry all sixteen joints.
        /// </summary>
        public static PlaceholderPose Load(PlaceholderPoseKind kind, string path, string fileName)
        {
            PlaceholderPose pose = new PlaceholderPose();
            pose.Kind = kind;
            pose.Name = Stem(fileName);
            pose.FileName = fileName;
            pose.Path = path;

            Dictionary<string, float> values;
            string note;
            string error;
            if (!ReadValues(path, out values, out note, out error))
            {
                pose.Error = error;
                return pose;
            }
            pose.Note = note;

            List<string> warnings = new List<string>();
            CollectUnknownKeys(values, warnings);

            if (kind == PlaceholderPoseKind.Forward)
                LoadForward(pose, values, warnings);
            else
                LoadInverse(pose, values, warnings);

            pose.Warnings = warnings.ToArray();
            return pose;
        }

        private static void LoadForward(PlaceholderPose pose, Dictionary<string, float> values,
                                        List<string> warnings)
        {
            int missing = 0;
            for (int i = 0; i < LengthCount; i++)
            {
                float value;
                if (values.TryGetValue(LengthKeys[i], out value))
                {
                    if (value <= 0f)
                    {
                        warnings.Add(LengthKeys[i] + " is not positive - default used");
                        missing++;
                        continue;
                    }
                    pose.Lengths[i] = value;
                }
                else
                {
                    missing++;
                }
            }

            for (int i = 0; i < AngleCount; i++)
            {
                float value;
                if (values.TryGetValue("left_" + AngleKeys[i], out value))
                    pose.Left[i] = value;
                else
                    missing++;

                if (values.TryGetValue("right_" + AngleKeys[i], out value))
                    pose.Right[i] = value;
                else
                    missing++;
            }

            // Neck keys are optional. A file written before the neck was a pose
            // channel loads with the head straight up, unchanged.
            for (int i = 0; i < NeckCount; i++)
            {
                float value;
                if (values.TryGetValue(NeckKeys[i], out value))
                    pose.Neck[i] = value;
            }

            if (missing > 0)
                warnings.Add(missing.ToString(CultureInfo.InvariantCulture) +
                             " keys not in the file - neutral value used");
        }

        private static void LoadInverse(PlaceholderPose pose, Dictionary<string, float> values,
                                        List<string> warnings)
        {
            string[] names = PlaceholderSweep.JointNames;
            Vector3[] joints = new Vector3[JointCount];
            List<string> missing = new List<string>();

            for (int i = 0; i < JointCount; i++)
            {
                float x, y, z;
                bool hasX = values.TryGetValue(names[i] + "_x", out x);
                bool hasY = values.TryGetValue(names[i] + "_y", out y);
                bool hasZ = values.TryGetValue(names[i] + "_z", out z);
                if (!hasX || !hasY || !hasZ)
                {
                    missing.Add(names[i]);
                    continue;
                }

                joints[i] = new Vector3(x, y, z);
            }

            if (missing.Count > 0)
            {
                // The solver needs every joint: a partial body is what stage 1
                // builds, not what a coordinate file promises.
                pose.Error = "missing coordinates for " + string.Join(", ", missing.ToArray());
                return;
            }

            // A zero-length bone would make the torso frame degenerate and every
            // angle built on it meaningless.
            for (int i = 0; i < JointCount - 1; i++)
            {
                if ((joints[i] - joints[i + 1]).LengthSquared() > 1e-8f)
                    continue;
                warnings.Add(names[i] + " and " + names[i + 1] + " coincide");
            }

            pose.Joints = joints;
        }

        private static void CollectUnknownKeys(Dictionary<string, float> values, List<string> warnings)
        {
            List<string> unknown = new List<string>();
            foreach (KeyValuePair<string, float> pair in values)
            {
                string key = pair.Key;
                if (!IsKnownKey(key))
                    unknown.Add(key);
            }

            if (unknown.Count == 0)
                return;

            unknown.Sort(StringComparer.OrdinalIgnoreCase);
            const int shown = 6;
            StringBuilder line = new StringBuilder();
            line.Append("ignored key");
            line.Append(unknown.Count == 1 ? " " : "s ");
            for (int i = 0; i < unknown.Count && i < shown; i++)
            {
                if (i > 0)
                    line.Append(", ");
                line.Append(unknown[i]);
            }
            if (unknown.Count > shown)
                line.Append(", +").Append((unknown.Count - shown).ToString(CultureInfo.InvariantCulture));
            warnings.Add(line.ToString());
        }

        private static bool IsKnownKey(string key)
        {
            for (int i = 0; i < LengthKeys.Length; i++)
            {
                if (string.Equals(key, LengthKeys[i], StringComparison.OrdinalIgnoreCase))
                    return true;
            }

            for (int i = 0; i < AngleKeys.Length; i++)
            {
                if (string.Equals(key, "left_" + AngleKeys[i], StringComparison.OrdinalIgnoreCase) ||
                    string.Equals(key, "right_" + AngleKeys[i], StringComparison.OrdinalIgnoreCase))
                    return true;
            }

            string[] names = PlaceholderSweep.JointNames;
            for (int i = 0; i < names.Length; i++)
            {
                if (string.Equals(key, names[i] + "_x", StringComparison.OrdinalIgnoreCase) ||
                    string.Equals(key, names[i] + "_y", StringComparison.OrdinalIgnoreCase) ||
                    string.Equals(key, names[i] + "_z", StringComparison.OrdinalIgnoreCase))
                    return true;
            }

            for (int i = 0; i < NeckKeys.Length; i++)
            {
                if (string.Equals(key, NeckKeys[i], StringComparison.OrdinalIgnoreCase))
                    return true;
            }

            // Free-form annotations the operator may keep beside a pose.
            return string.Equals(key, "kind", StringComparison.OrdinalIgnoreCase) ||
                   string.Equals(key, "note", StringComparison.OrdinalIgnoreCase);
        }

        /// <summary>
        /// Parses <c>key = value</c> lines. Returns false with a one-line reason
        /// on the first malformed line, so a typo names its own row instead of
        /// silently defaulting.
        /// </summary>
        public static bool ReadValues(string path, out Dictionary<string, float> values,
                                      out string note, out string error)
        {
            values = new Dictionary<string, float>(StringComparer.OrdinalIgnoreCase);
            note = null;
            error = null;

            string[] lines;
            try
            {
                lines = File.ReadAllLines(path);
            }
            catch (Exception ex)
            {
                error = ex.Message;
                return false;
            }

            for (int i = 0; i < lines.Length; i++)
            {
                string line = lines[i];
                int comment = line.IndexOf('#');
                if (comment >= 0)
                    line = line.Substring(0, comment);
                int semicolon = line.IndexOf(';');
                if (semicolon >= 0)
                    line = line.Substring(0, semicolon);
                line = line.Trim();
                if (line.Length == 0)
                    continue;

                int equals = line.IndexOf('=');
                if (equals <= 0)
                {
                    error = "line " + (i + 1).ToString(CultureInfo.InvariantCulture) +
                            ": expected key = value";
                    return false;
                }

                string key = line.Substring(0, equals).Trim().ToLowerInvariant();
                string text = line.Substring(equals + 1).Trim();

                // A note is text, not a number, so it is kept but not parsed.
                if (key == "note")
                {
                    note = text;
                    continue;
                }
                if (key == "kind")
                {
                    values[key] = 0f;
                    continue;
                }

                float value;
                if (!float.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out value))
                {
                    error = "line " + (i + 1).ToString(CultureInfo.InvariantCulture) +
                            ": '" + text + "' is not a number";
                    return false;
                }

                values[key] = value;
            }

            return true;
        }

        // ------------------------------------------------------------------
        // Text output. The detail panel and the seeded pose files both come
        // from here, so the file an operator edits and the panel that reads it
        // back can never describe the pose differently.
        // ------------------------------------------------------------------

        /// <summary>The full text of a forward pose, used as the editable template.</summary>
        public static string WriteForward(float[] left, float[] right, float[] neck,
                                          float[] lengths, string note)
        {
            StringBuilder text = new StringBuilder();
            text.AppendLine("# Placeholder forward-kinematics pose.");
            text.AppendLine("#");
            text.AppendLine("# Angles are degrees, lengths are metres. The placeholder builds the");
            text.AppendLine("# body straight from these numbers, so the Body values cards show the");
            text.AppendLine("# coordinates this pose produces. The angles go to remap -> saturation");
            text.AppendLine("# -> soft clamp -> servo without running IkSolver.");
            text.AppendLine("#");
            text.AppendLine("# Copy this file to make another pose, then press Reload in the");
            text.AppendLine("# Placeholder Poses tab (or run `pose reload`). A key left out falls");
            text.AppendLine("# back to the neutral value.");
            if (!string.IsNullOrEmpty(note))
            {
                text.AppendLine("#");
                text.Append("note = ");
                text.AppendLine(note);
            }
            text.AppendLine();
            AppendArm(text, "left", left);
            AppendArm(text, "right", right);
            AppendNeck(text, neck);
            text.AppendLine("# " + new string('-', 71));
            text.AppendLine("# link lengths, metres");
            text.AppendLine("# " + new string('-', 71));
            for (int i = 0; i < LengthCount; i++)
            {
                text.Append(Pad(LengthKeys[i], 15));
                text.Append("= ");
                text.AppendLine(Number(lengths[i]));
            }
            return text.ToString();
        }

        /// <summary>
        /// The neck block. Written for every new file, zero or not, so the three
        /// keys are discoverable; a file that leaves them out reads as zero.
        /// </summary>
        private static void AppendNeck(StringBuilder text, float[] neck)
        {
            text.AppendLine("# " + new string('-', 71));
            text.AppendLine("# neck, degrees (yaw, pitch, roll) - optional, zero when absent");
            text.AppendLine("# " + new string('-', 71));
            for (int i = 0; i < NeckCount; i++)
            {
                float value = neck != null && i < neck.Length ? neck[i] : 0f;
                text.Append(Pad(NeckKeys[i], 24));
                text.Append("= ");
                text.AppendLine(Number(value));
            }
            text.AppendLine();
        }

        private static void AppendArm(StringBuilder text, string side, float[] angles)
        {
            text.AppendLine("# " + new string('-', 71));
            text.AppendLine("# " + side + " arm");
            text.AppendLine("# " + new string('-', 71));
            for (int i = 0; i < AngleCount; i++)
            {
                text.Append(Pad(side + "_" + AngleKeys[i], 24));
                text.Append("= ");
                text.AppendLine(Number(angles[i]));
            }
            text.AppendLine();
        }

        /// <summary>The full text of an inverse pose: sixteen joint coordinates.</summary>
        public static string WriteInverse(Vector3[] joints, string note)
        {
            string[] names = PlaceholderSweep.JointNames;
            StringBuilder text = new StringBuilder();
            text.AppendLine("# Placeholder inverse-kinematics pose.");
            text.AppendLine("#");
            text.AppendLine("# Joint coordinates in metres, camera space, exactly the frame stage 1");
            text.AppendLine("# hands the solver. These positions are only a body: the ordinary");
            text.AppendLine("# IkSolver path runs on them, then remap -> saturation -> soft clamp ->");
            text.AppendLine("# servo.");
            text.AppendLine("#");
            text.AppendLine("# All sixteen joints are required. Copy this file to make another pose,");
            text.AppendLine("# then press Reload in the Placeholder Poses tab (or run `pose reload`).");
            if (!string.IsNullOrEmpty(note))
            {
                text.AppendLine("#");
                text.Append("note = ");
                text.AppendLine(note);
            }
            text.AppendLine();
            for (int i = 0; i < JointCount; i++)
            {
                text.AppendLine("# " + names[i].Replace('_', ' '));
                text.Append(Pad(names[i] + "_x", 18)).Append("= ").AppendLine(Number(joints[i].X));
                text.Append(Pad(names[i] + "_y", 18)).Append("= ").AppendLine(Number(joints[i].Y));
                text.Append(Pad(names[i] + "_z", 18)).Append("= ").AppendLine(Number(joints[i].Z));
            }
            return text.ToString();
        }

        /// <summary>
        /// Anything the reader had to work around (an ignored key, a key left out,
        /// a zero-length bone), as one line for the editor's status bar. Null when
        /// the file was clean.
        /// </summary>
        public static string WarningText(PlaceholderPose pose)
        {
            if (pose == null || pose.Warnings == null || pose.Warnings.Length == 0)
                return null;
            return string.Join("; ", pose.Warnings);
        }

        private static string Pad(string text, int width)
        {
            return text.Length >= width ? text : text + new string(' ', width - text.Length);
        }

        private static string Number(float value)
        {
            return value.ToString("0.###", CultureInfo.InvariantCulture);
        }
    }

    /// <summary>
    /// The two pose folders beside the placeholder EXE. The EXE scans them at
    /// launch and on request; a new file appears in the list without a rebuild.
    /// An empty folder is seeded with the preconfigured poses, never overwritten
    /// afterwards, so a local edit survives every later scan.
    /// </summary>
    internal sealed class PlaceholderPoseLibrary
    {
        public const string ForwardFolderName = "forward-kinematics-pose";
        public const string InverseFolderName = "inverse-kinematics-poses";

        /// <summary>
        /// The preconfigured set. Forward files are written from these angles;
        /// the matching inverse files are written from the body those angles
        /// produce, so a pair describes the same pose in both pipelines.
        /// </summary>
        private sealed class Seed
        {
            public string File;
            public float[] Left;
            public float[] Right;
            public float[] Neck;
            public string Note;
            public bool InverseOnly;

            public Seed(string file, float[] left, float[] right, float[] neck,
                        string note, bool inverseOnly)
            {
                File = file;
                Left = left;
                Right = right;
                Neck = neck;
                Note = note;
                InverseOnly = inverseOnly;
            }
        }

        /// <summary>
        /// The preconfigured set, read from the shared pose registry so the seed
        /// files, the verification rows and the sweep parameters describe one
        /// matrix instead of three hand-kept lists. Only a missing file is ever
        /// written; an existing one is operator state and is left alone.
        /// </summary>
        private static Seed[] BuildSeeds()
        {
            KinematicsPose[] poses = KinematicsCases.Static;
            Seed[] seeds = new Seed[poses.Length];
            for (int i = 0; i < poses.Length; i++)
            {
                KinematicsPose pose = poses[i];
                seeds[i] = new Seed(pose.Name, pose.Left, pose.Right, pose.Neck,
                                    pose.Note, pose.InverseOnly);
            }
            return seeds;
        }

        private static readonly Seed[] Seeds = BuildSeeds();

        private readonly string _baseFolder;
        private readonly List<PlaceholderPose> _forward = new List<PlaceholderPose>();
        private readonly List<PlaceholderPose> _inverse = new List<PlaceholderPose>();

        public PlaceholderPoseLibrary(string baseFolder)
        {
            _baseFolder = baseFolder;
            Neutral = PlaceholderPoseFormat.Neutral();
            ArmsForward = PlaceholderPoseFormat.ArmsForward();
            IdealSweep = PlaceholderPoseFormat.Sweep(false);
            NoisySweep = PlaceholderPoseFormat.Sweep(true);
        }

        /// <summary>The rest pose, arms hanging down. The launch selection.</summary>
        public PlaceholderPose Neutral { get; private set; }

        /// <summary>The all-zero pose, arms level and straight ahead.</summary>
        public PlaceholderPose ArmsForward { get; private set; }

        public PlaceholderPose IdealSweep { get; private set; }
        public PlaceholderPose NoisySweep { get; private set; }

        public string BaseFolder
        {
            get { return _baseFolder; }
        }

        public string ForwardFolder
        {
            get { return Path.Combine(_baseFolder, ForwardFolderName); }
        }

        public string InverseFolder
        {
            get { return Path.Combine(_baseFolder, InverseFolderName); }
        }

        /// <summary>
        /// Forward entries, in list order: the rest pose (`neutral`) first, then
        /// the all-zero pose (`arms-forward`), then the files. The angle sweep is
        /// not an entry - it has its own button, because it is the only thing here
        /// that animates.
        /// </summary>
        public IList<PlaceholderPose> Forward
        {
            get { return _forward; }
        }

        public IList<PlaceholderPose> Inverse
        {
            get { return _inverse; }
        }

        /// <summary>How many files were rejected in the last scan.</summary>
        public int Rejected { get; private set; }

        /// <summary>
        /// Rescans both folders and returns a one-line summary for the terminal
        /// echo. The built-in entries survive a missing folder; they are not files.
        /// </summary>
        public string Scan()
        {
            _forward.Clear();
            _inverse.Clear();
            Rejected = 0;
            PlaceholderPoseFormat.RefreshNeutral(Neutral);
            _forward.Add(Neutral);
            _forward.Add(ArmsForward);

            try
            {
                if (EnsureFolder(ForwardFolder))
                    SeedFolder(ForwardFolder, PlaceholderPoseKind.Forward);
                if (EnsureFolder(InverseFolder))
                    SeedFolder(InverseFolder, PlaceholderPoseKind.Inverse);
            }
            catch (Exception)
            {
                // A read-only or missing output folder must not stop the build
                // from showing the built-in entries.
            }

            LoadFolder(ForwardFolder, PlaceholderPoseKind.Forward, _forward);
            LoadFolder(InverseFolder, PlaceholderPoseKind.Inverse, _inverse);

            StringBuilder summary = new StringBuilder();
            summary.Append("poses: ")
                   .Append((_forward.Count - 2).ToString(CultureInfo.InvariantCulture)).Append(" FK, ")
                   .Append(_inverse.Count.ToString(CultureInfo.InvariantCulture)).Append(" IK");
            if (Rejected > 0)
            {
                summary.Append(", ")
                       .Append(Rejected.ToString(CultureInfo.InvariantCulture))
                       .Append(" rejected");
            }
            return summary.ToString();
        }

        /// <summary>Finds a forward entry by name; the built-in entries included.</summary>
        public PlaceholderPose FindForward(string name)
        {
            return Find(_forward, name);
        }

        public PlaceholderPose FindInverse(string name)
        {
            return Find(_inverse, name);
        }

        private static PlaceholderPose Find(IList<PlaceholderPose> poses, string name)
        {
            if (poses == null || string.IsNullOrEmpty(name))
                return null;
            for (int i = 0; i < poses.Count; i++)
            {
                if (string.Equals(poses[i].Name, name, StringComparison.OrdinalIgnoreCase))
                    return poses[i];
            }
            return null;
        }

        private void LoadFolder(string folder, PlaceholderPoseKind kind, List<PlaceholderPose> into)
        {
            string[] files;
            try
            {
                if (!Directory.Exists(folder))
                    return;
                files = Directory.GetFiles(folder);
            }
            catch (Exception)
            {
                return;
            }

            Array.Sort(files, StringComparer.OrdinalIgnoreCase);
            for (int i = 0; i < files.Length; i++)
            {
                string extension = Path.GetExtension(files[i]);
                if (!string.Equals(extension, ".pose", StringComparison.OrdinalIgnoreCase) &&
                    !string.Equals(extension, ".txt", StringComparison.OrdinalIgnoreCase))
                    continue;

                PlaceholderPose pose = PlaceholderPoseFormat.Load(
                    kind, files[i], Path.GetFileName(files[i]));
                if (!pose.Loaded)
                    Rejected++;
                into.Add(pose);
            }
        }

        /// <summary>True when this call created the folder.</summary>
        private static bool EnsureFolder(string folder)
        {
            if (Directory.Exists(folder))
                return false;
            Directory.CreateDirectory(folder);
            return true;
        }

        /// <summary>
        /// Writes the preconfigured set once, when the folder is created. An
        /// existing file is left alone, so a scan never overwrites an edit.
        /// </summary>
        private int SeedFolder(string folder, PlaceholderPoseKind kind)
        {
            float[] lengths = PlaceholderPoseFormat.DefaultLengths();
            int written = 0;
            for (int i = 0; i < Seeds.Length; i++)
            {
                Seed seed = Seeds[i];
                string path = Path.Combine(folder, seed.File + ".pose");
                if (File.Exists(path))
                    continue;

                string text;
                if (kind == PlaceholderPoseKind.Forward)
                {
                    // A body no angle set can produce has no forward file.
                    if (seed.InverseOnly)
                        continue;
                    text = PlaceholderPoseFormat.WriteForward(seed.Left, seed.Right, seed.Neck,
                                                              lengths, seed.Note);
                }
                else
                {
                    // Built from the angle set rather than hand-typed, so the
                    // coordinates are exactly what the forward chain produces.
                    Vector3[] joints = PlaceholderSweep.BuildBody(seed.Left, seed.Right,
                                                                  seed.Neck, lengths);
                    if (seed.InverseOnly)
                    {
                        // The thumb folded onto the hand: the palm gate's own case.
                        joints[13] = joints[6];
                        joints[15] = joints[10];
                    }
                    text = PlaceholderPoseFormat.WriteInverse(joints, seed.Note);
                }

                File.WriteAllText(path, text, new UTF8Encoding(false));
                written++;
            }
            return written;
        }

        /// <summary>
        /// Writes every built-in pose that is not on disk yet and rescans. The
        /// six files the first revision shipped are already there, so this only
        /// adds what is new; nothing that exists is rewritten.
        /// </summary>
        public string SeedMissing()
        {
            int forward = 0;
            int inverse = 0;
            try
            {
                if (!Directory.Exists(ForwardFolder))
                    Directory.CreateDirectory(ForwardFolder);
                if (!Directory.Exists(InverseFolder))
                    Directory.CreateDirectory(InverseFolder);
            }
            catch (Exception ex)
            {
                return "pose seed: " + ex.Message;
            }

            forward = SeedFolder(ForwardFolder, PlaceholderPoseKind.Forward);
            inverse = SeedFolder(InverseFolder, PlaceholderPoseKind.Inverse);
            string scan = Scan();
            return "pose seed: " + forward.ToString(CultureInfo.InvariantCulture) + " FK, " +
                   inverse.ToString(CultureInfo.InvariantCulture) + " IK written - " + scan;
        }
    }
}
#endif
