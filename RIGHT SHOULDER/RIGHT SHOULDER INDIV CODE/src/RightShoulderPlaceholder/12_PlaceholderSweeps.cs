// System: S4 Kinect Sensing & Body Model - placeholder sweep parameter files.
#if DEMO_PLACEHOLDER
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using System.Xml;
using System.Xml.Serialization;

namespace robotics_control
{
    /// <summary>Base pose one sweep moves away from, in degrees.</summary>
    public sealed class SweepBaseFile
    {
        [XmlAttribute("p")] public float P { get; set; }
        [XmlAttribute("y")] public float Y { get; set; }
        [XmlAttribute("r")] public float R { get; set; }
        [XmlAttribute("ep")] public float Ep { get; set; }
        [XmlAttribute("er")] public float Er { get; set; }
        [XmlAttribute("wp")] public float Wp { get; set; }
        [XmlAttribute("wy")] public float Wy { get; set; }
        [XmlAttribute("neckYaw")] public float NeckYaw { get; set; }
        [XmlAttribute("neckPitch")] public float NeckPitch { get; set; }
        [XmlAttribute("neckRoll")] public float NeckRoll { get; set; }
    }

    /// <summary>
    /// One channel line: the joint, its two ends and the step. A zero step is a
    /// single sample at <see cref="From"/>.
    /// </summary>
    public sealed class SweepAxisFile
    {
        [XmlAttribute("joint")] public string Joint { get; set; }
        [XmlAttribute("from")] public float From { get; set; }
        [XmlAttribute("to")] public float To { get; set; }
        [XmlAttribute("step")] public float Step { get; set; }
    }

    /// <summary>
    /// The nine link lengths of one body, in metres. They are the pose file's
    /// own keys, so a sweep and a pose name the same bones.
    /// </summary>
    public sealed class SweepLengthsFile
    {
        [XmlAttribute("torso")] public float Torso { get; set; }
        [XmlAttribute("shoulder_line")] public float ShoulderLine { get; set; }
        [XmlAttribute("upper_arm")] public float UpperArm { get; set; }
        [XmlAttribute("lower_arm")] public float LowerArm { get; set; }
        [XmlAttribute("wrist_hand")] public float WristHand { get; set; }
        [XmlAttribute("hand_tip")] public float HandTip { get; set; }
        [XmlAttribute("hand_thumb")] public float HandThumb { get; set; }
        [XmlAttribute("shoulder_neck")] public float ShoulderNeck { get; set; }
        [XmlAttribute("neck_head")] public float NeckHead { get; set; }
    }

    /// <summary>
    /// One link-length axis. A non-zero <c>all</c> name scales every length by
    /// the value, which must leave every angle exactly where it was: the chain
    /// solves directions. A named link sets that one bone in metres, which moves
    /// the points and still must not move the angles.
    /// </summary>
    public sealed class SweepLengthAxisFile
    {
        [XmlAttribute("name")] public string Name { get; set; }
        [XmlAttribute("from")] public float From { get; set; }
        [XmlAttribute("to")] public float To { get; set; }
        [XmlAttribute("step")] public float Step { get; set; }
    }

    /// <summary>
    /// One saved sweep, in the same typed XML shape the servo profiles use:
    /// a versioned root, plain attributes and one array element per line. The
    /// file is the unit the operator saves, and the EXE enumerates whatever it
    /// reads back, so a parameter edit and a recorded CSV cannot disagree.
    ///
    /// Mode    lines   every axis swept alone over its own range, from Base
    ///         grid    the cross product of every axis
    ///         path    the built-in 28-waypoint demo route, sampled
    ///         legacy  the original 2488-row matrix, kept for old CSVs
    /// Target  fk      the body is angles in; the live view shows the angles
    ///         ik      the solver runs on the body; the live view shows the solve
    ///         both    both legs are scored and drawn
    /// Arms    both    left and right on the same number
    ///         left    only the left arm moves
    ///         right   only the right arm moves
    ///         mirror  wrist roll, pitch and yaw negated on the right arm
    /// </summary>
    [XmlRoot("SweepSpec")]
    public sealed class SweepSpecFile
    {
        public const int CurrentVersion = 1;
        public const int MaxCases = 60000;

        [XmlAttribute("version")] public int Version { get; set; }
        [XmlAttribute("savedAt")] public string SavedAt { get; set; }

        public string Mode { get; set; }
        public string Target { get; set; }
        public string Arms { get; set; }
        public float NoiseMm { get; set; }
        public int NoiseEvery { get; set; }
        public int Seed { get; set; }
        public float SegmentSeconds { get; set; }
        public int PathSamples { get; set; }

        public SweepBaseFile Base { get; set; }

        [XmlArray("Axes")]
        [XmlArrayItem("Axis")]
        public SweepAxisFile[] Axes { get; set; }

        /// <summary>The body's own link lengths; absent means the canonical nine.</summary>
        public SweepLengthsFile Lengths { get; set; }

        [XmlArray("LengthAxes")]
        [XmlArrayItem("LengthAxis")]
        public SweepLengthAxisFile[] LengthAxes { get; set; }

        /// <summary>The file stem; not part of the document.</summary>
        [XmlIgnore] public string Name { get; set; }

        /// <summary>Anything the loader had to repair, for the status line.</summary>
        [XmlIgnore] public string Warning { get; set; }

        public SweepSpecFile()
        {
            Mode = "lines";
            Target = "both";
            Arms = "both";
            SegmentSeconds = 3.5f;
            PathSamples = 28;
            Base = new SweepBaseFile();
            Axes = new SweepAxisFile[0];
            Lengths = new SweepLengthsFile();
            LengthAxes = new SweepLengthAxisFile[0];
        }

        /// <summary>
        /// Repairs a hand-edited file into something enumerable. Unknown names
        /// fall back rather than throw, and the repair is reported once so a
        /// typo is visible instead of silently producing a different matrix.
        /// </summary>
        public void Validate()
        {
            List<string> repairs = new List<string>();
            Mode = Canonical(Mode, "lines", new string[] { "lines", "grid", "path", "legacy" },
                             "mode", repairs);
            Target = Canonical(Target, "both", new string[] { "fk", "ik", "both" },
                               "target", repairs);
            Arms = Canonical(Arms, "both", new string[] { "both", "left", "right", "mirror" },
                             "arms", repairs);

            if (SegmentSeconds < 0.2f || SegmentSeconds > 60f)
            {
                SegmentSeconds = 3.5f;
                repairs.Add("segment seconds out of range");
            }
            if (NoiseMm < 0f || NoiseMm > 50f)
            {
                NoiseMm = 0f;
                repairs.Add("noise out of range");
            }
            if (NoiseEvery < 0)
            {
                NoiseEvery = 0;
                repairs.Add("noise every out of range");
            }
            if (PathSamples < 2 || PathSamples > 2000)
            {
                PathSamples = 28;
                repairs.Add("path samples out of range");
            }
            if (Base == null)
            {
                Base = new SweepBaseFile();
                repairs.Add("no base pose");
            }

            if (Lengths == null)
            {
                Lengths = new SweepLengthsFile();
                repairs.Add("no link lengths");
            }
            if (LengthAxes == null)
                LengthAxes = new SweepLengthAxisFile[0];

            List<SweepLengthAxisFile> keptLengths =
                new List<SweepLengthAxisFile>(LengthAxes.Length);
            for (int i = 0; i < LengthAxes.Length; i++)
            {
                SweepLengthAxisFile axis = LengthAxes[i];
                if (axis == null)
                    continue;
                if (SweepLengths.IndexOf(axis.Name) == SweepLengths.Unknown)
                {
                    repairs.Add("ignored length axis '" + (axis.Name ?? "?") + "'");
                    continue;
                }
                if (axis.Step < 0f)
                    axis.Step = -axis.Step;
                keptLengths.Add(axis);
            }
            LengthAxes = keptLengths.ToArray();

            if (Axes == null)
                Axes = new SweepAxisFile[0];

            List<SweepAxisFile> kept = new List<SweepAxisFile>(Axes.Length);
            for (int i = 0; i < Axes.Length; i++)
            {
                SweepAxisFile axis = Axes[i];
                if (axis == null)
                    continue;
                if (SweepJoints.IndexOf(axis.Joint) < 0)
                {
                    repairs.Add("ignored axis '" + (axis.Joint ?? "?") + "'");
                    continue;
                }
                if (axis.Step < 0f)
                    axis.Step = -axis.Step;
                kept.Add(axis);
            }
            Axes = kept.ToArray();

            Warning = repairs.Count == 0 ? null : string.Join("; ", repairs.ToArray());
        }

        private static string Canonical(string value, string fallback, string[] allowed,
                                        string label, List<string> repairs)
        {
            if (!string.IsNullOrEmpty(value))
            {
                for (int i = 0; i < allowed.Length; i++)
                {
                    if (string.Equals(value, allowed[i], StringComparison.OrdinalIgnoreCase))
                        return allowed[i];
                }
            }
            repairs.Add("unknown " + label + " '" + (value ?? "?") + "'");
            return fallback;
        }

        /// <summary>The list box shows the file name and its parameters.</summary>
        public override string ToString()
        {
            return Describe();
        }

        /// <summary>One line for the list box and the terminal.</summary>
        public string Describe()
        {
            return string.Format(CultureInfo.InvariantCulture,
                "{0,-18} {1,-6} {2,-3} {3} axes {4:0.#}s",
                Name ?? "(unnamed)", Mode ?? "?", Target ?? "?", Axes == null ? 0 : Axes.Length,
                SegmentSeconds);
        }
    }

    /// <summary>
    /// The joint names a sweep axis may carry: the seven arm channels, the three
    /// neck angles, and the pose-file spelling of the same channels.
    /// </summary>
    internal static class SweepJoints
    {
        public const int P = 0;
        public const int Y = 1;
        public const int R = 2;
        public const int Ep = 3;
        public const int Er = 4;
        public const int Wp = 5;
        public const int Wy = 6;
        public const int NeckYaw = 7;
        public const int NeckPitch = 8;
        public const int NeckRoll = 9;

        public const int Count = 10;

        public static readonly string[] Names = new string[]
        {
            "pitch", "yaw", "roll", "elbow", "elbow_roll",
            "wrist_pitch", "wrist_yaw", "neck_yaw", "neck_pitch", "neck_roll"
        };

        /// <summary>The pose-file spelling each axis accepts as well.</summary>
        public static readonly string[] Aliases = new string[]
        {
            "shoulder_pitch", "shoulder_yaw", "shoulder_roll", "elbow_pitch", "",
            "", "", "neck_yaw", "neck_pitch", "neck_roll"
        };

        public static int IndexOf(string joint)
        {
            if (string.IsNullOrEmpty(joint))
                return -1;
            for (int i = 0; i < Count; i++)
            {
                if (string.Equals(joint, Names[i], StringComparison.OrdinalIgnoreCase))
                    return i;
                if (Aliases[i].Length > 0 &&
                    string.Equals(joint, Aliases[i], StringComparison.OrdinalIgnoreCase))
                    return i;
            }
            return -1;
        }

        public static bool IsNeck(int index)
        {
            return index >= NeckYaw && index <= NeckRoll;
        }

        public static string Label(int index)
        {
            return index >= 0 && index < Count ? Names[index] : "?";
        }
    }

    /// <summary>
    /// The nine link lengths a body carries, in metres, under the pose file's own
    /// names. <c>all</c> is the scale-everything pseudo-link: it multiplies the
    /// canonical nine, and the angles must not move at all.
    /// </summary>
    internal static class SweepLengths
    {
        public const int Count = 9;

        /// <summary>Every length at once, as a multiplier.</summary>
        public const int All = -1;

        /// <summary>A name no length has.</summary>
        public const int Unknown = -2;

        public static readonly string[] Names = PlaceholderPoseFormat.LengthKeys;

        public static int IndexOf(string name)
        {
            if (string.IsNullOrEmpty(name) ||
                string.Equals(name, "all", StringComparison.OrdinalIgnoreCase))
                return All;
            for (int i = 0; i < Names.Length; i++)
            {
                if (string.Equals(name, Names[i], StringComparison.OrdinalIgnoreCase))
                    return i;
            }
            return Unknown;
        }

        /// <summary>The base nine, with a zero or negative entry falling back.</summary>
        public static float[] From(SweepLengthsFile file)
        {
            float[] canonical = PlaceholderPoseFormat.DefaultLengths();
            if (file == null)
                return canonical;

            float[] want = new float[Count];
            want[0] = file.Torso > 0f ? file.Torso : canonical[0];
            want[1] = file.ShoulderLine > 0f ? file.ShoulderLine : canonical[1];
            want[2] = file.UpperArm > 0f ? file.UpperArm : canonical[2];
            want[3] = file.LowerArm > 0f ? file.LowerArm : canonical[3];
            want[4] = file.WristHand > 0f ? file.WristHand : canonical[4];
            want[5] = file.HandTip > 0f ? file.HandTip : canonical[5];
            want[6] = file.HandThumb > 0f ? file.HandThumb : canonical[6];
            want[7] = file.ShoulderNeck > 0f ? file.ShoulderNeck : canonical[7];
            want[8] = file.NeckHead > 0f ? file.NeckHead : canonical[8];
            return want;
        }

        /// <summary>Applies one axis value to the nine, in place.</summary>
        public static void Apply(float[] lengths, SweepLengthAxisFile axis, float value)
        {
            if (lengths == null || axis == null)
                return;
            int index = IndexOf(axis.Name);
            if (index == All)
            {
                for (int i = 0; i < lengths.Length; i++)
                    lengths[i] *= value;
                return;
            }
            if (index >= 0 && index < lengths.Length && value > 0f)
                lengths[index] = value;
        }
    }

    /// <summary>
    /// The saved sweeps: one folder beside the placeholder EXE, the same
    /// library-and-save shape as the servo profiles. An empty folder is seeded
    /// with the built in set; a missing file is restored by SeedMissing and an
    /// existing file is never touched, because the folder is operator state.
    /// </summary>
    internal sealed class PlaceholderSweepLibrary
    {
        public const string FolderName = "sweep-spec";

        private readonly string _baseFolder;
        private readonly List<SweepSpecFile> _specs = new List<SweepSpecFile>();

        public PlaceholderSweepLibrary(string baseFolder)
        {
            _baseFolder = baseFolder;
        }

        public string Folder
        {
            get { return Path.Combine(_baseFolder, FolderName); }
        }

        public IList<SweepSpecFile> Specs
        {
            get { return _specs; }
        }

        public int Rejected { get; private set; }

        public SweepSpecFile Find(string name)
        {
            if (string.IsNullOrEmpty(name))
                return null;
            for (int i = 0; i < _specs.Count; i++)
            {
                if (string.Equals(_specs[i].Name, name, StringComparison.OrdinalIgnoreCase))
                    return _specs[i];
            }
            return null;
        }

        /// <summary>Rescans the folder, seeding it when it does not exist yet.</summary>
        public string Scan()
        {
            _specs.Clear();
            Rejected = 0;

            bool created = false;
            try
            {
                if (!Directory.Exists(Folder))
                {
                    Directory.CreateDirectory(Folder);
                    created = true;
                }
            }
            catch (Exception ex)
            {
                return "sweeps: " + ex.Message;
            }

            // An empty folder is seeded whether this call created it or not: the
            // folder is operator state, and only a folder with no spec at all is
            // treated as uninitialised. Same rule as the servo library.
            if (created || SafeFileCount() == 0)
                SeedMissing();

            string[] files;
            try
            {
                files = Directory.GetFiles(Folder, "*.xml");
            }
            catch (Exception ex)
            {
                return "sweeps: " + ex.Message;
            }

            Array.Sort(files, StringComparer.OrdinalIgnoreCase);
            for (int i = 0; i < files.Length; i++)
            {
                SweepSpecFile spec = Load(files[i]);
                if (spec == null)
                {
                    Rejected++;
                    continue;
                }
                _specs.Add(spec);
            }

            StringBuilder text = new StringBuilder();
            text.Append("sweeps: ").Append(_specs.Count.ToString(CultureInfo.InvariantCulture));
            if (Rejected > 0)
                text.Append(", ").Append(Rejected.ToString(CultureInfo.InvariantCulture))
                    .Append(" rejected");
            return text.ToString();
        }

        private int SafeFileCount()
        {
            try
            {
                return Directory.GetFiles(Folder, "*.xml").Length;
            }
            catch (Exception)
            {
                return 0;
            }
        }

        public static SweepSpecFile Load(string path)
        {
            try
            {
                XmlSerializer serializer = new XmlSerializer(typeof(SweepSpecFile));
                SweepSpecFile spec;
                using (FileStream stream = File.OpenRead(path))
                    spec = serializer.Deserialize(stream) as SweepSpecFile;
                if (spec == null)
                    return null;
                spec.Name = Path.GetFileNameWithoutExtension(path);
                spec.Validate();
                return spec;
            }
            catch (Exception)
            {
                return null;
            }
        }

        /// <summary>
        /// Writes every built-in spec that is not on disk yet. Returns how many
        /// files it wrote and how many it left alone, so the terminal can say
        /// what happened instead of claiming success either way.
        /// </summary>
        public string SeedMissing()
        {
            SweepSpecFile[] defaults = SweepDefaults.All();
            int written = 0;
            int kept = 0;
            try
            {
                if (!Directory.Exists(Folder))
                    Directory.CreateDirectory(Folder);
            }
            catch (Exception ex)
            {
                return "sweeps seed: " + ex.Message;
            }

            for (int i = 0; i < defaults.Length; i++)
            {
                string path = Path.Combine(Folder, defaults[i].Name + ".xml");
                if (File.Exists(path))
                {
                    kept++;
                    continue;
                }
                string error;
                if (SaveFile(defaults[i], path, out error))
                    written++;
                else
                    return "sweeps seed: " + error;
            }

            return string.Format(CultureInfo.InvariantCulture,
                "sweeps seed: {0} written, {1} already there", written, kept);
        }

        /// <summary>Writes one spec over its own file; the operator's Save.</summary>
        public bool Save(SweepSpecFile spec, out string message)
        {
            if (spec == null || string.IsNullOrEmpty(spec.Name))
            {
                message = "no sweep selected";
                return false;
            }
            string path = Path.Combine(Folder, SafeName(spec.Name) + ".xml");
            string error;
            if (!SaveFile(spec, path, out error))
            {
                message = error;
                return false;
            }
            message = "saved " + Path.GetFileName(path);
            return true;
        }

        /// <summary>Writes a new file and refuses a name that already exists.</summary>
        public bool SaveAs(SweepSpecFile spec, string name, out string message)
        {
            string safe = SafeName(name);
            if (safe == null)
            {
                message = "a sweep name needs at least one letter or digit";
                return false;
            }
            string path = Path.Combine(Folder, safe + ".xml");
            if (File.Exists(path))
            {
                message = "'" + safe + "' already exists - pick another name";
                return false;
            }
            spec.Name = safe;
            string error;
            if (!SaveFile(spec, path, out error))
            {
                message = error;
                return false;
            }
            message = "saved " + safe + ".xml";
            return true;
        }

        private static bool SaveFile(SweepSpecFile spec, string path, out string error)
        {
            error = null;
            try
            {
                spec.Version = SweepSpecFile.CurrentVersion;
                spec.SavedAt = DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss",
                                                    CultureInfo.InvariantCulture);
                // Written through XmlWriter with the same UTF-8 encoding the bytes
                // use: a StringWriter would declare utf-16 and every later scan
                // would reject its own file.
                XmlSerializer serializer = new XmlSerializer(typeof(SweepSpecFile));
                XmlWriterSettings settings = new XmlWriterSettings();
                settings.Encoding = new UTF8Encoding(false);
                settings.Indent = true;
                using (XmlWriter writer = XmlWriter.Create(path, settings))
                    serializer.Serialize(writer, spec);
                return true;
            }
            catch (Exception ex)
            {
                error = ex.Message;
                return false;
            }
        }

        /// <summary>
        /// A file stem: letters, digits, space, dash and underscore only, so a
        /// name can never climb out of the folder. Null when nothing is left.
        /// </summary>
        public static string SafeName(string name)
        {
            if (string.IsNullOrEmpty(name))
                return null;
            StringBuilder safe = new StringBuilder();
            for (int i = 0; i < name.Length; i++)
            {
                char c = name[i];
                if (char.IsLetterOrDigit(c) || c == ' ' || c == '-' || c == '_')
                    safe.Append(c);
            }
            string trimmed = safe.ToString().Trim();
            return trimmed.Length == 0 ? null : trimmed;
        }
    }

    /// <summary>The built-in sweeps, written once into an empty folder.</summary>
    internal static class SweepDefaults
    {
        public static SweepSpecFile[] All()
        {
            List<SweepSpecFile> list = new List<SweepSpecFile>();

            // The original matrix, unchanged, so an old CSV stays comparable.
            list.Add(Make("grid-full", "legacy", "both", "both", 0f, 0, 0, 3.5f, 28,
                          new SweepBaseFile(), new SweepAxisFile[0]));

            // One channel at a time, coarse enough to read and dense enough to
            // cross every gate once.
            list.Add(Make("single-joint", "lines", "both", "both", 0f, 0, 0, 3.5f, 28,
                          Base(0f, 0f, 0f, 45f, 0f, 0f, 0f),
                          new SweepAxisFile[]
                          {
                              Axis("pitch", -90f, 90f, 45f),
                              Axis("yaw", -60f, 60f, 30f),
                              Axis("roll", -90f, 90f, 45f),
                              Axis("elbow", 0f, 175f, 35f),
                              Axis("elbow_roll", -150f, 150f, 60f),
                              Axis("wrist_pitch", -88f, 88f, 44f),
                              Axis("wrist_yaw", -85f, 85f, 42f),
                              Axis("neck_yaw", -40f, 40f, 40f),
                              Axis("neck_pitch", -25f, 25f, 25f),
                              Axis("neck_roll", -20f, 20f, 20f)
                          }));

            // The two direction joints of the shoulder together.
            list.Add(Make("pair-pitch-yaw", "grid", "ik", "both", 0f, 0, 0, 3.5f, 28,
                          Base(0f, 0f, 0f, 45f, 0f, 0f, 0f),
                          new SweepAxisFile[]
                          {
                              Axis("pitch", -90f, 90f, 45f),
                              Axis("yaw", -60f, 60f, 30f)
                          }));

            // The shoulder envelope as a whole, still at coarse spacing.
            list.Add(Make("shoulder-grid", "grid", "ik", "both", 0f, 0, 0, 3.5f, 28,
                          Base(0f, 0f, 0f, 45f, 0f, 0f, 0f),
                          new SweepAxisFile[]
                          {
                              Axis("pitch", -90f, 90f, 45f),
                              Axis("yaw", -60f, 60f, 30f),
                              Axis("roll", -90f, 90f, 45f)
                          }));

            // The wrist block: the residual elbow roll depends on the bending
            // elbow, so the bend is a dimension, not a constant.
            list.Add(Make("wrist-grid", "grid", "ik", "both", 0f, 0, 0, 3.5f, 28,
                          Base(30f, 40f, 20f, 70f, 0f, 0f, 0f),
                          new SweepAxisFile[]
                          {
                              Axis("elbow", 30f, 110f, 40f),
                              Axis("elbow_roll", -90f, 90f, 45f),
                              Axis("wrist_pitch", -45f, 45f, 45f),
                              Axis("wrist_yaw", -90f, 90f, 90f)
                          }));

            // The bands themselves, one degree at a time.
            list.Add(Make("band-edges", "lines", "ik", "mirror", 0f, 0, 0, 3.5f, 28,
                          Base(30f, 40f, 20f, 70f, 0f, 0f, 0f),
                          new SweepAxisFile[]
                          {
                              Axis("wrist_pitch", 79f, 89f, 1f),
                              Axis("wrist_yaw", 83f, 87f, 1f),
                              Axis("elbow", 9f, 11f, 1f),
                              Axis("elbow", 29f, 31f, 1f)
                          }));

            // The neck as a three-dimensional grid, arms held forward.
            list.Add(Make("neck-grid", "grid", "both", "both", 0f, 0, 0, 3.5f, 28,
                          Base(0f, 0f, 0f, 45f, 0f, 0f, 0f),
                          new SweepAxisFile[]
                          {
                              Axis("neck_yaw", -60f, 60f, 30f),
                              Axis("neck_pitch", -30f, 30f, 15f),
                              Axis("neck_roll", -20f, 20f, 20f)
                          }));

            // The noisy variant of the wrist block: the guards only show here.
            list.Add(Make("wrist-noise", "grid", "ik", "both", 3f, 7, 4000, 3.5f, 28,
                          Base(30f, 40f, 20f, 70f, 0f, 0f, 0f),
                          new SweepAxisFile[]
                          {
                              Axis("elbow", 30f, 110f, 40f),
                              Axis("elbow_roll", -90f, 90f, 45f),
                              Axis("wrist_pitch", -45f, 45f, 45f),
                              Axis("wrist_yaw", -90f, 90f, 90f)
                          }));

            // One link at a time, in metres: the points move, the angles must not.
            list.Add(Make("link-lengths", "grid", "both", "both", 0f, 0, 0, 3.5f, 28,
                          Base(0f, 0f, 0f, 45f, 0f, 0f, 0f),
                          new SweepAxisFile[0],
                          new SweepLengthAxisFile[]
                          {
                              Length("upper_arm", 0.22f, 0.34f, 0.06f),
                              Length("lower_arm", 0.20f, 0.32f, 0.06f),
                              Length("shoulder_line", 0.30f, 0.42f, 0.06f)
                          }));

            // Every length at once, as a multiplier: a scale-invariance probe.
            list.Add(Make("link-scale", "lines", "both", "both", 0f, 0, 0, 3.5f, 28,
                          Base(0f, 0f, 0f, 45f, 0f, 0f, 0f),
                          new SweepAxisFile[0],
                          new SweepLengthAxisFile[]
                          {
                              Length("all", 0.7f, 1.3f, 0.15f)
                          }));

            // Lengths crossed with a moving pose, so a length cannot hide behind
            // a fixed body.
            list.Add(Make("link-and-elbow", "grid", "both", "both", 0f, 0, 0, 3.5f, 28,
                          Base(0f, 0f, 0f, 45f, 0f, 0f, 0f),
                          new SweepAxisFile[]
                          {
                              Axis("elbow", 30f, 110f, 40f)
                          },
                          new SweepLengthAxisFile[]
                          {
                              Length("upper_arm", 0.22f, 0.34f, 0.06f)
                          }));

            // The animated route the older build shipped, for the live view.
            list.Add(Make("legacy-demo", "path", "fk", "both", 0f, 0, 0, 3.5f, 28,
                          Base(0f, 0f, 0f, 45f, 0f, 0f, 0f), new SweepAxisFile[0]));

            return list.ToArray();
        }

        private static SweepBaseFile Base(float p, float y, float r, float ep,
                                          float er, float wp, float wy)
        {
            SweepBaseFile b = new SweepBaseFile();
            b.P = p;
            b.Y = y;
            b.R = r;
            b.Ep = ep;
            b.Er = er;
            b.Wp = wp;
            b.Wy = wy;
            return b;
        }

        private static SweepAxisFile Axis(string joint, float from, float to, float step)
        {
            SweepAxisFile a = new SweepAxisFile();
            a.Joint = joint;
            a.From = from;
            a.To = to;
            a.Step = step;
            return a;
        }

        private static SweepLengthAxisFile Length(string name, float from, float to, float step)
        {
            SweepLengthAxisFile a = new SweepLengthAxisFile();
            a.Name = name;
            a.From = from;
            a.To = to;
            a.Step = step;
            return a;
        }

        private static SweepSpecFile Make(string name, string mode, string target,
                                          string arms, float noiseMm, int noiseEvery,
                                          int seed, float seconds, int pathSamples,
                                          SweepBaseFile baseline, SweepAxisFile[] axes,
                                          SweepLengthAxisFile[] lengthAxes = null)
        {
            SweepSpecFile spec = new SweepSpecFile();
            spec.Name = name;
            spec.Mode = mode;
            spec.Target = target;
            spec.Arms = arms;
            spec.NoiseMm = noiseMm;
            spec.NoiseEvery = noiseEvery;
            spec.Seed = seed;
            spec.SegmentSeconds = seconds;
            spec.PathSamples = pathSamples;
            spec.Base = baseline;
            spec.Axes = axes;
            spec.LengthAxes = lengthAxes == null ? new SweepLengthAxisFile[0] : lengthAxes;
            return spec;
        }
    }

    /// <summary>
    /// Turns a saved sweep into the case list the solver and the recorder walk.
    /// The enumeration is deterministic: the same file always produces the same
    /// rows in the same order, noise included, so two recordings can be compared
    /// without diffing float text.
    /// </summary>
    internal static class SweepCases
    {
        /// <summary>
        /// The cases a spec asks for. The count is arithmetic, never a guess: the
        /// terminal prints it before a record so a wrong parameter is visible
        /// before the CSV is written.
        /// </summary>
        public static List<PlaceholderSweep.Case> Build(SweepSpecFile spec, out bool truncated)
        {
            truncated = false;
            List<PlaceholderSweep.Case> cases = new List<PlaceholderSweep.Case>();
            if (spec == null)
                return cases;

            spec.Validate();
            if (string.Equals(spec.Mode, "legacy", StringComparison.Ordinal))
                return PlaceholderSweep.LegacyCases();

            if (string.Equals(spec.Mode, "path", StringComparison.Ordinal))
            {
                cases.AddRange(PlaceholderSweep.PathCases(spec.PathSamples));
                return cases;
            }

            float[] baseLeft = PlaceholderSweep.LegacyAngles(spec.Base.P, spec.Base.Y, spec.Base.R,
                                                             spec.Base.Ep, spec.Base.Er,
                                                             spec.Base.Wp, spec.Base.Wy);
            float[] baseRight = (float[])baseLeft.Clone();
            float[] baseNeck = PlaceholderSweep.LegacyNeck(spec.Base.NeckYaw, spec.Base.NeckPitch,
                                                           spec.Base.NeckRoll);

            float[] baseLengths = SweepLengths.From(spec.Lengths);

            if (string.Equals(spec.Mode, "lines", StringComparison.Ordinal))
            {
                for (int a = 0; a < spec.Axes.Length; a++)
                {
                    float[] values = Line(spec.Axes[a]);
                    for (int v = 0; v < values.Length; v++)
                    {
                        if (cases.Count >= SweepSpecFile.MaxCases)
                        {
                            truncated = true;
                            return cases;
                        }
                        cases.Add(Case(spec, baseLeft, baseRight, baseNeck, baseLengths,
                                       spec.Axes[a], null, values[v], cases.Count));
                    }
                }

                for (int a = 0; a < spec.LengthAxes.Length; a++)
                {
                    float[] values = Line(spec.LengthAxes[a]);
                    for (int v = 0; v < values.Length; v++)
                    {
                        if (cases.Count >= SweepSpecFile.MaxCases)
                        {
                            truncated = true;
                            return cases;
                        }
                        cases.Add(Case(spec, baseLeft, baseRight, baseNeck, baseLengths,
                                       null, spec.LengthAxes[a], values[v], cases.Count));
                    }
                }
                return cases;
            }

            // grid: the cross product, angle axes then length axes, in file order.
            int dims = spec.Axes.Length + spec.LengthAxes.Length;
            int[] counts = new int[dims];
            int total = 1;
            for (int a = 0; a < dims; a++)
            {
                counts[a] = a < spec.Axes.Length
                    ? Line(spec.Axes[a]).Length
                    : Line(spec.LengthAxes[a - spec.Axes.Length]).Length;
                total *= counts[a];
                if (total > SweepSpecFile.MaxCases)
                {
                    truncated = true;
                    return cases;
                }
            }

            for (int n = 0; n < total; n++)
            {
                float[] left = (float[])baseLeft.Clone();
                float[] right = (float[])baseRight.Clone();
                float[] neck = (float[])baseNeck.Clone();
                float[] lengths = (float[])baseLengths.Clone();

                int rest = n;
                for (int a = 0; a < dims; a++)
                {
                    int pick = counts[a] == 0 ? 0 : rest % counts[a];
                    rest = counts[a] == 0 ? 0 : rest / counts[a];

                    if (a < spec.Axes.Length)
                    {
                        Apply(spec.Arms, left, right, neck, spec.Axes[a],
                              Line(spec.Axes[a])[pick]);
                    }
                    else
                    {
                        SweepLengthAxisFile axis = spec.LengthAxes[a - spec.Axes.Length];
                        SweepLengths.Apply(lengths, axis, Line(axis)[pick]);
                    }
                }

                Add(cases, left, right, neck, lengths, spec, n);
            }
            return cases;
        }

        /// <summary>How many rows Build would produce, without building them.</summary>
        public static int Count(SweepSpecFile spec)
        {
            if (spec == null)
                return 0;
            spec.Validate();
            if (string.Equals(spec.Mode, "legacy", StringComparison.Ordinal))
                return PlaceholderSweep.LegacyCaseCount;
            if (string.Equals(spec.Mode, "path", StringComparison.Ordinal))
                return spec.PathSamples;

            if (string.Equals(spec.Mode, "lines", StringComparison.Ordinal))
            {
                int total = 0;
                for (int a = 0; a < spec.Axes.Length; a++)
                    total += Line(spec.Axes[a]).Length;
                for (int a = 0; a < spec.LengthAxes.Length; a++)
                    total += Line(spec.LengthAxes[a]).Length;
                return total;
            }

            int product = 1;
            for (int a = 0; a < spec.Axes.Length; a++)
                product *= Line(spec.Axes[a]).Length;
            for (int a = 0; a < spec.LengthAxes.Length; a++)
                product *= Line(spec.LengthAxes[a]).Length;
            return product;
        }

        private static float[] Line(SweepLengthAxisFile axis)
        {
            return axis == null ? new float[0] : LineValues(axis.From, axis.To, axis.Step);
        }

        private static float[] Line(SweepAxisFile axis)
        {
            return axis == null ? new float[0] : LineValues(axis.From, axis.To, axis.Step);
        }

        private static float[] LineValues(float from, float to, float step)
        {
            if (step <= 0f)
                return new float[] { from };

            float low = Math.Min(from, to);
            float high = Math.Max(from, to);
            float direction = to >= from ? 1f : -1f;
            List<float> values = new List<float>();
            for (float v = low; v <= high + 1e-4f; v += Math.Abs(step))
                values.Add(direction > 0f ? v : high - (v - low));
            return values.ToArray();
        }

        private static void Apply(string arms, float[] left, float[] right, float[] neck,
                                  SweepAxisFile axis, float value)
        {
            int index = SweepJoints.IndexOf(axis.Joint);
            if (index < 0)
                return;

            if (SweepJoints.IsNeck(index))
            {
                neck[index - SweepJoints.NeckYaw] = value;
                return;
            }

            bool mirrorSign = index == SweepJoints.Er || index == SweepJoints.Wp ||
                              index == SweepJoints.Wy;

            if (string.Equals(arms, "left", StringComparison.Ordinal))
            {
                left[index] = value;
            }
            else if (string.Equals(arms, "right", StringComparison.Ordinal))
            {
                right[index] = value;
            }
            else if (string.Equals(arms, "mirror", StringComparison.Ordinal))
            {
                left[index] = value;
                right[index] = mirrorSign ? -value : value;
            }
            else
            {
                left[index] = value;
                right[index] = value;
            }
        }

        private static PlaceholderSweep.Case Case(SweepSpecFile spec, float[] baseLeft,
                                                  float[] baseRight, float[] baseNeck,
                                                  float[] baseLengths,
                                                  SweepAxisFile axis,
                                                  SweepLengthAxisFile lengthAxis,
                                                  float value, int index)
        {
            float[] left = (float[])baseLeft.Clone();
            float[] right = (float[])baseRight.Clone();
            float[] neck = (float[])baseNeck.Clone();
            float[] lengths = (float[])baseLengths.Clone();

            if (lengthAxis != null)
                SweepLengths.Apply(lengths, lengthAxis, value);
            else
                Apply(spec.Arms, left, right, neck, axis, value);

            List<PlaceholderSweep.Case> one = new List<PlaceholderSweep.Case>(1);
            Add(one, left, right, neck, lengths, spec, index);
            return one[0];
        }

        private static void Add(List<PlaceholderSweep.Case> cases, float[] left, float[] right,
                                float[] neck, float[] lengths, SweepSpecFile spec, int index)
        {
            PlaceholderSweep.Case c = PlaceholderSweep.MakeCase(left, right, neck, lengths);
            c.Name = (spec.Name ?? "sweep") + "#" + index.ToString(CultureInfo.InvariantCulture);
            c.Kind = spec.NoiseMm > 0f && spec.NoiseEvery > 0 &&
                     index % spec.NoiseEvery == 0 ? "noise" : "ideal";
            c.NoiseMetres = c.Kind == "noise" ? spec.NoiseMm / 1000f : 0f;
            c.Seed = spec.Seed + index * 101;
            if (Math.Abs(c.Left[SweepJoints.Wp]) >= 80f || Math.Abs(c.Left[SweepJoints.Wy]) >= 80f ||
                Math.Abs(c.Right[SweepJoints.Wp]) >= 80f || Math.Abs(c.Right[SweepJoints.Wy]) >= 80f)
                c.Kind = c.Kind == "noise" ? "noise" : "band";
            cases.Add(c);
        }
    }
}
#endif
