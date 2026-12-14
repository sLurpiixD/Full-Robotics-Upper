using System;
using System.Collections.Generic;
using System.IO;
using System.Text;
using System.Windows.Forms;
using System.Xml.Serialization;

namespace robotics_control
{
    /// <summary>
    /// Fixed servo order shared by the PC application and the Arduino sketch.
    /// </summary>
    public enum ServoIndex
    {
        // The order follows the physical layout: the neck first (yaw, then the
        // lower pair, then the upper pair), then the right arm, then the left.
        // Per part the order is Pitch, then Yaw, then Roll. Right and Left name the
        // physical side of the rod servo, not the viewer's side.
        NeckYaw = 0,
        NeckLowerRight = 1,
        NeckLowerLeft = 2,
        NeckUpperRight = 3,
        NeckUpperLeft = 4,
        RShoulderPitch = 5,
        RShoulderYaw = 6,
        RShoulderRoll = 7,
        LShoulderPitch = 8,
        LShoulderYaw = 9,
        LShoulderRoll = 10,
        RElbowPitch = 11,
        RElbowRoll = 12,
        LElbowPitch = 13,
        LElbowRoll = 14,
        RWristPitch = 15,
        RWristYaw = 16,
        LWristPitch = 17,
        LWristYaw = 18,
        Count = 19
    }

    public enum BodySelectionMode
    {
        Closest = 0,
        FirstLocked = 1,
        MostJoints = 2
    }

    /// <summary>
    /// One servo, with the two-stage map the Servo Control grid edits.
    ///
    /// Remap: the joint angle that lands on servo 0 and the one that lands on
    /// servo 180. Everything in between is linear. Writing the maximum below the
    /// minimum reverses the direction, which is how a mirrored servo is mounted,
    /// so there is no separate invert flag.
    ///
    /// Soft travel: the part of 0..180 this joint is allowed to use. A shoulder
    /// that may only use 45..135 overrides the remap result after the fact, so the
    /// remap stays a description of the joint and the soft travel stays a
    /// description of the mechanism.
    /// </summary>
    public sealed class ServoConfig
    {
        public int Index;
        public string Name;
        public int Pin;

        /// <summary>Joint angle that reaches servo 0.</summary>
        public float RemapMin;

        /// <summary>Joint angle that reaches servo 180. Below RemapMin reverses.</summary>
        public float RemapMax;

        /// <summary>Lowest servo degree this joint may use, inside 0..180.</summary>
        public float ServoMin;

        /// <summary>Highest servo degree this joint may use, inside 0..180.</summary>
        public float ServoMax;

        /// <summary>
        /// Servo degree this channel parks at when output goes neutral: the
        /// E-STOP and the launch pose sent once a port connects. It is a servo
        /// number, not a joint angle, so neither the remap nor the soft travel
        /// applies to it; the neutral frame writes it as-is.
        /// </summary>
        public float NeutralDeg;

        public float SpeedDegPerSec;
        public float AccelDegPerSec2;
        public float TauMs;
        public float DeadbandDeg;

        /// <summary>
        /// Optional post-remap saturation. SatMin/SatMax are servo degrees after
        /// the channel's own remap and before its soft clamp. The excess goes to
        /// the channel named by SatTarget (default: same-side shoulder roll).
        /// </summary>
        public bool SatEnabled;
        public float SatMin;
        public float SatMax;
        public int SatTarget;

        /// <summary>
        /// Joint pair that defines the source and target vectors for the
        /// parallel gate. Source = Head - Tail; the same for Target.
        /// </summary>
        public ReferenceJoint SourceTailJoint;
        public ReferenceJoint SourceHeadJoint;
        public ReferenceJoint TargetTailJoint;
        public ReferenceJoint TargetHeadJoint;
    }

    /// <summary>
    /// One servo as written to the saved calibration file. Kept separate from
    /// ServoConfig so the file format does not change when runtime fields are
    /// added.
    /// </summary>
    public sealed class ServoRecord
    {
        public int Index { get; set; }
        public float RemapMin { get; set; }
        public float RemapMax { get; set; }
        public float ServoMin { get; set; }
        public float ServoMax { get; set; }
        public float NeutralDeg { get; set; }
        public float SpeedDegPerSec { get; set; }
        public float AccelDegPerSec2 { get; set; }
        public float TauMs { get; set; }
        public float DeadbandDeg { get; set; }
        public bool SatEnabled { get; set; }
        public float SatMin { get; set; }
        public float SatMax { get; set; }
        public int SatTarget { get; set; }
        public ReferenceJoint SourceTailJoint { get; set; }
        public ReferenceJoint SourceHeadJoint { get; set; }
        public ReferenceJoint TargetTailJoint { get; set; }
        public ReferenceJoint TargetHeadJoint { get; set; }
    }

    /// <summary>
    /// The wiring of one microcontroller: the pin each of the 19 channels is
    /// plugged into. It lives in the servo config, one entry per board, because the
    /// same calibration can be run from a different MCU with a different loom.
    /// Everything else in the file is shared: a joint's remap, travel, neutral,
    /// speed and saturation describe the arm, not the board driving it.
    /// </summary>
    [XmlType("Device")]
    public sealed class McuPinMap
    {
        /// <summary>
        /// The board as the port scan names it, e.g. "Arduino Mega 2560". Empty
        /// only for a profile saved before any board was identified.
        /// </summary>
        [XmlAttribute("name")]
        public string Name { get; set; }

        /// <summary>Pin for channel 0..18, in ServoIndex order. -1 is "not set".</summary>
        [XmlArray("Pins")]
        [XmlArrayItem("Pin")]
        public int[] Pins { get; set; }
    }

    [XmlRoot("ServoConfig")]
    public sealed class ServoConfigFile
    {
        public int Version { get; set; }
        public string SavedAt { get; set; }

        /// <summary>
        /// One pin map per board that has been used with this calibration. The
        /// loader applies the entry for the attached board; when there is none, the
        /// Pin column is blanked so the loom cannot be silently assumed.
        /// </summary>
        [XmlArray("Devices")]
        [XmlArrayItem("Device")]
        public McuPinMap[] Devices { get; set; }

        [XmlArray("Servos")]
        [XmlArrayItem("Servo")]
        public ServoRecord[] Servos { get; set; }
    }

    public static class RobotConfig
    {
        public const int ServoCount = 19;
        public const int DefaultBaud = 115200;
        public const int SendRateHz = 25;
        public const float WatchdogMs = 1000f;

        /// <summary>Full mechanical travel of every servo, in degrees.</summary>
        public const float ServoTravel = 180f;

        /// <summary>
        /// Bound on a joint angle channel. It only stops the accumulated 360 degree
        /// branch from growing without limit; the remap is what decides how much of
        /// a joint's travel reaches the servo, and a channel beyond the remap simply
        /// saturates against the soft travel.
        /// </summary>
        public static float JointLimit
        {
            get { return MathParameters.JointLimitDeg; }
        }

        public static readonly ServoConfig[] Servos = BuildServos();

        /// <summary>
        /// The board the live pin table belongs to, as the port scan names it
        /// ("Arduino Mega 2560"). Empty until a board is identified; the last one is
        /// remembered in app-settings so a launch with no board attached still shows
        /// the right loom.
        /// </summary>
        public static string ActiveMcuName = string.Empty;

        /// <summary>
        /// Every pin map read from the last file, kept so a save writes the other
        /// boards' maps back instead of dropping them.
        /// </summary>
        private static McuPinMap[] _devicePins = new McuPinMap[0];

        /// <summary>The neck rows as built, so a legacy save can be reset.</summary>
        private static readonly ServoConfig[] NeckDefaults = CaptureNeckDefaults();

        /// <summary>
        /// The resting pose the cards show after an E-STOP: arms down, elbows
        /// straight, neck centred. It is a joint pose, not a servo number, so each
        /// channel's remap decides where it would land - the mirrored left shoulder
        /// reaches 180 for the same pose that puts the right on 0. The E-STOP
        /// itself sends each channel's Servo neutral angle, not this pose; this is
        /// only the display value the cards and the solver fall back to.
        /// </summary>
        public static float[] ParkAngles()
        {
            float[] angles = new float[ServoCount];
            angles[(int)ServoIndex.LShoulderPitch] = -90f;
            angles[(int)ServoIndex.RShoulderPitch] = -90f;
            return angles;
        }

        /// <summary>
        /// One channel's park target: its Servo neutral angle, clamped to 0..180 and
        /// to the soft travel the board enforces. The neutral is a raw servo degree,
        /// so it is never remapped - this is the same number the &lt;R&gt; packet
        /// carries, and it is what the auto safe neutral sends channel by channel.
        /// The clamp lives here and nowhere else: every path that stores or sends the
        /// neutral asks this method, so a degree outside Servo min/max can never be
        /// held, saved or sent. No equation row and no sketch-side clamp is part of
        /// that rule; it is one backend step in this file.
        /// </summary>
        public static float NeutralServo(ServoConfig c)
        {
            if (c == null)
                return 0f;
            float low = Math.Min(c.ServoMin, c.ServoMax);
            float high = Math.Max(c.ServoMin, c.ServoMax);
            return Clamp(c.NeutralDeg, Math.Max(0f, low), Math.Min(ServoTravel, high));
        }

        /// <summary>
        /// Writes a channel's neutral back inside its own soft travel. Called
        /// wherever the neutral or the travel is edited or loaded, so the stored
        /// value and the served degree are always the same number.
        /// </summary>
        public static void ClampNeutral(ServoConfig c)
        {
            if (c == null)
                return;
            bool rightPitch = c.Index == (int)ServoIndex.RWristPitch;
            if (rightPitch || c.Index == (int)ServoIndex.RWristYaw)
            {
                float low = rightPitch ? 40f : 72f;
                float high = rightPitch ? 160f : 130f;
                c.ServoMin = Clamp(c.ServoMin, low, high);
                c.ServoMax = Clamp(c.ServoMax, low, high);
            }
            // The left wrist solver already emits servo degrees. Keep narrower
            // profile limits and prevent older profiles from overdriving V12.
            if (c.Index == (int)ServoIndex.LWristPitch || c.Index == (int)ServoIndex.LWristYaw)
            {
                bool pitch = c.Index == (int)ServoIndex.LWristPitch;
                float min = pitch ? 40f : 50f;
                float max = pitch ? 160f : 118f;
                c.RemapMin = 0f;
                c.RemapMax = ServoTravel;
                c.ServoMin = Clamp(c.ServoMin, min, max);
                c.ServoMax = Clamp(c.ServoMax, min, max);
            }
            c.NeutralDeg = NeutralServo(c);
        }

        /// <summary>
        /// Joint angle to servo command: the remap, then the soft travel. This is
        /// the only place a joint angle becomes a servo degree.
        /// </summary>
        public static float ToServo(ServoConfig c, float angle)
        {
            float low = Math.Min(c.ServoMin, c.ServoMax);
            float high = Math.Max(c.ServoMin, c.ServoMax);
            return Clamp(RemapOnly(c, angle), Math.Max(0f, low), Math.Min(ServoTravel, high));
        }

        /// <summary>
        /// Remap only: joint angle -> servo degrees, without the soft clamp. This
        /// is the value the saturation stage compares against its Sat min/max.
        /// </summary>
        public static float RemapOnly(ServoConfig c, float angle)
        {
            float span = c.RemapMax - c.RemapMin;
            if (Math.Abs(span) < 1e-3f)
                return Clamp(Math.Min(c.ServoMin, c.ServoMax), 0f, ServoTravel);
            return (angle - c.RemapMin) / span * ServoTravel;
        }

        /// <summary>
        /// True for a channel on the right arm. The order is interleaved now - the
        /// right arm sits between the neck and the left arm - so the side is a set
        /// test, not a range.
        /// </summary>
        public static bool IsRightArm(int index)
        {
            return (index >= (int)ServoIndex.RShoulderPitch &&
                    index <= (int)ServoIndex.RShoulderRoll) ||
                   (index >= (int)ServoIndex.RElbowPitch &&
                    index <= (int)ServoIndex.RElbowRoll) ||
                   (index >= (int)ServoIndex.RWristPitch &&
                    index <= (int)ServoIndex.RWristYaw);
        }

        public static bool IsLeftArm(int index)
        {
            return (index >= (int)ServoIndex.LShoulderPitch &&
                    index <= (int)ServoIndex.LShoulderRoll) ||
                   (index >= (int)ServoIndex.LElbowPitch &&
                    index <= (int)ServoIndex.LElbowRoll) ||
                   (index >= (int)ServoIndex.LWristPitch &&
                    index <= (int)ServoIndex.LWristYaw);
        }

        /// <summary>Default overflow target for an arm channel (same-side
        /// shoulder roll), or -1.</summary>
        public static int DefaultSatTarget(int sourceIndex)
        {
            if (IsLeftArm(sourceIndex))
                return (int)ServoIndex.LShoulderRoll;
            if (IsRightArm(sourceIndex))
                return (int)ServoIndex.RShoulderRoll;
            return -1;
        }

        /// <summary>
        /// True when this row may size an excess: an arm channel. The overflow
        /// target itself is operator-chosen and may be any channel.
        /// </summary>
        public static bool IsValidSatSource(int sourceIndex)
        {
            int target = DefaultSatTarget(sourceIndex);
            return target >= 0 && target != sourceIndex;
        }

        /// <summary>Default source/target vector joints for one arm channel.</summary>
        public static void DefaultVectors(int sourceIndex, out ReferenceJoint sourceTail,
                                          out ReferenceJoint sourceHead,
                                          out ReferenceJoint targetTail,
                                          out ReferenceJoint targetHead)
        {
            bool right = IsRightArm(sourceIndex);
            sourceTail = right ? ReferenceJoint.ElbowRight : ReferenceJoint.ElbowLeft;
            sourceHead = right ? ReferenceJoint.WristRight : ReferenceJoint.WristLeft;
            targetTail = right ? ReferenceJoint.ShoulderRight : ReferenceJoint.ShoulderLeft;
            targetHead = right ? ReferenceJoint.ElbowRight : ReferenceJoint.ElbowLeft;
        }

        /// <summary>True when a higher joint angle means a lower servo degree.</summary>
        public static bool RemapReversed(ServoConfig c)
        {
            return c.RemapMax < c.RemapMin;
        }

        /// <summary>
        /// Lowest and highest joint angle the channel can express, in joint order.
        /// The parts clamp their angle to this so the remap never saturates.
        /// </summary>
        public static void RemapLowHigh(ServoConfig c, out float low, out float high)
        {
            low = Math.Min(c.RemapMin, c.RemapMax);
            high = Math.Max(c.RemapMin, c.RemapMax);
        }

        private static float Clamp(float value, float min, float max)
        {
            if (value < min)
                return min;
            if (value > max)
                return max;
            return value;
        }

        /// <summary>
        /// This build's own calibration, in the settings file the EXE folder holds:
        /// <c>bin\Demos\app-settings.xml</c> for the final build,
        /// <c>bin\Demos\placeholder\app-settings.xml</c> for the placeholder.
        /// Separate folders are what keep the placeholder's forced slow profile out
        /// of the rig's calibration.
        /// </summary>
        public static string ConfigFilePath
        {
            get { return AppStore.FilePath; }
        }

        /// <summary>
        /// The shared config library: <c>bin\Demos\servo-config\</c> beside the EXE,
        /// the same folder for the final and the placeholder build. A load copies
        /// the chosen file into <see cref="ConfigFilePath"/>, which is what a restart
        /// restores from, so the live config always belongs to this build.
        /// </summary>
        public const string LibraryFolderName = "servo-config";

        public static string LibraryFolder
        {
            get
            {
#if DEMO_PLACEHOLDER
                // The placeholder EXE sits one level down, and the library is shared
                // with the final build, so it lives beside it rather than beside the
                // marker's own binary - the same parent-folder rule its dependencies
                // already follow.
                string parent = Path.GetFullPath(
                    Path.Combine(Application.StartupPath, ".."));
                return Path.Combine(parent, LibraryFolderName);
#else
                return Path.Combine(Application.StartupPath, LibraryFolderName);
#endif
            }
        }

        /// <summary>Every <c>*.xml</c> in the library, sorted, without extension.</summary>
        public static string[] ListConfigFiles()
        {
            try
            {
                Directory.CreateDirectory(LibraryFolder);
                string[] files = Directory.GetFiles(LibraryFolder, "*.xml");
                Array.Sort(files, StringComparer.OrdinalIgnoreCase);
                string[] names = new string[files.Length];
                for (int i = 0; i < files.Length; i++)
                    names[i] = Path.GetFileNameWithoutExtension(files[i]);
                return names;
            }
            catch (Exception)
            {
                return new string[0];
            }
        }

        /// <summary>
        /// A typed name becomes a file name: letters, digits, dash, underscore and
        /// space only, so a name can never climb out of the library folder. A dot is
        /// dropped so the caller owns the extension.
        /// </summary>
        public static string SafeConfigName(string name)
        {
            if (string.IsNullOrEmpty(name))
                return null;

            StringBuilder text = new StringBuilder(name.Length);
            for (int i = 0; i < name.Length; i++)
            {
                char c = name[i];
                if (char.IsLetterOrDigit(c) || c == '-' || c == '_' || c == ' ')
                    text.Append(c);
            }

            string safe = text.ToString().Trim();
            return safe.Length == 0 ? null : safe;
        }

        public static string ConfigFilePathFor(string name)
        {
            string safe = SafeConfigName(name);
            return safe == null ? null : Path.Combine(LibraryFolder, safe + ".xml");
        }

        public static bool ConfigFileExists(string name)
        {
            string path = ConfigFilePathFor(name);
            return path != null && File.Exists(path);
        }

        /// <summary>
        /// Loads a library file into the live config and copies it into this build's
        /// cache, so a restart comes back on the same profile.
        /// </summary>
        public static bool LoadLibrary(string name, out string message)
        {
            string path = ConfigFilePathFor(name);
            if (path == null)
            {
                message = "Config name is empty";
                return false;
            }
            if (!File.Exists(path))
            {
                message = "No config named '" + name + "' in " + LibraryFolderName;
                return false;
            }
            if (!LoadFromFile(path, out message))
                return false;

            string ignored;
            SaveToDisk(out ignored);
            StoreSelection(SafeConfigName(name));
            return true;
        }

        /// <summary>
        /// Writes the live config as a new library file and makes it the cache too.
        /// An existing name is refused, so neither build can overwrite a profile -
        /// especially not the placeholder over the rig's calibration.
        /// </summary>
        public static bool SaveAsLibrary(string name, out string message)
        {
            string safe = SafeConfigName(name);
            string path = ConfigFilePathFor(safe);
            if (path == null)
            {
                message = "Type a config name first";
                return false;
            }
            if (File.Exists(path))
            {
                message = "'" + safe + "' already exists - pick another name";
                return false;
            }

            if (!SaveToFile(path, out message))
                return false;

            string ignored;
            SaveToDisk(out ignored);
            StoreSelection(safe);
            message = "Saved " + safe + ".xml into " + LibraryFolderName;
            return true;
        }

        /// <summary>
        /// Writes the live values over an existing library profile. This is the
        /// Save button: an operator who edits a value and presses Save expects the
        /// highlighted profile to carry it, not only this build's private cache.
        /// Save As still owns creating names, so a mis-typed text box cannot create
        /// a file, and the placeholder build never overwrites the shared library -
        /// its forced slow limits must never replace the rig's calibration.
        /// </summary>
        public static bool SaveLibrary(string name, out string message)
        {
#if DEMO_PLACEHOLDER
            message = "Placeholder saves only its own cache - use Save As for a new name";
            return false;
#else
            string safe = SafeConfigName(name);
            string path = ConfigFilePathFor(safe);
            if (path == null)
            {
                message = "No library profile selected";
                return false;
            }

            if (!SaveToFile(path, out message))
                return false;

            StoreSelection(safe);
            message = "Saved " + safe + ".xml in " + LibraryFolderName;
            return true;
#endif
        }

        /// <summary>
        /// First run: seed the library from this build's cache, which is where the
        /// previous revision kept the only copy of the calibration.
        /// </summary>
        public static string MigrateCacheToLibrary()
        {
            try
            {
                Directory.CreateDirectory(LibraryFolder);
                if (Directory.GetFiles(LibraryFolder, "*.xml").Length > 0)
                    return null;

                string cache = ConfigFilePath;
                if (!File.Exists(cache))
                    return null;

#if DEMO_PLACEHOLDER
                const string name = "placeholder-default";
#else
                const string name = "rig-default";
#endif
                string target = ConfigFilePathFor(name);
                if (target == null || File.Exists(target))
                    return null;

                File.Copy(cache, target);
                return name;
            }
            catch (Exception)
            {
                return null;
            }
        }

        /// <summary>This build's remembered library selection, or null.</summary>
        public static string LoadSelection()
        {
            return SafeConfigName(AppStore.ReadAttribute("selectedConfig"));
        }

        public static void StoreSelection(string name)
        {
            AppStore.WriteAttribute("selectedConfig", SafeConfigName(name) ?? string.Empty);
        }

        /// <summary>
        /// Writes the live calibration into this build's settings file. Library files
        /// still go through <see cref="SaveToFile"/>, because a library file is one
        /// whole standalone config rather than a section of a container.
        /// </summary>
        public static bool SaveToDisk(out string message)
        {
            try
            {
                AppStore.WriteSection("servo", BuildRecord());
                message = "Config saved (" + ServoCount + " servos)";
                return true;
            }
            catch (Exception ex)
            {
                message = "Config save failed: " + ex.Message;
                return false;
            }
        }

        /// <summary>The live calibration as the versioned record both stores use.</summary>
        private static ServoConfigFile BuildRecord()
        {
            ServoRecord[] records = new ServoRecord[ServoCount];
            for (int i = 0; i < ServoCount; i++)
            {
                ServoConfig c = Servos[i];
                records[i] = new ServoRecord
                {
                    Index = i,
                    RemapMin = c.RemapMin,
                    RemapMax = c.RemapMax,
                    ServoMin = c.ServoMin,
                    ServoMax = c.ServoMax,
                    NeutralDeg = c.NeutralDeg,
                    SpeedDegPerSec = c.SpeedDegPerSec,
                    AccelDegPerSec2 = c.AccelDegPerSec2,
                    TauMs = c.TauMs,
                    DeadbandDeg = c.DeadbandDeg,
                    SatEnabled = c.SatEnabled,
                    SatMin = c.SatMin,
                    SatMax = c.SatMax,
                    SatTarget = c.SatTarget,
                    SourceTailJoint = c.SourceTailJoint,
                    SourceHeadJoint = c.SourceHeadJoint,
                    TargetTailJoint = c.TargetTailJoint,
                    TargetHeadJoint = c.TargetHeadJoint
                };
            }

            ServoConfigFile file = new ServoConfigFile
            {
                // 9: adds one pin map per board under <Devices>; the rows below stay
                // shared, because the calibration describes the arm and only the loom
                // describes the board. A version 8 file loads and keeps its pins.
                // 8: the channel order follows the physical layout - neck first
                // (0-4), then the right arm, then the left - and the neck rods are
                // named by side. Every joint moved index, so a version 7 file would
                // drive the wrong servos and is rejected rather than migrated.
                // 7: adds the per-channel Servo neutral angle.
                // 6: the neck became a five-servo differential mechanism.
                // 5: saturation fields, overflow target and vector joints.
                // 4: min/max remap. Anything below 8 is rejected.
                Version = 9,
                SavedAt = DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss"),
                Devices = MergePins(_devicePins, CapturePins()),
                Servos = records
            };
            return file;
        }

        /// <summary>
        /// Writes one standalone config file: a library profile. The build's own
        /// calibration lives in the settings container instead, so this is only used
        /// by Save As and by the library loaders.
        /// </summary>
        public static bool SaveToFile(string path, out string message)
        {
            try
            {
                Directory.CreateDirectory(Path.GetDirectoryName(path));
                XmlSerializer serializer = new XmlSerializer(typeof(ServoConfigFile));
                using (FileStream stream = File.Create(path))
                    serializer.Serialize(stream, BuildRecord());

                message = "Config saved (" + ServoCount + " servos)";
                return true;
            }
            catch (Exception ex)
            {
                message = "Config save failed: " + ex.Message;
                return false;
            }
        }

        /// <summary>
        /// Reads this build's calibration out of the settings file. Library profiles
        /// still come through <see cref="LoadFromFile"/>.
        /// </summary>
        public static bool LoadFromDisk(out string message)
        {
            // This is a new package with a new 19-channel profile. It must not
            // inherit the per-user servo file of the old single-part builds:
            // those held a right-shoulder-only calibration whose travel and
            // neutral values describe a different rig.
            ServoConfigFile file = AppStore.ReadSection<ServoConfigFile>("servo");
            if (file == null)
            {
                // First run: adopt the integrated rig profile that ships with the
                // build, so every part opens on the calibrated 19-channel values
                // instead of the generic math. The seed is copied into this
                // build's own settings, so later edits never touch the library.
                string seed = ConfigFilePathFor("Main-Default-Servo");
                if (seed != null && File.Exists(seed) && LoadFromFile(seed, out message))
                {
                    string ignored;
                    SaveToDisk(out ignored);
                    message = "Seeded from Main-Default-Servo.xml";
                    return true;
                }

                message = "No saved config yet";
                return false;
            }
            return ApplyRecord(file, out message);
        }

        public static bool LoadFromFile(string path, out string message)
        {
            try
            {
                if (!File.Exists(path))
                {
                    message = "No saved config yet";
                    return false;
                }

                ServoConfigFile file;
                XmlSerializer serializer = new XmlSerializer(typeof(ServoConfigFile));
                using (FileStream stream = File.OpenRead(path))
                    file = (ServoConfigFile)serializer.Deserialize(stream);

                return ApplyRecord(file, out message);
            }
            catch (Exception ex)
            {
                message = "Config load failed: " + ex.Message;
                return false;
            }
        }

        /// <summary>The live pin table as one board entry.</summary>
        public static McuPinMap CapturePins()
        {
            McuPinMap map = new McuPinMap();
            map.Name = string.IsNullOrEmpty(ActiveMcuName) ? "Unassigned" : ActiveMcuName;
            map.Pins = new int[ServoCount];
            for (int i = 0; i < ServoCount; i++)
                map.Pins[i] = Servos[i].Pin;
            return map;
        }

        public static McuPinMap FindPins(McuPinMap[] maps, string name)
        {
            if (maps == null || string.IsNullOrEmpty(name))
                return null;
            for (int i = 0; i < maps.Length; i++)
            {
                if (maps[i] != null &&
                    string.Equals(maps[i].Name, name, StringComparison.OrdinalIgnoreCase))
                    return maps[i];
            }
            return null;
        }

        /// <summary>
        /// Applies one board's pin table. A null map clears every pin (-1): the
        /// profile does not describe the board that is attached, so the grid shows
        /// blanks and the operator has to fill them in.
        /// </summary>
        public static void ApplyPins(McuPinMap map)
        {
            for (int i = 0; i < ServoCount; i++)
            {
                if (map == null || map.Pins == null || i >= map.Pins.Length)
                    Servos[i].Pin = -1;
                else
                    Servos[i].Pin = map.Pins[i];
            }
        }

        /// <summary>
        /// The pin map for one board, with the single migration rule: a profile saved
        /// before any board was identified carries one `Unassigned` table, which is
        /// this board's loom recorded without a name. It is adopted and renamed once,
        /// in memory, so the next save files it under the real name. A genuinely
        /// different board still resolves to null, which is what blanks the Pin
        /// column - a pin is never guessed.
        /// </summary>
        private static McuPinMap ResolvePins(string name)
        {
            McuPinMap map = FindPins(_devicePins, name);
            if (map != null)
                return map;

            if (string.IsNullOrEmpty(name))
                return null;

            McuPinMap unnamed = FindPins(_devicePins, "Unassigned");
            if (unnamed != null)
            {
                unnamed.Name = name;
                return unnamed;
            }
            return null;
        }

        /// <summary>
        /// Points the pin table at the board that just connected. False means the
        /// loaded profile has no map for it: every pin is cleared so the loom is
        /// never silently assumed, and the pin column is what the operator fills.
        /// </summary>
        public static bool SetActiveMcu(string name)
        {
            ActiveMcuName = string.IsNullOrWhiteSpace(name) ? string.Empty : name.Trim();

            // Nothing saved yet: the compiled table is this board's loom, so adopt it
            // as the first entry rather than blanking a working setup.
            if (_devicePins == null || _devicePins.Length == 0)
            {
                _devicePins = new McuPinMap[] { CapturePins() };
                return true;
            }

            McuPinMap map = ResolvePins(ActiveMcuName);
            ApplyPins(map);
            return map != null;
        }

        /// <summary>
        /// Applies a versioned record to the live channels, with the version
        /// migrations. Shared by the settings file, the library and Save As so all
        /// three obey one rule set.
        /// </summary>
        private static bool ApplyRecord(ServoConfigFile file, out string message)
        {
            try
            {
                if (file == null || file.Servos == null || file.Servos.Length == 0)
                {
                    message = "Saved config is empty";
                    return false;
                }

                // Version 8 renumbered every channel: the order is now physical
                // layout - neck 0-4, right arm 5-16, left arm 8-18 interleaved - so a
                // version 7 file maps joint to joint the wrong way and is refused
                // outright. Earlier versions are refused for the same reason plus
                // their own missing remap fields.
                if (file.Version < 8)
                {
                    message = "Saved config predates the channel reorder; recalibrate and save";
                    return false;
                }

                // Version 5 saved the three channels of the old neck linkage.
                // Those rows would drive a mechanism they do not describe, so they
                // are replaced by the spec defaults. Arm rows keep their index and
                // their calibration, which is why this migration moves nothing.
                bool legacyNeck = file.Version < 6;
                if (legacyNeck)
                    ApplyNeckDefaults();

                int applied = 0;
                foreach (ServoRecord r in file.Servos)
                {
                    if (r == null || r.Index < 0 || r.Index >= ServoCount)
                        continue;
                    if (legacyNeck && IsNeckChannel(r.Index))
                        continue;

                    ServoConfig c = Servos[r.Index];
                    c.RemapMin = SafeFloat(r.RemapMin, c.RemapMin);
                    c.RemapMax = SafeFloat(r.RemapMax, c.RemapMax);
                    // Migrate only the old factory 3x wrist mapping. Keep custom profiles.
                    if ((c.Index == (int)ServoIndex.RWristPitch || c.Index == (int)ServoIndex.RWristYaw) &&
                        c.RemapMin == 30f && c.RemapMax == -30f && r.NeutralDeg == 90f &&
                        (c.Index == (int)ServoIndex.RWristPitch
                            ? r.ServoMin == 15f && r.ServoMax == 165f
                            : r.ServoMin == 65f && r.ServoMax == 140f))
                    {
                        c.RemapMin = 90f;
                        c.RemapMax = -90f;
                    }
                    c.ServoMin = Clamp(SafeFloat(r.ServoMin, c.ServoMin), 0f, ServoTravel);
                    c.ServoMax = Clamp(SafeFloat(r.ServoMax, c.ServoMax), 0f, ServoTravel);
                    // Version 6 had no neutral column: its neutral was servo 0.
                    c.NeutralDeg = file.Version >= 7
                        ? Clamp(SafeFloat(r.NeutralDeg, 0f), 0f, ServoTravel)
                        : 0f;
                    // A loaded neutral is pulled inside the profile's own travel, so
                    // a file written before that rule cannot park outside the clamp.
                    ClampNeutral(c);
                    c.SpeedDegPerSec = SafeFloat(r.SpeedDegPerSec, c.SpeedDegPerSec);
                    c.AccelDegPerSec2 = SafeFloat(r.AccelDegPerSec2, c.AccelDegPerSec2);
                    c.TauMs = SafeFloat(r.TauMs, c.TauMs);
                    c.DeadbandDeg = SafeFloat(r.DeadbandDeg, c.DeadbandDeg);

                    if (file.Version >= 5)
                    {
                        c.SatEnabled = r.SatEnabled && IsValidSatSource(r.Index);
                        c.SatMin = Clamp(SafeFloat(r.SatMin, c.SatMin), 0f, ServoTravel);
                        c.SatMax = Clamp(SafeFloat(r.SatMax, c.SatMax), 0f, ServoTravel);
                        c.SatTarget = IsValidJointIndex(r.SatTarget)
                            ? r.SatTarget : DefaultSatTarget(r.Index);
                        c.SourceTailJoint = IsKnownJoint(r.SourceTailJoint)
                            ? r.SourceTailJoint : c.SourceTailJoint;
                        c.SourceHeadJoint = IsKnownJoint(r.SourceHeadJoint)
                            ? r.SourceHeadJoint : c.SourceHeadJoint;
                        c.TargetTailJoint = IsKnownJoint(r.TargetTailJoint)
                            ? r.TargetTailJoint : c.TargetTailJoint;
                        c.TargetHeadJoint = IsKnownJoint(r.TargetHeadJoint)
                            ? r.TargetHeadJoint : c.TargetHeadJoint;
                    }
                    applied++;
                }

                // Pins are per board: keep every map the file carries, then adopt the
                // entry for the board that is (or was last) attached. A profile that
                // does not describe it leaves the Pin column blank - the loom is the
                // one thing that must never be guessed.
                _devicePins = NormalizePins(file.Devices);
                string pinNote = string.Empty;
                if (!string.IsNullOrEmpty(ActiveMcuName))
                {
                    McuPinMap pins = ResolvePins(ActiveMcuName);
                    if (pins != null)
                    {
                        ApplyPins(pins);
                    }
                    else if (_devicePins.Length > 0)
                    {
                        // A named, loaded profile that does not describe this board:
                        // blank the column and say so. An empty Devices list is the
                        // version 8 upgrade path and keeps the live pins instead.
                        ApplyPins(null);
                        pinNote = "; no pin map for " + ActiveMcuName + " - fill the Pin column";
                    }
                }

                message = applied > 0
                    ? "Config loaded (" + applied + " servos)" +
                      (legacyNeck ? "; neck rows reset to the spec defaults" : "") + pinNote
                    : "Saved config had no usable rows";
                return applied > 0;
            }
            catch (Exception ex)
            {
                message = "Config load failed: " + ex.Message;
                return false;
            }
        }

        /// <summary>
        /// Trims the names, drops blank and duplicate entries and forces every pin
        /// into 0..255 or -1. A hand-edited file must not put a pin of 900 in the
        /// column.
        /// </summary>
        private static McuPinMap[] NormalizePins(McuPinMap[] maps)
        {
            if (maps == null || maps.Length == 0)
                return new McuPinMap[0];

            List<McuPinMap> kept = new List<McuPinMap>(maps.Length);
            for (int i = 0; i < maps.Length; i++)
            {
                McuPinMap map = maps[i];
                if (map == null || string.IsNullOrWhiteSpace(map.Name))
                    continue;

                map.Name = map.Name.Trim();
                if (map.Pins != null)
                {
                    for (int p = 0; p < map.Pins.Length; p++)
                    {
                        if (map.Pins[p] < 0 || map.Pins[p] > 255)
                            map.Pins[p] = -1;
                    }
                }

                bool duplicate = false;
                for (int k = 0; k < kept.Count; k++)
                {
                    if (string.Equals(kept[k].Name, map.Name, StringComparison.OrdinalIgnoreCase))
                    {
                        duplicate = true;
                        break;
                    }
                }
                if (!duplicate)
                    kept.Add(map);
            }
            return kept.ToArray();
        }

        /// <summary>
        /// The maps to write: every one the file already carried, with the live table
        /// replacing (or adding) the entry for the active board. Another board's map
        /// survives a save, which is the whole point of keeping them.
        /// </summary>
        private static McuPinMap[] MergePins(McuPinMap[] existing, McuPinMap live)
        {
            List<McuPinMap> next = new List<McuPinMap>();
            bool replaced = false;
            if (existing != null)
            {
                for (int i = 0; i < existing.Length; i++)
                {
                    if (existing[i] == null)
                        continue;
                    if (string.Equals(existing[i].Name, live.Name, StringComparison.OrdinalIgnoreCase))
                    {
                        if (!replaced)
                        {
                            next.Add(live);
                            replaced = true;
                        }
                        continue;
                    }
                    next.Add(existing[i]);
                }
            }
            if (!replaced)
                next.Add(live);
            return next.ToArray();
        }

        private static float SafeFloat(float value, float fallback)
        {
            if (float.IsNaN(value) || float.IsInfinity(value))
                return fallback;
            return value;
        }

        private static bool IsKnownJoint(ReferenceJoint joint)
        {
            return Enum.IsDefined(typeof(ReferenceJoint), joint);
        }

        private static bool IsValidJointIndex(int index)
        {
            return index >= 0 && index < ServoCount;
        }

        public static void ApplyConfigFromGrid(DataGridView grid)
        {
            int[] all = new int[ServoCount];
            for (int i = 0; i < ServoCount; i++)
                all[i] = i;
            ApplyConfigFromGrid(grid, all);
        }

        /// <summary>
        /// Copies the editable grid cells into the live config. Column order is
        /// fixed by the designer: 3 min remap, 4 max remap, 5 servo min,
        /// 6 servo max, 7 servo neutral angle, 8 speed, 9 accel, 10 tau,
        /// 11 dead, 12 sat on, 13 sat min, 14 sat max, 15 overflow target,
        /// 16-19 source/target joints.
        /// </summary>
        public static void ApplyConfigFromGrid(DataGridView grid, int[] activeServoIndices)
        {
            if (grid == null || activeServoIndices == null)
                return;

            for (int rowIndex = 0; rowIndex < grid.Rows.Count; rowIndex++)
            {
                DataGridViewRow row = grid.Rows[rowIndex];
                if (row.IsNewRow)
                    continue;

                int index = ReadInt(row.Cells[0].Value, -1);
                if (index < 0 || index >= ServoCount)
                    continue;
                if (Array.IndexOf(activeServoIndices, index) < 0)
                    continue;
                if (row.Cells.Count < 20)
                    continue;

                ServoConfig c = Servos[index];
                c.RemapMin = ReadFloat(row.Cells[3].Value, c.RemapMin);
                c.RemapMax = ReadFloat(row.Cells[4].Value, c.RemapMax);
                c.ServoMin = Clamp(ReadFloat(row.Cells[5].Value, c.ServoMin), 0f, ServoTravel);
                c.ServoMax = Clamp(ReadFloat(row.Cells[6].Value, c.ServoMax), 0f, ServoTravel);
                c.NeutralDeg = Clamp(ReadFloat(row.Cells[7].Value, c.NeutralDeg), 0f, ServoTravel);
                // Servo min/max is read above, so the neutral is clamped against the
                // travel the operator just set on the same row.
                ClampNeutral(c);
                c.SpeedDegPerSec = ReadFloat(row.Cells[8].Value, c.SpeedDegPerSec);
                c.AccelDegPerSec2 = ReadFloat(row.Cells[9].Value, c.AccelDegPerSec2);
                c.TauMs = ReadFloat(row.Cells[10].Value, c.TauMs);
                c.DeadbandDeg = ReadFloat(row.Cells[11].Value, c.DeadbandDeg);

                if (IsValidSatSource(index))
                {
                    c.SatEnabled = ReadBool(row.Cells[12].Value);
                    c.SatTarget = ReadSatTarget(row.Cells[15].Value,
                                                 DefaultSatTarget(index));

                    ReferenceJoint sourceTail, sourceHead, targetTail, targetHead;
                    DefaultVectors(index, out sourceTail, out sourceHead,
                                   out targetTail, out targetHead);

                    if (c.SatEnabled)
                    {
                        c.SatMin = Clamp(ReadFloat(row.Cells[13].Value, 0f), 0f, ServoTravel);
                        c.SatMax = Clamp(ReadFloat(row.Cells[14].Value, ServoTravel), 0f, ServoTravel);
                        if (c.SatMin > c.SatMax)
                        {
                            float swap = c.SatMin;
                            c.SatMin = c.SatMax;
                            c.SatMax = swap;
                        }

                        c.SourceTailJoint = ReadReferenceJoint(row.Cells[16].Value, sourceTail);
                        c.SourceHeadJoint = ReadReferenceJoint(row.Cells[17].Value, sourceHead);
                        c.TargetTailJoint = ReadReferenceJoint(row.Cells[18].Value, targetTail);
                        c.TargetHeadJoint = ReadReferenceJoint(row.Cells[19].Value, targetHead);
                    }
                    else
                    {
                        c.SatMin = 0f;
                        c.SatMax = 0f;
                        c.SourceTailJoint = sourceTail;
                        c.SourceHeadJoint = sourceHead;
                        c.TargetTailJoint = targetTail;
                        c.TargetHeadJoint = targetHead;
                    }
                }
                else
                {
                    c.SatEnabled = false;
                    c.SatMin = 0f;
                    c.SatMax = 0f;
                    c.SatTarget = -1;
                }

                // A remap with no width cannot describe a joint, and a soft range
                // that is upside down would silently clamp to a point.
                if (Math.Abs(c.RemapMax - c.RemapMin) < 1e-3f)
                    c.RemapMax = c.RemapMin + 1f;
                if (c.ServoMax < c.ServoMin)
                {
                    float swap = c.ServoMin;
                    c.ServoMin = c.ServoMax;
                    c.ServoMax = swap;
                }
            }

            // Pins are the loom, not the scope: every row is read, including a
            // channel whose part is excluded from the active mask. A blank cell is
            // -1, which is "this board's loom is unknown", never a guess.
            for (int rowIndex = 0; rowIndex < grid.Rows.Count; rowIndex++)
            {
                DataGridViewRow row = grid.Rows[rowIndex];
                if (row.IsNewRow || row.Cells.Count < 3)
                    continue;

                int index = ReadInt(row.Cells[0].Value, -1);
                if (index < 0 || index >= ServoCount)
                    continue;

                object cell = row.Cells[2].Value;
                bool blank = cell == null || cell.ToString().Trim().Length == 0;
                Servos[index].Pin = blank ? -1 : ClampInt(ReadInt(cell, -1));
            }
        }

        private static int ClampInt(int value)
        {
            if (value < 0 || value > 255)
                return -1;
            return value;
        }

        /// <summary>Reads the Overflow to combo (a servo name) back into an index.</summary>
        private static int ReadSatTarget(object value, int fallback)
        {
            string name = Convert.ToString(value);
            if (!string.IsNullOrEmpty(name))
            {
                for (int i = 0; i < ServoCount; i++)
                {
                    if (string.Equals(Servos[i].Name, name, StringComparison.Ordinal))
                        return i;
                }
            }
            return fallback;
        }

        private static int ReadInt(object value, int fallback)
        {
            int result;
            if (value == null || !int.TryParse(value.ToString(), out result))
                return fallback;
            return result;
        }

        private static float ReadFloat(object value, float fallback)
        {
            float result;
            if (value == null || !float.TryParse(value.ToString(), out result))
                return fallback;
            return result;
        }

        private static bool ReadBool(object value)
        {
            if (value == null)
                return false;
            bool result;
            if (bool.TryParse(value.ToString(), out result))
                return result;
            return Convert.ToString(value).Trim() == "1";
        }

        private static ReferenceJoint ReadReferenceJoint(object value, ReferenceJoint fallback)
        {
            string text = Convert.ToString(value);
            if (!string.IsNullOrEmpty(text))
            {
                ReferenceJoint[] joints = ReferenceConfig.Joints;
                for (int i = 0; i < joints.Length; i++)
                {
                    if (string.Equals(ReferenceConfig.DisplayName(joints[i]), text,
                                      StringComparison.Ordinal))
                        return joints[i];
                }
            }
            return fallback;
        }

        /// <summary>
        /// Defaults describe the joint, not the mounting: every channel reads the
        /// joint's own angle from -90 to +90 onto servo 0..180, and the right-hand
        /// servos are mounted mirrored, so their remap is written the other way
        /// round. The soft travel starts at the full 0..180 and is narrowed per
        /// joint from the grid.
        /// </summary>
        private static ServoConfig[] BuildServos()
        {
            ServoConfig[] s = new ServoConfig[ServoCount];

            // Physical layout order: neck (yaw, lower pair, upper pair), then the
            // right arm, then the left. "Right"/"Left" name the side of the servo,
            // not the viewer's side. Pins travel with the joint, so only the index
            // moves - the sketch's servoPins[] carries the same permutation.
            AddNeck(s, ServoIndex.NeckYaw, "Neck Yaw", 9, false, 90f);
            AddNeck(s, ServoIndex.NeckLowerRight, "Neck Lower Right", 5, true, 0f);
            AddNeck(s, ServoIndex.NeckLowerLeft, "Neck Lower Left", 6, false, 180f);
            AddNeck(s, ServoIndex.NeckUpperRight, "Neck Upper Right", 10, true, 0f);
            AddNeck(s, ServoIndex.NeckUpperLeft, "Neck Upper Left", 11, false, 180f);

            Add(s, ServoIndex.RShoulderPitch, "R Shoulder Pitch", 33, true);
            Add(s, ServoIndex.RShoulderYaw, "R Shoulder Yaw", 32, true);
            Add(s, ServoIndex.RShoulderRoll, "R Shoulder Roll", 34, true);

            Add(s, ServoIndex.LShoulderPitch, "L Shoulder Pitch", 26, false);
            Add(s, ServoIndex.LShoulderYaw, "L Shoulder Yaw", 25, false);
            Add(s, ServoIndex.LShoulderRoll, "L Shoulder Roll", 27, false);

            Add(s, ServoIndex.RElbowPitch, "R Elbow Pitch", 35, true);
            Add(s, ServoIndex.RElbowRoll, "R Elbow Roll", 36, true);

            Add(s, ServoIndex.LElbowPitch, "L Elbow Pitch", 28, false);
            Add(s, ServoIndex.LElbowRoll, "L Elbow Roll", 29, false);

            Add(s, ServoIndex.RWristPitch, "R Wrist Pitch", 37, true);
            Add(s, ServoIndex.RWristYaw, "R Wrist Yaw", 38, true);

            foreach (ServoIndex wrist in new[] { ServoIndex.RWristPitch, ServoIndex.RWristYaw })
            {
                s[(int)wrist].NeutralDeg = 90f;
                ClampNeutral(s[(int)wrist]);
            }

            Add(s, ServoIndex.LWristPitch, "L Wrist Pitch", 30, false);
            Add(s, ServoIndex.LWristYaw, "L Wrist Yaw", 31, false);

            foreach (ServoIndex wrist in new[] { ServoIndex.LWristPitch, ServoIndex.LWristYaw })
            {
                s[(int)wrist].NeutralDeg = 90f;
                ClampNeutral(s[(int)wrist]);
            }

            // Saturation is a soft constraint that lives inside the 0..180 clamp, so
            // the excess has somewhere to go: the elbow roll gives up everything
            // outside 5..175 (about +/-85 degrees of forearm twist) and the excess is
            // carried by the same-side shoulder roll.
            EnableElbowRollSaturation(s, ServoIndex.RElbowRoll, ServoIndex.RShoulderRoll);
            EnableElbowRollSaturation(s, ServoIndex.LElbowRoll, ServoIndex.LShoulderRoll);
            return s;
        }

        private static void EnableElbowRollSaturation(ServoConfig[] s, ServoIndex source,
                                                       ServoIndex target)
        {
            ServoConfig c = s[(int)source];
            c.SatEnabled = true;
            c.SatMin = 5f;
            c.SatMax = 175f;
            c.SatTarget = (int)target;
        }

        private static void Add(ServoConfig[] s, ServoIndex index, string name,
                                int pin, bool mirrored)
        {
            ServoConfig c = new ServoConfig();
            c.Index = (int)index;
            c.Name = name;
            c.Pin = pin;

            // Mirrored mounts run the other way: the joint angle that reaches
            // servo 0 is the one that reaches 180 on the other side.
            c.RemapMin = mirrored ? 90f : -90f;
            c.RemapMax = mirrored ? -90f : 90f;
            c.ServoMin = 0f;
            c.ServoMax = ServoTravel;
            // Right-hand channels are mirrored and park at 0, left-hand channels park
            // at 180. Neutral is a raw servo degree, so it is not remapped.
            c.NeutralDeg = mirrored ? 0f : ServoTravel;

            c.SpeedDegPerSec = 45f;
            c.AccelDegPerSec2 = 300f;
            c.TauMs = 120f;
            c.DeadbandDeg = 0.5f;

            c.SatEnabled = false;
            c.SatMin = 0f;
            c.SatMax = ServoTravel;
            c.SatTarget = DefaultSatTarget((int)index);

            ReferenceJoint sourceTail, sourceHead, targetTail, targetHead;
            DefaultVectors((int)index, out sourceTail, out sourceHead,
                           out targetTail, out targetHead);
            c.SourceTailJoint = sourceTail;
            c.SourceHeadJoint = sourceHead;
            c.TargetTailJoint = targetTail;
            c.TargetHeadJoint = targetHead;
            s[(int)index] = c;
        }

        /// <summary>
        /// One neck channel. The neck is a differential mechanism, so its
        /// channels carry the mix offset in servo degrees from centre instead of
        /// a joint angle: the -90..+90 remap turns 0 into 90 and the soft travel
        /// is the only per-servo limit. Speed, tau and deadband reproduce the
        /// mechanism's own 1 degree per 10 ms ramp and 0.3 degree resend.
        /// </summary>
        private static void AddNeck(ServoConfig[] s, ServoIndex index, string name,
                                    int pin, bool mirrored, float neutral)
        {
            // The neck carries the mix offset in servo degrees from centre rather than
            // a joint angle. It now follows the same rules as every other channel -
            // 0..180 travel, 45 / 300 / 120 / 0.5 - so only the neutral differs.
            Add(s, index, name, pin, mirrored);
            s[(int)index].NeutralDeg = neutral;
        }

        /// <summary>True for the five neck channels, in either stage.</summary>
        public static bool IsNeckChannel(int index)
        {
            return index == (int)ServoIndex.NeckYaw ||
                   index == (int)ServoIndex.NeckLowerRight ||
                   index == (int)ServoIndex.NeckLowerLeft ||
                   index == (int)ServoIndex.NeckUpperRight ||
                   index == (int)ServoIndex.NeckUpperLeft;
        }

        /// <summary>
        /// Restores the neck rows to the defaults this build ships. Used when a
        /// saved file predates the five-servo neck: its three rows described a
        /// linkage that no longer exists, and the neck is calibrated by the
        /// mechanism's travel limits rather than by a per-joint remap.
        /// </summary>
        public static void ApplyNeckDefaults()
        {
            for (int i = 0; i < NeckDefaults.Length; i++)
            {
                ServoConfig from = NeckDefaults[i];
                if (from == null)
                    continue;
                ServoConfig to = Servos[from.Index];
                to.RemapMin = from.RemapMin;
                to.RemapMax = from.RemapMax;
                to.ServoMin = from.ServoMin;
                to.ServoMax = from.ServoMax;
                to.NeutralDeg = from.NeutralDeg;
                ClampNeutral(to);
                to.SpeedDegPerSec = from.SpeedDegPerSec;
                to.AccelDegPerSec2 = from.AccelDegPerSec2;
                to.TauMs = from.TauMs;
                to.DeadbandDeg = from.DeadbandDeg;
                to.SatEnabled = from.SatEnabled;
                to.SatMin = from.SatMin;
                to.SatMax = from.SatMax;
                to.SatTarget = from.SatTarget;
            }
        }

        /// <summary>The five neck rows as this build builds them.</summary>
        private static ServoConfig[] CaptureNeckDefaults()
        {
            ServoConfig[] all = BuildServos();
            return new ServoConfig[]
            {
                all[(int)ServoIndex.NeckYaw],
                all[(int)ServoIndex.NeckLowerRight],
                all[(int)ServoIndex.NeckLowerLeft],
                all[(int)ServoIndex.NeckUpperRight],
                all[(int)ServoIndex.NeckUpperLeft]
            };
        }
    }
}
