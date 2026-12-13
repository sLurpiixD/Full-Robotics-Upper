// System: S1 Application Shell & Theme - per-build settings folder and file.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Windows.Forms;
using System.Xml;
using System.Xml.Serialization;

namespace robotics_control
{
    /// <summary>
    /// Where this build keeps its own settings. Each EXE owns the folder it runs
    /// from - <c>bin\Demos</c> for the final build, <c>bin\Demos\placeholder</c> for
    /// the placeholder - so the two never share or overwrite each other's persisted
    /// state. The servo config library in <c>bin\Demos\servo-config</c> is the only
    /// store they have in common, and it is read-only from the program's side.
    ///
    /// The files are data, not build output: the build never writes or clears them.
    /// </summary>
    internal static class AppPaths
    {
        /// <summary>The folder this EXE runs from.</summary>
        public static string DataFolder
        {
            get { return Application.StartupPath; }
        }

        public static string DataFile(string fileName)
        {
            return Path.Combine(DataFolder, fileName);
        }

        /// <summary>Where the previous revision kept the same settings, per user.</summary>
        private static string LegacyFolder
        {
            get
            {
                return Path.Combine(
                    Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                    "KinectMotionLab");
            }
        }

        /// <summary>
        /// The first existing copy of an older single-purpose file: this build's own
        /// folder first, then the old per-user folder. Null when neither exists.
        /// </summary>
        public static string FindLegacy(string fileName)
        {
            if (string.IsNullOrEmpty(fileName))
                return null;
            try
            {
                string beside = DataFile(fileName);
                if (File.Exists(beside))
                    return beside;

                string perUser = Path.Combine(LegacyFolder, fileName);
                if (File.Exists(perUser))
                    return perUser;
            }
            catch (Exception)
            {
            }
            return null;
        }
    }

    /// <summary>
    /// Kinect Config's persisted values, kept as one section of this build's
    /// settings file. The neutral buffer is the only value here today: how long a
    /// part may stay unobservable before the arm parks on its servo neutral. It is
    /// in milliseconds because the sensor's dropouts are irregular, not frame
    /// aligned, and a fixed frame count was parking limbs under normal tracking.
    /// </summary>
    public sealed class KinectSettingsRecord
    {
        public int Version = 1;

        /// <summary>Milliseconds a part is held before it parks. 500 by default.</summary>
        public int NeutralHoldMs = 500;
    }

    /// <summary>
    /// This build's one settings file: <c>app-settings.xml</c>, beside the EXE. It
    /// holds theme and flips, the reference joints, the solver tunables, the skeleton
    /// colours, the copied servo config, the COM port and the last library profile,
    /// so a build has one file to back up, copy or delete.
    ///
    /// Each subsystem keeps its own serializable record and its own versioning; the
    /// file is only the container, and it carries a section per subsystem. A missing
    /// section is not an error - the subsystem falls back to its defaults, or, the
    /// first time this build runs, to the single-purpose file the previous revision
    /// wrote.
    /// </summary>
    internal static class AppStore
    {
        public const string FileName = "app-settings.xml";
        public const string DefaultsFileName = "app-settings.default.xml";
        public const string RootName = "app-settings";

        public static string FilePath
        {
            get { return AppPaths.DataFile(FileName); }
        }

        /// <summary>Port the serial link reopens on. Empty when none was chosen.</summary>
        public static string ComPort
        {
            get { return ReadAttribute("comPort"); }
            set { WriteAttribute("comPort", value ?? string.Empty); }
        }

        /// <summary>Baud rate the serial link reopens on. 0 when none was chosen.</summary>
        public static int BaudRate
        {
            get
            {
                int value;
                if (!int.TryParse(ReadAttribute("baud"), out value))
                    return 0;
                return value > 0 ? value : 0;
            }
            set { WriteAttribute("baud", value.ToString(CultureInfo.InvariantCulture)); }
        }

        /// <summary>
        /// The board the saved pin table belongs to, as the port scan names it
        /// ("Arduino Mega 2560"). It is what lets a launch with no board attached
        /// still show that board's pins instead of blanking them.
        /// </summary>
        public static string McuName
        {
            get { return ReadAttribute("mcu"); }
            set { WriteAttribute("mcu", value ?? string.Empty); }
        }

        /// <summary>The file a build's first run saves as its known-good defaults.</summary>
        public static string DefaultsFilePath
        {
            get { return AppPaths.DataFile(DefaultsFileName); }
        }

        /// <summary>
        /// Copies the live settings to the defaults file the first time, so "reset all"
        /// has a known-good snapshot to restore. Never overwrites an existing one.
        /// </summary>
        public static void EnsureDefaultsFile()
        {
            try
            {
                string live = FilePath;
                string defaults = DefaultsFilePath;
                if (File.Exists(defaults) || !File.Exists(live))
                    return;
                File.Copy(live, defaults);
            }
            catch (Exception)
            {
            }
        }

        /// <summary>
        /// Puts every setting back to the defaults snapshot. The live file is kept as
        /// <c>.bak</c> first, so a reset is recoverable; when there is no snapshot the
        /// live file is removed and every store falls back to the values compiled in.
        /// Takes effect on the next launch.
        /// </summary>
        public static bool ResetAll(out string message)
        {
            try
            {
                string live = FilePath;
                string backup = Path.Combine(AppPaths.DataFolder, "app-settings.bak.xml");
                if (File.Exists(live))
                    File.Copy(live, backup, true);

                if (File.Exists(DefaultsFilePath))
                {
                    File.Copy(DefaultsFilePath, live, true);
                    message = "Settings restored from " + DefaultsFileName + " - restart to apply";
                }
                else if (File.Exists(live))
                {
                    File.Delete(live);
                    message = "Settings cleared - restart to apply the defaults";
                }
                else
                {
                    message = "Already on the defaults";
                }
                return true;
            }
            catch (Exception ex)
            {
                message = "Reset failed: " + ex.Message;
                return false;
            }
        }

        /// <summary>Writes the live settings out as the new defaults snapshot.</summary>
        public static bool SaveAsDefaults(out string message)
        {
            try
            {
                string live = FilePath;
                if (!File.Exists(live))
                {
                    message = "No settings saved yet";
                    return false;
                }
                File.Copy(live, DefaultsFilePath, true);
                message = "Saved " + DefaultsFileName;
                return true;
            }
            catch (Exception ex)
            {
                message = "Save defaults failed: " + ex.Message;
                return false;
            }
        }

        /// <summary>
        /// Reads one subsystem's record. When the section is absent the previous
        /// revision's single-purpose file is read instead and copied in, so upgrading
        /// loses nothing. Returns null when there is nothing to restore.
        /// </summary>
        public static T ReadSection<T>(string section, params string[] legacyFiles) where T : class
        {
            AppSettingsFile file = Load();

            XmlElement element = FindSection(file, section);
            if (element != null)
            {
                T restored = Deserialize<T>(element);
                if (restored != null)
                    return restored;
            }

            if (legacyFiles == null)
                return null;

            for (int i = 0; i < legacyFiles.Length; i++)
            {
                string path = AppPaths.FindLegacy(legacyFiles[i]);
                if (path == null)
                    continue;

                try
                {
                    XmlSerializer serializer = new XmlSerializer(typeof(T));
                    using (FileStream stream = File.OpenRead(path))
                    {
                        T legacy = serializer.Deserialize(stream) as T;
                        if (legacy != null)
                        {
                            WriteSection(section, legacy);
                            Program.LogMessage("Settings: migrated " + legacyFiles[i]);
                            return legacy;
                        }
                    }
                }
                catch (Exception)
                {
                    // A damaged legacy file is ignored; the defaults take over.
                }
            }

            return null;
        }

        /// <summary>
        /// Writes one section and leaves every other section in place. A failed write
        /// is swallowed: losing a preference must never take the window down.
        /// </summary>
        public static void WriteSection(string section, object value)
        {
            if (string.IsNullOrEmpty(section) || value == null)
                return;

            try
            {
                AppSettingsFile file = Load();
                XmlElement element = Serialize(value, section);
                if (element == null)
                    return;

                // Rebuild the array rather than touching the DOM: the old sections
                // belong to the document that was read, the new one to a fresh
                // document, and the serializer writes both as they stand.
                file.Sections = MergeSections(file.Sections, section, element);
                Save(file);
            }
            catch (Exception)
            {
            }
        }

        public static string ReadAttribute(string name)
        {
            AppSettingsFile file = Load();
            if (string.Equals(name, "comPort", StringComparison.Ordinal))
                return file.ComPort;
            if (string.Equals(name, "selectedConfig", StringComparison.Ordinal))
                return file.SelectedConfig;
            if (string.Equals(name, "baud", StringComparison.Ordinal))
                return file.Baud;
            if (string.Equals(name, "mcu", StringComparison.Ordinal))
                return file.Mcu;
            if (string.Equals(name, "selectedSweep", StringComparison.Ordinal))
                return file.SelectedSweep;
            return null;
        }

        public static void WriteAttribute(string name, string value)
        {
            try
            {
                AppSettingsFile file = Load();
                if (string.Equals(name, "comPort", StringComparison.Ordinal))
                    file.ComPort = value;
                else if (string.Equals(name, "selectedConfig", StringComparison.Ordinal))
                    file.SelectedConfig = value;
                else if (string.Equals(name, "baud", StringComparison.Ordinal))
                    file.Baud = value;
                else if (string.Equals(name, "mcu", StringComparison.Ordinal))
                    file.Mcu = value;
                else if (string.Equals(name, "selectedSweep", StringComparison.Ordinal))
                    file.SelectedSweep = value;
                else
                    return;
                Save(file);
            }
            catch (Exception)
            {
            }
        }

        // ------------------------------------------------------------------

        private static AppSettingsFile Load()
        {
            try
            {
                string path = FilePath;
                if (File.Exists(path))
                {
                    XmlSerializer serializer = new XmlSerializer(typeof(AppSettingsFile));
                    using (FileStream stream = File.OpenRead(path))
                    {
                        AppSettingsFile file = serializer.Deserialize(stream) as AppSettingsFile;
                        if (file != null)
                            return file;
                    }
                }
            }
            catch (Exception)
            {
                // A damaged file is replaced on the next save.
            }

            AppSettingsFile fresh = new AppSettingsFile();
            fresh.Version = 1;
            return fresh;
        }

        private static void Save(AppSettingsFile file)
        {
            string path = FilePath;
            Directory.CreateDirectory(Path.GetDirectoryName(path));

            XmlSerializer serializer = new XmlSerializer(typeof(AppSettingsFile));
            using (FileStream stream = File.Create(path))
                serializer.Serialize(stream, file);
        }

        private static XmlElement FindSection(AppSettingsFile file, string section)
        {
            if (file == null || file.Sections == null)
                return null;
            for (int i = 0; i < file.Sections.Length; i++)
            {
                XmlElement candidate = file.Sections[i];
                if (candidate != null &&
                    string.Equals(candidate.LocalName, section, StringComparison.Ordinal))
                    return candidate;
            }
            return null;
        }

        private static T Deserialize<T>(XmlElement element) where T : class
        {
            try
            {
                // The container names each element after its subsystem, so the root
                // must be renamed back to what the serializer expects - its own
                // [XmlRoot] when it has one - before the section can be read.
                XmlDocument copy = new XmlDocument();
                XmlElement root = copy.CreateElement(RootNameOf(typeof(T)));
                for (int i = 0; i < element.ChildNodes.Count; i++)
                    root.AppendChild(copy.ImportNode(element.ChildNodes[i], true));

                XmlSerializer serializer = new XmlSerializer(typeof(T));
                using (XmlNodeReader reader = new XmlNodeReader(root))
                    return serializer.Deserialize(reader) as T;
            }
            catch (Exception)
            {
                return null;
            }
        }

        /// <summary>The element name a subsystem's own serializer writes.</summary>
        private static string RootNameOf(Type type)
        {
            object[] declared = type.GetCustomAttributes(typeof(XmlRootAttribute), true);
            if (declared.Length > 0)
            {
                XmlRootAttribute root = declared[0] as XmlRootAttribute;
                if (root != null && !string.IsNullOrEmpty(root.ElementName))
                    return root.ElementName;
            }
            return type.Name;
        }

        private static XmlElement Serialize(object value, string section)
        {
            try
            {
                XmlSerializer serializer = new XmlSerializer(value.GetType());
                XmlDocument document = new XmlDocument();
                using (MemoryStream stream = new MemoryStream())
                {
                    serializer.Serialize(stream, value);
                    stream.Position = 0;
                    document.Load(stream);
                }

                XmlElement element = document.DocumentElement;
                if (element == null)
                    return null;

                // The section name is the container's contract, so it is set here
                // rather than by each subsystem's own [XmlRoot].
                XmlElement renamed = document.CreateElement(section);
                if (element.Attributes != null)
                {
                    for (int i = 0; i < element.Attributes.Count; i++)
                    {
                        XmlAttribute attribute = element.Attributes[i];
                        renamed.SetAttribute(attribute.Name, attribute.Value);
                    }
                }
                while (element.HasChildNodes)
                    renamed.AppendChild(element.FirstChild);

                return renamed;
            }
            catch (Exception)
            {
                return null;
            }
        }

        private static XmlElement[] MergeSections(XmlElement[] sections, string section,
                                                 XmlElement element)
        {
            int count = sections == null ? 0 : sections.Length;
            List<XmlElement> next = new List<XmlElement>(count + 1);
            bool replaced = false;

            for (int i = 0; i < count; i++)
            {
                XmlElement candidate = sections[i];
                if (candidate == null)
                    continue;

                if (string.Equals(candidate.LocalName, section, StringComparison.Ordinal))
                {
                    next.Add(element);
                    replaced = true;
                }
                else
                {
                    next.Add(candidate);
                }
            }

            if (!replaced)
                next.Add(element);
            return next.ToArray();
        }
    }

    /// <summary>
    /// The settings container. Every subsystem stays a typed section, so adding one
    /// never changes another's format.
    /// </summary>
    [XmlRoot(AppStore.RootName)]
    public sealed class AppSettingsFile
    {
        [XmlAttribute("version")]
        public int Version = 1;

        [XmlAttribute("comPort")]
        public string ComPort;

        [XmlAttribute("selectedConfig")]
        public string SelectedConfig;

        [XmlAttribute("baud")]
        public string Baud;

        [XmlAttribute("mcu")]
        public string Mcu;

        [XmlAttribute("selectedSweep")]
        public string SelectedSweep;

        [XmlAnyElement]
        public XmlElement[] Sections;
    }
}
