using System;
using System.Drawing;
using System.IO;
using System.Reflection;
using System.Runtime.InteropServices;
using System.Windows.Forms;
using System.Xml.Serialization;
using Microsoft.Win32;

namespace robotics_control
{
    /// <summary>
    /// Small OS-driven colour set. Light mode comes from the standard Windows
    /// system colours, dark mode uses a neutral charcoal palette, and selection
    /// uses the Windows accent colour. High contrast always defers to the OS.
    /// </summary>
    public sealed class UiPalette
    {
        public Color Canvas { get; private set; }
        public Color Chrome { get; private set; }
        public Color Surface { get; private set; }
        public Color SurfaceAlt { get; private set; }
        public Color Divider { get; private set; }
        public Color Text { get; private set; }
        public Color TextMuted { get; private set; }
        public Color Accent { get; private set; }
        public Color Warning { get; private set; }
        public Color Success { get; private set; }
        public Color Info { get; private set; }
        public Color Danger { get; private set; }
        public Color Selection { get; private set; }
        public Color SelectionText { get; private set; }
        public Color GridHeader { get; private set; }
        public Color GridAlternate { get; private set; }
        public Color Track { get; private set; }
        public Color Thumb { get; private set; }
        public Color Overlay { get; private set; }

        private UiPalette()
        {
        }

        internal static UiPalette CreateLight(Color accent)
        {
            Color ocean = Color.FromArgb(43, 108, 163);
            Color surface = Color.FromArgb(255, 255, 255);
            Color surfaceAlt = Color.FromArgb(238, 245, 251);
            return new UiPalette
            {
                Canvas = Color.FromArgb(234, 242, 248),
                Chrome = Color.FromArgb(214, 230, 242),
                Surface = surface,
                SurfaceAlt = surfaceAlt,
                Divider = Color.FromArgb(148, 184, 214),
                Text = Color.FromArgb(15, 23, 42),
                TextMuted = Color.FromArgb(71, 85, 105),
                Accent = ocean,
                Warning = Color.FromArgb(180, 83, 9),
                Success = Color.FromArgb(14, 122, 95),
                Info = ocean,
                Danger = Color.FromArgb(196, 43, 28),
                Selection = ocean,
                SelectionText = Color.White,
                GridHeader = Color.FromArgb(214, 230, 242),
                GridAlternate = surfaceAlt,
                Track = Color.FromArgb(186, 210, 230),
                Thumb = Color.FromArgb(100, 140, 175),
                Overlay = Color.FromArgb(190, 234, 242, 248)
            };
        }

        /// <summary>Deep Ocean & Ice-Cyan palette inspired by the Canva GUI design.</summary>
        internal static UiPalette CreateDark(Color accent)
        {
            Color iceAccent = Color.FromArgb(91, 164, 217);
            Color canvas = Color.FromArgb(14, 34, 56);
            Color surface = Color.FromArgb(20, 49, 79);
            Color surfaceAlt = Color.FromArgb(30, 68, 104);
            return new UiPalette
            {
                Canvas = canvas,
                Chrome = Color.FromArgb(11, 28, 46),
                Surface = surface,
                SurfaceAlt = surfaceAlt,
                Divider = Color.FromArgb(148, 184, 214),
                Text = Color.FromArgb(245, 249, 255),
                TextMuted = Color.FromArgb(176, 204, 230),
                Accent = iceAccent,
                Warning = Color.FromArgb(251, 191, 36),
                Success = Color.FromArgb(52, 211, 153),
                Info = Color.FromArgb(125, 211, 252),
                Danger = Color.FromArgb(239, 68, 68),
                Selection = iceAccent,
                SelectionText = Color.FromArgb(10, 22, 36),
                GridHeader = Color.FromArgb(26, 62, 97),
                GridAlternate = Color.FromArgb(28, 62, 94),
                Track = Color.FromArgb(35, 76, 115),
                Thumb = Color.FromArgb(110, 155, 195),
                Overlay = Color.FromArgb(180, 10, 24, 40)
            };
        }

        internal static UiPalette CreateSystemHighContrast()
        {
            return new UiPalette
            {
                Canvas = SystemColors.Window,
                Chrome = SystemColors.Control,
                Surface = SystemColors.Window,
                SurfaceAlt = SystemColors.Control,
                Divider = SystemColors.ControlDark,
                Text = SystemColors.WindowText,
                TextMuted = SystemColors.WindowText,
                Accent = SystemColors.Highlight,
                Warning = SystemColors.Highlight,
                Success = SystemColors.Highlight,
                Info = SystemColors.HotTrack,
                Danger = SystemColors.WindowText,
                Selection = SystemColors.Highlight,
                SelectionText = SystemColors.HighlightText,
                GridHeader = SystemColors.Control,
                GridAlternate = SystemColors.Window,
                Track = SystemColors.ControlDark,
                Thumb = SystemColors.Highlight,
                Overlay = Color.FromArgb(200, SystemColors.Window)
            };
        }
    }

    /// <summary>How the application chooses its palette.</summary>
    public enum UiThemeMode
    {
        System,
        Light,
        Dark
    }

    /// <summary>
    /// Follows the Windows light/dark setting and accent colour. The Advanced
    /// tab can override the OS choice with Light or Dark.
    /// </summary>
    public static class UiTheme
    {
        private const string PersonalizeKey =
            @"Software\Microsoft\Windows\CurrentVersion\Themes\Personalize";

        private static UiPalette _current;
        private static bool _systemDark;
        private static UiThemeMode _mode = UiThemeMode.System;
        private static bool _flip2D;
        private static bool _flip3D;

        public static event EventHandler Changed;

        public static UiPalette Current
        {
            get
            {
                if (_current == null)
                    Refresh();
                return _current;
            }
        }

        public static UiThemeMode Mode
        {
            get { return _mode; }
            set
            {
                if (_mode == value)
                    return;
                _mode = value;
                Save();
                Refresh();
            }
        }

        public static bool Flip2D
        {
            get { return _flip2D; }
            set
            {
                if (_flip2D == value)
                    return;
                _flip2D = value;
                Save();
            }
        }

        public static bool Flip3D
        {
            get { return _flip3D; }
            set
            {
                if (_flip3D == value)
                    return;
                _flip3D = value;
                Save();
            }
        }

        public static bool IsDark
        {
            get
            {
                if (SystemInformation.HighContrast)
                    return false;
                if (_mode == UiThemeMode.Dark)
                    return true;
                if (_mode == UiThemeMode.Light)
                    return false;
                return _systemDark;
            }
        }

        /// <summary>Where the palette choice is stored: this build's settings file.</summary>
        public static string ConfigPath
        {
            get { return AppStore.FilePath; }
        }

        public static void Initialize()
        {
            _mode = UiThemeMode.System;
            _flip2D = true;
            _flip3D = false;

            try
            {
                UiThemeSettings settings =
                    AppStore.ReadSection<UiThemeSettings>("theme", "ui-config.xml");
                if (settings != null)
                {
                    _mode = settings.Mode;
                    _flip2D = settings.Flip2D;
                    // Flip 3D is deliberately not restored: every launch starts on
                    // the unflipped view, which is the correct one for reading the
                    // compass. The Advanced box still toggles it for the session.
                    _flip3D = false;
                }
            }
            catch (Exception)
            {
                _mode = UiThemeMode.System;
            }

            Refresh();
            Program.LogMessage("Theme: " + Describe());
        }

        public static void Refresh()
        {
            _systemDark = ReadSystemDark();
            Color accent = ReadAccentColor();

            UiPalette next = SystemInformation.HighContrast
                ? UiPalette.CreateSystemHighContrast()
                : (IsDark
                    ? UiPalette.CreateDark(accent)
                    : UiPalette.CreateLight(accent));

            // WM_SETTINGCHANGE is broadcast for unrelated system changes.
            // Repainting the whole window for an identical palette is pure
            // flicker, so only publish a real colour change.
            if (_current != null && SamePalette(_current, next))
                return;

            _current = next;
            if (Changed != null)
                Changed(null, EventArgs.Empty);
        }

        private static bool SamePalette(UiPalette a, UiPalette b)
        {
            return a.Canvas == b.Canvas && a.Chrome == b.Chrome &&
                   a.Surface == b.Surface && a.SurfaceAlt == b.SurfaceAlt &&
                   a.Divider == b.Divider && a.Text == b.Text &&
                   a.TextMuted == b.TextMuted && a.Accent == b.Accent &&
                   a.Warning == b.Warning && a.Success == b.Success &&
                   a.Info == b.Info && a.Danger == b.Danger &&
                   a.Selection == b.Selection && a.SelectionText == b.SelectionText &&
                   a.GridHeader == b.GridHeader && a.GridAlternate == b.GridAlternate &&
                   a.Track == b.Track && a.Thumb == b.Thumb && a.Overlay == b.Overlay;
        }

        public static string Describe()
        {
            string mode = SystemInformation.HighContrast
                ? "High contrast"
                : (IsDark ? "Dark" : "Light");
            return mode + " (" + _mode + ")";
        }

        public static Color ContrastText(Color background)
        {
            int luminance = (background.R * 299 + background.G * 587 +
                             background.B * 114) / 1000;
            return luminance > 150 ? Color.Black : Color.White;
        }

        private static void Save()
        {
            try
            {
                UiThemeSettings settings = new UiThemeSettings();
                settings.Mode = _mode;
                settings.Flip2D = _flip2D;
                settings.Flip3D = _flip3D;
                AppStore.WriteSection("theme", settings);
            }
            catch (Exception)
            {
                // Appearance is cosmetic; never fail the app over it.
            }
        }

        private static bool ReadSystemDark()
        {
            try
            {
                using (RegistryKey key = Registry.CurrentUser.OpenSubKey(PersonalizeKey))
                {
                    object value = key == null ? null : key.GetValue("AppsUseLightTheme");
                    return value is int && (int)value == 0;
                }
            }
            catch (Exception)
            {
                return false;
            }
        }

        private static Color ReadAccentColor()
        {
            try
            {
                uint color;
                bool opaque;
                if (DwmGetColorizationColor(out color, out opaque) == 0)
                {
                    int rgb = (int)(color & 0x00FFFFFFu);
                    return Color.FromArgb(255,
                        (rgb >> 16) & 0xFF, (rgb >> 8) & 0xFF, rgb & 0xFF);
                }
            }
            catch (Exception)
            {
                // Fall through to the system highlight colour.
            }
            return SystemColors.Highlight;
        }

        [DllImport("dwmapi.dll")]
        private static extern int DwmGetColorizationColor(out uint colorizationColor,
                                                           out bool colorizationOpaqueBlend);
    }

    /// <summary>Persisted appearance override from the Advanced tab.</summary>
    public class UiThemeSettings
    {
        public UiThemeMode Mode { get; set; }
        public bool Flip2D { get; set; }
        public bool Flip3D { get; set; }
    }

    /// <summary>
    /// Shared painting helpers. DoubleBuffered is a protected WinForms property,
    /// so designer controls that are not subclasses are switched on by reflection.
    /// </summary>
    internal static class UiPaint
    {
        public static void EnableDoubleBuffer(Control control)
        {
            if (control == null)
                return;

            try
            {
                PropertyInfo property = typeof(Control).GetProperty(
                    "DoubleBuffered", BindingFlags.Instance | BindingFlags.NonPublic);
                if (property != null)
                    property.SetValue(control, true, null);
            }
            catch (Exception)
            {
                // Flicker reduction is cosmetic only.
            }
        }
    }
}
