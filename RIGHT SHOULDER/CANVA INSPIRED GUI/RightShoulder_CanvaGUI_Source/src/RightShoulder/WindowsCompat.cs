using System;
using System.Collections.Generic;
using System.IO;
using System.Drawing;
using System.Drawing.Text;
using System.Runtime.InteropServices;

namespace robotics_control
{
    /// <summary>
    /// Windows 8.1+ compatibility layer.
    ///
    /// Optional Win32 entry points are resolved with LoadLibrary/GetProcAddress at
    /// runtime, so a Windows build that does not export a function degrades to a
    /// no-op instead of throwing EntryPointNotFoundException. Nothing here writes
    /// to or replaces a system DLL.
    /// </summary>
    internal static class WindowsCompat
    {
        // Windows 8.0 = 6.2, Windows 8.1 = 6.3, Windows 10/11 = 10.0 build N.
        public static readonly Version OsVersion = DetectVersion();

        public static bool IsWindows81OrNewer
        {
            get { return OsVersion >= new Version(6, 3); }
        }

        public static bool IsWindows10OrNewer
        {
            get { return OsVersion.Major >= 10; }
        }

        public static bool SupportsDarkTitleBar
        {
            get { return OsVersion >= new Version(10, 0, 17763); }
        }

        public static bool SupportsCaptionColor
        {
            get { return OsVersion >= new Version(10, 0, 22000); }
        }

        public static bool SupportsRoundedCorners
        {
            get { return OsVersion >= new Version(10, 0, 22000); }
        }

        public static bool SupportsPerMonitorDpi
        {
            get { return IsWindows81OrNewer; }
        }

        public static bool SupportsPerMonitorV2
        {
            get { return OsVersion >= new Version(10, 0, 15063); }
        }

        public static string Describe()
        {
            return string.Format("Windows {0}.{1} build {2}",
                OsVersion.Major, OsVersion.Minor, OsVersion.Build);
        }

        /// <summary>
        /// Opts the process into the best DPI mode this Windows build supports.
        /// Must run before the first window handle is created. The manifest is
        /// the primary switch; these calls are the programmatic safety net.
        /// </summary>
        public static void EnableDpiAwareness()
        {
            try
            {
                if (SupportsPerMonitorV2)
                {
                    SetProcessDpiAwarenessContextProc setContext =
                        GetProc<SetProcessDpiAwarenessContextProc>(
                            User32, "SetProcessDpiAwarenessContext");
                    // DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2 = -4
                    if (setContext != null && setContext(new IntPtr(-4)))
                        return;
                }

                if (SupportsPerMonitorDpi)
                {
                    SetProcessDpiAwarenessProc setAwareness =
                        GetProc<SetProcessDpiAwarenessProc>(
                            Shcore, "SetProcessDpiAwareness");
                    // PROCESS_PER_MONITOR_DPI_AWARE = 2
                    if (setAwareness != null && setAwareness(2) == 0)
                        return;
                }

                SetProcessDpiAwareProc setOld =
                    GetProc<SetProcessDpiAwareProc>(User32, "SetProcessDPIAware");
                if (setOld != null)
                    setOld();
            }
            catch (Exception)
            {
                // DPI awareness is best-effort on older or locked-down builds.
            }
        }

        /// <summary>
        /// Adds a native DLL search directory for an EXE that shares runtime
        /// dependencies from a parent folder. SetDllDirectoryW is preferred;
        /// AddDllDirectory is the fallback on newer Windows builds.
        /// </summary>
        public static void AddNativeSearchDirectory(string directory)
        {
            if (string.IsNullOrEmpty(directory) || !Directory.Exists(directory))
                return;

            try
            {
                SetDllDirectoryProc setDirectory =
                    GetProc<SetDllDirectoryProc>(Kernel32, "SetDllDirectoryW");
                if (setDirectory != null && setDirectory(directory))
                    return;

                AddDllDirectoryProc addDirectory =
                    GetProc<AddDllDirectoryProc>(Kernel32, "AddDllDirectory");
                if (addDirectory != null)
                    addDirectory(directory);
            }
            catch (Exception)
            {
                // Native probing is best-effort; normal app-folder loading still applies.
            }
        }

        /// <summary>
        /// Applies the requested caption mode and, where the OS supports it, the
        /// custom caption/border colours and rounded corners. Windows 8.1 silently
        /// keeps the default chrome because none of these attributes exist yet.
        /// </summary>
        public static void ApplyWindowChrome(IntPtr hwnd, bool dark, Color caption, Color border, Color text)
        {
            if (hwnd == IntPtr.Zero)
                return;

            try
            {
                DwmSetWindowAttributeProc setAttribute =
                    GetProc<DwmSetWindowAttributeProc>(Dwmapi, "DwmSetWindowAttribute");
                if (setAttribute == null)
                    return;

                if (SupportsDarkTitleBar)
                {
                    int darkValue = dark ? 1 : 0;
                    // Windows 11 uses 20; Windows 10 1809+ uses 19.
                    setAttribute(hwnd, 20, ref darkValue, sizeof(int));
                    setAttribute(hwnd, 19, ref darkValue, sizeof(int));
                }

                if (SupportsRoundedCorners)
                {
                    // DWMWCP_ROUND = 2
                    int round = 2;
                    setAttribute(hwnd, 33, ref round, sizeof(int));
                }

                if (SupportsCaptionColor)
                {
                    int captionValue = ColorTranslator.ToWin32(caption);
                    int borderValue = ColorTranslator.ToWin32(border);
                    int textValue = ColorTranslator.ToWin32(text);
                    setAttribute(hwnd, 35, ref captionValue, sizeof(int));
                    setAttribute(hwnd, 34, ref borderValue, sizeof(int));
                    setAttribute(hwnd, 36, ref textValue, sizeof(int));
                }
            }
            catch (Exception)
            {
                // Older builds simply keep their native chrome.
            }
        }

        private const int GWL_EXSTYLE = -20;
        private const int WS_EX_COMPOSITED = 0x02000000;
        private const uint SWP_NOSIZE = 0x0001;
        private const uint SWP_NOMOVE = 0x0002;
        private const uint SWP_NOZORDER = 0x0004;
        private const uint SWP_NOACTIVATE = 0x0010;
        private const uint SWP_FRAMECHANGED = 0x0020;

        /// <summary>HWND_BOTTOM: place the window under every other window.</summary>
        private static readonly IntPtr HwndBottom = new IntPtr(1);

        /// <summary>
        /// The window the user is working in, read before this process creates its
        /// console. Zero when Windows will not say.
        /// </summary>
        public static IntPtr ForegroundWindow()
        {
            try
            {
                return GetForegroundWindow();
            }
            catch (Exception)
            {
                return IntPtr.Zero;
            }
        }

        /// <summary>
        /// True when the handle is a visible, restored top-level window that is not
        /// this process's shell (the desktop). That is the test for "the operator had
        /// an application in front", and it is what decides whether a launch is
        /// allowed to show itself on top.
        /// </summary>
        public static bool IsRestoredTopLevelWindow(IntPtr hwnd)
        {
            if (hwnd == IntPtr.Zero)
                return false;

            try
            {
                if (!IsWindow(hwnd) || !IsWindowVisible(hwnd) || IsIconic(hwnd))
                    return false;
                return hwnd != GetShellWindow();
            }
            catch (Exception)
            {
                return false;
            }
        }

        /// <summary>
        /// Drops a window to the bottom of the z-order without moving, resizing or
        /// activating it. The launch uses this so the runtime window cannot cover the
        /// terminal, editor or browser the operator already has open.
        /// </summary>
        public static void SendToBack(IntPtr hwnd)
        {
            if (hwnd == IntPtr.Zero)
                return;

            try
            {
                SetWindowPos(hwnd, HwndBottom, 0, 0, 0, 0,
                    SWP_NOMOVE | SWP_NOSIZE | SWP_NOACTIVATE);
            }
            catch (Exception)
            {
                // Z-order is cosmetic; the window is still there.
            }
        }

        /// <summary>
        /// Gives the foreground back to a window. SetForegroundWindow can be refused
        /// by the foreground lock; the fallback attaches to the current foreground
        /// thread for the single call, which is the documented way through the lock.
        /// </summary>
        public static void RestoreForeground(IntPtr hwnd)
        {
            if (!IsRestoredTopLevelWindow(hwnd))
                return;

            try
            {
                if (SetForegroundWindow(hwnd))
                    return;

                IntPtr current = GetForegroundWindow();
                uint currentThread = GetWindowThreadProcessId(current, IntPtr.Zero);
                uint ownThread = GetCurrentThreadId();
                if (currentThread == 0 || currentThread == ownThread)
                    return;

                if (!AttachThreadInput(ownThread, currentThread, true))
                    return;
                try
                {
                    SetForegroundWindow(hwnd);
                }
                finally
                {
                    AttachThreadInput(ownThread, currentThread, false);
                }
            }
            catch (Exception)
            {
                // Best effort: a refused focus change must not fail the launch.
            }
        }

        /// <summary>
        /// Makes the OS compose the window and every child bottom-up. Native
        /// controls such as TabControl paint their system-coloured background
        /// directly, which shows as a white pulse between the erase and the
        /// owner-draw pass. Compositing presents one finished frame instead.
        /// </summary>
        public static void EnableComposited(IntPtr hwnd)
        {
            if (hwnd == IntPtr.Zero)
                return;

            try
            {
                int style = GetWindowLong(hwnd, GWL_EXSTYLE);
                if ((style & WS_EX_COMPOSITED) != 0)
                    return;

                SetWindowLong(hwnd, GWL_EXSTYLE, style | WS_EX_COMPOSITED);
                SetWindowPos(hwnd, IntPtr.Zero, 0, 0, 0, 0,
                    SWP_NOMOVE | SWP_NOSIZE | SWP_NOZORDER |
                    SWP_NOACTIVATE | SWP_FRAMECHANGED);
            }
            catch (Exception)
            {
                // Composition is cosmetic only.
            }
        }

        /// <summary>Removes the native visual style from a control where supported.</summary>
        public static void ClearWindowTheme(IntPtr hwnd)
        {
            if (hwnd == IntPtr.Zero)
                return;

            try
            {
                SetWindowThemeProc setTheme =
                    GetProc<SetWindowThemeProc>(Uxtheme, "SetWindowThemeW");
                if (setTheme != null)
                    setTheme(hwnd, "NoTheme", "NoTheme");
            }
            catch (Exception)
            {
                // Cosmetic only.
            }
        }

        /// <summary>
        /// Returns the first installed font family from the candidate list.
        /// Cached so the expensive InstalledFontCollection scan runs once per key.
        /// </summary>
        public static string ResolveFontFamily(string preferred, string fallback)
        {
            string key = (preferred ?? string.Empty) + "|" + (fallback ?? string.Empty);

            lock (FontCache)
            {
                string cached;
                if (FontCache.TryGetValue(key, out cached))
                    return cached;
            }

            string resolved = fallback;
            try
            {
                using (InstalledFontCollection fonts = new InstalledFontCollection())
                {
                    bool fallbackSeen = false;
                    for (int i = 0; i < fonts.Families.Length; i++)
                    {
                        string name = fonts.Families[i].Name;
                        if (string.Equals(name, preferred, StringComparison.OrdinalIgnoreCase))
                        {
                            resolved = preferred;
                            break;
                        }
                        if (string.Equals(name, fallback, StringComparison.OrdinalIgnoreCase))
                            fallbackSeen = true;
                    }

                    if (resolved == fallback && !fallbackSeen)
                        resolved = fallback;
                }
            }
            catch (Exception)
            {
                resolved = fallback;
            }

            lock (FontCache)
                FontCache[key] = resolved;
            return resolved;
        }

        private static readonly Dictionary<string, string> FontCache =
            new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);

        private static Version DetectVersion()
        {
            try
            {
                OsVersionInfo info = new OsVersionInfo();
                info.Size = Marshal.SizeOf(typeof(OsVersionInfo));
                if (RtlGetVersion(ref info) == 0)
                    return new Version(info.Major, info.Minor, info.Build);
            }
            catch (Exception)
            {
                // Fall through to the managed value.
            }

            Version fallback = Environment.OSVersion.Version;
            return fallback == null ? new Version(6, 3) : fallback;
        }

        private static T GetProc<T>(IntPtr module, string name) where T : class
        {
            if (module == IntPtr.Zero || string.IsNullOrEmpty(name))
                return null;

            IntPtr address = GetProcAddress(module, name);
            if (address == IntPtr.Zero)
                return null;

            return (T)(object)Marshal.GetDelegateForFunctionPointer(address, typeof(T));
        }

        private static readonly IntPtr Kernel32 = LoadLibrary("kernel32.dll");
        private static readonly IntPtr User32 = LoadLibrary("user32.dll");
        private static readonly IntPtr Shcore = LoadLibrary("shcore.dll");
        private static readonly IntPtr Dwmapi = LoadLibrary("dwmapi.dll");
        private static readonly IntPtr Uxtheme = LoadLibrary("uxtheme.dll");

        [StructLayout(LayoutKind.Sequential)]
        private struct OsVersionInfo
        {
            public int Size;
            public int Major;
            public int Minor;
            public int Build;
            public int PlatformId;
            [MarshalAs(UnmanagedType.ByValTStr, SizeConst = 128)]
            public string ServicePack;
            public ushort ServicePackMajor;
            public ushort ServicePackMinor;
            public ushort SuiteMask;
            public byte ProductType;
            public byte Reserved;
        }

        [UnmanagedFunctionPointer(CallingConvention.Winapi)]
        private delegate bool SetProcessDpiAwarenessContextProc(IntPtr value);

        [UnmanagedFunctionPointer(CallingConvention.Winapi)]
        private delegate int SetProcessDpiAwarenessProc(int value);

        [UnmanagedFunctionPointer(CallingConvention.Winapi)]
        private delegate bool SetProcessDpiAwareProc();

        [UnmanagedFunctionPointer(CallingConvention.Winapi, CharSet = CharSet.Unicode)]
        private delegate bool SetDllDirectoryProc(string path);

        [UnmanagedFunctionPointer(CallingConvention.Winapi, CharSet = CharSet.Unicode)]
        private delegate IntPtr AddDllDirectoryProc(string path);

        [UnmanagedFunctionPointer(CallingConvention.Winapi)]
        private delegate int DwmSetWindowAttributeProc(
            IntPtr hwnd, int attribute, ref int value, int size);

        [UnmanagedFunctionPointer(CallingConvention.Winapi, CharSet = CharSet.Unicode)]
        private delegate int SetWindowThemeProc(
            IntPtr hwnd, string subAppName, string subIdList);

        [DllImport("user32.dll", EntryPoint = "GetWindowLongW")]
        private static extern int GetWindowLong(IntPtr hwnd, int index);

        [DllImport("user32.dll", EntryPoint = "SetWindowLongW")]
        private static extern int SetWindowLong(IntPtr hwnd, int index, int value);

        [DllImport("user32.dll")]
        private static extern bool SetWindowPos(IntPtr hwnd, IntPtr after,
            int x, int y, int width, int height, uint flags);

        [DllImport("user32.dll")]
        private static extern IntPtr GetForegroundWindow();

        [DllImport("user32.dll")]
        private static extern bool SetForegroundWindow(IntPtr hwnd);

        [DllImport("user32.dll")]
        private static extern IntPtr GetShellWindow();

        [DllImport("user32.dll")]
        private static extern bool IsWindow(IntPtr hwnd);

        [DllImport("user32.dll")]
        private static extern bool IsWindowVisible(IntPtr hwnd);

        [DllImport("user32.dll")]
        private static extern bool IsIconic(IntPtr hwnd);

        [DllImport("user32.dll")]
        private static extern uint GetWindowThreadProcessId(IntPtr hwnd, IntPtr processId);

        [DllImport("kernel32.dll")]
        private static extern uint GetCurrentThreadId();

        [DllImport("user32.dll")]
        private static extern bool AttachThreadInput(uint attach, uint attachTo, bool attachFlag);

        [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
        private static extern IntPtr LoadLibrary(string fileName);

        [DllImport("kernel32.dll", CharSet = CharSet.Ansi, SetLastError = true)]
        private static extern IntPtr GetProcAddress(IntPtr module, string procName);

        [DllImport("ntdll.dll")]
        private static extern int RtlGetVersion(ref OsVersionInfo versionInfo);
    }
}
