using System;
using System.IO;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;
using System.Windows.Forms;

namespace robotics_control
{
    static class Program
    {
        /// <summary>
        /// The one startup switch: launch minimized to the taskbar. A normal
        /// launch is a normal window - it activates and comes to the front like
        /// any other application. A test run that must not disturb the desktop
        /// passes this switch instead of asking the program to guess.
        /// </summary>
        private const string StartMinimizedSwitch = "start-minimized";

        /// <summary>
        /// The main entry point for the application.
        /// </summary>
        [STAThread]
        static void Main(string[] args)
        {
            // The terminal is the command channel for the window, so it must
            // exist before the form does.
            EnsureConsole();

            // Kinect assemblies load from the package first, then from an
            // installed SDK. Must be installed before Form1 touches its fields.
            DependencyResolver.Install();
#if DEMO_PLACEHOLDER
            EnableSharedNativeSearch();
#endif
            // Palette choice must be known before any control is constructed. The
            // theme section migrates itself out of the previous revision's
            // ui-config.xml the first time this build runs.
            UiTheme.Initialize();

            // Solver tunables load before the first IK frame; a missing or
            // damaged file falls back to the defaults in MathParameters.
            string parameterMessage;
            MathParameters.LoadFromDisk(out parameterMessage);
            LogMessage(parameterMessage);

            // DPI must be set before the first window handle exists.
            WindowsCompat.EnableDpiAwareness();

            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.SetUnhandledExceptionMode(UnhandledExceptionMode.CatchException);

            Application.ThreadException += delegate(object sender, ThreadExceptionEventArgs e)
            {
                ReportCrash("Unhandled UI exception", e.Exception);
            };

            // Every way out of the process runs the same park-and-release first: the
            // window's X (FormClosing), the terminal's X or a logoff (ProcessExit), and
            // Ctrl+C in the terminal. Without this the console path kills the process
            // with the servos still holding torque, which is the one state the safe
            // disconnect exists to avoid.
            AppDomain.CurrentDomain.ProcessExit += delegate
            {
                Form1 form = Form1.Current;
                if (form != null)
                    form.SafeCloseForExit();
            };

            Console.CancelKeyPress += delegate(object sender, ConsoleCancelEventArgs e)
            {
                Form1 form = Form1.Current;
                if (form == null)
                    return;

                // Keep the process alive while the arm parks, then close the window.
                e.Cancel = true;
                form.BeginSafeClose(null);
            };

            AppDomain.CurrentDomain.UnhandledException += delegate(object sender, UnhandledExceptionEventArgs e)
            {
                Exception exception = e.ExceptionObject as Exception;
                if (exception != null)
                    LogCrash("Unhandled background exception", exception);
            };

#if !DEMO_PLACEHOLDER
            // Compatible systems never see a dialog; this only guards machines
            // that cannot run the Kinect v2 runtime at all.
            if (!StartupCheck.ShouldContinue())
                return;
#endif
            try
            {
                Application.Run(new Form1(DemoScopes.CompileTimeScope,
                                            HasSwitch(args, StartMinimizedSwitch)));
            }
            catch (Exception ex)
            {
                ReportCrash("Fatal startup error", ex);
            }
        }

        /// <summary>
        /// True when the command line carries a switch, with or without a leading
        /// dash or slash, in any case. One switch is understood: start-minimized.
        /// </summary>
        private static bool HasSwitch(string[] args, string name)
        {
            if (args == null)
                return false;
            for (int i = 0; i < args.Length; i++)
            {
                string value = (args[i] ?? string.Empty).Trim();
                if (value.StartsWith("-", StringComparison.Ordinal) ||
                    value.StartsWith("/", StringComparison.Ordinal))
                    value = value.Substring(1).TrimStart('-');
                if (string.Equals(value, name, StringComparison.OrdinalIgnoreCase))
                    return true;
            }
            return false;
        }

        [DllImport("kernel32.dll")]
        private static extern IntPtr GetConsoleWindow();

        [DllImport("kernel32.dll")]
        private static extern bool AllocConsole();

        /// <summary>
        /// The terminal is the command channel for the GUI, so the process
        /// always owns a console window beside the form. A detached launch
        /// would otherwise leave a UI-only window with no way to type commands.
        /// </summary>
        private static void EnsureConsole()
        {
            if (GetConsoleWindow() != IntPtr.Zero)
                return;
            if (!AllocConsole())
                return;

            try
            {
                Console.SetOut(new StreamWriter(Console.OpenStandardOutput())
                {
                    AutoFlush = true
                });
                Console.SetIn(new StreamReader(Console.OpenStandardInput()));
                Console.Title = "Kinect Motion Lab - commands";
            }
            catch (Exception)
            {
                // A console that cannot be re-bound is not fatal.
            }
        }

#if DEMO_PLACEHOLDER
        /// <summary>
        /// The development EXE in bin\Demos\placeholder shares native Emgu
        /// dependencies with bin\Demos. Managed resolution is handled by
        /// DependencyResolver, which probes the parent folder too.
        /// </summary>
        private static void EnableSharedNativeSearch()
        {
            string appDirectory = AppDomain.CurrentDomain.BaseDirectory;
            string sharedDirectory = Path.GetFullPath(Path.Combine(appDirectory, ".."));
            WindowsCompat.AddNativeSearchDirectory(sharedDirectory);
        }
#endif

        /// <summary>
        /// Writes the failure to %LOCALAPPDATA%\KinectMotionLab\crash.log and shows
        /// a message box so the window does not disappear silently.
        /// </summary>
        internal static void ReportCrash(string context, Exception exception)
        {
            string message = LogCrash(context, exception);
            try
            {
                MessageBox.Show(
                    message,
                    "Kinect Motion Lab",
                    MessageBoxButtons.OK,
                    MessageBoxIcon.Error);
            }
            catch (Exception)
            {
                // Never let the reporter become the failure.
            }
        }

        /// <summary>Appends a plain status line to the log without showing a dialog.</summary>
        internal static void LogMessage(string text)
        {
            try
            {
                string folder = Path.Combine(
                    Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                    "KinectMotionLab");
                Directory.CreateDirectory(folder);
                File.AppendAllText(
                    Path.Combine(folder, "crash.log"),
                    DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss") + "  " + text + Environment.NewLine,
                    Encoding.UTF8);
            }
            catch (Exception)
            {
                // Logging is best-effort.
            }
        }

        /// <summary>Appends the failure to the crash log without showing a dialog.</summary>
        internal static string LogCrash(string context, Exception exception)
        {
            string details = BuildDetails(context, exception);
            try
            {
                string folder = Path.Combine(
                    Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                    "KinectMotionLab");
                Directory.CreateDirectory(folder);
                File.AppendAllText(Path.Combine(folder, "crash.log"), details, Encoding.UTF8);
            }
            catch (Exception)
            {
                // Logging is best-effort.
            }
            return details;
        }

        private static string BuildDetails(string context, Exception exception)
        {
            StringBuilder sb = new StringBuilder();
            sb.AppendLine("===== " + DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss") + " =====");
            sb.AppendLine("Context : " + (context ?? "unknown"));
            sb.AppendLine("OS      : " + WindowsCompat.Describe());
            sb.AppendLine("EXE     : " + Application.ExecutablePath);
            sb.AppendLine("Runtime : " + Environment.Version);
            if (exception != null)
            {
                sb.AppendLine("Type    : " + exception.GetType().FullName);
                sb.AppendLine("Message : " + exception.Message);
                sb.AppendLine(exception.ToString());
            }
            sb.AppendLine();
            return sb.ToString();
        }
    }
}
