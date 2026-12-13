
using System;
using System.Drawing;
using System.Drawing.Imaging;
using System.Globalization;
using System.IO;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;
using System.Windows.Forms;
using Microsoft.Kinect;

namespace robotics_control
{
    /// <summary>
    /// Terminal command channel for the GUI. The build is a console EXE, so the
    /// window that opens beside the form accepts commands such as
    /// "tab advanced" and "theme dark" without touching the mouse. It also
    /// saves window-only screenshots for UI verification.
    ///
    /// The channel is deliberately UI-only: it never commands servos, angle
    /// output, calibration, or the serial port.
    /// </summary>
    public partial class Form1
    {
        private Thread _cliThread;
        private volatile bool _cliRunning;
        private volatile bool _cliCommandRunning;
        private bool _cliReady;

        private void StartCli()
        {
            if (_cliThread != null)
                return;

            _cliRunning = true;
            _cliThread = new Thread(CliLoop);
            _cliThread.IsBackground = true;
            _cliThread.Name = "KinectMotionLab CLI";
            _cliThread.Start();
            CliWrite("Right Shoulder CLI ready. Type 'help' for commands.");
            CliWrite("Cursor actions are echoed here as the equivalent command.");
            _cliReady = true;
        }

        private void StopCli()
        {
            _cliRunning = false;
        }

        private void CliLoop()
        {
            while (_cliRunning)
            {
                string line;
                try
                {
                    line = Console.ReadLine();
                }
                catch (Exception)
                {
                    return;
                }

                if (line == null)
                    return;

                line = line.Trim();
                if (line.Length == 0)
                    continue;

                string output;
                try
                {
                    // Every command appears in the history, typed or injected.
                    CliWrite("> " + line);
                    _cliCommandRunning = true;
                    output = InvokeRequired ? RunOnUiThread(line) : ExecuteCli(line);
                }
                catch (Exception ex)
                {
                    output = "error: " + ex.Message;
                }
                finally
                {
                    _cliCommandRunning = false;
                }

                CliWrite(output);
            }
        }

        /// <summary>
        /// Prints the equivalent command when a cursor action changes the GUI.
        /// Commands driven by the CLI itself are already in the history.
        /// </summary>
        internal void NotifyCli(string command)
        {
            if (!_cliReady || _cliCommandRunning || string.IsNullOrEmpty(command))
                return;
            CliWrite("> " + command);
        }

        /// <summary>
        /// One result line from an action the operator drove with a control, so a
        /// run started on the diagnostics tab reads in the same history as one typed
        /// here. A command in flight keeps its own output ordering.
        /// </summary>
        internal void NotifyCliResult(string text)
        {
            if (!_cliReady || string.IsNullOrEmpty(text))
                return;
            CliWrite(text);
        }

        internal static string CliTabSlug(TabPage page)
        {
            if (page == null)
                return "joint";
            switch (page.Name)
            {
                case "tabPage2": return "servo";
                case "tabPage3": return "kinect";
                case "tabPageAdvanced": return "advanced";
                default: return "joint";
            }
        }

        private string RunOnUiThread(string line)
        {
            string result = null;
            Invoke((Action)delegate { result = ExecuteCli(line); });
            return result;
        }

        private void CliWrite(string text)
        {
            if (string.IsNullOrEmpty(text))
                return;
            try
            {
                Console.WriteLine(text);
            }
            catch (Exception)
            {
                // A closed console must never stop the GUI.
            }
        }

        private string ExecuteCli(string line)
        {
            if (IsDisposed)
                return null;

            string[] parts = line.Split(new[] { ' ', '\t' },
                                        StringSplitOptions.RemoveEmptyEntries);
            if (parts.Length == 0)
                return null;

            string verb = parts[0].ToLowerInvariant();
            string argument = parts.Length > 1 ? parts[1] : null;
            string argument2 = parts.Length > 2 ? parts[2] : null;
            string argument3 = parts.Length > 3 ? parts[3] : null;

            switch (verb)
            {
                case "help":
                case "?":
                    return CliHelp();
                case "tab":
                    return CliSelectTab(argument);
                case "theme":
                    return CliSetTheme(argument);
                case "content":
                    return CliSetContent(argument);
                case "depth":
                    return CliSetDepth(argument);
                case "shot":
                    // The argument is a path, and this folder has a space in its
                    // name, so the whole remainder of the line is the path.
                    return CliScreenshot(RestOfLine(line, parts[0]));
                case "status":
                    return CliStatus();
                case "log":
                    return CliTrackingLog(RestOfLine(line, parts[0]));
                case "freeze":
                    return CliSetFreeze(argument);
                case "connect":
                    StopLaunchAutoConnect();
                    ConnectKinect();
                    return "connect";
                case "disconnect":
                    DisconnectKinectExplicit();
                    return "disconnect";
                case "apply-settings":
                    btnApplyKinect_Click(this, EventArgs.Empty);
                    return "apply-settings";
                case "apply-servo":
                    btnApplyConfig_Click(this, EventArgs.Empty);
                    return "apply-servo";
                case "reset-defaults":
                    btnResetKinect_Click(this, EventArgs.Empty);
                    return "reset-defaults";
                case "refresh-ports":
                    btnRefreshPorts_Click(this, EventArgs.Empty);
                    return "refresh-ports";
                case "connect-mcu":
                    return ConnectMcu();
                case "mcu":
                    // The name can be one word but the verb must survive, so the
                    // whole remainder of the line is passed on.
                    return CliMcu(RestOfLine(line, parts[0]));
                case "serial":
                    // The whole remainder, so the nested verb survives.
                    return CliSerial(RestOfLine(line, parts[0]));
                case "save-config":
                    btnSaveConfig_Click(this, EventArgs.Empty);
                    return "save-config";
                case "save-config-as":
                    return CliSaveConfigAs(line);
                case "load-config":
                    return CliLoadConfig(line);
                case "config":
                    return CliSelectConfig(line);
                case "config-list":
                    return CliConfigList();
                case "settings":
                    return CliSettings();
                case "settings-reset":
                    return CliSettingsReset();
                case "settings-defaults":
                    return CliSettingsDefaults();
                case "camera":
                    return CliSetCheck(chkShowCamera, argument, "camera");
                case "overlay":
                    return CliSetCheck(chkSkeletonOverlay, argument, "overlay");
                case "body":
                    return CliBody();
                case "flip-2d":
                    return CliSetCheck(chkAdvancedFlip2D, argument, "flip-2d");
                case "ui-rate":
                    return CliSetNumber(numUiRate, argument, "ui-rate");
                case "ik-rate":
                    return CliSetNumber(numIkRate, argument, "ik-rate");
                case "smoothing":
                    return CliSetNumber(numSmoothing, argument, "smoothing");
                case "neutral-buffer":
                    return CliSetNeutralBuffer(argument);
                case "scale":
                    return CliSetIndex(cmbDisplayScale, argument, "scale");
                case "body-mode":
                    return CliSetIndex(cmbBodyMode, argument, "body-mode");
                case "port":
                    return CliSetIndex(cmbPort, argument, "port");
                case "baud":
                    return CliSetIndex(cmbBaud, argument, "baud");
                case "angles":
                    return CliAngles();
                case "servos":
                    return CliServoDegrees();
                case "servo":
                    return CliSetServoCell(argument, argument2, argument3);
                case "param":
                    return CliSetMathParameter(argument, argument2);
                case "skeleton":
                    return CliSetSkeleton(argument, argument2, argument3);
#if DEMO_PLACEHOLDER
                case "pose":
                    return CliSetPlaceholderPose(argument, argument2, argument3,
                                                 parts.Length > 4 ? parts[4] : null);
                case "selftest":
                    return CliSelfTest();
#endif
                case "estop":
                case "pause":
                case "ready":
                case "calibrate":
                case "output":
                case "release-limits":
                case "reset-calibration":
                    return "operator-only control; use the GUI";
                case "quit":
                case "exit":
                    StopCli();
                    BeginInvoke((Action)Close);
                    return "bye";
                default:
                    return "Unknown command '" + verb + "'. Type 'help'.";
            }
        }

        /// <summary>The terminal reference: the readout and the test surface.</summary>
        private string CliHelp()
        {
            return
                "Commands (UI only; motion controls stay operator-only):\r\n" +
                "  tab <joint|servo|kinect|advanced|index>\r\n" +
                "  theme <follow|light|dark>\r\n" +
                "  freeze <on|off>   hold the last pose: skeleton, readout and servo\r\n" +
                "  content <skeleton|depth|both>   depth <gray|greenred>\r\n" +
                "  connect   disconnect   apply-settings   reset-defaults   refresh-ports\r\n" +
                "  serial [ports|scan|connect [port|mcu]|disconnect]   state of the COM link\r\n" +
                "  connect-mcu   scan the Advanced name list and open the first match\r\n" +
                "  mcu [list|add <name>|reset]   the ordered microcontroller match list\r\n" +
                "  apply-servo   save-config   save-config-as <name>\r\n" +
                "  config <name>   config-list   load-config [name]   servo config library\r\n" +
                "  settings   settings-defaults   settings-reset   this build's app-settings.xml\r\n" +
                "  camera <on|off>   overlay <on|off>   flip-2d <on|off>\r\n" +
                "  ui-rate <n>   ik-rate <n>   smoothing <n>   neutral-buffer <ms>\r\n" +
                "  scale <index>   body-mode <index>   port <index>   baud <index>\r\n" +
                "  body   dump the sensor's body slots and joint states\r\n" +
                "  servo <#absolute> <column> <value>   skeleton <row> visible <on|off>\r\n" +
                "  param <key> <value>   edit one Additional parameter; param reset asks first\r\n" +
                "  angles   dump the 19 channel angles and the shoulder joint angles\r\n" +
                "  servos   dump each channel's joint angle, remap and servo degree\r\n" +
                "  shot [path] (default: test\\screenshots)   status   help   quit\r\n" +
                "  log activate | log deactivate   tracking events, edge-triggered only\r\n" +
                "  pose <pitch> <yaw> <roll> [elbow]   placeholder only: drive the synthetic body\r\n" +
                "  selftest   placeholder only: pose versus solved angles, PASS/FAIL";
        }

#if DEMO_PLACEHOLDER
        /// <summary>
        /// The placeholder build's pose hook: builds a forward-kinematics pose from
        /// three right-shoulder angles, so a capture can prove the solver recovers
        /// what the synthetic body was built from.
        /// </summary>
        private string CliSetPlaceholderPose(string pitchText, string yawText,
                                             string rollText, string elbowText)
        {
            if (_placeholder == null)
                return "pose: placeholder is not running";

            float pitch;
            float yaw;
            float roll;
            float elbow = 40f;
            if (!float.TryParse(pitchText, NumberStyles.Float, CultureInfo.InvariantCulture, out pitch) ||
                !float.TryParse(yawText, NumberStyles.Float, CultureInfo.InvariantCulture, out yaw) ||
                !float.TryParse(rollText, NumberStyles.Float, CultureInfo.InvariantCulture, out roll))
                return "pose <pitch> <yaw> <roll> [elbow]   right-shoulder angles in degrees";
            if (!string.IsNullOrEmpty(elbowText) &&
                !float.TryParse(elbowText, NumberStyles.Float, CultureInfo.InvariantCulture, out elbow))
                return "pose <pitch> <yaw> <roll> [elbow]   right-shoulder angles in degrees";

            PlaceholderPose pose = PlaceholderPoseFormat.ArmsForward();
            pose.Name = "cli pose";
            pose.Note = "right shoulder p " + pitch + " y " + yaw + " r " + roll;
            pose.Right[0] = pitch;
            pose.Right[1] = yaw;
            pose.Right[2] = roll;
            // The roll is measured from the elbow plane, so the arm has to be bent
            // for it to be observable at all.
            pose.Right[3] = elbow;
            _placeholder.SetPose(pose);
            return "pose pitch " + pitch.ToString("0.0", CultureInfo.InvariantCulture) +
                   " yaw " + yaw.ToString("0.0", CultureInfo.InvariantCulture) +
                   " roll " + roll.ToString("0.0", CultureInfo.InvariantCulture) +
                   " elbow " + elbow.ToString("0.0", CultureInfo.InvariantCulture);
        }
#endif

#if DEMO_PLACEHOLDER
        /// <summary>
        /// Round-trip check of the shoulder solve. The synthetic body is built from
        /// a known set of joint angles, so the solver must recover them: run
        /// `pose 30 20 10 40`, then `selftest`. This is the extracted app's math
        /// gate, and it needs no hardware.
        /// </summary>
        private string CliSelfTest()
        {
            if (_placeholder == null)
                return "selftest: placeholder is not running";
            PlaceholderPose pose = _placeholder.SelectedPose;
            if (pose == null || pose.Kind != PlaceholderPoseKind.Forward)
                return "selftest: no FK pose selected; run pose <pitch> <yaw> <roll> [elbow] first";
            if (_displayAngles == null || _channelStates == null)
                return "selftest: no solved frame yet";

            int[] channels =
            {
                (int)ServoIndex.RShoulderPitch,
                (int)ServoIndex.RShoulderYaw,
                (int)ServoIndex.RShoulderRoll
            };
            string[] names = { "pitch", "yaw", "roll" };

            StringBuilder sb = new StringBuilder();
            bool ok = true;
            for (int i = 0; i < channels.Length; i++)
            {
                // The reported roll is relative to the calibration pose, so the
                // expected output is the commanded angle minus that reference.
                float expected = pose.Right[i] -
                    (i == 2 ? _ik.RollReference(channels[i]) : 0f);
                bool solved = _channelStates[channels[i]] == ChannelState.Solved;
                float got = _displayAngles[channels[i]];
                float delta = Math.Abs(got - expected);
                bool pass = solved && delta <= 0.01f;
                ok = ok && pass;

                float servo = RobotConfig.ToServo(RobotConfig.Servos[channels[i]], got);
                sb.Append(names[i].PadRight(6))
                  .Append(" expected ").Append(expected.ToString("0.000", CultureInfo.InvariantCulture))
                  .Append("  solved ").Append(got.ToString("0.000", CultureInfo.InvariantCulture))
                  .Append("  delta ").Append(delta.ToString("0.000", CultureInfo.InvariantCulture))
                  .Append("  servo ").Append(servo.ToString("0.0", CultureInfo.InvariantCulture))
                  .Append(pass ? "  PASS" : (solved ? "  FAIL" : "  HELD"))
                  .Append("\r\n");
            }

            sb.Append(ok ? "selftest PASS" : "selftest FAIL");
            return sb.ToString();
        }
#endif

        private string CliSelectTab(string token)
        {
            if (tabControl1 == null || tabControl1.TabPages.Count == 0)
                return "no tabs available";
            if (string.IsNullOrEmpty(token))
                return "tab: missing name";

            TabPage page = null;
            int index;
            if (int.TryParse(token, NumberStyles.Integer, CultureInfo.InvariantCulture,
                             out index))
            {
                if (index >= 0 && index < tabControl1.TabPages.Count)
                    page = tabControl1.TabPages[index];
            }
            else
            {
                switch (token.ToLowerInvariant())
                {
                    case "joint":
                    case "tracking":
                    case "jointtracking":
                        page = tabPage1;
                        break;
                    case "servo":
                    case "control":
                        page = tabPage2;
                        break;
                    case "kinect":
                    case "config":
                        page = tabPage3;
                        break;
                    case "advanced":
                        page = tabPageAdvanced;
                        break;
                }
            }

            if (page == null || !tabControl1.TabPages.Contains(page))
                return "unknown tab '" + token +
                       "' (joint, servo, kinect, advanced)";

            tabControl1.SelectedTab = page;
            return "tab " + CliTabSlug(page);
        }

        /// <summary>
        /// Serial-link control and state for the terminal channel:
        ///   serial                     state line
        ///   serial ports               COM ports Windows reports
        ///   serial connect [port]      open the link (sends the park frame)
        ///   serial disconnect          close it
        /// The Connect/Disconnect buttons and the shared helpers behind them, so a
        /// terminal session and the GUI cannot drift apart.
        /// </summary>
        private string CliSerial(string argument)
        {
            string[] words = (argument ?? string.Empty).Split(
                new char[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
            string verb = words.Length > 0 ? words[0].ToLowerInvariant() : "state";

            switch (verb)
            {
                case "ports":
                    {
                        string[] names = System.IO.Ports.SerialPort.GetPortNames();
                        Array.Sort(names, StringComparer.OrdinalIgnoreCase);
                        return names.Length == 0
                            ? "serial ports: none"
                            : "serial ports: " + string.Join(", ", names);
                    }
                case "scan":
                    return CliScanMcu();
                case "connect":
                    // "serial connect mcu" runs the priority scan; a bare connect
                    // opens the port the combo shows.
                    if (words.Length > 1 &&
                        string.Equals(words[1], "mcu", StringComparison.OrdinalIgnoreCase))
                        return ConnectMcu();
                    return ConnectSerial(words.Length > 1 ? words[1] : cmbPort.Text);
                case "disconnect":
                    return DisconnectSerial();
                case "state":
                    return "serial: " + _serial.Describe();
                default:
                    return "serial: ports | scan | connect [port|mcu] | disconnect | state";
            }
        }

        /// <summary>
        /// What the priority scan sees right now, without opening anything. The
        /// port list, the name each port reports, and which one the Advanced
        /// match list would pick.
        /// </summary>
        private string CliScanMcu()
        {
            _mcuPorts = McuPortScanner.Enumerate();
            McuPort match = McuPortScanner.FindByPriority(_mcuPorts, _mcuMatch);
            UpdateMcuStatus();

            string list;
            if (_mcuPorts.Length == 0)
            {
                list = "(none)";
            }
            else
            {
                StringBuilder sb = new StringBuilder();
                for (int i = 0; i < _mcuPorts.Length; i++)
                {
                    if (i > 0)
                        sb.Append(", ");
                    sb.Append(_mcuPorts[i].ToString());
                }
                list = sb.ToString();
            }

            return "mcu scan: " + list +
                   (match != null ? " | priority match " + match.Port : " | no name matched");
        }

        /// <summary>Holds or releases the live pose from the terminal.</summary>
        private string CliSetFreeze(string argument)
        {
            bool on;
            if (!TryParseOnOff(argument, out on))
                return "freeze: on|off";
            SetFrozen(on, false);
            return "freeze " + OnOff(on);
        }

        /// <summary>
        /// The config library from the terminal. These are the same three actions the
        /// Output &amp; Conditioning group offers, so an agent drives the operator path:
        ///   config-list             every file in bin\Demos\servo-config
        ///   config &lt;name&gt;          highlight one
        ///   load-config [name]      apply it (and copy it into this build's cache)
        ///   save-config-as &lt;name&gt;  write the live values as a new library file
        /// `save-config` still writes only this build's cache.
        /// </summary>
        /// <summary>
        /// The build's one settings file, and the two actions that manage it:
        ///   settings            where it is, and where its defaults snapshot is
        ///   settings-defaults   snapshot the current state as the defaults
        ///   settings-reset      restore that snapshot (the live file is kept as .bak);
        ///                       takes effect on the next launch
        /// </summary>
        private string CliSettings()
        {
            return "settings -> " + AppStore.FilePath +
                   "   defaults -> " + AppStore.DefaultsFilePath;
        }

        private string CliSettingsReset()
        {
            string message;
            AppStore.ResetAll(out message);
            return "settings-reset: " + message;
        }

        private string CliSettingsDefaults()
        {
            string message;
            AppStore.SaveAsDefaults(out message);
            return "settings-defaults: " + message;
        }

        private string CliConfigList()
        {
            string[] names = RobotConfig.ListConfigFiles();
            if (names.Length == 0)
                return "config-list: " + RobotConfig.LibraryFolderName + " is empty";

            StringBuilder text = new StringBuilder("config-list  ");
            for (int i = 0; i < names.Length; i++)
            {
                if (i > 0)
                    text.Append(", ");
                text.Append(names[i]);
                if (string.Equals(names[i], SelectedConfigName(), StringComparison.OrdinalIgnoreCase))
                    text.Append('*');
            }
            text.Append("   (* = selected)");
            return text.ToString();
        }

        private string CliSelectConfig(string line)
        {
            string name = RestOfLine(line, "config");
            if (string.IsNullOrEmpty(name))
                return "config: missing name - try config-list";
            if (!SelectConfigRow(name))
                return "config: no file named '" + name + "' - try config-list";
            return "config -> " + name;
        }

        private string CliLoadConfig(string line)
        {
            string name = RestOfLine(line, "load-config");
            if (!string.IsNullOrEmpty(name) && !SelectConfigRow(name))
                return "load-config: no file named '" + name + "' - try config-list";

            return LoadServoConfig();
        }

        private string CliSaveConfigAs(string line)
        {
            string name = RestOfLine(line, "save-config-as");
            if (string.IsNullOrEmpty(name))
                return "save-config-as: missing name";

            if (txtConfigName != null)
                txtConfigName.Text = name;
            return SaveServoConfigAs();
        }

        private string CliSetTheme(string token)
        {
            if (string.IsNullOrEmpty(token))
                return "theme: missing value";

            UiThemeMode mode;
            switch (token.ToLowerInvariant())
            {
                case "follow":
                case "system":
                case "windows":
                    mode = UiThemeMode.System;
                    break;
                case "light":
                    mode = UiThemeMode.Light;
                    break;
                case "dark":
                    mode = UiThemeMode.Dark;
                    break;
                default:
                    return "unknown theme '" + token + "' (follow, light, dark)";
            }

            if (cmbAdvancedTheme != null && cmbAdvancedTheme.Items.Count == 3)
            {
                // The designer control owns the setting; its handler persists
                // the choice and refreshes the palette.
                cmbAdvancedTheme.SelectedIndex = (int)mode;
            }
            else
            {
                UiTheme.Mode = mode;
            }

            return "theme -> " + (UiTheme.IsDark ? "dark" : "light") +
                   " (" + UiTheme.Mode + ")";
        }

        private string CliSetContent(string token)
        {
            VizContentMode mode;
            switch ((token ?? string.Empty).ToLowerInvariant())
            {
                case "skeleton":
                    mode = VizContentMode.Skeleton;
                    break;
                case "depth":
                    mode = VizContentMode.Depth;
                    break;
                case "both":
                    mode = VizContentMode.Both;
                    break;
                default:
                    return "content: skeleton, depth, both";
            }

            _display.SetContentMode(mode);
            return "content -> " + mode;
        }

        private string CliSetDepth(string token)
        {
            DepthColorMode mode;
            switch ((token ?? string.Empty).ToLowerInvariant())
            {
                case "gray":
                case "grayscale":
                    mode = DepthColorMode.Grayscale;
                    break;
                case "greenred":
                case "green-red":
                    mode = DepthColorMode.GreenRed;
                    break;
                default:
                    return "depth: gray, greenred";
            }

            _display.SetDepthMode(mode);
            return "depth -> " + mode;
        }

        internal static string OnOff(bool value)
        {
            return value ? "on" : "off";
        }

        internal void NotifyOperator(string action)
        {
            NotifyCli("# operator: " + action);
        }

        private static bool TryParseOnOff(string text, out bool value)
        {
            switch ((text ?? string.Empty).ToLowerInvariant())
            {
                case "on":
                case "1":
                case "true":
                    value = true;
                    return true;
                case "off":
                case "0":
                case "false":
                    value = false;
                    return true;
                default:
                    value = false;
                    return false;
            }
        }

        private static string CliSetCheck(CheckBox check, string value, string name)
        {
            if (check == null)
                return name + ": unavailable";
            bool on;
            if (!TryParseOnOff(value, out on))
                return name + ": on|off";
            check.Checked = on;
            return name + " -> " + OnOff(on);
        }

#if DEMO_PLACEHOLDER
#endif

        internal static SkeletonPart SkeletonPartFor(DemoJoint joint)
        {
            switch (joint)
            {
                case DemoJoint.LeftShoulder: return SkeletonPart.LeftShoulder;
                case DemoJoint.RightShoulder: return SkeletonPart.RightShoulder;
                case DemoJoint.LeftElbow: return SkeletonPart.LeftElbow;
                case DemoJoint.RightElbow: return SkeletonPart.RightElbow;
                case DemoJoint.LeftWrist: return SkeletonPart.LeftWrist;
                case DemoJoint.RightWrist: return SkeletonPart.RightWrist;
                default: return SkeletonPart.Neck;
            }
        }

        internal static bool TryParseColor(string text, out Color color)
        {
            color = Color.Empty;
            string hex = (text ?? string.Empty).Trim().TrimStart('#');
            if (hex.Length == 3)
            {
                hex = new string(new[] { hex[0], hex[0], hex[1], hex[1], hex[2], hex[2] });
            }
            if (hex.Length != 6)
                return false;

            int value;
            if (!int.TryParse(hex, NumberStyles.HexNumber, CultureInfo.InvariantCulture, out value))
                return false;

            color = Color.FromArgb((value >> 16) & 0xFF, (value >> 8) & 0xFF, value & 0xFF);
            return true;
        }

        internal static string ToHex(Color color)
        {
            return "#" + color.R.ToString("X2") + color.G.ToString("X2") + color.B.ToString("X2");
        }

        /// <summary>
        /// Sets the Neutral buffer from the terminal and applies it at once. The
        /// window is read on every solved frame, so an applied value takes effect on
        /// the next frame; a number outside 0..5000 ms is clamped, never rejected.
        /// </summary>
        private string CliSetNeutralBuffer(string value)
        {
            int parsed;
            if (!int.TryParse(value, out parsed))
                return "neutral-buffer: missing value in ms";

            if (parsed < MinNeutralHoldMs)
                parsed = MinNeutralHoldMs;
            if (parsed > MaxNeutralHoldMs)
                parsed = MaxNeutralHoldMs;

            numNeutralHold.Value = parsed;
            ApplyKinectConfig();
            return "neutral-buffer -> " + _neutralHoldMs + " ms";
        }


        private static string CliSetNumber(NumericUpDown number, string value, string name)
        {
            if (number == null)
                return name + ": unavailable";
            decimal parsed;
            if (!decimal.TryParse(value, NumberStyles.Number, CultureInfo.InvariantCulture, out parsed))
                return name + ": number";
            if (parsed < number.Minimum) parsed = number.Minimum;
            if (parsed > number.Maximum) parsed = number.Maximum;
            number.Value = parsed;
            return name + " -> " + parsed.ToString(CultureInfo.InvariantCulture);
        }

        private static string CliSetIndex(ComboBox combo, string value, string name)
        {
            if (combo == null)
                return name + ": unavailable";
            int index;
            if (!int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out index) ||
                index < 0 || index >= combo.Items.Count)
            {
                return name + ": index 0.." + Math.Max(0, combo.Items.Count - 1);
            }
            combo.SelectedIndex = index;
            return name + " -> " + combo.SelectedItem;
        }

        /// <summary>
        /// Addresses a grid cell by the absolute servo number in the # column,
        /// so the command does not change when parts are excluded.
        /// </summary>
        /// <summary>
        /// UI-only edit of one Additional parameter. The Advanced grid is the
        /// operator surface; this makes the same validated, persisted path
        /// reachable from the terminal for verification.
        /// </summary>
        private string CliSetMathParameter(string key, string value)
        {
            if (string.Equals(key, "reset", StringComparison.OrdinalIgnoreCase))
            {
                btnResetMathParameters_Click(null, EventArgs.Empty);
                return "param reset requested";
            }

            if (string.IsNullOrEmpty(key) || string.IsNullOrEmpty(value))
                return "param <key> <value>";

            float parsed;
            if (!float.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture,
                                out parsed))
                return "param: value must be a number";

            string message;
            if (!MathParameters.TrySet(key, parsed, out message))
                return "param: " + message;

            string saveMessage;
            MathParameters.SaveToDisk(out saveMessage);
            RefreshMathParameterGrid();
            return "param " + key + " -> " + parsed.ToString("G9", CultureInfo.InvariantCulture) +
                   " (" + message + " " + saveMessage + ")";
        }

        private string CliSetServoCell(string servoText, string columnText, string value)
        {
            if (dgvServoConfig == null)
                return "servo: unavailable";

            int servo;
            if (!int.TryParse(servoText, NumberStyles.Integer, CultureInfo.InvariantCulture, out servo) ||
                servo < 0 || servo >= RobotConfig.ServoCount)
            {
                return "servo: absolute # 0.." + (RobotConfig.ServoCount - 1);
            }

            int row = FindServoRow(servo);
            if (row < 0)
                return "servo: #" + servo + " is not in the servo grid";
            if (_profile == null || !_profile.Sends(servo))
                return "servo: #" + servo + " is not in the active scope";

            int column;
            if (!int.TryParse(columnText, NumberStyles.Integer, CultureInfo.InvariantCulture, out column) ||
                column < 0 || column >= dgvServoConfig.Columns.Count)
            {
                return "servo: column 0.." + Math.Max(0, dgvServoConfig.Columns.Count - 1);
            }

            if (column == 12)
            {
                bool on;
                if (!TryParseOnOff(value, out on))
                    return "servo: sat column accepts on|off";
                dgvServoConfig.Rows[row].Cells[12].Value = on;
                if (!on)
                {
                    // The overflow target is configuration, not live state:
                    // keep it when saturation is switched off.
                    for (int c = 13; c <= 19; c++)
                    {
                        if (c != 15)
                            dgvServoConfig.Rows[row].Cells[c].Value = null;
                    }
                }
                return "servo " + servo + " 12 -> " + OnOff(on) +
                       " (pending; run apply-servo)";
            }

            if (column == 15)
            {
                int target;
                if (!int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture,
                                  out target) ||
                    target < 0 || target >= RobotConfig.ServoCount)
                {
                    return "servo: overflow target # 0.." +
                           (RobotConfig.ServoCount - 1);
                }

                dgvServoConfig.Rows[row].Cells[15].Value = RobotConfig.Servos[target].Name;
                return "servo " + servo + " 15 -> " + RobotConfig.Servos[target].Name +
                       " (pending; run apply-servo)";
            }

            if (column >= 16 && column <= 19)
            {
                bool known = false;
                ReferenceJoint[] joints = ReferenceConfig.Joints;
                for (int i = 0; i < joints.Length; i++)
                {
                    if (string.Equals(ReferenceConfig.DisplayName(joints[i]), value,
                                      StringComparison.Ordinal))
                    {
                        known = true;
                        break;
                    }
                }
                if (!known)
                    return "servo: joint name from the Advanced reference list";
            }

            dgvServoConfig.Rows[row].Cells[column].Value = value;
            return "servo " + servo + " " + column + " -> " + value +
                   " (pending; run apply-servo)";
        }

        private int FindServoRow(int servo)
        {
            for (int i = 0; i < dgvServoConfig.Rows.Count; i++)
            {
                object cell = dgvServoConfig.Rows[i].Cells[0].Value;
                int id;
                if (cell != null &&
                    int.TryParse(Convert.ToString(cell, CultureInfo.InvariantCulture),
                                 NumberStyles.Integer, CultureInfo.InvariantCulture, out id) &&
                    id == servo)
                {
                    return i;
                }
            }
            return -1;
        }

        private string CliSetSkeleton(string rowText, string field, string value)
        {
            if (skeletonSettingsConfig == null)
                return "skeleton: unavailable";
            if (!string.Equals(field, "visible", StringComparison.OrdinalIgnoreCase))
                return "skeleton <row> visible on|off";
            bool on;
            if (!TryParseOnOff(value, out on))
                return "skeleton: on|off";
            int row;
            if (!int.TryParse(rowText, NumberStyles.Integer, CultureInfo.InvariantCulture, out row) ||
                !skeletonSettingsConfig.SetPartVisible(row, on))
            {
                return "skeleton: unknown row";
            }
            return "skeleton " + row + " visible -> " + OnOff(on);
        }

        /// <summary>
        /// Read-only dump of the servo degree each channel produces this frame:
        /// the joint angle the cards show, the remap applied to it, and the number
        /// the Arduino would be sent. Writes nothing and commands nothing - it
        /// exists because the cards only carry joint angles, and calibrating a
        /// mount needs the servo side of the same number.
        /// </summary>
        private string CliServoDegrees()
        {
            float[] angles = _outputAngles;
            if (angles == null || angles.Length < RobotConfig.ServoCount)
                return "servos: no solver frame yet";

            StringBuilder text = new StringBuilder();
            text.Append("servos\r\n");
            for (int i = 0; i < RobotConfig.ServoCount; i++)
            {
                // This build drives the right shoulder only; the excluded rows are
                // still in the profile, but they are not part of this readout.
                if (_profile != null && !_profile.Sends(i))
                    continue;

                ServoConfig c = RobotConfig.Servos[i];
                bool inScope = _profile == null || _profile.Sends(i);
                text.Append(string.Format(CultureInfo.InvariantCulture,
                    "{0,2}  {1,-13}  joint {2,7:0.0}   servo {3,6:0.0}   neutral {4,5:0.0}   remap {5,4:0}..{6,-4:0}  travel {7,3:0}..{8,-3:0}  {9}\r\n",
                    i, c.Name, angles[i], RobotConfig.ToServo(c, angles[i]), RobotConfig.NeutralServo(c),
                    c.RemapMin, c.RemapMax, c.ServoMin, c.ServoMax,
                    inScope ? "active" : "excluded"));
            }
            return text.ToString().TrimEnd();
        }

        /// <summary>
        /// Read-only dump of what the solver produced this frame: the 19 channel
        /// values and, for each shoulder, the physical joint angle recovered from
        /// its channel. Writes nothing and commands nothing - it exists so the
        /// maths can be checked without a debug session.
        /// </summary>
        private string CliAngles()
        {
            float[] angles = _displayAngles;
            if (angles == null || angles.Length < RobotConfig.ServoCount)
                return "angles: no solver frame yet";

            string text = "angles";
            for (int i = 0; i < angles.Length; i++)
                text += " " + angles[i].ToString("0.0", CultureInfo.InvariantCulture);
            text += " | " + DescribeJoint("R sh", (int)ServoIndex.RShoulderPitch);
            text += " | state " + ChannelStateText();
            return text;
        }

        /// <summary>
        /// One character per servo channel: S solved this frame, - unobservable
        /// (the essential joints were not measured), x excluded by the scope. Read
        /// left to right in ServoIndex order, so the omit logic is auditable from
        /// the terminal without a debug session.
        /// </summary>
        private string ChannelStateText()
        {
            ChannelState[] states = _channelStates;
            if (states == null)
                return "none";

            string text = string.Empty;
            for (int i = 0; i < RobotConfig.ServoCount; i++)
            {
                ChannelState state = i < states.Length ? states[i] : ChannelState.Excluded;
                text += state == ChannelState.Solved ? "S"
                      : state == ChannelState.Excluded ? "x"
                      : "-";
            }
            return text;
        }

        private string DescribeJoint(string label, int firstChannel)
        {
            string text = label;
            for (int i = 0; i < 3; i++)
            {
                // The channel holds the joint angle now, so there is nothing to undo.
                text += " " + _displayAngles[firstChannel + i].ToString("0.00", CultureInfo.InvariantCulture);
            }
            return text;
        }

        /// <summary>
        /// The raw body frame, for the "the sensor does not see me" case. One line
        /// per slot the sensor offers and, for every tracked body, the 25 joint
        /// states in JointType order. It separates the two failures that look the
        /// same on the status line: no slot tracked (the sensor never locked a
        /// body, which is placement or the depth field of view) and a tracked body
        /// with only a few joints (stage 1 draws whatever it reported).
        /// </summary>
        private string CliBody()
        {
            if (_bodies == null)
                return "body: no body frame yet (sensor not connected)";

            int tracked = 0;
            for (int i = 0; i < _bodies.Length; i++)
            {
                if (_bodies[i] != null && _bodies[i].IsTracked)
                    tracked++;
            }

            string header = "body: " + tracked + "/" + _bodies.Length +
                            " tracked | locked " + _lockedBodyId;
            if (tracked == 0)
                return header + " | no slot tracked, the sensor has not locked a body";

            StringBuilder text = new StringBuilder(header);
            for (int i = 0; i < _bodies.Length; i++)
            {
                Body body = _bodies[i];
                if (body == null || !body.IsTracked)
                    continue;

                text.Append("\r\n  slot ").Append(i)
                    .Append(" id ").Append(body.TrackingId)
                    .Append(" z ")
                    .Append(body.Joints[JointType.SpineShoulder].Position.Z
                        .ToString("0.00", CultureInfo.InvariantCulture));

                for (int j = 0; j < BodyJointNames.Length; j++)
                {
                    if (j > 0)
                        text.Append(' ');
                    text.Append(BodyJointNames[j])
                        .Append(JointStateMark(body.Joints[(JointType)j].TrackingState));
                }
            }

            return text.ToString();
        }

        /// <summary>T tracked, I inferred, - not tracked.</summary>
        private static string JointStateMark(TrackingState state)
        {
            return state == TrackingState.Tracked ? "=T"
                 : state == TrackingState.Inferred ? "=I"
                 : "=-";
        }

        // JointType order, used by the `body` diagnostic.
        private static readonly string[] BodyJointNames =
        {
            "SpineBase", "SpineMid", "Neck", "Head",
            "ShoulderL", "ElbowL", "WristL", "HandL",
            "ShoulderR", "ElbowR", "WristR", "HandR",
            "HipL", "KneeL", "AnkleL", "FootL",
            "HipR", "KneeR", "AnkleR", "FootR",
            "SpineShoulder", "HandTipL", "ThumbL", "HandTipR", "ThumbR"
        };

        private string CliStatus()
        {
            string tab = tabControl1 != null && tabControl1.SelectedTab != null
                ? tabControl1.SelectedTab.Text
                : "-";
            return "tab=" + tab +
                   " theme=" + (UiTheme.IsDark ? "dark" : "light") +
                   " mode=" + UiTheme.Mode +
                   " scope=" + _profile.WindowTitle;
        }

        /// <summary>
        /// The tracking-event record. Off by default and file-only: there is no
        /// button, because a diagnostic recording is something the operator asks
        /// for on purpose.
        /// </summary>
        private string CliTrackingLog(string tail)
        {
            string token = (tail ?? string.Empty).Trim().ToLowerInvariant();

            if (token.Length == 0)
            {
                if (!_trackingLog.IsActive)
                    return "log: inactive   (log activate | log deactivate)";
                return "log: active " + _trackingLog.Events +
                       " event(s)" + (_trackingLog.IsFull ? " FULL" : string.Empty) +
                       " -> " + _trackingLog.FilePath;
            }

            if (token == "activate" || token == "on" || token == "start")
                return _trackingLog.Activate(Environment.TickCount);

            if (token == "deactivate" || token == "off" || token == "stop")
                return _trackingLog.Deactivate();

            return "log <activate|deactivate>";
        }

        [DllImport("user32.dll")]
        private static extern bool PrintWindow(IntPtr hwnd, IntPtr hdc, uint flags);

        /// <summary>
        /// Everything after the verb, for commands whose argument may contain
        /// spaces. Surrounding double quotes are dropped.
        /// </summary>
        private static string RestOfLine(string line, string verb)
        {
            if (line == null || verb == null)
                return null;

            // Find the verb rather than assume it starts the line: the console may
            // hand over leading whitespace.
            int at = line.IndexOf(verb, StringComparison.Ordinal);
            if (at < 0)
                return null;

            string rest = line.Substring(at + verb.Length).Trim();
            if (rest.Length >= 2 && rest[0] == '"' && rest[rest.Length - 1] == '"')
                rest = rest.Substring(1, rest.Length - 2).Trim();
            return rest.Length == 0 ? null : rest;
        }

        private string CliScreenshot(string path)
        {
            if (WindowState == FormWindowState.Minimized)
                return "shot: window is minimized";

            if (string.IsNullOrEmpty(path))
            {
                // Manual captures live beside the EXE: bin\Demos\test\screenshots.
                string folder = Path.Combine(Application.StartupPath, "test", "screenshots");
                Directory.CreateDirectory(folder);
                path = Path.Combine(folder, "shot-" +
                    DateTime.Now.ToString("yyyyMMdd-HHmmss", CultureInfo.InvariantCulture) +
                    ".png");
            }
            else
            {
                string folder = Path.GetDirectoryName(path);
                if (!string.IsNullOrEmpty(folder))
                    Directory.CreateDirectory(folder);
            }

            using (Bitmap bitmap = new Bitmap(Math.Max(1, Width), Math.Max(1, Height)))
            {
                using (Graphics graphics = Graphics.FromImage(bitmap))
                {
                    IntPtr hdc = graphics.GetHdc();
                    bool captured;
                    try
                    {
                        captured = PrintWindow(Handle, hdc, 2);
                    }
                    finally
                    {
                        graphics.ReleaseHdc(hdc);
                    }

                    if (!captured)
                        graphics.CopyFromScreen(Left, Top, 0, 0,
                                                new Size(Width, Height));
                }

                bitmap.Save(path, ImageFormat.Png);
            }

            return "shot -> " + path;
        }
    }
}
