
using System;
using System.Drawing;
using System.Drawing.Imaging;
using System.Globalization;
using System.IO;
using System.Numerics;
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
            CliWrite("Integrated Rig CLI ready. Type 'help' for commands.");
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
                case "parts":
                    return CliParts(RestOfLine(line, parts[0]));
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
                    {
                        string camera = CliSetCheck(chkShowCamera, argument, "camera");
                        if (chkShowCamera != null)
                            ApplyKinectConfig();
                        return camera;
                    }
                case "overlay":
                    {
                        string overlay = CliSetCheck(chkSkeletonOverlay, argument, "overlay");
                        if (chkSkeletonOverlay != null)
                            ApplyKinectConfig();
                        return overlay;
                    }
                case "body":
                    return CliBody();
#if !DEMO_PLACEHOLDER
                case "face":
                    return CliFace();
#endif
                case "wrist":
                    return CliWrist();
                case "elbow":
                    return CliElbow();
                case "thumb":
                    return CliThumb();
                case "neck":
                    return CliNeck();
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
                    return CliSetPlaceholderPose(RestOfLine(line, parts[0]));
                case "selftest":
                    return CliSelfTest();
                case "verify":
                    return CliVerify(RestOfLine(line, parts[0]));
#endif
                case "calibrate":
#if DEMO_PLACEHOLDER
                    // The placeholder has no hardware; calibrating the synthetic
                    // body is a test action, not a motion command.
                    btnCalibrate_Click(this, EventArgs.Empty);
                    return "calibrate";
#else
                    return "operator-only control; use the GUI";
#endif
                case "estop":
                case "pause":
                case "ready":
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
                "  parts [list|all|none|set neck,rightShoulder,...]   active part set\r\n" +
                "  apply-servo   save-config   save-config-as <name>\r\n" +
                "  config <name>   config-list   load-config [name]   servo config library\r\n" +
                "  settings   settings-defaults   settings-reset   this build's app-settings.xml\r\n" +
                "  camera <on|off>   overlay <on|off>   flip-2d <on|off>\r\n" +
                "  ui-rate <n>   ik-rate <n>   smoothing <n>   neutral-buffer <ms>\r\n" +
                "  scale <index>   body-mode <index>   port <index>   baud <index>\r\n" +
                "  body   dump the sensor's body slots and joint states\r\n" +
#if !DEMO_PLACEHOLDER
                "  face   dump the landmark and rotation-only face samples\r\n" +
#endif
                "  wrist   dump both wrist frames, channel states and hold reasons\r\n" +
                "  elbow   dump both elbow rolls, orientation sources and channel states\r\n" +
                "  thumb   dump raw thumb side, latched side and agreement\r\n" +
                "  neck    dump neck calibration, absolute face angles and channels 0-4\r\n" +
                "  servo <#absolute> <column> <value>   skeleton <row> visible <on|off>\r\n" +
                "  param <key> <value>   edit one Additional parameter; param reset asks first\r\n" +
                "  angles   dump the 19 channel angles and the shoulder joint angles\r\n" +
                "  servos   dump each channel's joint angle, remap and servo degree\r\n" +
                "  shot [path] (default: test\\screenshots)   status   help   quit\r\n" +
                "  log activate | log deactivate   tracking events, edge-triggered only\r\n" +
                "  pose <pitch> <yaw> <roll> [elbow]   placeholder only: right arm\r\n" +
                "  pose <L|R> p y r ep er wp wy   one full arm, other arm straight\r\n" +
                "  pose neck <yaw> <pitch> <roll>   head angles\r\n" +
                "  selftest   placeholder only: pose versus solved angles, PASS/FAIL\r\n" +
                "  verify   placeholder only: every static pose, all parts, worst errors";
        }

#if DEMO_PLACEHOLDER
        /// <summary>
        /// The placeholder build's pose hook. Three forms:
        ///   pose p y r [elbow]             right shoulder (the original form)
        ///   pose L|R p y r ep er wp wy     one full seven-angle arm
        ///   pose neck yaw pitch roll       head angles
        /// A full arm leaves the other arm straight, so a pose is still one body.
        /// </summary>
        private string CliSetPlaceholderPose(string rest)
        {
            if (_placeholder == null)
                return "pose: placeholder is not running";

            string[] text = (rest ?? string.Empty).Split(
                new[] { ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);
            if (text.Length == 0)
                return "pose p y r [elbow] | pose L|R p y r ep er wp wy | pose neck y p r";

            PlaceholderPose pose = PlaceholderPoseFormat.ArmsForward();
            pose.Name = "cli pose";

            if (string.Equals(text[0], "neck", StringComparison.OrdinalIgnoreCase))
            {
                if (text.Length < 4 ||
                    !TryRead(text, 1, out pose.Neck[0]) ||
                    !TryRead(text, 2, out pose.Neck[1]) ||
                    !TryRead(text, 3, out pose.Neck[2]))
                    return "pose neck <yaw> <pitch> <roll>";

                pose.Note = "neck y " + pose.Neck[0] + " p " + pose.Neck[1] + " r " + pose.Neck[2];
                _placeholder.SetPose(pose);
                return pose.Note;
            }

            bool side = string.Equals(text[0], "L", StringComparison.OrdinalIgnoreCase) ||
                        string.Equals(text[0], "R", StringComparison.OrdinalIgnoreCase);

            if (side)
            {
                float[] angles = new float[7];
                if (text.Length < 8)
                    return "pose L|R p y r ep er wp wy";
                for (int i = 0; i < 7; i++)
                {
                    if (!TryRead(text, i + 1, out angles[i]))
                        return "pose L|R p y r ep er wp wy";
                }

                if (string.Equals(text[0], "L", StringComparison.OrdinalIgnoreCase))
                    Array.Copy(angles, pose.Left, 7);
                else
                    Array.Copy(angles, pose.Right, 7);

                pose.Note = text[0].ToUpperInvariant() + " p " + angles[0] + " y " + angles[1] +
                            " r " + angles[2] + " ep " + angles[3] + " er " + angles[4] +
                            " wp " + angles[5] + " wy " + angles[6];
                _placeholder.SetPose(pose);
                return pose.Note;
            }

            float pitch, yaw, roll;
            float elbow = 40f;
            if (text.Length < 3 ||
                !TryRead(text, 0, out pitch) ||
                !TryRead(text, 1, out yaw) ||
                !TryRead(text, 2, out roll))
                return "pose p y r [elbow] | pose L|R p y r ep er wp wy | pose neck y p r";
            if (text.Length > 3 && !TryRead(text, 3, out elbow))
                return "pose p y r [elbow] | pose L|R p y r ep er wp wy | pose neck y p r";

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

        /// <summary>
        /// The three head angles the synthetic face actually encodes for a pose
        /// triple, using the same ZYX product and extraction the neck reads.
        /// </summary>
        private static void NeckExpected(float[] neck, out float yaw, out float pitch,
                                         out float roll)
        {
            System.Numerics.Vector4 v =
                PlaceholderKinect.HeadQuaternion(neck[0], neck[1], neck[2]);
            Quaternion q = Quaternion.Normalize(new Quaternion(v.X, v.Y, v.Z, v.W));

            double w = q.W, x = q.X, y = q.Y, z = q.Z;
            double p = Math.Atan2(2.0 * ((y * z) + (w * x)),
                                  (w * w) - (x * x) - (y * y) + (z * z)) * 180.0 / Math.PI;
            double ya = Math.Asin(Clamp((float)(2.0 * ((w * y) - (x * z))), -1f, 1f)) * 180.0 / Math.PI;
            double r = Math.Atan2(2.0 * ((x * y) + (w * z)),
                                  (w * w) - (x * x) + (y * y) - (z * z)) * 180.0 / Math.PI;

            pitch = (float)Clamp((float)(-p),
                -MathParameters.NeckHeadPitchRangeDeg, MathParameters.NeckHeadPitchRangeDeg);
            yaw = (float)Clamp((float)ya,
                -MathParameters.NeckHeadYawRangeDeg, MathParameters.NeckHeadYawRangeDeg);
            roll = (float)Clamp((float)r,
                -MathParameters.NeckHeadRollRangeDeg, MathParameters.NeckHeadRollRangeDeg);
        }

        private static float Clamp(float value, float min, float max)
        {
            if (value < min) return min;
            if (value > max) return max;
            return value;
        }

        private static bool TryRead(string[] text, int index, out float value)
        {
            value = 0f;
            return index >= 0 && index < text.Length &&
                   float.TryParse(text[index], NumberStyles.Float,
                                  CultureInfo.InvariantCulture, out value);
        }

        /// <summary>
        /// Every static pose through a fresh solver: build the body from known
        /// angles, let the filters settle, then compare. Shoulder pitch/yaw,
        /// elbow pitch and the neck are scored; the roll and wrist definitions
        /// differ between the standalone apps and the head-frame, so they are
        /// reported as information, not pass/fail.
        /// </summary>
        private string CliVerify(string argument)
        {
            if (_placeholder == null)
                return "verify: placeholder is not running";

            KinematicsPose[] poses = KinematicsCases.Static;
            if (poses == null || poses.Length == 0)
                return "verify: no static poses";

            ScopeProfile profile = DemoScopes.Compose(DemoScope.All, DemoParts.DefaultActive());
            float[] zero = new float[7];
            float[] zeroNeck = new float[3];
            Vector3[] neutralJoints = PlaceholderSweep.BuildBody(
                zero, zero, zeroNeck, PlaceholderPoseFormat.DefaultLengths());
            MainJoints neutral = PlaceholderSweep.ToMainJoints(neutralJoints, true);

            float worstPitch = 0f, worstYaw = 0f, worstElbow = 0f, worstNeck = 0f;
            float worstRoll = 0f, worstWrist = 0f;
            int rows = 0, fails = 0, held = 0;
            int[] heldByChannel = new int[RobotConfig.ServoCount];
            StringBuilder detail = new StringBuilder();

            for (int p = 0; p < poses.Length; p++)
            {
                KinematicsPose pose = poses[p];
                Vector3[] joints = PlaceholderSweep.BuildBody(
                    pose.Left, pose.Right, pose.Neck, PlaceholderPoseFormat.DefaultLengths());
                MainJoints body = PlaceholderSweep.ToMainJoints(joints, true);
                body.FaceQuaternion = PlaceholderKinect.HeadQuaternion(
                    pose.Neck[0], pose.Neck[1], pose.Neck[2]);
                body.FaceOrientationValid = true;
                body.FaceConfidence = 0.9f;

                IkSolver solver = new IkSolver();
                solver.Calibrate(neutral);

                IkResult result = null;
                float[] previous = null;
                for (int frame = 0; frame < 60; frame++)
                {
                    bool reach;
                    result = solver.Solve(body, previous, profile, out reach);
                    previous = result.Angles;
                }

                rows++;
                bool rowFail = false;

                // Shoulder pitch and yaw, both arms. The roll is measured from
                // the calibration pose, so subtract the solver's own reference.
                rowFail |= Scored(result, 0, pose.Right[0], 5, solver, ref worstPitch, ref held);
                rowFail |= Scored(result, 0, pose.Left[0], 8, solver, ref worstPitch, ref held);
                rowFail |= Scored(result, 1, pose.Right[1], 6, solver, ref worstYaw, ref held);
                rowFail |= Scored(result, 1, pose.Left[1], 9, solver, ref worstYaw, ref held);

                // Elbow pitch, both sides.
                rowFail |= Scored(result, 3, pose.Right[3], 11, solver, ref worstElbow, ref held);
                rowFail |= Scored(result, 3, pose.Left[3], 13, solver, ref worstElbow, ref held);

                // Information only: shoulder roll, elbow roll, wrist.
                worstRoll = Math.Max(worstRoll, Delta(result, 2, pose.Right[2], 7, solver));
                worstRoll = Math.Max(worstRoll, Delta(result, 2, pose.Left[2], 10, solver));
                worstWrist = Math.Max(worstWrist, Delta(result, 5, pose.Right[5], 15, solver));
                worstWrist = Math.Max(worstWrist, Delta(result, 6, pose.Right[6], 16, solver));

                // Neck, in head degrees. The expected value is the decomposition
                // of the same quaternion the synthetic face encodes, not the raw
                // pose triple: the ZYX product and the Euler extraction differ by
                // a degree or two on a combined turn/nod/tilt, and the standalone
                // app has exactly the same reduction. The mechanism clamps to its
                // head ranges, so a pose past them is expected clipped.
                if (result.NeckOk && result.NeckAngles != null &&
                    result.NeckAngles.Length >= 3)
                {
                    float expectedYaw, expectedPitch, expectedRoll;
                    NeckExpected(pose.Neck, out expectedYaw, out expectedPitch, out expectedRoll);

                    float y = Math.Abs(PlaceholderSweep.Wrap180(result.NeckAngles[0] - expectedYaw));
                    float pi = Math.Abs(PlaceholderSweep.Wrap180(result.NeckAngles[1] - expectedPitch));
                    float r = Math.Abs(PlaceholderSweep.Wrap180(result.NeckAngles[2] - expectedRoll));
                    float d = Math.Max(y, Math.Max(pi, r));
                    worstNeck = Math.Max(worstNeck, d);
                    if (d > 1.5f)
                        rowFail = true;
                }
                else
                {
                    held++;
                }

                // Every active channel except the stubbed left wrist must solve.
                for (int c = 0; c < RobotConfig.ServoCount; c++)
                {
                    if (c == (int)ServoIndex.LWristPitch ||
                        c == (int)ServoIndex.LWristYaw)
                        continue;
                    if (profile.Sends(c) && !result.SolvedChannels[c])
                    {
                        held++;
                        heldByChannel[c]++;
                    }
                }

                if (rowFail)
                {
                    fails++;
                    if (detail.Length < 600)
                    {
                        detail.Append("  FAIL ").Append(pose.Name)
                              .Append(" | p ").Append(pose.Right[0].ToString("0.0", CultureInfo.InvariantCulture))
                              .Append(" y ").Append(pose.Right[1].ToString("0.0", CultureInfo.InvariantCulture))
                              .Append(" ep ").Append(pose.Right[3].ToString("0.0", CultureInfo.InvariantCulture))
                              .AppendLine();
                    }
                }
            }

            string summary = "verify " + rows + " poses | fail " + fails + " | held " + held +
                " | worst shoulder p " + worstPitch.ToString("0.00", CultureInfo.InvariantCulture) +
                " y " + worstYaw.ToString("0.00", CultureInfo.InvariantCulture) +
                " | elbow " + worstElbow.ToString("0.00", CultureInfo.InvariantCulture) +
                " | neck " + worstNeck.ToString("0.00", CultureInfo.InvariantCulture) +
                " | info roll " + worstRoll.ToString("0.0", CultureInfo.InvariantCulture) +
                " wrist " + worstWrist.ToString("0.0", CultureInfo.InvariantCulture);

            StringBuilder heldText = new StringBuilder();
            for (int c = 0; c < heldByChannel.Length; c++)
            {
                if (heldByChannel[c] == 0)
                    continue;
                if (heldText.Length > 0)
                    heldText.Append(' ');
                heldText.Append(RobotConfig.Servos[c].Name).Append('=').Append(heldByChannel[c]);
            }
            if (heldText.Length > 0)
                summary += "\r\nheld: " + heldText;

            if (detail.Length > 0)
                summary += "\r\n" + detail.ToString().TrimEnd();
            return summary;
        }

        private static bool Scored(IkResult result, int poseIndex, float expected,
                                   int channel, IkSolver solver, ref float worst, ref int held)
        {
            if (result.ChannelStates == null ||
                result.ChannelStates[channel] != ChannelState.Solved)
            {
                held++;
                return false;
            }

            float reference = channel == (int)ServoIndex.RShoulderRoll ||
                              channel == (int)ServoIndex.LShoulderRoll
                ? solver.RollReference(channel)
                : 0f;
            float delta = Math.Abs(PlaceholderSweep.Wrap180(
                result.OutputAngles[channel] - (expected - reference)));
            if (delta > worst)
                worst = delta;
            return delta > 1.0f;
        }

        private static float Delta(IkResult result, int poseIndex, float expected,
                                   int channel, IkSolver solver)
        {
            if (result.ChannelStates == null ||
                result.ChannelStates[channel] != ChannelState.Solved)
                return 0f;

            float reference = channel == (int)ServoIndex.RShoulderRoll ||
                              channel == (int)ServoIndex.LShoulderRoll
                ? solver.RollReference(channel)
                : 0f;
            return Math.Abs(PlaceholderSweep.Wrap180(
                result.OutputAngles[channel] - (expected - reference)));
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
                return "selftest: no FK pose selected; run pose first";
            if (_displayAngles == null || _channelStates == null)
                return "selftest: no solved frame yet";

            StringBuilder sb = new StringBuilder();
            bool ok = true;

            CheckArm(sb, pose.Right, "R sh", (int)ServoIndex.RShoulderPitch, ref ok);
            CheckArm(sb, pose.Left, "L sh", (int)ServoIndex.LShoulderPitch, ref ok);

            CheckOne(sb, "R elbow p", pose.Right[3], (int)ServoIndex.RElbowPitch, 1f, ref ok);
            CheckOne(sb, "L elbow p", pose.Left[3], (int)ServoIndex.LElbowPitch, 1f, ref ok);

            // The neck is compared in head degrees, clipped to the mechanism's
            // ranges, because a pose past them is expected to come back clipped.
            string[] neckNames = { "neck yaw", "neck pitch", "neck roll" };
            if (!_neckOk)
            {
                sb.AppendLine("neck HELD");
                ok = false;
            }
            else
            {
                float expectedYaw, expectedPitch, expectedRoll;
                NeckExpected(pose.Neck, out expectedYaw, out expectedPitch, out expectedRoll);
                float[] expected = { expectedYaw, expectedPitch, expectedRoll };
                for (int i = 0; i < 3; i++)
                {
                    float got = _neckAngles[i];
                    float delta = Math.Abs(PlaceholderSweep.Wrap180(got - expected[i]));
                    bool pass = delta <= 1.5f;
                    ok = ok && pass;
                    sb.Append(neckNames[i].PadRight(11))
                      .Append(" expected ").Append(expected[i].ToString("0.00", CultureInfo.InvariantCulture))
                      .Append("  solved ").Append(got.ToString("0.00", CultureInfo.InvariantCulture))
                      .Append("  delta ").Append(delta.ToString("0.00", CultureInfo.InvariantCulture))
                      .Append(pass ? "  PASS" : "  FAIL")
                      .AppendLine();
                }
            }

            sb.Append(ok ? "selftest PASS" : "selftest FAIL");
            return sb.ToString();
        }

        private void CheckArm(StringBuilder sb, float[] expectedAngles, string label,
                              int firstChannel, ref bool ok)
        {
            string[] names = { "pitch", "yaw", "roll" };
            for (int i = 0; i < 3; i++)
            {
                int channel = firstChannel + i;
                float reference = i == 2 ? _ik.RollReference(channel) : 0f;
                CheckOne(sb, label + " " + names[i], expectedAngles[i] - reference,
                         channel, 0.5f, ref ok);
            }
        }

        private void CheckOne(StringBuilder sb, string label, float expected, int channel,
                              float tolerance, ref bool ok)
        {
            bool solved = _channelStates != null &&
                          channel < _channelStates.Length &&
                          _channelStates[channel] == ChannelState.Solved;
            float got = _displayAngles != null && channel < _displayAngles.Length
                ? _displayAngles[channel] : 0f;
            float delta = Math.Abs(PlaceholderSweep.Wrap180(got - expected));
            bool pass = solved && delta <= tolerance;
            ok = ok && pass;

            float servo = RobotConfig.ToServo(RobotConfig.Servos[channel], got);
            sb.Append(label.PadRight(12))
              .Append(" expected ").Append(expected.ToString("0.00", CultureInfo.InvariantCulture))
              .Append("  solved ").Append(got.ToString("0.00", CultureInfo.InvariantCulture))
              .Append("  delta ").Append(delta.ToString("0.00", CultureInfo.InvariantCulture))
              .Append("  servo ").Append(servo.ToString("0.0", CultureInfo.InvariantCulture))
              .Append(pass ? "  PASS" : (solved ? "  FAIL" : "  HELD"))
              .AppendLine();
        }
#endif

        /// <summary>
        /// The active part set, so the testing harness can bench one part at a
        /// time without touching the GUI. Mirrors the Advanced Parts group.
        /// </summary>
#if !DEMO_PLACEHOLDER
        /// <summary>
        /// Reads the face sample that drives the landmarks and the neck. The age,
        /// points, rotation flag and quaternion are what separate "face seen"
        /// from "head angle known".
        /// </summary>
        private string CliFace()
        {
            FaceTrackSource source = _face;
            if (source == null)
                return "face: source not started";

            int now = Environment.TickCount;
            FaceTrackSource.Sample sample = source.Latest;
            StringBuilder text = new StringBuilder();
            text.AppendLine("face");

            text.Append("  sample ");
            if (sample == null || sample.Tick == 0)
                text.AppendLine("none");
            else
                text.Append("age ").Append(now - sample.Tick).Append("ms")
                    .Append(" | points ").Append(sample.HasPoints ? 1 : 0)
                    .Append(" | eyes ").Append(sample.HasEyes ? 1 : 0)
                    .Append(" | rot ").Append(sample.HasRotation ? 1 : 0)
                    .Append(" | conf ").Append(sample.Confidence.ToString("0.00", CultureInfo.InvariantCulture))
                    .Append(" | id ").Append(sample.TrackingId)
                    .AppendLine();

            if (sample != null && sample.HasRotation)
            {
                text.Append("  quaternion ")
                    .Append(sample.QX.ToString("0.000", CultureInfo.InvariantCulture)).Append(' ')
                    .Append(sample.QY.ToString("0.000", CultureInfo.InvariantCulture)).Append(' ')
                    .Append(sample.QZ.ToString("0.000", CultureInfo.InvariantCulture)).Append(' ')
                    .Append(sample.QW.ToString("0.000", CultureInfo.InvariantCulture))
                    .AppendLine();
            }

            text.Append("  confidence ").Append(_faceConfidence.ToString("0.00", CultureInfo.InvariantCulture))
                .Append(" | locked body ").Append(_lockedBodyId);
            if (_latestSnapshot != null)
            {
                text.Append(" | applied rot ").Append(_latestSnapshot.FaceOrientationValid ? 1 : 0)
                    .Append(" conf ").Append(_latestSnapshot.FaceConfidence.ToString("0.00", CultureInfo.InvariantCulture));
            }
            return text.ToString().TrimEnd();
        }
#endif

        /// <summary>
        /// Both wrist frames and the reason each channel is solved or held. The
        /// right wrist still uses the thumb and the EndOn/EdgeOn gate; the left
        /// wrist uses the palm/fingertip frame and no thumb. This command tells
        /// which input is missing instead of leaving the readout on a dash.
        /// </summary>
        private string CliWrist()
        {
            MainJoints s = _latestSnapshot;
            StringBuilder text = new StringBuilder();
            text.AppendLine("wrist");

            text.Append("  R calib ").Append(_ik.WristIsCalibrated ? 1 : 0);
            if (s != null)
            {
                text.Append(" | elbow ").Append(Flag(s.ElbowRValid, s.ElbowRInferred))
                    .Append(" wrist ").Append(Flag(s.WristRValid, s.WristRInferred))
                    .Append(" hand ").Append(Flag(s.HandRValid, s.HandRInferred))
                    .Append(" tip ").Append(Flag(s.HandTipRValid, s.HandTipRInferred))
                    .Append(" thumb ").Append(Flag(s.ThumbRValid, s.ThumbRInferred));
            }
            else
            {
                text.Append(" | no body");
            }
            text.Append(" | ch15 ").Append(StateChar(15))
                .Append(" ch16 ").Append(StateChar(16))
                .Append(" | ").Append(_ik.RightWristStatus)
                .AppendLine();

            text.Append("  L calib ").Append(_ik.LeftWristIsCalibrated ? 1 : 0);
            if (s != null)
            {
                text.Append(" | elbow ").Append(Flag(s.ElbowLValid, s.ElbowLInferred))
                    .Append(" wrist ").Append(Flag(s.WristLValid, s.WristLInferred))
                    .Append(" hand ").Append(Flag(s.HandLValid, s.HandLInferred))
                    .Append(" tip ").Append(Flag(s.HandTipLValid, s.HandTipLInferred));
            }
            else
            {
                text.Append(" | no body");
            }
            text.Append(" | ch17 ").Append(StateChar(17))
                .Append(" ch18 ").Append(StateChar(18))
                .Append(" | ").Append(_ik.LeftWristStatus);

            return text.ToString().TrimEnd();
        }

        /// <summary>
        /// Both elbow rolls, the orientation sources behind them and whether the
        /// thumb latch exists. The roll is no longer read from the thumb; this
        /// line proves which source each side used this frame.
        /// </summary>
        private string CliElbow()
        {
            MainJoints s = _latestSnapshot;
            StringBuilder text = new StringBuilder();
            text.AppendLine("elbow");

            text.Append("  R roll src ").Append(_ik.RightElbowRollSource);
            if (s != null)
            {
                text.Append(" | wrist ori ").Append(Flag(s.WristROrientationValid))
                    .Append(" | elbow ori ").Append(Flag(s.ElbowROrientationValid))
                    .Append(" | thumb ").Append(Flag(s.ThumbRValid, s.ThumbRInferred));
            }
            else
            {
                text.Append(" | no body");
            }
            text.Append(" | ch12 ").Append(StateChar(12)).AppendLine();

            text.Append("  L roll src ").Append(_ik.LeftElbowRollSource);
            if (s != null)
            {
                text.Append(" | wrist ori ").Append(Flag(s.WristLOrientationValid))
                    .Append(" | elbow ori ").Append(Flag(s.ElbowLOrientationValid))
                    .Append(" | thumb ").Append(Flag(s.ThumbLValid, s.ThumbLInferred));
            }
            else
            {
                text.Append(" | no body");
            }
            text.Append(" | ch14 ").Append(StateChar(14));

            return text.ToString().TrimEnd();
        }

        /// <summary>
        /// The raw thumb side beside the latched side. The rig only uses the
        /// latched one; a large agreement angle is the jump that used to reach
        /// the elbow roll and now does not.
        /// </summary>
        private string CliThumb()
        {
            MainJoints s = _latestSnapshot;
            StringBuilder text = new StringBuilder();
            text.AppendLine("thumb");
            AppendThumbLine(text, s, true);
            AppendThumbLine(text, s, false);
            return text.ToString().TrimEnd();
        }

        private static void AppendThumbLine(StringBuilder text, MainJoints s, bool left)
        {
            text.Append(left ? "  L" : "  R");
            if (s == null)
            {
                text.AppendLine(" | no body");
                return;
            }

            Vector3 wrist = left ? s.WristL : s.WristR;
            Vector3 hand = left ? s.HandL : s.HandR;
            Vector3 thumb = left ? s.ThumbL : s.ThumbR;
            bool wristOk = left ? s.WristLObserved : s.WristRObserved;
            bool handOk = left ? s.HandLObserved : s.HandRObserved;
            bool thumbOk = left ? s.ThumbLObserved : s.ThumbRObserved;
            bool latched = left ? s.HandSideL : s.HandSideR;
            Vector3 latchedAxis = left ? s.HandSideAxisL : s.HandSideAxisR;

            Vector3 rawSide = Vector3.Zero;
            bool haveRaw = false;
            if (wristOk && handOk && thumbOk)
            {
                Vector3 bone = hand - wrist;
                float boneLength = bone.Length();
                if (boneLength > 1e-4f)
                {
                    Vector3 boneDir = bone / boneLength;
                    Vector3 thumbVec = thumb - hand;
                    Vector3 projected = thumbVec - Vector3.Dot(thumbVec, boneDir) * boneDir;
                    if (projected.LengthSquared() > 1e-6f)
                    {
                        rawSide = Vector3.Normalize(projected);
                        haveRaw = true;
                    }
                }
            }

            bool haveAgreement = haveRaw && latched &&
                                 latchedAxis.LengthSquared() > 1e-6f;
            float agreement = 0f;
            if (haveAgreement)
            {
                float dot = Vector3.Dot(rawSide, Vector3.Normalize(latchedAxis));
                dot = Math.Max(-1f, Math.Min(1f, dot));
                agreement = (float)(Math.Acos(dot) * (180.0 / Math.PI));
            }

            text.Append(" latched ").Append(Flag(latched));
            if (latched)
                text.Append(' ').Append(Vec3(latchedAxis));
            text.Append(" | raw ").Append(haveRaw ? Vec3(rawSide) : "none");
            text.Append(" | agree ").Append(haveAgreement
                ? agreement.ToString("0.0", CultureInfo.InvariantCulture) + " deg"
                : "--");
            text.Append(" | thumb ")
                .Append(Flag(thumbOk, left ? s.ThumbLInferred : s.ThumbRInferred));
            text.AppendLine();
        }

        private static string Vec3(Vector3 v)
        {
            return "(" +
                v.X.ToString("+0.00;-0.00;0.00", CultureInfo.InvariantCulture) + "," +
                v.Y.ToString("+0.00;-0.00;0.00", CultureInfo.InvariantCulture) + "," +
                v.Z.ToString("+0.00;-0.00;0.00", CultureInfo.InvariantCulture) + ")";
        }

        /// <summary>
        /// Neck zero state and the absolute face angles it is judged against.
        /// "forward 1" means the app would accept the current head as the neck
        /// zero; "calib 0" means it is still waiting for that pose.
        /// </summary>
        private string CliNeck()
        {
            MainJoints s = _latestSnapshot;
            StringBuilder text = new StringBuilder();
            text.AppendLine("neck");
            text.Append("  calib ").Append(_ik.NeckIsCalibrated ? 1 : 0);

            if (s != null)
            {
                text.Append(" | face rot ").Append(Flag(s.FaceOrientationValid))
                    .Append(" conf ")
                    .Append(s.FaceConfidence.ToString("0.00", CultureInfo.InvariantCulture));

                float yaw = 0f, pitch = 0f, roll = 0f;
                bool haveAngles = false;
                bool forward = false;
                if (s.FaceOrientationValid)
                {
                    System.Numerics.Vector4 q = s.FaceQuaternion;
                    Quaternion face = new Quaternion(q.X, q.Y, q.Z, q.W);
                    if (face.LengthSquared() > 1e-6f)
                    {
                        face = Quaternion.Normalize(face);
                        NeckModule.FaceAngles(face, out yaw, out pitch, out roll);
                        forward = NeckModule.IsForwardFacing(face);
                        haveAngles = true;
                    }
                }

                text.Append(" | yaw ").Append(haveAngles
                        ? yaw.ToString("0.0", CultureInfo.InvariantCulture) : "--")
                    .Append(" pitch ").Append(haveAngles
                        ? pitch.ToString("0.0", CultureInfo.InvariantCulture) : "--")
                    .Append(" roll ").Append(haveAngles
                        ? roll.ToString("0.0", CultureInfo.InvariantCulture) : "--")
                    .Append(" | forward ").Append(forward ? 1 : 0);

                text.Append(" | ch0-4 ");
                for (int i = 0; i < 5; i++)
                    text.Append(StateChar(i));
            }
            else
            {
                text.Append(" | no body");
            }

            return text.ToString().TrimEnd();
        }

        private static string Flag(bool value)
        {
            return value ? "1" : "0";
        }

        /// <summary>1 = measured, 1i = sensor-inferred hint, 0 = missing.</summary>
        private static string Flag(bool value, bool inferred)
        {
            if (value)
                return "1";
            return inferred ? "1i" : "0";
        }

        private string StateChar(int channel)
        {
            if (_channelStates == null || channel < 0 || channel >= _channelStates.Length)
                return "?";
            ChannelState state = _channelStates[channel];
            return state == ChannelState.Solved ? "S" : state == ChannelState.Excluded ? "x" : "-";
        }

        private string CliParts(string argument)
        {
            string text = (argument ?? string.Empty).Trim();
            string verb = text.ToLowerInvariant();

            if (text.Length == 0 || verb == "list")
                return "parts " + DemoParts.Names(_activeParts) +
                       " | " + (_profile != null ? _profile.DisplayName : "no profile");

            if (verb == "all")
            {
                ApplyParts(DemoParts.DefaultActive());
                return "parts " + DemoParts.Names(_activeParts);
            }

            if (verb == "none")
            {
                ApplyParts(new DemoJoint[0]);
                return "parts none";
            }

            if (verb.StartsWith("set", StringComparison.Ordinal))
            {
                string list = text.Length > 3 ? text.Substring(3).Trim() : string.Empty;
                if (list.Length == 0)
                    return "parts set <names>   e.g. parts set neck,rightShoulder";

                DemoJoint[] parsed = DemoParts.Parse(list);
                ApplyParts(parsed);
                return "parts " + DemoParts.Names(_activeParts);
            }

            // A bare list of names is accepted as a set.
            ApplyParts(DemoParts.Parse(text));
            return "parts " + DemoParts.Names(_activeParts);
        }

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
            return on && _released ? "Freeze unavailable during release" : "freeze " + OnOff(_frozen);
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
            text += " | " + DescribeJoint("L sh", (int)ServoIndex.LShoulderPitch);
            text += " | " + DescribePair("R el", (int)ServoIndex.RElbowPitch);
            text += " | " + DescribePair("L el", (int)ServoIndex.LElbowPitch);
            text += " | " + DescribePair("R wr", (int)ServoIndex.RWristPitch);
            if (_neckOk)
            {
                text += " | neck " +
                    _neckAngles[0].ToString("0.0", CultureInfo.InvariantCulture) + " " +
                    _neckAngles[1].ToString("0.0", CultureInfo.InvariantCulture) + " " +
                    _neckAngles[2].ToString("0.0", CultureInfo.InvariantCulture);
            }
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
            return DescribeChannels(label, firstChannel, 3);
        }

        private string DescribePair(string label, int firstChannel)
        {
            return DescribeChannels(label, firstChannel, 2);
        }

        private string DescribeChannels(string label, int firstChannel, int count)
        {
            string text = label;
            for (int i = 0; i < count; i++)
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
