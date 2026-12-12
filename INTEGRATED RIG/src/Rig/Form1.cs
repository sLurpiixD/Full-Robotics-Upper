// Joint tracking form and runtime wiring.
using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Drawing;
using System.Drawing.Imaging;
using System.Globalization;
using System.IO;
using System.IO.Ports;
using System.Numerics;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;
using System.Windows.Forms;
using Timer = System.Windows.Forms.Timer;
using Emgu.CV;
using Emgu.CV.Structure;
using Microsoft.Kinect;

namespace robotics_control
{
public partial class Form1 : Form
    {
        private KinectSensor _sensor;
        private MultiSourceFrameReader _colorReader;
        private BodyFrameReader _bodyReader;
        private DepthFrameReader _depthReader;
        private Body[] _bodies;
        private int _kinectBusy;
        private Timer _launchConnectTimer;
        private int _launchCountdown;
        private bool _launchAutoConnectPending;

        /// <summary>
        /// Freeze holds the last body snapshot: no new frame is ingested, so the
        /// IK angles, the servo command, the Body values cards and both skeleton
        /// views stay on the pose that was on screen when it was pressed. The
        /// sender keeps repeating those same angles, which also keeps the
        /// Arduino's watchdog fed.
        /// </summary>
        private volatile bool _frozen;

        private readonly object _imageLock = new object();
        private Image<Bgr, byte> _colorBase;
        private Image<Bgr, byte> _currentDisplay;

        // Sensor buffers reused across frames. A 1080p colour frame is 8 MB and a
        // depth frame 434 KB: allocating either per frame lands on the large object
        // heap, and at 30 Hz that alone was enough to keep the collector running.
        private byte[] _colorPixels;
        private ushort[] _depthPixels;
        private readonly List<Vector3> _depthPoints = new List<Vector3>(8192);
        private readonly List<float> _depthValues = new List<float>(8192);
        private float[] _depthSort;

        private readonly DemoScope _scope;
        private ScopeProfile _profile;
        private DemoJoint[] _activeParts;
        private CheckBox[] _partChecks;
        private Label _partsStatus;
        private GroupBox _partsGroup;
        private readonly IkSolver _ik = new IkSolver();
        private readonly object _ikLock = new object();
        private MainJoints _latestSnapshot;
        private MainJoints _smoothedSnapshot;
        private FaceSnapshot _smoothedFace;

#if !DEMO_PLACEHOLDER
        /// <summary>
        /// The face's own confidence, smoothed. It lives here rather than in the
        /// face reader because this is where the final score is known: the reader
        /// cannot see distance, and half of what makes a landmark trustworthy is
        /// how far away it is.
        /// </summary>
        private float _faceConfidence;
#endif
        private float[] _angles = IkSolver.NeutralAngles();
        private float[] _outputAngles = IkSolver.NeutralAngles();
        private float[] _displayAngles = IkSolver.NeutralAngles();
        private float[] _neckAngles = new float[3];
        private bool _neckOk;

        // What the IK could actually solve this frame: the per-channel mask that
        // gates the 3D roll drawing, and the reconstructed arm it draws.
        private bool[] _solvedChannels;
        private ChannelState[] _channelStates;
        private readonly SerialLink _serial = new SerialLink();
        private readonly SkeletonDisplayConfig _display = new SkeletonDisplayConfig();
        private readonly ReferenceConfig _reference = new ReferenceConfig();
        private DepthPointCloud _latestDepthCloud;
        private readonly Timer _sendTimer = new Timer();

        // Integrated-build Advanced tab. The page and its controls are declared
        // in Form1.Designer.cs; the runtime only wires state and events.

        // Servo config library. The list mirrors binDemosservo-config, and the
        // remembered name is per build so the placeholder and the rig can sit on
        // different profiles without fighting.
        private string _selectedConfigName;
        private bool _configListUpdating;
#if DEMO_PLACEHOLDER
        private PlaceholderKinect _placeholder;

        // Placeholder Poses tab. The folders live beside the EXE; the list is a
        // scan of them, and the selection is what the placeholder is holding.

        // The editable value form. One box per value, mapped to the arrays the
        // pose file format already uses, so filling and saving cannot drift.
#endif
        private int _sequence;
        private volatile bool _outputEnabled;

        /// <summary>
        /// True once the solver has produced a real output pose for this session.
        /// The sender refuses to send angle frames before that, because the only
        /// pose it could send would be the neutral fallback - a whole-arm command
        /// derived from nothing the operator has seen. The board holds its neutral
        /// until a body is tracked and Ready is on.
        /// </summary>
        private volatile bool _outputPoseReady;
        private readonly ServoOutputGuard[] _outputGuards = CreateOutputGuards();
        private static ServoOutputGuard[] CreateOutputGuards()
        {
            var guards = new ServoOutputGuard[RobotConfig.ServoCount];
            for (int i = 0; i < guards.Length; i++)
                guards[i] = new ServoOutputGuard();
            return guards;
        }
        private int SolveFreshnessMs { get { return Math.Max(100, 2000 / Math.Max(1, _ikRateHz)); } }

        // Auto safe neutral. The arm is commanded to each channel's Servo neutral
        // angle instead of the solved angle when there is nobody in front of the
        // sensor (presence), when a part's own maths produced nothing for a few
        // frames (per part), or while the operator-level latch below is set. It is
        // what makes Ready safe with an empty room: output can be on and the arm
        // still parked, because the frames say neutral rather than a pose.
        private bool _autoNeutral;

        // The board was parked and released, so the arm is limp at its neutral.
        // The send timer's handshake would re-arm it within half a second, which
        // would undo the release, so nothing here runs until Ready or an explicit
        // output enable clears this.
        private bool _released;

        // Per part: when its own channels first reported no value, and the latch
        // that parks just that part. Indexed by DemoParts order.
        //
        // Kinect Config's Neutral buffer is how long a part may stay unobservable
        // before it is parked. It replaces the old fixed three frames (~100 ms),
        // which sat inside the sensor's own detection dropouts and parked a limb
        // while the operator was still moving: the hardware skips a joint for a
        // few frames at a time and nothing is wrong with the arm. 500 ms is the
        // default and the same window debounces a missing body.
        private volatile int _neutralHoldMs = DefaultNeutralHoldMs;
        private const int DefaultNeutralHoldMs = 500;
        private const int MinNeutralHoldMs = 0;
        private const int MaxNeutralHoldMs = 5000;

        private readonly int[] _partUnobservableSince = new int[DemoParts.SelectableJoints.Length];
        private readonly bool[] _partUnobservableClock = new bool[DemoParts.SelectableJoints.Length];
        private readonly bool[] _partAutoNeutral = new bool[DemoParts.SelectableJoints.Length];
        private bool _presenceSeen = true;

        // The equation guard. The IK thread raises it when the model named a
        // variable that is not a finite number; the send timer acts on it, so the
        // park and the status line stay on the UI thread. The arm sits on its
        // neutral while the flag is up and resumes by itself once the model has
        // produced a run of finite frames.
        private volatile bool _equationGuard;
        private string _equationGuardDetail = string.Empty;
        private bool _equationGuardActive;
        private bool _equationGuardRestoreOutput;
        private int _equationGuardCleanFrames;
        private const int GuardCleanFrames = 8;

        // The board reboots on connect, so the live config is pushed once the
        // serial link reports armed, ahead of the first angle frame.
        private bool _configSentThisSession;

        // The board refuses every motion frame until a config packet has reached it,
        // and the first one can be written while the Mega is still in its bootloader.
        // The handshake is therefore repeated a couple of times while output is off,
        // which re-applies the same limits and the same neutral - never mid-motion.
        private int _handshakeRepeats;
        private DateTime _handshakeAt;

        // Per-servo output conditioning. The deadband holds the last commanded
        // value until the target moves past it, so tracking jitter cannot creep
        // a servo off its position.
        private readonly float[] _lastCommanded = new float[RobotConfig.ServoCount];
        private readonly bool[] _hasCommanded = new bool[RobotConfig.ServoCount];
#if !DEMO_PLACEHOLDER
        private FaceTrackSource _face;
#endif
        private int _lastUiTick;
        private int _lastSkeletonPublishTick;
        private bool _servoGridBusy;
        private bool _servoGridEventsHooked;
        private int _servoCrossRow = -1;
        private int _servoCrossColumn = -1;
        private int _lastIkTick;
        private int _lastBodySeenTick;
        private bool _bodyAcquired;
        private ulong _lockedBodyId;

        // Partial-body memory. Holds a dropped joint for a short window and keeps
        // the wrist seed and the latched thumb side for the current body.
        private readonly JointPoseMemory _poseMemory = new JointPoseMemory();
        private ulong _poseMemoryBodyId;

        // Opt-in tracking-event record. Off until `log activate`, edge-triggered,
        // and a no-op while inactive, so it never changes what the pipeline does.
        private readonly TrackingEventLog _trackingLog = new TrackingEventLog();

        // Advanced > Estimate parts. On by default: a joint the sensor drops is
        // estimated from the bones either side of it, at this body's measured
        // lengths. Off draws only what the sensor actually reported.
        private bool _estimateParts = true;

        // Calibration pose cache. The operator often has to reach for the
        // Calibrate button after holding the arms-forward pose, so the last valid pose is
        // kept for a couple of seconds instead of only trusting the live frame.
        private MainJoints _lastTpose;
        private int _lastTposeTick;
        private ulong _lastTposeBodyId;
        private int _lastCalibrationMessageTick = Environment.TickCount - 10000;

        // Kinect / processing configuration.
        private float _displayScale = 0.50f;
        private int _uiRateHz = 15;
        private int _ikRateHz = 30;
        private float _smoothFactor = 0.40f;
        /// <summary>Set by the start-minimized launch switch.</summary>
        private bool _startMinimized;

        private bool _showCamera = true;
        private bool _skeletonOverlay = true;
        private BodySelectionMode _bodySelection = BodySelectionMode.Closest;

        // Written on the UI thread (40 ms send tick) and read by the Kinect
        // worker callbacks, so the camera/depth work knows whether anything on
        // screen consumes it without touching a Control off the UI thread.
        private volatile bool _cameraViewOnScreen;
        private volatile bool _depthViewOnScreen;

        private Button _btnZeroNeck;
        private ReadoutTable _readoutTable;

        private GroupBox _groupCalibration;
        private TextBox _txtCalibName;
        private ListBox _lstCalibFiles;
        private Label _lblCalibStatus;
        private string _activeCalibrationName = string.Empty;

        public Form1() : this(DemoScope.All)
        {
        }

        public Form1(DemoScope scope) : this(scope, false)
        {
        }

        /// <summary>
        /// startMinimized opens the window on the taskbar instead of in front.
        /// A normal launch is a normal window; a scripted run asks for the
        /// minimized one with the start-minimized switch.
        /// </summary>
        public Form1(DemoScope scope, bool startMinimized)
        {
            _startMinimized = startMinimized;
            _scope = scope;
            _activeParts = DemoParts.Parse(AppStore.ReadAttribute("activeParts"));
            _profile = DemoScopes.Compose(scope, _activeParts);
            Current = this;
            InitializeComponent();

            // Skip runtime-only initialization in the WinForms designer. This keeps
            // the design surface independent of Kinect, timers, serial ports, and
            // the custom 3D viewport. Each runtime step is isolated so a missing
            // sensor or native dependency leaves a usable window instead of
            // terminating the process before the message loop starts.
            if (LicenseManager.UsageMode == LicenseUsageMode.Runtime)
            {
                RunRuntimeStep("Load reference config", delegate { _reference.LoadFromDisk(); });
                RunRuntimeStep("Load skeleton colours", _display.LoadFromAppSettings);
                RunRuntimeStep("Set up UI", SetupUi);
                RunRuntimeStep("Apply scope", ApplyScopeToUi);
                RunRuntimeStep("Restore calibration", RestoreLastCalibration);
                RunRuntimeStep("Initialize advanced tab", InitializeAdvancedTab);
                RunRuntimeStep("Apply theme", ApplyTheme);
                RunRuntimeStep("Create display controls", CreateDisplayControls);
                RunRuntimeStep("Save default settings", AppStore.EnsureDefaultsFile);

                // The sensor is connected explicitly from Kinect Config. Starting
                // disconnected keeps the app usable on a machine without a Kinect.
                RunRuntimeStep("Initialize Kinect state", delegate
                {
                    // Startup is not a disconnect: output is already held by the
                    // MCU link gate, so there is nothing to drop here.
                    ShowKinectDisconnected(
                        "Kinect not connected. Attach the sensor, then click Connect Kinect.",
                        false);
                });

#if DEMO_PLACEHOLDER
                RunRuntimeStep("Start placeholder Kinect", ConnectKinect);
#endif
            }
        }

#if !DEMO_PLACEHOLDER
        private bool _launchAutoConnectStarted;
#endif

        protected override void OnShown(EventArgs e)
        {
            base.OnShown(e);
            StartCli();
#if !DEMO_PLACEHOLDER
            if (!_launchAutoConnectStarted)
            {
                _launchAutoConnectStarted = true;
                StartLaunchAutoConnect();
            }
#endif
            // A normal launch is a normal window: it takes the front from the
            // console that was created before it. Only the start-minimized switch
            // puts it on the taskbar instead, and both are decided here because
            // the window exists from this point on.
            if (_startMinimized)
            {
                WindowState = FormWindowState.Minimized;
            }
            else
            {
                Activate();
                BringToFront();
            }
        }

        private static void RunRuntimeStep(string name, Action action)
        {
            try
            {
                action();
            }
            catch (Exception ex)
            {
                Program.LogCrash("Initialization step failed: " + name, ex);
            }
        }

        /// <summary>
        /// Creates the runtime-only display surfaces: the Joint Tracking 3D
        /// viewport, the Kinect Config live feed and the shared skeleton/depth
        /// settings.
        /// </summary>
        private void CreateDisplayControls()
        {
            // Standard containers are declared in Form1.Designer.cs; only the
            // custom surfaces are injected here.
            vizViewJoint.SetHomeZoom(1f);
            vizViewJoint.SetHudVisible(false);
            vizViewJoint.SetPalette(UiTheme.Current);
            vizViewJoint.SetDisplayConfig(_display);
            vizViewJoint.SetReferenceConfig(_reference);
            vizViewJoint.SetVisibleJoints(GetVisibleKinectJoints());

            btnJointConnect.Click += btnJointConnect_Click;
            StylePrimaryButton(btnJointConnect);

            // Cursor actions are mirrored into the terminal history.
            btnJointConnect.Click += delegate { NotifyCli("connect"); };
            btnKinectConnect.Click += delegate { NotifyCli("connect"); };
            btnKinectDisconnect.Click += delegate { NotifyCli("disconnect"); };
            btnApplyKinect.Click += delegate { NotifyCli("apply-settings"); };
            btnResetKinect.Click += delegate { NotifyCli("reset-defaults"); };
            btnRefreshPorts.Click += delegate { NotifyCli("refresh-ports"); };
            btnApplyConfig.Click += delegate { NotifyCli("apply-servo"); };
            btnSaveConfig.Click += delegate { NotifyCli("save-config"); };
            btnLoadConfig.Click += delegate { NotifyCli("load-config"); };

            chkShowCamera.CheckedChanged += delegate
            {
                NotifyCli("camera " + OnOff(chkShowCamera.Checked));
            };
            chkSkeletonOverlay.CheckedChanged += delegate
            {
                NotifyCli("overlay " + OnOff(chkSkeletonOverlay.Checked));
            };

            // Output is a link state, not a launch preference. The checkbox stays
            // off and disabled until the MCU link is open; SyncOutputAvailability
            // owns that gate, and Ready is the only face that turns output back on.
            _outputEnabled = false;

            // Motion controls stay operator-only; the history records the click.
            btnEstop.Click += delegate { NotifyOperator("estop"); };
            btnCalibrate.Click += delegate { NotifyOperator("calibrate"); };
            chkOutput.CheckedChanged += delegate
            {
                NotifyOperator("output " + OnOff(chkOutput.Checked));
            };

            cmbDisplayScale.SelectedIndexChanged += delegate
            {
                NotifyCli("scale " + cmbDisplayScale.SelectedIndex);
            };
            cmbBodyMode.SelectedIndexChanged += delegate
            {
                NotifyCli("body-mode " + cmbBodyMode.SelectedIndex);
            };
            cmbPort.SelectedIndexChanged += delegate
            {
                // RefreshPorts rebuilds the list on a scan; that is not an operator
                // selection and must not rewrite the saved port or echo a command.
                if (_portListUpdating)
                    return;
                AppStore.ComPort = cmbPort.Text;
                NotifyCli("port " + cmbPort.SelectedIndex);
            };
            cmbBaud.SelectedIndexChanged += delegate
            {
                int baud;
                if (int.TryParse(cmbBaud.Text, NumberStyles.Integer,
                                 CultureInfo.InvariantCulture, out baud))
                    AppStore.BaudRate = baud;
                NotifyCli("baud " + cmbBaud.SelectedIndex);
            };
            numUiRate.ValueChanged += delegate
            {
                NotifyCli("ui-rate " + numUiRate.Value.ToString(CultureInfo.InvariantCulture));
            };
            numIkRate.ValueChanged += delegate
            {
                NotifyCli("ik-rate " + numIkRate.Value.ToString(CultureInfo.InvariantCulture));
            };
            numSmoothing.ValueChanged += delegate
            {
                NotifyCli("smoothing " + numSmoothing.Value.ToString(CultureInfo.InvariantCulture));
            };
            numNeutralHold.ValueChanged += delegate
            {
                // Persisted the moment it changes, not only when Apply Kinect Config
                // runs: the buffer is read on every solved frame, so there is nothing
                // to restart, and it must survive a restart on its own.
                ApplyNeutralBuffer();
                NotifyCli("neutral-buffer " + numNeutralHold.Value.ToString(CultureInfo.InvariantCulture));
            };

            dgvServoConfig.CellValueChanged += delegate(object sender, DataGridViewCellEventArgs args)
            {
                if (_servoGridBusy || args.RowIndex < 0 || args.ColumnIndex < 0)
                    return;
                object id = dgvServoConfig.Rows[args.RowIndex].Cells[0].Value;
                object value = dgvServoConfig.Rows[args.RowIndex].Cells[args.ColumnIndex].Value;
                NotifyCli("servo " + (id ?? args.RowIndex) + " " + args.ColumnIndex + " " +
                          (value ?? string.Empty));
            };

            skeletonSettingsConfig.Initialize(_display);
            skeletonSettingsConfig.SetPalette(UiTheme.Current);

            tabControl1.SelectedIndexChanged += delegate
            {
                NotifyCli("tab " + CliTabSlug(tabControl1.SelectedTab));
            };
            skeletonSettingsConfig.CommandIssued += NotifyCli;

            _display.Changed += DisplayConfigChanged;
            DisplayConfigChanged(this, EventArgs.Empty);
        }

        /// <summary>
        /// Wires the designer-declared Advanced tab: the MCU match list, the theme
        /// selector, the camera mirror flag and the shoulder math parameters.
        /// </summary>
        private void InitializeAdvancedTab()
        {
            chkAdvancedFlip2D.Checked = UiTheme.Flip2D;
            chkAdvancedFlip2D.CheckedChanged += AdvancedFlip2DChanged;
            chkAdvancedFlip2D.CheckedChanged += delegate
            {
                NotifyCli("flip-2d " + OnOff(chkAdvancedFlip2D.Checked));
            };

            if (cmbAdvancedTheme.Items.Count == 0)
                cmbAdvancedTheme.Items.AddRange(new object[]
                {
                    "Follow Windows", "Light", "Dark"
                });
            cmbAdvancedTheme.SelectedIndex = (int)UiTheme.Mode;
            cmbAdvancedTheme.SelectedIndexChanged += cmbAdvancedTheme_SelectedIndexChanged;

            InitializeMcuGrid();
            InitializeMathParameterGrid();
            InitializePartsGroup();
            // The three servo safety rows are the only parameters that leave the
            // PC: push them whenever one changes, so the board always runs the
            // values the grid shows.
            MathParameters.Changed += MathParameters_Changed;

        }

        /// <summary>
        /// The Parts group on the existing Advanced tab. There is no new tab: the
        /// seven toggles sit beside Microcontrollers, use the same GroupBox style,
        /// and Apply re-composes the runtime profile. Applying while output is
        /// live parks the arm first, so removing a part can never leave its
        /// servos holding the last frame.
        /// </summary>
        private void InitializePartsGroup()
        {
            if (_partsGroup != null || advancedScroll == null)
                return;

            GroupBox group = new GroupBox();
            group.Name = "groupBoxAdvancedParts";
            group.Text = "Parts";
            group.BackColor = Color.FromArgb(45, 45, 48);
            group.ForeColor = Color.FromArgb(160, 160, 160);
            group.Location = new Point(740, 20);
            group.Size = new Size(700, 256);
            group.TabIndex = 6;
            group.TabStop = false;

            Label hint = new Label();
            hint.Text = "Parts solved together. Applying pauses output first.";
            hint.ForeColor = Color.FromArgb(160, 160, 160);
            hint.Location = new Point(16, 26);
            hint.Size = new Size(660, 18);
            group.Controls.Add(hint);

            DemoJoint[] selectable = DemoParts.SelectableJoints;
            _partChecks = new CheckBox[selectable.Length];
            for (int i = 0; i < selectable.Length; i++)
            {
                DemoJoint joint = selectable[i];
                CheckBox check = new CheckBox();
                check.Text = DemoParts.DisplayName(joint);
                check.Tag = joint;
                check.AutoSize = true;
                check.BackColor = Color.FromArgb(45, 45, 48);
                check.ForeColor = Color.FromArgb(241, 241, 241);
                check.Location = new Point(i % 2 == 0 ? 20 : 360, 54 + (i / 2) * 30);

                check.Checked = Array.IndexOf(_activeParts, joint) >= 0;

                _partChecks[i] = check;
                group.Controls.Add(check);
            }

            Button apply = new Button();
            apply.Text = "Apply";
            apply.Location = new Point(20, 186);
            apply.Size = new Size(140, 30);
            apply.BackColor = Color.FromArgb(45, 45, 48);
            apply.ForeColor = Color.FromArgb(241, 241, 241);
            apply.FlatStyle = FlatStyle.Flat;
            apply.FlatAppearance.BorderColor = Color.FromArgb(63, 63, 70);
            apply.UseVisualStyleBackColor = false;
            apply.Click += delegate { ApplyPartsFromUi(); };
            group.Controls.Add(apply);

            _partsStatus = new Label();
            _partsStatus.ForeColor = Color.FromArgb(160, 160, 160);
            _partsStatus.Location = new Point(20, 222);
            _partsStatus.Size = new Size(660, 20);
            _partsStatus.Text = _profile != null ? _profile.DisplayName : "No parts selected";
            group.Controls.Add(_partsStatus);

            advancedScroll.Controls.Add(group);
            _partsGroup = group;
        }

        /// <summary>Reads the seven toggles and applies them as the runtime profile.</summary>
        private void ApplyPartsFromUi()
        {
            if (_partChecks == null)
                return;

            List<DemoJoint> parts = new List<DemoJoint>();
            for (int i = 0; i < _partChecks.Length; i++)
            {
                CheckBox check = _partChecks[i];
                if (check != null && check.Enabled && check.Checked)
                    parts.Add((DemoJoint)check.Tag);
            }

            string result = ApplyParts(parts.ToArray());
            if (_partsStatus != null)
                _partsStatus.Text = result;
        }

        /// <summary>
        /// Replaces the active part set. Parks output first when a link is live.
        /// Safe to call with an empty set: the mask becomes zero and nothing is
        /// attached, which is a valid "nothing on the bench" profile.
        /// </summary>
        internal string ApplyParts(DemoJoint[] parts)
        {
            DemoJoint[] clean = DemoParts.Clean(parts);
            if (SamePartSet(clean, _activeParts))
            {
                SetPartChecks(clean);
                return _profile != null ? _profile.DisplayName : "No parts selected";
            }

            if (_outputEnabled || (_serial != null && _serial.IsArmed))
            {
                ParkAndNeutral("part change");
                if (chkOutput != null)
                    chkOutput.Checked = false;
            }

            _activeParts = clean;
            _profile = DemoScopes.Compose(_scope, _activeParts);
            AppStore.WriteAttribute("activeParts", DemoParts.Names(_activeParts));

            ApplyScopeToUi();
            ResetAutoNeutralParts();
            SyncServoGrid();
            SetPartChecks(clean);
            NotifyCli("parts " + DemoParts.Names(_activeParts));
            return _profile.DisplayName;
        }

        private void SetPartChecks(DemoJoint[] parts)
        {
            if (_partChecks == null)
                return;

            for (int i = 0; i < _partChecks.Length; i++)
            {
                CheckBox check = _partChecks[i];
                if (check == null || !check.Enabled)
                    continue;
                check.Checked = Array.IndexOf(parts, (DemoJoint)check.Tag) >= 0;
            }
        }

        private static bool SamePartSet(DemoJoint[] a, DemoJoint[] b)
        {
            if (a == null || b == null)
                return a == b;
            if (a.Length != b.Length)
                return false;
            for (int i = 0; i < a.Length; i++)
            {
                if (a[i] != b[i])
                    return false;
            }
            return true;
        }

        /// <summary>
        /// Flip 2d is display-only: it chooses whether the next published camera
        /// frame keeps the sensor mirror. Joint data and IK are unchanged.
        /// </summary>
        private void AdvancedFlip2DChanged(object sender, EventArgs e)
        {
            if (chkAdvancedFlip2D == null)
                return;
            UiTheme.Flip2D = chkAdvancedFlip2D.Checked;
        }

        private void cmbAdvancedTheme_SelectedIndexChanged(object sender, EventArgs e)
        {
            if (cmbAdvancedTheme.SelectedIndex < 0)
                return;

            UiThemeMode mode = (UiThemeMode)cmbAdvancedTheme.SelectedIndex;
            UiTheme.Mode = mode;
            NotifyCli("theme " + CliThemeToken(mode));
        }

        internal static string CliThemeToken(UiThemeMode mode)
        {
            switch (mode)
            {
                case UiThemeMode.Light: return "light";
                case UiThemeMode.Dark: return "dark";
                default: return "follow";
            }
        }

        private bool _mathGridBusy;

        /// <summary>
        /// The MathParameters group edited in Output & Conditioning instead of the
        /// Advanced table.
        /// </summary>
        private const string ServoSafetyGroup = "Servo safety";

        /// <summary>
        /// Pushes the servo safety parameters to the Arduino. Sent once per
        /// connection, on Apply Servo Config, and whenever one of the three rows
        /// changes. A closed port drops it, so this never opens a connection.
        /// </summary>
        private void SendServoSafety()
        {
            _serial.EnqueueServoSafety(
                MathParameters.ServoParkMinSpeed,
                MathParameters.ServoParkAccelScale,
                (int)Math.Round(MathParameters.ServoLinkTimeout));
        }

        private void MathParameters_Changed(object sender, EventArgs e)
        {
            // The servo safety values can also be changed from the terminal (param)
            // or by a reset, so the Output & Conditioning row follows the table.
            RefreshServoSafetyRow();
            if (_serial != null && _serial.IsOpen)
                SendServoSafety();
        }

        private bool _servoSafetyBusy;

        /// <summary>
        /// Output &amp; Conditioning's servo safety row: the three values that leave the
        /// PC in the S frame - the floor the park speed may not go below, the
        /// share of the channel acceleration a park may use, and the link timeout after
        /// which the board parks the last active mask on its own. They are the same
        /// MathParameters the Advanced table used to carry, so they are saved in the
        /// math section of this build's settings file and pushed to the board the
        /// moment one changes. They sit here because this is where the operator stops
        /// the arm.
        /// </summary>
        private void InitializeServoSafety()
        {
            ConfigureSafetyNumber(numParkSpeed, MathParameterKeys.ServoParkMinSpeed);
            ConfigureSafetyNumber(numParkAccel, MathParameterKeys.ServoParkAccelScale);
            ConfigureSafetyNumber(numLinkTimeout, MathParameterKeys.ServoLinkTimeout);

            if (numParkSpeed != null)
                numParkSpeed.ValueChanged += ServoSafetyChanged;
            if (numParkAccel != null)
                numParkAccel.ValueChanged += ServoSafetyChanged;
            if (numLinkTimeout != null)
                numLinkTimeout.ValueChanged += ServoSafetyChanged;

            RefreshServoSafetyRow();
        }

        /// <summary>
        /// One safety spinner takes its range from the parameter table, so the table
        /// stays the single description of the value and the spinner is only where the
        /// operator reaches it. The designer literals are the same numbers.
        /// </summary>
        private static void ConfigureSafetyNumber(NumericUpDown number, string key)
        {
            MathParameterDefinition definition = MathParameters.Find(key);
            if (number == null || definition == null)
                return;

            number.Tag = key;
            number.Minimum = (decimal)definition.Min;
            number.Maximum = (decimal)definition.Max;
            number.DecimalPlaces = Math.Max(0, definition.Decimals);
            number.Increment = definition.Decimals > 0
                ? (decimal)Math.Pow(10, -definition.Decimals)
                : 1m;
        }

        /// <summary>Writes the three spinners back from the live parameter values.</summary>
        private void RefreshServoSafetyRow()
        {
            if (_servoSafetyBusy)
                return;

            _servoSafetyBusy = true;
            try
            {
                SetSafetyNumber(numParkSpeed);
                SetSafetyNumber(numParkAccel);
                SetSafetyNumber(numLinkTimeout);
            }
            finally
            {
                _servoSafetyBusy = false;
            }
        }

        private static void SetSafetyNumber(NumericUpDown number)
        {
            if (number == null)
                return;
            string key = number.Tag as string;
            MathParameterDefinition definition = MathParameters.Find(key);
            if (definition == null)
                return;

            decimal value = (decimal)MathParameters.Get(key);
            if (value < number.Minimum)
                value = number.Minimum;
            if (value > number.Maximum)
                value = number.Maximum;
            if (number.Value != value)
                number.Value = value;
        }

        /// <summary>
        /// One safety value edited: validated by the table, saved, and the row refreshed
        /// from what was actually stored, so a clamped value is what stays on screen.
        /// The push to the board happens through MathParameters_Changed, so an edit here
        /// and a terminal edit cannot take different paths.
        /// </summary>
        private void ServoSafetyChanged(object sender, EventArgs e)
        {
            if (_servoSafetyBusy)
                return;

            NumericUpDown number = sender as NumericUpDown;
            string key = number == null ? null : number.Tag as string;
            if (string.IsNullOrEmpty(key))
                return;

            string message;
            MathParameters.TrySet(key, (float)number.Value, out message);
            string saveMessage;
            MathParameters.SaveToDisk(out saveMessage);
            RefreshServoSafetyRow();
            if (lblSerialStatus != null)
                lblSerialStatus.Text = _serial.Status + " | servo safety: " + message;
        }

        /// <summary>
        /// Builds the Additional parameters grid from MathParameters.Definitions.
        /// The grid rows are created here because the WinForms designer does not
        /// persist DataGridView rows. Only the Value cell is editable.
        /// </summary>
        // ------------------------------------------------------------------
        // Advanced -> Microcontrollers. The ordered match list the port scan
        // applies. Columns and rows are created here, not in the designer file:
        // Visual Studio re-executes CreateCells and refuses to load a designer
        // that declares rows, which is the same reason the math grid works this
        // way.
        // ------------------------------------------------------------------
        private bool _mcuGridBusy;

        private void InitializeMcuGrid()
        {
            if (dgvMcus == null)
                return;

            DataGridViewTextBoxColumn column = new DataGridViewTextBoxColumn();
            column.Name = "ColMcuName";
            column.HeaderText = "Match string (highest priority first)";
            column.SortMode = DataGridViewColumnSortMode.NotSortable;
            column.AutoSizeMode = DataGridViewAutoSizeColumnMode.Fill;
            dgvMcus.Columns.Clear();
            dgvMcus.Columns.Add(column);
            dgvMcus.AllowUserToAddRows = false;
            dgvMcus.AllowUserToDeleteRows = false;
            dgvMcus.RowHeadersVisible = false;
            dgvMcus.MultiSelect = false;

            _mcuMatch = McuDeviceConfig.Load().Match;
            FillMcuGrid();

            dgvMcus.CellEndEdit += McuGridCellEndEdit;
            btnMcuAdd.Click += btnMcuAdd_Click;
            btnMcuRemove.Click += btnMcuRemove_Click;
            btnMcuUp.Click += btnMcuUp_Click;
            btnMcuDown.Click += btnMcuDown_Click;
            btnMcuReset.Click += btnMcuReset_Click;

            UpdateMcuStatus();
        }

        /// <summary>Paints the grid from the list, keeping the caret's row.</summary>
        private void FillMcuGrid()
        {
            if (dgvMcus == null)
                return;

            int keepRow = 0;
            if (dgvMcus.CurrentCell != null)
                keepRow = dgvMcus.CurrentCell.RowIndex;

            _mcuGridBusy = true;
            try
            {
                dgvMcus.Rows.Clear();
                for (int i = 0; i < _mcuMatch.Length; i++)
                    dgvMcus.Rows.Add(new object[] { _mcuMatch[i] });

                if (dgvMcus.Rows.Count > 0)
                {
                    int row = Math.Max(0, Math.Min(keepRow, dgvMcus.Rows.Count - 1));
                    dgvMcus.CurrentCell = dgvMcus.Rows[row].Cells[0];
                }
            }
            finally
            {
                _mcuGridBusy = false;
            }
        }

        /// <summary>
        /// The grid as typed, one entry per row, trimmed but not yet cleaned: the
        /// row count has to match the grid so the buttons can index it.
        /// </summary>
        private string[] ReadMcuGrid()
        {
            if (dgvMcus == null)
                return McuDeviceConfig.Defaults();

            string[] names = new string[dgvMcus.Rows.Count];
            for (int i = 0; i < dgvMcus.Rows.Count; i++)
            {
                string name = dgvMcus.Rows[i].Cells[0].Value as string;
                names[i] = name == null ? string.Empty : name.Trim();
            }
            return names;
        }

        /// <summary>
        /// Writes the live list to this build's settings. A blank or duplicated
        /// row is dropped here, which is what the scan uses from then on.
        /// </summary>
        private void SaveMcuList()
        {
            if (_mcuGridBusy)
                return;

            _mcuMatch = McuDeviceConfig.Clean(_mcuMatch);
            if (_mcuMatch.Length == 0)
                _mcuMatch = McuDeviceConfig.Defaults();

            McuDeviceConfig.Save(_mcuMatch);
            UpdateMcuStatus();
        }

        private void McuGridCellEndEdit(object sender, DataGridViewCellEventArgs e)
        {
            if (_mcuGridBusy || e.RowIndex < 0)
                return;

            _mcuMatch = McuDeviceConfig.Clean(ReadMcuGrid());
            SaveMcuList();
            // A blanked row is gone from the list, so take it out of the grid too.
            if (_mcuMatch.Length != dgvMcus.Rows.Count)
                FillMcuGrid();
        }

        /// <summary>
        /// Appends one name to the end of the list - the lowest priority - and
        /// saves. Shared by the Add button and the terminal's mcu add.
        /// </summary>
        private void AddMcuName(string name)
        {
            string[] names = ReadMcuGrid();
            string[] next = new string[names.Length + 1];
            Array.Copy(names, next, names.Length);
            next[names.Length] = name;

            _mcuMatch = McuDeviceConfig.Clean(next);
            SaveMcuList();
            FillMcuGrid();
        }

        private void btnMcuAdd_Click(object sender, EventArgs e)
        {
            if (dgvMcus == null)
                return;

            // A placeholder that matches no device, so pressing Add by accident
            // cannot make the scan pick the wrong board.
            AddMcuName("New MCU");

            if (dgvMcus.Rows.Count > 0)
            {
                dgvMcus.CurrentCell = dgvMcus.Rows[dgvMcus.Rows.Count - 1].Cells[0];
                dgvMcus.BeginEdit(true);
            }
        }

        /// <summary>The ordered list and which port it currently picks.</summary>
        private string CliMcuList()
        {
            StringBuilder sb = new StringBuilder("mcu: ");
            for (int i = 0; i < _mcuMatch.Length; i++)
            {
                if (i > 0)
                    sb.Append(" > ");
                sb.Append(_mcuMatch[i]);
            }

            McuPort match = McuPortScanner.FindByPriority(_mcuPorts, _mcuMatch);
            sb.Append(match != null ? " | pick " + match.Port : " | no match");
            return sb.ToString();
        }

        /// <summary>
        /// Terminal access to the ordered match list:
        ///   mcu                 the list and the port it picks
        ///   mcu add &lt;name&gt;      append at the lowest priority
        ///   mcu reset           back to the shipped Arduino Mega 2560 entry
        /// A name with spaces is typed into the grid; this is for the audit trail
        /// and for a name that is one word, such as CH340.
        /// </summary>
        internal string CliMcu(string argument)
        {
            string[] words = (argument ?? string.Empty).Split(
                new char[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
            string verb = words.Length > 0 ? words[0].ToLowerInvariant() : "list";

            switch (verb)
            {
                case "add":
                    if (words.Length < 2)
                        return "mcu: add <name>  (one word; use the Advanced grid for names with spaces)";
                    AddMcuName(words[1]);
                    return CliMcuList();
                case "reset":
                    btnMcuReset_Click(this, EventArgs.Empty);
                    return CliMcuList();
                case "list":
                    return CliMcuList();
                default:
                    return "mcu: list | add <name> | reset";
            }
        }

        private void btnMcuRemove_Click(object sender, EventArgs e)
        {
            if (dgvMcus == null || dgvMcus.Rows.Count == 0 || dgvMcus.CurrentCell == null)
                return;

            string[] names = ReadMcuGrid();
            int row = dgvMcus.CurrentCell.RowIndex;
            if (row < 0 || row >= names.Length)
                return;
            if (names.Length <= 1)
            {
                SetCalibrationStatus("MCU list: keep at least one entry");
                return;
            }

            string[] next = new string[names.Length - 1];
            for (int i = 0, k = 0; i < names.Length; i++)
            {
                if (i != row)
                    next[k++] = names[i];
            }

            _mcuMatch = McuDeviceConfig.Clean(next);
            SaveMcuList();
            FillMcuGrid();

            if (dgvMcus.Rows.Count > 0)
                dgvMcus.CurrentCell =
                    dgvMcus.Rows[Math.Min(row, dgvMcus.Rows.Count - 1)].Cells[0];
        }

        private void btnMcuUp_Click(object sender, EventArgs e)
        {
            MoveMcuRow(-1);
        }

        private void btnMcuDown_Click(object sender, EventArgs e)
        {
            MoveMcuRow(1);
        }

        private void btnMcuReset_Click(object sender, EventArgs e)
        {
            _mcuMatch = McuDeviceConfig.Defaults();
            SaveMcuList();
            FillMcuGrid();
            SetCalibrationStatus("MCU list reset to the default Arduino Mega 2560 entry");
        }

        /// <summary>
        /// Moves the highlighted entry one place. Order is the scan priority, so
        /// this is what decides which board wins when two are plugged in.
        /// </summary>
        private void MoveMcuRow(int delta)
        {
            if (dgvMcus == null || dgvMcus.Rows.Count < 2 || dgvMcus.CurrentCell == null)
                return;

            int row = dgvMcus.CurrentCell.RowIndex;
            int target = row + delta;
            if (row < 0 || target < 0 || target >= dgvMcus.Rows.Count)
                return;

            string[] names = ReadMcuGrid();
            if (row >= names.Length || target >= names.Length)
                return;

            string moved = names[row];
            names[row] = names[target];
            names[target] = moved;

            _mcuMatch = McuDeviceConfig.Clean(names);
            SaveMcuList();
            FillMcuGrid();
            dgvMcus.CurrentCell =
                dgvMcus.Rows[Math.Max(0, Math.Min(target, dgvMcus.Rows.Count - 1))].Cells[0];
            NotifyCli("mcu order " + (target + 1));
        }

        private void InitializeMathParameterGrid()
        {
            if (dgvMathParameters == null)
                return;

            dgvMathParameters.Columns.Clear();
            dgvMathParameters.Columns.Add(new DataGridViewTextBoxColumn
            {
                Name = "ColMathGroup", HeaderText = "Group", ReadOnly = true,
                Width = 110, SortMode = DataGridViewColumnSortMode.NotSortable
            });
            dgvMathParameters.Columns.Add(new DataGridViewTextBoxColumn
            {
                Name = "ColMathParameter", HeaderText = "Parameter", ReadOnly = true,
                Width = 235, SortMode = DataGridViewColumnSortMode.NotSortable
            });
            dgvMathParameters.Columns.Add(new DataGridViewTextBoxColumn
            {
                Name = "ColMathValue", HeaderText = "Value", ReadOnly = false,
                Width = 140, SortMode = DataGridViewColumnSortMode.NotSortable
            });
            dgvMathParameters.Columns.Add(new DataGridViewTextBoxColumn
            {
                Name = "ColMathUnit", HeaderText = "Unit", ReadOnly = true,
                Width = 70, SortMode = DataGridViewColumnSortMode.NotSortable
            });
            dgvMathParameters.Columns.Add(new DataGridViewTextBoxColumn
            {
                Name = "ColMathNotes", HeaderText = "Notes", ReadOnly = true,
                Width = 900, SortMode = DataGridViewColumnSortMode.NotSortable,
                AutoSizeMode = DataGridViewAutoSizeColumnMode.Fill
            });

            dgvMathParameters.Rows.Clear();
            foreach (MathParameterDefinition definition in MathParameters.Definitions)
            {
                // Servo safety is the one group that left this table's UI: its three
                // values are edited in Output & Conditioning, next to the stop the
                // operator presses. The table still describes them - the <S> frame,
                // the validation and the saved values all still come from here.
                if (string.Equals(definition.Group, ServoSafetyGroup,
                                  StringComparison.Ordinal))
                    continue;

                int index = dgvMathParameters.Rows.Add(
                    definition.Group,
                    definition.Label,
                    definition.Format(MathParameters.Get(definition.Key)),
                    definition.Unit,
                    definition.Note);
                dgvMathParameters.Rows[index].Tag = definition.Key;
            }

            dgvMathParameters.CellValidating += MathParameterCellValidating;
            btnResetMathParameters.Click += btnResetMathParameters_Click;
            StyleMathParameterGrid(UiTheme.Current);
            lblMathParametersHint.Text =
                "Values save automatically. Reset restores the solver defaults; " +
                "the Python oracle assumes those defaults.";
        }

        private void MathParameterCellValidating(object sender,
                                                 DataGridViewCellValidatingEventArgs e)
        {
            if (_mathGridBusy || dgvMathParameters == null || e.RowIndex < 0 ||
                e.ColumnIndex != dgvMathParameters.Columns["ColMathValue"].Index)
                return;

            DataGridViewRow row = dgvMathParameters.Rows[e.RowIndex];
            string key = row.Tag as string;
            if (string.IsNullOrEmpty(key))
                return;

            float parsed;
            if (!float.TryParse(Convert.ToString(e.FormattedValue),
                                NumberStyles.Float, CultureInfo.InvariantCulture,
                                out parsed))
            {
                e.Cancel = true;
                lblMathParametersHint.Text = "Enter a number in invariant format.";
                return;
            }

            string message;
            if (!MathParameters.TrySet(key, parsed, out message))
            {
                e.Cancel = true;
                lblMathParametersHint.Text = message;
                return;
            }

            string saveMessage;
            MathParameters.SaveToDisk(out saveMessage);
            MathParameterDefinition definition = MathParameters.Find(key);

            _mathGridBusy = true;
            try
            {
                row.Cells[e.ColumnIndex].Value =
                    definition.Format(MathParameters.Get(key));
            }
            finally
            {
                _mathGridBusy = false;
            }

            lblMathParametersHint.Text = message + " " + saveMessage;
        }

        private void btnResetMathParameters_Click(object sender, EventArgs e)
        {
            DialogResult answer = MessageBox.Show(
                this,
                "Reset all additional parameters to defaults?\r\n\r\n" +
                "This changes solver tolerances, hysteresis bands and fallback " +
                "lengths, and the servo safety values in Output & Conditioning " +
                "(park speed, park accel, link timeout). The change applies on the " +
                "next IK frame and may move the arm immediately.\r\n\r\n" +
                "Servo remap, saturation, references and theme are not reset.",
                "Reset additional parameters",
                MessageBoxButtons.YesNo,
                MessageBoxIcon.Warning,
                MessageBoxDefaultButton.Button2);

            if (answer != DialogResult.Yes)
                return;

            MathParameters.ResetToDefaults();
            string message;
            MathParameters.SaveToDisk(out message);
            RefreshMathParameterGrid();
            lblMathParametersHint.Text = "Defaults restored. " + message;
        }

        private void RefreshMathParameterGrid()
        {
            if (dgvMathParameters == null)
                return;

            _mathGridBusy = true;
            try
            {
                foreach (DataGridViewRow row in dgvMathParameters.Rows)
                {
                    if (row.IsNewRow)
                        continue;
                    string key = row.Tag as string;
                    MathParameterDefinition definition = MathParameters.Find(key);
                    if (definition == null)
                        continue;
                    int valueColumn = dgvMathParameters.Columns["ColMathValue"].Index;
                    row.Cells[valueColumn].Value =
                        definition.Format(MathParameters.Get(key));
                }
            }
            finally
            {
                _mathGridBusy = false;
            }
        }

        private void DisplayConfigChanged(object sender, EventArgs e)
        {
            if (IsDisposed)
                return;

            UiInvoke(delegate
            {
                _skeletonOverlay = _display.ShowSkeleton;
                if (chkSkeletonOverlay != null &&
                    chkSkeletonOverlay.Checked != _skeletonOverlay)
                    chkSkeletonOverlay.Checked = _skeletonOverlay;

                _display.SaveToAppSettings();

                if (vizViewJoint != null)
                    vizViewJoint.Invalidate();

#if !DEMO_PLACEHOLDER
                if (_skeletonOverlay && _latestSnapshot != null)
                    DrawSkeleton(_latestSnapshot, _smoothedFace);
#endif
            });
        }

        private void SetupUi()
        {
            // 115200 is the sketch's own default, so it stays first. The rest are the
            // rates an Arduino bridge commonly enumerates at; the saved one is
            // reselected by RefreshPorts once the settings have loaded.
            SetupCombo(cmbBaud, new string[]
            {
                "115200", "250000", "230400", "57600", "38400", "19200", "9600"
            }, 0);
            // 50% is the launch default: the camera box is a few hundred pixels
            // wide, so a full 1080p frame costs four times what it shows. The
            // dropdown still offers 100% for a large window or a capture.
            SetupCombo(cmbDisplayScale, new string[] { "100%", "75%", "50%", "34%" }, 2);
            SetupCombo(cmbBodyMode, new string[] { "Closest to sensor", "Keep first lock", "Most joints tracked" }, 0);

            numUiRate.Minimum = 5;
            numUiRate.Maximum = 30;
            numUiRate.Value = 15;
            numIkRate.Minimum = 5;
            numIkRate.Maximum = 30;
            numIkRate.Value = 30;
            numSmoothing.Minimum = 0;
            numSmoothing.Maximum = 90;
            numSmoothing.Value = 40;

            // The neutral buffer, restored from the kinect section of this build's
            // settings file. A file without the section keeps the 500 ms default.
            numNeutralHold.Minimum = MinNeutralHoldMs;
            numNeutralHold.Maximum = MaxNeutralHoldMs;
            numNeutralHold.Increment = 50;
            numNeutralHold.Value = DefaultNeutralHoldMs;
            KinectSettingsRecord kinectSettings =
                AppStore.ReadSection<KinectSettingsRecord>("kinect");
            if (kinectSettings != null)
            {
                int hold = kinectSettings.NeutralHoldMs;
                if (hold < MinNeutralHoldMs)
                    hold = MinNeutralHoldMs;
                if (hold > MaxNeutralHoldMs)
                    hold = MaxNeutralHoldMs;
                numNeutralHold.Value = hold;
            }


            // Output & Conditioning's servo safety row, the three values the board gets
            // in the S frame.
            InitializeServoSafety();
            CreateZeroNeckButton();
            CreateCalibrationLibrary();
            CreateReadoutTable();

            chkShowCamera.Checked = true;
            chkSkeletonOverlay.Checked = true;
            btnSaveConfig.Click += btnSaveConfig_Click;
            btnLoadConfig.Click += btnLoadConfig_Click;
            if (btnSaveConfigAs != null)
                btnSaveConfigAs.Click += btnSaveConfigAs_Click;
            if (lstConfigFiles != null)
                lstConfigFiles.SelectedIndexChanged += lstConfigFiles_SelectedIndexChanged;
            btnShot.Click += btnShot_Click;
            btnFreeze.Click += btnFreeze_Click;

            RefreshPorts();

            // Output starts held, and the checkbox is only usable with a link.
            // SyncMcuState repeats this after every connect, drop and Ready/Pause
            // press, so a dead port cannot leave the command stream armed.
            chkOutput.Checked = false;
            chkOutput.Enabled = false;
            _outputEnabled = false;

            // Restore the last saved calibration before the grid is built, so a
            // restart does not lose the measured servo values.
            // The pin table is per board, so the calibration load has to know which
            // board it belongs to before it can apply the right loom.
            RobotConfig.ActiveMcuName = AppStore.McuName ?? string.Empty;
            string savedConfig;
            RobotConfig.LoadFromDisk(out savedConfig);

            // Then fill the library list from bin\Demos\servo-config and highlight
            // the profile this build last used.
            RefreshConfigFileList();
            _selectedConfigName = SelectedConfigName();

#if DEMO_PLACEHOLDER
            // The placeholder drives all 19 channels from a synthetic body. Wired
            // to a real board it runs only through this profile: slowest speed and
            // acceleration, a narrow window around the park pose, no saturation,
            // its own config file. Output starts off.
            PlaceholderSafety.ApplyLimits(RobotConfig.Servos);
#endif
            SyncServoGrid();

#if DEMO_PLACEHOLDER
            chkOutput.Checked = false;
            _outputEnabled = false;
#endif

            _sendTimer.Interval = 1000 / RobotConfig.SendRateHz;
            _sendTimer.Tick += SendTimer_Tick;
            _sendTimer.Start();

            SetCalibrationStatus("Calibration: waiting for the arms-forward pose");
            SetTrackingStatus("Tracking: waiting for body");
            SetReachStatus("Reach: -");
            lblSerialStatus.Text = _serial.Status;
            // The header pair is hidden until a board is connected, and this is the
            // first call that says so - the sender's own tick would be one frame late.
            SyncMcuState();

            ApplyKinectConfig();
        }

        private void btnKinectConnect_Click(object sender, EventArgs e)
        {
            StopLaunchAutoConnect();
            ConnectKinect();
        }

        /// <summary>
        /// Window-only capture from the header. The terminal channel records the
        /// equivalent "shot" command and the saved path, so mouse and CLI leave
        /// the same audit trail.
        /// </summary>
        private void btnFreeze_Click(object sender, EventArgs e)
        {
            SetFrozen(!_frozen, true);
        }

        /// <summary>
        /// Holds or releases the live pose. Shared by the Freeze button and the
        /// `freeze` terminal command so the two cannot drift.
        /// </summary>
        internal void SetFrozen(bool frozen, bool fromOperator)
        {
            if (_released && frozen)
            {
                if (fromOperator)
                    NotifyOperator("Freeze unavailable during release");
                return;
            }
            if (_frozen == frozen)
                return;

            _frozen = frozen;
            // The board holds the pose with its own holding torque; a closed port
            // just drops the frame and the sender keeps repeating the same angles.
            _serial.EnqueueLock(frozen);
            if (btnFreeze != null)
                btnFreeze.Text = frozen ? "UnFreeze" : "Freeze";
            if (fromOperator)
                NotifyOperator("freeze " + OnOff(frozen));
        }

        private void btnShot_Click(object sender, EventArgs e)
        {
            string path = CliScreenshot(null);
            NotifyCli("shot");
            if (!string.IsNullOrEmpty(path))
                CliWrite(path);
        }

        private void btnJointConnect_Click(object sender, EventArgs e)
        {
            StopLaunchAutoConnect();
            ConnectKinect();
        }

        private void btnKinectDisconnect_Click(object sender, EventArgs e)
        {
            DisconnectKinectExplicit();
        }

        /// <summary>
        /// Launch-only countdown. It is never re-armed after the first connect
        /// or after a manual Disconnect, so the operator stays in control.
        /// </summary>
        private void StartLaunchAutoConnect()
        {
            _launchAutoConnectPending = true;
            _launchCountdown = 3;
            UpdateLaunchConnectText();
            Program.LogMessage("Launch auto-connect armed (3 s)");
            _launchConnectTimer = new Timer();
            _launchConnectTimer.Interval = 1000;
            _launchConnectTimer.Tick += LaunchConnectTimer_Tick;
            _launchConnectTimer.Start();
        }

        private void LaunchConnectTimer_Tick(object sender, EventArgs e)
        {
            Program.LogMessage("Launch auto-connect tick " + _launchCountdown);
            _launchCountdown--;
            if (_launchCountdown <= 0)
            {
                StopLaunchAutoConnect();
                ConnectKinect();
                return;
            }
            UpdateLaunchConnectText();
        }

        private void StopLaunchAutoConnect()
        {
            if (_launchConnectTimer != null)
            {
                _launchConnectTimer.Stop();
                _launchConnectTimer.Dispose();
                _launchConnectTimer = null;
            }
            if (_launchAutoConnectPending)
            {
                _launchAutoConnectPending = false;
                UpdateLaunchConnectText();
            }
        }

        private void UpdateLaunchConnectText()
        {
            string text = _launchAutoConnectPending
                ? "Connect Kinect (" + _launchCountdown + ")"
                : "Connect Kinect";

            if (btnKinectConnect != null)
                btnKinectConnect.Text = text;
            if (btnJointConnect != null)
                btnJointConnect.Text = text;

            // The camera button is centred by its own width.
            CenterConnectButton();
        }

        // ------------------------------------------------------------------
        // Microcontroller link. Nothing opens at launch: the port list is scanned
        // and the priority match is pre-selected, and the operator connects with
        // the header button. From then on Servo Config owns Disconnect, because
        // the button hides once the link is up.
        // ------------------------------------------------------------------
        private McuPort[] _mcuPorts = new McuPort[0];
        private string[] _mcuMatch = McuDeviceConfig.Defaults();
        private bool _mcuLinkWasOpen;
        private bool _mcuArmedShown;
        private bool _portListUpdating;
        private int _headerMcuTick;
        private int _lastPortScanTick = Environment.TickCount;
        // Boot banners seen on this link. A new one means the board restarted
        // underneath us, so its config and neutral are gone and the handshake has
        // to run again.
        private int _lastBootsSeen;

        /// <summary>
        /// Rescans and opens the highest-priority board, falling back to the port
        /// highlighted in Servo Config when no listed name matches. Shared by the
        /// header button and the serial connect command.
        /// </summary>
        internal string ConnectMcu()
        {
            if (_serial.IsOpen)
                return "mcu: already connected on " + _serial.PortName;

            // Scan at the moment of connecting, not at launch: the board may have
            // been plugged in since, and the list may have just been edited. The
            // rescan also refills the picker, so a board that appeared after launch
            // is listed with its name instead of only a remembered port number.
            RefreshPorts();
            McuPort match = McuPortScanner.FindByPriority(_mcuPorts, _mcuMatch);

            string port = null;
            if (match != null)
            {
                port = match.Port;
                SelectMcuPort(port);
                SetCalibrationStatus("MCU: " + match.ToString() + " (priority match)");
            }
            else if (cmbPort != null)
            {
                port = cmbPort.Text;
            }

            if (string.IsNullOrWhiteSpace(port))
            {
                UpdateMcuStatus();
                return "mcu: no port to open - plug the board in or add its name in Advanced";
            }

            string result = ConnectSerial(port);
            SyncMcuState();
            return result;
        }

        /// <summary>
        /// One line for the Advanced group: which board the scan would pick, or
        /// what the link is doing once it is up. Written only when the state it
        /// describes changes, never once per frame.
        /// </summary>
        private void UpdateMcuStatus()
        {
            string text;
            if (_serial.IsOpen)
            {
                if (_serial.BoardArmed)
                    text = "MCU: " + _serial.PortName + " armed - neutral applied";
                else if (_serial.BoardProtocol == 1)
                    text = "MCU: " + _serial.PortName + " - older sketch, re-upload it";
                else
                    text = "MCU: " + _serial.PortName + " - waiting for the handshake";
            }
            else if (_mcuPorts == null || _mcuPorts.Length == 0)
            {
                text = "MCU: no COM port found";
            }
            else
            {
                McuPort match = McuPortScanner.FindByPriority(_mcuPorts, _mcuMatch);
                text = match != null
                    ? "MCU: priority match " + match.ToString()
                    : "MCU: " + _mcuPorts.Length + " port(s), no name matched";
            }

            if (lblMcuStatus != null)
                lblMcuStatus.Text = text;
        }

        /// <summary>
        /// The name a scan result is shown by: the advertised model, then the port,
        /// because the COM number alone says nothing about which board is which.
        /// </summary>
        private static string DescribeMcu(McuPort port)
        {
            if (port == null)
                return null;
            if (string.IsNullOrEmpty(port.Description))
                return port.Port;
            return port.ModelName + " (" + port.Port + ")";
        }

        /// <summary>The scan record for a port name, or null when it is not listed.</summary>
        private McuPort FindMcuPort(string portName)
        {
            if (_mcuPorts == null || string.IsNullOrEmpty(portName))
                return null;

            for (int i = 0; i < _mcuPorts.Length; i++)
            {
                if (_mcuPorts[i] != null &&
                    string.Equals(_mcuPorts[i].Port, portName, StringComparison.OrdinalIgnoreCase))
                    return _mcuPorts[i];
            }
            return null;
        }

        /// <summary>Selects a port by name in the picker, adding it if the scan is newer.</summary>
        private void SelectMcuPort(string portName)
        {
            if (cmbPort == null || string.IsNullOrEmpty(portName))
                return;

            int index = cmbPort.Items.IndexOf(portName);
            if (index < 0)
            {
                cmbPort.Items.Add(portName);
                index = cmbPort.Items.Count - 1;
            }
            cmbPort.SelectedIndex = index;
        }

        /// <summary>
        /// The header button exists only while there is nothing to disconnect.
        /// Called from the 25 Hz sender, so a link that dies on the writer thread
        /// brings the button back on its own.
        /// </summary>
        private void SyncMcuState()
        {
            // Output follows the link: off and disabled before the MCU is
            // connected, and cleared again the moment the link dies.
            SyncOutputAvailability();

            bool open = _serial.IsOpen;
            bool armed = open && _serial.BoardArmed;

            // One button, three faces, recomputed every call so a link that dies or an
            // output checkbox the operator unticks in Servo Control both land here
            // without a second path. Without a link there is nothing to make ready or
            // pause, so the face is Connect MCU again.
            SetMcuButtonMode(!open
                ? McuButtonMode.Connect
                : (_outputEnabled ? McuButtonMode.Pause : McuButtonMode.Ready));

            UpdateHeaderMcu();

            if (open == _mcuLinkWasOpen && armed == _mcuArmedShown)
                return;

            _mcuLinkWasOpen = open;
            _mcuArmedShown = armed;
            UpdateMcuStatus();
        }

        /// <summary>
        /// Angle output needs a live link. Before the MCU is connected the checkbox
        /// is off and disabled, and when the link drops it is cleared again, so a
        /// dead or missing port can never leave the command stream armed. The
        /// header's Ready face is the only way back on, and it exists only while a
        /// link is open.
        /// </summary>
        private void SyncOutputAvailability()
        {
            if (chkOutput == null)
                return;

            bool open = _serial.IsOpen;
            if (chkOutput.Enabled != open)
                chkOutput.Enabled = open;

            if (!open)
            {
                _outputEnabled = false;
                if (chkOutput.Checked)
                    chkOutput.Checked = false;
            }
        }

        /// <summary>
        /// The second status line: the board on the left, its conditioned state on the
        /// right. The left half is the Device Manager name while a link exists and
        /// "No MCU" when the scan found no port; the right half is SerialLink.Summary,
        /// which is the boot banner, the arming answer and the once-a-second status
        /// frame collapsed into one phrase. Throttled to four updates a second, so a
        /// changing frame count cannot turn the header into a repaint loop.
        /// </summary>
        private void UpdateHeaderMcu()
        {
            if (_headerMcu == null || _closeStarted)
                return;

            int now = Environment.TickCount;
            if (unchecked(now - _headerMcuTick) < 250)
                return;
            _headerMcuTick = now;

            // While there is no link, keep the picker honest: a board plugged in
            // after launch should appear with its name without the operator having
            // to press Refresh Ports. The scan walks the USB tree, so it runs on a
            // slow tick and only while neither picker is open under the pointer.
            if (!_serial.IsOpen && cmbPort != null && !cmbPort.DroppedDown &&
                cmbBaud != null && !cmbBaud.DroppedDown &&
                unchecked(now - _lastPortScanTick) >= 2500)
            {
                _lastPortScanTick = now;
                RefreshPorts();
            }

            // The name is only a board the scan actually found: the connected one,
            // or the auto-match the current port list pre-selects. With no port the
            // line says so instead of naming the board the match list happens to
            // start with - that would claim a link the scan never saw.
            string name = null;
            if (_serial.IsOpen)
            {
                name = string.IsNullOrEmpty(RobotConfig.ActiveMcuName)
                    ? _serial.PortName
                    : RobotConfig.ActiveMcuName;
            }
            else
            {
                McuPort match = McuPortScanner.FindByPriority(_mcuPorts, _mcuMatch);
                if (match != null)
                    name = DescribeMcu(match);
                else
                {
                    McuPort selected = FindMcuPort(cmbPort != null ? cmbPort.Text : null);
                    if (selected != null)
                        name = DescribeMcu(selected);
                    else if (cmbPort != null && !string.IsNullOrWhiteSpace(cmbPort.Text))
                        name = cmbPort.Text.Trim();
                }
            }
            if (string.IsNullOrEmpty(name))
                name = "No MCU";

            string text = name + " / " + _serial.Summary;
            if (!string.Equals(_headerMcu.Text, text, StringComparison.Ordinal))
                _headerMcu.Text = text;
        }

        /// <summary>
        /// What the one header button means right now. It is a single control, not
        /// three: Connect MCU until a link exists, then Ready while the arm is held,
        /// then Pause once the arm is following the solver. The same click advances
        /// it, so the header never grows a second arm control.
        /// </summary>
        private enum McuButtonMode
        {
            Connect = 0,
            Ready = 1,
            Pause = 2
        }

        private McuButtonMode _mcuButtonMode = McuButtonMode.Connect;

        /// <summary>The launch face's label, and the only one the designer carries.</summary>
        private const string ConnectMcuText = "Connect MCU";

        /// <summary>
        /// Renders the state on the one button. The text is the state, so the button
        /// needs no colour of its own: it keeps the same flat surface as Freeze and
        /// Screenshot in both themes, which is what the designer shows.
        /// </summary>
        private void SetMcuButtonMode(McuButtonMode mode)
        {
            _mcuButtonMode = mode;
            if (btnMcuConnect == null)
                return;

            string text = mode == McuButtonMode.Connect
                ? ConnectMcuText
                : (mode == McuButtonMode.Ready ? "Ready" : "Pause");

            if (!string.Equals(btnMcuConnect.Text, text, StringComparison.Ordinal))
                btnMcuConnect.Text = text;
        }

        /// <summary>
        /// The one button: connect, then arm, then hold. Each face is a single click
        /// and each is recorded in the history by its own name.
        /// </summary>
        private void btnMcuConnect_Click(object sender, EventArgs e)
        {
            switch (_mcuButtonMode)
            {
                case McuButtonMode.Ready:
                    // A capture is recording the pose; enabling output mid-recording
                    // would drive the arm from the frames being measured.
                    if (DiagnosticsCapture.Armed)
                    {
                        NotifyOperator("capture in progress - output stays off");
                        break;
                    }
                    BeginReady();
                    break;
                case McuButtonMode.Pause:
                    PauseArm();
                    break;
                default:
                    ConnectMcu();
                    break;
            }

            SyncMcuState();
        }

        private void DisconnectKinectExplicit()
        {
            DisconnectKinect(true);
            UiInvoke(delegate
            {
                if (imageBox2 != null) imageBox2.Visible = false;
                if (imageBoxConfig != null) imageBoxConfig.Visible = false;
            });
        }

        /// <summary>
        /// Opens the Kinect sensor and its readers. Safe to call while already
        /// connected: the previous readers are torn down first, which is also the
        /// reconnect path when the sensor was unplugged and re-attached.
        /// </summary>
        private void ConnectKinect()
        {
            if (Interlocked.CompareExchange(ref _kinectBusy, 1, 0) != 0)
                return;

            try
            {
                SetKinectConnecting();
                DisconnectKinectCore();

#if DEMO_PLACEHOLDER
                StartPlaceholder();
#else
                KinectSensor sensor = KinectSensor.GetDefault();
                if (sensor == null)
                {
                    ShowKinectDisconnected(
                        "No Kinect v2 sensor detected. Check the USB 3.0 connection " +
                        "and the Kinect for Windows SDK 2.0 runtime, then click Connect Kinect.");
                    return;
                }

                // Keep the reference before subscribing so a failure halfway
                // through connect is fully unwound by DisconnectKinectCore().
                _sensor = sensor;
                sensor.IsAvailableChanged += Sensor_IsAvailableChanged;
                sensor.Open();

                // Open the readers with no UI SynchronizationContext. The Kinect
                // SDK captures it and posts every frame through it; that put the
                // 1080p colour conversion, the overlay clone and the depth
                // mapping on the UI thread, which eventually starved the window.
                // Without a captured context the callbacks stay on the SDK's
                // worker threads and only finished frames reach the UI.
                SynchronizationContext previousContext = SynchronizationContext.Current;
                SynchronizationContext.SetSynchronizationContext(null);
                try
                {
                    MultiSourceFrameReader colorReader =
                        sensor.OpenMultiSourceFrameReader(FrameSourceTypes.Color);
                    colorReader.MultiSourceFrameArrived += ColorReader_MultiSourceFrameArrived;

                    BodyFrameReader bodyReader = sensor.BodyFrameSource.OpenReader();
                    bodyReader.FrameArrived += BodyReader_FrameArrived;

                    DepthFrameReader depthReader = sensor.DepthFrameSource.OpenReader();
                    depthReader.FrameArrived += DepthReader_FrameArrived;

                    _colorReader = colorReader;
                    _bodyReader = bodyReader;
                    _depthReader = depthReader;

                    // Face tracking is optional. The API is computed in infrared and
                    // maps its eye/nose landmarks to the color frame; a failure here
                    // disables the face position cards and neck-roll fusion without
                    // affecting body tracking.
                    try
                    {
                        FaceTrackSource face = new FaceTrackSource(sensor);
                        face.Start();
                        _face = face;
                    }
                    catch (Exception ex)
                    {
                        Program.LogCrash("Face tracking unavailable", ex);
                        _face = null;
                    }
                }
                finally
                {
                    SynchronizationContext.SetSynchronizationContext(previousContext);
                }

                PopulateKinectInfo();
                SetKinectConnected();
#endif
                // The board is not touched here. Connecting the sensor must never
                // energize servos: the MCU link is the header button's job, so a
                // Kinect reconnect cannot move the arm behind the operator.
            }
            catch (Exception ex)
            {
                Program.LogCrash("Kinect connect failed", ex);
                DisconnectKinectCore();
                ShowKinectDisconnected("Kinect start failed: " + ex.Message);
            }
            finally
            {
                Interlocked.Exchange(ref _kinectBusy, 0);
            }
        }

#if DEMO_PLACEHOLDER
        /// <summary>True while the two sweep combos are being refilled.</summary>

#endif

        private void StartPlaceholder()
        {
#if DEMO_PLACEHOLDER
            // The replay body is the subject: the synthetic depth field only
            // adds clutter to a capture, so the placeholder starts on the
            // skeleton alone. content <skill|both> still turns it back on.
            _display.SetContentMode(VizContentMode.Skeleton);
            _placeholder = new PlaceholderKinect(
                delegate(BodySnapshot snapshot, FaceSnapshot face) { ProcessBodySnapshot(snapshot, face, null); },
                delegate(DepthPointCloud cloud) { _latestDepthCloud = cloud; },
                delegate(Image<Bgr, byte> image) { PublishImage(image, true); });

            _placeholder.Start();

            if (groupBoxCamera != null)
                groupBoxCamera.Text = "Kinect Color + Skeleton";
            if (lblCameraHint != null)
                lblCameraHint.Text =
                    "Synthetic body: full rig. `pose` drives the arms, `pose neck` the head.";

            if (imageBox2 != null) imageBox2.Visible = true;
            if (imageBoxConfig != null) imageBoxConfig.Visible = true;
            if (btnJointConnect != null) btnJointConnect.Visible = false;

            // A fixed body, arms forward and level, so the shoulder has a pose to
            // solve from the first frame. Nothing animates.
            _placeholder.SetPose(PlaceholderPoseFormat.ArmsForward());
            SetKinectStateText("Placeholder", Amber, true, false);
            if (btnJointConnect != null)
                btnJointConnect.Visible = false;
            if (lblKinectInfo != null)
            {
                lblKinectInfo.Text = WithThemeLine(
                    "Placeholder Kinect is running.\r\n\r\n" +
                    "A fixed synthetic body, a synthetic depth cloud and a synthetic " +
                    "camera feed are active. This build is for development only.");
            }
#endif
        }

        private void DisconnectKinect(bool updateUi)
        {            if (Interlocked.CompareExchange(ref _kinectBusy, 1, 0) != 0)
                return;

            try
            {
                DisconnectKinectCore();
                _trackingLog.BodyLost(Environment.TickCount, "kinect disconnected");
                if (updateUi)
                {
                    ShowKinectDisconnected(
                        "Kinect disconnected. Click Connect Kinect to reconnect.");
                }
            }
            finally
            {
                Interlocked.Exchange(ref _kinectBusy, 0);
            }
        }

        /// <summary>
        /// Detaches event handlers, disposes readers, and closes the sensor. The
        /// sensor object itself is kept alive because KinectSensor.GetDefault()
        /// returns a process-wide singleton that is reopened on reconnect.
        /// </summary>
        private void DisconnectKinectCore()
        {
            // The pose that was on screen belongs to the session that is ending. A
            // later Ready must wait for a fresh solve instead of replaying it.
            _outputPoseReady = false;

#if !DEMO_PLACEHOLDER
            FaceTrackSource face = _face;
            _face = null;
            if (face != null)
            {
                try { face.Dispose(); }
                catch (Exception) { }
            }
#endif

            BodyFrameReader bodyReader = _bodyReader;
            _bodyReader = null;
            if (bodyReader != null)
            {
                bodyReader.FrameArrived -= BodyReader_FrameArrived;
                try { bodyReader.Dispose(); }
                catch (Exception) { }
            }

            MultiSourceFrameReader colorReader = _colorReader;
            _colorReader = null;
            if (colorReader != null)
            {
                colorReader.MultiSourceFrameArrived -= ColorReader_MultiSourceFrameArrived;
                try { colorReader.Dispose(); }
                catch (Exception) { }
            }

            DepthFrameReader depthReader = _depthReader;
            _depthReader = null;
            if (depthReader != null)
            {
                depthReader.FrameArrived -= DepthReader_FrameArrived;
                try { depthReader.Dispose(); }
                catch (Exception) { }
            }

            KinectSensor sensor = _sensor;
            _sensor = null;
            if (sensor != null)
            {
                try { sensor.IsAvailableChanged -= Sensor_IsAvailableChanged; }
                catch (Exception) { }
                try
                {
                    if (sensor.IsOpen)
                        sensor.Close();
                }
                catch (Exception) { }
            }

#if DEMO_PLACEHOLDER
            PlaceholderKinect placeholder = _placeholder;
            _placeholder = null;
            if (placeholder != null)
            {
                try { placeholder.Dispose(); }
                catch (Exception) { }
            }
#endif

            _bodies = null;
            _latestDepthCloud = null;
            _latestSnapshot = null;
            _smoothedSnapshot = null;
            _bodyAcquired = false;
            _lockedBodyId = 0;
            _lastBodySeenTick = 0;
            // The flag follows the checkbox. It used to be forced off here, which
            // turned the output off on every connect even when the operator wanted it.
            _outputEnabled = chkOutput != null && chkOutput.Checked;
        }

        private void Sensor_IsAvailableChanged(object sender, IsAvailableChangedEventArgs e)
        {
            UiInvoke(delegate
            {
                KinectSensor sensor = _sensor;
                bool open = sensor != null && sensor.IsOpen;
                bool available = sensor != null && sensor.IsAvailable;

                if (available && open)
                {
                    SetHeaderSensorStatus("Kinect v2 / live", Cyan);
                    SetKinectStateText("Connected", Mint, true, false);
                    // The info panel is filled once at connect, before the sensor
                    // reports available; refresh it when the hardware arrives.
                    PopulateKinectInfo();
                    return;
                }

                if (open)
                {
                    SetHeaderSensorStatus("Kinect v2 / unavailable", Coral);
                    SetKinectStateText("Unavailable", Coral, true, true);
                }
                else
                {
                    SetHeaderSensorStatus("Kinect v2 / disconnected", Muted);
                    SetKinectStateText("Disconnected", Muted, false, true);
                }
            });
        }

        private void SetKinectConnecting()
        {
            SetHeaderSensorStatus("Kinect v2 / connecting", Amber);
            SetKinectStateText("Connecting...", Amber, false, false);
        }

        private void SetKinectConnected()
        {
            StopLaunchAutoConnect();
            if (imageBox2 != null) imageBox2.Visible = true;
            if (imageBoxConfig != null) imageBoxConfig.Visible = true;

            bool available = _sensor != null && _sensor.IsAvailable;
            if (available)
            {
                SetHeaderSensorStatus("Kinect v2 / live", Cyan);
                SetKinectStateText("Connected", Mint, true, false);
            }
            else
            {
                SetHeaderSensorStatus("Kinect v2 / waiting", Amber);
                SetKinectStateText("Waiting for sensor", Amber,
                    _sensor != null && _sensor.IsOpen, true);
            }
        }

        private void ShowKinectDisconnected(string message, bool dropOutput = true)
        {
            DisconnectKinectCore();
            _colorFrameCount = 0;
            _fpsSampleTick = 0;
            SetFpsText("FPS --");

            // Losing the sensor freezes the angles, so the output stops with it. The
            // startup call passes false: it is not a disconnect, there is nothing to
            // stop yet.
            if (dropOutput && chkOutput != null && chkOutput.Checked)
                chkOutput.Checked = false;
            if (lblKinectInfo != null)
                lblKinectInfo.Text = WithThemeLine(message);
            SetHeaderSensorStatus("Kinect v2 / disconnected", Muted);
            SetKinectStateText("Disconnected", Muted, false, true);
        }

        private static string WithThemeLine(string text)
        {
            return (text ?? string.Empty) + "\r\nTheme: " + UiTheme.Describe() +
                   "\r\n" + DependencyResolver.Describe();
        }

        private void SetKinectStateText(string text, Color color, bool open, bool canConnect)
        {
            if (lblKinectState != null)
            {
                lblKinectState.Text = text;
                lblKinectState.ForeColor = color;
            }
            if (btnKinectConnect != null)
                btnKinectConnect.Enabled = canConnect;
            UpdateLaunchConnectText();
            if (btnKinectDisconnect != null)
                btnKinectDisconnect.Enabled = open;
            if (btnJointConnect != null)
                btnJointConnect.Visible = canConnect;
        }

        private void PopulateKinectInfo()
        {
            if (_sensor == null)
                return;

            try
            {
                StringBuilder sb = new StringBuilder();
                sb.AppendLine(_sensor.IsAvailable
                    ? "Kinect v2 sensor connected"
                    : "Kinect v2 runtime opened - waiting for sensor hardware");
                sb.AppendLine();

                FrameDescription color = _sensor.ColorFrameSource.FrameDescription;
                FrameDescription depth = _sensor.DepthFrameSource.FrameDescription;
                FrameDescription ir = _sensor.InfraredFrameSource.FrameDescription;

                sb.AppendFormat("Color    : {0} x {1}\r\n", color.Width, color.Height);
                sb.AppendFormat("Depth    : {0} x {1}\r\n", depth.Width, depth.Height);
                sb.AppendFormat("Infrared : {0} x {1}\r\n", ir.Width, ir.Height);
                sb.AppendLine("Capture  : up to 30 Hz");
                sb.AppendLine();
                if (!_sensor.IsAvailable)
                {
                    sb.AppendLine("No physical sensor is available right now.");
                    sb.AppendLine("Attach the USB 3.0 cable. The app reconnects automatically");
                    sb.AppendLine("when the sensor becomes available.");
                    sb.AppendLine();
                }
                sb.AppendLine("Frame delivery is controlled by the sensor firmware.");
                sb.AppendLine("The controls on the left scale the display and set the");
                sb.AppendLine("PC-side UI / IK processing rates.");
                lblKinectInfo.Text = WithThemeLine(sb.ToString());
            }
            catch (Exception ex)
            {
                lblKinectInfo.Text = WithThemeLine("Sensor info unavailable: " + ex.Message);
            }
        }

        private static void SetupCombo(ComboBox combo, string[] items, int selected)
        {
            combo.Items.Clear();
            combo.Items.AddRange(items);
            combo.SelectedIndex = selected;
        }

        /// <summary>
        /// Rebuilds the port list and pre-selects the board the Advanced priority
        /// list names first. One enumeration plus one registry walk (see
        /// McuPortScanner), and it only fills the combo: opening the port stays a
        /// deliberate act, so a launch never energizes a servo. Called at launch,
        /// by Refresh Ports, before Connect MCU, and on a slow tick while the link
        /// is closed so a board plugged in later appears on its own.
        /// </summary>
        private void RefreshPorts()
        {
            // The remembered port wins over whatever the combo happened to hold, so a
            // restart lands on the same board instead of the first port Windows lists.
            string current = cmbPort.Text;
            if (string.IsNullOrEmpty(current))
                current = AppStore.ComPort;
            // A ComboBox item lookup throws on null, and an unset attribute is null.
            if (current == null)
                current = string.Empty;

            // The saved list is the authority: the grid writes it on every edit, so
            // a refresh has to use exactly what a restart would use.
            _mcuMatch = McuDeviceConfig.Load().Match;
            _mcuPorts = McuPortScanner.Enumerate();
            McuPort match = McuPortScanner.FindByPriority(_mcuPorts, _mcuMatch);

            // The picker draws the advertised name from the scan result. Publish it
            // before the items so the field and the list agree from the first paint.
            // The selection events are suppressed while the list is rebuilt: this is
            // a scan refresh, not the operator choosing a port, so it must not echo
            // a command or rewrite the saved port until the final selection is known.
            bool wasUpdating = _portListUpdating;
            _portListUpdating = true;
            try
            {
                cmbPort.Ports = _mcuPorts;
                cmbPort.Items.Clear();
                // The priority match is listed first so the default selection is the
                // board this rig says it uses. Every other port still follows: an
                // unlisted board has to stay selectable by hand.
                if (match != null)
                    cmbPort.Items.Add(match.Port);
                for (int i = 0; i < _mcuPorts.Length; i++)
                {
                    if (match != null &&
                        string.Equals(_mcuPorts[i].Port, match.Port, StringComparison.OrdinalIgnoreCase))
                        continue;
                    cmbPort.Items.Add(_mcuPorts[i].Port);
                }

                if (cmbPort.Items.Count > 0)
                {
                    int index = cmbPort.Items.IndexOf(current);
                    if (index < 0 && match != null)
                        index = 0;
                    cmbPort.SelectedIndex = index >= 0 ? index : 0;
                }
                else
                {
                    cmbPort.SelectedIndex = -1;
                }
            }
            finally
            {
                _portListUpdating = wasUpdating;
            }

            // A refresh still has to remember what it settled on; clearing the
            // picker when the board is away keeps the remembered port for its
            // return instead of overwriting it with an empty value. Write only on
            // a real change: the slow rescan must not rewrite the settings file.
            if (cmbPort.SelectedIndex >= 0 &&
                !string.Equals(AppStore.ComPort, cmbPort.Text, StringComparison.Ordinal))
                AppStore.ComPort = cmbPort.Text;

            int baud = AppStore.BaudRate;
            if (baud > 0)
            {
                int saved = cmbBaud.Items.IndexOf(baud.ToString(CultureInfo.InvariantCulture));
                if (saved >= 0)
                    cmbBaud.SelectedIndex = saved;
            }

            UpdateMcuStatus();
        }

        /// <summary>
        /// One blank row between each part's DOF group. The channel order is
        /// fixed by ServoIndex: neck 0-4, R shoulder 5-7, L shoulder 8-10,
        /// R elbow 11-12, L elbow 13-14, R wrist 15-16, L wrist 17-18.
        /// </summary>
        private static readonly int[] ServoSeparatorBefore = { 5, 8, 11, 13, 15, 17 };

        /// <summary>Row height of the gap between part groups, in pixels.</summary>
        private const int ServoSeparatorHeight = 12;

        /// <summary>Marks a spacer row in DataGridViewRow.Tag.</summary>
        private const string ServoSeparatorTag = "servo-separator";

        /// <summary>Share of the accent the crosshair band gets; the selected cell keeps 100 %.</summary>
        private const double ServoCrossShare = 0.30;

        /// <summary>
        /// Copies RobotConfig into the designer servo grid and applies the active
        /// scope. All 19 rows stay in place: the rows of parts outside the scope
        /// are blanked, greyed and read-only instead of being removed, so the
        /// table keeps its size when the Advanced selection changes. RobotConfig
        /// keeps the values, so a re-included part gets them back.
        /// </summary>
        private void SyncServoGrid()
        {
            if (dgvServoConfig == null)
                return;

            bool wasBusy = _servoGridBusy;
            _servoGridBusy = true;
            try
            {
                CheckServoGridRows();
                PopulateVectorJointColumns();
                HookServoGridEvents();
                ApplyScopeToServoGrid();
                FitServoGridColumns();
            }
            finally
            {
                _servoGridBusy = wasBusy;
            }

            // A rebuild may leave the grid without a current cell; the first
            // selection is established here rather than by a later click.
            RefreshServoCrosshair(true);
        }

        /// <summary>
        /// The designer cannot declare DataGridView rows, so the 19 servo rows are
        /// created here, in seven part groups with one blank spacer row between
        /// groups. A servo row is always found by its # cell, never by its row
        /// index: the spacer rows shift every index after the first gap. If a row
        /// drifts from RobotConfig, repair it from the config and log the mismatch.
        /// </summary>
        private void CheckServoGridRows()
        {
            if (dgvServoConfig == null)
                return;

            int[] active = _profile != null ? _profile.ActiveServoIndices : null;
            int expected = active != null ? active.Length : 0;
            int expectedRows = RobotConfig.ServoCount + CountSeparators(AllChannels());
            if (!ServoGridLayoutMatches(expectedRows))
            {
                int declared = dgvServoConfig.Rows.Count;
                BuildServoGridRows();
                if (declared > 0)
                {
                    Program.LogMessage("Servo grid: rebuilt " + declared + " rows as " +
                        expected + " active channel(s) in seven part groups");
                }
            }

            for (int i = 0; i < expected; i++)
            {
                int index = active[i];
                DataGridViewRow row = FindServoGridRow(index);
                if (row == null)
                    continue;
                ServoConfig c = RobotConfig.Servos[index];
                int declaredIndex = -1;
                if (!int.TryParse(Convert.ToString(row.Cells[0].Value, CultureInfo.InvariantCulture),
                                  NumberStyles.Integer, CultureInfo.InvariantCulture, out declaredIndex) ||
                    declaredIndex != index)
                {
                    Program.LogMessage("Servo grid: row for #" + index + " declares #" +
                        declaredIndex + ", RobotConfig says " + c.Index + "; using RobotConfig.");
                    row.Cells[0].Value = c.Index;
                }
                row.Cells[1].Value = c.Name;
            }
        }

        /// <summary>
        /// True when the grid already holds exactly the active channel rows, in
        /// order, with one spacer before each part group.
        /// </summary>
        private bool ServoGridLayoutMatches(int expectedRows)
        {
            if (dgvServoConfig == null || dgvServoConfig.Rows.Count != expectedRows)
                return false;

            int rowIndex = 0;
            for (int i = 0; i < RobotConfig.ServoCount; i++)
            {
                if (NeedsSeparatorBefore(i))
                {
                    if (rowIndex >= dgvServoConfig.Rows.Count ||
                        !IsServoSeparatorRow(dgvServoConfig.Rows[rowIndex]))
                        return false;
                    rowIndex++;
                }

                if (rowIndex >= dgvServoConfig.Rows.Count)
                    return false;

                DataGridViewRow row = dgvServoConfig.Rows[rowIndex];
                if (IsServoSeparatorRow(row))
                    return false;

                int id = -1;
                if (row.Cells.Count == 0 ||
                    !int.TryParse(Convert.ToString(row.Cells[0].Value, CultureInfo.InvariantCulture),
                                  NumberStyles.Integer, CultureInfo.InvariantCulture, out id) ||
                    id != i)
                    return false;

                rowIndex++;
            }

            return rowIndex == expectedRows;
        }

        /// <summary>Every channel index, in servo order.</summary>
        private static int[] AllChannels()
        {
            int[] all = new int[RobotConfig.ServoCount];
            for (int i = 0; i < all.Length; i++)
                all[i] = i;
            return all;
        }

        private static bool NeedsSeparatorBefore(int index)
        {
            return Array.IndexOf(ServoSeparatorBefore, index) >= 0;
        }

        private static int CountSeparators(int[] active)
        {
            if (active == null)
                return 0;

            int count = 0;
            for (int i = 0; i < active.Length; i++)
            {
                if (NeedsSeparatorBefore(active[i]))
                    count++;
            }
            return count;
        }

        private void BuildServoGridRows()
        {
            if (dgvServoConfig.IsCurrentCellInEditMode)
                dgvServoConfig.EndEdit();

            _servoCrossRow = -1;
            _servoCrossColumn = -1;

            bool wasBusy = _servoGridBusy;
            _servoGridBusy = true;
            try
            {
                dgvServoConfig.Rows.Clear();
                // Every channel keeps its row. A part outside the active scope is
                // blanked, greyed and read-only by ApplyScopeToServoGrid, so the
                // table never changes size and the pending left wrist keeps its
                // visible slot.
                for (int i = 0; i < RobotConfig.ServoCount; i++)
                {
                    if (NeedsSeparatorBefore(i))
                        AddServoSeparatorRow();

                    ServoConfig c = RobotConfig.Servos[i];
                    dgvServoConfig.Rows.Add(new object[] { c.Index, c.Name, c.Pin });
                }
            }
            finally
            {
                _servoGridBusy = wasBusy;
            }
        }

        private void AddServoSeparatorRow()
        {
            int rowIndex = dgvServoConfig.Rows.Add();
            DataGridViewRow row = dgvServoConfig.Rows[rowIndex];
            row.Tag = ServoSeparatorTag;
            row.ReadOnly = true;
            row.Resizable = DataGridViewTriState.False;
            row.Height = ServoSeparatorHeight;
            row.MinimumHeight = ServoSeparatorHeight;
            for (int i = 0; i < row.Cells.Count; i++)
                row.Cells[i].Value = null;
            StyleServoSeparatorRow(row, UiTheme.Current);
        }

        private static bool IsServoSeparatorRow(DataGridViewRow row)
        {
            return row != null &&
                string.Equals(row.Tag as string, ServoSeparatorTag, StringComparison.Ordinal);
        }

        private static void StyleServoSeparatorRow(DataGridViewRow row, UiPalette palette)
        {
            // The group gap takes no selection colour, so a click on it paints
            // nothing and it can never be mistaken for a data row.
            row.ReadOnly = true;
            row.DefaultCellStyle.BackColor = palette.Canvas;
            row.DefaultCellStyle.ForeColor = palette.Canvas;
            row.DefaultCellStyle.SelectionBackColor = palette.Canvas;
            row.DefaultCellStyle.SelectionForeColor = palette.Canvas;
        }

        private DataGridViewRow FindServoGridRow(int index)
        {
            for (int i = 0; i < dgvServoConfig.Rows.Count; i++)
            {
                DataGridViewRow row = dgvServoConfig.Rows[i];
                if (IsServoSeparatorRow(row) || row.Cells.Count == 0)
                    continue;
                int id = -1;
                if (int.TryParse(Convert.ToString(row.Cells[0].Value, CultureInfo.InvariantCulture),
                                 NumberStyles.Integer, CultureInfo.InvariantCulture, out id) &&
                    id == index)
                    return row;
            }
            return null;
        }

        /// <summary>
        /// Blanks or restores the value cells of every servo row from the active
        /// scope. The identity cells (# and Servo) stay visible so an excluded
        /// channel is recognisable without opening the Advanced tab.
        /// </summary>
        private void ApplyScopeToServoGrid()
        {
            if (dgvServoConfig == null || _profile == null)
                return;

            bool wasBusy = _servoGridBusy;
            _servoGridBusy = true;
            try
            {
                UiPalette palette = UiTheme.Current;
                for (int i = 0; i < dgvServoConfig.Rows.Count; i++)
                {
                    DataGridViewRow row = dgvServoConfig.Rows[i];
                    if (row.IsNewRow || row.Cells.Count == 0)
                        continue;

                    if (IsServoSeparatorRow(row))
                    {
                        StyleServoSeparatorRow(row, palette);
                        continue;
                    }

                    int index = -1;
                    if (!int.TryParse(Convert.ToString(row.Cells[0].Value, CultureInfo.InvariantCulture),
                                      NumberStyles.Integer, CultureInfo.InvariantCulture, out index) ||
                        index < 0 || index >= RobotConfig.ServoCount)
                        continue;

                    bool inScope = _profile.Sends(index);
                    FillServoRow(row, RobotConfig.Servos[index], inScope);

                    bool satEditable = inScope && RobotConfig.IsValidSatSource(index);
                    row.DefaultCellStyle.BackColor = inScope ? palette.Surface : palette.GridAlternate;
                    row.DefaultCellStyle.ForeColor = inScope ? palette.Text : palette.TextMuted;
                    for (int column = 3; column <= 11; column++)
                        row.Cells[column].ReadOnly = !inScope;
                    for (int column = 12; column <= 19; column++)
                        row.Cells[column].ReadOnly = !satEditable;
                }
            }
            finally
            {
                _servoGridBusy = wasBusy;
            }

            // A scope or palette change moves every row's background, so the
            // crosshair tint has to be rebuilt against the new colours.
            RefreshServoCrosshair(true);
        }

        private static void FillServoRow(DataGridViewRow row, ServoConfig c, bool showValues)
        {
            // The pin describes the loom, not the scope, so it is shown for every
            // row. -1 means the loaded profile has no pin map for this board: the
            // cell is left blank and editable so the operator fills it in.
            row.Cells[2].Value = c.Pin >= 0 ? (object)c.Pin : null;

            if (!showValues)
            {
                for (int column = 3; column <= 19; column++)
                    row.Cells[column].Value = null;
                row.Cells[12].Value = false;
                return;
            }

            // 3..6 are the two-stage map, 7 the neutral, 8..11 the motion shaping.
            row.Cells[3].Value = c.RemapMin;
            row.Cells[4].Value = c.RemapMax;
            row.Cells[5].Value = c.ServoMin;
            row.Cells[6].Value = c.ServoMax;
            // The neutral the row shows is the neutral the backend serves: clamped
            // into this channel's Servo min/max, never a value stored outside it.
            row.Cells[7].Value = RobotConfig.NeutralServo(c);
            row.Cells[8].Value = c.SpeedDegPerSec;
            row.Cells[9].Value = c.AccelDegPerSec2;
            row.Cells[10].Value = c.TauMs;
            row.Cells[11].Value = c.DeadbandDeg;

            bool satRow = RobotConfig.IsValidSatSource(c.Index);
            bool showSat = satRow && c.SatEnabled;
            row.Cells[12].Value = satRow ? (object)c.SatEnabled : (object)false;
            row.Cells[13].Value = showSat ? (object)c.SatMin : null;
            row.Cells[14].Value = showSat ? (object)c.SatMax : null;
            row.Cells[15].Value = satRow && c.SatTarget >= 0
                ? (object)RobotConfig.Servos[c.SatTarget].Name : null;
            row.Cells[16].Value = showSat
                ? (object)ReferenceConfig.DisplayName(c.SourceTailJoint) : null;
            row.Cells[17].Value = showSat
                ? (object)ReferenceConfig.DisplayName(c.SourceHeadJoint) : null;
            row.Cells[18].Value = showSat
                ? (object)ReferenceConfig.DisplayName(c.TargetTailJoint) : null;
            row.Cells[19].Value = showSat
                ? (object)ReferenceConfig.DisplayName(c.TargetHeadJoint) : null;
        }

        private void PopulateVectorJointColumns()
        {
            if (dgvServoConfig == null)
                return;

            string[] names = new string[ReferenceConfig.Joints.Length];
            for (int i = 0; i < ReferenceConfig.Joints.Length; i++)
                names[i] = ReferenceConfig.DisplayName(ReferenceConfig.Joints[i]);

            string[] servoNames = new string[RobotConfig.ServoCount];
            for (int i = 0; i < RobotConfig.ServoCount; i++)
                servoNames[i] = RobotConfig.Servos[i].Name;

            PopulateCombo(dgvServoConfig.Columns["ColSatTarget"], servoNames);
            PopulateCombo(dgvServoConfig.Columns["ColSourceTail"], names);
            PopulateCombo(dgvServoConfig.Columns["ColSourceHead"], names);
            PopulateCombo(dgvServoConfig.Columns["ColTargetTail"], names);
            PopulateCombo(dgvServoConfig.Columns["ColTargetHead"], names);

            DataGridViewCheckBoxColumn sat =
                dgvServoConfig.Columns["ColSatEnabled"] as DataGridViewCheckBoxColumn;
            if (sat != null)
            {
                sat.FlatStyle = FlatStyle.Flat;
                sat.ThreeState = false;
                sat.DefaultCellStyle.NullValue = false;
            }
        }

        private static void PopulateCombo(DataGridViewColumn column, string[] names)
        {
            DataGridViewComboBoxColumn combo = column as DataGridViewComboBoxColumn;
            if (combo == null)
                return;
            combo.Items.Clear();
            combo.Items.AddRange(names);
            combo.DisplayStyle = DataGridViewComboBoxDisplayStyle.ComboBox;
            combo.FlatStyle = FlatStyle.Flat;
        }

        private void HookServoGridEvents()
        {
            if (_servoGridEventsHooked || dgvServoConfig == null)
                return;
            dgvServoConfig.CellValueChanged += ServoGridCellValueChanged;
            dgvServoConfig.SelectionChanged += ServoGridSelectionChanged;
            dgvServoConfig.CurrentCellChanged += ServoGridCurrentCellChanged;
            _servoGridEventsHooked = true;
        }

        private void ServoGridCellValueChanged(object sender, DataGridViewCellEventArgs e)
        {
            if (_servoGridBusy || e.RowIndex < 0 || e.ColumnIndex != 12)
                return;

            DataGridViewRow row = dgvServoConfig.Rows[e.RowIndex];
            int index;
            if (!int.TryParse(Convert.ToString(row.Cells[0].Value),
                              NumberStyles.Integer, CultureInfo.InvariantCulture, out index) ||
                !RobotConfig.IsValidSatSource(index))
                return;

            bool enabled = Convert.ToBoolean(row.Cells[12].Value);
            _servoGridBusy = true;
            try
            {
                if (!enabled)
                {
                    // Keep the overflow selection: it is part of the saved
                    // configuration even while saturation is switched off.
                    for (int column = 13; column <= 19; column++)
                    {
                        if (column != 15)
                            row.Cells[column].Value = null;
                    }
                    return;
                }

                if (row.Cells[13].Value == null)
                    row.Cells[13].Value = 0f;
                if (row.Cells[14].Value == null)
                    row.Cells[14].Value = 180f;

                int target = RobotConfig.DefaultSatTarget(index);
                if (row.Cells[15].Value == null && target >= 0)
                    row.Cells[15].Value = RobotConfig.Servos[target].Name;

                ReferenceJoint sourceTail, sourceHead, targetTail, targetHead;
                RobotConfig.DefaultVectors(index, out sourceTail, out sourceHead,
                                           out targetTail, out targetHead);
                if (row.Cells[16].Value == null)
                    row.Cells[16].Value = ReferenceConfig.DisplayName(sourceTail);
                if (row.Cells[17].Value == null)
                    row.Cells[17].Value = ReferenceConfig.DisplayName(sourceHead);
                if (row.Cells[18].Value == null)
                    row.Cells[18].Value = ReferenceConfig.DisplayName(targetTail);
                if (row.Cells[19].Value == null)
                    row.Cells[19].Value = ReferenceConfig.DisplayName(targetHead);
            }
            finally
            {
                _servoGridBusy = false;
            }
        }

        /// <summary>
        /// Keeps the selected cell at the full selection colour while the rest of
        /// its row and column carry a lower share of the same accent, so one servo
        /// and one column can be traced across the 20-column table. The header
        /// strips stay plain, matching the reference sheet.
        /// </summary>
        private void ServoGridSelectionChanged(object sender, EventArgs e)
        {
            RefreshServoCrosshair();
        }

        private void ServoGridCurrentCellChanged(object sender, EventArgs e)
        {
            RefreshServoCrosshair();
        }

        private void RefreshServoCrosshair(bool force = false)
        {
            if (dgvServoConfig == null || _servoGridBusy)
                return;

            DataGridViewCell current = dgvServoConfig.CurrentCell;
            int row = current == null ? -1 : current.RowIndex;
            int column = current == null ? -1 : current.ColumnIndex;
            if (row >= 0 && IsServoSeparatorRow(dgvServoConfig.Rows[row]))
            {
                // A click on the group gap selects nothing and shows nothing.
                row = -1;
                column = -1;
            }

            if (!force && row == _servoCrossRow && column == _servoCrossColumn)
                return;

            ClearServoCrosshair();
            if (row < 0 || column < 0)
                return;

            _servoCrossRow = row;
            _servoCrossColumn = column;
            ApplyServoCrosshair();
        }

        private void ClearServoCrosshair()
        {
            if (dgvServoConfig == null)
            {
                _servoCrossRow = -1;
                _servoCrossColumn = -1;
                return;
            }

            int row = _servoCrossRow;
            int column = _servoCrossColumn;
            _servoCrossRow = -1;
            _servoCrossColumn = -1;

            // Empty inherits the row's own style again, so a later scope or theme
            // change is not held back by a stale tint.
            if (row >= 0 && row < dgvServoConfig.Rows.Count)
            {
                DataGridViewRow crossed = dgvServoConfig.Rows[row];
                for (int i = 0; i < crossed.Cells.Count; i++)
                    crossed.Cells[i].Style.BackColor = Color.Empty;
            }
            if (column >= 0 && column < dgvServoConfig.Columns.Count)
            {
                for (int i = 0; i < dgvServoConfig.Rows.Count; i++)
                {
                    DataGridViewRow crossed = dgvServoConfig.Rows[i];
                    if (column < crossed.Cells.Count)
                        crossed.Cells[column].Style.BackColor = Color.Empty;
                }
            }
        }

        private void ApplyServoCrosshair()
        {
            if (_servoCrossRow < 0 || _servoCrossColumn < 0)
                return;

            UiPalette palette = UiTheme.Current;
            DataGridView grid = dgvServoConfig;
            int crossRow = _servoCrossRow;
            int crossColumn = _servoCrossColumn;

            DataGridViewRow selectedRow = grid.Rows[crossRow];
            Color rowTint = ServoCrossTint(ServoRowBaseColor(selectedRow, palette), palette.Selection);
            for (int i = 0; i < selectedRow.Cells.Count; i++)
            {
                if (i != crossColumn)
                    selectedRow.Cells[i].Style.BackColor = rowTint;
            }

            // The column carries through the group gaps so it reads as one strip.
            for (int i = 0; i < grid.Rows.Count; i++)
            {
                if (i == crossRow)
                    continue;
                DataGridViewRow crossed = grid.Rows[i];
                if (crossColumn >= crossed.Cells.Count)
                    continue;
                crossed.Cells[crossColumn].Style.BackColor =
                    ServoCrossTint(ServoRowBaseColor(crossed, palette), palette.Selection);
            }
        }

        private static Color ServoRowBaseColor(DataGridViewRow row, UiPalette palette)
        {
            if (IsServoSeparatorRow(row))
                return palette.Canvas;
            Color baseColor = row.DefaultCellStyle.BackColor;
            return baseColor.IsEmpty ? palette.Surface : baseColor;
        }

        private static Color ServoCrossTint(Color baseColor, Color accent)
        {
            return Color.FromArgb(
                (int)Math.Round(baseColor.R + (accent.R - baseColor.R) * ServoCrossShare),
                (int)Math.Round(baseColor.G + (accent.G - baseColor.G) * ServoCrossShare),
                (int)Math.Round(baseColor.B + (accent.B - baseColor.B) * ServoCrossShare));
        }

        private void ApplyScopeToUi()
        {
            Text = _profile != null
                ? _profile.WindowTitle
                : "Integrated Rig - Kinect v2 Servo Control";
            if (_headerProfile != null)
                _headerProfile.Text = _profile != null
                    ? _profile.DisplayName
                    : "No parts selected";

            if (vizViewJoint != null)
                vizViewJoint.SetVisibleJoints(GetVisibleKinectJoints());

            LayoutJointTab();
        }

        private static DemoJoint JointFor(SkeletonPart part)
        {
            switch (part)
            {
                case SkeletonPart.LeftShoulder: return DemoJoint.LeftShoulder;
                case SkeletonPart.RightShoulder: return DemoJoint.RightShoulder;
                case SkeletonPart.LeftElbow: return DemoJoint.LeftElbow;
                case SkeletonPart.RightElbow: return DemoJoint.RightElbow;
                case SkeletonPart.LeftWrist: return DemoJoint.LeftWrist;
                case SkeletonPart.RightWrist: return DemoJoint.RightWrist;
                default: return DemoJoint.Neck;
            }
        }

        private bool IsPartInScope(SkeletonPart part)
        {
            return _profile.Includes(JointFor(part));
        }

        private void UpdateMetricVisibility()
        {
            LayoutJointTab();
        }


        private int[] GetVisibleKinectJoints()
        {
            // The 3D view draws the torso plus the joints of every active part.
            // A part outside the profile is filtered here, so turning a part off
            // in Advanced removes its bones instead of leaving a stale arm.
            List<int> joints = new List<int>();
            AddVisibleJoint(joints, JointPoseMemory.SpineShoulder);
            AddVisibleJoint(joints, JointPoseMemory.SpineMid);

            if (_profile != null && _profile.Includes(DemoJoint.Neck))
            {
                AddVisibleJoint(joints, JointPoseMemory.Neck);
                AddVisibleJoint(joints, JointPoseMemory.Head);
            }

            if (_profile != null &&
                (_profile.Includes(DemoJoint.LeftShoulder) ||
                 _profile.Includes(DemoJoint.LeftElbow) ||
                 _profile.Includes(DemoJoint.LeftWrist)))
            {
                AddVisibleJoint(joints, JointPoseMemory.ShoulderL);
                AddVisibleJoint(joints, JointPoseMemory.ElbowL);
                AddVisibleJoint(joints, JointPoseMemory.WristL);
                AddVisibleJoint(joints, JointPoseMemory.HandL);
                AddVisibleJoint(joints, JointPoseMemory.HandTipL);
                AddVisibleJoint(joints, JointPoseMemory.ThumbL);
            }

            if (_profile != null &&
                (_profile.Includes(DemoJoint.RightShoulder) ||
                 _profile.Includes(DemoJoint.RightElbow) ||
                 _profile.Includes(DemoJoint.RightWrist)))
            {
                AddVisibleJoint(joints, JointPoseMemory.ShoulderR);
                AddVisibleJoint(joints, JointPoseMemory.ElbowR);
                AddVisibleJoint(joints, JointPoseMemory.WristR);
                AddVisibleJoint(joints, JointPoseMemory.HandR);
                AddVisibleJoint(joints, JointPoseMemory.HandTipR);
                AddVisibleJoint(joints, JointPoseMemory.ThumbR);
            }

            return joints.ToArray();
        }

        private static void AddVisibleJoint(List<int> joints, int index)
        {
            if (!joints.Contains(index))
                joints.Add(index);
        }

        private int _colorFrameCount;
        private int _fpsSampleTick;

        /// <summary>
        /// Counts colour frames and refreshes the two FPS badges about twice a
        /// second. The badge is cleared when frames stop arriving.
        /// </summary>
        private void CountColorFrame()
        {
            Interlocked.Increment(ref _colorFrameCount);
            int now = Environment.TickCount;
            if (_fpsSampleTick == 0)
            {
                _fpsSampleTick = now;
                return;
            }

            int elapsed = now - _fpsSampleTick;
            if (elapsed < 500)
                return;

            int frames = Interlocked.Exchange(ref _colorFrameCount, 0);
            _fpsSampleTick = now;
            string text = frames > 0
                ? "FPS " + (frames * 1000f / elapsed).ToString("0.0", CultureInfo.InvariantCulture)
                : "FPS --";
            UiInvoke(delegate { SetFpsText(text); });
        }

        private void SetFpsText(string text)
        {
            if (lblCameraFps != null)
                lblCameraFps.Text = text;
            if (lblKinectFps != null)
                lblKinectFps.Text = text;
        }

        private void ColorReader_MultiSourceFrameArrived(object sender, MultiSourceFrameArrivedEventArgs e)
        {
            try
            {
                // The camera box is the only consumer of this frame, and the
                // conversion below runs on the UI thread through this callback.
                // Skip it entirely while another tab is showing.
                if (!IsCameraViewVisible())
                    return;

                MultiSourceFrame reference = e.FrameReference.AcquireFrame();
                if (reference == null)
                    return;

                using (ColorFrame frame = reference.ColorFrameReference.AcquireFrame())
                {
                    if (frame == null)
                        return;

                    int width = frame.FrameDescription.Width;
                    int height = frame.FrameDescription.Height;
                    if (_colorPixels == null || _colorPixels.Length != width * height * 4)
                        _colorPixels = new byte[width * height * 4];
                    frame.CopyConvertedFrameDataToArray(_colorPixels, ColorImageFormat.Bgra);

                    Image<Bgr, byte> image;
                    using (Bitmap bitmap = new Bitmap(width, height, PixelFormat.Format32bppRgb))
                    {
                        BitmapData bits = bitmap.LockBits(
                            new Rectangle(0, 0, width, height),
                            ImageLockMode.WriteOnly,
                            bitmap.PixelFormat);
                        Marshal.Copy(_colorPixels, 0, bits.Scan0, _colorPixels.Length);
                        bitmap.UnlockBits(bits);
                        image = new Image<Bgr, byte>(bitmap);
                    }

                    Image<Bgr, byte> old;
                    lock (_imageLock)
                    {
                        old = _colorBase;
                        _colorBase = image;
                    }
                    if (old != null)
                        old.Dispose();

                    // The body pipeline publishes this same colour frame with
                    // the skeleton drawn on top. Publishing the raw frame in
                    // between made the 2D overlay blink off and on at frame
                    // rate, so keep the overlay on screen while body frames
                    // are live.
                    if (_skeletonOverlay && _latestSnapshot != null &&
                        Environment.TickCount - _lastSkeletonPublishTick < 300)
                        return;

                    PublishImage(image, false);
                }
            }
            catch (Exception ex)
            {
                Program.LogCrash("Color frame callback", ex);
            }
        }

        private void DepthReader_FrameArrived(object sender, DepthFrameArrivedEventArgs e)
        {
            try
            {
                // The depth cloud is drawn only on the Joint tab's 3D view.
                // Mapping ~3.4k points per frame is wasted while it is hidden.
                if (!IsDepthViewVisible())
                    return;

                KinectSensor sensor = _sensor;
                if (sensor == null)
                    return;

                using (DepthFrame frame = e.FrameReference.AcquireFrame())
                {
                    if (frame == null)
                        return;

                    int width = frame.FrameDescription.Width;
                    int height = frame.FrameDescription.Height;
                    if (_depthPixels == null || _depthPixels.Length != width * height)
                        _depthPixels = new ushort[width * height];
                    frame.CopyFrameDataToArray(_depthPixels);

                    const int step = 8;
                    // Cleared rather than reallocated: the capacity is already the
                    // right size after the first frame.
                    _depthPoints.Clear();
                    _depthValues.Clear();
                    List<Vector3> points = _depthPoints;
                    List<float> depths = _depthValues;
                    float min = float.MaxValue;
                    float max = float.MinValue;

                    for (int y = 0; y < height; y += step)
                    {
                        for (int x = 0; x < width; x += step)
                        {
                            ushort raw = _depthPixels[y * width + x];
                            if (raw == 0)
                                continue;

                            DepthSpacePoint depthPoint = new DepthSpacePoint { X = x, Y = y };
                            CameraSpacePoint cameraPoint =
                                sensor.CoordinateMapper.MapDepthPointToCameraSpace(depthPoint, raw);
                            if (float.IsNaN(cameraPoint.X) || float.IsNaN(cameraPoint.Y) ||
                                float.IsNaN(cameraPoint.Z) || float.IsInfinity(cameraPoint.Z))
                                continue;

                            float metres = raw / 1000f;
                            points.Add(new Vector3(cameraPoint.X, cameraPoint.Y, cameraPoint.Z));
                            depths.Add(metres);
                            if (metres < min) min = metres;
                            if (metres > max) max = metres;
                        }
                    }

                    if (points.Count == 0)
                        return;

                    // Trim sensor outliers so a stray far pixel cannot flatten
                    // the ramp; the gradient spans the detected scene instead.
                    if (depths.Count > 64)
                    {
                        if (_depthSort == null || _depthSort.Length < depths.Count)
                            _depthSort = new float[depths.Count];
                        depths.CopyTo(_depthSort, 0);
                        Array.Sort(_depthSort, 0, depths.Count);
                        int trim = Math.Max(1, depths.Count / 50);
                        float trimmedMin = _depthSort[trim];
                        float trimmedMax = _depthSort[depths.Count - 1 - trim];
                        if (trimmedMax - trimmedMin >= 0.10f)
                        {
                            min = trimmedMin;
                            max = trimmedMax;
                        }
                    }

                    if (max - min < 0.05f)
                        max = min + 0.05f;

                    byte[] bins = new byte[points.Count];
                    float range = max - min;
                    for (int i = 0; i < points.Count; i++)
                    {
                        int bin = (int)((depths[i] - min) / range * 32f);
                        if (bin < 0) bin = 0;
                        if (bin > 31) bin = 31;
                        bins[i] = (byte)bin;
                    }

                    DepthPointCloud cloud = new DepthPointCloud(points.ToArray(), bins, min, max);
                    _latestDepthCloud = cloud;
                }
            }
            catch (Exception ex)
            {
                Program.LogCrash("Depth frame callback", ex);
            }
        }

        private void BodyReader_FrameArrived(object sender, BodyFrameArrivedEventArgs e)
        {
            try
            {
                using (BodyFrame bodyFrame = e.FrameReference.AcquireFrame())
                {
                    if (bodyFrame == null)
                        return;
                    if (_bodies == null)
                        _bodies = new Body[bodyFrame.BodyCount];
                    bodyFrame.GetAndRefreshBodyData(_bodies);
                }

                Body chosen = SelectPrimaryBody();
                PushFaceTrackingId(chosen);
                BodySnapshot raw = BodySnapshot.FromBody(chosen);
                FaceSnapshot face = raw != null ? ReadFaceSample(raw) : FaceSnapshot.Empty();
                ProcessBodySnapshot(raw, face, chosen);
            }
            catch (Exception ex)
            {
                Program.LogCrash("Body frame callback", ex);
            }
        }

        /// <summary>
        /// Keeps the face pipeline locked to the body that is currently used for
        /// the robot. The face source is a no-op when the API is unavailable.
        /// </summary>
        private void PushFaceTrackingId(Body chosen)
        {
#if DEMO_PLACEHOLDER
            return;
#else
            FaceTrackSource face = _face;
            if (face == null)
                return;

            try
            {
                face.SetTrackingId(chosen != null ? chosen.TrackingId : 0);
            }
            catch (Exception)
            {
                // A tracking id can be lost between frames; the next body frame
                // re-associates it.
            }
#endif
        }

        /// <summary>
        /// Builds a face snapshot from the newest Face API sample. The face points
        /// arrive as color-space pixels, so they are back-projected at the head
        /// depth to give metric positions for the Joint Tracking cards.
        /// </summary>
        private FaceSnapshot ReadFaceSample(BodySnapshot raw)
        {
            FaceSnapshot face = FaceSnapshot.Empty();
#if DEMO_PLACEHOLDER
            return face;
#else
            FaceTrackSource source = _face;
            if (source == null || raw == null)
                return face;

            FaceTrackSource.Sample sample = source.Latest ?? new FaceTrackSource.Sample();

            int tick = Environment.TickCount;
            bool landmarksFresh = sample.Tick != 0 && tick - sample.Tick <= 300;

            // A face sample that belongs to another body must not drive the
            // tracked operator's landmarks.
            if (landmarksFresh && sample.TrackingId != 0 && _lockedBodyId != 0 &&
                sample.TrackingId != _lockedBodyId)
                landmarksFresh = false;

            if (!landmarksFresh)
                return face;

            float headDepth = raw.Head.Available
                ? raw.Head.Position.Z
                : (raw.Neck.Available ? raw.Neck.Position.Z : raw.SpineShoulder.Position.Z);
            headDepth = Math.Max(0.5f, Math.Min(8f, headDepth));

            // Landmarks are mapped before they are judged, because the honest test
            // of "two eyes" is a distance in metres: it does not change when the
            // operator steps forward or back, which a pixel count does.
            Vector3 nose = Vector3.Zero;
            Vector3 eyeLeft = Vector3.Zero;
            Vector3 eyeRight = Vector3.Zero;
            bool hasNose = landmarksFresh && sample.HasNose &&
                           TryMapFacePoint(sample.NoseU, sample.NoseV, headDepth, out nose);
            bool hasEyes = landmarksFresh && sample.HasEyes &&
                           TryMapFacePoint(sample.EyeLeftU, sample.EyeLeftV, headDepth, out eyeLeft) &&
                           TryMapFacePoint(sample.EyeRightU, sample.EyeRightV, headDepth, out eyeRight);

            float target = sample.Confidence;
            if (target > 0f)
            {
                // Face tracking is specified to 3.5 m. Past that the API still
                // answers, but its landmarks follow the head joint rather than the
                // face, so the score goes to zero instead of drifting with it.
                if (headDepth > FaceRangeMetres)
                    target = 0f;
                else if (hasEyes)
                {
                    float separation = (eyeRight - eyeLeft).Length();
                    if (separation < MinFaceEyeSeparationMetres ||
                        separation > MaxFaceEyeSeparationMetres)
                        target = 0f;
                }
                else if (hasNose)
                {
                    // A nose alone can still place the head, but it is half a face:
                    // no interpupillary check and no side to confirm.
                    target *= 0.5f;
                }
                else
                    target = 0f;
            }

            // Fast attack, slower release: a lost face stops contributing at once,
            // and a flickering one does not make the neck hunt. The smoothing lives
            // here because this is where the final score, with distance and scale,
            // is known.
            float rate = target > _faceConfidence ? 0.45f : 0.18f;
            _faceConfidence += (target - _faceConfidence) * rate;
            if (_faceConfidence < 0.02f)
                _faceConfidence = 0f;

            // Below the floor the eyes are near profile or looking away, the
            // separation collapses, and the two eyes can swap sides between frames -
            // which moved the Nose/eye card and the synthetic eye skeleton side to
            // side. The floor keeps the last frame the caller already holds instead.
            bool reliable = _faceConfidence >= 0.30f;

            if (reliable && hasNose)
            {
                face.Nose = nose;
                face.NoseValid = true;
            }

            if (reliable && hasEyes)
            {
                // The body's left is -X in camera space (measured: every capture
                // has ShoulderL.X below ShoulderR.X). If the mapped eyes disagree
                // the API handed them over swapped, so put them back instead of
                // drawing them crossed.
                if (eyeLeft.X > eyeRight.X)
                {
                    Vector3 swap = eyeLeft;
                    eyeLeft = eyeRight;
                    eyeRight = swap;
                }

                face.EyeL = eyeLeft;
                face.EyeR = eyeRight;
                face.EyeLValid = true;
                face.EyeRValid = true;
                face.EyeMid = (eyeLeft + eyeRight) * 0.5f;
                face.EyeMidValid = true;
            }

            face.FaceConfidence = _faceConfidence;

            // The quaternion is the head's real orientation; the neck builds the
            // neutral-relative rotation from it. It is the same face source the
            // full-rig app used; the required native face runtime now ships with
            // the build, so the constructor no longer fails with NuiDatabase.
            if (sample.HasRotation && _faceConfidence > 0.15f)
            {
                face.Quaternion = new System.Numerics.Vector4(
                    sample.QX, sample.QY, sample.QZ, sample.QW);
                face.OrientationValid = true;
                face.HeadRollDeg = sample.RollDeg;
                face.HeadRollValid = true;
            }
            return face;
#endif
        }

        // The face landmarks arrive in the infrared grid, which is the depth
        // camera's own 512 x 424 grid, so the registered mapper turns a landmark
        // straight into camera space: correct focal length, correct mirror
        // direction, and no dependence on the color image or its exposure. The
        // color-space points the API offers are only a mapping of these, limited
        // to the infrared field of view.

        /// <summary>Face tracking is specified to 3.5 m; past it the score is zero.</summary>
        private const float FaceRangeMetres = 3.5f;

        /// <summary>Smallest believable interpupillary distance, metres.</summary>
        private const float MinFaceEyeSeparationMetres = 0.030f;

        /// <summary>Largest believable interpupillary distance, metres.</summary>
        private const float MaxFaceEyeSeparationMetres = 0.115f;

        /// <summary>
        /// How far a landmark's own depth pixel may sit from the head joint before
        /// it is treated as background showing through the edge of the face.
        /// </summary>
        private const float FaceDepthJumpMetres = 0.60f;

        /// <summary>
        /// Turns one infrared-space landmark into camera space. The landmark's own
        /// depth pixel is used when it is readable and near the head joint, because
        /// a face is not a plane; otherwise the head joint's depth stands in, which
        /// is what the old colour back-projection always assumed.
        /// </summary>
        private bool TryMapFacePoint(float u, float v, float headDepthMeters,
                                     out Vector3 position)
        {
            position = Vector3.Zero;
            if (float.IsNaN(u) || float.IsInfinity(u) ||
                float.IsNaN(v) || float.IsInfinity(v))
                return false;
            if (u <= 0f || v <= 0f)
                return false;

            KinectSensor sensor = _sensor;
            if (sensor == null)
                return false;

            float depth = FaceLandmarkDepth(u, v, headDepthMeters);
            DepthSpacePoint point = new DepthSpacePoint { X = u, Y = v };
            CameraSpacePoint camera =
                sensor.CoordinateMapper.MapDepthPointToCameraSpace(
                    point, (ushort)(depth * 1000f));

            if (float.IsNaN(camera.X) || float.IsNaN(camera.Y) || float.IsNaN(camera.Z) ||
                float.IsInfinity(camera.X) || float.IsInfinity(camera.Y) ||
                float.IsInfinity(camera.Z))
                return false;

            position = new Vector3(camera.X, camera.Y, camera.Z);
            return true;
        }

        /// <summary>
        /// Depth of one face landmark, from the depth frame already held for the
        /// point cloud. The head joint is both the fallback and the sanity bound: a
        /// landmark pixel that reads far behind the head is background, and
        /// following it would throw the eye metres off for a frame.
        /// </summary>
        private float FaceLandmarkDepth(float u, float v, float headDepthMeters)
        {
            float fallback = Math.Max(0.5f, Math.Min(8f, headDepthMeters));

            // The depth callback fills this buffer; reading it here is a stale-by-
            // one-frame read at worst, which is why the value is bounds-checked
            // against the head rather than trusted on its own.
            ushort[] pixels = _depthPixels;
            if (pixels == null ||
                pixels.Length != FaceTrackSource.IrWidth * FaceTrackSource.IrHeight)
                return fallback;

            int x = (int)u;
            int y = (int)v;
            if (x < 0 || y < 0 || x >= FaceTrackSource.IrWidth || y >= FaceTrackSource.IrHeight)
                return fallback;

            ushort raw = pixels[y * FaceTrackSource.IrWidth + x];
            if (raw == 0)
                return fallback;

            float metres = raw / 1000f;
            if (metres < 0.35f || metres > 8f)
                return fallback;
            if (Math.Abs(metres - fallback) > FaceDepthJumpMetres)
                return fallback;

            return metres;
        }

        private void ProcessBodySnapshot(BodySnapshot rawBody, FaceSnapshot face, Body chosen)
        {
            // Frozen: the last pose is the pose. Nothing downstream is recomputed,
            // so the cards, both skeletons and the servo command hold together.
            if (_frozen)
                return;

            int nowTick = Environment.TickCount;

            // The slider is the filter's minimum cutoff: low means raw, high means
            // heavy. Select owns the filter so the estimate and the solver already
            // read the smoothed positions instead of a second blended copy.
            _poseMemory.Smoothing = _smoothFactor;
            MainJoints raw = rawBody != null
                ? MainJoints.Select(rawBody, face, _profile, _poseMemory, nowTick, _estimateParts)
                : null;
            if (raw == null)
            {
                foreach (ServoOutputGuard guard in _outputGuards) guard.Observe(false, nowTick, SolveFreshnessMs);
                // Debounce a missing body for the same Neutral buffer the parts use,
                // so a dropped frame cannot read as an empty room and park the arm.
                if (_bodyAcquired && nowTick - _lastBodySeenTick <= _neutralHoldMs)
                    return;

                // The debounce above already decided this is a real loss, so the
                // record gets the moment the operator actually disappeared.
                _trackingLog.BodyLost(nowTick, DescribeNoBody(chosen));

                _latestSnapshot = null;
                _bodyAcquired = false;
                _lockedBodyId = 0;
                _solvedChannels = null;
                _channelStates = null;
                UiInvoke(delegate
                {
                    SetTrackingStatus(DescribeNoBody(chosen));
                    ClearSkeletonViews();
                });
                return;
            }

            _lastBodySeenTick = nowTick;
            _bodyAcquired = true;
            _latestSnapshot = raw;

            // Edge-triggered: these two write only on a change, and only while a
            // recording is open.
            _trackingLog.BodyDetected(nowTick,
                "id=" + _lockedBodyId.ToString(CultureInfo.InvariantCulture) +
                " measured=" + raw.MeasuredCount.ToString(CultureInfo.InvariantCulture) + "/16" +
                " drawn=" + raw.DrawnCount.ToString(CultureInfo.InvariantCulture) +
                " range=" + raw.RangeMetres.ToString("0.00", CultureInfo.InvariantCulture) + "m" +
                " clipped=" + (raw.Clipped ? "1" : "0"));
            _trackingLog.ObserveJoints(raw.ToValidityArray(), nowTick);

            bool poseOk = raw.CalibrationReady && raw.IsCalibrationPose(_profile);
            if (poseOk)
            {
                _lastTpose = raw;
                _lastTposeTick = nowTick;
                _lastTposeBodyId = _lockedBodyId;
            }

            // Select already filtered this pose, joint by joint, so the pose the
            // angles come from is the pose itself. It is still kept for the
            // saturation check, which needs the joints behind the servo command.
            _smoothedSnapshot = raw;
            MainJoints snapshot = raw;

            _smoothedFace = _smoothFactor <= 0.001f
                ? face
                : FaceSnapshot.Lerp(_smoothedFace, face, 1f - _smoothFactor);
            FaceSnapshot faceSnapshot = _smoothedFace;

            if (!_ik.IsCalibrated)
            {
                if (poseOk)
                {
                    lock (_ikLock)
                        _ik.Calibrate(raw);
                    SaveActiveCalibrationState();
                    ClearNamedCalibrationSelection();
                    string autoText = raw.CalibrationExact
                        ? "Calibration: auto on arms-forward pose"
                        : "Calibration: auto on arms-forward pose (inferred joints)";
                    UiInvoke(delegate { SetCalibrationStatus(autoText); });
                }
                else if (nowTick - _lastCalibrationMessageTick >= 700)
                {
                    // The angles are already live on the launch reference, so the line
                    // only has to say that calibrating is optional from here.
                    string text = _ik.IsProvisional
                        ? "Calibration: default reference (arms forward) - Calibrate to refine"
                        : "Calibration: " + DescribeCalibrationBlock();
                    UiInvoke(delegate { SetCalibrationStatus(text); });
                }
            }

            int now = nowTick;
            bool reachable = true;
            if (now - _lastIkTick >= Math.Max(20, 1000 / Math.Max(1, _ikRateHz)))
            {
                _lastIkTick = now;
                IkResult result;
                lock (_ikLock)
                {
                    result = _ik.Solve(snapshot, _angles, _profile, out reachable);
                    _angles = result.Angles;
                    _outputAngles = result.OutputAngles;
                    _outputPoseReady = true;
                    // Detail first, then the flag: the send timer reads them in that
                    // order and must never see a trip without its cause.
                    _equationGuardDetail = result.GuardDetail ?? string.Empty;
                    _equationGuard = result.GuardTripped;
                    _displayAngles = result.DisplayAngles;
                    _solvedChannels = result.SolvedChannels;
                    _channelStates = result.ChannelStates;
                    _neckAngles = result.NeckAngles ?? new float[3];
                    _neckOk = result.NeckOk;
                    UpdatePartAutoNeutral(result.ChannelStates);
                    for (int i = 0; i < _outputGuards.Length; i++)
                        _outputGuards[i].Observe(result.SolvedChannels[i] && ServoOutputGuard.Finite(result.OutputAngles[i]),
                            nowTick, SolveFreshnessMs);
                }

                // The diagnostics recorder is one null test unless it is armed.
                if (DiagnosticsCapture.Armed)
                {
                    lock (_ikLock)
                        DiagnosticsCapture.Frame(_ik, _profile, snapshot, result);
                }
            }

#if !DEMO_PLACEHOLDER
            if (_skeletonOverlay && IsCameraViewVisible())
                DrawSkeleton(snapshot, faceSnapshot);
#endif

            if (now - _lastUiTick >= Math.Max(15, 1000 / Math.Max(1, _uiRateHz)))
            {
                _lastUiTick = now;

                bool reach = reachable;
                MainJoints display = snapshot;
                FaceSnapshot faceDisplay = faceSnapshot;
                Vector3[] tracked = snapshot.ToArray();
                bool[] trackedDrawable = snapshot.ToDrawableArray();
                bool[] trackedComputed = snapshot.ToComputedArray();
                float[] angles = _displayAngles;
                bool[] solvedChannels = _solvedChannels;
                DepthPointCloud cloud = _latestDepthCloud;

                UiInvoke(delegate
                {
                    UpdateDisplays(display, faceDisplay, reach, _displayAngles, _channelStates);
                    if (vizViewJoint != null)
                    {
                        // The tracked body is the 3D view's subject. This build
                        // solves only the shoulder, so there is no reconstructed
                        // arm to overlay; the solved shoulder rings come from
                        // SetJointAngles below.
                        vizViewJoint.SetPose(tracked, trackedDrawable, trackedComputed, null, null);
                        vizViewJoint.SetDepthCloud(cloud);
                        vizViewJoint.SetJointAngles(angles, solvedChannels);
                    }
                });
            }
        }

        private Body SelectPrimaryBody()
        {
            if (_bodies == null)
                return null;

            Body best = null;
            float bestDepth = float.MaxValue;
            int bestScore = -1;

            foreach (Body body in _bodies)
            {
                if (body == null || !body.IsTracked)
                    continue;

                // Accept a body if at least one active part is visible.
                // A missing wrist or elbow must not hide the whole person.
                int score = CountActiveJoints(body, _profile);
                if (score <= 0)
                    continue;

                if (_bodySelection == BodySelectionMode.FirstLocked &&
                    _lockedBodyId != 0 && body.TrackingId == _lockedBodyId)
                {
                    best = body;
                    break;
                }

                float depth = body.Joints[JointType.SpineShoulder].Position.Z;
                bool better;
                switch (_bodySelection)
                {
                    case BodySelectionMode.MostJoints:
                        better = score > bestScore;
                        break;
                    default:
                        better = depth < bestDepth;
                        break;
                }

                if (better)
                {
                    best = body;
                    bestDepth = depth;
                    bestScore = score;
                }
            }

            if (best == null)
            {
                _lockedBodyId = 0;
                return null;
            }

            // A new tracking id is a new person: their completed joints, wrist
            // seed and thumb side must not carry over.
            if (best.TrackingId != _poseMemoryBodyId)
            {
                _poseMemory.Reset();
                _poseMemoryBodyId = best.TrackingId;
            }

            _lockedBodyId = best.TrackingId;
            return best;
        }

        private static int CountActiveJoints(Body body, ScopeProfile profile)
        {
            // Partial bodies count: a single reported joint of an active part is
            // enough to select the body. The completion in MainJoints.Select
            // decides what can be drawn from it.
            int count = 0;
            if (profile.NeckActive)
            {
                if (IsJointAvailable(body, JointType.Neck))
                    count++;
                if (IsJointAvailable(body, JointType.Head))
                    count++;
            }

            if (profile.LeftActive)
            {
                if (IsJointAvailable(body, JointType.ShoulderLeft))
                    count++;
                if (IsJointAvailable(body, JointType.ElbowLeft))
                    count++;
                if (IsJointAvailable(body, JointType.WristLeft))
                    count++;
                if (IsJointAvailable(body, JointType.HandLeft))
                    count++;
                if (IsJointAvailable(body, JointType.HandTipLeft))
                    count++;
                if (IsJointAvailable(body, JointType.ThumbLeft))
                    count++;
            }

            if (profile.RightActive)
            {
                if (IsJointAvailable(body, JointType.ShoulderRight))
                    count++;
                if (IsJointAvailable(body, JointType.ElbowRight))
                    count++;
                if (IsJointAvailable(body, JointType.WristRight))
                    count++;
                if (IsJointAvailable(body, JointType.HandRight))
                    count++;
                if (IsJointAvailable(body, JointType.HandTipRight))
                    count++;
                if (IsJointAvailable(body, JointType.ThumbRight))
                    count++;
            }

            return count;
        }

        private static bool IsJointAvailable(Body body, JointType type)
        {
            return body.Joints[type].TrackingState != TrackingState.NotTracked;
        }

        private string DescribeNoBody(Body chosen)
        {
            if (chosen != null)
                return "Tracking: body seen / no drawable joint";

            int tracked = 0;
            int total = _bodies == null ? 0 : _bodies.Length;
            if (_bodies != null)
            {
                for (int i = 0; i < _bodies.Length; i++)
                {
                    if (_bodies[i] != null && _bodies[i].IsTracked)
                        tracked++;
                }
            }

            return string.Format("Tracking: no body ({0}/{1}) / hold", tracked, total);
        }

        /// <summary>
        /// Blanks the skeleton diagram when the body is lost. Without this the last
        /// pose stays on screen and reads as a live skeleton.
        /// </summary>
        private void ClearSkeletonViews()
        {
            if (_readoutTable != null)
                _readoutTable.SetMessage("Waiting for the Kinect...");
            else if (lblShoulderReadout != null)
                lblShoulderReadout.Text = "Waiting for the Kinect...";
            if (vizViewJoint != null)
            {
                vizViewJoint.SetPose(new Vector3[JointPoseMemory.Count],
                                     new bool[JointPoseMemory.Count], null, null);
                vizViewJoint.SetJointAngles(null, null);
                vizViewJoint.SetDepthCloud(null);
            }
        }

        /// <summary>
        /// True only while the Joint tab's camera box is actually on screen. The
        /// colour pipeline (frame copy, clone, overlay draw, 1080p flip) is
        /// expensive and used to run on the UI thread through the Kinect
        /// callbacks, so it is skipped when nothing is showing it.
        /// </summary>
        private bool IsCameraViewVisible()
        {
            return _cameraViewOnScreen;
        }

        /// <summary>True while the 3D view is on screen; the depth cloud is display-only.</summary>
        private bool IsDepthViewVisible()
        {
            return _depthViewOnScreen;
        }

        /// <summary>
        /// Refreshes the two cross-thread visibility flags. Called on the UI
        /// thread so the Kinect worker callbacks never touch a Control.
        /// </summary>
        private void UpdateViewVisibilityFlags()
        {
            _cameraViewOnScreen = _showCamera &&
                                  imageBox2 != null && imageBox2.Visible;
            _depthViewOnScreen = vizViewJoint != null && vizViewJoint.Visible;
        }

        private void DrawSkeleton(MainJoints s, FaceSnapshot face)
        {
            if (s == null)
                return;

            Image<Bgr, byte> image;
            lock (_imageLock)
            {
                if (_colorBase == null)
                    return;
                image = _colorBase.Clone();
            }

            Vector3[] joints = s.ToArray();
            bool[] drawable = s.ToDrawableArray();
            bool[] computed = s.ToComputedArray();
            Point[] points = new Point[joints.Length];
            for (int i = 0; i < joints.Length; i++)
                TryMap(joints[i], out points[i]);

            bool[] jointVisible = new bool[points.Length];
            Color[] jointColor = new Color[points.Length];

            DrawPartBone(image, points, drawable, computed, 0, 1, jointVisible, jointColor);
            DrawPartBone(image, points, drawable, computed, 1, 2, jointVisible, jointColor);
            DrawPartBone(image, points, drawable, computed, 0, 3, jointVisible, jointColor);
            DrawPartBone(image, points, drawable, computed, 0, 7, jointVisible, jointColor);
            DrawPartBone(image, points, drawable, computed, 0, 11, jointVisible, jointColor);
            DrawPartBone(image, points, drawable, computed, 3, 4, jointVisible, jointColor);
            DrawPartBone(image, points, drawable, computed, 4, 5, jointVisible, jointColor);
            DrawPartBone(image, points, drawable, computed, 5, 6, jointVisible, jointColor);
            DrawPartBone(image, points, drawable, computed, 6, 12, jointVisible, jointColor);
            DrawPartBone(image, points, drawable, computed, 6, 13, jointVisible, jointColor);
            DrawPartBone(image, points, drawable, computed, 7, 8, jointVisible, jointColor);
            DrawPartBone(image, points, drawable, computed, 8, 9, jointVisible, jointColor);
            DrawPartBone(image, points, drawable, computed, 9, 10, jointVisible, jointColor);
            DrawPartBone(image, points, drawable, computed, 10, 14, jointVisible, jointColor);
            DrawPartBone(image, points, drawable, computed, 10, 15, jointVisible, jointColor);

            for (int i = 0; i < points.Length; i++)
            {
                if (points[i].X < 0 || !drawable[i] || !IsSkeletonJointVisible(i))
                    continue;

                // Bone endpoints keep the bone colour; a standalone reference
                // dot keeps the colour of the part that owns the joint.
                Color color = jointVisible[i]
                    ? jointColor[i]
                    : _display.GetPartColor(SkeletonDisplayConfig.GetJointOwner(i));

                if (computed[i])
                {
                    // Completed joint: a thin hollow ring, so the operator can
                    // never mistake it for a measured dot.
                    image.Draw(new CircleF(points[i], 6f), new Bgr(DimColor(color, 0.75f)), 1);
                }
                else
                {
                    image.Draw(new CircleF(points[i], 7), new Bgr(color), 3);
                }
            }

            DrawFaceOverlay(image, face, points, drawable);

            _lastSkeletonPublishTick = Environment.TickCount;
            PublishImage(image, true);
        }

        // Face landmarks. The Face API supplies the nose and both eyes, so the
        // head is completed with a small landmark skeleton when the neck part
        // is visible. It is display-only and never affects the servo angles.
        private void DrawFaceOverlay(Image<Bgr, byte> image, FaceSnapshot face,
                                     Point[] bodyPoints, bool[] bodyValid)
        {
            if (!_display.IsPartVisible(SkeletonPart.Neck) || !IsPartInScope(SkeletonPart.Neck))
                return;
            if (!face.NoseValid && !face.EyeLValid && !face.EyeRValid && !face.EyeMidValid)
                return;

            Point eyeL = Point.Empty;
            Point eyeR = Point.Empty;
            Point nose = Point.Empty;
            bool eyeLOk = face.EyeLValid && TryMap(face.EyeL, out eyeL);
            bool eyeROk = face.EyeRValid && TryMap(face.EyeR, out eyeR);
            bool noseOk = face.NoseValid && TryMap(face.Nose, out nose);
            bool headOk = bodyValid[2] && bodyPoints[2].X >= 0;
            Point head = bodyPoints[2];

            Bgr color = new Bgr(_display.GetPartColor(SkeletonPart.Neck));

            if (headOk && eyeLOk)
                image.Draw(new LineSegment2D(head, eyeL), color, 2);
            if (headOk && eyeROk)
                image.Draw(new LineSegment2D(head, eyeR), color, 2);

            if (eyeLOk && eyeROk)
            {
                image.Draw(new LineSegment2D(eyeL, eyeR), color, 2);
                if (noseOk)
                {
                    Point eyeMid = new Point((eyeL.X + eyeR.X) / 2, (eyeL.Y + eyeR.Y) / 2);
                    image.Draw(new LineSegment2D(eyeMid, nose), color, 2);
                }
            }
            else if (headOk && noseOk)
            {
                image.Draw(new LineSegment2D(head, nose), color, 2);
            }

            if (eyeLOk)
                image.Draw(new CircleF(eyeL, 5f), color, 2);
            if (eyeROk)
                image.Draw(new CircleF(eyeR, 5f), color, 2);
            if (noseOk)
                image.Draw(new CircleF(nose, 5f), color, 2);
        }

        private void DrawPartBone(Image<Bgr, byte> image, Point[] points, bool[] drawable,
                                  bool[] computed, int a, int b,
                                  bool[] jointVisible, Color[] jointColor)
        {
            if (!drawable[a] || !drawable[b] || points[a].X < 0 || points[b].X < 0)
                return;
            // A link is drawn only when both of its joints pass the OR rule.
            if (!IsSkeletonJointVisible(a) || !IsSkeletonJointVisible(b))
                return;

            SkeletonPart part;
            if (!SkeletonDisplayConfig.TryGetBonePart(a, b, out part))
                return;

            Color color = _display.GetPartColor(part);
            if (computed[a] || computed[b])
            {
                // Completed bone: dashed and thinner than a measured one.
                DrawDashedBone(image, points[a], points[b], DimColor(color, 0.70f));
            }
            else
            {
                image.Draw(new LineSegment2D(points[a], points[b]), new Bgr(color), 4);
            }

            jointVisible[a] = true;
            jointVisible[b] = true;
            jointColor[a] = color;
            jointColor[b] = color;
        }

        /// <summary>
        /// Draws a bone as dashes. Emgu's Bgr has no alpha, so a completed bone
        /// is marked by its dash pattern and a darkened colour instead.
        /// </summary>
        private static void DrawDashedBone(Image<Bgr, byte> image, Point from, Point to,
                                           Color color)
        {
            float dx = to.X - from.X;
            float dy = to.Y - from.Y;
            float length = (float)Math.Sqrt(dx * dx + dy * dy);
            if (length < 1f)
                return;

            const float dash = 14f;
            const float gap = 9f;
            float step = dash + gap;
            for (float start = 0f; start < length; start += step)
            {
                float end = Math.Min(length, start + dash);
                Point a = new Point(
                    (int)(from.X + dx * (start / length)),
                    (int)(from.Y + dy * (start / length)));
                Point b = new Point(
                    (int)(from.X + dx * (end / length)),
                    (int)(from.Y + dy * (end / length)));
                image.Draw(new LineSegment2D(a, b), new Bgr(color), 2);
            }
        }

        private static Color DimColor(Color color, float scale)
        {
            return Color.FromArgb(
                (int)(color.R * scale),
                (int)(color.G * scale),
                (int)(color.B * scale));
        }

        /// <summary>
        /// Camera-overlay joint visibility. A reference joint always shows; any
        /// other joint shows when a part that links it is in scope (OR) and
        /// visible in the skeleton grid (OR).
        /// </summary>
        private bool IsSkeletonJointVisible(int index)
        {
            if (_display == null || !_display.ShowSkeleton)
                return false;
            if (_reference != null && _reference.IncludesBodyIndex(index))
                return true;

            SkeletonPart[] links = SkeletonDisplayConfig.GetJointParts(index);
            for (int i = 0; i < links.Length; i++)
            {
                if (_display.IsPartVisible(links[i]) && IsPartInScope(links[i]))
                    return true;
            }
            return false;
        }

        private bool TryMap(Vector3 position, out Point point)
        {
            point = new Point(-1, -1);
            KinectSensor sensor = _sensor;
            if (sensor == null)
                return false;
            CameraSpacePoint cameraPoint = new CameraSpacePoint { X = position.X, Y = position.Y, Z = position.Z };
            ColorSpacePoint colorPoint = sensor.CoordinateMapper.MapCameraPointToColorSpace(cameraPoint);
            if (float.IsNaN(colorPoint.X) || float.IsInfinity(colorPoint.X) ||
                float.IsNaN(colorPoint.Y) || float.IsInfinity(colorPoint.Y))
                return false;
            point = new Point((int)colorPoint.X, (int)colorPoint.Y);
            return point.X >= 0 && point.Y >= 0 && point.X < 1920 && point.Y < 1080;
        }

        /// <summary>
        /// Publishes an image to the camera box. When <paramref name="ownsSource"/>
        /// is true the source is disposed after the display copy is made. The
        /// previously displayed image is disposed on the UI thread.
        /// </summary>
        private void PublishImage(Image<Bgr, byte> source, bool ownsSource)
        {
            if (source == null)
                return;

            // Both the live colour reader and the placeholder camera publish
            // here, so the FPS badge works in both builds.
            CountColorFrame();
            long started = System.Diagnostics.Stopwatch.GetTimestamp();

            Image<Bgr, byte> display;
            if (_displayScale < 0.999f)
            {
                int width = Math.Max(1, (int)(source.Width * _displayScale));
                int height = Math.Max(1, (int)(source.Height * _displayScale));
                display = source.Resize(width, height, Emgu.CV.CvEnum.INTER.CV_INTER_LINEAR);
                if (ownsSource)
                    source.Dispose();
            }
            else
            {
                display = ownsSource ? source : source.Clone();
            }

            // The default unmirrors the 2D camera view. The skeleton and face
            // overlays are drawn into this same frame, so flipping here keeps
            // video and overlay aligned in both camera boxes and in both
            // builds. Flip 2d (Advanced) keeps the mirror, for a selfie view.
            if (!UiTheme.Flip2D)
            {
                Image<Bgr, byte> mirrored = display.Flip(Emgu.CV.CvEnum.FLIP.HORIZONTAL);
                display.Dispose();
                display = mirrored;
            }

            UiInvoke(delegate
            {
                Image<Bgr, byte> old = _currentDisplay;
                _currentDisplay = display;
                imageBox2.Image = display;
                if (imageBoxConfig != null)
                    imageBoxConfig.Image = display;
                if (old != null && !ReferenceEquals(old, display))
                {
                    try { old.Dispose(); }
                    catch (Exception) { }
                }
            });
        }

        private void UpdateDisplays(MainJoints s, FaceSnapshot face, bool reachable, float[] angles,
                                    ChannelState[] states)
        {
            SetTrackingStatus(BuildTrackingStatus(s));
            SetReachStatus(reachable ? "Reach: OK" : "Reach: target clamped");
            if (lblSerialStatus != null)
                lblSerialStatus.Text = _serial.Status;
            UpdateShoulderReadout(s, angles, states);
        }

        /// <summary>
        /// The Joint Tracking tab's integrated readout: every active part, its
        /// solved angles and the servo degree the remap would command, followed
        /// by the calibration state and the measured body values. A held channel
        /// shows a dash instead of a stale number.
        /// </summary>
        private void UpdateShoulderReadout(MainJoints s, float[] angles, ChannelState[] states)
        {
            if (_readoutTable == null && lblShoulderReadout == null)
                return;

            List<ReadoutRow> rows = new List<ReadoutRow>();
            rows.Add(ReadoutRow.Title("INTEGRATED RIG   channels 0-18"));

            if (_profile.Includes(DemoJoint.Neck))
                AppendPartRows(rows, "NECK",
                    new int[]
                    {
                        (int)ServoIndex.NeckYaw, (int)ServoIndex.NeckLowerRight,
                        (int)ServoIndex.NeckLowerLeft, (int)ServoIndex.NeckUpperRight,
                        (int)ServoIndex.NeckUpperLeft
                    },
                    new string[] { "Y", "LR", "LL", "UR", "UL" },
                    angles, states);

            if (_profile.Includes(DemoJoint.RightShoulder))
                AppendPartRows(rows, "R SHOULDER",
                    new int[]
                    {
                        (int)ServoIndex.RShoulderPitch, (int)ServoIndex.RShoulderYaw,
                        (int)ServoIndex.RShoulderRoll
                    },
                    new string[] { "P", "Y", "R" }, angles, states);

            if (_profile.Includes(DemoJoint.LeftShoulder))
                AppendPartRows(rows, "L SHOULDER",
                    new int[]
                    {
                        (int)ServoIndex.LShoulderPitch, (int)ServoIndex.LShoulderYaw,
                        (int)ServoIndex.LShoulderRoll
                    },
                    new string[] { "P", "Y", "R" }, angles, states);

            if (_profile.Includes(DemoJoint.RightElbow))
                AppendPartRows(rows, "R ELBOW",
                    new int[] { (int)ServoIndex.RElbowPitch, (int)ServoIndex.RElbowRoll },
                    new string[] { "P", "R" }, angles, states);

            if (_profile.Includes(DemoJoint.LeftElbow))
                AppendPartRows(rows, "L ELBOW",
                    new int[] { (int)ServoIndex.LElbowPitch, (int)ServoIndex.LElbowRoll },
                    new string[] { "P", "R" }, angles, states);

            if (_profile.Includes(DemoJoint.RightWrist))
                AppendPartRows(rows, "R WRIST",
                    new int[] { (int)ServoIndex.RWristPitch, (int)ServoIndex.RWristYaw },
                    new string[] { "P", "Y" }, angles, states);

            if (_profile.Includes(DemoJoint.LeftWrist))
                AppendPartRows(rows, "L WRIST",
                    new int[] { (int)ServoIndex.LWristPitch, (int)ServoIndex.LWristYaw },
                    new string[] { "P", "Y" }, angles, states);

            rows.Add(ReadoutRow.Section("CALIBRATION"));
            rows.Add(ReadoutRow.Note(_ik.CalibrationSummary));
            rows.Add(ReadoutRow.Section("BODY VALUES (camera space, metres)"));
            rows.Add(ReadoutRow.BodyHeader());

            AppendBodyRow(rows, "SpineShoulder", s.SpineShoulder, s.SpineValid);
            AppendBodyRow(rows, "SpineMid", s.SpineMid, s.SpineMidValid);
            if (_profile.Includes(DemoJoint.LeftShoulder))
            {
                AppendBodyRow(rows, "ShoulderL", s.ShoulderL, s.ShoulderLValid);
                AppendBodyRow(rows, "ElbowL", s.ElbowL, s.ElbowLValid);
                AppendBodyRow(rows, "WristL", s.WristL, s.WristLValid);
            }
            if (_profile.Includes(DemoJoint.RightShoulder))
            {
                AppendBodyRow(rows, "ShoulderR", s.ShoulderR, s.ShoulderRValid);
                AppendBodyRow(rows, "ElbowR", s.ElbowR, s.ElbowRValid);
                AppendBodyRow(rows, "WristR", s.WristR, s.WristRValid);
            }

            if (_readoutTable != null)
                _readoutTable.SetRows(rows);
            else if (lblShoulderReadout != null)
                lblShoulderReadout.Text = "Readout table unavailable";
        }

        private static void AppendPartRows(List<ReadoutRow> rows, string label,
                                           int[] channels, string[] dofs,
                                           float[] angles, ChannelState[] states)
        {
            rows.Add(ReadoutRow.PartHeader(label, dofs));

            string[] joint = new string[channels.Length];
            string[] servo = new string[channels.Length];
            for (int i = 0; i < channels.Length; i++)
            {
                int channel = channels[i];
                bool solved = angles != null && channel < angles.Length &&
                              states != null && channel < states.Length &&
                              states[channel] == ChannelState.Solved;
                float angle = angles != null && channel < angles.Length ? angles[channel] : 0f;

                joint[i] = solved
                    ? ((int)Math.Round(angle)).ToString(CultureInfo.InvariantCulture)
                    : "--";
                servo[i] = solved
                    ? ((int)Math.Round(RobotConfig.ToServo(RobotConfig.Servos[channel], angle)))
                        .ToString(CultureInfo.InvariantCulture)
                    : "--";
            }

            rows.Add(ReadoutRow.PartValues(ReadoutRowKind.Joint, joint));
            rows.Add(ReadoutRow.PartValues(ReadoutRowKind.Servo, servo));
        }

        private static void AppendBodyRow(List<ReadoutRow> rows, string label,
                                          Vector3 point, bool valid)
        {
            if (!valid)
            {
                rows.Add(ReadoutRow.Body(label, "--", "--", "--"));
                return;
            }

            rows.Add(ReadoutRow.Body(label,
                point.X.ToString("+0.000;-0.000;0.000", CultureInfo.InvariantCulture),
                point.Y.ToString("+0.000;-0.000;0.000", CultureInfo.InvariantCulture),
                point.Z.ToString("+0.000;-0.000;0.000", CultureInfo.InvariantCulture)));
        }

        private static string Fmt(float value)
        {
            return value.ToString("+0.0;-0.0;0.0", CultureInfo.InvariantCulture);
        }

#if DEMO_PLACEHOLDER
        /// <summary>One arm of a pose file, in the same p/y/r/ep/er/wp/wy order.</summary>
        private static string FkArm(float[] angles)
        {
            return "p " + Fk(angles[0]) +
                   "  y " + Fk(angles[1]) +
                   "  r " + Fk(angles[2]) +
                   "  ep " + Fk(angles[3]) +
                   "  er " + Fk(angles[4]) +
                   "  wp " + Fk(angles[5]) +
                   "  wy " + Fk(angles[6]);
        }

        private static string Fk(float value)
        {
            return value.ToString("+0.0;-0.0;0.0", CultureInfo.InvariantCulture);
        }
#endif

        private string BuildTrackingStatus(MainJoints s)
        {
            StringBuilder sb = new StringBuilder();
            sb.Append("Tracking: body ").Append(_lockedBodyId)
              .Append(" | drawn ").Append(s.DrawnCount).Append("/16");
            if (s.Partial)
                sb.Append(" | estimated ").Append(s.DrawnCount - s.MeasuredCount)
                  .Append(" (").Append(s.CoverageText).Append(')');

            // Sensor quality beside the coverage, so "the arm stopped" can be told
            // apart from "the operator stepped out of range" without a log.
            if (s.RangeMetres > 0.01f)
                sb.Append(" | ").Append(s.RangeMetres.ToString("0.0", CultureInfo.InvariantCulture)).Append(" m");
            if (s.RangeMetres > MainJoints.BodyRangeMetres)
                sb.Append(" out of range");
            if (s.Clipped)
                sb.Append(" clipped");
            if (s.SpikeCount > 0)
                sb.Append(" | spikes ").Append(s.SpikeCount);

            if (_profile.Includes(DemoJoint.Neck))
            {
                // The neck is face-driven, exactly like the standalone build: it
                // follows a valid face orientation and holds when the face drops.
                string source = s.FaceOrientationValid && s.FaceConfidence > 0.15f
                    ? "FACE"
                    : "HOLD";
                sb.Append(" | Neck ").Append(source);
            }

            bool leftActive = _profile.Includes(DemoJoint.LeftShoulder) ||
                              _profile.Includes(DemoJoint.LeftElbow) ||
                              _profile.Includes(DemoJoint.LeftWrist);
            bool rightActive = _profile.Includes(DemoJoint.RightShoulder) ||
                               _profile.Includes(DemoJoint.RightElbow) ||
                               _profile.Includes(DemoJoint.RightWrist);
            if (leftActive)
                sb.Append(" | L ").Append(s.LeftArmValid ? "OK" : "HOLD");
            if (rightActive)
                sb.Append(" | R ").Append(s.RightArmValid ? "OK" : "HOLD");

            // The side is only confirmed once an open palm has latched the thumb
            // side. Until then the arm draws, but the operator is told which one.
            if (s.WristSeedL && !s.HandSideL)
                sb.Append(" | L palm ?");
            if (s.WristSeedR && !s.HandSideR)
                sb.Append(" | R palm ?");

            if (s.HeadRollValid)
            {
                sb.Append(" | Face ")
                  .Append((int)Math.Round(s.FaceConfidence * 100f))
                  .Append('%');
            }

            return sb.ToString();
        }

        private string BuildScopeAnglesText()
        {
            StringBuilder sb = new StringBuilder();
            if (_profile.Includes(DemoJoint.Neck))
                AppendAngles(sb, "Neck",
                             (int)ServoIndex.NeckYaw, (int)ServoIndex.NeckLowerRight,
                             (int)ServoIndex.NeckLowerLeft, (int)ServoIndex.NeckUpperRight,
                             (int)ServoIndex.NeckUpperLeft);
            // Physical-layout order: right arm 5-7 / 11-12 / 15-16, left arm
            // 8-10 / 13-14 / 17-18.
            if (_profile.Includes(DemoJoint.RightShoulder))
                AppendAngles(sb, "R Shoulder", 5, 6, 7);
            if (_profile.Includes(DemoJoint.LeftShoulder))
                AppendAngles(sb, "L Shoulder", 8, 9, 10);
            if (_profile.Includes(DemoJoint.RightElbow))
                AppendAngles(sb, "R Elbow", 11, 12);
            if (_profile.Includes(DemoJoint.LeftElbow))
                AppendAngles(sb, "L Elbow", 13, 14);
            if (_profile.Includes(DemoJoint.RightWrist))
                AppendAngles(sb, "R Wrist", 15, 16);
            if (_profile.Includes(DemoJoint.LeftWrist))
                AppendAngles(sb, "L Wrist", 17, 18);
            return sb.ToString();
        }

        /// <summary>
        /// How much joint travel the active scope can express: the sum of the
        /// per-joint remap spans, which is the number an operator needs before
        /// narrowing one.
        /// </summary>
        private string DescribeRemapSpan()
        {
            if (_profile == null)
                return "-";

            float total = 0f;
            for (int i = 0; i < _profile.ActiveServoIndices.Length; i++)
            {
                ServoConfig c = RobotConfig.Servos[_profile.ActiveServoIndices[i]];
                total += Math.Abs(c.RemapMax - c.RemapMin);
            }
            return total.ToString("0", CultureInfo.InvariantCulture) + " deg";
        }

        private string BuildIkDebugText(MainJoints tracked)
        {
            StringBuilder sb = new StringBuilder();
            sb.AppendFormat("IK {0}  |  remap {1}  |  scope {2}\n",
                _ik.IsCalibrated ? "ready" : "waiting",
                DescribeRemapSpan(),
                _profile.DisplayName);

            sb.AppendFormat("calib {0} ({1})  |  pose {2}  |  track {3}\n",
                tracked.CalibrationReady ? "ready" : "blocked",
                tracked.CalibrationExact ? "exact" : "inferred",
                tracked.IsCalibrationPose(_profile) ? "yes" : "no",
                tracked.TrackingReport);

            sb.AppendFormat("elbow L {0:0.0}°  R {1:0.0}°",
                ElbowBendDeg(tracked.ShoulderL, tracked.ElbowL, tracked.WristL),
                ElbowBendDeg(tracked.ShoulderR, tracked.ElbowR, tracked.WristR));

            return sb.ToString();
        }

        private static float ElbowBendDeg(Vector3 shoulder, Vector3 elbow, Vector3 wrist)
        {
            Vector3 upper = elbow - shoulder;
            Vector3 fore = wrist - elbow;
            float length = upper.Length() * fore.Length();
            if (length < 1e-6f)
                return 0f;

            float dot = Vector3.Dot(upper, fore) / length;
            dot = Math.Max(-1f, Math.Min(1f, dot));
            return (float)(Math.Acos(dot) * 180.0 / Math.PI);
        }

        private void AppendAngles(StringBuilder sb, string name, params int[] indices)
        {
            sb.Append(name).Append(": ");
            for (int i = 0; i < indices.Length; i++)
            {
                if (i > 0)
                    sb.Append("  ");
                ServoConfig c = RobotConfig.Servos[indices[i]];
                sb.Append(DofName(c)).Append('=')
                  .Append(FormatAngle(indices[i]));
            }
            sb.AppendLine();
        }

        /// <summary>
        /// One angle as every surface shows it: the number only when the solver
        /// produced it from this frame's measured joints, a dash when the channel
        /// holds a value because its essential joints were not visible.
        /// </summary>
        private string FormatAngle(int index)
        {
            if (_solvedChannels == null || index < 0 || index >= _solvedChannels.Length ||
                !_solvedChannels[index] ||
                float.IsNaN(_angles[index]) || float.IsInfinity(_angles[index]))
                return "-";

            return ((int)Math.Round(_angles[index])).ToString(CultureInfo.InvariantCulture);
        }

        internal static string DofName(ServoConfig config)
        {
            string name = config.Name ?? "";
            int space = name.LastIndexOf(' ');
            return space >= 0 && space + 1 < name.Length
                ? name.Substring(space + 1)
                : name;
        }

        private void SetCalibrationStatus(string text)
        {
            lblCalibrationStatus.Text = text;
            lblCalibrationStatus2.Text = text;
            Color color = ReadsAsHold(text) ? Amber : Mint;
            lblCalibrationStatus.ForeColor = color;
            lblCalibrationStatus2.ForeColor = color;
        }

        private void SetTrackingStatus(string text)
        {
            lblTrackingStatus.Text = text;
            lblTrackingStatus2.Text = text;
            Color color = ReadsAsHold(text) ? Amber : Mint;
            lblTrackingStatus.ForeColor = color;
            lblTrackingStatus2.ForeColor = color;
        }

        private void SetReachStatus(string text)
        {
            lblReachStatus.Text = text;
            lblReachStatus2.Text = text;
            Color color = text.IndexOf("OK", StringComparison.OrdinalIgnoreCase) >= 0 ? Mint : Coral;
            lblReachStatus.ForeColor = color;
            lblReachStatus2.ForeColor = color;
        }

        private static bool ReadsAsHold(string text)
        {
            if (string.IsNullOrEmpty(text))
                return true;
            return text.IndexOf("hold", StringComparison.OrdinalIgnoreCase) >= 0 ||
                   text.IndexOf("waiting", StringComparison.OrdinalIgnoreCase) >= 0 ||
                   text.IndexOf("no body", StringComparison.OrdinalIgnoreCase) >= 0 ||
                   text.IndexOf("not tracked", StringComparison.OrdinalIgnoreCase) >= 0;
        }

        private void SendTimer_Tick(object sender, EventArgs e)
        {
            // 40 ms is fast enough that the camera/depth worker callbacks stop
            // doing display work as soon as the operator leaves the Joint tab.
            UpdateViewVisibilityFlags();

            // A link that dies on the writer thread must reach the history, not
            // only the status label: the terminal is the audit trail.
            EchoSerialFailure();
            CheckSerialDevicePresent();
            SyncMcuState();

            // The equation guard runs before the link check: a trip parks the arm
            // and reports even with no port open, and the resume has to clear the
            // flag whether or not a frame follows this tick.
            if (ApplyEquationGuard())
                return;

            // The operator walking away is a safety event, not a sentence in the
            // status line only: the history keeps the evidence.
            TrackPresenceTransition();

            // A release is a stop, not a disconnect. The handshake below would
            // re-arm the board and stream angles again, which would undo the park
            // the operator asked for; only Ready or a fresh output enable clears it.
            if (_released)
                return;

            if (!_serial.IsOpen || !_serial.IsArmed)
                return;

            // A banner that repeats means the board restarted: every setting it
            // had is gone, so the handshake runs again instead of streaming
            // angles at a board that is not armed.
            if (_serial.BootCount != _lastBootsSeen)
            {
                _lastBootsSeen = _serial.BootCount;
                _configSentThisSession = false;
                _handshakeRepeats = 0;
            }

            // A freshly flashed board boots with the full 0..180 travel and only
            // learns each joint's soft limits from the config packet. Push the
            // live config once per connection, before the first angle frame; the
            // send queue is FIFO, so the limits always land first.
            if (!_configSentThisSession)
            {
                foreach (ServoOutputGuard guard in _outputGuards) guard.Reset();
                _serial.EnqueueConfig(RobotConfig.Servos);
                // The park profile the launch pose runs on. FIFO, so it lands
                // after the limits and before the neutral it shapes.
                SendServoSafety();
                // The launch pose, once per connection: the board ramps every
                // masked channel to its neutral at that channel's own speed and
                // acceleration, and holds it until the first angle frame for the
                // channel arrives. This is also what arms the board - it attaches
                // the servos here and nowhere else.
                _serial.EnqueueNeutral(RobotConfig.Servos, _profile);
                // A freeze that was set before the port opened must win over the
                // launch pose the handshake just sent.
                if (_frozen)
                    _serial.EnqueueLock(true);
                _configSentThisSession = true;
                _handshakeRepeats = 0;
                _handshakeAt = DateTime.UtcNow;
            }
            else if (!_serial.BoardArmed && _handshakeRepeats < 6 &&
                     (!_outputEnabled || _serial.BoardProtocol >= 2) &&
                     DateTime.UtcNow >= _handshakeAt.AddMilliseconds(500))
            {
                // Keep asking until the board confirms. Harmless when the first
                // attempt landed: a repeat re-applies the soft travel and the
                // identical neutral target. Capped, so a board that never answers
                // keeps working but is not fed frames forever. A protocol 2 board
                // ignores angle frames until it is armed, so retrying with output
                // on cannot move anything; an older sketch has no such gate, which
                // is why it is only retried while output is off.
                _serial.EnqueueConfig(RobotConfig.Servos);
                SendServoSafety();
                _serial.EnqueueNeutral(RobotConfig.Servos, _profile);
                _handshakeRepeats++;
                _handshakeAt = DateTime.UtcNow;
            }

            // A current board ignores angle frames until it has confirmed the
            // handshake. An older sketch has no handshake to confirm, so it is fed
            // exactly as before. Nothing is sent before the solver has produced a
            // pose either: the fallback angles describe no pose the operator has
            // seen, and sending them would drive the whole arm off its neutral.
            bool ready = _serial.BoardArmed || _serial.BoardProtocol < 2;
            if (_outputEnabled && ready && _outputPoseReady)
            {
                float[] targets;
                lock (_ikLock)
                    targets = BuildOutputAngles();
                _serial.EnqueueAngles(targets, ++_sequence, _profile);
            }
        }

        private static float ClampCommand(int channel, float value)
        {
            ServoConfig c = RobotConfig.Servos[channel];
            float low = Math.Max(0f, Math.Min(c.ServoMin, c.ServoMax));
            float high = Math.Min(180f, Math.Max(c.ServoMin, c.ServoMax));
            value = Math.Max(low, Math.Min(high, value));
#if DEMO_PLACEHOLDER
            value = PlaceholderSafety.ClampServo(c, value);
#endif
            return value;
        }

        private float[] BuildOutputAngles()
        {
            return BuildOutputAngles(true);
        }

        private float[] BuildOutputAngles(bool applyDeadband)
        {
            int count = RobotConfig.ServoCount;
            float[] raw = new float[count];
            float[] extra = new float[count];
            // Which channels must park this frame, per part and per presence.
            bool[] neutral = BuildAutoNeutralMask();

            // Remap every channel first. Saturation compares these raw servo
            // degrees, not the joint angle that produced them.
            for (int i = 0; i < count; i++)
                raw[i] = RobotConfig.RemapOnly(RobotConfig.Servos[i], _outputAngles[i]);

            // Saturation is a post-remap operation. It only runs when the source
            // is solved this frame and its two configured vectors point the same
            // way. Anti-parallel and non-parallel poses pass through untouched.
            for (int i = 0; i < count; i++)
            {
                ServoConfig c = RobotConfig.Servos[i];
                if (!c.SatEnabled || _profile == null || !_profile.Sends(i))
                    continue;
                if (!RobotConfig.IsValidSatSource(i))
                    continue;
                if (_channelStates == null || _channelStates[i] != ChannelState.Solved)
                    continue;
                if (!SaturationVectorsParallel(c))
                    continue;

                float low = Math.Max(0f, Math.Min(c.SatMin, c.SatMax));
                float high = Math.Min(180f, Math.Max(c.SatMin, c.SatMax));
                if (low > high)
                    continue;

                float saturated = raw[i];
                if (saturated < low)
                    saturated = low;
                if (saturated > high)
                    saturated = high;

                float excess = raw[i] - saturated;
                raw[i] = saturated;

                int target = c.SatTarget;
                if (target < 0 || target >= count || target == i)
                    continue;
                if (!_profile.Sends(target))
                    continue;

                // The excess is already in servo degrees from the source remap.
                // Add it directly to the target's after-remap value; the target
                // soft clamp below is the only later stage. A shoulder-roll target
                // at the parallel release is 0 before the remap, so its remap
                // midpoint is the baseline this excess is added to.
                extra[target] += excess;
            }

            float[] output = new float[count];
            for (int i = 0; i < count; i++)
            {
                ServoConfig c = RobotConfig.Servos[i];

                // Auto safe neutral wins over every stage above: the number this
                // channel would otherwise send is not a pose anyone is holding, so
                // it parks on the configured Servo neutral angle instead. The
                // deadband is forgotten for the channel, so leaving neutral starts
                // clean instead of holding the value from before the park.
                if (neutral[i])
                {
                    float parked = RobotConfig.NeutralServo(c);
#if DEMO_PLACEHOLDER
                    parked = PlaceholderSafety.ClampServo(c, parked);
#endif
                    _hasCommanded[i] = false;
                    output[i] = parked;
                    continue;
                }

                float target = raw[i] + extra[i];
                float low = Math.Min(c.ServoMin, c.ServoMax);
                float high = Math.Max(c.ServoMin, c.ServoMax);
                target = Math.Max(Math.Max(0f, low), Math.Min(Math.Min(180f, high), target));
#if DEMO_PLACEHOLDER
                // Last line of defence: whatever the solver produced, the
                // placeholder never commands outside its slow park window.
                target = PlaceholderSafety.ClampServo(c, target);
#endif

                // Deadband against the last *command*, not the previous frame:
                // slow drift still accumulates and is followed, but per-frame
                // jitter smaller than the deadband is ignored.
                if (applyDeadband && c.DeadbandDeg > 0f && _hasCommanded[i] &&
                    Math.Abs(target - _lastCommanded[i]) < c.DeadbandDeg)
                {
                    target = _lastCommanded[i];
                }
                else if (applyDeadband)
                {
                    _lastCommanded[i] = target;
                    _hasCommanded[i] = true;
                }

                output[i] = target;
            }

            int now = Environment.TickCount;
            foreach (int i in _profile.ActiveServoIndices)
            {
                float safe = _outputGuards[i].Step(now, SolveFreshnessMs, _neutralHoldMs,
                    RobotConfig.NeutralServo(RobotConfig.Servos[i]), _frozen, neutral[i], output[i]);
                output[i] = ClampCommand(i, safe);
            }
            return output;
        }

        /// <summary>
        /// True only when the configured source and target vectors point in the
        /// same direction. Anti-parallel (folded elbow) and non-parallel (bent
        /// elbow) both fail, as does a missing or degenerate joint.
        /// </summary>
        private bool SaturationVectorsParallel(ServoConfig c)
        {
            MainJoints s = _smoothedSnapshot;
            if (s == null)
                return false;

            Vector3 sourceTail, sourceHead, targetTail, targetHead;
            if (!TryJointPosition(s, c.SourceTailJoint, out sourceTail) ||
                !TryJointPosition(s, c.SourceHeadJoint, out sourceHead) ||
                !TryJointPosition(s, c.TargetTailJoint, out targetTail) ||
                !TryJointPosition(s, c.TargetHeadJoint, out targetHead))
                return false;

            Vector3 source = sourceHead - sourceTail;
            Vector3 target = targetHead - targetTail;
            float epsilon = MathParameters.NormalizeEpsilonSquared;
            if (source.LengthSquared() < epsilon || target.LengthSquared() < epsilon)
                return false;

            source = Vector3.Normalize(source);
            target = Vector3.Normalize(target);
            float tolerance = (float)Math.Cos(
                MathParameters.SaturationParallelToleranceDeg * Math.PI / 180.0);
            return Vector3.Dot(source, target) >= tolerance;
        }

        private static bool TryJointPosition(MainJoints s, ReferenceJoint joint, out Vector3 position)
        {
            position = Vector3.Zero;
            if (s == null)
                return false;

            switch (joint)
            {
                case ReferenceJoint.SpineShoulder:
                    position = s.SpineShoulder; return s.SpineValid;
                case ReferenceJoint.SpineMid:
                    position = s.SpineMid; return s.SpineMidValid;
                case ReferenceJoint.Neck:
                    position = s.Neck; return s.NeckValid;
                case ReferenceJoint.Head:
                    position = s.Head; return s.HeadValid;
                case ReferenceJoint.ShoulderLeft:
                    position = s.ShoulderL; return s.ShoulderLValid;
                case ReferenceJoint.ElbowLeft:
                    position = s.ElbowL; return s.ElbowLValid;
                case ReferenceJoint.WristLeft:
                    position = s.WristL; return s.WristLValid;
                case ReferenceJoint.HandLeft:
                    position = s.HandL; return s.HandLValid;
                case ReferenceJoint.ShoulderRight:
                    position = s.ShoulderR; return s.ShoulderRValid;
                case ReferenceJoint.ElbowRight:
                    position = s.ElbowR; return s.ElbowRValid;
                case ReferenceJoint.WristRight:
                    position = s.WristR; return s.WristRValid;
                case ReferenceJoint.HandRight:
                    position = s.HandR; return s.HandRValid;
                case ReferenceJoint.HandTipLeft:
                    position = s.HandTipL; return s.HandTipLValid;
                case ReferenceJoint.ThumbLeft:
                    position = s.ThumbL; return s.ThumbLValid;
                case ReferenceJoint.HandTipRight:
                    position = s.HandTipR; return s.HandTipRValid;
                case ReferenceJoint.ThumbRight:
                    position = s.ThumbR; return s.ThumbRValid;
                default:
                    return false;
            }
        }

        /// <summary>
        /// Clears the deadband state so the next frame is sent as-is. Called when
        /// output is enabled or the target set changes, where holding a stale
        /// value would be wrong.
        /// </summary>
        private string _lastSerialStatus;
        private int _lastSerialDeviceCheck;

        /// <summary>
        /// Once a second, ask Windows whether the port we are writing to still
        /// exists. A USB-serial adapter can drop off the bus (cable, connector, or
        /// a 5 V rail sagging under servo current) and every write then fails with
        /// a timeout that looks like a firmware fault; this separates the two.
        /// </summary>
        private void CheckSerialDevicePresent()
        {
            if (!_serial.IsOpen)
                return;

            int now = Environment.TickCount;
            if (unchecked(now - _lastSerialDeviceCheck) < 1000)
                return;
            _lastSerialDeviceCheck = now;

            string port = _serial.PortName;
            if (string.IsNullOrEmpty(port))
                return;

            bool present = false;
            string[] names = System.IO.Ports.SerialPort.GetPortNames();
            for (int i = 0; i < names.Length; i++)
            {
                if (string.Equals(names[i], port, StringComparison.OrdinalIgnoreCase))
                {
                    present = true;
                    break;
                }
            }

            if (!present)
                _serial.ReportDeviceRemoved();
        }

        private void EchoSerialFailure()
        {
            string status = _serial.Status;
            if (string.Equals(status, _lastSerialStatus, StringComparison.Ordinal))
                return;
            _lastSerialStatus = status;
            if (status != null &&
                (status.StartsWith("Link lost", StringComparison.Ordinal) ||
                 status.StartsWith("Connect failed", StringComparison.Ordinal)))
            {
                NotifyOperator("serial " + status);
            }
        }

        private void ResetOutputFilter()
        {
            foreach (ServoOutputGuard guard in _outputGuards) guard.Reset();
            for (int i = 0; i < _hasCommanded.Length; i++)
                _hasCommanded[i] = false;
        }

        /// <summary>
        /// True while a body is in front of the sensor. This is the same snapshot the
        /// tracking line reads, so the status text and the neutral rule cannot
        /// disagree; the Neutral buffer on the Kinect Config tab already holds a
        /// dropped body for its window before this reads as an empty room.
        /// </summary>
        private bool PresenceTracked
        {
            get { return _latestSnapshot != null; }
        }

        /// <summary>
        /// One flag per channel: this frame must command the Servo neutral angle
        /// instead of a solved one. Everything is neutral when nobody is tracked or
        /// the operator-level latch is set; otherwise only the parts whose own maths
        /// produced nothing for the whole Neutral buffer.
        /// </summary>
        private bool[] BuildAutoNeutralMask()
        {
            int count = RobotConfig.ServoCount;
            bool[] mask = new bool[count];

            if (_autoNeutral || !PresenceTracked)
            {
                for (int i = 0; i < mask.Length; i++)
                    mask[i] = true;
                return mask;
            }

            DemoJoint[] parts = DemoParts.SelectableJoints;
            for (int p = 0; p < parts.Length && p < _partAutoNeutral.Length; p++)
            {
                if (!_partAutoNeutral[p])
                    continue;
                int[] channels = DemoParts.ServoIndicesFor(parts[p]);
                for (int i = 0; i < channels.Length; i++)
                    mask[channels[i]] = true;
            }
            return mask;
        }

        /// <summary>
        /// Advances the per-part neutral latches from one solved frame. A part parks
        /// once any of its channels has reported Unobservable for the whole Neutral
        /// buffer - the joints that angle is built from were not measured, or the
        /// maths went undefined - and comes back on the first frame that part solves
        /// again. The window is time, not frames, so a sensor that skips a joint for
        /// a few frames during fast motion no longer parks the limb. An excluded part
        /// resets, so a scope change cannot leave a stale latch behind.
        /// </summary>
        private void UpdatePartAutoNeutral(ChannelState[] states)
        {
            int now = Environment.TickCount;
            int holdMs = _neutralHoldMs;
            DemoJoint[] parts = DemoParts.SelectableJoints;
            for (int p = 0; p < parts.Length && p < _partAutoNeutral.Length; p++)
            {
                // A part parks when its *motion* channels are unobservable, not
                // when a secondary channel is legitimately held. The elbow roll
                // holds on a straight arm and the shoulder roll releases on one;
                // treating those as "part lost" parked a working limb after the
                // Neutral buffer. The wrist pair solves together and the neck is
                // one mix, so their primary set is the pair / the yaw channel.
                int[] channels = EssentialChannels(parts[p]);
                bool unobservable = false;
                if (states != null)
                {
                    for (int i = 0; i < channels.Length; i++)
                    {
                        int channel = channels[i];
                        if (channel >= 0 && channel < states.Length &&
                            states[channel] == ChannelState.Unobservable)
                            unobservable = true;
                    }
                }

                if (!unobservable)
                {
                    _partUnobservableClock[p] = false;
                    _partUnobservableSince[p] = 0;
                    _partAutoNeutral[p] = false;
                    continue;
                }

                // First unobservable frame of a run: start the clock. A part that
                // already parked stays parked until it solves again, so restarting
                // the clock cannot hide a real loss.
                if (!_partUnobservableClock[p])
                {
                    _partUnobservableClock[p] = true;
                    _partUnobservableSince[p] = now;
                }

                if (unchecked(now - _partUnobservableSince[p]) >= holdMs)
                    _partAutoNeutral[p] = true;
            }
        }

        /// <summary>The channels that decide whether a part is still being solved.</summary>
        private static int[] EssentialChannels(DemoJoint part)
        {
            switch (part)
            {
                case DemoJoint.Neck:
                    return new int[] { (int)ServoIndex.NeckYaw };
                case DemoJoint.LeftShoulder:
                    return new int[]
                    {
                        (int)ServoIndex.LShoulderPitch, (int)ServoIndex.LShoulderYaw
                    };
                case DemoJoint.RightShoulder:
                    return new int[]
                    {
                        (int)ServoIndex.RShoulderPitch, (int)ServoIndex.RShoulderYaw
                    };
                case DemoJoint.LeftElbow:
                    return new int[] { (int)ServoIndex.LElbowPitch };
                case DemoJoint.RightElbow:
                    return new int[] { (int)ServoIndex.RElbowPitch };
                case DemoJoint.LeftWrist:
                    return new int[]
                    {
                        (int)ServoIndex.LWristPitch, (int)ServoIndex.LWristYaw
                    };
                case DemoJoint.RightWrist:
                    return new int[]
                    {
                        (int)ServoIndex.RWristPitch, (int)ServoIndex.RWristYaw
                    };
                default:
                    return new int[0];
            }
        }

        /// <summary>Forgets every per-part latch, on connect and on a scope change.</summary>
        private void ResetAutoNeutralParts()
        {
            for (int p = 0; p < _partAutoNeutral.Length; p++)
            {
                _partUnobservableClock[p] = false;
                _partUnobservableSince[p] = 0;
                _partAutoNeutral[p] = false;
            }
        }

        /// <summary>
        /// Echoes the one thing the cards cannot say: that the arm parked itself
        /// because the room emptied, and that it is following again. Only while output
        /// is on - with output off there is nothing to report.
        /// </summary>
        private void TrackPresenceTransition()
        {
            bool present = PresenceTracked;
            if (!_outputEnabled)
            {
                _presenceSeen = present;
                return;
            }
            if (present == _presenceSeen)
                return;

            _presenceSeen = present;
            NotifyOperator(present
                ? "auto neutral off - body tracked"
                : "auto neutral - no body");
        }

        private void btnRefreshPorts_Click(object sender, EventArgs e)
        {
            RefreshPorts();
        }

        private void btnConnect_Click(object sender, EventArgs e)
        {
            ConnectSerial(cmbPort.Text);
        }

        private void btnDisconnect_Click(object sender, EventArgs e)
        {
            DisconnectSerial();
        }

        /// <summary>
        /// Opens the link and returns the same one-line state the terminal prints.
        /// Shared by the Connect button and `serial connect` so the two cannot drift.
        /// </summary>
        private string ConnectSerial(string portName)
        {
            if (string.IsNullOrWhiteSpace(portName))
                return "serial: no port selected";

            int baud;
            if (!int.TryParse(cmbBaud.Text, out baud))
                baud = RobotConfig.DefaultBaud;

            _serial.Connect(portName, baud);
            if (_serial.IsOpen)
            {
                ResetOutputFilter();
                _configSentThisSession = false;
                _handshakeRepeats = 0;
                _lastBootsSeen = 0;
                ApplyMcuIdentity(portName);
                // A link opens held, not following: the header button reads Ready and
                // nothing moves until the operator presses it. Echoed as the ordinary
                // output-off operator line, so the history shows why.
                if (chkOutput != null)
                    chkOutput.Checked = false;
                _outputEnabled = false;
            }
            lblSerialStatus.Text = _serial.Status;
            SyncMcuState();
            NotifyOperator("serial connect " + portName);
            return "serial: " + _serial.Describe();
        }

        /// <summary>
        /// Points the per-board pin table at the board that just connected, and
        /// remembers which board that is. The loaded profile may not describe it:
        /// then every pin is blanked and the grid asks for the loom, because the one
        /// thing that must never happen is guessing a pin.
        /// </summary>
        private void ApplyMcuIdentity(string port)
        {
            string name = port;
            if (_mcuPorts != null)
            {
                for (int i = 0; i < _mcuPorts.Length; i++)
                {
                    if (string.Equals(_mcuPorts[i].Port, port, StringComparison.OrdinalIgnoreCase))
                    {
                        name = _mcuPorts[i].ModelName;
                        break;
                    }
                }
            }

            AppStore.McuName = name;
            bool known = RobotConfig.SetActiveMcu(name);
            SyncServoGrid();
            StyleDataGridColumns();

            if (known)
                SetCalibrationStatus("MCU: " + name + " pin map loaded");
            else
                SetCalibrationStatus("MCU " + name + " is not in this profile - fill the Pin column, then Save config");
        }

        private string DisconnectSerial()
        {
            // Safe disconnect: park the mask on its neutral and release it before
            // the port goes. The sketch ramps to the neutral and detaches each
            // channel as it arrives, so this only has to get the frame out - it
            // never waits for the motion to finish.
            _serial.CloseSafely(1500);
            _configSentThisSession = false;
            _handshakeRepeats = 0;
            _lastBootsSeen = 0;
            _released = false;
            ResetAutoNeutralParts();
            lblSerialStatus.Text = _serial.Status;
            SyncMcuState();
            NotifyOperator("serial disconnect");
            return "serial: " + _serial.Describe();
        }

        private void chkOutput_CheckedChanged(object sender, EventArgs e)
        {
            // The checkbox is disabled without a link, but a programmatic set can
            // still reach this handler. Refuse it here too: output is never armed
            // against a port that is not open.
            if (chkOutput.Checked && !_serial.IsOpen)
            {
                chkOutput.Checked = false;
                if (lblSerialStatus != null)
                    lblSerialStatus.Text = _serial.Status + " | output off - connect the MCU first";
                return;
            }

            _outputEnabled = chkOutput.Checked;
            if (_outputEnabled)
            {
                ResetOutputFilter();
                // An explicit enable is the operator taking the arm back, so it
                // clears both latches: the auto-neutral hold and a stop's release
                // gate. Ready does the same, in the park-first order.
                _autoNeutral = false;
                _released = false;
                _presenceSeen = PresenceTracked;
            }
            // The header button is the same state seen from the button side.
            SyncMcuState();
        }

        /// <summary>
        /// Adds the neck-only zero beside Calibrate and E-STOP. It is created
        /// here rather than in the designer so the existing layout is untouched.
        /// </summary>
        private void CreateZeroNeckButton()
        {
            if (groupBoxOutput == null || _btnZeroNeck != null)
                return;

            // Four equal buttons in the top row. The old row ended at Apply
            // Servo Config; Zero Neck used to sit underneath it at x=320.
            btnCalibrate.Location = new Point(20, 84);
            btnCalibrate.Size = new Size(125, 32);
            btnEstop.Location = new Point(153, 84);
            btnEstop.Size = new Size(125, 32);
            btnApplyConfig.Location = new Point(286, 84);
            btnApplyConfig.Size = new Size(125, 32);
            btnApplyConfig.Font = new Font("Segoe UI", 9.0F);

            Button button = new Button();
            button.Name = "btnZeroNeck";
            button.Text = "Zero Neck";
            button.Location = new Point(419, 84);
            button.Size = new Size(125, 32);
            button.Margin = new Padding(2);
            button.FlatStyle = FlatStyle.Flat;
            button.Font = new Font("Segoe UI", 9.5F);
            button.BackColor = Color.FromArgb(45, 45, 48);
            button.ForeColor = Color.FromArgb(241, 241, 241);
            button.FlatAppearance.BorderColor = Color.FromArgb(63, 63, 70);
            button.UseVisualStyleBackColor = false;
            button.Click += btnZeroNeck_Click;
            groupBoxOutput.Controls.Add(button);
            button.BringToFront();
            _btnZeroNeck = button;
        }

        /// <summary>
        /// Replaces the plain readout label with the drawn table. The label is
        /// kept in the designer but hidden, so the existing layout is untouched.
        /// </summary>
        private void CreateReadoutTable()
        {
            if (groupBoxShoulderReadout == null || _readoutTable != null)
                return;

            _readoutTable = new ReadoutTable();
            _readoutTable.Dock = DockStyle.Fill;
            groupBoxShoulderReadout.Controls.Add(_readoutTable);
            _readoutTable.BringToFront();

            if (lblShoulderReadout != null)
                lblShoulderReadout.Visible = false;
        }

        /// <summary>
        /// Named calibration library, below Output &amp; Conditioning in the same
        /// left scroll. It stores the pose and every part's zero, so Apply does
        /// not ask for the pose again.
        /// </summary>
        private void CreateCalibrationLibrary()
        {
            if (servoLeftScroll == null || _groupCalibration != null)
                return;

            int top = groupBoxOutput != null ? groupBoxOutput.Bottom + 20 : 710;

            _groupCalibration = new GroupBox();
            _groupCalibration.Text = "Calibration Library";
            _groupCalibration.Location = new Point(20, top);
            _groupCalibration.Size = new Size(565, 240);
            _groupCalibration.Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right;
            _groupCalibration.BackColor = Color.FromArgb(45, 45, 48);
            _groupCalibration.ForeColor = Color.FromArgb(160, 160, 160);
            _groupCalibration.Font = new Font("Segoe UI", 9.5F, FontStyle.Bold);

            Label nameLabel = new Label();
            nameLabel.Text = "Calibration name";
            nameLabel.AutoSize = true;
            nameLabel.Location = new Point(20, 32);
            nameLabel.ForeColor = Color.FromArgb(241, 241, 241);
            nameLabel.Font = new Font("Segoe UI", 9.5F);
            _groupCalibration.Controls.Add(nameLabel);

            _txtCalibName = new TextBox();
            _txtCalibName.Location = new Point(165, 29);
            _txtCalibName.Size = new Size(175, 24);
            _txtCalibName.Font = new Font("Segoe UI", 9.5F);
            _groupCalibration.Controls.Add(_txtCalibName);

            Button saveAs = new Button();
            saveAs.Text = "Save As";
            saveAs.Location = new Point(350, 27);
            saveAs.Size = new Size(100, 28);
            StyleCalibrationButton(saveAs);
            saveAs.Click += btnCalibSaveAs_Click;
            _groupCalibration.Controls.Add(saveAs);

            _lstCalibFiles = new ListBox();
            _lstCalibFiles.Location = new Point(20, 68);
            _lstCalibFiles.Size = new Size(300, 130);
            _lstCalibFiles.IntegralHeight = false;
            _lstCalibFiles.Font = new Font("Consolas", 10F);
            _lstCalibFiles.BackColor = Color.FromArgb(30, 30, 30);
            _lstCalibFiles.ForeColor = Color.FromArgb(241, 241, 241);
            _lstCalibFiles.BorderStyle = BorderStyle.FixedSingle;
            _lstCalibFiles.SelectedIndexChanged += delegate
            {
                string selected = _lstCalibFiles.SelectedItem as string;
                if (!string.IsNullOrEmpty(selected))
                    _txtCalibName.Text = selected;
            };
            _groupCalibration.Controls.Add(_lstCalibFiles);

            Button apply = new Button();
            apply.Text = "Apply Selected";
            apply.Location = new Point(335, 68);
            apply.Size = new Size(180, 30);
            StyleCalibrationButton(apply);
            apply.Click += btnCalibApply_Click;
            _groupCalibration.Controls.Add(apply);

            Button delete = new Button();
            delete.Text = "Delete";
            delete.Location = new Point(335, 106);
            delete.Size = new Size(180, 30);
            StyleCalibrationButton(delete);
            delete.Click += btnCalibDelete_Click;
            _groupCalibration.Controls.Add(delete);

            _lblCalibStatus = new Label();
            _lblCalibStatus.Location = new Point(20, 205);
            _lblCalibStatus.Size = new Size(520, 22);
            _lblCalibStatus.Text = "No saved calibrations yet";
            _lblCalibStatus.ForeColor = Color.FromArgb(160, 200, 160);
            _lblCalibStatus.Font = new Font("Segoe UI", 9.5F);
            _groupCalibration.Controls.Add(_lblCalibStatus);

            servoLeftScroll.Controls.Add(_groupCalibration);
            servoLeftScroll.AutoScrollMinSize = new Size(0, top + 270);

            RefreshCalibrationList(null);
        }

        private static void StyleCalibrationButton(Button button)
        {
            button.FlatStyle = FlatStyle.Flat;
            button.Font = new Font("Segoe UI", 9.5F);
            button.BackColor = Color.FromArgb(45, 45, 48);
            button.ForeColor = Color.FromArgb(241, 241, 241);
            button.FlatAppearance.BorderColor = Color.FromArgb(63, 63, 70);
            button.UseVisualStyleBackColor = false;
        }

        private void RefreshCalibrationList(string select)
        {
            if (_lstCalibFiles == null)
                return;

            string[] names = CalibrationStore.ListNames();
            _lstCalibFiles.BeginUpdate();
            _lstCalibFiles.Items.Clear();
            for (int i = 0; i < names.Length; i++)
                _lstCalibFiles.Items.Add(names[i]);
            _lstCalibFiles.EndUpdate();

            if (!string.IsNullOrEmpty(select))
            {
                int index = _lstCalibFiles.Items.IndexOf(select);
                if (index >= 0)
                {
                    _lstCalibFiles.SelectedIndex = index;
                    _txtCalibName.Text = select;
                }
            }

            if (_lblCalibStatus != null)
            {
                _lblCalibStatus.Text = names.Length == 0
                    ? "No saved calibrations yet"
                    : names.Length + " saved calibration(s)";
            }
        }

        private void SetCalibrationLibraryStatus(string text)
        {
            if (_lblCalibStatus != null)
                _lblCalibStatus.Text = text;
        }

        private string SelectedCalibrationName()
        {
            string selected = _lstCalibFiles != null
                ? _lstCalibFiles.SelectedItem as string
                : null;
            if (!string.IsNullOrEmpty(selected))
                return selected;
            return _txtCalibName != null ? _txtCalibName.Text.Trim() : string.Empty;
        }

        private void btnCalibSaveAs_Click(object sender, EventArgs e)
        {
            string name = _txtCalibName.Text.Trim();
            if (name.Length == 0)
            {
                SetCalibrationLibraryStatus("Enter a calibration name first");
                return;
            }

            CalibrationRecord record;
            lock (_ikLock)
                record = _ik.CaptureCalibration();

            if (record == null)
            {
                SetCalibrationLibraryStatus("Calibrate first, then save");
                return;
            }

            record.Name = name;
            record.SavedAt = DateTime.Now.ToString("o");
            if (!CalibrationStore.Save(name, record))
            {
                SetCalibrationLibraryStatus("Could not save the calibration");
                return;
            }

            _activeCalibrationName = CalibrationStore.SanitizeName(name);
            AppStore.WriteSection("calibrationLast",
                new LastCalibrationRecord { Name = _activeCalibrationName });
            AppStore.WriteSection("calibrationLastRecord", record);
            RefreshCalibrationList(_activeCalibrationName);
            SetCalibrationLibraryStatus("Saved '" + name + "'");
            SetCalibrationStatus("Calibration: saved '" + name + "' | " +
                                 _ik.CalibrationSummary);
        }

        private void btnCalibApply_Click(object sender, EventArgs e)
        {
            string name = SelectedCalibrationName();
            if (name.Length == 0)
            {
                SetCalibrationLibraryStatus("Select a calibration first");
                return;
            }

            CalibrationRecord record = CalibrationStore.Load(name);
            if (record == null)
            {
                SetCalibrationLibraryStatus("Could not read '" + name + "'");
                return;
            }

            bool applied;
            lock (_ikLock)
                applied = _ik.RestoreCalibration(record);

            if (!applied)
            {
                SetCalibrationLibraryStatus("Calibration '" + name + "' is empty");
                return;
            }

            _activeCalibrationName = CalibrationStore.SanitizeName(name);
            AppStore.WriteSection("calibrationLast",
                new LastCalibrationRecord { Name = _activeCalibrationName });
            AppStore.WriteSection("calibrationLastRecord", record);
            RefreshCalibrationList(_activeCalibrationName);
            SetCalibrationLibraryStatus("Applied '" + name + "'");
            SetCalibrationStatus("Calibration: applied '" + name + "' | " +
                                 _ik.CalibrationSummary);
        }

        private void btnCalibDelete_Click(object sender, EventArgs e)
        {
            string name = SelectedCalibrationName();
            if (name.Length == 0)
            {
                SetCalibrationLibraryStatus("Select a calibration first");
                return;
            }

            DialogResult answer = MessageBox.Show(
                "Delete the saved calibration '" + name + "'?",
                "Calibration Library", MessageBoxButtons.YesNo, MessageBoxIcon.Question);
            if (answer != DialogResult.Yes)
                return;

            if (!CalibrationStore.Delete(name))
            {
                SetCalibrationLibraryStatus("Could not delete '" + name + "'");
                return;
            }

            if (string.Equals(CalibrationStore.SanitizeName(name),
                              _activeCalibrationName, StringComparison.OrdinalIgnoreCase))
            {
                _activeCalibrationName = string.Empty;
                AppStore.WriteSection("calibrationLast", new LastCalibrationRecord());
            }

            RefreshCalibrationList(null);
            SetCalibrationLibraryStatus("Deleted '" + name + "'");
        }

        /// <summary>
        /// Saves the current state as the restart fallback. A fresh calibration
        /// or neck zero clears the named selection, so the next launch restores
        /// this state instead of a stale named file.
        /// </summary>
        private void SaveActiveCalibrationState()
        {
            CalibrationRecord record;
            lock (_ikLock)
                record = _ik.CaptureCalibration();

            if (record == null)
                return;

            record.Name = _activeCalibrationName;
            record.SavedAt = DateTime.Now.ToString("o");
            AppStore.WriteSection("calibrationLastRecord", record);
        }

        private void ClearNamedCalibrationSelection()
        {
            _activeCalibrationName = string.Empty;
            AppStore.WriteSection("calibrationLast", new LastCalibrationRecord());
        }

        /// <summary>
        /// Startup restore: the last applied named calibration wins; otherwise
        /// the last auto-saved state is used. Missing files are ignored.
        /// </summary>
        private void RestoreLastCalibration()
        {
            string name = null;
            LastCalibrationRecord last =
                AppStore.ReadSection<LastCalibrationRecord>("calibrationLast");
            if (last != null && !string.IsNullOrEmpty(last.Name))
                name = last.Name;

            CalibrationRecord record = null;
            if (!string.IsNullOrEmpty(name))
                record = CalibrationStore.Load(name);

            if (record == null)
                record = AppStore.ReadSection<CalibrationRecord>("calibrationLastRecord");

            if (record == null)
            {
                RefreshCalibrationList(null);
                return;
            }

            bool applied;
            lock (_ikLock)
                applied = _ik.RestoreCalibration(record);

            if (applied)
            {
                _activeCalibrationName = string.IsNullOrEmpty(name)
                    ? string.Empty
                    : CalibrationStore.SanitizeName(name);
                SetCalibrationStatus("Calibration: restored " +
                    (string.IsNullOrEmpty(_activeCalibrationName)
                        ? "last state"
                        : "'" + name + "'") +
                    " | " + _ik.CalibrationSummary);
            }

            RefreshCalibrationList(name);
        }

        private void btnZeroNeck_Click(object sender, EventArgs e)
        {
            MainJoints pose = _latestSnapshot;
            if (pose == null || !pose.FaceOrientationValid)
            {
                SetCalibrationStatus("Neck zero: face the Kinect first");
                return;
            }

            bool zeroed;
            lock (_ikLock)
                zeroed = _ik.ZeroNeck(pose);

            if (zeroed)
            {
                SaveActiveCalibrationState();
                ClearNamedCalibrationSelection();
            }

            SetCalibrationStatus(zeroed
                ? "Neck zero: captured facing the Kinect | " + _ik.CalibrationSummary
                : "Neck zero: face the Kinect, then press Zero Neck");
        }

        private void btnCalibrate_Click(object sender, EventArgs e)
        {
            int now = Environment.TickCount;
            _lastCalibrationMessageTick = now;

            MainJoints pose = _latestSnapshot;
            bool live = pose != null && pose.CalibrationReady && pose.IsCalibrationPose(_profile);
            bool fromCache = false;

            if (!live)
            {
                // Accept an arms-forward pose seen in the last two seconds. This
                // covers the moment the operator reaches for the button.
                if (_lastTpose != null && _lastTpose.CalibrationReady &&
                    _lastTpose.IsCalibrationPose(_profile) &&
                    _lastTposeTick != 0 && now - _lastTposeTick <= 2000 &&
                    (_lastTposeBodyId == 0 || _lockedBodyId == 0 ||
                     _lastTposeBodyId == _lockedBodyId))
                {
                    pose = _lastTpose;
                    live = true;
                    fromCache = true;
                }
            }

            if (!live)
            {
                SetCalibrationStatus("Calibration: " + DescribeCalibrationBlock());
                return;
            }

            lock (_ikLock)
                _ik.Calibrate(pose);

            SaveActiveCalibrationState();
            ClearNamedCalibrationSelection();

            string note = fromCache
                ? string.Format(" (arms-forward pose {0:0.0}s ago)", (now - _lastTposeTick) / 1000f)
                : (pose.CalibrationExact ? "" : " (inferred joints)");
            SetCalibrationStatus("Calibration: " + DateTime.Now.ToString("HH:mm:ss") + note +
                                 " | " + _ik.CalibrationSummary);
        }

        /// <summary>
        /// One short reason for a refused calibration. The full per-joint state
        /// is on the 3D tab, because it does not fit on the status line.
        /// </summary>
        private string DescribeCalibrationBlock()
        {
            MainJoints s = _latestSnapshot;
            if (s == null)
                return "need a tracked body first";
            if (!s.CalibrationReady)
                return "joints missing - see the track line on 3D";

            return "both arms forward, level, straight - "
                 + DescribeArmForCalibration(s, true) + ", "
                 + DescribeArmForCalibration(s, false);
        }

        /// <summary>
        /// Which arms-forward test one arm fails, in the order the gate runs them:
        /// reach, elbow bend, droop, then pointing forward instead of out to the
        /// side. The thresholds are MainJoints' own, so this cannot drift from the
        /// gate. A pose that is sideways but level used to read "0 deg off level",
        /// which is why the sideways case is named.
        /// </summary>
        private static string DescribeArmForCalibration(MainJoints s, bool left)
        {
            string side = left ? "L" : "R";
            Vector3 shoulder = left ? s.ShoulderL : s.ShoulderR;
            Vector3 elbow = left ? s.ElbowL : s.ElbowR;
            Vector3 wrist = left ? s.WristL : s.WristR;

            Vector3 arm = wrist - shoulder;
            float armLength = arm.Length();
            if (armLength < 0.20f)
                return string.Format("{0} arm {1:0} cm", side, armLength * 100f);

            float bend = MainJoints.ElbowBendDeg(shoulder, elbow, wrist);
            if (bend > 30f)
                return string.Format("{0} bent {1:0} deg", side, bend);

            float drop = ArmDropDeg(shoulder, wrist);
            if (drop > MainJoints.MaxTposeDropDegrees)
                return string.Format("{0} droop {1:0} deg", side, drop);

            Vector3 lateral = s.ShoulderR - s.ShoulderL;
            lateral.Y = 0f;
            if (lateral.LengthSquared() <= 1e-6f)
                return side + " shoulder line";
            lateral = Vector3.Normalize(lateral);
            Vector3 forward = Vector3.Cross(lateral, new Vector3(0f, 1f, 0f));

            float sideways = Math.Abs(Vector3.Dot(arm, lateral));
            float ahead = Math.Abs(Vector3.Dot(arm, forward));
            if (ahead <= sideways * 1.20f)
            {
                float angle = (float)(Math.Atan2(sideways, ahead) * 180.0 / Math.PI);
                return string.Format("{0} {1:0} deg out to the side", side, angle);
            }

            return side + " ok";
        }

        /// <summary>Angle of the shoulder-to-wrist line below level, in degrees.</summary>
        private static float ArmDropDeg(Vector3 shoulder, Vector3 wrist)
        {
            Vector3 arm = wrist - shoulder;
            float length = arm.Length();
            if (length < 1e-6f)
                return 0f;
            float ratio = Math.Max(-1f, Math.Min(1f, Math.Abs(arm.Y) / length));
            return (float)(Math.Asin(ratio) * 180.0 / Math.PI);
        }

        private void btnResetCalibration_Click(object sender, EventArgs e)
        {
            lock (_ikLock)
                _ik.ResetCalibration();
            _lastTpose = null;
            _lastTposeTick = 0;
            _lastTposeBodyId = 0;
            _lastCalibrationMessageTick = Environment.TickCount;
            SetCalibrationStatus("Calibration: reset - hold arms forward, hand straight");
        }

        private void btnEstop_Click(object sender, EventArgs e)
        {
            // An E-STOP always wins over a freeze: the neutral frame unlocks the
            // board, and the display resumes so the parked pose is what is shown.
            SetFrozen(false, false);
            StopAndRelease("E-STOP / " + _profile.DisplayName + " neutral");
        }

        /// <summary>
        /// Ready, in the order the mechanism needs it: park every masked channel on
        /// its Servo neutral angle (re-arming the board if a stop released it),
        /// clear the auto-neutral latch, then enable angle output. The park comes
        /// first so the arm starts from the pose it was left in, and the presence
        /// rule keeps the frames neutral until a body is actually tracked, so Ready
        /// with nobody in front of the sensor moves nothing.
        /// </summary>
        private void BeginReady()
        {
            _autoNeutral = true;
            _released = false;
            if (_serial.IsOpen)
            {
                if (!_serial.BoardArmed)
                {
                    // The handshake is what attaches the mask on its neutral, so let
                    // the send timer run it again from the top of a connection.
                    _configSentThisSession = false;
                    _handshakeRepeats = 0;
                }
                else
                {
                    _serial.EnqueueNeutral(RobotConfig.Servos, _profile);
                }
            }

            // Unlock, then enable: from here the frames follow the pose, and the
            // presence rule parks them again on its own if the operator leaves.
            _autoNeutral = false;
            chkOutput.Checked = true;
            NotifyOperator("ready");
            lblSerialStatus.Text = _serial.Status +
                (_outputPoseReady
                    ? " | ready - output on"
                    : " | ready - waiting for a tracked body");
        }

        /// <summary>
        /// Pause: angle output off first, then the neutral pose, held. It keeps
        /// torque on purpose - a pause is short and one Ready brings the arm back -
        /// which is what separates it from the E-STOP. How long the board keeps that
        /// torque with no frames arriving is its own watchdog, Output &amp;
        /// Conditioning's Link timeout.
        /// </summary>
        private void PauseArm()
        {
            _autoNeutral = true;
            ParkAndNeutral("pause / " + _profile.DisplayName + " neutral");
            NotifyOperator("pause");
        }

        /// <summary>
        /// The stop that also lets go: park the mask on its Servo neutral angle, then
        /// release it, so the arm is limp at that pose instead of holding torque. One
        /// call, because the park frame must reach the board ahead of the release.
        /// Nothing re-arms the board until Ready or a fresh connect, because the send
        /// timer's handshake would otherwise undo the release within half a second.
        /// </summary>
        private void StopAndRelease(string reason)
        {
            _autoNeutral = true;
            ParkNeutralPose();
            // Repeating E-STOP must never attach a channel that already detached.
            if (_released)
                _serial.EnqueueRelease();
            else
                _serial.EnqueueNeutralAndRelease(RobotConfig.Servos, _profile);
            _released = true;
            lblSerialStatus.Text = _serial.Status + " | " + reason + " - release requested";
        }

        /// <summary>
        /// Kinect Config's Neutral buffer: applied at once and written to this build's
        /// settings at once, so a value typed there is not lost by a restart.
        /// </summary>
        private void ApplyNeutralBuffer()
        {
            if (numNeutralHold == null)
                return;

            _neutralHoldMs = (int)numNeutralHold.Value;
            SaveKinectSettings();
        }

        /// <summary>
        /// Park the mask on its neutral and stop sending angle frames. One
        /// implementation for Pause, the E-STOP and the equation guard, so a guard
        /// trip does exactly what the operator's stop does.
        /// </summary>
        private void ParkAndNeutral(string reason)
        {
            ParkNeutralPose();
            if (_released)
                return;
            // Each channel's Servo neutral angle, a raw servo degree: the sketch
            // clamps it to the channel's soft travel and parks through the normal
            // ramp, then holds that channel until its next angle frame. Only the
            // channels in the active mask are touched.
            _serial.EnqueueNeutral(RobotConfig.Servos, _profile);
            lblSerialStatus.Text = _serial.Status + " | " + reason;
        }

        /// <summary>
        /// The pose half of a park, shared by the hold and the release: output off,
        /// the cards on the arms-down pose the operator sees, and the deadband
        /// forgotten so the next frame is sent as-is.
        /// </summary>
        private void ParkNeutralPose()
        {
            _outputEnabled = false;
            if (chkOutput != null)
                chkOutput.Checked = false;
            // The stop pose is arms down, not the model zero: the remaps turn it
            // into 180 on the mirrored left shoulder and 0 on the right, so the
            // arms park at the sides instead of in front of the body. The servos
            // are sent the Servo neutral angle instead; this is what the cards show.
            _angles = RobotConfig.ParkAngles();
            _outputAngles = RobotConfig.ParkAngles();
            _displayAngles = RobotConfig.ParkAngles();
            ResetOutputFilter();
        }

        /// <summary>
        /// Runs on the send timer. Parks once when the guard rises, then waits for
        /// a run of clean frames before letting the arm move again. Returns true
        /// while the frame may not be sent.
        /// </summary>
        private bool ApplyEquationGuard()
        {
            if (_equationGuard)
            {
                _equationGuardCleanFrames = 0;
                if (!_equationGuardActive)
                {
                    _equationGuardActive = true;
                    _equationGuardRestoreOutput = _outputEnabled;
                    ParkAndNeutral("guard / " +
                        (string.IsNullOrEmpty(_equationGuardDetail)
                            ? "undefined variable"
                            : _equationGuardDetail) + " undefined");
                }
                return true;
            }

            if (!_equationGuardActive)
                return false;

            // A value that flickers between defined and undefined must not chatter
            // the arm between the pose and its park, so the resume waits.
            if (++_equationGuardCleanFrames < GuardCleanFrames)
                return true;

            _equationGuardActive = false;
            _equationGuardCleanFrames = 0;
            if (_equationGuardRestoreOutput)
            {
                _outputEnabled = true;
                chkOutput.Checked = true;
                lblSerialStatus.Text = _serial.Status + " | guard cleared, output back on";
            }
            else
            {
                lblSerialStatus.Text = _serial.Status + " | guard cleared";
            }
            return false;
        }

        private void btnApplyConfig_Click(object sender, EventArgs e)
        {
            CommitServoGridEdit();
            RobotConfig.ApplyConfigFromGrid(dgvServoConfig, _profile.ActiveServoIndices);
            // Show what was actually taken: a neutral typed outside Servo min/max is
            // pulled inside it by ApplyConfigFromGrid, and the cells must say so.
            ApplyScopeToServoGrid();
            _serial.EnqueueConfig(RobotConfig.Servos);
            SendServoSafety();
            // Only while output is off. The neutral frame parks every masked
            // channel, so applying a config must never send it mid-motion; it is
            // only here to keep the board's own park degree current.
            if (!_outputEnabled && !_released)
                _serial.EnqueueNeutral(RobotConfig.Servos, _profile);
            lblSerialStatus.Text = _serial.Status + " | config sent";
        }

        /// <summary>
        /// Finishes an in-progress cell edit before the grid is read. Without this a
        /// value typed into a cell and confirmed with the Save button can still be in
        /// the editing control, so the file gets the previous number - the "the new
        /// value was not saved" case.
        /// </summary>
        private void CommitServoGridEdit()
        {
            if (dgvServoConfig != null && dgvServoConfig.IsCurrentCellInEditMode)
                dgvServoConfig.EndEdit();
        }

        /// <summary>
        /// Save: writes this build's own cache and the highlighted library profile.
        /// The cache is what a restart restores from; the library file is what Load
        /// config reads, and an operator who edits a value and presses Save expects
        /// the profile they selected to carry that value. Save As is still the only
        /// way to create a new name, and the placeholder build never overwrites the
        /// shared library.
        /// </summary>
        private void btnSaveConfig_Click(object sender, EventArgs e)
        {
            // Capture the grid first: edits are only copied into the live
            // config when a button reads them.
            CommitServoGridEdit();
            RobotConfig.ApplyConfigFromGrid(dgvServoConfig, _profile.ActiveServoIndices);
            ApplyScopeToServoGrid();

            string message;
            RobotConfig.SaveToDisk(out message);

            string name = SelectedConfigName();
            if (!string.IsNullOrEmpty(name))
            {
                // Save is an explicit overwrite of the profile the operator
                // highlighted; a failure is reported, never hidden.
                string libraryMessage;
                RobotConfig.SaveLibrary(name, out libraryMessage);
                message = message + "; " + libraryMessage;
            }

            SetCalibrationStatus(message);
        }

        /// <summary>
        /// Writes the live config as a new file in the shared library and copies it
        /// into this build's cache. An existing name is refused, so a profile cannot
        /// be clobbered by accident.
        /// </summary>
        private void btnSaveConfigAs_Click(object sender, EventArgs e)
        {
            SaveServoConfigAs();
        }

        /// <summary>
        /// The Save As button's work, and its status message, so the terminal reports
        /// a refused name instead of claiming success.
        /// </summary>
        internal string SaveServoConfigAs()
        {
            CommitServoGridEdit();
            RobotConfig.ApplyConfigFromGrid(dgvServoConfig, _profile.ActiveServoIndices);
            ApplyScopeToServoGrid();

            string name = txtConfigName == null ? null : txtConfigName.Text;
            string message;
            if (RobotConfig.SaveAsLibrary(name, out message))
            {
                _selectedConfigName = RobotConfig.SafeConfigName(name);
                RefreshConfigFileList();
            }
            SetCalibrationStatus(message);
            return message;
        }

        /// <summary>
        /// Loads the selected library file into the live config and copies it into
        /// this build's cache. With no row selected it falls back to the cache, which
        /// is the previous behaviour.
        /// </summary>
        private void btnLoadConfig_Click(object sender, EventArgs e)
        {
            LoadServoConfig();
        }

        /// <summary>
        /// The Load config button's work, and its status message, for the terminal.
        /// </summary>
        internal string LoadServoConfig()
        {
            string name = SelectedConfigName();
            string message;
            bool loaded;

            if (!string.IsNullOrEmpty(name))
                loaded = RobotConfig.LoadLibrary(name, out message);
            else
                loaded = RobotConfig.LoadFromDisk(out message);

            if (loaded)
            {
#if DEMO_PLACEHOLDER
                // A library file need not have been written by this build, so the
                // forced slow profile is re-applied on every load, not just at
                // startup. Skipping this would let a rig profile run fast here.
                PlaceholderSafety.ApplyLimits(RobotConfig.Servos);

                // Rewrite the cache now that the profile is clamped, so this build's
                // own file never carries the rig's speed and acceleration.
                string ignored;
                RobotConfig.SaveToDisk(out ignored);
#endif
                SyncServoGrid();
                StyleDataGridColumns();
                _serial.EnqueueConfig(RobotConfig.Servos);
                if (!_outputEnabled && !_released)
                    _serial.EnqueueNeutral(RobotConfig.Servos, _profile);
            }
            SetCalibrationStatus(message);
            return message;
        }

        /// <summary>
        /// Rebuilds the config list from bin\Demos\servo-config. On the first run it
        /// seeds the folder from this build's cache, so a calibration that only lived
        /// there is not lost.
        /// </summary>
        private void RefreshConfigFileList()
        {
            if (lstConfigFiles == null)
                return;

            RobotConfig.MigrateCacheToLibrary();

            string keep = _selectedConfigName;
            if (string.IsNullOrEmpty(keep))
                keep = RobotConfig.LoadSelection();

            string[] names = RobotConfig.ListConfigFiles();

            _configListUpdating = true;
            try
            {
                lstConfigFiles.BeginUpdate();
                lstConfigFiles.Items.Clear();
                for (int i = 0; i < names.Length; i++)
                    lstConfigFiles.Items.Add(names[i]);
                lstConfigFiles.EndUpdate();

                int index = -1;
                for (int i = 0; i < names.Length; i++)
                {
                    if (string.Equals(names[i], keep, StringComparison.OrdinalIgnoreCase))
                    {
                        index = i;
                        break;
                    }
                }
                if (index < 0 && names.Length > 0)
                    index = 0;

                lstConfigFiles.SelectedIndex = index;
                _selectedConfigName = index < 0 ? null : names[index];
                if (txtConfigName != null && _selectedConfigName != null)
                    txtConfigName.Text = _selectedConfigName;

                // Record the effective choice even when the row did not change, so a
                // restart lands on it without the operator touching the list.
                if (_selectedConfigName != null)
                    RobotConfig.StoreSelection(_selectedConfigName);
            }
            finally
            {
                _configListUpdating = false;
            }
        }

        /// <summary>Highlights a library row by name, for the terminal channel.</summary>
        private bool SelectConfigRow(string name)
        {
            if (lstConfigFiles == null || string.IsNullOrEmpty(name))
                return false;

            for (int i = 0; i < lstConfigFiles.Items.Count; i++)
            {
                string candidate = lstConfigFiles.Items[i] as string;
                if (!string.Equals(candidate, name, StringComparison.OrdinalIgnoreCase))
                    continue;

                lstConfigFiles.SelectedIndex = i;
                return true;
            }
            return false;
        }

        private string SelectedConfigName()
        {
            if (lstConfigFiles == null)
                return null;
            string name = lstConfigFiles.SelectedItem as string;
            return string.IsNullOrEmpty(name) ? null : name;
        }

        private void lstConfigFiles_SelectedIndexChanged(object sender, EventArgs e)
        {
            if (_configListUpdating || lstConfigFiles == null)
                return;

            string name = lstConfigFiles.SelectedItem as string;
            if (string.IsNullOrEmpty(name))
                return;

            _selectedConfigName = name;
            RobotConfig.StoreSelection(name);
            if (txtConfigName != null)
                txtConfigName.Text = name;

            NotifyCli("config " + name);
            SetCalibrationStatus("Config file '" + name + "' selected - Load config to apply it");
        }

        private void btnApplyKinect_Click(object sender, EventArgs e)
        {
            ApplyKinectConfig();
        }

        private void btnResetKinect_Click(object sender, EventArgs e)
        {
            cmbDisplayScale.SelectedIndex = 2;
            numUiRate.Value = 15;
            numIkRate.Value = 30;
            numSmoothing.Value = 40;
            numNeutralHold.Value = DefaultNeutralHoldMs;
            chkShowCamera.Checked = true;
            chkSkeletonOverlay.Checked = true;
            cmbBodyMode.SelectedIndex = 0;
            ApplyKinectConfig();
        }

        private void ApplyKinectConfig()
        {
            _showCamera = chkShowCamera.Checked;
            _skeletonOverlay = chkSkeletonOverlay.Checked;
            _display.SetShowSkeleton(_skeletonOverlay);
            _bodySelection = (BodySelectionMode)cmbBodyMode.SelectedIndex;
            _uiRateHz = (int)numUiRate.Value;
            _ikRateHz = (int)numIkRate.Value;
            _smoothFactor = (int)numSmoothing.Value / 100f;
            ApplyNeutralBuffer();

            switch (cmbDisplayScale.SelectedIndex)
            {
                case 1: _displayScale = 0.75f; break;
                case 2: _displayScale = 0.50f; break;
                case 3: _displayScale = 0.34f; break;
                default: _displayScale = 1.00f; break;
            }

            if (!_showCamera)
            {
                Image<Bgr, byte> old = null;
                lock (_imageLock)
                {
                    old = _colorBase;
                    _colorBase = null;
                }
                if (old != null)
                    old.Dispose();
            }

            SetTrackingStatus("Tracking: settings applied");
            UpdateViewVisibilityFlags();
        }

        /// <summary>
        /// Writes the Kinect Config values into the kinect section of this build's
        /// settings file, so the chosen buffer survives a restart. A failed write is
        /// swallowed by AppStore: losing a preference is not worth a dialog.
        /// </summary>
        private void SaveKinectSettings()
        {
            AppStore.WriteSection("kinect", new KinectSettingsRecord
            {
                Version = 1,
                NeutralHoldMs = _neutralHoldMs
            });
        }

        private void UiInvoke(Action action)
        {
            if (IsDisposed || !IsHandleCreated)
                return;
            if (InvokeRequired)
            {
                BeginInvoke(action);
                return;
            }
            action();
        }

        /// <summary>
        /// How long the closing sequence waits for the release frame to leave the
        /// port, and how long the "closing" state stays on screen. Both are bounded:
        /// a wedged USB-serial driver must never hold the window open.
        /// </summary>
        private const int CloseDrainMs = 1500;
        private const int CloseMinimumMs = 600;

        /// <summary>Set by the first close request, so the second one is the real one.</summary>
        private bool _closeStarted;

        /// <summary>
        /// Set once the park-and-release has finished. Until then every close request
        /// is refused: a second click on the X must not tear the port down while the
        /// release frame is still on its way out.
        /// </summary>
        private bool _closeFinished;

        /// <summary>
        /// The live form, for the paths that have no reference to it: a console close
        /// (the terminal's X), Ctrl+C, a logoff or an End Task. Null once disposed.
        /// </summary>
        internal static Form1 Current { get; private set; }

        /// <summary>
        /// Two-phase close. The first request cancels the close, parks the mask on its
        /// neutral, releases the servos on a worker thread and only then closes for
        /// real - so the arm is never left holding torque, and the window keeps
        /// painting while the board ramps instead of freezing on a 1.5 s wait.
        /// </summary>
        internal void BeginSafeClose(Action after)
        {
            if (_closeStarted)
                return;
            _closeStarted = true;

            try
            {
                _sendTimer.Stop();
                StopLaunchAutoConnect();
            }
            catch (Exception) { }

            // The operator sees what is happening while it happens.
            try
            {
                SetCalibrationStatus("Closing: parking the arm, releasing the servos...");
                if (_headerMcu != null)
                    _headerMcu.Text = "closing / safe disconnect";
                if (chkOutput != null)
                    chkOutput.Checked = false;
                _outputEnabled = false;
            }
            catch (Exception) { }

            int started = Environment.TickCount;
            ThreadPool.QueueUserWorkItem(delegate
            {
                try
                {
                    _serial.CloseSafely(CloseDrainMs);
                }
                catch (Exception) { }

                // Keep the state on screen long enough to be read, then finish.
                int waited = unchecked(Environment.TickCount - started);
                if (waited < CloseMinimumMs)
                {
                    try { Thread.Sleep(CloseMinimumMs - waited); }
                    catch (Exception) { }
                }

                _closeFinished = true;
                UiInvoke(delegate
                {
                    try
                    {
                        if (after != null)
                            after();
                    }
                    catch (Exception) { }

                    if (!IsDisposed)
                        Close();
                });
            });
        }

        /// <summary>
        /// The process is going away through a path that never reaches FormClosing
        /// (console close, Ctrl+C, logoff, End Task). Run the same park-and-release,
        /// bounded, with no UI left to update. Idempotent, so the GUI path winning
        /// first is harmless.
        /// </summary>
        internal void SafeCloseForExit()
        {
            if (_closeStarted)
                return;
            _closeStarted = true;

            try
            {
                if (_sendTimer != null)
                    _sendTimer.Stop();
            }
            catch (Exception) { }

            try
            {
                _serial.CloseSafely(CloseDrainMs);
            }
            catch (Exception) { }

            _closeFinished = true;
        }

        private void Form1_FormClosing(object sender, FormClosingEventArgs e)
        {
            if (!_closeFinished)
            {
                // No close until the arm has been parked and released. The first
                // request starts the sequence; a repeated click is refused silently
                // while it runs. The worker calls Close() again once it is done, and
                // that pass runs the teardown below.
                e.Cancel = true;
                BeginSafeClose(null);
                return;
            }

            try
            {
                if (dgvMathParameters != null)
                    dgvMathParameters.EndEdit();
                string message;
                MathParameters.SaveToDisk(out message);
            }
            catch (Exception) { }

            StopLaunchAutoConnect();
            _sendTimer.Stop();
            // Already released by BeginSafeClose in the normal path; this is the
            // belt-and-braces call for a close that arrived with the flag already set.
            _serial.CloseSafely(CloseDrainMs);
            _serial.Dispose();
            DisconnectKinectCore();

            try { imageBox2.Image = null; }
            catch (Exception) { }
            if (imageBoxConfig != null)
            {
                try { imageBoxConfig.Image = null; }
                catch (Exception) { }
            }

            lock (_imageLock)
            {
                if (_colorBase != null)
                {
                    try { _colorBase.Dispose(); }
                    catch (Exception) { }
                    _colorBase = null;
                }
            }
            if (_currentDisplay != null)
            {
                try { _currentDisplay.Dispose(); }
                catch (Exception) { }
                _currentDisplay = null;
            }
        }

        protected override void OnFormClosed(FormClosedEventArgs e)
        {
            if (ReferenceEquals(Current, this))
                Current = null;
            base.OnFormClosed(e);
        }
    }
}
