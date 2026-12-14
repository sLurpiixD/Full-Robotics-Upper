// Form1 V12
using Emgu.CV;
using Emgu.CV.CvEnum;
using Emgu.CV.Structure;
using Microsoft.Kinect;
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Globalization;                             
using System.IO.Ports;
using System.Numerics;
using System.Windows.Forms;
using PointF = System.Drawing.PointF; // resolves ambiguity with Microsoft.Kinect.PointF

namespace head_control
{
    public partial class Form1 : Form
    {
        // ============================================================
        // One Euro filter: smooths hard when still, barely at all when moving fast.
        // Tuning: raise beta if it lags on fast motion; lower minCutoff if it jitters at rest.
        // ============================================================
        private class OneEuroFilter
        {
            private readonly double _minCutoff, _beta, _dCutoff;
            private double _xPrev, _dxPrev;
            private bool _has;

            public OneEuroFilter(double minCutoff = 1.0, double beta = 0.03, double dCutoff = 1.0)
            {
                _minCutoff = minCutoff;
                _beta = beta;
                _dCutoff = dCutoff;
            }

            private static double Alpha(double cutoff, double dt)
            {
                double tau = 1.0 / (2.0 * Math.PI * cutoff);
                return 1.0 / (1.0 + tau / dt);
            }

            public double Filter(double x, double dt)
            {
                if (!_has)
                {
                    _xPrev = x;
                    _dxPrev = 0;
                    _has = true;
                    return x;
                }

                double dx = (x - _xPrev) / dt;
                double dxHat = _dxPrev + Alpha(_dCutoff, dt) * (dx - _dxPrev);
                double cutoff = _minCutoff + _beta * Math.Abs(dxHat);
                double xHat = _xPrev + Alpha(cutoff, dt) * (x - _xPrev);
                _xPrev = xHat;
                _dxPrev = dxHat;
                return xHat;
            }

            public void Reset() { _has = false; }
        }

        private KinectSensor _sensor;
        private MultiSourceFrameReader _reader;
        private BodyFrameReader _bodyReader;
        private Body[] _bodies;
        private SerialPort serialPort1;

        // ---- Video pipeline (decoupled from servo path) ----
        private readonly object _frameLock = new object();
        private byte[] _colorBytes;
        private int _colorWidth, _colorHeight;
        private bool _hasNewColor;
        private Image<Bgra, byte> _fullFrame;      // UI thread only
        private Image<Bgra, byte> _shownFrame;     // UI thread only
        private System.Windows.Forms.Timer _displayTimer;
        private const int DisplayWidth = 960;
        private const int DisplayHeight = 540;
        private const int DisplayIntervalMs = 33;

        // Skeleton points in COLOR space (1920x1080):
        // 0=Elbow 1=Wrist 2=Thumb 3=HandTip 4=Palm(HandLeft)
        private const int SkelCount = 5;
        private readonly PointF[] _skelPts = new PointF[SkelCount];
        private readonly bool[] _skelValid = new bool[SkelCount];

        // Connection GUI controls
        private ComboBox _cmbComPorts;
        private Button _btnRefreshPorts;
        private Button _btnConnect;
        private Button _btnTestServos;
        private Label _lblConnectionStatus;
        private Label _lblArduinoRx;

        // Calibration & Tab GUI controls
        private TabControl _rightTabs;
        private Button _btnZero;
        private Button _btnRange;
        private Button _btnGoLive;
        private CheckBox _chkRequireCal;
        private Label _lblCalStatus;
        private BufferedLabel _lblJointBaseline;

        // Joint & Servo display labels
        private BufferedLabel _lblLeftElbow;
        private BufferedLabel _lblLeftWrist;
        private BufferedLabel _lblLeftThumb;
        private BufferedLabel _lblLeftFingertips;
        private BufferedLabel _lblPitchAngle;
        private BufferedLabel _lblYawAngle;
        private BufferedLabel _lblWristServos;

        // Separate smoothing: slow for UI readability, fast for servo responsiveness
        private readonly Stopwatch _uiUpdateStopwatch = Stopwatch.StartNew();
        private const int UiUpdateIntervalMs = 200;
        private const float UiPositionSmoothing = 0.25f;
        private const float ServoPositionSmoothing = 0.75f;

        private class OneEuro3D
        {
            private readonly OneEuroFilter _fx = new OneEuroFilter(1.2, 0.08, 1.0);
            private readonly OneEuroFilter _fy = new OneEuroFilter(1.2, 0.08, 1.0);
            private readonly OneEuroFilter _fz = new OneEuroFilter(1.2, 0.08, 1.0);

            public CameraSpacePoint Filter(CameraSpacePoint p, double dt)
            {
                return new CameraSpacePoint
                {
                    X = (float)_fx.Filter(p.X, dt),
                    Y = (float)_fy.Filter(p.Y, dt),
                    Z = (float)_fz.Filter(p.Z, dt)
                };
            }

            public void Reset() { _fx.Reset(); _fy.Reset(); _fz.Reset(); }
        }

        private readonly Dictionary<JointType, CameraSpacePoint> _uiSmoothedPositions =
            new Dictionary<JointType, CameraSpacePoint>();
        private readonly Dictionary<JointType, CameraSpacePoint> _servoSmoothedPositions =
            new Dictionary<JointType, CameraSpacePoint>();
        private readonly Dictionary<JointType, OneEuro3D> _jointFilters =
            new Dictionary<JointType, OneEuro3D>();
        private ulong _lockedTrackingId = 0;

        private bool _isDisplayCleared = true;

        // ============================================================
        // 2-DOF WRIST SERVO CONFIGURATION (Arduino Uno via Serial)
        //   Servo 1 (Pin 3) = Flexion (+) / Extension (-)
        //   Servo 2 (Pin 5) = Radial Deviation (+) / Ulnar Deviation (-)
        // ============================================================
        private readonly object _serialLock = new object();
        private readonly Stopwatch _servoSendStopwatch = Stopwatch.StartNew();
        private readonly Stopwatch _sinceConnect = new Stopwatch();
        private const int ServoSendIntervalMs = 20;
        private const int ArduinoBaudRate = 115200;
        private const int ArduinoResetDelayMs = 2000; // Uno resets when the port opens

        // Safe servo output limits (90 deg = pledge/straight-hand reference)
        // Extension: max 40 deg (90 - 50), Flexion: max 160 deg (90 + 70)
        private const int FlexExtServoMin = 40;
        private const int FlexExtServoMax = 160;
        private const int FlexExtServoCenter = 90;

        // Ulnar (toward pinky): 50 to 90 deg, Radial (toward thumb): 90 to 118 deg
        private const int DeviationServoMin = 50;
        private const int DeviationServoMax = 118;
        private const int DeviationServoCenter = 90;

        // Flip to -1.0f if a servo moves in the opposite direction
        private const float FlexExtDirection = -1.0f;
        private const float DeviationDirection = 1.0f;

        // ---- Calibration-driven mapping (degrees RELATIVE to your neutral pose) ----
        // These are only defaults; the "Calibrate Range" button overwrites them.
        private float _flexOffset = 0f;
        private float _devOffset = 0f;
        private float _flexMinIn = -35f;  // extension extreme (scaled for Kinect foreshortening)
        private float _flexMaxIn = 55f;   // flexion extreme
        private float _devMinIn = -40f;   // ulnar extreme (50 to 90)
        private float _devMaxIn = 28f;    // radial extreme (90 to 118)

        // Calibration state machine (written by UI thread, run on Kinect thread)
        private const int CalIdle = 0;
        private const int CalZeroing = 1;
        private const int CalRanging = 2;
        private volatile int _calState = CalIdle;
        private readonly Stopwatch _calClock = new Stopwatch();
        private const int ZeroDurationMs = 2000;
        private const int RangeDurationMs = 8000;
        private const float RangeUsableFraction = 0.85f; // reach full servo travel without straining
        private double _zeroFlexSum, _zeroDevSum;
        private double _zeroForearmSum, _zeroPalmSum, _zeroTipSum;
        private int _zeroCount, _zeroPalmCount, _zeroTipCount;
        private float _rangeFlexMin, _rangeFlexMax, _rangeDevMin, _rangeDevMax;
        private string _lastCalText = "";

        // Learned joint baseline for anti-jump gating
        private volatile bool _isJointBaselineCalibrated = false;
        private volatile bool _requireCalibrationBeforeServo = true;
        private float _calForearmLen = 0f;
        private float _calPalmLen = 0f;
        private float _calTipLen = 0f;
        private int _rejectedJumpCount = 0;

        // Validity thresholds
        private const float MinForearmLength = 0.08f;
        private const float MinHandLength = 0.03f;   // wrist -> fingertip (allows foreshortened extension)
        private const float MinPalmLength = 0.03f;   // wrist -> palm center
        private const float MinThumbLength = 0.015f;

        // Hand axis = blend of palm-center direction (stable) and fingertip direction (heuristic).
        // 1.0 = palm only (most stable), 0.0 = fingertip only (original behavior).
        private const float PalmWeight = 0.6f;

        // Set false to ignore the thumb and use a fixed "back of hand faces away from sensor" axis.
        // Prevents Kinect thumb-to-pinky mis-tracking from flipping wrist angles.
        private readonly bool UseThumbForDorsalAxis = false;

        // Angle filters (run at ~30 Hz on the body frame)
        private readonly OneEuroFilter _flexFilter = new OneEuroFilter(1.0, 0.03, 1.0);
        private readonly OneEuroFilter _devFilter = new OneEuroFilter(1.0, 0.03, 1.0);
        private readonly Stopwatch _frameClock = Stopwatch.StartNew();
        private readonly Stopwatch _kinematicsClock = Stopwatch.StartNew();

        private Vector3 _lastValidDorsalNormal = Vector3.UnitZ;
        private bool _hasDorsal = false;
        private int _dorsalRejectCount = 0;

        private float _currentFlexExtDeg = 0f;
        private float _currentDeviationDeg = 0f;
        private bool _hasFilteredServos = false;
        private float _filteredFlexExtServo = FlexExtServoCenter;
        private float _filteredDeviationServo = DeviationServoCenter;

        private int _lastSentFlexExt = -1;
        private int _lastSentDeviation = -1;

        public Form1()
        {
            InitializeComponent();
            this.DoubleBuffered = true;

            serialPort1 = new SerialPort();
            serialPort1.DataReceived += SerialPort1_DataReceived;

            ConfigureReducedGui();
            RefreshComPorts();

            _displayTimer = new System.Windows.Forms.Timer { Interval = DisplayIntervalMs };
            _displayTimer.Tick += DisplayTimer_Tick;
            _displayTimer.Start();

            InitializeKinect();
        }

        private class BufferedLabel : Label
        {
            public BufferedLabel()
            {
                this.DoubleBuffered = true;
                this.AutoSize = false;
            }
        }

        // Marshal work onto the UI thread safely (replaces CheckForIllegalCrossThreadCalls = false)
        private void UiPost(Action action)
        {
            if (IsDisposed || !IsHandleCreated) return;
            try { BeginInvoke(action); }
            catch (ObjectDisposedException) { }
            catch (InvalidOperationException) { }
        }

        private void ConfigureReducedGui()
        {
            imageBox2.Parent?.Controls.Remove(imageBox2);
            this.Controls.Clear();

            this.Text = "Left Wrist Kinematics & Servo Control";
            this.ClientSize = new Size(1280, 880);

            const string uiFont = "Trebuchet MS";
            const string monoFont = "Consolas";

            var readingsPanel = new Panel
            {
                Dock = DockStyle.Right,
                Width = 436,
                Padding = new Padding(10),
                BackColor = Color.FromArgb(236, 242, 236),
                AutoScroll = true
            };

            var connectionGroup = new GroupBox
            {
                Text = "Arduino Connection",
                Font = new Font(uiFont, 11f, FontStyle.Bold),
                ForeColor = Color.FromArgb(28, 56, 36),
                Location = new Point(12, 8),
                Size = new Size(406, 146),
                Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right
            };

            var lblPort = new Label
            {
                Text = "Port:",
                Font = new Font(uiFont, 10.5f, FontStyle.Bold),
                Location = new Point(12, 30),
                Size = new Size(48, 26),
                TextAlign = ContentAlignment.MiddleLeft
            };

            _cmbComPorts = new ComboBox
            {
                Font = new Font(uiFont, 10.5f, FontStyle.Regular),
                DropDownStyle = ComboBoxStyle.DropDownList,
                Location = new Point(62, 28),
                Size = new Size(216, 28)
            };

            _btnRefreshPorts = new Button
            {
                Text = "Refresh",
                Font = new Font(uiFont, 10f, FontStyle.Bold),
                Location = new Point(286, 27),
                Size = new Size(106, 30)
            };
            _btnRefreshPorts.Click += BtnRefreshPorts_Click;

            _btnConnect = new Button
            {
                Text = "Connect",
                Font = new Font(uiFont, 10.5f, FontStyle.Bold),
                Location = new Point(12, 66),
                Size = new Size(132, 32)
            };
            _btnConnect.Click += BtnConnect_Click;

            _lblConnectionStatus = new Label
            {
                Text = "Disconnected",
                Font = new Font(uiFont, 10f, FontStyle.Bold),
                ForeColor = Color.Firebrick,
                Location = new Point(152, 66),
                Size = new Size(240, 32),
                TextAlign = ContentAlignment.MiddleLeft
            };

            _btnTestServos = new Button
            {
                Text = "Test Servos",
                Font = new Font(uiFont, 10f, FontStyle.Bold),
                Location = new Point(12, 104),
                Size = new Size(132, 30),
                Enabled = false
            };
            _btnTestServos.Click += BtnTestServos_Click;

            _lblArduinoRx = new Label
            {
                Text = "RX: --",
                Font = new Font(monoFont, 9.5f, FontStyle.Bold),
                ForeColor = Color.DimGray,
                Location = new Point(152, 104),
                Size = new Size(240, 30),
                TextAlign = ContentAlignment.MiddleLeft
            };

            connectionGroup.Controls.Add(lblPort);
            connectionGroup.Controls.Add(_cmbComPorts);
            connectionGroup.Controls.Add(_btnRefreshPorts);
            connectionGroup.Controls.Add(_btnConnect);
            connectionGroup.Controls.Add(_lblConnectionStatus);
            connectionGroup.Controls.Add(_btnTestServos);
            connectionGroup.Controls.Add(_lblArduinoRx);

            _rightTabs = new TabControl
            {
                Location = new Point(12, 162),
                Size = new Size(406, 696),
                Anchor = AnchorStyles.Top | AnchorStyles.Bottom | AnchorStyles.Left | AnchorStyles.Right,
                Font = new Font(uiFont, 11f, FontStyle.Bold)
            };

            // ---- Tab 1: Calibration (startup tab) ----
            var tabCal = new TabPage("Calibration")
            {
                BackColor = Color.FromArgb(242, 246, 242),
                Padding = new Padding(10)
            };

            var calIntro = new Label
            {
                Text =
                    "1. Connect Arduino above & wait for RX: READY.\n" +
                    "2. Step 1 (2s): Hold LEFT hand straight (palm facing Kinect) and click Lock Joints & Neutral.\n" +
                    "3. Step 2 (8s, optional): Click Calibrate Range, then flex, extend, and tilt left/right.\n" +
                    "4. Click Go to Live Control to drive the servos.",
                Font = new Font(uiFont, 10f, FontStyle.Regular),
                Location = new Point(10, 10),
                Size = new Size(376, 130),
                TextAlign = ContentAlignment.TopLeft
            };

            _btnZero = new Button
            {
                Text = "1. Lock Joints & Neutral (2s)",
                Font = new Font(uiFont, 11f, FontStyle.Bold),
                Location = new Point(10, 146),
                Size = new Size(376, 42)
            };
            _btnZero.Click += BtnZero_Click;

            _btnRange = new Button
            {
                Text = "2. Calibrate Range (8s, Optional)",
                Font = new Font(uiFont, 11f, FontStyle.Bold),
                Location = new Point(10, 196),
                Size = new Size(376, 42)
            };
            _btnRange.Click += BtnRange_Click;

            _chkRequireCal = new CheckBox
            {
                Text = "Hold servos at 90° until Step 1 is done",
                Font = new Font(uiFont, 10f, FontStyle.Regular),
                Location = new Point(12, 246),
                Size = new Size(374, 28),
                Checked = true
            };
            _chkRequireCal.CheckedChanged += (s, ev) =>
            {
                _requireCalibrationBeforeServo = _chkRequireCal.Checked;
            };

            _lblCalStatus = new Label
            {
                Text = "Status: Waiting for Step 1 calibration...",
                Font = new Font(uiFont, 10f, FontStyle.Bold),
                ForeColor = Color.DarkSlateBlue,
                Location = new Point(10, 280),
                Size = new Size(376, 62),
                TextAlign = ContentAlignment.TopLeft
            };

            _lblJointBaseline = new BufferedLabel
            {
                Text = "Joint Baseline (Anti-Jump)\nNot calibrated yet",
                Font = new Font(monoFont, 10.5f, FontStyle.Regular),
                Location = new Point(10, 348),
                Size = new Size(376, 142),
                BorderStyle = BorderStyle.FixedSingle,
                BackColor = Color.White,
                Padding = new Padding(10, 8, 10, 8),
                TextAlign = ContentAlignment.MiddleLeft
            };

            _btnGoLive = new Button
            {
                Text = "Go to Live Control →",
                Font = new Font(uiFont, 11f, FontStyle.Bold),
                BackColor = Color.FromArgb(42, 92, 58),
                ForeColor = Color.White,
                FlatStyle = FlatStyle.Flat,
                Location = new Point(10, 502),
                Size = new Size(376, 44)
            };
            _btnGoLive.Click += (s, ev) => { _rightTabs.SelectedIndex = 1; };

            tabCal.Controls.Add(calIntro);
            tabCal.Controls.Add(_btnZero);
            tabCal.Controls.Add(_btnRange);
            tabCal.Controls.Add(_chkRequireCal);
            tabCal.Controls.Add(_lblCalStatus);
            tabCal.Controls.Add(_lblJointBaseline);
            tabCal.Controls.Add(_btnGoLive);

            // ---- Tab 2: Live Control & Readings (Highlighted Defense View) ----
            var tabLive = new TabPage("Live Control")
            {
                BackColor = Color.FromArgb(68, 92, 58),
                AutoScroll = true,
                Padding = new Padding(8)
            };

            var jointsGroup = new Panel
            {
                Location = new Point(8, 8),
                Size = new Size(382, 344),
                BackColor = Color.FromArgb(82, 110, 70),
                BorderStyle = BorderStyle.FixedSingle
            };

            var titleLabel = new Label
            {
                Text = "TRACKED JOINT COORDINATES (m)",
                Font = new Font(uiFont, 11.5f, FontStyle.Bold),
                ForeColor = Color.FromArgb(245, 250, 235),
                AutoSize = false,
                Location = new Point(8, 6),
                Size = new Size(364, 28),
                TextAlign = ContentAlignment.MiddleCenter
            };

            // 2x2 highlighted joint coordinate grid matching defense layout
            _lblLeftWrist = CreateJointCard("WRIST LEFT", 10, 40, 176, 140, uiFont, monoFont);
            _lblLeftThumb = CreateJointCard("THUMB LEFT", 194, 40, 176, 140, uiFont, monoFont);
            _lblLeftFingertips = CreateJointCard("HAND TIP LEFT", 10, 190, 176, 140, uiFont, monoFont);
            _lblLeftElbow = CreateJointCard("ELBOW LEFT", 194, 190, 176, 140, uiFont, monoFont);

            jointsGroup.Controls.Add(titleLabel);
            jointsGroup.Controls.Add(_lblLeftWrist);
            jointsGroup.Controls.Add(_lblLeftThumb);
            jointsGroup.Controls.Add(_lblLeftFingertips);
            jointsGroup.Controls.Add(_lblLeftElbow);

            // Highlighted Pitch & Yaw hero section
            var anglesGroup = new Panel
            {
                Location = new Point(8, 360),
                Size = new Size(382, 206),
                BackColor = Color.FromArgb(30, 56, 38),
                BorderStyle = BorderStyle.FixedSingle
            };

            var anglesBanner = new Label
            {
                Text = "WRIST KINEMATIC ANGLES",
                Font = new Font(uiFont, 11.5f, FontStyle.Bold),
                ForeColor = Color.FromArgb(255, 214, 92),
                AutoSize = false,
                Location = new Point(8, 6),
                Size = new Size(364, 26),
                TextAlign = ContentAlignment.MiddleCenter
            };

            _lblPitchAngle = CreateAngleHeroCard("PITCH ANGLE", 10, 36, 176, 158, uiFont, monoFont);
            _lblYawAngle = CreateAngleHeroCard("YAW ANGLE", 194, 36, 176, 158, uiFont, monoFont);

            anglesGroup.Controls.Add(anglesBanner);
            anglesGroup.Controls.Add(_lblPitchAngle);
            anglesGroup.Controls.Add(_lblYawAngle);

            _lblWristServos = new BufferedLabel
            {
                Text = "Arduino Port: Disconnected",
                Font = new Font(monoFont, 10.5f, FontStyle.Bold),
                ForeColor = Color.FromArgb(24, 46, 30),
                BackColor = Color.FromArgb(232, 242, 224),
                BorderStyle = BorderStyle.FixedSingle,
                Location = new Point(8, 574),
                Size = new Size(382, 68),
                Padding = new Padding(10, 6, 10, 6),
                TextAlign = ContentAlignment.MiddleCenter
            };

            tabLive.Controls.Add(jointsGroup);
            tabLive.Controls.Add(anglesGroup);
            tabLive.Controls.Add(_lblWristServos);

            _rightTabs.TabPages.Add(tabCal);
            _rightTabs.TabPages.Add(tabLive);

            readingsPanel.Controls.Add(connectionGroup);
            readingsPanel.Controls.Add(_rightTabs);

            imageBox2.Dock = DockStyle.Fill;
            imageBox2.Visible = true;

            this.Controls.Add(imageBox2);
            this.Controls.Add(readingsPanel);
            imageBox2.BringToFront();
        }

        private BufferedLabel CreateJointCard(string title, int x, int y, int width, int height, string uiFont, string monoFont)
        {
            return new BufferedLabel
            {
                Text = $"{title}\nNot Tracked",
                Font = new Font(monoFont, 11f, FontStyle.Bold),
                ForeColor = Color.FromArgb(24, 40, 28),
                Location = new Point(x, y),
                Size = new Size(width, height),
                BorderStyle = BorderStyle.FixedSingle,
                BackColor = Color.White,
                Padding = new Padding(8, 6, 8, 6),
                TextAlign = ContentAlignment.MiddleLeft
            };
        }

        private BufferedLabel CreateAngleHeroCard(string title, int x, int y, int width, int height, string uiFont, string monoFont)
        {
            return new BufferedLabel
            {
                Text = $"{title}\n0.0°\nNeutral\nServo: 90°",
                Font = new Font(uiFont, 14f, FontStyle.Bold),
                ForeColor = Color.FromArgb(20, 44, 28),
                Location = new Point(x, y),
                Size = new Size(width, height),
                BorderStyle = BorderStyle.FixedSingle,
                BackColor = Color.FromArgb(255, 249, 224),
                Padding = new Padding(6, 8, 6, 8),
                TextAlign = ContentAlignment.MiddleCenter
            };
        }

        // ============================================================
        // CALIBRATION
        //   1. Zero Neutral : hold your hand straight in line with the forearm for 2 s.
        //   2. Calibrate Range : for 8 s move the wrist to the full extremes of
        //      flexion, extension, radial and ulnar deviation (several times).
        //   The measured range is stretched over the full servo travel.
        // ============================================================
        private void BtnZero_Click(object sender, EventArgs e)
        {
            _isJointBaselineCalibrated = false;
            _calForearmLen = 0f;
            _calPalmLen = 0f;
            _calTipLen = 0f;
            _zeroFlexSum = 0;
            _zeroDevSum = 0;
            _zeroForearmSum = 0;
            _zeroPalmSum = 0;
            _zeroTipSum = 0;
            _zeroCount = 0;
            _zeroPalmCount = 0;
            _zeroTipCount = 0;
            _rejectedJumpCount = 0;
            _calClock.Restart();
            _calState = CalZeroing;
            UpdateBaselineLabel();
            SetCalStatus("Hold LEFT hand NEUTRAL (straight, palm toward Kinect)...");
        }

        private void BtnRange_Click(object sender, EventArgs e)
        {
            _rangeFlexMin = 0f;
            _rangeFlexMax = 0f;
            _rangeDevMin = 0f;
            _rangeDevMax = 0f;
            _calClock.Restart();
            _calState = CalRanging;
            SetCalStatus("Move wrist to ALL extremes: flex, extend, radial, ulnar...");
        }

        private void SetCalStatus(string text)
        {
            if (text == _lastCalText) return;
            _lastCalText = text;
            UiPost(() => { if (_lblCalStatus.Text != text) _lblCalStatus.Text = text; });
        }

        private void UpdateBaselineLabel()
        {
            string text = _isJointBaselineCalibrated
                ? string.Format(
                    CultureInfo.InvariantCulture,
                    "Joint Baseline (Locked)\nForearm : {0:F3} m\nPalm    : {1:F3} m\nHandTip : {2:F3} m\nJumps Blocked: {3}",
                    _calForearmLen,
                    _calPalmLen,
                    _calTipLen,
                    _rejectedJumpCount)
                : "Joint Baseline (Anti-Jump)\nNot calibrated yet";

            UiPost(() => SetLabelTextIfChanged(_lblJointBaseline, text));
        }

        // Runs on the Kinect thread once per valid frame, with filtered angles (before offset)
        private void HandleCalibration(float flex, float dev, float forearmLen, float palmLen, float tipLen)
        {
            int state = _calState;
            if (state == CalIdle) return;

            long t = _calClock.ElapsedMilliseconds;

            if (state == CalZeroing)
            {
                _zeroFlexSum += flex;
                _zeroDevSum += dev;
                _zeroForearmSum += forearmLen;
                _zeroCount++;

                if (palmLen > 0f) { _zeroPalmSum += palmLen; _zeroPalmCount++; }
                if (tipLen > 0f) { _zeroTipSum += tipLen; _zeroTipCount++; }

                if (t >= ZeroDurationMs && _zeroCount > 0)
                {
                    _flexOffset = (float)(_zeroFlexSum / _zeroCount);
                    _devOffset = (float)(_zeroDevSum / _zeroCount);
                    _calForearmLen = (float)(_zeroForearmSum / _zeroCount);
                    _calPalmLen = _zeroPalmCount > 0 ? (float)(_zeroPalmSum / _zeroPalmCount) : 0f;
                    _calTipLen = _zeroTipCount > 0 ? (float)(_zeroTipSum / _zeroTipCount) : 0f;
                    _isJointBaselineCalibrated = true;
                    _calState = CalIdle;

                    SetCalStatus("Neutral & joint baseline locked! You can now calibrate range or go to Live Control.");
                    UpdateBaselineLabel();
                }
                else
                {
                    int remaining = (int)Math.Ceiling((ZeroDurationMs - t) / 1000.0);
                    SetCalStatus($"Locking joints & neutral... {remaining}s left");
                }
                return;
            }

            // CalRanging: track extremes relative to the neutral offset
            float f = flex - _flexOffset;
            float d = dev - _devOffset;

            if (f < _rangeFlexMin) _rangeFlexMin = f;
            if (f > _rangeFlexMax) _rangeFlexMax = f;
            if (d < _rangeDevMin) _rangeDevMin = d;
            if (d > _rangeDevMax) _rangeDevMax = d;

            if (t >= RangeDurationMs)
            {
                // Keep a minimum span so a lazy calibration can't cause huge gain / noise blow-up
                _flexMinIn = Math.Min(-5f, _rangeFlexMin * RangeUsableFraction);
                _flexMaxIn = Math.Max(5f, _rangeFlexMax * RangeUsableFraction);
                _devMinIn = Math.Min(-3f, _rangeDevMin * RangeUsableFraction);
                _devMaxIn = Math.Max(3f, _rangeDevMax * RangeUsableFraction);
                _calState = CalIdle;

                SetCalStatus(string.Format(
                    CultureInfo.InvariantCulture,
                    "Done. Flex/Ext {0:F0} to {1:F0} deg, Uln/Rad {2:F0} to {3:F0} deg",
                    _flexMinIn, _flexMaxIn, _devMinIn, _devMaxIn));
            }
            else
            {
                int remaining = (int)Math.Ceiling((RangeDurationMs - t) / 1000.0);
                SetCalStatus($"Moving... {remaining}s left (go to ALL extremes)");
            }
        }

        private void RefreshComPorts()
        {
            string previousSelection = _cmbComPorts.SelectedItem as string;
            string[] ports = SerialPort.GetPortNames();
            Array.Sort(ports);

            _cmbComPorts.Items.Clear();
            _cmbComPorts.Items.AddRange(ports);

            if (ports.Length == 0)
            {
                _cmbComPorts.SelectedIndex = -1;
                return;
            }

            if (!string.IsNullOrEmpty(previousSelection) && _cmbComPorts.Items.Contains(previousSelection))
            {
                _cmbComPorts.SelectedItem = previousSelection;
            }
            else if (!string.IsNullOrEmpty(serialPort1.PortName) && _cmbComPorts.Items.Contains(serialPort1.PortName))
            {
                _cmbComPorts.SelectedItem = serialPort1.PortName;
            }
            else
            {
                _cmbComPorts.SelectedIndex = 0;
            }
        }

        private void BtnRefreshPorts_Click(object sender, EventArgs e)
        {
            if (IsSerialConnected()) return;
            RefreshComPorts();
        }

        private void BtnConnect_Click(object sender, EventArgs e)
        {
            if (IsSerialConnected()) DisconnectSerial();
            else ConnectSerial();
        }

        private void ConnectSerial()
        {
            string selectedPort = _cmbComPorts.SelectedItem as string;
            if (string.IsNullOrWhiteSpace(selectedPort))
            {
                _lblConnectionStatus.Text = "No COM port selected";
                _lblConnectionStatus.ForeColor = Color.Firebrick;
                return;
            }

            lock (_serialLock)
            {
                try
                {
                    if (serialPort1.IsOpen) serialPort1.Close();

                    serialPort1.PortName = selectedPort;
                    serialPort1.BaudRate = ArduinoBaudRate;
                    serialPort1.NewLine = "\n";
                    serialPort1.WriteTimeout = 100; // never freeze the Kinect thread on a stuck port
                    serialPort1.ReadTimeout = 50;
                    serialPort1.DtrEnable = true;   // trigger clean Uno/Nano reset and enable 32u4 serial
                    serialPort1.RtsEnable = false;
                    serialPort1.Open();

                    _lastSentFlexExt = -1;
                    _lastSentDeviation = -1;
                    _sinceConnect.Restart(); // hold commands until the Uno finishes its auto-reset
                }
                catch (Exception ex)
                {
                    _lblConnectionStatus.Text = "Failed to connect";
                    _lblConnectionStatus.ForeColor = Color.Firebrick;
                    MessageBox.Show(
                        $"Could not open {selectedPort}:\n{ex.Message}",
                        "Serial Connection Error",
                        MessageBoxButtons.OK,
                        MessageBoxIcon.Error);
                    return;
                }
            }

            _btnConnect.Text = "Disconnect";
            _btnTestServos.Enabled = true;
            _cmbComPorts.Enabled = false;
            _btnRefreshPorts.Enabled = false;
            _lblConnectionStatus.Text = $"Connected ({selectedPort})";
            _lblConnectionStatus.ForeColor = Color.ForestGreen;
            _lblArduinoRx.Text = "RX: Booting...";
            _lblArduinoRx.ForeColor = Color.DimGray;
            SetLabelTextIfChanged(_lblWristServos, FormatWristServoText());
        }

        private void BtnTestServos_Click(object sender, EventArgs e)
        {
            lock (_serialLock)
            {
                if (serialPort1 == null || !serialPort1.IsOpen) return;

                if (!_sinceConnect.IsRunning || _sinceConnect.ElapsedMilliseconds < ArduinoResetDelayMs)
                {
                    _lblArduinoRx.Text = "RX: Wait 2s boot...";
                    return;
                }

                try
                {
                    serialPort1.Write("TEST\n");
                    _lastSentFlexExt = -1;
                    _lastSentDeviation = -1;
                }
                catch (Exception ex)
                {
                    _lblArduinoRx.Text = "TX err: " + ex.Message;
                    _lblArduinoRx.ForeColor = Color.Firebrick;
                }
            }
        }

        private void SerialPort1_DataReceived(object sender, SerialDataReceivedEventArgs e)
        {
            try
            {
                if (serialPort1 == null || !serialPort1.IsOpen) return;
                string chunk = serialPort1.ReadExisting();
                if (string.IsNullOrWhiteSpace(chunk)) return;

                string[] lines = chunk.Split(new[] { '\r', '\n' }, StringSplitOptions.RemoveEmptyEntries);
                if (lines.Length == 0) return;
                string lastLine = lines[lines.Length - 1].Trim();

                UiPost(() =>
                {
                    if (_lblArduinoRx != null)
                    {
                        _lblArduinoRx.Text = "RX: " + lastLine;
                        _lblArduinoRx.ForeColor = lastLine.StartsWith("OK") || lastLine.StartsWith("READY")
                            ? Color.ForestGreen
                            : Color.DarkOrange;
                    }
                });
            }
            catch (Exception ex)
            {
                Debug.WriteLine("Serial DataReceived error: " + ex.Message);
            }
        }

        private void DisconnectSerial()
        {
            lock (_serialLock)
            {
                try
                {
                    if (serialPort1 != null && serialPort1.IsOpen) serialPort1.Close();
                }
                catch (Exception ex)
                {
                    Debug.WriteLine("Error closing serial port: " + ex.Message);
                }

                _sinceConnect.Reset();
                _lastSentFlexExt = -1;
                _lastSentDeviation = -1;
            }

            _btnConnect.Text = "Connect";
            _btnTestServos.Enabled = false;
            _cmbComPorts.Enabled = true;
            _btnRefreshPorts.Enabled = true;
            _lblConnectionStatus.Text = "Disconnected";
            _lblConnectionStatus.ForeColor = Color.Firebrick;
            _lblArduinoRx.Text = "RX: --";
            _lblArduinoRx.ForeColor = Color.DimGray;
            SetLabelTextIfChanged(_lblWristServos, FormatWristServoText());
        }

        private bool IsSerialConnected()
        {
            lock (_serialLock)
            {
                return serialPort1 != null && serialPort1.IsOpen;
            }
        }

        private void InitializeKinect()
        {
            _sensor = KinectSensor.GetDefault();

            if (_sensor != null)
            {
                _sensor.Open();
                _reader = _sensor.OpenMultiSourceFrameReader(FrameSourceTypes.Color);
                _reader.MultiSourceFrameArrived += MultiSourceFrameArrived;

                _bodyReader = _sensor.BodyFrameSource.OpenReader();
                _bodyReader.FrameArrived += BodyFrameArrived;

                _bodies = new Body[_sensor.BodyFrameSource.BodyCount];
            }
        }

        // ============================================================
        // VIDEO: the Kinect thread only copies raw bytes (cheap).
        // Drawing + display happens on the UI timer, never blocking the servo path.
        // ============================================================
        private void MultiSourceFrameArrived(object sender, MultiSourceFrameArrivedEventArgs e)
        {
            var reference = e.FrameReference.AcquireFrame();
            if (reference == null) return;
            ProcessColorFrame(reference.ColorFrameReference.AcquireFrame());
        }

        private void ProcessColorFrame(ColorFrame frame)
        {
            if (frame == null) return;

            using (frame)
            {
                int w = frame.FrameDescription.Width;
                int h = frame.FrameDescription.Height;

                lock (_frameLock)
                {
                    if (_colorBytes == null || _colorBytes.Length != w * h * 4)
                    {
                        _colorBytes = new byte[w * h * 4];
                        _colorWidth = w;
                        _colorHeight = h;
                    }

                    frame.CopyConvertedFrameDataToArray(_colorBytes, ColorImageFormat.Bgra);
                    _hasNewColor = true;
                }
            }
        }

        private void DisplayTimer_Tick(object sender, EventArgs e)
        {
            PointF[] pts = new PointF[SkelCount];
            bool[] valid = new bool[SkelCount];
            int srcW;

            lock (_frameLock)
            {
                if (!_hasNewColor || _colorBytes == null) return;

                if (_fullFrame == null || _fullFrame.Width != _colorWidth || _fullFrame.Height != _colorHeight)
                {
                    _fullFrame?.Dispose();
                    _fullFrame = new Image<Bgra, byte>(_colorWidth, _colorHeight);
                }

                _fullFrame.Bytes = _colorBytes;
                _hasNewColor = false;
                srcW = _colorWidth;

                Array.Copy(_skelPts, pts, SkelCount);
                Array.Copy(_skelValid, valid, SkelCount);
            }

            Image<Bgra, byte> small = _fullFrame.Resize(DisplayWidth, DisplayHeight, INTER.CV_INTER_LINEAR);

            float scale = DisplayWidth / (float)srcW;
            DrawSkeletonOverlay(small, pts, valid, scale);

            var old = _shownFrame;
            imageBox2.Image = small;
            _shownFrame = small;
            old?.Dispose();
        }

        private static Bgra ToBgra(Color c)
        {
            return new Bgra(c.B, c.G, c.R, 255);
        }

        private void DrawSkeletonOverlay(Image<Bgra, byte> img, PointF[] pts, bool[] valid, float scale)
        {
            Point P(int i) => new Point((int)(pts[i].X * scale), (int)(pts[i].Y * scale));

            Bgra red = ToBgra(Color.Red);

            // indices: 0=Elbow 1=Wrist 2=Thumb 3=HandTip 4=Palm
            if (valid[0] && valid[1]) img.Draw(new LineSegment2D(P(0), P(1)), red, 1);
            if (valid[1] && valid[2]) img.Draw(new LineSegment2D(P(1), P(2)), red, 1);
            if (valid[1] && valid[3]) img.Draw(new LineSegment2D(P(1), P(3)), red, 1);
            if (valid[1] && valid[4]) img.Draw(new LineSegment2D(P(1), P(4)), red, 1);

            Color[] colors = { Color.Blue, Color.Blue, Color.LimeGreen, Color.Yellow, Color.White };
            for (int i = 0; i < SkelCount; i++)
            {
                if (!valid[i]) continue;
                img.Draw(new CircleF(new PointF(pts[i].X * scale, pts[i].Y * scale), 4), ToBgra(colors[i]), -1);
            }
        }

        // Cheap: just maps joints to color space and stores them for the UI timer
        private void CaptureSkeletonPoints(Body body)
        {
            JointType[] types =
            {
                JointType.ElbowLeft, JointType.WristLeft, JointType.ThumbLeft,
                JointType.HandTipLeft, JointType.HandLeft
            };

            lock (_frameLock)
            {
                for (int i = 0; i < SkelCount; i++)
                {
                    Joint j = body.Joints[types[i]];
                    _skelValid[i] = false;

                    if (j.TrackingState == TrackingState.NotTracked) continue;

                    CameraSpacePoint pos = _servoSmoothedPositions.TryGetValue(types[i], out CameraSpacePoint smoothed)
                        ? smoothed
                        : j.Position;

                    var pt = _sensor.CoordinateMapper.MapCameraPointToColorSpace(pos);
                    if (float.IsInfinity(pt.X) || float.IsInfinity(pt.Y)) continue;

                    _skelPts[i] = new PointF(pt.X, pt.Y);
                    _skelValid[i] = true;
                }

                // Prevent Kinect ThumbLeft mis-tracking from jumping to the pinky side in the overlay
                if (_skelValid[1] && _skelValid[2] && _skelValid[3])
                {
                    float hx = _skelPts[3].X - _skelPts[1].X;
                    float hy = _skelPts[3].Y - _skelPts[1].Y;
                    float tx = _skelPts[2].X - _skelPts[1].X;
                    float ty = _skelPts[2].Y - _skelPts[1].Y;
                    float lenSq = hx * hx + hy * hy;
                    if (lenSq > 1e-3f && (hx * ty - hy * tx) < 0f)
                    {
                        float proj = (tx * hx + ty * hy) / lenSq;
                        float rx = 2f * proj * hx - tx;
                        float ry = 2f * proj * hy - ty;
                        _skelPts[2] = new PointF(_skelPts[1].X + rx, _skelPts[1].Y + ry);
                    }
                }
            }
        }

        private void ClearSkeletonPoints()
        {
            lock (_frameLock)
            {
                for (int i = 0; i < SkelCount; i++) _skelValid[i] = false;
            }
        }

        // ============================================================
        // BODY FRAME: servo path runs FIRST, everything else after.
        // ============================================================
        private void BodyFrameArrived(object sender, BodyFrameArrivedEventArgs e)
        {
            if (this.IsDisposed) return;

            using (BodyFrame bodyFrame = e.FrameReference.AcquireFrame())
            {
                if (bodyFrame == null) return;

                double dt = _frameClock.Elapsed.TotalSeconds;
                _frameClock.Restart();
                dt = Math.Max(0.010, Math.Min(0.100, dt));

                bodyFrame.GetAndRefreshBodyData(_bodies);

                Body firstTrackedBody = null;
                if (_lockedTrackingId != 0)
                {
                    foreach (var body in _bodies)
                    {
                        if (body != null && body.IsTracked && body.TrackingId == _lockedTrackingId)
                        {
                            firstTrackedBody = body;
                            break;
                        }
                    }
                }
                if (firstTrackedBody == null)
                {
                    foreach (var body in _bodies)
                    {
                        if (body != null && body.IsTracked)
                        {
                            firstTrackedBody = body;
                            _lockedTrackingId = body.TrackingId;
                            break;
                        }
                    }
                }

                if (firstTrackedBody != null)
                {
                    UpdateSmoothedJoints(firstTrackedBody, dt);
                    UpdateWristKinematicsAndServos(firstTrackedBody, dt); // servo first
                    CaptureSkeletonPoints(firstTrackedBody);

                    if (_uiUpdateStopwatch.ElapsedMilliseconds >= UiUpdateIntervalMs || _isDisplayCleared)
                    {
                        _uiUpdateStopwatch.Restart();
                        UpdateJointDisplay(firstTrackedBody);
                        _isDisplayCleared = false;
                    }
                }
                else
                {
                    if (_calState != CalIdle)
                    {
                        SetCalStatus("Waiting for Kinect to detect your body...");
                    }
                    _lockedTrackingId = 0;
                    _uiSmoothedPositions.Clear();
                    _servoSmoothedPositions.Clear();
                    foreach (var f in _jointFilters.Values) f.Reset();
                    _hasFilteredServos = false;
                    _hasDorsal = false;
                    _lastValidDorsalNormal = Vector3.UnitZ;
                    _flexFilter.Reset();
                    _devFilter.Reset();
                    _dorsalRejectCount = 0;
                    ClearSkeletonPoints();

                    if (!_isDisplayCleared)
                    {
                        ClearJointDisplay();
                        _isDisplayCleared = true;
                    }
                }
            }
        }

        private void UpdateSmoothedJoints(Body body, double dt)
        {
            var joints = body.Joints;
            SmoothJoint(joints[JointType.ElbowLeft], _uiSmoothedPositions, UiPositionSmoothing);
            SmoothJoint(joints[JointType.WristLeft], _uiSmoothedPositions, UiPositionSmoothing);
            SmoothJoint(joints[JointType.ThumbLeft], _uiSmoothedPositions, UiPositionSmoothing);
            SmoothJoint(joints[JointType.HandTipLeft], _uiSmoothedPositions, UiPositionSmoothing);

            SmoothJointOneEuro(joints[JointType.ElbowLeft], dt);
            SmoothJointOneEuro(joints[JointType.WristLeft], dt);
            SmoothJointOneEuro(joints[JointType.ThumbLeft], dt);
            SmoothJointOneEuro(joints[JointType.HandTipLeft], dt);
            SmoothJointOneEuro(joints[JointType.HandLeft], dt);
        }

        private void SmoothJointOneEuro(Joint joint, double dt)
        {
            if (joint.TrackingState == TrackingState.NotTracked)
            {
                _servoSmoothedPositions.Remove(joint.JointType);
                if (_jointFilters.TryGetValue(joint.JointType, out var f)) f.Reset();
                return;
            }

            if (!_jointFilters.TryGetValue(joint.JointType, out var filter))
            {
                filter = new OneEuro3D();
                _jointFilters[joint.JointType] = filter;
            }

            if (_servoSmoothedPositions.TryGetValue(joint.JointType, out CameraSpacePoint prev))
            {
                // Anti-jump gate: reject impossible single-frame teleports (> 0.15 m)
                if (_isJointBaselineCalibrated)
                {
                    float dx = joint.Position.X - prev.X;
                    float dy = joint.Position.Y - prev.Y;
                    float dz = joint.Position.Z - prev.Z;
                    if ((dx * dx + dy * dy + dz * dz) > 0.15f * 0.15f)
                    {
                        _rejectedJumpCount++;
                        return;
                    }
                }

                // If joint is Inferred, blend gently toward previous position to avoid wild jumps
                if (joint.TrackingState == TrackingState.Inferred)
                {
                    CameraSpacePoint blended = new CameraSpacePoint
                    {
                        X = prev.X + 0.25f * (joint.Position.X - prev.X),
                        Y = prev.Y + 0.25f * (joint.Position.Y - prev.Y),
                        Z = prev.Z + 0.25f * (joint.Position.Z - prev.Z)
                    };
                    _servoSmoothedPositions[joint.JointType] = filter.Filter(blended, dt);
                    return;
                }
            }

            _servoSmoothedPositions[joint.JointType] = filter.Filter(joint.Position, dt);
        }

        private void SmoothJoint(Joint joint, Dictionary<JointType, CameraSpacePoint> store, float alpha)
        {
            if (joint.TrackingState == TrackingState.NotTracked)
            {
                store.Remove(joint.JointType);
                return;
            }

            if (!store.TryGetValue(joint.JointType, out CameraSpacePoint prev))
            {
                store[joint.JointType] = joint.Position;
                return;
            }

            // Anti-jump gate: once baseline is calibrated, reject impossible single-frame teleports (> 0.15 m)
            if (_isJointBaselineCalibrated)
            {
                float dx = joint.Position.X - prev.X;
                float dy = joint.Position.Y - prev.Y;
                float dz = joint.Position.Z - prev.Z;
                if ((dx * dx + dy * dy + dz * dz) > 0.15f * 0.15f)
                {
                    _rejectedJumpCount++;
                    return;
                }
            }

            store[joint.JointType] = new CameraSpacePoint
            {
                X = prev.X + alpha * (joint.Position.X - prev.X),
                Y = prev.Y + alpha * (joint.Position.Y - prev.Y),
                Z = prev.Z + alpha * (joint.Position.Z - prev.Z)
            };
        }

        private void UpdateWristKinematicsAndServos(Body body, double dt)
        {
            var joints = body.Joints;

            // Require the 4 joints used in the senior manuscript's vector formulation:
            // ElbowLeft, WristLeft, HandTipLeft, and ThumbLeft
            if (joints[JointType.ElbowLeft].TrackingState == TrackingState.NotTracked ||
                joints[JointType.WristLeft].TrackingState == TrackingState.NotTracked ||
                joints[JointType.HandTipLeft].TrackingState == TrackingState.NotTracked ||
                joints[JointType.ThumbLeft].TrackingState == TrackingState.NotTracked)
            {
                if (_calState != CalIdle)
                {
                    SetCalStatus("Waiting for Left Elbow, Wrist, Thumb & HandTip to be visible...");
                }
                return;
            }

            Vector3 elbow = GetServoVector(joints[JointType.ElbowLeft]);
            Vector3 wrist = GetServoVector(joints[JointType.WristLeft]);
            Vector3 tip = GetServoVector(joints[JointType.HandTipLeft]);
            Vector3 thumb = GetServoVector(joints[JointType.ThumbLeft]);

            // Senior's primary vectors (relative to WristLeft):
            //   A = HandTipLeft - WristLeft
            //   B = ThumbLeft   - WristLeft
            //   C = ElbowLeft   - WristLeft
            Vector3 A = tip - wrist;
            Vector3 B = thumb - wrist;
            Vector3 C = elbow - wrist;

            float tipLen = A.Length();
            float thumbLen = B.Length();
            float forearmLen = C.Length();

            if (forearmLen < MinForearmLength || tipLen < MinHandLength || thumbLen < MinThumbLength) return;

            if (_isJointBaselineCalibrated)
            {
                if (_calForearmLen > 0.01f && (forearmLen < _calForearmLen * 0.55f || forearmLen > _calForearmLen * 1.45f))
                {
                    _rejectedJumpCount++;
                    return;
                }
                if (_calTipLen > 0.01f && (tipLen < _calTipLen * 0.30f || tipLen > _calTipLen * 1.65f))
                {
                    _rejectedJumpCount++;
                    return;
                }
            }

            // Senior's cross-product vectors:
            //   P = A x B  (pitch normal)
            //   Y = A x P  (yaw normal)
            Vector3 P = Vector3.Cross(A, B);
            Vector3 Y = Vector3.Cross(A, P);

            double magC = C.Length();
            double magP = P.Length();
            double magY = Y.Length();

            if (magC < 0.0001 || magP < 0.0001 || magY < 0.0001) return;

            double dotP = Vector3.Dot(P, C);
            double dotY = Vector3.Dot(Y, C);

            double cosP = Math.Max(-1.0, Math.Min(1.0, dotP / (magP * magC)));
            double cosY = Math.Max(-1.0, Math.Min(1.0, dotY / (magY * magC)));

            // Pitch = acos((P . C) / (|P||C|)) - 90 deg
            // Yaw   = acos((Y . C) / (|Y||C|)) - 90 deg
            double angleP = (Math.Acos(cosP) * (180.0 / Math.PI)) - 90.0;
            double angleY = (Math.Acos(cosY) * (180.0 / Math.PI)) - 90.0;

            float rawFlexExtDeg = (float)angleP * FlexExtDirection;
            float rawDeviationDeg = (float)angleY * DeviationDirection;

            double kinDt = _kinematicsClock.Elapsed.TotalSeconds;
            _kinematicsClock.Restart();
            if (kinDt > 0.5)
            {
                _flexFilter.Reset();
                _devFilter.Reset();
                kinDt = dt;
            }
            kinDt = Math.Max(0.010, Math.Min(0.100, kinDt));

            // Smooth computed angles with One Euro Filter
            float flexF = (float)_flexFilter.Filter(rawFlexExtDeg, kinDt);
            float devF = (float)_devFilter.Filter(rawDeviationDeg, kinDt);

            float palmLen = joints[JointType.HandLeft].TrackingState != TrackingState.NotTracked
                ? (GetServoVector(joints[JointType.HandLeft]) - wrist).Length()
                : 0f;

            // Calibration works on filtered angles BEFORE the neutral offset is applied
            HandleCalibration(flexF, devF, forearmLen, palmLen, tipLen);

            // Angles relative to the user's neutral pose
            float flexRel = flexF - _flexOffset;
            float devRel = devF - _devOffset;

            _currentFlexExtDeg = flexRel;
            _currentDeviationDeg = devRel;

            // Always compute targeted servo angles for live GUI readout (even without Arduino or calibration)
            _filteredFlexExtServo = MapCentered(
                flexRel, _flexMinIn, _flexMaxIn,
                FlexExtServoMin, FlexExtServoCenter, FlexExtServoMax);
            _filteredDeviationServo = MapCentered(
                devRel, _devMinIn, _devMaxIn,
                DeviationServoMin, DeviationServoCenter, DeviationServoMax);
            _hasFilteredServos = true;

            if (_requireCalibrationBeforeServo && !_isJointBaselineCalibrated)
            {
                // Hold physical servos at 90 deg until Step 1 calibration completes
                SendServoAngles(FlexExtServoCenter, DeviationServoCenter);
                return;
            }

            SendServoAngles(
                (int)Math.Round(_filteredFlexExtServo),
                (int)Math.Round(_filteredDeviationServo));
        }

        private Vector3 GetServoVector(Joint joint)
        {
            CameraSpacePoint p = _servoSmoothedPositions.TryGetValue(joint.JointType, out CameraSpacePoint smoothed)
                ? smoothed
                : joint.Position;

            return new Vector3(p.X, p.Y, p.Z);
        }

        // Asymmetric mapping around neutral: neutral -> servo center,
        // measured negative extreme -> servoMin, measured positive extreme -> servoMax.
        private int MapCentered(float rel, float minIn, float maxIn, int servoMin, int servoCenter, int servoMax)
        {
            float mapped;

            if (rel >= 0f)
            {
                float ratio = maxIn > 0.001f ? Math.Min(rel / maxIn, 1f) : 0f;
                mapped = servoCenter + ratio * (servoMax - servoCenter);
            }
            else
            {
                float ratio = minIn < -0.001f ? Math.Min(rel / minIn, 1f) : 0f;
                mapped = servoCenter - ratio * (servoCenter - servoMin);
            }

            int result = (int)Math.Round(mapped);
            return Math.Max(0, Math.Min(180, result));
        }

        private void SendServoAngles(int flexExtServo, int deviationServo)
        {
            if (_servoSendStopwatch.ElapsedMilliseconds < ServoSendIntervalMs) return;

            flexExtServo = Math.Max(FlexExtServoMin, Math.Min(FlexExtServoMax, flexExtServo));
            deviationServo = Math.Max(DeviationServoMin, Math.Min(DeviationServoMax, deviationServo));

            lock (_serialLock)
            {
                if (serialPort1 == null || !serialPort1.IsOpen) return;

                // Uno auto-resets on port open; commands sent during boot are lost
                if (!_sinceConnect.IsRunning || _sinceConnect.ElapsedMilliseconds < ArduinoResetDelayMs) return;

                bool hasChanged =
                    Math.Abs(flexExtServo - _lastSentFlexExt) >= 2 ||
                    Math.Abs(deviationServo - _lastSentDeviation) >= 2;

                if (!hasChanged) return;

                _servoSendStopwatch.Restart();

                try
                {
                    string payload = string.Format(
                        CultureInfo.InvariantCulture,
                        "S,{0},{1}\n",
                        flexExtServo,
                        deviationServo);

                    serialPort1.Write(payload);

                    _lastSentFlexExt = flexExtServo;
                    _lastSentDeviation = deviationServo;
                }
                catch (Exception ex)
                {
                    Debug.WriteLine("Servo serial write failed: " + ex.Message);
                }
            }
        }

        // ============================================================
        // UI READOUTS: strings are built on the Kinect thread, applied on the UI thread
        // ============================================================
        private void UpdateJointDisplay(Body body)
        {
            var joints = body.Joints;
            string elbow = FormatJointText("ELBOW LEFT", joints[JointType.ElbowLeft]);
            string wristT = FormatJointText("WRIST LEFT", joints[JointType.WristLeft]);
            string thumb = FormatJointText("THUMB LEFT", joints[JointType.ThumbLeft]);
            string tip = FormatJointText("HAND TIP LEFT", joints[JointType.HandTipLeft]);
            string pitchText = FormatPitchText();
            string yawText = FormatYawText();
            string servos = FormatWristServoText();
            UpdateBaselineLabel();

            UiPost(() =>
            {
                SetLabelTextIfChanged(_lblLeftElbow, elbow);
                SetLabelTextIfChanged(_lblLeftWrist, wristT);
                SetLabelTextIfChanged(_lblLeftThumb, thumb);
                SetLabelTextIfChanged(_lblLeftFingertips, tip);
                SetLabelTextIfChanged(_lblPitchAngle, pitchText);
                SetLabelTextIfChanged(_lblYawAngle, yawText);
                SetLabelTextIfChanged(_lblWristServos, servos);
            });
        }

        private void ClearJointDisplay()
        {
            string pitchText = FormatPitchText();
            string yawText = FormatYawText();
            string servos = FormatWristServoText();

            UiPost(() =>
            {
                SetLabelTextIfChanged(_lblLeftElbow, "ELBOW LEFT\nNot Tracked");
                SetLabelTextIfChanged(_lblLeftWrist, "WRIST LEFT\nNot Tracked");
                SetLabelTextIfChanged(_lblLeftThumb, "THUMB LEFT\nNot Tracked");
                SetLabelTextIfChanged(_lblLeftFingertips, "HAND TIP LEFT\nNot Tracked");
                SetLabelTextIfChanged(_lblPitchAngle, pitchText);
                SetLabelTextIfChanged(_lblYawAngle, yawText);
                SetLabelTextIfChanged(_lblWristServos, servos);
            });
        }

        private void SetLabelTextIfChanged(Label label, string newText)
        {
            if (label.Text != newText)
            {
                label.Text = newText;
            }
        }

        private string FormatJointText(string title, Joint joint)
        {
            if (joint.TrackingState == TrackingState.NotTracked)
            {
                return $"{title}\nNot Tracked";
            }

            CameraSpacePoint pos = _uiSmoothedPositions.TryGetValue(joint.JointType, out CameraSpacePoint smoothed)
                ? smoothed
                : joint.Position;

            return string.Format(
                CultureInfo.InvariantCulture,
                "{0}\n[{1}]\nX: {2,7:F3}\nY: {3,7:F3}\nZ: {4,7:F3}",
                title,
                joint.TrackingState,
                pos.X,
                pos.Y,
                pos.Z);
        }

        private string FormatPitchText()
        {
            string flexState = _currentFlexExtDeg > 5f ? "Flexion" : (_currentFlexExtDeg < -5f ? "Extension" : "Neutral");
            return string.Format(
                CultureInfo.InvariantCulture,
                "PITCH ANGLE\n{0:+0.0;-0.0;0.0}°\n({1})\nTarget: {2}°",
                _currentFlexExtDeg,
                flexState,
                (int)Math.Round(_filteredFlexExtServo));
        }

        private string FormatYawText()
        {
            string devState = _currentDeviationDeg > 5f ? "Radial" : (_currentDeviationDeg < -5f ? "Ulnar" : "Neutral");
            return string.Format(
                CultureInfo.InvariantCulture,
                "YAW ANGLE\n{0:+0.0;-0.0;0.0}°\n({1})\nTarget: {2}°",
                _currentDeviationDeg,
                devState,
                (int)Math.Round(_filteredDeviationServo));
        }

        private string FormatWristServoText()
        {
            string portStatus;
            lock (_serialLock)
            {
                portStatus = (serialPort1 != null && serialPort1.IsOpen) ? serialPort1.PortName : "Disconnected";
            }

            return string.Format(
                CultureInfo.InvariantCulture,
                "Arduino: {0}\nTarget -> Pin 3: {1}°  |  Pin 5: {2}°",
                portStatus,
                (int)Math.Round(_filteredFlexExtServo),
                (int)Math.Round(_filteredDeviationServo));
        }

        private void Form1_FormClosing(object sender, FormClosingEventArgs e)
        {
            _displayTimer?.Stop();

            if (_reader != null) _reader.MultiSourceFrameArrived -= MultiSourceFrameArrived;
            if (_bodyReader != null) _bodyReader.FrameArrived -= BodyFrameArrived;

            _reader?.Dispose();
            _bodyReader?.Dispose();
            _sensor?.Close();

            if (serialPort1 != null) serialPort1.DataReceived -= SerialPort1_DataReceived;
            DisconnectSerial();
            serialPort1?.Dispose();

            _fullFrame?.Dispose();
            _shownFrame?.Dispose();
        }

        // Empty Designer event handlers preserved so Form1.Designer.cs compiles without errors
        private void Form1_Load(object sender, EventArgs e) { }
        private void pelbowright_x_TextChanged(object sender, EventArgs e) { }
        private void tabPage1_Click(object sender, EventArgs e) { }
        private void textBox24_TextChanged(object sender, EventArgs e) { }
        private void textBoxAlpha_TextChanged(object sender, EventArgs e) { }
        private void textBoxBeta_TextChanged(object sender, EventArgs e) { }
        private void textBoxAngleXZ_TextChanged(object sender, EventArgs e) { }
        private void imageBox2_Click(object sender, EventArgs e) { }
        private void TCS_Enter(object sender, EventArgs e) { }
        private void dataGridView1_CellContentClick(object sender, DataGridViewCellEventArgs e) { }
    }
}
