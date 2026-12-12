// Form1 V7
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

        // Safe servo output limits (90 deg = straight hand reference)
        // Flexion/Extension: max +/-75 deg -> [15, 165]
        private const int FlexExtServoMin = 15;
        private const int FlexExtServoMax = 165;
        private const int FlexExtServoCenter = 90;

        // Ulnar: max 45 deg (90 - 45 = 45), Radial: max 20 deg (90 + 20 = 110)
        private const int DeviationServoMin = 45;
        private const int DeviationServoMax = 110;
        private const int DeviationServoCenter = 90;

        // Flip to -1.0f if a servo moves in the opposite direction
        private const float FlexExtDirection = -1.0f;
        private const float DeviationDirection = -1.0f;

        // ---- Calibration-driven mapping (degrees RELATIVE to your neutral pose) ----
        // These are only defaults; the "Calibrate Range" button overwrites them.
        private float _flexOffset = 0f;
        private float _devOffset = 0f;
        private float _flexMinIn = -25f;  // extension extreme
        private float _flexMaxIn = 25f;   // flexion extreme
        private float _devMinIn = -12f;   // ulnar extreme
        private float _devMaxIn = 12f;    // radial extreme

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
        private const float MinHandLength = 0.05f;   // wrist -> fingertip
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
            this.ClientSize = new Size(1100, 825);

            var readingsPanel = new Panel
            {
                Dock = DockStyle.Right,
                Width = 330,
                Padding = new Padding(10),
                BackColor = Color.FromArgb(245, 245, 245),
                AutoScroll = true
            };

            var connectionGroup = new GroupBox
            {
                Text = "Arduino Connection",
                Font = new Font("Segoe UI", 9.5f, FontStyle.Bold),
                Location = new Point(12, 8),
                Size = new Size(300, 128),
                Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right
            };

            var lblPort = new Label
            {
                Text = "Port:",
                Font = new Font("Segoe UI", 9f, FontStyle.Regular),
                Location = new Point(10, 26),
                Size = new Size(38, 22),
                TextAlign = ContentAlignment.MiddleLeft
            };

            _cmbComPorts = new ComboBox
            {
                Font = new Font("Segoe UI", 9f, FontStyle.Regular),
                DropDownStyle = ComboBoxStyle.DropDownList,
                Location = new Point(50, 24),
                Size = new Size(146, 24)
            };

            _btnRefreshPorts = new Button
            {
                Text = "Refresh",
                Font = new Font("Segoe UI", 8.5f, FontStyle.Regular),
                Location = new Point(204, 23),
                Size = new Size(84, 26)
            };
            _btnRefreshPorts.Click += BtnRefreshPorts_Click;

            _btnConnect = new Button
            {
                Text = "Connect",
                Font = new Font("Segoe UI", 9f, FontStyle.Bold),
                Location = new Point(10, 56),
                Size = new Size(110, 28)
            };
            _btnConnect.Click += BtnConnect_Click;

            _lblConnectionStatus = new Label
            {
                Text = "Disconnected",
                Font = new Font("Segoe UI", 8.5f, FontStyle.Bold),
                ForeColor = Color.Firebrick,
                Location = new Point(128, 56),
                Size = new Size(162, 28),
                TextAlign = ContentAlignment.MiddleLeft
            };

            _btnTestServos = new Button
            {
                Text = "Test Servos",
                Font = new Font("Segoe UI", 8.5f, FontStyle.Bold),
                Location = new Point(10, 90),
                Size = new Size(110, 26),
                Enabled = false
            };
            _btnTestServos.Click += BtnTestServos_Click;

            _lblArduinoRx = new Label
            {
                Text = "RX: --",
                Font = new Font("Consolas", 8f, FontStyle.Regular),
                ForeColor = Color.DimGray,
                Location = new Point(128, 90),
                Size = new Size(162, 26),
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
                Location = new Point(12, 144),
                Size = new Size(304, 650),
                Anchor = AnchorStyles.Top | AnchorStyles.Bottom | AnchorStyles.Left | AnchorStyles.Right,
                Font = new Font("Segoe UI", 9f, FontStyle.Bold)
            };

            // ---- Tab 1: Calibration (startup tab) ----
            var tabCal = new TabPage("Calibration")
            {
                BackColor = Color.FromArgb(245, 245, 245),
                Padding = new Padding(8)
            };

            var calIntro = new Label
            {
                Text =
                    "1. Connect Arduino above & wait for RX: READY.\n" +
                    "2. Step 1 (2s): Hold LEFT hand straight (palm facing Kinect) and click Lock Joints & Neutral.\n" +
                    "3. Step 2 (8s, optional): Click Calibrate Range, then flex, extend, and tilt left/right.\n" +
                    "4. Click Go to Live Control to drive the servos.",
                Font = new Font("Segoe UI", 8.25f, FontStyle.Regular),
                Location = new Point(8, 8),
                Size = new Size(276, 98),
                TextAlign = ContentAlignment.TopLeft
            };

            _btnZero = new Button
            {
                Text = "1. Lock Joints & Neutral (2s)",
                Font = new Font("Segoe UI", 9f, FontStyle.Bold),
                Location = new Point(8, 110),
                Size = new Size(276, 36)
            };
            _btnZero.Click += BtnZero_Click;

            _btnRange = new Button
            {
                Text = "2. Calibrate Range (8s, Optional)",
                Font = new Font("Segoe UI", 9f, FontStyle.Bold),
                Location = new Point(8, 152),
                Size = new Size(276, 36)
            };
            _btnRange.Click += BtnRange_Click;

            _chkRequireCal = new CheckBox
            {
                Text = "Hold servos at 90° until Step 1 is done",
                Font = new Font("Segoe UI", 8.5f, FontStyle.Regular),
                Location = new Point(10, 194),
                Size = new Size(274, 24),
                Checked = true
            };
            _chkRequireCal.CheckedChanged += (s, ev) =>
            {
                _requireCalibrationBeforeServo = _chkRequireCal.Checked;
            };

            _lblCalStatus = new Label
            {
                Text = "Status: Waiting for Step 1 calibration...",
                Font = new Font("Segoe UI", 8.5f, FontStyle.Bold),
                ForeColor = Color.DarkSlateBlue,
                Location = new Point(8, 222),
                Size = new Size(276, 54),
                TextAlign = ContentAlignment.TopLeft
            };

            _lblJointBaseline = new BufferedLabel
            {
                Text = "Joint Baseline (Anti-Jump)\nNot calibrated yet",
                Font = new Font("Consolas", 8.5f, FontStyle.Regular),
                Location = new Point(8, 282),
                Size = new Size(276, 118),
                BorderStyle = BorderStyle.FixedSingle,
                BackColor = Color.White,
                Padding = new Padding(8, 6, 8, 6),
                TextAlign = ContentAlignment.MiddleLeft
            };

            _btnGoLive = new Button
            {
                Text = "Go to Live Control →",
                Font = new Font("Segoe UI", 9f, FontStyle.Bold),
                Location = new Point(8, 410),
                Size = new Size(276, 34)
            };
            _btnGoLive.Click += (s, ev) => { _rightTabs.SelectedIndex = 1; };

            tabCal.Controls.Add(calIntro);
            tabCal.Controls.Add(_btnZero);
            tabCal.Controls.Add(_btnRange);
            tabCal.Controls.Add(_chkRequireCal);
            tabCal.Controls.Add(_lblCalStatus);
            tabCal.Controls.Add(_lblJointBaseline);
            tabCal.Controls.Add(_btnGoLive);

            // ---- Tab 2: Live Control & Readings ----
            var tabLive = new TabPage("Live Control")
            {
                BackColor = Color.FromArgb(245, 245, 245),
                AutoScroll = true
            };

            var titleLabel = new Label
            {
                Text = "Tracked Joint & Wrist Readings",
                Font = new Font("Segoe UI", 10f, FontStyle.Bold),
                AutoSize = false,
                Location = new Point(8, 8),
                Size = new Size(276, 22),
                TextAlign = ContentAlignment.MiddleLeft
            };

            _lblLeftElbow = CreateJointReadingLabel("Left Elbow", 34, 84);
            _lblLeftWrist = CreateJointReadingLabel("Left Wrist", 124, 84);
            _lblLeftThumb = CreateJointReadingLabel("Left Thumb", 214, 84);
            _lblLeftFingertips = CreateJointReadingLabel("Left Fingertips", 304, 84);
            _lblWristServos = CreateJointReadingLabel("Wrist Servos", 394, 120);

            _lblLeftElbow.Location = new Point(8, 34); _lblLeftElbow.Size = new Size(276, 84);
            _lblLeftWrist.Location = new Point(8, 124); _lblLeftWrist.Size = new Size(276, 84);
            _lblLeftThumb.Location = new Point(8, 214); _lblLeftThumb.Size = new Size(276, 84);
            _lblLeftFingertips.Location = new Point(8, 304); _lblLeftFingertips.Size = new Size(276, 84);
            _lblWristServos.Location = new Point(8, 394); _lblWristServos.Size = new Size(276, 120);

            tabLive.Controls.Add(titleLabel);
            tabLive.Controls.Add(_lblLeftElbow);
            tabLive.Controls.Add(_lblLeftWrist);
            tabLive.Controls.Add(_lblLeftThumb);
            tabLive.Controls.Add(_lblLeftFingertips);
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

        private BufferedLabel CreateJointReadingLabel(string title, int topY, int height)
        {
            return new BufferedLabel
            {
                Text = $"{title}\nNot Tracked",
                Font = new Font("Consolas", 9f, FontStyle.Regular),
                Location = new Point(12, topY),
                Size = new Size(300, height),
                Anchor = AnchorStyles.Top | AnchorStyles.Left | AnchorStyles.Right,
                BorderStyle = BorderStyle.FixedSingle,
                BackColor = Color.White,
                Padding = new Padding(8, 6, 8, 6),
                TextAlign = ContentAlignment.MiddleLeft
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

            // Allow Tracked or Inferred for elbow/wrist so calibration & tracking don't freeze when seated
            if (joints[JointType.ElbowLeft].TrackingState == TrackingState.NotTracked ||
                joints[JointType.WristLeft].TrackingState == TrackingState.NotTracked)
            {
                if (_calState != CalIdle)
                {
                    SetCalStatus("Waiting for Left Elbow & Wrist to be visible to Kinect...");
                }
                return;
            }

            Vector3 elbow = GetServoVector(joints[JointType.ElbowLeft]);
            Vector3 wrist = GetServoVector(joints[JointType.WristLeft]);

            Vector3 forearm = wrist - elbow;
            float forearmLen = forearm.Length();
            if (forearmLen < MinForearmLength) return;
            if (_isJointBaselineCalibrated && _calForearmLen > 0.01f &&
                (forearmLen < _calForearmLen * 0.55f || forearmLen > _calForearmLen * 1.45f))
            {
                _rejectedJumpCount++;
                return;
            }
            Vector3 forearmDir = Vector3.Normalize(forearm);

            // ---- Hand axis: blend palm-center and fingertip directions ----
            Vector3 palmVec = Vector3.Zero, tipVec = Vector3.Zero;
            float palmLen = 0f, tipLen = 0f;
            bool palmOk = false, tipOk = false;

            if (joints[JointType.HandLeft].TrackingState != TrackingState.NotTracked)
            {
                palmVec = GetServoVector(joints[JointType.HandLeft]) - wrist;
                palmLen = palmVec.Length();
                palmOk = palmLen >= MinPalmLength;
                if (palmOk && _isJointBaselineCalibrated && _calPalmLen > 0.01f &&
                    (palmLen < _calPalmLen * 0.50f || palmLen > _calPalmLen * 1.50f))
                {
                    palmOk = false;
                    _rejectedJumpCount++;
                }
            }

            if (joints[JointType.HandTipLeft].TrackingState != TrackingState.NotTracked)
            {
                tipVec = GetServoVector(joints[JointType.HandTipLeft]) - wrist;
                tipLen = tipVec.Length();
                tipOk = tipLen >= MinHandLength;
                if (tipOk && _isJointBaselineCalibrated && _calTipLen > 0.01f &&
                    (tipLen < _calTipLen * 0.50f || tipLen > _calTipLen * 1.50f))
                {
                    tipOk = false;
                    _rejectedJumpCount++;
                }
            }

            Vector3 handDir;
            if (palmOk && tipOk)
            {
                Vector3 blended = (PalmWeight * Vector3.Normalize(palmVec)) +
                                  ((1f - PalmWeight) * Vector3.Normalize(tipVec));
                if (blended.Length() < 0.1f) return;
                handDir = Vector3.Normalize(blended);
            }
            else if (palmOk)
            {
                handDir = Vector3.Normalize(palmVec);
            }
            else if (tipOk)
            {
                handDir = Vector3.Normalize(tipVec);
            }
            else
            {
                return;
            }

            // ---- Dorsal (back-of-hand) normal ----
            if (UseThumbForDorsalAxis)
            {
                bool thumbReliable =
                    joints[JointType.ThumbLeft].TrackingState == TrackingState.Tracked &&
                    body.HandLeftConfidence == TrackingConfidence.High;

                if (thumbReliable)
                {
                    Vector3 thumbVec = GetServoVector(joints[JointType.ThumbLeft]) - wrist;

                    if (thumbVec.Length() >= MinThumbLength)
                    {
                        Vector3 thumbDir = Vector3.Normalize(thumbVec);
                        Vector3 dorsalRaw = Vector3.Cross(handDir, thumbDir);
                        float sinAng = dorsalRaw.Length();

                        // Thumb must be a plausible angle (~15 to 75 deg) from the hand axis
                        if (sinAng > 0.25f && sinAng < 0.97f)
                        {
                            Vector3 cand = dorsalRaw / sinAng;

                            if (!_hasDorsal)
                            {
                                _lastValidDorsalNormal = cand;
                                _hasDorsal = true;
                                _dorsalRejectCount = 0;
                            }
                            else if (Vector3.Dot(cand, _lastValidDorsalNormal) > 0.3f) // reject flips
                            {
                                _lastValidDorsalNormal = Vector3.Normalize(
                                    0.85f * _lastValidDorsalNormal + 0.15f * cand);
                                _dorsalRejectCount = 0;
                            }
                            else if (++_dorsalRejectCount > 20) // sustained: real rotation, accept
                            {
                                _lastValidDorsalNormal = cand;
                                _dorsalRejectCount = 0;
                            }
                        }
                    }
                }
            }
            else
            {
                // Palm faces sensor => back of hand points away from it (+Z in Kinect camera space)
                _lastValidDorsalNormal = Vector3.UnitZ;
                _hasDorsal = true;
            }

            // ---- Orthonormal forearm reference frame ----
            Vector3 dorsalProj = _lastValidDorsalNormal -
                                 (Vector3.Dot(_lastValidDorsalNormal, forearmDir) * forearmDir);

            if (dorsalProj.Length() < 0.05f)
            {
                Vector3 fallbackUp = Math.Abs(Vector3.Dot(Vector3.UnitY, forearmDir)) < 0.9f
                    ? Vector3.UnitY
                    : Vector3.UnitZ;
                dorsalProj = fallbackUp - (Vector3.Dot(fallbackUp, forearmDir) * forearmDir);
            }

            Vector3 dorsalAxis = Vector3.Normalize(dorsalProj);
            Vector3 radialAxis = Vector3.Normalize(Vector3.Cross(dorsalAxis, forearmDir));

            float forwardComp = Vector3.Dot(handDir, forearmDir);
            float flexExtComp = -Vector3.Dot(handDir, dorsalAxis);
            float deviationComp = Vector3.Dot(handDir, radialAxis);

            // Raw angles
            float rawFlexExtDeg = (float)(Math.Atan2(flexExtComp, forwardComp) * (180.0 / Math.PI)) * FlexExtDirection;
            float rawDeviationDeg = (float)(Math.Atan2(deviationComp, forwardComp) * (180.0 / Math.PI)) * DeviationDirection;

            double kinDt = _kinematicsClock.Elapsed.TotalSeconds;
            _kinematicsClock.Restart();
            if (kinDt > 0.5)
            {
                _flexFilter.Reset();
                _devFilter.Reset();
                kinDt = dt;
            }
            kinDt = Math.Max(0.010, Math.Min(0.100, kinDt));

            // Filter the ANGLES (where noise is amplified), using real frame dt
            float flexF = (float)_flexFilter.Filter(rawFlexExtDeg, kinDt);
            float devF = (float)_devFilter.Filter(rawDeviationDeg, kinDt);

            // Calibration works on filtered angles BEFORE the neutral offset is applied
            HandleCalibration(flexF, devF, forearmLen, palmOk ? palmLen : 0f, tipOk ? tipLen : 0f);

            // Angles relative to the user's neutral pose
            float flexRel = flexF - _flexOffset;
            float devRel = devF - _devOffset;

            _currentFlexExtDeg = flexRel;
            _currentDeviationDeg = devRel;

            if (_requireCalibrationBeforeServo && !_isJointBaselineCalibrated)
            {
                _filteredFlexExtServo = FlexExtServoCenter;
                _filteredDeviationServo = DeviationServoCenter;
                _hasFilteredServos = true;
                SendServoAngles(FlexExtServoCenter, DeviationServoCenter);
                return;
            }

            _filteredFlexExtServo = MapCentered(
                flexRel, _flexMinIn, _flexMaxIn,
                FlexExtServoMin, FlexExtServoCenter, FlexExtServoMax);
            _filteredDeviationServo = MapCentered(
                devRel, _devMinIn, _devMaxIn,
                DeviationServoMin, DeviationServoCenter, DeviationServoMax);
            _hasFilteredServos = true;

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
            string elbow = FormatJointText("Left Elbow", joints[JointType.ElbowLeft]);
            string wristT = FormatJointText("Left Wrist", joints[JointType.WristLeft]);
            string thumb = FormatJointText("Left Thumb", joints[JointType.ThumbLeft]);
            string tip = FormatJointText("Left Fingertips", joints[JointType.HandTipLeft]);
            string servos = FormatWristServoText();
            UpdateBaselineLabel();

            UiPost(() =>
            {
                SetLabelTextIfChanged(_lblLeftElbow, elbow);
                SetLabelTextIfChanged(_lblLeftWrist, wristT);
                SetLabelTextIfChanged(_lblLeftThumb, thumb);
                SetLabelTextIfChanged(_lblLeftFingertips, tip);
                SetLabelTextIfChanged(_lblWristServos, servos);
            });
        }

        private void ClearJointDisplay()
        {
            string servos = FormatWristServoText();

            UiPost(() =>
            {
                SetLabelTextIfChanged(_lblLeftElbow, "Left Elbow\nNot Tracked");
                SetLabelTextIfChanged(_lblLeftWrist, "Left Wrist\nNot Tracked");
                SetLabelTextIfChanged(_lblLeftThumb, "Left Thumb\nNot Tracked");
                SetLabelTextIfChanged(_lblLeftFingertips, "Left Fingertips\nNot Tracked");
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
                "{0} ({1,-8})\nX: {2,7:F3} m\nY: {3,7:F3} m\nZ: {4,7:F3} m",
                title,
                joint.TrackingState,
                pos.X,
                pos.Y,
                pos.Z);
        }

        private string FormatWristServoText()
        {
            string portStatus;
            lock (_serialLock)
            {
                portStatus = (serialPort1 != null && serialPort1.IsOpen) ? serialPort1.PortName : "Disconnected";
            }

            string flexState = _currentFlexExtDeg > 5f ? "Flexion" : (_currentFlexExtDeg < -5f ? "Extension" : "Neutral");
            string devState = _currentDeviationDeg > 5f ? "Radial" : (_currentDeviationDeg < -5f ? "Ulnar" : "Neutral");

            return string.Format(
                CultureInfo.InvariantCulture,
                "Wrist Servos ({0})\nFlex/Ext : {1,6:F1} deg ({2})\nServo 1  : {3,3} deg (Pin 3)\nRad/Uln  : {4,6:F1} deg ({5})\nServo 2  : {6,3} deg (Pin 5)",
                portStatus,
                _currentFlexExtDeg,
                flexState,
                (int)Math.Round(_filteredFlexExtServo),
                _currentDeviationDeg,
                devState,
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
