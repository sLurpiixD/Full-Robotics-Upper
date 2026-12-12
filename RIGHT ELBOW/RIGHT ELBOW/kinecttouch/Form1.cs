using Emgu.CV;
using Emgu.CV.Structure;
using Microsoft.Kinect;
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.IO.Ports;
using System.Numerics;
using System.Runtime.InteropServices;
using System.Windows.Forms;

namespace head_control
{
    /// <summary>
    /// RIGHT ARM / RIGHT ELBOW controller.
    ///
    /// Only the right shoulder -> right elbow -> right wrist chain is used. The left arm is
    /// never read, and nothing is drawn, displayed or sent to the Arduino unless Kinect
    /// reports that right arm as Tracked.
    ///
    /// Serial protocol (unchanged from the original project):
    ///   "&lt;elbow&gt;,&lt;rotation&gt;\n"   integer servo degrees, e.g. "135,90"
    ///   E15 (DS5180SSG) = elbow pitch, i.e. flexion / extension
    ///   E07 (MG996R)    = elbow roll,  i.e. forearm pronation / supination
    /// </summary>
    public partial class Form1 : Form
    {
        // --- Kinect ---
        private KinectSensor _sensor;
        private MultiSourceFrameReader _reader;
        private BodyFrameReader _bodyReader;
        private Body[] _bodies;
        private Image<Bgr, byte> _kinectFrame;

        // --- Rate limits (UI and serial run on the Kinect callback thread) ---
        private readonly Stopwatch _servoSendStopwatch = Stopwatch.StartNew();
        private const int ServoSendIntervalMs = 20;          // ~50 Hz servo commands (low-latency roll)
        private readonly Stopwatch _positionDisplayStopwatch = Stopwatch.StartNew();
        private const int PositionDisplayIntervalMs = 100;   // ~10 Hz GUI text updates
        private readonly Stopwatch _servoDisplayStopwatch = Stopwatch.StartNew();

        // Servo output hysteresis. Kinect noise can flip a rounded target by one degree;
        // without this the servo is re-commanded constantly and visibly dithers.
        private const int ServoOutputDeadbandDeg = 2;

        private const double Epsilon = 1e-9;

        // --- HUD palette (dark game-UI styling) ---
        private static readonly Color HudCyan = Color.FromArgb(74, 220, 255);
        private static readonly Color HudMagenta = Color.FromArgb(255, 86, 158);
        private static readonly Color HudGreen = Color.FromArgb(77, 255, 157);
        private static readonly Color HudRed = Color.FromArgb(255, 91, 105);
        private static readonly Color HudAmber = Color.FromArgb(255, 190, 92);
        private static readonly Color HudTextDim = Color.FromArgb(118, 139, 170);

        // --- Full-screen / responsive layout ---
        // The HUD was laid out at this size. At run time every control is scaled from
        // these coordinates so the window can fill any monitor without clipping cards.
        private const int DesignClientWidth = 1707;
        private const int DesignClientHeight = 1009;

        private sealed class LayoutRecord
        {
            public Control Control;
            public Rectangle Bounds;
            public Size ParentDesignSize;
            public Font Font;
        }

        // Which signal the current roll angle was measured from. Hand landmarks are the
        // most reliable pronation cue; the wrist quaternion is only a fallback.
        private enum RollSource
        {
            None = 0,
            HandLandmarks = 1,
            WristOrientation = 2
        }

        // Frame that the forearm twist is measured against.
        //   ArmRelative : elbow hinge. Tracks pronation relative to the upper arm; this
        //                 is the natural feedback for a relative elbow servo.
        //   WorldFixed  : sensor/world up. Tracks the hand's absolute orientation in the
        //                 room, which also responds to raising or turning the arm.
        private enum RollReferenceMode
        {
            ArmRelative = 0,
            WorldFixed = 1
        }

        private readonly List<LayoutRecord> _layoutRecords = new List<LayoutRecord>();
        private readonly List<Font> _scaledFonts = new List<Font>();
        private float _appliedFontScale = 1f;
        private Rectangle _restoreBounds = Rectangle.Empty;
        private bool _isFullScreen;
        private Button _fullScreenButton;
        private Panel _serialPanel;

        // --- RIGHT ELBOW servo output calibration (carried over from the old rig) ---
        // Human elbow range used for the mapping. The lower bound is 5, not 0, because
        // Kinect joint noise reads a few degrees of bend on a straight arm; clamping that
        // to the flat servo position keeps the robot arm from creeping off its stop.
        private const float ElbowBendInputMinDeg = 5f;
        private const float ElbowBendInputMaxDeg = 145f;
        // Narrower input span gives the roll servo more gain while staying inside
        // the requested 10-90 degree mechanical output range.
        private const float ForearmRotationInputMinDeg = -40f;
        private const float ForearmRotationInputMaxDeg = 40f;

        // Demo-corrected E15 mapping: 10 = straight, 150 = fully bent.
        // Human extension drives 10; human flexion drives 150, so the robot follows
        // the real elbow instead of moving the opposite way.
        private const int ElbowServoStraightDeg = 10;
        private const int ElbowServoBendMaxDeg = 150;
        private const int ElbowServoBendMinDeg = 150;

        // E07 roll is limited to a 10-90 degree servo range (50 degrees is neutral).
        private const int ForearmServoMinDeg = 10;
        private const int ForearmServoMaxDeg = 90;
        private const int ElbowServoDirection = 1;
        private const int ForearmServoDirection = 1;

        private const float ElbowSmoothing = 0.75f;

        // --- ELBOW ROLL (forearm pronation / supination) tuning ---
        // Roll is measured between an arm-attached reference axis (elbow hinge) and a
        // hand-attached reference axis (thumb <-> fingertip). Both are projected onto the
        // plane perpendicular to the forearm, so the measurement is relative to the arm
        // rather than to the world. That is what stops ordinary arm/body motion from
        // being reported as forearm roll.
        private const float RollDirectionFilterWeight = 0.32f; // forearm/upper-arm axis low-pass
        private const float RollReferenceFilterWeight = 0.35f; // arm reference axis low-pass
        private const float RollHandFilterWeight = 0.45f;      // hand reference axis low-pass
        private const float RollMeasurementSmoothing = 0.50f;  // new-sample weight for the angle
        private const float RollMaxStepPerFrameDeg = 22f;      // rejects tracking teleports
        private const float RollHingeSingularity = 0.18f;      // |sin(bend)| below this: arm too straight
        private const float RollMinPerpendicularRatio = 0.22f; // projectable fraction of a reference axis
        private const float RollStraightArmAxisStepDeg = 2.5f; // straight-elbow motion gate (~75 deg/s)
        private const int   RollMedianWindow = 5;              // spike-rejecting median filter
        private const int   NeutralCalibrationFrames = 18;     // ~0.6 s at 30 fps, averaged for a stable zero
        private const float NeutralCalibrationMaxDeviationDeg = 10f; // restart if movement exceeds this

        // Reference frame used by E07. Start with ArmRelative (pronation about the elbow)
        // and press Ctrl+M at run time to switch to WorldFixed for an A/B comparison.
        private const RollReferenceMode DefaultRollReferenceMode = RollReferenceMode.ArmRelative;

        private const string DefaultArduinoPortName = "COM14";

        // --- Right-arm measurement / filter state ---
        private float _elbowBendDeg;                 // human bend, degrees (GUI PITCH)
        private float _forearmRotationDeg;           // human twist, degrees (GUI ROLL)
        private bool _elbowInitialized;

        // Roll detection state. The twist is measured between an arm-attached reference
        // axis and a hand-attached reference axis, both perpendicular to the forearm.
        private System.Numerics.Vector3 _forearmDirFiltered = System.Numerics.Vector3.Zero;
        private System.Numerics.Vector3 _upperArmDirFiltered = System.Numerics.Vector3.Zero;
        private System.Numerics.Vector3 _upperRollRef = System.Numerics.Vector3.Zero; // arm-attached axis
        private System.Numerics.Vector3 _handRollRef = System.Numerics.Vector3.Zero;  // hand-attached axis
        private readonly List<float> _rollMedianWindow = new List<float>();
        private RollSource _rollSource = RollSource.None;
        private RollSource _pendingRollSource = RollSource.None;
        private int _pendingRollSourceFrames;
        private RollReferenceMode _rollReferenceMode = DefaultRollReferenceMode;
        private bool _hasNeutralTwist;
        private float _neutralTwistDeg;
        private double _neutralSampleSin;
        private double _neutralSampleCos;
        private int _neutralSampleCount;
        private float _lastRawRollDeg;
        private bool _hasLastRawRoll;
        private System.Numerics.Vector3 _prevForearmDirRaw = System.Numerics.Vector3.Zero;
        private bool _hasPrevForearmDirRaw;

        // --- Persistent right-arm overlay ---
        // The other joints are stored as offsets from the shoulder. If tracking drops
        // for a moment, the last offsets stay attached to the shoulder so the drawn
        // chain does not blink out during movement.
        private readonly object _frameLock = new object();
        private Point? _overlayShoulder;
        private Point? _overlayElbowOffset;
        private Point? _overlayWristOffset;
        private Point? _overlayHandOffset;
        private Point? _overlayThumbOffset;
        private Point? _overlayHandTipOffset;

        private int _lastSentElbow = -1;
        private int _lastSentForearm = -1;
        private DateTime _serialReadyAt = DateTime.MinValue;

        // --- Right-arm presence ---
        private bool _rightArmTracked;
        private bool _readoutsCleared = true;
        private ulong _trackedBodyId = ulong.MaxValue;

        // --- Serial port panel (created at runtime) ---
        private ComboBox _cboComPort;
        private Label _lblSerialStatus;
        private Label _lblTrackingStatus;
        private Label _lblAngleReadout;
        private readonly object _serialLock = new object();

        public Form1()
        {
            // The Kinect callbacks update WinForms controls directly, as in the original
            // project. Allow that from the very first frame.
            CheckForIllegalCrossThreadCalls = false;
            SetStyle(ControlStyles.OptimizedDoubleBuffer | ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint, true);

            InitializeComponent();
            ApplyHudTheme();
            BuildSerialPortPanel();
            SetupFullScreenHud();
            InitializeKinect();

            // Connect automatically only when the preferred port is actually present.
            if (_cboComPort != null && _cboComPort.Items.Contains(DefaultArduinoPortName))
            {
                _cboComPort.SelectedItem = DefaultArduinoPortName;
                OpenSerialPort(DefaultArduinoPortName);
            }
        }

        private void Form1_Load(object sender, EventArgs e)
        {
            CheckForIllegalCrossThreadCalls = false;
            EnterFullScreen();
        }

        // ------------------------------------------------------------------
        // HUD styling - owner-drawn panels give the WinForms UI the same
        // dark, layered "game HUD" feel as the reference image.
        // ------------------------------------------------------------------

        private void ApplyHudTheme()
        {
            tabPage1.BackColor = Color.FromArgb(6, 8, 15);
            BackColor = Color.FromArgb(4, 5, 10);

            pnlHeader.Paint += PaintHeader;
            pnlBadge.Paint += (s, e) => PaintBadge(s, e, HudMagenta);
            pnlCameraFrame.Paint += PaintCameraFrame;

            HookCard(grpRightShoulder, HudCyan, Color.FromArgb(18, 35, 62));
            HookCard(grpRightElbow, HudMagenta, Color.FromArgb(30, 18, 48));
            HookCard(grpRightWrist, Color.FromArgb(138, 148, 255), Color.FromArgb(18, 24, 54));
            HookCard(pnlPitchCard, Color.FromArgb(255, 116, 92), Color.FromArgb(48, 17, 26));
            HookCard(pnlRollCard, Color.FromArgb(72, 201, 255), Color.FromArgb(12, 36, 58));

            HookStatBox(pnlShoulderX, HudCyan);
            HookStatBox(pnlShoulderY, HudCyan);
            HookStatBox(pnlShoulderZ, HudCyan);
            HookStatBox(pnlWristX, Color.FromArgb(138, 148, 255));
            HookStatBox(pnlWristY, Color.FromArgb(138, 148, 255));
            HookStatBox(pnlWristZ, Color.FromArgb(138, 148, 255));

            txtRightElbowPitch.BackColor = Color.FromArgb(28, 10, 17);
            txtRightElbowPitch.ForeColor = HudAmber;
            txtRightElbowRoll.BackColor = Color.FromArgb(9, 26, 40);
            txtRightElbowRoll.ForeColor = Color.FromArgb(108, 226, 255);
        }

        // ------------------------------------------------------------------
        // Full-screen HUD setup. The form stays borderless for the game-UI look,
        // but F11 / the header button / a header double-click maximize or restore it.
        // ------------------------------------------------------------------

        private void SetupFullScreenHud()
        {
            KeyPreview = true;
            KeyDown += Form1_KeyDown;
            Resize += (s, e) => ApplyResponsiveLayout();
            Shown += (s, e) => BeginInvoke(new Action(() =>
            {
                EnterFullScreen();
                ApplyResponsiveLayout();
            }));

            _fullScreenButton = new Button
            {
                Text = "FULL SCREEN [F11]",
                Location = new Point(1174, 18),
                Size = new Size(218, 34),
                FlatStyle = FlatStyle.Flat,
                BackColor = Color.FromArgb(20, 38, 62),
                ForeColor = HudCyan,
                Font = new Font("Segoe UI", 8.5F, FontStyle.Bold)
            };
            _fullScreenButton.FlatAppearance.BorderColor = HudCyan;
            _fullScreenButton.FlatAppearance.MouseOverBackColor = Color.FromArgb(30, 62, 92);
            _fullScreenButton.Click += (s, e) => ToggleFullScreen();
            pnlHeader.Controls.Add(_fullScreenButton);

            pnlHeader.MouseDoubleClick += (s, e) => ToggleFullScreen();
            lblHeaderTitle.MouseDoubleClick += (s, e) => ToggleFullScreen();
            lblHeaderSubtitle.MouseDoubleClick += (s, e) => ToggleFullScreen();

            // Capture the designer coordinates before the first maximize, including
            // the serial panel that is created in code.
            CaptureLayout(tabPage1);
            ApplyResponsiveLayout();
        }

        private void CaptureLayout(Control parent)
        {
            foreach (Control child in parent.Controls)
            {
                _layoutRecords.Add(new LayoutRecord
                {
                    Control = child,
                    Bounds = child.Bounds,
                    ParentDesignSize = parent.ClientSize,
                    Font = child.Font
                });

                if (child.Controls.Count > 0) CaptureLayout(child);
            }
        }

        private void ApplyResponsiveLayout()
        {
            if (_layoutRecords.Count == 0 || ClientSize.Width <= 0 || ClientSize.Height <= 0) return;

            int w = ClientSize.Width;
            int h = ClientSize.Height;
            float sx = (float)w / DesignClientWidth;
            float sy = (float)h / DesignClientHeight;
            if (sx <= 0 || sy <= 0) return;

            // Remap the five main panels to the actual window edges instead of only
            // scaling the old 1707x1009 canvas. This removes empty margins on any screen.
            int margin = Math.Max(10, ScaleDesignValue(21, sx));
            int gap = Math.Max(10, ScaleDesignValue(16, sx));
            int headerH = Math.Max(62, Math.Min(90, ScaleDesignValue(69, sy)));
            int contentTop = headerH + gap;

            int rightW = Math.Max(320, ScaleDesignValue(619, sx));
            int cameraW = Math.Max(260, w - rightW - margin * 3);
            if (cameraW < 260)
            {
                cameraW = Math.Max(220, (int)(w * 0.55));
                rightW = Math.Max(200, w - cameraW - margin * 3);
            }

            int rightX = margin + cameraW + gap;
            if (rightX + rightW > w - margin) rightW = w - margin - rightX;

            int cameraH = Math.Max(200, h - contentTop - margin);
            int shoulderH = Math.Max(100, ScaleDesignValue(155, sy));
            int wristH = shoulderH;
            int rowGap = Math.Max(10, ScaleDesignValue(15, sy));
            int elbowRoom = cameraH - shoulderH - wristH - rowGap * 2;
            if (elbowRoom < 180)
            {
                shoulderH = Math.Max(80, (int)(shoulderH * 0.75f));
                wristH = shoulderH;
                elbowRoom = cameraH - shoulderH - wristH - rowGap * 2;
            }
            int elbowH = Math.Max(120, elbowRoom);

            int serialH = Math.Max(72, Math.Min(110, ScaleDesignValue(96, sy)));

            PlaceTopLevel(pnlHeader, new Rectangle(0, 0, w, headerH));
            PlaceTopLevel(pnlCameraFrame, new Rectangle(margin, contentTop, cameraW, cameraH));
            PlaceTopLevel(grpRightShoulder, new Rectangle(rightX, contentTop, rightW, shoulderH));
            PlaceTopLevel(grpRightElbow, new Rectangle(
                rightX, contentTop + shoulderH + rowGap, rightW, elbowH));
            PlaceTopLevel(grpRightWrist, new Rectangle(
                rightX, contentTop + shoulderH + rowGap + elbowH + rowGap, rightW, wristH));
            PlaceTopLevel(_serialPanel, new Rectangle(
                margin + gap, contentTop + cameraH - serialH - gap, cameraW - gap * 2, serialH));

            // Shrink type on smaller screens; never enlarge past the designed size.
            float fontScale = Math.Min(sx, sy);
            if (fontScale > 1f) fontScale = 1f;
            if (fontScale < 0.72f) fontScale = 0.72f;

            bool fontsChanged = Math.Abs(fontScale - _appliedFontScale) > 0.02f;
            if (fontsChanged)
            {
                foreach (Font font in _scaledFonts) font.Dispose();
                _scaledFonts.Clear();
                _appliedFontScale = fontScale;
            }

            SuspendLayout();
            foreach (LayoutRecord record in _layoutRecords)
            {
                if (record.Control == null || record.Control.IsDisposed || record.Control.Parent == null) continue;

                // Top-level panels were placed explicitly above. Nested controls scale
                // against their own parent's new size.
                if (record.Control.Parent == tabPage1) continue;

                Size parentSize = record.Control.Parent.ClientSize;
                float psx = record.ParentDesignSize.Width > 0
                    ? (float)parentSize.Width / record.ParentDesignSize.Width : 1f;
                float psy = record.ParentDesignSize.Height > 0
                    ? (float)parentSize.Height / record.ParentDesignSize.Height : 1f;
                if (psx <= 0 || psy <= 0) continue;

                record.Control.Bounds = new Rectangle(
                    ScaleDesignValue(record.Bounds.X, psx),
                    ScaleDesignValue(record.Bounds.Y, psy),
                    Math.Max(1, ScaleDesignValue(record.Bounds.Width, psx)),
                    Math.Max(1, ScaleDesignValue(record.Bounds.Height, psy)));

                if (fontsChanged && record.Font != null)
                {
                    float size = Math.Max(6.5f, record.Font.SizeInPoints * fontScale);
                    Font scaled = new Font(record.Font.FontFamily, size, record.Font.Style);
                    record.Control.Font = scaled;
                    _scaledFonts.Add(scaled);
                }
            }

            // Keep the badge and full-screen button pinned to the header's right edge.
            if (pnlBadge.Parent == pnlHeader && _fullScreenButton != null)
            {
                float hsx = (float)pnlHeader.ClientSize.Width / DesignClientWidth;
                float hsy = (float)pnlHeader.ClientSize.Height / 69f;
                int badgeW = Math.Max(120, ScaleDesignValue(259, hsx));
                int badgeH = Math.Max(28, ScaleDesignValue(42, hsy));
                int buttonW = Math.Max(120, ScaleDesignValue(218, hsx));
                int buttonH = Math.Max(26, ScaleDesignValue(34, hsy));

                pnlBadge.Bounds = new Rectangle(
                    pnlHeader.ClientSize.Width - margin - badgeW,
                    (pnlHeader.ClientSize.Height - badgeH) / 2,
                    badgeW,
                    badgeH);
                _fullScreenButton.Bounds = new Rectangle(
                    pnlBadge.Left - gap - buttonW,
                    (pnlHeader.ClientSize.Height - buttonH) / 2,
                    buttonW,
                    buttonH);
            }

            ResumeLayout(true);
        }

        private static void PlaceTopLevel(Control control, Rectangle bounds)
        {
            if (control != null && !control.IsDisposed) control.Bounds = bounds;
        }

        private static int ScaleDesignValue(int value, float factor)
        {
            return (int)Math.Round(value * factor);
        }

        private void ToggleFullScreen()
        {
            if (_isFullScreen) ExitFullScreen();
            else EnterFullScreen();
        }

        private void EnterFullScreen()
        {
            if (_isFullScreen) return;

            if (_restoreBounds == Rectangle.Empty)
            {
                Rectangle area = Screen.FromControl(this).WorkingArea;
                int width = Math.Min(DesignClientWidth, area.Width);
                int height = Math.Min(DesignClientHeight, area.Height);
                _restoreBounds = new Rectangle(
                    area.Left + (area.Width - width) / 2,
                    area.Top + (area.Height - height) / 2,
                    width,
                    height);
            }

            FormBorderStyle = FormBorderStyle.None;
            WindowState = FormWindowState.Maximized;
            _isFullScreen = true;
            UpdateFullScreenButton();
            ApplyResponsiveLayout();
        }

        private void ExitFullScreen()
        {
            if (!_isFullScreen) return;

            WindowState = FormWindowState.Normal;
            Bounds = _restoreBounds;
            _isFullScreen = false;
            UpdateFullScreenButton();
            ApplyResponsiveLayout();
        }

        private void UpdateFullScreenButton()
        {
            if (_fullScreenButton != null && !_fullScreenButton.IsDisposed)
            {
                _fullScreenButton.Text = _isFullScreen ? "RESTORE [F11]" : "FULL SCREEN [F11]";
            }
        }

        private void Form1_KeyDown(object sender, KeyEventArgs e)
        {
            if (e.KeyCode == Keys.F11)
            {
                e.Handled = true;
                e.SuppressKeyPress = true;
                ToggleFullScreen();
            }
            else if (e.KeyCode == Keys.Escape && _isFullScreen)
            {
                e.Handled = true;
                e.SuppressKeyPress = true;
                ExitFullScreen();
            }
            else if (e.KeyCode == Keys.R && (e.Control || e.Shift))
            {
                // Ctrl+R / Shift+R re-captures the current right-arm pose as the roll
                // neutral. This is the quick way to re-zero between test runs.
                e.Handled = true;
                e.SuppressKeyPress = true;
                ResetRollTracking();
            }
            else if (e.KeyCode == Keys.M && e.Control)
            {
                // Ctrl+M toggles the roll reference frame. Switching frames changes the
                // meaning of the zero, so re-capture it immediately.
                e.Handled = true;
                e.SuppressKeyPress = true;
                _rollReferenceMode = _rollReferenceMode == RollReferenceMode.ArmRelative
                    ? RollReferenceMode.WorldFixed
                    : RollReferenceMode.ArmRelative;
                ResetRollTracking();
            }
        }

        private static void HookCard(Panel panel, Color accent, Color gradientTop)
        {
            panel.BackColor = Color.Transparent;
            panel.Paint += (s, e) => PaintCard(s, e, accent, gradientTop);
        }

        private static void HookStatBox(Panel panel, Color accent)
        {
            panel.BackColor = Color.Transparent;
            panel.Paint += (s, e) => PaintStatBox(s, e, accent);
        }

        private static GraphicsPath RoundedRect(Rectangle bounds, int radius)
        {
            int r = Math.Max(1, Math.Min(radius, Math.Min(bounds.Width, bounds.Height) / 2));
            var path = new GraphicsPath();
            path.AddArc(bounds.X, bounds.Y, r * 2, r * 2, 180, 90);
            path.AddArc(bounds.Right - r * 2, bounds.Y, r * 2, r * 2, 270, 90);
            path.AddArc(bounds.Right - r * 2, bounds.Bottom - r * 2, r * 2, r * 2, 0, 90);
            path.AddArc(bounds.X, bounds.Bottom - r * 2, r * 2, r * 2, 90, 90);
            path.CloseFigure();
            return path;
        }

        private static void PaintCard(object sender, PaintEventArgs e, Color accent, Color gradientTop)
        {
            var panel = (Panel)sender;
            Rectangle r = new Rectangle(0, 0, panel.Width - 1, panel.Height - 1);
            if (r.Width <= 0 || r.Height <= 0) return;

            e.Graphics.SmoothingMode = SmoothingMode.AntiAlias;
            using (GraphicsPath path = RoundedRect(r, 10))
            {
                using (var brush = new LinearGradientBrush(
                    r, gradientTop, Color.FromArgb(9, 13, 24), 90f))
                {
                    e.Graphics.FillPath(brush, path);
                }

                using (var pen = new Pen(Color.FromArgb(120, accent.R, accent.G, accent.B), 1.5f))
                {
                    e.Graphics.DrawPath(pen, path);
                }

                e.Graphics.SetClip(path);
                using (var top = new LinearGradientBrush(
                    new Rectangle(r.X, r.Y, r.Width, 5),
                    Color.FromArgb(210, accent.R, accent.G, accent.B),
                    Color.FromArgb(0, accent.R, accent.G, accent.B),
                    0f))
                {
                    e.Graphics.FillRectangle(top, r.X, r.Y, r.Width, 4);
                }
                e.Graphics.ResetClip();
            }
        }

        private static void PaintStatBox(object sender, PaintEventArgs e, Color accent)
        {
            var panel = (Panel)sender;
            Rectangle r = new Rectangle(0, 0, panel.Width - 1, panel.Height - 1);
            if (r.Width <= 0 || r.Height <= 0) return;

            e.Graphics.SmoothingMode = SmoothingMode.AntiAlias;
            using (GraphicsPath path = RoundedRect(r, 6))
            {
                using (var brush = new LinearGradientBrush(
                    r, Color.FromArgb(17, 28, 48), Color.FromArgb(9, 15, 27), 90f))
                {
                    e.Graphics.FillPath(brush, path);
                }
                using (var pen = new Pen(Color.FromArgb(95, accent.R, accent.G, accent.B)))
                {
                    e.Graphics.DrawPath(pen, path);
                }
            }

            using (var pen = new Pen(Color.FromArgb(180, accent.R, accent.G, accent.B), 2))
            {
                e.Graphics.DrawLine(pen, 8, r.Bottom - 4, r.Width - 8, r.Bottom - 4);
            }
        }

        private static void PaintHeader(object sender, PaintEventArgs e)
        {
            var panel = (Panel)sender;
            Rectangle r = panel.ClientRectangle;
            if (r.Width <= 0 || r.Height <= 0) return;

            using (var brush = new LinearGradientBrush(
                r, Color.FromArgb(31, 13, 54), Color.FromArgb(7, 18, 36), 0f))
            {
                e.Graphics.FillRectangle(brush, r);
            }

            e.Graphics.SmoothingMode = SmoothingMode.AntiAlias;
            using (var pen = new Pen(Color.FromArgb(22, 180, 120, 255), 2))
            {
                for (int i = 0; i < 9; i++)
                {
                    int x = r.Width - 260 + i * 34;
                    e.Graphics.DrawLine(pen, x, 0, x - 110, r.Height);
                }
            }

            using (var line = new Pen(HudCyan, 2))
            {
                e.Graphics.DrawLine(line, 0, r.Height - 2, r.Width, r.Height - 2);
            }
        }

        private static void PaintBadge(object sender, PaintEventArgs e, Color accent)
        {
            var panel = (Panel)sender;
            Rectangle r = new Rectangle(0, 0, panel.Width - 1, panel.Height - 1);
            if (r.Width <= 0 || r.Height <= 0) return;

            e.Graphics.SmoothingMode = SmoothingMode.AntiAlias;
            using (GraphicsPath path = RoundedRect(r, 7))
            {
                using (var brush = new LinearGradientBrush(
                    r, Color.FromArgb(120, 27, 62), Color.FromArgb(58, 18, 48), 0f))
                {
                    e.Graphics.FillPath(brush, path);
                }
                using (var pen = new Pen(accent, 1.5f))
                {
                    e.Graphics.DrawPath(pen, path);
                }
            }
        }

        private static void PaintCameraFrame(object sender, PaintEventArgs e)
        {
            var panel = (Panel)sender;
            Rectangle r = new Rectangle(0, 0, panel.Width - 1, panel.Height - 1);

            using (var brush = new SolidBrush(Color.FromArgb(10, 14, 24)))
            {
                e.Graphics.FillRectangle(brush, r);
            }

            using (var grid = new Pen(Color.FromArgb(16, 74, 220, 255)))
            {
                for (int x = 20; x < r.Width; x += 40)
                    e.Graphics.DrawLine(grid, x, 36, x, r.Height - 8);
                for (int y = 76; y < r.Height - 8; y += 40)
                    e.Graphics.DrawLine(grid, 8, y, r.Width - 8, y);
            }

            using (var border = new Pen(Color.FromArgb(110, 74, 220, 255), 1.5f))
            {
                e.Graphics.DrawRectangle(border, r);
            }

            using (var corner = new Pen(HudCyan, 3))
            {
                int c = 26;
                e.Graphics.DrawLine(corner, 0, c, 0, 0);
                e.Graphics.DrawLine(corner, 0, 0, c, 0);
                e.Graphics.DrawLine(corner, r.Width - c, 0, r.Width, 0);
                e.Graphics.DrawLine(corner, r.Width, 0, r.Width, c);
                e.Graphics.DrawLine(corner, 0, r.Height - c, 0, r.Height);
                e.Graphics.DrawLine(corner, 0, r.Height, c, r.Height);
                e.Graphics.DrawLine(corner, r.Width - c, r.Height, r.Width, r.Height);
                e.Graphics.DrawLine(corner, r.Width, r.Height - c, r.Width, r.Height);
            }
        }

        private static void PaintSerialPanel(object sender, PaintEventArgs e)
        {
            var panel = (Panel)sender;
            Rectangle r = new Rectangle(0, 0, panel.Width - 1, panel.Height - 1);
            if (r.Width <= 0 || r.Height <= 0) return;

            e.Graphics.SmoothingMode = SmoothingMode.AntiAlias;
            using (GraphicsPath path = RoundedRect(r, 8))
            {
                using (var brush = new LinearGradientBrush(
                    r, Color.FromArgb(20, 27, 48), Color.FromArgb(8, 12, 22), 90f))
                {
                    e.Graphics.FillPath(brush, path);
                }
                using (var pen = new Pen(Color.FromArgb(120, 74, 220, 255), 1.5f))
                {
                    e.Graphics.DrawPath(pen, path);
                }
            }

            using (var line = new Pen(HudMagenta, 2))
            {
                e.Graphics.DrawLine(line, 10, 3, r.Width - 10, 3);
            }
        }

        // ------------------------------------------------------------------
        // Kinect setup and frame handling
        // ------------------------------------------------------------------

        private void InitializeKinect()
        {
            _sensor = KinectSensor.GetDefault();
            if (_sensor == null) return;

            _sensor.Open();

            // Allocate buffers before subscribing so an immediate frame cannot run the
            // handlers with null state.
            _bodies = new Body[_sensor.BodyFrameSource.BodyCount];
            _kinectFrame = new Image<Bgr, byte>(new Size(1920, 1080));

            _reader = _sensor.OpenMultiSourceFrameReader(FrameSourceTypes.Color | FrameSourceTypes.Depth);
            _reader.MultiSourceFrameArrived += MultiSourceFrameArrived;

            _bodyReader = _sensor.BodyFrameSource.OpenReader();
            _bodyReader.FrameArrived += BodyFrameArrived;
        }

        private void MultiSourceFrameArrived(object sender, MultiSourceFrameArrivedEventArgs e)
        {
            var reference = e.FrameReference.AcquireFrame();
            if (reference == null) return;

            ProcessColorFrame(reference.ColorFrameReference.AcquireFrame());
            ProcessDepthFrame(reference.DepthFrameReference.AcquireFrame());
        }

        private void ProcessColorFrame(ColorFrame frame)
        {
            if (frame == null) return;
            using (frame)
            {
                int width = frame.FrameDescription.Width;
                int height = frame.FrameDescription.Height;
                var bitmap = new Bitmap(width, height, PixelFormat.Format32bppRgb);
                var data = new byte[width * height * 4];
                frame.CopyConvertedFrameDataToArray(data, ColorImageFormat.Bgra);

                var bitmapData = bitmap.LockBits(
                    new Rectangle(0, 0, width, height), ImageLockMode.WriteOnly, bitmap.PixelFormat);
                Marshal.Copy(data, 0, bitmapData.Scan0, data.Length);
                bitmap.UnlockBits(bitmapData);

                bitmap.RotateFlip(RotateFlipType.Rotate180FlipXY);

                // Re-apply the last right-arm pose to every fresh color frame. This
                // prevents the overlay from disappearing between body frames.
                lock (_frameLock)
                {
                    _kinectFrame = new Image<Bgr, byte>(bitmap);
                    DrawStoredRightArmOverlay();
                    imageBox2.Image = _kinectFrame;
                }
            }
        }

        private void ProcessDepthFrame(DepthFrame frame)
        {
            if (frame == null) return;
            using (frame)
            {
                // Depth is not used by the elbow controller.
            }
        }

        private void BodyFrameArrived(object sender, BodyFrameArrivedEventArgs e)
        {
            using (BodyFrame bodyFrame = e.FrameReference.AcquireFrame())
            {
                if (bodyFrame == null) return;

                bodyFrame.GetAndRefreshBodyData(_bodies);

                // Pick the first body whose RIGHT arm is actually tracked. The left arm
                // cannot satisfy this test, so it can never drive the GUI or the servos.
                Body body = FindBodyWithRightArm();

                if (body != null)
                {
                    _rightArmTracked = true;
                    _readoutsCleared = false;

                    lock (_frameLock)
                    {
                        DrawRightArmSkeleton(body);
                        imageBox2.Image = _kinectFrame;
                    }

                    CalculateRightElbowServoAngles(body);
                    UpdateRightArmReadout(body);
                    SendServoAngles();
                }
                else
                {
                    // Keep the last right-arm pose visible, but send nothing new.
                    OnRightArmLost();
                }
            }
        }

        private Body FindBodyWithRightArm()
        {
            if (_bodies == null) return null;

            Body best = null;
            float bestDistance = float.MaxValue;

            foreach (Body body in _bodies)
            {
                if (body == null || !body.IsTracked) continue;

                var joints = body.Joints;
                if (joints[JointType.ShoulderRight].TrackingState != TrackingState.Tracked ||
                    joints[JointType.ElbowRight].TrackingState != TrackingState.Tracked ||
                    joints[JointType.WristRight].TrackingState != TrackingState.Tracked)
                {
                    continue;
                }

                // Stay locked to the same skeleton between frames. If that skeleton is
                // gone, take the one nearest the sensor, so a person standing behind the
                // operator cannot drive the arm.
                if (body.TrackingId == _trackedBodyId) return body;

                CameraSpacePoint spine = joints[JointType.SpineMid].Position;
                float distance = spine.X * spine.X + spine.Y * spine.Y + spine.Z * spine.Z;
                if (distance < bestDistance)
                {
                    bestDistance = distance;
                    best = body;
                }
            }

            if (best != null) _trackedBodyId = best.TrackingId;
            return best;
        }

        private void OnRightArmLost()
        {
            if (_rightArmTracked)
            {
                // Force a clean re-acquisition: no stale smoothing, no stale neutral
                // reference, and the next valid frame is sent even if the angle is the
                // same as before the arm disappeared.
                _elbowInitialized = false;
                ResetRollTracking();
                _trackedBodyId = ulong.MaxValue;
                _lastSentElbow = -1;
                _lastSentForearm = -1;
                _rightArmTracked = false;
            }

            // Hold the last joint reference and readouts on screen. Serial output is
            // still gated by FindBodyWithRightArm(), so no values are sent while lost.
            if (_lblTrackingStatus != null && !_lblTrackingStatus.IsDisposed &&
                !_lblTrackingStatus.Text.StartsWith("RIGHT ARM: NOT DETECTED", StringComparison.Ordinal))
            {
                _lblTrackingStatus.Text = "RIGHT ARM: NOT DETECTED // LAST POSE HELD // NO VALUES SENT";
                _lblTrackingStatus.ForeColor = HudRed;
            }
        }

        private void ClearArmReadouts()
        {
            if (_readoutsCleared) return;
            _readoutsCleared = true;

            txtRightShoulderX.Text = txtRightShoulderY.Text = txtRightShoulderZ.Text = "--";
            txtRightWristX.Text = txtRightWristY.Text = txtRightWristZ.Text = "--";
            txtRightElbowPosition.Text = "--";
            txtRightElbowPitch.Text = "--";
            txtRightElbowRoll.Text = "--";

            if (_lblAngleReadout != null && !_lblAngleReadout.IsDisposed)
                _lblAngleReadout.Text = "PITCH  --.- deg  ->  SERVO ---\r\nROLL   --.- deg  ->  SERVO ---";
        }

        // ------------------------------------------------------------------
        // Right-arm-only skeleton overlay
        // ------------------------------------------------------------------

        private void DrawRightArmSkeleton(Body body)
        {
            var joints = body.Joints;

            Point shoulder;
            if (!TryMapJoint(joints[JointType.ShoulderRight], out shoulder)) return;

            // The shoulder is the anchor. Every other joint is stored as an offset from
            // it, so a brief tracking loss elsewhere keeps the chain attached.
            _overlayShoulder = shoulder;
            UpdateOverlayOffset(joints[JointType.ElbowRight], shoulder, ref _overlayElbowOffset);
            UpdateOverlayOffset(joints[JointType.WristRight], shoulder, ref _overlayWristOffset);
            UpdateOverlayOffset(joints[JointType.HandRight], shoulder, ref _overlayHandOffset);
            UpdateOverlayOffset(joints[JointType.ThumbRight], shoulder, ref _overlayThumbOffset);
            UpdateOverlayOffset(joints[JointType.HandTipRight], shoulder, ref _overlayHandTipOffset);

            DrawStoredRightArmOverlay();
        }

        private void UpdateOverlayOffset(Joint joint, Point shoulder, ref Point? offset)
        {
            Point point;
            if (TryMapJoint(joint, out point))
                offset = new Point(point.X - shoulder.X, point.Y - shoulder.Y);
            // If not tracked, keep the last offset relative to the shoulder.
        }

        private bool TryMapJoint(Joint joint, out Point point)
        {
            point = Point.Empty;
            if (joint.TrackingState != TrackingState.Tracked || _sensor == null || _kinectFrame == null)
                return false;

            ColorSpacePoint mapped = _sensor.CoordinateMapper.MapCameraPointToColorSpace(joint.Position);
            if (float.IsNaN(mapped.X) || float.IsNaN(mapped.Y) ||
                float.IsInfinity(mapped.X) || float.IsInfinity(mapped.Y))
                return false;

            int x = Math.Max(0, Math.Min(_kinectFrame.Width - 1, (int)Math.Round(mapped.X)));
            int y = Math.Max(0, Math.Min(_kinectFrame.Height - 1, (int)Math.Round(mapped.Y)));
            point = new Point(x, y);
            return true;
        }

        private void DrawStoredRightArmOverlay()
        {
            if (_kinectFrame == null || !_overlayShoulder.HasValue) return;

            Point shoulder = _overlayShoulder.Value;
            if (!_overlayElbowOffset.HasValue) return;
            Point elbow = AddOffset(shoulder, _overlayElbowOffset);
            DrawOverlaySegment(shoulder, elbow);

            if (!_overlayWristOffset.HasValue) return;
            Point wrist = AddOffset(shoulder, _overlayWristOffset);
            DrawOverlaySegment(elbow, wrist);

            if (_overlayHandOffset.HasValue)
                DrawOverlaySegment(wrist, AddOffset(shoulder, _overlayHandOffset));
            if (_overlayThumbOffset.HasValue)
                DrawOverlaySegment(wrist, AddOffset(shoulder, _overlayThumbOffset));

            // The thumb-to-fingertip (lateral hand) axis is the reference that drives roll.
            // Draw it in green so the operator can see what the measurement is using.
            if (_overlayThumbOffset.HasValue && _overlayHandTipOffset.HasValue)
            {
                DrawOverlayReferenceSegment(
                    AddOffset(shoulder, _overlayThumbOffset),
                    AddOffset(shoulder, _overlayHandTipOffset));
            }
        }

        private static Point AddOffset(Point origin, Point? offset)
        {
            if (!offset.HasValue) return origin;
            return new Point(origin.X + offset.Value.X, origin.Y + offset.Value.Y);
        }

        private void DrawOverlaySegment(Point point1, Point point2)
        {
            if (_kinectFrame == null) return;

            _kinectFrame.Draw(new LineSegment2D(point1, point2),
                new Bgr(Color.FromArgb(255, 86, 158)), 5);
            _kinectFrame.Draw(new CircleF(point1, 8), new Bgr(HudCyan), -1);
            _kinectFrame.Draw(new CircleF(point2, 8), new Bgr(HudCyan), -1);
        }

        private void DrawOverlayReferenceSegment(Point point1, Point point2)
        {
            if (_kinectFrame == null) return;

            _kinectFrame.Draw(new LineSegment2D(point1, point2), new Bgr(HudGreen), 3);
            _kinectFrame.Draw(new CircleF(point1, 5), new Bgr(HudGreen), -1);
            _kinectFrame.Draw(new CircleF(point2, 5), new Bgr(HudGreen), -1);
        }

        // ------------------------------------------------------------------
        // Right-arm GUI readout
        // ------------------------------------------------------------------

        private void UpdateRightArmReadout(Body body)
        {
            if (_positionDisplayStopwatch.ElapsedMilliseconds < PositionDisplayIntervalMs) return;
            _positionDisplayStopwatch.Restart();

            var joints = body.Joints;

            WriteJointPositionXYZ(joints[JointType.ShoulderRight].Position,
                txtRightShoulderX, txtRightShoulderY, txtRightShoulderZ);

            WriteJointPositionXYZ(joints[JointType.WristRight].Position,
                txtRightWristX, txtRightWristY, txtRightWristZ);

            WriteJointPositionCombined(joints[JointType.ElbowRight].Position,
                txtRightElbowPosition);

            // The two highlighted elbow values are the angles actually used for the
            // servo commands (human degrees, before the servo mapping).
            var culture = System.Globalization.CultureInfo.InvariantCulture;
            txtRightElbowPitch.Text = _elbowBendDeg.ToString("F1", culture);
            txtRightElbowRoll.Text = _forearmRotationDeg.ToString("F1", culture);
        }

        private static void WriteJointPositionXYZ(
            CameraSpacePoint position, TextBox xBox, TextBox yBox, TextBox zBox)
        {
            var culture = System.Globalization.CultureInfo.InvariantCulture;
            xBox.Text = Math.Round(position.X, 4).ToString(culture);
            yBox.Text = Math.Round(position.Y, 4).ToString(culture);
            zBox.Text = Math.Round(position.Z, 4).ToString(culture);
        }

        private static void WriteJointPositionCombined(CameraSpacePoint position, TextBox box)
        {
            box.Text = string.Format(
                System.Globalization.CultureInfo.InvariantCulture,
                "X: {0:F2}\r\nY: {1:F2}\r\nZ: {2:F2}",
                position.X, position.Y, position.Z);
        }

        // ------------------------------------------------------------------
        // Elbow angle measurement — RIGHT arm only
        // ------------------------------------------------------------------

        /// <summary>
        /// Produces the two angles that drive the right elbow:
        ///
        ///   PITCH / E15 (DS5180SSG) = elbow flexion/extension.
        ///       0 degrees  = upper arm and forearm in a straight line.
        ///       Increases as the elbow bends.
        ///
        ///   ROLL / E07 (MG996R) = forearm pronation/supination (rotation about the
        ///       forearm axis). The twist is measured between an arm-attached reference
        ///       (the elbow hinge, seeded from the torso/shoulder line when the elbow is
        ///       straight) and a hand-attached reference (thumb to fingertip), both
        ///       projected onto the plane perpendicular to the forearm. The wrist joint
        ///       orientation is used only as a fallback when the hand landmarks are not
        ///       available.
        ///
        /// Because every reference travels with the arm, walking, leaning, turning and
        /// raising the arm do not register as roll. The neutral (0 degree) pose is
        /// averaged over several frames; press Ctrl+R to re-capture it at run time.
        /// Press Ctrl+M to switch to a world-fixed reference (hand orientation relative
        /// to the sensor) for comparison. If nothing trustworthy is available, the last
        /// valid value is held.
        /// </summary>
        private void CalculateRightElbowServoAngles(Body body)
        {
            var joints = body.Joints;

            // Hard-coded right joints: no left-arm fallback, no mixed-side input.
            const JointType shoulderType = JointType.ShoulderRight;
            const JointType elbowType = JointType.ElbowRight;
            const JointType wristType = JointType.WristRight;

            System.Numerics.Vector3 shoulder = ToVector3(joints[shoulderType].Position);
            System.Numerics.Vector3 elbow = ToVector3(joints[elbowType].Position);
            System.Numerics.Vector3 wrist = ToVector3(joints[wristType].Position);

            System.Numerics.Vector3 upperArm = elbow - shoulder;
            System.Numerics.Vector3 forearm = wrist - elbow;
            if (upperArm.LengthSquared() < Epsilon || forearm.LengthSquared() < Epsilon)
                return;

            System.Numerics.Vector3 upperArmDir = System.Numerics.Vector3.Normalize(upperArm);
            System.Numerics.Vector3 forearmDir = System.Numerics.Vector3.Normalize(forearm);

            // --- PITCH: elbow bend ---
            float dot = System.Numerics.Vector3.Dot(upperArmDir, forearmDir);
            dot = Math.Max(-1f, Math.Min(1f, dot));
            float bendDeg = (float)(Math.Acos(dot) * (180.0 / Math.PI));

            if (!_elbowInitialized)
            {
                // Start at the measured pose instead of sweeping from zero.
                _elbowBendDeg = bendDeg;
                _elbowInitialized = true;
            }
            else
            {
                _elbowBendDeg = ElbowSmoothing * _elbowBendDeg + (1f - ElbowSmoothing) * bendDeg;
            }

            // --- ROLL: forearm pronation / supination ---
            UpdateForearmRoll(body, upperArmDir, forearmDir);
        }

        private static System.Numerics.Vector3 ToVector3(CameraSpacePoint csp)
        {
            return new System.Numerics.Vector3(csp.X, csp.Y, csp.Z);
        }

        // ------------------------------------------------------------------
        // Forearm roll measurement
        //
        // Anatomy recap: pronation/supination rotates the forearm (and therefore the
        // hand) about the elbow->wrist axis. To measure only that rotation we compare
        // two axes that are both attached to the measured arm:
        //
        //   * upperRollRef : the elbow hinge axis, upper arm x forearm. It is fixed to
        //                    the upper arm and stays perpendicular to the forearm, so it
        //                    rotates with the person instead of with the world.
        //   * handRollRef  : thumb <-> fingertip, the lateral axis of the palm. It
        //                    rotates visibly as the forearm twists.
        //
        // Because both axes move with the arm, walking, leaning, raising the arm or
        // turning the torso no longer register as roll. That removes the phantom
        // detections caused by the old world-axis reference.
        // ------------------------------------------------------------------
        private void UpdateForearmRoll(
            Body body,
            System.Numerics.Vector3 upperArmDir,
            System.Numerics.Vector3 forearmDir)
        {
            // When the elbow is close to straight the hinge axis is ill-conditioned and
            // the reference is seeded from the torso. In that case only trust the roll
            // while the forearm axis is stable: otherwise a straight-arm raise or a body
            // turn slowly leaks into the measurement. With a bent elbow the hinge
            // reference is already motion-invariant, so no gate is needed and pronation
            // performed while the arm moves is still detected. WorldFixed intentionally
            // responds to arm motion, so it is never gated.
            float rawHingeLength = System.Numerics.Vector3.Cross(upperArmDir, forearmDir).Length();
            bool elbowNearlyStraight = rawHingeLength <= RollHingeSingularity;

            if (_rollReferenceMode == RollReferenceMode.ArmRelative &&
                elbowNearlyStraight && _hasPrevForearmDirRaw)
            {
                float previousDot = Math.Max(-1f, Math.Min(1f,
                    System.Numerics.Vector3.Dot(_prevForearmDirRaw, forearmDir)));
                float axisStepDeg = (float)(Math.Acos(previousDot) * (180.0 / Math.PI));
                if (axisStepDeg > RollStraightArmAxisStepDeg)
                {
                    _prevForearmDirRaw = forearmDir;
                    return; // hold through straight-arm gross motion
                }
            }
            _prevForearmDirRaw = forearmDir;
            _hasPrevForearmDirRaw = true;

            // Low-pass the segment axes. Pure pronation barely moves them, so this
            // removes joint noise without adding meaningful lag to the twist itself.
            _upperArmDirFiltered = LowPassDirection(
                _upperArmDirFiltered, upperArmDir, RollDirectionFilterWeight);
            _forearmDirFiltered = LowPassDirection(
                _forearmDirFiltered, forearmDir, RollDirectionFilterWeight);

            System.Numerics.Vector3 forearmAxis = _forearmDirFiltered;
            if (forearmAxis.LengthSquared() < 0.25f || _upperArmDirFiltered.LengthSquared() < 0.25f)
                return;

            // --- 1) Reference axis (selectable frame) ---
            if (_rollReferenceMode == RollReferenceMode.WorldFixed)
            {
                // World/sensor-fixed measure, matching the original behavior: seed from a
                // world axis, then carry that reference forward by re-projecting it onto
                // the plane perpendicular to the forearm. This tracks the hand's absolute
                // orientation in the room while avoiding jumps when the fallback axis
                // would otherwise change.
                System.Numerics.Vector3 transported;
                if (TryProjectDirection(
                        _upperRollRef, forearmAxis,
                        RollMinPerpendicularRatio, out transported))
                {
                    _upperRollRef = transported;
                }
                else
                {
                    System.Numerics.Vector3 worldRef;
                    if (!TryGetWorldRollReference(forearmAxis, out worldRef)) return;
                    _upperRollRef = worldRef;
                }
            }
            else
            {
                // Arm-attached reference axis (default): the elbow hinge rotates with the
                // person, so it is invariant to whole-arm and whole-body motion.
                System.Numerics.Vector3 armRef;
                System.Numerics.Vector3 hinge = System.Numerics.Vector3.Cross(
                    _upperArmDirFiltered, forearmAxis);
                float hingeLength = hinge.Length();

                if (hingeLength > RollHingeSingularity)
                {
                    armRef = hinge / hingeLength;
                }
                else if (_upperRollRef.LengthSquared() > 0.25f)
                {
                    // Elbow is nearly straight, so the hinge is ill-conditioned. Carry the
                    // previous hinge forward along the forearm instead of collapsing to zero.
                    armRef = TransportReference(_upperRollRef, forearmAxis);
                }
                else
                {
                    // No hinge has ever been seen. Seed from the torso so the first frames
                    // of a straight-arm pose still have a valid, body-relative reference.
                    armRef = BuildBodyRollReference(body, forearmAxis);
                }

                if (armRef.LengthSquared() < 0.25f) return;

                // Keep the hinge continuous. The cross product flips sign if the bend plane
                // flips (hyperextension), which would otherwise look like a 180 degree jump.
                if (_upperRollRef.LengthSquared() > 0.25f &&
                    System.Numerics.Vector3.Dot(_upperRollRef, armRef) < 0f)
                {
                    armRef = -armRef;
                }

                _upperRollRef = LowPassDirection(_upperRollRef, armRef, RollReferenceFilterWeight);
                _upperRollRef = TransportReference(_upperRollRef, forearmAxis);
            }

            if (_upperRollRef.LengthSquared() < 0.25f) return;

            // --- 2) Hand-attached reference axis ---
            RollSource source;
            System.Numerics.Vector3 handRef;
            if (TryGetLandmarkRollReference(body, forearmAxis, out handRef))
            {
                source = RollSource.HandLandmarks;
            }
            else if (TryGetWristRollReference(body, forearmAxis, out handRef))
            {
                source = RollSource.WristOrientation;
            }
            else
            {
                // Nothing trustworthy this frame. Hold the last angle rather than
                // inventing motion from noise.
                return;
            }

            if (_handRollRef.LengthSquared() > 0.25f &&
                System.Numerics.Vector3.Dot(_handRollRef, handRef) < 0f)
            {
                handRef = -handRef;
            }

            RollSource previousSource = _rollSource;
            if (!TryResolveRollSource(source))
            {
                // The alternate source is only flickering in. Hold the last value for
                // these frames instead of switching (and re-zeroing) repeatedly.
                return;
            }
            bool sourceChanged = source != previousSource;
            if (sourceChanged)
            {
                // Each source has its own reference axis. Do not blend across sources,
                // or the transition itself would look like a real twist. Restart from
                // the new axis and re-anchor the zero below.
                _handRollRef = handRef;
                _rollMedianWindow.Clear();
                _hasLastRawRoll = false;
            }
            else
            {
                float handWeight = source == RollSource.HandLandmarks
                    ? RollHandFilterWeight
                    : RollHandFilterWeight * 0.6f;
                _handRollRef = LowPassDirection(_handRollRef, handRef, handWeight);
            }

            _handRollRef = TransportReference(_handRollRef, forearmAxis);
            if (_handRollRef.LengthSquared() < 0.25f) return;

            // --- 3) Signed twist about the forearm axis ---
            float twistDeg = SignedAngleDeg(_upperRollRef, _handRollRef, forearmAxis);

            // Tracking teleports (hand re-acquired in a different place) must not be
            // passed on as a real roll. Limit how far the raw value can move per frame.
            if (_hasLastRawRoll)
            {
                float step = NormalizeAngleDeg(twistDeg - _lastRawRollDeg);
                if (Math.Abs(step) > RollMaxStepPerFrameDeg)
                {
                    twistDeg = NormalizeAngleDeg(
                        _lastRawRollDeg + Math.Sign(step) * RollMaxStepPerFrameDeg);
                }
            }
            _lastRawRollDeg = twistDeg;
            _hasLastRawRoll = true;

            // Median filter removes single-frame spikes without delaying steady motion.
            _rollMedianWindow.Add(twistDeg);
            while (_rollMedianWindow.Count > RollMedianWindow)
                _rollMedianWindow.RemoveAt(0);
            float filteredTwist = MedianAngle(_rollMedianWindow);

            // A source change has its own zero offset (wrist local axes vs hand
            // landmarks). Re-anchor the neutral so the reported angle stays continuous.
            if (sourceChanged)
            {
                if (_hasNeutralTwist)
                    _neutralTwistDeg = NormalizeAngleDeg(filteredTwist - _forearmRotationDeg);
                _rollSource = source;
            }

            // --- 4) Neutral calibration ---
            // Average many frames instead of trusting the very first one. A single
            // noisy frame was a common cause of a permanent roll offset.
            if (!_hasNeutralTwist)
            {
                double radians = filteredTwist * Math.PI / 180.0;

                // If the pose is sweeping (a real pronation) instead of resting, throw
                // away the partial average and start again. This makes the zero point
                // land on a stable pose rather than on the middle of a movement.
                if (_neutralSampleCount > 0)
                {
                    float meanDeg = (float)(Math.Atan2(
                        _neutralSampleSin, _neutralSampleCos) * (180.0 / Math.PI));
                    float deviation = Math.Abs(NormalizeAngleDeg(filteredTwist - meanDeg));
                    if (deviation > NeutralCalibrationMaxDeviationDeg)
                    {
                        _neutralSampleSin = 0.0;
                        _neutralSampleCos = 0.0;
                        _neutralSampleCount = 0;
                    }
                }

                _neutralSampleSin += Math.Sin(radians);
                _neutralSampleCos += Math.Cos(radians);
                _neutralSampleCount++;

                if (_neutralSampleCount < NeutralCalibrationFrames)
                {
                    _forearmRotationDeg = 0f;
                    return;
                }

                _neutralTwistDeg = (float)(Math.Atan2(
                    _neutralSampleSin, _neutralSampleCos) * (180.0 / Math.PI));
                _hasNeutralTwist = true;
            }

            float relativeTwist = NormalizeAngleDeg(filteredTwist - _neutralTwistDeg);

            // Deliberately no deadband on the measurement: a measurement deadband made
            // slow, real pronation look like "no motion". Jitter is already handled by
            // the median + low-pass, and the servo output has its own 2 degree deadband.
            _forearmRotationDeg = SmoothAngleDeg(
                _forearmRotationDeg, relativeTwist, 1f - RollMeasurementSmoothing);
        }

        // Source hysteresis. Hand landmarks are preferred, but every source switch
        // re-anchors the zero, so a one-frame flicker must not cause a switch (that
        // would otherwise absorb real rotation). Returns true when the frame can be
        // processed; false means "hold the last value this frame".
        private bool TryResolveRollSource(RollSource available)
        {
            if (available == _rollSource)
            {
                _pendingRollSource = RollSource.None;
                _pendingRollSourceFrames = 0;
                return true;
            }

            if (available != _pendingRollSource)
            {
                _pendingRollSource = available;
                _pendingRollSourceFrames = 0;
            }
            _pendingRollSourceFrames++;

            int requiredFrames =
                _rollSource == RollSource.None ? 1 :
                available == RollSource.HandLandmarks ? 3 : 10;

            if (_pendingRollSourceFrames < requiredFrames) return false;

            _rollSource = available;
            _pendingRollSource = RollSource.None;
            _pendingRollSourceFrames = 0;
            return true;
        }

        // Builds a hand-attached roll reference from the thumb and fingertip. Returns
        // false when the hand landmarks are missing or the resulting axis is too close
        // to the forearm to carry roll information.
        private static bool TryGetLandmarkRollReference(
            Body body,
            System.Numerics.Vector3 forearmAxis,
            out System.Numerics.Vector3 handRef)
        {
            handRef = System.Numerics.Vector3.Zero;

            var joints = body.Joints;
            System.Numerics.Vector3 wrist = ToVector3(joints[JointType.WristRight].Position);
            System.Numerics.Vector3 hand = ToVector3(joints[JointType.HandRight].Position);
            System.Numerics.Vector3 thumb = ToVector3(joints[JointType.ThumbRight].Position);
            System.Numerics.Vector3 tip = ToVector3(joints[JointType.HandTipRight].Position);

            bool handOk = IsUsableLandmark(joints[JointType.HandRight], wrist);
            bool thumbOk = IsUsableLandmark(joints[JointType.ThumbRight], wrist);
            bool tipOk = IsUsableLandmark(joints[JointType.HandTipRight], wrist);

            if (!thumbOk) return false;

            // Wrist -> Hand runs along the forearm and carries little roll. The useful
            // cues are the lateral ones: thumb->fingertip across the knuckles, then
            // palm-centre->thumb, then the radial side of the hand.
            System.Numerics.Vector3 lateral;
            if (tipOk)
                lateral = tip - thumb;
            else if (handOk)
                lateral = hand - thumb;
            else
                lateral = thumb - wrist;

            return TryProjectDirection(lateral, forearmAxis, RollMinPerpendicularRatio, out handRef);
        }

        // Returns the right wrist's roll direction: a local wrist axis rotated into
        // camera space and made perpendicular to the forearm axis. Used only when the
        // hand landmarks are not available.
        private static bool TryGetWristRollReference(
            Body body,
            System.Numerics.Vector3 forearmAxis,
            out System.Numerics.Vector3 wristRef)
        {
            wristRef = System.Numerics.Vector3.Zero;

            JointOrientation wristOrientation;
            if (body.JointOrientations == null ||
                !body.JointOrientations.TryGetValue(JointType.WristRight, out wristOrientation))
            {
                return false;
            }

            Microsoft.Kinect.Vector4 q = wristOrientation.Orientation;
            System.Numerics.Quaternion rotation =
                new System.Numerics.Quaternion(q.X, q.Y, q.Z, q.W);
            if (rotation.LengthSquared() < Epsilon) return false;
            rotation = System.Numerics.Quaternion.Normalize(rotation);

            System.Numerics.Vector3 localX = System.Numerics.Vector3.Transform(
                System.Numerics.Vector3.UnitX, rotation);
            System.Numerics.Vector3 perpendicular =
                localX - System.Numerics.Vector3.Dot(localX, forearmAxis) * forearmAxis;

            // If local X is aligned with the forearm, use the wrist's local Z axis.
            if (perpendicular.LengthSquared() < 0.04f)
            {
                System.Numerics.Vector3 localZ = System.Numerics.Vector3.Transform(
                    System.Numerics.Vector3.UnitZ, rotation);
                perpendicular =
                    localZ - System.Numerics.Vector3.Dot(localZ, forearmAxis) * forearmAxis;
            }

            if (perpendicular.LengthSquared() < 0.04f) return false;
            wristRef = System.Numerics.Vector3.Normalize(perpendicular);
            return true;
        }

        // Body-relative seed used when the elbow is straight and no hinge has been seen
        // yet. Spine mid -> spine shoulder is the torso "up" axis; the shoulder line is
        // the torso "right" axis. Either gives a stable roll reference.
        private static System.Numerics.Vector3 BuildBodyRollReference(
            Body body,
            System.Numerics.Vector3 forearmAxis)
        {
            var joints = body.Joints;

            System.Numerics.Vector3 torsoUp =
                ToVector3(joints[JointType.SpineShoulder].Position) -
                ToVector3(joints[JointType.SpineMid].Position);
            System.Numerics.Vector3 shoulderLine =
                ToVector3(joints[JointType.ShoulderRight].Position) -
                ToVector3(joints[JointType.ShoulderLeft].Position);

            System.Numerics.Vector3 projected;
            if (TryProjectDirection(torsoUp, forearmAxis, RollMinPerpendicularRatio, out projected))
                return projected;
            if (TryProjectDirection(shoulderLine, forearmAxis, RollMinPerpendicularRatio, out projected))
                return projected;

            return System.Numerics.Vector3.Zero;
        }

        // World/sensor-fixed roll reference used by RollReferenceMode.WorldFixed.
        // Projects the sensor's up axis onto the plane perpendicular to the forearm, and
        // falls back to the horizontal axes when the forearm is nearly vertical. This is
        // the absolute-orientation measurement the original implementation approximated.
        private static bool TryGetWorldRollReference(
            System.Numerics.Vector3 forearmAxis,
            out System.Numerics.Vector3 worldRef)
        {
            if (TryProjectDirection(
                    System.Numerics.Vector3.UnitY, forearmAxis,
                    RollMinPerpendicularRatio, out worldRef))
                return true;
            if (TryProjectDirection(
                    System.Numerics.Vector3.UnitX, forearmAxis,
                    RollMinPerpendicularRatio, out worldRef))
                return true;
            if (TryProjectDirection(
                    System.Numerics.Vector3.UnitZ, forearmAxis,
                    RollMinPerpendicularRatio, out worldRef))
                return true;

            worldRef = System.Numerics.Vector3.Zero;
            return false;
        }

        // Projects direction onto the plane perpendicular to axis and normalizes it.
        // Fails when the direction is (nearly) parallel to the axis, because then it
        // contains no usable roll information.
        private static bool TryProjectDirection(
            System.Numerics.Vector3 direction,
            System.Numerics.Vector3 axis,
            float minPerpendicularRatio,
            out System.Numerics.Vector3 result)
        {
            result = System.Numerics.Vector3.Zero;
            if (!IsFinite(direction) || direction.LengthSquared() < 1e-8f) return false;
            if (axis.LengthSquared() < 1e-8f) return false;

            System.Numerics.Vector3 unitAxis = System.Numerics.Vector3.Normalize(axis);
            System.Numerics.Vector3 unit = System.Numerics.Vector3.Normalize(direction);
            System.Numerics.Vector3 perpendicular =
                unit - System.Numerics.Vector3.Dot(unit, unitAxis) * unitAxis;

            if (perpendicular.Length() < minPerpendicularRatio) return false;

            result = System.Numerics.Vector3.Normalize(perpendicular);
            return true;
        }

        // Hand landmarks may be reported as Inferred while still being usable. Reject
        // them only when they are missing, non-finite, or implausibly far from the wrist.
        private static bool IsUsableLandmark(Joint joint, System.Numerics.Vector3 wrist)
        {
            if (joint.TrackingState == TrackingState.NotTracked) return false;

            System.Numerics.Vector3 position = ToVector3(joint.Position);
            if (!IsFinite(position)) return false;

            float distance = System.Numerics.Vector3.Distance(position, wrist);
            return distance > 1e-4f && distance < 0.40f;
        }

        // Low-passes a direction vector, keeping it normalized and continuous. The sign
        // is aligned to the previous vector so a reference never flips through zero.
        private static System.Numerics.Vector3 LowPassDirection(
            System.Numerics.Vector3 previous,
            System.Numerics.Vector3 target,
            float weight)
        {
            if (!IsFinite(target) || target.LengthSquared() < 1e-8f) return previous;

            weight = Math.Max(0f, Math.Min(1f, weight));
            System.Numerics.Vector3 unit = System.Numerics.Vector3.Normalize(target);

            if (previous.LengthSquared() < 0.25f) return unit;
            if (System.Numerics.Vector3.Dot(previous, unit) < 0f) unit = -unit;

            System.Numerics.Vector3 blended = previous + (unit - previous) * weight;
            if (blended.LengthSquared() < 1e-8f) return unit;
            return System.Numerics.Vector3.Normalize(blended);
        }

        // Re-projects a reference axis perpendicular to a new forearm axis, so it can be
        // carried forward through near-straight-elbow frames without a jump.
        private static System.Numerics.Vector3 TransportReference(
            System.Numerics.Vector3 reference,
            System.Numerics.Vector3 axis)
        {
            if (!IsFinite(reference) || reference.LengthSquared() < 1e-8f) return System.Numerics.Vector3.Zero;
            if (axis.LengthSquared() < 1e-8f) return System.Numerics.Vector3.Zero;

            System.Numerics.Vector3 unitAxis = System.Numerics.Vector3.Normalize(axis);
            System.Numerics.Vector3 projected =
                reference - System.Numerics.Vector3.Dot(reference, unitAxis) * unitAxis;

            if (projected.LengthSquared() < 1e-6f) return System.Numerics.Vector3.Zero;
            return System.Numerics.Vector3.Normalize(projected);
        }

        // Signed angle from -> to about axis, in degrees. Both input vectors should be
        // perpendicular to axis; then this is exactly the twist angle.
        private static float SignedAngleDeg(
            System.Numerics.Vector3 from,
            System.Numerics.Vector3 to,
            System.Numerics.Vector3 axis)
        {
            float x = System.Numerics.Vector3.Dot(from, to);
            float y = System.Numerics.Vector3.Dot(
                System.Numerics.Vector3.Cross(from, to), axis);
            return (float)(Math.Atan2(y, x) * (180.0 / Math.PI));
        }

        // Median of an angle window. Values are unwrapped relative to the oldest sample
        // first so a window that straddles +/-180 degrees still produces a sensible
        // median. The per-frame step limiter keeps the window span well under 180 deg.
        private static float MedianAngle(List<float> values)
        {
            if (values == null || values.Count == 0) return 0f;
            if (values.Count == 1) return values[0];

            float baseValue = values[0];
            var unwrapped = new List<float>(values.Count);
            for (int i = 0; i < values.Count; i++)
                unwrapped.Add(baseValue + NormalizeAngleDeg(values[i] - baseValue));

            unwrapped.Sort();
            return NormalizeAngleDeg(unwrapped[unwrapped.Count / 2]);
        }

        private static bool IsFinite(System.Numerics.Vector3 value)
        {
            return !(float.IsNaN(value.X) || float.IsNaN(value.Y) || float.IsNaN(value.Z) ||
                     float.IsInfinity(value.X) || float.IsInfinity(value.Y) || float.IsInfinity(value.Z));
        }

        // Clears every roll-related filter/calibration value. Called when the right arm
        // is lost so re-acquisition starts from a clean, unbiased state.
        private void ResetRollTracking()
        {
            _forearmDirFiltered = System.Numerics.Vector3.Zero;
            _upperArmDirFiltered = System.Numerics.Vector3.Zero;
            _upperRollRef = System.Numerics.Vector3.Zero;
            _handRollRef = System.Numerics.Vector3.Zero;
            _rollMedianWindow.Clear();
            _rollSource = RollSource.None;
            _pendingRollSource = RollSource.None;
            _pendingRollSourceFrames = 0;
            _hasNeutralTwist = false;
            _neutralTwistDeg = 0f;
            _neutralSampleSin = 0.0;
            _neutralSampleCos = 0.0;
            _neutralSampleCount = 0;
            _lastRawRollDeg = 0f;
            _hasLastRawRoll = false;
            _prevForearmDirRaw = System.Numerics.Vector3.Zero;
            _hasPrevForearmDirRaw = false;
            _forearmRotationDeg = 0f;
        }

        private static float NormalizeAngleDeg(float angleDeg)
        {
            while (angleDeg > 180f) angleDeg -= 360f;
            while (angleDeg < -180f) angleDeg += 360f;
            return angleDeg;
        }

        private static float SmoothAngleDeg(float previous, float target, float smoothing)
        {
            float delta = NormalizeAngleDeg(target - previous);
            return NormalizeAngleDeg(previous + (1f - smoothing) * delta);
        }

        // ------------------------------------------------------------------
        // Serial output — only reached while the right arm is tracked
        // ------------------------------------------------------------------

        private static int MapAngleToServo(
            float value, float inputMinDeg, float inputMaxDeg, int outputMinDeg, int outputMaxDeg)
        {
            if (inputMaxDeg <= inputMinDeg) return (outputMinDeg + outputMaxDeg) / 2;

            float clamped = Math.Max(inputMinDeg, Math.Min(inputMaxDeg, value));
            float normalized = (clamped - inputMinDeg) / (inputMaxDeg - inputMinDeg); // 0..1
            int servoDeg = outputMinDeg + (int)Math.Round(normalized * (outputMaxDeg - outputMinDeg));
            int lo = Math.Min(outputMinDeg, outputMaxDeg);
            int hi = Math.Max(outputMinDeg, outputMaxDeg);
            return Math.Max(lo, Math.Min(hi, servoDeg));
        }

        private void SendServoAngles()
        {
            // Throttle so we don't flood the serial buffer faster than the Uno can read it.
            if (_servoSendStopwatch.ElapsedMilliseconds < ServoSendIntervalMs) return;
            _servoSendStopwatch.Restart();

            int elbowOutMin = ElbowServoStraightDeg;
            int elbowOutMax = ElbowServoDirection >= 0 ? ElbowServoBendMaxDeg : ElbowServoBendMinDeg;
            int forearmOutMin = ForearmServoDirection >= 0 ? ForearmServoMinDeg : ForearmServoMaxDeg;
            int forearmOutMax = ForearmServoDirection >= 0 ? ForearmServoMaxDeg : ForearmServoMinDeg;

            int elbowServo = MapAngleToServo(
                _elbowBendDeg, ElbowBendInputMinDeg, ElbowBendInputMaxDeg, elbowOutMin, elbowOutMax);

            int forearmServo = MapAngleToServo(
                _forearmRotationDeg, ForearmRotationInputMinDeg, ForearmRotationInputMaxDeg,
                forearmOutMin, forearmOutMax);

            if (_lblTrackingStatus != null && !_lblTrackingStatus.IsDisposed)
            {
                string rollSource = _rollSource == RollSource.HandLandmarks ? "HAND"
                    : _rollSource == RollSource.WristOrientation ? "WRIST" : "--";
                string refMode = _rollReferenceMode == RollReferenceMode.ArmRelative
                    ? "ARM" : "WORLD";
                string status = !_hasNeutralTwist
                    ? "RIGHT ARM: TRACKED // HOLD STILL - CALIBRATING ROLL (REF: " + refMode + ")"
                    : "RIGHT ARM: TRACKED // OUTPUT LIVE // SRC: " + rollSource + " // REF: " + refMode;

                if (_lblTrackingStatus.Text != status)
                {
                    _lblTrackingStatus.Text = status;
                    _lblTrackingStatus.ForeColor = HudGreen;
                }
            }

            // Update HUD text at the same 10 Hz as the other readouts. At 50 Hz the
            // changing digits make the panel flicker even when the arm is steady.
            if (_servoDisplayStopwatch.ElapsedMilliseconds >= PositionDisplayIntervalMs)
            {
                _servoDisplayStopwatch.Restart();

                if (!IsDisposed)
                {
                    this.Text = string.Format(
                        System.Globalization.CultureInfo.InvariantCulture,
                        "RIGHT ELBOW // E15 PITCH {0} deg // E07 ROLL {1} deg",
                        elbowServo, forearmServo);
                }

                if (_lblAngleReadout != null && !_lblAngleReadout.IsDisposed)
                {
                    _lblAngleReadout.Text = string.Format(
                        System.Globalization.CultureInfo.InvariantCulture,
                        "PITCH  {0,5:F1} deg  ->  SERVO {1}\r\nROLL   {2,5:F1} deg  ->  SERVO {3}",
                        _elbowBendDeg, elbowServo, _forearmRotationDeg, forearmServo);
                }
            }

            // Nothing below this point runs unless a serial connection is open.
            if (serialPort1 == null || !serialPort1.IsOpen) return;
            if (DateTime.UtcNow < _serialReadyAt) return; // Uno resets when the port opens

            // Only command the servos after a real change. The 2-degree hysteresis
            // absorbs one-degree dithering caused by tracking noise and rounding.
            bool changed =
                Math.Abs(elbowServo - _lastSentElbow) >= ServoOutputDeadbandDeg ||
                Math.Abs(forearmServo - _lastSentForearm) >= ServoOutputDeadbandDeg;
            if (!changed) return;

            try
            {
                string payload = string.Format(
                    System.Globalization.CultureInfo.InvariantCulture,
                    "{0},{1}\n", elbowServo, forearmServo);

                // The port can be re-opened from the UI thread while a frame is being
                // processed on the Kinect callback thread, so serialize the write.
                lock (_serialLock)
                {
                    if (!serialPort1.IsOpen) return;
                    serialPort1.Write(payload);
                }

                _lastSentElbow = elbowServo;
                _lastSentForearm = forearmServo;
            }
            catch (Exception ex)
            {
                Debug.WriteLine("Servo serial write failed: " + ex.Message);
            }
        }

        // ------------------------------------------------------------------
        // COM port picker (built in code; Form1.Designer.cs stays designer-friendly)
        // ------------------------------------------------------------------

        private void BuildSerialPortPanel()
        {
            var panel = _serialPanel = new Panel
            {
                Location = new Point(16, 700),
                Size = new Size(1248, 96),
                BackColor = Color.Transparent
            };
            panel.Paint += PaintSerialPanel;

            var linkLabel = new Label
            {
                Text = "SERIAL LINK",
                AutoSize = true,
                BackColor = Color.Transparent,
                Location = new Point(18, 12),
                Font = new Font("Segoe UI", 10F, FontStyle.Bold),
                ForeColor = HudMagenta
            };

            var portLabel = new Label
            {
                Text = "ARDUINO PORT",
                AutoSize = true,
                BackColor = Color.Transparent,
                Location = new Point(18, 43),
                Font = new Font("Segoe UI", 9F, FontStyle.Bold),
                ForeColor = HudTextDim
            };

            _cboComPort = new ComboBox
            {
                DropDownStyle = ComboBoxStyle.DropDownList,
                Location = new Point(128, 38),
                Width = 110,
                FlatStyle = FlatStyle.Flat,
                BackColor = Color.FromArgb(11, 20, 36),
                ForeColor = HudCyan,
                Font = new Font("Consolas", 10F, FontStyle.Bold)
            };
            _cboComPort.DropDown += (s, e) => RefreshComPortList();

            var refreshButton = new Button
            {
                Text = "REFRESH",
                Location = new Point(248, 36),
                Size = new Size(76, 28),
                FlatStyle = FlatStyle.Flat,
                BackColor = Color.FromArgb(16, 30, 50),
                ForeColor = HudCyan,
                Font = new Font("Segoe UI", 8F, FontStyle.Bold)
            };
            refreshButton.FlatAppearance.BorderColor = HudCyan;
            refreshButton.FlatAppearance.MouseOverBackColor = Color.FromArgb(24, 55, 78);
            refreshButton.Click += (s, e) => RefreshComPortList();

            var connectButton = new Button
            {
                Text = "CONNECT",
                Location = new Point(332, 36),
                Size = new Size(86, 28),
                FlatStyle = FlatStyle.Flat,
                BackColor = Color.FromArgb(52, 20, 44),
                ForeColor = Color.FromArgb(255, 190, 220),
                Font = new Font("Segoe UI", 8F, FontStyle.Bold)
            };
            connectButton.FlatAppearance.BorderColor = HudMagenta;
            connectButton.FlatAppearance.MouseOverBackColor = Color.FromArgb(76, 28, 62);
            connectButton.Click += (s, e) => ConnectToSelectedPort();

            _lblSerialStatus = new Label
            {
                Text = "Not connected",
                AutoSize = true,
                BackColor = Color.Transparent,
                Location = new Point(432, 40),
                Font = new Font("Segoe UI", 9F, FontStyle.Bold),
                ForeColor = HudRed
            };

            _lblTrackingStatus = new Label
            {
                Text = "RIGHT ARM: NOT DETECTED // NO VALUES SENT",
                AutoSize = true,
                BackColor = Color.Transparent,
                Location = new Point(432, 67),
                Font = new Font("Segoe UI", 9F, FontStyle.Bold),
                ForeColor = HudRed
            };

            _lblAngleReadout = new Label
            {
                Text = "PITCH  --.- deg  ->  SERVO ---\r\nROLL   --.- deg  ->  SERVO ---",
                BackColor = Color.Transparent,
                Location = new Point(940, 16),
                Size = new Size(290, 64),
                Font = new Font("Consolas", 10F, FontStyle.Bold),
                ForeColor = Color.FromArgb(199, 233, 255)
            };

            panel.Controls.Add(linkLabel);
            panel.Controls.Add(portLabel);
            panel.Controls.Add(_cboComPort);
            panel.Controls.Add(refreshButton);
            panel.Controls.Add(connectButton);
            panel.Controls.Add(_lblSerialStatus);
            panel.Controls.Add(_lblTrackingStatus);
            panel.Controls.Add(_lblAngleReadout);

            tabPage1.Controls.Add(panel);
            panel.BringToFront();

            RefreshComPortList();
        }

        private void RefreshComPortList()
        {
            if (_cboComPort == null || _cboComPort.IsDisposed) return;

            string previous = _cboComPort.SelectedItem as string;
            if (string.IsNullOrEmpty(previous)) previous = _selectedPortName;

            string[] ports;
            try
            {
                ports = SerialPort.GetPortNames();
            }
            catch (Exception ex)
            {
                Debug.WriteLine("Could not enumerate serial ports: " + ex.Message);
                ports = new string[0];
            }

            _cboComPort.BeginUpdate();
            _cboComPort.Items.Clear();
            _cboComPort.Items.AddRange(ports);
            _cboComPort.EndUpdate();

            int index = _cboComPort.Items.IndexOf(previous);
            if (index >= 0) _cboComPort.SelectedIndex = index;
            else if (_cboComPort.Items.Count > 0) _cboComPort.SelectedIndex = 0;

            if (ports.Length == 0)
                SetSerialStatus("No COM ports found", true);
        }

        private string _selectedPortName = DefaultArduinoPortName;

        private void ConnectToSelectedPort()
        {
            string port = _cboComPort == null ? null : _cboComPort.SelectedItem as string;
            if (string.IsNullOrEmpty(port))
            {
                SetSerialStatus("Select a COM port first", true);
                return;
            }

            OpenSerialPort(port);
        }

        private void OpenSerialPort(string port)
        {
            try
            {
                lock (_serialLock)
                {
                    if (serialPort1.IsOpen) serialPort1.Close();

                    serialPort1.PortName = port;
                    serialPort1.BaudRate = 9600; // Must match Serial.begin(9600) in the sketch
                    serialPort1.Open();
                }

                _selectedPortName = port;
                _serialReadyAt = DateTime.UtcNow.AddSeconds(2);
                _lastSentElbow = -1;
                _lastSentForearm = -1;

                SetSerialStatus("Connected to " + port + " @ 9600", false);
            }
            catch (Exception ex)
            {
                // Don't crash the UI if the port is missing or already in use.
                SetSerialStatus("Could not open " + port, true);
                Debug.WriteLine("Could not open serial port " + port + ": " + ex.Message);
            }
        }

        private void SetSerialStatus(string text, bool isError)
        {
            if (_lblSerialStatus == null || _lblSerialStatus.IsDisposed) return;
            _lblSerialStatus.Text = text;
            _lblSerialStatus.ForeColor = isError ? HudRed : HudGreen;
        }

        private void Form1_FormClosing(object sender, FormClosingEventArgs e)
        {
            if (_reader != null) _reader.Dispose();
            if (_bodyReader != null) _bodyReader.Dispose();
            if (_sensor != null) _sensor.Close();

            try
            {
                lock (_serialLock)
                {
                    if (serialPort1 != null && serialPort1.IsOpen) serialPort1.Close();
                }
            }
            catch (Exception ex)
            {
                Debug.WriteLine("Error closing serial port: " + ex.Message);
            }

            foreach (Font font in _scaledFonts) font.Dispose();
            _scaledFonts.Clear();
        }

        private void lblHeaderTitle_Click(object sender, EventArgs e)
        {

        }

        private void lblPitchSub_Click(object sender, EventArgs e)
        {

        }
    }
}
