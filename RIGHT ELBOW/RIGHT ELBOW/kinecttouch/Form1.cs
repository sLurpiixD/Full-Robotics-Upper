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

        // Wrist orientation is filtered enough to remove tracking jitter, while the
        // output filter and deadband stay light so E07 still follows deliberate motion.
        private const float ForearmWristFiltering = 0.75f;
        private const float ForearmRotationSmoothing = 0.40f;
        private const float ForearmRotationDeadbandDeg = 1.5f;

        private const string DefaultArduinoPortName = "COM14";

        // --- Right-arm measurement / filter state ---
        private float _elbowBendDeg;                 // human bend, degrees (GUI PITCH)
        private float _forearmRotationDeg;           // human twist, degrees (GUI ROLL)
        private bool _elbowInitialized;
        private bool _hasNeutralTwist;
        private float _neutralTwistDeg;
        private System.Numerics.Vector3 _prevWristRefPerp = System.Numerics.Vector3.Zero;
        private System.Numerics.Vector3 _worldRollRef = System.Numerics.Vector3.Zero;
        private System.Numerics.Vector3 _forearmDirFiltered = System.Numerics.Vector3.Zero;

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

        private int _lastSentElbow = -1;
        private int _lastSentForearm = -1;
        private DateTime _serialReadyAt = DateTime.MinValue;

        // --- Right-arm presence ---
        private bool _rightArmTracked;
        private bool _readoutsCleared = true;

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

            foreach (Body body in _bodies)
            {
                if (body == null || !body.IsTracked) continue;

                var joints = body.Joints;
                if (joints[JointType.ShoulderRight].TrackingState == TrackingState.Tracked &&
                    joints[JointType.ElbowRight].TrackingState == TrackingState.Tracked &&
                    joints[JointType.WristRight].TrackingState == TrackingState.Tracked)
                {
                    return body;
                }
            }
            return null;
        }

        private void OnRightArmLost()
        {
            if (_rightArmTracked)
            {
                // Force a clean re-acquisition: no stale smoothing, no stale neutral
                // reference, and the next valid frame is sent even if the angle is the
                // same as before the arm disappeared.
                _elbowInitialized = false;
                _hasNeutralTwist = false;
                _forearmDirFiltered = System.Numerics.Vector3.Zero;
                _worldRollRef = System.Numerics.Vector3.Zero;
                _prevWristRefPerp = System.Numerics.Vector3.Zero;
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
        ///       forearm axis). Measured from the right WRIST joint orientation, not the
        ///       thumb. The first valid frame becomes the neutral (0 degree) reference,
        ///       so start with the right wrist in the pose you want to call neutral.
        ///
        /// The wrist orientation is referenced against a world axis projected onto the
        /// forearm plane, so roll still works when the elbow points toward the sensor.
        /// If wrist orientation is unavailable, the last valid value is held.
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

            // --- ROLL: forearm rotation ---
            // The right wrist orientation is compared against a world axis projected
            // onto the plane perpendicular to the forearm. No elbow hinge axis is used,
            // so roll keeps working when the elbow points toward the sensor.
            {
                // Low-pass the forearm direction. Pronation does not move this axis, so
                // filtering it removes tracking noise without adding lag to the twist.
                if (_forearmDirFiltered.LengthSquared() < 0.25f)
                    _forearmDirFiltered = forearmDir;
                else
                    _forearmDirFiltered = System.Numerics.Vector3.Normalize(
                        System.Numerics.Vector3.Lerp(_forearmDirFiltered, forearmDir, 0.2f));

                System.Numerics.Vector3 forearmRef = _forearmDirFiltered;

                // Keep a stable world reference perpendicular to the forearm. Re-project
                // it every frame so it follows the arm instead of jumping at singularities.
                if (_worldRollRef.LengthSquared() < 0.25f)
                    _worldRollRef = GetStableWorldRollReference(forearmRef);
                else
                {
                    System.Numerics.Vector3 projected =
                        _worldRollRef - System.Numerics.Vector3.Dot(_worldRollRef, forearmRef) * forearmRef;
                    if (projected.LengthSquared() < 0.25f)
                        _worldRollRef = GetStableWorldRollReference(forearmRef);
                    else
                        _worldRollRef = System.Numerics.Vector3.Normalize(projected);
                }

                System.Numerics.Vector3 wristRef = GetWristRollReference(body, forearmRef);

                if (wristRef.LengthSquared() > 0.25f && _worldRollRef.LengthSquared() > 0.25f)
                {
                    if (_prevWristRefPerp.LengthSquared() > 0.25f)
                    {
                        System.Numerics.Vector3 blended = System.Numerics.Vector3.Lerp(
                            _prevWristRefPerp, wristRef, 1f - ForearmWristFiltering);
                        if (blended.LengthSquared() > 0.25f)
                            wristRef = System.Numerics.Vector3.Normalize(blended);
                    }
                    _prevWristRefPerp = wristRef;

                    float twistDeg = (float)(Math.Atan2(
                        System.Numerics.Vector3.Dot(
                            System.Numerics.Vector3.Cross(_worldRollRef, wristRef), forearmRef),
                        System.Numerics.Vector3.Dot(_worldRollRef, wristRef)) * (180.0 / Math.PI));

                    if (!_hasNeutralTwist)
                    {
                        _neutralTwistDeg = twistDeg;
                        _hasNeutralTwist = true;
                    }

                    float relativeTwist = NormalizeAngleDeg(twistDeg - _neutralTwistDeg);

                    // Small deadband only removes sensor jitter; deliberate wrist
                    // rotation now reaches the servo with much less latency.
                    if (Math.Abs(NormalizeAngleDeg(relativeTwist - _forearmRotationDeg)) >=
                        ForearmRotationDeadbandDeg)
                    {
                        _forearmRotationDeg = SmoothAngleDeg(
                            _forearmRotationDeg, relativeTwist, ForearmRotationSmoothing);
                    }
                }
            }
        }

        private static System.Numerics.Vector3 ToVector3(CameraSpacePoint csp)
        {
            return new System.Numerics.Vector3(csp.X, csp.Y, csp.Z);
        }

        // Picks a world axis (up first, then right/forward) that is usable as a roll
        // reference for the current forearm direction.
        private static System.Numerics.Vector3 GetStableWorldRollReference(
            System.Numerics.Vector3 forearmRef)
        {
            System.Numerics.Vector3[] candidates =
            {
                System.Numerics.Vector3.UnitY,
                System.Numerics.Vector3.UnitX,
                System.Numerics.Vector3.UnitZ
            };

            foreach (System.Numerics.Vector3 candidate in candidates)
            {
                System.Numerics.Vector3 projected =
                    candidate - System.Numerics.Vector3.Dot(candidate, forearmRef) * forearmRef;
                if (projected.LengthSquared() > 0.25f)
                    return System.Numerics.Vector3.Normalize(projected);
            }

            return System.Numerics.Vector3.Zero;
        }

        // Returns the right wrist's roll direction: a local wrist axis rotated into
        // camera space and made perpendicular to the forearm axis. Vector3.Zero means
        // the orientation is unavailable or the axis is too close to the forearm.
        private static System.Numerics.Vector3 GetWristRollReference(
            Body body, System.Numerics.Vector3 forearmRef)
        {
            JointOrientation wristOrientation;
            if (body.JointOrientations == null ||
                !body.JointOrientations.TryGetValue(JointType.WristRight, out wristOrientation))
            {
                return System.Numerics.Vector3.Zero;
            }

            Microsoft.Kinect.Vector4 q = wristOrientation.Orientation;
            System.Numerics.Quaternion rotation =
                new System.Numerics.Quaternion(q.X, q.Y, q.Z, q.W);
            if (rotation.LengthSquared() < Epsilon) return System.Numerics.Vector3.Zero;
            rotation = System.Numerics.Quaternion.Normalize(rotation);

            System.Numerics.Vector3 localX = System.Numerics.Vector3.Transform(
                new System.Numerics.Vector3(1f, 0f, 0f), rotation);
            System.Numerics.Vector3 perpendicular =
                localX - System.Numerics.Vector3.Dot(localX, forearmRef) * forearmRef;

            // If local X is aligned with the forearm, use the wrist's local Z axis.
            if (perpendicular.LengthSquared() < 0.04f)
            {
                System.Numerics.Vector3 localZ = System.Numerics.Vector3.Transform(
                    new System.Numerics.Vector3(0f, 0f, 1f), rotation);
                perpendicular =
                    localZ - System.Numerics.Vector3.Dot(localZ, forearmRef) * forearmRef;
            }

            if (perpendicular.LengthSquared() < 0.04f) return System.Numerics.Vector3.Zero;
            return System.Numerics.Vector3.Normalize(perpendicular);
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

            if (_lblTrackingStatus != null && !_lblTrackingStatus.IsDisposed &&
                !_lblTrackingStatus.Text.StartsWith("RIGHT ARM: TRACKED", StringComparison.Ordinal))
            {
                _lblTrackingStatus.Text = "RIGHT ARM: TRACKED // OUTPUT LIVE";
                _lblTrackingStatus.ForeColor = HudGreen;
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
