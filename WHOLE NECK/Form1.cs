using System;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.Globalization;
using System.IO.Ports;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;
using System.Windows.Forms;
using Microsoft.Kinect;
using Microsoft.Kinect.Face;
using NumQuat = System.Numerics.Quaternion;
using PointF = System.Drawing.PointF;

namespace head_control
{
    public partial class Form1 : Form
    {
        // ============================================================
        // YOUR DESIGNER CONTROLS USED HERE
        // ------------------------------------------------------------
        // txtW, txtX, txtY, txtZ     quaternion outputs
        // txtYaw, txtRoll, txtPitch  Euler angle outputs (degrees)
        // cmbPort                    COM port dropdown
        // btnConnect                 CONNECT / DISCONNECT (CyberButton, TextButton)
        // btnCenter                  CENTER / RESUME
        // picCamera                  Kinect camera view
        // picBackground              background image
        // ============================================================

        // ============================================================
        // KINECT (color + body + face)
        // ============================================================
        private KinectSensor mySensor = null;
        private ColorFrameReader _colorReader = null;
        private BodyFrameReader _bodyReader = null;
        private FaceFrameSource _faceSource = null;
        private FaceFrameReader _faceReader = null;
        private Body[] bodies = null;

        private const int DISPLAY_W = 640;
        private const int DISPLAY_H = 360;
        private const float DISPLAY_SCALE = DISPLAY_W / 1920f;
        private byte[] _colorBuffer = null;
        private int _framePending = 0;

        // Latest skeleton data shared between Kinect callbacks (guarded by _dataLock).
        private readonly object _dataLock = new object();
        private bool _hasBody = false;
        private bool _hasNeck = false;
        private PointF _headPt, _neckPt, _spineShoulderPt, _shoulderLPt, _shoulderRPt;
        private double _yaw, _pitch, _roll;

        // ============================================================
        // HEAD ORIENTATION (face tracking, calibrated to the neutral pose)
        // ============================================================
        private volatile bool _needCalibration = true;
        private NumQuat _neutral = NumQuat.Identity;

        // ============================================================
        // NECK (the Arduino now does the IK; C# only sends head angles)
        // ============================================================
        private const string DEFAULT_COM_PORT = "COM3";
        private const int SERVO_BAUD_RATE = 115200;
        private const int SERVO_SEND_INTERVAL_MS = 50; // 20 packets/second

        // Failsafe if it hears nothing for 500ms - returns to center
        private const int SERVO_HEARTBEAT_MS = 200;

        // Head range expected from a person (degrees). Beyond this = clamped.
        // Must match HEAD_YAW_RANGE / HEAD_PITCH_RANGE / HEAD_ROLL_RANGE in the Arduino sketch.
        private const double YAW_RANGE = 45.0;
        private const double PITCH_RANGE = 30.0;
        private const double ROLL_RANGE = 30.0;

        // Adaptive filter + anti-jitter settings
        private const double FILTER_ALPHA_MIN = 0.06;  // lower = smoother but laggier
        private const double FILTER_ALPHA_MAX = 0.50;
        private const double FILTER_FAST_DEG = 10.0;   // change that counts as "fast"
        private const double ANGLE_DEADBAND = 0.7;     // ignore head changes smaller than this

        // Sign of the pitch SHOWN on screen only (does not affect the servos). Set to 1.0 to undo.
        private const double DISPLAY_PITCH_SIGN = -1.0;

        // Sign of the yaw SHOWN on screen only (does not affect the servos). Set to 1.0 to undo.
        private const double DISPLAY_YAW_SIGN = -1.0;

        // Kapag sobrang yuko ang ulo, nawawala sa Kinect ang mukha at ang yaw/roll ay nagiging sira.
        private const double PITCH_TRUST = 35.0;     // lampas dito = hawakan ang yaw at roll (ibaba kung maaga pa ang gulo)
        private const double MAX_JUMP_DEG = 15.0;    // talon na mas malaki dito sa isang frame = sirang frame
        private const int BAD_FRAMES_RESET = 10;     // ilang sunod na "talon" bago paniwalaan (~0.3 s)

        private SerialPort _servoPort = null;
        private readonly object _servoSerialLock = new object();
        private readonly Stopwatch _servoStopwatch = Stopwatch.StartNew();
        private long _lastServoSendTime = -1000;
        private bool _hasFiltered = false;
        private double _gYaw, _gPitch, _gRoll;       // huling MABUTING anggulo
        private bool _hasGood = false;
        private int _badFrames = 0;
        private double _fYaw, _fPitch, _fRoll;
        private readonly int[] _lastServo = { int.MinValue, int.MinValue, int.MinValue }; // yaw, pitch, roll x10

        // CENTER button: kapag true, naka-park ang leeg sa gitna at hindi sumusunod sa ulo.
        private volatile bool _holdCenter = false;


        public Form1()
        {
            InitializeComponent();

            // Do not touch the Kinect while Visual Studio is showing the designer.
            if (System.ComponentModel.LicenseManager.UsageMode == System.ComponentModel.LicenseUsageMode.Designtime) return;

            mySensor = KinectSensor.GetDefault();
            if (mySensor != null)
            {
                mySensor.Open();

                _colorReader = mySensor.ColorFrameSource.OpenReader();
                _colorReader.FrameArrived += ColorReader_FrameArrived;

                _bodyReader = mySensor.BodyFrameSource.OpenReader();
                _bodyReader.FrameArrived += BodyReader_FrameArrived;

                try
                {
                    _faceSource = new FaceFrameSource(mySensor, 0, FaceFrameFeatures.RotationOrientation);
                    _faceReader = _faceSource.OpenReader();
                    _faceReader.FrameArrived += FaceReader_FrameArrived;
                }
                catch (Exception ex)
                {
                    MessageBox.Show(
                        "Kinect Face could not start:\n\n" + ex.Message +
                        "\n\nReference Microsoft.Kinect.Face.dll, copy Kinect20.Face.dll and the " +
                        "NuiDatabase folder next to the .exe, and build for x64.",
                        "Kinect Face", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                }
            }
        }

        private void Form1_Load(object sender, EventArgs e)
        {
            if (System.ComponentModel.LicenseManager.UsageMode == System.ComponentModel.LicenseUsageMode.Designtime) return;

            DoubleBuffered = true;
            LoadBackgroundImage();

            // "C" re-zeroes the neutral head pose.
            KeyPreview = true;
            KeyDown += (s, ev) => { if (ev.KeyCode == Keys.C) Recalibrate(); };

            // Camera view.
            picCamera.SizeMode = PictureBoxSizeMode.Zoom;
            picCamera.BackColor = Color.Black;

            // Angle / quaternion boxes are outputs only, and must stay above the cyber panels.
            txtYaw.ReadOnly = txtRoll.ReadOnly = txtPitch.ReadOnly = true;
            txtY.ReadOnly = txtW.ReadOnly = txtX.ReadOnly = txtZ.ReadOnly = true;
            foreach (Control c in new Control[] { txtYaw, txtRoll, txtPitch, txtW, txtX, txtY, txtZ,
                                                  lblYaw, lblRoll, lblPitch, lblW, lblX, lblY, lblZ })
                c.BringToFront();

            // COM port dropdown.
            cmbPort.DropDownStyle = ComboBoxStyle.DropDownList;
            FillPortList();
            if (cmbPort.Items.Count > 0)
            {
                int idx = cmbPort.Items.IndexOf(DEFAULT_COM_PORT);
                cmbPort.SelectedIndex = idx >= 0 ? idx : 0;
            }
            cmbPort.DropDown += (s, ev) =>
            {
                string sel = cmbPort.SelectedItem as string;
                FillPortList();
                if (sel != null && cmbPort.Items.Contains(sel)) cmbPort.SelectedItem = sel;
            };
        }

        // ============================================================
        // BACKGROUND IMAGE (robust loading)
        // ============================================================
        private void LoadBackgroundImage()
        {
            Image bg = null;

            try
            {
                var rm = new System.ComponentModel.ComponentResourceManager(typeof(Form1));
                foreach (string key in new[] { "picBackground.Image", "pictureBox1.Image", "$this.BackgroundImage" })
                {
                    bg = rm.GetObject(key) as Image;
                    if (bg != null) break;
                }
            }
            catch (Exception ex) { Debug.WriteLine("Background resource not found: " + ex.Message); }

            if (bg == null) bg = LoadBackgroundFromFile();
            if (bg == null) bg = CreateFallbackBackground();

            picBackground.Image = bg;
            picBackground.SizeMode = PictureBoxSizeMode.StretchImage;
            picBackground.SendToBack();

            // The transparent rounded panels paint the FORM's background, so the form gets the image too.
            BackgroundImage = bg;
            BackgroundImageLayout = ImageLayout.Stretch;
        }

        private static Image LoadBackgroundFromFile()
        {
            string[] names = { "background", "bg", "pictureBox1" };
            string[] exts = { ".png", ".jpg", ".jpeg", ".bmp" };
            try
            {
                var dir = new System.IO.DirectoryInfo(AppDomain.CurrentDomain.BaseDirectory);
                for (int up = 0; up < 5 && dir != null; up++, dir = dir.Parent)
                {
                    foreach (string n in names)
                    {
                        foreach (string x in exts)
                        {
                            string path = System.IO.Path.Combine(dir.FullName, n + x);
                            if (!System.IO.File.Exists(path)) continue;
                            using (var fs = System.IO.File.OpenRead(path))
                            using (var tmp = Image.FromStream(fs))
                            {
                                return new Bitmap(tmp); // copy so the file is not locked
                            }
                        }
                    }
                }
            }
            catch (Exception ex) { Debug.WriteLine("Background file load failed: " + ex.Message); }
            return null;
        }

        private static Image CreateFallbackBackground()
        {
            Bitmap bmp = new Bitmap(800, 450);
            using (Graphics g = Graphics.FromImage(bmp))
            using (LinearGradientBrush br = new LinearGradientBrush(
                new Rectangle(0, 0, 800, 450),
                Color.FromArgb(40, 40, 40), Color.FromArgb(176, 0, 0),
                LinearGradientMode.ForwardDiagonal))
            {
                g.FillRectangle(br, 0, 0, 800, 450);
            }
            return bmp;
        }

        private void FillPortList()
        {
            cmbPort.Items.Clear();
            foreach (string p in SerialPort.GetPortNames()) cmbPort.Items.Add(p);
        }

        // Run an action on the UI thread (safe from Kinect callback threads).
        private void PostUi(Action action)
        {
            if (IsDisposed || !IsHandleCreated) return;
            try { BeginInvoke(action); }
            catch (InvalidOperationException) { } // also covers ObjectDisposedException
        }


        private void Recalibrate()
        {
            _needCalibration = true; // look straight ahead
            _hasFiltered = false;
            _hasGood = false;
            _badFrames = 0;
        }

        private void StartDelayedCalibration()
        {
            var t = new System.Windows.Forms.Timer { Interval = 3000 }; // 3 s to sit straight
            t.Tick += (s, e) => { t.Stop(); t.Dispose(); Recalibrate(); };
            t.Start();
        }

        // ============================================================
        // CONNECT BUTTON (wired in your designer; also re-zeroes the head pose)
        // ============================================================
        private void btnConnect_Click(object sender, EventArgs e)
        {
            StartDelayedCalibration();   // was: Recalibrate();
            Recalibrate();

            bool open;
            lock (_servoSerialLock) { open = _servoPort != null && _servoPort.IsOpen; }

            if (open)
            {
                SendCentre();
                CloseServoSerialConnection();
                btnConnect.TextButton = "CONNECT";
                return;
            }

            string port = cmbPort.SelectedItem != null
                ? cmbPort.SelectedItem.ToString()
                : DEFAULT_COM_PORT;

            if (OpenServoSerialConnection(port))
            {
                _holdCenter = false;                 // bagong connection = tuloy ang pagsunod
                btnCenter.TextButton = "CENTER";
                btnConnect.TextButton = "DISCONNECT";
            }
        }

        private bool OpenServoSerialConnection(string portName)
        {
            try
            {
                lock (_servoSerialLock)
                {
                    _servoPort = new SerialPort(portName, SERVO_BAUD_RATE);
                    _servoPort.NewLine = "\n";
                    _servoPort.Encoding = Encoding.ASCII;
                    _servoPort.DtrEnable = true;
                    _servoPort.WriteTimeout = 100;
                    _servoPort.Open();
                }
                Thread.Sleep(1800); // Uno resets when the port opens
                for (int i = 0; i < _lastServo.Length; i++) _lastServo[i] = int.MinValue;
                return true;
            }
            catch (Exception ex)
            {
                MessageBox.Show(
                    "Could not connect to the Arduino on " + portName + ".\n\n" + ex.Message,
                    "Neck Servo Connection", MessageBoxButtons.OK, MessageBoxIcon.Warning);
                lock (_servoSerialLock) { _servoPort = null; }
                return false;
            }
        }

        private void CloseServoSerialConnection()
        {
            lock (_servoSerialLock)
            {
                if (_servoPort == null) return;
                try
                {
                    if (_servoPort.IsOpen) _servoPort.Close();
                    _servoPort.Dispose();
                }
                catch (Exception ex) { Debug.WriteLine("Error closing serial port: " + ex.Message); }
                finally { _servoPort = null; }
            }
        }

        // Park every servo at its centre position (the centre lives in the Arduino, so just send "C").
        private void SendCentre()
        {
            SendHome();
        }

        // ============================================================
        // CENTER BUTTON: balik sa gitna at huminto sa pagsunod; pindutin ulit para ituloy
        // ============================================================
        // Ang gitna ay nasa Arduino mismo (CENTER), kaya "C" lang ang ipapadala.
        private void SendHome()
        {
            try
            {
                lock (_servoSerialLock)
                {
                    if (_servoPort != null && _servoPort.IsOpen) _servoPort.WriteLine("C");
                }
            }
            catch (Exception ex) { Debug.WriteLine("Center command failed: " + ex.Message); }
        }

        private void btnCenter_Click(object sender, EventArgs e)
        {
            _holdCenter = !_holdCenter;

            if (_holdCenter)
            {
                SendHome();                                          // balik sa gitna agad
                for (int i = 0; i < _lastServo.Length; i++) _lastServo[i] = 0;
                btnCenter.TextButton = "RESUME";
            }
            else
            {
                Recalibrate();                                       // bagong neutral para walang talon pagbalik
                for (int i = 0; i < _lastServo.Length; i++) _lastServo[i] = int.MinValue;
                btnCenter.TextButton = "CENTER";
            }
        }

        // ============================================================
        // KINECT: COLOR FRAME -> picCamera (with tracking overlay)
        // ============================================================
        private void ColorReader_FrameArrived(object sender, ColorFrameArrivedEventArgs e)
        {
            // UI still painting the previous frame: skip this one.
            if (Thread.VolatileRead(ref _framePending) != 0) return;

            Bitmap display = null;

            using (ColorFrame frame = e.FrameReference.AcquireFrame())
            {
                if (frame == null) return;

                int width = frame.FrameDescription.Width;
                int height = frame.FrameDescription.Height;
                int needed = width * height * 4;
                if (_colorBuffer == null || _colorBuffer.Length != needed) _colorBuffer = new byte[needed];
                frame.CopyConvertedFrameDataToArray(_colorBuffer, ColorImageFormat.Bgra);

                using (Bitmap full = new Bitmap(width, height, PixelFormat.Format32bppRgb))
                {
                    BitmapData bd = full.LockBits(new Rectangle(0, 0, width, height),
                        ImageLockMode.WriteOnly, full.PixelFormat);
                    Marshal.Copy(_colorBuffer, 0, bd.Scan0, needed);
                    full.UnlockBits(bd);

                    display = new Bitmap(DISPLAY_W, DISPLAY_H, PixelFormat.Format32bppRgb);
                    using (Graphics g = Graphics.FromImage(display))
                    {
                        g.InterpolationMode = InterpolationMode.Bilinear;
                        g.SmoothingMode = SmoothingMode.AntiAlias;
                        g.DrawImage(full, 0, 0, DISPLAY_W, DISPLAY_H);
                        DrawTrackingOverlay(g);
                    }
                }
            }

            if (IsDisposed || !IsHandleCreated) { display.Dispose(); return; }

            Interlocked.Exchange(ref _framePending, 1);
            try
            {
                BeginInvoke(new Action(() =>
                {
                    Image old = picCamera.Image;
                    picCamera.Image = display;
                    if (old != null) old.Dispose();
                    Interlocked.Exchange(ref _framePending, 0);
                }));
            }
            catch (Exception)
            {
                display.Dispose();
                Interlocked.Exchange(ref _framePending, 0);
            }
        }

        private void DrawTrackingOverlay(Graphics g)
        {
            bool hasBody, hasNeck;
            PointF head, neck, ss, sl, sr;
            double yaw, pitch, roll;

            lock (_dataLock)
            {
                hasBody = _hasBody; hasNeck = _hasNeck;
                head = _headPt; neck = _neckPt; ss = _spineShoulderPt;
                sl = _shoulderLPt; sr = _shoulderRPt;
                yaw = _yaw; pitch = _pitch; roll = _roll;
            }

            if (!hasBody) return;

            // Upper neck chain: head -> neck -> shoulder centre (+ shoulders for reference)
            using (Pen red = new Pen(Color.Red, 3))
            using (Pen yellow = new Pen(Color.Yellow, 2))
            {
                DrawLine(g, red, head, neck);
                DrawLine(g, red, neck, ss);
                DrawLine(g, red, ss, sl);
                DrawLine(g, red, ss, sr);

                foreach (PointF p in new[] { head, neck, ss, sl, sr })
                {
                    if (!IsValid(p)) continue;
                    float x = p.X * DISPLAY_SCALE, y = p.Y * DISPLAY_SCALE;
                    g.DrawEllipse(yellow, x - 6, y - 6, 12, 12);
                }
            }

            if (hasNeck && IsValid(head))
            {
                string txt = string.Format(CultureInfo.InvariantCulture,
                    "Yaw {0:F1}  Pitch {1:F1}  Roll {2:F1}", yaw, pitch, roll);
                float tx = Math.Max(4f, Math.Min(DISPLAY_W - 240f, head.X * DISPLAY_SCALE - 100f));
                float ty = Math.Max(4f, Math.Min(DISPLAY_H - 24f, head.Y * DISPLAY_SCALE - 50f));
                using (Font f = new Font("Arial", 11f, FontStyle.Bold))
                {
                    g.DrawString(txt, f, Brushes.Black, tx + 1, ty + 1);
                    g.DrawString(txt, f, Brushes.Lime, tx, ty);
                }
            }
        }

        private static void DrawLine(Graphics g, Pen pen, PointF a, PointF b)
        {
            if (!IsValid(a) || !IsValid(b)) return;
            g.DrawLine(pen, a.X * DISPLAY_SCALE, a.Y * DISPLAY_SCALE, b.X * DISPLAY_SCALE, b.Y * DISPLAY_SCALE);
        }

        private static bool IsValid(PointF p)
        {
            return !float.IsInfinity(p.X) && !float.IsInfinity(p.Y) &&
                   !float.IsNaN(p.X) && !float.IsNaN(p.Y);
        }

        // ============================================================
        // KINECT: BODY FRAME -> neck joints for the overlay + face tracking id
        // ============================================================
        private void BodyReader_FrameArrived(object sender, BodyFrameArrivedEventArgs e)
        {
            using (BodyFrame bodyFrame = e.FrameReference.AcquireFrame())
            {
                if (bodyFrame == null) return;
                if (bodies == null) bodies = new Body[bodyFrame.BodyCount];
                bodyFrame.GetAndRefreshBodyData(bodies);
            }

            Body tracked = null;
            foreach (Body b in bodies)
            {
                if (b != null && b.IsTracked) { tracked = b; break; }
            }

            if (tracked == null)
            {
                lock (_dataLock) { _hasBody = false; _hasNeck = false; }
                return;
            }

            // Tell the face tracker which person to follow.
            if (_faceSource != null && _faceSource.TrackingId != tracked.TrackingId)
                _faceSource.TrackingId = tracked.TrackingId;

            Joint headJ = tracked.Joints[JointType.Head];
            Joint neckJ = tracked.Joints[JointType.Neck];
            Joint ssJ = tracked.Joints[JointType.SpineShoulder];
            Joint slJ = tracked.Joints[JointType.ShoulderLeft];
            Joint srJ = tracked.Joints[JointType.ShoulderRight];

            CoordinateMapper mapper = mySensor.CoordinateMapper;
            ColorSpacePoint head = mapper.MapCameraPointToColorSpace(headJ.Position);
            ColorSpacePoint neck = mapper.MapCameraPointToColorSpace(neckJ.Position);
            ColorSpacePoint ss = mapper.MapCameraPointToColorSpace(ssJ.Position);
            ColorSpacePoint sl = mapper.MapCameraPointToColorSpace(slJ.Position);
            ColorSpacePoint sr = mapper.MapCameraPointToColorSpace(srJ.Position);

            bool neckTracked =
                headJ.TrackingState != TrackingState.NotTracked &&
                neckJ.TrackingState != TrackingState.NotTracked;

            lock (_dataLock)
            {
                _hasBody = true;
                _hasNeck = neckTracked;
                _headPt = new PointF(head.X, head.Y);
                _neckPt = new PointF(neck.X, neck.Y);
                _spineShoulderPt = new PointF(ss.X, ss.Y);
                _shoulderLPt = new PointF(sl.X, sl.Y);
                _shoulderRPt = new PointF(sr.X, sr.Y);
            }
        }

        // ============================================================
        // KINECT: FACE FRAME -> quaternion -> yaw/pitch/roll -> GUI + Arduino (head angles)
        // ============================================================
        private void FaceReader_FrameArrived(object sender, FaceFrameArrivedEventArgs e)
        {
            using (FaceFrame frame = e.FrameReference.AcquireFrame())
            {
                if (frame == null) return;
                FaceFrameResult result = frame.FaceFrameResult;
                if (result == null) return;

                Microsoft.Kinect.Vector4 fq = result.FaceRotationQuaternion;
                NumQuat qFace = new NumQuat(fq.X, fq.Y, fq.Z, fq.W);
                if (qFace.Length() < 0.5f) return; // invalid data
                qFace = NumQuat.Normalize(qFace);

                // Neutral pose (looking straight ahead) so every angle starts at 0.
                if (_needCalibration)
                {
                    _neutral = qFace;
                    _needCalibration = false;
                }

                NumQuat q = NumQuat.Normalize(NumQuat.Multiply(NumQuat.Inverse(_neutral), qFace));
                if (q.W < 0) q = new NumQuat(-q.X, -q.Y, -q.Z, -q.W); // shortest rotation

                double w = q.W, x = q.X, y = q.Y, z = q.Z;

                double pitch = Math.Atan2(2.0 * ((y * z) + (w * x)), (w * w) - (x * x) - (y * y) + (z * z)) * 180.0 / Math.PI;
                double yaw = Math.Asin(ClampDouble(2.0 * ((w * y) - (x * z)), -1.0, 1.0)) * 180.0 / Math.PI;
                double roll = Math.Atan2(2.0 * ((x * y) + (w * z)), (w * w) - (x * x) + (y * y) - (z * z)) * 180.0 / Math.PI;

                pitch = -pitch;

                // ---- GUARD: huwag sundan ang sirang data ----
                if (!_hasGood)
                {
                    _gYaw = yaw; _gPitch = pitch; _gRoll = roll;
                    _hasGood = true;
                    _badFrames = 0;
                }
                else if (Math.Abs(pitch) > PITCH_TRUST)
                {
                    // Sobrang yuko: sundan lang ang pitch (naka-clamp), i-freeze ang yaw at roll.
                    _gPitch = ClampDouble(pitch, -PITCH_TRUST, PITCH_TRUST);
                }
                else
                {
                    bool jump = Math.Abs(yaw - _gYaw) > MAX_JUMP_DEG ||
                                Math.Abs(pitch - _gPitch) > MAX_JUMP_DEG ||
                                Math.Abs(roll - _gRoll) > MAX_JUMP_DEG;

                    if (jump && _badFrames < BAD_FRAMES_RESET)
                    {
                        _badFrames++;            // itapon ang frame, panatilihin ang huling mabuti
                    }
                    else
                    {
                        _gYaw = yaw; _gPitch = pitch; _gRoll = roll;
                        _badFrames = 0;
                    }
                }
                yaw = _gYaw; pitch = _gPitch; roll = _gRoll;
                // ---- katapusan ng GUARD ----

                lock (_dataLock) { _yaw = yaw * DISPLAY_YAW_SIGN; _pitch = pitch * DISPLAY_PITCH_SIGN; _roll = roll; _hasNeck = true; }

                // Smooth the head angles before they are sent to the Arduino.
                if (!_hasFiltered)
                {
                    _fYaw = yaw; _fPitch = pitch; _fRoll = roll;
                    _hasFiltered = true;
                }
                else
                {
                    _fYaw = AdaptiveFilter(_fYaw, yaw);
                    _fPitch = AdaptiveFilter(_fPitch, pitch);
                    _fRoll = AdaptiveFilter(_fRoll, roll);
                }

                string sW = w.ToString("F4", CultureInfo.InvariantCulture);
                string sX = x.ToString("F4", CultureInfo.InvariantCulture);
                string sY = y.ToString("F4", CultureInfo.InvariantCulture);
                string sZ = z.ToString("F4", CultureInfo.InvariantCulture);
                string sYaw = (yaw * DISPLAY_YAW_SIGN).ToString("F1", CultureInfo.InvariantCulture);
                string sPitch = (pitch * DISPLAY_PITCH_SIGN).ToString("F1", CultureInfo.InvariantCulture);
                string sRoll = roll.ToString("F1", CultureInfo.InvariantCulture);

                PostUi(() =>
                {
                    txtW.Text = sW;
                    txtX.Text = sX;
                    txtY.Text = sY;
                    txtZ.Text = sZ;
                    txtYaw.Text = sYaw;
                    txtRoll.Text = sRoll;
                    txtPitch.Text = sPitch;
                    Text = "Head (yaw pitch roll): " + sYaw + " " + sPitch + " " + sRoll;
                });

                SendNeckCommand(_fYaw, _fPitch, _fRoll);
            }
        }

        // ============================================================
        // SERIAL OUTPUT (head angles; the Arduino does the IK)
        // ============================================================
        // Protocol: "H,<yaw10>,<pitch10>,<roll10>\n"  (head degrees x10, ang Arduino ang gumagawa ng IK)
        private static string BuildHeadCommand(int[] h)
        {
            return string.Format(CultureInfo.InvariantCulture, "H,{0},{1},{2}", h[0], h[1], h[2]);
        }

        private void SendNeckCommand(double yaw, double pitch, double roll)
        {
            if (_holdCenter) return;
            if (_servoPort == null || !_servoPort.IsOpen) return;

            long now = _servoStopwatch.ElapsedMilliseconds;
            if (now - _lastServoSendTime < SERVO_SEND_INTERVAL_MS) return;

            int[] h = {
                (int)Math.Round(ClampDouble(yaw,   -YAW_RANGE,   YAW_RANGE)   * 10.0),
                (int)Math.Round(ClampDouble(pitch, -PITCH_RANGE, PITCH_RANGE) * 10.0),
                (int)Math.Round(ClampDouble(roll,  -ROLL_RANGE,  ROLL_RANGE)  * 10.0)
            };

            bool changed = false;
            for (int i = 0; i < 3; i++)
                if (_lastServo[i] == int.MinValue || Math.Abs(h[i] - _lastServo[i]) >= 3) { changed = true; break; } // 0.3 deg
            if (!changed) return;

            try
            {
                lock (_servoSerialLock)
                {
                    if (_servoPort != null && _servoPort.IsOpen && !_holdCenter)
                        _servoPort.WriteLine(BuildHeadCommand(h));
                }
                _lastServo[0] = h[0]; _lastServo[1] = h[1]; _lastServo[2] = h[2];
                _lastServoSendTime = now;
            }
            catch (Exception ex) { Debug.WriteLine("Servo serial write failed: " + ex.Message); }
        }

        // ============================================================
        // MATH HELPERS
        // ============================================================
        // Adaptive filter: small noise is smoothed hard, fast movement passes through.
        private static double AdaptiveFilter(double prev, double next)
        {
            double delta = Math.Abs(next - prev);
            if (delta < ANGLE_DEADBAND) return prev;
            double t = ClampDouble(delta / FILTER_FAST_DEG, 0.0, 1.0);
            double a = FILTER_ALPHA_MIN + (FILTER_ALPHA_MAX - FILTER_ALPHA_MIN) * t;
            return a * next + (1.0 - a) * prev;
        }

        private static double ClampDouble(double v, double min, double max)
        {
            if (v < min) return min;
            if (v > max) return max;
            return v;
        }

        // ============================================================
        // SHUTDOWN
        // ============================================================
        private void Form1_FormClosing(object sender, FormClosingEventArgs e)
        {
            SendCentre();
            CloseServoSerialConnection();

            if (_faceReader != null) { _faceReader.Dispose(); _faceReader = null; }
            if (_faceSource != null) { _faceSource.Dispose(); _faceSource = null; }
            if (_colorReader != null) { _colorReader.Dispose(); _colorReader = null; }
            if (_bodyReader != null) { _bodyReader.Dispose(); _bodyReader = null; }
            if (mySensor != null) { mySensor.Close(); mySensor = null; }
        }

        // ============================================================
        // Handlers referenced by your InitializeComponent (each defined once)
        // ============================================================
        private void lblY_Click(object sender, EventArgs e) { }
        private void cyberTitleQuaternion_Load(object sender, EventArgs e) { }
        private void txtYaw_TextChanged(object sender, EventArgs e) { }
        private void txtRoll_TextChanged(object sender, EventArgs e) { }
        private void txtPitch_TextChanged(object sender, EventArgs e) { }
        private void txtY_TextChanged(object sender, EventArgs e) { }
        private void txtW_TextChanged(object sender, EventArgs e) { }
        private void txtX_TextChanged(object sender, EventArgs e) { }
        private void txtZ_TextChanged(object sender, EventArgs e) { }
        private void cmbPort_SelectedIndexChanged(object sender, EventArgs e) { }
    }
}