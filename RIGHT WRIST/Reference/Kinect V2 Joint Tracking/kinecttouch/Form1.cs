using System;
using System.ComponentModel;
using System.Drawing;
using System.Drawing.Imaging;
using System.IO.Ports;
using System.Numerics;
using System.Runtime.InteropServices;
using System.Text;
using System.Windows.Forms;
using Emgu.CV;
using Emgu.CV.Structure;
using Microsoft.Kinect;

namespace head_control
{
    public partial class Form1 : Form
    {
        private sealed class WristCapture
        {
            public BodySnapshot Raw, Solver;
            public ulong Id;
            public long SensorTicks;
            public int Tick;
            public float Pitch, Yaw;
        }
        private volatile WristCapture _capture;
        private KinectSensor _sensor;
        private MultiSourceFrameReader _colorReader;
        private BodyFrameReader _bodyReader;
        private Body[] _bodies;

        private readonly object _imageLock = new object();
        private Image<Bgr, byte> _colorBase;
        private Image<Bgr, byte> _currentDisplay;

        private readonly DemoScope _scope;
        private readonly ScopeProfile _profile;
        private readonly IkSolver _ik = new IkSolver();
        private readonly object _ikLock = new object();
        private volatile WristCapture _latestPose;
        private BodySnapshot _smoothedSnapshot;
        private float[] _angles = IkSolver.NeutralAngles();
        private readonly SerialLink _serial = new SerialLink();
        private Skeleton3DView vizView;
        private readonly Timer _sendTimer = new Timer();
        private int _sequence;
        private volatile bool _outputEnabled;
        private bool _recordIkRange;
        private int _lastUiTick;
        private int _lastIkTick;
        private int _lastBodySeenTick;
        private bool _bodyAcquired;
        private ulong _lockedBodyId;

        // Kinect / processing configuration.
        private float _displayScale = 1.0f;
        private int _uiRateHz = 15;
        private int _ikRateHz = 30;
        private float _smoothFactor = 0.40f;
        private bool _showCamera = true;
        private bool _skeletonOverlay = true;
        private BodySelectionMode _bodySelection = BodySelectionMode.Closest;

        public Form1() : this(DemoScope.RightWrist)
        {
        }

        public Form1(DemoScope scope)
        {
            _scope = scope;
            _profile = DemoScopes.Current;
            InitializeComponent();

            // Skip runtime-only initialization in the WinForms designer. This keeps
            // the design surface independent of Kinect, timers, serial ports, and
            // the custom 3D viewport.
            if (LicenseManager.UsageMode == LicenseUsageMode.Runtime)
            {
                CreateVisualizationView();
                SetupUi();
                ApplyScopeToUi();
                ApplyTheme();
                StartKinect();
            }
        }

        /// <summary>
        /// The custom 3D viewport is created in code rather than in Form1.Designer.cs.
        /// This keeps the WinForms designer independent of the custom control type,
        /// so the designer can always open and edit the standard controls.
        /// </summary>
        private void CreateVisualizationView()
        {
            vizView = new Skeleton3DView();
            vizView.Anchor = AnchorStyles.Top | AnchorStyles.Bottom |
                             AnchorStyles.Left | AnchorStyles.Right;
            vizView.BackColor = Color.FromArgb(16, 18, 24);
            vizView.Location = new Point(12, 12);
            vizView.Name = "vizView";
            vizView.Size = new Size(1220, 950);
            vizView.TabIndex = 0;
            tabPage4.Controls.Add(vizView);
        }

        private void SetupUi()
        {
            SetupCombo(cmbBaud, new string[] { "115200", "57600", "9600" }, 0);
            SetupCombo(cmbDisplayScale, new string[] { "100%", "75%", "50%", "34%" }, 0);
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

            chkShowCamera.Checked = true;
            chkSkeletonOverlay.Checked = true;

            RefreshPorts();
            BuildConfigGrid();

            _sendTimer.Interval = 1000 / RobotConfig.SendRateHz;
            _sendTimer.Tick += SendTimer_Tick;
            _sendTimer.Start();

            SetCalibrationStatus("Calibration: waiting for first tracked pose");
            SetTrackingStatus("Tracking: waiting for body");
            SetReachStatus("Reach: -");
            lblSerialStatus.Text = _serial.Status;

            ApplyKinectConfig();
        }

        private void StartKinect()
        {
            try
            {
                _sensor = KinectSensor.GetDefault();
                if (_sensor == null)
                {
                    lblKinectInfo.Text = "No Kinect v2 sensor detected.\r\n\r\n" +
                        "Check the USB 3.0 connection and the Kinect for Windows SDK 2.0 runtime.";
                    SetHeaderSensorStatus("Kinect v2 / not found", Coral);
                    return;
                }

                _sensor.Open();
                _colorReader = _sensor.OpenMultiSourceFrameReader(FrameSourceTypes.Color);
                _colorReader.MultiSourceFrameArrived += ColorReader_MultiSourceFrameArrived;
                _bodyReader = _sensor.BodyFrameSource.OpenReader();
                _bodyReader.FrameArrived += BodyReader_FrameArrived;
                PopulateKinectInfo();
                SetHeaderSensorStatus("Kinect v2 / live", Cyan);
            }
            catch (Exception ex)
            {
                lblKinectInfo.Text = "Kinect start failed: " + ex.Message;
                SetHeaderSensorStatus("Kinect v2 / error", Coral);
            }
        }

        private void PopulateKinectInfo()
        {
            if (_sensor == null)
                return;

            try
            {
                StringBuilder sb = new StringBuilder();
                sb.AppendLine("Kinect v2 sensor connected");
                sb.AppendLine();

                FrameDescription color = _sensor.ColorFrameSource.FrameDescription;
                FrameDescription depth = _sensor.DepthFrameSource.FrameDescription;
                FrameDescription ir = _sensor.InfraredFrameSource.FrameDescription;

                sb.AppendFormat("Color    : {0} x {1}\r\n", color.Width, color.Height);
                sb.AppendFormat("Depth    : {0} x {1}\r\n", depth.Width, depth.Height);
                sb.AppendFormat("Infrared : {0} x {1}\r\n", ir.Width, ir.Height);
                sb.AppendLine("Capture  : up to 30 Hz");
                sb.AppendLine();
                sb.AppendLine("Frame delivery is controlled by the sensor firmware.");
                sb.AppendLine("The controls on the left scale the display and set the");
                sb.AppendLine("PC-side UI / IK processing rates.");
                lblKinectInfo.Text = sb.ToString();
            }
            catch (Exception ex)
            {
                lblKinectInfo.Text = "Sensor info unavailable: " + ex.Message;
            }
        }

        private static void SetupCombo(ComboBox combo, string[] items, int selected)
        {
            combo.Items.Clear();
            combo.Items.AddRange(items);
            combo.SelectedIndex = selected;
        }

        private void RefreshPorts()
        {
            string current = cmbPort.Text;
            cmbPort.Items.Clear();
            foreach (string name in SerialPort.GetPortNames())
                cmbPort.Items.Add(name);
            if (cmbPort.Items.Count > 0)
            {
                int index = cmbPort.Items.IndexOf(current);
                cmbPort.SelectedIndex = index >= 0 ? index : 0;
            }
            else
            {
                cmbPort.Text = "";
            }
        }

        private void BuildConfigGrid()
        {
            dgvServoConfig.Rows.Clear();
            dgvServoConfig.Columns.Clear();

            dgvServoConfig.Columns.Add("Index", "#");
            dgvServoConfig.Columns.Add("Name", "Servo");
            dgvServoConfig.Columns.Add("Axis", "Axis");
            dgvServoConfig.Columns.Add("Pin", "Uno");
            dgvServoConfig.Columns["Pin"].ToolTipText = "Arduino Uno digital pin. ESP32-S3 and Mega pins are in README.md.";
            dgvServoConfig.Columns.Add("Min", "Min");
            dgvServoConfig.Columns.Add("Max", "Max");
            dgvServoConfig.Columns.Add("Neutral", "Neutral");
            dgvServoConfig.Columns.Add("Tpose", "Tpose");
            dgvServoConfig.Columns.Add("Invert", "Inv");
            dgvServoConfig.Columns.Add("Speed", "Speed deg/s");
            dgvServoConfig.Columns.Add("Accel", "Accel deg/s2");
            dgvServoConfig.Columns.Add("Tau", "Tau ms");
            dgvServoConfig.Columns.Add("Deadband", "Dead");
            dgvServoConfig.Columns.Add("Zero", "Zero");
            dgvServoConfig.Columns.Add("IkMin", "IK min");
            dgvServoConfig.Columns.Add("IkMax", "IK max");
            dgvServoConfig.Columns.Add("IkSpan", "IK span");

            for (int i = 0; i < _profile.ActiveServoIndices.Length; i++)
            {
                int servoIndex = _profile.ActiveServoIndices[i];
                ServoConfig c = RobotConfig.Servos[servoIndex];
                int row = dgvServoConfig.Rows.Add(
                    c.Index, c.Name, c.Axis, servoIndex == (int)ServoIndex.RWristPitch ? "D9" : "D10", c.Min, c.Max, c.Neutral,
                    c.TposeAngle, c.Invert, c.SpeedDegPerSec, c.AccelDegPerSec2,
                    c.TauMs, c.DeadbandDeg, c.ZeroOffset, string.Empty, string.Empty, string.Empty);
                dgvServoConfig.Rows[row].Cells[0].ReadOnly = true;
                dgvServoConfig.Rows[row].Cells[1].ReadOnly = true;
                dgvServoConfig.Rows[row].Cells[2].ReadOnly = true;
                dgvServoConfig.Rows[row].Cells[3].ReadOnly = true;
                dgvServoConfig.Rows[row].Cells[14].ReadOnly = true;
                dgvServoConfig.Rows[row].Cells[15].ReadOnly = true;
                dgvServoConfig.Rows[row].Cells[16].ReadOnly = true;
            }
        }

        private void ApplyScopeToUi()
        {
            Text = _profile.WindowTitle;

        }

        private void ColorReader_MultiSourceFrameArrived(object sender, MultiSourceFrameArrivedEventArgs e)
        {
            if (!_showCamera)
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
                byte[] data = new byte[width * height * 4];
                frame.CopyConvertedFrameDataToArray(data, ColorImageFormat.Bgra);

                Image<Bgr, byte> image;
                using (Bitmap bitmap = new Bitmap(width, height, PixelFormat.Format32bppRgb))
                {
                    BitmapData bits = bitmap.LockBits(
                        new Rectangle(0, 0, width, height),
                        ImageLockMode.WriteOnly,
                        bitmap.PixelFormat);
                    Marshal.Copy(data, 0, bits.Scan0, data.Length);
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

                PublishImage(image, false);
            }
        }

        private void BodyReader_FrameArrived(object sender, BodyFrameArrivedEventArgs e)
        {
            long sensorTicks;
            using (BodyFrame bodyFrame = e.FrameReference.AcquireFrame())
            {
                if (bodyFrame == null)
                    return;
                sensorTicks = bodyFrame.RelativeTime.Ticks;
                if (_bodies == null)
                    _bodies = new Body[bodyFrame.BodyCount];
                bodyFrame.GetAndRefreshBodyData(_bodies);
            }

            int nowTick = Environment.TickCount;
            Body chosen = SelectPrimaryBody();
            BodySnapshot raw = BodySnapshot.FromBody(chosen);
            _latestPose = raw == null ? null : new WristCapture { Raw = raw, Tick = nowTick };
            if (raw == null)
            {
                _capture = null;
                // Debounce a single missing frame so the UI does not flash.
                if (_bodyAcquired && nowTick - _lastBodySeenTick <= 350)
                    return;

                _bodyAcquired = false;
                _lockedBodyId = 0;
                UiInvoke(delegate
                {
                    UpdateJointPositions(null);
                    SetTrackingStatus(DescribeNoBody(chosen));
                });
                return;
            }

            _lastBodySeenTick = nowTick;
            _bodyAcquired = true;

            if (!_ik.IsCalibrated)
            {
                if (raw.CalibrationReady && raw.IsCalibrationPose())
                {
                    lock (_ikLock)
                    {
                        if (!_ik.IsCalibrated)
                        {
                            _ik.Calibrate(raw);
                            UiInvoke(delegate { SetCalibrationStatus("Calibration: straight wrist captured"); });
                        }
                    }
                }
                else
                {
                    UiInvoke(delegate { SetCalibrationStatus("Calibration: straighten wrist and show fingertips and thumb"); });
                }
            }

            bool accepted;
            bool palmSideJump;
            lock (_ikLock)
                accepted = _ik.AcceptWristFrame(raw, out palmSideJump);

            if (!accepted) _capture = null;
            if (accepted)
                _smoothedSnapshot = _smoothFactor <= 0.001f
                    ? raw
                    : BodySnapshot.Lerp(_smoothedSnapshot, raw, 1f - _smoothFactor);
            BodySnapshot snapshot = accepted ? _smoothedSnapshot : raw;

            int now = nowTick;
            bool reachable = accepted;
            if (accepted && now - _lastIkTick >= Math.Max(20, 1000 / Math.Max(1, _ikRateHz)))
            {
                _lastIkTick = now;
                IkResult result;
                lock (_ikLock)
                    result = _ik.Solve(snapshot, _angles, out reachable);
                _angles = result.Angles;
                _capture = reachable ? new WristCapture {
                    Raw = raw, Solver = snapshot, Tick = now, Id = chosen.TrackingId,
                    SensorTicks = sensorTicks, Pitch = _angles[(int)ServoIndex.RWristPitch],
                    Yaw = _angles[(int)ServoIndex.RWristYaw]
                } : null;

                if (_recordIkRange && reachable)
                    RecordIkRange();
            }
            if (_skeletonOverlay)
                DrawSkeleton(snapshot);

            if (now - _lastUiTick >= Math.Max(15, 1000 / Math.Max(1, _uiRateHz)))
            {
                _lastUiTick = now;

                Vector3[] tracked = snapshot.ToArray();
                bool[] trackedValid = snapshot.ToValidityArray();
                Vector3[] solved;
                lock (_ikLock)
                    solved = accepted ? _ik.ForwardKinematics(_angles, snapshot) : null;
                string ikDebug = BuildIkDebugText(snapshot, solved);
                bool reach = reachable;
                BodySnapshot display = snapshot;

                UiInvoke(delegate
                {
                    UpdateJointPositions(raw);
                    UpdateDisplays(display, reach, palmSideJump);
                    vizView.SetPose(tracked, trackedValid, solved);
                    vizView.SetDebugText(ikDebug);
                });
            }
        }

        private void SaveWristPose(object sender, EventArgs e)
        {
            WristCapture pose = _capture;
            if (pose == null || unchecked((uint)(Environment.TickCount - pose.Tick)) > 350)
            {
                MessageBox.Show(this, "Calibrate and hold a tracked wrist pose before saving.");
                return;
            }
            using (var dialog = new SaveFileDialog { Filter = "CSV files (*.csv)|*.csv",
                FileName = "wrist-" + DateTime.Now.ToString("yyyyMMdd-HHmmss-fff") + ".csv" })
            {
                if (dialog.ShowDialog(this) != DialogResult.OK) return;
                try { System.IO.File.WriteAllText(dialog.FileName, FormatPose(pose)); }
                catch (Exception ex) when (ex is System.IO.IOException || ex is UnauthorizedAccessException)
                {
                    MessageBox.Show(this, "Could not save the pose. " + ex.Message);
                }
            }
        }

        private static string FormatPose(WristCapture pose)
        {
            var csv = new StringBuilder("tracking_id,sensor_ticks,stage,joint,x_m,y_m,z_m,ik_deg\r\n");
            var culture = System.Globalization.CultureInfo.InvariantCulture;
            string prefix = pose.Id.ToString(culture) + "," + pose.SensorTicks.ToString(culture) + ",";
            string[] names = { "ElbowRight", "WristRight", "HandRight", "HandTipRight", "ThumbRight" };
            foreach (string stage in new[] { "raw", "solver" })
            {
                BodySnapshot sample = stage == "raw" ? pose.Raw : pose.Solver;
                Vector3[] points = sample.ToArray();
                bool[] valid = sample.ToValidityArray();
                for (int i = 0; i < names.Length; i++)
                {
                    csv.Append(prefix).Append(stage).Append(',').Append(names[i]);
                    if (valid[i])
                        csv.AppendFormat(culture, ",{0:R},{1:R},{2:R},", points[i].X, points[i].Y, points[i].Z);
                    else
                        csv.Append(",,,,");
                    csv.AppendLine();
                }
            }
            csv.Append(prefix).Append("output,RWristPitch,,,,").AppendLine(pose.Pitch.ToString("R", culture));
            csv.Append(prefix).Append("output,RWristYaw,,,,").AppendLine(pose.Yaw.ToString("R", culture));
            return csv.ToString();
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
                int score = CountActiveJoints(body);
                if (score <= 0)
                    continue;

                if (_bodySelection == BodySelectionMode.FirstLocked &&
                    _lockedBodyId != 0 && body.TrackingId == _lockedBodyId)
                {
                    best = body;
                    break;
                }

                float depth = body.Joints[JointType.ElbowRight].Position.Z;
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

            _lockedBodyId = best.TrackingId;
            return best;
        }

        private static int CountActiveJoints(Body body)
        {
            if (!IsJointAvailable(body, JointType.ElbowRight))
                return 0;
            int count = 1;
            if (IsJointAvailable(body, JointType.WristRight)) count++;
            if (IsJointAvailable(body, JointType.HandRight)) count++;
            if (IsJointAvailable(body, JointType.HandTipRight)) count++;
            if (IsJointAvailable(body, JointType.ThumbRight)) count++;
            return count;
        }

        private static bool IsJointAvailable(Body body, JointType type)
        {
            return body.Joints[type].TrackingState != TrackingState.NotTracked;
        }

        private string DescribeNoBody(Body chosen)
        {
            if (chosen != null)
                return "Tracking: body seen / waiting for active joints";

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

        private void DrawSkeleton(BodySnapshot s)
        {
            Image<Bgr, byte> image;
            lock (_imageLock)
            {
                if (_colorBase == null)
                    return;
                image = _colorBase.Clone();
            }

            Vector3[] joints = s.ToArray();
            bool[] valid = s.ToValidityArray();
            Point[] points = new Point[joints.Length];
            for (int i = 0; i < joints.Length; i++)
                if (valid[i]) valid[i] = TryMap(joints[i], out points[i]);

            DrawBone(image, points, valid, 0, 1);
            DrawBone(image, points, valid, 1, 2);
            DrawBone(image, points, valid, 1, 3);
            DrawBone(image, points, valid, 1, 4);

            for (int i = 0; i < points.Length; i++)
            {
                if (points[i].X >= 0 && valid[i])
                    image.Draw(new CircleF(points[i], 7), new Bgr(0, 220, 255), 3);
            }

            PublishImage(image, true);
        }

        private bool TryMap(Vector3 position, out Point point)
        {
            point = new Point(-1, -1);
            if (_sensor == null)
                return false;
            CameraSpacePoint cameraPoint = new CameraSpacePoint { X = position.X, Y = position.Y, Z = position.Z };
            ColorSpacePoint colorPoint = _sensor.CoordinateMapper.MapCameraPointToColorSpace(cameraPoint);
            if (float.IsNaN(colorPoint.X) || float.IsInfinity(colorPoint.X) ||
                float.IsNaN(colorPoint.Y) || float.IsInfinity(colorPoint.Y))
                return false;
            point = new Point((int)colorPoint.X, (int)colorPoint.Y);
            return point.X >= 0 && point.Y >= 0 && point.X < 1920 && point.Y < 1080;
        }

        private static void DrawBone(Image<Bgr, byte> image, Point[] points, bool[] valid, int a, int b)
        {
            if (!valid[a] || !valid[b] || points[a].X < 0 || points[b].X < 0)
                return;
            image.Draw(new LineSegment2D(points[a], points[b]), new Bgr(Color.OrangeRed), 4);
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

            UiInvoke(delegate
            {
                Image<Bgr, byte> old = _currentDisplay;
                _currentDisplay = display;
                imageBox2.Image = display;
                if (old != null && !ReferenceEquals(old, display))
                {
                    try { old.Dispose(); }
                    catch (Exception) { }
                }
            });
        }

        private void UpdateDisplays(BodySnapshot s, bool reachable, bool palmSideJump)
        {
            SetTrackingStatus(BuildTrackingStatus(s, reachable, palmSideJump));
            SetReachStatus(reachable ? "Reach: OK" : "Reach: holding last angles");
            lblSerialStatus.Text = _serial.Status;
            RefreshRangeCells();
        }

        private string BuildTrackingStatus(BodySnapshot s, bool reachable, bool palmSideJump)
        {
            StringBuilder sb = new StringBuilder();
            sb.Append("Tracking: body ").Append(_lockedBodyId);

            s.TryGetWristFrame(out _, out _, out _, out _, out WristView view);
            sb.Append(reachable ? " | Right wrist tracking" : " | Right wrist HOLD");
            if (palmSideJump) sb.Append(" | Palm side jump");
            if (view == WristView.EndOn) sb.Append(" | Hand end-on");
            if (view == WristView.EdgeOn) sb.Append(" | Palm edge-on");
            return sb.ToString();
        }

        private void UpdateJointPositions(BodySnapshot s)
        {
            posWristR.Text = PositionText("Right wrist", s != null && s.WristRValid ? s.WristR : (Vector3?)null);
            posThumbR.Text = PositionText("Right thumb", s != null && s.ThumbRTracked ? s.ThumbR : (Vector3?)null);
            posHandTipR.Text = PositionText("Right hand tip", s != null && s.HandTipRTracked ? s.HandTipR : (Vector3?)null);
            posElbowR.Text = PositionText("Right elbow", s != null && s.ElbowRValid ? s.ElbowR : (Vector3?)null);
        }

        private static string PositionText(string name, Vector3? position)
        {
            if (!position.HasValue)
                return name + "\r\nNot tracked";

            Vector3 v = position.Value;
            return string.Format(
                "{0}\r\nX  {1:0.000}\r\nY  {2:0.000}\r\nZ  {3:0.000}",
                name, v.X, v.Y, v.Z);
        }

        private static string WristAngleText(float[] ik, float[] targets, bool calibrated)
        {
            int pitch = (int)ServoIndex.RWristPitch;
            int yaw = (int)ServoIndex.RWristYaw;
            // Extension and radial deviation increase the displayed angle from 90 degrees.
            return string.Format("Axis   Angle    IK  Target\r\nPitch  {0,5} {1,5:F0}  {2,6}\r\nYaw    {3,5} {4,5:F0}  {5,6}",
                calibrated ? (90f + (ik[pitch] - RobotConfig.Servos[pitch].Neutral)).ToString("F0") : "--",
                ik[pitch], targets == null ? "--" : SerialLink.ToWireAngle(targets[pitch]).ToString(),
                calibrated ? (90f - (ik[yaw] - RobotConfig.Servos[yaw].Neutral)).ToString("F0") : "--",
                ik[yaw], targets == null ? "--" : SerialLink.ToWireAngle(targets[yaw]).ToString())
                + (targets == null ? "\r\nSet straight pose in Servo Control." : "");
        }
        private string BuildIkDebugText(BodySnapshot tracked, Vector3[] solved)
        {
            StringBuilder sb = new StringBuilder();
            sb.AppendFormat("IK {0}   calibration pose {1}   limits {2}   scope {3}   range {4}\n",
                _ik.IsCalibrated ? "ready" : "waiting",
                tracked.IsCalibrationPose() ? "yes" : "no",
                RobotConfig.UseServoLimits ? "servo" : "released",
                _scope,
                _recordIkRange ? "recording" : "idle");

            if (solved == null)
            {
                sb.Append("solved model unavailable: show a straight wrist with fingertips and thumb visible.");
                return sb.ToString();
            }

            sb.AppendLine("joint       tracked xyz              solved xyz               error");
            AppendIkDebugJoint(sb, "R elbow", tracked.ElbowR, solved[0]);
            AppendIkDebugJoint(sb, "R wrist", tracked.WristR, solved[1]);
            if (tracked.HandTipRTracked)
                AppendIkDebugJoint(sb, "R hand tip", tracked.HandTipR, solved[2]);
            else
                sb.AppendLine("Hand tip unavailable. Using wrist-to-hand direction.");
            return sb.ToString();
        }

        private static void AppendIkDebugJoint(StringBuilder sb, string name,
                                                Vector3 tracked, Vector3 solved)
        {
            sb.AppendFormat(
                "{0,-10} {1,6:0.00},{2,6:0.00},{3,6:0.00}  {4,6:0.00},{5,6:0.00},{6,6:0.00}  {7,6:0.000}\n",
                name,
                tracked.X, tracked.Y, tracked.Z,
                solved.X, solved.Y, solved.Z,
                Vector3.Distance(tracked, solved));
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
            float[] ik = _angles;
            float[] targets = _manualTarget;
            if (targets == null && HasStraightReference())
                targets = BuildOutputAngles(ik);
            if (targets == null && chkOutput.Checked)
                chkOutput.Checked = false;
            string readout = WristAngleText(ik, targets, _ik.IsCalibrated);
            if (angWristR.Text != readout) angWristR.Text = readout;
            if (lblVizAngles.Text != readout) lblVizAngles.Text = readout;

            if (!_serial.IsOpen) return;
            lblSerialStatus.Text = _serial.Status;
            if (targets != null && (_manualTarget != null || _outputEnabled))
                _serial.EnqueueAngles(targets, ++_sequence, _scope);
        }
        private void ApplyManualPosition(object sender, EventArgs e)
        {
            if (!_manualMode.Checked) return;
            if (!_serial.IsOpen)
            {
                MessageBox.Show(this, "Connect the wrist controller first.", "Servo calibration");
                return;
            }
            float[] target = new float[RobotConfig.ServoCount];
            foreach (int index in _profile.ActiveServoIndices)
            {
                ServoConfig servo = RobotConfig.Servos[index];
                TextBox input = index == (int)ServoIndex.RWristPitch ? _manualPitch : _manualYaw;
                int angle;
                double min = Math.Max(0, Math.Ceiling(servo.Min));
                double max = Math.Min(180, Math.Floor(servo.Max));
                if (!int.TryParse(input.Text, out angle) || angle < min || angle > max)
                {
                    MessageBox.Show(this, string.Format("Enter a whole number from {0} to {1} for {2}.",
                        min, max, servo.Name), "Servo calibration");
                    input.Focus();
                    return;
                }
                target[index] = angle;
            }
            _manualTarget = target;
            _setStraight.Enabled = true;
        }

        private void SetStraightFromManual(object sender, EventArgs e)
        {
            if (!_manualMode.Checked || _manualTarget == null) return;
            lock (_ikLock)
            {
                foreach (DataGridViewRow row in dgvServoConfig.Rows)
                {
                    if (row.IsNewRow) continue;
                    int index = Convert.ToInt32(row.Cells[0].Value);
                    ServoConfig servo = RobotConfig.Servos[index];
                    servo.TposeAngle = _manualTarget[index];
                    servo.ZeroOffset = 0f;
                    row.Cells[7].Value = servo.TposeAngle;
                    row.Cells[13].Value = servo.ZeroOffset;
                }
            }
        }

        private bool HasStraightReference()
        {
            foreach (int index in _profile.ActiveServoIndices)
            {
                ServoConfig servo = RobotConfig.Servos[index];
                float min = Math.Max(0f, servo.Min);
                float max = Math.Min(180f, servo.Max);
                float straight = servo.TposeAngle + servo.ZeroOffset;
                if (!(min < max && servo.TposeAngle >= min && servo.TposeAngle <= max &&
                      straight >= min && straight <= max))
                    return false;
            }
            return true;
        }

        private float[] BuildOutputAngles(float[] ik)
        {
            float[] output = new float[RobotConfig.ServoCount];
            for (int i = 0; i < output.Length; i++)
            {
                ServoConfig c = RobotConfig.Servos[i];
                float command = c.TposeAngle + (ik[i] - c.Neutral) + c.ZeroOffset;
                output[i] = Math.Max(c.Min, Math.Min(c.Max, command));
            }
            return output;
        }

        private void btnRefreshPorts_Click(object sender, EventArgs e)
        {
            RefreshPorts();
        }

        private void btnConnect_Click(object sender, EventArgs e)
        {
            int baud;
            if (!int.TryParse(cmbBaud.Text, out baud))
                baud = RobotConfig.DefaultBaud;
            if (_manualMode != null) _manualMode.Checked = false;
            _serial.Connect(cmbPort.Text, baud);
            lblSerialStatus.Text = _serial.Status;
        }

        private void btnDisconnect_Click(object sender, EventArgs e)
        {
            if (_manualMode != null) _manualMode.Checked = false;
            _serial.Disconnect();
            lblSerialStatus.Text = _serial.Status;
        }

        private void chkOutput_CheckedChanged(object sender, EventArgs e)
        {
            _outputEnabled = chkOutput.Checked;
        }

        private void btnCalibrate_Click(object sender, EventArgs e)
        {
            CaptureNeutral(true);
        }

        private void SetNeutral_Click(object sender, EventArgs e)
        {
            CaptureNeutral(false);
            _neutralHint.Text = lblCalibrationStatus.Text;
        }

        private void CaptureNeutral(bool requireStraight)
        {
            if (_outputEnabled || _manualTarget != null)
            {
                SetCalibrationStatus("Disable angle output and manual hold first.");
                return;
            }
            WristCapture pose = _latestPose;
            if (pose == null || unchecked((uint)(Environment.TickCount - pose.Tick)) > 350)
            {
                SetCalibrationStatus("Neutral unavailable: no live wrist tracking.");
                return;
            }
            lock (_ikLock)
            {
                if ((requireStraight && !pose.Raw.IsCalibrationPose()) || !_ik.TrySetNeutral(pose.Raw))
                {
                    SetCalibrationStatus(requireStraight ? "Straighten wrist and show hand tip and thumb."
                        : "Neutral unavailable: show elbow, wrist, hand tip and thumb.");
                    return;
                }
                _smoothedSnapshot = pose.Raw;
                _angles = IkSolver.NeutralAngles();
                _capture = null;
            }
            SetCalibrationStatus("Neutral set: pitch 90\u00B0 / yaw 90\u00B0 at " + DateTime.Now.ToString("HH:mm:ss"));
        }

        private void btnEstop_Click(object sender, EventArgs e)
        {
            if (_manualMode != null) _manualMode.Checked = false;
            _outputEnabled = false;
            chkOutput.Checked = false;
            _angles = IkSolver.NeutralAngles();
            float[] park = IkSolver.NeutralAngles();
            park[(int)ServoIndex.RWristPitch] = RobotConfig.WristPitchMin;
            park[(int)ServoIndex.RWristYaw] = RobotConfig.WristYawCenter;
            _serial.EnqueueAngles(park, ++_sequence, _scope);
            lblSerialStatus.Text = _serial.Status + " | E-STOP / " + _profile.DisplayName + " park " + RobotConfig.WristPitchMin + " / " + RobotConfig.WristYawCenter;
        }

        private void btnApplyConfig_Click(object sender, EventArgs e)
        {
            RobotConfig.ApplyConfigFromGrid(dgvServoConfig, _profile.ActiveServoIndices);
            _serial.EnqueueConfig(RobotConfig.Servos);
            lblSerialStatus.Text = _serial.Status + " | config sent";
        }

        private void btnSetZero_Click(object sender, EventArgs e)
        {
            if (dgvServoConfig.CurrentRow == null)
            {
                lblSerialStatus.Text = "Select a servo row first";
                return;
            }

            int row = dgvServoConfig.CurrentRow.Index;
            if (row < 0 || row >= dgvServoConfig.Rows.Count)
                return;

            int index = Convert.ToInt32(dgvServoConfig.Rows[row].Cells[0].Value);
            if (index < 0 || index >= RobotConfig.ServoCount)
                return;

            ServoConfig config = RobotConfig.Servos[index];
            float offset = -(config.TposeAngle + (_angles[index] - config.Neutral));
            config.ZeroOffset = offset;
            dgvServoConfig.Rows[row].Cells[13].Value = offset;
            lblSerialStatus.Text = string.Format(
                "{0}: zero trim {1:0.0} deg (IK {2:0.0} deg, Tpose {3:0.0} deg)",
                config.Name, offset, _angles[index], config.TposeAngle);
        }

        private void RecordIkRange()
        {
            for (int i = 0; i < _profile.ActiveServoIndices.Length; i++)
            {
                int index = _profile.ActiveServoIndices[i];
                ServoConfig c = RobotConfig.Servos[index];
                float angle = _angles[index];

                if (!c.HasObservedIkRange)
                {
                    c.ObservedIkMin = angle;
                    c.ObservedIkMax = angle;
                    c.HasObservedIkRange = true;
                }
                else
                {
                    if (angle < c.ObservedIkMin)
                        c.ObservedIkMin = angle;
                    if (angle > c.ObservedIkMax)
                        c.ObservedIkMax = angle;
                }
            }
        }

        private void btnResetRange_Click(object sender, EventArgs e)
        {
            RobotConfig.ResetObservedRanges();
            RefreshRangeCells();
            lblSerialStatus.Text = "IK range reset";
        }

        private void RefreshRangeCells()
        {
            if (dgvServoConfig == null || dgvServoConfig.Rows.Count == 0)
                return;

            foreach (DataGridViewRow row in dgvServoConfig.Rows)
            {
                if (row.IsNewRow)
                    continue;

                int index;
                if (!int.TryParse(Convert.ToString(row.Cells[0].Value), out index))
                    continue;
                if (index < 0 || index >= RobotConfig.ServoCount)
                    continue;

                ServoConfig c = RobotConfig.Servos[index];
                row.Cells[14].Value = c.HasObservedIkRange
                    ? c.ObservedIkMin.ToString("0.0") : string.Empty;
                row.Cells[15].Value = c.HasObservedIkRange
                    ? c.ObservedIkMax.ToString("0.0") : string.Empty;
                row.Cells[16].Value = c.HasObservedIkRange
                    ? (c.ObservedIkMax - c.ObservedIkMin).ToString("0.0") : string.Empty;
            }
        }

        private void btnApplyKinect_Click(object sender, EventArgs e)
        {
            ApplyKinectConfig();
        }

        private void btnResetKinect_Click(object sender, EventArgs e)
        {
            cmbDisplayScale.SelectedIndex = 0;
            numUiRate.Value = 15;
            numIkRate.Value = 30;
            numSmoothing.Value = 40;
            SyncRateCombos();
            chkShowCamera.Checked = true;
            chkSkeletonOverlay.Checked = true;
            cmbBodyMode.SelectedIndex = 0;
            ApplyKinectConfig();
        }

        private void btnResetView_Click(object sender, EventArgs e)
        {
            vizView.ResetView();
        }

        private void ApplyKinectConfig()
        {
            _showCamera = chkShowCamera.Checked;
            _skeletonOverlay = chkSkeletonOverlay.Checked;
            _bodySelection = (BodySelectionMode)cmbBodyMode.SelectedIndex;
            _uiRateHz = ReadComboValue(_uiRateCombo, (int)numUiRate.Value);
            _ikRateHz = ReadComboValue(_ikRateCombo, (int)numIkRate.Value);
            _smoothFactor = ReadComboValue(_smoothingCombo, (int)numSmoothing.Value) / 100f;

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
        }

        private void UiInvoke(Action action)
        {
            if (IsDisposed || !IsHandleCreated)
                return;
            if (InvokeRequired)
                BeginInvoke(action);
            else
                action();
        }

        private void Form1_FormClosing(object sender, FormClosingEventArgs e)
        {
            _sendTimer.Stop();
            _serial.Dispose();

            if (_bodyReader != null)
            {
                _bodyReader.FrameArrived -= BodyReader_FrameArrived;
                _bodyReader.Dispose();
            }
            if (_colorReader != null)
            {
                _colorReader.MultiSourceFrameArrived -= ColorReader_MultiSourceFrameArrived;
                _colorReader.Dispose();
            }
            if (_sensor != null && _sensor.IsOpen)
                _sensor.Close();

            try { imageBox2.Image = null; }
            catch (Exception) { }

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
    }
}
