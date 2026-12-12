using Emgu.CV;
using Emgu.CV.Structure;
//using Vector3D;
using LightBuzz.Vitruvius;
using Microsoft.Kinect;
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Imaging;
using System.IO.Ports;
using System.Numerics; // Explicitly System.Numerics.Vector3
using System.Runtime.InteropServices;
using System.Windows.Forms;
using Vector3D;
using static System.Windows.Forms.VisualStyles.VisualStyleElement.TrackBar;

namespace head_control
{

    public partial class Form1 : Form
    {
        private KinectSensor _sensor;
        private MultiSourceFrameReader _reader;
        private BodyFrameReader _bodyReader;
        private Body[] _bodies;
        private Image<Bgr, byte> _kinectFrame;

        // --- Servo / serial output ---
        private readonly Stopwatch _servoSendStopwatch = Stopwatch.StartNew();
        private const int ServoSendIntervalMs = 50; // ~20 Hz, adjust to match your microcontroller's loop

        // --- Per-joint X/Y/Z position readout tab ---
        // Built at runtime instead of hand-placing 69 TextBox + 23 Label controls in
        // Form1.Designer.cs (error-prone to position by hand and bloats the designer file).
        // Key naming matches the reference project's convention: "p" + jointKey + "_x"/"_y"/"_z"
        // (e.g. "phead_x"), just stored in a dictionary instead of 69 separate private fields.
        // Position readout now reuses the textboxes already on the Joint Tracking tab
        // (Form1.Designer.cs) instead of a separate runtime-built tab -- see
        // UpdateJointPositionReadout below. Only a throttle is needed here.
        private readonly Stopwatch _positionDisplayStopwatch = Stopwatch.StartNew();
        private const int PositionDisplayIntervalMs = 100; // throttle UI writes to ~10 Hz instead of every frame (~30 Hz)



        private Quaternion prevLeftShoulderOrientation = Quaternion.Identity;
        private float leftShoulderSmoothingFactor = 0.85f;

        private float shoulderSmoothingFactor = 0.85f;

        private System.Numerics.Vector3 prevUpperArmRight = System.Numerics.Vector3.Zero;
        private Quaternion prevRightShoulderOrientation = Quaternion.Identity;
        private System.Numerics.Vector3 prevForearmRight = System.Numerics.Vector3.Zero;

        // --- START: Variables for transferred Code 2 angle calculations ---
        private float leftShoulderPitchDeg, leftShoulderYawDeg, leftShoulderRollDeg;

        // --- MeArm servo signals (base, shoulder/pitch, gripper) ---
        // Both angles below are built from a single Atan2 of a 2D (horizontal-plane or
        // vertical-vs-horizontal) component pair, which keeps them inherently bounded
        // (no +/-180 wraparound, no gimbal lock) -- unlike the old leftShoulderPitchDeg
        // above (Euler decomposition), which jumped unpredictably (-91.8 at rest, 177.5 at
        // side, 114.6 overhead) and was unusable as a servo signal.

        // Shoulder pitch: Atan2(verticalComponent, horizontalLength). Range is inherently
        // -90 (arm straight down) .. +90 (arm straight up), 0 = arm horizontal.
        private float meArmShoulderPitchDeg;
        private float prevMeArmShoulderPitchDeg = 0f;
        private const float MeArmShoulderSmoothing = 0.75f; // higher = smoother but more lag

        // Base yaw: signed left/right swing angle of the arm relative to the body's own
        // forward direction (derived from the shoulder line), via Atan2(rightComponent,
        // forwardComponent) in the horizontal plane. 0 = arm pointing straight ahead of the
        // body, positive/negative = swung to either side.
        private float meArmBaseYawDeg;
        private float prevMeArmBaseYawDeg = 0f;
        private const float MeArmBaseSmoothing = 0.75f;
        private const float MinHorizontalArmLengthMeters = 0.08f; // guards the yaw calc when the arm is nearly vertical (ill-defined direction)

        // Gripper: driven directly from Kinect's own HandState classification rather than
        // computed from joint geometry -- far more reliable for a simple open/closed signal.
        // Debounced so a single noisy frame can't flicker the claw.
        private int _gripperCandidate = -1; // 0 = open, 1 = closed, -1 = no candidate yet
        private int _gripperCandidateCount = 0;
        private bool _gripperIsClosed = false;
        private const int GripperDebounceFrames = 3;

        private float leftElbowFlexionDeg;
        private float leftHipPitchDeg, leftHipYawDeg, leftHipRollDeg;
        private float leftKneeFlexionDeg;
        private float leftAnkleFlexionDeg;

        private float rightShoulderPitchDeg, rightShoulderYawDeg, rightShoulderRollDeg;
        private float rightElbowFlexionDeg;
        private float rightHipPitchDeg, rightHipYawDeg, rightHipRollDeg;
        private float rightKneeFlexionDeg;
        private float rightAnkleFlexionDeg;



        // State variables from Code 2 (smoothing, calibration)
        private const double Epsilon = 1e-9;
        private const float YawEpsilon = 0.05f;
        private System.Numerics.Vector3 prevUpperArmLeft = System.Numerics.Vector3.Zero;
        private System.Numerics.Vector3 prevForearmLeft = System.Numerics.Vector3.Zero;
        private System.Numerics.Vector3 prevThighLeft = System.Numerics.Vector3.Zero;
        private float neutralThighX = 0f;
        private bool isFirstFrame = true; // For left hip calibration
        private float neutralFootY = 0f;
        private bool isFirstFrameAnkle = true; // For left ankle calibration
        private float prevAnkleFlexionDeg = 0f;

        private System.Numerics.Vector3 prevRightUpperArm = System.Numerics.Vector3.Zero;
        private System.Numerics.Vector3 prevRightForearm = System.Numerics.Vector3.Zero;
        private float neutralThighXRight = 0f;
        private bool isFirstFrameRight = true; // For right hip calibration
        private System.Numerics.Vector3 prevRightThigh = System.Numerics.Vector3.Zero;
        private float neutralFootYRight = 0f;
        private bool isFirstFrameAnkleRight = true; // For right ankle calibration
        private float prevAnkleFlexionDegRight = 0f;
        // --- END: Variables for transferred Code 2 angle calculations ---

        private float neckFlexionExtensionDeg;
        private float neckLateralBendingDeg;
        private float neckAxialRotationDeg;
        private System.Numerics.Vector3 prevHeadRelativeToNeck = System.Numerics.Vector3.Zero; // Example for smoothing
        private System.Numerics.Vector3 prevNeckX = System.Numerics.Vector3.UnitX;
        private System.Numerics.Vector3 prevNeckY = System.Numerics.Vector3.UnitY;
        private System.Numerics.Vector3 prevNeckZ = System.Numerics.Vector3.UnitZ;

        // Add these member variables under the neck-related variables
        private float spineBaseFlexionDeg;
        private float spineBaseLateralBendingDeg;
        private float spineBaseRotationDeg;
        private System.Numerics.Vector3 prevSpineBaseUp = System.Numerics.Vector3.UnitY;
        private System.Numerics.Vector3 prevSpineBaseX = System.Numerics.Vector3.UnitX;
        private System.Numerics.Vector3 prevSpineBaseZ = System.Numerics.Vector3.UnitZ;
        private bool isFirstFrameSpineBase = true;
        private System.Numerics.Vector3 neutralSpineBaseOrientation = System.Numerics.Vector3.UnitY;

        // Add these member variables after the spine base variables
        private float spineMidFlexionDeg;
        private float spineMidLateralBendingDeg;
        private float spineMidRotationDeg;
        private System.Numerics.Vector3 prevSpineMidUp = System.Numerics.Vector3.UnitY;
        private System.Numerics.Vector3 prevSpineMidX = System.Numerics.Vector3.UnitX;
        private System.Numerics.Vector3 prevSpineMidZ = System.Numerics.Vector3.UnitZ;
        private bool isFirstFrameSpineMid = true;
        private System.Numerics.Vector3 neutralSpineMidOrientation = System.Numerics.Vector3.UnitY;

        // Add the missing member variable to the wrist tracking section
        private float leftWristFlexionExtensionDeg;     // Replaces leftWristFlexionDeg
        private float leftWristRadialUlnarDeg;          // Replaces leftWristDeviationDeg  
        private float leftWristPronationSupinationDeg;  // Replaces leftWristRotationDeg
        private Quaternion prevLeftWristOrientation = Quaternion.Identity;
        private System.Numerics.Vector3 prevLeftForearmDir = System.Numerics.Vector3.UnitZ; // Added missing variable
        private System.Numerics.Vector3 prevLeftHandDir = System.Numerics.Vector3.UnitZ;
        private System.Numerics.Vector3 prevLeftThumbDir = System.Numerics.Vector3.UnitX;
        private bool isCalibrationFrameLeftWrist = true;
        private Quaternion neutralLeftWristOrientation = Quaternion.Identity;
        private float leftWristSmoothingFactor = 0.85f; // Higher value = more smoothing

        private float rightWristFlexionExtensionDeg;
        private float rightWristRadialUlnarDeg;
        private float rightWristPronationSupinationDeg;
        private Quaternion prevRightWristOrientation = Quaternion.Identity;
        private System.Numerics.Vector3 prevRightForearmDir = System.Numerics.Vector3.UnitZ;
        private System.Numerics.Vector3 prevRightHandDir = System.Numerics.Vector3.UnitZ;
        private System.Numerics.Vector3 prevRightThumbDir = System.Numerics.Vector3.UnitX;
        private bool isCalibrationFrameRightWrist = true;
        private Quaternion neutralRightWristOrientation = Quaternion.Identity;
        private float rightWristSmoothingFactor = 0.85f;

        // Add these member variables after the wrist-related ones
        private Vector3 prevLowerLegLeft = Vector3.Zero;
        private Quaternion prevLeftHipOrientation = Quaternion.Identity;
        private Vector3 prevThighRight = Vector3.Zero;
        private Vector3 prevLowerLegRight = System.Numerics.Vector3.Zero;
        private Quaternion prevRightHipOrientation = Quaternion.Identity;
        private const float smoothingFactor = 0.85f;
        private System.Numerics.Vector3 prevThigh = System.Numerics.Vector3.Zero;

        // Add these member variables to the Form1 class
        private Quaternion prevLeftElbowOrientation = Quaternion.Identity;
        private Quaternion prevRightElbowOrientation = Quaternion.Identity;
        private float leftElbowSmoothingFactor = 0.85f;
        private float rightElbowSmoothingFactor = 0.85f;
        private bool isCalibrationFrameLeftElbow = true;
        private bool isCalibrationFrameRightElbow = true;
        private Quaternion neutralLeftElbowOrientation = Quaternion.Identity;
        private Quaternion neutralRightElbowOrientation = Quaternion.Identity;

        private Quaternion prevSpineBaseOrientation = Quaternion.Identity;
        private float spineBaseSmoothingFactor = 0.85f; // Adjust as needed

        private Quaternion prevNeckOrientation = Quaternion.Identity;
        private float neckSmoothingFactor = 0.85f;
        private bool isFirstFrameNeck = true;
        private Quaternion neutralNeckOrientation = Quaternion.Identity;




        public Form1()
        {
            // The Kinect callbacks update WinForms controls directly. Allow that from the
            // very first frame instead of waiting for Form1_Load.
            CheckForIllegalCrossThreadCalls = false;

            // Create the controls before the Kinect readers can raise frame events that
            // write into those controls.
            InitializeComponent();
            ShrinkFontForCombinedPositionBoxes();
            InitializeKinect();

            // Build the COM-port picker at the bottom of the Joint Tracking tab. The
            // operator chooses the Uno's port there instead of editing a constant.
            BuildSerialPortPanel();

            // Convenience: if the preferred port is actually present, connect to it
            // automatically. Otherwise the operator picks a port and presses Connect.
            if (_cboComPort != null && _cboComPort.Items.Contains(DefaultArduinoPortName))
            {
                _cboComPort.SelectedItem = DefaultArduinoPortName;
                OpenSerialPort(DefaultArduinoPortName);
            }
        }

        /// <summary>
        /// Writes each joint's current X/Y/Z position (meters, Kinect camera space) into the
        /// textboxes that already exist on the Joint Tracking tab (Form1.Designer.cs) --
        /// no separate tab, no new controls. Those boxes were originally labeled
        /// Pitch/Yaw/Roll for angle output; here they're repurposed to show position instead:
        /// Pitch-box -> X, Yaw-box -> Y, Roll-box -> Z. The 6 joints that only have a single
        /// box each (both elbows, knees, ankles -- labeled "Foot" for ankle in the designer)
        /// get all three values written as one combined "X, Y, Z" string, since there's only
        /// one box available there.
        /// Throttled to PositionDisplayIntervalMs so this doesn't add full-frame-rate UI
        /// overhead. Requires CheckForIllegalCrossThreadCalls = false (set in Form1_Load),
        /// since this runs on the Kinect body-reader callback thread, not the UI thread.
        /// </summary>
        private void UpdateJointPositionReadout(Body body)
        {
            if (_positionDisplayStopwatch.ElapsedMilliseconds < PositionDisplayIntervalMs) return;
            _positionDisplayStopwatch.Restart();

            var joints = body.Joints;

            // Joints with 3 boxes already in the designer: Pitch -> X, Yaw -> Y, Roll -> Z
            WriteJointPositionXYZ(joints[JointType.SpineBase].Position, txtSpineBasePitch, txtSpineBaseYaw, txtSpineBaseRoll);
            WriteJointPositionXYZ(joints[JointType.SpineMid].Position, txtSpineMidPitch, txtSpineMidYaw, txtSpineMidRoll);
            WriteJointPositionXYZ(joints[JointType.ShoulderRight].Position, txtRightShoulderPitch, txtRightShoulderYaw, txtRightShoulderRoll);
            WriteJointPositionXYZ(joints[JointType.HipRight].Position, txtHipRightPitch, txtHipRightYaw, txtHipRightRoll);
            WriteJointPositionXYZ(joints[JointType.WristRight].Position, txtWristRightPitch, txtWristRightYaw, txtWristRightRoll);
            WriteJointPositionXYZ(joints[JointType.HipLeft].Position, txtHipLeftPitch, txtHipLeftYaw, txtHipLeftRoll);
            WriteJointPositionXYZ(joints[JointType.WristLeft].Position, txtWristLeftPitch, txtWristLeftYaw, txtWristLeftRoll);
            WriteJointPositionXYZ(joints[JointType.Neck].Position, txtNeckPitch, txtNeckYaw, txtNeckRoll);
            WriteJointPositionXYZ(joints[JointType.Head].Position, txtHeadPitch, txtHeadYaw, txtHeadRoll);
            WriteJointPositionXYZ(joints[JointType.ShoulderLeft].Position, txtLeftShoulderPitch, txtLeftShoulderYaw, txtLeftShoulderRoll);

            // Joints with only 1 box in the designer: show "X, Y, Z" combined
            WriteJointPositionCombined(joints[JointType.AnkleRight].Position, txtFootRight);
            WriteJointPositionCombined(joints[JointType.KneeRight].Position, txtKneeRight);
            WriteJointPositionCombined(joints[JointType.AnkleLeft].Position, txtFootLeft);
            WriteJointPositionCombined(joints[JointType.KneeLeft].Position, txtKneeLeft);
            WriteJointPositionCombined(joints[JointType.ElbowRight].Position, txtElbowRight);
            WriteJointPositionCombined(joints[JointType.ElbowLeft].Position, txtElbowLeft);
        }

        /// <summary>
        /// Writes the LEFT arm coordinates (camera-space metres) into the boxes that already
        /// exist on the Joint Tracking tab:
        ///
        ///   ShoulderLeft -> txtLeftShoulderPitch / Yaw / Roll  (X / Y / Z)
        ///   ElbowLeft    -> txtElbowLeft                        (X, Y, Z combined)
        ///   WristLeft    -> txtWristLeftPitch / Yaw / Roll      (X / Y / Z)
        ///
        /// Only these three joints are read here, so the rest of the body is still ignored.
        /// Throttled like the other readouts so it does not run at full frame rate.
        /// </summary>
        private void UpdateLeftArmPositionReadout(Body body)
        {
            if (_positionDisplayStopwatch.ElapsedMilliseconds < PositionDisplayIntervalMs) return;
            _positionDisplayStopwatch.Restart();

            var joints = body.Joints;

            WriteJointPositionXYZ(joints[JointType.ShoulderLeft].Position,
                txtLeftShoulderPitch, txtLeftShoulderYaw, txtLeftShoulderRoll);

            WriteJointPositionCombined(joints[JointType.ElbowLeft].Position, txtElbowLeft);

            WriteJointPositionXYZ(joints[JointType.WristLeft].Position,
                txtWristLeftPitch, txtWristLeftYaw, txtWristLeftRoll);
        }

        private void WriteJointPositionXYZ(CameraSpacePoint position, TextBox xBox, TextBox yBox, TextBox zBox)
        {
            xBox.Text = Math.Round(position.X, 4).ToString(System.Globalization.CultureInfo.InvariantCulture);
            yBox.Text = Math.Round(position.Y, 4).ToString(System.Globalization.CultureInfo.InvariantCulture);
            zBox.Text = Math.Round(position.Z, 4).ToString(System.Globalization.CultureInfo.InvariantCulture);
        }

        private void WriteJointPositionCombined(CameraSpacePoint position, TextBox box)
        {
            // Three short, explicit lines rather than one long comma-separated string --
            // this was overflowing/getting clipped at the boxes' original 15.75pt font (see
            // ShrinkFontForCombinedPositionBoxes, called once at startup for these boxes).
            // 2 decimal places keeps each line comfortably short.
            box.Text = string.Format(
                System.Globalization.CultureInfo.InvariantCulture,
                "X: {0:F2}\r\nY: {1:F2}\r\nZ: {2:F2}",
                position.X, position.Y, position.Z);
        }

        /// <summary>
        /// The 6 single-box joints (both elbows, knees, ankles) are 112x37px boxes that were
        /// sized/fonted (Times New Roman 15.75pt) for a single short angle value like
        /// "-45.2000". Now that they show 3 position values instead, that font is far too
        /// large to fit without wrapping and getting visually clipped. This shrinks just
        /// these 6 boxes' font so "X: -0.43" / "Y: -0.43" / "Z: -0.43" each fit on their own
        /// line within the box's existing size -- no change to box size/location, so
        /// Form1.Designer.cs doesn't need to change at all.
        /// </summary>
        private void ShrinkFontForCombinedPositionBoxes()
        {
            Font compactFont = new Font("Consolas", 7.5f, FontStyle.Regular);

            TextBox[] combinedBoxes = new TextBox[]
            {
                txtElbowLeft, txtElbowRight,
                txtKneeLeft, txtKneeRight,
                txtFootLeft, txtFootRight
            };

            foreach (TextBox box in combinedBoxes)
            {
                box.Font = compactFont;
            }
        }

        private void InitializeKinect()
        {
            _sensor = KinectSensor.GetDefault();

            if (_sensor != null)
            {
                _sensor.Open();

                // Allocate the frame buffers before subscribing, so a frame that arrives
                // immediately cannot run the handlers with null state.
                _bodies = new Body[_sensor.BodyFrameSource.BodyCount];
                _kinectFrame = new Image<Bgr, byte>(new Size(1920, 1080));

                _reader = _sensor.OpenMultiSourceFrameReader(FrameSourceTypes.Color | FrameSourceTypes.Depth);
                _reader.MultiSourceFrameArrived += MultiSourceFrameArrived;
                _bodyReader = _sensor.BodyFrameSource.OpenReader();
                _bodyReader.FrameArrived += BodyFrameArrived;
            }
        }

        private void MultiSourceFrameArrived(object sender, MultiSourceFrameArrivedEventArgs e)
        {
            var reference = e.FrameReference.AcquireFrame();
            ProcessColorFrame(reference.ColorFrameReference.AcquireFrame());
            ProcessDepthFrame(reference.DepthFrameReference.AcquireFrame());
        }

        private void ProcessColorFrame(ColorFrame frame)
        {
            if (frame == null) return;
            using (frame)
            {
                var width = frame.FrameDescription.Width;
                var height = frame.FrameDescription.Height;
                var bitmap = new Bitmap(width, height, PixelFormat.Format32bppRgb);
                var data = new byte[width * height * 4];
                frame.CopyConvertedFrameDataToArray(data, ColorImageFormat.Bgra);
                var bitmapData = bitmap.LockBits(new Rectangle(0, 0, width, height), ImageLockMode.WriteOnly, bitmap.PixelFormat);
                Marshal.Copy(data, 0, bitmapData.Scan0, data.Length);
                bitmap.UnlockBits(bitmapData);
                bitmap.RotateFlip(RotateFlipType.Rotate180FlipXY);
                _kinectFrame = new Image<Bgr, byte>(bitmap);
            }
        }

        private void ProcessDepthFrame(DepthFrame frame)
        {
            if (frame == null) return;
            using (frame)
            {
                // Depth processing logic...
            }
        }

        // This method now primarily focuses on iterating bodies and calling calculation methods
        private void BodyFrameArrived(object sender, BodyFrameArrivedEventArgs e)
        {
            using (BodyFrame bodyFrame = e.FrameReference.AcquireFrame())
            {
                if (bodyFrame == null) return;

                bodyFrame.GetAndRefreshBodyData(_bodies);

                // We only need ONE person tracked (shoulders + hand/claw), so just find and
                // process the first tracked body -- no face tracking involved anywhere here.
                Body firstTrackedBody = null;
                foreach (var body in _bodies)
                {
                    if (body.IsTracked)
                    {
                        firstTrackedBody = body;
                        break;
                    }
                }

                if (firstTrackedBody != null)
                {
                    Body body = firstTrackedBody;

                    DrawSkeleton(body);

                    // Elbow-only tracking:
                    //   E15 (DS5180SSG) = elbow flexion/extension (bend)
                    //   E07 (MG996R)    = forearm pronation/supination (rotation)
                    CalculateElbowServoAngles(body);

                    // Push the two elbow servo commands to the Arduino.
                    SendServoAngles();

                    // Left-arm coordinates for the on-screen boxes (throttled to ~10 Hz).
                    UpdateLeftArmPositionReadout(body);
                }
            }
            imageBox2.Image = _kinectFrame; // Update image after all processing for the frame
        }


        private void PerformCode1CalculationsAndUpdateUI(Body body)
        {
            var joints = body.Joints;

            // Original UI update logic
            const double scaleFactor = 10;

            CameraSpacePoint SpineShoulder = joints[JointType.SpineShoulder].Position;
            CameraSpacePoint modifiedXSpineShoulder = new CameraSpacePoint { X = (SpineShoulder.X - 10), Y = SpineShoulder.Y * 10, Z = SpineShoulder.Z * 10 };
            CameraSpacePoint modifiedYSpineShoulder = new CameraSpacePoint { X = SpineShoulder.X * 10, Y = (SpineShoulder.Y - 10), Z = SpineShoulder.Z * 10 };
            CameraSpacePoint ShoulderLeft = joints[JointType.ShoulderLeft].Position;
            float XShoulderLeftX = (ShoulderLeft.X * 10) + 10;
            float XShoulderLeftY = ShoulderLeft.Y * 10;
            float XShoulderLeftZ = ShoulderLeft.Z * 10;
            CameraSpacePoint XmodifiedShoulderLeft = new CameraSpacePoint { X = XShoulderLeftX, Y = XShoulderLeftY, Z = XShoulderLeftZ };



            // Original angle calculation logic
            System.Numerics.Vector3 v_wristleft = new System.Numerics.Vector3(joints[JointType.WristLeft].Position.X, joints[JointType.WristLeft].Position.Y, joints[JointType.WristLeft].Position.Z);
            System.Numerics.Vector3 v_elbowleft = new System.Numerics.Vector3(joints[JointType.ElbowLeft].Position.X, joints[JointType.ElbowLeft].Position.Y, joints[JointType.ElbowLeft].Position.Z);
            System.Numerics.Vector3 WLEL = NormalizeVector(v_wristleft - v_elbowleft);

            System.Numerics.Vector3 e1 = NormalizeVector(new System.Numerics.Vector3((SpineShoulder.X - 10) - SpineShoulder.X, 0, 0));
            System.Numerics.Vector3 e2 = NormalizeVector(new System.Numerics.Vector3(0, (SpineShoulder.Y - 10) - SpineShoulder.Y, 0));
            System.Numerics.Vector3 e3 = NormalizeVector(System.Numerics.Vector3.Cross(e2, e1));

            System.Numerics.Vector3 v_shoulderleft = new System.Numerics.Vector3(ShoulderLeft.X, ShoulderLeft.Y, ShoulderLeft.Z);
            System.Numerics.Vector3 ToPositveShoulderLeftX = NormalizeVector(new System.Numerics.Vector3((ShoulderLeft.X + 10) - ShoulderLeft.X, 0, 0));
            System.Numerics.Vector3 a2_orig = NormalizeVector(v_elbowleft - v_shoulderleft);
            System.Numerics.Vector3 a3_orig = NormalizeVector(System.Numerics.Vector3.Cross(ToPositveShoulderLeftX, a2_orig));
            System.Numerics.Vector3 a1_orig = NormalizeVector(System.Numerics.Vector3.Cross(a3_orig, a2_orig));

            System.Numerics.Vector3 v0 = e3;
            System.Numerics.Vector3 n_orig = NormalizeVector(System.Numerics.Vector3.Cross(e2, a2_orig));
        }

        /// <summary>
        /// Reads the selected arm and produces the two angles that drive the elbow:
        ///
        ///   E15 (DS5180SSG) = elbow flexion/extension.
        ///       0 degrees  = upper arm and forearm in a straight line.
        ///       Increases as the elbow bends.
        ///
        ///   E07 (MG996R) = forearm pronation/supination (rotation about the forearm axis).
        ///       Measured from the thumb direction around the forearm axis, relative to the
        ///       arm plane (upper arm x forearm). The first valid frame becomes the neutral
        ///       (0 degree) reference, so start the app with the forearm in the pose you
        ///       want to call neutral.
        ///
        /// If the arm is almost perfectly straight the arm plane is ill-defined; the last
        /// valid rotation value is held rather than jumping to a random angle.
        /// </summary>
        private void CalculateElbowServoAngles(Body body)
        {
            var joints = body.Joints;

            JointType shoulderType = UseLeftArm ? JointType.ShoulderLeft : JointType.ShoulderRight;
            JointType elbowType = UseLeftArm ? JointType.ElbowLeft : JointType.ElbowRight;
            JointType wristType = UseLeftArm ? JointType.WristLeft : JointType.WristRight;
            JointType handType = UseLeftArm ? JointType.HandLeft : JointType.HandRight;
            JointType thumbType = UseLeftArm ? JointType.ThumbLeft : JointType.ThumbRight;

            if (joints[shoulderType].TrackingState != TrackingState.Tracked ||
                joints[elbowType].TrackingState != TrackingState.Tracked ||
                joints[wristType].TrackingState != TrackingState.Tracked)
            {
                return;
            }

            System.Numerics.Vector3 shoulder = ToVector3(joints[shoulderType].Position);
            System.Numerics.Vector3 elbow = ToVector3(joints[elbowType].Position);
            System.Numerics.Vector3 wrist = ToVector3(joints[wristType].Position);

            System.Numerics.Vector3 upperArm = elbow - shoulder;
            System.Numerics.Vector3 forearm = wrist - elbow;
            if (upperArm.LengthSquared() < Epsilon || forearm.LengthSquared() < Epsilon)
                return;

            System.Numerics.Vector3 upperArmDir = System.Numerics.Vector3.Normalize(upperArm);
            System.Numerics.Vector3 forearmDir = System.Numerics.Vector3.Normalize(forearm);

            // --- E15: elbow bend ---
            // Dot product of the two bone directions: 1 = straight, -1 = fully folded.
            float dot = System.Numerics.Vector3.Dot(upperArmDir, forearmDir);
            dot = Math.Max(-1f, Math.Min(1f, dot));
            float bendDeg = (float)(Math.Acos(dot) * (180.0 / Math.PI));

            if (!_elbowInitialized)
            {
                // Start at the measured pose instead of slowly sweeping from zero.
                _elbowBendDeg = bendDeg;
                _elbowInitialized = true;
            }
            else
            {
                _elbowBendDeg = ElbowSmoothing * _elbowBendDeg + (1f - ElbowSmoothing) * bendDeg;
            }

            // --- E07: forearm rotation ---
            // The elbow hinge axis is perpendicular to both arm segments. The plane that
            // contains the upper arm and forearm is the reference for the forearm: it
            // follows elbow flexion but does not rotate when the forearm twists.
            //
            // The thumb is the only Kinect v2 joint that reports forearm twist, and it is
            // also the noisiest joint, so both the reference and the thumb are filtered
            // before the angle is measured.
            if (joints[handType].TrackingState == TrackingState.Tracked &&
                joints[thumbType].TrackingState == TrackingState.Tracked)
            {
                System.Numerics.Vector3 thumb = ToVector3(joints[thumbType].Position);

                // Low-pass the forearm direction. Pronation does not move this axis, so
                // filtering it removes tracking noise without adding lag to the twist.
                if (_forearmDirFiltered.LengthSquared() < 0.25f)
                    _forearmDirFiltered = forearmDir;
                else
                    _forearmDirFiltered = System.Numerics.Vector3.Normalize(
                        System.Numerics.Vector3.Lerp(_forearmDirFiltered, forearmDir, 0.2f));

                System.Numerics.Vector3 forearmRef = _forearmDirFiltered;

                // Also low-pass the upper-arm direction before it feeds the reference
                // plane. Previously this used the raw upperArmDir, so shoulder/elbow
                // tracking noise leaked straight into the twist reference (see note on
                // _upperArmDirFiltered above) and showed up as rotation "changing" even
                // with a steady forearm.
                if (_upperArmDirFiltered.LengthSquared() < 0.25f)
                    _upperArmDirFiltered = upperArmDir;
                else
                    _upperArmDirFiltered = System.Numerics.Vector3.Normalize(
                        System.Numerics.Vector3.Lerp(_upperArmDirFiltered, upperArmDir, 0.2f));

                System.Numerics.Vector3 elbowAxis =
                    System.Numerics.Vector3.Cross(_upperArmDirFiltered, forearmRef);
                float bendSin = elbowAxis.Length();

                // Below ~10 degrees of bend the hinge axis is dominated by joint-tracking
                // noise, so hold the last rotation instead of jumping to a random value.
                if (bendSin > 0.17f)
                {
                    elbowAxis = elbowAxis / bendSin;

                    // cross(upperArm, forearm) flips sign when the bend passes through
                    // zero. Keep the axis pointing the same way as the last frame so the
                    // reference never mirrors (which would jump the angle by 180 degrees).
                    if (_hasElbowAxis && System.Numerics.Vector3.Dot(elbowAxis, _elbowAxis) < 0f)
                        elbowAxis = -elbowAxis;

                    // The reference is only as stable as this axis, so filter it too.
                    if (_hasElbowAxis)
                        elbowAxis = System.Numerics.Vector3.Normalize(
                            System.Numerics.Vector3.Lerp(_elbowAxis, elbowAxis, 0.2f));

                    _elbowAxis = elbowAxis;
                    _hasElbowAxis = true;

                    System.Numerics.Vector3 referencePerp = System.Numerics.Vector3.Normalize(
                        System.Numerics.Vector3.Cross(forearmRef, elbowAxis));

                    System.Numerics.Vector3 thumbDir = thumb - wrist;
                    System.Numerics.Vector3 thumbPerp =
                        thumbDir - System.Numerics.Vector3.Dot(thumbDir, forearmRef) * forearmRef;

                    // If the thumb is almost on the forearm axis its perpendicular
                    // direction is pure noise, so hold the last value.
                    if (thumbPerp.Length() > 0.02f) // at least 2 cm off the forearm axis
                    {
                        thumbPerp = System.Numerics.Vector3.Normalize(thumbPerp);

                        // Low-pass the thumb direction in 3D, then re-normalize.
                        if (_prevThumbPerp.LengthSquared() > 0.25f)
                        {
                            System.Numerics.Vector3 blended = System.Numerics.Vector3.Lerp(
                                _prevThumbPerp, thumbPerp, 1f - ForearmRotationSmoothing);
                            if (blended.LengthSquared() > 0.25f)
                                thumbPerp = System.Numerics.Vector3.Normalize(blended);
                        }
                        _prevThumbPerp = thumbPerp;

                        float twistDeg = (float)(Math.Atan2(
                            System.Numerics.Vector3.Dot(
                                System.Numerics.Vector3.Cross(referencePerp, thumbPerp), forearmRef),
                            System.Numerics.Vector3.Dot(referencePerp, thumbPerp)) * (180.0 / Math.PI));

                        if (!_hasNeutralTwist)
                        {
                            _neutralTwistDeg = twistDeg;
                            _hasNeutralTwist = true;
                        }

                        float relativeTwist = NormalizeAngleDeg(twistDeg - _neutralTwistDeg);

                        // Deadband: ignore sub-3-degree jitter so a steady forearm does not
                        // make the servo or the on-screen value creep.
                        if (Math.Abs(NormalizeAngleDeg(relativeTwist - _forearmRotationDeg)) >=
                            ForearmRotationDeadbandDeg)
                        {
                            _forearmRotationDeg = SmoothAngleDeg(
                                _forearmRotationDeg, relativeTwist, ForearmRotationSmoothing);
                        }
                    }
                }
            }
        }

        /// <summary>Wraps an angle into -180..+180 so smoothing never takes the long way around.</summary>
        private static float NormalizeAngleDeg(float angleDeg)
        {
            while (angleDeg > 180f) angleDeg -= 360f;
            while (angleDeg < -180f) angleDeg += 360f;
            return angleDeg;
        }

        /// <summary>Smooths an angle along the shortest path around the circle.</summary>
        private static float SmoothAngleDeg(float previous, float target, float smoothing)
        {
            float delta = NormalizeAngleDeg(target - previous);
            return NormalizeAngleDeg(previous + (1f - smoothing) * delta);
        }

        // Helper to convert CameraSpacePoint to System.Numerics.Vector3
        private System.Numerics.Vector3 ToVector3(CameraSpacePoint csp)
        {
            return new System.Numerics.Vector3(csp.X, csp.Y, csp.Z);
        }

        private void CalculateLeftShoulderAngles(System.Numerics.Vector3 shoulderLeft, System.Numerics.Vector3 elbowLeft, System.Numerics.Vector3 wristLeft,
                                                System.Numerics.Vector3 spineshoulder, System.Numerics.Vector3 spineMid, System.Numerics.Vector3 shoulderRight,
                                                Matrix4x4 precalculatedTorsoFrameInv)
        {
            // Define vectors for upper arm, forearm, and torso frame
            System.Numerics.Vector3 upperArmLeft = elbowLeft - shoulderLeft;
            System.Numerics.Vector3 forearmLeft = wristLeft - elbowLeft; // Needed for roll
            System.Numerics.Vector3 torsoUp = spineshoulder - spineMid;
            System.Numerics.Vector3 shoulderSpan = shoulderRight - shoulderLeft; // L->R

            // Apply smoothing to vectors (consistent with original)
            upperArmLeft = 0.98f * prevUpperArmLeft + 0.02f * upperArmLeft;
            prevUpperArmLeft = upperArmLeft;
            forearmLeft = 0.95f * prevForearmLeft + 0.05f * forearmLeft;
            prevForearmLeft = forearmLeft;

            // Early exit if vectors are invalid
            if (upperArmLeft.LengthSquared() < Epsilon || torsoUp.LengthSquared() < Epsilon || shoulderSpan.LengthSquared() < Epsilon)
            {
                this.leftShoulderPitchDeg = this.leftShoulderYawDeg = this.leftShoulderRollDeg = 0f;
                return;
            }

            // STEP 1: Construct torso coordinate frame (same as original for consistency)
            System.Numerics.Vector3 yAxis_torso = System.Numerics.Vector3.Normalize(torsoUp);
            System.Numerics.Vector3 xAxis_torso = System.Numerics.Vector3.Normalize(shoulderSpan);
            System.Numerics.Vector3 zAxis_torso = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(xAxis_torso, yAxis_torso));
            xAxis_torso = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(yAxis_torso, zAxis_torso)); // Re-orthogonalize

            Matrix4x4 torsoMatrix = new Matrix4x4(
                xAxis_torso.X, xAxis_torso.Y, xAxis_torso.Z, 0,
                yAxis_torso.X, yAxis_torso.Y, yAxis_torso.Z, 0,
                zAxis_torso.X, zAxis_torso.Y, zAxis_torso.Z, 0,
                0, 0, 0, 1);


            System.Numerics.Vector3 upperArmZ = System.Numerics.Vector3.Normalize(upperArmLeft);

            System.Numerics.Vector3 forearmNorm = System.Numerics.Vector3.Normalize(forearmLeft);
            System.Numerics.Vector3 tempCross = System.Numerics.Vector3.Cross(upperArmZ, forearmNorm);
            if (tempCross.LengthSquared() < Epsilon)
            {
                // Fallback if forearm is aligned with upper arm
                tempCross = System.Numerics.Vector3.Cross(upperArmZ, yAxis_torso);
                if (tempCross.LengthSquared() < Epsilon)
                    tempCross = System.Numerics.Vector3.Cross(upperArmZ, System.Numerics.Vector3.UnitY);
            }
            System.Numerics.Vector3 upperArmY = System.Numerics.Vector3.Normalize(tempCross);

            // X-axis: Perpendicular to Z and Y
            System.Numerics.Vector3 upperArmX = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(upperArmY, upperArmZ));

            Matrix4x4 upperArmMatrix = new Matrix4x4(
                upperArmX.X, upperArmX.Y, upperArmX.Z, 0,
                upperArmY.X, upperArmY.Y, upperArmY.Z, 0,
                upperArmZ.X, upperArmZ.Y, upperArmZ.Z, 0,
                0, 0, 0, 1);

            // STEP 3: Convert matrices to quaternions
            Quaternion torsoQuat = Quaternion.CreateFromRotationMatrix(torsoMatrix);
            Quaternion upperArmQuat = Quaternion.CreateFromRotationMatrix(upperArmMatrix);

            // STEP 4: Compute relative rotation (torso to upper arm)
            Quaternion torsoInverse = Quaternion.Inverse(torsoQuat);
            Quaternion shoulderQuat = Quaternion.Multiply(torsoInverse, upperArmQuat);

            // STEP 5: Apply smoothing to the quaternion
            shoulderQuat = Quaternion.Slerp(prevLeftShoulderOrientation, shoulderQuat, 1.0f - leftShoulderSmoothingFactor);
            prevLeftShoulderOrientation = shoulderQuat;

            // STEP 6: Convert quaternion to rotation matrix for Euler angle extraction
            Matrix4x4 relRotMatrix = Matrix4x4.CreateFromQuaternion(shoulderQuat);

            // STEP 7: Extract Euler angles (ZYX convention: yaw, pitch, roll)
            // Pitch (flexion/extension, rotation around X-axis)
            this.leftShoulderPitchDeg = (float)Math.Atan2(-relRotMatrix.M32, relRotMatrix.M33) * (180f / (float)Math.PI);
            // Ensure pitch aligns with anatomical convention (0° arm down, 180° arm up)
            this.leftShoulderPitchDeg = -this.leftShoulderPitchDeg; // Adjust sign if needed

            // Yaw (abduction/adduction, rotation around Y-axis)
            float sinYaw = relRotMatrix.M31;
            sinYaw = Math.Max(-1.0f, Math.Min(1.0f, sinYaw));
            this.leftShoulderYawDeg = (float)Math.Asin(sinYaw) * (180f / (float)Math.PI);

            // Roll (internal/external rotation, rotation around Z-axis)
            this.leftShoulderRollDeg = (float)Math.Atan2(-relRotMatrix.M21, relRotMatrix.M11) * (180f / (float)Math.PI);

            txtLeftShoulderPitch.Text = leftShoulderPitchDeg.ToString("F4");
            txtLeftShoulderYaw.Text = leftShoulderYawDeg.ToString("F4");
            txtLeftShoulderRoll.Text = leftShoulderRollDeg.ToString("F4");

            // Optional: Debug output
            //Debug.WriteLine($"Left Shoulder Angles (Quaternion): Pitch {this.leftShoulderPitchDeg:F2}, Yaw {this.leftShoulderYawDeg:F2}, Roll {this.leftShoulderRollDeg:F2}");
        }

        /// <summary>
        /// Shoulder pitch for the MeArm's shoulder servo: Atan2(upperArm.Y, horizontalLength).
        /// Because horizontalLength is always >= 0, the result is inherently confined to
        /// -90..+90 degrees by construction -- there is no +/-180 wraparound to hit, unlike
        /// the old Euler-angle leftShoulderPitchDeg. 0 = arm horizontal, +90 = arm straight up,
        /// -90 = arm straight down.
        /// </summary>
        private void CalculateLeftShoulderPitch(System.Numerics.Vector3 shoulderLeft, System.Numerics.Vector3 elbowLeft)
        {
            System.Numerics.Vector3 upperArm = elbowLeft - shoulderLeft;

            if (upperArm.LengthSquared() < Epsilon)
            {
                this.meArmShoulderPitchDeg = prevMeArmShoulderPitchDeg;
                return;
            }

            float horizontalLength = (float)Math.Sqrt((upperArm.X * upperArm.X) + (upperArm.Z * upperArm.Z));
            float angleDeg = (float)Math.Atan2(upperArm.Y, horizontalLength) * (180f / (float)Math.PI);

            // Smooth to reduce frame-to-frame jitter
            angleDeg = MeArmShoulderSmoothing * prevMeArmShoulderPitchDeg + (1f - MeArmShoulderSmoothing) * angleDeg;
            prevMeArmShoulderPitchDeg = angleDeg;

            this.meArmShoulderPitchDeg = angleDeg;
        }

        /// <summary>
        /// Base yaw for the MeArm's base-rotation servo: builds a body-local "right" axis from
        /// the shoulder line and a perpendicular "forward" axis (both flattened to the
        /// horizontal plane), then Atan2's the arm's horizontal direction against them. 0 = arm
        /// pointing straight ahead of the body, positive/negative = swung to either side.
        /// If the arm is pointing nearly straight up/down, its horizontal direction is
        /// ill-defined (noisy) -- in that case the last valid yaw is held rather than
        /// recomputed, matching how the reference project avoided random jumps there.
        /// </summary>
        private void CalculateBaseYaw(System.Numerics.Vector3 shoulderLeft, System.Numerics.Vector3 shoulderRight,
                                      System.Numerics.Vector3 elbowLeft)
        {
            System.Numerics.Vector3 upperArm = elbowLeft - shoulderLeft;
            float horizontalLength = (float)Math.Sqrt((upperArm.X * upperArm.X) + (upperArm.Z * upperArm.Z));

            if (horizontalLength < MinHorizontalArmLengthMeters)
            {
                this.meArmBaseYawDeg = prevMeArmBaseYawDeg; // hold last value; direction is ill-defined right now
                return;
            }

            System.Numerics.Vector3 bodyRight = new System.Numerics.Vector3(
                shoulderRight.X - shoulderLeft.X, 0f, shoulderRight.Z - shoulderLeft.Z);

            if (bodyRight.LengthSquared() < Epsilon)
            {
                this.meArmBaseYawDeg = prevMeArmBaseYawDeg;
                return;
            }

            bodyRight = System.Numerics.Vector3.Normalize(bodyRight);
            // Forward is perpendicular to "right" within the horizontal (XZ) plane
            System.Numerics.Vector3 bodyForward = new System.Numerics.Vector3(-bodyRight.Z, 0f, bodyRight.X);

            float rightComponent = (upperArm.X * bodyRight.X) + (upperArm.Z * bodyRight.Z);
            float forwardComponent = (upperArm.X * bodyForward.X) + (upperArm.Z * bodyForward.Z);

            float angleDeg = (float)Math.Atan2(rightComponent, forwardComponent) * (180f / (float)Math.PI);

            // Smooth to reduce frame-to-frame jitter
            angleDeg = MeArmBaseSmoothing * prevMeArmBaseYawDeg + (1f - MeArmBaseSmoothing) * angleDeg;
            prevMeArmBaseYawDeg = angleDeg;

            this.meArmBaseYawDeg = angleDeg;
        }

        /// <summary>
        /// Drives the gripper's open/closed state straight from Kinect's own hand-state
        /// classification instead of computing it from joint geometry -- Open/Closed are
        /// reported directly by the sensor and are far more reliable than deriving "openness"
        /// from thumb/hand joint positions. Lasso and Unknown are ignored rather than treated
        /// as a state change. A state is only accepted once it has been seen for
        /// GripperDebounceFrames consecutive frames, so a single noisy frame can't flicker the
        /// claw open/closed.
        /// </summary>
        private void UpdateGripperState(HandState handState)
        {
            int detectedState;

            if (handState == HandState.Open)
            {
                detectedState = 0;
            }
            else if (handState == HandState.Closed)
            {
                detectedState = 1;
            }
            else
            {
                // Lasso / Unknown / NotTracked: don't let these change the gripper state
                _gripperCandidate = -1;
                _gripperCandidateCount = 0;
                return;
            }

            if (detectedState == _gripperCandidate)
            {
                _gripperCandidateCount++;
            }
            else
            {
                _gripperCandidate = detectedState;
                _gripperCandidateCount = 1;
            }

            if (_gripperCandidateCount >= GripperDebounceFrames)
            {
                _gripperIsClosed = (detectedState == 1);
            }
        }

        private void CalculateLeftElbowAnglesQuaternion(System.Numerics.Vector3 shoulderLeft, System.Numerics.Vector3 elbowLeft,
                                                       System.Numerics.Vector3 wristLeft, System.Numerics.Vector3 thumbLeft)
        {
            // Get basic vectors
            System.Numerics.Vector3 upperArmLeft = elbowLeft - shoulderLeft;
            System.Numerics.Vector3 forearmLeft = wristLeft - elbowLeft;

            // Early exit if vectors are invalid
            if (upperArmLeft.LengthSquared() < Epsilon || forearmLeft.LengthSquared() < Epsilon)
            {
                this.leftElbowFlexionDeg = 0f;
                return;
            }

            // Apply smoothing to the vectors
            upperArmLeft = 0.98f * prevUpperArmLeft + 0.02f * upperArmLeft;
            prevUpperArmLeft = upperArmLeft;
            forearmLeft = 0.95f * prevForearmLeft + 0.05f * forearmLeft;
            prevForearmLeft = forearmLeft;

            // Create coordinate frame for upper arm
            System.Numerics.Vector3 upperArmZ = System.Numerics.Vector3.Normalize(upperArmLeft);

            // Try to use thumb to establish rotation reference
            System.Numerics.Vector3 thumbDir = thumbLeft - elbowLeft;
            System.Numerics.Vector3 tempCross = System.Numerics.Vector3.Cross(upperArmZ, thumbDir);

            if (tempCross.LengthSquared() < Epsilon)
            {
                // Fallback if thumb vector isn't useful
                tempCross = System.Numerics.Vector3.Cross(upperArmZ, System.Numerics.Vector3.UnitY);
                if (tempCross.LengthSquared() < Epsilon)
                    tempCross = System.Numerics.Vector3.Cross(upperArmZ, System.Numerics.Vector3.UnitX);
            }

            System.Numerics.Vector3 upperArmY = System.Numerics.Vector3.Normalize(tempCross);
            System.Numerics.Vector3 upperArmX = System.Numerics.Vector3.Normalize(
                System.Numerics.Vector3.Cross(upperArmY, upperArmZ));

            // Create coordinate frame for forearm
            System.Numerics.Vector3 forearmZ = System.Numerics.Vector3.Normalize(forearmLeft);

            // Try to use the same Y reference as upper arm
            tempCross = System.Numerics.Vector3.Cross(forearmZ, upperArmY);
            if (tempCross.LengthSquared() < Epsilon)
            {
                tempCross = System.Numerics.Vector3.Cross(forearmZ, System.Numerics.Vector3.UnitY);
                if (tempCross.LengthSquared() < Epsilon)
                    tempCross = System.Numerics.Vector3.Cross(forearmZ, System.Numerics.Vector3.UnitX);
            }

            System.Numerics.Vector3 forearmX = System.Numerics.Vector3.Normalize(tempCross);
            System.Numerics.Vector3 forearmY = System.Numerics.Vector3.Normalize(
                System.Numerics.Vector3.Cross(forearmZ, forearmX));

            // Create rotation matrices
            Matrix4x4 upperArmMatrix = new Matrix4x4(
                upperArmX.X, upperArmX.Y, upperArmX.Z, 0,
                upperArmY.X, upperArmY.Y, upperArmY.Z, 0,
                upperArmZ.X, upperArmZ.Y, upperArmZ.Z, 0,
                0, 0, 0, 1
            );

            Matrix4x4 forearmMatrix = new Matrix4x4(
                forearmX.X, forearmX.Y, forearmX.Z, 0,
                forearmY.X, forearmY.Y, forearmY.Z, 0,
                forearmZ.X, forearmZ.Y, forearmZ.Z, 0,
                0, 0, 0, 1
            );

            // Convert to quaternions
            Quaternion upperArmQuat = Quaternion.CreateFromRotationMatrix(upperArmMatrix);
            Quaternion forearmQuat = Quaternion.CreateFromRotationMatrix(forearmMatrix);

            // Get the relative orientation
            Quaternion upperArmInverse = Quaternion.Inverse(upperArmQuat);
            Quaternion elbowQuat = Quaternion.Multiply(upperArmInverse, forearmQuat);

            // Apply smoothing
            elbowQuat = Quaternion.Slerp(prevLeftElbowOrientation, elbowQuat, 1.0f - leftElbowSmoothingFactor);
            prevLeftElbowOrientation = elbowQuat;

            // Store neutral pose on first frame
            if (isCalibrationFrameLeftElbow)
            {
                neutralLeftElbowOrientation = elbowQuat;
                isCalibrationFrameLeftElbow = false;
            }

            // Calculate relative to neutral pose
            Quaternion neutralInverse = Quaternion.Inverse(neutralLeftElbowOrientation);
            Quaternion relativeRotation = Quaternion.Multiply(neutralInverse, elbowQuat);

            // Convert to rotation matrix for angle extraction
            Matrix4x4 relRotMatrix = Matrix4x4.CreateFromQuaternion(relativeRotation);

            // Extract primary flexion angle (most important for elbow)
            this.leftElbowFlexionDeg = (float)Math.Atan2(-relRotMatrix.M32, relRotMatrix.M33) * (180f / (float)Math.PI);


            if (this.leftElbowFlexionDeg < 0)
                this.leftElbowFlexionDeg = -this.leftElbowFlexionDeg;

            float dotProduct = System.Numerics.Vector3.Dot(System.Numerics.Vector3.Normalize(upperArmLeft),
                                                          System.Numerics.Vector3.Normalize(forearmLeft));
            dotProduct = Math.Max(-1.0f, Math.Min(1.0f, dotProduct));
            float traditionalFlexionDeg = 180.0f - ((float)Math.Acos(dotProduct) * (180f / (float)Math.PI));

            this.leftElbowFlexionDeg = traditionalFlexionDeg;

            // Clamp to anatomical limits
            this.leftElbowFlexionDeg = Math.Max(0f, Math.Min(160f, this.leftElbowFlexionDeg));
            //Debug.WriteLine($"Left Elbow Angles (Quaternion): Flexion {this.leftElbowFlexionDeg:F2}°");

            txtElbowLeft.Text = leftElbowFlexionDeg.ToString("F4");
        }

        private void CalculateLeftHipAngles(Vector3 hipLeft, Vector3 kneeLeft, Vector3 ankleLeft,
                                           Vector3 spineBase, Vector3 spineMid, Vector3 hipRight)
        {
            // Define vectors
            Vector3 thighLeft = kneeLeft - hipLeft;
            Vector3 lowerLegLeft = ankleLeft - kneeLeft;
            Vector3 pelvisUp = spineMid - spineBase;
            Vector3 pelvisSpan = hipRight - hipLeft; // L->R

            // Apply smoothing to vectors
            thighLeft = 0.98f * prevThigh + 0.02f * thighLeft;
            prevThighLeft = thighLeft;
            lowerLegLeft = 0.95f * prevLowerLegLeft + 0.05f * lowerLegLeft;
            prevLowerLegLeft = lowerLegLeft;

            // Early exit if vectors are invalid
            if (thighLeft.LengthSquared() < Epsilon || pelvisUp.LengthSquared() < Epsilon || pelvisSpan.LengthSquared() < Epsilon)
            {
                leftHipPitchDeg = leftHipYawDeg = leftHipRollDeg = 0f;
                return;
            }

            // Construct pelvis coordinate frame
            Vector3 yAxis_pelvis = Vector3.Normalize(pelvisUp);
            Vector3 xAxis_pelvis = Vector3.Normalize(pelvisSpan);
            Vector3 zAxis_pelvis = Vector3.Normalize(Vector3.Cross(xAxis_pelvis, yAxis_pelvis));
            xAxis_pelvis = Vector3.Normalize(Vector3.Cross(yAxis_pelvis, zAxis_pelvis));

            Matrix4x4 pelvisMatrix = new Matrix4x4(
                xAxis_pelvis.X, xAxis_pelvis.Y, xAxis_pelvis.Z, 0,
                yAxis_pelvis.X, yAxis_pelvis.Y, yAxis_pelvis.Z, 0,
                zAxis_pelvis.X, zAxis_pelvis.Y, zAxis_pelvis.Z, 0,
                0, 0, 0, 1);

            // Construct thigh coordinate frame
            Vector3 thighZ = Vector3.Normalize(thighLeft);
            Vector3 lowerLegNorm = Vector3.Normalize(lowerLegLeft);
            Vector3 tempCross = Vector3.Cross(thighZ, lowerLegNorm);
            if (tempCross.LengthSquared() < Epsilon)
            {
                tempCross = Vector3.Cross(thighZ, yAxis_pelvis);
                if (tempCross.LengthSquared() < Epsilon)
                    tempCross = Vector3.Cross(thighZ, Vector3.UnitY);
            }
            Vector3 thighY = Vector3.Normalize(tempCross);
            Vector3 thighX = Vector3.Normalize(Vector3.Cross(thighY, thighZ));

            Matrix4x4 thighMatrix = new Matrix4x4(
                thighX.X, thighX.Y, thighX.Z, 0,
                thighY.X, thighY.Y, thighY.Z, 0,
                thighZ.X, thighZ.Y, thighZ.Z, 0,
                0, 0, 0, 1);

            // Convert matrices to quaternions
            Quaternion pelvisQuat = Quaternion.CreateFromRotationMatrix(pelvisMatrix);
            Quaternion thighQuat = Quaternion.CreateFromRotationMatrix(thighMatrix);

            // Compute relative rotation
            Quaternion pelvisInverse = Quaternion.Inverse(pelvisQuat);
            Quaternion hipQuat = Quaternion.Multiply(pelvisInverse, thighQuat);

            // Apply smoothing
            hipQuat = Quaternion.Slerp(prevLeftHipOrientation, hipQuat, 1.0f - smoothingFactor);
            prevLeftHipOrientation = hipQuat;

            // Convert to rotation matrix
            Matrix4x4 relRotMatrix = Matrix4x4.CreateFromQuaternion(hipQuat);

            // Extract Euler angles (ZYX convention)
            leftHipPitchDeg = (float)Math.Atan2(-relRotMatrix.M32, relRotMatrix.M33) * (180f / (float)Math.PI);
            leftHipPitchDeg = -leftHipPitchDeg; // Adjust for anatomical convention (positive for flexion)
            leftHipYawDeg = (float)Math.Asin(Math.Max(-1.0f, Math.Min(1.0f, relRotMatrix.M31))) * (180f / (float)Math.PI);
            leftHipRollDeg = (float)Math.Atan2(-relRotMatrix.M21, relRotMatrix.M11) * (180f / (float)Math.PI);

            // Debug output
            //Debug.WriteLine($"Left Hip Angles (Quaternion): Pitch {leftHipPitchDeg:F2}, Yaw {leftHipYawDeg:F2}, Roll {leftHipRollDeg:F2}");

            txtHipLeftPitch.Text = leftHipPitchDeg.ToString("F4");
            txtHipLeftYaw.Text = leftHipYawDeg.ToString("F4");
            txtHipLeftRoll.Text = leftHipRollDeg.ToString("F4");


        }

        private void CalculateLeftKneeAngle(System.Numerics.Vector3 hipLeft, System.Numerics.Vector3 kneeLeft, System.Numerics.Vector3 ankleLeft)
        {
            System.Numerics.Vector3 thigh = kneeLeft - hipLeft;
            System.Numerics.Vector3 shin = ankleLeft - kneeLeft;

            if (thigh.LengthSquared() < Epsilon || shin.LengthSquared() < Epsilon)
            {
                this.leftKneeFlexionDeg = 0f;
                return;
            }

            thigh = System.Numerics.Vector3.Normalize(thigh);
            shin = System.Numerics.Vector3.Normalize(shin);

            // Angle between thigh and shin
            float dotProduct = System.Numerics.Vector3.Dot(thigh, shin);
            dotProduct = Math.Max(-1.0f, Math.Min(1.0f, dotProduct)); // Clamp
            float angleRad = (float)Math.Acos(dotProduct);

            // Knee flexion: 0 when straight, positive when bent.
            // Angle from Acos is 0 (aligned) to PI (opposite).
            // So, 180 - angle gives flexion from 0 (straight) to 180 (fully bent in line with thigh).
            float kneeFlexionDeg = 180.0f - (angleRad * (180f / (float)Math.PI));

            this.leftKneeFlexionDeg = Math.Max(0f, Math.Min(150f, kneeFlexionDeg)); // Typical range

            //Debug.WriteLine($"Left Knee Flexion: {this.leftKneeFlexionDeg} degrees");
            txtKneeLeft.Text = leftKneeFlexionDeg.ToString("F4");
        }

        private void CalculateLeftAnkleAngle(System.Numerics.Vector3 kneeLeft, System.Numerics.Vector3 ankleLeft, System.Numerics.Vector3 footLeft)
        {
            System.Numerics.Vector3 shank = ankleLeft - kneeLeft;
            System.Numerics.Vector3 foot = footLeft - ankleLeft;

            if (shank.LengthSquared() < Epsilon || foot.LengthSquared() < Epsilon)
            {
                this.leftAnkleFlexionDeg = 0f;
                return;
            }

            // Define shank coordinate system
            System.Numerics.Vector3 shankZ = System.Numerics.Vector3.Normalize(shank); // Shank's longitudinal axis
            System.Numerics.Vector3 worldUp = System.Numerics.Vector3.UnitY; // Assuming Y is up
            System.Numerics.Vector3 shankX = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(worldUp, shankZ)); // Medial/Lateral axis (approx)
            if (shankX.LengthSquared() < Epsilon) shankX = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(System.Numerics.Vector3.UnitX, shankZ)); // Fallback if shank is vertical
            System.Numerics.Vector3 shankY = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(shankZ, shankX)); // Anterior/Posterior axis

            Matrix4x4 shankFrame = new Matrix4x4(
                shankX.X, shankX.Y, shankX.Z, 0,
                shankY.X, shankY.Y, shankY.Z, 0,
                shankZ.X, shankZ.Y, shankZ.Z, 0,
                0, 0, 0, 1);
            Matrix4x4 shankFrameInv;
            if (!Matrix4x4.Invert(shankFrame, out shankFrameInv)) { this.leftAnkleFlexionDeg = 0f; return; }

            System.Numerics.Vector3 footLocal = System.Numerics.Vector3.Transform(System.Numerics.Vector3.Normalize(foot), shankFrameInv);

            if (isFirstFrameAnkle) { neutralFootY = footLocal.Y; isFirstFrameAnkle = false; }

            // Dorsiflexion/Plantarflexion is rotation around shank's X-axis (medial-lateral)
            // Project foot vector onto shank's YZ plane and find angle with shank's Z (longitudinal)
            float ankleFlexionRad = (float)Math.Atan2(footLocal.Y, footLocal.Z); // Angle in YZ plane from Z-axis
            float ankleFlexionDeg = ankleFlexionRad * (180f / (float)Math.PI);

            // Code 2's smoothing and sign logic
            float relativeFootY = footLocal.Y - neutralFootY;
            if (relativeFootY < 0) ankleFlexionDeg = Math.Abs(ankleFlexionDeg); // Dorsiflexion
            else ankleFlexionDeg = -Math.Abs(ankleFlexionDeg); // Plantarflexion (Code 2: Plantarflexion is negative)

            ankleFlexionDeg = 0.8f * prevAnkleFlexionDeg + 0.2f * ankleFlexionDeg;
            prevAnkleFlexionDeg = ankleFlexionDeg;
            this.leftAnkleFlexionDeg = Math.Max(-50f, Math.Min(20f, ankleFlexionDeg)); // Typical ranges: Dorsi ~20, Plantar ~50

            txtFootLeft.Text = leftAnkleFlexionDeg.ToString("F4");
        }


        // --- RIGHT SIDE ---
        // Implementations for CalculateRightShoulderAngles, CalculateRightElbowAngle, etc.
        // These will be very similar to the left side, just using right-sided joint inputs
        // and right-sided state variables (prevRightUpperArm, neutralThighXRight, etc.)
        // For yaw/roll, sign conventions might need to be mirrored.

        private void CalculateRightShoulderAngles(System.Numerics.Vector3 shoulderRight, System.Numerics.Vector3 elbowRight, System.Numerics.Vector3 wristRight,
                                                 System.Numerics.Vector3 spineshoulder, System.Numerics.Vector3 spineMid, System.Numerics.Vector3 shoulderLeft,
                                                 Matrix4x4 precalculatedTorsoFrameInv)
        {
            // Define vectors for upper arm, forearm, and torso frame
            System.Numerics.Vector3 upperArmRight = elbowRight - shoulderRight;
            System.Numerics.Vector3 forearmRight = wristRight - elbowRight; // Needed for roll
            System.Numerics.Vector3 torsoUp = spineshoulder - spineMid;
            System.Numerics.Vector3 shoulderSpan = shoulderLeft - shoulderRight; // R->L (opposite of left shoulder)

            // Apply smoothing to vectors (consistent with original)
            upperArmRight = 0.98f * prevUpperArmRight + 0.02f * upperArmRight;
            prevUpperArmRight = upperArmRight;
            forearmRight = 0.95f * prevForearmRight + 0.05f * forearmRight;
            prevForearmRight = forearmRight;

            // Early exit if vectors are invalid
            if (upperArmRight.LengthSquared() < Epsilon || torsoUp.LengthSquared() < Epsilon || shoulderSpan.LengthSquared() < Epsilon)
            {
                this.rightShoulderPitchDeg = this.rightShoulderYawDeg = this.rightShoulderRollDeg = 0f;
                return;
            }

            // Construct torso coordinate frame
            System.Numerics.Vector3 yAxis_torso = System.Numerics.Vector3.Normalize(torsoUp);
            System.Numerics.Vector3 xAxis_torso = System.Numerics.Vector3.Normalize(shoulderSpan); // R->L
            System.Numerics.Vector3 zAxis_torso = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(xAxis_torso, yAxis_torso));
            xAxis_torso = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(yAxis_torso, zAxis_torso)); // Re-orthogonalize

            Matrix4x4 torsoMatrix = new Matrix4x4(
                xAxis_torso.X, xAxis_torso.Y, xAxis_torso.Z, 0,
                yAxis_torso.X, yAxis_torso.Y, yAxis_torso.Z, 0,
                zAxis_torso.X, zAxis_torso.Y, zAxis_torso.Z, 0,
                0, 0, 0, 1);

            // Construct upper arm coordinate frame
            System.Numerics.Vector3 upperArmZ = System.Numerics.Vector3.Normalize(upperArmRight);
            System.Numerics.Vector3 forearmNorm = System.Numerics.Vector3.Normalize(forearmRight);
            System.Numerics.Vector3 tempCross = System.Numerics.Vector3.Cross(upperArmZ, forearmNorm);
            if (tempCross.LengthSquared() < Epsilon)
            {
                tempCross = System.Numerics.Vector3.Cross(upperArmZ, yAxis_torso);
                if (tempCross.LengthSquared() < Epsilon)
                    tempCross = System.Numerics.Vector3.Cross(upperArmZ, System.Numerics.Vector3.UnitY);
            }
            System.Numerics.Vector3 upperArmY = System.Numerics.Vector3.Normalize(tempCross);
            System.Numerics.Vector3 upperArmX = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(upperArmY, upperArmZ));

            Matrix4x4 upperArmMatrix = new Matrix4x4(
                upperArmX.X, upperArmX.Y, upperArmX.Z, 0,
                upperArmY.X, upperArmY.Y, upperArmY.Z, 0,
                upperArmZ.X, upperArmZ.Y, upperArmZ.Z, 0,
                0, 0, 0, 1);

            // Convert matrices to quaternions
            Quaternion torsoQuat = Quaternion.CreateFromRotationMatrix(torsoMatrix);
            Quaternion upperArmQuat = Quaternion.CreateFromRotationMatrix(upperArmMatrix);

            // Compute relative rotation (torso to upper arm)
            Quaternion torsoInverse = Quaternion.Inverse(torsoQuat);
            Quaternion shoulderQuat = Quaternion.Multiply(torsoInverse, upperArmQuat);

            // Apply smoothing
            shoulderQuat = Quaternion.Slerp(prevRightShoulderOrientation, shoulderQuat, 1.0f - shoulderSmoothingFactor);
            prevRightShoulderOrientation = shoulderQuat;

            // Convert quaternion to rotation matrix for Euler angle extraction
            Matrix4x4 relRotMatrix = Matrix4x4.CreateFromQuaternion(shoulderQuat);

            // Extract Euler angles (ZYX convention: yaw, pitch, roll)
            this.rightShoulderPitchDeg = (float)Math.Atan2(-relRotMatrix.M32, relRotMatrix.M33) * (180f / (float)Math.PI);
            //this.rightShoulderPitchDeg = this.rightShoulderPitchDeg; // Adjust for anatomical convention
            this.rightShoulderYawDeg = (float)Math.Asin(Math.Max(-1.0f, Math.Min(1.0f, relRotMatrix.M31))) * (180f / (float)Math.PI);
            //this.rightShoulderYawDeg = this.rightShoulderYawDeg; // Invert yaw for right shoulder (mirrored anatomy)
            this.rightShoulderRollDeg = (float)Math.Atan2(-relRotMatrix.M21, relRotMatrix.M11) * (180f / (float)Math.PI);
            //this.rightShoulderRollDeg = this.rightShoulderRollDeg; // Invert roll for right shoulder (mirrored anatomy)

            // Debug output
            //Debug.WriteLine($"Right Shoulder Angles (Quaternion): Pitch {this.rightShoulderPitchDeg:F2}, Yaw {this.rightShoulderYawDeg:F2}, Roll {this.rightShoulderRollDeg:F2}");

            txtRightShoulderPitch.Text = rightShoulderPitchDeg.ToString("F4");
            txtRightShoulderYaw.Text = rightShoulderYawDeg.ToString("F4");
            txtRightShoulderRoll.Text = rightShoulderRollDeg.ToString("F4");
        }

        private void CalculateRightElbowAnglesQuaternion(System.Numerics.Vector3 shoulderRight, System.Numerics.Vector3 elbowRight,
                                                        System.Numerics.Vector3 wristRight, System.Numerics.Vector3 thumbRight)
        {
            // Get basic vectors
            System.Numerics.Vector3 upperArmRight = elbowRight - shoulderRight;
            System.Numerics.Vector3 forearmRight = wristRight - elbowRight;

            // Early exit if vectors are invalid
            if (upperArmRight.LengthSquared() < Epsilon || forearmRight.LengthSquared() < Epsilon)
            {
                this.rightElbowFlexionDeg = 0f;
                return;
            }

            // Apply smoothing to the vectors
            upperArmRight = 0.98f * prevUpperArmRight + 0.02f * upperArmRight;
            prevUpperArmRight = upperArmRight;
            forearmRight = 0.95f * prevForearmRight + 0.05f * forearmRight;
            prevForearmRight = forearmRight;

            // Create coordinate frame for upper arm
            System.Numerics.Vector3 upperArmZ = System.Numerics.Vector3.Normalize(upperArmRight);

            // Try to use thumb to establish rotation reference
            System.Numerics.Vector3 thumbDir = thumbRight - elbowRight;
            System.Numerics.Vector3 tempCross = System.Numerics.Vector3.Cross(upperArmZ, thumbDir);

            if (tempCross.LengthSquared() < Epsilon)
            {
                // Fallback if thumb vector isn't useful
                tempCross = System.Numerics.Vector3.Cross(upperArmZ, System.Numerics.Vector3.UnitY);
                if (tempCross.LengthSquared() < Epsilon)
                    tempCross = System.Numerics.Vector3.Cross(upperArmZ, System.Numerics.Vector3.UnitX);
            }

            System.Numerics.Vector3 upperArmY = System.Numerics.Vector3.Normalize(tempCross);
            System.Numerics.Vector3 upperArmX = System.Numerics.Vector3.Normalize(
                System.Numerics.Vector3.Cross(upperArmY, upperArmZ));

            // Create coordinate frame for forearm
            System.Numerics.Vector3 forearmZ = System.Numerics.Vector3.Normalize(forearmRight);

            // Try to use the same Y reference as upper arm 
            tempCross = System.Numerics.Vector3.Cross(forearmZ, upperArmY);
            if (tempCross.LengthSquared() < Epsilon)
            {
                tempCross = System.Numerics.Vector3.Cross(forearmZ, System.Numerics.Vector3.UnitY);
                if (tempCross.LengthSquared() < Epsilon)
                    tempCross = System.Numerics.Vector3.Cross(forearmZ, System.Numerics.Vector3.UnitX);
            }

            System.Numerics.Vector3 forearmX = System.Numerics.Vector3.Normalize(tempCross);
            System.Numerics.Vector3 forearmY = System.Numerics.Vector3.Normalize(
                System.Numerics.Vector3.Cross(forearmZ, forearmX));

            // Create rotation matrices
            Matrix4x4 upperArmMatrix = new Matrix4x4(
                upperArmX.X, upperArmX.Y, upperArmX.Z, 0,
                upperArmY.X, upperArmY.Y, upperArmY.Z, 0,
                upperArmZ.X, upperArmZ.Y, upperArmZ.Z, 0,
                0, 0, 0, 1
            );

            Matrix4x4 forearmMatrix = new Matrix4x4(
                forearmX.X, forearmX.Y, forearmX.Z, 0,
                forearmY.X, forearmY.Y, forearmY.Z, 0,
                forearmZ.X, forearmZ.Y, forearmZ.Z, 0,
                0, 0, 0, 1
            );

            // Convert to quaternions
            Quaternion upperArmQuat = Quaternion.CreateFromRotationMatrix(upperArmMatrix);
            Quaternion forearmQuat = Quaternion.CreateFromRotationMatrix(forearmMatrix);

            // Get the relative orientation
            Quaternion upperArmInverse = Quaternion.Inverse(upperArmQuat);
            Quaternion elbowQuat = Quaternion.Multiply(upperArmInverse, forearmQuat);

            // Apply smoothing
            elbowQuat = Quaternion.Slerp(prevRightElbowOrientation, elbowQuat, 1.0f - rightElbowSmoothingFactor);
            prevRightElbowOrientation = elbowQuat;

            // Store neutral pose on first frame
            if (isCalibrationFrameRightElbow)
            {
                neutralRightElbowOrientation = elbowQuat;
                isCalibrationFrameRightElbow = false;
            }

            // Calculate relative to neutral pose
            Quaternion neutralInverse = Quaternion.Inverse(neutralRightElbowOrientation);
            Quaternion relativeRotation = Quaternion.Multiply(neutralInverse, elbowQuat);

            // Convert to rotation matrix for angle extraction
            Matrix4x4 relRotMatrix = Matrix4x4.CreateFromQuaternion(relativeRotation);

            // Extract primary flexion angle (most important for elbow)
            this.rightElbowFlexionDeg = (float)Math.Atan2(-relRotMatrix.M32, relRotMatrix.M33) * (180f / (float)Math.PI);

            // Also extract pronation/supination component


            // Traditional calculation as backup/verification
            float dotProduct = System.Numerics.Vector3.Dot(System.Numerics.Vector3.Normalize(upperArmRight),
                                                          System.Numerics.Vector3.Normalize(forearmRight));
            dotProduct = Math.Max(-1.0f, Math.Min(1.0f, dotProduct));
            float traditionalFlexionDeg = 180.0f - ((float)Math.Acos(dotProduct) * (180f / (float)Math.PI));

            // Use traditional value for flexion as it's more stable for hinge joints
            this.rightElbowFlexionDeg = traditionalFlexionDeg;

            // Clamp to anatomical limits
            this.rightElbowFlexionDeg = Math.Max(0f, Math.Min(160f, this.rightElbowFlexionDeg));
            Debug.WriteLine($"Right Elbow Angles (Quaternion): Flexion {this.rightElbowFlexionDeg:F2} degrees");

            txtElbowRight.Text = rightElbowFlexionDeg.ToString("F4");
        }

        private void CalculateRightHipAngles(Vector3 hipRight, Vector3 kneeRight, Vector3 ankleRight,
                                            Vector3 spineBase, Vector3 spineMid, Vector3 hipLeft)
        {
            // Define vectors
            Vector3 thighRight = kneeRight - hipRight;
            Vector3 lowerLegRight = ankleRight - kneeRight;
            Vector3 pelvisUp = spineMid - spineBase;
            Vector3 pelvisSpan = hipLeft - hipRight; // R->L

            // Apply smoothing
            thighRight = 0.98f * prevThighRight + 0.02f * thighRight;
            prevThighRight = thighRight;
            lowerLegRight = 0.95f * prevLowerLegRight + 0.05f * lowerLegRight;
            prevLowerLegRight = lowerLegRight;

            // Early exit if invalid
            if (thighRight.LengthSquared() < Epsilon || pelvisUp.LengthSquared() < Epsilon || pelvisSpan.LengthSquared() < Epsilon)
            {
                rightHipPitchDeg = rightHipYawDeg = rightHipRollDeg = 0f;
                return;
            }

            // Construct pelvis frame
            Vector3 yAxis_pelvis = Vector3.Normalize(pelvisUp);
            Vector3 xAxis_pelvis = Vector3.Normalize(pelvisSpan);
            Vector3 zAxis_pelvis = Vector3.Normalize(Vector3.Cross(xAxis_pelvis, yAxis_pelvis));
            xAxis_pelvis = Vector3.Normalize(Vector3.Cross(yAxis_pelvis, zAxis_pelvis));

            Matrix4x4 pelvisMatrix = new Matrix4x4(
                xAxis_pelvis.X, xAxis_pelvis.Y, xAxis_pelvis.Z, 0,
                yAxis_pelvis.X, yAxis_pelvis.Y, yAxis_pelvis.Z, 0,
                zAxis_pelvis.X, zAxis_pelvis.Y, zAxis_pelvis.Z, 0,
                0, 0, 0, 1);

            // Construct thigh frame
            Vector3 thighZ = Vector3.Normalize(thighRight);
            Vector3 lowerLegNorm = Vector3.Normalize(lowerLegRight);
            Vector3 tempCross = Vector3.Cross(thighZ, lowerLegNorm);
            if (tempCross.LengthSquared() < Epsilon)
            {
                tempCross = Vector3.Cross(thighZ, yAxis_pelvis);
                if (tempCross.LengthSquared() < Epsilon)
                    tempCross = Vector3.Cross(thighZ, Vector3.UnitY);
            }
            Vector3 thighY = Vector3.Normalize(tempCross);
            Vector3 thighX = Vector3.Normalize(Vector3.Cross(thighY, thighZ));

            Matrix4x4 thighMatrix = new Matrix4x4(
                thighX.X, thighX.Y, thighX.Z, 0,
                thighY.X, thighY.Y, thighY.Z, 0,
                thighZ.X, thighZ.Y, thighZ.Z, 0,
                0, 0, 0, 1);

            // Convert to quaternions
            Quaternion pelvisQuat = Quaternion.CreateFromRotationMatrix(pelvisMatrix);
            Quaternion thighQuat = Quaternion.CreateFromRotationMatrix(thighMatrix);

            // Compute relative rotation
            Quaternion pelvisInverse = Quaternion.Inverse(pelvisQuat);
            Quaternion hipQuat = Quaternion.Multiply(pelvisInverse, thighQuat);

            // Apply smoothing
            hipQuat = Quaternion.Slerp(prevRightHipOrientation, hipQuat, 1.0f - smoothingFactor);
            prevRightHipOrientation = hipQuat;

            // Convert to rotation matrix
            Matrix4x4 relRotMatrix = Matrix4x4.CreateFromQuaternion(hipQuat);

            // Extract Euler angles
            rightHipPitchDeg = (float)Math.Atan2(-relRotMatrix.M32, relRotMatrix.M33) * (180f / (float)Math.PI);
            rightHipPitchDeg = -rightHipPitchDeg;
            rightHipYawDeg = (float)Math.Asin(Math.Max(-1.0f, Math.Min(1.0f, relRotMatrix.M31))) * (180f / (float)Math.PI);
            rightHipYawDeg = -rightHipYawDeg; // Invert for mirrored anatomy
            rightHipRollDeg = (float)Math.Atan2(-relRotMatrix.M21, relRotMatrix.M11) * (180f / (float)Math.PI);
            rightHipRollDeg = -rightHipRollDeg; // Invert for mirrored anatomy

            // Debug output
            //Debug.WriteLine($"Right Hip Angles (Quaternion): Pitch {rightHipPitchDeg:F2}, Yaw {rightHipYawDeg:F2}, Roll {rightHipRollDeg:F2}");

            txtHipRightPitch.Text = rightHipPitchDeg.ToString("F4");
            txtHipRightYaw.Text = rightHipYawDeg.ToString("F4");
            txtHipRightRoll.Text = rightHipRollDeg.ToString("F4");

        }

        private void CalculateRightKneeAngle(System.Numerics.Vector3 hipRight, System.Numerics.Vector3 kneeRight, System.Numerics.Vector3 ankleRight)
        {
            System.Numerics.Vector3 thigh = kneeRight - hipRight;
            System.Numerics.Vector3 shin = ankleRight - kneeRight;
            if (thigh.LengthSquared() < Epsilon || shin.LengthSquared() < Epsilon) { this.rightKneeFlexionDeg = 0f; return; }
            thigh = System.Numerics.Vector3.Normalize(thigh);
            shin = System.Numerics.Vector3.Normalize(shin);
            float dotProduct = System.Numerics.Vector3.Dot(thigh, shin);
            dotProduct = Math.Max(-1.0f, Math.Min(1.0f, dotProduct));
            float angleRad = (float)Math.Acos(dotProduct);
            float kneeFlexionDeg = 180.0f - (angleRad * (180f / (float)Math.PI));
            this.rightKneeFlexionDeg = Math.Max(0f, Math.Min(150f, kneeFlexionDeg));

            txtKneeRight.Text = kneeFlexionDeg.ToString("F4");
        }

        private void CalculateRightAnkleAngle(System.Numerics.Vector3 kneeRight, System.Numerics.Vector3 ankleRight, System.Numerics.Vector3 footRight)
        {
            System.Numerics.Vector3 shank = ankleRight - kneeRight;
            System.Numerics.Vector3 foot = footRight - ankleRight;
            if (shank.LengthSquared() < Epsilon || foot.LengthSquared() < Epsilon) { this.rightAnkleFlexionDeg = 0f; return; }

            System.Numerics.Vector3 shankZ = System.Numerics.Vector3.Normalize(shank);
            System.Numerics.Vector3 worldUp = System.Numerics.Vector3.UnitY;
            System.Numerics.Vector3 shankX = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(worldUp, shankZ));
            if (shankX.LengthSquared() < Epsilon) shankX = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(System.Numerics.Vector3.UnitX, shankZ));
            System.Numerics.Vector3 shankY = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(shankZ, shankX));
            Matrix4x4 shankFrame = new Matrix4x4(shankX.X, shankX.Y, shankX.Z, 0, shankY.X, shankY.Y, shankY.Z, 0, shankZ.X, shankZ.Y, shankZ.Z, 0, 0, 0, 0, 1);
            Matrix4x4 shankFrameInv;
            if (!Matrix4x4.Invert(shankFrame, out shankFrameInv)) { this.rightAnkleFlexionDeg = 0f; return; }

            System.Numerics.Vector3 footLocal = System.Numerics.Vector3.Transform(System.Numerics.Vector3.Normalize(foot), shankFrameInv);
            if (isFirstFrameAnkleRight) { neutralFootYRight = footLocal.Y; isFirstFrameAnkleRight = false; }

            float ankleFlexionRad = (float)Math.Atan2(footLocal.Y, footLocal.Z);
            float ankleFlexionDeg = ankleFlexionRad * (180f / (float)Math.PI);
            float relativeFootY = footLocal.Y - neutralFootYRight;
            if (relativeFootY < 0) ankleFlexionDeg = Math.Abs(ankleFlexionDeg); else ankleFlexionDeg = -Math.Abs(ankleFlexionDeg);
            ankleFlexionDeg = 0.8f * prevAnkleFlexionDegRight + 0.2f * ankleFlexionDeg;
            prevAnkleFlexionDegRight = ankleFlexionDeg;
            this.rightAnkleFlexionDeg = Math.Max(-50f, Math.Min(20f, ankleFlexionDeg));

            txtFootRight.Text = ankleFlexionDeg.ToString("F4");
        }

        private void CalculateNeckAnglesQuaternion(System.Numerics.Vector3 headPos, System.Numerics.Vector3 neckPos, System.Numerics.Vector3 spineShoulderPos,
                                                 System.Numerics.Vector3 shoulderLeftPos, System.Numerics.Vector3 shoulderRightPos)
        {
            // Define key vectors
            System.Numerics.Vector3 neckToHead = headPos - neckPos;
            System.Numerics.Vector3 spineToNeck = neckPos - spineShoulderPos;
            System.Numerics.Vector3 shoulderSpan = shoulderRightPos - shoulderLeftPos;

            // Early exit if vectors aren't valid
            if (neckToHead.LengthSquared() < Epsilon || spineToNeck.LengthSquared() < Epsilon || shoulderSpan.LengthSquared() < Epsilon)
            {
                this.neckFlexionExtensionDeg = this.neckLateralBendingDeg = this.neckAxialRotationDeg = 0f;
                return;
            }

            System.Numerics.Vector3 neckY = System.Numerics.Vector3.Normalize(spineToNeck);

            System.Numerics.Vector3 neckX_approx = System.Numerics.Vector3.Normalize(shoulderSpan);

            System.Numerics.Vector3 neckZ = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(neckX_approx, neckY));

            System.Numerics.Vector3 neckX = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(neckY, neckZ));


            neckY = System.Numerics.Vector3.Normalize(0.8f * prevNeckY + 0.2f * neckY);
            neckX = System.Numerics.Vector3.Normalize(0.8f * prevNeckX + 0.2f * neckX);
            neckZ = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(neckX, neckY));
            neckX = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(neckY, neckZ)); // Re-orthogonalize

            prevNeckX = neckX;
            prevNeckY = neckY;
            prevNeckZ = neckZ;

            Matrix4x4 neckFrame = new Matrix4x4(
                neckX.X, neckX.Y, neckX.Z, 0,
                neckY.X, neckY.Y, neckY.Z, 0,
                neckZ.X, neckZ.Y, neckZ.Z, 0,
                0, 0, 0, 1);

            System.Numerics.Vector3 headDir = System.Numerics.Vector3.Normalize(neckToHead);
            headDir = System.Numerics.Vector3.Normalize(0.7f * prevHeadRelativeToNeck + 0.3f * headDir);
            prevHeadRelativeToNeck = headDir;

            System.Numerics.Vector3 headZ = headDir;

            System.Numerics.Vector3 tempCross = System.Numerics.Vector3.Cross(headZ, neckX);
            if (tempCross.LengthSquared() < Epsilon)
            {
                tempCross = System.Numerics.Vector3.Cross(headZ, System.Numerics.Vector3.UnitY);
                if (tempCross.LengthSquared() < Epsilon)
                    tempCross = System.Numerics.Vector3.Cross(headZ, System.Numerics.Vector3.UnitX);
            }

            System.Numerics.Vector3 headY = System.Numerics.Vector3.Normalize(tempCross);
            System.Numerics.Vector3 headX = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(headY, headZ));

            Matrix4x4 headFrame = new Matrix4x4(
                headX.X, headX.Y, headX.Z, 0,
                headY.X, headY.Y, headY.Z, 0,
                headZ.X, headZ.Y, headZ.Z, 0,
                0, 0, 0, 1);

            Quaternion neckQuat = Quaternion.CreateFromRotationMatrix(neckFrame);
            Quaternion headQuat = Quaternion.CreateFromRotationMatrix(headFrame);

            Quaternion neckInverse = Quaternion.Inverse(neckQuat);
            Quaternion relativeQuat = Quaternion.Multiply(neckInverse, headQuat);

            relativeQuat = Quaternion.Slerp(prevNeckOrientation, relativeQuat, 1.0f - neckSmoothingFactor);
            prevNeckOrientation = relativeQuat;

            if (isFirstFrameNeck)
            {
                neutralNeckOrientation = relativeQuat;
                isFirstFrameNeck = false;
            }

            Quaternion neutralInverse = Quaternion.Inverse(neutralNeckOrientation);
            Quaternion finalRotation = Quaternion.Multiply(neutralInverse, relativeQuat);

            Matrix4x4 relRotMatrix = Matrix4x4.CreateFromQuaternion(finalRotation);


            this.neckFlexionExtensionDeg = (float)Math.Atan2(-relRotMatrix.M32, relRotMatrix.M33) * (180f / (float)Math.PI);


            float sinLateralBend = Math.Max(-1.0f, Math.Min(1.0f, relRotMatrix.M31));
            this.neckLateralBendingDeg = (float)Math.Asin(sinLateralBend) * (180f / (float)Math.PI);


            this.neckAxialRotationDeg = (float)Math.Atan2(-relRotMatrix.M21, relRotMatrix.M11) * (180f / (float)Math.PI);

            //Debug.WriteLine($"Neck Angles (Quaternion): Flexion {this.neckFlexionExtensionDeg:F1}°, Lateral {this.neckLateralBendingDeg:F1}°, Rotation {this.neckAxialRotationDeg:F1}°");

            txtNeckPitch.Text = neckFlexionExtensionDeg.ToString("F4");
            txtNeckYaw.Text = neckLateralBendingDeg.ToString("F4");
            txtNeckRoll.Text = neckAxialRotationDeg.ToString("F4");

        }

        private void CalculateSpineBaseAnglesQuaternion(System.Numerics.Vector3 spineBase, System.Numerics.Vector3 spineMid,
                                                       System.Numerics.Vector3 hipLeft, System.Numerics.Vector3 hipRight)
        {
            // Define vectors for spine and hip segments
            System.Numerics.Vector3 spineUp = spineMid - spineBase;
            System.Numerics.Vector3 hipSpan = hipRight - hipLeft; // Left to right

            // Check if we have valid vectors
            if (spineUp.LengthSquared() < Epsilon || hipSpan.LengthSquared() < Epsilon)
            {
                this.spineBaseFlexionDeg = this.spineBaseLateralBendingDeg = this.spineBaseRotationDeg = 0f;
                return;
            }

            // Smooth the spine orientation vector
            spineUp = 0.8f * prevSpineBaseUp + 0.2f * spineUp;
            spineUp = System.Numerics.Vector3.Normalize(spineUp);
            prevSpineBaseUp = spineUp;

            // STEP 1: Construct spine base coordinate frame
            // Y-axis: Up along the spine
            System.Numerics.Vector3 yAxis_spine = spineUp;

            // X-axis: Along hip span but orthogonal to spine direction
            System.Numerics.Vector3 xAxis_approx = System.Numerics.Vector3.Normalize(hipSpan);
            System.Numerics.Vector3 zAxis_spine = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(xAxis_approx, yAxis_spine));
            System.Numerics.Vector3 xAxis_spine = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(yAxis_spine, zAxis_spine));

            // Apply smoothing to the axes
            xAxis_spine = 0.8f * prevSpineBaseX + 0.2f * xAxis_spine;
            xAxis_spine = System.Numerics.Vector3.Normalize(xAxis_spine);
            prevSpineBaseX = xAxis_spine;

            zAxis_spine = 0.8f * prevSpineBaseZ + 0.2f * zAxis_spine;
            zAxis_spine = System.Numerics.Vector3.Normalize(zAxis_spine);
            prevSpineBaseZ = zAxis_spine;

            zAxis_spine = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(xAxis_spine, yAxis_spine));
            xAxis_spine = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(yAxis_spine, zAxis_spine));

            Matrix4x4 spineBaseMatrix = new Matrix4x4(
                xAxis_spine.X, xAxis_spine.Y, xAxis_spine.Z, 0,
                yAxis_spine.X, yAxis_spine.Y, yAxis_spine.Z, 0,
                zAxis_spine.X, zAxis_spine.Y, zAxis_spine.Z, 0,
                0, 0, 0, 1);

            Matrix4x4 worldFrame = Matrix4x4.Identity; // Identity = aligned with world axes

            Quaternion worldQuat = Quaternion.CreateFromRotationMatrix(worldFrame);
            Quaternion spineBaseQuat = Quaternion.CreateFromRotationMatrix(spineBaseMatrix);

            Quaternion worldInverse = Quaternion.Inverse(worldQuat); // This is actually Identity
            Quaternion relativeQuat = Quaternion.Multiply(worldInverse, spineBaseQuat);

            relativeQuat = Quaternion.Slerp(prevSpineBaseOrientation, relativeQuat, 1.0f - spineBaseSmoothingFactor);
            prevSpineBaseOrientation = relativeQuat;

            if (isFirstFrameSpineBase)
            {
                neutralSpineBaseOrientation = yAxis_spine; // Still store as vector for compatibility
                isFirstFrameSpineBase = false;
            }

            // STEP 8: Convert quaternion back to rotation matrix for Euler angle extraction
            Matrix4x4 relRotMatrix = Matrix4x4.CreateFromQuaternion(relativeQuat);

            // STEP 9: Extract Euler angles (ZYX convention: yaw, pitch, roll)
            // Extract flexion/extension (forward/backward bending - pitch)
            this.spineBaseFlexionDeg = (float)Math.Atan2(-relRotMatrix.M32, relRotMatrix.M33) * (180f / (float)Math.PI);
            if (spineUp.Z > 0) this.spineBaseFlexionDeg = -this.spineBaseFlexionDeg; // Forward is negative (flexion)

            // Extract lateral bending (side-to-side - roll)
            float sinLateralBend = Math.Max(-1.0f, Math.Min(1.0f, relRotMatrix.M31));
            this.spineBaseLateralBendingDeg = (float)Math.Asin(sinLateralBend) * (180f / (float)Math.PI);

            // Adjust sign based on direction (right or left)
            if (spineUp.X < 0) this.spineBaseLateralBendingDeg = -this.spineBaseLateralBendingDeg; // Left is negative

            // Extract axial rotation (twisting - yaw)
            this.spineBaseRotationDeg = (float)Math.Atan2(-relRotMatrix.M21, relRotMatrix.M11) * (180f / (float)Math.PI);

            // STEP 10: Apply anatomical constraints
            this.spineBaseFlexionDeg = Math.Max(-60f, Math.Min(30f, this.spineBaseFlexionDeg)); // Typical range
            this.spineBaseLateralBendingDeg = Math.Max(-30f, Math.Min(30f, this.spineBaseLateralBendingDeg));
            this.spineBaseRotationDeg = Math.Max(-45f, Math.Min(45f, this.spineBaseRotationDeg));

            //Debug.WriteLine($"Spine Base (Quaternion): Flexion {this.spineBaseFlexionDeg:F2}, Lateral {this.spineBaseLateralBendingDeg:F2}, Rotation {this.spineBaseRotationDeg:F2}");

            txtSpineBasePitch.Text = spineBaseFlexionDeg.ToString("F4");
            txtSpineBaseYaw.Text = spineBaseLateralBendingDeg.ToString("F4");
            txtSpineBaseRoll.Text = spineBaseRotationDeg.ToString("F4");
        }

        private void CalculateSpineMidAngles(System.Numerics.Vector3 spineMid, System.Numerics.Vector3 spineBase,
                                     System.Numerics.Vector3 spineShoulder, System.Numerics.Vector3 shoulderLeft,
                                     System.Numerics.Vector3 shoulderRight)
        {
            // Define vectors for spine segments
            System.Numerics.Vector3 spineMidToBase = spineBase - spineMid;
            System.Numerics.Vector3 spineMidToShoulder = spineShoulder - spineMid;
            System.Numerics.Vector3 shoulderSpan = shoulderRight - shoulderLeft; // Left to right

            // Check if we have valid vectors
            if (spineMidToBase.LengthSquared() < Epsilon || spineMidToShoulder.LengthSquared() < Epsilon || shoulderSpan.LengthSquared() < Epsilon)
            {
                this.spineMidFlexionDeg = this.spineMidLateralBendingDeg = this.spineMidRotationDeg = 0f;
                return;
            }

            // Calculate the spine mid's y-axis (up direction)
            // We use both segments to get the actual curvature at this point
            System.Numerics.Vector3 spineMidUp = System.Numerics.Vector3.Normalize(spineMidToShoulder) -
                                                 System.Numerics.Vector3.Normalize(spineMidToBase);

            if (spineMidUp.LengthSquared() < Epsilon)
            {
                // If the vectors are directly opposite (straight line), just use one segment
                spineMidUp = System.Numerics.Vector3.Normalize(spineMidToShoulder);
            }
            else
            {
                spineMidUp = System.Numerics.Vector3.Normalize(spineMidUp);
            }

            // Smooth the spine orientation
            spineMidUp = 0.8f * prevSpineMidUp + 0.2f * spineMidUp;
            spineMidUp = System.Numerics.Vector3.Normalize(spineMidUp);
            prevSpineMidUp = spineMidUp;

            // Establish the spine's local coordinate system
            // Y axis is up along the spine
            System.Numerics.Vector3 yAxis_spineMid = spineMidUp;

            // X axis can be derived using the shoulder span for a frontal direction
            System.Numerics.Vector3 xAxis_approx = System.Numerics.Vector3.Normalize(shoulderSpan);
            System.Numerics.Vector3 zAxis_spineMid = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(xAxis_approx, yAxis_spineMid));
            System.Numerics.Vector3 xAxis_spineMid = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(yAxis_spineMid, zAxis_spineMid));

            // Apply smoothing to the axes
            xAxis_spineMid = 0.8f * prevSpineMidX + 0.2f * xAxis_spineMid;
            xAxis_spineMid = System.Numerics.Vector3.Normalize(xAxis_spineMid);
            prevSpineMidX = xAxis_spineMid;

            zAxis_spineMid = 0.8f * prevSpineMidZ + 0.2f * zAxis_spineMid;
            zAxis_spineMid = System.Numerics.Vector3.Normalize(zAxis_spineMid);
            prevSpineMidZ = zAxis_spineMid;

            // Re-orthogonalize the frame
            zAxis_spineMid = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(xAxis_spineMid, yAxis_spineMid));
            xAxis_spineMid = System.Numerics.Vector3.Normalize(System.Numerics.Vector3.Cross(yAxis_spineMid, zAxis_spineMid));

            // Capture the neutral pose on first frame
            if (isFirstFrameSpineMid)
            {
                neutralSpineMidOrientation = yAxis_spineMid;
                isFirstFrameSpineMid = false;
            }

            // Create reference world coordinate system
            System.Numerics.Vector3 worldUp = System.Numerics.Vector3.UnitY;
            System.Numerics.Vector3 worldRight = System.Numerics.Vector3.UnitX;

            // Calculate flexion/extension (forward/backward bending - pitch)
            // Project spine vector onto the sagittal (YZ) plane and find angle with vertical
            System.Numerics.Vector3 spineSagittalProj = new System.Numerics.Vector3(0, spineMidUp.Y, spineMidUp.Z);
            if (spineSagittalProj.LengthSquared() > Epsilon)
            {
                spineSagittalProj = System.Numerics.Vector3.Normalize(spineSagittalProj);
                float cosFlexion = System.Numerics.Vector3.Dot(spineSagittalProj, worldUp);
                cosFlexion = Math.Max(-1.0f, Math.Min(1.0f, cosFlexion));
                float flexionRad = (float)Math.Acos(cosFlexion);
                this.spineMidFlexionDeg = flexionRad * (180f / (float)Math.PI);

                // Determine direction (flexion vs extension)
                if (spineMidUp.Z > 0) this.spineMidFlexionDeg = -this.spineMidFlexionDeg; // Forward is negative (flexion)
            }
            else
            {
                this.spineMidFlexionDeg = 0f;
            }


            System.Numerics.Vector3 spineFrontalProj = new System.Numerics.Vector3(spineMidUp.X, spineMidUp.Y, 0);
            if (spineFrontalProj.LengthSquared() > Epsilon)
            {
                spineFrontalProj = System.Numerics.Vector3.Normalize(spineFrontalProj);
                float cosLateralBend = System.Numerics.Vector3.Dot(spineFrontalProj, worldUp);
                cosLateralBend = Math.Max(-1.0f, Math.Min(1.0f, cosLateralBend));
                float lateralBendRad = (float)Math.Acos(cosLateralBend);
                this.spineMidLateralBendingDeg = lateralBendRad * (180f / (float)Math.PI);

                if (spineMidUp.X < 0) this.spineMidLateralBendingDeg = -this.spineMidLateralBendingDeg; // Left is negative
            }
            else
            {
                this.spineMidLateralBendingDeg = 0f;
            }

            // Calculate axial rotation (twisting - yaw)
            System.Numerics.Vector3 xAxisFrontalProj = new System.Numerics.Vector3(xAxis_spineMid.X, 0, xAxis_spineMid.Z);
            if (xAxisFrontalProj.LengthSquared() > Epsilon)
            {
                xAxisFrontalProj = System.Numerics.Vector3.Normalize(xAxisFrontalProj);
                float cosRotation = System.Numerics.Vector3.Dot(xAxisFrontalProj, worldRight);
                cosRotation = Math.Max(-1.0f, Math.Min(1.0f, cosRotation));
                float rotationRad = (float)Math.Acos(cosRotation);
                this.spineMidRotationDeg = rotationRad * (180f / (float)Math.PI);

                // Determine direction of rotation
                if (xAxisFrontalProj.Z < 0) this.spineMidRotationDeg = -this.spineMidRotationDeg; // Left twist is negative
            }
            else
            {
                this.spineMidRotationDeg = 0f;
            }

            // Apply constraints to the angles for reasonable ranges
            //this.spineMidFlexionDeg = Math.Max(-45f, Math.Min(45f, this.spineMidFlexionDeg)); // Typical thoracic range
            //this.spineMidLateralBendingDeg = Math.Max(-30f, Math.Min(30f, this.spineMidLateralBendingDeg));
            //this.spineMidRotationDeg = Math.Max(-45f, Math.Min(45f, this.spineMidRotationDeg));

            //Debug.WriteLine($"Spine Mid: Flexion {this.spineMidFlexionDeg:F2}, Lateral {this.spineMidLateralBendingDeg:F2}, Rotation {this.spineMidRotationDeg:F2}");

            txtSpineMidPitch.Text = spineMidFlexionDeg.ToString("F4");
            txtSpineMidYaw.Text = spineMidLateralBendingDeg.ToString("F4");
            txtSpineMidRoll.Text = spineMidRotationDeg.ToString("F4");

        }

        private void CalculateLeftWristAnglesImproved(System.Numerics.Vector3 wristLeft, System.Numerics.Vector3 elbowLeft,
                                                   System.Numerics.Vector3 handLeft, System.Numerics.Vector3 thumbLeft)
        {
            // Early exit if vectors aren't valid
            if ((wristLeft - elbowLeft).LengthSquared() < Epsilon ||
                (handLeft - wristLeft).LengthSquared() < Epsilon ||
                (thumbLeft - wristLeft).LengthSquared() < Epsilon)
            {
                this.leftWristFlexionExtensionDeg = 0;
                this.leftWristRadialUlnarDeg = 0;
                this.leftWristPronationSupinationDeg = 0;
                return;
            }

            System.Numerics.Vector3 forearmDir = wristLeft - elbowLeft;
            System.Numerics.Vector3 handDir = handLeft - wristLeft;
            System.Numerics.Vector3 thumbDir = thumbLeft - wristLeft;


            forearmDir = System.Numerics.Vector3.Normalize(
                System.Numerics.Vector3.Lerp(prevLeftForearmDir, forearmDir, 1.0f - leftWristSmoothingFactor));
            handDir = System.Numerics.Vector3.Normalize(
                System.Numerics.Vector3.Lerp(prevLeftHandDir, handDir, 1.0f - leftWristSmoothingFactor));
            thumbDir = System.Numerics.Vector3.Normalize(
                System.Numerics.Vector3.Lerp(prevLeftThumbDir, thumbDir, 1.0f - leftWristSmoothingFactor));

            prevLeftForearmDir = forearmDir;
            prevLeftHandDir = handDir;
            prevLeftThumbDir = thumbDir;


            System.Numerics.Vector3 forearmZ = System.Numerics.Vector3.Normalize(forearmDir);


            System.Numerics.Vector3 tempCross = System.Numerics.Vector3.Cross(forearmZ, thumbDir);

            if (tempCross.LengthSquared() < Epsilon)
                tempCross = System.Numerics.Vector3.Cross(forearmZ, System.Numerics.Vector3.UnitY);

            System.Numerics.Vector3 forearmY = System.Numerics.Vector3.Normalize(tempCross);

            System.Numerics.Vector3 forearmX = System.Numerics.Vector3.Normalize(
                System.Numerics.Vector3.Cross(forearmY, forearmZ));



            System.Numerics.Vector3 handZ = System.Numerics.Vector3.Normalize(handDir);

            System.Numerics.Vector3 projectedThumb = thumbDir -
                System.Numerics.Vector3.Dot(thumbDir, handZ) * handZ;

            System.Numerics.Vector3 handX;
            if (projectedThumb.LengthSquared() < Epsilon)
            {
                handX = System.Numerics.Vector3.Normalize(
                    System.Numerics.Vector3.Cross(System.Numerics.Vector3.Cross(handZ, forearmZ), handZ));
            }
            else
            {
                handX = System.Numerics.Vector3.Normalize(projectedThumb);
            }

            System.Numerics.Vector3 handY = System.Numerics.Vector3.Normalize(
                System.Numerics.Vector3.Cross(handZ, handX));

            handX = System.Numerics.Vector3.Normalize(
                System.Numerics.Vector3.Cross(handY, handZ));


            Matrix4x4 forearmMatrix = new Matrix4x4(
                forearmX.X, forearmY.X, forearmZ.X, 0,
                forearmX.Y, forearmY.Y, forearmZ.Y, 0,
                forearmX.Z, forearmY.Z, forearmZ.Z, 0,
                0, 0, 0, 1
            );

            Matrix4x4 handMatrix = new Matrix4x4(
                handX.X, handY.X, handZ.X, 0,
                handX.Y, handY.Y, handZ.Y, 0,
                handX.Z, handY.Z, handZ.Z, 0,
                0, 0, 0, 1
            );

            Quaternion forearmQuat = Quaternion.CreateFromRotationMatrix(forearmMatrix);
            Quaternion handQuat = Quaternion.CreateFromRotationMatrix(handMatrix);


            Quaternion forearmInverse = Quaternion.Inverse(forearmQuat);
            Quaternion wristQuat = Quaternion.Multiply(forearmInverse, handQuat);

            wristQuat = Quaternion.Slerp(prevLeftWristOrientation, wristQuat, 1.0f - leftWristSmoothingFactor);
            prevLeftWristOrientation = wristQuat;

            if (isCalibrationFrameLeftWrist)
            {
                neutralLeftWristOrientation = wristQuat;
                isCalibrationFrameLeftWrist = false;
            }


            Quaternion neutralInverse = Quaternion.Inverse(neutralLeftWristOrientation);
            Quaternion relativeRotation = Quaternion.Multiply(neutralInverse, wristQuat);


            Matrix4x4 relRotMatrix = Matrix4x4.CreateFromQuaternion(relativeRotation);


            this.leftWristFlexionExtensionDeg = (float)Math.Atan2(-relRotMatrix.M32, relRotMatrix.M33) * (180f / (float)Math.PI);


            float sinPitch = relRotMatrix.M31;
            sinPitch = Math.Max(-1.0f, Math.Min(1.0f, sinPitch));
            this.leftWristRadialUlnarDeg = (float)Math.Asin(sinPitch) * (180f / (float)Math.PI);

            this.leftWristPronationSupinationDeg = (float)Math.Atan2(-relRotMatrix.M21, relRotMatrix.M11) * (180f / (float)Math.PI);



            this.leftWristFlexionExtensionDeg = -this.leftWristFlexionExtensionDeg;

            // Apply anatomical range of motion constraints
            //this.leftWristFlexionExtensionDeg = Math.Max(-70f, Math.Min(80f, this.leftWristFlexionExtensionDeg));
            //this.leftWristRadialUlnarDeg = Math.Max(-30f, Math.Min(20f, this.leftWristRadialUlnarDeg));
            //this.leftWristPronationSupinationDeg = Math.Max(-90f, Math.Min(90f, this.leftWristPronationSupinationDeg));

            /*Debug.WriteLine($"Left Wrist Advanced: Flexion/Extension {this.leftWristFlexionExtensionDeg:F2}°, " +
                           $"Radial/Ulnar {this.leftWristRadialUlnarDeg:F2}°, " +
                           $"Pro/Supination {this.leftWristPronationSupinationDeg:F2}°");*/
            txtWristLeftPitch.Text = leftWristFlexionExtensionDeg.ToString("F4");
            txtWristLeftYaw.Text = leftWristPronationSupinationDeg.ToString("F4");
            txtWristLeftRoll.Text = leftWristRadialUlnarDeg.ToString("F4");


        }

        private void CalculateRightWristAnglesImproved(System.Numerics.Vector3 wristRight, System.Numerics.Vector3 elbowRight,
                                            System.Numerics.Vector3 handRight, System.Numerics.Vector3 thumbRight)
        {
            // Early exit if vectors aren't valid
            if ((wristRight - elbowRight).LengthSquared() < Epsilon ||
                (handRight - wristRight).LengthSquared() < Epsilon ||
                (thumbRight - wristRight).LengthSquared() < Epsilon)
            {
                this.rightWristFlexionExtensionDeg = 0;
                this.rightWristRadialUlnarDeg = 0;
                this.rightWristPronationSupinationDeg = 0;
                return;
            }

            System.Numerics.Vector3 forearmDir = wristRight - elbowRight;
            System.Numerics.Vector3 handDir = handRight - wristRight;
            System.Numerics.Vector3 thumbDir = thumbRight - wristRight;

            forearmDir = System.Numerics.Vector3.Normalize(
                System.Numerics.Vector3.Lerp(prevRightForearmDir, forearmDir, 1.0f - rightWristSmoothingFactor));
            handDir = System.Numerics.Vector3.Normalize(
                System.Numerics.Vector3.Lerp(prevRightHandDir, handDir, 1.0f - rightWristSmoothingFactor));
            thumbDir = System.Numerics.Vector3.Normalize(
                System.Numerics.Vector3.Lerp(prevRightThumbDir, thumbDir, 1.0f - rightWristSmoothingFactor));

            prevRightForearmDir = forearmDir;
            prevRightHandDir = handDir;
            prevRightThumbDir = thumbDir;

            // Establish forearm coordinate system
            System.Numerics.Vector3 forearmZ = System.Numerics.Vector3.Normalize(forearmDir);

            System.Numerics.Vector3 tempCross = System.Numerics.Vector3.Cross(forearmZ, thumbDir);

            if (tempCross.LengthSquared() < Epsilon)
                tempCross = System.Numerics.Vector3.Cross(forearmZ, System.Numerics.Vector3.UnitY);

            System.Numerics.Vector3 forearmY = System.Numerics.Vector3.Normalize(tempCross);

            System.Numerics.Vector3 forearmX = System.Numerics.Vector3.Normalize(
                System.Numerics.Vector3.Cross(forearmY, forearmZ));

            // Establish hand coordinate system
            System.Numerics.Vector3 handZ = System.Numerics.Vector3.Normalize(handDir);

            System.Numerics.Vector3 projectedThumb = thumbDir -
                System.Numerics.Vector3.Dot(thumbDir, handZ) * handZ;

            System.Numerics.Vector3 handX;
            if (projectedThumb.LengthSquared() < Epsilon)
            {
                handX = System.Numerics.Vector3.Normalize(
                    System.Numerics.Vector3.Cross(System.Numerics.Vector3.Cross(handZ, forearmZ), handZ));
            }
            else
            {
                handX = System.Numerics.Vector3.Normalize(projectedThumb);
            }

            System.Numerics.Vector3 handY = System.Numerics.Vector3.Normalize(
                System.Numerics.Vector3.Cross(handZ, handX));

            handX = System.Numerics.Vector3.Normalize(
                System.Numerics.Vector3.Cross(handY, handZ));

            // Create rotation matrices
            Matrix4x4 forearmMatrix = new Matrix4x4(
                forearmX.X, forearmY.X, forearmZ.X, 0,
                forearmX.Y, forearmY.Y, forearmZ.Y, 0,
                forearmX.Z, forearmY.Z, forearmZ.Z, 0,
                0, 0, 0, 1
            );

            Matrix4x4 handMatrix = new Matrix4x4(
                handX.X, handY.X, handZ.X, 0,
                handX.Y, handY.Y, handZ.Y, 0,
                handX.Z, handY.Z, handZ.Z, 0,
                0, 0, 0, 1
            );

            Quaternion forearmQuat = Quaternion.CreateFromRotationMatrix(forearmMatrix);
            Quaternion handQuat = Quaternion.CreateFromRotationMatrix(handMatrix);

            Quaternion forearmInverse = Quaternion.Inverse(forearmQuat);
            Quaternion wristQuat = Quaternion.Multiply(forearmInverse, handQuat);

            wristQuat = Quaternion.Slerp(prevRightWristOrientation, wristQuat, 1.0f - rightWristSmoothingFactor);
            prevRightWristOrientation = wristQuat;

            if (isCalibrationFrameRightWrist)
            {
                neutralRightWristOrientation = wristQuat;
                isCalibrationFrameRightWrist = false;
            }

            Quaternion neutralInverse = Quaternion.Inverse(neutralRightWristOrientation);
            Quaternion relativeRotation = Quaternion.Multiply(neutralInverse, wristQuat);

            Matrix4x4 relRotMatrix = Matrix4x4.CreateFromQuaternion(relativeRotation);

            this.rightWristFlexionExtensionDeg = (float)Math.Atan2(-relRotMatrix.M32, relRotMatrix.M33) * (180f / (float)Math.PI);

            float sinPitch = relRotMatrix.M31;
            sinPitch = Math.Max(-1.0f, Math.Min(1.0f, sinPitch));
            this.rightWristRadialUlnarDeg = (float)Math.Asin(sinPitch) * (180f / (float)Math.PI);

            this.rightWristPronationSupinationDeg = (float)Math.Atan2(-relRotMatrix.M21, relRotMatrix.M11) * (180f / (float)Math.PI);

            // Adjust sign for right side (flexion is negative for right wrist when curling in)
            this.rightWristFlexionExtensionDeg = -this.rightWristFlexionExtensionDeg;
            // Invert radial/ulnar deviation for the right side (anatomical convention)
            this.rightWristRadialUlnarDeg = -this.rightWristRadialUlnarDeg;

            // Apply anatomical range of motion constraints
            //this.rightWristFlexionExtensionDeg = Math.Max(-70f, Math.Min(80f, this.rightWristFlexionExtensionDeg));
            //this.rightWristRadialUlnarDeg = Math.Max(-30f, Math.Min(20f, this.rightWristRadialUlnarDeg));
            //this.rightWristPronationSupinationDeg = Math.Max(-90f, Math.Min(90f, this.rightWristPronationSupinationDeg));

            /*Debug.WriteLine($"Right Wrist: Flexion/Extension {this.rightWristFlexionExtensionDeg:F2}°, " +
                            $"Radial/Ulnar {this.rightWristRadialUlnarDeg:F2}°, " +
                            $"Pro/Supination {this.rightWristPronationSupinationDeg:F2}°");*/

            txtWristRightPitch.Text = rightWristFlexionExtensionDeg.ToString("F4");
            txtWristRightYaw.Text = rightWristPronationSupinationDeg.ToString("F4");
            txtWristRightRoll.Text = rightWristRadialUlnarDeg.ToString("F4");


        }

        // --- END: Refactored Angle Calculation Methods ---



        private void DrawSkeleton(Body body)
        {
            var joints = body.Joints;

            // Draw bones between joints
            DrawBone(joints, JointType.SpineShoulder, JointType.ShoulderLeft);
            DrawBone(joints, JointType.SpineShoulder, JointType.ShoulderRight);
            DrawBone(joints, JointType.SpineShoulder, JointType.SpineMid);
            DrawBone(joints, JointType.ShoulderLeft, JointType.ElbowLeft);
            DrawBone(joints, JointType.ShoulderRight, JointType.ElbowRight);
            DrawBone(joints, JointType.ElbowLeft, JointType.WristLeft);
            DrawBone(joints, JointType.ElbowRight, JointType.WristRight);
            DrawBone(joints, JointType.WristLeft, JointType.ThumbLeft); // Original had HandTip, Code 2 implies Thumb
            DrawBone(joints, JointType.WristRight, JointType.ThumbRight); // Original had HandTip, Code 2 implies Thumb
            DrawBone(joints, JointType.WristLeft, JointType.HandLeft); // Added based on Code 2 variables
            DrawBone(joints, JointType.WristRight, JointType.HandRight); // Added based on Code 2 variables

            // From Code 2's implied skeleton drawing
            DrawBone(joints, JointType.Neck, JointType.SpineShoulder);
            DrawBone(joints, JointType.SpineMid, JointType.SpineBase);
            DrawBone(joints, JointType.SpineBase, JointType.HipLeft);
            DrawBone(joints, JointType.SpineBase, JointType.HipRight);
            DrawBone(joints, JointType.HipLeft, JointType.KneeLeft);
            DrawBone(joints, JointType.HipRight, JointType.KneeRight);
            DrawBone(joints, JointType.KneeLeft, JointType.AnkleLeft);
            DrawBone(joints, JointType.KneeRight, JointType.AnkleRight);
            DrawBone(joints, JointType.AnkleLeft, JointType.FootLeft);
            DrawBone(joints, JointType.AnkleRight, JointType.FootRight);
        }

        private void DrawBone(IReadOnlyDictionary<JointType, Joint> joints, JointType jointType1, JointType jointType2)
        {
            // ... (Keep existing DrawBone logic)
            var joint1 = joints[jointType1];
            var joint2 = joints[jointType2];

            if (joint1.TrackingState == TrackingState.Tracked && joint2.TrackingState == TrackingState.Tracked)
            {
                var point1 = _sensor.CoordinateMapper.MapCameraPointToColorSpace(joint1.Position);
                var point2 = _sensor.CoordinateMapper.MapCameraPointToColorSpace(joint2.Position);

                if (float.IsInfinity(point1.X) || float.IsInfinity(point1.Y) ||
                    float.IsInfinity(point2.X) || float.IsInfinity(point2.Y))
                {
                    return; // Skip drawing if points are invalid
                }
                _kinectFrame.Draw(new LineSegment2D(
                    new Point((int)point1.X, (int)point1.Y),
                    new Point((int)point2.X, (int)point2.Y)),
                    new Bgr(Color.Red), 5);
                _kinectFrame.Draw(new CircleF(new Point((int)point1.X, (int)point1.Y), 8), new Bgr(Color.Blue), -1);
                _kinectFrame.Draw(new CircleF(new Point((int)point2.X, (int)point2.Y), 8), new Bgr(Color.Blue), -1);
            }
        }



        private System.Numerics.Vector3 NormalizeVector(System.Numerics.Vector3 vector)
        {
            if (vector.LengthSquared() > Epsilon) return System.Numerics.Vector3.Normalize(vector);
            return System.Numerics.Vector3.Zero;
        }

        // --- START: Elbow servo output (E15 + E07) ---
        // Hardware:
        //   E15 = DS5180SSG, elbow flexion/extension (bend)
        //   E07 = MG996R,    forearm pronation/supination (rotation)
        //
        // Serial protocol sent to the Arduino Uno:
        //   "<elbow>,<rotation>\n"   (integer servo degrees, 0..180)
        // Example: "135,90" = elbow servo 135 deg, forearm rotation servo 90 deg.
        // The matching sketch is Arduino/ElbowServoControl/ElbowServoControl.ino.

        // This project drives the LEFT elbow (the right elbow is its mirror image).
        // Set to false only if the rig is rebuilt for the right arm.
        private const bool UseLeftArm = true;

        // Human input ranges used for the mapping.
        // A human elbow flexes to roughly 135-145 degrees before it runs out of travel,
        // so that is the top of the range.
        //
        // The bottom is 5, not 0, on purpose: Kinect's shoulder/elbow/wrist joint noise
        // reads a few degrees of "bend" even when the arm is physically straight. With a
        // full-range mapping that noise kept nudging the servo off the flat stop and made
        // the arm look like it never fully straightened. Anything under 5 degrees is now
        // clamped to the flat position, which is exactly the "human arm straight -> robot
        // arm flat" behaviour we want.
        private const float ElbowBendInputMinDeg = 5f;
        // Tune per-user: watch the "Elbow bend" value in the angle readout label while
        // bending to a comfortable max, and set this to match.
        private const float ElbowBendInputMaxDeg = 145f;
        private const float ForearmRotationInputMinDeg = -90f;
        private const float ForearmRotationInputMaxDeg = 90f;

        // Servo output ranges (degrees) for E15, the DS5180SSG elbow servo.
        //
        // Bench results from the real rig (this replaces the old guess that 90 was flat):
        //   170 = elbow fully STRAIGHT (arm flat)
        //    90 = elbow HALF BENT
        //    10 = elbow fully BENT
        // So the usable travel is the whole 170..10 span (160 degrees), not the 80 degree
        // 90..10 slice the earlier builds used. That is why the old code bent the wrong
        // way (it drove straight -> 90 -> 170, i.e. towards flat) and why it never went
        // flat when the human arm was straight (it stopped at 90, already half bent).
        private const int ElbowServoStraightDeg = 170; // human arm straight -> arm flat
        private const int ElbowServoBendMaxDeg = 10;   // unused while Direction is -1
        private const int ElbowServoBendMinDeg = 10;   // human arm fully bent -> arm folded

        // E07: 90 is neutral; pronation/supination moves toward 10 or 170.
        private const int ForearmServoMinDeg = 10;
        private const int ForearmServoMaxDeg = 170;

        // -1 because bending the human elbow has to walk the E15 servo DOWN from 170
        // (flat) towards 10 (folded). Confirmed on the rig: with +1 the robot straightened
        // as the human bent, i.e. exactly backwards.
        // If the mechanism is ever rebuilt or re-geared, re-check this on the real robot.
        private const int ElbowServoDirection = -1;
        private const int ForearmServoDirection = 1;

        // Smoothing: 0 = no smoothing, 1 = frozen.
        private const float ElbowSmoothing = 0.75f;

        // Forearm rotation comes from the thumb, the noisiest Kinect v2 joint, so it is
        // filtered harder than the elbow. The deadband stops small jitter from moving the
        // servo or the on-screen value at all.
        private const float ForearmRotationSmoothing = 0.9f;
        private const float ForearmRotationDeadbandDeg = 3f;

        // Preferred port, used only for the automatic connect attempt at startup.
        // The GUI picker at the bottom of the Joint Tracking tab can override it.
        private const string DefaultArduinoPortName = "COM14";

        private float _elbowBendDeg;
        private bool _elbowInitialized = false;
        private float _forearmRotationDeg;
        private System.Numerics.Vector3 _prevThumbPerp = System.Numerics.Vector3.Zero;
        private bool _hasNeutralTwist = false;
        private float _neutralTwistDeg = 0f;

        // Filtered reference axes for the forearm-rotation measurement.
        private System.Numerics.Vector3 _elbowAxis = System.Numerics.Vector3.Zero;
        private bool _hasElbowAxis = false;
        private System.Numerics.Vector3 _forearmDirFiltered = System.Numerics.Vector3.Zero;
        // The reference plane (elbowAxis/referencePerp) used to be built from the RAW,
        // unfiltered upper-arm direction, even though the forearm direction feeding the
        // same cross product was filtered. Any Kinect shoulder/elbow jitter therefore
        // rotated the zero reference itself every frame, which read back as the forearm
        // rotation angle "drifting" on its own even when the forearm/thumb were visibly
        // still. Filtering the upper-arm direction the same way as the forearm direction
        // fixes that; see CalculateElbowServoAngles.
        private System.Numerics.Vector3 _upperArmDirFiltered = System.Numerics.Vector3.Zero;

        private int _lastSentElbow = -1;
        private int _lastSentForearm = -1;
        private DateTime _serialReadyAt = DateTime.MinValue;

        // --- Arduino COM port picker (built in code so Form1.Designer.cs stays untouched) ---
        private ComboBox _cboComPort;
        private Label _lblSerialStatus;
        private Label _lblAngleReadout;
        private string _selectedPortName = DefaultArduinoPortName;
        private readonly object _serialLock = new object();

        /// <summary>
        /// Adds a small row at the bottom of the existing Joint Tracking tab:
        /// port combo box, Refresh, Connect, connection status, and the live elbow angles.
        /// Everything is created in code, so no designer changes are needed.
        /// </summary>
        private void BuildSerialPortPanel()
        {
            Panel panel = new Panel
            {
                Location = new Point(10, 735),
                Size = new Size(1100, 50),
                BackColor = Color.WhiteSmoke,
                BorderStyle = BorderStyle.FixedSingle
            };

            Label portLabel = new Label
            {
                Text = "Arduino COM port:",
                AutoSize = true,
                Location = new Point(8, 16)
            };

            _cboComPort = new ComboBox
            {
                DropDownStyle = ComboBoxStyle.DropDownList,
                Location = new Point(132, 12),
                Width = 110
            };
            _cboComPort.DropDown += (s, e) => RefreshComPortList();

            Button refreshButton = new Button
            {
                Text = "Refresh",
                Location = new Point(250, 11),
                Size = new Size(70, 26)
            };
            refreshButton.Click += (s, e) => RefreshComPortList();

            Button connectButton = new Button
            {
                Text = "Connect",
                Location = new Point(328, 11),
                Size = new Size(80, 26)
            };
            connectButton.Click += (s, e) => ConnectToSelectedPort();

            _lblSerialStatus = new Label
            {
                Text = "Not connected",
                AutoSize = true,
                Location = new Point(420, 16),
                ForeColor = Color.Firebrick
            };

            _lblAngleReadout = new Label
            {
                Text = "Elbow bend: --  |  Forearm rotation: --",
                AutoSize = true,
                Location = new Point(760, 16),
                ForeColor = Color.DarkSlateBlue
            };

            panel.Controls.Add(portLabel);
            panel.Controls.Add(_cboComPort);
            panel.Controls.Add(refreshButton);
            panel.Controls.Add(connectButton);
            panel.Controls.Add(_lblSerialStatus);
            panel.Controls.Add(_lblAngleReadout);

            tabPage1.Controls.Add(panel);
            panel.BringToFront();

            RefreshComPortList();
        }

        /// <summary>Re-scans the machine's serial ports, keeping the current choice if possible.</summary>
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
            if (index >= 0)
                _cboComPort.SelectedIndex = index;
            else if (_cboComPort.Items.Count > 0)
                _cboComPort.SelectedIndex = 0;

            if (ports.Length == 0)
                SetSerialStatus("No COM ports found", true);
        }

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

        /// <summary>
        /// Opens (or re-opens) the chosen port at the sketch's 9600 baud. Re-opening
        /// resets the Uno, so the 2-second boot delay is restarted and the next servo
        /// command is forced out even if the angles did not change.
        /// </summary>
        private void OpenSerialPort(string port)
        {
            try
            {
                lock (_serialLock)
                {
                    if (serialPort1.IsOpen)
                        serialPort1.Close();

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
            _lblSerialStatus.ForeColor = isError ? Color.Firebrick : Color.DarkGreen;
        }


        /// <summary>
        /// Maps a value from a human-angle input range to a servo-degree output range, with
        /// clamping on both ends. outputMinDeg may be greater than outputMaxDeg to reverse
        /// an axis.
        /// </summary>
        private int MapAngleToServo(float value, float inputMinDeg, float inputMaxDeg, int outputMinDeg, int outputMaxDeg)
        {
            if (inputMaxDeg <= inputMinDeg) return (outputMinDeg + outputMaxDeg) / 2; // Avoid divide-by-zero on bad calibration
            float clamped = Math.Max(inputMinDeg, Math.Min(inputMaxDeg, value));
            float normalized = (clamped - inputMinDeg) / (inputMaxDeg - inputMinDeg); // 0..1
            int servoDeg = outputMinDeg + (int)Math.Round(normalized * (outputMaxDeg - outputMinDeg));
            return Math.Max(Math.Min(outputMinDeg, outputMaxDeg), Math.Min(Math.Max(outputMinDeg, outputMaxDeg), servoDeg));
        }

        /// <summary>
        /// Sends the two elbow servo commands to the Arduino only when they changed.
        /// The current commands are also mirrored into the window title so the operator
        /// can see what is being sent even when no Arduino is connected.
        /// </summary>
        private void SendServoAngles()
        {
            // Throttle so we don't flood the serial buffer faster than the Uno can read it.
            if (_servoSendStopwatch.ElapsedMilliseconds < ServoSendIntervalMs) return;
            _servoSendStopwatch.Restart();

            // The straight-elbow endpoint is always ElbowServoStraightDeg (170 on this rig);
            // only which end is "fully bent" flips with the direction.
            int elbowOutMin = ElbowServoStraightDeg;
            int elbowOutMax = ElbowServoDirection >= 0 ? ElbowServoBendMaxDeg : ElbowServoBendMinDeg;
            int forearmOutMin = ForearmServoDirection >= 0 ? ForearmServoMinDeg : ForearmServoMaxDeg;
            int forearmOutMax = ForearmServoDirection >= 0 ? ForearmServoMaxDeg : ForearmServoMinDeg;

            int elbowServo = MapAngleToServo(
                _elbowBendDeg,
                ElbowBendInputMinDeg, ElbowBendInputMaxDeg,
                elbowOutMin, elbowOutMax);

            int forearmServo = MapAngleToServo(
                _forearmRotationDeg,
                ForearmRotationInputMinDeg, ForearmRotationInputMaxDeg,
                forearmOutMin, forearmOutMax);

            if (!this.IsDisposed)
            {
                this.Text = string.Format(
                    System.Globalization.CultureInfo.InvariantCulture,
                    "Kinect Elbow | E15 DS5180SSG (bend): {0} deg | E07 MG996R (rotation): {1} deg",
                    elbowServo, forearmServo);
            }

            if (_lblAngleReadout != null && !_lblAngleReadout.IsDisposed)
            {
                _lblAngleReadout.Text = string.Format(
                    System.Globalization.CultureInfo.InvariantCulture,
                    "Elbow bend: {0:F1} deg  |  Forearm rotation: {1:F1} deg",
                    _elbowBendDeg, _forearmRotationDeg);
            }

            if (serialPort1 == null || !serialPort1.IsOpen) return;
            if (DateTime.UtcNow < _serialReadyAt) return; // Uno resets when the port opens

            bool changed =
                Math.Abs(elbowServo - _lastSentElbow) >= 1 ||
                Math.Abs(forearmServo - _lastSentForearm) >= 1;

            if (!changed) return;

            try
            {
                string payload = string.Format(
                    System.Globalization.CultureInfo.InvariantCulture,
                    "{0},{1}\n",
                    elbowServo, forearmServo);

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

        // --- END: Elbow servo output ---



        private void Form1_FormClosing(object sender, FormClosingEventArgs e)
        {
            _reader?.Dispose();
            _bodyReader?.Dispose();

            _sensor?.Close();

            try
            {
                lock (_serialLock)
                {
                    if (serialPort1 != null && serialPort1.IsOpen)
                        serialPort1.Close();
                }
            }
            catch (Exception ex)
            {
                Debug.WriteLine("Error closing serial port: " + ex.Message);
            }
        }

        // Empty event handlers from original Form1.cs
        private void Form1_Load(object sender, EventArgs e)
        {
            // This app updates UI controls (textboxes) directly from Kinect's body-reader
            // callback thread rather than marshaling through Invoke/BeginInvoke. That's not
            // strictly safe WinForms practice, but it's the existing pattern this project
            // already relies on. Without this line, doing so throws InvalidOperationException
            // the moment a debugger is attached (F5) -- it was silently working before only
            // because the project was being run without a debugger (Ctrl+F5).
            CheckForIllegalCrossThreadCalls = false;
        }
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