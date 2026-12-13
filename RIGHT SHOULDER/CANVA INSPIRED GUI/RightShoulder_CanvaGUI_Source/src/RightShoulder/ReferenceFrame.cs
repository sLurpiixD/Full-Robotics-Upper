// Selectable position and tilt references for Joint Tracking and the 3D views.
using System;
using System.IO;
using System.Numerics;
using System.Xml.Serialization;

namespace robotics_control
{
    /// <summary>
    /// Joints that can serve as the position or tilt reference. The list is
    /// limited to the joints <see cref="MainJoints"/> already carries.
    /// </summary>
    public enum ReferenceJoint
    {
        SpineShoulder = 0,
        SpineMid,
        Neck,
        Head,
        ShoulderLeft,
        ElbowLeft,
        WristLeft,
        HandLeft,
        ShoulderRight,
        ElbowRight,
        WristRight,
        HandRight,
        HandTipLeft,
        ThumbLeft,
        HandTipRight,
        ThumbRight
    }

    /// <summary>
    /// Where the chest-front direction comes from. Both options point out of the
    /// chest; they differ in what measures it.
    /// </summary>
    public enum FrontSource
    {
        /// <summary>cross(SpineShoulder->L, SpineShoulder->SpineMid), flipped to face front.</summary>
        ShoulderCross = 0,

        /// <summary>Fixed camera axis, for a body whose shoulder line is unusable.</summary>
        CameraZ = 1
    }

    /// <summary>
    /// Runtime reference frame for Joint Tracking and the 3D views. One joint
    /// supplies the position anchor and its offset; two joints define the tilt
    /// axis; the front source says how the chest-front vector is measured. The
    /// servo channels never read this - they always anchor on SpineShoulder - so
    /// changing the references cannot change what the Arduino is sent. The front
    /// vector does feed the signed angle readout, which is the point of it.
    /// </summary>
    public sealed class ReferenceConfig
    {
        public const string ConfigFileName = "reference-config.xml";

        public event EventHandler Changed;

        private static readonly ReferenceJoint[] JointOrder = new ReferenceJoint[]
        {
            ReferenceJoint.SpineShoulder,
            ReferenceJoint.SpineMid,
            ReferenceJoint.Neck,
            ReferenceJoint.Head,
            ReferenceJoint.ShoulderLeft,
            ReferenceJoint.ElbowLeft,
            ReferenceJoint.WristLeft,
            ReferenceJoint.HandLeft,
            ReferenceJoint.ShoulderRight,
            ReferenceJoint.ElbowRight,
            ReferenceJoint.WristRight,
            ReferenceJoint.HandRight,
            ReferenceJoint.HandTipLeft,
            ReferenceJoint.ThumbLeft,
            ReferenceJoint.HandTipRight,
            ReferenceJoint.ThumbRight
        };

        private ReferenceJoint _positionJoint = ReferenceJoint.SpineShoulder;
        private ReferenceJoint _tiltUpperJoint = ReferenceJoint.SpineShoulder;
        private ReferenceJoint _tiltLowerJoint = ReferenceJoint.SpineMid;
        private bool _followReference = true;
        private FrontSource _frontSource = FrontSource.ShoulderCross;

        /// <summary>Every selectable joint, in dropdown order.</summary>
        public static ReferenceJoint[] Joints
        {
            get { return (ReferenceJoint[])JointOrder.Clone(); }
        }

        public ReferenceJoint PositionJoint
        {
            get { return _positionJoint; }
            set { SetAll(value, _tiltUpperJoint, _tiltLowerJoint); }
        }

        public FrontSource FrontSource
        {
            get { return _frontSource; }
            set { SetFrontSource(value); }
        }

        /// <summary>
        /// The chest front used by the signed shoulder angles:
        ///
        ///   shoulder = ShoulderL - SpineShoulder      the lateral line, tail at the spine
        ///   torso    = SpineShoulder - SpineMid       the torso up
        ///   front    = normalize(shoulder x torso)
        ///
        /// The two shoulder vectors must not be crossed with each other: they are
        /// nearly antiparallel, so that product collapses to the shoulder droop and
        /// is exactly zero on a square body. The shoulder line against the torso is
        /// a right angle, so the product is full length whatever the pose.
        ///
        /// In Kinect space the result lands on the operator's back, so it is flipped
        /// to point out of the chest. Falls back to the camera axis when the body is
        /// degenerate.
        /// </summary>
        public bool TryGetFront(MainJoints snapshot, out Vector3 front)
        {
            front = CameraForward;
            if (_frontSource == FrontSource.CameraZ || snapshot == null)
                return true;

            Vector3 torso = snapshot.SpineShoulder - snapshot.SpineMid;
            Vector3 cross = Vector3.Cross(snapshot.ShoulderL - snapshot.SpineShoulder, torso);
            if (cross.LengthSquared() < 1e-8f)
                cross = Vector3.Cross(snapshot.ShoulderR - snapshot.SpineShoulder, torso);
            if (cross.LengthSquared() < 1e-8f)
                return false;

            front = Vector3.Normalize(cross);
            if (front.Z > 0f)
                front = -front;
            return true;
        }

        /// <summary>Out of the chest, toward the sensor, in Kinect camera space.</summary>
        public static Vector3 CameraForward
        {
            get { return new Vector3(0f, 0f, -1f); }
        }

        public static string DisplayName(FrontSource source)
        {
            return source == FrontSource.CameraZ
                ? "Camera Z (fixed)"
                : "Shoulder x torso (chest out)";
        }

        /// <summary>Upper end of the tilt line, the end that should point up.</summary>
        public ReferenceJoint TiltUpperJoint
        {
            get { return _tiltUpperJoint; }
            set { SetAll(_positionJoint, value, _tiltLowerJoint); }
        }

        /// <summary>Lower end of the tilt line.</summary>
        public ReferenceJoint TiltLowerJoint
        {
            get { return _tiltLowerJoint; }
            set { SetAll(_positionJoint, _tiltUpperJoint, value); }
        }

        public bool TiltPairIsDistinct
        {
            get { return _tiltUpperJoint != _tiltLowerJoint; }
        }

        /// <summary>
        /// When true the 3D views centre and level on the selection. When false
        /// they keep raw camera space. The metrics and the IK solver read the
        /// selection directly, so this toggle never changes a computed value.
        /// </summary>
        public bool FollowReference
        {
            get { return _followReference; }
            set { SetFollowReference(value); }
        }

        /// <summary>
        /// Sets the 3D follow flag and raises one Changed event so the views
        /// redraw and the Advanced checkbox stays in sync.
        /// </summary>
        public void SetFollowReference(bool follow)
        {
            if (follow == _followReference)
                return;

            _followReference = follow;

            EventHandler handler = Changed;
            if (handler != null)
                handler(this, EventArgs.Empty);
        }

        /// <summary>
        /// Applies the whole selection at once so a dropdown change raises a
        /// single Changed event.
        /// </summary>
        public void SetAll(ReferenceJoint position, ReferenceJoint tiltUpper, ReferenceJoint tiltLower)
        {
            if (position == _positionJoint &&
                tiltUpper == _tiltUpperJoint &&
                tiltLower == _tiltLowerJoint)
            {
                return;
            }

            _positionJoint = position;
            _tiltUpperJoint = tiltUpper;
            _tiltLowerJoint = tiltLower;

            EventHandler handler = Changed;
            if (handler != null)
                handler(this, EventArgs.Empty);
        }

        public void SetFrontSource(FrontSource source)
        {
            if (source == _frontSource)
                return;

            _frontSource = source;

            EventHandler handler = Changed;
            if (handler != null)
                handler(this, EventArgs.Empty);
        }

        public void Reset()
        {
            SetAll(ReferenceJoint.SpineShoulder, ReferenceJoint.SpineShoulder, ReferenceJoint.SpineMid);
            SetFollowReference(true);
            SetFrontSource(FrontSource.ShoulderCross);
        }

        public static string DisplayName(ReferenceJoint joint)
        {
            switch (joint)
            {
                case ReferenceJoint.SpineShoulder: return "Spine shoulder";
                case ReferenceJoint.SpineMid: return "Spine mid";
                case ReferenceJoint.Neck: return "Neck";
                case ReferenceJoint.Head: return "Head";
                case ReferenceJoint.ShoulderLeft: return "L shoulder";
                case ReferenceJoint.ElbowLeft: return "L elbow";
                case ReferenceJoint.WristLeft: return "L wrist";
                case ReferenceJoint.HandLeft: return "L hand";
                case ReferenceJoint.ShoulderRight: return "R shoulder";
                case ReferenceJoint.ElbowRight: return "R elbow";
                case ReferenceJoint.WristRight: return "R wrist";
                case ReferenceJoint.HandRight: return "R hand";
                case ReferenceJoint.HandTipLeft: return "L hand tip";
                case ReferenceJoint.ThumbLeft: return "L thumb";
                case ReferenceJoint.HandTipRight: return "R hand tip";
                case ReferenceJoint.ThumbRight: return "R thumb";
                default: return joint.ToString();
            }
        }

        /// <summary>
        /// Index of the joint in <see cref="MainJoints.ToArray"/> and the
        /// validity array. Used by the 3D views, which receive the packed arrays.
        /// </summary>
        public static int BodyArrayIndex(ReferenceJoint joint)
        {
            switch (joint)
            {
                case ReferenceJoint.SpineShoulder: return 0;
                case ReferenceJoint.Neck: return 1;
                case ReferenceJoint.Head: return 2;
                case ReferenceJoint.ShoulderLeft: return 3;
                case ReferenceJoint.ElbowLeft: return 4;
                case ReferenceJoint.WristLeft: return 5;
                case ReferenceJoint.HandLeft: return 6;
                case ReferenceJoint.ShoulderRight: return 7;
                case ReferenceJoint.ElbowRight: return 8;
                case ReferenceJoint.WristRight: return 9;
                case ReferenceJoint.HandRight: return 10;
                case ReferenceJoint.HandTipLeft: return 12;
                case ReferenceJoint.ThumbLeft: return 13;
                case ReferenceJoint.HandTipRight: return 14;
                case ReferenceJoint.ThumbRight: return 15;
                default: return 11;
            }
        }

        /// <summary>
        /// True when the packed body index is one of the three selected
        /// reference joints. The views use it to keep a reference joint on the
        /// skeleton even when its part is excluded.
        /// </summary>
        public bool IncludesBodyIndex(int index)
        {
            return BodyArrayIndex(_positionJoint) == index ||
                   BodyArrayIndex(_tiltUpperJoint) == index ||
                   BodyArrayIndex(_tiltLowerJoint) == index;
        }

        public static bool TryGet(MainJoints snapshot, ReferenceJoint joint, out Vector3 position)
        {
            position = Vector3.Zero;
            if (snapshot == null)
                return false;

            switch (joint)
            {
                case ReferenceJoint.SpineShoulder:
                    position = snapshot.SpineShoulder;
                    return snapshot.SpineValid;
                case ReferenceJoint.SpineMid:
                    position = snapshot.SpineMid;
                    return snapshot.SpineMidValid;
                case ReferenceJoint.Neck:
                    position = snapshot.Neck;
                    return snapshot.NeckValid;
                case ReferenceJoint.Head:
                    position = snapshot.Head;
                    return snapshot.HeadValid;
                case ReferenceJoint.ShoulderLeft:
                    position = snapshot.ShoulderL;
                    return snapshot.ShoulderLValid;
                case ReferenceJoint.ElbowLeft:
                    position = snapshot.ElbowL;
                    return snapshot.ElbowLValid;
                case ReferenceJoint.WristLeft:
                    position = snapshot.WristL;
                    return snapshot.WristLValid;
                case ReferenceJoint.HandLeft:
                    position = snapshot.HandL;
                    return snapshot.HandLValid;
                case ReferenceJoint.ShoulderRight:
                    position = snapshot.ShoulderR;
                    return snapshot.ShoulderRValid;
                case ReferenceJoint.ElbowRight:
                    position = snapshot.ElbowR;
                    return snapshot.ElbowRValid;
                case ReferenceJoint.WristRight:
                    position = snapshot.WristR;
                    return snapshot.WristRValid;
                case ReferenceJoint.HandRight:
                    position = snapshot.HandR;
                    return snapshot.HandRValid;
                case ReferenceJoint.HandTipLeft:
                    position = snapshot.HandTipL;
                    return snapshot.HandTipLValid;
                case ReferenceJoint.ThumbLeft:
                    position = snapshot.ThumbL;
                    return snapshot.ThumbLValid;
                case ReferenceJoint.HandTipRight:
                    position = snapshot.HandTipR;
                    return snapshot.HandTipRValid;
                case ReferenceJoint.ThumbRight:
                    position = snapshot.ThumbR;
                    return snapshot.ThumbRValid;
                default:
                    return false;
            }
        }

        /// <summary>Saved reference choices, in this build's settings file.</summary>
        public static string ConfigFilePath
        {
            get { return AppStore.FilePath; }
        }

        public bool LoadFromDisk()
        {
            try
            {
                string path = ConfigFilePath;
                if (!File.Exists(path))
                    return false;

                ReferenceConfigRecord record =
                    AppStore.ReadSection<ReferenceConfigRecord>("reference", ConfigFileName);

                if (record == null ||
                    !IsKnown(record.PositionJoint) ||
                    !IsKnown(record.TiltUpperJoint) ||
                    !IsKnown(record.TiltLowerJoint))
                {
                    return false;
                }

                SetAll(record.PositionJoint, record.TiltUpperJoint, record.TiltLowerJoint);
                SetFollowReference(record.FollowReference);
                SetFrontSource(Enum.IsDefined(typeof(FrontSource), record.FrontSource)
                    ? record.FrontSource
                    : FrontSource.ShoulderCross);
                return true;
            }
            catch
            {
                return false;
            }
        }

        public bool SaveToDisk()
        {
            try
            {
                ReferenceConfigRecord record = new ReferenceConfigRecord
                {
                    Version = 3,
                    PositionJoint = _positionJoint,
                    TiltUpperJoint = _tiltUpperJoint,
                    TiltLowerJoint = _tiltLowerJoint,
                    FollowReference = _followReference,
                    FrontSource = _frontSource
                };

                AppStore.WriteSection("reference", record);
                return true;
            }
            catch
            {
                return false;
            }
        }

        private static bool IsKnown(ReferenceJoint joint)
        {
            return Enum.IsDefined(typeof(ReferenceJoint), joint);
        }
    }

    [XmlRoot("ReferenceConfig")]
    public sealed class ReferenceConfigRecord
    {
        public int Version = 3;
        public FrontSource FrontSource = FrontSource.ShoulderCross;
        public ReferenceJoint PositionJoint = ReferenceJoint.SpineShoulder;
        public ReferenceJoint TiltUpperJoint = ReferenceJoint.SpineShoulder;
        public ReferenceJoint TiltLowerJoint = ReferenceJoint.SpineMid;
        public bool FollowReference = true;
    }

    /// <summary>
    /// Resolved reference frame in Kinect camera space: the position anchor and
    /// the rotation that levels the tilt line. Applied to the tracked skeleton
    /// and to the depth cloud so both stay in the same space.
    /// </summary>
    public struct ReferenceFrame
    {
        public bool Valid;
        public Vector3 Pivot;
        public Quaternion Rotation;
        public float TiltDeg;
    }

    public static class ReferenceFrames
    {
        /// <summary>
        /// Angle between the upper-minus-lower line and the vertical, in degrees.
        /// Zero means the line already points up.
        /// </summary>
        public static float TiltDeg(Vector3 upper, Vector3 lower)
        {
            Vector3 up = upper - lower;
            if (up.LengthSquared() < 1e-8f)
                return 0f;

            up = Vector3.Normalize(up);
            float dot = Math.Max(-1f, Math.Min(1f, up.Y));
            return (float)(Math.Acos(dot) * 180.0 / Math.PI);
        }

        /// <summary>
        /// Rotation that maps the lower-to-upper direction onto +Y. Callers
        /// hold their previous rotation when this returns false.
        /// </summary>
        public static bool TryRotation(Vector3 upper, Vector3 lower, out Quaternion rotation)
        {
            rotation = Quaternion.Identity;
            Vector3 up = upper - lower;
            if (up.LengthSquared() < 1e-8f)
                return false;

            up = Vector3.Normalize(up);
            Vector3 target = new Vector3(0f, 1f, 0f);
            float dot = Math.Max(-1f, Math.Min(1f, Vector3.Dot(up, target)));
            if (dot > 0.99995f)
                return true;

            Vector3 axis = Vector3.Cross(up, target);
            if (axis.LengthSquared() < 1e-10f)
            {
                // The line points straight down: any perpendicular axis works.
                rotation = Quaternion.CreateFromAxisAngle(new Vector3(1f, 0f, 0f), (float)Math.PI);
                return true;
            }

            axis = Vector3.Normalize(axis);
            rotation = Quaternion.CreateFromAxisAngle(axis, (float)Math.Acos(dot));
            return true;
        }

        public static bool TryResolve(ReferenceConfig config, MainJoints snapshot, out ReferenceFrame frame)
        {
            frame = new ReferenceFrame();
            if (config == null || snapshot == null)
                return false;

            Vector3 pivot;
            Vector3 upper;
            Vector3 lower;
            if (!ReferenceConfig.TryGet(snapshot, config.PositionJoint, out pivot) ||
                !ReferenceConfig.TryGet(snapshot, config.TiltUpperJoint, out upper) ||
                !ReferenceConfig.TryGet(snapshot, config.TiltLowerJoint, out lower))
            {
                return false;
            }

            Quaternion rotation;
            if (!TryRotation(upper, lower, out rotation))
                return false;

            frame.Valid = true;
            frame.Pivot = pivot;
            frame.Rotation = rotation;
            frame.TiltDeg = TiltDeg(upper, lower);
            return true;
        }
    }
}
