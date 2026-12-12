using System.Numerics;
using Microsoft.Kinect;

namespace robotics_control
{
    /// <summary>One joint exactly as the body frame reported it.</summary>
    public struct BodyJoint
    {
        /// <summary>Camera-space position in metres.</summary>
        public Vector3 Position;

        /// <summary>NotTracked, Inferred or Tracked, straight from the sensor.</summary>
        public TrackingState Tracking;

        /// <summary>True when the sensor reported a position for this joint.</summary>
        public bool Available
        {
            get { return Tracking != TrackingState.NotTracked; }
        }

        /// <summary>True when the sensor tracked the joint instead of inferring it.</summary>
        public bool Exact
        {
            get { return Tracking == TrackingState.Tracked; }
        }

        /// <summary>
        /// True when the sensor measured this joint. Only a measurement is
        /// evidence: an Inferred joint is the sensor's guess from the joints
        /// around it, and the sensor's own documentation warns that inferred
        /// joints carry higher noise and temporary spikes. It is therefore a hint
        /// for the estimate, never a position to solve a channel from.
        /// </summary>
        public bool Measured
        {
            get { return Tracking == TrackingState.Tracked; }
        }

        /// <summary>True when the sensor guessed this joint from its neighbours.</summary>
        public bool Inferred
        {
            get { return Tracking == TrackingState.Inferred; }
        }

        /// <summary>
        /// A joint with a known position. Used by the synthetic placeholder, which
        /// has no sensor state to report.
        /// </summary>
        public static BodyJoint Tracked(Vector3 position)
        {
            BodyJoint joint = new BodyJoint();
            joint.Position = position;
            joint.Tracking = TrackingState.Tracked;
            return joint;
        }
    }

    /// <summary>
    /// Every joint the Kinect body frame reports: one field per JointType, so the
    /// whole skeleton is visible in one place.
    ///
    /// This is the raw read, and nothing else. A joint the sensor drops keeps
    /// TrackingState.NotTracked and a zero position. No fallback is substituted,
    /// no joint is interpreted and no calibration happens here.
    ///
    /// 11_MainJoints.cs selects the joints this program actually uses and fills
    /// in the fallbacks. Stage 2 never reads this class.
    /// </summary>
    public sealed class BodySnapshot
    {
        // Spine and head.
        public BodyJoint SpineBase;
        public BodyJoint SpineMid;
        public BodyJoint Neck;
        public BodyJoint Head;

        // Left arm.
        public BodyJoint ShoulderL;
        public BodyJoint ElbowL;
        public BodyJoint WristL;
        public BodyJoint HandL;

        // Right arm.
        public BodyJoint ShoulderR;
        public BodyJoint ElbowR;
        public BodyJoint WristR;
        public BodyJoint HandR;

        // Left leg.
        public BodyJoint HipL;
        public BodyJoint KneeL;
        public BodyJoint AnkleL;
        public BodyJoint FootL;

        // Right leg.
        public BodyJoint HipR;
        public BodyJoint KneeR;
        public BodyJoint AnkleR;
        public BodyJoint FootR;

        // Chest and extremities.
        public BodyJoint SpineShoulder;
        public BodyJoint HandTipL;
        public BodyJoint ThumbL;
        public BodyJoint HandTipR;
        public BodyJoint ThumbR;

        // Wrist orientation. The right elbow module measures forearm twist from
        // the wrist joint's own orientation, exactly as the standalone right
        // elbow build did, so it has to travel with the frame. Driver joints do
        // not report an orientation; those stay invalid and the twist holds.
        public Quaternion WristLOrientation;
        public bool WristLOrientationValid;
        public Quaternion WristROrientation;
        public bool WristROrientationValid;

        // Elbow orientation. This is the forearm's own frame from the sensor and
        // is the elbow roll's second opinion: it stands in when the wrist
        // orientation drops, after being aligned to the wrist while both are
        // valid. Like every orientation, a missing one stays invalid.
        public Quaternion ElbowLOrientation;
        public bool ElbowLOrientationValid;
        public Quaternion ElbowROrientation;
        public bool ElbowROrientationValid;

        /// <summary>
        /// Distance from the sensor to the torso in metres, 0 when no torso joint
        /// was available. The body range is quoted at the sensor, and the chest is
        /// the part that stays put while the arms move, so it is the honest
        /// measure of how far away this operator is.
        /// </summary>
        public float Range;

        /// <summary>
        /// 1.0 across the band where the sensor is at its best, falling toward
        /// both ends of the 0.5-4.5 m body range: too close clips the body and
        /// too far fills the depth with noise. It widens or narrows the spike
        /// allowance; it never invents a joint.
        /// </summary>
        public float RangeQuality = 1f;

        /// <summary>
        /// True when any joint of this body touched a frame edge, so part of the
        /// skeleton sits outside the field of view and is being extrapolated.
        /// </summary>
        public bool Clipped;

        /// <summary>Reads all 25 joints of one body, in JointType order.</summary>
        public static BodySnapshot FromBody(Body body)
        {
            if (body == null)
                return null;

            BodySnapshot snapshot = new BodySnapshot();
            Joint joint;

            // Spine and head.
            joint = body.Joints[JointType.SpineBase];
            snapshot.SpineBase.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.SpineBase.Tracking = TrackingOf(joint, snapshot.SpineBase.Position);

            joint = body.Joints[JointType.SpineMid];
            snapshot.SpineMid.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.SpineMid.Tracking = TrackingOf(joint, snapshot.SpineMid.Position);

            joint = body.Joints[JointType.Neck];
            snapshot.Neck.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.Neck.Tracking = TrackingOf(joint, snapshot.Neck.Position);

            joint = body.Joints[JointType.Head];
            snapshot.Head.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.Head.Tracking = TrackingOf(joint, snapshot.Head.Position);

            // Left arm.
            joint = body.Joints[JointType.ShoulderLeft];
            snapshot.ShoulderL.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.ShoulderL.Tracking = TrackingOf(joint, snapshot.ShoulderL.Position);

            joint = body.Joints[JointType.ElbowLeft];
            snapshot.ElbowL.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.ElbowL.Tracking = TrackingOf(joint, snapshot.ElbowL.Position);

            joint = body.Joints[JointType.WristLeft];
            snapshot.WristL.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.WristL.Tracking = TrackingOf(joint, snapshot.WristL.Position);

            joint = body.Joints[JointType.HandLeft];
            snapshot.HandL.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.HandL.Tracking = TrackingOf(joint, snapshot.HandL.Position);

            // Right arm.
            joint = body.Joints[JointType.ShoulderRight];
            snapshot.ShoulderR.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.ShoulderR.Tracking = TrackingOf(joint, snapshot.ShoulderR.Position);

            joint = body.Joints[JointType.ElbowRight];
            snapshot.ElbowR.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.ElbowR.Tracking = TrackingOf(joint, snapshot.ElbowR.Position);

            joint = body.Joints[JointType.WristRight];
            snapshot.WristR.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.WristR.Tracking = TrackingOf(joint, snapshot.WristR.Position);

            joint = body.Joints[JointType.HandRight];
            snapshot.HandR.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.HandR.Tracking = TrackingOf(joint, snapshot.HandR.Position);

            // Left leg.
            joint = body.Joints[JointType.HipLeft];
            snapshot.HipL.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.HipL.Tracking = TrackingOf(joint, snapshot.HipL.Position);

            joint = body.Joints[JointType.KneeLeft];
            snapshot.KneeL.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.KneeL.Tracking = TrackingOf(joint, snapshot.KneeL.Position);

            joint = body.Joints[JointType.AnkleLeft];
            snapshot.AnkleL.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.AnkleL.Tracking = TrackingOf(joint, snapshot.AnkleL.Position);

            joint = body.Joints[JointType.FootLeft];
            snapshot.FootL.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.FootL.Tracking = TrackingOf(joint, snapshot.FootL.Position);

            // Right leg.
            joint = body.Joints[JointType.HipRight];
            snapshot.HipR.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.HipR.Tracking = TrackingOf(joint, snapshot.HipR.Position);

            joint = body.Joints[JointType.KneeRight];
            snapshot.KneeR.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.KneeR.Tracking = TrackingOf(joint, snapshot.KneeR.Position);

            joint = body.Joints[JointType.AnkleRight];
            snapshot.AnkleR.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.AnkleR.Tracking = TrackingOf(joint, snapshot.AnkleR.Position);

            joint = body.Joints[JointType.FootRight];
            snapshot.FootR.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.FootR.Tracking = TrackingOf(joint, snapshot.FootR.Position);

            // Chest and extremities.
            joint = body.Joints[JointType.SpineShoulder];
            snapshot.SpineShoulder.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.SpineShoulder.Tracking = TrackingOf(joint, snapshot.SpineShoulder.Position);

            joint = body.Joints[JointType.HandTipLeft];
            snapshot.HandTipL.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.HandTipL.Tracking = TrackingOf(joint, snapshot.HandTipL.Position);

            joint = body.Joints[JointType.ThumbLeft];
            snapshot.ThumbL.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.ThumbL.Tracking = TrackingOf(joint, snapshot.ThumbL.Position);

            joint = body.Joints[JointType.HandTipRight];
            snapshot.HandTipR.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.HandTipR.Tracking = TrackingOf(joint, snapshot.HandTipR.Position);

            joint = body.Joints[JointType.ThumbRight];
            snapshot.ThumbR.Position = new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
            snapshot.ThumbR.Tracking = TrackingOf(joint, snapshot.ThumbR.Position);

            ReadOrientation(body, JointType.WristLeft,
                            out snapshot.WristLOrientation,
                            out snapshot.WristLOrientationValid);
            ReadOrientation(body, JointType.WristRight,
                            out snapshot.WristROrientation,
                            out snapshot.WristROrientationValid);
            ReadOrientation(body, JointType.ElbowLeft,
                            out snapshot.ElbowLOrientation,
                            out snapshot.ElbowLOrientationValid);
            ReadOrientation(body, JointType.ElbowRight,
                            out snapshot.ElbowROrientation,
                            out snapshot.ElbowROrientationValid);

            // How far away this body is. The chest is preferred because it is
            // stable; the neck and head are the fallbacks when the chest is the
            // joint the sensor dropped.
            if (snapshot.SpineShoulder.Available)
                snapshot.Range = snapshot.SpineShoulder.Position.Z;
            else if (snapshot.Neck.Available)
                snapshot.Range = snapshot.Neck.Position.Z;
            else if (snapshot.Head.Available)
                snapshot.Range = snapshot.Head.Position.Z;
            else if (snapshot.SpineMid.Available)
                snapshot.Range = snapshot.SpineMid.Position.Z;

            snapshot.RangeQuality = RangeQualityOf(snapshot.Range);

            // A body at the edge of the frame is still a body: this is reported,
            // never used to discard a joint, because the arm that is out of frame
            // is the one the estimate can still place from the bones.
            snapshot.Clipped = body.ClippedEdges != FrameEdges.None;

            return snapshot;
        }

        /// <summary>
        /// One joint's orientation, normalised, or invalid when the sensor has no
        /// usable rotation for it. A driver joint (hand, thumb) reports none.
        /// </summary>
        private static void ReadOrientation(Body body, JointType type,
                                            out Quaternion orientation, out bool valid)
        {
            orientation = Quaternion.Identity;
            valid = false;

            if (body.JointOrientations == null)
                return;

            JointOrientation reported;
            if (!body.JointOrientations.TryGetValue(type, out reported))
                return;

            Microsoft.Kinect.Vector4 v = reported.Orientation;
            float lengthSquared = v.X * v.X + v.Y * v.Y + v.Z * v.Z + v.W * v.W;
            if (lengthSquared < 1e-8f)
                return;

            orientation = Quaternion.Normalize(new Quaternion(v.X, v.Y, v.Z, v.W));
            valid = true;
        }

        /// <summary>
        /// Quality of one range reading. The Kinect v2 body range is 0.5-4.5 m;
        /// it is at its best between about 1.0 and 3.2 m, and past the far end the
        /// joints are still emitted while they are no longer trustworthy.
        /// </summary>
        private static float RangeQualityOf(float range)
        {
            if (range <= 0f)
                return 1f;                       // unknown: never punish
            if (range < 0.6f)
                return 0.2f;
            if (range < 1.0f)
                return 0.2f + 0.8f * ((range - 0.6f) / 0.4f);
            if (range <= 3.2f)
                return 1f;
            if (range < 4.5f)
                return 1f - 0.75f * ((range - 3.2f) / 1.3f);
            return 0.1f;
        }

        /// <summary>
        /// The sensor state of one joint. A joint with a broken position is
        /// treated as missing so nothing downstream can divide by it.
        /// </summary>
        private static TrackingState TrackingOf(Joint joint, Vector3 position)
        {
            if (joint.TrackingState == TrackingState.NotTracked)
                return TrackingState.NotTracked;

            if (float.IsNaN(position.X) || float.IsInfinity(position.X) ||
                float.IsNaN(position.Y) || float.IsInfinity(position.Y) ||
                float.IsNaN(position.Z) || float.IsInfinity(position.Z))
                return TrackingState.NotTracked;

            return joint.TrackingState;
        }
    }
}
