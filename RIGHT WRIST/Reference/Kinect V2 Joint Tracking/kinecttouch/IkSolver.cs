using System;
using System.Numerics;
using Microsoft.Kinect;

namespace head_control
{
    public enum WristView { Unavailable, Open, EndOn, EdgeOn }

    /// <summary>Validated 3D positions of the joints used by the IK chains.</summary>
    public sealed class BodySnapshot
    {
        public Vector3 ElbowR;
        public Vector3 WristR;
        public Vector3 HandR;
        public Vector3 HandTipR;
        public Vector3 ThumbR;

        // Per-joint validity. A missing joint must never invalidate the whole body.
        public bool ElbowRValid;
        public bool WristRValid;
        public bool HandRValid;
        public bool WristRTracked;
        public bool HandRTracked;
        public bool HandTipRTracked;
        public bool ThumbRTracked;

        /// <summary>True when every joint needed for a stable T-pose calibration is tracked exactly.</summary>
        public bool CalibrationReady;

        public bool TryGetWristFrame(out Vector3 forearm, out Vector3 direction,
                                     out Vector3 side, out Vector3 normal, out WristView view, bool requireTip = false)
        {
            forearm = direction = side = normal = Vector3.Zero;
            view = WristView.Unavailable;
            if (!ElbowRValid || !WristRTracked || !ThumbRTracked) return false;

            forearm = WristR - ElbowR;
            float forearmLength = forearm.Length();
            if (forearmLength < 0.10f) return false;
            forearm /= forearmLength;

            Vector3 tip = HandTipR - WristR;
            float tipLength = tip.Length();
            Vector3 hand = HandR - WristR;
            float handLength = hand.Length();
            bool hasHand = HandRTracked && handLength >= 0.01f && handLength <= 0.22f;
            bool hasTip = HandTipRTracked && tipLength >= 0.03f && tipLength <= 0.30f;
            float agreement = hasTip && hasHand ? Vector3.Dot(tip / tipLength, hand / handLength) : -1f;
            if (hasTip && hasHand && agreement < 0.85f) hasTip = false;
            if (!hasTip && (requireTip || !hasHand)) return false;
            direction = hasTip ? tip / tipLength : hand / handLength;
            // The thumb supplies the sideways axis of the palm.
            Vector3 thumb = ThumbR - WristR;
            if (thumb.LengthSquared() > 0.22f * 0.22f) return false;
            side = thumb - direction * Vector3.Dot(thumb, direction);
            if (side.LengthSquared() < 0.015f * 0.015f) return false;
            side = Vector3.Normalize(side);

            // Compare the hand and palm plane with the viewing ray, including
            // when the wrist sits off to one side of the image.
            if (WristR.LengthSquared() < 1e-6f) return false;
            Vector3 viewRay = Vector3.Normalize(WristR);
            Vector3 viewDirection = hasHand ? hand / handLength : direction;
            Vector3 palmNormal = Vector3.Cross(viewDirection, thumb);
            float palmNormalLength = palmNormal.Length();
            if (Math.Abs(Vector3.Dot(viewDirection, viewRay)) >= 0.90f)
                view = WristView.EndOn;
            else if (palmNormalLength < 0.015f || Math.Abs(Vector3.Dot(palmNormal, viewRay)) <= 0.30f * palmNormalLength)
                view = WristView.EdgeOn;
            else
                view = WristView.Open;

            // Foreshortened or edge-on hands need both tracked direction estimates.
            // Returning false lets the caller hold the previous servo commands.
            if (view != WristView.Open && agreement < 0.94f) return false;
            // Remove the wrist bend from the palm axis using the shortest rotation
            // from the hand direction back to the forearm.
            float alignment = Vector3.Dot(direction, forearm);
            if (alignment <= -0.95f) return false;
            Vector3 cross = Vector3.Cross(direction, forearm);
            Quaternion alignToForearm = Quaternion.Normalize(new Quaternion(cross, 1f + alignment));
            side = Vector3.Transform(side, alignToForearm);
            normal = Vector3.Normalize(Vector3.Cross(forearm, side));
            return true;
        }

        public bool IsCalibrationPose()
        {
            Vector3 forearm, direction, side, normal;
            return CalibrationReady && TryGetWristFrame(out forearm, out direction, out side, out normal, out _, requireTip: true) &&
                   Vector3.Dot(forearm, direction) >= 0.97f;
        }
        public static BodySnapshot FromBody(Body body)
        {
            if (body == null)
                return null;
            BodySnapshot s = new BodySnapshot();
            bool elbow, wrist, hand;
            s.ElbowRValid = TryGetJoint(body, JointType.ElbowRight, out s.ElbowR, out elbow);
            s.WristRValid = TryGetJoint(body, JointType.WristRight, out s.WristR, out wrist);
            s.HandRValid = TryGetJoint(body, JointType.HandRight, out s.HandR, out hand);
            s.WristRTracked = s.WristRValid && wrist;
            s.HandRTracked = s.HandRValid && hand;
            bool tip, thumb;
            s.HandTipRTracked = TryGetJoint(body, JointType.HandTipRight, out s.HandTipR, out tip) && tip;
            s.ThumbRTracked = TryGetJoint(body, JointType.ThumbRight, out s.ThumbR, out thumb) && thumb;
            s.CalibrationReady = s.ElbowRValid && elbow && s.WristRTracked && s.HandTipRTracked && s.ThumbRTracked;
            return s.ElbowRValid ? s : null;
        }

        private static bool TryGetJoint(Body body, JointType type, out Vector3 value, out bool exactlyTracked)
        {
            Joint joint = body.Joints[type];
            exactlyTracked = joint.TrackingState == TrackingState.Tracked;
            if (joint.TrackingState == TrackingState.NotTracked)
            {
                value = Vector3.Zero;
                return false;
            }

            value = ToVector(joint);
            return IsFinite(value);
        }

        private static Vector3 ToVector(Joint joint)
        {
            return new Vector3(joint.Position.X, joint.Position.Y, joint.Position.Z);
        }

        private static bool IsFinite(Vector3 v)
        {
            return !float.IsNaN(v.X) && !float.IsInfinity(v.X) &&
                   !float.IsNaN(v.Y) && !float.IsInfinity(v.Y) &&
                   !float.IsNaN(v.Z) && !float.IsInfinity(v.Z);
        }

        /// <summary>
        /// Exponential blend of two poses, used for optional PC-side smoothing.
        /// t = 0 keeps the old pose, t = 1 jumps to the new pose.
        /// </summary>
        public static BodySnapshot Lerp(BodySnapshot from, BodySnapshot to, float t)
        {
            if (to == null)
                return from;
            if (from == null)
                return to;

            BodySnapshot s = new BodySnapshot();
            s.ElbowR = Blend(from.ElbowR, from.ElbowRValid, to.ElbowR, to.ElbowRValid, t);
            s.WristR = Blend(from.WristR, from.WristRTracked, to.WristR, to.WristRValid, t);
            s.HandR = Blend(from.HandR, from.HandRTracked, to.HandR, to.HandRValid, t);

            s.ElbowRValid = to.ElbowRValid;
            s.WristRValid = to.WristRValid;
            s.HandRValid = to.HandRValid;
            s.WristRTracked = to.WristRTracked;
            s.HandRTracked = to.HandRTracked;
            s.HandTipRTracked = to.HandTipRTracked;
            s.ThumbRTracked = to.ThumbRTracked;
            s.HandTipR = Blend(from.HandTipR, from.HandTipRTracked, to.HandTipR, to.HandTipRTracked, t);
            s.ThumbR = Blend(from.ThumbR, from.ThumbRTracked, to.ThumbR, to.ThumbRTracked, t);
            s.CalibrationReady = to.CalibrationReady;
            return s;
        }

        private static Vector3 Blend(Vector3 from, bool fromValid, Vector3 to, bool toValid, float t)
        {
            if (!toValid)
                return from;
            if (!fromValid)
                return to;
            return Vector3.Lerp(from, to, t);
        }

        public Vector3[] ToArray()
        {
            return new Vector3[]
            {
                ElbowR, WristR, HandR, HandTipR, ThumbR
            };
        }

        public bool[] ToValidityArray()
        {
            return new bool[]
            {
                ElbowRValid, WristRValid, HandRValid, HandTipRTracked, ThumbRTracked
            };
        }
    }

    public sealed class IkResult
    {
        public float[] Angles;
        public bool ReachOk;
    }

    /// <summary>Solves wrist bend relative to the forearm and the tracked palm axes.</summary>
    public sealed class IkSolver
    {
        private bool _calibrated;
        private float _neutralPitch;
        private float _neutralYaw;
        private float _handLength;
        private Vector3 _lastForearm;
        private Vector3 _lastPalmSide;

        public bool IsCalibrated { get { return _calibrated; } }

        public void Calibrate(BodySnapshot snapshot)
        {
            if (snapshot != null && snapshot.IsCalibrationPose())
                TrySetNeutral(snapshot);
        }

        public bool TrySetNeutral(BodySnapshot snapshot)
        {
            Vector3 forearm, direction, side, normal;
            if (snapshot == null || !snapshot.CalibrationReady ||
                !snapshot.TryGetWristFrame(out forearm, out direction, out side, out normal, out _, requireTip: true))
                return false;

            MeasureBend(forearm, direction, side, normal, out _neutralPitch, out _neutralYaw);
            _handLength = Vector3.Distance(snapshot.WristR, snapshot.HandTipR);
            _lastForearm = forearm;
            _lastPalmSide = side;
            _calibrated = true;
            return true;
        }

        public bool AcceptWristFrame(BodySnapshot raw, out bool palmSideJump)
        {
            palmSideJump = false;
            if (!_calibrated || !raw.TryGetWristFrame(out Vector3 forearm, out _, out Vector3 side, out _, out _))
                return false;

            // Compare the palm axes in the same forearm frame so moving the
            // entire arm does not count as a sudden twist about the forearm.
            float alignment = Vector3.Dot(_lastForearm, forearm);
            if (alignment <= -0.95f) return false;
            var rotation = Quaternion.Normalize(new Quaternion(Vector3.Cross(_lastForearm, forearm), 1f + alignment));
            Vector3 expectedSide = Vector3.Transform(_lastPalmSide, rotation);

            // A jump over 60 degrees from the last reliable frame can be a
            // thumb estimate on the pinky side. Keep the old reference until
            // the tracker returns to it or the operator recalibrates.
            palmSideJump = Vector3.Dot(expectedSide, side) < 0.5f;
            if (palmSideJump) return false;

            _lastForearm = forearm;
            _lastPalmSide = side;
            return true;
        }

        public IkResult Solve(BodySnapshot current, float[] previous, out bool reachOk)
        {
            IkResult result = new IkResult();
            result.Angles = previous != null ? (float[])previous.Clone() : NeutralAngles();
            Vector3 forearm, direction, side, normal;
            reachOk = false;
            if (!_calibrated || current == null ||
                !current.TryGetWristFrame(out forearm, out direction, out side, out normal, out _))
                return result;

            float pitch, yaw;
            MeasureBend(forearm, direction, side, normal, out pitch, out yaw);
            SetWristAngle(result.Angles, ServoIndex.RWristPitch, pitch - _neutralPitch);
            SetWristAngle(result.Angles, ServoIndex.RWristYaw, yaw - _neutralYaw);
            result.ReachOk = reachOk = true;
            return result;
        }

        public static float[] NeutralAngles()
        {
            float[] angles = new float[RobotConfig.ServoCount];
            for (int i = 0; i < angles.Length; i++)
                angles[i] = RobotConfig.Servos[i].Neutral;
            return angles;
        }

        public Vector3[] ForwardKinematics(float[] angles, BodySnapshot current)
        {
            Vector3 forearm, direction, side, normal;
            if (!_calibrated || angles == null || current == null ||
                !current.TryGetWristFrame(out forearm, out direction, out side, out normal, out _))
                return null;

            float pitch = (ReadWristAngle(angles, ServoIndex.RWristPitch) + _neutralPitch) * (float)(Math.PI / 180.0);
            float yaw = (ReadWristAngle(angles, ServoIndex.RWristYaw) + _neutralYaw) * (float)(Math.PI / 180.0);
            Vector3 horizontal = forearm * (float)Math.Cos(yaw) + side * (float)Math.Sin(yaw);
            Vector3 solvedDirection = horizontal * (float)Math.Cos(pitch) + normal * (float)Math.Sin(pitch);
            return new Vector3[] { current.ElbowR, current.WristR, current.WristR + solvedDirection * _handLength };
        }

        private static void MeasureBend(Vector3 forearm, Vector3 direction, Vector3 side, Vector3 normal,
                                        out float pitch, out float yaw)
        {
            float forward = Vector3.Dot(direction, forearm);
            float sideways = Vector3.Dot(direction, side);
            float raised = Vector3.Dot(direction, normal);
            pitch = (float)(Math.Atan2(raised, Math.Sqrt(forward * forward + sideways * sideways)) * 180.0 / Math.PI);
            yaw = (float)(Math.Atan2(sideways, forward) * 180.0 / Math.PI);
        }

        private static float ReadWristAngle(float[] angles, ServoIndex index)
        {
            ServoConfig config = RobotConfig.Servos[(int)index];
            return (angles[(int)index] - config.Neutral) * (config.Invert ? -1f : 1f);
        }

        private static void SetWristAngle(float[] angles, ServoIndex index, float bend)
        {
            ServoConfig config = RobotConfig.Servos[(int)index];
            float angle = config.Neutral + (config.Invert ? -bend : bend);
            float offset = config.TposeAngle - config.Neutral + config.ZeroOffset;
            float min = RobotConfig.UseServoLimits ? config.Min - offset : RobotConfig.ReleasedMin;
            float max = RobotConfig.UseServoLimits ? config.Max - offset : RobotConfig.ReleasedMax;
            angles[(int)index] = Math.Max(min, Math.Min(max, angle));
        }
    }
}
