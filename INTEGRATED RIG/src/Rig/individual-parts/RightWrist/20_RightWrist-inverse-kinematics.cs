// System: S5 Arm Geometry & IK - right wrist.
using System;
using System.Numerics;

namespace robotics_control
{
    /// <summary>How the hand presents itself to the sensor this frame.</summary>
    internal enum WristView
    {
        Unavailable = 0,
        Open = 1,
        EndOn = 2,
        EdgeOn = 3
    }

    /// <summary>
    /// Right wrist inverse kinematics, carried over from the standalone
    /// RIGHT WRIST build.
    ///
    /// The elbow-to-wrist line is the forearm. The wrist, hand tip and thumb
    /// define the palm frame. Pitch and yaw are the hand direction decomposed on
    /// that frame, relative to the pose that was calibrated. End-on and edge-on
    /// views need the hand and tip to agree before the angles update; a palm-side
    /// jump over 60 degrees is rejected as a thumb on the pinky side.
    ///
    /// Auto-zero: the first frame with a fully straight wrist (hand line aligned
    /// with the forearm) becomes the neutral, so the wrist pair runs as soon as
    /// the operator shows a straight hand. Calibrate re-zeroes on demand.
    /// </summary>
    internal sealed class RightWristModule
    {
        private const float Epsilon = 1e-9f;

        private bool _calibrated;
        private float _neutralPitch;
        private float _neutralYaw;
        private float _handLength;
        private Vector3 _lastForearm;
        private Vector3 _lastPalmSide;
        private Quaternion _lastWristOrientation;
        private string _lastStatus = "not solved";

        public bool IsCalibrated
        {
            get { return _calibrated; }
        }

        /// <summary>Why the last frame was solved or held, for the wrist command.</summary>
        public string LastStatus
        {
            get { return _lastStatus; }
        }

        public void ResetCalibration()
        {
            _calibrated = false;
            _neutralPitch = 0f;
            _neutralYaw = 0f;
            _handLength = 0f;
            _lastForearm = Vector3.Zero;
            _lastPalmSide = Vector3.Zero;
            _lastWristOrientation = default(Quaternion);
            _lastStatus = "reset";
        }

        /// <summary>
        /// Latches the current straight-hand pose as neutral. Returns false when
        /// the operator is not holding a pose this module can calibrate on.
        /// </summary>
        public bool Calibrate(MainJoints s)
        {
            Vector3 forearm, direction, side, normal;
            WristView view;
            if (s == null || !IsCalibrationPose(s) ||
                !TryGetWristFrame(s, out forearm, out direction, out side, out normal,
                                  out view, false))
            {
                _lastStatus = "auto-zero: straight hand + thumb needed";
                return false;
            }

            MeasureBend(forearm, direction, side, normal,
                        out _neutralPitch, out _neutralYaw);
            _handLength = Vector3.Distance(s.WristR, s.HandTipR);
            _lastForearm = forearm;
            _lastPalmSide = side;
            _lastWristOrientation = MeasuredOrientation(s);
            _calibrated = true;
            _lastStatus = "auto-zeroed";
            return true;
        }

        /// <summary>
        /// Writes channels 15 and 16. Both update together: the pair comes from
        /// one hand frame, and a refused frame holds both.
        /// </summary>
        public bool Solve(MainJoints s, float[] angles, bool[] solved)
        {
            if (s == null || angles == null || solved == null)
            {
                _lastStatus = "no frame";
                return false;
            }

            int pitchChannel = (int)ServoIndex.RWristPitch;
            int yawChannel = (int)ServoIndex.RWristYaw;

            // Auto-zero on the first straight-hand frame.
            if (!_calibrated)
            {
                if (!Calibrate(s))
                    return false;
            }

            Vector3 forearm, direction, side, normal;
            WristView view;
            if (!TryGetWristFrame(s, out forearm, out direction, out side, out normal,
                                  out view, false))
            {
                _lastStatus = !s.ThumbRValid ? "hold: right thumb missing" :
                    !s.WristRValid || !s.ElbowRValid ? "hold: forearm missing" :
                    "hold: hand direction, thumb geometry or view";
                return false;
            }

            if (!AcceptWristFrame(s, forearm, side, view))
            {
                _lastStatus = "hold: palm-side jump";
                return false;
            }

            float pitch, yaw;
            MeasureBend(forearm, direction, side, normal, out pitch, out yaw);

            angles[pitchChannel] = pitch - _neutralPitch;
            angles[yawChannel] = yaw - _neutralYaw;
            solved[pitchChannel] = true;
            solved[yawChannel] = true;
            _lastStatus = "solved";
            return true;
        }

        /// <summary>True when the hand is straight enough to be a neutral pose.</summary>
        public static bool IsCalibrationPose(MainJoints s)
        {
            if (s == null ||
                !s.ElbowRValid || !s.WristRValid || !s.HandRValid ||
                !s.HandTipRValid || !s.ThumbRValid)
                return false;

            Vector3 forearm, direction, side, normal;
            WristView view;
            return TryGetWristFrame(s, out forearm, out direction, out side, out normal,
                                    out view, true) &&
                   Vector3.Dot(forearm, direction) >= 0.97f;
        }

        /// <summary>
        /// The palm frame for this body. Returns false when the wrist, thumb or
        /// hand data is not reliable enough to name a direction.
        /// </summary>
        private static bool TryGetWristFrame(MainJoints s,
                                             out Vector3 forearm, out Vector3 direction,
                                             out Vector3 side, out Vector3 normal,
                                             out WristView view, bool requireTip)
        {
            forearm = direction = side = normal = Vector3.Zero;
            view = WristView.Unavailable;

            if (!s.ElbowRValid || !s.WristRValid || !s.ThumbRValid ||
                !Finite(s.ElbowR) || !Finite(s.WristR) || !Finite(s.ThumbR))
                return false;

            forearm = s.WristR - s.ElbowR;
            float forearmLength = forearm.Length();
            if (forearmLength < 0.10f)
                return false;
            forearm /= forearmLength;

            Vector3 tip = s.HandTipR - s.WristR;
            float tipLength = tip.Length();
            Vector3 hand = s.HandR - s.WristR;
            float handLength = hand.Length();
            bool hasHand = s.HandRValid && handLength >= 0.01f && handLength <= 0.22f;
            bool hasTip = s.HandTipRValid && tipLength >= 0.03f && tipLength <= 0.30f;
            float agreement = hasTip && hasHand
                ? Vector3.Dot(tip / tipLength, hand / handLength)
                : -1f;
            if (hasTip && hasHand && agreement < 0.85f)
                hasTip = false;
            if (!hasTip && (requireTip || !hasHand))
                return false;

            direction = hasTip ? tip / tipLength : hand / handLength;

            Vector3 thumb = s.ThumbR - s.WristR;
            if (thumb.LengthSquared() > 0.22f * 0.22f)
                return false;
            side = thumb - direction * Vector3.Dot(thumb, direction);
            if (side.LengthSquared() < 0.015f * 0.015f)
                return false;
            side = Vector3.Normalize(side);

            if (s.WristR.LengthSquared() < 1e-6f)
                return false;
            Vector3 viewRay = Vector3.Normalize(s.WristR);
            Vector3 viewDirection = hasHand ? hand / handLength : direction;
            Vector3 palmNormal = Vector3.Cross(viewDirection, thumb);
            float palmNormalLength = palmNormal.Length();
            if (Math.Abs(Vector3.Dot(viewDirection, viewRay)) >= 0.90f)
                view = WristView.EndOn;
            else if (palmNormalLength < 0.015f ||
                     Math.Abs(Vector3.Dot(palmNormal, viewRay)) <= 0.30f * palmNormalLength)
                view = WristView.EdgeOn;
            else
                view = WristView.Open;

            // Foreshortened or edge-on hands need both direction estimates.
            if (view != WristView.Open && agreement < 0.94f)
                return false;

            float alignment = Vector3.Dot(direction, forearm);
            if (alignment <= -0.95f)
                return false;
            Vector3 cross = Vector3.Cross(direction, forearm);
            Quaternion alignToForearm =
                Quaternion.Normalize(new Quaternion(cross, 1f + alignment));
            side = Vector3.Transform(side, alignToForearm);
            normal = Vector3.Normalize(Vector3.Cross(forearm, side));
            return Finite(forearm) && Finite(direction) && Finite(side) && Finite(normal);
        }

        private static bool Finite(Vector3 point)
        {
            return ServoOutputGuard.Finite(point.X) &&
                   ServoOutputGuard.Finite(point.Y) &&
                   ServoOutputGuard.Finite(point.Z);
        }

        /// <summary>
        /// Rejects a palm-side jump over 60 degrees, which is the thumb flipping
        /// to the pinky side. Holds the previous reference until it returns.
        /// </summary>
        private static Quaternion MeasuredOrientation(MainJoints s)
        {
            Quaternion q = s.WristROrientation;
            float length = q.LengthSquared();
            return s.WristROrientationValid && ServoOutputGuard.Finite(length) &&
                length > Epsilon ? Quaternion.Normalize(q) : default(Quaternion);
        }

        private bool AcceptWristFrame(MainJoints s, Vector3 forearm, Vector3 side, WristView view)
        {
            float alignment = Vector3.Dot(_lastForearm, forearm);
            if (alignment <= -0.95f)
                return false;

            Quaternion rotation =
                Quaternion.Normalize(new Quaternion(Vector3.Cross(_lastForearm, forearm),
                                                   1f + alignment));
            Vector3 expectedSide = Vector3.Transform(_lastPalmSide, rotation);
            Quaternion orientation = MeasuredOrientation(s);
            if (Vector3.Dot(expectedSide, side) < 0.5f)
            {
                // A visible hand may have genuinely rolled during a dropout.
                // Accept the new side only if the wrist orientation independently
                // predicts both its direction and the current forearm axis.
                if (view != WristView.Open || !s.HandTipRValid || !s.HandRValid ||
                    orientation.LengthSquared() < 0.5f || _lastWristOrientation.LengthSquared() < 0.5f)
                    return false;
                Quaternion change = orientation * Quaternion.Conjugate(_lastWristOrientation);
                if (Vector3.Dot(Vector3.Transform(_lastPalmSide, change), side) < 0.94f ||
                    Vector3.Dot(Vector3.Transform(_lastForearm, change), forearm) < 0.94f)
                    return false;
            }

            _lastForearm = forearm;
            _lastPalmSide = side;
            _lastWristOrientation = orientation;
            return true;
        }

        private static void MeasureBend(Vector3 forearm, Vector3 direction, Vector3 side,
                                        Vector3 normal, out float pitch, out float yaw)
        {
            float forward = Vector3.Dot(direction, forearm);
            float sideways = Vector3.Dot(direction, side);
            float raised = Vector3.Dot(direction, normal);
            pitch = (float)(Math.Atan2(raised,
                Math.Sqrt(forward * forward + sideways * sideways)) * (180.0 / Math.PI));
            yaw = (float)(Math.Atan2(sideways, forward) * (180.0 / Math.PI));
        }
    }
}
