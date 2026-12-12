// System: S5 Arm Geometry & IK - whole neck.
using System;
using System.Numerics;

namespace robotics_control
{
    /// <summary>
    /// Whole-neck inverse kinematics, carried over from the standalone WHOLE NECK
    /// build (Form1.cs) and its Arduino sketch (KINECT-ARDU1.ino).
    ///
    /// The face quaternion is made neutral-relative, reduced to yaw / pitch /
    /// roll, guarded against a lost-and-reacquired face, filtered, then split
    /// across the two stages and mixed into the five rod channels.
    ///
    /// The split and mix are the sketch's, not the Python oracle's:
    ///   lower pitch = total * 0.30, upper = remainder, overflow both ways
    ///   lower roll  = total * 0.60, upper = remainder, overflow both ways
    ///   lower1 = C - lowerPitch - lowerRoll
    ///   lower2 = C + lowerPitch - lowerRoll
    ///   upper1 = C - upperPitch + upperRoll
    ///   upper2 = C + upperPitch + upperRoll
    /// The channel value is the target minus the 90 degree centre.
    /// </summary>
    internal sealed class NeckModule
    {
        private const float Centre = 90f;

        private bool _needNeutral = true;
        private Quaternion _neutral = Quaternion.Identity;

        // Guard state: the last good angles and the run of rejected frames.
        private bool _hasGood;
        private float _gYaw;
        private float _gPitch;
        private float _gRoll;
        private int _badFrames;

        // Adaptive-filter state.
        private bool _hasFiltered;
        private float _fYaw;
        private float _fPitch;
        private float _fRoll;

        private float _yaw;
        private float _pitch;
        private float _roll;
        private float[] _channels = new float[5];

        public bool IsCalibrated
        {
            get { return !_needNeutral; }
        }

        public float[] Channels
        {
            get { return (float[])_channels.Clone(); }
        }

        public float[] HeadAngles
        {
            get { return new float[] { _yaw, _pitch, _roll }; }
        }

        /// <summary>Re-zeroes on the current face frame, or on the next valid one.</summary>
        public bool Calibrate(MainJoints s)
        {
            _hasGood = false;
            _hasFiltered = false;
            _badFrames = 0;

            if (s != null && s.FaceOrientationValid)
            {
                Vector4 q = s.FaceQuaternion;
                Quaternion face = new Quaternion(q.X, q.Y, q.Z, q.W);
                if (face.LengthSquared() >= 0.25f)
                {
                    _neutral = Quaternion.Normalize(face);
                    _needNeutral = false;
                    return true;
                }
            }

            _needNeutral = true;
            return false;
        }

        public void ResetCalibration()
        {
            _needNeutral = true;
            _neutral = Quaternion.Identity;
            _hasGood = false;
            _hasFiltered = false;
            _badFrames = 0;
            _yaw = _pitch = _roll = 0f;
            _channels = new float[5];
        }

        /// <summary>
        /// Writes channels 0-4. A missing face holds all five; a rejected jump
        /// also holds, exactly as the standalone build does.
        /// </summary>
        public bool Solve(MainJoints s, float[] angles, bool[] solved)
        {
            if (s == null || angles == null || solved == null ||
                !s.FaceOrientationValid)
                return false;

            Vector4 reported = s.FaceQuaternion;
            Quaternion face = new Quaternion(reported.X, reported.Y, reported.Z, reported.W);
            if (face.LengthSquared() < 0.25f)
                return false;
            face = Quaternion.Normalize(face);

            if (_needNeutral)
            {
                _neutral = face;
                _needNeutral = false;
            }

            Quaternion relative = Quaternion.Normalize(
                Quaternion.Multiply(Quaternion.Inverse(_neutral), face));
            if (relative.W < 0f)
                relative = new Quaternion(-relative.X, -relative.Y, -relative.Z, -relative.W);

            double w = relative.W;
            double x = relative.X;
            double y = relative.Y;
            double z = relative.Z;

            double pitch = Math.Atan2(
                2.0 * ((y * z) + (w * x)),
                (w * w) - (x * x) - (y * y) + (z * z)) * 180.0 / Math.PI;
            double yaw = Math.Asin(ClampDouble(
                2.0 * ((w * y) - (x * z)), -1.0, 1.0)) * 180.0 / Math.PI;
            double roll = Math.Atan2(
                2.0 * ((x * y) + (w * z)),
                (w * w) - (x * x) + (y * y) - (z * z)) * 180.0 / Math.PI;

            pitch = -pitch;

            // ---- guard: do not follow broken data -------------------------
            float pitchTrust = MathParameters.NeckPitchTrustDeg;
            float maxJump = MathParameters.NeckMaxJumpDeg;
            int badFrameLimit = (int)Math.Round((double)MathParameters.NeckBadFrameLimit);

            if (!_hasGood)
            {
                _gYaw = (float)yaw;
                _gPitch = (float)pitch;
                _gRoll = (float)roll;
                _hasGood = true;
                _badFrames = 0;
            }
            else if (Math.Abs(pitch) > pitchTrust)
            {
                // Head too far down: follow the pitch only, hold yaw and roll.
                _gPitch = (float)ClampDouble(pitch, -pitchTrust, pitchTrust);
            }
            else
            {
                bool jump = Math.Abs(yaw - _gYaw) > maxJump ||
                            Math.Abs(pitch - _gPitch) > maxJump ||
                            Math.Abs(roll - _gRoll) > maxJump;

                if (jump && _badFrames < badFrameLimit)
                {
                    _badFrames++;
                }
                else
                {
                    _gYaw = (float)yaw;
                    _gPitch = (float)pitch;
                    _gRoll = (float)roll;
                    _badFrames = 0;
                }
            }

            yaw = _gYaw;
            pitch = _gPitch;
            roll = _gRoll;

            yaw = ClampDouble(yaw, -MathParameters.NeckHeadYawRangeDeg,
                                    MathParameters.NeckHeadYawRangeDeg);
            pitch = ClampDouble(pitch, -MathParameters.NeckHeadPitchRangeDeg,
                                        MathParameters.NeckHeadPitchRangeDeg);
            roll = ClampDouble(roll, -MathParameters.NeckHeadRollRangeDeg,
                                      MathParameters.NeckHeadRollRangeDeg);

            // Smooth before the mix, exactly as the standalone app did.
            if (!_hasFiltered)
            {
                _fYaw = (float)yaw;
                _fPitch = (float)pitch;
                _fRoll = (float)roll;
                _hasFiltered = true;
            }
            else
            {
                _fYaw = AdaptiveFilter(_fYaw, (float)yaw);
                _fPitch = AdaptiveFilter(_fPitch, (float)pitch);
                _fRoll = AdaptiveFilter(_fRoll, (float)roll);
            }

            _yaw = (float)ClampDouble(_fYaw, -MathParameters.NeckHeadYawRangeDeg,
                                             MathParameters.NeckHeadYawRangeDeg);
            _pitch = (float)ClampDouble(_fPitch, -MathParameters.NeckHeadPitchRangeDeg,
                                               MathParameters.NeckHeadPitchRangeDeg);
            _roll = (float)ClampDouble(_fRoll, -MathParameters.NeckHeadRollRangeDeg,
                                              MathParameters.NeckHeadRollRangeDeg);

            AimHead(_yaw, _pitch, _roll, _channels);

            int first = (int)ServoIndex.NeckYaw;
            for (int i = 0; i < 5; i++)
            {
                angles[first + i] = _channels[i];
                solved[first + i] = true;
            }
            return true;
        }

        // ------------------------------------------------------------------
        // The sketch: head angles -> stage offsets -> five servo targets.
        // ------------------------------------------------------------------

        private static void AimHead(float headYaw, float headPitch, float headRoll,
                                    float[] channels)
        {
            float yaw = headYaw * MathParameters.NeckYawGainValue;
            float pitchTotal = headPitch * MathParameters.NeckPitchGainValue;
            float rollTotal = headRoll * MathParameters.NeckRollGainValue;

            float lowerPitch, upperPitch, lowerRoll, upperRoll;
            SplitWithOverflow(pitchTotal, MathParameters.NeckLowerPitchShare,
                              MathParameters.NeckLowerPitchLimitDeg,
                              MathParameters.NeckUpperPitchLimitDeg,
                              out lowerPitch, out upperPitch);
            SplitWithOverflow(rollTotal, MathParameters.NeckLowerRollShare,
                              MathParameters.NeckLowerRollLimitDeg,
                              MathParameters.NeckUpperRollLimitDeg,
                              out lowerRoll, out upperRoll);

            AimStages(yaw, lowerPitch, lowerRoll, upperPitch, upperRoll, channels);
        }

        private static void AimStages(float yaw, float lowerPitch, float lowerRoll,
                                      float upperPitch, float upperRoll, float[] channels)
        {
            float maxYaw = MathParameters.NeckYawLimitDeg;
            yaw = ClampFloat(yaw, -maxYaw, maxYaw);

            yaw *= MathParameters.NeckYawDirectionSign;
            lowerPitch *= MathParameters.NeckPitchDirectionSign;
            upperPitch *= MathParameters.NeckPitchDirectionSign;
            lowerRoll *= MathParameters.NeckRollDirectionSign;
            upperRoll *= MathParameters.NeckRollDirectionSign;

            float[] target = new float[5];
            target[0] = Centre + yaw;
            target[1] = Centre - lowerPitch - lowerRoll;
            target[2] = Centre + lowerPitch - lowerRoll;
            target[3] = Centre - upperPitch + upperRoll;
            target[4] = Centre + upperPitch + upperRoll;

            for (int i = 0; i < 5; i++)
            {
                target[i] = ClampFloat(target[i], 0f, 180f);
                channels[i] = target[i] - Centre;
            }
        }

        /// <summary>
        /// Share first, then hand overflow to the other stage in both directions.
        /// This is the sketch's own split; it is not the upper-first split the
        /// Python oracle uses.
        /// </summary>
        private static void SplitWithOverflow(float total, float lowerShare,
                                              float limLower, float limUpper,
                                              out float lower, out float upper)
        {
            lower = total * lowerShare;
            upper = total - lower;

            if (lower > limLower) { upper += lower - limLower; lower = limLower; }
            if (lower < -limLower) { upper += lower + limLower; lower = -limLower; }

            if (upper > limUpper) { lower += upper - limUpper; upper = limUpper; }
            if (upper < -limUpper) { lower += upper + limUpper; upper = -limUpper; }

            lower = ClampFloat(lower, -limLower, limLower);
            upper = ClampFloat(upper, -limUpper, limUpper);
        }

        /// <summary>Small noise is smoothed hard; fast movement passes through.</summary>
        private static float AdaptiveFilter(float previous, float next)
        {
            float delta = Math.Abs(next - previous);
            if (delta < MathParameters.NeckDeadbandDeg)
                return previous;

            float t = ClampFloat(delta / MathParameters.NeckFilterFastDeg, 0f, 1f);
            float alpha = MathParameters.NeckFilterAlphaStill +
                          (MathParameters.NeckFilterAlphaFast -
                           MathParameters.NeckFilterAlphaStill) * t;
            return alpha * next + (1f - alpha) * previous;
        }

        private static float ClampFloat(float value, float min, float max)
        {
            if (value < min) return min;
            if (value > max) return max;
            return value;
        }

        private static double ClampDouble(double value, double min, double max)
        {
            if (value < min) return min;
            if (value > max) return max;
            return value;
        }
    }
}
