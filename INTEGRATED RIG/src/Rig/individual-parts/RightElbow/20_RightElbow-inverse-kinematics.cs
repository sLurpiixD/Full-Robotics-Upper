// System: S5 Arm Geometry & IK - right elbow.
using System;
using System.Numerics;

namespace robotics_control
{
    /// <summary>
    /// Right elbow inverse kinematics, carried over from the standalone
    /// RIGHT ELBOW build.
    ///
    ///   E15 / elbow pitch : acos( upper . fore ), 0 = straight, 180 = folded.
    ///   E07 / elbow roll  : forearm twist from the right wrist's own joint
    ///                       orientation, measured against a world axis projected
    ///                       onto the plane perpendicular to the forearm.
    ///
    /// The standalone build uses the wrist orientation rather than the thumb
    /// (the thumb was too noisy for this side), latches its first valid frame as
    /// the roll neutral, then filters at 0.40 with a 1.5 degree deadband. Every
    /// constant below is the standalone file's value.
    /// </summary>
    internal sealed class RightElbowModule
    {
        private const float Epsilon = 1e-9f;
        private const float ElbowSmoothing = 0.75f;
        private const float ForearmWristFiltering = 0.75f;
        private const float ForearmRotationSmoothing = 0.40f;
        private const float ForearmRotationDeadbandDeg = 1.5f;

        private bool _bendInitialized;
        private float _bendDeg;

        private float _rollDeg;
        private bool _hasNeutral;
        private float _neutralTwistDeg;

        private Vector3 _prevWristRefPerp;
        private Vector3 _worldRollRef;
        private Vector3 _forearmDirFiltered;

        /// <summary>
        /// Re-zeroes the twist on the pose being held. The measured neutral is
        /// latched on the next valid frame; the filters are cleared so the first
        /// frame of the new reference reports zero instead of carrying the old
        /// filtered angle across the calibration.
        /// </summary>
        public void Calibrate()
        {
            _hasNeutral = false;
            _rollDeg = 0f;
            _prevWristRefPerp = Vector3.Zero;
            _worldRollRef = Vector3.Zero;
            _forearmDirFiltered = Vector3.Zero;
        }

        public void ResetCalibration()
        {
            _hasNeutral = false;
            _neutralTwistDeg = 0f;
            _rollDeg = 0f;
            _prevWristRefPerp = Vector3.Zero;
            _worldRollRef = Vector3.Zero;
            _forearmDirFiltered = Vector3.Zero;
        }

        /// <summary>
        /// Writes channels 11 and 12. Pitch needs shoulder + elbow + wrist; roll
        /// additionally needs a valid wrist orientation.
        /// </summary>
        public bool Solve(MainJoints s, float[] angles, bool[] solved)
        {
            if (s == null || angles == null || solved == null)
                return false;

            int pitchChannel = (int)ServoIndex.RElbowPitch;
            int rollChannel = (int)ServoIndex.RElbowRoll;

            if (!s.ShoulderRValid || !s.ElbowRValid || !s.WristRValid)
                return false;

            Vector3 shoulder = s.ShoulderR;
            Vector3 elbow = s.ElbowR;
            Vector3 wrist = s.WristR;

            Vector3 upperArm = elbow - shoulder;
            Vector3 forearm = wrist - elbow;
            if (upperArm.LengthSquared() < Epsilon || forearm.LengthSquared() < Epsilon)
                return false;

            Vector3 upperArmDir = Vector3.Normalize(upperArm);
            Vector3 forearmDir = Vector3.Normalize(forearm);

            float dot = Vector3.Dot(upperArmDir, forearmDir);
            dot = Math.Max(-1f, Math.Min(1f, dot));
            float bendDeg = (float)(Math.Acos(dot) * (180.0 / Math.PI));

            if (!_bendInitialized)
            {
                _bendDeg = bendDeg;
                _bendInitialized = true;
            }
            else
            {
                _bendDeg = ElbowSmoothing * _bendDeg + (1f - ElbowSmoothing) * bendDeg;
            }

            angles[pitchChannel] = _bendDeg;
            solved[pitchChannel] = true;

            // ---- E07: forearm rotation -------------------------------------
            if (!s.WristROrientationValid)
                return true;

            if (_forearmDirFiltered.LengthSquared() < 0.25f)
                _forearmDirFiltered = forearmDir;
            else
                _forearmDirFiltered = Vector3.Normalize(
                    Vector3.Lerp(_forearmDirFiltered, forearmDir, 0.2f));

            Vector3 forearmRef = _forearmDirFiltered;

            if (_worldRollRef.LengthSquared() < 0.25f)
            {
                _worldRollRef = StableWorldRollReference(forearmRef);
            }
            else
            {
                Vector3 projected =
                    _worldRollRef - Vector3.Dot(_worldRollRef, forearmRef) * forearmRef;
                if (projected.LengthSquared() < 0.25f)
                    _worldRollRef = StableWorldRollReference(forearmRef);
                else
                    _worldRollRef = Vector3.Normalize(projected);
            }

            Vector3 wristRef = WristRollReference(s.WristROrientation, forearmRef);
            if (wristRef.LengthSquared() <= 0.25f || _worldRollRef.LengthSquared() <= 0.25f)
                return true;

            if (_prevWristRefPerp.LengthSquared() > 0.25f)
            {
                Vector3 blended = Vector3.Lerp(
                    _prevWristRefPerp, wristRef, 1f - ForearmWristFiltering);
                if (blended.LengthSquared() > 0.25f)
                    wristRef = Vector3.Normalize(blended);
            }
            _prevWristRefPerp = wristRef;

            float twistDeg = (float)(Math.Atan2(
                Vector3.Dot(Vector3.Cross(_worldRollRef, wristRef), forearmRef),
                Vector3.Dot(_worldRollRef, wristRef)) * (180.0 / Math.PI));

            if (!_hasNeutral)
            {
                _neutralTwistDeg = twistDeg;
                _hasNeutral = true;
            }

            float relativeTwist = NormalizeAngleDeg(twistDeg - _neutralTwistDeg);
            if (Math.Abs(NormalizeAngleDeg(relativeTwist - _rollDeg)) >=
                ForearmRotationDeadbandDeg)
            {
                _rollDeg = SmoothAngleDeg(_rollDeg, relativeTwist, ForearmRotationSmoothing);
            }

            angles[rollChannel] = _rollDeg;
            solved[rollChannel] = true;
            return true;
        }

        /// <summary>First world axis that is usable as a roll reference.</summary>
        private static Vector3 StableWorldRollReference(Vector3 forearmRef)
        {
            Vector3[] candidates =
            {
                Vector3.UnitY,
                Vector3.UnitX,
                Vector3.UnitZ
            };

            for (int i = 0; i < candidates.Length; i++)
            {
                Vector3 projected =
                    candidates[i] - Vector3.Dot(candidates[i], forearmRef) * forearmRef;
                if (projected.LengthSquared() > 0.25f)
                    return Vector3.Normalize(projected);
            }

            return Vector3.Zero;
        }

        /// <summary>
        /// The wrist's own side axis rotated into camera space and made
        /// perpendicular to the forearm. Local X is preferred; local Z stands in
        /// when X is aligned with the forearm.
        /// </summary>
        private static Vector3 WristRollReference(Quaternion orientation, Vector3 forearmRef)
        {
            if (orientation.LengthSquared() < Epsilon)
                return Vector3.Zero;

            Quaternion rotation = Quaternion.Normalize(orientation);
            Vector3 localX = Vector3.Transform(Vector3.UnitX, rotation);
            Vector3 perpendicular = localX - Vector3.Dot(localX, forearmRef) * forearmRef;

            if (perpendicular.LengthSquared() < 0.04f)
            {
                Vector3 localZ = Vector3.Transform(Vector3.UnitZ, rotation);
                perpendicular = localZ - Vector3.Dot(localZ, forearmRef) * forearmRef;
            }

            if (perpendicular.LengthSquared() < 0.04f)
                return Vector3.Zero;

            return Vector3.Normalize(perpendicular);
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
    }
}
