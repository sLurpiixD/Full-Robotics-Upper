// System: S5 Arm Geometry & IK - left elbow.
using System;
using System.Numerics;

namespace robotics_control
{
    /// <summary>
    /// Left elbow inverse kinematics, carried over from the standalone
    /// LEFT ELBOW build.
    ///
    ///   E15 / elbow pitch : acos( upper . fore ), 0 = straight, 180 = folded.
    ///   E07 / elbow roll  : forearm twist from the thumb about the forearm,
    ///                       measured against the arm plane (upper x fore).
    ///
    /// The standalone file latches its first valid frame as the roll neutral and
    /// keeps a deadband and smoothing so the noisiest Kinect joint does not make
    /// the servo creep. Every constant below is the standalone file's value.
    /// </summary>
    internal sealed class LeftElbowModule
    {
        private const float Epsilon = 1e-9f;
        private const float ElbowSmoothing = 0.75f;
        private const float ForearmRotationSmoothing = 0.9f;
        private const float ForearmRotationDeadbandDeg = 3f;

        private bool _bendInitialized;
        private float _bendDeg;

        private float _rollDeg;
        private bool _hasNeutral;
        private float _neutralTwistDeg;

        private Vector3 _forearmDirFiltered;
        private Vector3 _upperArmDirFiltered;
        private Vector3 _elbowAxis;
        private bool _hasElbowAxis;
        private Vector3 _prevThumbPerp;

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
            _forearmDirFiltered = Vector3.Zero;
            _upperArmDirFiltered = Vector3.Zero;
            _elbowAxis = Vector3.Zero;
            _hasElbowAxis = false;
            _prevThumbPerp = Vector3.Zero;
        }

        public void ResetCalibration()
        {
            _hasNeutral = false;
            _neutralTwistDeg = 0f;
            _rollDeg = 0f;
            _forearmDirFiltered = Vector3.Zero;
            _upperArmDirFiltered = Vector3.Zero;
            _elbowAxis = Vector3.Zero;
            _hasElbowAxis = false;
            _prevThumbPerp = Vector3.Zero;
        }

        /// <summary>
        /// Writes channels 13 and 14. Pitch needs shoulder + elbow + wrist; roll
        /// additionally needs the hand and thumb, exactly as the standalone build.
        /// </summary>
        public bool Solve(MainJoints s, float[] angles, bool[] solved)
        {
            if (s == null || angles == null || solved == null)
                return false;

            int pitchChannel = (int)ServoIndex.LElbowPitch;
            int rollChannel = (int)ServoIndex.LElbowRoll;

            if (!s.ShoulderLValid || !s.ElbowLValid || !s.WristLValid)
                return false;

            Vector3 shoulder = s.ShoulderL;
            Vector3 elbow = s.ElbowL;
            Vector3 wrist = s.WristL;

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
            if (!s.HandLValid || !s.ThumbLValid)
                return true;

            Vector3 thumb = s.ThumbL;

            if (_forearmDirFiltered.LengthSquared() < 0.25f)
                _forearmDirFiltered = forearmDir;
            else
                _forearmDirFiltered = Vector3.Normalize(
                    Vector3.Lerp(_forearmDirFiltered, forearmDir, 0.2f));

            Vector3 forearmRef = _forearmDirFiltered;

            if (_upperArmDirFiltered.LengthSquared() < 0.25f)
                _upperArmDirFiltered = upperArm;
            else
                _upperArmDirFiltered = Vector3.Normalize(
                    Vector3.Lerp(_upperArmDirFiltered, upperArm, 0.2f));

            Vector3 elbowAxis = Vector3.Cross(_upperArmDirFiltered, forearmRef);
            float bendSin = elbowAxis.Length();
            if (bendSin <= 0.17f)
                return true;

            elbowAxis = elbowAxis / bendSin;
            if (_hasElbowAxis && Vector3.Dot(elbowAxis, _elbowAxis) < 0f)
                elbowAxis = -elbowAxis;
            if (_hasElbowAxis)
                elbowAxis = Vector3.Normalize(Vector3.Lerp(_elbowAxis, elbowAxis, 0.2f));

            _elbowAxis = elbowAxis;
            _hasElbowAxis = true;

            Vector3 referencePerp = Vector3.Normalize(Vector3.Cross(forearmRef, elbowAxis));

            Vector3 thumbDir = thumb - wrist;
            Vector3 thumbPerp = thumbDir - Vector3.Dot(thumbDir, forearmRef) * forearmRef;
            if (thumbPerp.Length() <= 0.02f)
                return true;

            thumbPerp = Vector3.Normalize(thumbPerp);
            if (_prevThumbPerp.LengthSquared() > 0.25f)
            {
                Vector3 blended = Vector3.Lerp(
                    _prevThumbPerp, thumbPerp, 1f - ForearmRotationSmoothing);
                if (blended.LengthSquared() > 0.25f)
                    thumbPerp = Vector3.Normalize(blended);
            }
            _prevThumbPerp = thumbPerp;

            float twistDeg = (float)(Math.Atan2(
                Vector3.Dot(Vector3.Cross(referencePerp, thumbPerp), forearmRef),
                Vector3.Dot(referencePerp, thumbPerp)) * (180.0 / Math.PI));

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
