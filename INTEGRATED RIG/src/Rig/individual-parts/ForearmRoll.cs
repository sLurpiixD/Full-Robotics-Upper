// System: S5 Arm Geometry & IK - forearm roll.
using System;
using System.Numerics;

namespace robotics_control
{
    /// <summary>
    /// One forearm-roll equation for both elbows.
    ///
    /// The handed-in builds measured this joint differently on each side: the
    /// left used the raw thumb against the arm plane, the right used the wrist
    /// joint orientation against a world axis. That is why the left could jump
    /// when the thumb landed on a finger while the right stayed steady, and why
    /// the pair never behaved symmetrically.
    ///
    /// This tracker gives both sides the same source and the same constants:
    ///
    ///   * the wrist joint orientation is the primary forearm frame;
    ///   * the elbow joint orientation is a second opinion, aligned to the wrist
    ///     while both are valid, and used only while the wrist orientation drops;
    ///   * a world axis projected square to the forearm is the reference;
    ///   * the thumb is not read. The latched thumb side is a sign check in the
    ///     diagnostics, never a per-frame measurement;
    ///   * if no orientation is available the caller holds the last roll.
    ///
    /// The only per-side difference is the mirror sign, because the camera-space
    /// frames of the two hands are mirrored. The servo remap still owns the
    /// mechanical direction.
    /// </summary>
    internal sealed class ForearmRollTracker
    {
        /// <summary>Filtering carried by both sides; the right build's value.</summary>
        public const float ForearmRotationSmoothing = 0.40f;

        /// <summary>Dead band below which the servo target does not move.</summary>
        public const float ForearmRotationDeadbandDeg = 1.5f;

        /// <summary>Elbow bend below which the arm plane is not measurable (~10°).</summary>
        public const float BendGateSin = 0.17f;

        /// <summary>
        /// Forearm must point this far toward the sensor before the neutral is
        /// latched, so arms-down at startup cannot pick a reference 180° away.
        /// </summary>
        private const float NeutralForwardZ = -0.45f;

        /// <summary>How fast the elbow-to-wrist frame offset follows, 0..1.</summary>
        private const float ElbowOffsetSmoothing = 0.90f;

        private readonly float _direction;
        private readonly bool _requireBentElbow;

        private Vector3 _forearmDirFiltered;
        private Vector3 _worldRef;
        private float _neutralTwistDeg;
        private float _rollDeg;
        private bool _hasNeutral;
        private bool _hasRoll;

        private float _elbowOffset;
        private bool _hasElbowOffset;

        /// <summary>
        /// direction is +1 on one side and -1 on the other; it only mirrors the
        /// camera-space frame, not the mechanical direction. Flip it if the
        /// handedness test tomorrow shows the roll running backwards.
        /// </summary>
        public ForearmRollTracker(float direction, bool requireBentElbow)
        {
            _direction = direction >= 0f ? 1f : -1f;
            _requireBentElbow = requireBentElbow;
        }

        /// <summary>
        /// Kept for the right elbow: the bend gate is its original behaviour.
        /// The left elbow passes false so a straight arm still reads.
        /// </summary>
        public ForearmRollTracker(float direction) : this(direction, true)
        {
        }

        public float RollDeg
        {
            get { return _rollDeg; }
        }

        public void Calibrate()
        {
            _forearmDirFiltered = Vector3.Zero;
            _worldRef = Vector3.Zero;
            _neutralTwistDeg = 0f;
            _rollDeg = 0f;
            _hasNeutral = false;
            _hasRoll = false;
            _elbowOffset = 0f;
            _hasElbowOffset = false;
        }

        public void ResetCalibration()
        {
            Calibrate();
        }

        /// <summary>Captures the latched roll neutral for a saved calibration.</summary>
        public bool TryCaptureNeutral(out float neutralDeg)
        {
            neutralDeg = _neutralTwistDeg;
            return _hasNeutral;
        }

        /// <summary>
        /// Restores a saved roll neutral. The next frame measures against it;
        /// filters and the elbow-to-wrist offset start clean.
        /// </summary>
        public void RestoreNeutral(float neutralDeg)
        {
            _neutralTwistDeg = NormalizeAngleDeg(neutralDeg);
            _hasNeutral = true;
            _hasRoll = true;
            _rollDeg = 0f;
            _forearmDirFiltered = Vector3.Zero;
            _worldRef = Vector3.Zero;
            _elbowOffset = 0f;
            _hasElbowOffset = false;
        }

        /// <summary>
        /// One frame of forearm roll. Returns false when the joint is not
        /// observable or when no orientation is available, so the caller holds
        /// the previous channel value.
        /// </summary>
        public bool Solve(MainJoints s, Vector3 shoulder, Vector3 elbow, Vector3 wrist,
                          bool left, out float rollDeg, out string source)
        {
            rollDeg = _rollDeg;
            source = "hold";

            Vector3 upper = elbow - shoulder;
            Vector3 fore = wrist - elbow;
            if (upper.LengthSquared() < 1e-9f || fore.LengthSquared() < 1e-9f)
                return false;

            Vector3 upperDir = Vector3.Normalize(upper);
            Vector3 foreDir = Vector3.Normalize(fore);

            // On a straight arm the elbow plane is undefined. The right elbow
            // keeps this gate; the left side disables it because the wrist
            // orientation still carries the forearm twist when the arm is
            // straight, and the left roll must keep reading there.
            if (_requireBentElbow &&
                Vector3.Cross(upperDir, foreDir).Length() <= BendGateSin)
                return false;

            _forearmDirFiltered = _forearmDirFiltered.LengthSquared() < 0.25f
                ? foreDir
                : Vector3.Normalize(
                    Vector3.Lerp(_forearmDirFiltered, foreDir, 0.2f));
            Vector3 forearmRef = _forearmDirFiltered;

            if (!UpdateWorldReference(forearmRef))
                return false;

            bool wristValid = left ? s.WristLOrientationValid : s.WristROrientationValid;
            Quaternion wristQ = left ? s.WristLOrientation : s.WristROrientation;
            bool elbowValid = left ? s.ElbowLOrientationValid : s.ElbowROrientationValid;
            Quaternion elbowQ = left ? s.ElbowLOrientation : s.ElbowROrientation;

            float wristTwist = 0f;
            float elbowTwist = 0f;
            bool haveWrist = wristValid &&
                             TryOrientationTwist(wristQ, forearmRef, out wristTwist);
            bool haveElbow = elbowValid &&
                             TryOrientationTwist(elbowQ, forearmRef, out elbowTwist);

            float twist;
            if (haveWrist)
            {
                twist = wristTwist;
                source = "wrist";

                // Keep the elbow frame aligned to the wrist so it can stand in
                // without a jump when the wrist orientation drops. A sudden
                // 45-degree change is a frame flip, not a real offset, so it is
                // not followed.
                if (haveElbow)
                {
                    float offset = NormalizeAngleDeg(wristTwist - elbowTwist);
                    if (!_hasElbowOffset)
                    {
                        _elbowOffset = offset;
                        _hasElbowOffset = true;
                    }
                    else if (Math.Abs(NormalizeAngleDeg(offset - _elbowOffset)) <= 45f)
                    {
                        _elbowOffset = SmoothAngleDeg(
                            _elbowOffset, offset, ElbowOffsetSmoothing);
                    }
                }
            }
            else if (haveElbow && _hasElbowOffset)
            {
                twist = elbowTwist + _elbowOffset;
                source = "elbow";
            }
            else
            {
                return false;
            }

            if (!_hasNeutral)
            {
                if (forearmRef.Z > NeutralForwardZ)
                {
                    source = "hold: neutral needs forearm forward";
                    return false;
                }

                _neutralTwistDeg = twist;
                _hasNeutral = true;
                _hasRoll = true;
                _rollDeg = 0f;
                rollDeg = 0f;
                return true;
            }

            float relative = NormalizeAngleDeg(twist - _neutralTwistDeg) * _direction;

            if (!_hasRoll)
            {
                _rollDeg = relative;
                _hasRoll = true;
            }
            else if (Math.Abs(NormalizeAngleDeg(relative - _rollDeg)) >=
                     ForearmRotationDeadbandDeg)
            {
                _rollDeg = SmoothAngleDeg(_rollDeg, relative, ForearmRotationSmoothing);
            }

            rollDeg = _rollDeg;
            return true;
        }

        private bool UpdateWorldReference(Vector3 forearmRef)
        {
            if (_worldRef.LengthSquared() < 0.25f)
            {
                _worldRef = StableWorldRollReference(forearmRef);
            }
            else
            {
                Vector3 projected =
                    _worldRef - Vector3.Dot(_worldRef, forearmRef) * forearmRef;
                _worldRef = projected.LengthSquared() < 0.25f
                    ? StableWorldRollReference(forearmRef)
                    : Vector3.Normalize(projected);
            }

            return _worldRef.LengthSquared() > 0.25f;
        }

        private bool TryOrientationTwist(Quaternion orientation, Vector3 forearmRef,
                                         out float twist)
        {
            twist = 0f;

            Vector3 side;
            if (!TryRollReference(orientation, forearmRef, out side))
                return false;

            twist = (float)(Math.Atan2(
                Vector3.Dot(Vector3.Cross(_worldRef, side), forearmRef),
                Vector3.Dot(_worldRef, side)) * (180.0 / Math.PI));
            return true;
        }

        /// <summary>
        /// The orientation's side axis, projected square to the forearm. Local X
        /// is preferred; local Z stands in when X is along the bone.
        /// </summary>
        private static bool TryRollReference(Quaternion orientation, Vector3 forearmRef,
                                             out Vector3 reference)
        {
            reference = Vector3.Zero;
            if (orientation.LengthSquared() < 1e-9f)
                return false;

            Quaternion rotation = Quaternion.Normalize(orientation);
            Vector3 localX = Vector3.Transform(Vector3.UnitX, rotation);
            Vector3 perpendicular = localX - Vector3.Dot(localX, forearmRef) * forearmRef;

            if (perpendicular.LengthSquared() < 0.04f)
            {
                Vector3 localZ = Vector3.Transform(Vector3.UnitZ, rotation);
                perpendicular = localZ - Vector3.Dot(localZ, forearmRef) * forearmRef;
            }

            if (perpendicular.LengthSquared() < 0.04f)
                return false;

            reference = Vector3.Normalize(perpendicular);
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
