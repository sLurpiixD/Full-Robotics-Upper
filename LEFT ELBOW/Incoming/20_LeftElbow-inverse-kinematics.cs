// System: S5 Arm Geometry & IK - left elbow.
using System;
using System.Numerics;

namespace robotics_control
{
    /// <summary>
    /// Left elbow inverse kinematics.
    ///
    ///   E15 / elbow pitch : acos( upper . fore ), 0 = straight, 180 = folded.
    ///   E07 / elbow roll  : forearm twist measured against the shoulder's elbow
    ///                       hinge axis (DesiredHinge, projected perpendicular to
    ///                       the forearm) so it works when the arm is straight,
    ///                       decouples from shoulder roll, and has zero drift.
    ///
    /// Primary roll source is WristLeft orientation (matching RightElbowModule);
    /// ThumbLeft is kept as an aligned fallback whenever wrist orientation is
    /// unavailable.
    /// </summary>
    internal sealed class LeftElbowModule
    {
        private const float Epsilon = 1e-9f;
        private const float ElbowSmoothing = 0.75f;
        private const float ForearmWristFiltering = 0.75f;
        private const float ForearmRotationSmoothing = 0.40f;
        private const float ForearmRotationDeadbandDeg = 1.5f;

        private bool _bendInitialized;
        private float _bendDeg;

        private float _rollDeg;
        private bool _hasWristNeutral;
        private float _neutralWristTwistDeg;
        private bool _hasThumbNeutral;
        private float _neutralThumbTwistDeg;

        private Vector3 _forearmDirFiltered;
        private Vector3 _upperArmDirFiltered;
        private Vector3 _elbowAxis;
        private bool _hasElbowAxis;
        private Vector3 _worldRollRef;
        private Vector3 _prevWristRefPerp;
        private Vector3 _prevThumbPerp;

        /// <summary>
        /// Re-zeroes the twist on the pose being held. The measured neutral is
        /// latched on the next valid frame; the filters are cleared so the first
        /// frame of the new reference reports zero instead of carrying the old
        /// filtered angle across the calibration.
        /// </summary>
        public void Calibrate()
        {
            _hasWristNeutral = false;
            _hasThumbNeutral = false;
            _rollDeg = 0f;
            _forearmDirFiltered = Vector3.Zero;
            _upperArmDirFiltered = Vector3.Zero;
            _elbowAxis = Vector3.Zero;
            _hasElbowAxis = false;
            _worldRollRef = Vector3.Zero;
            _prevWristRefPerp = Vector3.Zero;
            _prevThumbPerp = Vector3.Zero;
        }

        public void ResetCalibration()
        {
            _hasWristNeutral = false;
            _neutralWristTwistDeg = 0f;
            _hasThumbNeutral = false;
            _neutralThumbTwistDeg = 0f;
            _rollDeg = 0f;
            _forearmDirFiltered = Vector3.Zero;
            _upperArmDirFiltered = Vector3.Zero;
            _elbowAxis = Vector3.Zero;
            _hasElbowAxis = false;
            _worldRollRef = Vector3.Zero;
            _prevWristRefPerp = Vector3.Zero;
            _prevThumbPerp = Vector3.Zero;
        }

        /// <summary>
        /// Writes channels 13 and 14. Pitch needs shoulder + elbow + wrist; roll
        /// uses WristLOrientation primarily and falls back to ThumbL when wrist
        /// orientation is unavailable.
        /// </summary>
        public bool Solve(MainJoints s, float[] angles, bool[] solved,
                          Vector3 shoulderHinge = default(Vector3))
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
            if (_forearmDirFiltered.LengthSquared() < 0.25f)
                _forearmDirFiltered = forearmDir;
            else
                _forearmDirFiltered = Vector3.Normalize(
                    Vector3.Lerp(_forearmDirFiltered, forearmDir, 0.2f));

            Vector3 forearmRef = _forearmDirFiltered;

            if (_upperArmDirFiltered.LengthSquared() < 0.25f)
                _upperArmDirFiltered = upperArmDir;
            else
                _upperArmDirFiltered = Vector3.Normalize(
                    Vector3.Lerp(_upperArmDirFiltered, upperArmDir, 0.2f));

            Vector3 rollRefAxis = ResolveRollReferenceAxis(shoulderHinge, _upperArmDirFiltered, forearmRef);
            if (rollRefAxis.LengthSquared() <= 0.25f)
                return true;

            // Primary source: WristLeft orientation (robust when straight or occluded).
            bool hasRelativeTwist = false;
            float relativeTwist = 0f;

            if (s.WristLOrientationValid)
            {
                Vector3 wristRef = WristRollReference(s.WristLOrientation, forearmRef);
                if (wristRef.LengthSquared() > 0.25f)
                {
                    if (_prevWristRefPerp.LengthSquared() > 0.25f)
                    {
                        // Guard against Kinect v2's 180-degree palm/thumb-to-pinky flip:
                        // a >120 deg jump in a single frame is a tracker flip, not real
                        // forearm motion, so negate to stay on the continuous branch.
                        Vector3 prev = _prevWristRefPerp - Vector3.Dot(_prevWristRefPerp, forearmRef) * forearmRef;
                        if (prev.LengthSquared() > 0.25f)
                        {
                            prev = Vector3.Normalize(prev);
                            if (Vector3.Dot(prev, wristRef) < -0.5f)
                                wristRef = -wristRef;
                            Vector3 blended = Vector3.Lerp(
                                prev, wristRef, 1f - ForearmWristFiltering);
                            if (blended.LengthSquared() > 0.25f)
                                wristRef = Vector3.Normalize(blended);
                        }
                    }
                    _prevWristRefPerp = wristRef;

                    float wristTwistDeg = SignedAngleDeg(rollRefAxis, wristRef, forearmRef);
                    if (!_hasWristNeutral)
                    {
                        _neutralWristTwistDeg = wristTwistDeg;
                        _hasWristNeutral = true;
                    }

                    relativeTwist = NormalizeAngleDeg(wristTwistDeg - _neutralWristTwistDeg);
                    hasRelativeTwist = true;
                }
            }

            // Secondary / fallback source: ThumbLeft position relative to wrist.
            if (s.HandLValid && s.ThumbLValid)
            {
                Vector3 thumbDir = s.ThumbL - wrist;
                Vector3 thumbPerp = thumbDir - Vector3.Dot(thumbDir, forearmRef) * forearmRef;
                if (thumbPerp.Length() > 0.02f)
                {
                    thumbPerp = Vector3.Normalize(thumbPerp);
                    if (_prevThumbPerp.LengthSquared() > 0.25f)
                    {
                        // Guard against Kinect v2 flipping ThumbLeft onto the pinky side
                        // when rotating past edge-on toward 180 degrees.
                        Vector3 prev = _prevThumbPerp - Vector3.Dot(_prevThumbPerp, forearmRef) * forearmRef;
                        if (prev.LengthSquared() > 0.25f)
                        {
                            prev = Vector3.Normalize(prev);
                            if (Vector3.Dot(prev, thumbPerp) < -0.5f)
                                thumbPerp = -thumbPerp;
                            Vector3 blended = Vector3.Lerp(
                                prev, thumbPerp, 1f - ForearmWristFiltering);
                            if (blended.LengthSquared() > 0.25f)
                                thumbPerp = Vector3.Normalize(blended);
                        }
                    }
                    _prevThumbPerp = thumbPerp;

                    float thumbTwistDeg = SignedAngleDeg(rollRefAxis, thumbPerp, forearmRef);
                    if (hasRelativeTwist)
                    {
                        // Keep the thumb neutral aligned with the primary orientation angle
                        // so falling back to ThumbL never causes a sudden jump.
                        if (!_hasThumbNeutral)
                        {
                            _neutralThumbTwistDeg = NormalizeAngleDeg(thumbTwistDeg - relativeTwist);
                            _hasThumbNeutral = true;
                        }
                    }
                    else
                    {
                        if (!_hasThumbNeutral)
                        {
                            _neutralThumbTwistDeg = thumbTwistDeg;
                            _hasThumbNeutral = true;
                        }
                        relativeTwist = NormalizeAngleDeg(thumbTwistDeg - _neutralThumbTwistDeg);
                        hasRelativeTwist = true;
                    }
                }
            }

            if (!hasRelativeTwist)
                return true;

            if (Math.Abs(NormalizeAngleDeg(relativeTwist - _rollDeg)) >=
                ForearmRotationDeadbandDeg)
            {
                _rollDeg = SmoothAngleDeg(_rollDeg, relativeTwist, ForearmRotationSmoothing);
            }

            angles[rollChannel] = _rollDeg;
            solved[rollChannel] = true;
            return true;
        }

        /// <summary>
        /// Reference axis perpendicular to the forearm for measuring roll: prefers
        /// the shoulder solver's DesiredHinge (smooth from 0..180 deg bend, zero
        /// drift, decoupled from shoulder roll), falling back to upper x fore or a
        /// world axis if the shoulder hinge is unavailable.
        /// </summary>
        private Vector3 ResolveRollReferenceAxis(Vector3 shoulderHinge, Vector3 upperArmRef,
                                                 Vector3 forearmRef)
        {
            if (shoulderHinge.LengthSquared() > 0.25f)
            {
                Vector3 projected =
                    shoulderHinge - Vector3.Dot(shoulderHinge, forearmRef) * forearmRef;
                if (projected.LengthSquared() >= 0.04f)
                    return Vector3.Normalize(projected);
            }

            Vector3 elbowAxis = Vector3.Cross(upperArmRef, forearmRef);
            float bendSin = elbowAxis.Length();
            if (bendSin > 0.17f)
            {
                elbowAxis = elbowAxis / bendSin;
                if (_hasElbowAxis && Vector3.Dot(elbowAxis, _elbowAxis) < 0f)
                    elbowAxis = -elbowAxis;
                if (_hasElbowAxis)
                    elbowAxis = Vector3.Normalize(Vector3.Lerp(_elbowAxis, elbowAxis, 0.2f));
                _elbowAxis = elbowAxis;
                _hasElbowAxis = true;
                return elbowAxis;
            }

            if (_worldRollRef.LengthSquared() < 0.25f)
            {
                _worldRollRef = StableWorldRollReference(forearmRef);
            }
            else
            {
                Vector3 projected =
                    _worldRollRef - Vector3.Dot(_worldRollRef, forearmRef) * forearmRef;
                _worldRollRef = projected.LengthSquared() < 0.25f
                    ? StableWorldRollReference(forearmRef)
                    : Vector3.Normalize(projected);
            }
            return _worldRollRef;
        }

        private static Vector3 StableWorldRollReference(Vector3 forearmRef)
        {
            Vector3[] candidates =
            {
                Vector3.UnitX,
                Vector3.UnitY,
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

        private static float SignedAngleDeg(Vector3 from, Vector3 to, Vector3 axis)
        {
            return (float)(Math.Atan2(
                Vector3.Dot(Vector3.Cross(from, to), axis),
                Vector3.Dot(from, to)) * (180.0 / Math.PI));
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
            float next = previous + (1f - smoothing) * delta;
            // Clamp instead of wrapping across +/-180 so approaching full 180 deg
            // cannot slam the servo to the opposite mechanical stop.
            if (next > 180f) return 180f;
            if (next < -180f) return -180f;
            return next;
        }
    }
}
