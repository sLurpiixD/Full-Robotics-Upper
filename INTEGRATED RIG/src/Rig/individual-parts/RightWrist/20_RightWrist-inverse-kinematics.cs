// System: S5 Arm Geometry & IK - right wrist.
using System;
using System.Diagnostics;
using System.Numerics;

namespace robotics_control
{
    /// <summary>
    /// Right wrist inverse kinematics.
    ///
    /// This is the left wrist's proven frame, mirrored to the right side: the
    /// hand direction is a 60 / 40 blend of the palm centre and the fingertip,
    /// and the dorsal axis is the fixed camera +Z. The thumb is deliberately not
    /// read - it is the joint that mis-tracks onto the other fingers and used to
    /// trip the "palm-side jump" hold on this side. The group's fingertip/palm
    /// agreement check is kept, so a tip that lands on another finger is dropped
    /// before it enters the blend.
    ///
    /// Pitch and yaw are the hand direction decomposed on that frame, relative to
    /// the neutral captured on the first straight-hand frame (auto-zero). The
    /// module writes the joint angle; the servo rows' own remap and limits still
    /// apply, so the right wrist keeps the 30..-30 remap and 15-165 / 65-140
    /// servo limits this build already shipped.
    /// </summary>
    internal sealed class RightWristModule
    {
        private const float MinForearmLength = 0.08f;
        private const float MinHandLength = 0.05f;
        private const float MinPalmLength = 0.03f;
        private const float PalmWeight = 0.6f;

        // Carried over from the repo right wrist (the group's submission): the
        // fingertip is only trusted while it agrees with the palm centre, and a
        // foreshortened hand needs both estimates. Without this, a tip that lands
        // on an adjacent finger drags the 60/40 blend for several frames.
        private const float TipAgreementDrop = 0.85f;
        private const float TipAgreementForeshortened = 0.94f;
        private const float EndOnViewDot = 0.90f;

        // Mirror of the left constants. Flexion is symmetric; the lateral
        // (deviation) axis flips because the right radial axis points the other
        // way. Either can be reversed again from the servo row's input range.
        private const float FlexExtDirection = -1.0f;
        private const float DeviationDirection = 1.0f;

        private readonly Stopwatch _clock = Stopwatch.StartNew();
        private readonly OneEuroFilter _pitchFilter = new OneEuroFilter(1.0, 0.03, 1.0);
        private readonly OneEuroFilter _yawFilter = new OneEuroFilter(1.0, 0.03, 1.0);

        private bool _calibrated;
        private float _pitchOffset;
        private float _yawOffset;
        private float _calForearmLength;
        private float _calPalmLength;
        private float _calTipLength;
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
            _pitchOffset = 0f;
            _yawOffset = 0f;
            _calForearmLength = 0f;
            _calPalmLength = 0f;
            _calTipLength = 0f;
            _pitchFilter.Reset();
            _yawFilter.Reset();
            _clock.Restart();
            _lastStatus = "reset";
        }

        public bool TryCaptureNeutral(out float offsetA, out float offsetB,
                                      out float forearmLength, out float palmLength,
                                      out float tipLength)
        {
            offsetA = _pitchOffset;
            offsetB = _yawOffset;
            forearmLength = _calForearmLength;
            palmLength = _calPalmLength;
            tipLength = _calTipLength;
            return _calibrated;
        }

        public void RestoreNeutral(float offsetA, float offsetB, float forearmLength,
                                   float palmLength, float tipLength)
        {
            _pitchOffset = offsetA;
            _yawOffset = offsetB;
            _calForearmLength = forearmLength;
            _calPalmLength = palmLength;
            _calTipLength = tipLength;
            _pitchFilter.Reset();
            _yawFilter.Reset();
            _clock.Restart();
            _calibrated = true;
            _lastStatus = "restored";
        }

        /// <summary>
        /// Latches the current straight-hand pose as neutral. Returns false when
        /// the operator is not holding a pose this module can calibrate on.
        /// </summary>
        public bool Calibrate(MainJoints s)
        {
            float pitch, yaw, forearmLength, palmLength, tipLength;
            bool straight;
            if (!MeasuredForZero(s) ||
                !TryMeasure(s, out pitch, out yaw, out forearmLength, out palmLength,
                            out tipLength, out straight) || !straight)
            {
                _lastStatus = "auto-zero: straight measured hand needed";
                return false;
            }

            CaptureNeutral(pitch, yaw, forearmLength, palmLength, tipLength);
            _lastStatus = "auto-zeroed";
            return true;
        }

        /// <summary>
        /// Auto-zero and length-latch need measured joints: an inferred wrist or
        /// hand can be tens of centimetres off, and a neutral latched on one then
        /// fails the length guard for the rest of the session.
        /// </summary>
        private static bool MeasuredForZero(MainJoints s)
        {
            return s != null && s.ElbowRValid && s.WristRValid &&
                   (s.HandRValid || s.HandTipRValid);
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

            float pitch, yaw, forearmLength, palmLength, tipLength;
            bool straight;
            if (!TryMeasure(s, out pitch, out yaw, out forearmLength, out palmLength,
                            out tipLength, out straight))
            {
                _lastStatus = "hold: elbow/wrist/hand/tip";
                return false;
            }

            // Joint-length jump guard, same as the left project. A neutral that
            // fails it is re-latched on the next straight, measured hand instead
            // of holding the session forever.
            if (_calibrated)
            {
                if ((_calForearmLength > 0.01f &&
                     (forearmLength < _calForearmLength * 0.55f ||
                      forearmLength > _calForearmLength * 1.45f)) ||
                    (palmLength > 0f && _calPalmLength > 0.01f &&
                     (palmLength < _calPalmLength * 0.50f ||
                      palmLength > _calPalmLength * 1.50f)) ||
                    (tipLength > 0f && _calTipLength > 0.01f &&
                     (tipLength < _calTipLength * 0.50f ||
                      tipLength > _calTipLength * 1.50f)))
                {
                    if (straight && MeasuredForZero(s))
                    {
                        CaptureNeutral(pitch, yaw, forearmLength, palmLength, tipLength);
                    }
                    else
                    {
                        _lastStatus = "hold: joint length jump";
                        return false;
                    }
                }
            }

            // Auto-zero on the first straight, measured hand.
            if (!_calibrated)
            {
                if (straight && MeasuredForZero(s))
                {
                    CaptureNeutral(pitch, yaw, forearmLength, palmLength, tipLength);
                }
                else
                {
                    _lastStatus = straight
                        ? "auto-zero: measured wrist needed"
                        : "hold: straight hand needed";
                    return false;
                }
            }

            double dt = _clock.Elapsed.TotalSeconds;
            _clock.Restart();
            if (dt > 0.5)
            {
                _pitchFilter.Reset();
                _yawFilter.Reset();
                dt = 0.033;
            }
            dt = Math.Max(0.010, Math.Min(0.100, dt));

            float pitchFiltered = (float)_pitchFilter.Filter(pitch, dt);
            float yawFiltered = (float)_yawFilter.Filter(yaw, dt);

            angles[pitchChannel] = pitchFiltered - _pitchOffset;
            angles[yawChannel] = yawFiltered - _yawOffset;
            solved[pitchChannel] = true;
            solved[yawChannel] = true;
            _lastStatus = "solved";
            return true;
        }

        private void CaptureNeutral(float pitch, float yaw, float forearmLength,
                                    float palmLength, float tipLength)
        {
            _pitchOffset = pitch;
            _yawOffset = yaw;
            _calForearmLength = forearmLength;
            _calPalmLength = palmLength;
            _calTipLength = tipLength;
            _pitchFilter.Reset();
            _yawFilter.Reset();
            _clock.Restart();
            _calibrated = true;
        }

        /// <summary>True when the hand is straight enough to be a neutral pose.</summary>
        public static bool IsCalibrationPose(MainJoints s)
        {
            float pitch, yaw, forearmLength, palmLength, tipLength;
            bool straight;
            return TryMeasure(s, out pitch, out yaw, out forearmLength, out palmLength,
                              out tipLength, out straight) && straight;
        }

        /// <summary>
        /// One frame of the right wrist geometry. The hand direction is the
        /// palm / fingertip blend; the dorsal axis is the fixed camera +Z, so the
        /// thumb is never needed. Straight means the hand continues the forearm.
        /// </summary>
        private static bool TryMeasure(MainJoints s, out float pitch, out float yaw,
                                       out float forearmLength, out float palmLength,
                                       out float tipLength, out bool straight)
        {
            pitch = yaw = forearmLength = palmLength = tipLength = 0f;
            straight = false;

            if (s == null || !s.ElbowRObserved || !s.WristRObserved)
                return false;

            Vector3 forearm = s.WristR - s.ElbowR;
            if (!Finite(forearm))
                return false;
            forearmLength = forearm.Length();
            if (forearmLength < MinForearmLength)
                return false;
            Vector3 forearmDir = Vector3.Normalize(forearm);

            Vector3 palmVec = Vector3.Zero;
            Vector3 tipVec = Vector3.Zero;
            bool palmOk = false;
            bool tipOk = false;

            if (s.HandRObserved)
            {
                palmVec = s.HandR - s.WristR;
                if (!Finite(palmVec))
                    return false;
                palmLength = palmVec.Length();
                palmOk = palmLength >= MinPalmLength;
            }

            if (s.HandTipRObserved)
            {
                tipVec = s.HandTipR - s.WristR;
                if (!Finite(tipVec))
                    return false;
                tipLength = tipVec.Length();
                tipOk = tipLength >= MinHandLength;
            }

            // Repo right-wrist agreement check: a fingertip that disagrees with
            // the palm centre is on another finger, so that frame uses the palm
            // alone. When the hand points at the sensor the two estimates must
            // agree before either is used, because both are foreshortened.
            if (palmOk && tipOk)
            {
                float agreement = Vector3.Dot(
                    Vector3.Normalize(palmVec), Vector3.Normalize(tipVec));
                if (agreement < TipAgreementDrop)
                {
                    tipOk = false;
                }
                else if (agreement < TipAgreementForeshortened &&
                         IsEndOn(palmVec, s.WristR))
                {
                    return false;
                }
            }

            Vector3 handDir;
            if (palmOk && tipOk)
            {
                Vector3 blended = PalmWeight * Vector3.Normalize(palmVec) +
                                  (1f - PalmWeight) * Vector3.Normalize(tipVec);
                if (blended.Length() < 0.1f)
                    return false;
                handDir = Vector3.Normalize(blended);
            }
            else if (palmOk)
            {
                handDir = Vector3.Normalize(palmVec);
            }
            else if (tipOk)
            {
                handDir = Vector3.Normalize(tipVec);
            }
            else
            {
                return false;
            }

            // Fixed dorsal normal: the palm faces the Kinect, so the back of the
            // hand points away from it (+Z). Same assumption as the left project.
            Vector3 dorsal = Vector3.UnitZ;
            Vector3 dorsalProj = dorsal - Vector3.Dot(dorsal, forearmDir) * forearmDir;
            if (dorsalProj.Length() < 0.05f)
            {
                Vector3 fallback = Math.Abs(Vector3.Dot(Vector3.UnitY, forearmDir)) < 0.9f
                    ? Vector3.UnitY
                    : Vector3.UnitZ;
                dorsalProj = fallback - Vector3.Dot(fallback, forearmDir) * forearmDir;
            }

            Vector3 dorsalAxis = Vector3.Normalize(dorsalProj);
            Vector3 radialAxis = Vector3.Normalize(Vector3.Cross(dorsalAxis, forearmDir));

            float forward = Vector3.Dot(handDir, forearmDir);
            float flexComp = -Vector3.Dot(handDir, dorsalAxis);
            float devComp = Vector3.Dot(handDir, radialAxis);

            float rawPitch = (float)(Math.Atan2(flexComp, forward) * (180.0 / Math.PI)) *
                             FlexExtDirection;
            float rawYaw = (float)(Math.Atan2(devComp, forward) * (180.0 / Math.PI)) *
                           DeviationDirection;

            pitch = rawPitch;
            yaw = rawYaw;
            if (!Finite(pitch) || !Finite(yaw))
                return false;
            // A perfectly straight wrist can land a little below 0.97 because the
            // hand direction is a palm/tip blend. 0.95 is the auto-zero gate, and
            // the forearm must point toward the sensor so arms-down cannot latch
            // a neutral the working pose then reads 30 degrees away from.
            straight = forward >= 0.95f && forearmDir.Z <= -0.45f;
            return true;
        }

        /// <summary>
        /// True when the hand points at or away from the sensor, where the palm
        /// and fingertip vectors are foreshortened and their agreement matters.
        /// </summary>
        private static bool IsEndOn(Vector3 palmDir, Vector3 wrist)
        {
            if (palmDir.LengthSquared() < 1e-9f || wrist.LengthSquared() < 1e-6f)
                return false;

            float dot = Vector3.Dot(Vector3.Normalize(palmDir), Vector3.Normalize(wrist));
            return Math.Abs(dot) >= EndOnViewDot;
        }

        // Same rejection the repo right wrist gets from ServoOutputGuard.Finite.
        // This build keeps the wrist independent of that class, so the check is
        // local. A NaN limb must hold, not be solved.
        private static bool Finite(float value)
        {
            return !float.IsNaN(value) && !float.IsInfinity(value);
        }

        private static bool Finite(Vector3 point)
        {
            return Finite(point.X) && Finite(point.Y) && Finite(point.Z);
        }

        /// <summary>The left project's OneEuro filter, threshold defaults included.</summary>
        private sealed class OneEuroFilter
        {
            private readonly double _minCutoff;
            private readonly double _beta;
            private readonly double _dCutoff;
            private double _xPrev;
            private double _dxPrev;
            private bool _has;

            public OneEuroFilter(double minCutoff, double beta, double dCutoff)
            {
                _minCutoff = minCutoff;
                _beta = beta;
                _dCutoff = dCutoff;
            }

            public double Filter(double x, double dt)
            {
                if (!_has)
                {
                    _xPrev = x;
                    _dxPrev = 0;
                    _has = true;
                    return x;
                }

                double dx = (x - _xPrev) / dt;
                double dxHat = _dxPrev + Alpha(_dCutoff, dt) * (dx - _dxPrev);
                double cutoff = _minCutoff + _beta * Math.Abs(dxHat);
                double xHat = _xPrev + Alpha(cutoff, dt) * (x - _xPrev);
                _xPrev = xHat;
                _dxPrev = dxHat;
                return xHat;
            }

            public void Reset()
            {
                _has = false;
            }

            private static double Alpha(double cutoff, double dt)
            {
                double tau = 1.0 / (2.0 * Math.PI * cutoff);
                return 1.0 / (1.0 + tau / dt);
            }
        }
    }
}
