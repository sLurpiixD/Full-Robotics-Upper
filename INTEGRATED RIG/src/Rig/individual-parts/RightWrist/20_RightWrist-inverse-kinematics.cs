// System: S5 Arm Geometry & IK - right wrist.
using System;
using System.Diagnostics;
using System.Numerics;

namespace robotics_control
{
    /// <summary>
    /// Measure neutral-relative bends in the thumb-defined palm frame.
    /// The servo profile applies the direction and travel limits once.
    /// </summary>
    internal sealed class RightWristModule
    {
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
                   s.ThumbRValid && s.HandTipRValid;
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
                _lastStatus = "hold: check elbow, wrist, thumb and hand direction";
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

        private static bool TryMeasure(MainJoints s, out float pitch, out float yaw,
                                       out float forearmLength, out float palmLength,
                                       out float tipLength, out bool straight)
        {
            pitch = yaw = forearmLength = palmLength = tipLength = 0f;
            straight = false;
            if (s == null || !s.ElbowRObserved || !s.WristRValid || !s.ThumbRValid ||
                !Finite(s.ElbowR) || !Finite(s.WristR) || !Finite(s.ThumbR))
                return false;

            Vector3 forearm = s.WristR - s.ElbowR;
            forearmLength = forearm.Length();
            if (forearmLength < 0.10f || !Finite(forearmLength)) return false;
            forearm /= forearmLength;

            Vector3 hand = s.HandR - s.WristR;
            Vector3 tip = s.HandTipR - s.WristR;
            palmLength = s.HandRValid ? hand.Length() : 0f;
            tipLength = s.HandTipRValid ? tip.Length() : 0f;
            bool hasHand = palmLength >= 0.01f && palmLength <= 0.22f;
            bool hasTip = tipLength >= 0.03f && tipLength <= 0.30f;
            float agreement = hasHand && hasTip
                ? Vector3.Dot(hand / palmLength, tip / tipLength) : -1f;
            if (hasHand && agreement < 0.85f) hasTip = false;
            if (!hasHand && !hasTip) return false;
            if (!hasTip) tipLength = 0f;
            if (!hasHand) palmLength = 0f;
            Vector3 direction = hasTip ? tip / tipLength : hand / palmLength;

            Vector3 thumb = s.ThumbR - s.WristR;
            if (thumb.LengthSquared() > 0.22f * 0.22f) return false;
            Vector3 side = thumb - direction * Vector3.Dot(thumb, direction);
            if (side.LengthSquared() < 0.015f * 0.015f) return false;
            side = Vector3.Normalize(side);

            if (s.WristR.LengthSquared() < 1e-6f) return false;
            Vector3 ray = Vector3.Normalize(s.WristR);
            Vector3 view = hasHand ? hand / palmLength : direction;
            Vector3 palm = Vector3.Cross(view, thumb);
            bool uncertain = Math.Abs(Vector3.Dot(view, ray)) >= 0.90f ||
                palm.Length() < 0.015f || Math.Abs(Vector3.Dot(palm, ray)) <= 0.30f * palm.Length();
            if (uncertain && agreement < 0.94f) return false;

            // Undo the bend before projecting onto the forearm's lateral axis.
            float forward = Vector3.Dot(direction, forearm);
            if (forward <= -0.95f) return false;
            Quaternion align = Quaternion.Normalize(new Quaternion(Vector3.Cross(direction, forearm), 1f + forward));
            side = Vector3.Transform(side, align);
            Vector3 normal = Vector3.Normalize(Vector3.Cross(forearm, side));
            float sideways = Vector3.Dot(direction, side);
            float raised = Vector3.Dot(direction, normal);
            pitch = (float)(Math.Atan2(raised, Math.Sqrt(forward * forward + sideways * sideways)) * 180.0 / Math.PI);
            yaw = (float)(Math.Atan2(sideways, forward) * 180.0 / Math.PI);
            straight = hasTip && forward >= 0.97f;
            return Finite(pitch) && Finite(yaw);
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
