// System: S5 Arm Geometry & IK - left wrist.
using System;
using System.Diagnostics;
using System.Numerics;

namespace robotics_control
{
    // Left wrist V12. MainJoints already filters 3D landmarks. Filter the two
    // signed angles here, then apply the rig's neutral and asymmetric spans.
    internal sealed class LeftWristModule
    {
        private readonly Stopwatch _clock = Stopwatch.StartNew();
        private readonly OneEuroFilter _flexFilter = new OneEuroFilter(1.0, 0.03, 1.0);
        private readonly OneEuroFilter _devFilter = new OneEuroFilter(1.0, 0.03, 1.0);

        private bool _calibrated;
        private float _flexOffset;
        private float _devOffset;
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

        /// <summary>
        /// Latches the neutral now if this pose is a straight hand with a usable
        /// thumb and fingertip; otherwise leaves the module waiting for the next
        /// straight-hand frame. No 2 s or 8 s procedure.
        /// </summary>
        public bool Calibrate(MainJoints s)
        {
            float flex, dev, forearmLength, palmLength, tipLength;
            bool straight;
            if (!MeasuredForZero(s) ||
                !TryMeasure(s, out flex, out dev, out forearmLength, out palmLength,
                            out tipLength, out straight) || !straight)
            {
                _calibrated = false;
                _lastStatus = "auto-zero: straight measured hand needed";
                return false;
            }

            CalibrateFromMeasurement(flex, dev, forearmLength, palmLength, tipLength);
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
            return s != null && s.ElbowLValid && s.WristLValid &&
                   s.HandTipLValid && s.ThumbLValid;
        }

        public void ResetCalibration()
        {
            _calibrated = false;
            _lastStatus = "reset";
            _flexOffset = 0f;
            _devOffset = 0f;
            _calForearmLength = 0f;
            _calPalmLength = 0f;
            _calTipLength = 0f;
            _flexFilter.Reset();
            _devFilter.Reset();
            _clock.Restart();
        }

        public bool TryCaptureNeutral(out float offsetA, out float offsetB,
                                      out float forearmLength, out float palmLength,
                                      out float tipLength)
        {
            offsetA = _flexOffset;
            offsetB = _devOffset;
            forearmLength = _calForearmLength;
            palmLength = _calPalmLength;
            tipLength = _calTipLength;
            return _calibrated;
        }

        public void RestoreNeutral(float offsetA, float offsetB, float forearmLength,
                                   float palmLength, float tipLength)
        {
            _flexOffset = offsetA;
            _devOffset = offsetB;
            _calForearmLength = forearmLength;
            _calPalmLength = palmLength;
            _calTipLength = tipLength;
            _flexFilter.Reset();
            _devFilter.Reset();
            _clock.Restart();
            _calibrated = true;
            _lastStatus = "restored";
        }

        /// <summary>
        /// Writes channels 17 and 18. Before the neutral is captured the pair
        /// holds the configured servo neutral (90); after it, both follow the
        /// measured wrist.
        /// </summary>
        public bool Solve(MainJoints s, float[] angles, bool[] solved)
        {
            if (s == null || angles == null || solved == null)
            {
                _lastStatus = "no frame";
                return false;
            }

            int pitchChannel = (int)ServoIndex.LWristPitch;
            int yawChannel = (int)ServoIndex.LWristYaw;

            float flex, dev, forearmLength, palmLength, tipLength;
            bool straight;
            if (!TryMeasure(s, out flex, out dev, out forearmLength, out palmLength,
                            out tipLength, out straight))
            {
                _lastStatus = "hold: missing or inconsistent left landmarks";
                return false;
            }

            // A changed segment length is not evidence of a new neutral.
            if (_calibrated &&
                ((_calForearmLength > 0.01f &&
                  (forearmLength < _calForearmLength * 0.55f ||
                   forearmLength > _calForearmLength * 1.45f)) ||
                 (_calTipLength > 0.01f &&
                  (tipLength < _calTipLength * 0.30f || tipLength > _calTipLength * 1.65f))))
            {
                _lastStatus = "hold: joint length jump";
                return false;
            }

            if (!_calibrated)
            {
                // Hold the configured neutral until a straight, measured hand
                // shows the zero. The handed-in project does the same (servo 90
                // below the first calibration), so no unsolved frame can command
                // a limit.
                bool ready = straight && MeasuredForZero(s);
                if (ready)
                    CalibrateFromMeasurement(flex, dev, forearmLength,
                                             palmLength, tipLength);
                _lastStatus = ready
                    ? "auto-zeroed"
                    : (straight ? "auto-zero: measured wrist needed"
                                : "hold: straight hand needed");
                WriteNeutral(angles, solved, pitchChannel, yawChannel);
                return true;
            }

            double dt = _clock.Elapsed.TotalSeconds;
            _clock.Restart();
            if (dt > 0.5)
            {
                _flexFilter.Reset();
                _devFilter.Reset();
                dt = 0.033;
            }
            dt = Math.Max(0.010, Math.Min(0.100, dt));

            float flexFiltered = (float)_flexFilter.Filter(flex, dt);
            float devFiltered = (float)_devFilter.Filter(dev, dt);

            float flexRelative = flexFiltered - _flexOffset;
            float devRelative = devFiltered - _devOffset;

            float flexServo = MapCentered(
                flexRelative,
                MathParameters.LeftWristFlexMinIn,
                MathParameters.LeftWristFlexMaxIn,
                pitchChannel);
            float devServo = MapCentered(
                devRelative,
                MathParameters.LeftWristDevMinIn,
                MathParameters.LeftWristDevMaxIn,
                yawChannel);

            angles[pitchChannel] = flexServo;
            angles[yawChannel] = devServo;
            solved[pitchChannel] = true;
            solved[yawChannel] = true;
            _lastStatus = "solved";
            return true;
        }

        private void CalibrateFromMeasurement(float flex, float dev, float forearmLength,
                                              float palmLength, float tipLength)
        {
            _flexOffset = flex;
            _devOffset = dev;
            _calForearmLength = forearmLength;
            _calPalmLength = palmLength;
            _calTipLength = tipLength;
            _flexFilter.Reset();
            _devFilter.Reset();
            _clock.Restart();
            _calibrated = true;
        }

        private void WriteNeutral(float[] angles, bool[] solved,
                                  int pitchChannel, int yawChannel)
        {
            ServoConfig pitch = RobotConfig.Servos[pitchChannel];
            ServoConfig yaw = RobotConfig.Servos[yawChannel];
            angles[pitchChannel] = RobotConfig.NeutralServo(pitch);
            angles[yawChannel] = RobotConfig.NeutralServo(yaw);
            solved[pitchChannel] = true;
            solved[yawChannel] = true;
        }

        /// <summary>
        /// The left project's MapCentered: neutral is the channel's Servo
        /// neutral, the measured negative extreme reaches Servo min and the
        /// positive extreme reaches Servo max. The two sides have different
        /// gains, which is why this is not a single linear remap.
        /// </summary>
        private static float MapCentered(float relative, float minIn, float maxIn,
                                         int channel)
        {
            ServoConfig c = RobotConfig.Servos[channel];
            float servoMin = c.ServoMin;
            float servoMax = c.ServoMax;
            float servoCenter = c.NeutralDeg;

            float mapped;
            if (relative >= 0f)
            {
                float ratio = maxIn > 0.001f ? Math.Min(relative / maxIn, 1f) : 0f;
                mapped = servoCenter + ratio * (servoMax - servoCenter);
            }
            else
            {
                float ratio = minIn < -0.001f ? Math.Min(relative / minIn, 1f) : 0f;
                mapped = servoCenter - ratio * (servoCenter - servoMin);
            }

            return (float)Math.Round(Math.Max(0f, Math.Min(180f, mapped)));
        }

        /// <summary>
        /// One frame of the left wrist geometry. Straight means the hand line is
        /// aligned with the forearm (the neutral pose); it is not required after
        /// the neutral is captured.
        /// </summary>
        private static bool TryMeasure(MainJoints s, out float flex, out float dev,
                                       out float forearmLength, out float palmLength,
                                       out float tipLength, out bool straight)
        {
            flex = dev = forearmLength = palmLength = tipLength = 0f;
            straight = false;

            if (s == null || !s.ElbowLValid || !s.WristLValid ||
                !s.HandTipLValid || !s.ThumbLValid)
                return false;

            Vector3 tip = s.HandTipL - s.WristL;
            Vector3 thumb = s.ThumbL - s.WristL;
            Vector3 toElbow = s.ElbowL - s.WristL;
            tipLength = tip.Length();
            forearmLength = toElbow.Length();
            if (!(forearmLength >= 0.08f && tipLength >= 0.03f && thumb.Length() >= 0.015f))
                return false;

            // The palm is optional in V12. A measured, contradictory palm
            // makes the tip unreliable, so let the shared output guard hold.
            if (s.HandLValid)
            {
                Vector3 palm = s.HandL - s.WristL;
                palmLength = palm.Length();
                if (!(palmLength > 0f && Vector3.Dot(palm, tip) >= 0.85f * palmLength * tipLength))
                    return false;
            }

            Vector3 pitchNormal = Vector3.Cross(tip, thumb);
            Vector3 yawNormal = Vector3.Cross(tip, pitchNormal);
            if (!(pitchNormal.Length() >= 0.0001f && yawNormal.Length() >= 0.0001f))
                return false;

            // V12 uses -(acos(P.C)-90) and +(acos(Y.C)-90) on unit vectors.
            Vector3 elbowAxis = toElbow / forearmLength;
            flex = SignedAngle(pitchNormal, elbowAxis);
            dev = -SignedAngle(yawNormal, elbowAxis);
            straight = Vector3.Dot(tip / tipLength, -elbowAxis) >= 0.95f;
            return !float.IsNaN(flex) && !float.IsNaN(dev);
        }

        private static float SignedAngle(Vector3 normal, Vector3 axis)
        {
            double cosine = Vector3.Dot(Vector3.Normalize(normal), axis);
            return (float)(Math.Asin(Math.Max(-1.0, Math.Min(1.0, cosine))) * 180.0 / Math.PI);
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
