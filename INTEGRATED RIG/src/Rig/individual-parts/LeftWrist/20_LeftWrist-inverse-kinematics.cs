// System: S5 Arm Geometry & IK - left wrist.
using System;
using System.Diagnostics;
using System.Numerics;

namespace robotics_control
{
    /// <summary>
    /// Left wrist inverse kinematics, carried over from the handed-in LEFT WRIST
    /// project (Kinect V2 Joint Tracking\kinecttouch\Form1.cs).
    ///
    /// Two degrees of freedom:
    ///   flex/ext  = the hand lifts or drops in the forearm plane
    ///   deviation = radial / ulnar swing across the forearm
    ///
    /// The hand direction is 60% palm-centre (HandLeft) and 40% fingertip
    /// (HandTipLeft). The dorsal axis is the fixed camera +Z axis; the project
    /// deliberately does not read the thumb, which is the joint that mis-tracks
    /// onto the other fingers. That means the neutral pose is a straight hand
    /// with the palm facing the Kinect.
    ///
    /// The angles are filtered with the project's OneEuro settings, made relative
    /// to the neutral captured on the first straight-hand frame, then mapped to
    /// servo degrees with the project's asymmetric centred map:
    ///   flex      -25..25 -> 15..165 around 90
    ///   deviation -12..12 -> 45..110 around 90
    /// The module writes the servo target itself; the left wrist rows use an
    /// identity remap (0..180) so the configured Servo min/max is the final clamp.
    /// </summary>
    internal sealed class LeftWristModule
    {
        private const float MinForearmLength = 0.08f;
        private const float MinHandLength = 0.05f;
        private const float MinPalmLength = 0.03f;
        private const float PalmWeight = 0.6f;

        private const float FlexExtDirection = -1.0f;
        private const float DeviationDirection = -1.0f;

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
        /// palm/fingertip; otherwise leaves the module waiting for the next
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

            _flexOffset = flex;
            _devOffset = dev;
            _calForearmLength = forearmLength;
            _calPalmLength = palmLength;
            _calTipLength = tipLength;
            _flexFilter.Reset();
            _devFilter.Reset();
            _clock.Restart();
            _calibrated = true;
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
                   (s.HandLValid || s.HandTipLValid);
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
                _lastStatus = "hold: elbow/wrist/hand/tip";
                return false;
            }

            // Joint-length jump guard, carried over from the left project.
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
                        CalibrateFromMeasurement(flex, dev, forearmLength,
                                                 palmLength, tipLength);
                    }
                    else
                    {
                        _lastStatus = "hold: joint length jump";
                        return false;
                    }
                }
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

        private bool CalibrateFromMeasurement(float flex, float dev, float forearmLength,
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
            return true;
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

            return Math.Max(0f, Math.Min(180f, mapped));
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

            if (s == null || !s.ElbowLObserved || !s.WristLObserved)
                return false;

            Vector3 forearm = s.WristL - s.ElbowL;
            forearmLength = forearm.Length();
            if (forearmLength < MinForearmLength)
                return false;
            Vector3 forearmDir = Vector3.Normalize(forearm);

            Vector3 palmVec = Vector3.Zero;
            Vector3 tipVec = Vector3.Zero;
            bool palmOk = false;
            bool tipOk = false;

            if (s.HandLObserved)
            {
                palmVec = s.HandL - s.WristL;
                palmLength = palmVec.Length();
                palmOk = palmLength >= MinPalmLength;
            }

            if (s.HandTipLObserved)
            {
                tipVec = s.HandTipL - s.WristL;
                tipLength = tipVec.Length();
                tipOk = tipLength >= MinHandLength;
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

            // Fixed dorsal normal: the handed-in project assumes the palm faces
            // the Kinect, so the back of the hand points away from it (+Z).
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

            flex = (float)(Math.Atan2(flexComp, forward) * (180.0 / Math.PI)) *
                   FlexExtDirection;
            dev = (float)(Math.Atan2(devComp, forward) * (180.0 / Math.PI)) *
                  DeviationDirection;
            // The hand direction is a palm/tip blend, so a perfectly straight
            // wrist can land a little below 0.97. 0.95 is the auto-zero gate.
            // The forearm must also point toward the sensor: with the arms down
            // a straight hand would otherwise latch a neutral that the working
            // arms-forward pose then reads 30 degrees away from.
            straight = forward >= 0.95f && forearmDir.Z <= -0.45f;
            return true;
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
