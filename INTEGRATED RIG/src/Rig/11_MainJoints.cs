using System;
using System.Numerics;
using System.Text;

namespace robotics_control
{
    /// <summary>
    /// Short-lived pose memory for partial bodies.
    ///
    /// A joint the sensor stops reporting is coasted: its own velocity carries
    /// its last measured position forward for <see cref="CoastMilliseconds"/>, so
    /// a dropout no longer blanks a limb and the joint is not frozen on a stale
    /// point either. Once that window closes the joint is omitted, exactly as
    /// before.
    ///
    /// Three things outlive the coast window:
    ///   * the last reported position for <see cref="HoldMilliseconds"/>, which
    ///     only decides the side a geometric estimate bends toward;
    ///   * the arm seed, set the first time a wrist is reported;
    ///   * the thumb side, latched from one open, camera-facing hand. A closed
    ///     or edge-on hand no longer loses the palm direction, and the latched
    ///     side is what confirms which arm the operator is showing.
    ///
    /// Indices match <see cref="MainJoints.ToArray"/>.
    /// </summary>
    public sealed class JointPoseMemory
    {
        /// <summary>
        /// How long a dropped joint keeps its last position as evidence for a
        /// geometric estimate. It is not the coast window: a coasted joint is
        /// drawn for <see cref="CoastMilliseconds"/> only.
        /// </summary>
        public const int HoldMilliseconds = 1500;

        /// <summary>
        /// How long a joint the sensor stopped reporting may keep a coasted
        /// position. Ten frames at the v2 rate: long enough to bridge the one-
        /// and two-frame dropouts an occluded arm produces, short enough that a
        /// constant-velocity guess cannot walk a limb across the body. Past this
        /// window the joint is omitted again.
        /// </summary>
        public const int CoastMilliseconds = 350;

        /// <summary>
        /// Coast tracker response time, seconds. About ten frames, which is the
        /// coast window itself: the velocity state has to be as current as the
        /// span it has to predict.
        /// </summary>
        private const float CoastTauSeconds = 0.06f;

        public const int Count = 16;

        public const int SpineShoulder = 0;
        public const int Neck = 1;
        public const int Head = 2;
        public const int ShoulderL = 3;
        public const int ElbowL = 4;
        public const int WristL = 5;
        public const int HandL = 6;
        public const int ShoulderR = 7;
        public const int ElbowR = 8;
        public const int WristR = 9;
        public const int HandR = 10;
        public const int SpineMid = 11;
        public const int HandTipL = 12;
        public const int ThumbL = 13;
        public const int HandTipR = 14;
        public const int ThumbR = 15;

        private readonly Vector3[] _positions = new Vector3[Count];
        private readonly int[] _ticks = new int[Count];
        private readonly bool[] _has = new bool[Count];

        private readonly bool[] _wristSeeded = new bool[2];
        private readonly bool[] _thumbKnown = new bool[2];
        private readonly Vector3[] _thumbLocalAxis = new Vector3[2];
        private readonly Vector3[] _thumbCandidate = new Vector3[2];
        private readonly int[] _thumbCandidateCount = new int[2];

        public void Reset()
        {
            for (int i = 0; i < Count; i++)
            {
                _positions[i] = Vector3.Zero;
                _ticks[i] = 0;
                _has[i] = false;
                _steps[i] = 0f;
                if (_filters[i] != null)
                    _filters[i].Reset();
                if (_coast[i] != null)
                    _coast[i].Reset();
            }

            _hasTick = false;
            _lastTick = 0;

            for (int i = 0; i < _wristSeeded.Length; i++)
            {
                _wristSeeded[i] = false;
                _thumbKnown[i] = false;
                _thumbLocalAxis[i] = Vector3.Zero;
                _thumbCandidate[i] = Vector3.Zero;
                _thumbCandidateCount[i] = 0;
            }

            for (int i = 0; i < _lengths.Length; i++)
            {
                _lengths[i] = 0f;
                _lengthKnown[i] = false;
            }
        }

        public void Remember(int index, Vector3 position, int tick)
        {
            if (index < 0 || index >= Count)
                return;

            // The step is the spike gate's baseline, so it is measured between
            // two measurements and never between an estimate and a measurement.
            _steps[index] = _has[index]
                ? (position - _positions[index]).Length()
                : 0f;

            float dt = _has[index]
                ? Math.Max(1f / 240f, Math.Min(0.25f, unchecked(tick - _ticks[index]) / 1000f))
                : 1f / 30f;

            _positions[index] = position;
            _ticks[index] = tick;
            _has[index] = true;

            // The coast model is fed the same smoothed position everything else
            // reads, so the first coasted frame starts exactly where the last
            // measured one was drawn and cannot jump at the seam.
            CoastTracker tracker = _coast[index];
            if (tracker == null)
            {
                tracker = new CoastTracker();
                _coast[index] = tracker;
            }

            float alpha = 1f - (float)Math.Exp(-dt / CoastTauSeconds);
            tracker.Correct(position, dt, alpha, alpha * alpha / (2f - alpha));
        }

        /// <summary>True when the joint was reported inside the hold window.</summary>
        public bool TryGet(int index, int tick, out Vector3 position)
        {
            position = Vector3.Zero;
            if (index < 0 || index >= Count || !_has[index])
                return false;
            if (unchecked(tick - _ticks[index]) > HoldMilliseconds)
                return false;
            position = _positions[index];
            return true;
        }

        public bool HasRecent(int index, int tick)
        {
            Vector3 position;
            return TryGet(index, tick, out position);
        }

        // ------------------------------------------------------------------
        // Smoothing and spike state. Both live here because both are per body:
        // a new tracking id resets them, so one operator's velocity and filter
        // history never colour the next operator's first frame.
        // ------------------------------------------------------------------

        /// <summary>
        /// Smoothing strength from the Joint Tracking slider, 0..1. It sets the
        /// filter's minimum cutoff: 0 is nearly raw, 1 is heavy. The filter raises
        /// its own cutoff as a joint speeds up, so fast motion is not smeared the
        /// way a single pose blend smeared it.
        /// </summary>
        public float Smoothing = 0.40f;

        /// <summary>
        /// How much the cutoff grows per metre per second of joint speed. 18
        /// keeps a hand moving at 1 m/s responsive while a still wrist is filtered
        /// hard; the 1 euro tuning procedure raises this until fast motion stops
        /// lagging.
        /// </summary>
        private const float FilterBeta = 18f;

        private readonly OneEuroFilter[] _filters = new OneEuroFilter[Count];
        private readonly CoastTracker[] _coast = new CoastTracker[Count];
        private readonly float[] _steps = new float[Count];

        private int _lastTick;
        private bool _hasTick;

        /// <summary>Distance the joint moved between its last two measurements.</summary>
        public float LastStep(int index)
        {
            if (index < 0 || index >= Count)
                return 0f;
            return _steps[index];
        }

        /// <summary>
        /// Seconds since the previous Select call, clamped so a stalled or resumed
        /// stream cannot hand the filter a wild time step. Returns one nominal
        /// 30 Hz frame on the first call of a body.
        /// </summary>
        public float NextFrameSeconds(int tick)
        {
            if (!_hasTick)
            {
                _hasTick = true;
                _lastTick = tick;
                return 1f / 30f;
            }

            float dt = unchecked(tick - _lastTick) / 1000f;
            _lastTick = tick;
            if (dt < 1f / 240f)
                dt = 1f / 240f;
            if (dt > 0.25f)
                dt = 0.25f;
            return dt;
        }

        /// <summary>
        /// Smooths one measured joint. Measured only: an estimated joint is
        /// already geometry built from smoothed neighbours, and filtering it again
        /// would lag the estimate behind the bones that made it.
        /// </summary>
        public Vector3 Smooth(int index, Vector3 position, float dt)
        {
            if (Smoothing <= 0.001f || index < 0 || index >= Count)
                return position;

            OneEuroFilter filter = _filters[index];
            if (filter == null)
            {
                filter = new OneEuroFilter();
                _filters[index] = filter;
            }

            // Slider 0..1 -> 5 Hz (nearly raw) .. 0.4 Hz (heavy). The default
            // 0.40 sits near 3.2 Hz, which is the old blend's steadiness at rest
            // and noticeably tighter through a fast move.
            float minCutoff = 0.4f + 4.6f * (1f - Smoothing);
            return filter.Filter(position, dt, minCutoff, FilterBeta);
        }

        /// <summary>
        /// One 1 euro filter (Casiez, Roussel and Vogel, CHI 2012) for a 3D point:
        /// a low-pass whose cutoff rises with the point's speed. Jitter at rest
        /// and lag in motion are traded off per frame instead of once.
        /// </summary>
        private sealed class OneEuroFilter
        {
            private Vector3 _raw;
            private Vector3 _smoothed;
            private Vector3 _velocity;
            private bool _started;

            public Vector3 Filter(Vector3 value, float dt, float minCutoff, float beta)
            {
                if (!_started)
                {
                    _raw = value;
                    _smoothed = value;
                    _started = true;
                    return value;
                }

                if (dt < 1e-4f)
                    dt = 1e-4f;

                // Smooth the signed velocity before taking its magnitude. Small
                // alternating errors then cancel instead of opening the cutoff.
                const float velocityTimeConstant = 1f / (2f * (float)Math.PI); // 1 Hz
                _velocity = Vector3.Lerp(_velocity, (value - _raw) / dt,
                    dt / (velocityTimeConstant + dt));
                float speed = _velocity.Length();
                _raw = value;

                float cutoff = minCutoff + beta * speed;
                float tau = 1f / (2f * (float)Math.PI * cutoff);
                float alpha = dt / (dt + tau);
                _smoothed = Vector3.Lerp(_smoothed, value, alpha);
                return _smoothed;
            }

            public void Reset()
            {
                _raw = Vector3.Zero;
                _velocity = Vector3.Zero;
                _smoothed = Vector3.Zero;
                _started = false;
            }
        }

        // ------------------------------------------------------------------
        // Coast state. One constant-velocity tracker per joint, predicted every
        // frame and corrected on every measured one. This is the only part of
        // the pose that predicts: everything else is a measurement, an estimate
        // built from measurements, or nothing.
        // ------------------------------------------------------------------

        /// <summary>
        /// Advances every coasting joint by one frame. Called once per Select,
        /// before the measured joints are corrected, so the model runs the same
        /// predict/update cycle whether a joint was reported or not.
        /// </summary>
        public void Predict(float dt)
        {
            for (int i = 0; i < Count; i++)
            {
                if (_coast[i] != null)
                    _coast[i].Predict(dt);
            }
        }

        /// <summary>
        /// The coasted position of a joint the sensor did not report, while the
        /// guess is still fresh. False once the coast window closes, and false
        /// for a joint this body has never had measured, so nothing is invented
        /// for a joint the operator never showed.
        /// </summary>
        public bool TryCoast(int index, int nowTick, out Vector3 position)
        {
            position = Vector3.Zero;
            if (index < 0 || index >= Count || !_has[index])
                return false;
            if (unchecked(nowTick - _ticks[index]) > CoastMilliseconds)
                return false;

            CoastTracker tracker = _coast[index];
            if (tracker == null || !tracker.Started)
                return false;

            position = tracker.Position;
            return true;
        }

        /// <summary>
        /// One constant-velocity tracker for one joint: a position and a velocity,
        /// predicted every frame and corrected on every measured one. The gains
        /// are the critically damped alpha-beta pair derived from one response
        /// time, so the velocity follows a real change of speed without
        /// overshooting and a still joint has no steady-state error. There is no
        /// covariance to go non-positive-definite and nothing to invert, which is
        /// what lets sixteen of these run inside one frame at 30 Hz.
        /// </summary>
        private sealed class CoastTracker
        {
            public Vector3 Position;
            public Vector3 Velocity;
            public bool Started;

            public void Predict(float dt)
            {
                if (!Started)
                    return;
                Position += Velocity * dt;
            }

            public void Correct(Vector3 measured, float dt, float alpha, float beta)
            {
                if (!Started)
                {
                    Position = measured;
                    Velocity = Vector3.Zero;
                    Started = true;
                    return;
                }

                Vector3 innovation = measured - Position;
                Position += innovation * alpha;
                Velocity += innovation * (beta / Math.Max(dt, 1e-4f));
            }

            public void Reset()
            {
                Position = Vector3.Zero;
                Velocity = Vector3.Zero;
                Started = false;
            }
        }

        public const int SegmentUpperArm = 0;
        public const int SegmentForearm = 1;
        public const int SegmentHand = 2;

        private readonly float[] _lengths = new float[6];
        private readonly bool[] _lengthKnown = new bool[6];

        /// <summary>
        /// Remembers one bone length of one arm, measured this frame. The estimate
        /// uses it so a missing elbow is placed on this operator's arm rather than
        /// on a default length. An implausible length - a mis-tracked joint - is
        /// rejected here, so one bad frame cannot stretch the arm.
        /// </summary>
        public void RememberLength(bool left, int segment, float length)
        {
            if (segment < 0 || segment > SegmentHand)
                return;
            if (length < 0.03f || length > 0.60f)
                return;

            int index = (left ? 0 : 3) + segment;
            _lengths[index] = length;
            _lengthKnown[index] = true;
        }

        /// <summary>The last measured length of that bone, or a default.</summary>
        public float LengthOr(bool left, int segment, float fallback)
        {
            int index = (left ? 0 : 3) + segment;
            return _lengthKnown[index] ? _lengths[index] : fallback;
        }

        public void MarkWristSeeded(bool left)
        {
            _wristSeeded[left ? 0 : 1] = true;
        }

        public bool IsWristSeeded(bool left)
        {
            return _wristSeeded[left ? 0 : 1];
        }

        public void LatchThumbSide(bool left, Vector3 cameraAxis,
                                   Quaternion wristOrientation, bool wristValid)
        {
            int index = left ? 0 : 1;
            if (!wristValid || wristOrientation.LengthSquared() < 1e-9f)
                return;

            // Keep the side in the hand's own frame. A camera-space vector would
            // look like a thumb jump every time the operator rotates the wrist.
            Quaternion rotation = Quaternion.Normalize(wristOrientation);
            _thumbLocalAxis[index] = Vector3.Transform(
                cameraAxis, Quaternion.Conjugate(rotation));
            _thumbKnown[index] = true;
        }

        public bool HasThumbSide(bool left)
        {
            return _thumbKnown[left ? 0 : 1];
        }

        /// <summary>
        /// The latched thumb side in camera space for the current hand pose. The
        /// stored axis is hand-local, so this rotates with the wrist and stays a
        /// fair comparison for the raw thumb.
        /// </summary>
        public bool TryGetThumbSide(bool left, Quaternion wristOrientation,
                                    bool wristValid, out Vector3 axis)
        {
            int index = left ? 0 : 1;
            axis = Vector3.Zero;
            if (!_thumbKnown[index] || !wristValid ||
                wristOrientation.LengthSquared() < 1e-9f)
                return false;

            Quaternion rotation = Quaternion.Normalize(wristOrientation);
            axis = Vector3.Transform(_thumbLocalAxis[index], rotation);
            return axis.LengthSquared() > 1e-6f;
        }

        /// <summary>
        /// Clears the pending latch candidate for one hand. Called whenever a
        /// frame cannot contribute (hand closed, palm edge-on, thumb missing), so
        /// the five agreeing frames must be consecutive.
        /// </summary>
        public void ResetThumbCandidate(bool left)
        {
            int index = left ? 0 : 1;
            _thumbCandidateCount[index] = 0;
            _thumbCandidate[index] = Vector3.Zero;
        }

        /// <summary>
        /// Counts consecutive frames whose thumb-side axis agrees within 20
        /// degrees. The fifth one confirms the side, so a thumb that flickers
        /// onto the index finger for a frame or two cannot latch.
        /// </summary>
        public bool ConfirmThumbSide(bool left, Vector3 candidate)
        {
            int index = left ? 0 : 1;
            if (_thumbCandidateCount[index] > 0 &&
                _thumbCandidate[index].LengthSquared() > 1e-6f &&
                candidate.LengthSquared() > 1e-6f &&
                Vector3.Dot(Vector3.Normalize(_thumbCandidate[index]),
                            Vector3.Normalize(candidate)) < 0.94f)
            {
                _thumbCandidateCount[index] = 0;
            }

            _thumbCandidate[index] = candidate;
            _thumbCandidateCount[index]++;
            return _thumbCandidateCount[index] >= 5;
        }
    }

    /// <summary>
    /// The joints this program actually uses, selected out of the full body read
    /// in 10_BodySnapshot.cs: the twelve solved joints plus the four hand-end
    /// points (hand tip and thumb per side) that only the metrics and the
    /// Advanced references read. Every other joint the body frame reports stays
    /// on BodySnapshot and never reaches the solver.
    ///
    /// A partial body is drawn from the first reported joint. Nothing waits for
    /// a whole skeleton, and nothing is invented to satisfy a gate:
    ///
    ///   * a joint is DRAWN when the sensor reported it this frame, when its
    ///     coast is still fresh and the limb it hangs from is drawn, or when it
    ///     sits between two drawn joints of the same chain (the wrist between a
    ///     drawn elbow and hand);
    ///   * a drawn joint that the sensor did not report is marked computed, and
    ///     both the camera overlay and the 3D views draw it hollow and dashed;
    ///   * the hand-tip and thumb leaves are the only joints grown outward from
    ///     a drawn hand, because they carry no servo channel.
    ///
    /// The draw set only grows from evidence, so the skeleton fills in the order
    /// the sensor reports it: hand, wrist, elbow, shoulder, neck and head, the
    /// spine, then the other arm, and finally the whole body. When the evidence
    /// goes away the same set is rebuilt from scratch, so the skeleton is omitted
    /// again in the reverse order.
    ///
    /// Measured is not drawn. <see cref="ToValidityArray"/> stays the sensor's
    /// own report: a completed joint has a position but is never counted as
    /// measured, so it cannot satisfy the calibration gate, feed the IK channel
    /// gate, or print a number in the Body values cards.
    ///
    /// The Advanced tab only includes or excludes parts inside this selection. It
    /// never changes which joints are read.
    ///
    /// Stage 2 consumes this class. Nothing below stage 1 reads BodySnapshot.
    /// </summary>
    public sealed class MainJoints
    {
        // ------------------------------------------------------------------
        // Selected joints. Positions may be completed; the *Valid flag says
        // whether the sensor really reported that joint this frame.
        // ------------------------------------------------------------------
        public Vector3 SpineShoulder;
        public Vector3 SpineMid;
        public Vector3 Neck;
        public Vector3 Head;
        public Vector3 ShoulderL;
        public Vector3 ElbowL;
        public Vector3 WristL;
        public Vector3 HandL;
        public Vector3 ShoulderR;
        public Vector3 ElbowR;
        public Vector3 WristR;
        public Vector3 HandR;

        // Hand-end points. Display and reference only: the solver never reads
        // them, so they carry no servo channel and no calibration gate.
        public Vector3 HandTipL;
        public Vector3 ThumbL;
        public Vector3 HandTipR;
        public Vector3 ThumbR;

        public bool SpineValid;
        public bool SpineMidValid;
        public bool NeckValid;
        public bool HeadValid;
        public bool ShoulderLValid;
        public bool ElbowLValid;
        public bool WristLValid;
        public bool HandLValid;
        public bool ShoulderRValid;
        public bool ElbowRValid;
        public bool WristRValid;
        public bool HandRValid;
        public bool HandTipLValid;
        public bool ThumbLValid;
        public bool HandTipRValid;
        public bool ThumbRValid;

        // Sensor-inferred hints. The sensor guessed these from their neighbours;
        // they are not measurements, so the *Valid flag stays false and they never
        // satisfy a calibration gate. A part that can tolerate a guessed joint
        // reads *Observed instead, so an inferred elbow no longer holds a wrist.
        public bool ElbowLInferred;
        public bool WristLInferred;
        public bool HandLInferred;
        public bool HandTipLInferred;
        public bool ThumbLInferred;
        public bool ElbowRInferred;
        public bool WristRInferred;
        public bool HandRInferred;
        public bool HandTipRInferred;
        public bool ThumbRInferred;

        /// <summary>Measured or sensor-inferred: usable for motion, not calibration.</summary>
        public bool ElbowLObserved { get { return ElbowLValid || ElbowLInferred; } }
        public bool WristLObserved { get { return WristLValid || WristLInferred; } }
        public bool HandLObserved { get { return HandLValid || HandLInferred; } }
        public bool HandTipLObserved { get { return HandTipLValid || HandTipLInferred; } }
        public bool ThumbLObserved { get { return ThumbLValid || ThumbLInferred; } }
        public bool ElbowRObserved { get { return ElbowRValid || ElbowRInferred; } }
        public bool WristRObserved { get { return WristRValid || WristRInferred; } }
        public bool HandRObserved { get { return HandRValid || HandRInferred; } }
        public bool HandTipRObserved { get { return HandTipRValid || HandTipRInferred; } }
        public bool ThumbRObserved { get { return ThumbRValid || ThumbRInferred; } }

        /// <summary>
        /// Wrist joint orientation, carried only for the right elbow's forearm
        /// twist. The left elbow measures its twist from the thumb instead, so
        /// the left orientation is kept for completeness and future parts.
        /// </summary>
        public Quaternion WristLOrientation;
        public bool WristLOrientationValid;
        public Quaternion WristROrientation;
        public bool WristROrientationValid;

        // Forearm frames from the sensor, used as the elbow roll's second
        // opinion. See 10_BodySnapshot.cs.
        public Quaternion ElbowLOrientation;
        public bool ElbowLOrientationValid;
        public Quaternion ElbowROrientation;
        public bool ElbowROrientationValid;

        // Face orientation for the neck module. The landmarks themselves stay in
        // FaceSnapshot; only what the neck solve needs is copied here. The
        // quaternion is the head's real orientation in camera space; HeadRollDeg
        // is one reduction of it, kept for the shoulder-line blend and display.
        public float FaceConfidence;
        public float HeadRollDeg;
        public bool HeadRollValid;
        public Vector4 FaceQuaternion;
        public bool FaceOrientationValid;

        /// <summary>
        /// True when at least one drawn joint was completed instead of reported.
        /// </summary>
        public bool Partial;

        /// <summary>
        /// Reported joints per chain, for the status line: "neck 2/2 L 1/4 R 0/4".
        /// </summary>
        public string CoverageText = string.Empty;

        /// <summary>Joints drawn this frame, measured or completed.</summary>
        public int DrawnCount;

        /// <summary>Joints the sensor reported this frame.</summary>
        public int MeasuredCount;



        /// <summary>True when this arm has been shown on the camera at least once.</summary>
        public bool WristSeedL;
        public bool WristSeedR;

        /// <summary>
        /// True when the thumb side of that hand has been latched from an open,
        /// camera-facing palm. Until it is, the arm is drawn but its side is not
        /// confirmed.
        /// </summary>
        public bool HandSideL;
        public bool HandSideR;

        /// <summary>
        /// The latched thumb-side axis, in camera space, for diagnostics and for
        /// the elbow roll's sign check. It is not a per-frame thumb measurement:
        /// it is only replaced when a stable open palm clearly shows the other
        /// side.
        /// </summary>
        public Vector3 HandSideAxisL;
        public bool HandSideAxisLValid;
        public Vector3 HandSideAxisR;
        public bool HandSideAxisRValid;

        /// <summary>
        /// True when every joint needed for a calibration was measured. An
        /// inferred joint is the sensor's guess and a completed joint is this
        /// program's, so neither counts.
        /// </summary>
        public bool CalibrationReady;

        /// <summary>
        /// True when the pose behind CalibrationReady was all measured. Readiness
        /// already requires that, so this is the distinction the IK debug line
        /// prints, not a second gate.
        /// </summary>
        public bool CalibrationExact;

        /// <summary>
        /// The far end of the Kinect v2 body range. Past it the sensor still
        /// emits joints; this program stops treating them as measurements.
        /// </summary>
        public const float BodyRangeMetres = 4.5f;

        /// <summary>
        /// Smallest step that is never a spike, in metres. At any plausible frame
        /// rate a limb moving normally stays inside this per frame.
        /// </summary>
        private const float SpikeFloorMetres = 0.10f;

        /// <summary>How far the spike allowance widens per metre of last step.</summary>
        private const float SpikeStepGain = 4f;

        /// <summary>
        /// The largest step a joint can take in one frame before it is a sensor
        /// glitch whatever the last step was, in metres.
        /// </summary>
        private const float SpikeCeilingMetres = 0.50f;

        /// <summary>Distance from the sensor to the torso this frame, metres; 0 = unknown.</summary>
        public float RangeMetres;

        /// <summary>1 in the sensor's sweet spot, falling toward both range ends.</summary>
        public float RangeQuality = 1f;

        /// <summary>True when the sensor reported the body touching a frame edge.</summary>
        public bool Clipped;

        /// <summary>Measured joints rejected as sensor spikes this frame.</summary>
        public int SpikeCount;

        /// <summary>
        /// Maximum arm droop below the camera's level plane that still counts as
        /// the arms-forward calibration pose. A fixed angle keeps the gate
        /// independent of body width.
        /// </summary>
        public static float MaxTposeDropDegrees
        {
            get { return MathParameters.CalibrationMaxDropDeg; }
        }

        /// <summary>
        /// Per-joint state for the calibration gate:
        /// T = measured, I = inferred guess, ~ = completed here, - = missing.
        /// </summary>
        public string TrackingReport = string.Empty;

        /// <summary>
        /// The order the skeleton grows in when the operator shows one hand
        /// first, and the order it is omitted in when reading backwards. Used by
        /// the status line and by the placeholder's partial stages, so the
        /// simulation and the sensor cannot disagree about what "growing" means.
        /// </summary>
        public static readonly int[] GrowthOrderFromLeftHand =
        {
            JointPoseMemory.HandL, JointPoseMemory.HandTipL, JointPoseMemory.ThumbL,
            JointPoseMemory.WristL, JointPoseMemory.ElbowL, JointPoseMemory.ShoulderL,
            JointPoseMemory.Neck, JointPoseMemory.Head,
            JointPoseMemory.SpineShoulder, JointPoseMemory.SpineMid,
            JointPoseMemory.ShoulderR, JointPoseMemory.ElbowR, JointPoseMemory.WristR,
            JointPoseMemory.HandR, JointPoseMemory.HandTipR, JointPoseMemory.ThumbR
        };

        /// <summary>The same order mirrored, for a right hand shown first.</summary>
        public static readonly int[] GrowthOrderFromRightHand =
        {
            JointPoseMemory.HandR, JointPoseMemory.HandTipR, JointPoseMemory.ThumbR,
            JointPoseMemory.WristR, JointPoseMemory.ElbowR, JointPoseMemory.ShoulderR,
            JointPoseMemory.Neck, JointPoseMemory.Head,
            JointPoseMemory.SpineShoulder, JointPoseMemory.SpineMid,
            JointPoseMemory.ShoulderL, JointPoseMemory.ElbowL, JointPoseMemory.WristL,
            JointPoseMemory.HandL, JointPoseMemory.HandTipL, JointPoseMemory.ThumbL
        };

        // Draw state, in ToArray() order. A joint that was never reported and
        // could not be completed stays undrawable instead of drawing a default.
        private readonly bool[] _drawable = new bool[JointPoseMemory.Count];
        private readonly bool[] _computed = new bool[JointPoseMemory.Count];

        public bool NeckChainValid
        {
            get { return NeckValid && HeadValid; }
        }

        public bool LeftArmValid
        {
            get { return ShoulderLValid && ElbowLValid; }
        }

        public bool RightArmValid
        {
            get { return ShoulderRValid && ElbowRValid; }
        }

        /// <summary>
        /// Selects the program joints from one body frame. Returns null when no
        /// part enabled by the runtime profile has a single reported joint.
        /// </summary>
        public static MainJoints Select(BodySnapshot body, FaceSnapshot face, ScopeProfile profile)
        {
            return Select(body, face, profile, null, Environment.TickCount, true);
        }

        public static MainJoints Select(BodySnapshot body, FaceSnapshot face, ScopeProfile profile,
                                        JointPoseMemory memory, int nowTick)
        {
            return Select(body, face, profile, memory, nowTick, true);
        }

        /// <summary>
        /// Selects the program joints and draws whatever part of the body the
        /// sensor reported. Pass null for the stateless behaviour.
        /// (estimateParts) fills a joint the sensor dropped by estimating it from
        /// the joints either side of it at the measured bone lengths; the Advanced
        /// tab switches it, and with it off only reported joints are drawn.
        /// </summary>
        public static MainJoints Select(BodySnapshot body, FaceSnapshot face, ScopeProfile profile,
                                        JointPoseMemory memory, int nowTick, bool estimateParts)
        {
            if (body == null)
                return null;

            Vector3 up = new Vector3(0f, 1f, 0f);
            Vector3 worldRight = new Vector3(1f, 0f, 0f);
            Vector3 worldFront = new Vector3(0f, 0f, 1f);

            // The raw read, in ToArray() order. No fallback happens here: a
            // position is only ever the one the sensor reported.
            //
            // "Reported" means measured. An inferred joint is the sensor's guess
            // from its neighbours, so it is carried as a hint (inferred) and left
            // out of reported: the estimate can still use it, but nothing solves
            // a channel from it and it never satisfies the calibration gate.
            Vector3[] pos = new Vector3[JointPoseMemory.Count];
            bool[] reported = new bool[JointPoseMemory.Count];
            bool[] inferred = new bool[JointPoseMemory.Count];

            AddJoint(body.SpineShoulder, JointPoseMemory.SpineShoulder, pos, reported, inferred);
            AddJoint(body.Neck, JointPoseMemory.Neck, pos, reported, inferred);
            AddJoint(body.Head, JointPoseMemory.Head, pos, reported, inferred);
            AddJoint(body.ShoulderL, JointPoseMemory.ShoulderL, pos, reported, inferred);
            AddJoint(body.ElbowL, JointPoseMemory.ElbowL, pos, reported, inferred);
            AddJoint(body.WristL, JointPoseMemory.WristL, pos, reported, inferred);
            AddJoint(body.HandL, JointPoseMemory.HandL, pos, reported, inferred);
            AddJoint(body.ShoulderR, JointPoseMemory.ShoulderR, pos, reported, inferred);
            AddJoint(body.ElbowR, JointPoseMemory.ElbowR, pos, reported, inferred);
            AddJoint(body.WristR, JointPoseMemory.WristR, pos, reported, inferred);
            AddJoint(body.HandR, JointPoseMemory.HandR, pos, reported, inferred);
            AddJoint(body.SpineMid, JointPoseMemory.SpineMid, pos, reported, inferred);
            AddJoint(body.HandTipL, JointPoseMemory.HandTipL, pos, reported, inferred);
            AddJoint(body.ThumbL, JointPoseMemory.ThumbL, pos, reported, inferred);
            AddJoint(body.HandTipR, JointPoseMemory.HandTipR, pos, reported, inferred);
            AddJoint(body.ThumbR, JointPoseMemory.ThumbR, pos, reported, inferred);

            int spikeCount = 0;

            // Past the far end of the body range the sensor keeps emitting
            // joints, and they are no longer trustworthy. Demote them to the
            // estimate source instead of letting a distant body drive the arm.
            if (body.Range > BodyRangeMetres)
            {
                for (int i = 0; i < JointPoseMemory.Count; i++)
                {
                    if (!reported[i])
                        continue;
                    reported[i] = false;
                    inferred[i] = true;
                }
            }

            float frameSeconds = 0f;
            if (memory != null)
            {
                frameSeconds = memory.NextFrameSeconds(nowTick);

                // Every tracker predicts first, whether or not the sensor
                // reported that joint: the measured ones are corrected below and
                // the rest are coasting until the window closes.
                memory.Predict(frameSeconds);

                // A joint that teleports is a glitch, not motion. The allowance
                // starts at a fixed step and widens with the joint's last step,
                // so fast motion is never rejected, and it narrows with range
                // quality, where the depth noise grows. A rejected sample is not
                // remembered, so one bad frame cannot poison the next.
                float allowance = SpikeFloorMetres * Math.Max(0.35f, body.RangeQuality);
                for (int i = 0; i < JointPoseMemory.Count; i++)
                {
                    if (!reported[i])
                        continue;

                    Vector3 last;
                    if (!memory.TryGet(i, nowTick, out last))
                        continue;

                    float maxStep = Math.Min(SpikeCeilingMetres,
                        allowance + SpikeStepGain * memory.LastStep(i));
                    if ((pos[i] - last).Length() > maxStep)
                    {
                        reported[i] = false;
                        inferred[i] = true;
                        spikeCount++;
                    }
                }

                // Smoothing is per joint and per frame, inside the one place the
                // pose is built, so the estimate and the solver already read the
                // filtered positions. Measured joints only.
                for (int i = 0; i < JointPoseMemory.Count; i++)
                {
                    if (reported[i])
                        pos[i] = memory.Smooth(i, pos[i], frameSeconds);
                }
            }

            // Only a joint the sensor reported draws at its own position. A joint it
            // dropped is estimated from the joints that did report, never held where
            // it used to be: a stale position is wrong the moment the operator moves,
            // and a frozen point cannot follow the bones around it.
            bool[] drawn = new bool[JointPoseMemory.Count];
            for (int i = 0; i < JointPoseMemory.Count; i++)
                drawn[i] = reported[i];

            ApplyProfile(drawn, profile);

            // Estimate the missing joints when the operator left it on. A joint is
            // admitted only when the bones either side of it are drawn, so every
            // estimate is anchored at both ends; with the switch off the skeleton is
            // exactly what the sensor reported.
            if (estimateParts)
            {
                for (int pass = 0; pass < 4; pass++)
                {
                    bool changed = false;

                    // A joint the sensor stopped reporting stays on screen while
                    // its coast is fresh and the limb still hangs from a drawn
                    // joint. The geometric estimates below need both of their
                    // anchors, so without this a dropped wrist and hand take the
                    // forearm and the channels that read it with them. The coast
                    // only ever has to outlive the dropout; the window is what
                    // stops it inventing an arm for a body that has gone.
                    changed |= AdmitCoasted(memory, nowTick, drawn,
                        JointPoseMemory.ShoulderL, drawn[JointPoseMemory.SpineShoulder]);
                    changed |= AdmitCoasted(memory, nowTick, drawn,
                        JointPoseMemory.ElbowL, drawn[JointPoseMemory.ShoulderL]);
                    changed |= AdmitCoasted(memory, nowTick, drawn,
                        JointPoseMemory.WristL, drawn[JointPoseMemory.ElbowL]);
                    changed |= AdmitCoasted(memory, nowTick, drawn,
                        JointPoseMemory.HandL, drawn[JointPoseMemory.WristL]);
                    changed |= AdmitCoasted(memory, nowTick, drawn,
                        JointPoseMemory.ShoulderR, drawn[JointPoseMemory.SpineShoulder]);
                    changed |= AdmitCoasted(memory, nowTick, drawn,
                        JointPoseMemory.ElbowR, drawn[JointPoseMemory.ShoulderR]);
                    changed |= AdmitCoasted(memory, nowTick, drawn,
                        JointPoseMemory.WristR, drawn[JointPoseMemory.ElbowR]);
                    changed |= AdmitCoasted(memory, nowTick, drawn,
                        JointPoseMemory.HandR, drawn[JointPoseMemory.WristR]);

                    changed |= Admit(drawn, JointPoseMemory.WristL,
                        drawn[JointPoseMemory.ElbowL] && HandDrawn(drawn, true));
                    changed |= Admit(drawn, JointPoseMemory.ElbowL,
                        drawn[JointPoseMemory.ShoulderL] && drawn[JointPoseMemory.WristL]);
                    changed |= Admit(drawn, JointPoseMemory.ShoulderL,
                        drawn[JointPoseMemory.SpineShoulder] && drawn[JointPoseMemory.ElbowL]);
                    changed |= Admit(drawn, JointPoseMemory.WristR,
                        drawn[JointPoseMemory.ElbowR] && HandDrawn(drawn, false));
                    changed |= Admit(drawn, JointPoseMemory.ElbowR,
                        drawn[JointPoseMemory.ShoulderR] && drawn[JointPoseMemory.WristR]);
                    changed |= Admit(drawn, JointPoseMemory.ShoulderR,
                        drawn[JointPoseMemory.SpineShoulder] && drawn[JointPoseMemory.ElbowR]);
                    changed |= Admit(drawn, JointPoseMemory.Neck,
                        drawn[JointPoseMemory.SpineShoulder] && drawn[JointPoseMemory.Head]);
                    changed |= Admit(drawn, JointPoseMemory.SpineShoulder,
                        (drawn[JointPoseMemory.Neck] || drawn[JointPoseMemory.Head]) &&
                        (drawn[JointPoseMemory.ShoulderL] || drawn[JointPoseMemory.ShoulderR]));
                    changed |= Admit(drawn, JointPoseMemory.SpineMid,
                        drawn[JointPoseMemory.SpineShoulder] &&
                        drawn[JointPoseMemory.ShoulderL] && drawn[JointPoseMemory.ShoulderR] &&
                        (drawn[JointPoseMemory.Neck] || drawn[JointPoseMemory.Head]));

                    // The four hand-end points are leaves: they are grown from a
                    // drawn hand because they carry no servo channel, and a hand
                    // without them still draws.
                    AdmitLeaves(drawn);
                    ApplyProfile(drawn, profile);
                    if (!changed)
                        break;
                }
                AdmitLeaves(drawn);
            }

            // Accept the frame as soon as one joint other than a lone spine is
            // drawn. The anchor is no longer an admission requirement.
            bool anyDrawn = false;
            for (int i = 0; i < JointPoseMemory.Count; i++)
            {
                if (!drawn[i])
                    continue;
                if (i == JointPoseMemory.SpineShoulder || i == JointPoseMemory.SpineMid)
                    continue;
                anyDrawn = true;
                break;
            }
            if (!anyDrawn)
                return null;

            // Which way the body faces, used for the shoulder line and the hand
            // fallbacks. A real shoulder pair is the only honest source.
            Vector3 lateral = reported[JointPoseMemory.ShoulderL] &&
                              reported[JointPoseMemory.ShoulderR]
                ? SafeDirection(pos[JointPoseMemory.ShoulderR] - pos[JointPoseMemory.ShoulderL], worldRight)
                : worldRight;

            // ------------------------------------------------------------------
            // Positions of the drawn but unreported joints. Each one is estimated
            // from the joints that were measured, at the bone lengths this body
            // actually has, so an estimated elbow sits where an elbow of that arm
            // can reach instead of on the straight line between its neighbours.
            // ------------------------------------------------------------------
            RememberLengths(memory, pos, reported);

            if (drawn[JointPoseMemory.SpineShoulder] && !reported[JointPoseMemory.SpineShoulder])
            {
                if (reported[JointPoseMemory.Neck])
                    pos[JointPoseMemory.SpineShoulder] = pos[JointPoseMemory.Neck] - up * 0.18f;
                else if (reported[JointPoseMemory.Head])
                    pos[JointPoseMemory.SpineShoulder] = pos[JointPoseMemory.Head] - up * 0.40f;
                else if (reported[JointPoseMemory.ShoulderL])
                    pos[JointPoseMemory.SpineShoulder] = pos[JointPoseMemory.ShoulderL] + worldRight * 0.18f;
                else if (reported[JointPoseMemory.ShoulderR])
                    pos[JointPoseMemory.SpineShoulder] = pos[JointPoseMemory.ShoulderR] - worldRight * 0.18f;
            }

            if (drawn[JointPoseMemory.SpineMid] && !reported[JointPoseMemory.SpineMid])
                pos[JointPoseMemory.SpineMid] = pos[JointPoseMemory.SpineShoulder] - up * 0.16f;

            if (drawn[JointPoseMemory.Neck] && !reported[JointPoseMemory.Neck])
                pos[JointPoseMemory.Neck] = pos[JointPoseMemory.SpineShoulder] + up * 0.18f;

            // Every drawn joint the sensor did not report starts from its coast,
            // so the geometric estimates below always have a placed neighbour to
            // measure against. Those estimates then overwrite this with a bone
            // intersection whenever both of their own anchors are there, which is
            // the better answer and the one that was already shipping.
            PlaceCoasted(memory, nowTick, pos, drawn, reported, true);
            PlaceCoasted(memory, nowTick, pos, drawn, reported, false);

            ResolveArm(memory, nowTick, pos, drawn, reported, true, lateral, up);
            ResolveArm(memory, nowTick, pos, drawn, reported, false, lateral, up);

            // A coast has no idea where the shoulder is, so every coasted arm
            // joint is pulled back onto this body's own bone length before
            // anything reads it.
            ProjectCoasted(memory, pos, drawn, reported, true);
            ProjectCoasted(memory, pos, drawn, reported, false);

            // Latch the thumb side from a real, open, camera-facing hand before
            // the leaves are placed, so a fresh latch orients them this frame.
            LatchThumbSide(memory, pos, reported, true,
                           body.WristLOrientation, body.WristLOrientationValid);
            LatchThumbSide(memory, pos, reported, false,
                           body.WristROrientation, body.WristROrientationValid);

            PlaceLeaves(memory, nowTick, pos, drawn, reported, true, lateral, worldFront, up,
                        body.WristLOrientation, body.WristLOrientationValid);
            PlaceLeaves(memory, nowTick, pos, drawn, reported, false, lateral, worldFront, up,
                        body.WristROrientation, body.WristROrientationValid);

            MainJoints s = new MainJoints();
            s.SpineShoulder = pos[JointPoseMemory.SpineShoulder];
            s.SpineMid = pos[JointPoseMemory.SpineMid];
            s.Neck = pos[JointPoseMemory.Neck];
            s.Head = pos[JointPoseMemory.Head];
            s.ShoulderL = pos[JointPoseMemory.ShoulderL];
            s.ElbowL = pos[JointPoseMemory.ElbowL];
            s.WristL = pos[JointPoseMemory.WristL];
            s.HandL = pos[JointPoseMemory.HandL];
            s.ShoulderR = pos[JointPoseMemory.ShoulderR];
            s.ElbowR = pos[JointPoseMemory.ElbowR];
            s.WristR = pos[JointPoseMemory.WristR];
            s.HandR = pos[JointPoseMemory.HandR];
            s.HandTipL = pos[JointPoseMemory.HandTipL];
            s.ThumbL = pos[JointPoseMemory.ThumbL];
            s.HandTipR = pos[JointPoseMemory.HandTipR];
            s.ThumbR = pos[JointPoseMemory.ThumbR];

            s.SpineValid = reported[JointPoseMemory.SpineShoulder];
            s.SpineMidValid = reported[JointPoseMemory.SpineMid];
            s.NeckValid = reported[JointPoseMemory.Neck];
            s.HeadValid = reported[JointPoseMemory.Head];
            s.ShoulderLValid = reported[JointPoseMemory.ShoulderL];
            s.ElbowLValid = reported[JointPoseMemory.ElbowL];
            s.WristLValid = reported[JointPoseMemory.WristL];
            s.HandLValid = reported[JointPoseMemory.HandL];
            s.ShoulderRValid = reported[JointPoseMemory.ShoulderR];
            s.ElbowRValid = reported[JointPoseMemory.ElbowR];
            s.WristRValid = reported[JointPoseMemory.WristR];
            s.HandRValid = reported[JointPoseMemory.HandR];
            s.HandTipLValid = reported[JointPoseMemory.HandTipL];
            s.ThumbLValid = reported[JointPoseMemory.ThumbL];
            s.HandTipRValid = reported[JointPoseMemory.HandTipR];
            s.ThumbRValid = reported[JointPoseMemory.ThumbR];

            s.ElbowLInferred = inferred[JointPoseMemory.ElbowL];
            s.WristLInferred = inferred[JointPoseMemory.WristL];
            s.HandLInferred = inferred[JointPoseMemory.HandL];
            s.HandTipLInferred = inferred[JointPoseMemory.HandTipL];
            s.ThumbLInferred = inferred[JointPoseMemory.ThumbL];
            s.ElbowRInferred = inferred[JointPoseMemory.ElbowR];
            s.WristRInferred = inferred[JointPoseMemory.WristR];
            s.HandRInferred = inferred[JointPoseMemory.HandR];
            s.HandTipRInferred = inferred[JointPoseMemory.HandTipR];
            s.ThumbRInferred = inferred[JointPoseMemory.ThumbR];

            int drawnCount = 0;
            int measuredCount = 0;
            for (int i = 0; i < JointPoseMemory.Count; i++)
            {
                s._drawable[i] = drawn[i];
                s._computed[i] = drawn[i] && !reported[i];
                if (drawn[i])
                    drawnCount++;
                if (reported[i])
                    measuredCount++;
            }
            s.DrawnCount = drawnCount;
            s.MeasuredCount = measuredCount;

            // Remember only what the sensor really reported, so a completed joint
            // can never feed the hold window as if it were measured.
            for (int i = 0; i < JointPoseMemory.Count; i++)
            {
                if (reported[i])
                    RememberReported(memory, i, pos[i], nowTick);
            }

            // The seed is latched, so the arm stays known to have been shown even
            // when the wrist is out of frame for longer than the hold window.
            if (reported[JointPoseMemory.WristL] && memory != null)
                memory.MarkWristSeeded(true);
            if (reported[JointPoseMemory.WristR] && memory != null)
                memory.MarkWristSeeded(false);

            Vector3 thumbAxisL = Vector3.Zero, thumbAxisR = Vector3.Zero;
            s.WristSeedL = reported[JointPoseMemory.WristL] ||
                           (memory != null && memory.IsWristSeeded(true));
            s.WristSeedR = reported[JointPoseMemory.WristR] ||
                           (memory != null && memory.IsWristSeeded(false));
            s.HandSideL = memory != null && memory.HasThumbSide(true);
            s.HandSideR = memory != null && memory.HasThumbSide(false);
            s.HandSideAxisLValid = memory != null &&
                memory.TryGetThumbSide(true, body.WristLOrientation,
                                       body.WristLOrientationValid, out thumbAxisL);
            s.HandSideAxisRValid = memory != null &&
                memory.TryGetThumbSide(false, body.WristROrientation,
                                       body.WristROrientationValid, out thumbAxisR);
            s.HandSideAxisL = thumbAxisL;
            s.HandSideAxisR = thumbAxisR;

            s.Partial = HasComputed(s);
            s.CoverageText = string.Format("neck {0}/2  L {1}/4  R {2}/4",
                (reported[JointPoseMemory.Neck] ? 1 : 0) + (reported[JointPoseMemory.Head] ? 1 : 0),
                (reported[JointPoseMemory.ShoulderL] ? 1 : 0) + (reported[JointPoseMemory.ElbowL] ? 1 : 0) +
                (reported[JointPoseMemory.WristL] ? 1 : 0) + (reported[JointPoseMemory.HandL] ? 1 : 0),
                (reported[JointPoseMemory.ShoulderR] ? 1 : 0) + (reported[JointPoseMemory.ElbowR] ? 1 : 0) +
                (reported[JointPoseMemory.WristR] ? 1 : 0) + (reported[JointPoseMemory.HandR] ? 1 : 0));

            // Wrist orientation travels with the measured frame. Raw only: the
            // sensor never completes an orientation, so there is nothing to infer.
            s.WristLOrientation = body.WristLOrientation;
            s.WristLOrientationValid = body.WristLOrientationValid &&
                ServoOutputGuard.Finite(body.WristLOrientation.LengthSquared());
            s.WristROrientation = body.WristROrientation;
            s.WristROrientationValid = body.WristROrientationValid &&
                ServoOutputGuard.Finite(body.WristROrientation.LengthSquared());
            s.ElbowLOrientation = body.ElbowLOrientation;
            s.ElbowLOrientationValid = body.ElbowLOrientationValid &&
                ServoOutputGuard.Finite(body.ElbowLOrientation.LengthSquared());
            s.ElbowROrientation = body.ElbowROrientation;
            s.ElbowROrientationValid = body.ElbowROrientationValid &&
                ServoOutputGuard.Finite(body.ElbowROrientation.LengthSquared());

            // Face orientation is optional. A missing face holds the neck, the
            // same way the standalone neck build holds when the face drops.
            if (face != null)
            {
                s.FaceConfidence = face.FaceConfidence;
                s.HeadRollDeg = face.HeadRollDeg;
                s.HeadRollValid = face.HeadRollValid;
                s.FaceQuaternion = face.Quaternion;
                s.FaceOrientationValid = face.OrientationValid &&
                    ServoOutputGuard.Finite(face.Quaternion.LengthSquared());
            }

            // Calibration is measured-only, like every other channel gate: an
            // inferred joint is the sensor's guess and a completed joint is ours,
            // so neither can anchor a neutral pose. The torso must be measured in
            // particular, because TorsoAxes falls back to camera axes otherwise,
            // which would calibrate against the camera instead of the body.
            bool neckChainReady = reported[JointPoseMemory.Neck] && reported[JointPoseMemory.Head];
            bool leftChainReady = reported[JointPoseMemory.ShoulderL] &&
                                  reported[JointPoseMemory.ElbowL] &&
                                  reported[JointPoseMemory.WristL];
            bool rightChainReady = reported[JointPoseMemory.ShoulderR] &&
                                   reported[JointPoseMemory.ElbowR] &&
                                   reported[JointPoseMemory.WristR];

            bool neckActive = profile.NeckActive;
            bool leftActive = profile.LeftActive;
            bool rightActive = profile.RightActive;

            s.CalibrationReady =
                reported[JointPoseMemory.SpineShoulder] && reported[JointPoseMemory.SpineMid] &&
                (!neckActive || neckChainReady) &&
                (!leftActive || leftChainReady) &&
                (!rightActive || rightChainReady);

            // Readiness is measurement-only now, so an exact pose is simply a
            // ready one: there is no inferred joint left to subtract.
            s.CalibrationExact = s.CalibrationReady;

            s.RangeMetres = body.Range;
            s.RangeQuality = body.RangeQuality;
            s.Clipped = body.Clipped;
            s.SpikeCount = spikeCount;

            StringBuilder report = new StringBuilder();
            report.Append("spine ").Append(JointMark(reported[JointPoseMemory.SpineShoulder], inferred[JointPoseMemory.SpineShoulder], s._drawable[JointPoseMemory.SpineShoulder]))
                  .Append("  mid ").Append(JointMark(reported[JointPoseMemory.SpineMid], inferred[JointPoseMemory.SpineMid], s._drawable[JointPoseMemory.SpineMid]));
            if (neckActive)
                report.Append("  neck ").Append(JointMark(reported[JointPoseMemory.Neck], inferred[JointPoseMemory.Neck], s._drawable[JointPoseMemory.Neck]))
                      .Append("  head ").Append(JointMark(reported[JointPoseMemory.Head], inferred[JointPoseMemory.Head], s._drawable[JointPoseMemory.Head]));
            if (leftActive)
                report.Append("  L sh ").Append(JointMark(reported[JointPoseMemory.ShoulderL], inferred[JointPoseMemory.ShoulderL], s._drawable[JointPoseMemory.ShoulderL]))
                      .Append(" el ").Append(JointMark(reported[JointPoseMemory.ElbowL], inferred[JointPoseMemory.ElbowL], s._drawable[JointPoseMemory.ElbowL]))
                      .Append(" wr ").Append(JointMark(reported[JointPoseMemory.WristL], inferred[JointPoseMemory.WristL], s._drawable[JointPoseMemory.WristL]));
            if (rightActive)
                report.Append("  R sh ").Append(JointMark(reported[JointPoseMemory.ShoulderR], inferred[JointPoseMemory.ShoulderR], s._drawable[JointPoseMemory.ShoulderR]))
                      .Append(" el ").Append(JointMark(reported[JointPoseMemory.ElbowR], inferred[JointPoseMemory.ElbowR], s._drawable[JointPoseMemory.ElbowR]))
                      .Append(" wr ").Append(JointMark(reported[JointPoseMemory.WristR], inferred[JointPoseMemory.WristR], s._drawable[JointPoseMemory.WristR]));
            s.TrackingReport = report.ToString();

            return s;
        }

        /// <summary>
        /// Copies one raw joint into the working arrays. Only a measured joint is
        /// reported; an inferred one is carried as a hint, and a joint the sensor
        /// dropped is neither. The position is always the one the body frame
        /// carried, so an estimate can start from it when it has nothing better.
        /// </summary>
        private static void AddJoint(BodyJoint joint, int index, Vector3[] pos,
                                     bool[] reported, bool[] inferred)
        {
            Vector3 p = joint.Position;
            bool finite = ServoOutputGuard.Finite(p.X) && ServoOutputGuard.Finite(p.Y) &&
                          ServoOutputGuard.Finite(p.Z);
            pos[index] = finite ? p : Vector3.Zero;
            reported[index] = finite && joint.Measured;
            inferred[index] = finite && joint.Inferred;
        }

        /// <summary>True when that side has a drawn hand or hand end.</summary>
        private static bool HandDrawn(bool[] drawn, bool left)
        {
            return left
                ? drawn[JointPoseMemory.HandL] || drawn[JointPoseMemory.HandTipL] || drawn[JointPoseMemory.ThumbL]
                : drawn[JointPoseMemory.HandR] || drawn[JointPoseMemory.HandTipR] || drawn[JointPoseMemory.ThumbR];
        }

        /// <summary>Grows the drawn set by one joint, reporting whether it grew.</summary>
        private static bool Admit(bool[] drawn, int index, bool allowed)
        {
            if (drawn[index] || !allowed)
                return false;
            drawn[index] = true;
            return true;
        }

        /// <summary>
        /// Grows the drawn set by one joint the sensor has stopped reporting,
        /// while that joint's coast is fresh and the joint it hangs from is still
        /// drawn. The attachment is what keeps a coasted limb on the body: a
        /// joint with nothing to hang from is not drawn, however fresh its guess.
        /// </summary>
        private static bool AdmitCoasted(JointPoseMemory memory, int nowTick, bool[] drawn,
                                         int index, bool attached)
        {
            if (drawn[index] || !attached || memory == null)
                return false;

            Vector3 coasted;
            if (!memory.TryCoast(index, nowTick, out coasted))
                return false;

            drawn[index] = true;
            return true;
        }

        /// <summary>
        /// Writes the coasted position of every drawn arm joint the sensor did not
        /// report. The geometric estimates run after this and replace it wherever
        /// they can: a coast is what is left when the bones either side of the
        /// joint are not both there to intersect.
        /// </summary>
        private static void PlaceCoasted(JointPoseMemory memory, int nowTick, Vector3[] pos,
                                         bool[] drawn, bool[] reported, bool left)
        {
            if (memory == null)
                return;

            PlaceCoastedJoint(memory, nowTick, pos, drawn, reported,
                              left ? JointPoseMemory.ShoulderL : JointPoseMemory.ShoulderR);
            PlaceCoastedJoint(memory, nowTick, pos, drawn, reported,
                              left ? JointPoseMemory.ElbowL : JointPoseMemory.ElbowR);
            PlaceCoastedJoint(memory, nowTick, pos, drawn, reported,
                              left ? JointPoseMemory.WristL : JointPoseMemory.WristR);
            PlaceCoastedJoint(memory, nowTick, pos, drawn, reported,
                              left ? JointPoseMemory.HandL : JointPoseMemory.HandR);
        }

        private static void PlaceCoastedJoint(JointPoseMemory memory, int nowTick, Vector3[] pos,
                                              bool[] drawn, bool[] reported, int index)
        {
            if (!drawn[index] || reported[index])
                return;

            Vector3 coasted;
            if (memory.TryCoast(index, nowTick, out coasted))
                pos[index] = coasted;
        }

        /// <summary>
        /// Keeps a coasted arm joint on this body's bone. A constant-velocity guess
        /// does not know where the shoulder is, so over a few frames it can drift
        /// off the forearm; the position is pulled back to within 10 % of the
        /// measured bone length, and a joint already inside that band is left
        /// exactly where the estimate put it. That is the Tobit idea without the
        /// censored-distribution machinery - the bones decide where a joint may
        /// be, not only where the sensor last saw it - and it is why a coast can
        /// be drawn straight into the IK solver's neighbours without stretching
        /// the arm the solver measures.
        /// </summary>
        private static void ProjectCoasted(JointPoseMemory memory, Vector3[] pos,
                                           bool[] drawn, bool[] reported, bool left)
        {
            if (memory == null)
                return;

            int shoulder = left ? JointPoseMemory.ShoulderL : JointPoseMemory.ShoulderR;
            int elbow = left ? JointPoseMemory.ElbowL : JointPoseMemory.ElbowR;
            int wrist = left ? JointPoseMemory.WristL : JointPoseMemory.WristR;
            int hand = left ? JointPoseMemory.HandL : JointPoseMemory.HandR;

            ProjectOntoBone(pos, drawn, reported, elbow, shoulder,
                            memory.LengthOr(left, JointPoseMemory.SegmentUpperArm, 0.28f));
            ProjectOntoBone(pos, drawn, reported, wrist, elbow,
                            memory.LengthOr(left, JointPoseMemory.SegmentForearm, 0.26f));
            ProjectOntoBone(pos, drawn, reported, hand, wrist,
                            memory.LengthOr(left, JointPoseMemory.SegmentHand, 0.09f));
        }

        private static void ProjectOntoBone(Vector3[] pos, bool[] drawn, bool[] reported,
                                            int joint, int parent, float length)
        {
            if (!drawn[joint] || reported[joint] || !drawn[parent] || length < 0.02f)
                return;

            Vector3 offset = pos[joint] - pos[parent];
            float distance = offset.Length();
            if (distance < 1e-4f)
                return;

            float high = length * 1.1f;
            float low = length * 0.9f;
            if (distance > high)
                pos[joint] = pos[parent] + offset * (high / distance);
            else if (distance > low)
                return;
            else
                pos[joint] = pos[parent] + offset * (low / distance);
        }

        /// <summary>
        /// The hand-end points are leaves, so they are drawn whenever their hand
        /// is. They carry no servo channel and are placed with the measured hand
        /// length in <see cref="PlaceLeaves"/>.
        /// </summary>
        private static void AdmitLeaves(bool[] drawn)
        {
            if (drawn[JointPoseMemory.HandL])
            {
                drawn[JointPoseMemory.HandTipL] = true;
                drawn[JointPoseMemory.ThumbL] = true;
            }
            if (drawn[JointPoseMemory.HandR])
            {
                drawn[JointPoseMemory.HandTipR] = true;
                drawn[JointPoseMemory.ThumbR] = true;
            }
        }

        /// <summary>
        /// Applies the runtime profile to the drawn set: a part the operator
        /// excluded can neither seed the growth nor be grown into it.
        /// </summary>
        private static void ApplyProfile(bool[] drawn, ScopeProfile profile)
        {
            if (!profile.NeckActive)
            {
                drawn[JointPoseMemory.Neck] = false;
                drawn[JointPoseMemory.Head] = false;
            }
            if (!profile.LeftActive)
            {
                drawn[JointPoseMemory.ShoulderL] = false;
                drawn[JointPoseMemory.ElbowL] = false;
                drawn[JointPoseMemory.WristL] = false;
                drawn[JointPoseMemory.HandL] = false;
                drawn[JointPoseMemory.HandTipL] = false;
                drawn[JointPoseMemory.ThumbL] = false;
            }
            if (!profile.RightActive)
            {
                drawn[JointPoseMemory.ShoulderR] = false;
                drawn[JointPoseMemory.ElbowR] = false;
                drawn[JointPoseMemory.WristR] = false;
                drawn[JointPoseMemory.HandR] = false;
                drawn[JointPoseMemory.HandTipR] = false;
                drawn[JointPoseMemory.ThumbR] = false;
            }
        }

        /// <summary>
        /// Places the drawn joints of one arm that the sensor did not report.
        ///
        /// The elbow is the intersection of two spheres: one of radius upper-arm
        /// length about the shoulder, one of radius forearm length about the wrist.
        /// Both intersections are valid - the elbow can bend either way - so the
        /// side the elbow was last measured on picks one, and the arm does not flip
        /// through itself. The wrist is solved the same way between the elbow and
        /// the hand. The shoulder mirrors the other one about the spine when that
        /// one is drawn, so the torso keeps its width and its roll.
        /// </summary>
        private static void ResolveArm(JointPoseMemory memory, int nowTick, Vector3[] pos,
                                       bool[] drawn, bool[] reported, bool left,
                                       Vector3 lateral, Vector3 up)
        {
            int shoulder = left ? JointPoseMemory.ShoulderL : JointPoseMemory.ShoulderR;
            int elbow = left ? JointPoseMemory.ElbowL : JointPoseMemory.ElbowR;
            int wrist = left ? JointPoseMemory.WristL : JointPoseMemory.WristR;
            int hand = left ? JointPoseMemory.HandL : JointPoseMemory.HandR;
            int otherShoulder = left ? JointPoseMemory.ShoulderR : JointPoseMemory.ShoulderL;

            float upper = memory != null
                ? memory.LengthOr(left, JointPoseMemory.SegmentUpperArm, 0.28f) : 0.28f;
            float fore = memory != null
                ? memory.LengthOr(left, JointPoseMemory.SegmentForearm, 0.26f) : 0.26f;
            float palm = memory != null
                ? memory.LengthOr(left, JointPoseMemory.SegmentHand, 0.09f) : 0.09f;

            if (drawn[shoulder] && !reported[shoulder])
            {
                if (drawn[otherShoulder])
                    pos[shoulder] = pos[JointPoseMemory.SpineShoulder] * 2f - pos[otherShoulder];
                else
                    pos[shoulder] = pos[JointPoseMemory.SpineShoulder] +
                                    lateral * (left ? -0.18f : 0.18f);
            }

            if (drawn[elbow] && !reported[elbow])
            {
                Vector3 estimate;
                if (EstimateBetween(pos[shoulder], upper, pos[wrist], fore,
                                    BranchHint(memory, nowTick, elbow, up), out estimate))
                    pos[elbow] = estimate;
            }

            if (drawn[wrist] && !reported[wrist])
            {
                Vector3 estimate;
                if (EstimateBetween(pos[elbow], fore, pos[hand], palm,
                                    BranchHint(memory, nowTick, wrist, up), out estimate))
                    pos[wrist] = estimate;
            }
        }

        /// <summary>
        /// Places a joint the sensor did not report at the point where a measured
        /// bone length from each of its two drawn neighbours meets. The two
        /// solutions lie on one circle around the chord between them; the hint picks
        /// the branch, so the joint stays on the side it was last measured on.
        /// Beyond full stretch or inside the fold limit the joint lies on the chord.
        /// </summary>
        private static bool EstimateBetween(Vector3 from, float fromLength,
                                            Vector3 to, float toLength,
                                            Vector3 hint, out Vector3 estimated)
        {
            estimated = from;
            Vector3 chord = to - from;
            float distance = chord.Length();
            if (distance < 1e-4f || fromLength < 0.02f || toLength < 0.02f)
                return false;

            Vector3 axis = chord / distance;
            float reach = fromLength + toLength;
            float fold = Math.Abs(fromLength - toLength);

            // Straight or folded: the only positions left are along the chord.
            if (distance >= reach - 1e-3f || distance <= fold + 1e-3f)
            {
                estimated = from + axis * fromLength;
                return true;
            }

            float along = (fromLength * fromLength - toLength * toLength + distance * distance) /
                          (2f * distance);
            float across = (float)Math.Sqrt(Math.Max(0f, fromLength * fromLength - along * along));

            // The hint's component square to the chord is the bend direction.
            Vector3 bend = hint - axis * Vector3.Dot(hint, axis);
            if (bend.LengthSquared() < 1e-6f)
                bend = Vector3.Cross(axis, new Vector3(0f, 1f, 0f));
            if (bend.LengthSquared() < 1e-6f)
                bend = Vector3.Cross(axis, new Vector3(1f, 0f, 0f));
            if (bend.LengthSquared() < 1e-6f)
                return false;

            estimated = from + axis * along + Vector3.Normalize(bend) * across;
            return true;
        }

        /// <summary>
        /// Which side of the chord to bend toward. The joint's own last measurement
        /// is the only evidence of the plane the arm was in, so it is used while it
        /// is fresh; otherwise the joint is bent downward, the natural rest side of
        /// both the elbow and the wrist.
        /// </summary>
        private static Vector3 BranchHint(JointPoseMemory memory, int nowTick, int index,
                                          Vector3 up)
        {
            Vector3 last;
            if (memory != null && memory.TryGet(index, nowTick, out last))
                return last;
            return -up;
        }

        /// <summary>
        /// Learns this body's bone lengths whenever a whole bone is measured, so an
        /// estimate is built on the operator's arm instead of a default.
        /// </summary>
        private static void RememberLengths(JointPoseMemory memory, Vector3[] pos, bool[] reported)
        {
            if (memory == null)
                return;

            RememberLength(memory, pos, reported, true, JointPoseMemory.SegmentUpperArm,
                           JointPoseMemory.ShoulderL, JointPoseMemory.ElbowL);
            RememberLength(memory, pos, reported, true, JointPoseMemory.SegmentForearm,
                           JointPoseMemory.ElbowL, JointPoseMemory.WristL);
            RememberLength(memory, pos, reported, true, JointPoseMemory.SegmentHand,
                           JointPoseMemory.WristL, JointPoseMemory.HandL);
            RememberLength(memory, pos, reported, false, JointPoseMemory.SegmentUpperArm,
                           JointPoseMemory.ShoulderR, JointPoseMemory.ElbowR);
            RememberLength(memory, pos, reported, false, JointPoseMemory.SegmentForearm,
                           JointPoseMemory.ElbowR, JointPoseMemory.WristR);
            RememberLength(memory, pos, reported, false, JointPoseMemory.SegmentHand,
                           JointPoseMemory.WristR, JointPoseMemory.HandR);
        }

        private static void RememberLength(JointPoseMemory memory, Vector3[] pos, bool[] reported,
                                           bool left, int segment, int from, int to)
        {
            if (!reported[from] || !reported[to])
                return;
            memory.RememberLength(left, segment, Vector3.Distance(pos[from], pos[to]));
        }

        /// <summary>
        /// Places the hand tip and thumb of a drawn hand. The measured hand is the
        /// anchor; the thumb uses the latched palm direction when one exists, so an
        /// unexpanded hand does not flip it across the palm.
        /// </summary>
        private static void PlaceLeaves(JointPoseMemory memory, int nowTick, Vector3[] pos,
                                        bool[] drawn, bool[] reported, bool left,
                                        Vector3 lateral, Vector3 worldFront, Vector3 up,
                                        Quaternion wristOrientation, bool wristValid)
        {
            int wrist = left ? JointPoseMemory.WristL : JointPoseMemory.WristR;
            int hand = left ? JointPoseMemory.HandL : JointPoseMemory.HandR;
            int tip = left ? JointPoseMemory.HandTipL : JointPoseMemory.HandTipR;
            int thumb = left ? JointPoseMemory.ThumbL : JointPoseMemory.ThumbR;

            if (!drawn[hand])
                return;

            // The hand bone's own direction, from the wrist when it is drawn. With
            // no wrist the forearm line is unknown, so the hand points down.
            Vector3 along = drawn[wrist]
                ? SafeDirection(pos[hand] - pos[wrist], -up)
                : -up;

            // A reported hand-end point at the wrong distance from the hand is a
            // mis-tracked joint, not a new pose: repair it in place rather than let
            // the marker jump to it. The bands are the measured range - tip 0.075
            // to 0.083 m from the hand, thumb 0.043 to 0.070.
            if (drawn[tip] && (!reported[tip] ||
                !WithinRange(pos[tip] - pos[hand], 0.05f, 0.13f)))
                pos[tip] = pos[hand] + along * 0.075f;

            if (!drawn[thumb])
                return;

            Vector3 axis = Vector3.Zero;
            bool thumbKnown = memory != null &&
                memory.TryGetThumbSide(left, wristOrientation, wristValid, out axis);
            if (!reported[thumb] ||
                !WithinRange(pos[thumb] - pos[hand], 0.03f, 0.10f))
            {
                pos[thumb] = thumbKnown
                    ? pos[hand] + axis * 0.055f
                    : pos[hand] + lateral * (left ? -0.055f : 0.055f);
            }
        }

        /// <summary>True when a vector's length sits inside the plausible band.</summary>
        private static bool WithinRange(Vector3 v, float min, float max)
        {
            float length = v.Length();
            return length >= min && length <= max;
        }

        /// <summary>
        /// Latches the thumb side from one open, camera-facing palm. This is the
        /// confirmation the operator gives when the arm is first shown: until it
        /// happens the arm still draws, but its side is reported as unconfirmed.
        /// </summary>
        private static void LatchThumbSide(JointPoseMemory memory, Vector3[] pos,
                                           bool[] reported, bool left,
                                           Quaternion wristOrientation, bool wristValid)
        {
            if (memory == null)
                return;

            int wrist = left ? JointPoseMemory.WristL : JointPoseMemory.WristR;
            int hand = left ? JointPoseMemory.HandL : JointPoseMemory.HandR;
            int tip = left ? JointPoseMemory.HandTipL : JointPoseMemory.HandTipR;
            int thumb = left ? JointPoseMemory.ThumbL : JointPoseMemory.ThumbR;

            if (!reported[wrist] || !reported[hand] || !reported[tip] || !reported[thumb])
            {
                memory.ResetThumbCandidate(left);
                return;
            }

            // Open hand, palm facing the camera, thumb clearly away from the
            // fingers. PalmFacesCamera checks the thumb/tip separation; the
            // extra distance rejects a fist whose tip sits on the palm centre.
            if (!PalmFacesCamera(pos[wrist], pos[tip], pos[thumb]) ||
                Vector3.Distance(pos[tip], pos[hand]) < 0.04f)
            {
                memory.ResetThumbCandidate(left);
                return;
            }

            Vector3 candidate;
            if (!ThumbSideAxis(pos[wrist], pos[hand], pos[thumb], out candidate))
            {
                memory.ResetThumbCandidate(left);
                return;
            }

            // The side is confirmed only after five consecutive agreeing frames,
            // so one mis-tracked thumb cannot latch it.
            if (!memory.ConfirmThumbSide(left, candidate))
                return;

            bool hasLatch = memory.HasThumbSide(left);
            Vector3 axis = Vector3.Zero;
            bool haveAxis = memory.TryGetThumbSide(
                left, wristOrientation, wristValid, out axis);

            // First good open palm latches the side. Afterwards only a candidate
            // that is clearly the other side (beyond 150 degrees) replaces it;
            // ordinary thumb jitter and 25-degree drift never re-latch.
            if (!hasLatch)
            {
                memory.LatchThumbSide(left, candidate, wristOrientation, wristValid);
            }
            else if (haveAxis && Vector3.Dot(candidate, axis) < -0.8660f)
            {
                memory.LatchThumbSide(left, candidate, wristOrientation, wristValid);
            }
        }

        /// <summary>
        /// True when the palm is open and roughly parallel to the image plane, so
        /// the thumb side is readable. A closed or edge-on hand fails the check.
        /// </summary>
        private static bool PalmFacesCamera(Vector3 wrist, Vector3 handTip, Vector3 thumb)
        {
            if (Vector3.Distance(handTip, thumb) < 0.045f)
                return false;

            Vector3 normal = Vector3.Cross(handTip - wrist, thumb - wrist);
            float length = normal.Length();
            if (length < 1e-5f)
                return false;
            return Math.Abs(normal.Z) / length >= 0.5f;
        }

        /// <summary>
        /// Unit vector from the hand to the thumb side, with the hand-bone
        /// component removed, so it describes the palm direction only.
        /// </summary>
        private static bool ThumbSideAxis(Vector3 wrist, Vector3 hand, Vector3 thumb,
                                          out Vector3 axis)
        {
            axis = Vector3.Zero;
            Vector3 bone = SafeDirection(hand - wrist, new Vector3(0f, 0f, 1f));
            axis = thumb - hand;
            axis -= Vector3.Dot(axis, bone) * bone;
            float length = axis.Length();
            if (length < 1e-4f)
                return false;
            axis /= length;
            return true;
        }

        private static void RememberReported(JointPoseMemory memory, int index, Vector3 position, int tick)
        {
            if (memory != null)
                memory.Remember(index, position, tick);
        }

        private static bool HasComputed(MainJoints s)
        {
            // Only the twelve solved joints decide the "partial" status; the
            // four hand-end points are display extras and do not change tracking
            // quality.
            for (int i = 0; i < 12; i++)
            {
                if (s._drawable[i] && s._computed[i])
                    return true;
            }
            return false;
        }

        public bool IsPibCalibrationPose()
        {
            return IsArmForward(true) && IsArmForward(false);
        }

        /// <summary>
        /// Calibration pose for a runtime profile. The integrated Advanced tab can
        /// enable any mix of neck and arm parts, so each active chain is checked.
        /// </summary>
        public bool IsCalibrationPose(ScopeProfile profile)
        {
            bool neckActive = profile.NeckActive;
            bool leftActive = profile.LeftActive;
            bool rightActive = profile.RightActive;

            if (!neckActive && !leftActive && !rightActive)
                return false;

            if (neckActive && !leftActive && !rightActive)
                return NeckValid && HeadValid;
            if (!neckActive && leftActive && !rightActive)
                return IsArmForward(true);
            if (!neckActive && !leftActive && rightActive)
                return IsArmForward(false);
            if (neckActive && leftActive && rightActive)
                return IsPibCalibrationPose();

            if (neckActive && !(NeckValid && HeadValid))
                return false;
            if (leftActive && !IsArmForward(true))
                return false;
            if (rightActive && !IsArmForward(false))
                return false;
            return true;
        }

        /// <summary>
        /// Exponential blend of two poses, used for optional PC-side smoothing.
        /// t = 0 keeps the old pose, t = 1 jumps to the new one.
        /// </summary>
        public static MainJoints Lerp(MainJoints from, MainJoints to, float t)
        {
            if (to == null)
                return from;
            if (from == null)
                return to;

            MainJoints s = new MainJoints();
            s.SpineShoulder = Blend(from, from.SpineShoulder, to, to.SpineShoulder, JointPoseMemory.SpineShoulder, t);
            s.SpineMid = Blend(from, from.SpineMid, to, to.SpineMid, JointPoseMemory.SpineMid, t);
            s.Neck = Blend(from, from.Neck, to, to.Neck, JointPoseMemory.Neck, t);
            s.Head = Blend(from, from.Head, to, to.Head, JointPoseMemory.Head, t);
            s.ShoulderL = Blend(from, from.ShoulderL, to, to.ShoulderL, JointPoseMemory.ShoulderL, t);
            s.ElbowL = Blend(from, from.ElbowL, to, to.ElbowL, JointPoseMemory.ElbowL, t);
            s.WristL = Blend(from, from.WristL, to, to.WristL, JointPoseMemory.WristL, t);
            s.HandL = Blend(from, from.HandL, to, to.HandL, JointPoseMemory.HandL, t);
            s.ShoulderR = Blend(from, from.ShoulderR, to, to.ShoulderR, JointPoseMemory.ShoulderR, t);
            s.ElbowR = Blend(from, from.ElbowR, to, to.ElbowR, JointPoseMemory.ElbowR, t);
            s.WristR = Blend(from, from.WristR, to, to.WristR, JointPoseMemory.WristR, t);
            s.HandR = Blend(from, from.HandR, to, to.HandR, JointPoseMemory.HandR, t);
            s.HandTipL = Blend(from, from.HandTipL, to, to.HandTipL, JointPoseMemory.HandTipL, t);
            s.ThumbL = Blend(from, from.ThumbL, to, to.ThumbL, JointPoseMemory.ThumbL, t);
            s.HandTipR = Blend(from, from.HandTipR, to, to.HandTipR, JointPoseMemory.HandTipR, t);
            s.ThumbR = Blend(from, from.ThumbR, to, to.ThumbR, JointPoseMemory.ThumbR, t);

            s.SpineValid = to.SpineValid;
            s.SpineMidValid = to.SpineMidValid;
            s.NeckValid = to.NeckValid;
            s.HeadValid = to.HeadValid;
            s.ShoulderLValid = to.ShoulderLValid;
            s.ElbowLValid = to.ElbowLValid;
            s.WristLValid = to.WristLValid;
            s.HandLValid = to.HandLValid;
            s.ShoulderRValid = to.ShoulderRValid;
            s.ElbowRValid = to.ElbowRValid;
            s.WristRValid = to.WristRValid;
            s.HandRValid = to.HandRValid;
            s.HandTipLValid = to.HandTipLValid;
            s.ThumbLValid = to.ThumbLValid;
            s.HandTipRValid = to.HandTipRValid;
            s.ThumbRValid = to.ThumbRValid;

            s.ElbowLInferred = to.ElbowLInferred;
            s.WristLInferred = to.WristLInferred;
            s.HandLInferred = to.HandLInferred;
            s.HandTipLInferred = to.HandTipLInferred;
            s.ThumbLInferred = to.ThumbLInferred;
            s.ElbowRInferred = to.ElbowRInferred;
            s.WristRInferred = to.WristRInferred;
            s.HandRInferred = to.HandRInferred;
            s.HandTipRInferred = to.HandTipRInferred;
            s.ThumbRInferred = to.ThumbRInferred;

            // Draw state and confidence follow the newest sample: a joint that is
            // missing now must not keep drawing its old position.
            Array.Copy(to._drawable, s._drawable, JointPoseMemory.Count);
            Array.Copy(to._computed, s._computed, JointPoseMemory.Count);
            s.Partial = to.Partial;
            s.CoverageText = to.CoverageText;
            s.DrawnCount = to.DrawnCount;
            s.MeasuredCount = to.MeasuredCount;
            s.RangeMetres = to.RangeMetres;
            s.RangeQuality = to.RangeQuality;
            s.Clipped = to.Clipped;
            s.SpikeCount = to.SpikeCount;
            s.WristSeedL = to.WristSeedL;
            s.WristSeedR = to.WristSeedR;
            s.HandSideL = to.HandSideL;
            s.HandSideR = to.HandSideR;

            // Confidence, roll and orientation follow the newest sample so a lost
            // face immediately stops contributing to the neck.
            s.HeadRollValid = to.HeadRollValid;
            s.FaceConfidence = to.HeadRollValid ? to.FaceConfidence : 0f;
            s.HeadRollDeg = to.HeadRollDeg;
            s.FaceQuaternion = to.FaceQuaternion;
            s.FaceOrientationValid = to.FaceOrientationValid;

            // Wrist orientation is measured-only; follow the newest sample.
            s.WristLOrientation = to.WristLOrientation;
            s.WristLOrientationValid = to.WristLOrientationValid;
            s.WristROrientation = to.WristROrientation;
            s.WristROrientationValid = to.WristROrientationValid;
            s.ElbowLOrientation = to.ElbowLOrientation;
            s.ElbowLOrientationValid = to.ElbowLOrientationValid;
            s.ElbowROrientation = to.ElbowROrientation;
            s.ElbowROrientationValid = to.ElbowROrientationValid;
            s.HandSideAxisL = to.HandSideAxisL;
            s.HandSideAxisLValid = to.HandSideAxisLValid;
            s.HandSideAxisR = to.HandSideAxisR;
            s.HandSideAxisRValid = to.HandSideAxisRValid;
            s.CalibrationReady = to.CalibrationReady;
            s.CalibrationExact = to.CalibrationExact;
            s.TrackingReport = to.TrackingReport;
            return s;
        }

        public Vector3[] ToArray()
        {
            return new Vector3[]
            {
                SpineShoulder, Neck, Head,
                ShoulderL, ElbowL, WristL, HandL,
                ShoulderR, ElbowR, WristR, HandR,
                SpineMid,
                HandTipL, ThumbL, HandTipR, ThumbR
            };
        }

        public bool[] ToValidityArray()
        {
            return new bool[]
            {
                SpineValid, NeckValid, HeadValid,
                ShoulderLValid, ElbowLValid, WristLValid, HandLValid,
                ShoulderRValid, ElbowRValid, WristRValid, HandRValid,
                SpineMidValid,
                HandTipLValid, ThumbLValid, HandTipRValid, ThumbRValid
            };
        }

        /// <summary>
        /// Joints that have a position worth drawing: reported or completed.
        /// In ToArray() order.
        /// </summary>
        public bool[] ToDrawableArray()
        {
            return (bool[])_drawable.Clone();
        }

        /// <summary>
        /// Joints drawn from a completed position rather than a measured one.
        /// In ToArray() order.
        /// </summary>
        public bool[] ToComputedArray()
        {
            return (bool[])_computed.Clone();
        }


        private bool IsArmForward(bool left)
        {
            bool shoulderValid = left ? ShoulderLValid : ShoulderRValid;
            bool elbowValid = left ? ElbowLValid : ElbowRValid;
            bool wristValid = left ? WristLValid : WristRValid;
            if (!shoulderValid || !elbowValid || !wristValid)
                return false;

            Vector3 shoulder = left ? ShoulderL : ShoulderR;
            Vector3 elbow = left ? ElbowL : ElbowR;
            Vector3 wrist = left ? WristL : WristR;

            Vector3 arm = wrist - shoulder;
            float armLength = arm.Length();
            if (armLength < 0.20f)
                return false;

            // The PIB shoulder needs an almost straight, level arm held
            // forward. A folded or drooping arm gives unusable joint axes.
            if (ElbowBendDeg(shoulder, elbow, wrist) > 30f)
                return false;
            if (DropBelowLevelDeg(arm, armLength) > MaxTposeDropDegrees)
                return false;

            Vector3 up = new Vector3(0f, 1f, 0f);
            Vector3 lateral = ShoulderR - ShoulderL;
            lateral.Y = 0f;
            float lateralLength = lateral.Length();
            lateral = lateralLength > 1e-6f ? lateral / lateralLength : new Vector3(1f, 0f, 0f);
            Vector3 forwardAxis = Vector3.Cross(lateral, up);
            float forwardLength = forwardAxis.Length();
            if (forwardLength > 1e-6f)
                forwardAxis /= forwardLength;
            float lateralComponent = Math.Abs(Vector3.Dot(arm, lateral));
            float forwardComponent = Math.Abs(Vector3.Dot(arm, forwardAxis));
            return forwardComponent > lateralComponent * 1.20f;
        }

        /// <summary>
        /// Angle between the upper arm and forearm; 0 is straight. Also used by
        /// the calibration prompt, so the gate and the message cannot disagree.
        /// </summary>
        public static float ElbowBendDeg(Vector3 shoulder, Vector3 elbow, Vector3 wrist)
        {
            Vector3 upper = elbow - shoulder;
            Vector3 fore = wrist - elbow;
            float length = upper.Length() * fore.Length();
            if (length < 1e-6f)
                return 0f;
            float dot = Vector3.Dot(upper, fore) / length;
            return (float)(Math.Acos(Math.Max(-1f, Math.Min(1f, dot))) * 180.0 / Math.PI);
        }

        /// <summary>Angle of a bone below the camera's level plane, in degrees.</summary>
        private static float DropBelowLevelDeg(Vector3 bone, float length)
        {
            if (length < 1e-6f)
                return 0f;
            float ratio = Math.Max(-1f, Math.Min(1f, Math.Abs(bone.Y) / length));
            return (float)(Math.Asin(ratio) * 180.0 / Math.PI);
        }

        /// <summary>T = measured, I = inferred guess, ~ = completed, - = missing.</summary>
        private static string JointMark(bool measured, bool inferred, bool drawable)
        {
            if (measured)
                return "T";
            if (inferred)
                return "I";
            return drawable ? "~" : "-";
        }

        private static Vector3 SafeDirection(Vector3 direction, Vector3 fallback)
        {
            float length = direction.Length();
            return length > 1e-6f ? direction / length : fallback;
        }

        private static Vector3 Blend(MainJoints from, Vector3 fromPosition, MainJoints to,
                                     Vector3 toPosition, int index, float t)
        {
            bool fromDrawable = from._drawable[index];
            bool toDrawable = to._drawable[index];
            if (!toDrawable)
                return fromDrawable ? fromPosition : toPosition;
            if (!fromDrawable)
                return toPosition;
            return Vector3.Lerp(fromPosition, toPosition, t);
        }
    }
}
