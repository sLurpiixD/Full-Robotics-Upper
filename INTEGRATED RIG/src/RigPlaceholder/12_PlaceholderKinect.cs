#if DEMO_PLACEHOLDER
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Numerics;
using Emgu.CV;
using Emgu.CV.Structure;
using ThreadingTimer = System.Threading.Timer;

namespace robotics_control
{
    /// <summary>
    /// Development-only Kinect replacement. It feeds an animated BodySnapshot and
    /// a matching FaceSnapshot, a synthetic depth point cloud, and a synthetic
    /// camera image through the same pipelines as the real sensor. Compiled only
    /// into the placeholder project (DEMO_PLACEHOLDER); the final EXE contains no
    /// placeholder code.
    /// </summary>
    internal sealed class PlaceholderKinect : IDisposable
    {
        private readonly Action<BodySnapshot, FaceSnapshot> _bodySink;
        private readonly Action<DepthPointCloud> _depthSink;
        private readonly Action<Image<Bgr, byte>> _imageSink;
        private ThreadingTimer _timer;
        private int _tick;
        private int _busy;
        // Partial-body stages. PartialOff draws the whole body, PartialCycle walks
        // 0..16 every 1.5 s, PartialBridge keeps the whole body but drops the left
        // elbow so MainJoints has to bridge it, PartialCoast drops the left hand
        // and wrist together so only the coast can hold the arm up, and 0..16 is a
        // fixed prefix of MainJoints.GrowthOrderFromLeftHand.
        public const int PartialOff = -1;
        public const int PartialCycle = -2;
        public const int PartialBridge = -3;
        public const int PartialCoast = -4;
        private int _partialStage = PartialOff;
        private int _partialStartTick;

        // 0 = captured-pose replay, 1 = slow FK ideal sweep, 2 = slow FK noisy sweep.
        // The placeholder launches idle: the neutral pose is on screen and nothing
        // animates until a pose or a sweep is selected, by click or by command.
        private int _sweepMode = 0;
        private int _sweepStartTick;

        // The commanded FK angles behind the current body, read by the form's
        // placeholder-only readout. The lock makes a timer-thread write and a
        // UI-thread read safe without making the animation wait.
        private readonly object _fkLock = new object();
        private float[] _lastFkAngles;
        private int _fkMode;

        // A selected sweep specification drives the body through its own cases,
        // one SegmentSeconds each, at most PlaybackCases of them. The list is
        // built once at selection so playback never re-parses the file.
        private const int PlaybackCases = 28;
        private SweepSpecFile _spec;
        private List<PlaceholderSweep.Case> _specCases;
        private int _specStartTick;

        // A stored pose replaces the sweep and the replay while it is selected.
        // The reference is swapped whole on the UI thread and read on the timer
        // thread, which is atomic. The target body is built once, at selection;
        // the body on screen eases from the one that was showing to it over
        // PoseTransitionMs.
        private PlaceholderPose _pose;
        private Vector3[] _poseTarget;
        private Vector3[] _poseFrom;
        private int _poseBlendStart;

        // A forward pose blends its joint angles and rebuilds the body from the
        // blend, so the cards, the 3D view and the commanded angles agree at every
        // frame of the transition instead of only at its ends. _poseNow holds the
        // angles the current frame is built from and is what the servo path reads.
        private bool _poseBlendForward;
        private float[] _poseFromLeft;
        private float[] _poseFromRight;
        private float[] _poseFromLengths;
        private float[] _poseNowLeft;
        private float[] _poseNowRight;
        private float[] _poseNowLengths;

        // The body the last frame delivered. A new selection eases out of this,
        // so the transition seed never depends on the timer thread's state.
        private Vector3[] _lastBody;

        // _fkMode values. The last two mean a stored pose owns the body: a
        // forward pose carries its own angles, an inverse pose has none to show.
        public const int FkModeNone = 0;
        public const int FkModeIdeal = 1;
        public const int FkModeNoise = 2;
        public const int FkModePoseForward = 3;
        public const int FkModePoseInverse = 4;

        /// <summary>
        /// Selects a pose entry, or null to give the body back to the replay.
        /// A sweep entry starts the sweep; every other entry holds one pose and
        /// eases into it from whatever was on screen, over
        /// <see cref="PoseTransitionMs"/>, so a selection never jumps. Selecting
        /// anything ends the replay cycle.
        /// </summary>
        public void SetPose(PlaceholderPose pose)
        {
            if (pose != null && pose.IsSweep)
            {
                ClearPoseSelection();
                _sweepMode = pose.IsNoisySweep ? 2 : 1;
                _sweepStartTick = Environment.TickCount;
                _cycling = false;

                lock (_fkLock)
                {
                    _lastFkAngles = null;
                    _fkMode = pose.IsNoisySweep ? FkModeNoise : FkModeIdeal;
                }
                return;
            }

            ClearSpec();
            Vector3[] body = pose == null ? null : PlaceholderSweep.BuildBody(pose);
            Vector3[] seed = _lastBody;

            _poseFrom = seed == null ? null : (Vector3[])seed.Clone();
            _poseTarget = body;
            // Forward and servo-neutral both carry joint angles to blend; only an
            // inverse pose has to blend its coordinates because it has none.
            _poseBlendForward = pose != null &&
                                !pose.IsSweep &&
                                pose.Kind != PlaceholderPoseKind.Inverse;

            lock (_fkLock)
            {
                // Blend from the angles the last frame commanded, so an FK-to-FK
                // selection is continuous. With no earlier FK angles the blend
                // starts on the target and only the body eases.
                _poseFromLeft = _poseNowLeft == null
                    ? Clone(pose == null ? null : pose.Left)
                    : (float[])_poseNowLeft.Clone();
                _poseFromRight = _poseNowRight == null
                    ? Clone(pose == null ? null : pose.Right)
                    : (float[])_poseNowRight.Clone();
                _poseFromLengths = _poseNowLengths == null
                    ? Clone(pose == null ? null : pose.Lengths)
                    : (float[])_poseNowLengths.Clone();
            }

            _pose = pose;
            _poseBlendStart = Environment.TickCount;
            _sweepMode = 0;
            _cycling = false;
            _lastPose = null;
            _fromPose = null;

            lock (_fkLock)
            {
                _lastFkAngles = null;
                _fkMode = pose == null
                    ? FkModeNone
                    : (pose.Kind == PlaceholderPoseKind.Inverse
                        ? FkModePoseInverse
                        : FkModePoseForward);
            }
        }

        /// <summary>The stored pose driving the body, or null when it is not.</summary>
        public PlaceholderPose SelectedPose
        {
            get { return _pose; }
        }

        /// <summary>
        /// Animates the cases of one saved sweep, evenly sampled to keep a large
        /// grid watchable. The body carries the case's neck angles, so the head
        /// follows the specification and not the wall clock.
        /// </summary>
        public string SetSweepSpec(SweepSpecFile spec)
        {
            ClearPoseSelection();
            _spec = spec;
            _specCases = null;
            _sweepMode = 0;
            _cycling = false;
            _travel = false;
            _specStartTick = Environment.TickCount;

            if (spec == null)
                return "sweep off";

            bool truncated;
            List<PlaceholderSweep.Case> all = SweepCases.Build(spec, out truncated);
            if (all.Count == 0)
            {
                _spec = null;
                return "sweep " + spec.Name + ": no cases";
            }

            _specCases = new List<PlaceholderSweep.Case>(Math.Min(PlaybackCases, all.Count));
            int take = Math.Min(PlaybackCases, all.Count);
            for (int i = 0; i < take; i++)
            {
                int at = take == 1 ? 0 : (int)Math.Round(i * (all.Count - 1) / (double)(take - 1));
                _specCases.Add(all[at]);
            }

            return "sweep " + spec.Name + ": showing " + take.ToString(CultureInfo.InvariantCulture) +
                   " of " + all.Count.ToString(CultureInfo.InvariantCulture) + " cases" +
                   (truncated ? " (truncated)" : string.Empty);
        }

        /// <summary>The saved sweep animating the body, or null.</summary>
        public SweepSpecFile SelectedSpec
        {
            get { return _spec; }
        }

        private void ClearSpec()
        {
            _spec = null;
            _specCases = null;
        }

        /// <summary>
        /// The joint angles behind the current forward pose, blended or settled.
        /// False when an inverse pose or nothing is selected, because then the
        /// solver owns every arm angle and there is nothing to override.
        /// </summary>
        public bool TryGetPoseAngles(out float[] left, out float[] right)
        {
            lock (_fkLock)
            {
                left = _poseNowLeft == null ? null : (float[])_poseNowLeft.Clone();
                right = _poseNowRight == null ? null : (float[])_poseNowRight.Clone();
                return left != null && right != null;
            }
        }

        /// <summary>Stores the angles the frame was built from, for the servo path.</summary>
        private void PublishPoseBlend(float[] left, float[] right, float[] lengths)
        {
            lock (_fkLock)
            {
                _poseNowLeft = left;
                _poseNowRight = right;
                _poseNowLengths = lengths;
            }
        }

        private static float[] BlendAngles(float[] from, float[] to, float t)
        {
            float[] blend = new float[PlaceholderPoseFormat.AngleCount];
            for (int i = 0; i < blend.Length; i++)
            {
                float a = from != null && i < from.Length ? from[i] : 0f;
                float b = to != null && i < to.Length ? to[i] : 0f;
                blend[i] = PlaceholderSweep.LerpAngle(a, b, t);
            }
            return blend;
        }

        private static float[] BlendLengths(float[] from, float[] to, float t)
        {
            float[] blend = new float[PlaceholderPoseFormat.LengthCount];
            for (int i = 0; i < blend.Length; i++)
            {
                float a = from != null && i < from.Length ? from[i] : 0f;
                float b = to != null && i < to.Length ? to[i] : 0f;
                blend[i] = a + (b - a) * t;
            }
            return blend;
        }

        private static float[] Clone(float[] source)
        {
            return source == null ? null : (float[])source.Clone();
        }

        /// <summary>
        /// Gives the body back to the sweep or the replay. The pose body becomes
        /// the transition seed, so a replay pose eases out of the pose that was on
        /// screen instead of jumping.
        /// </summary>
        private void ClearPoseSelection()
        {
            if (_pose == null)
                return;

            if (_lastPose == null && _poseTarget != null)
                _lastPose = _poseTarget;

            _pose = null;
            _poseTarget = null;
            _poseFrom = null;

            // No ease-out: a sweep or a replay starts from whatever is showing.
            _poseBlendStart = 0;

            lock (_fkLock)
            {
                _lastFkAngles = null;
                _fkMode = FkModeNone;
            }
        }

        /// <summary>
        /// Test hook for the partial-body path: drops synthetic joints so the
        /// skeleton grows from a left hand to the whole body in the same order the
        /// sensor reports them. Display only; it changes no servo command.
        /// </summary>
        public void SetPartialStage(int stage)
        {
            _partialStage = stage;
            _partialStartTick = Environment.TickCount;
        }

        public PlaceholderKinect(
            Action<BodySnapshot, FaceSnapshot> bodySink,
            Action<DepthPointCloud> depthSink,
            Action<Image<Bgr, byte>> imageSink)
        {
            _bodySink = bodySink;
            _depthSink = depthSink;
            _imageSink = imageSink;

            // Start the launch animation at its first waypoint, not at an
            // arbitrary phase derived from the process tick count.
            _sweepStartTick = Environment.TickCount;
        }

        public void Start()
        {
            if (_timer != null)
                return;
            _timer = new ThreadingTimer(Tick, null, 0, 33);
        }

        public void Dispose()
        {
            ThreadingTimer timer = _timer;
            _timer = null;
            if (timer != null)
            {
                try { timer.Dispose(); }
                catch (Exception) { }
            }
        }

        private void Tick(object state)
        {
            if (System.Threading.Interlocked.CompareExchange(ref _busy, 1, 0) != 0)
                return;

            try
            {
                int tick = System.Threading.Interlocked.Increment(ref _tick);
                float seconds = tick * 0.033f;

                // Keep the delivered body so the next selection can ease out of
                // it without reading the timer thread's own state.
                Vector3[] pose = CurrentPose();
                _lastBody = pose;
                BodySnapshot body = MakeBody(pose);
                FaceSnapshot face = MakeFace(seconds, body);

                if (_partialStage != PartialOff)
                {
                    int stage = _partialStage;
                    if (stage == PartialCycle)
                        stage = ((Environment.TickCount - _partialStartTick) / 1500) % 17;
                    ApplyPartialStage(body, stage, _partialStage);

                    // A face needs a head: when the stage hides the head joint, hide
                    // the landmarks with it instead of leaving them floating.
                    if (!body.Head.Available)
                        face = FaceSnapshot.Empty();
                }

                // The overlay needs the same selected view the host works with.
                // The all-parts profile only shapes that view; it does not filter
                // what is drawn, which stays under _partFilter and _display.
                MainJoints main = MainJoints.Select(body, face, DemoScopes.Get(DemoScope.All));

                if (_imageSink != null)
                    _imageSink(MakeImage(pose));

                // The body frame is always delivered, even when no joint is left.
                // The host treats an empty frame as a lost body and clears both 3D
                // views; skipping the call would leave the previous pose on screen
                // and read as if it were still tracking.
                if (_bodySink != null)
                    _bodySink(body, face);

                if (main != null && _depthSink != null)
                    _depthSink(MakeDepth(main));
            }
            catch (Exception)
            {
                // The placeholder must never take down the host process.
            }
            finally
            {
                System.Threading.Interlocked.Exchange(ref _busy, 0);
            }
        }

        // ------------------------------------------------------------------
        // Measured poses. Nine 16-joint snapshots of one subject, transcribed from
        //
        //   bin\Demos\test\screenshots\Shoulder Roll Minimum Range Reference\
        //
        // one per sign combination of the two cross products that bracket the
        // shoulder roll: cross[1] = shoulder line x (shoulder -> elbow) and
        // cross[2] = torso x (shoulder -> elbow). Together they span the plane the
        // roll is measured in, and these are the orientations the roll reference is
        // meant to read consistently on. The A/B pairs are two attempts at the same
        // orientation by the same subject, which is why their printed rolls differ.
        //
        // Everything the solver sees is a real reported value, including the thumb,
        // the hand tip and the 8-9 degree torso tilt.
        //
        // Order is JointPoseMemory: SpineShoulder, Neck, Head, ShoulderL,
        // ElbowL, WristL, HandL, ShoulderR, ElbowR, WristR, HandR, SpineMid,
        // HandTipL, ThumbL, HandTipR, ThumbR.
        // ------------------------------------------------------------------
        private static readonly Vector3[][] Poses = new Vector3[][]
        {
            // a - +cross[1]; +cross[2] (A)
            new Vector3[]
            {
                new Vector3(0.166f, -0.128f, 1.409f), new Vector3(0.166f, -0.069f, 1.415f), new Vector3(0.163f, 0.091f, 1.456f), new Vector3(0.042f, -0.108f, 1.367f),
                new Vector3(-0.025f, -0.150f, 1.132f), new Vector3(0.197f, -0.275f, 1.056f), new Vector3(0.236f, -0.295f, 1.050f), new Vector3(0.303f, -0.124f, 1.348f),
                new Vector3(0.376f, -0.135f, 1.156f), new Vector3(0.127f, -0.183f, 1.071f), new Vector3(0.068f, -0.190f, 1.091f), new Vector3(0.162f, -0.307f, 1.382f),
                new Vector3(0.278f, -0.333f, 1.048f), new Vector3(0.247f, -0.253f, 1.047f), new Vector3(0.002f, -0.157f, 1.090f), new Vector3(0.052f, -0.222f, 1.100f),
            },
            // b - +cross[1]; +cross[2] (B)
            new Vector3[]
            {
                new Vector3(0.167f, -0.128f, 1.388f), new Vector3(0.168f, -0.067f, 1.394f), new Vector3(0.168f, 0.093f, 1.446f), new Vector3(0.036f, -0.119f, 1.361f),
                new Vector3(-0.061f, -0.176f, 1.153f), new Vector3(0.163f, -0.225f, 1.019f), new Vector3(0.196f, -0.211f, 1.015f), new Vector3(0.307f, -0.127f, 1.345f),
                new Vector3(0.381f, -0.124f, 1.129f), new Vector3(0.219f, -0.204f, 1.017f), new Vector3(0.163f, -0.244f, 1.010f), new Vector3(0.162f, -0.315f, 1.361f),
                new Vector3(0.272f, -0.170f, 1.037f), new Vector3(0.186f, -0.254f, 0.978f), new Vector3(0.116f, -0.304f, 0.983f), new Vector3(0.190f, -0.269f, 0.983f),
            },
            // c - +cross[1]; 0 (A)
            new Vector3[]
            {
                new Vector3(0.195f, 0.114f, 1.089f), new Vector3(0.193f, 0.164f, 1.099f), new Vector3(0.175f, 0.308f, 1.035f), new Vector3(0.041f, -0.007f, 1.071f),
                new Vector3(-0.047f, 0.163f, 0.988f), new Vector3(0.104f, 0.257f, 0.914f), new Vector3(0.112f, 0.244f, 0.922f), new Vector3(0.357f, 0.068f, 1.070f),
                new Vector3(0.360f, 0.244f, 0.985f), new Vector3(0.176f, 0.282f, 0.941f), new Vector3(0.136f, 0.283f, 0.937f), new Vector3(0.198f, -0.044f, 1.054f),
                new Vector3(0.174f, 0.232f, 0.894f), new Vector3(0.154f, 0.271f, 0.922f), new Vector3(0.056f, 0.276f, 0.932f), new Vector3(0.148f, 0.229f, 0.912f),
            },
            // d - +cross[1]; 0 (B)
            new Vector3[]
            {
                new Vector3(0.192f, 0.102f, 1.094f), new Vector3(0.191f, 0.151f, 1.105f), new Vector3(0.162f, 0.308f, 1.064f), new Vector3(0.017f, 0.009f, 1.083f),
                new Vector3(-0.039f, 0.196f, 1.036f), new Vector3(0.076f, 0.337f, 0.980f), new Vector3(0.117f, 0.359f, 0.990f), new Vector3(0.361f, 0.030f, 1.067f),
                new Vector3(0.390f, 0.199f, 0.973f), new Vector3(0.230f, 0.276f, 0.894f), new Vector3(0.174f, 0.268f, 0.917f), new Vector3(0.191f, -0.052f, 1.055f),
                new Vector3(0.165f, 0.387f, 0.971f), new Vector3(0.172f, 0.346f, 0.961f), new Vector3(0.118f, 0.265f, 0.929f), new Vector3(0.190f, 0.341f, 0.953f),
            },
            // e - +cross[1]; 0
            new Vector3[]
            {
                new Vector3(0.133f, 0.067f, 1.311f), new Vector3(0.128f, 0.120f, 1.323f), new Vector3(0.166f, 0.252f, 1.265f), new Vector3(0.030f, 0.022f, 1.286f),
                new Vector3(-0.030f, 0.207f, 1.214f), new Vector3(-0.018f, 0.337f, 1.136f), new Vector3(0.029f, 0.373f, 1.112f), new Vector3(0.310f, 0.055f, 1.271f),
                new Vector3(0.371f, 0.224f, 1.164f), new Vector3(0.308f, 0.317f, 1.058f), new Vector3(0.257f, 0.321f, 1.055f), new Vector3(0.146f, -0.094f, 1.267f),
                new Vector3(0.069f, 0.441f, 1.077f), new Vector3(0.075f, 0.328f, 1.072f), new Vector3(0.203f, 0.345f, 1.038f), new Vector3(0.210f, 0.288f, 1.019f),
            },

            // f - -cross[1]; -cross[2]
            new Vector3[]
            {
                new Vector3(0.157f, -0.114f, 1.307f), new Vector3(0.158f, -0.050f, 1.301f), new Vector3(0.162f, 0.122f, 1.318f), new Vector3(-0.002f, -0.140f, 1.330f),
                new Vector3(-0.156f, -0.302f, 1.449f), new Vector3(-0.168f, -0.508f, 1.405f), new Vector3(-0.169f, -0.570f, 1.411f), new Vector3(0.314f, -0.145f, 1.321f),
                new Vector3(0.459f, -0.296f, 1.457f), new Vector3(0.480f, -0.486f, 1.445f), new Vector3(0.475f, -0.541f, 1.446f), new Vector3(0.156f, -0.307f, 1.316f),
                new Vector3(-0.174f, -0.651f, 1.415f), new Vector3(-0.212f, -0.552f, 1.411f), new Vector3(0.475f, -0.623f, 1.458f), new Vector3(0.427f, -0.536f, 1.413f),
            },
            // g - -cross[1]; 0 (A)
            new Vector3[]
            {
                new Vector3(0.206f, 0.066f, 1.509f), new Vector3(0.207f, 0.142f, 1.518f), new Vector3(0.214f, 0.306f, 1.514f), new Vector3(0.058f, 0.024f, 1.492f),
                new Vector3(-0.030f, -0.160f, 1.343f), new Vector3(0.197f, -0.183f, 1.283f), new Vector3(0.252f, -0.168f, 1.299f), new Vector3(0.376f, 0.010f, 1.437f),
                new Vector3(0.437f, -0.169f, 1.327f), new Vector3(0.182f, -0.261f, 1.255f), new Vector3(0.138f, -0.268f, 1.280f), new Vector3(0.202f, -0.169f, 1.470f),
                new Vector3(0.337f, -0.203f, 1.263f), new Vector3(0.224f, -0.217f, 1.279f), new Vector3(0.073f, -0.305f, 1.272f), new Vector3(0.087f, -0.206f, 1.284f),
            },
            // h - -cross[1]; 0 (B)
            new Vector3[]
            {
                new Vector3(0.206f, 0.070f, 1.517f), new Vector3(0.207f, 0.145f, 1.526f), new Vector3(0.213f, 0.307f, 1.532f), new Vector3(0.063f, 0.034f, 1.516f),
                new Vector3(-0.017f, -0.173f, 1.366f), new Vector3(0.190f, -0.123f, 1.262f), new Vector3(0.242f, -0.135f, 1.258f), new Vector3(0.377f, 0.015f, 1.442f),
                new Vector3(0.458f, -0.136f, 1.305f), new Vector3(0.186f, -0.170f, 1.261f), new Vector3(0.146f, -0.154f, 1.291f), new Vector3(0.203f, -0.163f, 1.477f),
                new Vector3(0.304f, -0.143f, 1.245f), new Vector3(0.245f, -0.157f, 1.292f), new Vector3(0.081f, -0.136f, 1.297f), new Vector3(0.172f, -0.097f, 1.252f),
            },
            // i - 0; -cross[2]
            new Vector3[]
            {
                new Vector3(0.225f, 0.077f, 1.444f), new Vector3(0.226f, 0.151f, 1.440f), new Vector3(0.235f, 0.319f, 1.449f), new Vector3(0.069f, 0.087f, 1.489f),
                new Vector3(-0.153f, -0.021f, 1.523f), new Vector3(-0.170f, -0.228f, 1.453f), new Vector3(-0.182f, -0.309f, 1.452f), new Vector3(0.392f, 0.053f, 1.440f),
                new Vector3(0.614f, -0.061f, 1.501f), new Vector3(0.636f, -0.268f, 1.424f), new Vector3(0.643f, -0.324f, 1.408f), new Vector3(0.218f, -0.150f, 1.444f),
                new Vector3(-0.186f, -0.384f, 1.440f), new Vector3(-0.227f, -0.328f, 1.423f), new Vector3(0.646f, -0.395f, 1.383f), new Vector3(0.582f, -0.315f, 1.413f),
            },
            // j - ideal, up + out, roll 0
            new Vector3[]
            {
                new Vector3(0.000f, 0.000f, 0.000f), new Vector3(0.000f, 0.070f, 0.000f), new Vector3(0.000f, 0.210f, 0.000f), new Vector3(-0.180f, 0.000f, 0.000f),
                new Vector3(-0.378f, 0.140f, -0.140f), new Vector3(-0.508f, 0.362f, -0.102f), new Vector3(-0.553f, 0.439f, -0.089f), new Vector3(0.180f, 0.000f, 0.000f),
                new Vector3(0.378f, 0.140f, -0.140f), new Vector3(0.508f, 0.362f, -0.102f), new Vector3(0.553f, 0.439f, -0.089f), new Vector3(0.000f, -0.200f, 0.000f),
                new Vector3(-0.588f, 0.498f, -0.078f), new Vector3(-0.518f, 0.464f, -0.114f), new Vector3(0.588f, 0.498f, -0.078f), new Vector3(0.588f, 0.414f, -0.064f),
            },
            // k - ideal, up + in, roll 0
            new Vector3[]
            {
                new Vector3(0.000f, 0.000f, 0.000f), new Vector3(0.000f, 0.070f, 0.000f), new Vector3(0.000f, 0.210f, 0.000f), new Vector3(-0.180f, 0.000f, 0.000f),
                new Vector3(0.018f, 0.140f, -0.140f), new Vector3(0.148f, 0.362f, -0.102f), new Vector3(0.193f, 0.439f, -0.089f), new Vector3(0.180f, 0.000f, 0.000f),
                new Vector3(-0.018f, 0.140f, -0.140f), new Vector3(-0.148f, 0.362f, -0.102f), new Vector3(-0.193f, 0.439f, -0.089f), new Vector3(0.000f, -0.200f, 0.000f),
                new Vector3(0.228f, 0.498f, -0.078f), new Vector3(0.228f, 0.414f, -0.064f), new Vector3(-0.228f, 0.498f, -0.078f), new Vector3(-0.158f, 0.464f, -0.114f),
            },
            // l - ideal, down + out, roll 0
            new Vector3[]
            {
                new Vector3(0.000f, 0.000f, 0.000f), new Vector3(0.000f, 0.070f, 0.000f), new Vector3(0.000f, 0.210f, 0.000f), new Vector3(-0.180f, 0.000f, 0.000f),
                new Vector3(-0.378f, -0.140f, -0.140f), new Vector3(-0.508f, -0.102f, -0.362f), new Vector3(-0.553f, -0.089f, -0.439f), new Vector3(0.180f, 0.000f, 0.000f),
                new Vector3(0.378f, -0.140f, -0.140f), new Vector3(0.508f, -0.102f, -0.362f), new Vector3(0.553f, -0.089f, -0.439f), new Vector3(0.000f, -0.200f, 0.000f),
                new Vector3(-0.588f, -0.078f, -0.498f), new Vector3(-0.518f, -0.114f, -0.464f), new Vector3(0.588f, -0.078f, -0.498f), new Vector3(0.588f, -0.064f, -0.414f),
            },
            // m - ideal, down + in, roll 0
            new Vector3[]
            {
                new Vector3(0.000f, 0.000f, 0.000f), new Vector3(0.000f, 0.070f, 0.000f), new Vector3(0.000f, 0.210f, 0.000f), new Vector3(-0.180f, 0.000f, 0.000f),
                new Vector3(0.018f, -0.140f, -0.140f), new Vector3(0.148f, -0.102f, -0.362f), new Vector3(0.193f, -0.089f, -0.439f), new Vector3(0.180f, 0.000f, 0.000f),
                new Vector3(-0.018f, -0.140f, -0.140f), new Vector3(-0.148f, -0.102f, -0.362f), new Vector3(-0.193f, -0.089f, -0.439f), new Vector3(0.000f, -0.200f, 0.000f),
                new Vector3(0.228f, -0.078f, -0.498f), new Vector3(0.228f, -0.064f, -0.414f), new Vector3(-0.228f, -0.078f, -0.498f), new Vector3(-0.158f, -0.114f, -0.464f),
            },
            // n - ideal, level out, roll 0
            new Vector3[]
            {
                new Vector3(0.000f, 0.000f, 0.000f), new Vector3(0.000f, 0.070f, 0.000f), new Vector3(0.000f, 0.210f, 0.000f), new Vector3(-0.180f, 0.000f, 0.000f),
                new Vector3(-0.443f, 0.000f, -0.096f), new Vector3(-0.616f, 0.184f, -0.159f), new Vector3(-0.676f, 0.247f, -0.180f), new Vector3(0.180f, 0.000f, 0.000f),
                new Vector3(0.443f, 0.000f, -0.096f), new Vector3(0.616f, 0.184f, -0.159f), new Vector3(0.676f, 0.247f, -0.180f), new Vector3(0.000f, -0.200f, 0.000f),
                new Vector3(-0.722f, 0.297f, -0.197f), new Vector3(-0.659f, 0.247f, -0.227f), new Vector3(0.722f, 0.297f, -0.197f), new Vector3(0.693f, 0.247f, -0.133f),
            },
            // o - ideal, level forward, roll 0
            new Vector3[]
            {
                new Vector3(0.000f, 0.000f, 0.000f), new Vector3(0.000f, 0.070f, 0.000f), new Vector3(0.000f, 0.210f, 0.000f), new Vector3(-0.180f, 0.000f, 0.000f),
                new Vector3(-0.180f, 0.000f, -0.280f), new Vector3(-0.180f, 0.184f, -0.464f), new Vector3(-0.180f, 0.247f, -0.527f), new Vector3(0.180f, 0.000f, 0.000f),
                new Vector3(0.180f, 0.000f, -0.280f), new Vector3(0.180f, 0.184f, -0.464f), new Vector3(0.180f, 0.247f, -0.527f), new Vector3(0.000f, -0.200f, 0.000f),
                new Vector3(-0.180f, 0.297f, -0.577f), new Vector3(-0.130f, 0.247f, -0.527f), new Vector3(0.180f, 0.297f, -0.577f), new Vector3(0.230f, 0.247f, -0.527f),
            },
            // p - ideal, up + back, roll 0
            new Vector3[]
            {
                new Vector3(0.000f, 0.000f, 0.000f), new Vector3(0.000f, 0.070f, 0.000f), new Vector3(0.000f, 0.210f, 0.000f), new Vector3(-0.180f, 0.000f, 0.000f),
                new Vector3(-0.378f, 0.140f, 0.140f), new Vector3(-0.508f, 0.102f, 0.362f), new Vector3(-0.553f, 0.089f, 0.439f), new Vector3(0.180f, 0.000f, 0.000f),
                new Vector3(0.378f, 0.140f, 0.140f), new Vector3(0.508f, 0.102f, 0.362f), new Vector3(0.553f, 0.089f, 0.439f), new Vector3(0.000f, -0.200f, 0.000f),
                new Vector3(-0.588f, 0.078f, 0.498f), new Vector3(-0.518f, 0.114f, 0.464f), new Vector3(0.588f, 0.078f, 0.498f), new Vector3(0.588f, 0.064f, 0.414f),
            },
            // q - ideal, down + back, roll 0
            new Vector3[]
            {
                new Vector3(0.000f, 0.000f, 0.000f), new Vector3(0.000f, 0.070f, 0.000f), new Vector3(0.000f, 0.210f, 0.000f), new Vector3(-0.180f, 0.000f, 0.000f),
                new Vector3(-0.378f, -0.140f, 0.140f), new Vector3(-0.508f, -0.362f, 0.102f), new Vector3(-0.553f, -0.439f, 0.089f), new Vector3(0.180f, 0.000f, 0.000f),
                new Vector3(0.378f, -0.140f, 0.140f), new Vector3(0.508f, -0.362f, 0.102f), new Vector3(0.553f, -0.439f, 0.089f), new Vector3(0.000f, -0.200f, 0.000f),
                new Vector3(-0.588f, -0.498f, 0.078f), new Vector3(-0.518f, -0.464f, 0.114f), new Vector3(0.588f, -0.498f, 0.078f), new Vector3(0.588f, -0.414f, 0.064f),
            },
        };

        // a-i are human captures from Shoulder Roll Minimum Range Reference; j-q are
        // generated by tools\math\ideal_poses.py with roll 0, so their solved angle
        // is known exactly.
        private static readonly string[] PoseNames =
            new string[] { "a", "b", "c", "d", "e", "f", "g", "h", "i",
                           "j", "k", "l", "m", "n", "o", "p", "q" };

        /// <summary>
        /// Arm-forward capture first, then the two other shoulder references, then
        /// the three hanging elbow references.
        /// </summary>
        private static readonly int[] CycleOrder = new int[]
        {
            0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16
        };

        private const int PoseTransitionMs = 1200;
        private const int PoseHoldMs = 800;

        private int _poseIndex = 2;
        private int _poseStartTick;
        private bool _cycling;
        private bool _travel;
        private Vector3[] _fromPose;
        private Vector3[] _lastPose;

        /// <summary>
        /// Placeholder-only pose control, driven by the terminal channel:
        ///   sweep ideal|noise|off   slow FK waypoint sweep (the launch mode)
        ///   pose a..q              interpolate to that captured or ideal pose
        ///   pose cycle on|off      walk C -> A -> B -> E -> D
        ///   pose travel on|off     drift the whole body in X and Z
        /// Display only - no servo value depends on it except through the
        /// ordinary solver path.
        /// </summary>
        public string Command(string token, string value)
        {
            if (string.Equals(token, "sweep", StringComparison.OrdinalIgnoreCase))
            {
                string mode = (value ?? string.Empty).Trim().ToLowerInvariant();
                if (mode == "off")
                {
                    ClearPoseSelection();
                    ClearSpec();
                    _sweepMode = 0;
                    return "sweep off";
                }
                if (mode == "ideal" || mode == "noise")
                {
                    ClearPoseSelection();
                    ClearSpec();
                    _sweepMode = mode == "ideal" ? 1 : 2;
                    _sweepStartTick = Environment.TickCount;
                    return "sweep " + mode;
                }
                return "sweep off|ideal|noise";
            }

            if (string.Equals(token, "cycle", StringComparison.OrdinalIgnoreCase))
            {
                _cycling = IsOn(value);
                if (_cycling)
                {
                    ClearPoseSelection();
                    _sweepMode = 0;
                }
                return "pose cycle " + (_cycling ? "on" : "off");
            }
            if (string.Equals(token, "travel", StringComparison.OrdinalIgnoreCase))
            {
                _travel = IsOn(value);
                if (_travel)
                {
                    ClearPoseSelection();
                    _sweepMode = 0;
                }
                return "pose travel " + (_travel ? "on" : "off");
            }

            int index = Array.IndexOf(PoseNames, (token ?? string.Empty).ToLowerInvariant());
            if (index < 0)
                return "pose <a..q|cycle|travel> [on|off] | list | reload | neutral | fk <name> | ik <name> | sweep [noise]";
            BeginTransition(index);
            return "pose " + PoseNames[index].ToUpperInvariant();
        }

        private static bool IsOn(string value)
        {
            return value != null && value.Trim().ToLowerInvariant() == "on";
        }

        private void BeginTransition(int index)
        {
            // A pose command is an explicit override of both the sweep and any
            // selected pose file.
            ClearPoseSelection();
            _sweepMode = 0;
            if (_lastPose != null)
                _fromPose = (Vector3[])_lastPose.Clone();
            _poseIndex = index;
            _poseStartTick = Environment.TickCount;
        }

        /// <summary>
        /// Current joint positions: the commanded pose, smoothstepped from the
        /// pose that was showing when the command arrived, plus the optional
        /// whole-body travel. The travel is a rigid translation of every joint,
        /// so it moves the subject through the room without changing a single
        /// angle - which is what makes it a test of the position anchor.
        /// </summary>
        private Vector3[] CurrentPose()
        {
            // A selected pose owns the body: it eases from the one that was on
            // screen to the target, then holds. A sweep and the replay are
            // animations and keep their own interpolation.
            PlaceholderPose selected = _pose;
            Vector3[] poseTarget = _poseTarget;
            if (selected != null && poseTarget != null)
            {
                float posePhase = (Environment.TickCount - _poseBlendStart) / (float)PoseTransitionMs;
                bool settled = posePhase < 0f || posePhase >= 1f;
                float poseEase = settled ? 1f : posePhase * posePhase * (3f - 2f * posePhase);

                if (_poseBlendForward)
                {
                    if (settled)
                    {
                        PublishPoseBlend(selected.Left, selected.Right, selected.Lengths);
                        return poseTarget;
                    }

                    // The angles are the blend, and the body is rebuilt from them,
                    // so the cards, the 3D view and the command stay one number.
                    float[] left = BlendAngles(_poseFromLeft, selected.Left, poseEase);
                    float[] right = BlendAngles(_poseFromRight, selected.Right, poseEase);
                    float[] lengths = BlendLengths(_poseFromLengths, selected.Lengths, poseEase);
                    PublishPoseBlend(left, right, lengths);
                    return PlaceholderSweep.BuildBody(left, right, lengths);
                }

                if (settled)
                    return poseTarget;

                // An inverse pose has no angles of its own, so the body blends and
                // the solver reads whatever it is given on this frame.
                Vector3[] from = _poseFrom;
                if (from == null || from.Length != poseTarget.Length)
                    return poseTarget;

                Vector3[] poseBlend = new Vector3[poseTarget.Length];
                for (int i = 0; i < poseTarget.Length; i++)
                    poseBlend[i] = Vector3.Lerp(from[i], poseTarget[i], poseEase);
                return poseBlend;
            }

            if (_specCases != null && _specCases.Count > 0)
            {
                float segment = Math.Max(0.2f, _spec.SegmentSeconds);
                float elapsed = (Environment.TickCount - _specStartTick) / 1000f;
                int index = (int)(elapsed / segment) % _specCases.Count;
                PlaceholderSweep.Case c = _specCases[index];
                lock (_fkLock)
                {
                    _lastFkAngles = (float[])c.Left.Clone();
                    _fkMode = FkModeIdeal;
                }
                return PlaceholderSweep.BuildBody(c);
            }

            if (_sweepMode != 0)
            {
                float sweepSeconds = (Environment.TickCount - _sweepStartTick) / 1000f;
                float[] fk;
                Vector3[] sweepPose = PlaceholderSweep.PoseAt(sweepSeconds, _sweepMode == 2, out fk);
                lock (_fkLock)
                {
                    _lastFkAngles = fk;
                    _fkMode = _sweepMode;
                }
                return sweepPose;
            }

            lock (_fkLock)
            {
                _fkMode = 0;
            }

            int now = Environment.TickCount;
            if (_lastPose == null)
            {
                _lastPose = (Vector3[])Poses[_poseIndex].Clone();
                _fromPose = (Vector3[])_lastPose.Clone();
            }

            if (_cycling && _poseStartTick != 0 &&
                now - _poseStartTick >= PoseTransitionMs + PoseHoldMs)
            {
                int at = Array.IndexOf(CycleOrder, _poseIndex);
                BeginTransition(CycleOrder[(at + 1) % CycleOrder.Length]);
                now = Environment.TickCount;
            }

            float t = _poseStartTick == 0 ? 1f : (now - _poseStartTick) / (float)PoseTransitionMs;
            if (t > 1f)
                t = 1f;
            float s = t * t * (3f - 2f * t);

            Vector3[] target = Poses[_poseIndex];
            Vector3[] pose = new Vector3[target.Length];
            for (int i = 0; i < target.Length; i++)
                pose[i] = Vector3.Lerp(_fromPose[i], target[i], s);

            _lastPose = pose;

            if (!_travel)
                return pose;

            float ts = now / 1000f;
            Vector3 shift = new Vector3(
                (float)Math.Sin(ts * 0.35f) * 0.35f,
                0f,
                (float)Math.Sin(ts * 0.22f) * 0.30f);

            Vector3[] moved = new Vector3[pose.Length];
            for (int i = 0; i < pose.Length; i++)
                moved[i] = pose[i] + shift;
            return moved;
        }

        /// <summary>
        /// The commanded FK angles behind the current body, for the form's
        /// placeholder-only readout. mode 0 means the captured-pose replay is
        /// active and there is no FK input to show.
        /// </summary>
        public bool TryGetFkAngles(out float[] angles, out int mode)
        {
            lock (_fkLock)
            {
                mode = _fkMode;
                angles = _lastFkAngles == null ? null : (float[])_lastFkAngles.Clone();
                return angles != null;
            }
        }

        /// <summary>Wraps the current pose in the body frame stage 1 consumes.</summary>
        private static BodySnapshot MakeBody(Vector3[] j)
        {
            BodySnapshot s = new BodySnapshot();
            s.SpineShoulder = BodyJoint.Tracked(j[0]);
            s.Neck = BodyJoint.Tracked(j[1]);
            s.Head = BodyJoint.Tracked(j[2]);
            s.ShoulderL = BodyJoint.Tracked(j[3]);
            s.ElbowL = BodyJoint.Tracked(j[4]);
            s.WristL = BodyJoint.Tracked(j[5]);
            s.HandL = BodyJoint.Tracked(j[6]);
            s.ShoulderR = BodyJoint.Tracked(j[7]);
            s.ElbowR = BodyJoint.Tracked(j[8]);
            s.WristR = BodyJoint.Tracked(j[9]);
            s.HandR = BodyJoint.Tracked(j[10]);
            s.SpineMid = BodyJoint.Tracked(j[11]);
            s.HandTipL = BodyJoint.Tracked(j[12]);
            s.ThumbL = BodyJoint.Tracked(j[13]);
            s.HandTipR = BodyJoint.Tracked(j[14]);
            s.ThumbR = BodyJoint.Tracked(j[15]);

            // The right elbow measures forearm twist from the wrist joint's own
            // orientation. A synthetic body has no sensor orientation, so build
            // one from the palm frame the pose was drawn with: local X is the
            // palm side, local Z points along the hand.
            s.WristLOrientation = PalmOrientation(j[4], j[5], j[6], j[13]);
            s.WristLOrientationValid = true;
            s.WristROrientation = PalmOrientation(j[8], j[9], j[10], j[15]);
            s.WristROrientationValid = true;
            return s;
        }

        /// <summary>
        /// A wrist orientation whose local X is the palm side and local Z is the
        /// hand direction. This is the axis the right elbow module reads.
        /// </summary>
        internal static Quaternion PalmOrientation(Vector3 elbow, Vector3 wrist,
                                                   Vector3 hand, Vector3 thumb)
        {
            Vector3 z = hand - wrist;
            if (z.LengthSquared() < 1e-8f)
                z = wrist - elbow;
            if (z.LengthSquared() < 1e-8f)
                return Quaternion.Identity;
            z = Vector3.Normalize(z);

            Vector3 x = thumb - wrist;
            x = x - Vector3.Dot(x, z) * z;
            if (x.LengthSquared() < 1e-8f)
            {
                Vector3 forearm = wrist - elbow;
                x = Vector3.Cross(forearm, z);
            }
            if (x.LengthSquared() < 1e-8f)
                return Quaternion.Identity;
            x = Vector3.Normalize(x);

            Vector3 y = Vector3.Cross(z, x);
            return QuaternionFromBasis(x, y, z);
        }

        /// <summary>Quaternion from three orthonormal columns.</summary>
        private static Quaternion QuaternionFromBasis(Vector3 x, Vector3 y, Vector3 z)
        {
            float m11 = x.X, m12 = y.X, m13 = z.X;
            float m21 = x.Y, m22 = y.Y, m23 = z.Y;
            float m31 = x.Z, m32 = y.Z, m33 = z.Z;

            float trace = m11 + m22 + m33;
            float w, qx, qy, qz;
            if (trace > 0f)
            {
                float s = (float)Math.Sqrt(trace + 1f) * 2f;
                w = 0.25f * s;
                qx = (m32 - m23) / s;
                qy = (m13 - m31) / s;
                qz = (m21 - m12) / s;
            }
            else if (m11 > m22 && m11 > m33)
            {
                float s = (float)Math.Sqrt(1f + m11 - m22 - m33) * 2f;
                w = (m32 - m23) / s;
                qx = 0.25f * s;
                qy = (m12 + m21) / s;
                qz = (m13 + m31) / s;
            }
            else if (m22 > m33)
            {
                float s = (float)Math.Sqrt(1f + m22 - m11 - m33) * 2f;
                w = (m13 - m31) / s;
                qx = (m12 + m21) / s;
                qy = 0.25f * s;
                qz = (m23 + m32) / s;
            }
            else
            {
                float s = (float)Math.Sqrt(1f + m33 - m11 - m22) * 2f;
                w = (m21 - m12) / s;
                qx = (m13 + m31) / s;
                qy = (m23 + m32) / s;
                qz = 0.25f * s;
            }

            return Quaternion.Normalize(new Quaternion(qx, qy, qz, w));
        }

        /// <summary>
        /// Drops the synthetic joints outside a prefix of
        /// <see cref="MainJoints.GrowthOrderFromLeftHand"/>, so the skeleton grows
        /// from a left hand in the same order the sensor would report it: hand,
        /// tip, thumb, wrist, elbow, shoulder, neck, head, spine, then the right
        /// arm. Stage 0 is a lone hand, stage 16 is the whole body. The bridge
        /// mode keeps the whole body and drops only the left elbow, so the drawn
        /// elbow is the estimated one. The coast mode drops the left hand and wrist
        /// together: the geometric estimate needs the hand as one of its anchors,
        /// so that arm is held up by the wrist's coast and nothing else.
        /// </summary>
        private static void ApplyPartialStage(BodySnapshot body, int stage, int mode)
        {
            bool[] keep = new bool[JointPoseMemory.Count];
            int count = stage < 0
                ? 0
                : Math.Min(MainJoints.GrowthOrderFromLeftHand.Length, stage);
            for (int i = 0; i < count; i++)
                keep[MainJoints.GrowthOrderFromLeftHand[i]] = true;

            if (mode == PartialBridge)
            {
                // Drop the elbow, not the wrist: with the shoulder and the wrist
                // both measured, that is the case the estimate exists for, and the
                // placeholder's sweep keeps the arm bent while it runs.
                for (int i = 0; i < JointPoseMemory.Count; i++)
                    keep[i] = i != JointPoseMemory.ElbowL;
            }
            else if (mode == PartialCoast)
            {
                // Drop the hand with its two leaves and the wrist that carries
                // them. No joint here has both of its geometric anchors, so
                // nothing but a coast can draw this arm.
                for (int i = 0; i < JointPoseMemory.Count; i++)
                    keep[i] = true;
                keep[JointPoseMemory.HandL] = false;
                keep[JointPoseMemory.HandTipL] = false;
                keep[JointPoseMemory.ThumbL] = false;
                keep[JointPoseMemory.WristL] = false;
            }

            PartialKeep(ref body.SpineShoulder, JointPoseMemory.SpineShoulder, keep);
            PartialKeep(ref body.Neck, JointPoseMemory.Neck, keep);
            PartialKeep(ref body.Head, JointPoseMemory.Head, keep);
            PartialKeep(ref body.ShoulderL, JointPoseMemory.ShoulderL, keep);
            PartialKeep(ref body.ElbowL, JointPoseMemory.ElbowL, keep);
            PartialKeep(ref body.WristL, JointPoseMemory.WristL, keep);
            PartialKeep(ref body.HandL, JointPoseMemory.HandL, keep);
            PartialKeep(ref body.ShoulderR, JointPoseMemory.ShoulderR, keep);
            PartialKeep(ref body.ElbowR, JointPoseMemory.ElbowR, keep);
            PartialKeep(ref body.WristR, JointPoseMemory.WristR, keep);
            PartialKeep(ref body.HandR, JointPoseMemory.HandR, keep);
            PartialKeep(ref body.SpineMid, JointPoseMemory.SpineMid, keep);
            PartialKeep(ref body.HandTipL, JointPoseMemory.HandTipL, keep);
            PartialKeep(ref body.ThumbL, JointPoseMemory.ThumbL, keep);
            PartialKeep(ref body.HandTipR, JointPoseMemory.HandTipR, keep);
            PartialKeep(ref body.ThumbR, JointPoseMemory.ThumbR, keep);
        }

        private static void PartialKeep(ref BodyJoint joint, int index, bool[] keep)
        {
            if (keep[index])
                return;
            joint.Position = Vector3.Zero;
            joint.Tracking = Microsoft.Kinect.TrackingState.NotTracked;
        }

        /// <summary>
        /// Synthetic face landmarks so the position-only cards, the face skeleton
        /// and the neck roll fusion can be exercised without a real face tracker.
        /// </summary>
        /// <summary>
        /// Synthetic face landmarks. The offsets are measured, not invented: on
        /// all five captures the nose sits 0.085 m to the body's +X side of the
        /// head joint and 0.066 m below it, with no depth offset at all. The old
        /// synthetic face was 0.095 m in front of the head.
        /// </summary>
        private FaceSnapshot MakeFace(float seconds, BodySnapshot body)
        {
            Vector3 head = body.Head.Position;
            Vector3 nose = head + new Vector3(0.085f, -0.066f, 0f);

            FaceSnapshot face = new FaceSnapshot();
            face.Nose = nose;
            face.EyeL = nose + new Vector3(-0.030f, 0.020f, 0f);
            face.EyeR = nose + new Vector3(0.030f, 0.020f, 0f);
            face.EyeMid = (face.EyeL + face.EyeR) * 0.5f;
            face.NoseValid = true;
            face.EyeLValid = true;
            face.EyeRValid = true;
            face.EyeMidValid = true;
            face.FaceConfidence = 0.9f;

            // A selected pose owns the head orientation: the face is composed from
            // the pose's neck triple through the same ZYX product the neck inverse
            // reads back, so the live neck follows the synthetic head exactly.
            if (_pose != null)
            {
                float[] neck = _pose.Neck ?? new float[3];
                face.Quaternion = HeadQuaternion(neck[0], neck[1], neck[2]);
                face.OrientationValid = true;
                face.HeadRollDeg = neck[2];
                face.HeadRollValid = true;
                return face;
            }

            if (_specCases != null)
            {
                // A saved sweep does not carry its current case here; keep the
                // head neutral so the arm sweep is not disturbed by a neck turn.
                face.Quaternion = new Vector4(0f, 0f, 0f, 1f);
                face.OrientationValid = true;
                face.HeadRollDeg = 0f;
                face.HeadRollValid = true;
                return face;
            }

            // The neck follows a head orientation, so the unselected placeholder
            // sweeps one: a slow turn, a slower nod and a tilt, which exercises all
            // five rod servos without a real face tracker. Positive pitch is up.
            float yaw = 25f * (float)Math.Sin(seconds * 0.94f);
            float pitch = 12f * (float)Math.Sin(seconds * 0.61f + 1.1f);
            float roll = 10f * (float)Math.Sin(seconds * 0.79f + 2.3f);
            face.Quaternion = HeadQuaternion(yaw, pitch, roll);
            face.OrientationValid = true;
            face.HeadRollDeg = roll;
            face.HeadRollValid = true;
            return face;
        }

        /// <summary>Just enough of a body for the neck frame and the head bone.</summary>
        private static MainJoints ScratchBody(BodySnapshot body)
        {
            MainJoints joints = new MainJoints();
            joints.SpineShoulder = body.SpineShoulder.Position;
            joints.SpineMid = body.SpineMid.Position;
            joints.ShoulderL = body.ShoulderL.Position;
            joints.ShoulderR = body.ShoulderR.Position;
            joints.Neck = body.Neck.Position;
            joints.Head = body.Head.Position;
            joints.SpineValid = true;
            joints.SpineMidValid = true;
            joints.ShoulderLValid = true;
            joints.ShoulderRValid = true;
            joints.NeckValid = true;
            joints.HeadValid = true;
            return joints;
        }

        /// <summary>
        /// Head orientation for a turn, a nod and a tilt in the same ZYX order the
        /// neck decomposes, so the synthetic face drives the neck the way a real one
        /// does. The X rotation is negated because the neck negates the camera-X
        /// angle to make "looking up" positive.
        /// </summary>
        internal static Vector4 HeadQuaternion(float yawDeg, float pitchDeg, float rollDeg)
        {
            const float degToRad = (float)(Math.PI / 180.0);
            Quaternion turn = Quaternion.CreateFromAxisAngle(Vector3.UnitY, yawDeg * degToRad);
            Quaternion nod = Quaternion.CreateFromAxisAngle(Vector3.UnitX, -pitchDeg * degToRad);
            Quaternion tilt = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, rollDeg * degToRad);
            Quaternion q = Quaternion.Multiply(Quaternion.Multiply(tilt, turn), nod);
            return new Vector4(q.X, q.Y, q.Z, q.W);
        }

        private static DepthPointCloud MakeDepth(MainJoints body)
        {
            List<Vector3> points = new List<Vector3>(4000);
            List<float> depths = new List<float>(4000);

            // Torso surface.
            for (float x = -0.24f; x <= 0.24f; x += 0.025f)
            {
                for (float y = -0.2f; y <= 0.28f; y += 0.025f)
                {
                    float nx = x / 0.24f;
                    float ny = (y - 0.04f) / 0.30f;
                    if (nx * nx + ny * ny > 1f)
                        continue;
                    float z = body.SpineShoulder.Z - 0.02f +
                              (float)Math.Sin(x * 22f + y * 18f) * 0.006f;
                    points.Add(new Vector3(x, y, z));
                    depths.Add(z);
                }
            }

            // Head.
            for (float x = -0.13f; x <= 0.13f; x += 0.025f)
            {
                for (float y = -0.13f; y <= 0.13f; y += 0.025f)
                {
                    float r = x * x + y * y;
                    if (r > 0.13f * 0.13f)
                        continue;
                    float z = body.Head.Z - 0.03f;
                    points.Add(new Vector3(body.Head.X + x, body.Head.Y + y, z));
                    depths.Add(z);
                }
            }

            AddLimb(points, depths, body.ShoulderL, body.ElbowL, 0.06f);
            AddLimb(points, depths, body.ElbowL, body.WristL, 0.055f);
            AddLimb(points, depths, body.ShoulderR, body.ElbowR, 0.06f);
            AddLimb(points, depths, body.ElbowR, body.WristR, 0.055f);

            // Sparse background plane gives depth layering something to read.
            for (float x = -0.8f; x <= 0.8f; x += 0.06f)
            {
                for (float y = -0.35f; y <= 0.75f; y += 0.06f)
                {
                    float z = 2.65f + (float)Math.Sin(x * 7f + y * 5f) * 0.02f;
                    points.Add(new Vector3(x, y, z));
                    depths.Add(z);
                }
            }

            float min = float.MaxValue;
            float max = float.MinValue;
            for (int i = 0; i < depths.Count; i++)
            {
                if (depths[i] < min) min = depths[i];
                if (depths[i] > max) max = depths[i];
            }
            // Match the live reader: trim the outer 2% so the synthetic
            // background does not flatten the depth ramp.
            if (depths.Count > 64)
            {
                float[] sorted = depths.ToArray();
                Array.Sort(sorted);
                int trim = Math.Max(1, sorted.Length / 50);
                float trimmedMin = sorted[trim];
                float trimmedMax = sorted[sorted.Length - 1 - trim];
                if (trimmedMax - trimmedMin >= 0.10f)
                {
                    min = trimmedMin;
                    max = trimmedMax;
                }
            }

            if (max - min < 0.05f)
                max = min + 0.05f;

            byte[] bins = new byte[points.Count];
            float range = max - min;
            for (int i = 0; i < points.Count; i++)
            {
                int bin = (int)((depths[i] - min) / range * 32f);
                if (bin < 0) bin = 0;
                if (bin > 31) bin = 31;
                bins[i] = (byte)bin;
            }

            return new DepthPointCloud(points.ToArray(), bins, min, max);
        }

        private static void AddLimb(List<Vector3> points, List<float> depths,
                                    Vector3 a, Vector3 b, float radius)
        {
            Vector3 direction = b - a;
            float length = direction.Length();
            if (length < 0.001f)
                return;
            Vector3 axis = direction / length;
            Vector3 side = Vector3.Normalize(Vector3.Cross(axis, Vector3.UnitZ));
            if (side.Length() < 0.001f)
                side = Vector3.UnitX;

            const int steps = 10;
            for (int i = 0; i <= steps; i++)
            {
                Vector3 center = a + direction * (i / (float)steps);
                for (int j = -2; j <= 2; j++)
                {
                    Vector3 p = center + side * (j / 2f * radius);
                    points.Add(p);
                    depths.Add(p.Z);
                }
            }
        }

        /// <summary>
        /// The synthetic camera feed. It carries the tracked skeleton, because this
        /// build has no 3D viewport: the camera box is the visualization. The body
        /// is a local frame, so it is projected with a fixed scale rather than a
        /// perspective divide.
        /// </summary>
        private static Image<Bgr, byte> MakeImage(Vector3[] joints)
        {
            const int width = 960;
            const int height = 540;
            Bitmap bitmap = new Bitmap(width, height);
            try
            {
                using (Graphics g = Graphics.FromImage(bitmap))
                using (LinearGradientBrush background = new LinearGradientBrush(
                    new Rectangle(0, 0, width, height),
                    Color.FromArgb(14, 26, 30), Color.FromArgb(6, 12, 15), 90f))
                {
                    g.SmoothingMode = SmoothingMode.AntiAlias;
                    g.FillRectangle(background, 0, 0, width, height);

                    using (Pen floor = new Pen(Color.FromArgb(30, 70, 76), 1f))
                    {
                        for (int i = 0; i < 8; i++)
                        {
                            int y = 360 + i * 22;
                            g.DrawLine(floor, 0, y, width, y);
                        }
                    }

                    using (Font font = new Font("Consolas", 10f))
                    using (SolidBrush brush = new SolidBrush(Color.FromArgb(200, 245, 166, 35)))
                    {
                        g.DrawString("PLACEHOLDER KINECT - SYNTHETIC BODY", font, brush, 18f, 18f);
                    }

                    if (joints != null && joints.Length >= 11)
                    {
                        Point[] p = new Point[joints.Length];
                        bool[] ok = new bool[joints.Length];
                        for (int i = 0; i < joints.Length; i++)
                        {
                            Vector3 v = joints[i];
                            if (float.IsNaN(v.X) || float.IsNaN(v.Y) || float.IsNaN(v.Z))
                                continue;
                            p[i] = new Point(
                                (int)Math.Round(width * 0.5f + v.X * 1400f),
                                (int)Math.Round(height * 0.42f - v.Y * 1200f - v.Z * 420f));
                            ok[i] = p[i].X > -40 && p[i].X < width + 40 &&
                                    p[i].Y > -40 && p[i].Y < height + 40;
                        }

                        using (Pen torso = new Pen(Color.FromArgb(190, 120, 170, 180), 3f))
                        using (Pen arm = new Pen(Color.FromArgb(235, 245, 166, 35), 4f))
                        {
                            Bone(g, torso, p, ok, 11, 0);
                            Bone(g, torso, p, ok, 0, 7);
                            Bone(g, torso, p, ok, 1, 2);
                            Bone(g, torso, p, ok, 11, 14);
                            Bone(g, arm, p, ok, 7, 8);
                            Bone(g, arm, p, ok, 8, 9);
                            Bone(g, arm, p, ok, 9, 10);
                        }

                        using (SolidBrush joint = new SolidBrush(Color.FromArgb(240, 245, 166, 35)))
                        using (SolidBrush spine = new SolidBrush(Color.FromArgb(220, 220, 220, 220)))
                        {
                            // Torso, head and the right arm only: the left arm is
                            // outside this build's scope and is not drawn.
                            int[] shown = { 0, 1, 2, 7, 8, 9, 10, 11 };
                            for (int k = 0; k < shown.Length; k++)
                            {
                                int i = shown[k];
                                if (!ok[i])
                                    continue;
                                bool isSpine = i == 0 || i == 11;
                                int r = isSpine ? 7 : 5;
                                g.FillEllipse(isSpine ? spine : joint,
                                              p[i].X - r, p[i].Y - r, r * 2, r * 2);
                            }
                        }

                        using (Font font = new Font("Segoe UI", 9f))
                        using (SolidBrush brush = new SolidBrush(Color.FromArgb(170, 200, 205, 210)))
                        {
                            g.DrawString("Torso and right arm - channels 5 / 6 / 7",
                                         font, brush, 18f, 40f);
                        }
                    }
                }

                return new Image<Bgr, byte>(bitmap);
            }
            finally
            {
                bitmap.Dispose();
            }
        }

        private static void Bone(Graphics g, Pen pen, Point[] points, bool[] ok, int a, int b)
        {
            if (a < points.Length && b < points.Length && ok[a] && ok[b])
                g.DrawLine(pen, points[a], points[b]);
        }

        // The 2D skeleton and its projection helpers lived here. The placeholder
        // now leaves the camera view clear and shows the FK inputs in the strip
        // above it; the 3D view is the only skeleton rendering.
    }

    /// <summary>
    /// Forward-kinematics sweep for the placeholder build. The body is the same
    /// canonical body as tools\math\ideal_poses.py: spine shoulder at the
    /// origin, spine mid 0.20 m below it, shoulders 0.36 m apart, links
    /// 0.28 / 0.26 / 0.09 m. Building the joints from angles means the C#
    /// solver and the Python oracle start from identical positions, and the
    /// only difference left is the implementation.
    /// </summary>
    internal static class PlaceholderSweep
    {
        private const float ShoulderHalfWidth = 0.18f;
        private const float UpperLength = 0.28f;
        private const float ForeLength = 0.26f;
        private const float HandLength = 0.09f;
        private const float ThumbOffset = 0.05f;
        private const float HandTipOffset = 0.07f;

        private const float DegToRad = (float)(Math.PI / 180.0);

        /// <summary>
        /// One generated pose. The angles are per side and per neck axis, so an
        /// asymmetric pose and a mirrored one are data, not a second code path.
        /// </summary>
        internal struct Case
        {
            public float[] Left;      // 7 arm angles, degrees
            public float[] Right;     // 7 arm angles, degrees
            public float[] Neck;      // 3 neck angles, degrees
            public float[] Lengths;   // 9 link lengths, metres
            public float NoiseMetres;
            public int Seed;
            public string Kind;       // ideal, noise, band, guard, demo, path, pose
            public string Name;
            public bool WristTracked;
            public bool ThumbParallel;
        }

        /// <summary>An empty case, never null-angle, so a caller cannot NRE.</summary>
        internal static Case MakeCase(float[] left, float[] right, float[] neck)
        {
            return MakeCase(left, right, neck, null);
        }

        /// <summary>
        /// The same, with the body's own link lengths. Null means the canonical
        /// nine, so an older caller and an older sweep file read the same body.
        /// </summary>
        internal static Case MakeCase(float[] left, float[] right, float[] neck,
                                      float[] lengths)
        {
            Case c;
            c.Left = SafeCopy(left, PlaceholderPoseFormat.AngleCount);
            c.Right = SafeCopy(right, PlaceholderPoseFormat.AngleCount);
            c.Neck = SafeCopy(neck, PlaceholderPoseFormat.NeckCount);
            c.Lengths = null;
            if (lengths != null)
                c.Lengths = SafeCopy(lengths, PlaceholderPoseFormat.LengthCount);
            c.NoiseMetres = 0f;
            c.Seed = 0;
            c.Kind = "ideal";
            c.Name = null;
            c.WristTracked = true;
            c.ThumbParallel = false;
            return c;
        }

        private static float[] SafeCopy(float[] source, int count)
        {
            float[] copy = new float[count];
            if (source == null)
                return copy;
            Array.Copy(source, copy, Math.Min(source.Length, count));
            return copy;
        }

        /// <summary>
        /// How far the head bone leans forward at a zero neck angle, as a
        /// fraction of its length (about five degrees). A perfectly vertical head
        /// sits on the yaw pole, where the neck inverse refuses to name a yaw, so
        /// the canonical body - and every pose built on it - leans the head the
        /// way a person holds it.
        /// </summary>
        internal const float HeadLeanFraction = DiagnosticsProbe.HeadLeanFraction;

        /// <summary>The head direction a zero neck angle means.</summary>
        internal static Vector3 NeutralHeadDirection(NeckFrame frame)
        {
            return DiagnosticsProbe.NeutralHeadDirection(frame);
        }

        /// <summary>Seven arm angles in part order.</summary>
        internal static float[] LegacyAngles(float p, float y, float r, float ep,
                                             float er, float wp, float wy)
        {
            return new float[] { p, y, r, ep, er, wp, wy };
        }

        /// <summary>Three neck angles in yaw, pitch, roll order.</summary>
        internal static float[] LegacyNeck(float yaw, float pitch, float roll)
        {
            return new float[] { yaw, pitch, roll };
        }

        /// <summary>
        /// The sixteen joints in PoseMemory order. Shared with the pose files:
        /// an inverse pose names its coordinates with these stems.
        /// </summary>
        internal static readonly string[] JointNames = DiagnosticsCsv.JointNames;

        private static List<Case> _legacy;

        /// <summary>The original 2488-row matrix, kept byte-for-byte comparable.</summary>
        internal static List<Case> LegacyCases()
        {
            if (_legacy == null)
                _legacy = BuildLegacyCases();
            return _legacy;
        }

        internal static int LegacyCaseCount
        {
            get { return LegacyCases().Count; }
        }

        private struct DemoKey
        {
            public float P, Y, R, Ep, Er, Wp, Wy;
        }

        private static DemoKey Key(float p, float y, float r, float ep,
                                   float er, float wp, float wy)
        {
            DemoKey k;
            k.P = p;
            k.Y = y;
            k.R = r;
            k.Ep = ep;
            k.Er = er;
            k.Wp = wp;
            k.Wy = wy;
            return k;
        }

        /// <summary>
        /// Slow waypoint loop. It opens with the elbow-roll block: first with
        /// wrist pitch and yaw together so the hand is not parallel to the
        /// forearm, then with the wrist straight. The rest moves one joint at a
        /// time, so the 3D view shows shoulder pitch, yaw, roll, elbow, wrist
        /// pitch and wrist yaw. The elbow is held at 70 degrees so the elbow
        /// plane and the hand plane stay observable.
        /// </summary>
        private static readonly DemoKey[] DemoPath = new DemoKey[]
        {
            Key(0f, 0f, 0f, 70f, 0f, 0f, 0f),

            // Saturation gate: straight (parallel, held), folded
            // (anti-parallel), then bent (non-parallel). Only the straight
            // pose may saturate.
            Key(0f, 0f, 0f, 0f, 60f, 0f, 0f),
            Key(0f, 0f, 0f, 0f, 60f, 0f, 0f),
            Key(0f, 0f, 0f, 180f, 60f, 0f, 0f),
            Key(0f, 0f, 0f, 70f, 60f, 0f, 0f),
            Key(0f, 0f, 0f, 70f, 0f, 0f, 0f),

            // Elbow roll with the hand bent away from the forearm.
            Key(0f, 0f, 0f, 70f, 60f, 45f, 60f),
            Key(0f, 0f, 0f, 70f, -60f, -45f, -60f),
            Key(0f, 0f, 0f, 70f, 0f, 0f, 0f),

            // Elbow roll with the hand parallel to the forearm.
            Key(0f, 0f, 0f, 70f, 60f, 0f, 0f),
            Key(0f, 0f, 0f, 70f, -60f, 0f, 0f),
            Key(0f, 0f, 0f, 70f, 0f, 0f, 0f),

            Key(90f, 0f, 0f, 70f, 0f, 0f, 0f),
            Key(-90f, 0f, 0f, 70f, 0f, 0f, 0f),
            Key(0f, 0f, 0f, 70f, 0f, 0f, 0f),

            Key(0f, 70f, 0f, 70f, 0f, 0f, 0f),
            Key(0f, -70f, 0f, 70f, 0f, 0f, 0f),
            Key(0f, 0f, 0f, 70f, 0f, 0f, 0f),

            Key(0f, 0f, 90f, 70f, 0f, 0f, 0f),
            Key(0f, 0f, -90f, 70f, 0f, 0f, 0f),
            Key(0f, 0f, 0f, 70f, 0f, 0f, 0f),

            Key(0f, 0f, 0f, 110f, 0f, 0f, 0f),
            Key(0f, 0f, 0f, 40f, 0f, 0f, 0f),
            Key(0f, 0f, 0f, 70f, 0f, 0f, 0f),

            Key(0f, 0f, 0f, 70f, 0f, 50f, 0f),
            Key(0f, 0f, 0f, 70f, 0f, -50f, 0f),
            Key(0f, 0f, 0f, 70f, 0f, 0f, 0f),

            Key(0f, 0f, 0f, 70f, 0f, 0f, 90f),
            Key(0f, 0f, 0f, 70f, 0f, 0f, -90f),
            Key(0f, 0f, 0f, 70f, 0f, 0f, 0f),
        };

        /// <summary>
        /// One display frame of the slow sweep. Each waypoint gets 3.5 s, so
        /// the loop runs for about 105 s. Angles are interpolated on the short
        /// arc, which keeps the roll and wrist channels from spinning a full
        /// turn at the -180/180 seam.
        /// </summary>
        public static Vector3[] PoseAt(float seconds, bool noise, out float[] angles)
        {
            const float SegmentSeconds = 3.5f;
            float total = Math.Max(0f, seconds) / SegmentSeconds;
            int segment = (int)total;
            int index = segment % DemoPath.Length;
            int next = (index + 1) % DemoPath.Length;
            float t = total - segment;
            float s = t * t * (3f - 2f * t);

            DemoKey a = DemoPath[index];
            DemoKey b = DemoPath[next];
            float[] arm = LegacyAngles(
                LerpAngle(a.P, b.P, s), LerpAngle(a.Y, b.Y, s), LerpAngle(a.R, b.R, s),
                LerpAngle(a.Ep, b.Ep, s), LerpAngle(a.Er, b.Er, s),
                LerpAngle(a.Wp, b.Wp, s), LerpAngle(a.Wy, b.Wy, s));
            Case c = MakeCase(arm, arm, null);
            c.NoiseMetres = noise ? 0.003f : 0f;
            c.Seed = 10000 + index * 101;
            c.Kind = "demo";
            angles = arm;
            return BuildBody(c);
        }

        /// <summary>
        /// The waypoints of the built-in route, sampled evenly, for a sweep file
        /// whose mode is "path". No interpolation: these are the poses the demo
        /// actually holds, so a recorded row matches what was on screen.
        /// </summary>
        internal static List<Case> PathCases(int samples)
        {
            List<Case> list = new List<Case>();
            int count = Math.Max(2, samples);
            for (int i = 0; i < count; i++)
            {
                int index = (int)Math.Round(i * (DemoPath.Length - 1) / (double)(count - 1));
                DemoKey k = DemoPath[index];
                float[] arm = LegacyAngles(k.P, k.Y, k.R, k.Ep, k.Er, k.Wp, k.Wy);
                Case c = MakeCase(arm, arm, null);
                c.Kind = "path";
                c.Name = "path#" + i.ToString(CultureInfo.InvariantCulture);
                list.Add(c);
            }
            return list;
        }

        /// <summary>
        /// Interpolates on the short arc, so the roll and wrist channels never
        /// spin a full turn at the -180/180 seam. Shared with the pose transition.
        /// </summary>
        internal static float LerpAngle(float from, float to, float t)
        {
            return from + Wrap180(to - from) * t;
        }

        /// <summary>
        /// Runs every case through the real IkSolver and writes one CSV row per
        /// pose. The row carries the 16 generated joints, the angles the pose was
        /// built from, and both arms' solved channels. A Python wrapper re-solves
        /// the same joints with the oracle and compares the two.
        /// </summary>
        /// <summary>
        /// The original entry point: the legacy matrix, recorded through the same
        /// writer the pose and sweep rows use. Kept so an old terminal invocation
        /// and an old CSV stay comparable.
        /// </summary>
        public static string Record(string path, out int caseCount, out string summary)
        {
            SweepRecordRequest request = new SweepRecordRequest();
            request.Path = path;
            request.Spec = null;
            return PlaceholderVerification.Record(request, out caseCount, out summary);
        }

        private static List<Case> BuildLegacyCases()
        {
            List<Case> cases = new List<Case>();

            float[] ps = new float[] { -150f, -90f, -45f, 0f, 45f, 90f, 150f };
            float[] ys = new float[] { -70f, -35f, 0f, 35f, 70f };
            float[] rs = new float[] { -135f, -45f, 0f, 45f, 135f };
            float[] eps = new float[] { 40f, 60f, 90f, 120f, 140f };
            for (int a = 0; a < ps.Length; a++)
                for (int b = 0; b < ys.Length; b++)
                    for (int c = 0; c < rs.Length; c++)
                        for (int d = 0; d < eps.Length; d++)
                            cases.Add(Ideal(ps[a], ys[b], rs[c], eps[d], 0f, 0f, 0f));

            float[] ers = new float[] { -150f, -90f, -45f, 0f, 45f, 90f, 150f };
            float[] wps = new float[] { -60f, -30f, 0f, 30f, 60f };
            float[] wys = new float[] { -150f, -90f, -45f, 0f, 45f, 90f, 150f };
            for (int a = 0; a < eps.Length; a++)
                for (int b = 0; b < ers.Length; b++)
                    for (int c = 0; c < wps.Length; c++)
                        for (int d = 0; d < wys.Length; d++)
                            cases.Add(Ideal(30f, 40f, 20f, eps[a], ers[b], wps[c], wys[d]));

            // The eight ideal families j..q, the same angles as
            // tools\math\ideal_poses.py. Roll is zero in all of them.
            cases.Add(Ideal(45f, 45f, 0f, 45f, 0f, 0f, 0f));
            cases.Add(Ideal(45f, -45f, 0f, 45f, 0f, 0f, 0f));
            cases.Add(Ideal(-45f, 45f, 0f, 45f, 0f, 0f, 0f));
            cases.Add(Ideal(-45f, -45f, 0f, 45f, 0f, 0f, 0f));
            cases.Add(Ideal(0f, 70f, 0f, 45f, 0f, 0f, 0f));
            cases.Add(Ideal(0f, 0f, 0f, 45f, 0f, 0f, 0f));
            cases.Add(Ideal(135f, 45f, 0f, 45f, 0f, 0f, 0f));
            cases.Add(Ideal(-135f, 45f, 0f, 45f, 0f, 0f, 0f));

            // Deterministic 1 / 3 / 5 mm joint noise on every seventeenth pose.
            int idealCount = cases.Count;
            for (int i = 0; i < idealCount; i += 17)
            {
                cases.Add(WithNoise(cases[i], 0.001f, 1000 + i));
                cases.Add(WithNoise(cases[i], 0.003f, 2000 + i));
                cases.Add(WithNoise(cases[i], 0.005f, 3000 + i));
            }

            // Documented guard cases. The Python oracle has no clamps, bands or
            // palm gate, so these are reported separately instead of scored.
            cases.Add(Guard(30f, 88f, 45f, 60f, 0f, 0f, 0f));
            cases.Add(Guard(30f, 90f, 45f, 60f, 0f, 0f, 0f));
            cases.Add(Guard(30f, 40f, 20f, 70f, 0f, 88f, 0f));
            cases.Add(Guard(30f, 40f, 20f, 70f, 0f, 90f, 0f));
            cases.Add(Guard(30f, 40f, 20f, 5f, 0f, 0f, 0f));
            cases.Add(Guard(30f, 40f, 20f, 175f, 0f, 0f, 0f));

            Case thumbGate = Guard(30f, 40f, 20f, 70f, 0f, 0f, 0f);
            thumbGate.ThumbParallel = true;
            cases.Add(thumbGate);

            Case lostWrist = Guard(30f, 40f, 20f, 70f, 0f, 0f, 0f);
            lostWrist.WristTracked = false;
            cases.Add(lostWrist);

            return cases;
        }

        private static Case Ideal(float p, float y, float r, float ep,
                                  float er, float wp, float wy)
        {
            float[] arm = LegacyAngles(p, y, r, ep, er, wp, wy);
            return MakeCase(arm, arm, null);
        }

        private static Case WithNoise(Case source, float sigma, int seed)
        {
            Case c = source;
            c.Kind = "noise";
            c.NoiseMetres = sigma;
            c.Seed = seed;
            return c;
        }

        private static Case Guard(float p, float y, float r, float ep,
                                  float er, float wp, float wy)
        {
            Case c = Ideal(p, y, r, ep, er, wp, wy);
            c.Kind = "guard";
            return c;
        }

        internal static Vector3[] BuildBody(Case c)
        {
            // A case without lengths is the canonical body; a case with them is
            // that body resized, which must not move a single solved angle.
            float[] lengths = c.Lengths != null
                ? c.Lengths
                : PlaceholderPoseFormat.DefaultLengths();
            return BuildBody(c.Left, c.Right, c.Neck, lengths);
        }

        /// <summary>
        /// The body a stored placeholder pose describes. A forward pose is walked
        /// through the same chain the sweep uses, with its own per-arm angles and
        /// link lengths; an inverse pose supplies the sixteen joints directly.
        /// Either way the result is the frame stage 1 hands the cards, and the
        /// frame the solver reads when the pose is an inverse one.
        /// </summary>
        public static Vector3[] BuildBody(PlaceholderPose pose)
        {
            // A sweep has no fixed body - it is an animation - so it never asks
            // for one. The neutral body keeps the call safe either way.
            if (pose == null || pose.IsSweep)
            {
                float[] zero = new float[PlaceholderPoseFormat.AngleCount];
                return BuildBody(zero, zero, PlaceholderPoseFormat.DefaultLengths());
            }

            if (pose.Kind == PlaceholderPoseKind.Inverse && pose.Joints != null)
                return (Vector3[])pose.Joints.Clone();

            return BuildBody(pose.Left, pose.Right, pose.Neck, pose.Lengths);
        }

        /// <summary>
        /// Forward-kinematics body from explicit per-arm angles and link lengths.
        /// Angles are degrees in the part order p, y, r, ep, er, wp, wy; lengths
        /// are metres in <see cref="PlaceholderPoseFormat.LengthKeys"/> order. The
        /// spine anchor is the origin, exactly like the sweep, so a pose file and
        /// the oracle describe the same body.
        /// </summary>
        public static Vector3[] BuildBody(float[] left, float[] right, float[] lengths)
        {
            return BuildBody(left, right, null, lengths);
        }

        /// <summary>
        /// The same chain with the neck angles applied, so the body carries the
        /// head orientation a pose file names instead of the wall clock. Zero
        /// neck angles leave the head straight up, exactly as before.
        /// </summary>
        public static Vector3[] BuildBody(float[] left, float[] right, float[] neck,
                                          float[] lengths)
        {
            float[] l = SafeAngles(left);
            float[] r = SafeAngles(right);
            float[] size = SafeLengths(lengths);

            Vector3[] j = new Vector3[16];
            float shoulderNeck = size[PlaceholderPoseFormat.ShoulderNeck];
            float neckHead = size[PlaceholderPoseFormat.NeckHead];

            j[0] = Vector3.Zero;
            j[1] = new Vector3(0f, shoulderNeck, 0f);
            j[2] = new Vector3(0f, shoulderNeck + neckHead, 0f);
            j[11] = new Vector3(0f, -size[PlaceholderPoseFormat.Torso], 0f);

            float half = size[PlaceholderPoseFormat.ShoulderLine] * 0.5f;
            BuildArm(j, true, l[0], l[1], l[2], l[3], l[4], l[5], l[6], half,
                     size[PlaceholderPoseFormat.UpperArm],
                     size[PlaceholderPoseFormat.LowerArm],
                     size[PlaceholderPoseFormat.WristHand],
                     size[PlaceholderPoseFormat.HandTip],
                     size[PlaceholderPoseFormat.HandThumb],
                     false, 0f, 0);
            BuildArm(j, false, r[0], r[1], r[2], r[3], r[4], r[5], r[6], half,
                     size[PlaceholderPoseFormat.UpperArm],
                     size[PlaceholderPoseFormat.LowerArm],
                     size[PlaceholderPoseFormat.WristHand],
                     size[PlaceholderPoseFormat.HandTip],
                     size[PlaceholderPoseFormat.HandThumb],
                     false, 0f, 0);
            ApplyNeck(j, neck, neckHead);
            return j;
        }

        /// <summary>
        /// Turns the head about the neck joint by the pose's neck angles, using
        /// the same frame and the same forward direction the neck inverse reads
        /// back. A pose and its measured angles are therefore one chain in both
        /// directions, not two conventions that have to be reconciled.
        /// </summary>
        private static void ApplyNeck(Vector3[] j, float[] neck, float neckHead)
        {
            MainJoints frameBody = new MainJoints();
            frameBody.SpineShoulder = j[0];
            frameBody.SpineMid = j[11];
            frameBody.ShoulderL = j[3];
            frameBody.ShoulderR = j[7];

            Vector3 up = Vector3.Normalize(j[1] - j[0]);
            j[2] = j[1] + up * neckHead;
        }

        private static float[] SafeAngles(float[] angles)
        {
            float[] safe = new float[PlaceholderPoseFormat.AngleCount];
            if (angles == null)
                return safe;
            int count = Math.Min(angles.Length, safe.Length);
            for (int i = 0; i < count; i++)
                safe[i] = angles[i];
            return safe;
        }

        /// <summary>A non-positive length would collapse a bone, so it falls back.</summary>
        private static float[] SafeLengths(float[] lengths)
        {
            float[] defaults = PlaceholderPoseFormat.DefaultLengths();
            if (lengths == null)
                return defaults;

            float[] safe = new float[defaults.Length];
            for (int i = 0; i < safe.Length; i++)
            {
                safe[i] = i < lengths.Length && lengths[i] > 0f ? lengths[i] : defaults[i];
            }
            return safe;
        }

        private static void AddArm(Vector3[] j, bool left, Case c)
        {
            float[] arm = left ? c.Left : c.Right;
            BuildArm(j, left, arm[0], arm[1], arm[2], arm[3], arm[4], arm[5], arm[6],
                     ShoulderHalfWidth, UpperLength, ForeLength, HandLength,
                     HandTipOffset, ThumbOffset, c.ThumbParallel,
                     c.NoiseMetres, c.Seed);
        }

        /// <summary>
        /// One arm of the chain: fk.py chapter 03 pitch -> yaw -> roll -> elbow with
        /// every distal axis carried on the link in front of it, then chapter 06's
        /// ZXY wrist product. The sweep, the oracle CSV and the stored pose files
        /// all come through here, so a pose file cannot drift from that chain.
        /// </summary>
        private static void BuildArm(Vector3[] j, bool left,
                                     float p, float y, float r, float ep,
                                     float er, float wp, float wy,
                                     float shoulderHalfWidth,
                                     float upperLength, float foreLength,
                                     float handLength, float tipOffset, float thumbOffset,
                                     bool thumbParallel, float noiseMetres, int seed)
        {
            float sigma = left ? -1f : 1f;

            Basis basis = Basis.Torso;
            basis = basis.Joint(new Vector3(1f, 0f, 0f), p);
            basis = basis.Joint(new Vector3(0f, 0f, 1f), -sigma * y);
            Vector3 upper = basis.Local(0f, 1f, 0f);
            basis = basis.Joint(new Vector3(0f, 1f, 0f), r);
            Vector3 hinge = basis.Local(1f, 0f, 0f);
            basis = basis.Joint(new Vector3(1f, 0f, 0f), ep);
            Vector3 fore = basis.Local(0f, 1f, 0f);

            // Chapter 06: pre = [h  f x h  f], then the ZXY wrist product.
            Basis pre = new Basis();
            pre.X = hinge;
            pre.Y = Vector3.Cross(fore, hinge);
            pre.Z = fore;

            Basis post = pre;
            post = post.Joint(new Vector3(0f, 0f, 1f), er);
            post = post.Joint(new Vector3(1f, 0f, 0f), wp);
            post = post.Joint(new Vector3(0f, 1f, 0f), wy);

            Vector3 shoulder = new Vector3(left ? -shoulderHalfWidth : shoulderHalfWidth, 0f, 0f);
            Vector3 elbow = shoulder + upper * upperLength;
            Vector3 wrist = elbow + fore * foreLength;
            Vector3 handDir = post.Local(0f, 0f, 1f);
            Vector3 thumbDir = post.Local(1f, 0f, 0f);
            Vector3 hand = wrist + handDir * handLength;
            Vector3 thumb = thumbParallel
                ? hand + handDir * thumbOffset
                : hand + thumbDir * thumbOffset;
            Vector3 tip = hand + handDir * tipOffset;

            if (noiseMetres > 0f)
            {
                Random rng = new Random(seed + (left ? 17 : 31));
                elbow = Noisy(elbow, noiseMetres, rng);
                wrist = Noisy(wrist, noiseMetres, rng);
                hand = Noisy(hand, noiseMetres, rng);
                thumb = Noisy(thumb, noiseMetres, rng);
                tip = Noisy(tip, noiseMetres, rng);
            }

            int at = left ? 3 : 7;
            j[at] = shoulder;
            j[at + 1] = elbow;
            j[at + 2] = wrist;
            j[at + 3] = hand;
            if (left)
            {
                j[12] = tip;
                j[13] = thumb;
            }
            else
            {
                j[14] = tip;
                j[15] = thumb;
            }
        }

        internal static MainJoints ToMainJoints(Vector3[] j, bool wristTracked)
        {
            MainJoints m = new MainJoints();
            m.SpineShoulder = j[0];
            m.Neck = j[1];
            m.Head = j[2];
            m.ShoulderL = j[3];
            m.ElbowL = j[4];
            m.WristL = j[5];
            m.HandL = j[6];
            m.ShoulderR = j[7];
            m.ElbowR = j[8];
            m.WristR = j[9];
            m.HandR = j[10];
            m.SpineMid = j[11];
            m.HandTipL = j[12];
            m.ThumbL = j[13];
            m.HandTipR = j[14];
            m.ThumbR = j[15];

            m.SpineValid = true;
            m.SpineMidValid = true;
            m.NeckValid = true;
            m.HeadValid = true;
            m.ShoulderLValid = true;
            m.ElbowLValid = true;
            m.WristLValid = wristTracked;
            m.HandLValid = true;
            m.ShoulderRValid = true;
            m.ElbowRValid = true;
            m.WristRValid = wristTracked;
            m.HandRValid = true;
            m.HandTipLValid = true;
            m.ThumbLValid = true;
            m.HandTipRValid = true;
            m.ThumbRValid = true;

            m.WristSeedL = true;
            m.WristSeedR = true;
            m.HandSideL = true;
            m.HandSideR = true;
            m.CalibrationReady = true;
            m.CalibrationExact = true;
            m.FaceConfidence = 0.9f;
            m.HeadRollDeg = 0f;
            m.HeadRollValid = true;
            m.FaceQuaternion = new Vector4(0f, 0f, 0f, 1f);
            m.FaceOrientationValid = true;

            // Same synthetic wrist orientation MakeBody supplies to the live
            // placeholder: local X palm side, local Z hand direction. The verify
            // sweep goes through here, so the right elbow roll must see it too.
            m.WristLOrientation = PlaceholderKinect.PalmOrientation(
                j[4], j[5], j[6], j[13]);
            m.WristLOrientationValid = true;
            m.WristROrientation = PlaceholderKinect.PalmOrientation(
                j[8], j[9], j[10], j[15]);
            m.WristROrientationValid = true;

            m.Partial = false;
            m.CoverageText = "sweep";
            m.TrackingReport = "sweep";
            return m;
        }

        internal static float MaxIdealDelta(float[] angles, Case c)
        {
            int[] left = ArmChannels.Left;
            int[] right = ArmChannels.Right;
            float worst = 0f;
            for (int i = 0; i < PlaceholderPoseFormat.AngleCount; i++)
            {
                worst = Math.Max(worst, Math.Abs(Wrap180(angles[left[i]] - c.Left[i])));
                worst = Math.Max(worst, Math.Abs(Wrap180(angles[right[i]] - c.Right[i])));
            }
            return worst;
        }




        internal static float Wrap180(float degrees)
        {
            return DiagnosticsProbe.Wrap180(degrees);
        }

        private static Vector3 Noisy(Vector3 v, float sigma, Random rng)
        {
            return v + new Vector3(
                sigma * Gaussian(rng),
                sigma * Gaussian(rng),
                sigma * Gaussian(rng));
        }

        private static float Gaussian(Random rng)
        {
            double u1 = 1.0 - rng.NextDouble();
            double u2 = rng.NextDouble();
            return (float)(Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Cos(2.0 * Math.PI * u2));
        }

        private struct Basis
        {
            public Vector3 X, Y, Z;

            public static Basis Torso
            {
                get
                {
                    Basis b;
                    b.X = new Vector3(1f, 0f, 0f);
                    b.Y = new Vector3(0f, 0f, -1f);
                    b.Z = new Vector3(0f, 1f, 0f);
                    return b;
                }
            }

            public Vector3 Local(float x, float y, float z)
            {
                return X * x + Y * y + Z * z;
            }

            public Basis Joint(Vector3 localAxis, float degrees)
            {
                Vector3 axis = Local(localAxis.X, localAxis.Y, localAxis.Z);
                Basis r;
                r.X = Rodrigues(X, axis, degrees);
                r.Y = Rodrigues(Y, axis, degrees);
                r.Z = Rodrigues(Z, axis, degrees);
                return r;
            }
        }

        private static Vector3 Rodrigues(Vector3 v, Vector3 axis, float degrees)
        {
            float lengthSquared = axis.LengthSquared();
            if (lengthSquared < 1e-12f)
                return v;

            Vector3 k = axis / (float)Math.Sqrt(lengthSquared);
            float radians = degrees * DegToRad;
            float cos = (float)Math.Cos(radians);
            float sin = (float)Math.Sin(radians);
            return v * cos + Vector3.Cross(k, v) * sin + k * Vector3.Dot(k, v) * (1f - cos);
        }
    }

    /// <summary>
    /// What one verification run should record: a sweep, the static pose
    /// registry, or both, and the shard window the run owns.
    /// </summary>
    internal sealed class SweepRecordRequest
    {
        /// <summary>Where the CSV goes; created if its folder is missing.</summary>
        public string Path;

        /// <summary>The saved sweep, or null for the legacy matrix.</summary>
        public SweepSpecFile Spec;

        /// <summary>Static poses to append as their own rows; null for none.</summary>
        public KinematicsPose[] Poses;

        /// <summary>First generated case this shard owns.</summary>
        public int First;

        /// <summary>How many generated cases; 0 means to the end.</summary>
        public int Count;

        /// <summary>False for a pose-only run, so no sweep rows are written.</summary>
        public bool IncludeSweep = true;

        /// <summary>
        /// Also solve every row with the compiled part modules and report the gap
        /// to the loaded equation model. That is the cheap check after an IK-tab
        /// edit: it costs one more solve per row and needs no new recording.
        /// </summary>
        public bool CompareModel;

        public SweepRecordRequest()
        {
            First = 0;
            Count = 0;
            IncludeSweep = true;
            CompareModel = false;
        }
    }

    /// <summary>
    /// The one numerical verification pass for the placeholder build. It builds
    /// the body for every case, solves it with the live <see cref="IkSolver"/>,
    /// walks the solved angles back through the shipping forward chain, reads
    /// the neck from the head direction and runs the five-channel map, and
    /// writes one CSV row that carries every input and every output. The same
    /// row feeds two legs:
    ///
    ///   P1  solved angles vs the angles the body was built from  (C#, 1e-3 deg)
    ///   P3  the rebuilt elbow, wrist and hand vs the input joints (C#, 1e-6 m)
    ///   neck  head direction vs the pose's neck angles            (C#, 1e-4 deg)
    ///
    /// The Python checker re-solves the same joints with the independent oracle
    /// and closes the other two legs (P2 angles, P4 points), which is why the
    /// CSV carries the body, not only the answer.
    ///
    /// Rows are classified from the row itself - banded when a wrist channel is
    /// inside its blend band, guarded when the pose is at the roll or yaw gate -
    /// so a documented hold is reported instead of scored as a failure.
    /// </summary>
    internal static class PlaceholderVerification
    {
        public const float AngleToleranceDeg = 1e-3f;
        public const float PointToleranceMetres = 1e-6f;
        public const float NeckToleranceDeg = 1e-4f;

        private static readonly string[] AngleNames =
            new string[] { "p", "y", "r", "ep", "er", "wp", "wy" };

        /// <summary>
        /// Runs one pass and writes the CSV. The return value is the terminal
        /// echo: PASS/FAIL, the path, and the worst value per leg.
        /// </summary>
        public static string Record(SweepRecordRequest request, out int rowCount, out string summary)
        {
            rowCount = 0;
            summary = null;
            if (request == null || string.IsNullOrEmpty(request.Path))
                return "verify: no output path";

            string folder = Path.GetDirectoryName(request.Path);
            if (!string.IsNullOrEmpty(folder))
                Directory.CreateDirectory(folder);

            bool truncated = false;
            List<PlaceholderSweep.Case> cases;
            if (!request.IncludeSweep)
                cases = new List<PlaceholderSweep.Case>();
            else if (request.Spec == null)
                cases = PlaceholderSweep.LegacyCases();
            else
                cases = SweepCases.Build(request.Spec, out truncated);

            int first = Math.Max(0, request.First);
            int count = request.Count <= 0
                ? Math.Max(0, cases.Count - first)
                : Math.Min(request.Count, Math.Max(0, cases.Count - first));

            bool poseRows = first == 0 && request.Poses != null && request.Poses.Length > 0;

            IkSolver solver = new IkSolver();
            ScopeProfile profile = DemoScopes.Get(DemoScope.All);

            // One canonical calibration for every row: without it the first case
            // would latch the reference and the rows would depend on their order.
            MainJoints canonical = CanonicalBody();
            solver.Calibrate(canonical);

            Stats stats = new Stats();
            using (StreamWriter writer = new StreamWriter(request.Path, false,
                                                          new UTF8Encoding(false)))
            {
                DiagnosticsCsv.WriteHeader(writer);
                for (int n = 0; n < count; n++)
                    Score(writer, solver, profile, cases[first + n],
                          first + n, stats, request.CompareModel);

                if (poseRows)
                {
                    for (int i = 0; i < request.Poses.Length; i++)
                    {
                        PlaceholderSweep.Case c = PoseCase(request.Poses[i]);
                        Score(writer, solver, profile, c, first + count + i,
                              stats, request.CompareModel);
                    }
                }
            }

            rowCount = count + (poseRows ? request.Poses.Length : 0);
            summary = stats.Summary(rowCount, request, truncated);
            return (stats.Pass ? "PASS" : "FAIL") + " " + request.Path + "  " + summary;
        }

        /// <summary>The static registry as cases: one row per named pose.</summary>
        public static List<PlaceholderSweep.Case> PoseCases()
        {
            List<PlaceholderSweep.Case> list = new List<PlaceholderSweep.Case>();
            KinematicsPose[] poses = KinematicsCases.Static;
            for (int i = 0; i < poses.Length; i++)
                list.Add(PoseCase(poses[i]));
            return list;
        }

        private static PlaceholderSweep.Case PoseCase(KinematicsPose pose)
        {
            PlaceholderSweep.Case c = PlaceholderSweep.MakeCase(pose.Left, pose.Right, pose.Neck);
            c.Kind = "pose";
            c.Name = pose.Name;
            // The one body angles cannot build: a thumb folded onto the hand.
            c.ThumbParallel = pose.InverseOnly;
            return c;
        }

        private static MainJoints CanonicalBody()
        {
            float[] zero = new float[PlaceholderPoseFormat.AngleCount];
            Vector3[] joints = PlaceholderSweep.BuildBody(
                zero, zero, null, PlaceholderPoseFormat.DefaultLengths());
            return PlaceholderSweep.ToMainJoints(joints, true);
        }

        /// <summary>Body, solve, forward rebuild, neck, one row.</summary>
        private static void Score(StreamWriter writer, IkSolver solver, ScopeProfile profile,
                                  PlaceholderSweep.Case c,
                                  int index, Stats stats, bool compareModel)
        {
            Vector3[] joints = PlaceholderSweep.BuildBody(c);
            MainJoints current = PlaceholderSweep.ToMainJoints(joints, c.WristTracked);

            // The measurement itself is shared with the main build's live capture
            // (14_Diagnostics.cs), so a synthetic row and a captured row are
            // produced by one probe and carry the same columns.
            DiagnosticsOutcome outcome = DiagnosticsProbe.Measure(
                solver, profile, current, joints, c.Name, index, c.Kind,
                c.NoiseMetres, c.Left, c.Right, c.Neck,
                c.Lengths != null ? c.Lengths : PlaceholderPoseFormat.DefaultLengths(),
                compareModel);

            DiagnosticsCsv.WriteRow(writer, outcome.Row);
            stats.Add(index, c, outcome.Kind, outcome.Result, outcome.Forward, joints,
                      outcome.NeckDirection, outcome.NeckOk, outcome.Held);
            stats.AddModel(outcome.ModelDiff, outcome.ModelState, index, c);
        }

        /// <summary>Worst value per leg, the counts, and whether the run passes.</summary>
        private sealed class Stats
        {
            public int Rows;
            public int Ideal;
            public int Noise;
            public int Band;
            public int Guard;
            public int Pose;
            public int Pole;
            public int Unsolved;

            public float WorstP1;
            public string WorstP1At;
            public float WorstP3;
            public string WorstP3At;
            public float WorstNeck;
            public string WorstNeckAt;

            /// <summary>Model vs compiled parity, when the run asked for it.</summary>
            public bool ModelCompared;
            public float WorstModel;
            public string WorstModelAt;
            public int ModelStateRows;

            public void AddModel(float diff, int state, int index, PlaceholderSweep.Case c)
            {
                ModelCompared = true;
                if (diff > WorstModel)
                {
                    WorstModel = diff;
                    WorstModelAt = Name(c, index);
                }
                if (state > 0)
                    ModelStateRows++;
            }

            /// <summary>Rows the solver held; reported with their distance to the pose.</summary>
            public int HeldRows;
            public float WorstHeld;
            public string WorstHeldAt;

            /// <summary>Rows with a bent wrist, where the hand point is report-only.</summary>
            public int WristBent;
            public float WorstHand;
            public string WorstHandAt;

            public bool Pass = true;

            /// <summary>The first scored violation, with its case and channel.</summary>
            public string FirstFail;

            private void Fail(string what, float value)
            {
                Pass = false;
                if (FirstFail == null)
                    FirstFail = what + " = " +
                                value.ToString("0.######", CultureInfo.InvariantCulture);
            }

            public void Add(int index, PlaceholderSweep.Case c, string kind, IkResult result,
                            Vector3[] forward, Vector3[] joints, float neckDirection,
                            bool neckOk, bool held)
            {
                Rows++;
                if (string.Equals(kind, "band", StringComparison.Ordinal)) Band++;
                else if (string.Equals(kind, "guard", StringComparison.Ordinal)) Guard++;
                else if (string.Equals(kind, "noise", StringComparison.Ordinal)) Noise++;
                else if (string.Equals(kind, "pose", StringComparison.Ordinal)) Pose++;
                else Ideal++;

                bool scored = string.Equals(kind, "ideal", StringComparison.Ordinal) ||
                              string.Equals(kind, "noise", StringComparison.Ordinal) ||
                              string.Equals(kind, "pose", StringComparison.Ordinal) ||
                              string.Equals(kind, "path", StringComparison.Ordinal);

                // A held row's angles are the previous frame's, so the distance to
                // the pose is how far the solver is from the pose, reported by
                // count and worst value. Hiding it would lose a finding.
                if (held)
                {
                    HeldRows++;
                    float gap = PlaceholderSweep.MaxIdealDelta(result.Angles, c);
                    if (gap > WorstHeld)
                    {
                        WorstHeld = gap;
                        WorstHeldAt = Name(c, index);
                    }
                }

                int[] leftMap = ArmChannels.Left;
                int[] rightMap = ArmChannels.Right;
                string where = Name(c, index);

                for (int i = 0; i < leftMap.Length; i++)
                {
                    float d = Math.Abs(PlaceholderSweep.Wrap180(
                        result.Angles[leftMap[i]] - c.Left[i]));
                    if (scored && d > WorstP1)
                    {
                        WorstP1 = d;
                        WorstP1At = where + " L " + AngleNames[i];
                    }
                    if (scored && d > AngleToleranceDeg)
                        Fail(where + " P1 " + AngleNames[i], d);

                    d = Math.Abs(PlaceholderSweep.Wrap180(
                        result.Angles[rightMap[i]] - c.Right[i]));
                    if (scored && d > WorstP1)
                    {
                        WorstP1 = d;
                        WorstP1At = where + " R " + AngleNames[i];
                    }
                    if (scored && d > AngleToleranceDeg)
                        Fail(where + " P1 " + AngleNames[i], d);
                }

                // Elbow and wrist are decided by the shoulder and the elbow, so they
                // close for every pose. The hand point is the wrist pair's, and the
                // shipping forward draws that pair with the elbow hinge standing in
                // for the palm side - exact only near a straight wrist. A bent wrist
                // is therefore reported as its own count, never scored.
                int[] leftPoints = new int[] { 4, 5, 6 };
                int[] rightPoints = new int[] { 8, 9, 10 };
                bool wristStraight =
                    Math.Abs(result.Angles[leftMap[5]]) <= 5f &&
                    Math.Abs(result.Angles[leftMap[6]]) <= 5f &&
                    Math.Abs(result.Angles[rightMap[5]]) <= 5f &&
                    Math.Abs(result.Angles[rightMap[6]]) <= 5f;

                for (int i = 0; i < 3; i++)
                {
                    float dl = Vector3.Distance(forward[leftPoints[i]], joints[leftPoints[i]]);
                    float dr = Vector3.Distance(forward[rightPoints[i]], joints[rightPoints[i]]);
                    float d = Math.Max(dl, dr);

                    if (i == 2 && !wristStraight)
                    {
                        WristBent++;
                        if (d > WorstHand)
                        {
                            WorstHand = d;
                            WorstHandAt = where;
                        }
                        continue;
                    }

                    if (scored && d > WorstP3)
                    {
                        WorstP3 = d;
                        WorstP3At = where + (dl >= dr ? " L" : " R") + " point " + i;
                    }
                    if (scored && d > PointToleranceMetres)
                        Fail(where + " P3 point " + i, d);
                }

                if (!neckOk)
                    Pole++;

                if (scored && neckDirection > WorstNeck)
                {
                    WorstNeck = neckDirection;
                    WorstNeckAt = where + " neck";
                }
                if (scored && neckDirection > NeckToleranceDeg)
                    Fail(where + " neck direction", neckDirection);

                if (!scored)
                    return;

                for (int i = 0; i < leftMap.Length; i++)
                {
                    if (!result.SolvedChannels[leftMap[i]] ||
                        !result.SolvedChannels[rightMap[i]])
                    {
                        Unsolved++;
                        Fail(where + " unsolved channel", 0f);
                    }
                }
            }

            private static string Name(PlaceholderSweep.Case c, int index)
            {
                return string.IsNullOrEmpty(c.Name)
                    ? "case " + index.ToString(CultureInfo.InvariantCulture)
                    : c.Name;
            }

            public string Summary(int rows, SweepRecordRequest request, bool truncated)
            {
                string label = !request.IncludeSweep
                    ? "poses"
                    : request.Spec == null ? "legacy" : (request.Spec.Name ?? "sweep");
                StringBuilder text = new StringBuilder();
                text.Append(request.IncludeSweep ? "sweep " : "run ").Append(label);
                if (request.First != 0 || request.Count != 0)
                    text.Append(" shard ").Append(request.First.ToString(CultureInfo.InvariantCulture))
                        .Append("+").Append(request.Count.ToString(CultureInfo.InvariantCulture));
                text.Append(" | rows ").Append(rows.ToString(CultureInfo.InvariantCulture))
                    .Append(" (ideal ").Append(Ideal.ToString(CultureInfo.InvariantCulture))
                    .Append(", noise ").Append(Noise.ToString(CultureInfo.InvariantCulture))
                    .Append(", band ").Append(Band.ToString(CultureInfo.InvariantCulture))
                    .Append(", guard ").Append(Guard.ToString(CultureInfo.InvariantCulture))
                    .Append(", pose ").Append(Pose.ToString(CultureInfo.InvariantCulture))
                    .Append(", pole ").Append(Pole.ToString(CultureInfo.InvariantCulture))
                    .Append(")");
                text.Append(string.Format(CultureInfo.InvariantCulture,
                    " | P1 {0:0.######} deg", WorstP1));
                if (WorstP1At != null)
                    text.Append(" @").Append(WorstP1At);
                text.Append(string.Format(CultureInfo.InvariantCulture,
                    " | P3 {0:0.######} m", WorstP3));
                if (WorstP3At != null)
                    text.Append(" @").Append(WorstP3At);
                text.Append(string.Format(CultureInfo.InvariantCulture,
                    " | neck {0:0.######} deg", WorstNeck));
                if (WorstNeckAt != null)
                    text.Append(" @").Append(WorstNeckAt);
                if (ModelCompared)
                {
                    text.Append(string.Format(CultureInfo.InvariantCulture,
                        " | model vs compiled {0:0.######} deg, state rows {1}",
                        WorstModel, ModelStateRows));
                    if (WorstModelAt != null)
                        text.Append(" @").Append(WorstModelAt);
                }
                if (HeldRows > 0)
                {
                    text.Append(string.Format(CultureInfo.InvariantCulture,
                        " | held {0} rows, worst pose gap {1:0.###} deg",
                        HeldRows, WorstHeld));
                    if (WorstHeldAt != null)
                        text.Append(" @").Append(WorstHeldAt);
                }
                if (WristBent > 0)
                    text.Append(string.Format(CultureInfo.InvariantCulture,
                        " | hand report-only {0:0.######} m in {1} rows",
                        WorstHand, WristBent));
                if (WorstHandAt != null && WristBent > 0)
                    text.Append(" @").Append(WorstHandAt);
                text.Append(" | unsolved ").Append(Unsolved.ToString(CultureInfo.InvariantCulture));
                if (truncated)
                    text.Append(" | TRUNCATED at the case cap");
                if (FirstFail != null)
                    text.Append(" | first fail ").Append(FirstFail);
                text.Append(Pass ? " | PASS" : " | FAIL");
                return text.ToString();
            }
        }
    }

    /// <summary>
    /// Safety profile for the placeholder build when it is wired to a real board.
    /// The placeholder animates a synthetic body through all 19 channels at 25 Hz,
    /// which is exactly the traffic a rig should never receive unfiltered, so its
    /// motion is capped at the slowest values that still move, kept inside a narrow
    /// window around the park pose, and stripped of saturation. Its config lives in
    /// its own file, so none of this can leak into the rig's calibration.
    /// </summary>
    internal static class PlaceholderSafety
    {
        /// <summary>Slowest speed that still produces motion.</summary>
        public const float SpeedUnitsPerSec = 10f;

        /// <summary>Slowest acceleration that still completes a move.</summary>
        public const float AccelUnitsPerSec2 = 30f;

        /// <summary>Long smoothing time constant: no step in the stream is followed sharply.</summary>
        public const float TauMs = 250f;

        /// <summary>Wider deadband: jitter is dropped instead of sent.</summary>
        public const float DeadbandDeg = 0.5f;

        /// <summary>Park in the middle of the window, never at an end stop.</summary>
        public const float ParkDeg = 90f;

        /// <summary>Half-width of the window the placeholder may move inside.</summary>
        public const float EnvelopeDeg = 15f;

        public static void ApplyLimits(ServoConfig[] servos)
        {
            if (servos == null)
                return;

            for (int i = 0; i < servos.Length; i++)
            {
                ServoConfig c = servos[i];
                if (c == null)
                    continue;

                c.SpeedDegPerSec = Math.Min(c.SpeedDegPerSec, SpeedUnitsPerSec);
                c.AccelDegPerSec2 = Math.Min(c.AccelDegPerSec2, AccelUnitsPerSec2);
                c.TauMs = Math.Max(c.TauMs, TauMs);
                c.DeadbandDeg = Math.Max(c.DeadbandDeg, DeadbandDeg);
                c.SatEnabled = false;
                // Same rule as the rig build: the park degree is pulled inside the
                // channel's Servo min/max through the one shared clamp.
                c.NeutralDeg = ParkDeg;
                RobotConfig.ClampNeutral(c);
            }
        }

        /// <summary>
        /// Final clamp on a servo degree the placeholder is about to send: the park
        /// pose plus or minus the envelope, intersected with the channel's own soft
        /// travel. Applied after remap and saturation, before the deadband.
        /// </summary>
        public static float ClampServo(ServoConfig c, float degrees)
        {
            if (c == null)
                return Clamp(degrees, 0f, 180f);

            float park = Clamp(ParkDeg, c.ServoMin, c.ServoMax);
            float low = Math.Max(Clamp(c.ServoMin, 0f, 180f), park - EnvelopeDeg);
            float high = Math.Min(Clamp(c.ServoMax, 0f, 180f), park + EnvelopeDeg);
            return Clamp(degrees, low, high);
        }

        private static float Clamp(float value, float low, float high)
        {
            if (low > high)
            {
                float swap = low;
                low = high;
                high = swap;
            }
            if (value < low) return low;
            if (value > high) return high;
            return value;
        }
    }
}
#endif

