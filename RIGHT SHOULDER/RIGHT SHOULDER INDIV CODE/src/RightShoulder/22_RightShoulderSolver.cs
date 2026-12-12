// System: S5 Arm Geometry & IK - right shoulder only.
using System;
using System.Numerics;

namespace robotics_control
{
    /// <summary>
    /// What happened to one servo channel this frame.
    ///
    /// Excluded: the runtime profile does not drive this channel, so there is no
    /// angle at all. Unobservable: the part is active but the joints this angle
    /// is built from were not measured, so the channel holds and the readout shows
    /// a dash instead of the held number. Solved: this frame's geometry produced
    /// the angle.
    /// </summary>
    public enum ChannelState
    {
        Excluded = 0,
        Unobservable = 1,
        Solved = 2
    }

    /// <summary>One frame of right-shoulder angles and the state beside them.</summary>
    public sealed class IkResult
    {
        /// <summary>The joint angles, absolute against the torso (one per channel).</summary>
        public float[] Angles;

        /// <summary>
        /// The angles the servo map and the readout use: the solved angles with the
        /// roll channel moved onto the pose it was calibrated on. The geometry in
        /// <see cref="Angles"/> stays absolute.
        /// </summary>
        public float[] OutputAngles;

        /// <summary><see cref="OutputAngles"/> wrapped onto -180..180, for the readout.</summary>
        public float[] DisplayAngles;

        public bool ReachOk;

        /// <summary>One flag per servo channel: true when this frame produced the number.</summary>
        public bool[] SolvedChannels;

        /// <summary>Per channel: excluded, unobservable or solved.</summary>
        public ChannelState[] ChannelStates;

        /// <summary>
        /// The IK-reconstructed arm in camera space, laid out like
        /// <see cref="MainJoints.ToArray"/>. This build does not draw the solved
        /// arm, so it stays null; the diagnosis helper treats null as "no forward
        /// leg" and keeps the row well formed.
        /// </summary>
        public Vector3[] SolvedPoints;

        /// <summary>Always false in this build; the compiled module cannot go undefined.</summary>
        public bool GuardTripped;

        public string GuardDetail;
    }

    /// <summary>
    /// Bridge between stage 1 and the right shoulder module.
    ///
    /// In:  a validated MainJoints from stage 1.
    /// Out: one float[19] of joint angles that the servo map turns into servo
    ///      degrees. Calibrate latches the neutral pose and builds the arm chain
    ///      frame; Solve runs the right shoulder module on the enabled channels.
    ///
    /// This file holds no joint equation. The shoulder angles are written inside
    /// individual-parts\RightShoulder\20_RightShoulder-inverse-kinematics.cs, which
    /// is copied unchanged from the integrated build. Only this orchestration is
    /// reduced to the one part.
    /// </summary>
    public sealed class IkSolver
    {
        private static readonly Vector3 WorldUp = new Vector3(0f, 1f, 0f);
        private static readonly Vector3 WorldRight = new Vector3(1f, 0f, 0f);

        /// <summary>The one channel reported relative to the calibration pose.</summary>
        private static readonly int[] RollChannels =
        {
            (int)ServoIndex.RShoulderRoll
        };

        private readonly float[] _rollReference = new float[RobotConfig.ServoCount];

        private bool _calibrated;
        private bool _provisional;
        private MainJoints _neutral;
        private ChainFrame _armR;

        /// <summary>True once the operator has calibrated against a real pose.</summary>
        public bool IsCalibrated
        {
            get { return _calibrated; }
        }

        /// <summary>
        /// True while the solver runs on the built-in arms-forward reference instead
        /// of a calibrated pose. The angles are live either way; calibration only
        /// refines them, which is why it is the last step and not a gate.
        /// </summary>
        public bool IsProvisional
        {
            get { return _provisional; }
        }

        /// <summary>
        /// Clears the calibration so the next arms-forward pose, or the Calibrate
        /// button, can rebuild the neutral pose. Used when a bad pose was latched.
        /// </summary>
        public void ResetCalibration()
        {
            _calibrated = false;
            _provisional = false;
            _neutral = null;
            _armR = null;
            for (int i = 0; i < _rollReference.Length; i++)
                _rollReference[i] = 0f;
        }

        /// <summary>Latches the operator's pose as the reference for the shoulder roll.</summary>
        public void Calibrate(MainJoints s)
        {
            if (s == null)
                return;

            BuildReference(s);
            CaptureRollReference(s);
            _calibrated = true;
            _provisional = false;
        }

        /// <summary>
        /// Records the shoulder roll of the calibration pose, so the channel reports
        /// zero there and everything else is relative to it.
        /// </summary>
        private void CaptureRollReference(MainJoints pose)
        {
            for (int i = 0; i < _rollReference.Length; i++)
                _rollReference[i] = 0f;

            float[] angles = NeutralAngles();
            SolveArm(pose, angles, _armR, null, null);

            for (int i = 0; i < RollChannels.Length; i++)
                _rollReference[RollChannels[i]] = angles[RollChannels[i]];
        }

        /// <summary>
        /// The reference the solver starts on: the body's own geometry with the arm
        /// forward, level and straight, at the measured bone lengths.
        /// </summary>
        private static MainJoints ProvisionalNeutral(MainJoints live)
        {
            Vector3 lateral = SafeNormalize(live.ShoulderR - live.ShoulderL, WorldRight);
            lateral.Y = 0f;
            lateral = SafeNormalize(lateral, WorldRight);

            // The operator faces the sensor, so forward is the camera's -Z.
            Vector3 forward = SafeNormalize(
                Vector3.Cross(WorldUp, lateral), new Vector3(0f, 0f, -1f));

            MainJoints n = new MainJoints();
            n.SpineShoulder = live.SpineShoulder;
            n.SpineMid = live.SpineMid;
            n.Neck = live.Neck;
            n.Head = live.Head;
            n.ShoulderL = live.ShoulderL;
            n.ShoulderR = live.ShoulderR;

            float upperR = BoneLength(live.ShoulderR, live.ElbowR, MathParameters.DefaultUpperArmMetres);
            float foreR = BoneLength(live.ElbowR, live.WristR, MathParameters.DefaultForearmMetres);
            float handR = BoneLength(live.WristR, live.HandR, MathParameters.DefaultHandMetres);

            n.ElbowR = n.ShoulderR + forward * upperR;
            n.WristR = n.ElbowR + forward * foreR;
            n.HandR = n.WristR + forward * handR;
            return n;
        }

        /// <summary>Measured bone length, or the default when the joint is degenerate.</summary>
        private static float BoneLength(Vector3 from, Vector3 to, float fallback)
        {
            float length = Vector3.Distance(from, to);
            return length >= MathParameters.BoneMinMetres &&
                   length <= MathParameters.BoneMaxMetres ? length : fallback;
        }

        /// <summary>Axis frames for the neutral pose.</summary>
        private void BuildReference(MainJoints neutralPose)
        {
            _neutral = neutralPose;
            TorsoAxes torso = TorsoAxes.FromBody(neutralPose);
            _armR = ArmGeometry.BuildArm(
                neutralPose.ShoulderR, neutralPose.ElbowR, neutralPose.WristR, false, torso);
        }

        /// <summary>
        /// Solves the channels this frame's measured joints can support. A channel
        /// whose essential joints were not measured holds its previous angle and is
        /// reported as unobservable, so nothing invented reaches the readout or the
        /// Arduino.
        /// </summary>
        public IkResult Solve(MainJoints current, float[] previous, ScopeProfile profile,
                              out bool reachOk)
        {
            IkResult result = new IkResult();
            result.Angles = previous != null ? (float[])previous.Clone() : NeutralAngles();
            float[] before = (float[])result.Angles.Clone();
            result.SolvedChannels = new bool[RobotConfig.ServoCount];
            result.ChannelStates = new ChannelState[RobotConfig.ServoCount];
            result.GuardTripped = false;
            result.GuardDetail = null;
            reachOk = false;

            if (current == null)
            {
                Project(result, profile);
                return result;
            }

            // Pre-calibration: build the launch reference from the body itself, once,
            // so the shoulder solves from the first tracked frame.
            if (!_calibrated && _neutral == null)
            {
                if (!CanBuildReference(current))
                {
                    Project(result, profile);
                    return result;
                }

                BuildReference(ProvisionalNeutral(current));
                _provisional = true;
            }

            bool rightActive = profile.RightActive;

            // Which channels this frame's measured joints can actually produce.
            bool[] gate = ChannelGate(current);

            bool okR = true;
            if (rightActive)
                okR = SolveArm(current, result.Angles, _armR, result.SolvedChannels, gate);

            // Hold every channel this frame cannot measure. Restoring the value
            // makes a held channel bit-identical to the previous frame.
            for (int i = 0; i < RobotConfig.ServoCount; i++)
            {
                bool solved = gate[i] && result.SolvedChannels[i];
                if (!solved)
                    result.Angles[i] = before[i];
                result.SolvedChannels[i] = solved;
            }

            Project(result, profile);

            reachOk = !rightActive || !current.RightArmValid || okR;
            result.ReachOk = reachOk;
            return result;
        }

        /// <summary>
        /// A channel set to zero everywhere. Zero is the joint's own zero - arm
        /// forward, level and straight - because the remap, not the channel, holds
        /// the mechanical offset.
        /// </summary>
        public static float[] NeutralAngles()
        {
            return new float[RobotConfig.ServoCount];
        }

        /// <summary>
        /// The compiled modules are the only path here, so this is the same solve.
        /// It exists so the diagnosis helper's "model versus compiled" leg compiles
        /// and reports a zero difference.
        /// </summary>
        public IkResult SolveCompiled(MainJoints current, float[] previous,
                                      ScopeProfile profile, out bool reachOk)
        {
            return Solve(current, previous, profile, out reachOk);
        }

        /// <summary>The calibrated roll reference for one channel, or zero before calibration.</summary>
        public float RollReference(int channel)
        {
            return channel >= 0 && channel < _rollReference.Length ? _rollReference[channel] : 0f;
        }

        /// <summary>
        /// Runs the shoulder in dependency order. The module writes only its own
        /// three channels and keeps the previous equivalent-angle branch.
        /// </summary>
        private bool SolveArm(MainJoints current, float[] angles, ChainFrame frame,
                              bool[] solvedChannels, bool[] gate)
        {
            if (frame == null)
                return true;

            int pitchChannel = (int)ServoIndex.RShoulderPitch;
            int yawChannel = (int)ServoIndex.RShoulderYaw;
            int rollChannel = (int)ServoIndex.RShoulderRoll;

            bool runShoulder = Gate(gate, pitchChannel) || Gate(gate, yawChannel) ||
                               Gate(gate, rollChannel);
            if (!runShoulder)
                return true;

            ArmSolveContext ctx = new ArmSolveContext();
            ctx.Current = current;
            ctx.Neutral = _neutral;
            ctx.Frame = frame;
            ctx.Torso = TorsoAxes.FromBody(current);
            ctx.Left = false;
            ctx.Angles = angles;
            ctx.RollReference = _rollReference[rollChannel];
            ctx.Previous = (float[])angles.Clone();
            ctx.WristTracked = current.WristRValid;
            ctx.Targets = ArmGeometry.ComputeTargets(current, false);
            ctx.Solved = new bool[ArmChannels.Count];

            ctx.Shoulder = RightShoulderInverseKinematics.Compute(ctx);
            RightShoulderInverseKinematics.Apply(ctx);

            if (solvedChannels != null)
            {
                for (int i = 0; i < ctx.Solved.Length; i++)
                    solvedChannels[ArmChannels.Right[i]] = ctx.Solved[i];
            }

            return true;
        }

        /// <summary>
        /// The channels the right shoulder can produce from this frame.
        ///
        ///   pitch, yaw  torso + shoulder + elbow
        ///   roll        + wrist (the elbow plane is upper x fore)
        ///
        /// The torso term is the whole of SpineShoulder, SpineMid and both
        /// shoulders: TorsoAxes falls back to the camera axes otherwise, which
        /// would print a camera-relative angle as if it were body-relative.
        /// </summary>
        private static bool[] ChannelGate(MainJoints s)
        {
            bool[] gate = new bool[RobotConfig.ServoCount];
            bool torso = s.SpineValid && s.SpineMidValid && s.ShoulderLValid && s.ShoulderRValid;

            bool rightShoulder = torso && s.ShoulderRValid && s.ElbowRValid;
            bool rightForearm = rightShoulder && s.WristRValid;

            gate[(int)ServoIndex.RShoulderPitch] = rightShoulder;
            gate[(int)ServoIndex.RShoulderYaw] = rightShoulder;
            gate[(int)ServoIndex.RShoulderRoll] = rightForearm;

            return gate;
        }

        /// <summary>
        /// True when the body can carry a reference frame. The torso and the neck
        /// chain must be measured: a frame built from a lone arm is the camera
        /// frame, and every angle would be referred to the wrong body.
        /// </summary>
        private static bool CanBuildReference(MainJoints s)
        {
            return s.SpineValid && s.SpineMidValid &&
                   s.ShoulderLValid && s.ShoulderRValid &&
                   s.NeckValid && s.HeadValid;
        }

        /// <summary>
        /// The readout's and the serial link's view of a solved frame: the roll
        /// channel relative to the calibration pose, every channel wrapped onto
        /// -180..180, and the per-channel state the UI reads.
        /// </summary>
        private void Project(IkResult result, ScopeProfile profile)
        {
            result.OutputAngles = (float[])result.Angles.Clone();
            for (int i = 0; i < RollChannels.Length; i++)
            {
                int channel = RollChannels[i];
                if (_rollReference[channel] != 0f)
                    result.OutputAngles[channel] -= _rollReference[channel];
            }

            result.DisplayAngles = DisplayOf(result.OutputAngles);

            ChannelState[] states = new ChannelState[RobotConfig.ServoCount];
            for (int i = 0; i < states.Length; i++)
            {
                states[i] = !profile.Sends(i)
                    ? ChannelState.Excluded
                    : (result.SolvedChannels[i] ? ChannelState.Solved : ChannelState.Unobservable);
            }
            result.ChannelStates = states;
        }

        /// <summary>Circular angle on -180..180 so 181 reads as -179.</summary>
        private static float[] DisplayOf(float[] angles)
        {
            float[] display = new float[angles.Length];
            for (int i = 0; i < angles.Length; i++)
                display[i] = Wrap180(angles[i]);
            return display;
        }

        private static float Wrap180(float degrees)
        {
            if (float.IsNaN(degrees) || float.IsInfinity(degrees))
                return degrees;
            while (degrees > 180f)
                degrees -= 360f;
            while (degrees < -180f)
                degrees += 360f;
            return degrees;
        }

        private static bool Gate(bool[] gate, int channel)
        {
            return gate == null || gate[channel];
        }

        private static Vector3 SafeNormalize(Vector3 v, Vector3 fallback)
        {
            if (v.LengthSquared() < MathParameters.NormalizeEpsilonSquared)
                return fallback;
            return Vector3.Normalize(v);
        }
    }
}
