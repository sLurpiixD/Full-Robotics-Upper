// System: S5 Arm Geometry & IK - integrated rig.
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

    /// <summary>One frame of integrated angles and the state beside them.</summary>
    public sealed class IkResult
    {
        /// <summary>The joint angles, absolute against the part's own frame.</summary>
        public float[] Angles;

        /// <summary>
        /// The angles the servo map and the readout use: the solved angles with the
        /// shoulder roll channels moved onto the pose they were calibrated on.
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
        /// The IK-reconstructed arm, laid out like <see cref="MainJoints.ToArray"/>.
        /// This build draws the tracked body only, so it stays null; the diagnosis
        /// helper treats null as "no forward leg" and keeps the row well formed.
        /// </summary>
        public Vector3[] SolvedPoints;

        /// <summary>Always false in this build; the compiled module cannot go undefined.</summary>
        public bool GuardTripped;

        public string GuardDetail;

        /// <summary>The five neck rod channels this frame produced, or zeros.</summary>
        public float[] NeckChannels = new float[5];

        /// <summary>The head yaw, pitch and roll the neck read, or zeros.</summary>
        public float[] NeckAngles = new float[3];

        /// <summary>True when the neck produced a usable set this frame.</summary>
        public bool NeckOk;
    }

    /// <summary>
    /// Bridge between the tracked body and every part module.
    ///
    /// In:  a validated MainJoints from stage 1.
    /// Out: one float[19] of angles that the servo map turns into servo degrees.
    ///
    /// This file holds no joint equation. Each part writes its own channels inside
    /// individual-parts\; this file only builds the reference frames, gates the
    /// channels on the joints that are actually measured, and reports state.
    /// </summary>
    public sealed class IkSolver
    {
        private static readonly Vector3 WorldUp = new Vector3(0f, 1f, 0f);
        private static readonly Vector3 WorldRight = new Vector3(1f, 0f, 0f);

        /// <summary>The two channels reported relative to the calibration pose.</summary>
        private static readonly int[] RollChannels =
        {
            (int)ServoIndex.RShoulderRoll,
            (int)ServoIndex.LShoulderRoll
        };

        private readonly float[] _rollReference = new float[RobotConfig.ServoCount];

        private bool _calibrated;
        private bool _provisional;
        private MainJoints _neutral;
        private ChainFrame _armR;
        private ChainFrame _armL;

        private readonly RightElbowModule _elbowR = new RightElbowModule();
        private readonly LeftElbowModule _elbowL = new LeftElbowModule();
        private readonly RightWristModule _wristR = new RightWristModule();
        private readonly LeftWristModule _wristL = new LeftWristModule();
        private readonly NeckModule _neck = new NeckModule();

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

        public bool WristIsCalibrated
        {
            get { return _wristR.IsCalibrated; }
        }

        public bool LeftWristIsCalibrated
        {
            get { return _wristL.IsCalibrated; }
        }

        public string RightWristStatus
        {
            get { return _wristR.LastStatus; }
        }

        public string LeftWristStatus
        {
            get { return _wristL.LastStatus; }
        }

        public bool NeckIsCalibrated
        {
            get { return _neck.IsCalibrated; }
        }

        /// <summary>One line for the readout: which parts have a reference this run.</summary>
        public string CalibrationSummary
        {
            get
            {
                return "shoulder " + (_provisional ? "default" : _calibrated ? "pose" : "waiting") +
                       " | R wrist " + (_wristR.IsCalibrated ? "zeroed" : "straight hand") +
                       " | L wrist " + (_wristL.IsCalibrated ? "zeroed" : "straight hand") +
                       " | neck " + (_neck.IsCalibrated ? "zeroed" : "face");
            }
        }

        /// <summary>
        /// Clears every calibration so the next arms-forward pose, or the Calibrate
        /// button, can rebuild the neutral pose.
        /// </summary>
        public void ResetCalibration()
        {
            _calibrated = false;
            _provisional = false;
            _neutral = null;
            _armR = null;
            _armL = null;
            for (int i = 0; i < _rollReference.Length; i++)
                _rollReference[i] = 0f;

            _elbowR.ResetCalibration();
            _elbowL.ResetCalibration();
            _wristR.ResetCalibration();
            _wristL.ResetCalibration();
            _neck.ResetCalibration();
        }

        /// <summary>
        /// Latches the operator's pose as the reference for the shoulders, elbows,
        /// wrists and neck. Each part captures what it can and leaves what the pose
        /// cannot prove alone; the caller reports the result.
        /// </summary>
        public void Calibrate(MainJoints s)
        {
            if (s == null)
                return;

            BuildReference(s);
            CaptureRollReference(s);

            // The elbows latch their twist neutral on the next valid frame in the
            // standalone builds. Here the calibration pose is available now, so
            // run one solve to latch it on this exact pose instead of waiting for
            // whatever the operator does next.
            float[] scratch = NeutralAngles();
            bool[] scratchSolved = new bool[RobotConfig.ServoCount];
            _elbowR.Calibrate();
            _elbowR.Solve(s, scratch, scratchSolved);
            _elbowL.Calibrate();
            _elbowL.Solve(s, scratch, scratchSolved);

            _wristR.Calibrate(s);
            _wristL.Calibrate(s);
            _neck.Calibrate(s);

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

            if (_armR != null)
                SolveArm(pose, angles, _armR, null, null, false);
            if (_armL != null)
                SolveArm(pose, angles, _armL, null, null, true);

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

            float upperR = BoneLength(live.ShoulderR, live.ElbowR, MathParameters.DefaultUpperArmMetres);
            float foreR = BoneLength(live.ElbowR, live.WristR, MathParameters.DefaultForearmMetres);
            float handR = BoneLength(live.WristR, live.HandR, MathParameters.DefaultHandMetres);

            float upperL = BoneLength(live.ShoulderL, live.ElbowL, MathParameters.DefaultUpperArmMetres);
            float foreL = BoneLength(live.ElbowL, live.WristL, MathParameters.DefaultForearmMetres);
            float handL = BoneLength(live.WristL, live.HandL, MathParameters.DefaultHandMetres);

            MainJoints n = new MainJoints();
            n.SpineShoulder = live.SpineShoulder;
            n.SpineMid = live.SpineMid;
            n.Neck = live.Neck;
            n.Head = live.Head;
            n.ShoulderL = live.ShoulderL;
            n.ShoulderR = live.ShoulderR;

            n.ElbowR = n.ShoulderR + forward * upperR;
            n.WristR = n.ElbowR + forward * foreR;
            n.HandR = n.WristR + forward * handR;

            n.ElbowL = n.ShoulderL + forward * upperL;
            n.WristL = n.ElbowL + forward * foreL;
            n.HandL = n.WristL + forward * handL;
            return n;
        }

        /// <summary>Measured bone length, or the default when the joint is degenerate.</summary>
        private static float BoneLength(Vector3 from, Vector3 to, float fallback)
        {
            float length = Vector3.Distance(from, to);
            return length >= MathParameters.BoneMinMetres &&
                   length <= MathParameters.BoneMaxMetres ? length : fallback;
        }

        /// <summary>Axis frames for the neutral pose, one per arm.</summary>
        private void BuildReference(MainJoints neutralPose)
        {
            _neutral = neutralPose;
            TorsoAxes torso = TorsoAxes.FromBody(neutralPose);
            _armR = ArmGeometry.BuildArm(
                neutralPose.ShoulderR, neutralPose.ElbowR, neutralPose.WristR, false, torso);
            _armL = ArmGeometry.BuildArm(
                neutralPose.ShoulderL, neutralPose.ElbowL, neutralPose.WristL, true, torso);
        }

        /// <summary>
        /// Solves every channel this frame's measured joints can support. A channel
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
            // so every arm solves from the first tracked frame.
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
            bool leftActive = profile.LeftActive;

            // Which channels this frame's measured joints can actually produce.
            bool[] gate = ChannelGate(current);

            bool okR = true;
            bool okL = true;
            if (rightActive)
                okR = SolveArm(current, result.Angles, _armR, result.SolvedChannels, gate, false);
            if (leftActive)
                okL = SolveArm(current, result.Angles, _armL, result.SolvedChannels, gate, true);

            if (profile.Includes(DemoJoint.RightElbow))
                _elbowR.Solve(current, result.Angles, result.SolvedChannels);
            if (profile.Includes(DemoJoint.LeftElbow))
                _elbowL.Solve(current, result.Angles, result.SolvedChannels);
            if (profile.Includes(DemoJoint.RightWrist))
                _wristR.Solve(current, result.Angles, result.SolvedChannels);
            if (profile.Includes(DemoJoint.LeftWrist))
                _wristL.Solve(current, result.Angles, result.SolvedChannels);

            bool neckSolved = false;
            if (profile.Includes(DemoJoint.Neck))
                neckSolved = _neck.Solve(current, result.Angles, result.SolvedChannels);

            // Hold every channel this frame cannot measure. Restoring the value
            // makes a held channel bit-identical to the previous frame.
            for (int i = 0; i < RobotConfig.ServoCount; i++)
            {
                bool solved = gate[i] && result.SolvedChannels[i];
                if (!solved)
                    result.Angles[i] = before[i];
                result.SolvedChannels[i] = solved;
            }

            result.NeckChannels = _neck.Channels;
            result.NeckAngles = _neck.HeadAngles;
            result.NeckOk = neckSolved && result.SolvedChannels[(int)ServoIndex.NeckYaw];

            Project(result, profile);

            reachOk = (!rightActive || !current.RightArmValid || okR) &&
                      (!leftActive || !current.LeftArmValid || okL);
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

        /// <summary>The calibrated shoulder-roll reference for one channel, or zero.</summary>
        public float RollReference(int channel)
        {
            return channel >= 0 && channel < _rollReference.Length ? _rollReference[channel] : 0f;
        }

        /// <summary>
        /// Runs one shoulder in dependency order. The module writes only its own
        /// three channels and keeps the previous equivalent-angle branch.
        /// </summary>
        private bool SolveArm(MainJoints current, float[] angles, ChainFrame frame,
                              bool[] solvedChannels, bool[] gate, bool left)
        {
            if (frame == null)
                return true;

            int pitchChannel = left ? (int)ServoIndex.LShoulderPitch : (int)ServoIndex.RShoulderPitch;
            int yawChannel = left ? (int)ServoIndex.LShoulderYaw : (int)ServoIndex.RShoulderYaw;
            int rollChannel = left ? (int)ServoIndex.LShoulderRoll : (int)ServoIndex.RShoulderRoll;

            bool runShoulder = Gate(gate, pitchChannel) || Gate(gate, yawChannel) ||
                               Gate(gate, rollChannel);
            if (!runShoulder)
                return true;

            ArmSolveContext ctx = new ArmSolveContext();
            ctx.Current = current;
            ctx.Neutral = _neutral;
            ctx.Frame = frame;
            ctx.Torso = TorsoAxes.FromBody(current);
            ctx.Left = left;
            ctx.Angles = angles;
            ctx.RollReference = _rollReference[rollChannel];
            ctx.Previous = (float[])angles.Clone();
            ctx.WristTracked = left ? current.WristLValid : current.WristRValid;
            ctx.Targets = ArmGeometry.ComputeTargets(current, left);
            ctx.Solved = new bool[ArmChannels.Count];

            if (left)
            {
                ctx.Shoulder = LeftShoulderInverseKinematics.Compute(ctx);
                LeftShoulderInverseKinematics.Apply(ctx);
            }
            else
            {
                ctx.Shoulder = RightShoulderInverseKinematics.Compute(ctx);
                RightShoulderInverseKinematics.Apply(ctx);
            }

            if (solvedChannels != null)
            {
                int[] map = left ? ArmChannels.Left : ArmChannels.Right;
                for (int i = 0; i < ctx.Solved.Length; i++)
                    solvedChannels[map[i]] = ctx.Solved[i];
            }

            return true;
        }

        /// <summary>
        /// The channels each part can produce from this frame.
        ///
        ///   shoulder pitch, yaw  torso + shoulder + elbow
        ///   shoulder roll        + wrist (the elbow plane is upper x fore)
        ///   elbow pitch, roll    shoulder + elbow + wrist (roll adds its own source)
        ///   wrist pitch, yaw     elbow + wrist (the module gates hand/tip/thumb)
        ///   neck                 a valid face orientation
        /// </summary>
        private static bool[] ChannelGate(MainJoints s)
        {
            bool[] gate = new bool[RobotConfig.ServoCount];
            bool torso = s.SpineValid && s.SpineMidValid && s.ShoulderLValid && s.ShoulderRValid;

            bool rightShoulder = torso && s.ShoulderRValid && s.ElbowRValid;
            bool rightForearm = rightShoulder && s.WristRValid;
            bool leftShoulder = torso && s.ShoulderLValid && s.ElbowLValid;
            bool leftForearm = leftShoulder && s.WristLValid;

            gate[(int)ServoIndex.RShoulderPitch] = rightShoulder;
            gate[(int)ServoIndex.RShoulderYaw] = rightShoulder;
            gate[(int)ServoIndex.RShoulderRoll] = rightForearm;

            gate[(int)ServoIndex.LShoulderPitch] = leftShoulder;
            gate[(int)ServoIndex.LShoulderYaw] = leftShoulder;
            gate[(int)ServoIndex.LShoulderRoll] = leftForearm;

            gate[(int)ServoIndex.RElbowPitch] = rightForearm;
            gate[(int)ServoIndex.RElbowRoll] = rightForearm;

            gate[(int)ServoIndex.LElbowPitch] = leftForearm;
            gate[(int)ServoIndex.LElbowRoll] = leftForearm;

            gate[(int)ServoIndex.RWristPitch] = s.ElbowRValid && s.WristRValid;
            gate[(int)ServoIndex.RWristYaw] = s.ElbowRValid && s.WristRValid;

            gate[(int)ServoIndex.LWristPitch] = s.ElbowLValid && s.WristLValid;
            gate[(int)ServoIndex.LWristYaw] = s.ElbowLValid && s.WristLValid;

            bool neck = s.FaceOrientationValid;
            gate[(int)ServoIndex.NeckYaw] = neck;
            gate[(int)ServoIndex.NeckLowerRight] = neck;
            gate[(int)ServoIndex.NeckLowerLeft] = neck;
            gate[(int)ServoIndex.NeckUpperRight] = neck;
            gate[(int)ServoIndex.NeckUpperLeft] = neck;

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
        /// The readout's and the serial link's view of a solved frame: the shoulder
        /// roll channels relative to the calibration pose, every channel wrapped
        /// onto -180..180, and the per-channel state the UI reads.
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
