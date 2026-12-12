using System;
using System.Numerics;

namespace robotics_control
{
    /// <summary>
    /// The torso frame every arm angle is referred to. It is built from the
    /// tracked body alone - spine mid to spine shoulder plus the shoulder line -
    /// so a torso turn moves the frame with the body and the solved angles stay
    /// body-relative instead of camera-relative. Both arms share it; only the
    /// sign of the outward lateral axis differs per side.
    ///
    ///   down = normalize(SpineMid - SpineShoulder)
    ///   line = ShoulderR - ShoulderL, with its down component removed
    ///   fwd  = normalize(line x down)        out of the chest, level
    ///   lat  = fwd x up                      + toward the right shoulder
    /// </summary>
    internal struct TorsoAxes
    {
        public Vector3 Lat;
        public Vector3 Fwd;
        public Vector3 Up;
        public Vector3 Down;

        private static readonly Vector3 WorldUp = new Vector3(0f, 1f, 0f);
        private static readonly Vector3 WorldFront = new Vector3(0f, 0f, -1f);

        /// <summary>This arm's abduction axis: the lateral axis pointed away from the body.</summary>
        public Vector3 Outward(bool left)
        {
            return left ? -Lat : Lat;
        }

        public static TorsoAxes FromBody(MainJoints body)
        {
            TorsoAxes axes = new TorsoAxes();
            axes.Down = SafeNormalize(body.SpineMid - body.SpineShoulder, WorldUp);
            axes.Up = -axes.Down;

            Vector3 line = body.ShoulderR - body.ShoulderL;
            line -= axes.Down * Vector3.Dot(line, axes.Down);
            axes.Fwd = SafeNormalize(Vector3.Cross(line, axes.Down), WorldFront);
            axes.Lat = SafeNormalize(Vector3.Cross(axes.Fwd, axes.Up),
                                     Vector3.Cross(WorldFront, WorldUp));
            return axes;
        }

        private static Vector3 SafeNormalize(Vector3 v, Vector3 fallback)
        {
            if (v.LengthSquared() < MathParameters.NormalizeEpsilonSquared)
                return fallback;
            return Vector3.Normalize(v);
        }
    }

    /// <summary>
    /// The two measured bone directions of one arm: shoulder to elbow and elbow
    /// to wrist. Nothing about a calibration pose enters here any more, because
    /// every arm angle is absolute against the torso.
    /// </summary>
    internal sealed class ArmTargets
    {
        /// <summary>Measured upper arm direction, shoulder to elbow.</summary>
        public Vector3 UpperTarget;

        /// <summary>Measured forearm direction, elbow to wrist.</summary>
        public Vector3 ForeTarget;
    }

    /// <summary>
    /// Shoulder solve result exported to the elbow and wrist modules. This is the
    /// only value that crosses from one part module into another: the shoulder
    /// owns the hinge, the elbow bends about it.
    /// </summary>
    internal sealed class ShoulderSolveResult
    {
        public float Pitch;
        public float Yaw;
        public float Roll;

        /// <summary>
        /// Observability of the roll this frame, 0 to 1: sin of the elbow bend
        /// mapped onto the measured band. 0 means the arm is at the parallel
        /// gate, where the plane normal means nothing and the roll is released to
        /// the calibration zero; a folded gate keeps the folded hold instead.
        /// </summary>
        public float RollConfidence;

        /// <summary>
        /// True only for the folded/anti-parallel gate (or a lost wrist), where
        /// the roll channel keeps its previous angle. A parallel arm at the same
        /// gate is released to the calibration zero and is rewritten every frame.
        /// </summary>
        public bool RollHeld;

        /// <summary>
        /// True when the upper arm lay on the lateral axis, where the pitch and the
        /// yaw reach the same direction and the pitch is unobservable. The channel
        /// then keeps its previous angle.
        /// </summary>
        public bool PitchHeld;

        public Vector3 DesiredHinge;
    }

    /// <summary>State one part module receives for a single arm on a single frame.</summary>
    internal sealed class ArmSolveContext
    {
        public MainJoints Current;
        public MainJoints Neutral;
        public ChainFrame Frame;
        public TorsoAxes Torso;
        public bool Left;
        public float[] Angles;

        /// <summary>Frame-before values indexed by absolute ServoIndex (19 entries).</summary>
        public float[] Previous;

        /// <summary>
        /// Calibration roll reference for this arm: the physical roll angle that
        /// the output treats as zero. The parallel release scales toward it, so
        /// the value that reaches the remap is 0 at gain 0.
        /// </summary>
        public float RollReference;

        public bool WristTracked;
        public ArmTargets Targets;
        public ShoulderSolveResult Shoulder;


        /// <summary>
        /// One flag per channel of this arm, in chain order, set by the module that
        /// owns it as it writes: true when the number came from this frame's
        /// geometry, false when the channel held its previous value. The 3D view
        /// only draws a solved joint once everything that positions it is true, so
        /// a folded held roll never appears as a measurement.
        /// </summary>
        public bool[] Solved;

        /// <summary>Angle of a channel before this frame was solved.</summary>
        public float PreviousFor(int channel)
        {
            if (Previous == null || channel < 0 || channel >= Previous.Length)
                return 0f;
            return Previous[channel];
        }
    }

    /// <summary>
    /// Bridge between stage 1 and the part modules. It turns the tracked
    /// MainJoints plus the calibration ChainFrame into the bone lengths, the
    /// calibration-pose directions and the tracked target directions that every
    /// part module imports as ArmSolveContext. It holds no joint equation and
    /// writes no servo channel.
    /// </summary>
    internal static class ArmGeometry
    {
        private static readonly Vector3 WorldUp = new Vector3(0f, 1f, 0f);

        public static ArmChain Create(MainJoints current, MainJoints neutral,
                                      ChainFrame frame, bool left)
        {
            ArmChain chain = new ArmChain();
            chain.Points = BuildAnchoredArmPoints(current, neutral, left);
            chain.Axes = (Vector3[])frame.Axes.Clone();
            return chain;
        }

        public static Vector3[] BuildAnchoredArmPoints(MainJoints current, MainJoints neutral,
                                                       bool left)
        {
            Vector3 neutralShoulder = left ? neutral.ShoulderL : neutral.ShoulderR;
            Vector3 neutralElbow = left ? neutral.ElbowL : neutral.ElbowR;
            Vector3 neutralWrist = left ? neutral.WristL : neutral.WristR;
            Vector3 neutralHand = left ? neutral.HandL : neutral.HandR;

            Vector3 shoulder = left ? current.ShoulderL : current.ShoulderR;

            float upperLength = BoneLength(
                left ? current.ShoulderL : current.ShoulderR,
                left ? current.ElbowL : current.ElbowR,
                Vector3.Distance(neutralShoulder, neutralElbow));
            float foreLength = BoneLength(
                left ? current.ElbowL : current.ElbowR,
                left ? current.WristL : current.WristR,
                Vector3.Distance(neutralElbow, neutralWrist));
            float handLength = BoneLength(
                left ? current.WristL : current.WristR,
                left ? current.HandL : current.HandR,
                Vector3.Distance(neutralWrist, neutralHand));

            Vector3 upperDir = SafeNormalize(neutralElbow - neutralShoulder, WorldUp);
            Vector3 foreDir = SafeNormalize(neutralWrist - neutralElbow, upperDir);
            Vector3 handDir = SafeNormalize(neutralHand - neutralWrist, foreDir);

            Vector3 elbow = shoulder + upperDir * upperLength;
            Vector3 wrist = elbow + foreDir * foreLength;
            Vector3 hand = wrist + handDir * handLength;
            return new Vector3[] { shoulder, elbow, wrist, hand };
        }

        /// <summary>
        /// Measured bone directions for one arm. The neutral pose is not consulted:
        /// the solver reads the tracked vectors directly and refers them to the
        /// torso, so a calibration pose cannot bias the result.
        /// </summary>
        public static ArmTargets ComputeTargets(MainJoints current, bool left)
        {
            ArmTargets targets = new ArmTargets();

            Vector3 shoulder = left ? current.ShoulderL : current.ShoulderR;
            Vector3 elbow = left ? current.ElbowL : current.ElbowR;
            Vector3 wrist = left ? current.WristL : current.WristR;

            targets.UpperTarget = SafeNormalize(elbow - shoulder, WorldUp);
            targets.ForeTarget = SafeNormalize(wrist - elbow, targets.UpperTarget);
            return targets;
        }

        /// <summary>
        /// Calibration axes for one arm, in servo order. The three shoulder axes
        /// are the torso lateral, the torso up and the upper arm; after the elbow
        /// the hinge, the forearm, the hinge again and the axis square to it.
        ///
        /// The wrist pitch axis repeats the elbow hinge on purpose: both are the
        /// flexion axis of this arm and both are carried by the shoulder swing and
        /// the roll, so a roll can never masquerade as a wrist angle. It is
        /// re-listed rather than shared because SerialChain carries each axis by
        /// the rotations of the axes before it.
        /// </summary>
        public static ChainFrame BuildArm(Vector3 shoulder, Vector3 elbow, Vector3 wrist,
                                          bool left, TorsoAxes torso)
        {
            Vector3 upper = SafeNormalize(elbow - shoulder, torso.Fwd);
            Vector3 fore = SafeNormalize(wrist - elbow, upper);
            Vector3 hinge = SafeNormalize(Vector3.Cross(upper, fore), torso.Lat);
            Vector3 wristYaw = SafeNormalize(Vector3.Cross(fore, hinge), torso.Up);

            // A positive yaw is "away from the body" on both arms, so the right
            // side's yaw axis is the negated torso up: the same number then swings
            // both arms outward instead of one out and one in.
            Vector3 yawAxis = left ? torso.Up : -torso.Up;

            ChainFrame frame = new ChainFrame();
            frame.Axes = new Vector3[] { torso.Lat, yawAxis, upper, hinge, fore, hinge, wristYaw };
            frame.Origins = new int[] { 0, 0, 0, 1, 1, 2, 2 };
            frame.Map = left ? ArmChannels.Left : ArmChannels.Right;
            return frame;
        }

        private const float DegToRad = (float)(Math.PI / 180.0);

        /// <summary>
        /// Rebuilds one arm's four points from its seven solved angles. This walks
        /// forwards the same model the part modules invert - pitch about the torso
        /// lateral axis, then yaw about the torso up it carries, then the roll, the
        /// elbow hinge and one ZXY tail - so a correct solve lands back on the
        /// tracked joints. The old serial-chain walk is not used for this: its axes
        /// are only right at the pose they were measured in, and it drifts by up to
        /// 0.2 m at the hand two poses away.
        ///
        /// Channels may carry the mirrored sign, so every angle is read in the
        /// joint's physical direction first.
        /// </summary>
        public static void ForwardArm(MainJoints current, MainJoints neutral, float[] angles,
                                      TorsoAxes torso, bool left, Vector3[] output, int offset,
                                      Vector3[] handSide = null, Vector3[] handNormal = null,
                                      int axisIndex = 0)
        {
            int[] map = left ? ArmChannels.Left : ArmChannels.Right;
            float pitch = ServoAngle(angles, map[0]);
            float yaw = ServoAngle(angles, map[1]);
            float roll = ServoAngle(angles, map[2]);
            float elbow = ServoAngle(angles, map[3]);
            float elbowRoll = ServoAngle(angles, map[4]);
            float wristPitch = ServoAngle(angles, map[5]);
            float wristYaw = ServoAngle(angles, map[6]);

            Vector3 shoulder = left ? current.ShoulderL : current.ShoulderR;
            Vector3 trackedElbow = left ? current.ElbowL : current.ElbowR;
            Vector3 trackedWrist = left ? current.WristL : current.WristR;
            Vector3 trackedHand = left ? current.HandL : current.HandR;

            Vector3 neutralShoulder = left ? neutral.ShoulderL : neutral.ShoulderR;
            Vector3 neutralElbow = left ? neutral.ElbowL : neutral.ElbowR;
            Vector3 neutralWrist = left ? neutral.WristL : neutral.WristR;
            Vector3 neutralHand = left ? neutral.HandL : neutral.HandR;

            float neutralFore = Vector3.Distance(neutralElbow, neutralWrist);
            float neutralHandLength = Vector3.Distance(neutralWrist, neutralHand);
            if (neutralHandLength < MathParameters.BoneMinMetres ||
                neutralHandLength > MathParameters.BoneMaxMetres)
                neutralHandLength = MathParameters.DefaultHandMetres;

            float upperLength = BoneLength(shoulder, trackedElbow,
                                           Vector3.Distance(neutralShoulder, neutralElbow));
            float foreLength = BoneLength(trackedElbow, trackedWrist, neutralFore);
            float handLength = BoneLength(trackedWrist, trackedHand, neutralHandLength);

            ForwardArmWithLengths(shoulder, upperLength, foreLength, handLength, torso, left,
                                  pitch, yaw, roll, elbow, elbowRoll, wristPitch, wristYaw,
                                  output, offset, handSide, handNormal, axisIndex);
        }

        /// <summary>
        /// The same forward walk with the link lengths supplied instead of measured
        /// from the body. The forward-kinematics tab's selftest uses this overload
        /// with the manual lengths the model carries, so the page and the compiled
        /// chain are checked against one implementation.
        /// </summary>
        public static void ForwardArmWithLengths(Vector3 shoulder,
                                                 float upperLength, float foreLength,
                                                 float handLength,
                                                 TorsoAxes torso, bool left,
                                                 float pitch, float yaw, float roll,
                                                 float elbow, float elbowRoll,
                                                 float wristPitch, float wristYaw,
                                                 Vector3[] output, int offset,
                                                 Vector3[] handSide = null,
                                                 Vector3[] handNormal = null,
                                                 int axisIndex = 0)
        {
            // Positive yaw swings this arm away from the body, so the right side's
            // swing is about the negated torso up.
            float swing = left ? yaw : -yaw;

            Vector3 upper = Rotate(Rotate(torso.Fwd, torso.Up, swing), torso.Lat, pitch);
            Vector3 hingeRef = Rotate(Rotate(torso.Lat, torso.Up, swing), torso.Lat, pitch);
            Vector3 hinge = Rotate(hingeRef, upper, roll);
            Vector3 fore = Rotate(upper, hinge, elbow);

            // The standalone 2-DOF wrist, no hand plane. The elbow roll carries
            // the palm side, then the hand direction is the repo's spherical
            // decomposition: pitch is stored negated, so the hand direction is
            // horizontal*cos(wp) - normal*sin(wp).
            Vector3 side = Rotate(hinge, fore, elbowRoll);
            Vector3 normal = SafeNormalize(Vector3.Cross(fore, side), torso.Fwd);
            float pt = wristPitch * DegToRad;
            float yt = wristYaw * DegToRad;
            float cp = (float)Math.Cos(pt), sp = (float)Math.Sin(pt);
            float cy = (float)Math.Cos(yt), sy = (float)Math.Sin(yt);
            Vector3 horizontal = fore * cy + side * sy;
            Vector3 handDir = SafeNormalize(horizontal * cp - normal * sp, fore);

            Vector3 elbowPoint = shoulder + upper * upperLength;
            Vector3 wristPoint = elbowPoint + fore * foreLength;
            Vector3 handPoint = wristPoint + handDir * handLength;

            if (handSide != null && handNormal != null &&
                axisIndex >= 0 && axisIndex < handSide.Length &&
                axisIndex < handNormal.Length)
            {
                float tick = Math.Min(handLength * 0.5f, 0.05f);
                handSide[axisIndex] = handPoint + side * tick;
                handNormal[axisIndex] = handPoint + normal * tick;
            }

            output[offset] = shoulder;
            output[offset + 1] = elbowPoint;
            output[offset + 2] = wristPoint;
            output[offset + 3] = handPoint;
        }

        /// <summary>Channel angle in the joint's own physical direction.</summary>
        private static float ServoAngle(float[] angles, int channel)
        {
            return SerialChain.PhysicalAngle(angles, channel);
        }

        /// <summary>Rodrigues rotation of a vector about an axis, in degrees.</summary>
        private static Vector3 Rotate(Vector3 v, Vector3 axis, float degrees)
        {
            Vector3 k = SafeNormalize(axis, WorldUp);
            float radians = degrees * DegToRad;
            float cos = (float)Math.Cos(radians);
            float sin = (float)Math.Sin(radians);
            return v * cos + Vector3.Cross(k, v) * sin + k * Vector3.Dot(k, v) * (1f - cos);
        }

        /// <summary>Measured bone length, or the fallback when the joints are degenerate.</summary>
        private static float BoneLength(Vector3 from, Vector3 to, float fallback)
        {
            float length = Vector3.Distance(from, to);
            return length >= MathParameters.BoneMinMetres &&
                   length <= MathParameters.BoneMaxMetres ? length : fallback;
        }

        /// <summary>Unit vector, falling back to a fixed axis when degenerate.</summary>
        private static Vector3 SafeNormalize(Vector3 v, Vector3 fallback)
        {
            if (v.LengthSquared() < MathParameters.NormalizeEpsilonSquared)
                return fallback;
            return Vector3.Normalize(v);
        }
    }
}
