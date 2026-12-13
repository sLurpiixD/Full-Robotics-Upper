using System;
using System.Numerics;

namespace robotics_control
{
    /// <summary>
    /// Right shoulder inverse kinematics for the PIB 4 shoulder chain.
    /// Servo order is pitch, yaw, roll: channels 10, 11 and 12.
    ///
    /// The chain is pitch outermost, then yaw, then roll, and every angle is
    /// absolute - read against the torso, never against a calibration pose.
    /// This file is the C# form of chapter 04 of MATH DOCS\Finalized MathDocs:
    ///
    ///     n     = sigma sin(y) lat + cos(y) cos(p) fwd + cos(y) sin(p) up
    ///     yaw   = asin(clamp(sigma n . lat))
    ///     pitch = atan2(n . up, n . fwd)
    ///     h0    = cos(y) lat - sigma sin(y) (cos(p) fwd + sin(p) up)
    ///     roll  = signedAngle(h0, (n x f) / |n x f|, n)
    ///     hinge = Rot(n, roll) h0
    ///
    /// The outer joint is unique once the inner one is known. The one place it
    /// is not observable is the arm on the lateral axis - a T-pose - where both
    /// rotations reach the same direction; there cos(yaw) is zero, the pitch is
    /// held, and the arm keeps the angle it had.
    ///
    /// The roll is measured from the elbow plane. At the parallel gate it is
    /// multiplied by the elbow-bend gain and released to the calibration zero;
    /// at the folded gate the previous roll is held instead.
    ///
    /// This module is self-contained: it imports the tracked positions and the
    /// torso frame from ArmSolveContext and exports three angles, the roll
    /// confidence and the hinge the elbow module reads.
    /// </summary>
    internal static class RightShoulderInverseKinematics
    {
        /// <summary>
        /// Elbow bend below which the shoulder roll is not observable: sin of 8
        /// and 25 degrees. The band is measured, not guessed (chapter 07).
        /// </summary>
        private const float DegToRad = (float)(Math.PI / 180.0);
        private const float RadToDeg = (float)(180.0 / Math.PI);

        public static ShoulderSolveResult Compute(ArmSolveContext ctx)
        {
            TorsoAxes torso = ctx.Torso;
            Vector3 outward = torso.Outward(ctx.Left);

            Vector3 shoulder = ctx.Current.ShoulderR;
            Vector3 elbow = ctx.Current.ElbowR;
            Vector3 wrist = ctx.Current.WristR;

            Vector3 upper = SafeNormalize(elbow - shoulder, torso.Fwd);
            Vector3 fore = SafeNormalize(wrist - elbow, upper);

            // ------------------------------------------------------------------
            // Chapter 04 section 2 - yaw is the inner joint, but it is solved
            // first. The upper arm's lateral component is
            //
            //     n . lat = sigma sin(y)
            //
            // so yaw = asin(clamp(sigma n . lat)). outward is already sigma * lat,
            // and asin is one-to-one on [-90, +90], so there is no branch to pick.
            // ------------------------------------------------------------------
            float yaw = (float)Math.Asin(Clamp(Vector3.Dot(upper, outward), -1f, 1f)) * RadToDeg;

            // The bound is applied to the reported swing itself, not only to the
            // servo, so the cards, the 3D overlay and the IK recording all see the
            // same bounded angle.
            yaw = Clamp(yaw, -MathParameters.ShoulderYawLimitDeg, MathParameters.ShoulderYawLimitDeg);
            float pitchBlend = YawBlend(yaw);
            bool pitchObservable = pitchBlend < 0.999f;

            int pitchChannel = (int)ServoIndex.RShoulderPitch;
            int rollChannel = (int)ServoIndex.RShoulderRoll;

            float previousPitch = PreviousPhysicalDeg(ctx, pitchChannel);
            float previousRoll = PreviousPhysicalDeg(ctx, rollChannel);

            // ------------------------------------------------------------------
            // Chapter 04 section 3 - pitch is the outer joint. The same expansion
            // gives
            //
            //     n . fwd = cos(y) cos(p)
            //     n . up  = cos(y) sin(p)
            //
            // so the common cos(y) cancels in pitch = atan2(n . up, n . fwd).
            // atan2 keeps the quadrant, so the same formula covers the arm behind
            // the body. Blend 0 = measured, blend 1 = held; the measured value is
            // the base so the band eases toward the last good angle.
            // ------------------------------------------------------------------
            float measuredPitch = (float)Math.Atan2(Vector3.Dot(upper, torso.Up),
                                                    Vector3.Dot(upper, torso.Fwd)) * RadToDeg;
            float pitch = measuredPitch +
                          pitchBlend * (NearestEquivalent(previousPitch, measuredPitch) - measuredPitch);

            // ------------------------------------------------------------------
            // Chapter 04 section 4.1 - the roll reference. h0 is the lateral axis
            // carried by pitch and yaw, but not by roll:
            //
            //     h0 = cos(y) lat - sigma sin(y) (cos(p) fwd + sin(p) up)
            //
            // sigma = +1 right, -1 left; outward = sigma * lat.
            // ------------------------------------------------------------------
            float sigma = ctx.Left ? -1f : 1f;
            float yawRad = yaw * DegToRad;
            float pitchRad = pitch * DegToRad;
            float cy = (float)Math.Cos(yawRad);
            float sy = (float)Math.Sin(yawRad);
            float cp = (float)Math.Cos(pitchRad);
            float sp = (float)Math.Sin(pitchRad);
            Vector3 hingeRef = cy * torso.Lat -
                               sigma * sy * (cp * torso.Fwd + sp * torso.Up);

            // ------------------------------------------------------------------
            // Chapter 04 section 4.2 - the measurement. Since
            //
            //     n x f = sin(ep) hinge
            //
            // the measured hinge is (n x f) / |n x f| whenever the elbow is not
            // straight or folded back.
            // ------------------------------------------------------------------
            Vector3 plane = Vector3.Cross(upper, fore);
            float sine = plane.Length();
            // sin is only monotone below 90 degrees. Folding the elbow past that
            // drives the same magnitude back down even though the elbow plane is
            // still well defined, so the bend ramp applies only while the bones
            // are less than 90 apart; a folded arm keeps the weight at 1. The two
            // branches meet at sin(90) = 1, so the seam is already saturated.
            float weight = Vector3.Dot(upper, fore) >= 0f ? Weight(sine) : 1f;

            // ------------------------------------------------------------------
            // Chapter 04 section 4.3 - the angle:
            //
            //     roll = signedAngle(h0, plane / sine, n)
            //
            // with
            //
            //     signedAngle(u, v, k) = atan2(k . (a x b), a . b)
            //     a = u - k (u . k),  b = v - k (v . k)
            //
            // The projections are no-ops when u and v are already perpendicular
            // to k, but keeping them makes the definition explicit.
            //
            // Chapter 07 section 2.3 splits the two unobservable cases:
            //
            //   parallel:  r = r_ref + w (r_meas - r_ref)
            //   folded:    r = r_prev + w (r_meas - r_prev)
            //
            // w is the elbow-bend gain, 0 at 8 degrees and 1 at 25 degrees. The
            // parallel form has the calibration zero as its base, so the value
            // that reaches the remap is w times the measured roll: full at 25
            // degrees, zero at 8 and below. The folded form keeps the previous
            // roll as its base. w itself applies only below 90 degrees, where the
            // sine is monotone; past that the weight stays 1, so a folded arm is
            // not faded out by a sine that is falling for the wrong reason.
            // ------------------------------------------------------------------
            bool folded = Vector3.Dot(upper, fore) < 0f;
            // Roll is unobservable wherever the yaw chart is. Past the blend
            // start the bounded yaw stops following the arm, so h0 stops
            // following it too: the measured roll then tracks arm motion
            // instead of joint twist, and the asin fold at 90 degrees flips its
            // branch by 180. Pitch already holds through that band; roll holds
            // with it so CH7/CH10 keep the last good angle instead of jumping.
            bool rollHeld = !pitchObservable;
            float roll;
            if (rollHeld)
            {
                roll = previousRoll;
            }
            else if (sine > MathParameters.ShoulderRollHardHoldSin)
            {
                Vector3 measuredHinge = plane / sine;
                Vector3 a = hingeRef - upper * Vector3.Dot(hingeRef, upper);
                Vector3 b = measuredHinge - upper * Vector3.Dot(measuredHinge, upper);
                float observed = 0f;
                if (a.LengthSquared() >= MathParameters.SignedAngleEpsilonSquared &&
                    b.LengthSquared() >= MathParameters.SignedAngleEpsilonSquared)
                {
                    a = Vector3.Normalize(a);
                    b = Vector3.Normalize(b);
                    observed = (float)Math.Atan2(Vector3.Dot(upper, Vector3.Cross(a, b)),
                                                 Vector3.Dot(a, b)) * RadToDeg;
                }

                float observedBranch = NearestEquivalent(observed, previousRoll);
                float baseRoll = folded ? previousRoll : ctx.RollReference;
                roll = baseRoll + weight * (observedBranch - baseRoll);
            }
            else
            {
                // At the hard gate the plane has no direction. A folded arm was
                // caught by rollHeld above, so this is the parallel release.
                roll = ctx.RollReference;
            }

            ShoulderSolveResult result = new ShoulderSolveResult();
            result.Pitch = NearestEquivalent(pitch, previousPitch);
            result.Yaw = NearestEquivalent(yaw, 0f);
            result.Roll = roll;
            result.PitchHeld = !pitchObservable;
            result.RollHeld = rollHeld;
            result.RollConfidence = weight;

            // ------------------------------------------------------------------
            // Chapter 04 section 4.3 - the vector the elbow needs:
            //
            //     hinge = Rot(upper, roll) h0
            //           = h0 cos(r) + (n x h0) sin(r) + n (n . h0)(1 - cos(r))
            //
            // The vector, not just the angle, is what keeps the elbow pitch
            // exact; the torso lateral alone would leave a component along the
            // upper arm.
            // ------------------------------------------------------------------
            float rollRad = roll * DegToRad;
            float cr = (float)Math.Cos(rollRad);
            float sr = (float)Math.Sin(rollRad);
            result.DesiredHinge = hingeRef * cr +
                                  Vector3.Cross(upper, hingeRef) * sr +
                                  upper * Vector3.Dot(upper, hingeRef) * (1f - cr);
            return result;
        }

        public static void Apply(ArmSolveContext ctx)
        {
            int pitchChannel = (int)ServoIndex.RShoulderPitch;
            int yawChannel = (int)ServoIndex.RShoulderYaw;
            int rollChannel = (int)ServoIndex.RShoulderRoll;

            ApplyAbsolute(ctx, pitchChannel, ctx.Shoulder.Pitch);
            ApplyAbsolute(ctx, yawChannel, ctx.Shoulder.Yaw);

            // A folded roll is left alone: the channel keeps the angle it already
            // has. A parallel roll is always written, even at gain 0, so the
            // release reaches the remap as the calibration-relative zero.
            if (!ctx.Shoulder.RollHeld)
                ApplyAbsolute(ctx, rollChannel, ctx.Shoulder.Roll);

            // Chains 0-2 are this module's channels. A folded held channel
            // reports false so the 3D view can wait instead of drawing a stale
            // twist; the parallel release reports true and is drawn.
            ctx.Solved[0] = !ctx.Shoulder.PitchHeld;
            ctx.Solved[1] = true;
            ctx.Solved[2] = !ctx.Shoulder.RollHeld;
        }

        // ------------------------------------------------------------------
        // Local helpers. Copied into this file on purpose so the whole shoulder
        // derivation reads in one place instead of jumping to a shared library.
        // ------------------------------------------------------------------

        /// <summary>
        /// Writes a joint angle into its channel. The channel carries the angle
        /// itself; RobotConfig.ToServo turns it into a servo degree at output
        /// time, so the remap is edited in one place and the math never sees it.
        /// The angle is not squeezed into the remap: a joint past the end of its
        /// remap saturates the servo, and the operator sees the real angle rather
        /// than a value clipped to the current mapping.
        /// </summary>
        private static void ApplyAbsolute(ArmSolveContext ctx, int channel, float physical)
        {
            float value = NearestEquivalent(physical, ctx.PreviousFor(channel));
            ctx.Angles[channel] = Clamp(value, -MathParameters.JointLimitDeg,
                                              MathParameters.JointLimitDeg);
        }

        /// <summary>Joint angle of this channel before the frame was solved.</summary>
        private static float PreviousPhysicalDeg(ArmSolveContext ctx, int channel)
        {
            return ctx.PreviousFor(channel);
        }

        /// <summary>0 = pitch measured, 1 = pitch held, smoothstep across the band.</summary>
        private static float YawBlend(float yaw)
        {
            float magnitude = Math.Abs(yaw);
            float start = MathParameters.ShoulderYawBlendStartDeg;
            float limit = MathParameters.ShoulderYawLimitDeg;
            if (magnitude <= start)
                return 0f;
            if (magnitude >= limit)
                return 1f;
            float t = (magnitude - start) / (limit - start);
            return t * t * (3f - 2f * t);
        }

        /// <summary>Smoothstep over the measured collinearity band.</summary>
        private static float Weight(float sine)
        {
            float low = (float)Math.Sin(MathParameters.ShoulderRollLowDeg * DegToRad);
            float high = (float)Math.Sin(MathParameters.ShoulderRollHighDeg * DegToRad);
            if (low >= high)
                return sine >= high ? 1f : 0f;
            if (sine <= low)
                return 0f;
            if (sine >= high)
                return 1f;
            float t = (sine - low) / (high - low);
            return t * t * (3f - 2f * t);
        }

        /// <summary>Unit vector, falling back to a fixed axis when degenerate.</summary>
        private static Vector3 SafeNormalize(Vector3 v, Vector3 fallback)
        {
            if (v.LengthSquared() < MathParameters.NormalizeEpsilonSquared)
                return fallback;
            return Vector3.Normalize(v);
        }

        /// <summary>Picks the 360 degree branch nearest the previous angle.</summary>
        private static float NearestEquivalent(float value, float previous)
        {
            while (previous > 360f)
                previous -= 360f;
            while (previous < -360f)
                previous += 360f;

            while (value - previous > 180f)
                value -= 360f;
            while (value - previous < -180f)
                value += 360f;
            return value;
        }

        private static float Clamp(float value, float min, float max)
        {
            if (value < min)
                return min;
            if (value > max)
                return max;
            return value;
        }
    }
}
