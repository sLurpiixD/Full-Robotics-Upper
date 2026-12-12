// System: S5 Arm Geometry & IK - the physical servo order per arm.
using System;

namespace robotics_control
{
    /// <summary>
    /// One arm in chain order: shoulder pitch, yaw, roll, elbow pitch, elbow
    /// roll, wrist pitch, wrist yaw. Each entry is the fixed ServoIndex the
    /// channel owns, so an arm is not a contiguous 7-channel block: the neck
    /// upper pair sits between the right and left shoulders, and the elbow and
    /// wrist pairs interleave by side.
    ///
    /// This is the only arm channel map. The equation model, the part modules,
    /// the 3D reconstruction and the placeholder pose writer all read it.
    /// </summary>
    internal static class ArmChannels
    {
        public const int Count = 7;

        public static readonly int[] Left =
        {
            (int)ServoIndex.LShoulderPitch,
            (int)ServoIndex.LShoulderYaw,
            (int)ServoIndex.LShoulderRoll,
            (int)ServoIndex.LElbowPitch,
            (int)ServoIndex.LElbowRoll,
            (int)ServoIndex.LWristPitch,
            (int)ServoIndex.LWristYaw
        };

        public static readonly int[] Right =
        {
            (int)ServoIndex.RShoulderPitch,
            (int)ServoIndex.RShoulderYaw,
            (int)ServoIndex.RShoulderRoll,
            (int)ServoIndex.RElbowPitch,
            (int)ServoIndex.RElbowRoll,
            (int)ServoIndex.RWristPitch,
            (int)ServoIndex.RWristYaw
        };
    }
}
