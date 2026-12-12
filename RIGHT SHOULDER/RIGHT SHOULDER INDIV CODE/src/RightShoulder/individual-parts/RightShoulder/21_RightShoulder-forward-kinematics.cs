namespace robotics_control
{
    /// <summary>
    /// Right shoulder forward kinematics: pitch, yaw and roll (chain axes 0-2)
    /// carried onto the rest of the arm.
    /// </summary>
    internal static class RightShoulderForwardKinematics
    {
        public static void Apply(ArmChain chain, ChainFrame frame, float[] angles)
        {
            SerialChain.ApplyAxes(chain.Points, chain.Axes, frame.Origins, frame.Map, angles, 0, 3);
        }
    }
}
