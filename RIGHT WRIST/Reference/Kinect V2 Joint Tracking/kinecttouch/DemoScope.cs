namespace head_control
{
    public enum DemoScope { RightWrist = 6 }

    public sealed class ScopeProfile
    {
        public readonly string DisplayName = "Right wrist";
        public readonly string WindowTitle = "Right Wrist";
        public readonly int[] ActiveServoIndices = { 15, 16 };
        public readonly int MaskLo = 1 << 15;
        public readonly int MaskHi = 1;
    }

    public static class DemoScopes
    {
        public const DemoScope CompileTimeScope = DemoScope.RightWrist;
        public static readonly ScopeProfile Current = new ScopeProfile();
    }
}
