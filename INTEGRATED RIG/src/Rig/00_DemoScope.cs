using System;
using System.Collections.Generic;

namespace robotics_control
{
    /// <summary>
    /// Integrated demo scope. Both shipped EXEs are built with DEMO_ALL; part
    /// selection is runtime-only through the Advanced tab, so <see cref="All"/>
    /// is the only remaining scope value.
    /// </summary>
    public enum DemoScope
    {
        All = 0
    }

    public enum DemoJoint
    {
        Neck = 0,
        LeftShoulder = 1,
        RightShoulder = 2,
        LeftElbow = 3,
        RightElbow = 4,
        LeftWrist = 5,
        RightWrist = 6
    }

    public sealed class ScopeProfile
    {
        public DemoScope Scope;
        public string DisplayName;
        public string WindowTitle;
        public DemoJoint[] Joints;
        public int[] ActiveServoIndices;
        public int MaskLo;
        public int MaskHi;

        public bool Includes(DemoJoint joint)
        {
            return Joints != null && Array.IndexOf(Joints, joint) >= 0;
        }

        public bool Sends(int servoIndex)
        {
            return ActiveServoIndices != null && Array.IndexOf(ActiveServoIndices, servoIndex) >= 0;
        }

        public bool NeckActive
        {
            get { return Includes(DemoJoint.Neck); }
        }

        public bool LeftActive
        {
            get
            {
                return Includes(DemoJoint.LeftShoulder) ||
                       Includes(DemoJoint.LeftElbow) ||
                       Includes(DemoJoint.LeftWrist);
            }
        }

        public bool RightActive
        {
            get
            {
                return Includes(DemoJoint.RightShoulder) ||
                       Includes(DemoJoint.RightElbow) ||
                       Includes(DemoJoint.RightWrist);
            }
        }

        public bool AnyActive
        {
            get { return Joints != null && Joints.Length > 0; }
        }

        public int Mask
        {
            get { return MaskLo | (MaskHi << 16); }
        }
    }

    /// <summary>
    /// Helpers for composing a runtime scope. The integrated build uses these to
    /// include or exclude parts without rebuilding the EXE.
    /// </summary>
    public static class DemoParts
    {
        /// <summary>Selectable parts in demo-joint enum order (three UI columns).</summary>
        public static readonly DemoJoint[] SelectableJoints = new DemoJoint[]
        {
            DemoJoint.Neck,
            DemoJoint.LeftShoulder, DemoJoint.RightShoulder,
            DemoJoint.LeftElbow, DemoJoint.RightElbow,
            DemoJoint.LeftWrist, DemoJoint.RightWrist
        };

        public static string DisplayName(DemoJoint joint)
        {
            switch (joint)
            {
                case DemoJoint.Neck: return "Neck";
                case DemoJoint.LeftShoulder: return "Left shoulder";
                case DemoJoint.RightShoulder: return "Right shoulder";
                case DemoJoint.LeftElbow: return "Left elbow";
                case DemoJoint.RightElbow: return "Right elbow";
                case DemoJoint.LeftWrist: return "Left wrist";
                case DemoJoint.RightWrist: return "Right wrist";
                default: return joint.ToString();
            }
        }

        public static int[] ServoIndicesFor(DemoJoint joint)
        {
            switch (joint)
            {
                case DemoJoint.Neck: return new int[]
                {
                    (int)ServoIndex.NeckYaw,
                    (int)ServoIndex.NeckLowerRight,
                    (int)ServoIndex.NeckLowerLeft,
                    (int)ServoIndex.NeckUpperRight,
                    (int)ServoIndex.NeckUpperLeft
                };
                // Order: physical layout. Right arm 5-7 / 11-12 / 15-16, left arm
                // 8-10 / 13-14 / 17-18.
                case DemoJoint.RightShoulder: return new int[] { 5, 6, 7 };
                case DemoJoint.LeftShoulder: return new int[] { 8, 9, 10 };
                case DemoJoint.RightElbow: return new int[] { 11, 12 };
                case DemoJoint.LeftElbow: return new int[] { 13, 14 };
                case DemoJoint.RightWrist: return new int[] { 15, 16 };
                case DemoJoint.LeftWrist: return new int[] { 17, 18 };
                default: return new int[0];
            }
        }

        public static int[] ServoIndicesFor(DemoJoint[] joints)
        {
            List<int> indices = new List<int>();
            if (joints != null)
            {
                for (int i = 0; i < joints.Length; i++)
                {
                    int[] part = ServoIndicesFor(joints[i]);
                    for (int j = 0; j < part.Length; j++)
                    {
                        if (!indices.Contains(part[j]))
                            indices.Add(part[j]);
                    }
                }
            }
            indices.Sort();
            return indices.ToArray();
        }

        /// <summary>
        /// The parts the integrated build drives on a fresh install: every part
        /// whose module is present. The left wrist stays off until its code is
        /// handed in, but its rows remain in the profile.
        /// </summary>
        public static DemoJoint[] DefaultActive()
        {
            return (DemoJoint[])SelectableJoints.Clone();
        }

        public static string Names(DemoJoint[] joints)
        {
            DemoJoint[] clean = Clean(joints);
            string[] names = new string[clean.Length];
            for (int i = 0; i < clean.Length; i++)
                names[i] = clean[i].ToString();
            return string.Join(",", names);
        }

        public static DemoJoint[] Parse(string text)
        {
            if (string.IsNullOrWhiteSpace(text))
                return DefaultActive();

            string[] tokens = text.Split(new char[] { ',', ';', ' ' },
                                         StringSplitOptions.RemoveEmptyEntries);
            List<DemoJoint> parts = new List<DemoJoint>();
            for (int i = 0; i < tokens.Length; i++)
            {
                DemoJoint joint;
                if (!Enum.TryParse<DemoJoint>(tokens[i], true, out joint))
                    continue;
                if (Array.IndexOf(SelectableJoints, joint) < 0)
                    continue;
                if (!parts.Contains(joint))
                    parts.Add(joint);
            }
            return Clean(parts.ToArray());
        }

        public static DemoJoint[] Clean(DemoJoint[] joints)
        {
            List<DemoJoint> ordered = new List<DemoJoint>();
            for (int i = 0; i < SelectableJoints.Length; i++)
            {
                if (joints != null && Array.IndexOf(joints, SelectableJoints[i]) >= 0)
                    ordered.Add(SelectableJoints[i]);
            }
            return ordered.ToArray();
        }

        public static string Describe(DemoJoint[] joints)
        {
            DemoJoint[] clean = Clean(joints);
            if (clean.Length == 0)
                return "No parts selected";
            if (clean.Length == SelectableJoints.Length)
                return "All integrated parts";

            List<string> parts = new List<string>();
            if (Array.IndexOf(clean, DemoJoint.Neck) >= 0)
                parts.Add("Neck");

            string left = DescribeArm(
                Array.IndexOf(clean, DemoJoint.LeftShoulder) >= 0,
                Array.IndexOf(clean, DemoJoint.LeftElbow) >= 0,
                Array.IndexOf(clean, DemoJoint.LeftWrist) >= 0);
            if (left != null)
                parts.Add("Left " + left);

            string right = DescribeArm(
                Array.IndexOf(clean, DemoJoint.RightShoulder) >= 0,
                Array.IndexOf(clean, DemoJoint.RightElbow) >= 0,
                Array.IndexOf(clean, DemoJoint.RightWrist) >= 0);
            if (right != null)
                parts.Add("Right " + right);

            return string.Join(" + ", parts.ToArray());
        }

        private static string DescribeArm(bool shoulder, bool elbow, bool wrist)
        {
            if (!shoulder && !elbow && !wrist)
                return null;
            if (shoulder && elbow && wrist)
                return "arm";

            List<string> names = new List<string>();
            if (shoulder) names.Add("shoulder");
            if (elbow) names.Add("elbow");
            if (wrist) names.Add("wrist");
            return string.Join("+", names.ToArray());
        }
    }

    public static class DemoScopes
    {
        private static readonly ScopeProfile[] Profiles = BuildProfiles();

        public static DemoScope CompileTimeScope
        {
            get { return DemoScope.All; }
        }

        public static ScopeProfile Current
        {
            get { return Get(CompileTimeScope); }
        }

        public static ScopeProfile Get(DemoScope scope)
        {
            int index = (int)scope;
            if (index < 0 || index >= Profiles.Length)
                index = 0;
            return Profiles[index];
        }

        /// <summary>
        /// Builds a runtime profile for a subset of parts. Used by the integrated
        /// build's Advanced tab; the compiled scope is always <see cref="DemoScope.All"/>.
        /// </summary>
        public static ScopeProfile Compose(DemoScope scope, DemoJoint[] joints)
        {
            DemoJoint[] clean = DemoParts.Clean(joints);
            string display = DemoParts.Describe(clean);
            return Make(scope, display, "Integrated Rig - " + display, clean,
                        DemoParts.ServoIndicesFor(clean));
        }

        private static ScopeProfile[] BuildProfiles()
        {
            ScopeProfile[] p = new ScopeProfile[1];

            p[(int)DemoScope.All] = Make(
                DemoScope.All,
                "All integrated parts",
                "Integrated Rig - Kinect v2 Servo Control",
                DemoParts.SelectableJoints,
                DemoParts.ServoIndicesFor(DemoParts.SelectableJoints));

            return p;
        }

        private static ScopeProfile Make(
            DemoScope scope,
            string displayName,
            string windowTitle,
            DemoJoint[] joints,
            int[] servoIndices)
        {
            int mask = 0;
            for (int i = 0; i < servoIndices.Length; i++)
                mask |= 1 << servoIndices[i];

            ScopeProfile p = new ScopeProfile();
            p.Scope = scope;
            p.DisplayName = displayName;
            p.WindowTitle = windowTitle;
            p.Joints = joints;
            p.ActiveServoIndices = servoIndices;
            p.MaskLo = mask & 0xFFFF;
            p.MaskHi = (mask >> 16) & 0x07;
            return p;
        }

        /// <summary>
        /// Every channel, in servo order. Built from RobotConfig so a channel
        /// added to the model cannot be forgotten here.
        /// </summary>
        private static int[] AllServoIndices()
        {
            int[] all = new int[RobotConfig.ServoCount];
            for (int i = 0; i < all.Length; i++)
                all[i] = i;
            return all;
        }
    }
}
