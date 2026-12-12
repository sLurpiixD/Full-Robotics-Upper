using System;
using System.Collections.Generic;
using System.Drawing;
using System.Numerics;

namespace robotics_control
{
    /// <summary>One perceptible body segment group in the camera and 3D views.</summary>
    public enum SkeletonPart
    {
        Neck = 0,
        LeftShoulder = 1,
        RightShoulder = 2,
        LeftElbow = 3,
        RightElbow = 4,
        LeftWrist = 5,
        RightWrist = 6
    }

    public enum VizContentMode
    {
        Skeleton = 0,
        Depth = 1,
        Both = 2
    }

    public enum DepthColorMode
    {
        Grayscale = 0,
        GreenRed = 1
    }

    public enum SkeletonColorPreset
    {
        MotionLab = 0,
        Neon = 1,
        ColorblindSafe = 2,
        Pastel = 3,
        Monochrome = 4,
        Custom = 5
    }

    /// <summary>
    /// Shared display state for both the Kinect Config preview, the Joint
    /// Tracking viewport, and the 3D Visualization tab. One instance is owned by
    /// the form so every surface stays in sync.
    /// </summary>
    /// <summary>The colours a build keeps between runs.</summary>
    public sealed class SkeletonColorRecord
    {
        public int Version { get; set; }
        public SkeletonColorPreset Preset { get; set; }

        /// <summary>One ARGB value per <see cref="SkeletonPart"/>.</summary>
        public int[] Colors { get; set; }
    }

    public sealed class SkeletonDisplayConfig
    {
        public const int PartCount = 7;

        // Joint indices match MainJoints.ToArray():
        // 0 Spine shoulder, 1 Neck, 2 Head, 3 L Shoulder, 4 L Elbow, 5 L Wrist, 6 L Hand,
        // 7 R Shoulder, 8 R Elbow, 9 R Wrist, 10 R Hand, 11 Spine mid,
        // 12 L Hand tip, 13 L Thumb, 14 R Hand tip, 15 R Thumb. The four hand-end
        // points draw the hand-to-tip and hand-to-thumb bones and follow the L/R
        // wrist part, so including or excluding the wrist includes or excludes them.
        private static readonly int[,] BoneParts = new int[,]
        {
            { 0, 1, (int)SkeletonPart.Neck },
            { 1, 2, (int)SkeletonPart.Neck },
            { 0, 3, (int)SkeletonPart.LeftShoulder },
            { 3, 4, (int)SkeletonPart.LeftShoulder },
            { 4, 5, (int)SkeletonPart.LeftElbow },
            { 5, 6, (int)SkeletonPart.LeftWrist },
            { 6, 12, (int)SkeletonPart.LeftWrist },
            { 6, 13, (int)SkeletonPart.LeftWrist },
            { 0, 7, (int)SkeletonPart.RightShoulder },
            { 7, 8, (int)SkeletonPart.RightShoulder },
            { 8, 9, (int)SkeletonPart.RightElbow },
            { 9, 10, (int)SkeletonPart.RightWrist },
            { 10, 14, (int)SkeletonPart.RightWrist },
            { 10, 15, (int)SkeletonPart.RightWrist },
            { 0, 11, (int)SkeletonPart.Neck }
        };

        private static readonly string[] PartNames =
        {
            "Neck", "L Shoulder", "R Shoulder", "L Elbow", "R Elbow", "L Wrist", "R Wrist"
        };

        // Which parts link each joint. A joint is drawn when ANY part that
        // links it is included (OR), so a shared joint stays visible when only
        // one of its neighbours is:
        //   neck     -> neck, head, spine-shoulder, face (face follows Neck)
        //   shoulder -> shoulder, spine-shoulder, elbow
        //   elbow    -> elbow, shoulder, wrist, hand, thumb, hand tip
        //   wrist    -> wrist, elbow, hand, thumb, hand tip
        // Index order matches MainJoints.ToArray(). References override this.
        private static readonly SkeletonPart[][] JointLinks = new SkeletonPart[][]
        {
            new[] { SkeletonPart.Neck, SkeletonPart.LeftShoulder, SkeletonPart.RightShoulder },
            new[] { SkeletonPart.Neck },
            new[] { SkeletonPart.Neck },
            new[] { SkeletonPart.LeftShoulder, SkeletonPart.LeftElbow },
            new[] { SkeletonPart.LeftShoulder, SkeletonPart.LeftElbow, SkeletonPart.LeftWrist },
            new[] { SkeletonPart.LeftElbow, SkeletonPart.LeftWrist },
            new[] { SkeletonPart.LeftElbow, SkeletonPart.LeftWrist },
            new[] { SkeletonPart.RightShoulder, SkeletonPart.RightElbow },
            new[] { SkeletonPart.RightShoulder, SkeletonPart.RightElbow, SkeletonPart.RightWrist },
            new[] { SkeletonPart.RightElbow, SkeletonPart.RightWrist },
            new[] { SkeletonPart.RightElbow, SkeletonPart.RightWrist },
            new[] { SkeletonPart.Neck },
            new[] { SkeletonPart.LeftElbow, SkeletonPart.LeftWrist },
            new[] { SkeletonPart.LeftElbow, SkeletonPart.LeftWrist },
            new[] { SkeletonPart.RightElbow, SkeletonPart.RightWrist },
            new[] { SkeletonPart.RightElbow, SkeletonPart.RightWrist }
        };

        // Part that colours a joint drawn on its own. A reference joint keeps
        // its part colour even when that part is excluded from the skeleton.
        private static readonly SkeletonPart[] JointOwners = new SkeletonPart[]
        {
            SkeletonPart.Neck, SkeletonPart.Neck, SkeletonPart.Neck,
            SkeletonPart.LeftShoulder, SkeletonPart.LeftElbow, SkeletonPart.LeftWrist,
            SkeletonPart.LeftWrist,
            SkeletonPart.RightShoulder, SkeletonPart.RightElbow, SkeletonPart.RightWrist,
            SkeletonPart.RightWrist,
            SkeletonPart.Neck,
            SkeletonPart.LeftWrist, SkeletonPart.LeftWrist,
            SkeletonPart.RightWrist, SkeletonPart.RightWrist
        };

        private readonly bool[] _visible = new bool[PartCount];
        private readonly Color[] _colors = new Color[PartCount];
        private SkeletonColorPreset _preset = SkeletonColorPreset.MotionLab;

        public event EventHandler Changed;

        public SkeletonDisplayConfig()
        {
            for (int i = 0; i < PartCount; i++)
                _visible[i] = true;
            ApplyPresetColors(SkeletonColorPreset.MotionLab);
        }

        public bool ShowSkeleton { get; private set; } = true;
        public VizContentMode ContentMode { get; private set; } = VizContentMode.Both;
        public DepthColorMode DepthMode { get; private set; } = DepthColorMode.Grayscale;

        public SkeletonColorPreset Preset
        {
            get { return _preset; }
        }

        public static string GetPartName(SkeletonPart part)
        {
            return PartNames[(int)part];
        }

        public static SkeletonPart[] AllParts
        {
            get
            {
                return new SkeletonPart[]
                {
                    SkeletonPart.Neck,
                    SkeletonPart.LeftShoulder, SkeletonPart.RightShoulder,
                    SkeletonPart.LeftElbow, SkeletonPart.RightElbow,
                    SkeletonPart.LeftWrist, SkeletonPart.RightWrist
                };
            }
        }

        public bool IsPartVisible(SkeletonPart part)
        {
            if (!ShowSkeleton)
                return false;
            return _visible[(int)part];
        }

        public bool AnyPartVisible
        {
            get
            {
                if (!ShowSkeleton)
                    return false;
                for (int i = 0; i < PartCount; i++)
                    if (_visible[i])
                        return true;
                return false;
            }
        }

        public Color GetPartColor(SkeletonPart part)
        {
            return _colors[(int)part];
        }

        /// <summary>Solved-model colour: same hue, dimmed so it stays distinguishable.</summary>
        public Color GetSolvedColor(SkeletonPart part)
        {
            Color c = _colors[(int)part];
            return Color.FromArgb(
                (int)(c.R * 0.62f),
                (int)(c.G * 0.82f),
                (int)(c.B * 0.72f));
        }

        /// <summary>Number of joint slots in <see cref="GetJointParts"/>.</summary>
        public static int JointCount
        {
            get { return JointLinks.Length; }
        }

        /// <summary>Parts that link a joint, in the OR visibility rule.</summary>
        public static SkeletonPart[] GetJointParts(int joint)
        {
            if (joint < 0 || joint >= JointLinks.Length)
                return new SkeletonPart[0];
            return JointLinks[joint];
        }

        /// <summary>Part that colours a joint drawn without its bones.</summary>
        public static SkeletonPart GetJointOwner(int joint)
        {
            if (joint < 0 || joint >= JointOwners.Length)
                return SkeletonPart.Neck;
            return JointOwners[joint];
        }

        /// <summary>
        /// True when any part linked to the joint is visible. The reference
        /// selection is applied by the views on top of this, because a
        /// reference joint must stay on screen even when its part is excluded.
        /// </summary>
        public bool IsJointVisible(int joint)
        {
            if (!ShowSkeleton)
                return false;
            SkeletonPart[] links = GetJointParts(joint);
            for (int i = 0; i < links.Length; i++)
                if (_visible[(int)links[i]])
                    return true;
            return false;
        }

        public bool IsBoneVisible(int a, int b)
        {
            return IsJointVisible(a) && IsJointVisible(b);
        }

        public static bool TryGetBonePart(int a, int b, out SkeletonPart part)
        {
            for (int i = 0; i < BoneParts.GetLength(0); i++)
            {
                if ((BoneParts[i, 0] == a && BoneParts[i, 1] == b) ||
                    (BoneParts[i, 0] == b && BoneParts[i, 1] == a))
                {
                    part = (SkeletonPart)BoneParts[i, 2];
                    return true;
                }
            }
            part = SkeletonPart.Neck;
            return false;
        }

        public void SetShowSkeleton(bool show)
        {
            if (ShowSkeleton == show)
                return;
            ShowSkeleton = show;
            RaiseChanged();
        }

        public void SetPartVisible(SkeletonPart part, bool visible)
        {
            int index = (int)part;
            if (_visible[index] == visible)
                return;
            _visible[index] = visible;
            RaiseChanged();
        }

        public void SetAllPartsVisible(bool visible)
        {
            bool changed = false;
            for (int i = 0; i < PartCount; i++)
            {
                if (_visible[i] != visible)
                {
                    _visible[i] = visible;
                    changed = true;
                }
            }
            if (!ShowSkeleton && visible)
            {
                ShowSkeleton = true;
                changed = true;
            }
            if (changed)
                RaiseChanged();
        }

        public void SetContentMode(VizContentMode mode)
        {
            if (ContentMode == mode)
                return;
            ContentMode = mode;
            RaiseChanged();
        }

        public void SetDepthMode(DepthColorMode mode)
        {
            if (DepthMode == mode)
                return;
            DepthMode = mode;
            RaiseChanged();
        }

        public void SetPreset(SkeletonColorPreset preset)
        {
            if (preset == SkeletonColorPreset.Custom)
            {
                _preset = preset;
                return;
            }
            ApplyPresetColors(preset);
            _preset = preset;
            RaiseChanged();
        }

        public void SetPartColor(SkeletonPart part, Color color)
        {
            _colors[(int)part] = color;
            _preset = SkeletonColorPreset.Custom;
            RaiseChanged();
        }

        /// <summary>
        /// The 3D colours this build keeps: the preset and one ARGB value per part.
        /// Loaded once at startup, rewritten whenever the colours change.
        /// </summary>
        public void LoadFromAppSettings()
        {
            SkeletonColorRecord record = AppStore.ReadSection<SkeletonColorRecord>("skeleton");
            if (record == null)
                return;
            if (record.Colors == null || record.Colors.Length != PartCount)
                return;

            _preset = record.Preset;
            for (int i = 0; i < PartCount; i++)
                _colors[i] = Color.FromArgb(record.Colors[i]);
            RaiseChanged();
        }

        public void SaveToAppSettings()
        {
            SkeletonColorRecord record = new SkeletonColorRecord();
            record.Version = 1;
            record.Preset = _preset;
            record.Colors = new int[PartCount];
            for (int i = 0; i < PartCount; i++)
                record.Colors[i] = _colors[i].ToArgb();
            AppStore.WriteSection("skeleton", record);
        }

        public void SetAllPartColors(Color color)
        {
            for (int i = 0; i < PartCount; i++)
                _colors[i] = color;
            _preset = SkeletonColorPreset.Custom;
            RaiseChanged();
        }

        public Color GetDepthColor(float depth, float min, float max)
        {
            return GetDepthColor(depth, min, max, true);
        }

        /// <summary>
        /// Depth dot colour for the active background. The dark canvas keeps
        /// the bright ramp; the light canvas deepens both palettes so the 2 px
        /// dots keep their contrast instead of washing out on white.
        /// </summary>
        public Color GetDepthColor(float depth, float min, float max,
                                   bool darkBackground)
        {
            float range = Math.Max(0.01f, max - min);
            float t = (depth - min) / range;
            if (t < 0f) t = 0f;
            if (t > 1f) t = 1f;

            if (DepthMode == DepthColorMode.GreenRed)
            {
                // Near = green, far = red.
                if (darkBackground)
                {
                    int r = (int)(40 + 215 * t);
                    int g = (int)(220 - 170 * t);
                    int b = (int)(90 - 40 * t);
                    return Color.FromArgb(r, g, b);
                }

                int lr = (int)(10 + 175 * t);
                int lg = (int)(140 - 120 * t);
                int lb = (int)(55 - 40 * t);
                return Color.FromArgb(lr, lg, lb);
            }

            if (darkBackground)
            {
                // Nearest = near-white gray, farthest = near-black gray.
                int shade = (int)(235 - 195 * t);
                return Color.FromArgb(shade, shade, shade);
            }

            // Light canvas: nearest = near-black gray, farthest = near-white
            // gray, so the ramp reads as ink that fades into the paper.
            int lightShade = (int)(30 + 130 * t);
            return Color.FromArgb(lightShade, lightShade, lightShade);
        }

        private void ApplyPresetColors(SkeletonColorPreset preset)
        {
            Color[] colors;
            switch (preset)
            {
                case SkeletonColorPreset.Neon:
                    colors = new Color[]
                    {
                        Color.FromArgb(255, 240, 60),
                        Color.FromArgb(60, 255, 255),
                        Color.FromArgb(255, 60, 200),
                        Color.FromArgb(170, 255, 60),
                        Color.FromArgb(170, 90, 255),
                        Color.FromArgb(255, 140, 40),
                        Color.FromArgb(60, 255, 150)
                    };
                    break;

                case SkeletonColorPreset.ColorblindSafe:
                    colors = new Color[]
                    {
                        Color.FromArgb(240, 228, 66),
                        Color.FromArgb(86, 180, 233),
                        Color.FromArgb(0, 158, 115),
                        Color.FromArgb(230, 159, 0),
                        Color.FromArgb(204, 121, 167),
                        Color.FromArgb(0, 114, 178),
                        Color.FromArgb(213, 94, 0)
                    };
                    break;

                case SkeletonColorPreset.Pastel:
                    colors = new Color[]
                    {
                        Color.FromArgb(255, 210, 140),
                        Color.FromArgb(160, 210, 255),
                        Color.FromArgb(180, 240, 200),
                        Color.FromArgb(230, 190, 255),
                        Color.FromArgb(255, 230, 160),
                        Color.FromArgb(170, 230, 230),
                        Color.FromArgb(240, 180, 220)
                    };
                    break;

                case SkeletonColorPreset.Monochrome:
                    colors = new Color[]
                    {
                        Color.FromArgb(235, 235, 230),
                        Color.FromArgb(205, 208, 205),
                        Color.FromArgb(180, 184, 182),
                        Color.FromArgb(155, 160, 158),
                        Color.FromArgb(130, 136, 134),
                        Color.FromArgb(110, 116, 114),
                        Color.FromArgb(92, 98, 96)
                    };
                    break;

                default:
                    colors = new Color[]
                    {
                        Color.FromArgb(245, 166, 35),
                        Color.FromArgb(86, 200, 232),
                        Color.FromArgb(92, 225, 185),
                        Color.FromArgb(255, 140, 90),
                        Color.FromArgb(180, 140, 255),
                        Color.FromArgb(255, 210, 90),
                        Color.FromArgb(120, 220, 255)
                    };
                    break;
            }

            for (int i = 0; i < PartCount; i++)
                _colors[i] = colors[i];
        }

        private void RaiseChanged()
        {
            EventHandler handler = Changed;
            if (handler != null)
                handler(this, EventArgs.Empty);
        }
    }

    /// <summary>Immutable depth point cloud shared with both 3D viewports.</summary>
    public sealed class DepthPointCloud
    {
        public readonly Vector3[] Points;
        public readonly byte[] DepthBins;
        public readonly float MinDepth;
        public readonly float MaxDepth;

        public DepthPointCloud(Vector3[] points, byte[] bins, float minDepth, float maxDepth)
        {
            Points = points ?? new Vector3[0];
            DepthBins = bins ?? new byte[0];
            MinDepth = minDepth;
            MaxDepth = maxDepth;
        }

        public int Count
        {
            get { return Points.Length; }
        }
    }
}
