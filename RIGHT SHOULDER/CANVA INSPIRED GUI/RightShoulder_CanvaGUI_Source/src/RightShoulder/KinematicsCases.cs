// System: S4 Kinect Sensing & Body Model - static pose registry.
using System;
using System.Collections.Generic;
using System.Globalization;

namespace robotics_control
{
    /// <summary>
    /// One named kinematics pose: seven arm angles per side and three neck
    /// angles, all in degrees. The registry is the single source of the coarse
    /// matrix, so the placeholder pose files, the verification rows and the
    /// solver probe tables describe the same bodies instead of three hand-kept
    /// lists that can drift apart.
    ///
    /// Angle order is the part order every module uses:
    /// shoulder pitch, shoulder yaw, shoulder roll, elbow pitch, elbow roll,
    /// wrist pitch, wrist yaw. The neck order is yaw, pitch, roll.
    /// </summary>
    internal sealed class KinematicsPose
    {
        public const int AngleCount = 7;
        public const int NeckCount = 3;

        /// <summary>File stem and list name; unique across the registry.</summary>
        public string Name;

        /// <summary>Which family the pose belongs to, for the report.</summary>
        public string Group;

        /// <summary>The free-form note written into the pose file.</summary>
        public string Note;

        public float[] Left = new float[AngleCount];
        public float[] Right = new float[AngleCount];
        public float[] Neck = new float[NeckCount];

        /// <summary>
        /// True for a body no angle set can produce (a missing thumb lever, for
        /// example), so the seeder writes only the inverse file.
        /// </summary>
        public bool InverseOnly;

        public KinematicsPose Clone()
        {
            KinematicsPose copy = new KinematicsPose();
            copy.Name = Name;
            copy.Group = Group;
            copy.Note = Note;
            copy.InverseOnly = InverseOnly;
            Array.Copy(Left, copy.Left, AngleCount);
            Array.Copy(Right, copy.Right, AngleCount);
            Array.Copy(Neck, copy.Neck, NeckCount);
            return copy;
        }

        public override string ToString()
        {
            return Name ?? string.Empty;
        }
    }

    /// <summary>
    /// What one part consumes, as a contract rather than three hand-kept lists:
    /// the joints it needs, the links between them, and the link lengths it
    /// cannot derive. The diagnostics table, the pose-file reader and the
    /// skeleton's part gate all read this, so a part cannot be drawn with one set
    /// of joints and tested with another.
    ///
    /// Names are the pose file's own stems (spine_shoulder, shoulder_l, ...), so a
    /// missing joint is named the same way in a file, in a table and in a message.
    /// </summary>
    internal sealed class PartAnatomy
    {
        /// <summary>The part as the scope and the tabs name it.</summary>
        public string Name;

        /// <summary>Joints the part reads. Every one must be tracked to solve it.</summary>
        public string[] Joints;

        /// <summary>Bone pairs it measures, named "from-to".</summary>
        public string[] Links;

        /// <summary>Link lengths it cannot measure from the joints (the face has none).</summary>
        public string[] Lengths;

        /// <summary>Channels this part owns, in physical order.</summary>
        public string[] Channels;

        /// <summary>
        /// The face is a source, not a joint: the neck fuses it with the head bone,
        /// so it is listed separately and never gates the arm parts.
        /// </summary>
        public bool UsesFace;
    }

    /// <summary>
    /// The four parts as the revision defines them. The lists are the single
    /// answer to "which joints does this part need", used by the skeleton gate and
    /// by the diagnostics section of the same name.
    /// </summary>
    internal static class PartAnatomySet
    {
        private static readonly string[] NeckJoints = new string[]
        {
            "neck", "head", "spine_mid", "spine_shoulder", "shoulder_l", "shoulder_r"
        };

        private static readonly string[] NeckLinks = new string[]
        {
            "torso", "shoulder_line", "shoulder_neck", "neck_head"
        };

        private static readonly string[] ShoulderJoints = new string[]
        {
            "spine_mid", "spine_shoulder", "shoulder", "elbow", "wrist"
        };

        private static readonly string[] ShoulderLinks = new string[]
        {
            "torso", "shoulder_line", "upper_arm", "lower_arm"
        };

        private static readonly string[] ElbowJoints = new string[]
        {
            "spine_mid", "spine_shoulder", "shoulder", "elbow", "wrist",
            "hand", "hand_tip", "hand_thumb"
        };

        private static readonly string[] ElbowLinks = new string[]
        {
            "torso", "shoulder_line", "upper_arm", "lower_arm", "wrist_hand",
            "hand_tip", "hand_thumb"
        };

        private static readonly string[] WristJoints = new string[]
        {
            "elbow", "wrist", "hand", "hand_tip", "hand_thumb"
        };

        private static readonly string[] WristLinks = new string[]
        {
            "lower_arm", "wrist_hand", "hand_tip", "hand_thumb"
        };

        private static readonly PartAnatomy[] All = new PartAnatomy[]
        {
            Build("neck", NeckJoints, NeckLinks,
                  new string[] { "shoulder_neck", "neck_head" },
                  new string[] { "neckYaw", "neckLowerRight", "neckLowerLeft",
                                 "neckUpperRight", "neckUpperLeft" }, true),
            Build("shoulder", ShoulderJoints, ShoulderLinks,
                  new string[] { "upper_arm", "lower_arm" },
                  new string[] { "pitch", "yaw", "roll" }, false),
            Build("elbow", ElbowJoints, ElbowLinks,
                  new string[] { "upper_arm", "lower_arm", "wrist_hand",
                                 "hand_tip", "hand_thumb" },
                  new string[] { "pitch", "roll" }, false),
            Build("wrist", WristJoints, WristLinks,
                  new string[] { "wrist_hand", "hand_tip", "hand_thumb" },
                  new string[] { "pitch", "yaw" }, false)
        };

        private static PartAnatomy Build(string name, string[] joints, string[] links,
                                         string[] lengths, string[] channels,
                                         bool usesFace)
        {
            PartAnatomy part = new PartAnatomy();
            part.Name = name;
            part.Joints = joints;
            part.Links = links;
            part.Lengths = lengths;
            part.Channels = channels;
            part.UsesFace = usesFace;
            return part;
        }

        public static PartAnatomy[] Parts
        {
            get { return All; }
        }

        public static PartAnatomy Find(string name)
        {
            if (string.IsNullOrEmpty(name))
                return null;
            for (int i = 0; i < All.Length; i++)
            {
                if (string.Equals(All[i].Name, name, StringComparison.OrdinalIgnoreCase))
                    return All[i];
            }
            return null;
        }

        /// <summary>Every joint any part needs, once, for the skeleton's own gate.</summary>
        public static string[] RequiredJoints()
        {
            List<string> seen = new List<string>();
            for (int i = 0; i < All.Length; i++)
            {
                for (int j = 0; j < All[i].Joints.Length; j++)
                {
                    if (!seen.Contains(All[i].Joints[j]))
                        seen.Add(All[i].Joints[j]);
                }
            }
            return seen.ToArray();
        }
    }

    /// <summary>
    /// The coarse pose matrix, as data. It is compiled into both builds because
    /// the solver probe tables read it too, and it carries nothing that names a
    /// placeholder: one entry is angles, per side, plus a neck triple.
    ///
    /// The table is deliberately ordered: the six poses that shipped with the
    /// first revision keep their names and numbers, so an existing pose folder
    /// is never contradicted by a later seed.
    /// </summary>
    internal static class KinematicsCases
    {
        /// <summary>Human labels for the seven arm channels, in part order.</summary>
        public static readonly string[] ArmAngleLabels = new string[]
        {
            "shoulder pitch", "shoulder yaw", "shoulder roll",
            "elbow pitch", "elbow roll", "wrist pitch", "wrist yaw"
        };

        /// <summary>Human labels for the three neck angles.</summary>
        public static readonly string[] NeckAngleLabels = new string[]
        {
            "neck yaw", "neck pitch", "neck roll"
        };

        private static KinematicsPose[] _static;

        /// <summary>The named poses, in list order. Built once.</summary>
        public static KinematicsPose[] Static
        {
            get
            {
                if (_static == null)
                    _static = Build();
                return _static;
            }
        }

        public static KinematicsPose Find(string name)
        {
            if (string.IsNullOrEmpty(name))
                return null;
            KinematicsPose[] all = Static;
            for (int i = 0; i < all.Length; i++)
            {
                if (string.Equals(all[i].Name, name, StringComparison.OrdinalIgnoreCase))
                    return all[i];
            }
            return null;
        }

        public static float[] Angles(float p, float y, float r, float ep,
                                     float er, float wp, float wy)
        {
            return new float[] { p, y, r, ep, er, wp, wy };
        }

        public static float[] NeckAngles(float yaw, float pitch, float roll)
        {
            return new float[] { yaw, pitch, roll };
        }

        private static KinematicsPose[] Build()
        {
            List<KinematicsPose> list = new List<KinematicsPose>();

            // --- the six that shipped first: same names, same numbers ---
            Both(list, "base", "arms-forward-level", 0f, 0f, 0f, 45f, 0f, 0f, 0f,
                 "both arms forward and level, elbows bent 45");
            Both(list, "base", "arms-up", 45f, 45f, 0f, 45f, 0f, 0f, 0f,
                 "both arms up and out, the sweep's opening pose");
            Both(list, "base", "elbow-bend-90", 0f, 0f, 0f, 90f, 0f, 0f, 0f,
                 "straight shoulders, elbows folded to 90");
            Both(list, "base", "shoulder-yaw-60", 0f, 60f, 0f, 45f, 0f, 0f, 0f,
                 "shoulder yaw away from zero on both sides");
            Pair(list, "base", "wrist-twist",
                 Angles(0f, 0f, 0f, 45f, 0f, 45f, 45f),
                 Angles(0f, 0f, 0f, 45f, 0f, -45f, -45f),
                 "asymmetric wrist pair - checks that L and R are independent");
            Pair(list, "base", "asymmetric-reach",
                 Angles(30f, 45f, 0f, 60f, 0f, 0f, 0f),
                 Angles(-20f, -30f, 0f, 20f, 0f, 0f, 0f),
                 "two different arms in one pose");

            // --- one direction joint at a time, elbow 45 so the plane is observable ---
            Both(list, "pitch", "shoulder-pitch-45", 45f, 0f, 0f, 45f, 0f, 0f, 0f,
                 "shoulder pitch 45, yaw and roll zero");
            Both(list, "pitch", "shoulder-pitch-90", 90f, 0f, 0f, 45f, 0f, 0f, 0f,
                 "shoulder pitch 90 - the arm points straight up");
            Both(list, "pitch", "shoulder-pitch-m45", -45f, 0f, 0f, 45f, 0f, 0f, 0f,
                 "shoulder pitch -45");
            Both(list, "pitch", "shoulder-pitch-m90", -90f, 0f, 0f, 45f, 0f, 0f, 0f,
                 "shoulder pitch -90 - the arm points straight down");

            Both(list, "yaw", "shoulder-yaw-30", 0f, 30f, 0f, 45f, 0f, 0f, 0f,
                 "shoulder yaw 30");
            Both(list, "yaw", "shoulder-yaw-m30", 0f, -30f, 0f, 45f, 0f, 0f, 0f,
                 "shoulder yaw -30");
            Both(list, "yaw", "shoulder-yaw-m60", 0f, -60f, 0f, 45f, 0f, 0f, 0f,
                 "shoulder yaw -60, the mirror of the shipped +60 pose");
            Both(list, "yaw", "yaw-pole-89", 0f, 89f, 0f, 45f, 0f, 0f, 0f,
                 "shoulder yaw at the pole: pitch and roll must hold, never NaN");
            Both(list, "yaw", "yaw-pole-m89", 0f, -89f, 0f, 45f, 0f, 0f, 0f,
                 "shoulder yaw at the negative pole");
            Both(list, "yaw", "yaw-band-85", 0f, 85f, 0f, 45f, 0f, 0f, 0f,
                 "inside the 80..88 yaw band: the roll zero must not move");

            Both(list, "roll", "shoulder-roll-30", 0f, 0f, 30f, 45f, 0f, 0f, 0f,
                 "shoulder roll 30");
            Both(list, "roll", "shoulder-roll-60", 0f, 0f, 60f, 45f, 0f, 0f, 0f,
                 "shoulder roll 60");
            Both(list, "roll", "shoulder-roll-90", 0f, 0f, 90f, 45f, 0f, 0f, 0f,
                 "shoulder roll 90 with the elbow bent");
            Both(list, "roll", "shoulder-roll-m30", 0f, 0f, -30f, 45f, 0f, 0f, 0f,
                 "shoulder roll -30");
            Both(list, "roll", "shoulder-roll-m60", 0f, 0f, -60f, 45f, 0f, 0f, 0f,
                 "shoulder roll -60");
            Both(list, "roll", "shoulder-roll-m90", 0f, 0f, -90f, 45f, 0f, 0f, 0f,
                 "shoulder roll -90 with the elbow bent");
            Both(list, "roll", "roll-180", 30f, 20f, 180f, 45f, 0f, 0f, 0f,
                 "half a turn of roll: the n_earest branch, no jump");
            Pair(list, "roll", "shoulder-roll-limit",
                 Angles(0f, 0f, 90f, 70f, 0f, 0f, 0f),
                 Angles(0f, 0f, -90f, 70f, 0f, 0f, 0f),
                 "roll at +-90 with the elbow bent, asymmetric by sign");

            Both(list, "elbow", "elbow-forward-0", 0f, 0f, 0f, 0f, 0f, 0f, 0f,
                 "elbow straight: the roll gate, the arm is at the parallel gate");
            Both(list, "elbow", "elbow-bend-135", 0f, 0f, 0f, 135f, 0f, 0f, 0f,
                 "elbow folded to 135");
            Both(list, "elbow", "elbow-near-straight", 0f, 0f, 0f, 175f, 0f, 0f, 0f,
                 "5 degrees from the elbow singularity");
            Both(list, "elbow", "folded-160", 30f, 20f, 60f, 160f, 0f, 0f, 0f,
                 "fold-back branch: the n x f sign flip");
            Both(list, "elbow", "bend-gate-25", 30f, 20f, 60f, 25f, 0f, 0f, 0f,
                 "just inside the roll hold: the solved roll is a hold");
            Both(list, "elbow", "bend-gate-12", 30f, 20f, 60f, 12f, 0f, 0f, 0f,
                 "inside the roll hold: the arm is nearly straight");

            Every(list, "elbow-roll", "elbow-roll-45", 0f, 0f, 0f, 70f, 45f, 0f, 0f,
                  "elbow roll 45 with a straight wrist");
            Every(list, "elbow-roll", "elbow-roll-150", 0f, 0f, 0f, 70f, 150f, 0f, 0f,
                  "elbow roll at its branch limit");
            Every(list, "elbow-roll", "elbow-roll-m45", 0f, 0f, 0f, 70f, -45f, 0f, 0f,
                  "elbow roll -45");
            Every(list, "elbow-roll", "elbow-roll-m150", 0f, 0f, 0f, 70f, -150f, 0f, 0f,
                  "elbow roll at the negative branch limit");
            Pair(list, "elbow-roll", "elbow-roll-bent-wrist",
                 Angles(0f, 0f, 0f, 70f, 60f, 45f, 60f),
                 Angles(0f, 0f, 0f, 70f, -60f, -45f, -60f),
                 "the case the plane-free residual exists for: hand off the forearm");

            Every(list, "wrist", "wrist-pitch-45", 0f, 0f, 0f, 70f, 0f, 45f, 0f,
                  "wrist pitch 45");
            Every(list, "wrist", "wrist-pitch-m45", 0f, 0f, 0f, 70f, 0f, -45f, 0f,
                  "wrist pitch -45");
            Every(list, "wrist", "wrist-gimbal-88", 30f, 40f, 20f, 70f, 0f, 88f, 0f,
                  "wrist pitch at the blend edge, 80..88 band");
            Every(list, "wrist", "wrist-yaw-45", 0f, 0f, 0f, 70f, 0f, 0f, 45f,
                  "wrist yaw 45");
            Every(list, "wrist", "wrist-yaw-m45", 0f, 0f, 0f, 70f, 0f, 0f, -45f,
                  "wrist yaw -45");
            Pair(list, "wrist", "wrist-yaw-limit",
                 Angles(0f, 0f, 0f, 70f, 0f, 0f, 85f),
                 Angles(0f, 0f, 0f, 70f, 0f, 0f, -85f),
                 "wrist yaw near its bound, and asymmetric");
            Every(list, "wrist", "wrist-pitch-blend", 0f, 0f, 0f, 70f, 0f, 84f, 0f,
                  "inside the 80..88 wrist band: a banded row by design");
            Pair(list, "wrist", "deep-wrist-bend",
                 Angles(30f, 40f, 20f, 60f, 120f, 60f, 120f),
                 Angles(-30f, -40f, -20f, 60f, -120f, -60f, -120f),
                 "all three wrist and roll channels non-zero at once");

            // --- the corners the coarse grid would otherwise miss ---
            Both(list, "corner", "corner-up-in", 45f, -45f, 0f, 45f, 0f, 0f, 0f,
                 "pitch up, yaw inward");
            Both(list, "corner", "corner-down-out", -45f, 45f, 0f, 45f, 0f, 0f, 0f,
                 "pitch down, yaw outward");
            Both(list, "corner", "corner-down-in", -45f, -45f, 0f, 45f, 0f, 0f, 0f,
                 "pitch down, yaw inward");
            Pair(list, "corner", "asymmetric-pole",
                 Angles(0f, 85f, 0f, 45f, 0f, 0f, 0f),
                 Angles(0f, 0f, 0f, 45f, 0f, 0f, 0f),
                 "one channel holds at the pole while the other arm solves cleanly");

            // --- the neck, driven through the pose instead of the wall clock ---
            Neck(list, "neck", "neck-yaw-40", 40f, 0f, 0f,
                 "neck yaw 40 with both arms forward");
            Neck(list, "neck", "neck-yaw-m40", -40f, 0f, 0f,
                 "neck yaw -40");
            Neck(list, "neck", "neck-nod-25", 0f, 25f, 0f,
                 "neck pitch 25, looking up");
            Neck(list, "neck", "neck-tilt-20", 0f, 0f, 20f,
                 "neck roll 20, a head tilt");
            Neck(list, "neck", "neck-combined", 25f, 15f, -15f,
                 "yaw, nod and tilt at once");
            Neck(list, "neck", "neck-yaw-60", 60f, 0f, 0f,
                 "outside the face trust cone: the bone owns the yaw");

            // --- a body no angle set can build: the palm gate ---
            KinematicsPose cupped = new KinematicsPose();
            cupped.Name = "palm-cupped";
            cupped.Group = "guard";
            cupped.InverseOnly = true;
            cupped.Note = "thumb folded onto the hand - the palm gate must trip";
            Array.Copy(Angles(0f, 0f, 0f, 45f, 0f, 45f, 45f), cupped.Left, 7);
            Array.Copy(Angles(0f, 0f, 0f, 45f, 0f, -45f, -45f), cupped.Right, 7);
            list.Add(cupped);

            return list.ToArray();
        }

        private static void Fill(float[] into, float p, float y, float r, float ep,
                                 float er, float wp, float wy)
        {
            into[0] = p;
            into[1] = y;
            into[2] = r;
            into[3] = ep;
            into[4] = er;
            into[5] = wp;
            into[6] = wy;
        }

        private static KinematicsPose Make(string group, string name, string note)
        {
            KinematicsPose pose = new KinematicsPose();
            pose.Name = name;
            pose.Group = group;
            pose.Note = note;
            return pose;
        }

        /// <summary>Both arms on the same angles.</summary>
        private static void Both(List<KinematicsPose> list, string group, string name,
                                 float p, float y, float r, float ep,
                                 float er, float wp, float wy, string note)
        {
            KinematicsPose pose = Make(group, name, note);
            Fill(pose.Left, p, y, r, ep, er, wp, wy);
            Array.Copy(pose.Left, pose.Right, KinematicsPose.AngleCount);
            list.Add(pose);
        }

        /// <summary>Left and right deliberately different.</summary>
        private static void Pair(List<KinematicsPose> list, string group, string name,
                                 float[] left, float[] right, string note)
        {
            KinematicsPose pose = Make(group, name, note);
            Array.Copy(left, pose.Left, KinematicsPose.AngleCount);
            Array.Copy(right, pose.Right, KinematicsPose.AngleCount);
            list.Add(pose);
        }

        /// <summary>Both arms, with the wrist channels mirrored (roll and yaw flip).</summary>
        private static void Every(List<KinematicsPose> list, string group, string name,
                                  float p, float y, float r, float ep,
                                  float er, float wp, float wy, string note)
        {
            KinematicsPose pose = Make(group, name, note);
            Fill(pose.Left, p, y, r, ep, er, wp, wy);
            Fill(pose.Right, p, y, r, ep, -er, -wp, -wy);
            list.Add(pose);
        }

        /// <summary>Both arms forward, with a neck triple.</summary>
        private static void Neck(List<KinematicsPose> list, string group, string name,
                                 float yaw, float pitch, float roll, string note)
        {
            KinematicsPose pose = Make(group, name, note);
            Fill(pose.Left, 0f, 0f, 0f, 45f, 0f, 0f, 0f);
            Array.Copy(pose.Left, pose.Right, KinematicsPose.AngleCount);
            pose.Neck[0] = yaw;
            pose.Neck[1] = pitch;
            pose.Neck[2] = roll;
            list.Add(pose);
        }

        /// <summary>One line per pose, for the terminal list and a report header.</summary>
        public static string Describe(KinematicsPose pose)
        {
            if (pose == null)
                return "(none)";
            return string.Format(CultureInfo.InvariantCulture,
                "{0,-24} L {1:0.#},{2:0.#},{3:0.#},{4:0.#},{5:0.#},{6:0.#},{7:0.#}",
                pose.Name, pose.Left[0], pose.Left[1], pose.Left[2], pose.Left[3],
                pose.Left[4], pose.Left[5], pose.Left[6]);
        }
    }
}
