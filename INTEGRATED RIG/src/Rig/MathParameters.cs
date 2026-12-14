using System;
using System.Collections.Generic;
using System.IO;
using System.Xml.Serialization;

namespace robotics_control
{
    /// <summary>
    /// One editable solver parameter: its identity, UI presentation, default and
    /// safe range. The solver reads current values through MathParameters.Get or
    /// the named properties; the Advanced tab edits them through this table.
    /// </summary>
    public sealed class MathParameterDefinition
    {
        public string Key;
        public string Group;
        public string Label;
        public string Unit;
        public float DefaultValue;
        public float Min;
        public float Max;
        public int Decimals;
        public string Note;

        public MathParameterDefinition(string key, string group, string label,
                                       string unit, float defaultValue,
                                       float min, float max, int decimals,
                                       string note)
        {
            Key = key;
            Group = group;
            Label = label;
            Unit = unit;
            DefaultValue = defaultValue;
            Min = min;
            Max = max;
            Decimals = decimals;
            Note = note;
        }

        public string Format(float value)
        {
            if (Decimals <= 0)
                return value.ToString("0", System.Globalization.CultureInfo.InvariantCulture);
            if (value != 0f && Math.Abs(value) < 0.001f)
                return value.ToString("G6", System.Globalization.CultureInfo.InvariantCulture);
            string format = "0." + new string('0', Decimals);
            return value.ToString(format, System.Globalization.CultureInfo.InvariantCulture);
        }
    }

    public static class MathParameterKeys
    {
        public const string ShoulderYawLimit = "shoulder.yawLimit";
        public const string ShoulderYawBlendStart = "shoulder.yawBlendStart";
        public const string ShoulderRollLow = "shoulder.rollLow";
        public const string ShoulderRollHigh = "shoulder.rollHigh";
        public const string ShoulderRollHardHoldSin = "shoulder.rollHardHoldSin";
        public const string ShoulderRollHoldWeight = "shoulder.rollHoldWeight";
        public const string WristPitchLimit = "wrist.pitchLimit";
        public const string WristBlendStart = "wrist.blendStart";
        public const string WristThumbGate = "wrist.thumbGate";
        public const string SaturationParallelTolerance = "saturation.parallelTolerance";
        public const string NormalizeEpsilonSquared = "math.normalizeEpsilonSquared";
        public const string SignedAngleEpsilonSquared = "math.signedAngleEpsilonSquared";
        public const string BoneMin = "arm.boneMin";
        public const string BoneMax = "arm.boneMax";
        public const string DefaultUpperArm = "arm.defaultUpper";
        public const string DefaultForearm = "arm.defaultForearm";
        public const string DefaultHand = "arm.defaultHand";
        public const string JointLimit = "solver.jointLimit";
        public const string CalibrationMaxDrop = "calibration.maxDrop";

        // Neck: the differential map of the two-stage mechanism. The defaults are
        // the mechanism's own spec sheet, so a wrong sign is a value edit and not
        // a rebuild.
        public const string NeckYawGain = "neck.yawGain";
        public const string NeckPitchGain = "neck.pitchGain";
        public const string NeckRollGain = "neck.rollGain";
        public const string NeckYawLimit = "neck.yawLimit";
        public const string NeckLowerPitchLimit = "neck.lowerPitchLimit";
        public const string NeckUpperPitchLimit = "neck.upperPitchLimit";
        public const string NeckLowerRollLimit = "neck.lowerRollLimit";
        public const string NeckUpperRollLimit = "neck.upperRollLimit";
        public const string NeckYawDirection = "neck.yawDirection";
        public const string NeckPitchDirection = "neck.pitchDirection";
        public const string NeckRollDirection = "neck.rollDirection";
        public const string NeckHeadYawRange = "neck.headYawRange";
        public const string NeckHeadPitchRange = "neck.headPitchRange";
        public const string NeckHeadRollRange = "neck.headRollRange";
        public const string NeckFilterAlphaMin = "neck.filterAlphaMin";
        public const string NeckFilterAlphaMax = "neck.filterAlphaMax";
        public const string NeckFilterFast = "neck.filterFast";
        public const string NeckDeadband = "neck.deadband";
        public const string NeckMaxJump = "neck.maxJump";
        public const string NeckBadFrameLimit = "neck.badFrameLimit";
        public const string NeckPitchTrust = "neck.pitchTrust";
        public const string NeckLowerPitchShare = "neck.lowerPitchShare";
        public const string NeckLowerRollShare = "neck.lowerRollShare";
        public const string LeftWristFlexMin = "leftWrist.flexMinIn";
        public const string LeftWristFlexMax = "leftWrist.flexMaxIn";
        public const string LeftWristDevMin = "leftWrist.devMinIn";
        public const string LeftWristDevMax = "leftWrist.devMaxIn";

        // Servo safety: the park profile and the link watchdog. These reach the
        // Arduino in the <S> frame; they are not solver values.
        public const string ServoParkMinSpeed = "servo.parkMinSpeed";
        public const string ServoParkAccelScale = "servo.parkAccelScale";
        public const string ServoLinkTimeout = "servo.linkTimeout";
    }

    /// <summary>
    /// Persisted solver tunables. Defaults are the values the shipped solver used
    /// before this table existed, so a first run with no file behaves exactly as
    /// before. The Advanced tab edits the table; every valid edit is saved.
    /// </summary>
    public static class MathParameters
    {
        public const string ConfigFileName = "math-parameters.xml";
        public const int ConfigVersion = 1;

        public static event EventHandler Changed;

        private static readonly MathParameterDefinition[] DefinitionList =
            new MathParameterDefinition[]
        {
            new MathParameterDefinition(MathParameterKeys.ShoulderYawLimit, "Shoulder",
                "Yaw limit", "deg", 88f, 1f, 89.9f, 1,
                "Hard bound on shoulder yaw; stays clear of the 90 degree pole."),
            new MathParameterDefinition(MathParameterKeys.ShoulderYawBlendStart, "Shoulder",
                "Yaw blend start", "deg", 80f, 0f, 89f, 1,
                "Pitch starts easing onto its held value at this yaw."),
            new MathParameterDefinition(MathParameterKeys.ShoulderRollLow, "Shoulder",
                "Roll band low", "deg", 10f, 0f, 60f, 1,
                "Elbow bend where the shoulder-roll weight reaches 0: the roll holds its reference."),
            new MathParameterDefinition(MathParameterKeys.ShoulderRollHigh, "Shoulder",
                "Roll band high", "deg", 30f, 1f, 90f, 1,
                "Elbow bend where the shoulder-roll weight reaches 1: the measured roll is trusted."),
            new MathParameterDefinition(MathParameterKeys.ShoulderRollHardHoldSin, "Shoulder",
                "Roll hard-hold sine", "sin", 1e-6f, 0f, 1f, 9,
                "Degenerate plane sine: parallel releases to zero, folded holds."),
            new MathParameterDefinition(MathParameterKeys.ShoulderRollHoldWeight, "Shoulder",
                "Roll hold weight", "weight", 0.001f, 0f, 1f, 6,
                "Weight at or below which a folded shoulder roll is held."),
            new MathParameterDefinition(MathParameterKeys.WristPitchLimit, "Wrist",
                "Pitch limit", "deg", 88f, 1f, 89.9f, 1,
                "Wrist pitch and elbow-roll band limit."),
            new MathParameterDefinition(MathParameterKeys.WristBlendStart, "Wrist",
                "Blend start", "deg", 80f, 0f, 89f, 1,
                "Wrist and elbow-roll easing starts at this pitch."),
            new MathParameterDefinition(MathParameterKeys.WristThumbGate, "Wrist",
                "Palm gate", "m", 0.015f, 0.001f, 0.2f, 4,
                "Minimum thumb component across the hand axis."),
            new MathParameterDefinition(MathParameterKeys.SaturationParallelTolerance, "Saturation",
                "Parallel tolerance", "deg", 1f, 0.01f, 10f, 2,
                "Source and target vectors count as parallel within this angle."),
            new MathParameterDefinition(MathParameterKeys.NormalizeEpsilonSquared, "Math guards",
                "Normalize epsilon squared", "len2", 1e-10f, 1e-15f, 1e-3f, 12,
                "SafeNormalize degenerate threshold, squared vector length."),
            new MathParameterDefinition(MathParameterKeys.SignedAngleEpsilonSquared, "Math guards",
                "Signed-angle epsilon squared", "len2", 1e-10f, 1e-15f, 1e-3f, 12,
                "Signed-angle projection degenerate threshold."),
            new MathParameterDefinition(MathParameterKeys.BoneMin, "Arm",
                "Bone minimum", "m", 0.05f, 0.01f, 1f, 4,
                "Lowest accepted bone length."),
            new MathParameterDefinition(MathParameterKeys.BoneMax, "Arm",
                "Bone maximum", "m", 0.70f, 0.02f, 3f, 4,
                "Highest accepted bone length."),
            new MathParameterDefinition(MathParameterKeys.DefaultUpperArm, "Arm",
                "Default upper arm", "m", 0.28f, 0.01f, 1f, 4,
                "Fallback upper-arm length."),
            new MathParameterDefinition(MathParameterKeys.DefaultForearm, "Arm",
                "Default forearm", "m", 0.26f, 0.01f, 1f, 4,
                "Fallback forearm length."),
            new MathParameterDefinition(MathParameterKeys.DefaultHand, "Arm",
                "Default hand", "m", 0.09f, 0.01f, 1f, 4,
                "Fallback hand length."),
            new MathParameterDefinition(MathParameterKeys.JointLimit, "Solver",
                "Joint branch limit", "deg", 720f, 180f, 720f, 0,
                "Clamp on accumulated joint branch; never a normal pose limit."),
            new MathParameterDefinition(MathParameterKeys.CalibrationMaxDrop, "Calibration",
                "Max T-pose drop", "deg", 32f, 0f, 89f, 0,
                "Maximum arm droop accepted by the arms-forward calibration gate."),

            // Neck. Every default below is the mechanism's spec sheet, so a fresh
            // install moves the neck exactly as the reference build did.
            new MathParameterDefinition(MathParameterKeys.NeckYawGain, "Neck",
                "Yaw gain", "servo/deg", 1.7778f, 0.1f, 10f, 4,
                "Servo degrees per head degree: 80 travel over 45 of head yaw."),
            new MathParameterDefinition(MathParameterKeys.NeckPitchGain, "Neck",
                "Pitch gain", "servo/deg", 2.3333f, 0.1f, 10f, 4,
                "Servo degrees per head degree: 70 travel over 30 of head pitch."),
            new MathParameterDefinition(MathParameterKeys.NeckRollGain, "Neck",
                "Roll gain", "servo/deg", 1.8333f, 0.1f, 10f, 4,
                "Servo degrees per head degree: 55 travel over 30 of head roll."),
            new MathParameterDefinition(MathParameterKeys.NeckYawLimit, "Neck",
                "Yaw limit", "deg", 80f, 1f, 90f, 1,
                "Stage limit on the yaw servo, in servo degrees from centre."),
            new MathParameterDefinition(MathParameterKeys.NeckLowerPitchLimit, "Neck",
                "Lower pitch limit", "deg", 21f, 1f, 90f, 1,
                "Lower stage pitch limit; a longer request overflows to the upper stage."),
            new MathParameterDefinition(MathParameterKeys.NeckUpperPitchLimit, "Neck",
                "Upper pitch limit", "deg", 49f, 1f, 90f, 1,
                "Upper stage pitch limit; a longer request overflows to the lower stage."),
            new MathParameterDefinition(MathParameterKeys.NeckLowerRollLimit, "Neck",
                "Lower roll limit", "deg", 33f, 1f, 90f, 1,
                "Lower stage roll limit; a longer request overflows to the upper stage."),
            new MathParameterDefinition(MathParameterKeys.NeckUpperRollLimit, "Neck",
                "Upper roll limit", "deg", 22f, 1f, 90f, 1,
                "Upper stage roll limit; a longer request overflows to the lower stage."),
            new MathParameterDefinition(MathParameterKeys.NeckYawDirection, "Neck",
                "Yaw direction", "sign", -1f, -1f, 1f, 0,
                "Sign of the yaw command after testing; -1 or 1."),
            new MathParameterDefinition(MathParameterKeys.NeckPitchDirection, "Neck",
                "Pitch direction", "sign", -1f, -1f, 1f, 0,
                "Sign of the pitch offset after testing; -1 or 1."),
            new MathParameterDefinition(MathParameterKeys.NeckRollDirection, "Neck",
                "Roll direction", "sign", -1f, -1f, 1f, 0,
                "Sign of the roll offset after testing; -1 or 1."),
            new MathParameterDefinition(MathParameterKeys.NeckHeadYawRange, "Neck",
                "Head yaw range", "deg", 45f, 1f, 90f, 1,
                "Head yaw the map accepts before it clamps; must match the mechanism."),
            new MathParameterDefinition(MathParameterKeys.NeckHeadPitchRange, "Neck",
                "Head pitch range", "deg", 30f, 1f, 90f, 1,
                "Head pitch the map accepts before it clamps."),
            new MathParameterDefinition(MathParameterKeys.NeckHeadRollRange, "Neck",
                "Head roll range", "deg", 30f, 1f, 90f, 1,
                "Head roll the map accepts before it clamps."),
            new MathParameterDefinition(MathParameterKeys.NeckFilterAlphaMin, "Neck",
                "Filter alpha still", "weight", 0.06f, 0.001f, 1f, 4,
                "Adaptive filter weight when the head is still."),
            new MathParameterDefinition(MathParameterKeys.NeckFilterAlphaMax, "Neck",
                "Filter alpha fast", "weight", 0.50f, 0.001f, 1f, 4,
                "Adaptive filter weight at the fast-motion threshold."),
            new MathParameterDefinition(MathParameterKeys.NeckFilterFast, "Neck",
                "Filter fast delta", "deg", 10f, 1f, 90f, 1,
                "Angle change that counts as fast motion for the filter."),
            new MathParameterDefinition(MathParameterKeys.NeckDeadband, "Neck",
                "Filter deadband", "deg", 0.7f, 0f, 10f, 2,
                "Change smaller than this is ignored, so a still head cannot buzz."),
            new MathParameterDefinition(MathParameterKeys.NeckMaxJump, "Neck",
                "Max jump", "deg", 15f, 1f, 90f, 1,
                "Frame-to-frame change treated as a lost-and-reacquired face."),
            new MathParameterDefinition(MathParameterKeys.NeckBadFrameLimit, "Neck",
                "Bad frames", "frames", 10f, 0f, 60f, 0,
                "Consecutive rejected frames before the jump is believed."),
            new MathParameterDefinition(MathParameterKeys.NeckPitchTrust, "Neck",
                "Pitch trust", "deg", 35f, 5f, 89f, 1,
                "Beyond this pitch the yaw and roll hold; the pitch is clamped here."),
            new MathParameterDefinition(MathParameterKeys.NeckLowerPitchShare, "Neck",
                "Lower pitch share", "weight", 0.30f, 0f, 1f, 2,
                "Share of the pitch the lower stage takes before overflow moves to the upper."),
            new MathParameterDefinition(MathParameterKeys.NeckLowerRollShare, "Neck",
                "Lower roll share", "weight", 0.60f, 0f, 1f, 2,
                "Share of the roll the lower stage takes before overflow moves to the upper."),

            // Left wrist travel gain. The handed-in left wrist project maps its
            // calibrated neutral-relative range onto the servo travel with an
            // asymmetric centre map; these four values are the gain. Narrower
            // ranges give more servo movement for the same hand movement.
            new MathParameterDefinition(MathParameterKeys.LeftWristFlexMin, "Left wrist",
                "Flex min in", "deg", -35f, -90f, 0f, 0,
                "Left wrist extension extreme in hand degrees; maps to Servo min."),
            new MathParameterDefinition(MathParameterKeys.LeftWristFlexMax, "Left wrist",
                "Flex max in", "deg", 55f, 0f, 90f, 0,
                "Left wrist flexion extreme in hand degrees; maps to Servo max."),
            new MathParameterDefinition(MathParameterKeys.LeftWristDevMin, "Left wrist",
                "Deviation min in", "deg", -40f, -45f, 0f, 0,
                "Left wrist ulnar extreme in hand degrees; maps to Servo min."),
            new MathParameterDefinition(MathParameterKeys.LeftWristDevMax, "Left wrist",
                "Deviation max in", "deg", 28f, 0f, 45f, 0,
                "Left wrist radial extreme in hand degrees; maps to Servo max."),

            // The servo safety group is the only part of this table that leaves
            // the PC: the three values are pushed to the Arduino in <S>. The park
            // floor exists because a channel configured at speed 0 must still
            // reach its neutral pose on an E-STOP.
            new MathParameterDefinition(MathParameterKeys.ServoParkMinSpeed,
                "Servo safety", "Park min speed", "unit/sec", 30f, 0f, 400f, 0,
                "Floor on the speed of an E-STOP or launch park, so speed 0 cannot strand the arm."),
            new MathParameterDefinition(MathParameterKeys.ServoParkAccelScale,
                "Servo safety", "Park accel scale", "%", 100f, 10f, 200f, 0,
                "Share of the channel acceleration a park may use; 100 matches normal motion."),
            new MathParameterDefinition(MathParameterKeys.ServoLinkTimeout,
                "Servo safety", "Link timeout", "ms", 1000f, 200f, 5000f, 0,
                "Silence after which the Arduino parks the last active mask.")
        };

        private static readonly Dictionary<string, MathParameterDefinition> ByKey =
            BuildIndex();
        private static readonly Dictionary<string, float> Defaults = BuildDefaults();
        private static readonly Dictionary<string, float> Values = new Dictionary<string, float>();

        static MathParameters()
        {
            ResetToDefaults(false);
        }

        public static MathParameterDefinition[] Definitions
        {
            get { return (MathParameterDefinition[])DefinitionList.Clone(); }
        }

        /// <summary>Saved solver tunables, in this build's settings file.</summary>
        public static string ConfigFilePath
        {
            get { return AppStore.FilePath; }
        }

        public static MathParameterDefinition Find(string key)
        {
            MathParameterDefinition definition;
            return key != null && ByKey.TryGetValue(key, out definition) ? definition : null;
        }

        public static float Get(string key)
        {
            float value;
            return key != null && Values.TryGetValue(key, out value) ? value : 0f;
        }

        public static float DefaultOf(string key)
        {
            float value;
            return key != null && Defaults.TryGetValue(key, out value) ? value : 0f;
        }

        public static bool TrySet(string key, float value, out string message)
        {
            MathParameterDefinition definition = Find(key);
            if (definition == null)
            {
                message = "Unknown parameter.";
                return false;
            }
            if (float.IsNaN(value) || float.IsInfinity(value))
            {
                message = "Value must be finite.";
                return false;
            }

            float previous;
            Values.TryGetValue(key, out previous);
            float clamped = Clamp(value, definition.Min, definition.Max);
            Values[key] = clamped;

            string validation;
            if (!Validate(out validation))
            {
                Values[key] = previous;
                message = validation;
                return false;
            }

            message = Math.Abs(clamped - value) > 1e-9f
                ? "Clamped to " + definition.Format(clamped) + " " + definition.Unit + "."
                : "Saved.";
            RaiseChanged();
            return true;
        }

        public static void ResetToDefaults()
        {
            ResetToDefaults(true);
        }

        private static void ResetToDefaults(bool raise)
        {
            foreach (MathParameterDefinition definition in DefinitionList)
                Values[definition.Key] = definition.DefaultValue;
            if (raise)
                RaiseChanged();
        }

        public static bool Validate(out string message)
        {
            float yawLimit = Get(MathParameterKeys.ShoulderYawLimit);
            float yawStart = Get(MathParameterKeys.ShoulderYawBlendStart);
            if (yawStart >= yawLimit)
            {
                message = "Yaw blend start must be below the yaw limit.";
                return false;
            }

            float wristLimit = Get(MathParameterKeys.WristPitchLimit);
            float wristStart = Get(MathParameterKeys.WristBlendStart);
            if (wristStart >= wristLimit)
            {
                message = "Wrist blend start must be below the wrist pitch limit.";
                return false;
            }

            float rollLow = Get(MathParameterKeys.ShoulderRollLow);
            float rollHigh = Get(MathParameterKeys.ShoulderRollHigh);
            if (rollLow >= rollHigh)
            {
                message = "Roll band low must be below roll band high.";
                return false;
            }

            float boneMin = Get(MathParameterKeys.BoneMin);
            float boneMax = Get(MathParameterKeys.BoneMax);
            if (boneMin >= boneMax)
            {
                message = "Bone minimum must be below bone maximum.";
                return false;
            }

            float neckAlphaMin = Get(MathParameterKeys.NeckFilterAlphaMin);
            float neckAlphaMax = Get(MathParameterKeys.NeckFilterAlphaMax);
            if (neckAlphaMin > neckAlphaMax)
            {
                message = "Neck filter alpha still must not exceed alpha fast.";
                return false;
            }

            message = "Valid.";
            return true;
        }

        public static bool LoadFromDisk(out string message)
        {
            try
            {
                string path = ConfigFilePath;
                if (!File.Exists(path))
                {
                    ResetToDefaults(false);
                    message = "No parameter file; defaults loaded.";
                    return false;
                }

                MathParameterFile file =
                    AppStore.ReadSection<MathParameterFile>("math", ConfigFileName);
                if (file == null)
                {
                    ResetToDefaults(false);
                    message = "No parameters saved yet; defaults loaded.";
                    return false;
                }

                ResetToDefaults(false);
                if (file != null && file.Parameters != null)
                {
                    foreach (MathParameterRecord record in file.Parameters)
                    {
                        if (record == null)
                            continue;
                        MathParameterDefinition definition = Find(record.Key);
                        if (definition == null || float.IsNaN(record.Value) ||
                            float.IsInfinity(record.Value))
                            continue;
                        Values[definition.Key] = Clamp(record.Value, definition.Min, definition.Max);
                    }
                }

                string validation;
                if (!Validate(out validation))
                {
                    ResetToDefaults(false);
                    message = "Parameter file rejected: " + validation + " Defaults loaded.";
                    return false;
                }

                message = "Parameters loaded.";
                RaiseChanged();
                return true;
            }
            catch (Exception ex)
            {
                ResetToDefaults(false);
                message = "Parameter load failed: " + ex.Message + " Defaults loaded.";
                return false;
            }
        }

        public static bool SaveToDisk(out string message)
        {
            try
            {
                MathParameterRecord[] records =
                    new MathParameterRecord[DefinitionList.Length];
                for (int i = 0; i < DefinitionList.Length; i++)
                {
                    MathParameterDefinition definition = DefinitionList[i];
                    records[i] = new MathParameterRecord
                    {
                        Key = definition.Key,
                        Value = Get(definition.Key)
                    };
                }

                MathParameterFile file = new MathParameterFile
                {
                    Version = ConfigVersion,
                    SavedAt = DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss"),
                    Parameters = records
                };

                AppStore.WriteSection("math", file);

                message = "Parameters saved.";
                return true;
            }
            catch (Exception ex)
            {
                message = "Parameter save failed: " + ex.Message;
                return false;
            }
        }

        private static Dictionary<string, MathParameterDefinition> BuildIndex()
        {
            Dictionary<string, MathParameterDefinition> index =
                new Dictionary<string, MathParameterDefinition>(StringComparer.Ordinal);
            foreach (MathParameterDefinition definition in DefinitionList)
                index[definition.Key] = definition;
            return index;
        }

        private static Dictionary<string, float> BuildDefaults()
        {
            Dictionary<string, float> defaults =
                new Dictionary<string, float>(StringComparer.Ordinal);
            foreach (MathParameterDefinition definition in DefinitionList)
                defaults[definition.Key] = definition.DefaultValue;
            return defaults;
        }

        private static void RaiseChanged()
        {
            EventHandler handler = Changed;
            if (handler != null)
                handler(null, EventArgs.Empty);
        }

        private static float Clamp(float value, float min, float max)
        {
            if (value < min)
                return min;
            if (value > max)
                return max;
            return value;
        }

        // Hot-path accessors. The equations stay in the part modules; only the
        // tunable values come from this table.
        /// <summary>Servo safety values, sent to the Arduino in the <S> frame.</summary>
        public static float ServoParkMinSpeed { get { return Get(MathParameterKeys.ServoParkMinSpeed); } }
        public static float ServoParkAccelScale { get { return Get(MathParameterKeys.ServoParkAccelScale); } }
        public static float ServoLinkTimeout { get { return Get(MathParameterKeys.ServoLinkTimeout); } }

        public static float ShoulderYawLimitDeg { get { return Get(MathParameterKeys.ShoulderYawLimit); } }
        public static float ShoulderYawBlendStartDeg { get { return Get(MathParameterKeys.ShoulderYawBlendStart); } }
        public static float ShoulderRollLowDeg { get { return Get(MathParameterKeys.ShoulderRollLow); } }
        public static float ShoulderRollHighDeg { get { return Get(MathParameterKeys.ShoulderRollHigh); } }
        public static float ShoulderRollHardHoldSin { get { return Get(MathParameterKeys.ShoulderRollHardHoldSin); } }
        public static float ShoulderRollHoldWeight { get { return Get(MathParameterKeys.ShoulderRollHoldWeight); } }
        public static float WristPitchLimitDeg { get { return Get(MathParameterKeys.WristPitchLimit); } }
        public static float WristBlendStartDeg { get { return Get(MathParameterKeys.WristBlendStart); } }
        public static float ThumbPalmGateMetres { get { return Get(MathParameterKeys.WristThumbGate); } }
        public static float SaturationParallelToleranceDeg { get { return Get(MathParameterKeys.SaturationParallelTolerance); } }
        public static float NormalizeEpsilonSquared { get { return Get(MathParameterKeys.NormalizeEpsilonSquared); } }
        public static float SignedAngleEpsilonSquared { get { return Get(MathParameterKeys.SignedAngleEpsilonSquared); } }
        public static float BoneMinMetres { get { return Get(MathParameterKeys.BoneMin); } }
        public static float BoneMaxMetres { get { return Get(MathParameterKeys.BoneMax); } }
        public static float DefaultUpperArmMetres { get { return Get(MathParameterKeys.DefaultUpperArm); } }
        public static float DefaultForearmMetres { get { return Get(MathParameterKeys.DefaultForearm); } }
        public static float DefaultHandMetres { get { return Get(MathParameterKeys.DefaultHand); } }
        public static float JointLimitDeg { get { return Get(MathParameterKeys.JointLimit); } }
        public static float CalibrationMaxDropDeg { get { return Get(MathParameterKeys.CalibrationMaxDrop); } }

        // Neck map.
        public static float NeckYawGainValue { get { return Get(MathParameterKeys.NeckYawGain); } }
        public static float NeckPitchGainValue { get { return Get(MathParameterKeys.NeckPitchGain); } }
        public static float NeckRollGainValue { get { return Get(MathParameterKeys.NeckRollGain); } }
        public static float NeckYawLimitDeg { get { return Get(MathParameterKeys.NeckYawLimit); } }
        public static float NeckLowerPitchLimitDeg { get { return Get(MathParameterKeys.NeckLowerPitchLimit); } }
        public static float NeckUpperPitchLimitDeg { get { return Get(MathParameterKeys.NeckUpperPitchLimit); } }
        public static float NeckLowerRollLimitDeg { get { return Get(MathParameterKeys.NeckLowerRollLimit); } }
        public static float NeckUpperRollLimitDeg { get { return Get(MathParameterKeys.NeckUpperRollLimit); } }
        public static float NeckYawDirectionSign { get { return Get(MathParameterKeys.NeckYawDirection); } }
        public static float NeckPitchDirectionSign { get { return Get(MathParameterKeys.NeckPitchDirection); } }
        public static float NeckRollDirectionSign { get { return Get(MathParameterKeys.NeckRollDirection); } }
        public static float NeckHeadYawRangeDeg { get { return Get(MathParameterKeys.NeckHeadYawRange); } }
        public static float NeckHeadPitchRangeDeg { get { return Get(MathParameterKeys.NeckHeadPitchRange); } }
        public static float NeckHeadRollRangeDeg { get { return Get(MathParameterKeys.NeckHeadRollRange); } }
        public static float NeckFilterAlphaStill { get { return Get(MathParameterKeys.NeckFilterAlphaMin); } }
        public static float NeckFilterAlphaFast { get { return Get(MathParameterKeys.NeckFilterAlphaMax); } }
        public static float NeckFilterFastDeg { get { return Get(MathParameterKeys.NeckFilterFast); } }
        public static float NeckDeadbandDeg { get { return Get(MathParameterKeys.NeckDeadband); } }
        public static float NeckMaxJumpDeg { get { return Get(MathParameterKeys.NeckMaxJump); } }
        public static float NeckPitchTrustDeg { get { return Get(MathParameterKeys.NeckPitchTrust); } }
        public static float NeckLowerPitchShare { get { return Get(MathParameterKeys.NeckLowerPitchShare); } }
        public static float NeckLowerRollShare { get { return Get(MathParameterKeys.NeckLowerRollShare); } }
        public static float LeftWristFlexMinIn { get { return Get(MathParameterKeys.LeftWristFlexMin); } }
        public static float LeftWristFlexMaxIn { get { return Get(MathParameterKeys.LeftWristFlexMax); } }
        public static float LeftWristDevMinIn { get { return Get(MathParameterKeys.LeftWristDevMin); } }
        public static float LeftWristDevMaxIn { get { return Get(MathParameterKeys.LeftWristDevMax); } }
        public static int NeckBadFrameLimit { get { return (int)Get(MathParameterKeys.NeckBadFrameLimit); } }
    }

    [XmlRoot("MathParameters")]
    public sealed class MathParameterFile
    {
        public int Version { get; set; }
        public string SavedAt { get; set; }

        [XmlArray("Parameters")]
        [XmlArrayItem("Parameter")]
        public MathParameterRecord[] Parameters { get; set; }
    }

    public sealed class MathParameterRecord
    {
        public string Key { get; set; }
        public float Value { get; set; }
    }
}
