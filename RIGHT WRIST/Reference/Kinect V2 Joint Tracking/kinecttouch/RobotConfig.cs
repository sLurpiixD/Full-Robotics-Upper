using System;
using System.Windows.Forms;

namespace head_control
{
    /// <summary>
    /// Fixed servo order shared by the PC application and the Arduino sketch.
    /// </summary>
    public enum ServoIndex
    {
        RShoulderYaw = 10,
        RShoulderPitch = 11,
        RShoulderRoll = 12,
        RElbowPitch = 13,
        RElbowRoll = 14,
        RWristPitch = 15,
        RWristYaw = 16,
        Count = 17
    }

    public enum BodySelectionMode
    {
        Closest = 0,
        FirstLocked = 1,
        MostJoints = 2
    }

    public sealed class ServoConfig
    {
        public int Index;
        public string Name;
        public string Axis;
        public int Pin;
        public float Min;
        public float Max;
        public float Neutral;
        public bool Invert;
        public float SpeedDegPerSec;
        public float AccelDegPerSec2;
        public float TauMs;
        public float DeadbandDeg;
        public float TposeAngle;
        public float ZeroOffset;
        public float ObservedIkMin;
        public float ObservedIkMax;
        public bool HasObservedIkRange;
    }

    public static class RobotConfig
    {
        public const float WristPitchMin = 40f;
        public const float WristPitchMax = 160f;
        public const float WristPitchCenter = 90f;
        public const float WristYawMin = 72f;
        public const float WristYawMax = 130f;
        public const float WristYawCenter = 90f;
        public const int ServoCount = 17;
        public const int DefaultBaud = 115200;
        public const int SendRateHz = 25;
        public const float WatchdogMs = 1000f;

        // Temporary IK debugging: ignore the per-servo mechanical limits and
        // allow the solver to represent negative joint angles.
        public static bool UseServoLimits = false;
        public const float ReleasedMin = -1080f;
        public const float ReleasedMax = 1080f;

        public static readonly ServoConfig[] Servos = BuildServos();

        public static void ResetObservedRanges()
        {
            for (int i = 0; i < Servos.Length; i++)
            {
                Servos[i].ObservedIkMin = 0f;
                Servos[i].ObservedIkMax = 0f;
                Servos[i].HasObservedIkRange = false;
            }
        }

        public static void ApplyConfigFromGrid(DataGridView grid)
        {
            int[] all = new int[ServoCount];
            for (int i = 0; i < ServoCount; i++)
                all[i] = i;
            ApplyConfigFromGrid(grid, all);
        }

        public static void ApplyConfigFromGrid(DataGridView grid, int[] activeServoIndices)
        {
            if (grid == null || activeServoIndices == null)
                return;

            for (int rowIndex = 0; rowIndex < grid.Rows.Count; rowIndex++)
            {
                DataGridViewRow row = grid.Rows[rowIndex];
                if (row.IsNewRow)
                    continue;

                int index = ReadInt(row.Cells[0].Value, -1);
                if (index < 0 || index >= ServoCount)
                    continue;
                if (Array.IndexOf(activeServoIndices, index) < 0)
                    continue;

                ServoConfig c = Servos[index];
                c.Min = ReadFloat(row.Cells[4].Value, c.Min);
                c.Max = ReadFloat(row.Cells[5].Value, c.Max);
                bool pitch = index == (int)ServoIndex.RWristPitch;
                if (pitch || index == (int)ServoIndex.RWristYaw)
                {
                    float lower = pitch ? WristPitchMin : WristYawMin;
                    float upper = pitch ? WristPitchMax : WristYawMax;
                    c.Min = Math.Max(lower, Math.Min(upper, c.Min));
                    c.Max = Math.Max(c.Min, Math.Min(upper, c.Max));
                    row.Cells[4].Value = c.Min;
                    row.Cells[5].Value = c.Max;
                }
                c.Neutral = ReadFloat(row.Cells[6].Value, c.Neutral);
                c.TposeAngle = ReadFloat(row.Cells[7].Value, c.TposeAngle);
                c.Invert = ReadBool(row.Cells[8].Value, c.Invert);
                c.SpeedDegPerSec = ReadFloat(row.Cells[9].Value, c.SpeedDegPerSec);
                c.AccelDegPerSec2 = ReadFloat(row.Cells[10].Value, c.AccelDegPerSec2);
                c.TauMs = ReadFloat(row.Cells[11].Value, c.TauMs);
                c.DeadbandDeg = ReadFloat(row.Cells[12].Value, c.DeadbandDeg);
                if (row.Cells.Count > 13)
                    c.ZeroOffset = ReadFloat(row.Cells[13].Value, c.ZeroOffset);
            }
        }

        private static int ReadInt(object value, int fallback)
        {
            int result;
            if (value == null || !int.TryParse(value.ToString(), out result))
                return fallback;
            return result;
        }

        private static float ReadFloat(object value, float fallback)
        {
            float result;
            if (value == null || !float.TryParse(value.ToString(), out result))
                return fallback;
            return result;
        }

        private static bool ReadBool(object value, bool fallback)
        {
            if (value == null)
                return fallback;
            if (value is bool)
                return (bool)value;
            bool result;
            if (bool.TryParse(value.ToString(), out result))
                return result;
            return fallback;
        }

        private static ServoConfig[] BuildServos()
        {
            ServoConfig[] s = new ServoConfig[ServoCount];
            // Keep the existing 17-slot serial format. Only the last two slots drive hardware.
            for (int i = 0; i < (int)ServoIndex.RShoulderYaw; i++)
                Add(s, (ServoIndex)i, "Reserved", string.Empty, -1, false);

            Add(s, ServoIndex.RShoulderYaw, "R Shoulder Yaw", "Y", -1, true);
            Add(s, ServoIndex.RShoulderPitch, "R Shoulder Pitch", "X", -1, true);
            Add(s, ServoIndex.RShoulderRoll, "R Shoulder Roll", "upper arm", -1, true);
            Add(s, ServoIndex.RElbowPitch, "R Elbow Pitch", "hinge", -1, true);
            Add(s, ServoIndex.RElbowRoll, "R Elbow Roll", "forearm", -1, true);
            Add(s, ServoIndex.RWristPitch, "R Wrist Pitch", "X", 38, true);
            Add(s, ServoIndex.RWristYaw, "R Wrist Yaw", "Y", 37, true);
            // Mechanical travel measured on the assembled wrist.
            s[(int)ServoIndex.RWristPitch].Min = WristPitchMin;
            s[(int)ServoIndex.RWristPitch].Max = WristPitchMax;
            s[(int)ServoIndex.RWristPitch].TposeAngle = WristPitchCenter;
            s[(int)ServoIndex.RWristYaw].Min = WristYawMin;
            s[(int)ServoIndex.RWristYaw].Max = WristYawMax;
            s[(int)ServoIndex.RWristYaw].TposeAngle = WristYawCenter;
            return s;
        }

        private static void Add(ServoConfig[] s, ServoIndex index, string name, string axis, int pin, bool invert)
        {
            ServoConfig c = new ServoConfig();
            c.Index = (int)index;
            c.Name = name;
            c.Axis = axis;
            c.Pin = pin;
            c.Min = 0f;
            c.Max = 180f;
            c.Neutral = 0f;
            c.Invert = invert;
            c.SpeedDegPerSec = 120f;
            c.AccelDegPerSec2 = 600f;
            c.TauMs = 120f;
            c.DeadbandDeg = 0.5f;
            c.TposeAngle = 0f;
            c.ZeroOffset = 0f;
            c.ObservedIkMin = 0f;
            c.ObservedIkMax = 0f;
            c.HasObservedIkRange = false;
            s[(int)index] = c;
        }
    }
}
