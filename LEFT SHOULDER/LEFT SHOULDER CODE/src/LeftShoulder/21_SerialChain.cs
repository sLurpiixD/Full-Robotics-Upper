using System;
using System.Numerics;

namespace robotics_control
{
    /// <summary>
    /// Calibration frame for one serial chain: the world direction of each joint
    /// axis at the calibration pose, the point that axis rotates about, and the
    /// servo channel the axis drives.
    /// </summary>
    internal sealed class ChainFrame
    {
        public Vector3[] Axes;
        public int[] Origins;
        public int[] Map;

    }

    /// <summary>Working points and joint axes of one arm chain.</summary>
    internal sealed class ArmChain
    {
        public Vector3[] Points;
        public Vector3[] Axes;
    }

    /// <summary>
    /// Bridge between consecutive part modules. Serial-chain forward kinematics
    /// carries each joint axis down the chain by its parent segment, and applies
    /// the axis range in slices so the shoulder, elbow and wrist modules can each
    /// own their part of the same chain. It defines no joint equation of its own:
    /// every angle it applies was already written by a part module.
    /// </summary>
    internal static class SerialChain
    {
        private static readonly Vector3 WorldUp = new Vector3(0f, 1f, 0f);

        public static Vector3[] Forward(Vector3[] neutralPoints, Vector3[] axes,
                                        int[] origins, int[] map, float[] angles)
        {
            Vector3[] currentAxes;
            return ForwardWithAxes(neutralPoints, axes, origins, map, angles,
                                   out currentAxes);
        }

        public static Vector3[] ForwardWithAxes(Vector3[] neutralPoints, Vector3[] axes,
                                                int[] origins, int[] map, float[] angles,
                                                out Vector3[] currentAxes)
        {
            Vector3[] points = (Vector3[])neutralPoints.Clone();
            currentAxes = (Vector3[])axes.Clone();
            ApplyAxes(points, currentAxes, origins, map, angles, 0,
                      Math.Min(axes.Length, map.Length));
            return points;
        }

        /// <summary>
        /// Applies one contiguous slice of joint axes. Consecutive slices compose
        /// to exactly the same result as a single full pass.
        /// </summary>
        public static void ApplyAxes(Vector3[] points, Vector3[] axes, int[] origins,
                                     int[] map, float[] angles, int startAxis, int axisCount)
        {
            int end = Math.Min(startAxis + axisCount, Math.Min(axes.Length, map.Length));
            for (int i = startAxis; i < end; i++)
            {
                Vector3 axis = axes[i];
                Vector3 origin = points[origins[i]];
                float theta = PhysicalAngle(angles, map[i]);

                for (int j = origins[i] + 1; j < points.Length; j++)
                    points[j] = RotateAroundAxis(points[j], origin, axis, theta);

                for (int k = i + 1; k < axes.Length; k++)
                    axes[k] = RotateAroundAxis(axes[k], Vector3.Zero, axis, theta);
            }
        }

        /// <summary>Unit vector, falling back to a fixed axis when degenerate.</summary>
        private static Vector3 SafeNormalize(Vector3 v, Vector3 fallback)
        {
            if (v.LengthSquared() < 1e-10f)
                return fallback;
            return Vector3.Normalize(v);
        }

        /// <summary>Rodrigues rotation of a point about an arbitrary axis.</summary>
        private static Vector3 RotateAroundAxis(Vector3 point, Vector3 origin, Vector3 axis, float degrees)
        {
            float radians = degrees * (float)Math.PI / 180f;
            Vector3 k = SafeNormalize(axis, WorldUp);
            Vector3 v = point - origin;
            float cos = (float)Math.Cos(radians);
            float sin = (float)Math.Sin(radians);
            Vector3 rotated = v * cos + Vector3.Cross(k, v) * sin + k * Vector3.Dot(k, v) * (1f - cos);
            return origin + rotated;
        }

        /// <summary>
        /// The joint angle a channel carries. The channel holds the angle itself,
        /// so there is nothing to undo here any more.
        /// </summary>
        public static float PhysicalAngle(float[] angles, int servoIndex)
        {
            return angles[servoIndex];
        }
    }
}
