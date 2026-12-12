// System: S5 Arm Geometry & IK - right elbow.
using System;
using System.Numerics;

namespace robotics_control
{
    /// <summary>
    /// Right elbow inverse kinematics.
    ///
    ///   E15 / elbow pitch : acos( upper . fore ), 0 = straight, 180 = folded.
    ///   E07 / elbow roll  : forearm twist from the wrist joint orientation,
    ///                       with the elbow orientation as a second opinion.
    ///                       The thumb is not read.
    ///
    /// The roll equation is shared with the left elbow (ForearmRoll.cs), so the
    /// pair now uses the same source, filter and dead band. The only per-side
    /// difference is the camera-space mirror sign inside the tracker.
    /// </summary>
    internal sealed class RightElbowModule
    {
        private const float Epsilon = 1e-9f;
        private const float ElbowSmoothing = 0.75f;

        private bool _bendInitialized;
        private float _bendDeg;

        // +1 for the right camera-space frame.
        private readonly ForearmRollTracker _roll = new ForearmRollTracker(+1f);

        /// <summary>Which source produced the last roll, for the elbow command.</summary>
        public string LastRollSource { get; private set; } = "hold";

        /// <summary>
        /// Re-zeroes the twist on the pose being held. The measured neutral is
        /// latched on the next forward frame; the filters are cleared so the
        /// first frame of the new reference reports zero instead of carrying the
        /// old filtered angle across the calibration.
        /// </summary>
        public void Calibrate()
        {
            _roll.Calibrate();
            LastRollSource = "calibrate";
        }

        public void ResetCalibration()
        {
            _bendInitialized = false;
            _bendDeg = 0f;
            _roll.ResetCalibration();
            LastRollSource = "reset";
        }

        public bool TryCaptureRollNeutral(out float neutralDeg)
        {
            return _roll.TryCaptureNeutral(out neutralDeg);
        }

        public void RestoreRollNeutral(float neutralDeg)
        {
            _roll.RestoreNeutral(neutralDeg);
            _bendInitialized = false;
            _bendDeg = 0f;
            LastRollSource = "restored";
        }

        /// <summary>
        /// Writes channels 11 and 12. Pitch needs shoulder + elbow + wrist; roll
        /// needs a usable forearm orientation and a bent elbow.
        /// </summary>
        public bool Solve(MainJoints s, float[] angles, bool[] solved)
        {
            if (s == null || angles == null || solved == null)
                return false;

            int pitchChannel = (int)ServoIndex.RElbowPitch;
            int rollChannel = (int)ServoIndex.RElbowRoll;

            if (!s.ShoulderRValid || !s.ElbowRObserved || !s.WristRObserved)
                return false;

            Vector3 shoulder = s.ShoulderR;
            Vector3 elbow = s.ElbowR;
            Vector3 wrist = s.WristR;

            Vector3 upperArm = elbow - shoulder;
            Vector3 forearm = wrist - elbow;
            if (upperArm.LengthSquared() < Epsilon || forearm.LengthSquared() < Epsilon)
                return false;

            Vector3 upperArmDir = Vector3.Normalize(upperArm);
            Vector3 forearmDir = Vector3.Normalize(forearm);

            float dot = Vector3.Dot(upperArmDir, forearmDir);
            dot = Math.Max(-1f, Math.Min(1f, dot));
            float bendDeg = (float)(Math.Acos(dot) * (180.0 / Math.PI));

            if (!_bendInitialized)
            {
                _bendDeg = bendDeg;
                _bendInitialized = true;
            }
            else
            {
                _bendDeg = ElbowSmoothing * _bendDeg + (1f - ElbowSmoothing) * bendDeg;
            }

            angles[pitchChannel] = _bendDeg;
            solved[pitchChannel] = true;

            float rollDeg;
            string source;
            if (_roll.Solve(s, shoulder, elbow, wrist, false, out rollDeg, out source))
            {
                angles[rollChannel] = rollDeg;
                solved[rollChannel] = true;
            }

            LastRollSource = source;
            return true;
        }
    }
}
