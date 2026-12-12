# LEFT WRIST handoff

## 2026-12-12 · Source inventory

- Baseline `f8085df`. Inspect `LeftWristCode/Kinect V2 Joint Tracking/kinecttouch/Form1.cs` and UpdateWristKinematicsAndServos.
- Standalone solution checked in at `LeftWristCode/Kinect V2 Joint Tracking/KINECTTOUCH.sln`.
- Repository integration target is `INTEGRATED RIG/src/Rig/individual-parts/LeftWrist/20_LeftWrist-inverse-kinematics.cs`. Channels 17–18, pitch and yaw.
- Source paths inspected only. Standalone behavior, parity with the integrated solver and physical calibration remain unverified in this review.

**Next check** — Compare flexion alone with deviation alone. Include a pose where the hand tip contradicts the palm direction and record validity.

## Next submission

Append a dated entry with the branch or PR, changed function, sample pose and units, expected versus actual output, tests run, open issues and integration status. Keep prior entries.
