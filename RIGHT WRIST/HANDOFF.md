# RIGHT WRIST handoff

## 2026-12-12 · Source inventory

- Baseline `f8085df`. Inspect `Reference/Kinect V2 Joint Tracking/kinecttouch/IkSolver.cs` and TryGetWristFrame and AcceptWristFrame.
- Standalone solution checked in at `Reference/RightWrist.sln`.
- Repository integration target is `INTEGRATED RIG/src/Rig/individual-parts/RightWrist/20_RightWrist-inverse-kinematics.cs`. Channels 15–16, pitch and yaw.
- Source paths inspected only. Standalone behavior, parity with the integrated solver and physical calibration remain unverified in this review.

**Next check** — Record a stationary open hand, an isolated bend, then a brief thumb occlusion. Compare the last valid frame with the first recovered one for axis flips.

## Next submission

Append a dated entry with the branch or PR, changed function, sample pose and units, expected versus actual output, tests run, open issues and integration status. Keep prior entries.
