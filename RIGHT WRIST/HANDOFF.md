# RIGHT WRIST handoff

## 2026-12-13 standalone Mega servo swap

The actuators traded mechanical roles with their signal wires in place. The standalone app and Mega sketch now route channel 15 (pitch) to D38 and channel 16 (yaw) to D37. The app defaults and Mega sketch constrain yaw to 70–135 degrees. A yaw command of 180 degrees is capped to 135 degrees. The app requests 90 degrees for yaw on E-stop and the Mega targets 90 degrees on timeout. Pitch behavior, IK math, and Uno and ESP32 firmware are unchanged.

Visual Studio MSBuild rebuilt RightWrist.sln in Debug with zero warnings and errors. The EXE started with servo output off. An MSVC host simulation sent angle frames to the standalone sketch and verified pin routing, yaw limits at both ends, and the 90 degree watchdog target. No AVR build, upload or powered motion test. The shared E-STOP fix is separately proposed in PR #5.

## 2026-12-12 · Source inventory

- Baseline `f8085df`. Inspect `Reference/Kinect V2 Joint Tracking/kinecttouch/IkSolver.cs` and TryGetWristFrame and AcceptWristFrame.
- Standalone solution checked in at `Reference/RightWrist.sln`.
- Repository integration target is `INTEGRATED RIG/src/Rig/individual-parts/RightWrist/20_RightWrist-inverse-kinematics.cs`. Channels 15–16, pitch and yaw.
- Source paths inspected only. Standalone behavior, parity with the integrated solver and physical calibration remain unverified in this review.

**Next check** — Record a stationary open hand, an isolated bend, then a brief thumb occlusion. Compare the last valid frame with the first recovered one for axis flips.

## Next submission

Append a dated entry with the branch or PR, changed function, sample pose and units, expected versus actual output, tests run, open issues and integration status. Keep prior entries.
