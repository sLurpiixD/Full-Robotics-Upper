# RIGHT WRIST handoff

## 2026-12-14 · Right wrist submission

Source [RightWrist 179a72f](https://github.com/sLurpiixD/RightWrist/commit/179a72f6553d6cf76f2211be9ba0096d794134bc). This entry supersedes older travel and park values. In Reference, use RightWrist.sln and the Uno build on D9/D10. The standalone reference Mega retains D38/D37 and its existing compensated output. Do not use that sketch on the shared Mega.

Form1 adds joint positions and neutral capture. In IkSolver, start with a straight forearm, visible thumb and fingers extended. The elbow-to-wrist vector and thumb-defined palm frame give signed pitch and yaw in degrees. SetWristAngle now inverts pitch as well as yaw. The target is 90 minus each neutral-relative bend, clamped to 40–160 pitch and 72–130 yaw. Check the angle and target columns separately. Unreliable frames hold. The Uno watchdog and app E-stop request 40/90.

The source Release build passed with zero errors or warnings. Offline injected bends of +20° pitch and −20° pitch gave 70° and 110° as expected. Both axes gave 90° at zero. The Uno firmware build remains unverified. Repeat with a stationary open hand, isolated bends and a brief thumb occlusion before powering hardware. Check reacquisition for flips. No firmware upload or powered tests during this sync.

## 2026-12-13 standalone Mega pitch gear compensation

Branch: `right-wrist/pitch-gear-compensation`. Source: `Reference/Arduino ino/Kinect_Servo_Controller/Kinect_Servo_Controller.ino`, new `servoOutputAngle` helper. Applies only to pitch (wire channel 15, D38), on first attach and every subsequent write after the existing smoothing. Yaw (channel 16, D37, 70–135 degrees), serial format, IK, speed/acceleration configuration and logical watchdog targets are unchanged. No shared firmware changes.

Assumption for review: physical driver 26 teeth, driven 16 teeth, desired effective 16:16 angular travel. Both mapping reference angles are provisionally 90 degrees; this is distinct from the existing logical pitch watchdog target of 0 degrees. Formula: servo = 90 + (logical - 90) * 16/26, bounded to 15–165 servo-command degrees. Example: logical pitch 120 -> 108.46 servo degrees (108 after rounding); logical 90 -> 90; logical 15/165 -> approximately 44/136. The old logical 0-degree park command now produces approximately 35 servo degrees, so verify the physical park pose and E-stop behavior before power-on. If the actual gears have been replaced with 16:16, this factor is not valid for direct 1:1 control; use actual teeth and recalibrate. The mapping assumes the existing command direction remains correct.

Offline numeric check passed: 0–180 input sweep monotonic, within output bounds; 90 preserved; 30-degree requested displacement corresponds to 18.46 servo degrees before rounding. Source inspection confirmed both writes pass through the helper. No Arduino compile, Visual Studio build, physical calibration, servo upload or powered motion test in this environment. Integrator must port the pitch-only mapping separately after confirming actual gears and calibrated centers; do not enable motion until verified. Baseline retained at `0d56f6c`; no local Windows checkout was modified.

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
