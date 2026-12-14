# LEFT WRIST handoff

## 2026-12-12 · Source inventory

- Baseline `f8085df`. Inspect `LeftWristCode/Kinect V2 Joint Tracking/kinecttouch/Form1.cs` and UpdateWristKinematicsAndServos.
- Standalone solution checked in at `LeftWristCode/Kinect V2 Joint Tracking/KINECTTOUCH.sln`.
- Repository integration target is `INTEGRATED RIG/src/Rig/individual-parts/LeftWrist/20_LeftWrist-inverse-kinematics.cs`. Channels 17–18, pitch and yaw.
- Source paths inspected only. Standalone behavior, parity with the integrated solver and physical calibration remain unverified in this review.

**Next check** — Compare flexion alone with deviation alone. Include a pose where the hand tip contradicts the palm direction and record validity.

## Next submission

Append a dated entry with the branch or PR, changed function, sample pose and units, expected versus actual output, tests run, open issues and integration status. Keep prior entries.

## 2026-12-14 · Left wrist V12 and Uno V5

The left wrist team supplied the standalone source on `left-wrist/kinematics-v12`. Ready for integration review. The shared rig and its channels 17–18 are unchanged.

Under `LeftWristCode/Kinect V2 Joint Tracking/`, see `kinecttouch/Form1.cs` (UpdateWristKinematicsAndServos, SmoothJointOneEuro, HandleCalibration, MapCentered), `kinecttouch/app.config` (.NET Framework 4.8) and `ArduinoWristServo/ArduinoWristServo.ino`. Designer and project files already match. No new package requirements.

The app locks the body ID and filters left joint positions and angles with One Euro filters. Relative to WristLeft, A is HandTipLeft, B is ThumbLeft and C is ElbowLeft. Pitch uses A × B with sign −1 and deviation uses A × (A × B) with sign +1. Calibrate the straight pose before recording asymmetric travel. Flexion and radial deviation increase commands. Uno D3 uses 40–160° and D5 uses 50–118°, both centered at 90°. The standalone serial format is S,pitch,yaw at 115200 baud with a newline. V5 limits each step to 1° per 10 ms.

### Offline checks

- Built the supplied Debug project in a clean scratch copy with Visual Studio MSBuild, using the supplied Debug DLLs as the reference path and skipping the machine-specific NuiDatabase post-build copy. Four CS0414 warnings and zero errors. Windows marked the original downloaded resources as Internet files.
- Ran the extracted C# vector math and MapCentered with zero neutral offsets, calibrated lengths and default input spans, bypassing temporal filtering. In Kinect camera meters use wrist (0,0,2), A=(0.16,0,0), B=(0,0.05,0). With C=(−0.25,0,0), expected and observed commands were 90/90°. For flexion alone C=0.25(−cos30°,0,sin30°) gave 128/90°. For deviation alone C=0.25(−cos15°,sin15°,0) gave 90/105°. All matched to the nearest degree.
- Source review shows HandLeft contributes palm length during calibration. A palm at wrist + (−0.08,0,0) opposite the neutral tip still passes the direction checks. Verify conflicting estimates with recorded data before porting.
- Missing required joints or rejected lengths skip the update. The Uno attaches at startup and commands center. On serial loss it keeps the last target without a watchdog. Preserve the shared rig's arming, E-stop, watchdog and tracking-loss protections. No firmware compilation, hardware motion or integrated tests in this submission.

## 2026-12-14 · Integrated in PR #10

The V12 geometry and angle filters now feed Mega channels 17 and 18. See [integration results](../INTEGRATED%20RIG/HANDOFF.md) for verification, calibration differences and the added palm consistency check. Keep the Uno sketch separate from the integrated controller.
