# RIGHT ELBOW handoff

## 2026-12-12 · Source inventory

- Baseline `f8085df`. Inspect `RIGHT ELBOW/kinecttouch/Form1.cs` and CalculateRightElbowServoAngles and GetWristRollReference.
- Standalone solution checked in at `RIGHT ELBOW/RIGHTELBOW.sln`.
- Repository integration target is `INTEGRATED RIG/src/Rig/individual-parts/RightElbow/20_RightElbow-inverse-kinematics.cs`. Channels 11–12, pitch and roll.
- Source paths inspected only. Standalone behavior, parity with the integrated solver and physical calibration remain unverified in this review.

**Next check** — Compare a straight arm, a right-angle bend and forearm twist at fixed bend. Check roll continuity near a vertical forearm.

## 2026-12-12 · Docs restored, parity review

- Branch: none. This working copy is not a Git worktree (the only `.git` under it is the ignored `RIGHT WRIST/Lobotics` repo). No commit or PR was created.
- Changed code: none. Restored the missing documentation from `origin/main` so the working copy matches the repository: root `AGENTS.md`, `README.md`, `CONTRIBUTING.md`, `RIGHT ELBOW/AGENTS.md`, and this handoff.
- Functions reviewed (no edits):
  - `CalculateRightElbowServoAngles` — `Form1.cs:1085`.
  - `UpdateForearmRoll` — `Form1.cs:1148`; helpers `TryGetLandmarkRollReference`, `TryGetWristRollReference`, `BuildBodyRollReference`, `TryGetWorldRollReference`.
  - `SendServoAngles` / `MapAngleToServo` — `Form1.cs:1695` and `1708`.
- Expected versus actual: not a behavior change, so no sample pose was run. Static comparison only:
  - Pitch: `acos(upper·fore)`, degrees, 0 = straight. Same formula in standalone (`Form1.cs:1107`) and integrated (`20_RightElbow-inverse-kinematics.cs:134`).
  - Roll tuning constants match between standalone (`Form1.cs:133`–`143`) and integrated (`20_...:49`–`59`): direction/reference/hand filter weights 0.32/0.35/0.45, measurement smoothing 0.50, max step 22°, hinge singularity 0.18, min perpendicular ratio 0.22, straight-arm gate 2.5°, median window 5, neutral frames 18, neutral max deviation 10°.
  - Mapping (standalone, servo output): pitch 5–145° input → 10–150° servo; roll −40–40° input → 10–90° servo; 2° output deadband. Integrated module publishes the raw angles only; the shared profile performs mapping, so do not duplicate it in the module.
  - Channel mapping confirmed: `ServoIndex.RElbowPitch = 11`, `RElbowRoll = 12` (`00_RobotConfig.cs:30`–`31`), consumed by `RightElbowModule` from `22_RigSolver.cs:98`.
- Tests run: source review only. `msbuild` is not available in this environment, and `dotnet build` cannot target the .NET Framework 4.8 solution reliably. No sensor, serial port or servo was touched.
- Open issues:
  - The three required pose checks (straight arm, right-angle bend, forearm twist at fixed bend) and roll continuity near a vertical forearm are still unrun.
  - Hardware calibration values (servo trim, mechanical stops, E07 direction) are unverified here.
  - Local copy has no Git history, so the doc header baseline `f8085df` cannot be confirmed.

**Next check** — unchanged: pose checks above, then a real build in Visual Studio Developer PowerShell.

## 2026-12-12 · Cross-reference and submission

- Compared our `RIGHT ELBOW/RIGHT ELBOW/kinecttouch/Form1.cs` (2032 lines) with `origin/main` (1484 lines). `Form1.Designer.cs`, `Form1.resx`, `head_control.csproj`, `Program.cs`, `app.config`, `packages.config` and the `Properties` files are identical apart from CRLF; only `Form1.cs` differs in content.
- `origin/main` still carries the old roll path: `GetWristRollReference` + `GetStableWorldRollReference`, neutral latched on the first valid frame, 0.40 smoothing, 1.5° deadband. Ours replaces it with the arm-relative hinge + thumb→fingertip reference, wrist-orientation fallback with source hysteresis, 18-frame averaged neutral (restart above 10°), 22° per-frame step limit, 5-sample angle median, straight-arm motion gate, and `ResetRollTracking` on tracking loss.
- All 99 remote-only non-empty lines belong to the replaced roll code. No pitch, overlay, UI, serial, deadband or mapping behavior was dropped, so ours is a superset.
- Uploaded on branch `right-elbow/arm-relative-roll`, commit `96071bf`, draft PR [#1](https://github.com/sLurpiixD/Full-Robotics-Upper/pull/1): `RIGHT ELBOW/RIGHT ELBOW/kinecttouch/Form1.cs` and this handoff.
- Not uploaded: `INTEGRATED RIG/src/Rig/individual-parts/RightElbow/20_RightElbow-inverse-kinematics.cs`. Our local copy is the 30.9 KB corrected port; `origin/main` is still the 8.6 KB old module. Porting belongs to the integrator assigned to the PR.
- Tests: static line diff, then a Debug build of `RIGHT ELBOW/RIGHT ELBOW/RIGHTELBOW.sln` with Visual Studio 18 MSBuild (`/m:1 /p:Configuration=Debug`). Build succeeded: 0 warnings, 0 errors, produced `kinecttouch/bin/Debug/head_control.exe`. No Kinect, serial port or servo was touched.
- Unrun: the three pose checks (straight arm, right-angle bend, forearm twist at fixed bend) and roll continuity near a vertical forearm. PR stays in draft until an integrator is assigned.
