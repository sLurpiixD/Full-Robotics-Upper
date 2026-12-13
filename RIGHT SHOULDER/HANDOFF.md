# RIGHT SHOULDER handoff

## 2026-12-12 · Source inventory

- Baseline `f8085df`. Inspect `RIGHT SHOULDER INDIV CODE/src/RightShoulder/22_RightShoulderSolver.cs` and the RightShoulder inverse and forward kinematics files under the adjacent individual-parts folder.
- Standalone solution checked in at `RIGHT SHOULDER INDIV CODE/RIGHT_SHOULDER.sln`.
- Repository integration target is `INTEGRATED RIG/src/Rig/individual-parts/RightShoulder/20_RightShoulder-inverse-kinematics.cs`. Channels 5–7, pitch, yaw and roll.
- Source paths inspected only. Standalone behavior, parity with the integrated solver and physical calibration remain unverified in this review.

**Next check** — Compare a forward reach and lateral raise. Reconstruct the upper-arm direction with forward kinematics and check continuity approaching vertical.

## Next submission

Append a dated entry with the branch or PR, changed function, sample pose and units, expected versus actual output, tests run, open issues and integration status. Keep prior entries.

## 2026-12-13 · Canva-inspired WinForms GUI (`canva-inspired-gui` / PR #8)

- **Branch / PR:** `canva-inspired-gui` (PR `#8`)
- **Changed files & functions (UI presentation only):**
  - `CANVA INSPIRED GUI/RightShoulder_CanvaGUI_Source/src/RightShoulder/UiTheme.cs`: `UiPalette.CreateDark`, `UiPalette.CreateLight` (Deep Ocean & Ice-Cyan palette).
  - `CANVA INSPIRED GUI/RightShoulder_CanvaGUI_Source/src/RightShoulder/Form1.Theme.cs`: `StyleHeader`, `EnsureInspoShell`, `SyncActionButtonsForTab`, `DrawTab`, `StyleButtons`, `EnsureShoulderTables`, `StyleShoulderTables`, `SyncShoulderTablesFromText` (gradient header, dynamic action button placement, structured `DataGridView` tables for Right shoulder & Body Values).
  - `CANVA INSPIRED GUI/RightShoulder_CanvaGUI_Source/src/RightShoulder/Form1.Designer.cs`: `jointFarRight`, `_jointActionCard`, `tabControl1`, `headerTitle`.
- **Preserved solver & hardware contract:** Zero changes to `20_RightShoulder-inverse-kinematics.cs`, `21_RightShoulder-forward-kinematics.cs`, `22_RightShoulderSolver.cs`, `31_SerialLink.cs`, `MathParameters.cs`, `Default Configs/`, or `RIGHT SHOULDER INDIV CODE/`. Channels 5–7 (pitch, yaw, roll), torso reference frame, rotation order, and serial protocol remain identical.
- **Tests run:**
  - `MSBuild RightShoulder.csproj /p:Configuration=Debug` -> `BUILD_EXIT=0`.
  - Launched `CANVA INSPIRED GUI/RightShoulder_CanvaGUI/RightShoulder.exe`, verified all 4 tabs (`Joint Tracking`, `Servo Control`, `Kinect Config`, `Advanced`), header button bounds, and clean exit (`EXIT=0`).
  - Sample pose / solver parity: Not re-run in this UI-only PR (solver code unmodified; inherited from `RIGHT SHOULDER INDIV CODEv2`).
- **Open issues / notes:** Live Kinect streaming requires USB 3.0 + 12V power, `KinectMonitor` service running, and Windows Camera Privacy ("Let desktop apps access your camera") enabled; otherwise `KinectSensor.IsAvailable` reports `unavailable`.
- **Integration status:** Self-contained GUI variant under `RIGHT SHOULDER/CANVA INSPIRED GUI/` (standalone executable + WinForms source + `GUI DESIGN.pdf`). Ready to merge without affecting `INTEGRATED RIG/` or `RIGHT SHOULDER INDIV CODE/`.
