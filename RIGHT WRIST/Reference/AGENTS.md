# Agent Rules for the Robotics Workspace

These rules apply to OpenCode, Claude Code, Codex, Cursor, Gemini CLI, and any other agent or harness that works in this folder.

## 1. Right Wrist workspace

The sole solution is `RightWrist.sln` at the workspace root. It builds `Kinect V2 Joint Tracking\kinecttouch\head_control_RightWrist.csproj`. Read `Kinect V2 Joint Tracking\README_BUILDS.md` before changing build, deployment or calibration. Track the right shoulder, elbow, wrist and hand. Only the wrist pitch and yaw channels drive servos.

## 3. Backup rule

Before editing project files or shared source, create a timestamped backup:

```text
Backups\YYYYMMDD_HHMMSS_reason\
```

Use `robocopy` or an equivalent copy that preserves the `Kinect V2 Joint Tracking` and `Arduino ino` folders. Exclude generated `bin`, `obj`, and `.vs` folders unless the user explicitly asks for them.

Never delete or rewrite an existing backup.

Report the backup path in the final response.

## 4. Build and verification rule

Build RightWrist.sln with the Visual Studio MCP server when available, or Visual Studio MSBuild. Require zero failed projects and zero errors. Smoke-test the Right Wrist EXE with Arduino output disabled. Close the demo before rebuilding.

## 5. Native dependency rule

Emgu CV 2.4.9 native x64 DLLs must be directly beside the EXEs in `bin\Demos`.

Required native files include:

```text
opencv_core249.dll
opencv_imgproc249.dll
opencv_highgui249.dll
cudart64_50_35.dll
npp64_50_35.dll
cvextern.dll
```

Do not remove `cudart64_50_35.dll` or `npp64_50_35.dll` to save space. `opencv_core249.dll` directly imports them.

Do not recreate `bin\Demos\x64`; it causes a duplicate OpenCV runtime. Native files must be beside the EXE, not only in a subfolder.

Do not replace Emgu CV/OpenCV with a newer major version unless the managed Emgu DLLs are updated at the same time.

## 6. WinForms designer rule

The WinForms designer must remain usable without OpenCode.

- Do not place custom controls such as `Skeleton3DView` directly in `Form1.Designer.cs`.
- Create custom controls at runtime in `Form1.CreateVisualizationView()` or the theme code.
- Keep runtime-only setup guarded by `LicenseManager.UsageMode == LicenseUsageMode.Runtime`.
- Directly include `Form1.cs`, `Form1.Designer.cs`, and `Form1.resx` in the wrist project so the designer works.

## 7. UI/theme rule

The shared palette and control styling live in:

```text
Form1.Theme.cs
```

Keep the visual system consistent:

- Deep teal-ink surfaces.
- Warm bone text.
- Amber for raw Kinect tracking.
- Mint for IK output.
- Cyan for connection actions.
- Coral only for E-stop.
- Bahnschrift SemiCondensed for display text.
- Cascadia Mono for telemetry.
- Flat panels and hairline rules; no generic rounded-card kit or decorative gradients.

Do not put runtime theme initialization in `Form1.Designer.cs`.

## 8. Kinect and IK rule

Kinect v2 color format is fixed at 1920 x 1080. PC-side display scale and UI/IK rates do not change the sensor stream.

Current IK design:

- Body tracking is per-part, not all-or-nothing.
- Missing joints hold the last valid part; they do not blank the whole body.
- Arm yaw/pitch/roll and elbow angles are derived from tracked bone vectors.
- Forward kinematics propagates local joint axes with parent rotations.
- Equivalent Euler angles are unwrapped against the previous frame.
- Shoulder pitch is limited to ±89.5° to avoid the vertical gimbal singularity.
- The elbow bends from the angle between `(elbow − shoulder)` and `(wrist − elbow)`; it must not inherit accumulated shoulder rotation.

During commissioning, the solver release range is:

```text
−1080° … +1080°
```

This is controlled by **Release angle limits (debug)** and `RobotConfig.UseServoLimits`.

Never enable Arduino output while relying on debug-only angles outside `0…180`; the serial layer clamps final output to `0…180`.

## 9. Servo calibration rule

The servo command mapping is layered:

```text
servo command = TposeAngle + (IK angle − Neutral) + ZeroOffset
```

- `TposeAngle` is the servo's own mechanical angle at the Kinect/IK T-pose.
- `Neutral` is the IK internal zero reference.
- `ZeroOffset` is the fine zero trim.
- `IK min`, `IK max`, and `IK span` are observed during **Record IK range**.
- `Set zero from IK` sets the fine trim so the current servo command becomes zero.
- Always hold the Kinect T-pose until calibration completes before recording spans.

Do not assume an observed span equals a servo's physical span. The operator must map the observed span to the servo's mechanical Min/Max/Neutral/Tpose values.

## 10. Hardware safety rule

- Servo motors use an external supply with a common ground to the Arduino.
- Do not power servos from the Arduino 5V pin.
- Keep the E-STOP behavior intact and scoped to active channels.
- The watchdog must only neutralize the last-active channel mask.
- Do not upload the Arduino sketch or enable motor output unless the user explicitly asks.
- Do not test motion with the robot mechanically obstructed.
- Only run one demo EXE against the Arduino at a time.

## 11. Agent behavior rule

- Read `AGENTS.md` and `README_BUILDS.md` before starting.
- Ask for clarification when a hardware assumption could cause motion or damage.
- Do not install Visual Studio extensions or system-wide tooling without explicit permission.
- Prefer the Visual Studio MCP server for build status, errors, debugging, and output inspection.
- Use temporary portable tools for one-off tasks when possible.
- Do not edit generated `bin`, `obj`, or `.vs` content by hand.
- Do not run destructive commands such as recursive delete, disk format, or registry writes.
- Keep edits minimal and consistent with the existing code style.
- Rebuild the Right Wrist executable after changing source.
- If a project file is accidentally damaged, restore it from the latest backup first, then re-apply the intended change.
- Report the exact files changed, verification results, and backup path.

## 12. Workspace archive tool

Create a complete workspace archive with:

```text
tools\Export-Workspace.cmd
```

or:

```powershell
powershell -ExecutionPolicy Bypass -File tools\Export-Workspace.ps1
```

The archive includes source, solutions, dependencies, and `bin\Demos`, while excluding `Backups`, `obj`, and `.vs` by default. Use `-IncludeBackups` only when the user explicitly wants historical backups in the archive.
