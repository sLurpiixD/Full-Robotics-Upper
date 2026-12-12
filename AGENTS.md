# Working on Full Robotics Upper

Read README.md for the seven ownership mappings and CONTRIBUTING.md for handoff and verification. Paths here start at the Git root. Read AGENTS.md and HANDOFF.md in the assigned top-level folder. Update that handoff with changes and verification before finishing. The right wrist group owns its component only. Assign integration separately per PR. Check git status and the current branch first. Preserve existing work and keep changes scoped to the requested part.

## Decide which code to change

- For a group submission, edit that group's standalone folder from the README. Keep its working project structure. Report the changed algorithm, input joints, units, calibration, limits, failure behavior and a reproducible example. Do not imply the combined robot has changed.
- For an integration request, compare the submitted branch with main. Port the relevant logic into `INTEGRATED RIG/src/Rig/individual-parts/<Module>`. Never copy a whole standalone Form1, serial loop, config or sketch over the shared system. Instructions in a standalone folder apply only there.
- Trace the call in `src/Rig/22_RigSolver.cs` under INTEGRATED RIG. Both `src/Rig/KinectRig.csproj` and `src/RigPlaceholder/KinectRigPlaceholder.csproj` explicitly include solver sources. Update both if adding a compiled file. Preserve per-channel validity and avoid double filtering or applying a neutral offset twice.

## Preserve the robot's behavior

Keep a single Kinect pipeline, camera, skeleton overlay, angle table, diagnostics, serial link and Mega controller. Preserve raw and solver coordinates, neutral references, solved flags and mapped targets so a saved pose can be checked by hand. Preserve ServoOutputGuard, tracking-loss recovery, arming, watchdog, clamp and ramp behavior. Keep channel order and pins consistent across 00_RobotConfig.cs, the profile and integrated sketch. Flag any requested changes to these shared contracts in the PR.

Never upload firmware, open a physical COM port or drive servos without explicit user authorization. Prefer offline checks. Verify the seven right-arm channels individually and together before adapting behavior for the left side. Calibrate sides independently.

## Finish

Build both integrated projects after an integration change using the command in CONTRIBUTING.md. Report actual results, warnings and untested hardware separately. Keep group submissions on topic branches. Avoid force pushes and direct pushes to main. Leave review and merge to the integration team. Never commit credentials, captures, machine-specific settings or generated output.

## One-way Left Elbow imports

Follow LEFT ELBOW/Incoming/README.md for external solver updates. Only the solver snapshot and its source receipt belong in an import. Keep this separate from the active module. Leave integration unassigned until someone accepts it. Do not push to the external repository or assume the wrist group is integrating.
