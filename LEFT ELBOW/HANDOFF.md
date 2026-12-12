# LEFT ELBOW handoff

## 2026-12-12 · Source inventory

- Baseline `f8085df`. Inspect `Form1.cs` and CalculateElbowServoAngles.
- No standalone solution or project file is tracked here. Include the host project details in the next submission.
- Repository integration target is `INTEGRATED RIG/src/Rig/individual-parts/LeftElbow/20_LeftElbow-inverse-kinematics.cs`. Channels 13–14, pitch and roll.
- Source paths inspected only. Standalone behavior, parity with the integrated solver and physical calibration remain unverified in this review.

**Next check** — Hold a fixed elbow bend while moving the shoulder. Report any change in bend and any coupled roll movement.

## Next submission

Append a dated entry with the branch or PR, changed function, sample pose and units, expected versus actual output, tests run, open issues and integration status. Keep prior entries.

## 2026-12-12 · External solver submitted for review

Source [2d35b1e](https://github.com/KillWasHere/robotics-kinect-rig/commit/2d35b1e1e15cfa90252a83faa5164f55f5289836) is under Incoming. The group now also maintains an integrated solution in its separate repository. Standalone files here are unchanged. The snapshot uses wrist orientation with thumb fallback and optional shoulder hinge. A separate export of central db2272a with only that solver substituted built both Debug targets with warnings. No hardware or live calibration tested.

Integration pending. Both calibration and normal solve in 22_RigSolver.cs call the three-argument overload form, leaving the optional shoulder hinge at its default. The assigned integrator should compare shoulder DesiredHinge timing and coordinate frame at both calls, then test bend, twist, near-extension and tracking loss for channels 13 and 14. Check wrist stability during twist.
