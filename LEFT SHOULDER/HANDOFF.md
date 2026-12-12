# LEFT SHOULDER handoff

## 2026-12-12 · Source inventory

- Baseline `f8085df`. Inspect `LEFT SHOULDER CODE/src/LeftShoulder/22_LeftShoulderSolver.cs` and the LeftShoulder inverse and forward kinematics files under the adjacent individual-parts folder.
- Standalone solution checked in at `LEFT SHOULDER CODE/LEFT_SHOULDER.sln`.
- Repository integration target is `INTEGRATED RIG/src/Rig/individual-parts/LeftShoulder/20_LeftShoulder-inverse-kinematics.cs`. Channels 8–10, pitch, yaw and roll.
- Source paths inspected only. Standalone behavior, parity with the integrated solver and physical calibration remain unverified in this review.

**Next check** — Compare a lateral raise with a forward reach, then turn the torso while keeping the arm fixed relative to it. Report local angles.

## Next submission

Append a dated entry with the branch or PR, changed function, sample pose and units, expected versus actual output, tests run, open issues and integration status. Keep prior entries.
