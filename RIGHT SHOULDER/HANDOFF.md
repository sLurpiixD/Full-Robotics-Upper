# RIGHT SHOULDER handoff

## 2026-12-12 · Source inventory

- Baseline `f8085df`. Inspect `RIGHT SHOULDER INDIV CODE/src/RightShoulder/22_RightShoulderSolver.cs` and the RightShoulder inverse and forward kinematics files under the adjacent individual-parts folder.
- Standalone solution checked in at `RIGHT SHOULDER INDIV CODE/RIGHT_SHOULDER.sln`.
- Repository integration target is `INTEGRATED RIG/src/Rig/individual-parts/RightShoulder/20_RightShoulder-inverse-kinematics.cs`. Channels 5–7, pitch, yaw and roll.
- Source paths inspected only. Standalone behavior, parity with the integrated solver and physical calibration remain unverified in this review.

**Next check** — Compare a forward reach and lateral raise. Reconstruct the upper-arm direction with forward kinematics and check continuity approaching vertical.

## Next submission

Append a dated entry with the branch or PR, changed function, sample pose and units, expected versus actual output, tests run, open issues and integration status. Keep prior entries.
