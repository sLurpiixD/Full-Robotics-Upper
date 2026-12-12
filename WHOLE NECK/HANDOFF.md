# WHOLE NECK handoff

## 2026-12-12 · Source inventory

- Baseline `f8085df`. Inspect `Form1.cs` and SendNeckCommand and PITCH_TRUST.
- No standalone solution or project file is tracked here. Include the host project details in the next submission.
- Repository integration target is `INTEGRATED RIG/src/Rig/individual-parts/Neck/20_Neck-inverse-kinematics.cs`. Channels 0–4, yaw, lower right, lower left, upper right and upper left.
- Source paths inspected only. Standalone behavior, parity with the integrated solver and physical calibration remain unverified in this review.

**Next check** — Compare yaw, nod and tilt separately, then a missing face frame. Report the input angles and each expected output or hold state.

## Next submission

Append a dated entry with the branch or PR, changed function, sample pose and units, expected versus actual output, tests run, open issues and integration status. Keep prior entries.
