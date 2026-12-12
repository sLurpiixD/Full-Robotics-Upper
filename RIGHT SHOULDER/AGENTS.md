# RIGHT SHOULDER group instructions

Read the repository `AGENTS.md`, `README.md`, `CONTRIBUTING.md` and this folder's `HANDOFF.md` first. Paths below are relative to this folder.

- Work on the standalone submission here. Open `RIGHT SHOULDER INDIV CODE/RIGHT_SHOULDER.sln`. Start at `RIGHT SHOULDER INDIV CODE/src/RightShoulder/22_RightShoulderSolver.cs`.
- Preserve the torso reference and rotation order. Describe any effect on the downstream elbow and wrist frames.
- Integrated channels are 5–7, pitch, yaw and roll. Treat the shared module as a reference during standalone work. Leave porting and shared firmware changes to the integrator assigned to the PR.
- Compare a forward reach and lateral raise. Reconstruct the upper-arm direction with forward kinematics and check continuity approaching vertical.
- Update `HANDOFF.md` with the changed function, sample input, expected and observed results, calibration assumptions and untested cases. Push a topic branch and open a draft PR. Never upload firmware or drive hardware without explicit permission.
