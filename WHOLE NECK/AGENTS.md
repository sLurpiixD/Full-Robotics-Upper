# WHOLE NECK group instructions

Read the repository `AGENTS.md`, `README.md`, `CONTRIBUTING.md` and this folder's `HANDOFF.md` first. Paths below are relative to this folder.

- Work on the standalone submission here. This is a source-only submission. Identify the host project used for testing. Start at `Form1.cs`.
- Distinguish three head angles from five integrated outputs. Document face validity, pitch gating and the order of both differential pairs. Review KINECT-ARDU1.ino only as standalone behavior.
- Integrated channels are 0–4, yaw, lower right, lower left, upper right and upper left. Treat the shared module as a reference during standalone work. Leave porting and shared firmware changes to the integrator assigned to the PR.
- Compare yaw, nod and tilt separately, then a missing face frame. Report the input angles and each expected output or hold state.
- Update `HANDOFF.md` with the changed function, sample input, expected and observed results, calibration assumptions and untested cases. Push a topic branch and open a draft PR. Never upload firmware or drive hardware without explicit permission.
