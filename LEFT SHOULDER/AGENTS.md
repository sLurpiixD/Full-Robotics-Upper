# LEFT SHOULDER group instructions

Read the repository `AGENTS.md`, `README.md`, `CONTRIBUTING.md` and this folder's `HANDOFF.md` first. Paths below are relative to this folder.

- Work on the standalone submission here. Open `LEFT SHOULDER CODE/LEFT_SHOULDER.sln`. Start at `LEFT SHOULDER CODE/src/LeftShoulder/22_LeftShoulderSolver.cs`.
- Record the left-side axis signs and neutral frame. Keep calibration independent from the right side and check the downstream elbow frame.
- Integrated channels are 8–10, pitch, yaw and roll. Treat the shared module as a reference during standalone work. Leave porting and shared firmware changes to the integrator assigned to the PR.
- Compare a lateral raise with a forward reach, then turn the torso while keeping the arm fixed relative to it. Report local angles.
- Update `HANDOFF.md` with the changed function, sample input, expected and observed results, calibration assumptions and untested cases. Push a topic branch and open a draft PR. Never upload firmware or drive hardware without explicit permission.
