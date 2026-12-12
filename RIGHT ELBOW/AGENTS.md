# RIGHT ELBOW group instructions

Read the repository `AGENTS.md`, `README.md`, `CONTRIBUTING.md` and this folder's `HANDOFF.md` first. Paths below are relative to this folder.

- Work on the standalone submission here. Open `RIGHT ELBOW/RIGHTELBOW.sln`. Start at `RIGHT ELBOW/kinecttouch/Form1.cs`.
- Separate elbow bend from forearm twist. Record when wrist orientation or the world reference supplies roll. Coordinate wrist reference changes with the wrist group.
- Integrated channels are 11–12, pitch and roll. Treat the shared module as a reference during standalone work. Leave porting and shared firmware changes to the integrator assigned to the PR.
- Compare a straight arm, a right-angle bend and forearm twist at fixed bend. Check roll continuity near a vertical forearm.
- Update `HANDOFF.md` with the changed function, sample input, expected and observed results, calibration assumptions and untested cases. Push a topic branch and open a draft PR. Never upload firmware or drive hardware without explicit permission.
