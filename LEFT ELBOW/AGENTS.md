# LEFT ELBOW group instructions

Read the repository `AGENTS.md`, `README.md`, `CONTRIBUTING.md` and this folder's `HANDOFF.md` first. Paths below are relative to this folder.

- Work on the standalone submission here. This is a source-only submission. Identify the host project used for testing. Start at `Form1.cs`.
- Distinguish elbow outputs from shoulder and base calculations in the same form. Document the mapping from standalone ElbowServoControl.ino commands to joint angles.
- Integrated channels are 13–14, pitch and roll. Treat the shared module as a reference during standalone work. Leave porting and shared firmware changes to the integrator assigned to the PR.
- Hold a fixed elbow bend while moving the shoulder. Report any change in bend and any coupled roll movement.
- Update `HANDOFF.md` with the changed function, sample input, expected and observed results, calibration assumptions and untested cases. Push a topic branch and open a draft PR. Never upload firmware or drive hardware without explicit permission.

For the separate integrated rig maintained by KillWasHere, use [the one-way import](Incoming/README.md). Do not copy their entire rig or replace the local Form1.cs with an integrated module. The incoming snapshot is a review artifact. Keep changes to it reproducible from the pinned upstream revision.
