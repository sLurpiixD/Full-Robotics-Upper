# LEFT WRIST group instructions

Read the repository `AGENTS.md`, `README.md`, `CONTRIBUTING.md` and this folder's `HANDOFF.md` first. Paths below are relative to this folder.

- Work on the standalone submission here. Open `LeftWristCode/Kinect V2 Joint Tracking/KINECTTOUCH.sln`. Start at `LeftWristCode/Kinect V2 Joint Tracking/kinecttouch/Form1.cs`.
- Use the left elbow, wrist, hand, hand tip and thumb. Document how flexion and deviation map to pitch and yaw. Verify direction on this side independently.
- Integrated channels are 17–18, pitch and yaw. Treat the shared module as a reference during standalone work. Leave porting and shared firmware changes to the integrator assigned to the PR.
- Compare flexion alone with deviation alone. Include a pose where the hand tip contradicts the palm direction and record validity.
- Update `HANDOFF.md` with the changed function, sample input, expected and observed results, calibration assumptions and untested cases. Push a topic branch and open a draft PR. Never upload firmware or drive hardware without explicit permission.
