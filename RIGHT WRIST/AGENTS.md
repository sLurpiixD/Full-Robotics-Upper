# RIGHT WRIST group instructions

Read the repository `AGENTS.md`, `README.md`, `CONTRIBUTING.md` and this folder's `HANDOFF.md` first. Paths below are relative to this folder.

- Work on the standalone submission here. Open `Reference/RightWrist.sln`. Start at `Reference/Kinect V2 Joint Tracking/kinecttouch/IkSolver.cs`.
- Keep the forearm reference separate from the hand direction. Flag uncertain thumb or hand-tip positions and palm-side jumps. Read Reference/AGENTS.md before editing the standalone project. Leave the independent Lobotics checkout alone.
- Integrated channels are 15–16, pitch and yaw. Treat the shared module as a reference during standalone work. Leave porting and shared firmware changes to the integrator assigned to the PR.
- Record a stationary open hand, an isolated bend, then a brief thumb occlusion. Compare the last valid frame with the first recovered one for axis flips.
- Update `HANDOFF.md` with the changed function, sample input, expected and observed results, calibration assumptions and untested cases. Push a topic branch and open a draft PR. Never upload firmware or drive hardware without explicit permission.
