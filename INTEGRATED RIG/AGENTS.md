# Integrated rig instructions

Read the repository AGENTS.md, README.md, CONTRIBUTING.md and local HANDOFF.md. Integration is a separate assignment. Neither repository ownership nor wrist work assigns this role.

1. For a submission, identify the PR, assigned integrator and standalone handoff. If no one is assigned, document the proposed port and leave the PR in draft until someone takes responsibility. An explicit integration request authorizes work on the requested port.
2. Compare the group change against its base. Match the group to `src/Rig/individual-parts` using the root table. Trace `src/Rig/22_RigSolver.cs` and verify the source is included by both projects. Keep the single shared UI, sensor pipeline and serial controller.
3. Check channel order against `src/Rig/00_RobotConfig.cs`. Review `src/Rig/ServoOutputGuard.cs`, the seed profile and the Mega sketch for any mapping or loss-handling changes. Keep channel validity and calibration evidence reproducible.
4. Build `KinectRig.sln` in Debug and compare the group's example against the synthetic preview where possible. Check unrelated channels and right-arm interactions. Do not activate hardware without explicit authorization.
5. Record the port, test results, limitations and reviewer in HANDOFF.md. Keep the port in its own commit on the submission branch and request a teammate review.
