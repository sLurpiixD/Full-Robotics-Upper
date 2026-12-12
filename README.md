# Full Robotics Upper

Seven groups share one Kinect v2 solution and one 19-channel Arduino Mega controller. **Each group submits its own code. The integration team ports the change into the shared robot and tests it before merging.**

## Start here with an AI assistant

Open the entire clone and give your assistant this prompt. Replace RIGHT WRIST with your folder name.

> Read the root AGENTS.md, README.md and CONTRIBUTING.md, then RIGHT WRIST/AGENTS.md and RIGHT WRIST/HANDOFF.md. Check the current branch and summarize our scope, entry point and pending tests before editing. Work only on our standalone component unless explicitly assigned integration. Update our handoff when done.

**Integration lead is unassigned.** The right wrist group maintains its wrist submission. Repository ownership does not assign responsibility for combining the robot. The person taking a PR should read [the shared handoff](INTEGRATED%20RIG/HANDOFF.md).

## Submit a change in Visual Studio

1. Accept the repository invite. Clone once into a short folder such as `C:\Rig`. Before each task, switch to `main`, pull, then create a branch using the examples below.
2. Edit your standalone folder. If your group has its own project elsewhere, copy only the changed source and required assets into the existing folder. Keep its current layout. Leave out ZIPs, backups, generated binaries and nested Git repositories.
3. Test your part. In Git Changes, inspect the diff, stage the intended files, commit and push your branch. Open a **draft pull request** to `main` and fill in the template. Name the agreed integrator in the PR. If unassigned, leave it in draft and ask the team who will take it.
4. The integration team adds the port to the same branch. Coordinate before editing it again. Once merged, switch to `main` and pull. Start each new task on a fresh branch.

## Group responsibilities

| Group | Standalone submission folder | Integrated module | Branch example |
| --- | --- | --- | --- |
| Right wrist | `RIGHT WRIST/Reference` | RightWrist | right-wrist/thumb-tracking |
| Right elbow | `RIGHT ELBOW` | RightElbow | right-elbow/roll |
| Right shoulder | `RIGHT SHOULDER` | RightShoulder | right-shoulder/pitch |
| Left wrist | `LEFT WRIST` | LeftWrist | left-wrist/yaw |
| Left elbow | `LEFT ELBOW` | LeftElbow | left-elbow/flexion |
| Left shoulder | `LEFT SHOULDER` | LeftShoulder | left-shoulder/roll |
| Whole neck | `WHOLE NECK` | Neck | neck/head-mix |

The integration team maintains [the compiled modules](INTEGRATED%20RIG/src/Rig/individual-parts), the shared UI, tracking, servo profile and firmware. The separate local `RIGHT WRIST/Lobotics` repository is ignored here.

**Example.** If Right Elbow submits a new angle formula in `RIGHT ELBOW`, the robot still uses the old formula until the integrator ports it to `RightElbow`. Supply one sample pose and expected angle so both versions can be compared.

## Review and build

Read [the integration checklist](CONTRIBUTING.md) and [AI instructions](AGENTS.md). Open [KinectRig.sln](INTEGRATED%20RIG/KinectRig.sln) with Visual Studio, .NET desktop development and the .NET Framework 4.8 targeting pack. See the [operator guide](INTEGRATED%20RIG/README.md) for preview setup.

Use pull requests and one teammate review. Folder assignments and checks guide the team. They do not prevent direct pushes on the current private plan.

## Left Elbow submissions from a separate repository

This repository is the central project. The right wrist group maintains its wrist code. A separately assigned integrator handles the combined robot. Left Elbow can submit their [existing integrated solver](https://github.com/KillWasHere/robotics-kinect-rig) through [the one-way import guide](LEFT%20ELBOW/Incoming/README.md). The incoming copy is for review only. Pull approved changes from this repository. Never mirror the repositories.
