# Full Robotics Upper

Seven groups share one Kinect v2 solution and one 19-channel Arduino Mega controller. **Open [KinectRig.sln](INTEGRATED%20RIG/KinectRig.sln)** in Visual Studio with .NET desktop development and the .NET Framework 4.8 targeting pack. Build the Debug configuration. See the [operator guide](INTEGRATED%20RIG/README.md) for the synthetic preview and live setup.

## Where to edit

Open [the integrated modules](INTEGRATED%20RIG/src/Rig/individual-parts) and choose your folder. The separate top-level submissions are reference snapshots. Changes there do not reach the integrated build. The original nested wrist repository stays local, with its source copied into RIGHT WRIST/Reference.

| Group | Folder | Example branch |
| --- | --- | --- |
| Right wrist | RightWrist | right-wrist/thumb-tracking |
| Right elbow | RightElbow | right-elbow/roll |
| Right shoulder | RightShoulder | right-shoulder/pitch |
| Left wrist | LeftWrist | left-wrist/yaw |
| Left elbow | LeftElbow | left-elbow/flexion |
| Left shoulder | LeftShoulder | left-shoulder/roll |
| Whole neck | Neck | neck/head-mix |

## Work together in Visual Studio

1. Accept the invitation and clone this repository once into a short path such as C:\Rig. Open the integrated solution.
2. Switch to main and pull. Create a new branch from main for each change. Use a unique name if two people work on the same part.
3. Edit your module. Coordinate changes to shared tracking, Form1, project files, the seed profile or firmware with the other groups first. Keep channel order, limits and pins consistent across C# and firmware.
4. Build both projects and check the synthetic preview. Record what you tested. Hardware tests require explicit authorization. Verify the right arm first.
5. In Git Changes, review the diff, stage only your files, commit staged changes and push the branch. On GitHub open a pull request into main. Ask a teammate to review and merge it.
6. After merging, everyone switches to main and pulls. If still working on a branch, commit your work first, fetch and merge origin/main into your branch. Resolve conflicts together and rebuild before pushing.

A push to a branch leaves main unchanged. When two groups change different folders, Git can usually combine their work automatically. Never force-push main or replace the project with a ZIP.
