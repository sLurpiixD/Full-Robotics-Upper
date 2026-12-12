# Submit a Left Elbow update

The [external group](https://github.com/KillWasHere/robotics-kinect-rig) owns its solver. [Full Robotics Upper](https://github.com/sLurpiixD/Full-Robotics-Upper) is the central project. A teammate with access to both repositories can submit an update. No shared credentials or write access to the external repository are needed.

## Submitter

Start in the root of the central clone with a clean, up-to-date main. Use Git for Windows and PowerShell. The script reads only the committed solver at ALL PARTS CODE/INTEGRATED RIG/src/Rig/individual-parts/LeftElbow/20_LeftElbow-inverse-kinematics.cs. A network fetch downloads Git history locally. Only that solver and source.json are staged for review.

```powershell
git switch main
git pull --ff-only origin main
.\Sync-Parts.ps1 -Part LeftElbow
```

If Git cannot authenticate to the private repository, an authorized Left Elbow member can update their own local main first, then preview from that clone using an absolute path.

```powershell
.\Sync-Parts.ps1 -Part LeftElbow -SourceClone 'C:\Projects\robotics-kinect-rig'
```

Review the diff and any warnings about shared dependencies. If there is an update, repeat the same command with `-Apply` followed by the full revision printed in preview. This creates a new branch and stages two files. Stop on history mismatch or local edits and coordinate with the group. If the snapshot is already current, there is nothing to submit.

```powershell
git diff --cached
git commit -m "Submit Left Elbow solver snapshot for review"
git push -u origin HEAD
```

Open a draft PR in the central repository. Include a sample pose, expected result and relevant upstream dependency changes. Leave the integrator unassigned until a teammate accepts it. Never push a full rig or use a mirror push.

## Integrator

Compare the snapshot with the active solver in the central clone.

```powershell
git diff --no-index -- "INTEGRATED RIG/src/Rig/individual-parts/LeftElbow/20_LeftElbow-inverse-kinematics.cs" "LEFT ELBOW/Incoming/20_LeftElbow-inverse-kinematics.cs"
```

Exit 1 means differences. Review call sites, tracking validity, calibration and units before porting in a separate commit. Follow the [integration checklist](../../CONTRIBUTING.md). A green build of an inbox-only PR does not exercise this file. The existing missing-port warning is expected until integration.
