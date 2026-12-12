# Shared rig handoff

## 2026-12-12 · Baseline and responsibilities

**Integration lead is unassigned.** Record the person taking each PR in its description. The right wrist group supplies wrist code and test cases.

- Baseline `f8085df` contains all seven modules and a 19-channel Mega sketch. Standalone changes do not propagate automatically.
- A clean export of that baseline built KinectRig.exe and KinectRigPlaceholder.exe with `msbuild KinectRig.sln /m:1 /p:Configuration=Debug`. Architecture and unused-field warnings remain. This does not verify hardware or standalone project behavior.
- The shared guard handles transient tracking loss. Check wrist landmark swaps and recovery in preview before evaluating physical movement. Preserve the supplied servo profile.
- No new algorithm was ported in this documentation update.

## Next integration

Append the date, PR, assigned integrator, group handoff, port commit, affected channels, expected versus observed values, build and preview results, hardware authorization if applicable, unresolved issues and reviewer. Distinguish a submitted change from a merged and tested port.

## 2026-12-12 · Left Elbow candidate only

See [the submission handoff](../LEFT%20ELBOW/HANDOFF.md). The incoming file is outside both projects. A disposable copy compiled with the candidate substituted. No live solver, profile, shared caller or firmware change was made. Integration lead and reviewer are unassigned.
