# Shared rig handoff

## 2026-12-12 · Baseline and responsibilities

**Integration lead is unassigned.** Record the person taking each PR in its description. The right wrist group supplies wrist code and test cases.

- Baseline `f8085df` contains all seven modules and a 19-channel Mega sketch. Standalone changes do not propagate automatically.
- A clean export of that baseline built KinectRig.exe and KinectRigPlaceholder.exe with `msbuild KinectRig.sln /m:1 /p:Configuration=Debug`. Architecture and unused-field warnings remain. This does not verify hardware or standalone project behavior.
- The shared guard handles transient tracking loss. Check wrist landmark swaps and recovery in preview before evaluating physical movement. Preserve the supplied servo profile.
- No new algorithm was ported in this documentation update.

## Next integration

Append the date, PR, assigned integrator, group handoff, port commit, affected channels, expected versus observed values, build and preview results, hardware authorization if applicable, unresolved issues and reviewer. Distinguish a submitted change from a merged and tested port.

## 2026-12-12 · Selective sync of the latest local rig

- Source: the integration group's working copy (newest edit 2026-12-12 17:09), not a PR. Branch `integration/sync-local-latest`.
- Ported (local was newer): named calibration library and record/restore, drawn readout table, inferred-vs-measured `*Observed` flags, elbow wrist/elbow-orientation roll via `ForearmRoll.cs`, both wrist frames without the thumb, neck forward-facing zero, `elbow`/`thumb`/`neck` console diagnostics, camera/depth visibility gating.
- Deliberately kept from `main` (local had lost them): `ServoOutputGuard`, the Mega watchdog 15 deg/s parking limit, the One Euro 1 Hz velocity smoothing, and the tracking-loss section in `README.md`. The guard is wired back into `Form1.cs` and both project files.
- Affected channels: all 19 through calibration; 11/12 and 13/14 (elbows), 15-18 (wrists), 0-4 (neck), plus every channel through the guard.
- Expected: calibration restores pose and part zeroes without re-posing; an inferred elbow allows its wrist to move but never anchors a neutral; both elbows use the same roll source; a thumb swap no longer flips a palm side; tracking loss still parks at 15 deg/s and resumes at 45 deg/s.
- Observed: `msbuild "INTEGRATED RIG\KinectRig.sln" /m:1 /p:Configuration=Debug` built both EXEs with the existing architecture and unused-field warnings only.
- Preview: not run. No interactive desktop was available to attach the UI console; the synthetic run must be repeated on a workstation.
- Hardware: not authorized and not attempted. No COM port was opened.
- Unresolved: bench-verify both elbow roll directions with the mirror sign, the right wrist 30..-30 remap after the frame change, and a calibration save/apply/restore cycle.
- Reviewer: unassigned.
