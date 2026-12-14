# Shared rig handoff

## 2026-12-12 · Baseline and responsibilities

**Integration lead is @Jiii0.** Assign incoming submissions to @Jiii0 for porting, testing and merge coordination. Have another teammate review changes authored by @Jiii0. The right wrist group supplies wrist code and test cases.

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

### Follow-up · right wrist guarded geometry

- Integrated the repo right wrist's safety logic into the master wrist rather than replacing the module. The repo version needs the thumb, has no angle filter and lacks the `TryCaptureNeutral`/`RestoreNeutral` hooks the calibration library calls, so a straight revert would lose master behaviour and fail to compile.
- Kept from master: mirrored left-wrist frame, 60/40 palm-tip blend, no thumb, One Euro pitch/yaw filters, `*Observed` eligibility, calibration hooks.
- Ported from the repo: fingertip/palm agreement gate (tip dropped below 0.85, hold below 0.94 on a foreshortened hand), and finite-value rejection for the forearm/palm/tip vectors and the angles. No `ServoOutputGuard` dependency is introduced; the finite check is local.
- Other parts: no change. The master working copy is authoritative and was not mirrored over.
- Build: `msbuild KinectRig.sln /m:1 /p:Configuration=Debug` built both EXEs from a copy of the master folder. Hardware unchanged and untested.

## 2026-12-14 · Right wrist port for [PR #9](https://github.com/sLurpiixD/Full-Robotics-Upper/pull/9)

Submitted for Jiii0's integration review. See [group handoff](../RIGHT%20WRIST/HANDOFF.md), reference 6f0feae and port 8fc66f4. Pending review and merge.

- Channels 15/16 retain D37/D38 in the shared rig. Use a straight hand with visible thumb and tip to capture the new wrist frame. Old wrist offsets are skipped. Check any custom remap before enabling motion. The profile and runtime bounds are 40–160 and 72–130 degrees, with 90/90 default neutral.
- Both Debug projects built with 0 errors and 9 warnings. Windows PowerShell tests/RightWrist.ps1 passed against both executables in separate processes. Tested defaults, current seed and, separately, the previous seed. Neutral gave 90/90 and +20° pitch gave 70/90 as expected. Loss and recovery of the thumb rejected and restored the paired solve. Other channels stayed unsolved in the isolated module test.
- Live preview, combined right-arm checks, firmware compilation and hardware travel still need verification. No COM port, firmware upload or servo motion was used.
