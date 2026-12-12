# From submission to integration

## Group handoff

Push a topic branch to this repository and open a draft PR into `main`. Identify a willing integrator in the PR, then tell them when you are done pushing. Until one is assigned, leave the PR in draft. Link the updated group HANDOFF.md. Include the source file and function, what changed, an input and expected result, and any dependency or wiring changes. Name the test you actually ran. For a source-only submission, say which external project you used to test it.

## Integrator checklist

1. Fetch and check out the contributor's branch. Compare it with the latest `origin/main`. Merge current main into the branch if needed. Resolve shared-file conflicts with the affected groups.
2. Review the algorithm and its coordinate frame, units, signs and valid range. Port only the relevant logic to the mapped module. For firmware or shared tracking changes, review the affected shared files separately. Keep the source submission and integration in separate commits on this PR.
3. In a Visual Studio Developer PowerShell at the Git root, run

   `msbuild "INTEGRATED RIG\KinectRig.sln" /m:1 /p:Configuration=Debug`

4. Run `INTEGRATED RIG\bin\Demos\placeholder\KinectRigPlaceholder.exe` for a synthetic preview. Compare neutral and a known pose with the group's expected values. Check an unrelated channel for regressions. Record any cases that require a sensor or physical rig. Obtain explicit authorization before hardware tests.
5. Push the integration commit. Mark the PR ready, check the build and get one teammate review. For an integrator-authored PR, ask another teammate. Merge only after addressing review comments. Inform the group to pull main.

## What the automated check covers

GitHub Actions builds both integrated Debug executables on pull requests to main and pushes to main. On PRs it warns when a standalone folder changed without its matching module. Shared-only fixes may legitimately trigger that warning. Explain those in the PR. A passing build can still contain an unchanged solver. It does not build the standalone projects, compile Arduino firmware, execute either app or validate motion.

Use the PR workflow even when GitHub allows direct pushes. The only current reviewer mapping is for the right wrist submission. Add other group accounts and an integration reviewer to `.github/CODEOWNERS` once confirmed. Request reviews manually if GitHub does not route them.
