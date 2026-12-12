# tools\math - arm IK calculator

**System: S5 Arm Geometry & IK.** This is the Python oracle for the C# solver: it
proves S5 and says nothing about S6 remapping or S7 transport.

Deterministic reference implementation of the derivation in
`MATH DOCS\Finalized MathDocs\` (chapters `03`–`06`).

It exists so the numbers are computed by numpy instead of by hand, and so the C# solver has
an oracle: on identical input the two must agree to 1e-6.

`
uv run --project tools/math ik_calc.py --check
uv run --project tools/math ik_calc.py --pose c --side both
uv run --project tools/math ik_calc.py --all --json
uv run --project tools/math ik_calc.py --sweep-bend
`

- `--pose a|b|c|d|e` selects a captured pose, `--neutral a|b|c|d|e` the calibration pose
  (default `c`, the pose the app auto-calibrates on).
- `--servo` also prints the 0-180 servo commands; the per-joint `s_j`/`o_j` come from the
  defaults table until the robot is calibrated.
- `--check` asserts frame orthonormality, rotation orthonormality, the angle round-trip, the
  elbow/wrist consistency residuals and the servo range.
- `--sweep-bend` injects a fixed wrist error, sweeps the elbow bend and reports the roll
  estimator's error against the collinearity weight, which is how the 8/25 degree band was
  chosen.

`poses.json` holds the five captures from `bin\Demos\test\screenshots\`. They are the same
values the placeholder replays, so a placeholder screenshot and this table must match.
