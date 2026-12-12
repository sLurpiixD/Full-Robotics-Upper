# tools\derivation — FK first, then the IK derived from it

**System: S5 Arm Geometry & IK.** This folder is the S5 gate: it proves the arm
equations, not the servo mapping (S6), the transport (S7) or the UI (S1/S2). Run it
after any change to a part module, a chapter or `ik_calc.py`.

The order matters. The inverse is only as trustworthy as the forward model it is
checked against, so the forward model comes first and is stated from the
**gimbal**, not from the solver. Then the inverse is derived by vector analysis
and round-tripped against it.

Nothing here is on the build path: no EXE, no `.csproj`, no `tools\math` import
at run time except the read-only cross-check in `verify.py` part 0.

The servo layer is not derived here. Chapter `08` and the read-only `Servo config`
folder it becomes in the equation model are S6/S9: the servo-config round-trip and
`model selftest` gate those, not `verify.py`.

The neck is not a serial chain, so it gets its own forward model and its own gate.
`neck.py` holds the five-servo differential as chapter `11 - Neck IK` derives it,
and `verify_neck.py` sweeps it in seven families (quaternion round trip, bone
inverse, stage round trip, saturation order, face cone, series residual, and the
spherical form with its radius-is-the-lean-only check):

    uv run --project tools/math python tools/derivation/verify_neck.py

The same five offsets also have a drawing: `neck_mech.py` normalises the
mechanism to the Neck -> Head span (F_13 = 1, one stage = 0.5, lever = rod =
sqrt(2)/4), puts the plates where the solver says they are, and solves each horn
from its rigid rod in closed form. It reads the rig's own remap, soft travel and
neutral out of `Default Configs\Servo\Main Rig.xml`, so a clamp the profile
imposes is reported rather than quietly drawn. `verify_neck_mech.py` is the gate,
ten sections (A-J) from the neutral closure to evaluating the emitted Desmos text
against the model, and `neck_mech.py --desmos <path>` regenerates
`MATH DOCS\Finalized MathDocs\neck-mechanism-parametric.txt`:

    uv run --project tools/math python tools/derivation/verify_neck_mech.py
    uv run --project tools/math python tools/derivation/neck_mech.py --desmos "MATH DOCS\Finalized MathDocs\neck-mechanism-parametric.txt"

The drawing is also compiled into the two shipped equation models, and that is
generated text too, never typed: `neck_mech.py --model ik|fk` emits the
`folder "Neck mechanism"` block in the app's own dialect (one text, two anchors:
`J_Neck -> J_Head` for the inverse, `F_Neck -> F_Head` for the forward), and
`apply_neck_mech.py` splices it by folder name and adds the input rows the block
needs. Section J then scores the block that is in the file against
`build_from_channels`, so a stale splice fails the gate:

    uv run --project tools/math python tools/derivation/apply_neck_mech.py --check
    uv run --project tools/math python tools/derivation/apply_neck_mech.py --write   # the seed
    uv run --project tools/math python tools/derivation/apply_neck_mech.py --live    # the library

`check_model_text.py` is the same idea for the arm rows: it evaluates the shipped
`ik-default.txt` shoulder folder and the shipped `fk-default.txt` wrist folder
(rules, piecewise cases and all) and scores them against `fk.py`, so an
expression edit is checked before a build:

    uv run --project tools/math python tools/derivation/check_model_text.py

```powershell
uv run --project tools/math python tools/derivation/verify.py
```

## The method — forward, then inverse, then round trip

One recipe, used for every equation here and the one to use for a new one:

1. **Write the forward chain from the hardware**, in the physical joint order, with
   unit links. Not from an existing solver — from the mechanism.
2. **Sweep the angles and build points.**
3. **Keep only the joint positions.** Angle-by-angle comparison is circular; positions
   are what a Kinect actually hands you.
4. **Invert with the derived equations**, one part at a time.
5. **Compare every channel** against what was swept in.
6. **Count the singularities and skip them.** A channel that has no value cannot be
   wrong; scoring it as zero hides the difference between "undefined" and "broken".
7. **Split the sweep by block** so the cost stays linear in the dimensions that matter.

The failure pattern is the diagnosis, and it is worth knowing before the first run:

| Pattern | Means |
| --- | --- |
| every channel off, both sides | a sign or a zero reference in the forward chain |
| the frame-invariant channels exact, the torso-relative three wrong | the torso frame is not being applied |
| one block wrong, the rest exact | the handover frame between blocks, not the maths |
| correct everywhere except near a limit | a real singularity, or a guard triggering early |
| correct at one roll, drifting with pitch or yaw | the roll reference plane is wrong |

Every row in that table happened here, and the third section below is what each one
cost.

## The chain

```
ShoulderPitch -> ShoulderYaw -> ShoulderRoll -> ElbowPitch
              -> ElbowRoll -> WristPitch -> WristYaw
```

Proximal to distal, which is also the servo order per part (`AGENTS.md` §9:
L shoulder 3/4/5, L elbow 6/7, L wrist 8/9). Split the way the parts are:

| Part | Joints | Servo, left / right |
| --- | --- | --- |
| Shoulder | pitch, yaw, roll, elbow pitch | 3/4/5/6 · 10/11/12/13 |
| Wrist | elbow roll, wrist pitch, wrist yaw | 7/8/9 · 14/15/16 |

`fk.py` builds a serial chain that **carries its axes**: joint *k* turns about
`R_{k-1} k̂`, where `R_{k-1}` is everything proximal. That is what the hardware
does — the wrist axes ride on the forearm — and it is what makes roll a pure
twist about the upper arm instead of an absolute angle that moves whenever the
arm swings.

**Links are unit length.** The program normalises every segment before reading a
direction, so a unit arm is exactly the model the inverse sees; real lengths
would only multiply through and cancel.

**Neutral frame** is right-handed with the axes named after the parts:
`x = r` (toward the right shoulder), `y = f` (out of the chest), `z = u` (up).
At zero the arm points along `f`, the elbow plane along `r`.

## The IK derivation

### Shoulder pitch and yaw

Roll turns about the arm, so it cannot move the arm. Pitch and yaw alone decide
the direction:

```
n = R_pitch(p) R_yaw(-sigma y) f
  = sigma sin(y) r  +  cos(y) cos(p) f  +  cos(y) sin(p) u
```

Read the components off the measured `n`:

```
n . r = sigma sin(y)   ->  y = asin(sigma * n.r)
n . f = cos(y) cos(p)  ->  p = atan2(n.u, n.f)
n . u = cos(y) sin(p)
```

The second line needs `cos(y) > 0`. At `|y| = 90` the arm lies on the lateral
axis, `n` stops carrying pitch, and the pair is genuinely singular — which is
why the program stops yaw at `YAW_LIMIT = 88`.

### Shoulder roll

Roll is a twist of the elbow plane, so it needs a reference plane and a measured
one.

**Reference** — the lateral axis carried by pitch and yaw but *not* by roll:

```
h0 = R_pitch R_yaw r = cos(y) r - sigma sin(y) (cos(p) f + sin(p) u)
```

**Measured** — the elbow hinge is perpendicular to both the upper arm and the
forearm. With `f = Rot(hinge, ep) n` and `hinge . n = 0`,

```
n x f = sin(ep) * hinge
```

so for a bent elbow the measured hinge is `normalise(n x f)`, and

```
r = signedAngle(h0, normalise(n x f), n)
```

What the reference buys, precisely — the obvious version of this paragraph is
wrong. `signedAngle` projects both arguments onto the plane normal to `n`, and

```
proj_n(r) = r - n (n.r) = cos(y) * h0
```

so the torso's lateral axis gives the correct roll **angle** too, wherever
`cos(y) != 0`. Part A2 measures the two forms 1.1e-13 degrees apart across the
whole sweep. What the carried form actually buys is the hinge **vector**:
`rodrigues(n, roll) r` keeps a component along `n` (up to 0.996 in the sweep), and
an off-normal hinge corrupts the elbow pitch by up to 18.2°. At `|y| = 90` the
naive projection collapses to 4.7e-16 while `h0` stays defined.

So: the reference is needed as a *direction*, not as an *angle*.

### Elbow and wrist

`ep = signedAngle(n, f, hinge)`, with the hinge carried by the roll.

### Elbow and wrist

`ep = signedAngle(n, f, hinge)`, with the hinge carried by the roll.

The wrist is the standalone 2-DOF direction model of chapter 06. It does not
use the hand plane:

```
f = unit(Wrist - Elbow)
z = unit(Tip - Wrist) or unit(Hand - Wrist)
s0 = unit(Thumb - z (Thumb . z))
s = shortest_rotation(z -> f) s0
n = unit(f x s)
pitch = atan2(z.n, sqrt((z.f)^2 + (z.s)^2))
yaw = atan2(z.s, z.f)
wp = -pitch, wy = yaw
```

The hand-direction gates are the hand/tip length bands, the 0.85 tip/hand
agreement, the 15 mm thumb side, `z.f > -0.95` and the rotation denominator.

The elbow roll is the residual after the wrist pair is removed:

```
pre = [h, f x h, f]
x1 = h cos(wy) - f sin(wy)
z1 = h sin(wy) + f cos(wy)
zeroZ = (f x h) sin(wp) + z1 cos(wp)
sZero = shortestRotation(zeroZ -> f) x1
er = signedAngle(h, side, f) - signedAngle(h, sZero, f)
```

No hand plane, no expanded/flat gate. Forward kinematics uses the same 2-DOF tail:

```
side = Rotate(hinge, fore, er)
normal = f x side
handDir = (f cos(wy) + side sin(wy)) cos(wp) - normal sin(wp)
```

## What the verification found

Twelve parts, all run in a **rotated and translated** torso frame, so the IK has
to recover the frame from the spine and shoulder points instead of trusting the
axes it was written with.

The default grid is compact and finishes in about twenty seconds; `--full` walks
the same checks at 15°/5° resolution and takes minutes. Both are reported below.

| Part | Question | Result |
| --- | --- | --- |
| 0 | Is the gimbal chain the chain the shipped solver inverts? | yes, **5.6e-16** over 21 870 frames |
| F | Does the split chain equal the whole chain? | yes, **1.8e-15** over 5 832 cases |
| G | Is the torso frame the one global reference? | yes, **0.00e+00** vs `torso_axes` |
| S | Shoulder block alone: 4 angles from 3 points | **2.4e-13** over 2 520 cases |
| T | Elbow block alone, from a fixed entry frame | **3.4e-13** over 1 176 cases |
| U | Wrist block alone: 2 joints, 2 angles | **4.0e-13** over 1 295 cases |
| H | Historical four-point plane: `er`, `wp`, `wy`, inverse coordinates | **4.7e-13°** over 2 150 cases, both sides |
| H | Expanded/flat hand gate | open passes; closed (ext 0.16) and curled (flat 0.27) reject |
| I | Standalone 2-DOF wrist and residual elbow roll | **wp 3.98e-13°, wy 1.48e-12°, er 1.48e-12°**, 2 105 valid, 45 singular held |
| A | Roll held fixed, pitch and yaw swept | **2.8e-13** worst, 4 rolls × 468 cases |
| A2 | Does the roll need the carried reference? | angle no, hinge vector yes |
| B | Where does roll stop being observable? | error tracks `1/sin(elbow bend)` |
| C | Wrist angles, through the whole chain | **8.5e-13** over 5 292 cases |
| D | All seven joints, whole chain | **1.4e-13** over 1 944 cases |
| E | Are the derived equations the gimbal? | yes, **1.3e-15** |

Full grid (`--full`): part 0 over 21 870 frames at 5.6e-16, part A over 9 rolls ×
1 750 cases at 2.8e-13, part C over 35 490 cases at 8.5e-13, part D over 54 000
cases at 1.7e-13.

**Part A is the roll experiment.** Holding `r` at a fixed value and sweeping
pitch −180…180 against yaw −85…85, the constant comes back every time. If the
reference plane were wrong the recovered roll would drift with pitch or yaw and
the failure would show as a pattern — it does not.

**Part B is the honest half.** Exact arithmetic recovers the roll at any bend,
but 1 mm of joint noise does not:

| elbow bend | bend sine | roll shift from 1 mm |
| --- | --- | --- |
| 0.5° | 0.0087 | 12.73° |
| 2° | 0.0349 | 3.15° |
| 5° | 0.0872 | 1.28° |
| 8° | 0.1392 | 0.81° |
| 20° | 0.3420 | 0.35° |
| 90° | 1.0000 | 0.09° |
| 179° | 0.0175 | 3.11° |

The shift times the sine is roughly constant (~0.11° · mm⁻¹), so the error is
`~0.11 / sin(bend)` degrees per millimetre: a 12× blow-up at half a degree of
bend. That is why the program holds the roll below an 8° bend rather than
trusting it, and why the fold-back side fails too (`n x f` vanishes at both
0° and 180°).

## Three forward models, one arm

The chain is written twice, on purpose. `fk_arm` runs all seven joints through
one `Chain`; `fk_arm_split` runs them as three sub-chains joined at the frames a
real mechanism hands over:

| Block | Joints | Servo L / R | Hands over |
| --- | --- | --- | --- |
| Shoulder | pitch → yaw → roll → elbow pitch | 3/4/5/6 · 10/11/12/13 | `entry`: x on the hinge, z on the upper arm |
| Elbow | elbow pitch → elbow roll | 6/7 · 13/14 | `after_er`: the forearm frame |
| Wrist | wrist pitch → wrist yaw | 8/9 · 15/16 | the hand frame |

Part F pins them together at 1.8e-15, and the cost is the reason to keep both: a
joint can only be informed by the angles proximal to it, so the shoulder block is
swept over `(p, y, r, ep)` with no wrist dimension to multiply through, and the
wrist block over `(wp, wy)` alone:

| Block | Swept over | Dims | Measured rate |
| --- | --- | --- | --- |
| Shoulder | `p, y, r, ep` | 4 | 0.8 k cases/s |
| Elbow | `ep, er, wp, wy` | 4 | 1.0 k cases/s |
| Wrist | `wp, wy` | 2 | 1.7 k cases/s |
| Whole chain | all seven | 7 | 0.5 k cases/s |

Splitting one 7-dimensional sweep into a 4-, a 4- and a 2-dimensional one is what
keeps the compact grid at twenty seconds instead of an afternoon — and the last
row is the same grid at full dimension, which is why it is the slow one.

### The global reference

The single frame all three blocks resolve into is the torso frame, built by
Gram-Schmidt from the captured spine and shoulder points:

```
down = unit(spine_mid - spine_shoulder)
line = (shoulder_r - shoulder_l) - down * ((shoulder_r - shoulder_l) . down)
fwd  = unit(line x down)          out of the chest, level
up   = -down
lat  = fwd x up                   toward the right shoulder
```

Part G tests this as a reference and not as an assumption:

| Claim | Measured |
| --- | --- |
| orthonormal | 2.2e-16 |
| right handed (`det = +1`) | 4.4e-16 |
| identical to `ik_calc.torso_axes` | 0.00e+00 |
| turns with the body (`Q · frame`) | 2.1e-15 |
| angles unchanged by moving the body | 5.7e-14 |
| whole vs split vs shoulder block | 0.00e+00 |

The last row is the point: the split chains do not merely *accept* the same
angles, they produce bit-identical ones, because each block reads the same
torso-derived frame rather than carrying its own. An arm is a set of angles
relative to the body, and the torso frame is what "relative to the body" means.

## The first run failed, and that was the point

Before part 0 existed, part A failed on pitch, yaw and roll at up to 179° while
`elbowPitch`, `elbowRoll`, `wristPitch` and `wristYaw` were exact to 1e-14.

That split is the diagnosis: the four exact channels are all defined *relative*
to the measured arm (hinge, forearm, hand), so they are frame-invariant. The
three that failed are the only ones that reference the torso frame. The fault
was in `fk.py` — `fk_arm` accepted a `frame` argument and never applied it, so
the arm was built in neutral axes and dropped into a rotated body. One-line fix
(`Chain(frame)` instead of `Chain(AX)`); the IK derivation was not touched,
because it was never wrong.

A test that cannot fail this way is not testing anything. Keeping the rotated
frame in every part is what makes the frame dependence visible.

### The second and third failures

`fk_arm_split` failed part F at **1.40 m** on the hand, and the diagnosis was a
frame convention rather than a sign. The chain's own rotation matrix carries the
limb on **y** (`upper = R·ŷ`); the handover frame `entry` carries it on **z**
(`x` on the hinge, `z` on the upper arm), because that is the convention `pre`
and the hand frame already use. `elbow_fk` read `direction(AX[:, 1])` out of the
*z*-convention frame and got the frame's second column instead of the forearm.
One column index; the positions and the hand frame then agreed to 1.8e-15.

Part T then failed at 90–180° on `ep`, `er`, `wp` and `wy` — but only at
`ep = 0, ±180` and `wp = ±90`. Those are the two real singularities of this
block, not derivation errors:

* `sin(ep) = 0` — the elbow is straight or folded fully back, `n x f` vanishes,
  and the roll plus the elbow sign are both unrepresentable.
* `cos(wp) = 0` — the wrist gimbal lock, where the hand frame stops carrying
  `er` and `wy` separately.

The test now skips and counts them (882 of 2 058 cases on the compact grid)
instead of scoring them, because a channel that has no value cannot be wrong.

## What this does not prove

* **The hardware is not in the loop.** Part 0 shows the gimbal chain equals the
  shipped forward model, and the block and round-trip parts show the derivation
  inverts it. Both could still be a mirror image of the real arm if the sign of a
  servo axis is backwards. Only the robot can settle that, and the servo `Min
  remap` / `Max remap` is where such a sign lives.
* **Zero references differ.** Doc 2's neutral is the arm hanging down; this
  model's is the arm pointing forward (`p = 0` → `n = f`). That is 90° of pitch,
  absorbed by the remap. Zeroes are a convention; the rotation structure is what
  had to match.
* **No banding, clamping or continuity.** `ik.py` is the pure derivation. The
  shipped solver adds the `YAW_LIMIT`/`WRIST_LIMIT` clamps and the smoothstep
  bands; those belong to the deployment layer, and
  `MATH DOCS\Finalized MathDocs\09 - Verification.md` §6 lists where they differ
  from the Python.
* **Link lengths are assumed equal to 1 and exact.** Real bone lengths vary and
  are estimated; `tools\math` handles that, this does not.
* **The elbow branch is fixed by assumption.** An elbow that bends the other way
  returns `(r + 180, -ep)` for the same joint positions — same arm, different
  numbers. `MATH DOCS\Finalized MathDocs\04 - Shoulder IK.md` §6 records that
  ambiguity, and the physical `ep >= 0` limit is what resolves it.

## Placeholder verification

`placeholder_sweep_check.py <csv> [<csv> ...]` reads the rows the placeholder
writes with `verify poses`, `verify sweep`, `verify all` or `sweep record`, and
re-solves the same bodies with this folder's own oracle. One row carries the
sixteen joints, the seven angles per side the body was built from, the three neck
angles it asked for, the C# solved channels, the C# forward rebuild
(`fw_le/lw/lh`, `fw_re/rw/rh`), the five neck channel offsets and the decomposed
neck angles. From that it reports:

| Leg | Meaning | Tolerance |
| --- | --- | --- |
| P1 | C# channels vs `ik.solve` | 1e-3 deg |
| P2 | `ik.solve` vs the pose's own angles | 1e-3 deg |
| P3 | `fw_*` vs the row's joints | 1e-4 m |
| P4 | `ik.solve` angles through `fk.fk_arm` vs the row's joints | 1e-4 m |
| neck | `neck.bone_angles` + `neck.solve` vs the C# angles and five channels | 1e-3 deg |

`ik.solve` is the shipping wrist path: `hand_direction.frame` for the 2-DOF pair
and `hand_direction.elbow_roll` for the residual. `solve_hand_plane` and
`solve_hand` above it are the chapter-06A history the block tests still call; they
are not what the arm does.

Rows are classified by the C# that wrote them, and the kind is trusted here:
`ideal`, `noise`, `pose` and `path` are scored; `band` (a wrist channel inside its
blend band), `guard` (a documented gate, or a row where the solver held a
channel) are counted and never scored; `live` is measured and never scored. Exit code
0 means every scored value is inside tolerance **and** the counts printed; a file that
carries only captured frames prints `MEASURED` and returns 0, because there is nothing
there to pass or fail.

Two limits this checker reports rather than hides:

* **A bent wrist's hand point.** The shipping forward chain draws the 2-DOF wrist
  with the elbow hinge standing in for the palm side, exact only near a straight
  wrist; the hand point then misses by up to 0.15 m. It is scored at the elbow and
  the wrist joints always, and at the hand point only when the wrist is straight.
  Changing the drawing model is a chapter 06 change with its own `verify.py` run.
* **The neck seam at a heading of exactly 180 deg.** The five-channel map clamps
  the yaw and then applies its direction sign, so +180 and -180 land at opposite
  ends. The checker folds the seam onto the C# representation; a head that points
  exactly backwards is the only place it matters.

`placeholder_diagnose.py <csv> [...]` reads the same rows and prints the analysis:
inventory, per-leg percentiles, per-part statistics, outliers per channel, a rank
correlation of each channel's error against the pose angles, a duplicate-pose
determinism check, the held-row census, and (with `--slices`) the 2-D tables.
`--html <path>` writes the same report as a page with controls - part, column and
row axis, pinned angles, and an error / X / Y / Z switch, so the sweep can be read
in coordinates.

**Inside the app.** That page is not the one the app shows: the Diagnostics tab is a
designer page with its own WebView2 and its own table renderer, and it reads
`diagnostics.json` - the sidecar `--html` writes - so the analyser is the only thing
that parses a CSV and the page is only a renderer. The tab runs this script itself,
with the CPython and numpy shipped in `bin\Demos\tools\python`: **Analyse folder** is
`--html <exe>\test\verify\diagnostics.html` over every CSV in that folder, and
`diag analyse` is the same call. Every control has a verb (`diag part`, `diag analysis`,
`diag axes`, `diag pin`, `diag mode`), so the whole reading is reachable from the
terminal.

**Live capture.** The final build records real frames instead of synthetic ones:
`diag capture <seconds>`, or **Capture and analyse**, writes `live-<time>.csv` with the
same header, one row per ten solved frames. Its `kind` is `live`, and its
`exp_*` and `len_*` cells are empty because a camera frame has no intended pose. The
checker never scores those rows: it prints the C#-versus-oracle distribution (mean,
p95, max) instead, and the page shows the same numbers under `Live capture`. A zero
there would have read as an expectation and scored the solver against a made-up pose.

`placeholder_slices.py` holds the table itself: `slice_tables(cells, part, cols,
rows, holds)` pins whatever you give it and prints one table per remaining
combination, so the same call scales from one cell to the whole recorded grid.

Rows also carry the nine link lengths (`len_*`). The arm solves directions, so the
`link-lengths`, `link-scale` and `link-and-elbow` sweeps resize the body and assert
the same angles: a length that moves an angle is a coupling bug, not tolerance.
The resized body is a distortion probe for the points - it is not a model of what
a depth sensor does to a limb.

## Where this is used

This folder is the gate for the arm maths: `verify.py` is what a maths change is
judged by, and it verifies **S5 only** — an angle that reaches a servo still has to
pass the S6 config round-trip and the S7 protocol/pin parity check. The equations it verifies are written up in
`MATH DOCS\Finalized MathDocs\` — chapters `04`, `05` and `06` are the three
parts, `07` the bounds and bands — and chapter `10` maps each chapter to the C#
module that implements it, with the order to rewrite them in.

Lean (`tools\lean`) is the **last option**, not a step in the workflow: it is for
an identity that has to be closed symbolically rather than sampled, it is off the
build path, and it is never the gate a change is judged by. A failure here is the
signal; a Lean note is a footnote.
