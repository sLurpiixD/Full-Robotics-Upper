# Left shoulder module

Solves the PIB 4 left shoulder chain (three servos) from the tracked upper arm
and forearm.

| Channel | Servo | Role |
|---|---|---|
| 8 | L Shoulder Pitch | outermost, elevation in the chest plane |
| 9 | L Shoulder Yaw | swing away from the body, about the torso up the yaw carries |
| 10 | L Shoulder Roll | innermost, twist of the elbow plane about the upper arm |

## Inverse kinematics

`20_LeftShoulder-inverse-kinematics.cs` — `LeftShoulderInverseKinematics.Compute`
then `.Apply`

The angles are absolute: they are read against the torso, never against a
calibration pose, and zero is arms forward, level, straight. Same equations as
`RightShoulder\`; only this part's side and channels are referenced.

### 1. The torso frame

`TorsoAxes.FromBody` builds one frame from the tracked body, and both arms share
it:

```text
down = normalize(SpineMid - SpineShoulder)
line = ShoulderR - ShoulderL, with its down component removed
fwd  = normalize(line x down)      out of the chest, level
lat  = fwd x up                    + toward the right shoulder
up   = -down
```

A torso turn moves all three together, which is what keeps the solve
torso-relative instead of camera-relative. `Outward(left)` is `-lat` on the left
arm and `+lat` on the right: one axis per arm, pointed away from the body.

The old module normalized per side instead — `side = ShoulderL - ShoulderR` on
the left, the opposite of that on the right — which flips handedness between the
arms. With that frame the same symmetric pose read +4° of shoulder yaw on the
left and +175° on the right.

### 2. Yaw, the inner joint

```text
yaw = asin(u . outward)        -90..+90, + is away from the body
```

The pitch turns about `lat` itself, so it leaves the lateral component of the
upper arm `u` untouched: the component along `outward` is the yaw and nothing
else. `asin` is one-to-one on that quarter turn, so a direction gives one yaw,
with no branch to choose and no second solution.

### 3. Pitch, the outer joint

```text
pitch = atan2(u . up, u . fwd)     0 = level forward, +90 = straight up
```

Once the yaw is known the arm lies in the plane spanned by `fwd` and `up`, and
the pitch is its elevation in that plane. `atan2` keeps the quadrant, so an arm
behind the body reads ±180 instead of folding back onto 0.

Both angles are absolute, so the channel carries the angle itself and the mechanical
constant lives in the servo's remap (`Min remap`/`Max remap`), not in the math.

### 4. Roll

The bone geometry gives no twist of the elbow plane, so the twist is measured
against a reference the servos carry:

```text
hinge_ref = R_lat(pitch) R_up(swing) lat      the 0° elbow plane
swing     = +yaw on the left, -yaw on the right
roll      = signed angle hinge_ref -> (u x f)/|u x f| about u
```

Carrying the reference by the same two rotations the servos make is what lets the
elbow plane close exactly, and it is what makes the roll a pure internal
rotation. A world-fixed axis would turn every shoulder swing into a fake roll.

The measurement is multiplied by the elbow-bend gain, smoothstep between sin 8°
and sin 25° of `|u x f|`. At gain 1 the measured roll is kept; as the gain falls
the roll is scaled toward the calibration zero, so a parallel arm settles to 0.
A folded arm is the exception: at the low end it holds its previous roll.

### 5. Bounds and holds

The chain has one singularity: the arm on the lateral axis. Two explicit bounds keep the
decomposition away from it instead of letting it reach the step.

```text
yaw   = clamp(asin(u . outward), -88, +88)
pitch = pitch_measured + w * wrap180(pitch_prev - pitch_measured)
        w = smoothstep((|yaw| - 80) / 8)
```

- **Yaw** stops at ±88°. At ±90 the arm lies on the lateral axis and the pitch has no
  direction left to read, so the swing is reported just inside it: the cards, the 3D
  overlay and the servo all see the bounded angle, not the raw `asin`.
- **Pitch** is the authoritative angle. It is read from the direction and only eased
  onto its last good value as the swing approaches the bound (`PitchHeld` once
  `w = 1`), so it is continuous across the band rather than frozen at a threshold.
- **Roll** uses the bend gain (§4), reported as `RollConfidence` 0..1. A
  parallel arm is released to the calibration zero and written; a folded arm at
  the gate holds (`RollHeld`).

Past the lateral axis there is no pitch-outer decomposition left, so the pair must flip
branch (`yaw -> 180 - yaw`, pitch by 180°). The bound decides *where* that happens; it
cannot remove it.

Everything except the folded roll hold is written every frame. The parallel
release is written too, even at gain 0, so the remap sees the zero.
`DesiredHinge = R(hinge_ref, u, roll)` is exported to the elbow module, which has
to bend about the axis the arm really has.

### 6. Writing the channel

`ApplyAbsolute` stores the joint angle itself, picking the 360° branch nearest the
previous value. `RobotConfig.ToServo` then runs the two stages the Servo Control grid
edits: the `Min remap`/`Max remap` map onto 0…180, then `Servo min`/`Servo max` hold
the result inside the travel that joint may use. A joint past its remap saturates
rather than being clipped, so the cards always print the real angle.

## Forward kinematics

`21_LeftShoulder-forward-kinematics.cs` — `LeftShoulderForwardKinematics.Apply`

Applies chain axes 0–2 to the arm chain: shoulder, elbow, wrist and hand points
plus the carried joint axes, in the order pitch, yaw, roll.

The chain frame is built at the reference pose, and the arm angles are absolute,
so `IkSolver` subtracts that pose's own angles (`ChainFrame.Reference`) before
walking the chain. The reconstruction is computed, not drawn.

## Notes

- `SpineShoulder` is the position anchor for the whole body and `SpineMid` gives
  the torso up; neither is a servo channel.
- The roll, elbow roll and wrist pitch channels read the opposite sign on the
  two arms in a mirror-symmetric pose, because a twist about a mirrored axis
  reverses. Yaw and pitch read the same on both sides. `ServoConfig.Invert` is
  what maps the mirrored channels onto the mirrored servos.
- Turning the whole body with the arm held against it leaves the angles
  unchanged: the whole frame turns with it.
- The right shoulder under `RightShoulder\` runs the same equations with the right
  arm's side, the right outward axis and channels 5, 6 and 7.
