# Right shoulder module

Solves the PIB 4 right shoulder chain (three servos) from the tracked upper arm
and forearm.

| Channel | Servo | Role |
|---|---|---|
| 5 | R Shoulder Pitch | outermost, elevation in the chest plane |
| 6 | R Shoulder Yaw | swing away from the body, about the torso up the yaw carries |
| 7 | R Shoulder Roll | innermost, twist of the elbow plane about the upper arm |

## Inverse kinematics

`20_RightShoulder-inverse-kinematics.cs` — `RightShoulderInverseKinematics.Compute`
then `.Apply`. The source comment's "channels 10, 11 and 12" is from the old full-rig
order; this build's `ServoIndex` is 5, 6 and 7.

Same equations as `LeftShoulder\`, applied to the right arm; the derivation and
the hold/release rules are documented there and repeated in this source file.

- **Torso frame**: one frame for both arms (`TorsoAxes.FromBody`). This arm's
  outward axis is `+lat`; the left arm's is `-lat`.
- **Yaw**: `asin(u . outward)`, positive away from the body — the same sign as
  the left arm for a symmetric pose. Bounded to ±88°, with the pitch eased onto its
  last value across 80…88°; the derivation is in `LeftShoulder\`.
- **Pitch**: `atan2(u . up, u . fwd)`, the same sign as the left arm.
- **Roll**: measured against `R_lat(pitch) R_up(-yaw) lat`. The yaw axis on this
  side is the negated torso up (`ArmGeometry.BuildArm`), so the same positive
  number swings both arms outward and the elbow plane closes the same way. A
  parallel arm is released to the calibration zero by the 8°–25° bend gain; a
  folded arm holds the previous roll.
- **Mirroring**: the roll channel reads the opposite sign to the left arm on a
  mirror-symmetric pose. The mirrored mounting lives in the servo's remap, which on this
  side is written the other way round (`Min remap 90`, `Max remap -90`), so the wire
  value matches the left arm.

## Forward kinematics

`21_RightShoulder-forward-kinematics.cs` — `RightShoulderForwardKinematics.Apply`

Applies chain axes 0–2 to the right arm chain. `IkSolver` subtracts the
`ChainFrame.Reference` angles of the pose the frame was built in first, because
the solve is absolute.

## Notes

- The right-hand servos are mounted mirrored; `RobotConfig` writes the remap the other
  way round on channels 5–7, 11–12 and 15–16 for that reason.
- A missing wrist or elbow does not stop the shoulder.
