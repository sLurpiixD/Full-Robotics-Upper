# Left wrist module

`20_LeftWrist-inverse-kinematics.cs` is the handed-in LEFT WRIST project ported
to the integrated solver.

- 2 DOF: flex/ext and radial/ulnar deviation.
- Hand direction = 60% palm centre (`HandLeft`) + 40% fingertip (`HandTipLeft`).
- Dorsal axis = fixed camera +Z; the thumb is deliberately not read, so the
  thumb-to-finger mis-tracking cannot move the wrist.
- OneEuro filters on both angles.
- Automatic neutral on the first straight-hand frame with the palm toward the
  Kinect; holds the configured neutral until then.
- Exact asymmetric centred map:
  - flex `-25..25` -> `15..165` around 90;
  - deviation `-12..12` -> `45..110` around 90.
- The module writes the servo target to channels 17/18. The left wrist rows use
  an identity remap (`0..180`); `Servo min/max` and `Servo neutral` are the final
  clamp.

The four input ranges are the `Left wrist` parameters in Advanced. Narrowing
them gives more servo movement for the same hand movement.

Pins: Mega D30 (pitch/flex) and D31 (yaw/deviation). The left Arduino sketch from
the standalone project is retired; the integrated Mega sketch owns the channels.

To use the left wrist:

1. Hold the hand straight with the palm facing the Kinect at startup.
2. The readout changes from the held neutral to live angles and the CALIBRATION
   line should say `L wrist zeroed`.
3. If the zero was captured in a bad pose, hold the correct pose and press
   **Calibrate** once.
