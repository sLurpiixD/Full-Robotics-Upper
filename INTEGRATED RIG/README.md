# Integrated Rig - all parts, one window, one Mega

This is the combined build of the seven individual part packages:

- left shoulder, right shoulder
- left elbow, right elbow
- right wrist, left wrist
- whole neck

It tracks one body with one Kinect v2, solves every part in one pass, and drives
all 19 servo channels through one Arduino Mega running the existing
`Kinect_Servo_Controller.ino`. The window, tabs, theme and servo-config system are
the right-shoulder build's; no tab was added, removed or renamed.

The seven original part folders are untouched. This package is self-contained.

---

## 1. What is in the box

```
INTEGRATED RIG\
  KinectRig.sln                  two projects
  build.bat                      builds both EXEs
  src\Rig\                       the final EXE (real Kinect)
  src\RigPlaceholder\            the test EXE (synthetic body, no hardware)
  Dependencies\Kinect\           Microsoft.Kinect.dll, Microsoft.Kinect.Face.dll
  Dependencies\Kinect\FaceRuntime\  Kinect20.Face.dll + NuiDatabase (x64)
  Dependencies\Emgu\             Emgu CV 2.4.9 + the OpenCV native DLLs
  Default Configs\Servo\         the seed 19-channel profile
  Arduino ino\Kinect_Servo_Controller\   the unchanged 19-channel sketch
  tools\math, tools\derivation\  the Python oracles
  tools\test\ui\                 the console harness used to test the window
  docs\forearm-roll.png          the shared elbow-roll diagram
  bin\Demos\                     build output
```

`bin\Demos\servo-config\` is the shared profile library. It is seeded from
`Default Configs\Servo\` on the first build and is never overwritten.

## 2. Requirements

- Windows 10 or 11, 64-bit.
- .NET Framework 4.8.
- **Kinect for Windows SDK 2.0 runtime** for the real build. The managed DLLs and
  the face native runtime (`Kinect20.Face.dll` + `NuiDatabase`) ship here; the
  body-tracking native `Kinect20.dll` comes from the SDK runtime.
- One **Arduino Mega 2560** with the 19-channel sketch uploaded, all servos on an
  external supply with a common ground, and nothing in the arm's path.
- The placeholder build needs none of that.

## 3. Build

```
build.bat
```

or from a Visual Studio developer prompt:

```
msbuild KinectRig.sln /p:Configuration=Debug
```

Outputs:

- `bin\Demos\KinectRig.exe` - the real build.
- `bin\Demos\placeholder\KinectRigPlaceholder.exe` - the synthetic build.

Both compile the same sources; only `DEMO_PLACEHOLDER` and the output folder
differ.

## 4. Run

```
bin\Demos\KinectRig.exe
```

The Kinect is connected explicitly: open **Kinect Config** and click
**Connect Kinect**. No COM port opens until **Connect MCU** is clicked, and a link
always opens with angle output off. **Ready** arms the mask; **Pause** parks and
holds torque; **E-STOP** parks and releases.

E-STOP requests a controlled return to neutral followed by pulse detachment.
That takes time and does not cut electrical power. Freeze is unavailable
after release. Pause, config changes and repeated E-STOP commands leave
output off. Ready or explicitly enabling output can re-arm the rig.
The release protection requires the updated Mega sketch as well as the app.

Placeholder:

```
bin\Demos\placeholder\KinectRigPlaceholder.exe
```

It starts on a synthetic body and needs no sensor or board.

## 5. Tabs (unchanged)

| Tab | What it does |
| --- | --- |
| **Joint Tracking** | Kinect colour + skeleton, the integrated readout, the skeleton diagram, the 3D tracked body, and the system state rail. |
| **Servo Control** | The 19-channel servo grid in seven part groups, Apply / Load / Save / Save As, E-STOP, Calibrate, Output & Conditioning, and the config library. |
| **Kinect Config** | Display scale, UI and IK rates, joint smoothing, Neutral buffer, body selection, skeleton and depth settings, sensor information. |
| **Advanced** | Microcontrollers, **Parts**, Appearance, and the solver's Additional parameters (Shoulder, Wrist, Neck, Saturation, guards, arm lengths, servo safety). |

The **Parts** group is inside the existing Advanced tab. It has seven checkboxes
and Apply. Applying a new set while output is live parks the arm first. The left
wrist checkbox is disabled until its module is handed in.

## 6. Channels

| Channel | Part |
| --- | --- |
| 0 | Neck Yaw |
| 1 | Neck Lower Right |
| 2 | Neck Lower Left |
| 3 | Neck Upper Right |
| 4 | Neck Upper Left |
| 5-7 | R Shoulder Pitch / Yaw / Roll |
| 8-10 | L Shoulder Pitch / Yaw / Roll |
| 11-12 | R Elbow Pitch / Roll |
| 13-14 | L Elbow Pitch / Roll |
| 15-16 | R Wrist Pitch / Yaw |
| 17-18 | L Wrist Pitch / Yaw |

The physical order matches `ServoIndex` in `00_RobotConfig.cs` and
`servoPins[]` in the Mega sketch.

## 7. Servo config

The one config surface is the right-shoulder 19-row grid. Columns: pin, min
remap, max remap, servo min/max, servo neutral, speed, accel, tau, deadband, and
the elbow-roll saturation row.

- `servo = 180 * (angle - remapMin) / (remapMax - remapMin)`, then clamped to the
  channel's Servo min/max. A reversed remap is how a mirrored servo is mounted.
- Neutral is a raw servo degree used by E-STOP, Pause and the launch park.
- The live config is seeded on first run from `Main-Default-Servo.xml`, the
  19-channel profile that ships with the right-shoulder package. It is copied
  into this build's settings; later edits never touch the library.
- Save As creates a new library profile; Save updates the highlighted one; Load
  copies a library profile into the live config.

### Neck rows

The neck sketch (`KINECT-ARDU1.ino`) drives its five servos directly, so the five
neck rows ship with **identity remaps (`-90..90`)**, neutral 90, and speed
100 deg/s (the sketch's 1 degree per 10 ms). The servo min/max still hold the
mechanism's calibrated travel. If a bench test shows one horn is physically
mirrored, flip that one row's remap; no code change.

### Reproducing a standalone part's travel

The shipped profile is the rig calibration, not the standalone constants. To make
one part's servo travel match its old app exactly, enter:

| Row | Min remap | Max remap | Servo min | Servo max | Neutral |
| --- | --- | --- | --- | --- | --- |
| R Elbow Pitch (standalone 5..145 -> 10..150) | -5 | 175 | 10 | 150 | 10 |
| R Elbow Roll (standalone -40..40 -> 10..90) | -50 | 130 | 10 | 90 | 90 |
| L Elbow Pitch (standalone 5..145 -> 170..10) | 153.75 | -3.75 | 10 | 170 | 170 |
| L Elbow Roll (standalone -90..90 -> 10..170) | -101.25 | 101.25 | 10 | 170 | 90 |
| R Wrist Pitch (default 3x) | 30 | -30 | 15 | 165 | 90 |
| R Wrist Yaw (default 3x) | 30 | -30 | 65 | 140 | 90 |
| L Wrist Pitch (left module map) | 0 | 180 | 15 | 165 | 90 |
| L Wrist Yaw (left module map) | 0 | 180 | 45 | 110 | 90 |

The left wrist rows use an identity remap because the left module writes the
servo target itself with its asymmetric centred map; the Servo min/max and
neutral are the final clamp. The neck rows already match the neck sketch. The
right wrist remap is the 3x travel gain.

## 8. Calibration

The calibration stance is **arms forward, level and straight** (not a wide side
T). For the wrist, also keep the hand straight with fingers extended and the
thumb visible.

- **Shoulders**: the solver builds a provisional reference from the first body, so
  they move immediately. Click **Calibrate** in the arms-forward pose to refine
  the reference and zero the shoulder roll.
- **Elbows**: both sides now share `ForearmRollTracker` (`ForearmRoll.cs`). The
  first forearm-forward frame latches the roll neutral; the wrist joint
  orientation is the primary source and the elbow orientation stands in while the
  wrist orientation drops. The thumb is not read. The left side keeps reading on a
  straight arm; the right side keeps its bend gate. **Calibrate** re-zeroes both.
- **Right wrist**: uses the left wrist's proven frame, mirrored (palm 60% +
  fingertip 40%, fixed dorsal axis) and **does not read the thumb**. The group's
  fingertip/palm agreement check is kept: a tip that disagrees with the palm
  centre is dropped, and a foreshortened hand holds until both estimates agree.
  Auto-zero on the first straight, measured hand. **Calibrate** re-zeroes on
  demand; the 15-165 / 65-140 servo limits and 3x remap are unchanged.
- **Left wrist**: auto-zero on the first straight-hand frame with the **palm
  facing the Kinect**. It uses the handed-in left-wrist frame (palm 60% +
  fingertip 40%, fixed dorsal axis) and **does not read the thumb**, so the
  thumb-to-finger mis-tracking cannot move it. It holds the configured neutral
  (90) until that frame. No 2 s or 8 s calibration step. **Calibrate** re-zeroes
  on demand; the four input-range values are in Advanced under "Left wrist".
- **Neck**: needs five consecutive forward-facing face frames before it takes the
  neutral, then holds when the face drops. **Calibrate** re-zeroes from the
  current face and **Zero Neck** zeroes the neck alone without touching the arms.
  The neck is driven by the Face API rotation, not by the landmark score. `build.bat` copies `Kinect20.Face.dll`
  and the `NuiDatabase` folder beside the EXE; without them the Face API throws
  `Failed to load NuiDatabase`, the neck stays on `neck face` and every neck
  channel holds. The `face` console command prints the sample age, landmarks,
  rotation flag and quaternion if the neck ever looks stuck.
- The Joint Tracking readout's `CALIBRATION` line reports which parts have a
  reference this run.

The Calibrate button still requires the arms-forward pose before it captures the
shoulder reference. A part the pose cannot prove is left alone; the status line
says what was captured.

### Calibration library

**Save As** stores the current pose and every part's zero as a named XML file in
`bin\Demos\calibrations`. **Apply Selected** restores it without asking for the
pose again; the file that was last applied is reopened on the next launch.
**Delete** removes the selected file. The stored record holds the neutral pose
and validity, the shoulder roll references, both elbow roll neutrals, both wrist
neutrals and lengths, and the neck quaternion.

The library is independent of the live **Calibrate** button: calibrating after a
restore replaces the active state and clears the list selection, so the next
**Save As** captures the new pose.

## 9. Part maths

Each part's own file is in `src\Rig\individual-parts\` and keeps its standalone
constants and filters.

- **Shoulders**: `20_*Shoulder-inverse-kinematics.cs`, the torso-relative
  pitch/yaw/roll with the roll held or released by elbow bend. Copied from the
  right/left packages.
- **Elbows**: both sides use `ForearmRoll.cs`. Bend is `acos(upper . fore)` with
  0.75 smoothing. Roll is the wrist joint orientation projected square to the
  forearm against a world axis, with the elbow orientation as a second opinion
  while the wrist orientation drops; 0.40 smoothing and a 1.5 degree dead band.
  The thumb is not read. The left side keeps reading on a straight arm; the right
  side keeps its bend gate. See `docs\forearm-roll.png`.
- **Right wrist**: the left wrist's frame, mirrored: hand direction = 60% palm
  centre + 40% fingertip, fixed camera +Z dorsal axis (no thumb), pitch/yaw
  relative to the auto-zeroed neutral, the 30..-30 servo remap and the
  15-165 / 65-140 limits.
- **Left wrist**: the handed-in 2-DOF wrist: hand direction = 60% palm centre +
  40% fingertip, fixed camera +Z dorsal axis (no thumb), OneEuro angle filters,
  automatic straight-hand neutral, and the exact asymmetric `MapCentered` output
  (flex -25..25 -> 15..165, deviation -12..12 -> 45..110, centre 90). The module
  writes servo degrees to channels 17/18; the left rows use an identity remap.
- **Neck**: the face quaternion pipeline from the WHOLE NECK app (neutral,
  shortest rotation, ZYX Euler, `pitch = -pitch`, 35 degree pitch trust, 15 degree
  jump guard, 10 bad frames, adaptive filter) followed by the Arduino sketch's own
  split and mix:
  - lower pitch share 0.30, lower roll share 0.60, overflow both ways;
  - `lower1 = 90 - lowerPitch - lowerRoll`, `lower2 = 90 + lowerPitch - lowerRoll`,
    `upper1 = 90 - upperPitch + upperRoll`, `upper2 = 90 + upperPitch + upperRoll`;
  - channel value = target - 90.
  The three sketch constants are editable in Advanced:
  `Neck lower pitch share`, `Neck lower roll share`, `Neck pitch trust`.

### Sign notes

- The wrist pitch sign is the standalone measurement's sign. The servo remap is
  the place to set the physical direction; the rig profile's wrist remaps already
  reverse both channels.
- The elbow world-reference twist is sensitive to the sensor's wrist-axis
  convention. Verify the direction on the bench before enabling output; the remap
  and the calibration pose are the correction points. The left tracker's mirror
  sign is the only per-side difference.

## 10. Verification without hardware

The placeholder build carries the same solver over a synthetic body built from
known joint angles.

```
> pose 30 20 10 40          right shoulder, bend 40
> pose R 30 20 10 45 5 10 3 one full arm
> pose L 0 0 0 45 0 0 0
> pose neck 40 0 0
> selftest                  compares the live pose with the solved angles
> verify                    every static pose through a fresh solver
```

`verify` scores shoulder pitch/yaw, both elbow pitches and the neck. Shoulder
roll, elbow roll and wrist are reported as information because their standalone
definitions are not the same frame as the synthetic forward chain. It also lists
the channels that legitimately held (straight elbow, edge-on hand, yaw-limit
guard). The expected lines are `fail 0` and a small held count.

The console also exposes `parts`, `angles`, `servos`, `wrist`, `elbow`, `thumb`,
`neck`, `status`, `tab`, `shot`, `servo`, `param`, `config`, and the serial
commands. See `help`.
`wrist` prints both wrist frames, the channel states and the hold reason, so a
dash in the readout can be traced to a missing joint, a missing wrist orientation
or the straight-hand neutral. `elbow` prints each side's roll source and `thumb`
prints the raw side beside the latched one.

## 11. Arduino

Upload `Arduino ino\Kinect_Servo_Controller\Kinect_Servo_Controller.ino` to the
Mega. It is the 19-channel sketch that ships with the right shoulder package and
is unchanged. The standalone elbow (9600 text), wrist (17-slot frame) and neck
(Angle IK) sketches are retired; do not use them with this app.

The pins are the ones in `Main-Default-Servo.xml` and the sketch:

```
0 yaw 9   1 lower right 5   2 lower left 6   3 upper right 10  4 upper left 11
5-7  R shoulder 33/32/34      8-10 L shoulder 26/25/27
11-12 R elbow 35/36           13-14 L elbow 28/29
15-16 R wrist 37/38           17-18 L wrist 30/31
```

## 12. Safety

- Boot does nothing. The board arms on the first valid `<R>` after a valid `<C>`.
- A link always opens with angle output off. Ready arms; Pause parks and holds
  torque; E-STOP parks and releases.
- The board's own link timeout parks the last active mask if the PC goes quiet.
- Auto safe neutral parks a part whose own joints are unobservable for the
  Neutral buffer, or every part when nobody is in front of the sensor.
- Only the active mask is attached, moved and parked.
- Use an external servo supply with a common ground. Never power the servos from
  the Mega 5V pin.
- One EXE per Mega at a time. Do not test motion with the arm obstructed.

## 13. Wrist tracking

### Whole upper-body tracking loss and recovery

Each active channel, including both wrists and all five neck servos, holds its last commanded servo target during a brief tracking loss. When the Kinect Config neutral buffer expires (default 500 ms from the last trusted solve), each target approaches its own configured neutral at up to 15 degrees/s. A silent body callback also expires. Three consecutive fresh solves enable following again, capped at 45 degrees/s from the current command. The cap applies during normal following too. Existing joint smoothing and servo deadband still apply. Servo targets are open-loop commands.

The joint-position One Euro filter smooths the measured velocity at 1 Hz before adapting its cutoff. Both wrists use the same palm-centre/fingertip frame and never read the thumb, so a thumb that lands on a finger cannot flip a palm side and there is no palm-side jump hold to recover from. An inferred joint is accepted for motion but never for a neutral: the `elbow`, `thumb` and `neck` console commands report which source each angle used. With the updated integrated sketch, loss of the PC command stream invokes the Mega watchdog and limits the watchdog return speed for every active servo. Operator Freeze retains its explicit lock behavior.

### Left wrist setup

The left wrist is solved by `src\Rig\individual-parts\LeftWrist\`. It is enabled
by default in the Parts group. Channels 17/18 use pins 30/31 on the Mega and the
handed-in servo limits: flex 15–165, deviation 45–110, neutral 90.

Hold the left hand straight with the **palm toward the Kinect** at startup. The
module zeroes automatically on the first such frame, then follows the wrist. It
ignores the thumb entirely. The four input ranges (flex min/max, deviation
min/max) are in Advanced under "Left wrist"; narrower ranges give more servo
movement for the same hand movement. The identity remap on the left wrist rows is
required — the module writes the servo target; use Servo min/max and neutral to
adjust the travel.

## 14. Known differences from the individual builds

- The integrated app sends angle frames at 25 Hz; the standalone elbow apps used
  20/50 Hz. The servo ramp and tau smoothing absorb the difference.
- The neck's standalone sketch ramped at 1 degree per 10 ms; the integrated
  profile sets the neck rows to 100 deg/s to match. Accel and tau come from the
  profile and are editable.
- The neck rows use identity remaps so the sketch's five servo targets are
  reproduced directly. The right shoulder package's neck rows were never driven
  by that build; if a horn needs mirroring, flip the row.
- Both elbows share `ForearmRoll.cs` instead of each using its own standalone
  roll code, and the right wrist now uses the left wrist's mirrored frame. Both
  wrists ignore the thumb. Servo behaviour follows the standalone code; the 3D
  solved-arm overlay from the old full rig is intentionally not drawn (this
  package keeps the right-shoulder GUI, which draws the tracked body and the
  joint rings only).
- Both wrists intentionally ignore the thumb and use a fixed dorsal axis. The
  right wrist rows use the 3x remap; the left wrist rows use the identity remap
  because the left module writes the servo target with its asymmetric centred
  map.
