# Left Shoulder - individual build

A standalone WinForms app for the **left shoulder only**: pitch, yaw and roll
(servo channels **8, 9, 10**). It is extracted from the full Kinect rig app and
runs the same left-shoulder mathematics, the same servo mapping and the same
serial protocol. It reads a Kinect v2 body, solves the three angles, and commands
the three servos over the Arduino.

The full app is untouched: this folder was made by copying the files it needs and
removing the parts, tabs and dependencies it does not.

---

## 1. What is in the box

```
LEFT SHOULDER CODE\
  LEFT_SHOULDER.sln          two projects
  build.bat                   builds both EXEs
  src\LeftShoulder\          the final EXE (real Kinect)
  src\LeftShoulderPlaceholder\  the test EXE (synthetic body, no hardware)
  Dependencies\Kinect\        Microsoft.Kinect.dll, Microsoft.Kinect.Face.dll
  Dependencies\Emgu\          Emgu CV 2.4.9 + the OpenCV native DLLs
  Arduino ino\Kinect_Servo_Controller\   the unchanged sketch
  Default Configs\Servo\      the seed servo profile (19-channel, version 9)
  tools\math, tools\derivation\  the Python oracle used to verify the maths
  tools\test\ui\              the console harness used to test the window
  bin\Demos\                  build output
```

`bin\Demos\servo-config\` is the shared profile library. It is seeded from
`Default Configs\Servo\` on the first build and never overwritten afterwards.

## 2. Requirements

- Windows 10 or 11, 64-bit.
- .NET Framework 4.8 (included in Windows 10/11).
- **Kinect for Windows SDK 2.0 runtime** installed on the PC. The managed
  `Microsoft.Kinect.dll` ships in this folder, but the native `Kinect20.dll`
  belongs to the SDK runtime and is not redistributable.
- For the real arm: an Arduino Mega 2560 with
  `Kinect ino\Kinect_Servo_Controller\Kinect_Servo_Controller.ino` uploaded, the
  servos on their own supply with a common ground, and nothing in the arm's path.
- The synthetic build (`LeftShoulderPlaceholder.exe`) needs none of that.

## 3. Build

```
build.bat
```

or, from a Visual Studio Developer prompt:

```
msbuild LEFT_SHOULDER.sln /p:Configuration=Debug
```

Outputs:

- `bin\Demos\LeftShoulder.exe` - the real build.
- `bin\Demos\placeholder\LeftShoulderPlaceholder.exe` - the synthetic build.

Both projects compile the **same** source files. Only `DEMO_PLACEHOLDER` and the
output folder differ; the placeholder adds `12_PlaceholderKinect.cs` and its pose
data.

## 4. Run

Normal launch:

```
bin\Demos\LeftShoulder.exe
```

The Kinect is connected explicitly: open **Kinect Config** and click
**Connect Kinect**. No COM port opens until you click **Connect MCU** in the
header, so a sensor reconnect can never energise a servo.

A scripted launch stays on the taskbar:

```
bin\Demos\LeftShoulder.exe start-minimized
```

Placeholder (no Kinect):

```
bin\Demos\placeholder\LeftShoulderPlaceholder.exe
```

It starts on a fixed synthetic body, arms level and straight ahead.

## 5. Tabs

| Tab | What it does |
| --- | --- |
| **Joint Tracking** | Kinect colour + skeleton overlay, the `LEFT SHOULDER` readout (pitch / yaw / roll as joint degrees and as the servo degree the remap would send, the five body values the shoulder is built from, and the calibration reference), the skeleton diagram, a 3D view of the tracked torso and left arm (with the solved pitch/yaw/roll rings and the depth cloud), and the system state rail. |
| **Servo Control** | Exactly the three left-shoulder rows: pin, remap, servo travel, neutral angle, speed, acceleration, tau, deadband, saturation and the overflow target. Apply / Load / Save / Save As, E-STOP, Calibrate, and Output & Conditioning. |
| **Kinect Config** | Display scale, UI and IK rates, joint smoothing, the **Neutral buffer (ms)**, body selection, skeleton and depth settings, and the sensor information panel. |
| **Advanced** | Microcontrollers (the ordered COM-port match list), Appearance (theme, flip 2d), and the solver's Additional parameters (shoulder, saturation, guards, arm lengths, solver and calibration rows). |

Everything else is gone: no standalone 3D tab, no inverse/forward kinematics editor, no
pose library tab, no diagnostics tab, no equation-model runtime. The 3D viewport on the
Joint Tracking tab draws the tracked torso and left arm only; a reconstructed solved arm
is not drawn because the elbow and wrist angles are not solved in this build.

## 6. Channels and calibration

| Channel | Servo | Role |
| --- | --- | --- |
| 8 | L shoulder pitch | elevation in the chest plane |
| 9 | L shoulder yaw | swing away from the body |
| 10 | L shoulder roll | twist of the elbow plane about the upper arm |

The channel order is fixed and shared with the sketch. The active mask is
`0x700` (bits 8, 9 and 10): the board attaches only those channels, and E-STOP
parks only those channels. The other 16 rows stay in the profile so the same
`servo-config` files load in the full app and here.

Two angles turn into one servo degree, both in **Servo Control**:
`Min remap`/`Max remap` map the joint angle onto `0..180`, then `Servo min`/
`Servo max` clamp it. `Servo neutral angle` is a raw servo degree used by E-STOP
and by the launch pose. The left-hand channels are not mirrored, which is why
their remap is written `-90..90` and their neutral is `180`.

**Calibration.** At launch the solver builds a reference from the body itself
(arms forward, level and straight). Holding that pose and pressing **Calibrate**
refines the roll zero; the angles stay absolute either way. A missing wrist does
not stop pitch and yaw, and a straight arm's roll is unobservable, so it is held
rather than invented.

## 7. Verification without hardware

The placeholder build carries the same solver over a synthetic body. Its body is
built from known joint angles, so it can prove the extracted solve:

```
> pose 30 20 10 40
pose pitch 30.0 yaw 20.0 roll 10.0 elbow 40.0
> selftest
pitch  expected 30.000  solved 30.000  delta 0.000  servo 120.0  PASS
yaw    expected 20.000  solved 20.000  delta 0.000  servo 110.0  PASS
roll   expected 10.000  solved 10.000  delta 0.000  servo 100.0  PASS
selftest PASS
```

`pose <pitch> <yaw> <roll> [elbow]` drives the synthetic body (the elbow defaults
to 40 degrees, because a straight arm has no elbow plane and the roll is
unobservable). `selftest` compares the commanded angles with the solved ones.
The full package was checked at `30/20/10`, `-25/15/-12`, `0/0/0` and `60/-30/25`;
every run returned `delta 0.000`.

The extracted module is byte-identical to
`individual-parts\LeftShoulder\20_LeftShoulder-inverse-kinematics.cs` in the
full rig app, and the orchestration is the same reference, gate, hold and
calibration logic.

The Python oracle is included for independent checks:

```
uv run --project tools/math python tools/derivation/verify.py
```

## 8. Console channel

The EXE owns a console beside the window. Every command echoes once, so a capture
and its evidence stay together.

```
tab <joint|servo|kinect|advanced|index>
theme <follow|light|dark>
shot [path]          window-only capture (default test\screenshots)
servo <#> <column> <value>   apply-servo   load-config [name]
save-config   save-config-as <name>   config <name>   config-list
serial [ports|scan|connect [port|mcu]|disconnect]   connect-mcu
neutral-buffer <ms>   param <key> <value>   angles   servos   body
freeze <on|off>   status   help   quit
pose / selftest      placeholder build only
```

`ready`, `pause`, `estop` and `calibrate` are operator-only and answer
`operator-only control; use the GUI`. Nothing on the console commands motion;
`serial connect` and `connect-mcu` do send the config and park frame, so run them
with the arm clear or the servo supply off.

## 9. Safety

- Boot does nothing. The board arms on the first valid `<R>` that follows a valid
  `<C>`, and only the masked channels are attached.
- A link always opens with angle output off. **Connect MCU** then becomes
  **Ready** / **Pause**.
- E-STOP parks the mask on its servo neutral **and** releases it; Pause parks and
  keeps torque; the board's own link timeout parks the mask if the PC goes quiet.
- Nothing is sent before a real pose has been solved, so Ready with an empty room
  parks nothing.
- **Auto safe neutral** commands the servo neutral when nobody is in front of the
  sensor, or when the shoulder's own joints are unobservable for the
  **Neutral buffer** (default 500 ms).
- One EXE per Arduino at a time. Do not test motion with the arm obstructed.
- Do not upload the sketch or enable output without a deliberate decision.

## 10. Adding another part later

The per-part maths lives in exactly one folder,
`src\LeftShoulder\individual-parts\LeftShoulder\`. Adding the right shoulder (or
an elbow) is the same recipe: copy that part's module, widen `ArmChannels`,
widen `ChannelGate` and `SolveArm` in `22_LeftShoulderSolver.cs`, and add its
channels to the scope profile in `00_DemoScope.cs`. The servo map, serial
protocol, Kinect pipeline and UI do not change.
