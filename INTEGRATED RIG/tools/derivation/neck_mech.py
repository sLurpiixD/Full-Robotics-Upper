"""neck_mech.py - the neck mechanism as a parametric vector model.

`neck.py` turns an observed head into five channel offsets (chapter 11). This
module turns those offsets into hardware: two differential stages of lever arms,
ball-ended rods and a plate on a central column, in the same normalised space
the reference sketch uses, so the mechanism can be drawn and animated.

Normalisation
-------------
`F_13` in the reference sketch is the whole stack and `F_4` is one stage, so in
this module F_13 = 1 and every other length is a fraction of it:

    Neck joint        0.0      the base, at the body's Neck point
    lower plate       0.5      one stage up, pivoting on its central column
    head plate        1.0      the body's Head point

Multiply by |Head - Neck| and the model lands on the tracked body. Nothing here
knows millimetres, and nothing here needs to.

Only the *proportions* come from the sketch. Its left/right subscripts are not
trusted: the side convention is read from the rig profile's remap instead, which
is the hardware's own statement of which way each servo faces.

The servo layer
---------------
A neck channel is an offset in servo degrees, and `00_RobotConfig.ToServo` is
what turns it into what the horn is told: the remap, then the soft travel clamp.
`load_profile()` reads that out of a saved rig profile - remap ends, `ServoMin`,
`ServoMax` and `NeutralDeg` - so the drawing uses the rig's numbers rather than
the build's defaults. `servo_degrees()` is the Python spelling of `ToServo`:

    servo = (offset - remap_min) / (remap_max - remap_min) * 180
    servo = clamp(servo, servo_min, servo_max)

and the horn's rotation from its 90 deg centre is `servo - 90`.

Links
-----
The plate pivot is the sketch's `PlatformLevelJoint`: the point on the axial
column that stays put while the plate tilts around it, `EDGE` forward of the
ball line. The lever swings about the servo axis in the stage's Y-Z plane, so
the horn angle that puts its tip `ROD` from a ball is a circle/sphere
intersection - a sqrt, not an iteration.

What the drawing claims
-----------------------
The plate is placed at the attitude `20_Neck-head-mix.cs` commands, which is the
number the Body values card shows, and the horn is solved to close the two rigid
links. Nothing stretches and nothing lags.

The horn that closes is then compared with the servo degree the profile would
command for that channel. `build()["angles"]["servo"]` reports both, plus
`limited` when the profile's soft travel cut the command down. The legend is
explicit about which is which: the plate is the model, the horn is the
mechanism, and the two are only as close as the link proportions allow.

`verify_neck_mech.py` is the gate.
"""
from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET

import neck as N

# ---------------------------------------------------------------------------
# Geometry. Fitted so that the linkage's own response matches the calibrated
# gains and the rig profile's travel, rather than the sketch's even links, which
# are far too fast (the gate prints both).
# ---------------------------------------------------------------------------

STAGE = 0.5          # F_4: one stage, plate pivot to plate pivot
SPAN = 0.25          # half the horn spacing, and the plate half width
EDGE = 0.25          # ball line forward of the pivot, plate half depth
LEVER = math.sqrt(2.0) / 4.0   # sqrt(2)/4, the sketch's even shaft link
NEUTRAL_DEG = 45.0   # lever above the plate at the servo's 90 deg centre
THICKNESS = 0.016    # drawing only


def geometry(**overrides):
    """The normalised mechanism, with the neutral rod derived from the rest."""
    g = {
        "stage": STAGE,
        "span": SPAN,
        "edge": EDGE,
        "lever": LEVER,
        "neutral_deg": NEUTRAL_DEG,
        "thickness": THICKNESS,
    }
    g.update(overrides)
    g["rod"] = rod_neutral(g)
    return g


def rod_neutral(g):
    """|ball - tip| at the neutral, which is the rod the drawing holds fixed."""
    tip = (g["lever"] * math.cos(math.radians(g["neutral_deg"])),
           g["stage"] - g["lever"] * math.sin(math.radians(g["neutral_deg"])))
    return math.hypot(tip[0], tip[1])


# ---------------------------------------------------------------------------
# The servo profile: the rig's numbers, and the C# ToServo in Python.
# ---------------------------------------------------------------------------

# `Default Configs\Servo\Main Rig.xml`, so the module works with no file present.
BUILT_IN_PROFILE = {
    "yaw": (30.0, 150.0),
    "lower_right": (50.0, 180.0),
    "lower_left": (0.0, 130.0),
    "upper_right": (0.0, 120.0),
    "upper_left": (60.0, 180.0),
}

CHANNEL_ROWS = {"yaw": 0, "lower_right": 1, "lower_left": 2, "upper_right": 3, "upper_left": 4}
REMAP = {"yaw": (-90.0, 90.0), "lower_right": (90.0, -90.0), "lower_left": (-90.0, 90.0),
         "upper_right": (90.0, -90.0), "upper_left": (-90.0, 90.0)}
PARK = {"yaw": 90.0, "lower_right": 180.0, "lower_left": 0.0,
        "upper_right": 90.0, "upper_left": 90.0}

#: Every neck channel sits at servo 90 when its offset is zero. The profile's
#: `NeutralDeg` is the park angle (E-STOP and launch), which is a different
#: number for the lower pair, so the two are kept apart on purpose.
SERVO_CENTRE = 90.0


def load_profile(path):
    """Remap, soft travel and neutral per neck channel, out of a rig profile.

    Reads the five rows by index, so the profile's own row order cannot matter.
    A missing or unreadable file leaves the built-in table in place, which is
    this rig's `Main Rig.xml`; `source` says which was used.
    """
    profile = {
        "source": "built-in (Main Rig.xml)",
        "remap": dict(REMAP),
        "park": dict(PARK),
        "travel": dict(BUILT_IN_PROFILE),
        "rows": {},
    }
    if not path or not os.path.isfile(path):
        return profile

    try:
        root = ET.parse(path).getroot()
    except (ET.ParseError, OSError):
        return profile

    servos = []
    for servo in root.findall(".//Servo"):
        try:
            index = int(servo.findtext("Index"))
            servos.append((index, servo))
        except (TypeError, ValueError):
            continue

    by_index = dict(servos)
    for name, index in CHANNEL_ROWS.items():
        servo = by_index.get(index)
        if servo is None:
            continue
        remap = (float(servo.findtext("RemapMin")), float(servo.findtext("RemapMax")))
        low = float(servo.findtext("ServoMin"))
        high = float(servo.findtext("ServoMax"))
        if high < low:
            low, high = high, low
        neutral = float(servo.findtext("NeutralDeg"))
        profile["remap"][name] = remap
        profile["travel"][name] = (max(0.0, low), min(180.0, high))
        profile["park"][name] = neutral
        profile["rows"][name] = index
    profile["source"] = os.path.basename(path)
    return profile


def servo_degrees(profile, name, offset):
    """`RobotConfig.ToServo` for a neck channel: remap, then the soft travel."""
    remap = profile["remap"][name]
    span = remap[1] - remap[0]
    if abs(span) < 1e-3:
        return profile["travel"][name][0]
    raw = (offset - remap[0]) / span * 180.0
    low, high = profile["travel"][name]
    return max(low, min(high, raw))


def horn_offset(profile, name, offset):
    """The horn's rotation from its 90 deg centre, in the mechanism's frame.

    The profile's `NeutralDeg` is the park pose, not the operating centre: every
    neck channel is at servo 90 when its offset is zero. A remap that runs
    backwards is the profile saying that servo is mounted the other way round,
    so the same channel offset is the opposite servo degree.
    """
    raw = servo_degrees(profile, name, offset)
    return raw - SERVO_CENTRE


def travel_limited(profile, name, offset):
    """True when the soft travel cuts the remapped command."""
    remap = profile["remap"][name]
    span = remap[1] - remap[0]
    if abs(span) < 1e-3:
        return True
    raw = (offset - remap[0]) / span * 180.0
    low, high = profile["travel"][name]
    return raw > high + 1e-9 or raw < low - 1e-9


# ---------------------------------------------------------------------------
# The model: head angles -> stage tilts, and the five channels.
# ---------------------------------------------------------------------------


def stage_model(yaw, pitch, roll):
    """Chapter 11 in one call: the split, the per-stage tilts, the channels.

    The stage tilts are in head degrees (the servo request divided by the gain),
    which is the angle the plate itself turns through. They sum to the clamped
    head angle, so the drawing and the card agree by construction.
    """
    split = N.stage_split(pitch, roll)
    channels = N.mix(yaw, split["upper_pitch"], split["lower_pitch"],
                     split["upper_roll"], split["lower_roll"])
    return {
        "split": split,
        "lower": (split["lower_pitch"] / N.PITCH_GAIN, split["lower_roll"] / N.ROLL_GAIN),
        "upper": (split["upper_pitch"] / N.PITCH_GAIN, split["upper_roll"] / N.ROLL_GAIN),
        "head": (split["head"][0], split["head"][1]),
        "channels": channels,
    }


# ---------------------------------------------------------------------------
# Vector helpers. The drawing frame is X right, Y front, Z up, right handed, so
# the rotations below are the plain right-hand ones.
# ---------------------------------------------------------------------------


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def scale(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def length(a):
    return math.sqrt(dot(a, a))


def unit(a, fallback=(1.0, 0.0, 0.0)):
    n = length(a)
    return fallback if n < 1e-12 else scale(a, 1.0 / n)


def matvec(basis, v):
    """basis is (x_axis, y_axis, z_axis) as columns."""
    return add(add(scale(basis[0], v[0]), scale(basis[1], v[1])), scale(basis[2], v[2]))


def matmul(a, b):
    """Compose two bases: the result maps like a * b."""
    return (matvec(a, b[0]), matvec(a, b[1]), matvec(a, b[2]))


IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def rot_x(v, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return (v[0], v[1] * c - v[2] * s, v[1] * s + v[2] * c)


def rot_y(v, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return (v[0] * c + v[2] * s, v[1], -v[0] * s + v[2] * c)


def rot_z(v, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return (v[0] * c - v[1] * s, v[0] * s + v[1] * c, v[2])


def tilt_basis(pitch, roll):
    """One plate's own frame: +pitch looks up, +roll tips to the person's right.

    Both are ONE rotation vector applied to the plate, exactly as chapter 11
    states for the head: w = (pitch, roll) and the plate turns about w by |w|.
    Composing a pitch rotation with a roll rotation instead would give the plate
    an order the model does not have, and would disagree with it by 0.2 deg at
    the corners of the envelope.
    """
    wx = math.radians(pitch)
    wy = math.radians(roll)
    angle = math.hypot(wx, wy)
    if angle < 1e-15:
        return IDENTITY

    kx, ky = wx / angle, wy / angle
    c, s = math.cos(angle), math.sin(angle)

    def turn(v):
        k_cross_v = (ky * v[2] - 0.0 * v[1],
                     0.0 * v[0] - kx * v[2],
                     kx * v[1] - ky * v[0])
        k_dot_v = kx * v[0] + ky * v[1]
        return (v[0] * c + k_cross_v[0] * s + kx * k_dot_v * (1.0 - c),
                v[1] * c + k_cross_v[1] * s + ky * k_dot_v * (1.0 - c),
                v[2] * c + k_cross_v[2] * s + 0.0)

    return tuple(turn(axis) for axis in IDENTITY)


# ---------------------------------------------------------------------------
# The linkage: solve one horn from its plate ball and the rigid rod.
# ---------------------------------------------------------------------------


def solve_horn(motor, ball, parent, g, branch=-1.0):
    """The horn angle whose lever end sits the rod length from `ball`.

    `parent` is the frame the servo is bolted to, so the lever swings in that
    frame's Y-Z plane about its X axis. The tip is the intersection of a circle
    (radius = lever, about the horn centre) and a sphere (radius = rod, about
    the ball):

        u = (c/R^2) v + branch * sqrt(1 - (c/R)^2) * perp(v)/R
        tip = motor + lever * u

    with v = ball - motor projected on the parent's Y and Z, R = |v| and
    c = (lever^2 + |v|^2 - rod^2) / (2 lever). `branch` picks the side of the
    circle; -1 is the mechanism's working side.
    """
    v = sub(ball, motor)
    vy = dot(v, parent[1])
    vz = dot(v, parent[2])
    r2 = vy * vy + vz * vz
    if r2 < 1e-18:
        return None, None

    c = (g["lever"] * g["lever"] + dot(v, v) - g["rod"] * g["rod"]) / (2.0 * g["lever"])
    ratio = c / math.sqrt(r2)
    ratio = max(-1.0, min(1.0, ratio))
    s = math.sqrt(1.0 - ratio * ratio)

    ax = c / r2
    bx = branch * s / math.sqrt(r2)
    uy = ax * vy - bx * vz
    uz = ax * vz + bx * vy

    tip = add(motor, add(scale(parent[1], g["lever"] * uy), scale(parent[2], g["lever"] * uz)))
    return tip, math.degrees(math.atan2(uz, uy))


# ---------------------------------------------------------------------------
# The scene.
# ---------------------------------------------------------------------------


def build(yaw, pitch, roll, g=None, profile=None):
    """The whole mechanism at these head angles, in normalised coordinates."""
    if g is None:
        g = geometry()
    if profile is None:
        profile = load_profile(None)

    model = stage_model(yaw, pitch, roll)
    lower_pitch, lower_roll = model["lower"]
    upper_pitch, upper_roll = model["upper"]

    yaw_basis = tuple(rot_z(axis, -yaw) for axis in IDENTITY)
    lower_basis = matmul(yaw_basis, tilt_basis(lower_pitch, lower_roll))
    upper_basis = matmul(lower_basis, tilt_basis(upper_pitch, upper_roll))

    pivot_lower = (0.0, 0.0, g["stage"])
    pivot_upper = add(pivot_lower, matvec(lower_basis, (0.0, 0.0, g["stage"])))

    span = g["span"]
    edge = g["edge"]
    base_motors = [add(matvec(yaw_basis, (side * span, edge, 0.0)), (0.0, 0.0, 0.0))
                   for side in (1.0, -1.0)]
    upper_motors = [add(pivot_lower, matvec(lower_basis, (side * span, edge, 0.0)))
                    for side in (1.0, -1.0)]
    lower_balls = [add(pivot_lower, matvec(lower_basis, (side * span, edge, 0.0)))
                   for side in (1.0, -1.0)]
    upper_balls = [add(pivot_upper, matvec(upper_basis, (side * span, edge, 0.0)))
                   for side in (1.0, -1.0)]

    levers = []
    rods = []
    servo = {}
    for stage, parent, motors, balls, names in (
            ("lower", yaw_basis, base_motors, lower_balls, ("LowerLeft", "LowerRight")),
            ("upper", lower_basis, upper_motors, upper_balls, ("UpperLeft", "UpperRight"))):
        for side_index, side_name in enumerate(("left", "right")):
            name = names[side_index]
            tip, horn = solve_horn(motors[side_index], balls[side_index], parent, g)
            key = name.replace("Lower", "lower_").replace("Upper", "upper_").lower()
            offset = model["channels"][key]
            needed = horn_offset(profile, key, offset)
            reach = (tip is not None and
                     abs(length(sub(balls[side_index], tip)) - g["rod"]) < 1e-9)
            servo[name] = {
                "channel_deg": offset,
                "servo_deg": servo_degrees(profile, key, offset),
                "servo_offset_deg": needed,
                "horn_deg": horn,
                "horn_offset_deg": (horn - g["neutral_deg"]) if horn is not None else None,
                "limited": travel_limited(profile, key, offset),
                "reach": reach,
            }
            levers.append({"name": "%s shaft %s" % (stage, side_name), "stage": stage,
                           "side": side_name, "base": motors[side_index], "tip": tip,
                           "axis": parent[0]})
            rods.append({"name": "%s bridge %s" % (stage, side_name), "stage": stage,
                         "side": side_name, "tail": tip, "head": balls[side_index]})

    plates = [
        {"name": "base", "centre": (0.0, 0.0, 0.0), "basis": yaw_basis,
         "right": span * 1.15, "front": edge * 1.15, "thickness": g["thickness"]},
        {"name": "lower plate", "centre": pivot_lower, "basis": lower_basis,
         "right": span, "front": edge, "thickness": g["thickness"]},
        {"name": "head plate", "centre": pivot_upper, "basis": upper_basis,
         "right": span, "front": edge, "thickness": g["thickness"]},
    ]
    columns = [
        {"name": "yaw column", "tail": (0.0, 0.0, 0.0), "head": pivot_lower},
        {"name": "platform column", "tail": pivot_lower, "head": pivot_upper},
    ]

    yaw_offset = model["channels"]["yaw"]
    servo["NeckYaw"] = {
        "channel_deg": yaw_offset,
        "servo_deg": servo_degrees(profile, "yaw", yaw_offset),
        "servo_offset_deg": horn_offset(profile, "yaw", yaw_offset),
        "horn_deg": None,
        "horn_offset_deg": None,
        "limited": travel_limited(profile, "yaw", yaw_offset),
    }

    return {
        "geometry": g,
        "profile": {"source": profile["source"], "travel": dict(profile["travel"]),
                    "remap": dict(profile["remap"]), "park": dict(profile["park"])},
        "angles": {
            "yaw": yaw, "pitch": pitch, "roll": roll,
            "measured": model["split"]["measured"],
            "head": model["head"],
            "lower": model["lower"],
            "upper": model["upper"],
            "overflow": (model["split"]["overflow_pitch"], model["split"]["overflow_roll"]),
            "channels": model["channels"],
            "servo": servo,
        },
        "plates": plates,
        "columns": columns,
        "levers": levers,
        "rods": rods,
        "head": {"centre": pivot_upper, "axis": upper_basis[2], "pivot": pivot_upper},
    }


def build_from_channels(channels, g=None, profile=None):
    """The drawing from the five offsets, which is what the running app has."""
    angles = N.unmix(channels)
    return build(angles["yaw"], angles["pitch"], angles["roll"], g, profile)


def to_body(scene, neck_point, head_point, right_hint=(1.0, 0.0, 0.0)):
    """Place a normalised scene on a tracked body, in the body's own units.

    The normalised Z axis becomes the body's Neck -> Head direction and X its
    right, so the drawn head plate sits where the tracked head is and the base
    at the tracked neck.
    """
    axis = sub(head_point, neck_point)
    lever = length(axis)
    z_axis = unit(axis, (0.0, 0.0, 1.0))
    x_axis = unit(sub(right_hint, scale(z_axis, dot(right_hint, z_axis))), (1.0, 0.0, 0.0))
    y_axis = (z_axis[1] * x_axis[2] - z_axis[2] * x_axis[1],
              z_axis[2] * x_axis[0] - z_axis[0] * x_axis[2],
              z_axis[0] * x_axis[1] - z_axis[1] * x_axis[0])
    basis = (x_axis, y_axis, z_axis)

    def place(point):
        return add(neck_point, scale(matvec(basis, point), lever))

    def place_basis(b):
        return tuple(unit(matvec(basis, a)) for a in b)

    out = {"lever": lever, "frame": basis, "angles": scene["angles"],
           "geometry": scene["geometry"], "profile": scene["profile"],
           "plates": [], "columns": [], "levers": [], "rods": [], "head": {}}
    out["plates"] = [{"name": p["name"], "centre": place(p["centre"]),
                      "basis": place_basis(p["basis"]),
                      "right": p["right"] * lever, "front": p["front"] * lever,
                      "thickness": p["thickness"] * lever} for p in scene["plates"]]
    out["columns"] = [{"name": c["name"], "tail": place(c["tail"]), "head": place(c["head"])}
                      for c in scene["columns"]]
    out["levers"] = [{"name": l["name"], "stage": l["stage"], "side": l["side"],
                      "base": place(l["base"]), "tip": place(l["tip"]),
                      "axis": unit(matvec(basis, l["axis"]))} for l in scene["levers"]]
    out["rods"] = [{"name": r["name"], "stage": r["stage"], "side": r["side"],
                    "tail": place(r["tail"]), "head": place(r["head"])} for r in scene["rods"]]
    out["head"] = {"centre": place(scene["head"]["centre"]),
                   "axis": unit(matvec(basis, scene["head"]["axis"])),
                   "pivot": place(scene["head"]["pivot"])}
    return out


# ---------------------------------------------------------------------------
# Reporting.
# ---------------------------------------------------------------------------


def report(yaw, pitch, roll, g=None, profile=None):
    """A text block: the angles, the five servos, and the linkage beside them."""
    scene = build(yaw, pitch, roll, g, profile)
    a = scene["angles"]
    lines = []
    lines.append("neck mech   yaw %+6.2f  pitch %+6.2f  roll %+6.2f  (head %+6.2f / %+6.2f)"
                 % (yaw, pitch, roll, a["head"][0], a["head"][1]))
    lines.append("  stages    lower %+6.2f / %+6.2f    upper %+6.2f / %+6.2f  (pitch / roll)"
                 % (a["lower"][0], a["lower"][1], a["upper"][0], a["upper"][1]))
    lines.append("  %-12s %9s %9s %9s %6s" % ("channel", "offset", "servo", "horn", "flag"))
    for name in ("NeckYaw", "LowerLeft", "LowerRight", "UpperLeft", "UpperRight"):
        s = a["servo"][name]
        horn = "   --   " if s.get("horn_offset_deg") is None else "%+7.2f" % s["horn_offset_deg"]
        flag = "clamped" if s["limited"] else ""
        if not s.get("reach", True):
            flag = (flag + " no-reach").strip()
        lines.append("  %-12s %+9.2f %+9.2f %9s %6s"
                     % (name, s["channel_deg"], s["servo_offset_deg"], horn, flag))
    lines.append("  servo config: %s" % scene["profile"]["source"])
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# Desmos: the same linkage as a parametric graph.
# ---------------------------------------------------------------------------

COLOURS = {"shaft": "#c74440", "bridge": "#2d70b3", "plate": "#388c46",
           "column": "#aaaaaa", "motor": "#fa7e19", "head": "#6042a6"}

def _f(value):
    text = "%.6f" % value
    text = text.rstrip("0").rstrip(".")
    return "0" if text in ("-0", "") else text


def _p(name, x, y, z):
    return "%s = (%s, %s, %s)" % (name, x, y, z)


def _rot_terms(lines, tag, pitch_name, roll_name):
    """Emit the scalars of one plate rotation: axis, angle, cos, sin, 1 - cos.

    A plate tilts by ONE rotation of (pitch, roll), not a pitch followed by a
    roll, so the graph needs the axis and the angle rather than two cos/sin
    pairs. `max(1e-9, ...)` keeps the axis well defined at the neutral.
    """
    lines.append("  %sa = max(1e-9, sqrt((d2r*%s)^2 + (d2r*%s)^2))" % (tag, pitch_name, roll_name))
    lines.append("  %skx = d2r*%s / %sa" % (tag, pitch_name, tag))
    lines.append("  %sky = d2r*%s / %sa" % (tag, roll_name, tag))
    lines.append("  %sc = cos(%sa)" % (tag, tag))
    lines.append("  %ss = sin(%sa)" % (tag, tag))
    lines.append("  %su = 1 - %sc" % (tag, tag))


def _seg(name, a, b, colour):
    return "%s = vector(%s, %s) @{ color: \"%s\" }" % (name, a, b, colour)


def _horn_block(lines, tag, motor, ball, yax, zax, g):
    """Emit the circle/sphere solve for one horn, in the parent's Y-Z plane."""
    rv, rd = _f(g["lever"]), _f(g["rod"])
    v, c, q, w = "v" + tag, "c" + tag, "q" + tag, "w" + tag
    r2, k, tip = "R2" + tag, "k" + tag, "T" + tag
    lines.append("  %s = %s - %s" % (v, ball, motor))
    lines.append("  %s = ((%s)^2 + |%s|^2 - (%s)^2) / (2 * %s)" % (c, rv, v, rd, rv))
    lines.append("  %s = %s.x * %s.x + %s.y * %s.y + %s.z * %s.z" % (q, v, yax, v, yax, v, yax))
    lines.append("  %s = %s.x * %s.x + %s.y * %s.y + %s.z * %s.z" % (w, v, zax, v, zax, v, zax))
    lines.append("  %s = %s^2 + %s^2" % (r2, q, w))
    lines.append("  %s = -sqrt(max(0, 1 - %s^2 / %s)) / sqrt(%s)" % (k, c, r2, r2))
    lines.append("  %s = %s + %s * ((%s / %s * %s - %s * %s) * %s + (%s / %s * %s + %s * %s) * %s)"
                 % (tip, motor, rv, c, r2, q, k, w, yax, c, r2, w, k, q, zax))


def to_desmos(g=None, yaw=0.0, pitch=0.0, roll=0.0, profile=None):
    """The linkage as Desmos 3D text, driven by the `yaw`, `pitch`, `roll` sliders.

    The algebra is the closed form in `solve_horn` written out, so the graph is
    the same linkage the Python draws rather than an animation of it. Header
    comments carry the numbers this build produces, so a mis-signed graph is
    visible without leaving Desmos.
    """
    if g is None:
        g = geometry()

    hs, sp, ed = _f(g["stage"]), _f(g["span"]), _f(g["edge"])
    rv, rd, ne = _f(g["lever"]), _f(g["rod"]), _f(g["neutral_deg"])
    gp, gr = _f(N.PITCH_GAIN), _f(N.ROLL_GAIN)
    up_p, lo_p = _f(N.UPPER_PITCH_LIMIT), _f(N.LOWER_PITCH_LIMIT)
    up_r, lo_r = _f(N.UPPER_ROLL_LIMIT), _f(N.LOWER_ROLL_LIMIT)
    hp, hr = _f(N.HEAD_PITCH_RANGE), _f(N.HEAD_ROLL_RANGE)
    ya, yl = _f(N.YAW_GAIN), _f(N.YAW_LIMIT)

    sample = build(yaw, pitch, roll, g, profile)
    lines = []
    lines.append("# Generated by tools\\derivation\\neck_mech.py --desmos")
    lines.append("# Paste into desmos.com/3d. Sliders: yaw, pitch, roll (degrees).")
    lines.append("# Normalised: F_13 = 1 is the whole Neck -> Head span, two stages of F_4.")
    lines.append("# Reference numbers from the Python model at these slider values:")
    lines.append("#   head plate centre = (%s, %s, %s)"
                 % tuple(_f(v) for v in sample["head"]["centre"]))
    lines.append("#   head plate axis   = (%s, %s, %s)"
                 % tuple(_f(v) for v in sample["head"]["axis"]))
    for name in ("LowerLeft", "LowerRight", "UpperLeft", "UpperRight"):
        s = sample["angles"]["servo"][name]
        lines.append("#   %-11s channel %+7.2f  servo %+7.2f  horn %+7.2f%s"
                     % (name, s["channel_deg"], s["servo_deg"] - 90.0,
                        s["horn_offset_deg"], "  (clamped)" if s["limited"] else ""))
    lines.append("")
    lines.append("yaw = 0")
    lines.append("pitch = 0")
    lines.append("roll = 0")
    lines.append("")
    lines.append("folder \"Chapter 11 split\" {")
    for name, expr in (
            ("hp", "max(-%s, min(%s, pitch))" % (hp, hp)),
            ("hr", "max(-%s, min(%s, roll))" % (hr, hr)),
            ("rqP", "hp * %s" % gp),
            ("rqR", "hr * %s" % gr),
            ("upP", "max(-%s, min(%s, rqP))" % (up_p, up_p)),
            ("loP", "max(-%s, min(%s, rqP - upP))" % (lo_p, lo_p)),
            ("upR", "max(-%s, min(%s, rqR))" % (up_r, up_r)),
            ("loR", "max(-%s, min(%s, rqR - upR))" % (lo_r, lo_r)),
            ("lP", "loP / %s" % gp), ("lR", "loR / %s" % gr),
            ("uP", "upP / %s" % gp), ("uR", "upR / %s" % gr),
            ("yawServo", "max(-%s, min(%s, yaw * %s))" % (yl, yl, ya))):
        lines.append("  %s = %s" % (name, expr))
    lines.append("}")
    lines.append("")
    lines.append("folder \"Frames\" {")
    for name, expr in (
            ("d2r", "0.0174532925199433"),
            ("cy", "cos(d2r * yaw)"), ("sy", "sin(d2r * yaw)")):
        lines.append("  %s = %s" % (name, expr))
    lines.append("  " + _p("Bx", "cy", "-sy", "0"))
    lines.append("  " + _p("By", "sy", "cy", "0"))
    lines.append("  " + _p("Bz", "0", "0", "1"))
    _rot_terms(lines, "l", "lP", "lR")
    _rot_terms(lines, "u", "uP", "uR")
    # The lower plate, in the yawed frame: one rotation of (lP, lR), no order.
    lines.append("  " + _p("Qx", "lc + lu*lkx^2", "lu*lkx*lky", "-ls*lky"))
    lines.append("  " + _p("Qy", "lu*lkx*lky", "lc + lu*lky^2", "ls*lkx"))
    lines.append("  " + _p("Qz", "ls*lky", "0 - ls*lkx", "lc"))
    for out, src in (("Lx", "Qx"), ("Ly", "Qy"), ("Lz", "Qz")):
        lines.append("  " + _p(out, "%s.x*cy + %s.y*sy" % (src, src),
                               "0 - %s.x*sy + %s.y*cy" % (src, src), "%s.z" % src))
    # The upper pair rides on the lower plate, so its own rotation is applied in
    # the lower plate's frame: a product of two rotations, in that order.
    lines.append("  " + _p("Vx", "uc + uu*ukx^2", "uu*ukx*uky", "-us*uky"))
    lines.append("  " + _p("Vy", "uu*ukx*uky", "uc + uu*uky^2", "us*ukx"))
    lines.append("  " + _p("Vz", "us*uky", "0 - us*ukx", "uc"))
    lines.append("  Ux = Vx.x*Lx + Vx.y*Ly + Vx.z*Lz")
    lines.append("  Uy = Vy.x*Lx + Vy.y*Ly + Vy.z*Lz")
    lines.append("  Uz = Vz.x*Lx + Vz.y*Ly + Vz.z*Lz")
    lines.append("}")
    lines.append("")
    lines.append("folder \"Columns and pivots\" {")
    lines.append("  " + _p("P0", "0", "0", hs))
    lines.append("  P1 = P0 + %s * Lz" % hs)
    lines.append("  " + _seg("colA", "(0,0,0)", "P0", COLOURS["column"]))
    lines.append("  " + _seg("colB", "P0", "P1", COLOURS["column"]))
    lines.append("}")
    lines.append("")
    lines.append("folder \"Lower stage\" {")
    lines.append("  M0L = %s * Bx + %s * By" % (sp, ed))
    lines.append("  M0R = 0 - %s * Bx + %s * By" % (sp, ed))
    lines.append("  B0L = P0 + %s * Lx + %s * Ly" % (sp, ed))
    lines.append("  B0R = P0 - %s * Lx + %s * Ly" % (sp, ed))
    _horn_block(lines, "0L", "M0L", "B0L", "By", "Bz", g)
    _horn_block(lines, "0R", "M0R", "B0R", "By", "Bz", g)
    lines.append("  " + _seg("shaft0L", "M0L", "T0L", COLOURS["shaft"]))
    lines.append("  " + _seg("shaft0R", "M0R", "T0R", COLOURS["shaft"]))
    lines.append("  " + _seg("bridge0L", "T0L", "B0L", COLOURS["bridge"]))
    lines.append("  " + _seg("bridge0R", "T0R", "B0R", COLOURS["bridge"]))
    lines.append("  " + _p("p0fL", "P0.x + %s*Lx.x + %s*Ly.x" % (sp, ed),
                           "P0.y + %s*Lx.y + %s*Ly.y" % (sp, ed),
                           "P0.z + %s*Lx.z + %s*Ly.z" % (sp, ed)))
    lines.append("  " + _p("p0fR", "P0.x - %s*Lx.x + %s*Ly.x" % (sp, ed),
                           "P0.y - %s*Lx.y + %s*Ly.y" % (sp, ed),
                           "P0.z - %s*Lx.z + %s*Ly.z" % (sp, ed)))
    lines.append("  " + _p("p0bL", "P0.x + %s*Lx.x - %s*Ly.x" % (sp, ed),
                           "P0.y + %s*Lx.y - %s*Ly.y" % (sp, ed),
                           "P0.z + %s*Lx.z - %s*Ly.z" % (sp, ed)))
    lines.append("  " + _p("p0bR", "P0.x - %s*Lx.x - %s*Ly.x" % (sp, ed),
                           "P0.y - %s*Lx.y - %s*Ly.y" % (sp, ed),
                           "P0.z - %s*Lx.z - %s*Ly.z" % (sp, ed)))
    for name, a, b in (("pf0", "p0fL", "p0fR"), ("pb0", "p0bL", "p0bR"),
                       ("pl0", "p0bL", "p0fL"), ("pr0", "p0fR", "p0bR")):
        lines.append("  " + _seg(name, a, b, COLOURS["plate"]))
    lines.append("}")
    lines.append("")
    lines.append("folder \"Upper stage and head plate\" {")
    lines.append("  M1L = P0 + %s * Lx + %s * Ly" % (sp, ed))
    lines.append("  M1R = P0 - %s * Lx + %s * Ly" % (sp, ed))
    lines.append("  B1L = P1 + %s * Ux + %s * Uy" % (sp, ed))
    lines.append("  B1R = P1 - %s * Ux + %s * Uy" % (sp, ed))
    _horn_block(lines, "1L", "M1L", "B1L", "Ly", "Lz", g)
    _horn_block(lines, "1R", "M1R", "B1R", "Ly", "Lz", g)
    lines.append("  " + _seg("shaft1L", "M1L", "T1L", COLOURS["shaft"]))
    lines.append("  " + _seg("shaft1R", "M1R", "T1R", COLOURS["shaft"]))
    lines.append("  " + _seg("bridge1L", "T1L", "B1L", COLOURS["bridge"]))
    lines.append("  " + _seg("bridge1R", "T1R", "B1R", COLOURS["bridge"]))
    lines.append("  " + _p("p1fL", "P1.x + %s*Ux.x + %s*Uy.x" % (sp, ed),
                           "P1.y + %s*Ux.y + %s*Uy.y" % (sp, ed),
                           "P1.z + %s*Ux.z + %s*Uy.z" % (sp, ed)))
    lines.append("  " + _p("p1fR", "P1.x - %s*Ux.x + %s*Uy.x" % (sp, ed),
                           "P1.y - %s*Ux.y + %s*Uy.y" % (sp, ed),
                           "P1.z - %s*Ux.z + %s*Uy.z" % (sp, ed)))
    lines.append("  " + _p("p1bL", "P1.x + %s*Ux.x - %s*Uy.x" % (sp, ed),
                           "P1.y + %s*Ux.y - %s*Uy.y" % (sp, ed),
                           "P1.z + %s*Ux.z - %s*Uy.z" % (sp, ed)))
    lines.append("  " + _p("p1bR", "P1.x - %s*Ux.x - %s*Uy.x" % (sp, ed),
                           "P1.y - %s*Ux.y - %s*Uy.y" % (sp, ed),
                           "P1.z - %s*Ux.z - %s*Uy.z" % (sp, ed)))
    for name, a, b in (("pf1", "p1fL", "p1fR"), ("pb1", "p1bL", "p1bR"),
                       ("pl1", "p1bL", "p1fL"), ("pr1", "p1fR", "p1bR")):
        lines.append("  " + _seg(name, a, b, COLOURS["head"]))
    lines.append("  " + _seg("headAxis", "(0,0,0)", "P1", COLOURS["motor"]))
    lines.append("}")
    lines.append("")
    lines.append("# Neutral lever angle: %s deg above the plate." % ne)
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# The app model: the same linkage as rows in the shipped ik/fk model files.
#
# One text, two anchors. The IK block hangs on J_Neck -> J_Head and reads the
# five channel outputs the neck folder already declares; the FK block hangs on
# F_Neck -> F_Head and reads five channel inputs, because the forward model has
# no neck folder of its own. Everything else - frames, plates, columns, the
# circle/sphere horn solve - is identical, so a sign can only be wrong in one
# place.
#
# The rows stay inside the app's own dialect (dot, cross, u_nit, d_eg2rad,
# max/min guards) because that is the language the other part folders are
# written in; verify_neck_mech.py section J gives its evaluator the same five
# helpers so it can score the shipped text.
# ---------------------------------------------------------------------------

MODEL_SOURCES = {
    "ik": {
        "input_folder": "Inputs",
        "base": "J_Neck",
        "top": "J_Head",
        "yaw": "A_NeckYaw",
        "lower_right": "A_NeckLowerRight",
        "lower_left": "A_NeckLowerLeft",
        "upper_right": "A_NeckUpperRight",
        "upper_left": "A_NeckUpperLeft",
        "live_gains": True,
        "inputs": (
            'J_Neck = (0, 0.07, 0) @{ input: "Neck", unit: "m" }',
            'J_Head = (0, 0.21, 0) @{ input: "Head", unit: "m" }',
        ),
    },
    "fk": {
        "input_folder": "Angle input",
        "base": "F_Neck",
        "top": "F_Head",
        "yaw": "Q_NeckYaw",
        "lower_right": "Q_NeckLowerRight",
        "lower_left": "Q_NeckLowerLeft",
        "upper_right": "Q_NeckUpperRight",
        "upper_left": "Q_NeckUpperLeft",
        "live_gains": False,
        "inputs": (
            'Q_NeckYaw = 0 @{ input: "ik.NeckYaw", unit: "deg" }',
            'Q_NeckLowerRight = 0 @{ input: "ik.NeckLowerRight", unit: "deg" }',
            'Q_NeckLowerLeft = 0 @{ input: "ik.NeckLowerLeft", unit: "deg" }',
            'Q_NeckUpperRight = 0 @{ input: "ik.NeckUpperRight", unit: "deg" }',
            'Q_NeckUpperLeft = 0 @{ input: "ik.NeckUpperLeft", unit: "deg" }',
        ),
    },
}


def model_inputs(model):
    """The input rows that model file needs before the block can evaluate."""
    return list(MODEL_SOURCES[model]["inputs"])


def _pt(name, expr):
    return "  %s = %s @{ unit: \"m\" }" % (name, expr)


def to_model(model="ik", g=None):
    """The linkage as app model rows, for `ik` or `fk`.

    The rows are the closed form in `solve_horn` and the plate frames of
    `build`, written in the app's dialect and in the body's units: every local
    point is scaled by the tracked `norm(Head - Neck)`, so the drawing follows
    the body instead of assuming a millimetre.
    """
    if model not in MODEL_SOURCES:
        raise ValueError("model must be one of %s" % ", ".join(sorted(MODEL_SOURCES)))

    if g is None:
        g = geometry()

    src = MODEL_SOURCES[model]
    lever, rod = _f(g["lever"]), _f(g["rod"])
    stage, span, edge = _f(g["stage"]), _f(g["span"]), _f(g["edge"])
    plate_right = _f(g["span"] * 1.15)     # the base plate is a little wider
    base_name, top_name = src["base"], src["top"]

    lines = []
    lines.append('folder "Neck mechanism" {')
    lines.append('  "Chapter 11 section 11: the two-stage neck linkage as rows. The plates are placed at the attitude the neck folder commands, the horns are solved from the rigid rods, and every point is scaled by norm(Head - Neck), so this is a drawing of the body rather than a millimetre model."')
    lines.append('  "Nothing here carries an output channel. The five channel angles stay in the neck folder; these rows only place hardware, and graph expression hides one row and the bones that start at it."')

    lines.append('')
    lines.append('  "The frame: Z up the tracked neck, X the torso lateral, Y = Z x X."')
    lines.append('  G_NeckBase = %s' % base_name)
    lines.append('  G_NeckTop = %s' % top_name)
    lines.append('  G_NeckSpan = max(1e-9, norm(G_NeckTop - G_NeckBase))')
    lines.append('  G_NeckZ = (G_NeckTop - G_NeckBase) / G_NeckSpan')
    lines.append('  G_NeckX0 = T_Lat - G_NeckZ * dot(T_Lat, G_NeckZ)')
    lines.append('  G_NeckX = G_NeckX0 / max(1e-9, norm(G_NeckX0))')
    lines.append('  G_NeckY = cross(G_NeckZ, G_NeckX)')

    lines.append('')
    lines.append('  "The gains and the direction signs: live Advanced parameters in the inverse model, the MathParameters defaults as literals in the forward one, which declares no math inputs."')
    if src["live_gains"]:
        for gain, prefix in (("Yaw", "P_NeckYawGain"), ("Pitch", "P_NeckPitchGain"),
                             ("Roll", "P_NeckRollGain")):
            lines.append('  G_Neck%sGain = %s' % (gain, prefix))
        for sign, prefix in (("Yaw", "P_NeckYawDirection"), ("Pitch", "P_NeckPitchDirection"),
                             ("Roll", "P_NeckRollDirection")):
            lines.append('  G_Neck%sSign = %s' % (sign, prefix))
    else:
        lines.append('  "A literal that falls behind an Advanced edit is the bug this fallback is for; the forward resolver cannot read math.* yet."')
        for gain, value in (("Yaw", N.YAW_GAIN), ("Pitch", N.PITCH_GAIN), ("Roll", N.ROLL_GAIN)):
            lines.append('  G_Neck%sGain = %s' % (gain, _f(value)))
        for sign, value in (("Yaw", N.YAW_DIRECTION), ("Pitch", N.PITCH_DIRECTION),
                            ("Roll", N.ROLL_DIRECTION)):
            lines.append('  G_Neck%sSign = %s' % (sign, _f(value)))

    lines.append('')
    lines.append('  "Yaw first: the base yaw basis is X and Y turned about Z."')
    lines.append('  G_NeckYaw = %s / G_NeckYawSign / G_NeckYawGain' % src["yaw"])
    lines.append('  G_NeckCy = cos(d_eg2rad(G_NeckYaw))')
    lines.append('  G_NeckSy = sin(d_eg2rad(G_NeckYaw))')
    lines.append('  G_NeckBx = G_NeckX * G_NeckCy - G_NeckY * G_NeckSy')
    lines.append('  G_NeckBy = G_NeckX * G_NeckSy + G_NeckY * G_NeckCy')

    lines.append('')
    lines.append('  "The five offsets back to the four stage tilts: the exact inverse of the neck mix, so the drawing follows the channel angles whatever produced them."')
    lines.append('  G_NeckLowerPitch = (%s - %s) * 0.5 / G_NeckPitchSign / G_NeckPitchGain'
                 % (src["lower_left"], src["lower_right"]))
    lines.append('  G_NeckLowerRoll = (0 - (%s + %s)) * 0.5 / G_NeckRollSign / G_NeckRollGain'
                 % (src["lower_right"], src["lower_left"]))
    lines.append('  G_NeckUpperPitch = (%s - %s) * 0.5 / G_NeckPitchSign / G_NeckPitchGain'
                 % (src["upper_left"], src["upper_right"]))
    lines.append('  G_NeckUpperRoll = (%s + %s) * 0.5 / G_NeckRollSign / G_NeckRollGain'
                 % (src["upper_right"], src["upper_left"]))

    for tag, pitch_row, roll_row in (("L", "G_NeckLowerPitch", "G_NeckLowerRoll"),
                                     ("U", "G_NeckUpperPitch", "G_NeckUpperRoll")):
        lines.append('')
        lines.append('  "One rotation of (%s, %s) - never a pitch then a roll: axis and angle of the pair."'
                     % (pitch_row, roll_row))
        lines.append('  G_Neck%sp = d_eg2rad(%s)' % (tag, pitch_row))
        lines.append('  G_Neck%sr = d_eg2rad(%s)' % (tag, roll_row))
        lines.append('  G_Neck%sa = max(1e-9, sqrt((G_Neck%sp ^ 2) + (G_Neck%sr ^ 2)))' % (tag, tag, tag))
        lines.append('  G_Neck%skx = G_Neck%sp / G_Neck%sa' % (tag, tag, tag))
        lines.append('  G_Neck%sky = G_Neck%sr / G_Neck%sa' % (tag, tag, tag))
        lines.append('  G_Neck%sc = cos(G_Neck%sa)' % (tag, tag))
        lines.append('  G_Neck%ss = sin(G_Neck%sa)' % (tag, tag))
        lines.append('  G_Neck%su = 1 - G_Neck%sc' % (tag, tag))

    lines.append('')
    lines.append('  "The lower plate turns inside the yaw frame; the head plate turns inside the lower one."')
    lines.append('  G_NeckLx = G_NeckBx * (G_NeckLc + G_NeckLu * (G_NeckLkx ^ 2)) + G_NeckBy * (G_NeckLu * G_NeckLkx * G_NeckLky) + G_NeckZ * (0 - G_NeckLs * G_NeckLky)')
    lines.append('  G_NeckLy = G_NeckBx * (G_NeckLu * G_NeckLkx * G_NeckLky) + G_NeckBy * (G_NeckLc + G_NeckLu * (G_NeckLky ^ 2)) + G_NeckZ * (G_NeckLs * G_NeckLkx)')
    lines.append('  G_NeckLz = G_NeckBx * (G_NeckLs * G_NeckLky) + G_NeckBy * (0 - G_NeckLs * G_NeckLkx) + G_NeckZ * G_NeckLc')
    lines.append('  G_NeckUx = G_NeckLx * (G_NeckUc + G_NeckUu * (G_NeckUkx ^ 2)) + G_NeckLy * (G_NeckUu * G_NeckUkx * G_NeckUky) + G_NeckLz * (0 - G_NeckUs * G_NeckUky)')
    lines.append('  G_NeckUy = G_NeckLx * (G_NeckUu * G_NeckUkx * G_NeckUky) + G_NeckLy * (G_NeckUc + G_NeckUu * (G_NeckUky ^ 2)) + G_NeckLz * (G_NeckUs * G_NeckUkx)')
    lines.append('  G_NeckUz = G_NeckLx * (G_NeckUs * G_NeckUky) + G_NeckLy * (0 - G_NeckUs * G_NeckUkx) + G_NeckLz * G_NeckUc')

    lines.append('')
    lines.append('  "The column: the base, the lower pivot one stage up, the head pivot two."')
    lines.append(_pt("G_NeckPivotLow", "G_NeckBase + G_NeckZ * (%s * G_NeckSpan)" % stage))
    lines.append(_pt("G_NeckPivotHead", "G_NeckPivotLow + G_NeckLz * (%s * G_NeckSpan)" % stage))

    lines.append('')
    lines.append('  "Motors sit on the frame below each plate, balls on the plate itself, and the horn tip closes the rigid rod."')
    for tag, centre, bx, by in (("0L", "G_NeckBase", "G_NeckBx", "G_NeckBy"),
                                ("0R", "G_NeckBase", "G_NeckBx", "G_NeckBy"),
                                ("1L", "G_NeckPivotLow", "G_NeckLx", "G_NeckLy"),
                                ("1R", "G_NeckPivotLow", "G_NeckLx", "G_NeckLy")):
        side = "1" if tag[1] == "L" else "-1"
        lines.append(_pt("G_NeckMotor" + tag,
                         "%s + (%s * (%s * %s * G_NeckSpan) + %s * (%s * G_NeckSpan))"
                         % (centre, bx, side, span, by, edge)))
    for tag, centre, bx, by in (("0L", "G_NeckPivotLow", "G_NeckLx", "G_NeckLy"),
                                ("0R", "G_NeckPivotLow", "G_NeckLx", "G_NeckLy"),
                                ("1L", "G_NeckPivotHead", "G_NeckUx", "G_NeckUy"),
                                ("1R", "G_NeckPivotHead", "G_NeckUx", "G_NeckUy")):
        side = "1" if tag[1] == "L" else "-1"
        lines.append(_pt("G_NeckBall" + tag,
                         "%s + (%s * (%s * %s * G_NeckSpan) + %s * (%s * G_NeckSpan))"
                         % (centre, bx, side, span, by, edge)))

    lines.append('')
    lines.append('  "The horn: the circle about the motor meets the sphere about the ball, in the parent frame\'s Y-Z plane."')
    for tag, yax, zax in (("0L", "G_NeckBy", "G_NeckZ"), ("0R", "G_NeckBy", "G_NeckZ"),
                          ("1L", "G_NeckLy", "G_NeckLz"), ("1R", "G_NeckLy", "G_NeckLz")):
        lines.append('  G_NeckV%s = (G_NeckBall%s - G_NeckMotor%s) / G_NeckSpan' % (tag, tag, tag))
        lines.append('  G_NeckQ%s = dot(G_NeckV%s, %s)' % (tag, tag, yax))
        lines.append('  G_NeckW%s = dot(G_NeckV%s, %s)' % (tag, tag, zax))
        lines.append('  G_NeckR%s = (G_NeckQ%s ^ 2) + (G_NeckW%s ^ 2)' % (tag, tag, tag))
        lines.append('  G_NeckC%s = ((%s ^ 2) + dot(G_NeckV%s, G_NeckV%s) - (%s ^ 2)) / (2 * %s)'
                     % (tag, lever, tag, tag, rod, lever))
        lines.append('  G_NeckK%s = 0 - sqrt(max(0, 1 - (G_NeckC%s ^ 2) / max(1e-12, G_NeckR%s))) / sqrt(max(1e-12, G_NeckR%s))'
                     % (tag, tag, tag, tag))
        lines.append(_pt("G_NeckTip" + tag,
                         "G_NeckMotor%s + (%s * (%s * ((G_NeckC%s / max(1e-12, G_NeckR%s)) * G_NeckQ%s - G_NeckK%s * G_NeckW%s) + %s * ((G_NeckC%s / max(1e-12, G_NeckR%s)) * G_NeckW%s + G_NeckK%s * G_NeckQ%s)))"
                         % (tag, "%s * G_NeckSpan" % lever, yax, tag, tag, tag, tag, tag, zax,
                            tag, tag, tag, tag, tag)))

    lines.append('')
    lines.append('  "Plates: four corners each, on the plate plane."')
    for prefix, centre, bx, by, right, front in (
            ("PlateBase", "G_NeckBase", "G_NeckBx", "G_NeckBy", plate_right, plate_right),
            ("PlateLow", "G_NeckPivotLow", "G_NeckLx", "G_NeckLy", span, edge),
            ("PlateHead", "G_NeckPivotHead", "G_NeckUx", "G_NeckUy", span, edge)):
        for corner, sx, sy in (("FL", "1", "1"), ("FR", "-1", "1"),
                               ("BL", "1", "-1"), ("BR", "-1", "-1")):
            lines.append(_pt("G_Neck%s%s" % (prefix, corner),
                             "%s + (%s * (%s * %s * G_NeckSpan) + %s * (%s * %s * G_NeckSpan))"
                             % (centre, bx, sx, right, by, sy, front)))

    lines.append('} @{ collapsed: true }')
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# Command line.
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    import sys

    argv = sys.argv[1:]
    path = None
    if "--desmos" in argv:
        at = argv.index("--desmos")
        path = argv[at + 1] if at + 1 < len(argv) and not argv[at + 1].startswith("--") else "-"
    model_name = None
    if "--model" in argv:
        at = argv.index("--model")
        model_name = argv[at + 1] if at + 1 < len(argv) and not argv[at + 1].startswith("--") else "ik"
        if model_name not in MODEL_SOURCES:
            sys.stderr.write("--model takes one of: %s\n" % ", ".join(sorted(MODEL_SOURCES)))
            raise SystemExit(2)
    out_path = None
    if "--out" in argv:
        at = argv.index("--out")
        out_path = argv[at + 1] if at + 1 < len(argv) and not argv[at + 1].startswith("--") else "-"
    profile_path = None
    if "--profile" in argv:
        at = argv.index("--profile")
        profile_path = argv[at + 1] if at + 1 < len(argv) else None
    else:
        profile_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                    "..", "..", "Default Configs", "Servo", "Main Rig.xml")

    model = load_profile(profile_path)
    geo = geometry()

    if model_name is not None:
        text = to_model(model_name, geo)
        if out_path in (None, "-"):
            sys.stdout.write(text + "\n")
        else:
            with open(out_path, "w", encoding="ascii", newline="\n") as handle:
                handle.write(text + "\n")
            print("wrote %s (%d lines)" % (out_path, len(text.splitlines())))
        raise SystemExit(0)

    if path is not None:
        text = to_desmos(geo, 0.0, 0.0, 0.0, model)
        if path == "-":
            sys.stdout.write(text + "\n")
        else:
            with open(path, "w", encoding="ascii", newline="\n") as handle:
                handle.write(text + "\n")
            print("wrote %s (%d lines)" % (path, len(text.splitlines())))
    else:
        for pose in ((0.0, 0.0, 0.0), (0.0, 20.0, 0.0), (0.0, 0.0, 25.0),
                     (30.0, 15.0, -20.0), (0.0, 30.0, 30.0)):
            print(report(pose[0], pose[1], pose[2], geo, model))
            print()
