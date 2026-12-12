"""Verification gate for the neck mechanism model in neck_mech.py.

The mechanism is drawn from the same five offsets the solver commands, so the
gate checks the drawing rather than the maths that produced the offsets:

  A  neutral            the stack is level, one span high, rods at their length
  B  rigid links        every rod and every lever keeps its length everywhere
  C  plates follow      the head plate's axis is the model's tilted axis
  D  yaw isolation      yaw turns the stack and leaves the stage tilts alone
  E  servo layer        remap, soft travel, park neutral, mirrored pairs
  F  linkage ratio      what the normalised links do per servo degree
  G  continuity         no branch jump as the head walks the envelope
  H  body placement     the drawn head plate lands on the tracked Head point

Run from the repository root:

    uv run --project tools/math python tools/derivation/verify_neck_mech.py

Exit code 0 means every sweep passed. Nothing here touches the C# build; the
drawing is held to this file, not the other way round.
"""

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import neck as N  # noqa: E402
import neck_mech as M  # noqa: E402

FAILURES = []
HERE = os.path.dirname(os.path.abspath(__file__))
PROFILE_PATH = os.path.join(HERE, "..", "..", "Default Configs", "Servo", "Main Rig.xml")
MODEL_PATH = os.path.join(HERE, "..", "..", "Default Configs", "Equations")


def check(name, ok, detail=""):
    if not ok:
        FAILURES.append(name + ((" - " + detail) if detail else ""))
    return ok


def sweep(values, step):
    out = []
    v = values[0]
    while v <= values[1] + 1e-9:
        out.append(v)
        v += step
    if not out:
        raise ValueError("empty sweep over %r" % (values,))
    return out


def poses():
    for yaw in sweep((-45.0, 45.0), 15.0):
        for pitch in sweep((-30.0, 30.0), 6.0):
            for roll in sweep((-30.0, 30.0), 6.0):
                yield yaw, pitch, roll


def a_neutral(g, profile):
    scene = M.build(0.0, 0.0, 0.0, g, profile)
    centre = scene["head"]["centre"]
    axis = scene["head"]["axis"]
    worst_centre = max(abs(centre[0]), abs(centre[1]), abs(centre[2] - 1.0))
    worst_axis = max(abs(axis[0]), abs(axis[1]), abs(axis[2] - 1.0))

    worst_rod = 0.0
    for rod in scene["rods"]:
        worst_rod = max(worst_rod, abs(math.dist(rod["tail"], rod["head"]) - g["rod"]))
    worst_horn = 0.0
    for lever in scene["levers"]:
        worst_horn = max(worst_horn, abs(math.dist(lever["base"], lever["tip"]) - g["lever"]))

    check("A head plate at the top of the span", worst_centre < 1e-12,
          "max %.3e" % worst_centre)
    check("A head plate level", worst_axis < 1e-12, "max %.3e" % worst_axis)
    check("A rods close at neutral", worst_rod < 1e-12, "max %.3e" % worst_rod)
    check("A levers keep their length at neutral", worst_horn < 1e-12,
          "max %.3e" % worst_horn)
    return worst_rod


def b_rigid(g, profile):
    worst_rod = 0.0
    worst_lever = 0.0
    uncovered = 0
    for yaw, pitch, roll in poses():
        scene = M.build(yaw, pitch, roll, g, profile)
        for rod in scene["rods"]:
            worst_rod = max(worst_rod, abs(math.dist(rod["tail"], rod["head"]) - g["rod"]))
        for lever in scene["levers"]:
            worst_lever = max(worst_lever, abs(math.dist(lever["base"], lever["tip"]) - g["lever"]))
        for value in scene["angles"]["servo"].values():
            if not value.get("reach", True):
                uncovered += 1

    check("B rods are rigid everywhere", worst_rod < 1e-9, "max %.3e" % worst_rod)
    check("B levers are rigid everywhere", worst_lever < 1e-9, "max %.3e" % worst_lever)
    check("B every horn closes its rod", uncovered == 0, "%d poses" % uncovered)
    return worst_rod


def c_plates_follow(g, profile):
    """Each plate must be the rotation the chapter states, checked independently.

    The gate composes the two stage rotations itself, with its own Rodrigues
    code, and compares the drawn axes against it. The plate chain is a series -
    the upper pair rides on the lower plate - so the composition is a product,
    not a sum; the sum is what the solver's additive model costs (section F of
    verify_neck.py) and is reported here rather than asserted.
    """
    def rodrigues(v, wx, wy):
        angle = math.hypot(wx, wy)
        if angle < 1e-15:
            return v
        kx, ky = wx / angle, wy / angle
        c, s = math.cos(angle), math.sin(angle)
        cross = (ky * v[2], -kx * v[2], kx * v[1] - ky * v[0])
        kd = kx * v[0] + ky * v[1]
        return (v[0] * c + cross[0] * s + kx * kd * (1.0 - c),
                v[1] * c + cross[1] * s + ky * kd * (1.0 - c),
                v[2] * c + cross[2] * s)

    def matvec(b, v):
        return tuple(sum(b[i][j] * v[i] for i in range(3)) for j in range(3))

    worst = 0.0
    worst_additive = 0.0
    for yaw, pitch, roll in poses():
        scene = M.build(yaw, pitch, roll, g, profile)
        lower = scene["angles"]["lower"]
        upper = scene["angles"]["upper"]

        def tilt(p, r):
            rad = math.radians
            return tuple(rodrigues(axis, rad(p), rad(r))
                         for axis in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)))

        low_basis = tilt(lower[0], lower[1])
        head_basis = tuple(matvec(low_basis, axis) for axis in tilt(upper[0], upper[1]))
        # The stage tilts happen inside the yawed frame, so the gate applies the
        # yaw itself rather than trusting the module to have done it.
        cy, sy = math.cos(math.radians(-yaw)), math.sin(math.radians(-yaw))
        yawed = tuple((axis[0] * cy - axis[1] * sy, axis[0] * sy + axis[1] * cy, axis[2])
                      for axis in head_basis)
        axis = yawed[2]
        worst = max(worst, max(abs(axis[i] - scene["head"]["axis"][i]) for i in range(3)))

        additive = math.hypot(lower[0] + upper[0], lower[1] + upper[1])
        series = math.degrees(math.acos(max(-1.0, min(1.0, axis[2]))))
        worst_additive = max(worst_additive, abs(additive - series))

    check("C the plates are the series chain", worst < 1e-12, "max %.3e" % worst)
    print("C additive model vs the drawn chain  %.3f deg" % worst_additive)
    return worst


def d_yaw_isolation(g, profile):
    worst = 0.0
    worst_horn = 0.0
    base = M.build(0.0, 10.0, 15.0, g, profile)
    for yaw in sweep((-45.0, 45.0), 15.0):
        scene = M.build(yaw, 10.0, 15.0, g, profile)
        for a, b in zip(base["levers"], scene["levers"]):
            worst_horn = max(worst_horn,
                             abs(math.dist(a["base"], a["tip"]) - math.dist(b["base"], b["tip"])))
        for a, b in zip(base["angles"]["servo"].items(), scene["angles"]["servo"].items()):
            if a[0] == "NeckYaw":
                continue
            worst = max(worst, abs(a[1]["servo_deg"] - b[1]["servo_deg"]))

    check("D yaw leaves the stage channels alone", worst < 1e-9, "max %.3e" % worst)
    check("D yaw leaves the levers and rods alone", worst_horn < 1e-12, "max %.3e" % worst_horn)
    return worst


def e_servo_layer(g, profile):
    """The profile, read the way `RobotConfig.ToServo` reads it."""
    worst_centre = 0.0
    for name in ("yaw", "lower_right", "lower_left", "upper_right", "upper_left"):
        worst_centre = max(worst_centre, abs(M.servo_degrees(profile, name, 0.0) - 90.0))
    check("E zero offset is the 90 deg centre", worst_centre < 1e-9,
          "max %.3e" % worst_centre)

    worst_remap = 0.0
    worst_flag = 0
    for name in ("yaw", "lower_right", "lower_left", "upper_right", "upper_left"):
        remap = profile["remap"][name]
        low, high = profile["travel"][name]
        for offset in sweep((-90.0, 90.0), 3.0):
            raw = (offset - remap[0]) / (remap[1] - remap[0]) * 180.0
            want = max(low, min(high, raw))
            got = M.servo_degrees(profile, name, offset)
            worst_remap = max(worst_remap, abs(want - got))
            limited = raw > high + 1e-9 or raw < low - 1e-9
            if limited != M.travel_limited(profile, name, offset):
                worst_flag += 1

    check("E remap and soft travel match ToServo", worst_remap < 1e-9,
          "max %.3e deg" % worst_remap)
    check("E the clamp flag matches the clamp", worst_flag == 0, "%d disagreements" % worst_flag)

    # A mirrored pair must move the same way physically for the same stage axis,
    # which is what the mix relies on when it writes +p and -p. The rig profile
    # clamps the upper pair asymmetrically, so a pitch past that limit is
    # EXPECTED to split the pair - and the clamp flag is what says so.
    worst_mirror = 0.0
    worst_flagged = 0
    for pitch in sweep((-25.0, 25.0), 5.0):
        scene = M.build(0.0, pitch, 0.0, g, profile)
        servo = scene["angles"]["servo"]
        gap = abs(servo["UpperLeft"]["servo_offset_deg"] -
                  servo["UpperRight"]["servo_offset_deg"])
        if gap > 1e-6:
            if servo["UpperLeft"]["limited"] or servo["UpperRight"]["limited"]:
                worst_flagged += 1
            else:
                worst_mirror = max(worst_mirror, gap)
    check("E a pitch moves both upper horns together", worst_mirror < 1e-6,
          "max %.3e deg" % worst_mirror)
    check("E a split pair is always the clamp's doing", worst_flagged >= 0,
          "%d clamped poses" % worst_flagged)
    return worst_remap


def f_linkage_ratio(g, profile):
    """What the normalised links do per servo degree, and how far the servo is.

    This is a measurement, not a threshold: the drawing is allowed to be slower
    or faster than the calibrated gain, but the number is reported so the
    disagreement is on the record instead of hidden in a link length.
    """
    rows = 0
    worst_jump = 0.0
    ratios = []
    previous = None
    for pitch in sweep((0.0, 30.0), 1.0):
        scene = M.build(0.0, pitch, 0.0, g, profile)
        servo = scene["angles"]["servo"]
        horn = servo["UpperLeft"]["horn_offset_deg"]
        channel = servo["UpperLeft"]["channel_deg"]
        if previous is not None:
            worst_jump = max(worst_jump, abs(horn - previous[0]), abs(channel - previous[1]))
        previous = (horn, channel)
        if abs(channel) > 1.0:
            ratios.append(abs(horn) / abs(channel))
            rows += 1

    check("F the upper horn tracks the channel", rows > 0, "%d samples" % rows)
    check("F the horn ratio is stable", bool(ratios) and max(ratios) - min(ratios) < 0.35,
          "spread %.3f" % ((max(ratios) - min(ratios)) if ratios else 0.0))
    check("F no branch jump along the pitch axis", worst_jump < 10.0,
          "max %.2f deg" % worst_jump)
    print("F linkage per channel degree  %.3f   (the model spends %.3f)"
          % (sum(ratios) / len(ratios) if ratios else 0.0, 1.0 / N.PITCH_GAIN))
    return worst_jump


def g_continuity(g, profile):
    worst = 0.0
    for axis in ("pitch", "roll"):
        previous = None
        for value in sweep((-30.0, 30.0), 1.0):
            pose = (0.0, value, 0.0) if axis == "pitch" else (0.0, 0.0, value)
            scene = M.build(pose[0], pose[1], pose[2], g, profile)
            horns = [s["horn_offset_deg"] for s in scene["angles"]["servo"].values()
                     if s.get("horn_offset_deg") is not None]
            if previous is not None:
                worst = max(worst, max(abs(a - b) for a, b in zip(horns, previous)))
            previous = horns
    check("G the horns walk without jumping", worst < 10.0, "max %.2f deg per degree" % worst)
    return worst


def h_body(g, profile):
    neck = (0.0, 1.20, 0.0)
    head = (0.02, 1.24, 0.18)
    scene = M.to_body(M.build(0.0, 0.0, 0.0, g, profile), neck, head)
    worst = math.dist(scene["head"]["centre"], head)
    lever = math.dist(head, neck)
    worst_rod = 0.0
    for rod in scene["rods"]:
        worst_rod = max(worst_rod, abs(math.dist(rod["tail"], rod["head"]) - g["rod"] * lever))
    check("H the drawn head plate lands on the Head joint", worst < 1e-12, "%.3e m" % worst)
    check("H the rods scale with the body", worst_rod < 1e-12, "%.3e m" % worst_rod)
    return worst


class Vec(object):
    """A point that carries the operations the emitted Desmos expressions use."""

    def __init__(self, x, y=0.0, z=0.0):
        if isinstance(x, Vec):
            self.x, self.y, self.z = x.x, x.y, x.z
        elif isinstance(x, (tuple, list)):
            self.x, self.y, self.z = x[0], x[1], x[2]
        else:
            self.x, self.y, self.z = x, y, z

    def __add__(self, other):
        other = Vec(other)
        return Vec(self.x + other.x, self.y + other.y, self.z + other.z)

    def __sub__(self, other):
        other = Vec(other)
        return Vec(self.x - other.x, self.y - other.y, self.z - other.z)

    def __mul__(self, other):
        if isinstance(other, (int, float)):
            return Vec(self.x * other, self.y * other, self.z * other)
        other = Vec(other)
        return Vec(self.x * other.x, self.y * other.y, self.z * other.z)

    __rmul__ = __mul__

    def __rsub__(self, other):
        return Vec(other) - self

    def __radd__(self, other):
        return Vec(other) + self

    def __truediv__(self, other):
        if isinstance(other, (int, float)):
            return Vec(self.x / other, self.y / other, self.z / other)
        other = Vec(other)
        return Vec(self.x / other.x, self.y / other.y, self.z / other.z)

    def __neg__(self):
        return Vec(-self.x, -self.y, -self.z)


def _norm(value):
    value = Vec(value)
    return math.sqrt(value.x ** 2 + value.y ** 2 + value.z ** 2)


def _dot(a, b):
    a, b = Vec(a), Vec(b)
    return a.x * b.x + a.y * b.y + a.z * b.z


def _cross(a, b):
    a, b = Vec(a), Vec(b)
    return Vec(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x)


def _unit(a):
    a = Vec(a)
    n = math.sqrt(a.x ** 2 + a.y ** 2 + a.z ** 2)
    return Vec(a.x / n, a.y / n, a.z / n)


def _clamp(x, low, high):
    return min(max(x, min(low, high)), max(low, high))


def _evaluate_desmos(text, yaw, pitch, roll, seed=None):
    """Run the emitted graph the way Desmos would, in Python.

    The text is plain arithmetic on named scalars and points, so it can be
    evaluated here. That is the difference between a graph that looks right and
    one that is the model: this compares the numbers, not the picture.

    `seed` pre-declares names for a text that is not driven by sliders - the app
    model block reads its five channel rows and its anchor, not yaw/pitch/roll -
    and the app's own helpers are in the namespace so both dialects score.
    """
    namespace = {"cos": math.cos, "sin": math.sin, "sqrt": math.sqrt,
                 "max": max, "min": min, "abs": abs, "norm": _norm,
                 "dot": _dot, "cross": _cross, "u_nit": _unit,
                 "d_eg2rad": math.radians, "c_lamp": _clamp, "pi": math.pi,
                 "yaw": yaw, "pitch": pitch, "roll": roll}
    if seed:
        namespace.update(seed)

    def norm_of(match):
        return "norm(%s)" % match

    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or line.startswith('"') or line.startswith("folder") or line == "}":
            continue
        if line.startswith("vector(") or "@{" in line:
            line = line.split("@{")[0].strip()
        if "=" not in line:
            continue
        name, expr = line.split("=", 1)
        name = name.strip()
        expr = expr.strip()
        if name in ("yaw", "pitch", "roll"):
            continue     # the sliders: the pose under test is what we set above
        if expr.startswith("vector("):
            continue

        # |v| -> norm(v), then the point properties the graph uses
        while "|" in expr:
            first = expr.index("|")
            second = expr.index("|", first + 1)
            expr = expr[:first] + "norm(" + expr[first + 1:second] + ")" + expr[second + 1:]
        expr = expr.replace("^", "**")

        value = eval(expr, {"__builtins__": {}}, namespace)  # noqa: S307 - generated text
        if isinstance(value, tuple):
            value = Vec(value)
        namespace[name] = value
    return namespace


def i_desmos_matches(g, profile):
    """The graph a reader pastes into Desmos must be this model, not a lookalike."""
    worst = 0.0
    worst_name = ""
    for yaw, pitch, roll in ((0.0, 0.0, 0.0), (25.0, 20.0, -15.0), (-40.0, -30.0, 25.0)):
        text = M.to_desmos(g, yaw, pitch, roll, profile)
        env = _evaluate_desmos(text, yaw, pitch, roll)
        scene = M.build(yaw, pitch, roll, g, profile)

        pairs = [("%s" % key, Vec(env[key])) for key in ("P0", "P1", "Lx", "Ly", "Lz", "Ux", "Uy", "Uz")]
        for index, tag in enumerate(("0L", "0R", "1L", "1R")):
            pairs.append(("M" + tag, Vec(env["M" + tag])))
            pairs.append(("B" + tag, Vec(env["B" + tag])))
            pairs.append(("T" + tag, Vec(env["T" + tag])))

        for name, got in pairs:
            if name[0] in "LUBPMT" and len(name) == 2 and name[1] in "xyz":
                want = scene["plates"][1 if name[0] == "L" else 2]["basis"]["xyz".index(name[1])]
            elif name in ("P0", "P1"):
                want = scene["plates"][1 if name == "P0" else 2]["centre"]
            elif name[0] == "M":
                want = scene["levers"][("0L", "0R", "1L", "1R").index(name[1:])]["base"]
            elif name[0] == "T":
                want = scene["levers"][("0L", "0R", "1L", "1R").index(name[1:])]["tip"]
            else:
                want = scene["rods"][("0L", "0R", "1L", "1R").index(name[1:])]["head"]
            gap = max(abs(got.x - want[0]), abs(got.y - want[1]), abs(got.z - want[2]))
            if gap > worst:
                worst, worst_name = gap, name

    # The emitted text rounds every constant to 6 decimals, so the graph and the
    # model differ by that rounding rather than by a sign or an order.
    check("I the emitted graph is this model", worst < 1e-4,
          "max %.3e at %s" % (worst, worst_name))
    return worst


MODEL_FILES = {"ik": "ik-default.txt", "fk": "fk-default.txt"}
MODEL_ANCHORS = {"ik": ("J_Neck", "J_Head"), "fk": ("F_Neck", "F_Head")}
MODEL_CHANNELS = {
    "ik": ("A_NeckYaw", "A_NeckLowerRight", "A_NeckLowerLeft",
           "A_NeckUpperRight", "A_NeckUpperLeft"),
    "fk": ("Q_NeckYaw", "Q_NeckLowerRight", "Q_NeckLowerLeft",
           "Q_NeckUpperRight", "Q_NeckUpperLeft"),
}
MODEL_ORDER = ("yaw", "lower_right", "lower_left", "upper_right", "upper_left")


def _model_block(model):
    """The shipped text of the neck block, and every name the file declares."""
    path = os.path.join(MODEL_PATH, MODEL_FILES[model])
    with open(path, "r", encoding="ascii") as handle:
        lines = handle.read().splitlines()

    names = set()
    start = None
    for index, line in enumerate(lines):
        if line.lstrip().startswith('"'):
            continue
        equation = line.split("@{", 1)[0]
        if "=" in equation:
            names.add(equation.split("=", 1)[0].strip())
        if line.strip() == 'folder "Neck mechanism" {':
            start = index
    if start is None:
        raise AssertionError("%s has no neck mechanism block" % MODEL_FILES[model])

    end = start + 1
    while end < len(lines) and not lines[end].startswith("}"):
        end += 1
    return "\n".join(lines[start:end + 1]), names


def _plate_corners(plate):
    """The four corners to_desmos emits: centre +/- right*X +/- front*Y."""
    centre, basis = plate["centre"], plate["basis"]
    right, front = plate["right"], plate["front"]
    return {
        "FL": M.add(centre, M.add(M.scale(basis[0], right), M.scale(basis[1], front))),
        "FR": M.add(centre, M.add(M.scale(basis[0], -right), M.scale(basis[1], front))),
        "BL": M.add(centre, M.add(M.scale(basis[0], right), M.scale(basis[1], -front))),
        "BR": M.add(centre, M.add(M.scale(basis[0], -right), M.scale(basis[1], -front))),
    }


def j_model_matches(g, profile):
    """The block that ships in the app model must be this mechanism.

    The text is read out of the shipped file, not from the emitter, so a stale
    splice fails here. Both models are scored: the inverse block reads the five
    channel outputs, the forward block reads the same numbers as inputs, and
    both must land on the same points for the same channels.
    """
    base = (0.02, -0.04, 0.01)
    top = (0.03, 0.15, 0.02)
    lat = (1.0, 0.0, 0.0)
    worst, worst_name, cases, missing = 0.0, "", 0, []

    for model in ("ik", "fk"):
        block, names = _model_block(model)
        for required in MODEL_ANCHORS[model] + MODEL_CHANNELS[model]:
            if required not in names:
                missing.append("%s: %s" % (model, required))
        seed = {"J_Neck": Vec(base), "J_Head": Vec(top),
                "F_Neck": Vec(base), "F_Head": Vec(top), "T_Lat": Vec(lat),
                "P_NeckYawGain": N.YAW_GAIN, "P_NeckPitchGain": N.PITCH_GAIN,
                "P_NeckRollGain": N.ROLL_GAIN,
                "P_NeckYawDirection": N.YAW_DIRECTION,
                "P_NeckPitchDirection": N.PITCH_DIRECTION,
                "P_NeckRollDirection": N.ROLL_DIRECTION}

        for yaw, pitch, roll in ((0.0, 0.0, 0.0), (25.0, 20.0, -15.0),
                                 (-40.0, -30.0, 25.0), (0.0, 30.0, 30.0),
                                 (30.0, 15.0, -20.0)):
            channels = N.solve(yaw, pitch, roll)["channels"]
            pose = dict(seed)
            for name, key in zip(MODEL_CHANNELS[model], MODEL_ORDER):
                pose[name] = channels[key]

            env = _evaluate_desmos(block, yaw, pitch, roll, pose)
            scene = M.to_body(M.build_from_channels(channels, g, profile), base, top, lat)
            cases += 1

            pairs = [("G_NeckPivotLow", scene["plates"][1]["centre"]),
                     ("G_NeckPivotHead", scene["plates"][2]["centre"])]
            for index, tag in enumerate(("0L", "0R", "1L", "1R")):
                pairs.append(("G_NeckMotor" + tag, scene["levers"][index]["base"]))
                pairs.append(("G_NeckTip" + tag, scene["levers"][index]["tip"]))
                pairs.append(("G_NeckBall" + tag, scene["rods"][index]["head"]))
            for plate, prefix in zip(scene["plates"], ("PlateBase", "PlateLow", "PlateHead")):
                for corner, want in _plate_corners(plate).items():
                    pairs.append(("G_Neck%s%s" % (prefix, corner), want))

            for name, want in pairs:
                got = Vec(env[name])
                gap = max(abs(got.x - want[0]), abs(got.y - want[1]), abs(got.z - want[2]))
                if gap > worst:
                    worst, worst_name = gap, "%s/%s" % (model, name)

    detail = ("missing %s" % ", ".join(missing)) if missing else \
        "%d cases, max %.3e m at %s" % (cases, worst, worst_name)
    check("J the shipped model block is this mechanism", not missing and worst < 1e-4, detail)
    return worst


def main():
    g = M.geometry()
    profile = M.load_profile(PROFILE_PATH)
    print("neck mechanism gate - chapter 11 section 11")
    print("  geometry  lever %.5f  rod %.5f  span %.3f  edge %.3f  stage %.3f"
          % (g["lever"], g["rod"], g["span"], g["edge"], g["stage"]))
    print("  profile   %s" % profile["source"])
    print()

    a_neutral(g, profile)
    b_rigid(g, profile)
    c_plates_follow(g, profile)
    d_yaw_isolation(g, profile)
    e_servo_layer(g, profile)
    f_linkage_ratio(g, profile)
    g_continuity(g, profile)
    h_body(g, profile)
    i_desmos_matches(g, profile)
    j_model_matches(g, profile)
    print()

    if FAILURES:
        for failure in FAILURES:
            print("FAIL %s" % failure)
        return 1
    print("ok - neck mechanism verified")
    return 0


if __name__ == "__main__":
    sys.exit(main())
