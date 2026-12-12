"""check_model_text.py - score the shipped model text for the two arm revisions.

This is the quick check that runs after an expression edit and before a build:
it reads `Default Configs\\Equations\\ik-default.txt` and `fk-default.txt`,
evaluates the rows that changed, and compares them with the independent chain in
`fk.py`. It scores the text that ships, not a copy of the algebra, which is the
point: a transcription slip in the file is what this catches.

Two sections:

  S  shoulder roll weighted, pitch/yaw not - the shipped shoulder folder against a
     body built from a known roll, plus the hinge invariant the elbow relies on,
     the parallel release, the band weight, the folded arm and the pitch/yaw share
  W  wrist forward is the ZXY tail        - the shipped forward wrist rows
     against the chain the inverse solves, at bent wrists where the old
     horizontal-then-tilt form was wrong

Run from the repository root:

    uv run --project tools/math python tools/derivation/check_model_text.py

Exit code 0 means both sections passed. Nothing here touches the build, the
servo map or the serial link; it is not a substitute for the in-app gates
(`model selftest`, `verify partial`), which also cover the compiled modules.
"""
from __future__ import annotations

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import fk as F  # noqa: E402
import verify_neck_mech as V  # noqa: E402  - Vec and the app's vector helpers

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, "..", "..", "Default Configs", "Equations")

FAILURES = []
Vec = V.Vec


def check(name, ok, detail=""):
    if not ok:
        FAILURES.append(name + ((" - " + detail) if detail else ""))
    print("  %-58s %s%s" % (name, "ok" if ok else "FAIL", ("  " + detail) if detail else ""))
    return ok


# ---------------------------------------------------------------------------
# The model text, evaluated row by row.
# ---------------------------------------------------------------------------


def _split_top(text, separator=","):
    """Split on a separator that is not inside braces, brackets or parentheses."""
    parts, depth, start = [], 0, 0
    for index, char in enumerate(text):
        if char in "{([":
            depth += 1
        elif char in "})]":
            depth -= 1
        elif char == separator and depth == 0:
            parts.append(text[start:index])
            start = index + 1
    parts.append(text[start:])
    return parts


def _colon(text):
    """The index of the top-level `:` in a piecewise case, or -1."""
    depth = 0
    for index, char in enumerate(text):
        if char in "{([":
            depth += 1
        elif char in "})]":
            depth -= 1
        elif char == ":" and depth == 0:
            return index
    return -1


def _python(expr):
    """Model expression text -> a Python expression, piecewise included.

    A case list is `{condition: value, ..., default}`; the model evaluates it
    lazily in order, which is what the nested conditional below does.
    """
    out, index = [], 0
    while index < len(expr):
        char = expr[index]
        if char != "{":
            out.append(char)
            index += 1
            continue
        depth, end = 1, index + 1
        while depth:
            if expr[end] == "{":
                depth += 1
            elif expr[end] == "}":
                depth -= 1
            end += 1
        out.append("(" + _piecewise(expr[index + 1:end - 1]) + ")")
        index = end
    return "".join(out).replace("^", "**")


def _piecewise(inner):
    cases, default = [], None
    for part in _split_top(inner):
        cut = _colon(part)
        if cut < 0:
            default = part
        else:
            cases.append((part[:cut], part[cut + 1:]))
    text = _python(default if default is not None else "0")
    for condition, value in reversed(cases):
        text = "(%s if %s else %s)" % (_python(value), _python(condition), text)
    return text


def _strip_annotations(line):
    """Drop every `@{ ... }` annotation from a row."""
    out, index = [], 0
    while index < len(line):
        char = line[index]
        if char != "@":
            out.append(char)
            index += 1
            continue
        index += 1
        if index >= len(line) or line[index] != "{":
            continue
        depth = 0
        while index < len(line):
            if line[index] == "{":
                depth += 1
            elif line[index] == "}":
                depth -= 1
                if depth == 0:
                    index += 1
                    break
            index += 1
    return "".join(out).strip()


class ModelText(object):
    """One model file, evaluated with a seeded namespace.

    `folders` names the folders to run, in file order: the part rows depend on
    the model functions above them, so file order is evaluation order.
    """

    def __init__(self, name):
        with open(os.path.join(MODELS, name), "r", encoding="ascii") as handle:
            self.lines = handle.read().splitlines()

    def rows(self, folders):
        """(name, body) pairs of every row in the named folders."""
        wanted = set(folders)
        reading = False
        out = []
        for line in self.lines:
            stripped = line.strip()
            if stripped.startswith("folder "):
                reading = stripped[len('folder "'):].split('"')[0] in wanted
                continue
            if stripped.startswith("}"):
                reading = False
                continue
            if not reading or not stripped or stripped.startswith('"'):
                continue
            row = _strip_annotations(stripped)
            if "=" not in row:
                continue
            name, body = row.split("=", 1)
            out.append((name.strip(), body.strip()))
        return out

    def evaluate(self, folders, seed):
        namespace = {
            "pi": math.pi, "sin": math.sin, "cos": math.cos, "tan": math.tan,
            "asin": math.asin, "acos": math.acos, "atan": math.atan,
            "atan2": math.atan2, "sqrt": math.sqrt, "abs": abs,
            "min": min, "max": max, "floor": math.floor, "ceil": math.ceil,
            "round": round, "sign": lambda x: (x > 0) - (x < 0),
            "exp": math.exp, "ln": math.log, "log10": math.log10,
            "mod": math.fmod, "true": True, "false": False,
            "dot": V._dot, "cross": V._cross, "norm": V._norm,
        }
        namespace.update(seed)
        # The evaluator's namespace is the globals dict too, so a model function
        # defined as a lambda can still see the helpers and the earlier rows.
        namespace["__builtins__"] = {}

        for name, body in self.rows(folders):
            if "(" in name:
                function, params = name.split("(", 1)
                params = [part.strip() for part in params.rstrip(")").split(",")]
                namespace[function] = eval(
                    "lambda %s: %s" % (", ".join(params), _python(body)),
                    namespace)  # noqa: S307 - generated text
                continue
            value = eval(_python(body), namespace)  # noqa: S307 - generated text
            namespace[name] = Vec(value) if isinstance(value, tuple) else value
        return namespace


# ---------------------------------------------------------------------------
# S - the shoulder roll is solved, not weighted.
# ---------------------------------------------------------------------------

SHOULDER = {"left": ("L", "Inverse Kinematics Shoulder Left"),
            "right": ("R", "Inverse Kinematics Shoulder Right")}


def _body(roll, bend, side, pitch=0.0, yaw=0.0):
    """Torso frame plus a shoulder, elbow and wrist from a known arm."""
    frame = np.column_stack([np.array([1.0, 0.0, 0.0]),
                             np.array([0.0, 0.0, -1.0]),
                             np.array([0.0, 1.0, 0.0])])
    _, chain = F.shoulder_chain(side, {"p": pitch, "y": yaw, "r": roll, "ep": bend}, frame)
    origin = np.array([-0.18 if side == "left" else 0.18, 0.0, 0.0])
    elbow = origin + chain["upper"] * 0.28
    wrist = elbow + chain["fore"] * 0.26
    return {"elbow": elbow, "wrist": wrist,
            "upper": chain["upper"], "hinge": chain["hinge"], "fore": chain["fore"]}


def _seed(side, body, previous=0.0):
    tag = SHOULDER[side][0]
    return {
        "J_SpineShoulder": Vec(0.0, 0.0, 0.0),
        "J_SpineMid": Vec(0.0, -0.3, 0.0),
        "J_ShoulderL": Vec(-0.18, 0.0, 0.0),
        "J_ShoulderR": Vec(0.18, 0.0, 0.0),
        "J_Elbow" + tag: _v(body["elbow"]),
        "J_Wrist" + tag: _v(body["wrist"]),
        "P_Prev" + tag + "ShoulderPitch": 0.0,
        "P_Prev" + tag + "ShoulderYaw": 0.0,
        "P_Prev" + tag + "ShoulderRoll": previous,
        "P_RollReference" + tag: 0.0,
        "P_ShoulderYawLimit": 88.0, "P_ShoulderYawBlendStart": 80.0,
        "P_ShoulderRollLow": 10.0, "P_ShoulderRollHigh": 30.0,
        "P_ShoulderRollHardHoldSin": 1e-6,
        "P_JointLimit": 180.0, "P_WristPitchLimit": 88.0, "P_WristBlendStart": 80.0,
        "P_ThumbPalmGate": 0.015,
    }


def _v(values):
    """A Vec from a numpy row, a tuple or a Vec."""
    if isinstance(values, (tuple, list)):
        return Vec(values)
    return Vec(float(values[0]), float(values[1]), float(values[2]))


def _wrap(angle):
    return (angle + 180.0) % 360.0 - 180.0


def _weight(bend):
    """The compiled Weight(sine): 0 at P_ShoulderRollLow, 1 at P_ShoulderRollHigh."""
    sine = math.sin(math.radians(bend))
    low = math.sin(math.radians(10.0))
    high = math.sin(math.radians(30.0))
    if sine <= low:
        return 0.0
    if sine >= high:
        return 1.0
    t = (sine - low) / (high - low)
    return t * t * (3.0 - 2.0 * t)


def s_shoulder_roll():
    """The shipped roll is the weighted measured twist; pitch and yaw are not.

    The twist cases also carry a pitched and yawed arm, because the roll is measured
    from the lateral axis projected onto the elbow plane, and that identity with h0
    only shows up off the neutral torso line.
    """
    model = ModelText("ik-default.txt")
    cases, worst, hinge_worst, ortho_worst = 0, 0.0, 0.0, 0.0
    release_ok, band_ok, folded_ok, share_ok = True, True, True, True
    release_worst, band_worst, share_worst = 0.0, 0.0, 0.0

    for side in ("left", "right"):
        tag, folder = SHOULDER[side]
        folders = ("Model functions", "Torso", folder)
        for roll in (-60.0, -20.0, 0.0, 25.0, 70.0):
            for bend in (35.0, 60.0, 90.0, 130.0):
                for pitch, yaw in ((0.0, 0.0), (20.0, 40.0)):
                    body = _body(roll, bend, side, pitch=pitch, yaw=yaw)
                    env = model.evaluate(folders, _seed(side, body))
                    cases += 1
                    worst = max(worst, abs(_wrap(float(env["A_" + tag + "ShoulderRoll"]) - roll)))

                    hinge = Vec(env[tag + "_ShoulderHinge"])
                    normal = np.cross(body["upper"], body["fore"])
                    normal = normal / np.linalg.norm(normal)
                    hinge_worst = max(hinge_worst, max(abs(hinge.x - normal[0]),
                                                       abs(hinge.y - normal[1]),
                                                       abs(hinge.z - normal[2])))
                    upper = Vec(env[tag + "_ShoulderUpper"])
                    ortho_worst = max(ortho_worst, abs(upper.x * hinge.x + upper.y * hinge.y +
                                                       upper.z * hinge.z))

        # A parallel arm releases to the calibration zero, whatever it held before.
        for bend in (5.0, 9.0):
            body = _body(40.0, bend, side)
            env = model.evaluate(folders, _seed(side, body, previous=7.0))
            released = abs(_wrap(float(env["A_" + tag + "ShoulderRoll"])))
            release_worst = max(release_worst, released)
            release_ok = release_ok and released < 1e-12

        # Inside the band the twist is faded by the compiled weight: not held, not full.
        for bend in (12.0, 20.0, 29.0):
            body = _body(40.0, bend, side)
            env = model.evaluate(folders, _seed(side, body, previous=7.0))
            expected = _wrap(_weight(bend) * 40.0)
            error = abs(_wrap(float(env["A_" + tag + "ShoulderRoll"]) - expected))
            band_worst = max(band_worst, error)
            band_ok = band_ok and error < 1e-9

        # A folded arm keeps the weight at 1, where the sine falls for the wrong reason.
        body = _body(40.0, 160.0, side)
        env = model.evaluate(folders, _seed(side, body, previous=7.0))
        folded_ok = folded_ok and abs(_wrap(float(env["A_" + tag + "ShoulderRoll"]) - 40.0)) < 1e-9

        # The weight must stay out of pitch and yaw: sweep the elbow, hold the arm.
        share = None
        for bend in (5.0, 12.0, 20.0, 29.0, 60.0, 130.0):
            body = _body(40.0, bend, side, pitch=35.0, yaw=20.0)
            env = model.evaluate(folders, _seed(side, body))
            pair = (float(env["A_" + tag + "ShoulderPitch"]), float(env["A_" + tag + "ShoulderYaw"]))
            if share is None:
                share = pair
                continue
            error = max(abs(pair[0] - share[0]), abs(pair[1] - share[1]))
            share_worst = max(share_worst, error)
            share_ok = share_ok and error < 1e-12

    check("S the shipped roll is the weighted measured twist (%d cases)" % cases,
          worst < 1e-9, "worst %.2e deg" % worst)
    check("S the shipped hinge is the elbow plane normal", hinge_worst < 1e-9,
          "worst %.2e" % hinge_worst)
    check("S the hinge stays perpendicular to the upper arm", ortho_worst < 1e-12,
          "worst %.2e" % ortho_worst)
    check("S a parallel arm releases to the calibration zero", release_ok,
          "bend 5-9 deg, worst %.2e deg" % release_worst)
    check("S the band fades the twist by Weight(sine)", band_ok,
          "bend 12-29 deg, worst %.2e deg" % band_worst)
    check("S a folded arm keeps the weight at 1", folded_ok, "bend 160 deg")
    check("S the elbow weight never reaches pitch or yaw", share_ok,
          "bend 5-130 deg, worst %.2e deg" % share_worst)


# ---------------------------------------------------------------------------
# W - the forward wrist is the ZXY tail the inverse solves.
# ---------------------------------------------------------------------------

WRIST = {"L": "Forward Kinematics Wrist Left", "R": "Forward Kinematics Wrist Right"}


def _zxy(hinge, fore, er, wp, wy):
    """The chain's own tail: pre = (hinge, fore x hinge, fore), then Rz Rx Ry."""
    basis = np.column_stack([np.asarray(hinge, dtype=float),
                             np.cross(fore, hinge),
                             np.asarray(fore, dtype=float)])
    for axis, angle in ((2, er), (0, wp), (1, wy)):
        basis = F.rodrigues(basis[:, axis], angle) @ basis
    return basis[:, 2], basis[:, 0]


def _old_form(hinge, fore, er, wp, wy, want):
    """The expression this change replaced: horizontal, then tilted."""
    side = F.rodrigues(fore, er) @ hinge
    normal = np.cross(fore, side)
    normal = normal / np.linalg.norm(normal)
    horizontal = (fore * math.cos(math.radians(wy)) +
                  side * math.sin(math.radians(wy)))
    old = horizontal * math.cos(math.radians(wp)) - normal * math.sin(math.radians(wp))
    old = old / np.linalg.norm(old)
    return float(np.linalg.norm(old - want))


def w_wrist_forward():
    """The shipped hand and thumb directions rebuild the chain at a bent wrist."""
    model = ModelText("fk-default.txt")
    fore = np.array([0.2, 0.6, -0.75])
    fore = fore / np.linalg.norm(fore)
    hinge = np.cross(fore, np.array([0.0, 1.0, 0.0]))
    hinge = hinge / np.linalg.norm(hinge)

    cases, worst_dir, worst_thumb, old_worst = 0, 0.0, 0.0, 0.0
    for tag in ("L", "R"):
        for er in (-120.0, -30.0, 0.0, 45.0, 120.0):
            for wp in (-80.0, -45.0, 0.0, 45.0, 80.0):
                for wy in (-150.0, -60.0, 0.0, 60.0, 150.0):
                    want, want_thumb = _zxy(hinge, fore, er, wp, wy)
                    env = model.evaluate(("Model functions", WRIST[tag]), {
                        tag + "_ShoulderHinge": _v(hinge),
                        tag + "_ElbowFore": _v(fore),
                        "Q_" + tag + "ElbowRoll": er,
                        "Q_" + tag + "WristPitch": wp,
                        "Q_" + tag + "WristYaw": wy,
                        "F_Wrist" + tag: Vec(0.0, 0.0, 0.0),
                        "L_WristHand" + tag: 0.09,
                        "L_HandTip" + tag: 0.07,
                        "L_HandThumb" + tag: 0.05,
                    })
                    got = Vec(env[tag + "_WristHandDir"])
                    thumb = Vec(env[tag + "_WristThumbDir"])
                    cases += 1
                    worst_dir = max(worst_dir, max(abs(got.x - want[0]),
                                                   abs(got.y - want[1]),
                                                   abs(got.z - want[2])))
                    worst_thumb = max(worst_thumb, max(abs(thumb.x - want_thumb[0]),
                                                       abs(thumb.y - want_thumb[1]),
                                                       abs(thumb.z - want_thumb[2])))
                    old_worst = max(old_worst, _old_form(hinge, fore, er, wp, wy, want))

    check("W the shipped hand direction is the ZXY tail (%d cases)" % cases,
          worst_dir < 1e-9, "worst %.2e" % worst_dir)
    check("W the shipped thumb axis is that tail's X", worst_thumb < 1e-9,
          "worst %.2e" % worst_thumb)
    print("  %-58s %.3f" % ("W the replaced horizontal form was off by up to", old_worst))


def main():
    print("model text check - the two arm revisions")
    print()
    s_shoulder_roll()
    print()
    w_wrist_forward()
    print()
    if FAILURES:
        for failure in FAILURES:
            print("FAIL " + failure)
        return 1
    print("ok - the shipped model text matches the chain")
    return 0


if __name__ == "__main__":
    sys.exit(main())
