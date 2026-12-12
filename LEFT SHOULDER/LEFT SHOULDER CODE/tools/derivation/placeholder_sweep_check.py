"""Compare a placeholder verification CSV with the Python oracle.

The placeholder writes one row per body with `verify poses`, `verify sweep`,
`verify all` or `sweep record`. Each row carries the sixteen joints, the angles
the body was built from, the neck angles it asked for, the C# solver's output,
the C# forward rebuild and the five neck channel offsets. This script re-solves
the same joints with the independent oracle (`fk.py`, `ik.py`, `neck.py`) and
reports four legs plus the neck:

    P1  C# angles   vs oracle angles      (the shipping inverse)
    P2  oracle      vs the pose's angles  (does the pose invert at all)
    P3  C# rebuilt joints vs the row      (the shipping forward, C# only)
    P4  oracle angles through fk.py vs the row (the oracle's own forward)
    neck  head direction and five channels vs neck.py

Rows are classified by the kind the C# wrote:

    ideal / noise / pose / path   scored
    band                          reported: a wrist channel is in its blend band
    guard                         reported: the roll or yaw gate is active

The hand point is scored at the two joints that decide it only when the wrist
is straight. A bent wrist is reported separately: the shipping forward draws the
2-DOF wrist with the elbow hinge standing in for the palm side, which is exact
only near a straight wrist, and that is a property of the drawing model rather
than of this test.

    uv run --project tools/math python tools/derivation/placeholder_sweep_check.py <csv> [...]

Exit code 0 means every scored value is inside tolerance and the counts print.
"""
from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import fk  # noqa: E402
import ik  # noqa: E402
import neck as neckmod  # noqa: E402
from placeholder_slices import option, parse_holds, slice_tables  # noqa: E402
from placeholder_slices import parse_holds, option, slice_tables  # noqa: E402

# Float32 C# against float64 numpy. The derivation's own tests run at 1e-6; the
# shipping ceiling is the float32 arithmetic, so 1e-3 deg and 1e-4 m are honest.
TOL_ANG = 1e-3
TOL_PT = 1e-4
TOL_NECK = 1e-3

KEYS = ("p", "y", "r", "ep", "er", "wp", "wy")
SCORED = ("ideal", "noise", "pose", "path")
SIDE = {
    "left": {"prefix": "l", "shoulder": "shoulder_l", "elbow": "elbow_l",
             "wrist": "wrist_l", "hand": "hand_l", "thumb": "thumb_l",
             "tip": "hand_tip_l"},
    "right": {"prefix": "r", "shoulder": "shoulder_r", "elbow": "elbow_r",
              "wrist": "wrist_r", "hand": "hand_r", "thumb": "thumb_r",
              "tip": "hand_tip_r"},
}

# The canonical body leans the head 0.09 of its length forward, so the yaw
# compass has a horizon to read against (12_PlaceholderKinect.cs).
HEAD_LEAN = 0.09


def delta(a, b):
    """Signed difference on (-180, 180]."""
    d = (a - b) % 360.0
    return d - 360.0 if d > 180.0 else d


def point(row, name):
    return np.array((float(row[name + "_x"]), float(row[name + "_y"]),
                     float(row[name + "_z"])), dtype=float)


def torso(frame_cols):
    """The neck frame as the runtime builds it: (right, up, front).

    `ik.torso_frame` returns (lat, fwd, up) with lat toward the right shoulder.
    The neck's TryFrame negates right and front together when the chest faces
    the camera, so its right is the opposite of ik's lateral axis. Replicated
    here, because a sign here reads as a sign error in the neck angles.
    """
    lat, fwd, up = frame_cols[:, 0], frame_cols[:, 1], frame_cols[:, 2]
    front = np.cross(lat, up)
    if float(np.dot(front, np.array([0.0, 0.0, -1.0]))) < 0.0:
        return (-lat, up, -front)
    return (lat, up, front)



def neutral_head(nframe):
    right, up, front = nframe
    d = up + front * HEAD_LEAN
    n = float(np.linalg.norm(d))
    return d / n if n > 1e-12 else up


def neck_channels(row):
    """The five neck offsets the oracle would command for this body.

    One helper for every reader: it folds the +180/-180 heading seam onto the
    runtime's representation, so a documented clamp never reads as a difference.
    """
    frame = ik.torso_frame(point(row, "spine_shoulder"), point(row, "spine_mid"),
                           point(row, "shoulder_l"), point(row, "shoulder_r"))
    nframe = torso(frame)
    got = neckmod.bone_angles(neutral_head(nframe),
                              point(row, "head") - point(row, "neck"), nframe)
    if got is None:
        return None
    yaw = -got[0] if abs(abs(got[0]) - 180.0) < 0.5 else got[0]
    return neckmod.solve(yaw, got[1], got[2])["channels"]


def solve_row(row, side):
    spec = SIDE[side]
    frame = ik.torso_frame(point(row, "spine_shoulder"), point(row, "spine_mid"),
                           point(row, "shoulder_l"), point(row, "shoulder_r"))
    points = {
        "shoulder": point(row, spec["shoulder"]),
        "elbow": point(row, spec["elbow"]),
        "wrist": point(row, spec["wrist"]),
        "hand": point(row, spec["hand"]),
        "thumb": point(row, spec["thumb"]),
        "hand_tip": point(row, spec["tip"]),
    }
    return frame, ik.solve(frame, side, points)


def forward_row(row, side, angles, shoulder):
    spec = SIDE[side]
    frame = ik.torso_frame(point(row, "spine_shoulder"), point(row, "spine_mid"),
                           point(row, "shoulder_l"), point(row, "shoulder_r"))
    got = fk.fk_arm(frame, shoulder, angles, side)
    elbow = point(row, spec["elbow"])
    wrist = point(row, spec["wrist"])
    hand = point(row, spec["hand"])
    upper = got["upper"] * float(np.linalg.norm(elbow - shoulder))
    fore = got["fore"] * float(np.linalg.norm(wrist - elbow))
    handv = got["hand_dir"] * float(np.linalg.norm(hand - wrist))
    return shoulder + upper, shoulder + upper + fore, shoulder + upper + fore + handv


def wrist_straight(row):
    return all(abs(float(row[p + "_" + k])) <= 5.0
               for p in ("l", "r") for k in ("wp", "wy"))


def classify(row):
    return row["kind"]


class Worst:
    def __init__(self, label):
        self.label = label
        self.value = 0.0
        self.where = None
        self.over = 0

    def add(self, value, where, tolerance, scored):
        if value > self.value:
            self.value = value
            self.where = where
        if scored and value > tolerance:
            self.over += 1


class Samples:
    """A distribution, for a leg that has no pass/fail line.

    A captured frame carries no intended pose, so the only comparison left is the
    C# solver against the oracle. That is a measurement, not a gate: mean, p95 and
    max answer what a capture can answer, and a tolerance would invent a target.
    """

    def __init__(self):
        self.values = []

    def note(self, value):
        self.values.append(value)

    def line(self, key, unit):
        if not self.values:
            return None
        a = np.array(self.values, dtype=float)
        return (f"  {key:<16}{float(a.mean()):>10.2e}{float(np.percentile(a, 95)):>10.2e}"
                f"{float(a.max()):>10.2e}{len(self.values):>7}   {unit}")


class Track:
    """Worst value for one channel, split into scored and everything seen."""

    def __init__(self):
        self.scored = 0.0
        self.scored_at = None
        self.any = 0.0
        self.any_at = None

    def note(self, value, where, scored):
        if value > self.any:
            self.any = value
            self.any_at = where
        if scored and value > self.scored:
            self.scored = value
            self.scored_at = where


MARK_KIND = {"band": "*", "guard": "**"}


def main(argv):
    per_channel = "--per-channel" in argv
    value_flags = ("--slice-part", "--slice-cols", "--slice-rows",
                   "--slice-hold", "--max-tables")
    paths = []
    skip = False
    for arg in argv[1:]:
        if skip:
            skip = False
            continue
        if arg in value_flags:
            skip = True
            continue
        if arg.startswith("--"):
            continue
        paths.append(arg)
    if not paths:
        print("usage: placeholder_sweep_check.py [--per-channel] <csv> [<csv> ...]")
        return 2

    p1 = Worst("P1 C# - oracle (deg)")
    p2 = Worst("P2 oracle - pose (deg)")
    p3 = Worst("P3 C# rebuilt - joints (m)")
    p4 = Worst("P4 oracle forward - joints (m)")
    neck_ang = Worst("neck angle (deg)")
    neck_map = Worst("neck map (deg)")
    hand = Worst("hand report-only (m)")

    # A live capture is measured, not scored, so it keeps its own distributions
    # instead of feeding the pass/fail trackers.
    live_ang = {k: Samples() for k in KEYS}
    live_pt = {name: Samples() for name in ("elbow", "wrist", "hand")}
    live_n = 0

    # One tracker per channel, so the same run can print a per-part table.
    per = {}
    for leg in ("P1", "P2", "P3", "P4", "neck_ang", "neck_map"):
        for key in ("p", "y", "r", "ep", "er", "wp", "wy",
                    "elbow", "wrist", "hand", "yaw", "pitch", "roll",
                    "ch0", "ch1", "ch2", "ch3", "ch4"):
            per[(leg, key)] = Track()

    counts = {"rows": 0, "scored": 0, "band": 0, "guard": 0,
              "ideal": 0, "noise": 0, "pose": 0, "path": 0, "live": 0}
    missing = []
    cells = []

    for name in paths:
        path = Path(name)
        if not path.exists():
            print(f"missing CSV: {path}")
            return 2
        with path.open(newline="", encoding="utf-8") as handle:
            rows = list(csv.DictReader(handle))
        if not rows:
            print(f"empty CSV: {path}")
            return 2

        for row in rows:
            kind = classify(row)
            scored = kind in SCORED
            counts["rows"] += 1
            counts[kind] = counts.get(kind, 0) + 1
            if scored:
                counts["scored"] += 1

            row_delta = {}
            for side in ("left", "right"):
                prefix = SIDE[side]["prefix"]
                frame, oracle = solve_row(row, side)
                for key in KEYS:
                    cs = float(row[prefix + "_" + key])
                    py = oracle.get(key)
                    # A captured frame writes an empty expectation on purpose; an
                    # empty cell is not zero, it is "there was no intended pose".
                    raw_want = row.get("exp_" + prefix + "_" + key)
                    want = float(raw_want) if raw_want else None
                    if py is None:
                        if scored:
                            missing.append((path.name, row["case"], side, key))
                        continue
                    d1 = abs(delta(cs, py))
                    p1.add(d1, f"{row['case']} {side[0]} {key}", TOL_ANG, scored)
                    per[("P1", key)].note(d1, f"{row['case']} {side[0]}", scored)
                    if kind == "live":
                        live_ang[key].note(d1)
                    if want is not None:
                        d2 = abs(delta(py, want))
                        p2.add(d2, f"{row['case']} {side[0]} {key}", TOL_ANG, scored)
                        per[("P2", key)].note(d2, f"{row['case']} {side[0]}", scored)
                    row_delta[key] = max(row_delta.get(key, 0.0), d1)

                # P3: the C# forward rebuild against the body it came from.
                for i, tag in enumerate(("le", "lw", "lh")):
                    if side == "right":
                        tag = ("re", "rw", "rh")[i]
                    rowpoint = ("elbow", "wrist", "hand")[i]
                    got = np.array((float(row["fw_" + tag + "_x"]),
                                    float(row["fw_" + tag + "_y"]),
                                    float(row["fw_" + tag + "_z"])), dtype=float)
                    d = float(np.linalg.norm(got - point(row, SIDE[side][rowpoint])))
                    scored_point = scored and not (i == 2 and not wrist_straight(row))
                    per[("P3", rowpoint)].note(d, f"{row['case']} {side[0]}", scored_point)
                    if kind == "live":
                        live_pt[rowpoint].note(d)
                    if i == 2 and not wrist_straight(row):
                        hand.add(d, f"{row['case']} {side}", TOL_PT, False)
                    else:
                        p3.add(d, f"{row['case']} {side} {rowpoint}", TOL_PT, scored)

                # P4: the oracle's angles through fk.py, at the row's own lengths.
                angles = {k: oracle.get(k) for k in KEYS}
                if all(v is not None for v in angles.values()):
                    e, w, h = forward_row(row, side, angles,
                                          point(row, SIDE[side]["shoulder"]))
                    for i, got in enumerate((e, w, h)):
                        rowpoint = ("elbow", "wrist", "hand")[i]
                        d = float(np.linalg.norm(got - point(row, SIDE[side][rowpoint])))
                        scored_point = scored and not (i == 2 and not wrist_straight(row))
                        per[("P4", rowpoint)].note(d, f"{row['case']} {side[0]}",
                                                   scored_point)
                        if i == 2 and not wrist_straight(row):
                            hand.add(d, f"{row['case']} {side}", TOL_PT, False)
                        else:
                            p4.add(d, f"{row['case']} {side} {rowpoint}", TOL_PT, scored)

            # Neck: the oracle's head decomposition, and the five-channel map.
            frame = ik.torso_frame(point(row, "spine_shoulder"), point(row, "spine_mid"),
                                   point(row, "shoulder_l"), point(row, "shoulder_r"))
            nframe = torso(frame)
            d_current = point(row, "head") - point(row, "neck")
            got = neckmod.bone_angles(neutral_head(nframe), d_current, nframe)
            if got is not None:
                for i, key in enumerate(("neck_ang_yaw", "neck_ang_pitch", "neck_ang_roll")):
                    cs = float(row[key])
                    d = abs(delta(cs, got[i])) if i == 0 else abs(cs - got[i])
                    neck_ang.add(d, f"{row['case']} neck[{i}]", TOL_NECK, scored)
                    per[("neck_ang", ("yaw", "pitch", "roll")[i])].note(
                        d, row["case"], scored)

            if got is not None:
                # +180 and -180 are one heading, but the map's clamp-then-direction
                # pair puts them at opposite ends. Fold the seam onto the C#
                # representation so a documented clamp cannot read as a solver
                # difference.
                yaw_for_map = -got[0] if abs(abs(got[0]) - 180.0) < 0.5 else got[0]
                chans = neckmod.solve(yaw_for_map, got[1], got[2])["channels"]
                order = ["yaw", "lower_right", "lower_left", "upper_right", "upper_left"]
                for i, key in enumerate(order):
                    cs = float(row["neck_" + str(i)])
                    d = abs(cs - chans[key])
                    neck_map.add(d, f"{row['case']} neck channel {i}", TOL_NECK, scored)
                    per[("neck_map", "ch" + str(i))].note(d, row["case"], scored)
                    row_delta["ch" + str(i)] = max(row_delta.get("ch" + str(i), 0.0), d)

            if kind == "live":
                live_n += 1
            else:
                cells.append({
                    "pose": tuple(round(float(row["exp_l_" + k]), 3) for k in KEYS),
                    "neck": tuple(round(float(row["exp_neck_" + k]), 3)
                                  for k in ("yaw", "pitch", "roll")),
                    "kind": kind,
                    "d": row_delta,
                })

    print(f"CSV      : {len(paths)} file(s)")
    print(f"rows     : {counts['rows']}  scored {counts['scored']} "
          f"(ideal {counts.get('ideal', 0)}, noise {counts.get('noise', 0)}, "
          f"pose {counts.get('pose', 0)}, path {counts.get('path', 0)}), "
          f"band {counts['band']}, guard {counts['guard']}, live {live_n}")

    if "--slices" in argv:
        slice_tables(cells)

    if per_channel:
        print()
        print("inverse, per joint (deg)")
        print(f"  {'joint':<16}{'P1 C#-oracle':>14}{'P2 oracle-pose':>16}"
              f"{'P1 all seen':>14}  P1 at")
        for key, label in (("p", "shoulder pitch"), ("y", "shoulder yaw"),
                           ("r", "shoulder roll"), ("ep", "elbow pitch"),
                           ("er", "elbow roll"), ("wp", "wrist pitch"),
                           ("wy", "wrist yaw")):
            a = per[("P1", key)]
            b = per[("P2", key)]
            print(f"  {label:<16}{a.scored:>14.2e}{b.scored:>16.2e}"
                  f"{a.any:>14.2e}  {a.scored_at or '-'}")

        print()
        print("forward, per point (m)")
        print(f"  {'point':<16}{'P3 C# rebuild':>14}{'P4 oracle fwd':>16}"
              f"{'P3 all seen':>14}  P3 at")
        for label in ("elbow", "wrist", "hand"):
            a = per[("P3", label)]
            b = per[("P4", label)]
            print(f"  {label:<16}{a.scored:>14.2e}{b.scored:>16.2e}"
                  f"{a.any:>14.2e}  {a.scored_at or '-'}")

        print()
        print("neck (deg)")
        print(f"  {'channel':<16}{'C# vs oracle':>14}{'all seen':>12}  at")
        for key, label in (("yaw", "head yaw"), ("pitch", "head pitch"),
                           ("roll", "head roll"), ("ch0", "ch0 neck yaw"),
                           ("ch1", "ch1 lower right"), ("ch2", "ch2 lower left"),
                           ("ch3", "ch3 upper right"), ("ch4", "ch4 upper left")):
            a = per[("neck_ang", key)] if key in ("yaw", "pitch", "roll") \
                else per[("neck_map", key)]
            print(f"  {label:<16}{a.scored:>14.2e}{a.any:>12.2e}  {a.scored_at or '-'}")

    print()
    for worst, tol in ((p1, TOL_ANG), (p2, TOL_ANG), (p3, TOL_PT),
                       (p4, TOL_PT), (neck_ang, TOL_NECK), (neck_map, TOL_NECK),
                       (hand, TOL_PT)):
        at = "" if worst.where is None else f"  @ {worst.where}"
        print(f"{worst.label:<30}{worst.value:>12.6e}  over {worst.over:<5} "
              f"(tol {tol:g}){at}")

    if live_n:
        print()
        print(f"live capture, measured not scored ({live_n} row(s)): a captured "
              f"frame has no intended pose")
        print(f"  {'channel':<16}{'mean':>10}{'p95':>10}{'max':>10}{'n':>7}")
        for key in KEYS:
            line = live_ang[key].line(key, "deg  (C# - oracle)")
            if line:
                print(line)
        for label in ("elbow", "wrist", "hand"):
            line = live_pt[label].line(label, "m    (C# rebuild)")
            if line:
                print(line)

    if missing:
        print()
        print(f"unresolved channels: {len(missing)}")
        for item in missing[:5]:
            print("  ", item)

    failures = p1.over + p2.over + p3.over + p4.over + neck_ang.over + neck_map.over
    ok = failures == 0 and not missing
    print()
    if counts["scored"] == 0 and live_n:
        print(f"MEASURED: {live_n} captured frame(s), nothing to score - a live "
              f"frame carries no intended pose")
        return 0
    print("PASS: every scored value is inside tolerance"
          if ok else f"FAIL: {failures} scored value(s) over tolerance")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
