"""Round-trip the gimbal FK against the vector-analysis IK.

The same arm is built three ways - whole chain, shoulder block, elbow+wrist
block - and each IK block is checked against the smallest forward model that can
move it.  That is both the cheaper test and the more honest one: a wrist angle
cannot move a shoulder, so a shoulder sweep that walks the wrist is measuring
nothing and multiplying the run time by it.

The headline test is the ShoulderRoll experiment: hold the roll at a fixed
value, sweep pitch and yaw across the working range, capture the simulated
shoulder / elbow / wrist positions, and ask the IK to give the roll back.

Everything runs in a *rotated, translated* torso frame, so the IK has to recover
the frame from the spine and shoulder points instead of trusting the axes it was
written with.  The rig is built once and reused, because rebuilding the same
body for every angle was most of the run time.

    python tools/derivation/verify.py           # compact grid, a few seconds
    python tools/derivation/verify.py --full    # dense grid, about a minute
"""

from __future__ import annotations

import itertools
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import fk  # noqa: E402
import hand_direction as hd  # noqa: E402
import hand_plane as hp  # noqa: E402
import ik  # noqa: E402

SIDES = ("left", "right")
FULL = "--full" in sys.argv


# ---------------------------------------------------------------- the rig

def tilted_frame():
    """A torso turned off the axes by 23 / -37 / 11 degrees."""
    a, b, c = math.radians(23.0), math.radians(-37.0), math.radians(11.0)
    rz = np.array([[math.cos(c), -math.sin(c), 0.0],
                   [math.sin(c), math.cos(c), 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[math.cos(b), 0.0, math.sin(b)],
                   [0.0, 1.0, 0.0], [-math.sin(b), 0.0, math.cos(b)]])
    rx = np.array([[1.0, 0.0, 0.0],
                   [0.0, math.cos(a), -math.sin(a)],
                   [0.0, math.sin(a), math.cos(a)]])
    return rz @ ry @ rx


class Rig:
    """A fixed body: torso frame, the points that define it, and the arm roots.

    Built once.  `roundtrip` only adds arm positions on top, which is where the
    time used to go.
    """

    def __init__(self, frame, origin):
        self.frame = np.asarray(frame, float)
        r, u = self.frame[:, 0], self.frame[:, 2]
        o = np.asarray(origin, float)
        self.spine_shoulder = o
        self.spine_mid = o - 0.20 * u
        self.shoulder_r = o + 0.18 * r
        self.shoulder_l = o - 0.18 * r
        self.root = {"right": self.shoulder_r, "left": self.shoulder_l}
        # what the IK is allowed to know: the frame rebuilt from the points
        self.seen = ik.torso_frame(self.spine_shoulder, self.spine_mid,
                                   self.shoulder_l, self.shoulder_r)

    # -- forward models ---------------------------------------------------
    def whole(self, angles, side):
        """All seven joints, one chain."""
        return fk.fk_arm(self.frame, self.root[side], angles, side)

    def split(self, angles, side):
        """All seven joints, three sub-chains."""
        return fk.fk_arm_split(self.frame, self.root[side], angles, side)

    def shoulder_part(self, angles, side):
        """Group 2 alone: pitch -> yaw -> roll -> elbow pitch.

        Only the two points that block can place exist here, which is why a
        shoulder check needs three positions and no hand.
        """
        sh = fk.shoulder_fk(self.frame, side, angles)
        root = self.root[side]
        elbow = root + sh["upper"]
        return {"shoulder": root, "elbow": elbow,
                "wrist": elbow + sh["fore"]}, sh

    # -- the round trips --------------------------------------------------
    def roundtrip(self, angles, side):
        """FK to points, then the whole IK back."""
        arm = self.whole(angles, side)
        return ik.solve(self.seen, side, arm)

    def shoulder_roundtrip(self, angles, side):
        """Shoulder block only: three positions in, four angles out."""
        pts, _ = self.shoulder_part(angles, side)
        return ik.solve_shoulder(self.seen, side, pts["shoulder"],
                                 pts["elbow"], pts["wrist"])


RIG = Rig(tilted_frame(), np.array([0.4, -0.7, 1.2]))

#: A fixed forearm frame, used where a block has to be tested without a shoulder.
FOREARM = np.linalg.qr(np.array([[0.3, -0.9, 0.31],
                                 [0.7, 0.4, -0.59],
                                 [-0.6, 0.2, 0.77]]))[0]


def delta(a, b):
    """Signed difference in (-180, 180]; infinite when a channel is void.

    An unobservable channel comes back as `None`.  Scoring that as 0 would turn
    a hole into a pass, so it reports `inf`.
    """
    if a is None or b is None:
        return float("inf")
    d = (a - b) % 360.0
    return d - 360.0 if d > 180.0 else d


def angles(**kw):
    a = {"p": 0.0, "y": 0.0, "r": 0.0, "ep": 60.0,
         "er": 0.0, "wp": 0.0, "wy": 0.0}
    a.update({k: float(v) for k, v in kw.items()})
    return a


def axis(start, stop, step):
    return range(start, stop + 1, step)


#: Grid steps: compact by default, dense with --full.
if FULL:
    STEP = {"p": 15, "y": 5, "roll": 45, "er": 30, "wp": 5, "wy": 30}
else:
    STEP = {"p": 30, "y": 10, "roll": 90, "er": 60, "wp": 10, "wy": 60}


# ---------------------------------------------------------------- part 0

def part_0():
    """The gimbal chain must be the chain the shipped solver inverts."""
    print("== 0. gimbal FK vs the shipped forward model (tools/math) ==")
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "math"))
    import ik_calc

    worst, where, cases = 0.0, None, 0
    grid = {"p": (-120.0, 0.0, 120.0), "y": (-60.0, 0.0, 60.0),
            "r": (-90.0, 0.0, 90.0), "ep": (10.0, 45.0, 110.0),
            "er": (-60.0, 0.0, 60.0), "wp": (-40.0, 0.0, 40.0),
            "wy": (-50.0, 0.0, 50.0)}
    for combo in itertools.product(*(grid[k] for k in fk.KEYS)):
        a = dict(zip(fk.KEYS, combo))
        torso = ik_calc.base_body()
        lat, fwd, up, _ = ik_calc.torso_axes(torso)
        frame = np.column_stack([lat, fwd, up])
        for side in SIDES:
            root = torso["shoulder_r" if side == "right" else "shoulder_l"]
            mine = fk.fk_arm(frame, root, a, side)
            theirs = ik_calc.forward_axes(a, lat, fwd, up, side)
            for name, x, y in (("upper arm", mine["upper"], theirs["n"]),
                               ("forearm", mine["fore"], theirs["f"]),
                               ("hinge", mine["hinge"], theirs["hinge"]),
                               ("forearm frame", mine["pre"], theirs["pre"]),
                               ("hand frame", mine["post"], theirs["post"])):
                cases += 1
                d = float(np.max(np.abs(np.asarray(x) - np.asarray(y))))
                if d > worst:
                    worst, where = d, f"{name} {side}"
    print(f"  frames compared : {cases}")
    print(f"  worst difference: {worst:.2e}  ({where})")
    ok = worst <= 1e-12
    print("  same chain: this derivation inverts the shipped forward model"
          if ok else "  MISMATCH: the IK would be inverting the wrong machine")
    print()
    return 0 if ok else 1


# ---------------------------------------------------------------- part F

def part_f():
    """The whole chain and the split chains must be the same arm.

    Two independent compositions: seven joints through one chain, versus three
    sub-chains joined at the frames a real mechanism hands over.  If the split
    form drifted, every block test below would be inverting a different arm
    than the one that was validated against the shipped solver.
    """
    print("== F. split chain vs whole chain ==")
    print("   shoulder(p,y,r) -> elbow(ep,er) -> wrist(wp,wy)  ==  one chain")
    print()
    worst = {"points": 0.0, "frames": 0.0, "shoulder": 0.0, "wrist": 0.0}
    where = None
    cases = 0
    grid = {"p": (-150.0, -60.0, 20.0, 110.0), "y": (-80.0, 0.0, 80.0),
            "r": (-135.0, 30.0, 120.0), "ep": (8.0, 55.0, 150.0),
            "er": (-150.0, 0.0, 100.0), "wp": (-60.0, 0.0, 45.0),
            "wy": (-135.0, 0.0, 170.0)}
    for combo in itertools.product(*(grid[k] for k in fk.KEYS)):
        a = dict(zip(fk.KEYS, combo))
        for side in SIDES:
            whole = RIG.whole(a, side)
            split = RIG.split(a, side)
            cases += 1

            for key in ("shoulder", "elbow", "wrist", "hand", "thumb"):
                d = float(np.max(np.abs(whole[key] - split[key])))
                if d > worst["points"]:
                    worst["points"], where = d, f"{key} {side}"

            for key in ("upper", "fore", "hinge", "hinge_zero", "post"):
                d = float(np.max(np.abs(whole[key] - split[key])))
                worst["frames"] = max(worst["frames"], d)
            worst["frames"] = max(
                worst["frames"], float(np.max(np.abs(whole["pre"] - split["pre"]))))

            # the handover frame itself: the elbow block must start where the
            # shoulder block stopped, with the elbow bend undone
            sh = fk.shoulder_fk(RIG.frame, side, a)
            ep = fk.elbow_fk(sh["entry"], a)
            worst["shoulder"] = max(
                worst["shoulder"],
                float(np.max(np.abs(sh["fore"] - whole["fore"]))))
            worst["wrist"] = max(
                worst["wrist"],
                float(np.max(np.abs(ep["pre"] - whole["pre"]))))

    print(f"  cases                                  : {cases}")
    print(f"  joint positions, split vs whole        : {worst['points']:.2e}"
          f"  ({where})")
    print(f"  link directions and hand frame         : {worst['frames']:.2e}")
    print(f"  shoulder block's forearm vs whole      : {worst['shoulder']:.2e}")
    print(f"  elbow block's pre frame vs whole       : {worst['wrist']:.2e}")
    print()
    ok = max(worst.values()) <= 1e-12
    print("  one arm, two compositions, same numbers"
          if ok else "  MISMATCH: the split chain is not the whole chain")
    print()
    return 0 if ok else 1


# ---------------------------------------------------------------- part G

def part_g():
    """The torso frame is the single global reference, and it holds.

    Three claims, each tested:

    1. The frame is orthonormal, right handed, and identical to the one the
       program builds (`ik_calc.torso_axes`) - so every block is reading the
       same axes, not three private copies.
    2. It is *rigid*: move and turn the whole body and the frame turns with it,
       so the recovered angles are unchanged.  Angles are a property of the
       body, not of the room.
    3. Whichever chain built the arm - whole, split, or the shoulder block
       alone - the three inverses resolve to the same seven numbers.
    """
    print("== G. the torso frame is the one global reference ==")
    print()
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "math"))
    import ik_calc

    def body_of(frame, origin):
        r, u = frame[:, 0], frame[:, 2]
        return {"spine_shoulder": origin, "spine_mid": origin - 0.20 * u,
                "shoulder_l": origin - 0.18 * r, "shoulder_r": origin + 0.18 * r}

    # -- 1. the frame itself ------------------------------------------------
    rng = np.random.default_rng(20261203)
    worst_orth = worst_det = worst_program = 0.0
    for trial in range(6):
        q = np.linalg.qr(rng.normal(size=(3, 3)))[0]
        if np.linalg.det(q) < 0:
            q[:, 0] = -q[:, 0]
        frame = q
        body = body_of(frame, np.array([0.1, 0.2, 0.3]) * trial)
        lat, fwd, up = ik.torso_frame(body["spine_shoulder"],
                                      body["spine_mid"],
                                      body["shoulder_l"],
                                      body["shoulder_r"]).T
        worst_orth = max(worst_orth,
                         abs(float(np.dot(lat, fwd))),
                         abs(float(np.dot(lat, up))),
                         abs(float(np.dot(fwd, up))),
                         abs(float(np.linalg.norm(lat)) - 1.0),
                         abs(float(np.linalg.norm(fwd)) - 1.0),
                         abs(float(np.linalg.norm(up)) - 1.0))
        worst_det = max(worst_det, abs(float(np.linalg.det(
            np.column_stack([lat, fwd, up]))) - 1.0))

        # the program's own copy, on the same points
        p_lat, p_fwd, p_up, _ = ik_calc.torso_axes(
            {"spine_shoulder": body["spine_shoulder"],
             "spine_mid": body["spine_mid"],
             "shoulder_l": body["shoulder_l"],
             "shoulder_r": body["shoulder_r"]})
        worst_program = max(worst_program,
                            float(np.max(np.abs(np.array([lat, fwd, up])
                                                - np.array([p_lat, p_fwd, p_up])))))

    print("  1. the frame")
    print(f"     orthonormal error            : {worst_orth:.2e}")
    print(f"     |det - 1| (right handed)     : {worst_det:.2e}")
    print(f"     vs ik_calc.torso_axes        : {worst_program:.2e}")
    print()

    # -- 2. rigid invariance ------------------------------------------------
    a = angles(p=-125.0, y=55.0, r=-70.0, ep=95.0,
               er=-140.0, wp=35.0, wy=110.0)
    base_body = body_of(RIG.frame, np.array([0.4, -0.7, 1.2]))
    worst_frame = worst_angle = 0.0
    for trial in range(6):
        q = np.linalg.qr(rng.normal(size=(3, 3)))[0]
        if np.linalg.det(q) < 0:
            q[:, 0] = -q[:, 0]
        t = rng.normal(size=3) * 2.0

        body = {k: q @ v + t for k, v in base_body.items()}
        seen = ik.torso_frame(body["spine_shoulder"], body["spine_mid"],
                              body["shoulder_l"], body["shoulder_r"])
        worst_frame = max(worst_frame,
                          float(np.max(np.abs(seen - q @ RIG.frame))))

        root = {"right": body["shoulder_r"], "left": body["shoulder_l"]}
        for side in SIDES:
            arm = fk.fk_arm(seen, root[side], a, side)
            got = ik.solve(seen, side, arm)
            for k in fk.KEYS:
                worst_angle = max(worst_angle, abs(delta(got[k], a[k])))
    print("  2. move the body, keep the angles")
    print(f"     frame vs Q * frame           : {worst_frame:.2e}")
    print(f"     worst |angle - swept|        : {worst_angle:.2e}")
    print()

    # -- 3. every chain resolves to the same numbers ------------------------
    worst_chain = 0.0
    for side in SIDES:
        whole = ik.solve(RIG.seen, side, RIG.whole(a, side))
        split = ik.solve(RIG.seen, side, RIG.split(a, side))
        pts, _ = RIG.shoulder_part(a, side)
        block = ik.solve_shoulder(RIG.seen, side, pts["shoulder"],
                                  pts["elbow"], pts["wrist"])
        for k in fk.KEYS:
            worst_chain = max(worst_chain, abs(delta(whole[k], split[k])))
            if k in block:
                worst_chain = max(worst_chain, abs(delta(whole[k], block[k])))
    print("  3. same frame, three chains")
    print(f"     whole vs split vs shoulder block : {worst_chain:.2e} deg")
    print()

    ok = (worst_orth <= 1e-12 and worst_det <= 1e-12 and worst_program <= 1e-12
          and worst_frame <= 1e-12 and worst_angle <= 1e-6
          and worst_chain <= 1e-6)
    print("  one frame, one set of angles, whichever chain built the arm"
          if ok else "  MISMATCH: the reference frame is not shared")
    print()
    return 0 if ok else 1


# ---------------------------------------------------------------- part S

def part_s():
    """Group 2 alone: shoulder block, four angles, three positions.

    No wrist dimension appears in this sweep, because no wrist angle can move
    the shoulder.  That is the efficiency claim, measured: compare the case
    count and the time against part D, which walks all seven.
    """
    print("== S. shoulder block only (pitch, yaw, roll, elbow) ==")
    print("   inputs: shoulder, elbow, wrist points.  Hand not used.")
    print()
    worst = {"p": 0.0, "y": 0.0, "r": 0.0, "ep": 0.0}
    where = {k: None for k in worst}
    cases = 0
    t0 = time.perf_counter()
    p_step, y_step, r_step, ep_step = (15, 5, 45, 10) if FULL else (60, 20, 90, 40)
    for p in axis(-180, 180, p_step):
        for y in axis(-85, 85, y_step):
            for r in axis(-180, 150, r_step):
                for ep in axis(5, 175, ep_step):
                    a = angles(p=p, y=y, r=r, ep=ep)
                    for side in SIDES:
                        got = RIG.shoulder_roundtrip(a, side)
                        cases += 1
                        for k in worst:
                            d = abs(delta(got[k], a[k]))
                            if d > worst[k]:
                                worst[k], where[k] = d, f"p={p} y={y} r={r} ep={ep} {side}"
    elapsed = time.perf_counter() - t0
    print(f"  cases: {cases}   time: {elapsed:.2f} s"
          f"   ({cases / elapsed / 1000:.1f} k cases/s)")
    for k in ("p", "y", "r", "ep"):
        print(f"  {k:<3} worst {worst[k]:.2e}   at {where[k]}")
    print()
    ok = max(worst.values()) <= 1e-6
    print("  the shoulder block inverts from three positions"
          if ok else "  MISMATCH in the shoulder block")
    print()
    return 0 if ok else 1


# ---------------------------------------------------------------- part T

def part_t():
    """Group 3 alone: elbow block from a fixed entry frame.

    `ep`, `er`, `wp`, `wy` recovered with no shoulder angle in the model at all
    - the entry frame is handed in as a plain matrix, which is exactly what the
    real second part receives.
    """
    print("== T. elbow block only (elbow, elbow roll, wrist pitch, wrist yaw) ==")
    print("   inputs: a fixed entry frame.  No shoulder angles anywhere.")
    print()
    worst = {"ep": 0.0, "er": 0.0, "wp": 0.0, "wy": 0.0}
    where = {k: None for k in worst}
    cases = singular = 0
    t0 = time.perf_counter()
    ep_step = 15 if FULL else 60
    er_step = 10 if FULL else 60
    wp_step = 5 if FULL else 30
    wy_step = 10 if FULL else 60
    for ep in axis(-180, 180, ep_step):
        for er in axis(-180, 180, er_step):
            for wp in axis(-80, 80, wp_step):
                for wy in axis(-180, 180, wy_step):
                    # Two real singularities live in this block.  sin(ep) = 0 is
                    # the straight or folded-back elbow: n x f vanishes, so the
                    # roll is unobservable and the elbow sign is ambiguous.
                    # cos(wp) = 0 is the wrist gimbal lock: the hand frame stops
                    # carrying er and wy separately.  Neither is a derivation
                    # error, so neither is scored - but they are counted.
                    if (abs(math.sin(math.radians(ep))) < 1e-6
                            or abs(math.cos(math.radians(wp))) < 1e-6):
                        singular += 1
                        continue
                    a = angles(ep=ep, er=er, wp=wp, wy=wy)
                    el = fk.elbow_fk(FOREARM, a)
                    post = fk.wrist_fk(el["after_er"], a)
                    pts = fk.points(np.zeros(3), np.zeros(3), el["fore"], post)
                    got = ik.solve_hand(FOREARM[:, 0], el["fore"],
                                        pts["hand_dir"],
                                        pts["thumb"] - pts["wrist"])
                    cases += 1
                    if got is None:
                        return 1
                    for k, value in zip(("er", "wp", "wy"), got):
                        d = abs(delta(value, a[k]))
                        if d > worst[k]:
                            worst[k], where[k] = d, f"ep={ep} er={er} wp={wp} wy={wy}"
                    # the elbow pitch is read off the two link directions
                    d = abs(delta(ik.elbow_ik(FOREARM[:, 2], el["fore"],
                                              FOREARM[:, 0]), ep))
                    if d > worst["ep"]:
                        worst["ep"], where["ep"] = d, f"ep={ep} er={er} wp={wp} wy={wy}"
    elapsed = time.perf_counter() - t0
    print(f"  cases: {cases} scored, {singular} singular and skipped"
          f"   time: {elapsed:.2f} s   ({cases / elapsed / 1000:.1f} k cases/s)")
    for k in ("ep", "er", "wp", "wy"):
        print(f"  {k:<3} worst {worst[k]:.2e}   at {where[k]}")
    print()
    ok = max(worst.values()) <= 1e-6
    print("  the elbow block inverts from its own two directions"
          if ok else "  MISMATCH in the elbow block")
    print()
    return 0 if ok else 1


# ---------------------------------------------------------------- part U

def part_u():
    """Group 4 alone: wrist pitch and wrist yaw, two joints, two angles."""
    print("== U. wrist block only (wrist pitch, wrist yaw) ==")
    print()
    worst = {"wp": 0.0, "wy": 0.0}
    where = {k: None for k in worst}
    cases = 0
    t0 = time.perf_counter()
    for wp in axis(-85, 85, 5 if not FULL else 2):
        for wy in axis(-180, 180, 10 if not FULL else 5):
            a = angles(wp=wp, wy=wy)
            post = fk.wrist_fk(FOREARM, a)
            pts = fk.points(np.zeros(3), np.zeros(3), FOREARM[:, 2], post)
            got = ik.solve_hand(FOREARM[:, 0], FOREARM[:, 2],
                                pts["hand_dir"], pts["thumb"] - pts["wrist"])
            cases += 1
            if got is None:
                return 1
            for k, value in zip(("er", "wp", "wy"), got):
                if k == "er":
                    continue
                d = abs(delta(value, a[k]))
                if d > worst[k]:
                    worst[k], where[k] = d, f"wp={wp} wy={wy}"
    elapsed = time.perf_counter() - t0
    print(f"  cases: {cases}   time: {elapsed:.2f} s"
          f"   ({cases / elapsed / 1000:.1f} k cases/s)")
    for k in ("wp", "wy"):
        print(f"  {k:<3} worst {worst[k]:.2e}   at {where[k]}")
    print()
    ok = max(worst.values()) <= 1e-6
    print("  two joints, two angles, from the hand frame alone"
          if ok else "  MISMATCH in the wrist block")
    print()
    return 0 if ok else 1


# ---------------------------------------------------------------- part H

def part_h():
    """The four-point hand plane, its inverse and the wrist angles."""
    print("== H. four-point hand plane (Wrist, Hand, HandTip, HandThumb) ==")
    print()
    worst = {"post": 0.0, "er": 0.0, "wp": 0.0, "wy": 0.0,
             "coords": 0.0, "uv": 0.0}
    where = {k: None for k in worst}
    cases = 0
    t0 = time.perf_counter()

    def check(side, a):
        nonlocal cases
        arm = RIG.whole(a, side)
        P, A, B = arm["hand"], arm["hand_tip"], arm["thumb"]
        plane = hp.plane_from_four(arm["wrist"], P, A, B)
        if plane is None:
            return "degenerate plane"
        # The four-point normal must agree in sign with the three-point palm
        # normal, otherwise the wrist frame would flip when the wrist is added.
        palm3 = np.cross(A - P, B - P)
        if float(np.dot(plane.n, palm3)) < 0.0:
            return "four-point normal flipped against the three-point normal"
        post = np.column_stack([plane.v, plane.n, plane.u])
        d = float(np.max(np.abs(post - arm["post"])))
        if d > worst["post"]:
            worst["post"], where["post"] = d, f"{side} {a}"
        got = hp.wrist_from_plane(arm["hinge"], arm["fore"], plane)
        if got is None:
            return "no wrist solution"
        for key in ("er", "wp", "wy"):
            d = abs(delta(got[key], a[key]))
            if d > worst[key]:
                worst[key], where[key] = d, f"{side} {a}"
        st = plane.coordinates(arm["wrist"])
        if st is None:
            return "no coordinates"
        residual = float(np.linalg.norm(plane.point(*st) - arm["wrist"]))
        if residual > worst["coords"]:
            worst["coords"], where["coords"] = residual, f"{side} {a}"
        su, tu = plane.coordinates_uv(arm["wrist"])
        residual = float(np.linalg.norm(P + su * plane.u + tu * plane.v
                                       - arm["wrist"]))
        if residual > worst["uv"]:
            worst["uv"], where["uv"] = residual, f"{side} {a}"
        cases += 1
        return None

    # Deterministic grid over the three wrist-block angles, both sides.
    for side in SIDES:
        for er in (-120, 0, 120):
            for wp in (-80, -40, 0, 40, 80):
                for wy in (-150, -75, 0, 75, 150):
                    a = angles(er=er, wp=wp, wy=wy)
                    bad = check(side, a)
                    if bad:
                        print(f"  {bad}: {side} {a}")
                        print()
                        return 1

    # Random sweep across the whole reachable chain, both sides.
    rng = np.random.default_rng(20261206)
    for side in SIDES:
        for _ in range(1000):
            a = angles(p=rng.uniform(-170, 170), y=rng.uniform(-80, 80),
                       r=rng.uniform(-180, 180), ep=rng.uniform(2, 178),
                       er=rng.uniform(-180, 180), wp=rng.uniform(-85, 85),
                       wy=rng.uniform(-180, 180))
            bad = check(side, a)
            if bad:
                print(f"  {bad}: {side} {a}")
                print()
                return 1

    # Hand-shape gate: an open flat hand produces a plane; a closed or curled
    # hand does not. The scale is the wrist-hand bone, so the ratios are the
    # same numbers the model's live values show.
    open_arm = RIG.whole(angles(), "left")
    OW, OH = open_arm["wrist"], open_arm["hand"]
    OT, OB = open_arm["hand_tip"], open_arm["thumb"]
    open_fit = hp.fit_plane_from_four(OW, OH, OT, OB)
    closed_tip = OH + 0.20 * (OT - OH)
    closed_fit = hp.fit_plane_from_four(OW, OH, closed_tip, OB)
    n3 = np.cross(OT - OH, OB - OH)
    n3 = n3 / float(np.linalg.norm(n3))
    curled_tip = OT + 0.50 * n3
    curled_fit = hp.fit_plane_from_four(OW, OH, curled_tip, OB)
    zero_bone = hp.plane_from_four(OH, OH, OT, OB)
    shape_ok = (open_fit is not None and open_fit.open and open_fit.flat
                and hp.plane_from_four(OW, OH, OT, OB) is not None
                and closed_fit is not None and not closed_fit.open
                and hp.plane_from_four(OW, OH, closed_tip, OB) is None
                and curled_fit is not None and not curled_fit.flat
                and hp.plane_from_four(OW, OH, curled_tip, OB) is None
                and zero_bone is None)
    print(f"  shape gate open hand        : ext {open_fit.extension_ratio:.3f}"
          f"  flat {open_fit.flat_ratio:.3f}  -> plane")
    print(f"  shape gate closed hand      : ext {closed_fit.extension_ratio:.3f}"
          "  -> no plane")
    print(f"  shape gate curled hand      : flat {curled_fit.flat_ratio:.3f}"
          "  -> no plane")
    print("  shape gate wrist = hand     : bone 0.000  -> no plane")

    # Four points: the Newell fan normal is the area-weighted sum of the two
    # triangle normals. Move the wrist off the palm plane so the two triangles
    # do not share a normal and the weighting is visible.
    w = np.array([-0.03, -0.02, 0.01])
    h = np.array([0.00, 0.00, 0.00])
    t = np.array([0.10, 0.00, 0.01])
    b = np.array([0.02, 0.09, -0.01])
    tri1 = np.cross(h - w, t - w)
    tri2 = np.cross(t - w, b - w)
    fan = hp.normal_from_four(w, h, t, b)
    area1 = 0.5 * float(np.linalg.norm(tri1))
    area2 = 0.5 * float(np.linalg.norm(tri2))
    expected = tri1 + tri2
    fan_error = float(np.linalg.norm(fan - expected))
    print(f"  Newell fan vs triangle sum  : {fan_error:.2e}"
          f"  (areas {area1:.4f} + {area2:.4f} m2, off-plane wrist)")

    # Two points: every member of the family contains the same line, and only
    # one member contains a chosen third point. That is the underdetermination.
    P = np.array([0.1, -0.2, 0.3])
    A = P + np.array([0.04, 0.09, -0.02])
    X = P + np.array([0.012, 0.021, 0.055])
    family_worst = 0.0
    in_plane = 0
    for phi in range(0, 360, 5):
        fam = hp.plane_family_from_two(P, A, phi)
        family_worst = max(family_worst,
                           abs(float(np.linalg.norm(fam["n"])) - 1.0),
                           abs(float(np.dot(fam["n"], fam["u"]))))

    # The plane through P, A, X is one exact member of the continuous family.
    # The family is oriented, so its two opposite normals are the same plane.
    n_x = np.cross(A - P, X - P)
    n_x = n_x / float(np.linalg.norm(n_x))
    f0 = hp.plane_family_from_two(P, A, 0.0)
    m0 = np.cross(f0["u"], f0["n"])
    phi_x = math.degrees(math.atan2(float(np.dot(n_x, m0)),
                                    float(np.dot(n_x, f0["n"]))))
    fam_x = hp.plane_family_from_two(P, A, phi_x)
    if abs(float(np.dot(fam_x["n"], n_x))) > 1.0 - 1e-9:
        in_plane = 1
    print(f"  cases                         : {cases}")
    for key, what in (("post", "post = [v n u] vs FK hand frame"),
                      ("er", "elbow roll from the plane"),
                      ("wp", "wrist pitch from the plane"),
                      ("wy", "wrist yaw from the plane"),
                      ("coords", "inverse coordinates of the wrist"),
                      ("uv", "orthonormal (u, v) coordinates")):
        print(f"  worst {key:<6} {worst[key]:.2e}   {what}"
              + (f"  at {where[key]}" if where[key] else ""))
    print(f"  two-point family, |n|/n.u  : {family_worst:.2e}"
          "  (0..360 deg, all members valid)")
    print(f"  exact member containing X   : {in_plane}  "
          "(one plane out of the continuous family)")
    print()
    ok = (max(worst.values()) <= 1e-9 and family_worst <= 1e-9
          and in_plane == 1 and fan_error <= 1e-9 and shape_ok)
    print("  four points fix one area-weighted plane; the inverse map is unique"
          if ok else "  MISMATCH in the hand plane")
    print()
    return 0 if ok else 1


# ---------------------------------------------------------------- part I

def part_i():
    """The standalone 2-DOF wrist: direction + palm side, no plane."""
    print("== I. standalone 2-DOF wrist and elbow roll ==")
    print()
    worst = {"wp": 0.0, "wy": 0.0, "er": 0.0, "fwd": 0.0}
    where = {k: None for k in worst}
    cases = 0
    skipped = 0
    t0 = time.perf_counter()

    def check(side, a):
        nonlocal cases, skipped
        arm = RIG.whole(a, side)
        # fk.py uses unit links; the 2-DOF frame's gates are in metres. Give
        # the same directions realistic hand dimensions for this test.
        w = arm["wrist"]
        h = arm["hand"]
        z = h - w
        z = z / float(np.linalg.norm(z))
        hand = w + z * 0.09
        tip = hand + z * 0.07
        side_dir = arm["thumb"] - h
        side_dir = side_dir / float(np.linalg.norm(side_dir))
        thumb = hand + side_dir * 0.05
        got = hd.frame(w, arm["elbow"], hand, tip, thumb)
        if got is None:
            # The 2-DOF model holds when the hand points back along the forearm
            # (align <= -0.95) or the thumb side is unusable. That is a real
            # singularity, not a test failure.
            skipped += 1
            return None
        for key in ("wp", "wy"):
            d = abs(delta(got[key], a[key]))
            if d > worst[key]:
                worst[key], where[key] = d, f"{side} {a}"
        er = hd.elbow_roll(arm["hinge"], arm["fore"], got["side"],
                           got["wp"], got["wy"])
        d = abs(delta(er, a["er"]))
        if d > worst["er"]:
            worst["er"], where["er"] = d, f"{side} {a}"
        recon = hd.forward(got["forearm"], got["side"], got["pitch"],
                           got["yaw"], 1.0)
        d = float(np.linalg.norm(recon - got["direction"]))
        if d > worst["fwd"]:
            worst["fwd"], where["fwd"] = d, f"{side} {a}"
        cases += 1
        return None

    for side in SIDES:
        for er in (-120, 0, 120):
            for wp in (-80, -40, 0, 40, 80):
                for wy in (-150, -75, 0, 75, 150):
                    bad = check(side, angles(er=er, wp=wp, wy=wy))
                    if bad:
                        print(f"  {bad}: {side}")
                        print()
                        return 1

    rng = np.random.default_rng(20261207)
    for side in SIDES:
        for _ in range(1000):
            a = angles(p=rng.uniform(-170, 170), y=rng.uniform(-80, 80),
                       r=rng.uniform(-180, 180), ep=rng.uniform(2, 178),
                       er=rng.uniform(-180, 180), wp=rng.uniform(-85, 85),
                       wy=rng.uniform(-180, 180))
            bad = check(side, a)
            if bad:
                print(f"  {bad}: {side} {a}")
                print()
                return 1

    print(f"  cases                         : {cases}")
    print(f"  singular / gate-held          : {skipped}")
    for key, what in (("wp", "wrist pitch from the direction frame"),
                      ("wy", "wrist yaw from the direction frame"),
                      ("er", "elbow roll from the 2-DOF residual"),
                      ("fwd", "forward reconstruction of the hand direction")):
        print(f"  worst {key:<4} {worst[key]:.2e}   {what}")
    print()
    ok = max(worst.values()) <= 1e-9
    print("  the 2-DOF frame recovers the wrist pair and elbow roll" if ok
          else "  MISMATCH in the 2-DOF wrist")
    print()
    return 0 if ok else 1


# ---------------------------------------------------------------- part A

def part_a():
    print("== A. ShoulderRoll: roll held fixed, pitch and yaw swept ==")
    print("   elbow pitch 60 deg so the elbow plane exists; unit links.")
    print()
    head = (f"{'roll':>6}{'cases':>8}{'worst |dp|':>12}{'worst |dy|':>12}"
            f"{'worst |dr|':>12}  status")
    print(head)
    print("-" * len(head))

    bad = 0
    worst_all = 0.0
    if FULL:
        rolls = (-135.0, -90.0, -45.0, 0.0, 30.0, 60.0, 90.0, 135.0, 180.0)
    else:
        rolls = tuple(float(x) for x in axis(-135, 180, STEP["roll"]))
    for roll in rolls:
        wp = wy = wr = 0.0
        cases = 0
        first = None
        for pitch in axis(-180, 180, STEP["p"]):
            for yaw in axis(-85, 85, STEP["y"]):
                want = angles(p=pitch, y=yaw, r=roll)
                for side in SIDES:
                    got = RIG.shoulder_roundtrip(want, side)
                    dp = abs(delta(got["p"], want["p"]))
                    dy = abs(delta(got["y"], want["y"]))
                    dr = abs(delta(got["r"], want["r"]))
                    wp, wy, wr = max(wp, dp), max(wy, dy), max(wr, dr)
                    cases += 1
                    if first is None and max(dp, dy, dr) > 1e-6:
                        first = (want["p"], want["y"], side, dp, dy, dr)
        status = "ok" if max(wp, wy, wr) <= 1e-6 else "MISMATCH"
        bad += status != "ok"
        worst_all = max(worst_all, wp, wy, wr)
        print(f"{roll:>6.0f}{cases:>8}{wp:>12.2e}{wy:>12.2e}{wr:>12.2e}  {status}")
        if first is not None:
            print(f"        first: p={first[0]:.0f} y={first[1]:.0f} {first[2]}"
                  f" -> dp={first[3]:.2e} dy={first[4]:.2e} dr={first[5]:.2e}")

    print()
    print(f"  worst over every fixed roll: {worst_all:.2e} deg")
    print()
    return bad


# ---------------------------------------------------------------- part A2

def part_a2():
    """The carried reference: needed for the hinge vector, not for the angle.

    `signedAngle` projects onto the plane normal to n, and proj_n(r) turns out to
    be cos(yaw) * h0, so the torso lateral gives the same roll *angle*.  The
    hinge *vector* is a different matter: rotating r about n leaves a component
    along n, and an off-normal hinge corrupts the elbow pitch.
    """
    print("== A2. the roll reference: angle vs vector ==")
    print()
    worst_angle = worst_norm = worst_ep = 0.0
    for pitch in axis(-180, 180, STEP["p"]):
        for yaw in axis(-85, 85, STEP["y"]):
            want = angles(p=pitch, y=yaw, r=25.0, ep=70.0)
            got = RIG.shoulder_roundtrip(want, "left")
            pts, sh = RIG.shoulder_part(want, "left")
            n = ik._unit(pts["elbow"] - pts["shoulder"])
            fore = ik._unit(pts["wrist"] - pts["elbow"])
            plane = np.cross(n, fore)
            plane = plane / np.linalg.norm(plane)
            _, _, h0 = ik.shoulder_ik(RIG.seen, "left", n)

            carried = ik.signed_angle(h0, plane, n)
            naive = ik.signed_angle(RIG.seen[:, 0], plane, n)
            worst_angle = max(worst_angle, abs(delta(carried, naive)))

            hinge_naive = fk.rodrigues(n, want["r"]) @ RIG.seen[:, 0]
            worst_norm = max(worst_norm, abs(float(np.dot(hinge_naive, n))))
            worst_ep = max(worst_ep,
                           abs(delta(ik.elbow_ik(n, fore, hinge_naive),
                                     want["ep"])))

    # the boundary: at yaw 90 the naive projection has nothing left
    want = angles(p=35.0, y=90.0, r=40.0)
    pts, _ = RIG.shoulder_part(want, "left")
    n = ik._unit(pts["elbow"] - pts["shoulder"])
    proj = RIG.seen[:, 0] - n * float(np.dot(n, RIG.seen[:, 0]))

    print(f"  roll angle, carried vs torso lateral : {worst_angle:.2e} deg apart")
    print(f"  hinge vector from torso lateral      : |hinge.n| up to {worst_norm:.3f}")
    print(f"  elbow pitch that costs               : up to {worst_ep:.2f} deg")
    print(f"  |proj_n(lateral)| at yaw = 90        : {np.linalg.norm(proj):.2e}")
    print()
    print("  The angle survives without the carried reference, the hinge")
    print("  direction does not, and at yaw 90 the naive projection vanishes.")
    print()
    ok = worst_angle <= 1e-6 and worst_norm > 0.1 and worst_ep > 1.0
    return 0 if ok else 1


# ---------------------------------------------------------------- part B

def part_b():
    print("== B. where roll stops being observable ==")
    print("   pitch 30, yaw 40, roll 75 fixed; only the bend changes.")
    print("   Last columns: what 1 mm of joint noise does to the roll.")
    print()
    print(f"{'elbow':>8}{'bend sine':>11}{'roll exact':>12}"
          f"{'roll +1mm':>11}{'shift':>11}{'1/sin':>8}")
    print("-" * 61)
    for ep in (0.5, 2.0, 5.0, 8.0, 12.0, 20.0, 45.0, 90.0, 135.0, 175.0, 179.0):
        want = angles(p=30.0, y=40.0, r=75.0, ep=ep)
        got = RIG.shoulder_roundtrip(want, "left")
        pts, _ = RIG.shoulder_part(want, "left")
        exact, sine = got["r"], got["bend_sine"]

        worst_shift = 0.0
        for joint in ("elbow", "wrist"):
            for axis_i in range(3):
                for sign in (+1.0, -1.0):
                    moved = {k: np.array(v, float) for k, v in pts.items()}
                    moved[joint][axis_i] += sign * 0.001      # 1 mm
                    shifted = ik.solve_shoulder(RIG.seen, "left", moved["shoulder"],
                                                moved["elbow"], moved["wrist"])
                    worst_shift = max(worst_shift,
                                      abs(delta(shifted["r"], exact)))
        print(f"{ep:>8.1f}{sine:>11.4f}{exact:>12.4f}"
              f"{exact + worst_shift:>11.4f}{worst_shift:>11.4f}"
              f"{1.0 / sine:>8.1f}")
    print()
    print("  The roll error scales with 1/sin(elbow bend), which is why the")
    print("  program holds the roll below an 8 degree bend instead of trusting it.")
    print()
    return 0


# ---------------------------------------------------------------- part C

def part_c():
    print("== C. wrist angles, through the whole chain ==")
    print("   shoulder fixed at p=30 y=40 r=20 ep=70.")
    print()
    worst = {"er": 0.0, "wp": 0.0, "wy": 0.0}
    first = None
    cases = 0
    gated = 0
    for er in axis(-180, 180, STEP["er"]):
        for wp in axis(-85, 85, STEP["wp"]):
            for wy in axis(-180, 180, STEP["wy"]):
                want = angles(p=30.0, y=40.0, r=20.0, ep=70.0,
                              er=er, wp=wp, wy=wy)
                for side in SIDES:
                    got = RIG.roundtrip(want, side)
                    # None here is the shipping wrist gate refusing the hand (thumb
                    # across the hand below 15 mm, or the hand folded back along the
                    # forearm), not an unobservable angle. It is counted, and the
                    # exact assertion stays on the poses the gate accepts.
                    if got["er"] is None:
                        gated += 1
                        continue
                    for key in ("er", "wp", "wy"):
                        d = abs(delta(got[key], want[key]))
                        worst[key] = max(worst[key], d)
                        cases += 1
                        if first is None and d > 1e-6:
                            first = (want, side, key, got[key], d)
    print(f"  cases               : {cases}   gated {gated}")
    print(f"  worst |d elbowRoll| : {worst['er']:.2e}")
    print(f"  worst |d wristPitch| : {worst['wp']:.2e}")
    print(f"  worst |d wristYaw|   : {worst['wy']:.2e}")
    if first is not None:
        print(f"  first mismatch: {first[2]} want {first[0][first[2]]} "
              f"got {first[3]} ({first[1]})")
    print()
    return 0 if max(worst.values()) <= 1e-6 else 1


# ---------------------------------------------------------------- part D

def part_d():
    print("== D. all seven joints, whole chain (integration) ==")
    if FULL:
        ps, ys, rs, eps, ers, wps, wys = (
            axis(-135, 135, 45), axis(-60, 60, 20), axis(-150, 150, 50),
            (10.0, 45.0, 90.0, 150.0), axis(-120, 120, 40),
            (-60.0, -20.0, 20.0, 60.0), axis(-120, 120, 40))
    else:
        ps, ys, rs, eps, ers, wps, wys = (
            (-120.0, 120.0), (-45.0, 0.0, 45.0), (-120.0, 0.0, 120.0),
            (10.0, 90.0, 150.0), (-90.0, 0.0, 90.0),
            (-30.0, 30.0), (-90.0, 0.0, 90.0))
    worst = {k: 0.0 for k in fk.KEYS}
    where = {k: None for k in fk.KEYS}
    cases = 0
    gated = 0
    t0 = time.perf_counter()
    for p in ps:
        for y in ys:
            for r in rs:
                for ep in eps:
                    for er in ers:
                        for wp in wps:
                            for wy in wys:
                                want = angles(p=p, y=y, r=r, ep=ep,
                                              er=er, wp=wp, wy=wy)
                                for side in SIDES:
                                    got = RIG.roundtrip(want, side)
                                    if got["er"] is None:
                                        gated += 1
                                        continue
                                    cases += 1
                                    for k in fk.KEYS:
                                        d = abs(delta(got[k], want[k]))
                                        if d > worst[k]:
                                            worst[k] = d
                                            where[k] = (p, y, r, ep, side)
    elapsed = time.perf_counter() - t0
    print(f"  cases: {cases}   gated {gated}   time: {elapsed:.2f} s"
          f"   ({cases / elapsed / 1000:.1f} k cases/s)")
    for k in fk.KEYS:
        print(f"  {k:<3} worst {worst[k]:.2e}   at p={where[k][0]} y={where[k][1]}"
              f" r={where[k][2]} ep={where[k][3]} {where[k][4]}")
    print()
    return 0 if max(worst.values()) <= 1e-6 else 1


# ---------------------------------------------------------------- part E

def part_e():
    """The derived equations, checked term by term against the gimbal.

    The round trip could in principle close on a wrong pair of formulas.  These
    four identities are the derivation itself, so they get tested directly:

        n            = sigma sin(y) r + cos(y) cos(p) f + cos(y) sin(p) u
        h0           = cos(y) r - sigma sin(y) (cos(p) f + sin(p) u)
        n x f        = sin(ep) * hinge
        proj_n(r)    = cos(y) * h0
    """
    print("== E. the derived expressions, against the gimbal ==")
    print()
    r, f, u = RIG.seen[:, 0], RIG.seen[:, 1], RIG.seen[:, 2]
    worst = {"n": 0.0, "h0": 0.0, "cross": 0.0, "proj": 0.0}
    cases = 0
    for pitch in axis(-180, 180, 45):
        for yaw in axis(-85, 85, 20):
            for roll in (-120.0, 0.0, 90.0):
                for ep in (10.0, 60.0, 140.0):
                    want = angles(p=pitch, y=yaw, r=roll, ep=ep)
                    for side in SIDES:
                        sigma = fk.side_sign(side)
                        arm = RIG.whole(want, side)
                        n, fore, hinge = arm["upper"], arm["fore"], arm["hinge"]
                        cp, sp = math.cos(math.radians(pitch)), math.sin(math.radians(pitch))
                        cy, sy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))

                        n_formula = (sigma * sy * r + cy * cp * f + cy * sp * u)
                        h0_formula = cy * r - sigma * sy * (cp * f + sp * u)

                        worst["n"] = max(worst["n"], float(np.linalg.norm(n - n_formula)))
                        # h0 is the *pre-roll* hinge, so rotate back into the
                        # frame the formula is written in
                        h0_measured = fk.rodrigues(n, -roll) @ hinge
                        worst["h0"] = max(worst["h0"],
                                          float(np.linalg.norm(h0_measured - h0_formula)))

                        # n x f = sin(ep) * hinge, signs included
                        worst["cross"] = max(
                            worst["cross"],
                            float(np.linalg.norm(np.cross(n, fore)
                                                 - math.sin(math.radians(ep)) * hinge)))

                        # proj_n(r) = cos(yaw) * h0
                        proj = r - n * float(np.dot(n, r))
                        worst["proj"] = max(worst["proj"],
                                            float(np.linalg.norm(proj - cy * h0_formula)))
                        cases += 1
    print(f"  cases                          : {cases}")
    for key, what in (("n", "n = sigma sin y r + cos y cos p f + cos y sin p u"),
                      ("h0", "h0 = cos y r - sigma sin y (cos p f + sin p u)"),
                      ("cross", "n x f = sin(ep) hinge"),
                      ("proj", "proj_n(r) = cos(yaw) h0")):
        print(f"  worst |lhs - rhs|  {key:<6}: {worst[key]:.2e}   {what}")
    print()
    ok = max(worst.values()) <= 1e-9
    print("  the equations are the gimbal, not an approximation of it"
          if ok else "  MISMATCH: a derived expression does not hold")
    print()
    return 0 if ok else 1


# ---------------------------------------------------------------- main

def main():
    print("Gimbal FK  <->  vector-analysis IK")
    print("links: unit    frame: rotated 23/-37/11 deg, translated"
          f"    grid: {'full' if FULL else 'compact'}")
    print()
    bad = 0
    for part in (part_0, part_f, part_g, part_s, part_t, part_u, part_h, part_i,
                 part_a, part_a2, part_b, part_c, part_d, part_e):
        bad += part()
    print("-" * 60)
    if bad == 0:
        print("PASS: the IK inverts the gimbal FK to 1e-6 everywhere tested,")
        print("      and the split chains are the whole chain.")
    else:
        print(f"FAIL: {bad} part(s) with a mismatch. The derivation needs revising.")
    return 0 if bad == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
