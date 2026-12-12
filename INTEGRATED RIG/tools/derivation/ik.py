"""Inverse kinematics by vector analysis, derived from the gimbal in `fk.py`.

This module does **not** import `tools/math`.  It is an independent derivation,
written to be compared against the forward model, so that a disagreement is
information rather than a shared mistake.

Shoulder
--------
The chain is

    R = R_pitch(p) · R_yaw(-sigma*y) · R_roll(r)

with `R_pitch` about the lateral axis `r`, `R_yaw` about the vertical `u`, and
`R_roll` about the upper-arm direction `n` itself.  Because roll turns about the
arm, it cannot move the arm, so the arm direction is decided by pitch and yaw
alone:

    n = R_pitch R_yaw y-hat
      = sigma sin(y) r-hat
        + cos(y) cos(p) f-hat
        + cos(y) sin(p) u-hat

Read the three components off the measured `n`:

    n . r  =  sigma sin(y)          ->  y = asin(sigma * n.r)
    n . f  =  cos(y) cos(p)         ->  p = atan2(n.u, n.f)
    n . u  =  cos(y) sin(p)

The first needs `|y| <= 90`, the second needs `cos(y) > 0`; at `|y| = 90` the arm
lies on the lateral axis, `n` stops carrying any pitch information, and the pair
is genuinely singular.  That is the one hole in this derivation.

Roll
----
Roll is a twist of the elbow plane about `n`, so it needs a *reference* plane and
a *measured* one.

Reference: the lateral axis carried by pitch and yaw but not by roll,

    h0 = R_pitch R_yaw x-hat
       = cos(y) r - sigma sin(y) ( cos(p) f + sin(p) u )

Measured: the elbow hinge is perpendicular to both the upper arm and the
forearm.  Since `f = Rot(hinge, ep) n` with `hinge . n = 0`,

    n x f = sin(ep) * hinge

so for a bent elbow the measured hinge is `normalise(n x f)`, and

    r = signedAngle(h0, normalise(n x f), n)

Two ways this fails, both of them geometry rather than algebra:

* `sin(ep) -> 0` (the arm is straight or folded back): `n x f` vanishes and the
  plane has no direction.  Roll is unobservable, not merely noisy.
* `cos(y) -> 0`: `h0` is fine, but pitch is not, and `h0` is built from pitch.
  The error arrives through the front door.

Note what the reference buys, precisely, because the obvious version of this
paragraph is wrong. `signedAngle` projects both arguments onto the plane normal
to `n`, and

    proj_n(r-hat) = r - n (n.r) = cos(y) * h0

so the torso's lateral axis *also* yields the correct roll **angle** whenever
`cos(y) != 0`: the two are parallel after projection. What the carried form buys
is the hinge **vector**. `rodrigues(n, roll) @ r-hat` is not normal to `n`
(it carries a component `-sin(roll) cos(y) sin(p)` along `n`), and feeding that
to the elbow gives up to ~7 degrees of elbow-pitch error. So the reference is
needed as a direction, not as an angle, and at `|y| = 90` the naive projection
collapses to nothing while `h0` stays defined.
"""

from __future__ import annotations

import math

import numpy as np

from fk import AX, rodrigues, side_sign
import hand_direction as hd
import hand_plane as hp

EPS = 1e-12


def _unit(v):
    v = np.asarray(v, dtype=float)
    n = float(np.linalg.norm(v))
    return v / n if n > EPS else np.zeros(3)


def clamp(x, lo=-1.0, hi=1.0):
    return lo if x < lo else hi if x > hi else x


def signed_angle(a, b, axis):
    """Angle from `a` to `b` about `axis`, both projected onto its plane."""
    k = _unit(axis)
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    a = a - k * float(np.dot(a, k))
    b = b - k * float(np.dot(b, k))
    na, nb = float(np.linalg.norm(a)), float(np.linalg.norm(b))
    if na < 1e-9 or nb < 1e-9:
        return 0.0
    a, b = a / na, b / nb
    return math.degrees(math.atan2(float(np.dot(k, np.cross(a, b))),
                                  float(np.dot(a, b))))


# ---------------------------------------------------------------- torso frame


def torso_frame(spine_shoulder, spine_mid, shoulder_l, shoulder_r):
    """The torso basis the angles live in: columns (r, f, u).

    Same definition the program uses: down along the spine, front out of the
    chest, lateral toward the right shoulder.  Right-handed by construction.
    """
    down = _unit(np.asarray(spine_mid, float) - np.asarray(spine_shoulder, float))
    if not down.any():
        down = np.array([0.0, 0.0, -1.0])
    up = -down
    line = np.asarray(shoulder_r, float) - np.asarray(shoulder_l, float)
    line = line - down * float(np.dot(line, down))
    fwd = _unit(np.cross(line, down))
    if not fwd.any():
        fwd = np.array([0.0, 1.0, 0.0])
    lat = np.cross(fwd, up)
    return np.column_stack([lat, fwd, up])


# ---------------------------------------------------------------- shoulder


def shoulder_ik(frame, side: str, n):
    """Pitch and yaw from the upper-arm direction, plus the roll reference."""
    r, f, u = frame[:, 0], frame[:, 1], frame[:, 2]
    sigma = side_sign(side)

    yaw = math.degrees(math.asin(clamp(sigma * float(np.dot(n, r)))))
    pitch = math.degrees(math.atan2(float(np.dot(n, u)), float(np.dot(n, f))))

    # h0: the lateral axis carried by pitch and yaw, analytic form
    cy, sy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    cp, sp = math.cos(math.radians(pitch)), math.sin(math.radians(pitch))
    hinge_zero = cy * r - sigma * sy * (cp * f + sp * u)
    return pitch, yaw, hinge_zero


def roll_ik(n, fore, hinge_zero):
    """Roll from the measured elbow plane.

    Returns (roll, sine) where `sine` is |n x fore|: the observability gate.
    """
    plane = np.cross(n, fore)
    sine = float(np.linalg.norm(plane))
    if sine <= 1e-9:
        return None, sine
    return signed_angle(hinge_zero, plane / sine, n), sine


def elbow_ik(n, fore, hinge):
    return signed_angle(n, fore, hinge)


# ---------------------------------------------------------------- wrist


def hand_frame(hand_dir, thumb_from_wrist):
    """z along the hand, x along the thumb, y closes the frame."""
    z = _unit(hand_dir)
    x = np.asarray(thumb_from_wrist, float)
    x = x - z * float(np.dot(x, z))
    if float(np.linalg.norm(x)) < 1e-9:
        return None
    x = _unit(x)
    return np.column_stack([x, np.cross(z, x), z])


def wrist_ik(hinge, fore, hand_dir, thumb_from_wrist):
    """Elbow roll, wrist pitch, wrist yaw from the measured hand frame.

    With `pre = [hinge, fore x hinge, fore]` and `post` the hand frame,
    `m = pre^T post` is the ZXY product `Rz(er) Rx(wp) Ry(wy)`, whose entries are

        m[2,1] = sin(wp)     m[2,0] = -cos(wp) sin(wy)
        m[0,1] = -sin(er) cos(wp)   m[2,2] = cos(wp) cos(wy)
        m[1,1] =  cos(er) cos(wp)

    so the three angles fall out of four entries.
    """
    post = hand_frame(hand_dir, thumb_from_wrist)
    if post is None:
        return None
    pre = np.column_stack([hinge, np.cross(fore, hinge), _unit(fore)])
    m = pre.T @ post

    wp = math.degrees(math.asin(clamp(float(m[2, 1]))))
    wy = math.degrees(math.atan2(-float(m[2, 0]), float(m[2, 2])))
    er = math.degrees(math.atan2(-float(m[0, 1]), float(m[1, 1])))
    return er, wp, wy


# ---------------------------------------------------------------- all seven


def solve_shoulder(frame, side: str, shoulder, elbow, wrist):
    """Pitch, yaw and roll from three joint positions only.

    This is the shoulder block's inverse.  It never looks at the hand, which is
    the point: no wrist angle can move the shoulder, so a shoulder test that
    sweeps the wrist is wasting dimensions.
    """
    n = _unit(np.asarray(elbow, float) - np.asarray(shoulder, float))
    fore = _unit(np.asarray(wrist, float) - np.asarray(elbow, float))

    pitch, yaw, hinge_zero = shoulder_ik(frame, side, n)
    roll, sine = roll_ik(n, fore, hinge_zero)
    hinge = rodrigues(n, roll or 0.0) @ hinge_zero
    ep = elbow_ik(n, fore, hinge)
    return {"p": pitch, "y": yaw, "r": roll, "ep": ep,
            "hinge": hinge, "bend_sine": sine, "roll_observable": roll is not None}


def solve_hand(hinge, fore, hand_dir, thumb_from_wrist):
    """Elbow roll, wrist pitch, wrist yaw: the elbow block's inverse.

    This is the legacy wrist->hand construction, kept for the block tests that
    hand it directions rather than points. The runtime and chapter 06 now use
    `solve_hand_plane` below.
    """
    return wrist_ik(hinge, fore, hand_dir, thumb_from_wrist)


def solve_hand_plane(hinge, fore, hand, hand_tip, thumb):
    """The three-point palm plane: elbow roll, wrist pitch and wrist yaw.

    `hand`, `hand_tip` and `thumb` are points, not directions. This is chapter
    06A's inverse: the plane is built from the three points and the three angles
    are read from its normal and in-plane axes.
    """
    plane = hp.plane_from_three(hand, hand_tip, thumb)
    if plane is None:
        return None
    got = hp.wrist_from_plane(hinge, fore, plane)
    if got is None:
        return None
    return got["er"], got["wp"], got["wy"]


# ---------------------------------------------------------------- all seven


def solve(frame, side: str, points: dict):
    """The seven angles from the six measured points. Unit links assumed.

    The wrist block is the shipping one: the 2-DOF hand direction and the
    residual elbow roll (`hand_direction`), which is what the runtime runs. The
    old hand-plane and legacy raw-hand estimators are history (chapter 06A) and
    are kept above only for the block tests; they are not what the arm does.
    """
    n = _unit(points["elbow"] - points["shoulder"])
    fore = _unit(points["wrist"] - points["elbow"])

    shoulder = solve_shoulder(frame, side, points["shoulder"],
                              points["elbow"], points["wrist"])
    out = {"p": shoulder["p"], "y": shoulder["y"], "r": shoulder["r"],
           "ep": shoulder["ep"], "er": None, "wp": None, "wy": None,
           "bend_sine": shoulder["bend_sine"],
           "roll_observable": shoulder["roll_observable"],
           "hinge": shoulder["hinge"]}

    tip = points.get("hand_tip")
    if tip is None:
        tip = points["hand"]
    # A unit-link body (the derivation's own sweeps) is not measured in metres, so
    # the runtime's magnitude gates would refuse it; the directional gates still
    # run either way.
    unit_links = float(np.linalg.norm(points["hand"] - points["wrist"])) > 0.5
    hand = hd.frame(points["wrist"], points["elbow"], points["hand"],
                    tip, points["thumb"], require_range=not unit_links)
    if hand is not None:
        wp = hand["wp"]
        wy = hand["wy"]
        er = hd.elbow_roll(shoulder["hinge"], fore, hand["side"], wp, wy)
        out["er"], out["wp"], out["wy"] = er, wp, wy
    return out
