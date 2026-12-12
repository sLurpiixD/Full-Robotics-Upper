#!/usr/bin/env python3
"""Deterministic PIB 4 arm inverse kinematics calculator.

Reference implementation of
  Kinect V2 Joint Tracking/kinecttouch/individual-parts/Math Docs/
  Revise Proposal IK Arm.md

The shoulder chain is pitch, then yaw, then roll - the order the hardware has:
ShoulderPitch is the outermost servo, ShoulderYaw the next, ShoulderRoll the
innermost. Written as a direction, with n0 the chest-forward reference,

    n = R_lat(p) R_up(y) n0          lat, fwd, up = the torso frame

which inverts in closed form, with one solution and no branch to choose:

    y = asin(n . lat)                inner joint, quarter turn each way
    p = atan2(n . up, n . fwd)       outer joint

The elbow is one hinge rotation, the wrist pair repeats the same asin / atan2
form, and the elbow roll, wrist pitch and wrist yaw fall out of a single ZXY
decomposition of the measured hand frame. Nothing here guesses: every number is
a numbered line of the note.

The C# solver must agree with this file to 1e-6 on identical input.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "derivation"))
import hand_direction as hd  # noqa: E402
POSES_FILE = HERE / "poses.json"

DEG = math.pi / 180.0
RAD = 180.0 / math.pi

# Collinearity band for the elbow plane, in degrees. Below the low end the bend
# plane has no usable normal and the twist is held; above the high end it is
# trusted. Both are measured, not guessed (note 7).
BEND_LOW = 8.0
BEND_HIGH = 25.0
S0 = math.sin(BEND_LOW * DEG)
S1 = math.sin(BEND_HIGH * DEG)

# The outer joint is unobservable when the arm lies on the lateral axis, because
# then the two rotations reach the same direction. Rather than letting yaw reach
# 90 and freezing the pitch, the solver stays a band inside it (YAW_LIMIT) and
# blends the pitch onto its last good value across the band, so nothing steps.
YAW_LIMIT = 88.0
YAW_BLEND_START = 80.0

# The same bound for the tail: at wrist pitch +-90 the hand folds onto the pitch
# axis and roll/yaw stop being separable, so the pitch stops a band inside it and
# the roll and yaw ease onto their last good values across the band.
WRIST_LIMIT = 88.0
WRIST_BLEND_START = 80.0
COS_HOLD = math.sin(10.0 * DEG)   # kept for the check output only

# The hand frame needs the thumb; below this the palm plane is noise.
THUMB_MIN_M = 0.015

# Chapter 06A hand-shape gate: the fingertip extension and the largest
# out-of-plane residual, both as fractions of the wrist-hand bone.
HAND_OPEN_RATIO = 0.60
HAND_FLAT_RATIO = 0.25

JOINTS = {
    "left": ("shoulder_l", "elbow_l", "wrist_l", "hand_l", "hand_tip_l", "thumb_l"),
    "right": ("shoulder_r", "elbow_r", "wrist_r", "hand_r", "hand_tip_r", "thumb_r"),
}

BONE_DEFAULT = {"upper": 0.28, "fore": 0.26, "hand": 0.09}


# ---------------------------------------------------------------- primitives


def norm(v):
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else np.array([0.0, 0.0, 1.0])


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def clamp(x, lo=-1.0, hi=1.0):
    return lo if x < lo else (hi if x > hi else x)


def closest(theta, prev):
    """Nearest 360 degree branch to the previous command."""
    if prev is None:
        return theta
    return theta + 360.0 * round((prev - theta) / 360.0)


def rotate(v, axis, degrees):
    """Rodrigues rotation of v about axis by degrees."""
    k = norm(axis)
    a = degrees * DEG
    c, s = math.cos(a), math.sin(a)
    return v * c + np.cross(k, v) * s + k * float(np.dot(k, v)) * (1.0 - c)


def signed_angle(u, v, axis):
    """Signed angle from u to v about axis, both projected onto its plane."""
    k = norm(axis)
    a = u - k * float(np.dot(u, k))
    b = v - k * float(np.dot(v, k))
    na, nb = float(np.linalg.norm(a)), float(np.linalg.norm(b))
    if na < 1e-12 or nb < 1e-12:
        return 0.0
    a, b = a / na, b / nb
    return math.degrees(math.atan2(float(np.dot(k, np.cross(a, b))),
                                   float(np.dot(a, b))))


def basis(x, y, z):
    """Columns are the frame axes; M.T maps a world vector into the frame."""
    return np.column_stack([x, y, z])


def weight(sine):
    """Smoothstep over the bend band."""
    if sine <= S0:
        return 0.0
    if sine >= S1:
        return 1.0
    t = (sine - S0) / (S1 - S0)
    return t * t * (3.0 - 2.0 * t)


def yaw_blend(yaw):
    """0 = pitch measured, 1 = pitch held, smoothstep across the yaw band."""
    return band_blend(yaw, YAW_BLEND_START, YAW_LIMIT)


def band_blend(value, start, limit):
    """Smoothstep 0..1 as |value| runs from start to limit."""
    magnitude = abs(value)
    if magnitude <= start:
        return 0.0
    if magnitude >= limit:
        return 1.0
    t = (magnitude - start) / (limit - start)
    return t * t * (3.0 - 2.0 * t)


def plot_plane(sine):
    """Relative plane normal of two directions, plus the sine of their angle."""
    return sine


# ---------------------------------------------------------------- model


def torso_axes(p):
    """The torso frame every angle is referred to.

    up    = spine_shoulder - spine_mid
    fwd   = lat x down          out of the chest, level
    lat   = fwd x up            + is toward the right shoulder

    All three are unit and mutually orthogonal, and the triple is right handed,
    so the two sides share one frame and the same equations. A torso turn moves
    all three together, which is what makes the solve torso-relative.
    """
    ss, sm = p["spine_shoulder"], p["spine_mid"]
    down = norm(sm - ss)
    up = -down
    line = p["shoulder_r"] - p["shoulder_l"]
    line = line - down * float(np.dot(line, down))
    fwd = norm(np.cross(line, down))
    lat = np.cross(fwd, up)
    return lat, fwd, up, down


def arm_frame(p, side):
    """Measured directions of one arm plus the torso frame they are read in.

    The hand plane is the three-point plane of chapter 06A: `Hand` is the
    origin, `HandTip` the in-plane hand axis and `HandThumb` the in-plane thumb
    side. `hand` (wrist -> hand) stays for the legacy frame and for display.
    """
    s, e, w, h, ht, t = (p[k] for k in JOINTS[side])
    lat, fwd, up, down = torso_axes(p)
    n = norm(e - s)
    f = norm(w - e)
    hand = norm(h - w)
    hand_axis = norm(ht - h)
    thumb = t - h
    thumb_len = float(np.linalg.norm(thumb))
    thumb_perp = float(np.linalg.norm(
        thumb - hand_axis * float(np.dot(thumb, hand_axis))))
    return {
        "n": n, "f": f, "hand": hand, "hand_axis": hand_axis,
        "elbow_point": e, "wrist_point": w,
        "hand_point": h, "hand_tip": ht, "thumb_point": t,
        "thumb": thumb, "thumb_len": thumb_len, "thumb_perp": thumb_perp,
        "lat": lat, "fwd": fwd, "up": up, "down": down,
        "upper_len": float(np.linalg.norm(e - s)),
        "fore_len": float(np.linalg.norm(w - e)),
        "hand_len": float(np.linalg.norm(h - w)),
        "hand_tip_len": float(np.linalg.norm(ht - h)),
    }


def side_sign(side):
    """+1 right, -1 left: the sign that makes yaw positive outward on both arms."""
    return 1.0 if side == "right" else -1.0


def outward(lat, side):
    """This arm's abduction axis: the lateral axis, pointed away from the body."""
    return lat * side_sign(side)


def shoulder_hinge(lat, up, pitch, yaw, side):
    """The 0 degree elbow plane: the torso lateral axis, carried by the chain.

    The pitch turns about lat itself so it leaves lat fixed; the yaw turns about
    up and carries lat with it. Carrying the reference by the same two rotations
    the servos make is what lets the elbow plane close exactly, and it is what
    makes roll a pure internal rotation instead of an absolute angle that moves
    whenever the arm swings.
    """
    return rotate(rotate(lat, up, -side_sign(side) * yaw), lat, pitch)


def hand_axes(hand, thumb, fallback_x):
    """Legacy wrist->hand frame: z along the hand, x along the thumb, y closes it.

    Kept for the block tests and old probes. The runtime hand plane is
    `hand_plane_axes` below, which uses the hand, hand-tip and thumb points.
    """
    z = hand
    x = thumb - z * float(np.dot(thumb, z))
    if float(np.linalg.norm(x)) < 1e-9:
        x = fallback_x - z * float(np.dot(fallback_x, z))
    if float(np.linalg.norm(x)) < 1e-9:
        x = np.cross(z, np.array([0.0, 1.0, 0.0]))
    x = norm(x)
    return basis(x, np.cross(z, x), z)


def hand_plane_axes(wrist, hand, hand_tip, thumb, fallback_x):
    """The four-point area-weighted palm plane (chapter 06A section 4).

    The normal is the Newell fan normal

        n_raw = (hand - wrist) x (tip - wrist)
              + (tip - wrist) x (thumb - wrist)

    oriented to agree with the three-point palm normal
    `(tip - hand) x (thumb - hand)`. The hand axis is the tip direction projected
    into the fitted plane; x = n x z. Returns `(post, across)`, or `(None, 0)`
    when the fan collapses.

    The thumb's along-hand component cannot turn the plane; only its component
    across the hand axis can. When that component is unusable the previous
    frame's x is used, which holds the roll.
    """
    bone_length = float(np.linalg.norm(wrist - hand))
    if bone_length < 0.02:
        return None, 0.0, False, False, 0.0, 0.0
    raw = np.cross(hand - wrist, hand_tip - wrist) + \
          np.cross(hand_tip - wrist, thumb - wrist)
    if float(np.linalg.norm(raw)) < 1e-9:
        return None, 0.0, False, False, 0.0, 0.0
    n = norm(raw)
    palm_three = np.cross(hand_tip - hand, thumb - hand)
    if float(np.dot(n, palm_three)) < 0.0:
        n = -n

    z = hand_tip - hand
    z = z - n * float(np.dot(z, n))
    if float(np.linalg.norm(z)) < 1e-9:
        z = fallback_x - n * float(np.dot(fallback_x, n))
    if float(np.linalg.norm(z)) < 1e-9:
        z = np.cross(n, np.array([0.0, 1.0, 0.0]))
    z = norm(z)
    x = np.cross(n, z)
    across = thumb - hand
    across = across - z * float(np.dot(across, z))

    scale = max(bone_length, 0.05)
    open_ratio = float(np.linalg.norm(hand_tip - hand)) / scale
    residual = max(abs(float(np.dot(n, hand_tip - hand))),
                   abs(float(np.dot(n, thumb - hand))))
    flat_ratio = residual / scale
    return (basis(x, n, z), float(np.linalg.norm(across)),
            open_ratio >= HAND_OPEN_RATIO, flat_ratio <= HAND_FLAT_RATIO,
            open_ratio, flat_ratio)


def wrist_axes(f, up):
    """The two wrist joints: pitch about a1, yaw about a2, both square to f.

    Unused by the solve: the wrist axes are carried by the forearm (see
    `solve`), so they must not be rebuilt from the torso. Kept as the measured
    reference the carried axes are compared against in --check.
    """
    a1 = np.cross(f, up)
    if float(np.linalg.norm(a1)) < 1e-9:
        a1 = np.cross(f, np.array([0.0, 0.0, -1.0]))
    a1 = norm(a1)
    a2 = np.cross(f, a1)
    return a1, a2


# ---------------------------------------------------------------- inverse


def solve(p, side, previous=None, neutral=None):
    """All seven angles of one arm, from the measured joints alone.

    `neutral` is accepted for interface compatibility and is not used: every
    angle is referred to the torso frame, so nothing depends on a calibration
    pose. `previous` carries the previous frame's channel values for continuity
    where the geometry is unobservable.
    """
    previous = previous or {}
    af = arm_frame(p, side)
    n, f, hand, thumb = af["n"], af["f"], af["hand"], af["thumb"]
    lat, fwd, up = af["lat"], af["fwd"], af["up"]

    # ---- shoulder: yaw (inner), pitch (outer) -------------------------------
    out = outward(lat, side)
    sin_yaw = float(np.dot(n, out))
    yaw = math.degrees(math.asin(clamp(sin_yaw)))

    # Explicit bound: at |yaw| = 90 the arm lies on the lateral axis and the pitch
    # has no direction left to read, so the swing stops a band inside it. Across
    # the band the pitch is blended onto its last good value, which is continuous
    # where a hard hold would step.
    yaw = clamp(yaw, -YAW_LIMIT, YAW_LIMIT)
    pitch_blend = yaw_blend(yaw)
    observable = pitch_blend < 0.999

    measured_pitch = math.degrees(math.atan2(float(np.dot(n, up)),
                                             float(np.dot(n, fwd))))
    if previous.get("p") is None:
        pitch = measured_pitch
    else:
        held = previous["p"]
        # blend 0 = measured, blend 1 = held
        pitch = measured_pitch + pitch_blend * wrap180(held - measured_pitch)

    hinge_ref = shoulder_hinge(lat, up, pitch, yaw, side)

    # ---- shoulder roll: twist of the elbow plane about the upper arm --------
    plane = np.cross(n, f)
    sine = float(np.linalg.norm(plane))
    if sine > 1e-9:
        observed = norm(plane)
        roll = signed_angle(hinge_ref, observed, n)
    else:
        observed = hinge_ref
        roll = previous.get("r", 0.0)
    roll_weight = weight(sine)
    if roll_weight < 1.0:
        held = previous.get("r", roll)
        roll = held + roll_weight * wrap180(roll - held)

    hinge = rotate(hinge_ref, n, roll)

    # ---- elbow: one hinge rotation ----------------------------------------
    ep = signed_angle(n, f, hinge)

    # ---- elbow roll + standalone 2-DOF wrist ------------------------------
    # The wrist pair comes from the hand direction. The elbow roll is the
    # residual roll after that wrist pair is removed: build the same palm side
    # with elbow roll = 0 at the measured wrist pitch/yaw, align both to the
    # forearm, and subtract their angles about the forearm. No hand plane.
    wrist = hd.frame(af["wrist_point"], af["elbow_point"], af["hand_point"],
                     af["hand_tip"], af["thumb_point"])
    wrist_ok = wrist is not None

    # Wrist pitch is bounded like the shoulder swing: at +-90 the hand folds onto
    # the pitch axis, roll and yaw become the same rotation, and the numbers step.
    # Across the band both ease onto their last good values, so the tail degrades
    # continuously instead of freezing at one threshold.
    wp_measured = -wrist["pitch"] if wrist_ok else previous.get("wp", 0.0)
    wp = clamp(wp_measured, -WRIST_LIMIT, WRIST_LIMIT)
    wrist_blend = band_blend(wp, WRIST_BLEND_START, WRIST_LIMIT)

    wy_measured = wrist["yaw"] if wrist_ok else previous.get("wy", 0.0)
    er_measured = (hd.elbow_roll(hinge, f, wrist["side"],
                                 wp_measured, wy_measured)
                   if wrist_ok else previous.get("er", 0.0))
    wy_held = previous.get("wy", wy_measured)
    er_held = previous.get("er", er_measured)
    wy = wy_measured + wrist_blend * wrap180(wy_held - wy_measured)
    er = er_measured + wrist_blend * wrap180(er_held - er_measured)

    if not wrist_ok:
        er = previous.get("er", er)
        wp = previous.get("wp", wp)
        wy = previous.get("wy", wy)
    palm_ok = wrist_ok

    return {
        "p": closest(pitch, previous.get("p")),
        "y": yaw,
        "r": closest(roll, previous.get("r")),
        "ep": closest(ep, previous.get("ep")),
        "er": closest(er, previous.get("er")),
        "wp": closest(wp, previous.get("wp")),
        "wy": closest(wy, previous.get("wy")),
        "pitch_observable": observable,
        "roll_weight": roll_weight,
        "palm_ok": palm_ok,
        "wrist_ok": wrist_ok,
        "bend_sine": sine,
        "thumb_len": af["thumb_len"],
        "thumb_perp": af["thumb_perp"],
        "lengths": (af["upper_len"], af["fore_len"], af["hand_len"]),
        "axes": {"lat": lat, "fwd": fwd, "up": up},
        "dirs": {"n": n, "f": f, "hand": hand},
    }


# ---------------------------------------------------------------- forward


def forward_axes(angles, lat, fwd, up, side):
    """The arm's directions and frames from its seven angles.

    Same model, same order as `solve`. The shoulder swings the arm from the
    chest-forward direction, the elbow turns one hinge, and the three joints
    after it are one ZXY product of the forearm frame.
    """
    p_, y, r = angles["p"], angles["y"], angles["r"]
    ep, er = angles["ep"], angles["er"]
    wp, wy = angles["wp"], angles["wy"]

    n = rotate(rotate(fwd, up, -side_sign(side) * y), lat, p_)
    hinge_ref = shoulder_hinge(lat, up, p_, y, side)
    hinge = rotate(hinge_ref, n, r)
    f = rotate(n, hinge, ep)

    pre = basis(hinge, np.cross(f, hinge), f)

    c, s = math.cos, math.sin
    rz = np.array([[c(er * DEG), -s(er * DEG), 0.0],
                   [s(er * DEG), c(er * DEG), 0.0],
                   [0.0, 0.0, 1.0]])
    rx = np.array([[1.0, 0.0, 0.0],
                   [0.0, c(wp * DEG), -s(wp * DEG)],
                   [0.0, s(wp * DEG), c(wp * DEG)]])
    ry = np.array([[c(wy * DEG), 0.0, s(wy * DEG)],
                   [0.0, 1.0, 0.0],
                   [-s(wy * DEG), 0.0, c(wy * DEG)]])
    post = pre @ rz @ rx @ ry

    return {"n": n, "f": f, "hinge": hinge, "pre": pre, "post": post}


def forward(angles, p, side, lengths=None):
    """Rebuild the arm's points from its seven angles."""
    af = arm_frame(p, side)
    ax = forward_axes(angles, af["lat"], af["fwd"], af["up"], side)
    s = p[JOINTS[side][0]]
    upper_len, fore_len, hand_len = lengths or (
        af["upper_len"], af["fore_len"], af["hand_len"])

    elbow = s + ax["n"] * upper_len
    wrist = elbow + ax["f"] * fore_len
    hand = wrist + ax["post"][:, 2] * hand_len
    hand_tip = hand + ax["post"][:, 2] * 0.07
    thumb = hand + ax["post"][:, 0] * 0.05

    return {
        "points": {"shoulder": s, "elbow": elbow, "wrist": wrist,
                   "hand": hand, "hand_tip": hand_tip, "thumb": thumb},
        "frames": ax,
    }


# ---------------------------------------------------------------- checks


def rot_x(d):
    c, s = math.cos(d * DEG), math.sin(d * DEG)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=float)


def rot_y(d):
    c, s = math.cos(d * DEG), math.sin(d * DEG)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=float)


def rot_z(d):
    c, s = math.cos(d * DEG), math.sin(d * DEG)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)


def orthonormal_error(m):
    return float(np.max(np.abs(m.T @ m - np.eye(3))))


def base_body():
    """A torso for synthetic cases. The arm points are filled in per case."""
    return {
        "spine_shoulder": np.array([0.0, 0.0, 0.0]),
        "spine_mid": np.array([0.0, -0.20, 0.0]),
        "shoulder_l": np.array([-0.18, 0.0, 0.0]),
        "shoulder_r": np.array([0.18, 0.0, 0.0]),
    }


def build_case(angles, side, lengths=(0.28, 0.26, 0.09)):
    """A body whose arm is exactly `angles`, built by forward kinematics."""
    p = base_body()
    lat, fwd, up, _ = torso_axes(p)
    s = p[JOINTS[side][0]]
    ax = forward_axes(angles, lat, fwd, up, side)
    e = s + ax["n"] * lengths[0]
    w = e + ax["f"] * lengths[1]
    h = w + ax["post"][:, 2] * lengths[2]
    p[JOINTS[side][1]] = e
    p[JOINTS[side][2]] = w
    p[JOINTS[side][3]] = h
    p[JOINTS[side][4]] = h + ax["post"][:, 2] * 0.07
    p[JOINTS[side][5]] = h + ax["post"][:, 0] * 0.05
    return p


def check_model(torso_limit=1e-9):
    """The derivation closes: angles -> points -> the same angles.

    Swept over the reachable range, away from the two real singularities (the
    arm on the lateral axis, and the wrist folded onto a wrist axis). This is
    the hard invariant: if it holds, the closed form and the forward model are
    the same function.
    """
    worst = {"arm": 0.0, "shoulder": 0.0, "wrist": 0.0}
    cases = 0
    for p_ in (-120.0, -60.0, -20.0, 0.0, 20.0, 60.0, 120.0):
        for y in (-80.0, -45.0, 0.0, 45.0, 80.0):
            for r in (-120.0, 0.0, 120.0):
                for ep in (5.0, 45.0, 110.0):
                    for er, wp, wy in ((0.0, 0.0, 0.0), (60.0, 30.0, -40.0),
                                       (-90.0, -25.0, 20.0)):
                        want = {"p": p_, "y": y, "r": r, "ep": ep,
                                "er": er, "wp": wp, "wy": wy}
                        for side in ("left", "right"):
                            pose = build_case(want, side)
                            got = solve(pose, side)
                            for key in ("r", "ep", "er", "wp", "wy"):
                                worst["arm"] = max(
                                    worst["arm"], abs(wrap180(got[key] - want[key])))
                            for key in ("p", "y"):
                                worst["shoulder"] = max(
                                    worst["shoulder"],
                                    abs(wrap180(got[key] - want[key])))
                            cases += 1
    print("model round trip (degrees)       worst            limit")
    ok = True
    for key, limit in (("arm", 1e-9), ("shoulder", 1e-9)):
        good = worst[key] <= limit
        ok = ok and good
        print(f"  {key:<28} {worst[key]:<16.3e} {limit:<8.2e} "
              f"{'ok' if good else 'FAIL'}")
    print(f"  {'cases':<28} {cases:<16d} {'':<8} info")
    return ok


def check(poses, verbose=True):
    """Captured poses: the angles, and how far the reconstruction lands.

    This is not a numerical invariant - a held channel is deliberately not
    reproduced - so it reports rather than enforces.
    """
    worst = {"frame": 0.0, "direction": 0.0}
    held = []
    for name, pose in poses.items():
        for side in ("left", "right"):
            out = solve(pose, side)
            af = arm_frame(pose, side)
            for key in ("lat", "fwd", "up"):
                v = out["axes"][key]
                worst["frame"] = max(worst["frame"],
                                     abs(float(np.dot(v, v)) - 1.0))
            back = forward(out, pose, side)["frames"]
            for axis in ("n", "f"):
                worst["direction"] = max(
                    worst["direction"],
                    float(np.linalg.norm(back[axis] - af[axis])))
            if not out["pitch_observable"]:
                held.append(f"{name}/{side}/pitch")
            if out["roll_weight"] < 1.0:
                held.append(f"{name}/{side}/roll")
            if not out["wrist_ok"]:
                held.append(f"{name}/{side}/wrist")

    ok = worst["frame"] <= 1e-9
    if verbose:
        print(f"  {'torso frame':<28} {worst['frame']:<16.3e} "
              f"{1e-9:<8.2e} {'ok' if ok else 'FAIL'}")
        print(f"  {'reconstruction (deg-free)':<28} {worst['direction']:<16.3e} "
              f"{'':<8} info")
        print(f"  {'channels held':<28} {len(held):<16d} {'':<8} info")
        if held:
            print("    " + ", ".join(held))
    return ok


def check_points(poses, verbose=True):
    """Round trip through the measured points, not just the directions.

    The directions above are exact by construction; this rebuilds the whole arm
    at the measured bone lengths and reports how far the joint positions move,
    which is the number that matters for the reconstruction on screen.
    """
    worst = 0.0
    rows = []
    for name, pose in poses.items():
        for side in ("left", "right"):
            out = solve(pose, side)
            got = forward(out, pose, side)["points"]
            s, e, w, h, _, _ = (pose[k] for k in JOINTS[side])
            err = max(float(np.linalg.norm(got["elbow"] - e)),
                      float(np.linalg.norm(got["wrist"] - w)),
                      float(np.linalg.norm(got["hand"] - h)))
            worst = max(worst, err)
            rows.append((name, side, err * 1000.0))
    if verbose:
        print("point round trip (mm)")
        for name, side, mm in rows:
            print(f"  {name:<4} {side:<6} {mm:8.2f}")
        print(f"  worst {worst * 1000.0:.2f} mm")
    return worst


def sweep_bend(steps=19, noise_mm=5.0):
    """Roll error against the bend weight, with a fixed wrist error."""
    print(f"elbow bend sweep, wrist lateral error {noise_mm:.1f} mm")
    print("  bend  sin(b)  weight   roll err  weighted   pitch err")
    base = synthetic(45.0, 0.0)
    prev = {"r": 0.0, "p": 0.0, "ep": 0.0}
    for i in range(steps):
        bend = i * 90.0 / (steps - 1)
        pose = synthetic(bend, noise_mm / 1000.0)
        out = solve(pose, "left", prev)
        err = abs(wrap180(out["r"] - 0.0))
        print(f"  {bend:5.1f} {out['bend_sine']:7.4f} {out['roll_weight']:7.3f}"
              f" {err:9.3f} {out['roll_weight'] * err:9.3f}"
              f" {abs(wrap180(out['ep'] - bend)):10.3f}")


def synthetic(bend_deg, wrist_noise):
    """Upper arm forward, forearm bent down by bend_deg, palm down."""
    p = {
        "spine_shoulder": np.array([0.0, 0.0, 0.0]),
        "spine_mid": np.array([0.0, -0.20, 0.0]),
        "shoulder_l": np.array([-0.20, 0.0, 0.0]),
        "shoulder_r": np.array([0.20, 0.0, 0.0]),
    }
    s = p["shoulder_l"]
    fwd = np.array([0.0, 0.0, -1.0])
    e = s + 0.28 * fwd
    ang = math.radians(bend_deg)
    d = np.array([0.0, -math.sin(ang), -math.cos(ang)])
    w = e + 0.26 * d + np.array([wrist_noise, 0.0, 0.0])
    h = w + 0.09 * norm(w - e)
    p["elbow_l"] = e
    p["wrist_l"] = w
    p["hand_l"] = h
    p["hand_tip_l"] = h + 0.07 * norm(h - w)
    p["thumb_l"] = h + np.array([-0.05, 0.0, 0.0])
    return p


# ---------------------------------------------------------------- cli


def load_poses():
    with POSES_FILE.open(encoding="utf-8") as handle:
        data = json.load(handle)
    return {
        key: {k: (np.array(v, dtype=float) if isinstance(v, list) else v)
              for k, v in pose.items()}
        for key, pose in data["poses"].items()
    }


def print_table(poses, side):
    head = ("pose side      y        p        r      e_p      e_r      w_p"
            "      w_y   bend  wrist")
    print(head)
    for name, pose in poses.items():
        for s in (("left", "right") if side == "both" else (side,)):
            out = solve(pose, s)
            yaw = out["y"]
            print(f"{name:<4} {s:<6} {yaw:8.2f} {out['p']:8.2f} {out['r']:8.2f} "
                  f"{out['ep']:8.2f} {out['er']:8.2f} {out['wp']:8.2f} "
                  f"{out['wy']:8.2f} {out['bend_sine']:6.3f} "
                  f"{'ok' if out['wrist_ok'] else 'hold'}")


def main(argv):
    parser = argparse.ArgumentParser(description="PIB 4 arm inverse kinematics")
    parser.add_argument("--pose", default=None, help="captured pose a-g")
    parser.add_argument("--all", action="store_true", help="every captured pose")
    parser.add_argument("--side", default="both",
                        choices=["left", "right", "both"])
    parser.add_argument("--check", action="store_true", help="assert invariants")
    parser.add_argument("--points", action="store_true", help="point round trip")
    parser.add_argument("--sweep-bend", action="store_true", help="bend sweep")
    parser.add_argument("--json", action="store_true", help="machine readable")
    args = parser.parse_args(argv)

    poses = load_poses()

    if args.sweep_bend:
        sweep_bend()
        return 0

    if args.check:
        ok = check_model()
        print()
        ok = check(poses) and ok
        check_points(poses)
        return 0 if ok else 1

    selected = poses
    if args.pose:
        if args.pose not in poses:
            print(f"unknown pose {args.pose}", file=sys.stderr)
            return 2
        selected = {args.pose: poses[args.pose]}

    if args.json:
        out = {}
        for name, pose in selected.items():
            out[name] = {}
            for s in (("left", "right") if args.side == "both" else (args.side,)):
                got = solve(pose, s)
                out[name][s] = {k: round(float(got[k]), 6) for k in
                                ("p", "y", "r", "ep", "er", "wp", "wy")}
                out[name][s]["hold"] = {
                    "pitch": not got["pitch_observable"],
                    "roll": got["roll_weight"] < 1.0,
                    "palm": not got["palm_ok"],
                }
        print(json.dumps(out, indent=1))
        return 0

    print_table(selected, args.side)
    if args.points:
        check_points(selected)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
