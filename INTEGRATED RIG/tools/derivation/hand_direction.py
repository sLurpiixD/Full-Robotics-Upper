"""Standalone 2-DOF wrist: hand direction and palm side, no plane.

This is the derivation taken from the downloaded RightWrist solver. It uses
elbow, wrist, hand/hand-tip and thumb only:

    f  = unit(Wrist - Elbow)
    z  = unit(HandTip - Wrist)  (falls back to Hand - Wrist)
    s0 = unit(Thumb - z (Thumb . z))
    R  = shortest rotation z -> f
    s  = R s0
    n  = unit(f x s)

    pitch = atan2(z.n, sqrt((z.f)^2 + (z.s)^2))
    yaw   = atan2(z.s, z.f)

The shipping wrist pitch is wp = -pitch; wy = yaw. The 2-DOF model does not
produce the elbow roll. Chapter 06's plane normal remains the source for that
channel.
"""

from __future__ import annotations

import math

import numpy as np

EPS = 1e-12


def _unit(v):
    v = np.asarray(v, dtype=float)
    n = float(np.linalg.norm(v))
    return v / n if n > EPS else np.zeros(3)


def _dot(a, b):
    return float(np.dot(a, b))


def frame(wrist, elbow, hand, hand_tip, thumb, require_tip=False,
          require_range=True):
    """Build the 2-DOF wrist frame, or None when the hand is unusable.

    The gates match the downloaded solver's geometric half: the forearm must be
    non-degenerate, the hand and tip lengths must be in the hand range, the tip
    must agree with the hand direction when both are present, the thumb must be
    within the hand range, its across component at least 15 mm, and the hand
    must not point back along the forearm.

    `require_range=False` keeps every *directional* gate and drops the four
    magnitude ones. The derivation's block tests run on unit-link bodies, where
    "hand length 1.0" is not a measurement and the metre thresholds mean nothing;
    a body in metres leaves this True, so the runtime's own gates still apply.
    """
    wrist = np.asarray(wrist, float)
    elbow = np.asarray(elbow, float)
    hand = np.asarray(hand, float)
    hand_tip = np.asarray(hand_tip, float)
    thumb = np.asarray(thumb, float)

    fore = _unit(wrist - elbow)
    if float(np.linalg.norm(fore)) < 1e-9:
        return None

    tip = hand_tip - wrist
    hand_vec = hand - wrist
    tip_len = float(np.linalg.norm(tip))
    hand_len = float(np.linalg.norm(hand_vec))
    if require_range:
        has_hand = 0.01 <= hand_len <= 0.22
        has_tip = 0.03 <= tip_len <= 0.30
    else:
        has_hand = hand_len > 1e-9
        has_tip = tip_len > 1e-9
    agreement = (_dot(_unit(tip), _unit(hand_vec))
                 if has_tip and has_hand else -1.0)
    if has_tip and has_hand and agreement < 0.85:
        has_tip = False
    if not has_tip and (require_tip or not has_hand):
        return None

    z = _unit(tip if has_tip else hand_vec)
    thumb_vec = thumb - wrist
    if require_range and float(np.linalg.norm(thumb_vec)) > 0.22:
        return None
    side0 = thumb_vec - z * _dot(thumb_vec, z)
    side_len = float(np.linalg.norm(side0))
    if side_len < (0.015 if require_range else 1e-9):
        return None
    side0 = side0 / side_len

    align = _dot(z, fore)
    if align <= -0.95:
        return None

    # Shortest rotation z -> forearm, quaternion (cross, 1 + dot), normalized.
    qv = np.cross(z, fore)
    qw = 1.0 + align
    qn2 = _dot(qv, qv) + qw * qw
    if qn2 < 1e-18:
        return None
    side = (side0 * (qw * qw - _dot(qv, qv))
            + 2.0 * qv * _dot(qv, side0)
            + 2.0 * qw * np.cross(qv, side0)) / qn2
    side = _unit(side)
    if float(np.linalg.norm(side)) < 1e-9:
        return None
    normal = _unit(np.cross(fore, side))

    forward = _dot(z, fore)
    sideways = _dot(z, side)
    raised = _dot(z, normal)
    pitch = math.degrees(math.atan2(raised, math.hypot(forward, sideways)))
    yaw = math.degrees(math.atan2(sideways, forward))

    return {
        "forearm": fore,
        "direction": z,
        "side": side,
        "normal": normal,
        "pitch": pitch,
        "yaw": yaw,
        "wp": -pitch,
        "wy": yaw,
        "forward": forward,
        "sideways": sideways,
        "raised": raised,
        "tip_used": bool(has_tip),
        "agreement": agreement,
        "side_len": side_len,
    }


def _signed_angle(a, b, axis):
    k = _unit(axis)
    a = np.asarray(a, float) - k * _dot(np.asarray(a, float), k)
    b = np.asarray(b, float) - k * _dot(np.asarray(b, float), k)
    na, nb = float(np.linalg.norm(a)), float(np.linalg.norm(b))
    if na < 1e-12 or nb < 1e-12:
        return 0.0
    a, b = a / na, b / nb
    return math.degrees(math.atan2(_dot(k, np.cross(a, b)), _dot(a, b)))


def _shortest_rotate(z, f, v):
    """Rotate v by the shortest rotation z -> f."""
    align = _dot(z, f)
    qv = np.cross(z, f)
    qw = 1.0 + align
    qn2 = _dot(qv, qv) + qw * qw
    if qn2 < 1e-18:
        return np.zeros(3)
    out = (v * (qw * qw - _dot(qv, qv))
           + 2.0 * qv * _dot(qv, v)
           + 2.0 * qw * np.cross(qv, v)) / qn2
    return _unit(out)


def elbow_roll(hinge, fore, side, wp_deg, wy_deg):
    """Residual elbow roll from the 2-DOF wrist frame.

    The 2-DOF side is the measured palm side after the wrist bend is removed.
    Build the same side with elbow roll = 0 at the measured wrist pitch/yaw,
    align both to the forearm, and subtract their angles about the forearm.
    What remains is the elbow roll; the wrist pair has been removed.

    This is exact for the gimbal model and needs no hand plane and no
    expanded/flat gate. It requires the 2-DOF frame (side, wp, wy) to be valid.
    """
    h = _unit(hinge)
    f = _unit(fore)
    s = _unit(side)
    pre_x = h
    pre_y = np.cross(f, h)
    pre_z = f

    wy = math.radians(wy_deg)
    wp = math.radians(wp_deg)
    zero_x = pre_x * math.cos(wy) - pre_z * math.sin(wy)
    zero_z1 = pre_x * math.sin(wy) + pre_z * math.cos(wy)
    zero_z = pre_y * math.sin(wp) + zero_z1 * math.cos(wp)
    zero_side = _shortest_rotate(zero_z, f, zero_x)

    phi = _signed_angle(h, s, f)
    phi_zero = _signed_angle(h, zero_side, f)
    return (phi - phi_zero + 180.0) % 360.0 - 180.0


def forward(forearm, side, pitch_deg, yaw_deg, hand_length):
    """Reconstruct the hand point from the 2-DOF angles."""
    f = _unit(forearm)
    s = _unit(side)
    n = _unit(np.cross(f, s))
    p = math.radians(pitch_deg)
    y = math.radians(yaw_deg)
    horizontal = f * math.cos(y) + s * math.sin(y)
    direction = horizontal * math.cos(p) + n * math.sin(p)
    return direction * float(hand_length)
