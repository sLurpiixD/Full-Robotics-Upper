"""Hand plane: the parametric inverse and the wrist angles.

This module is the independent derivation behind chapter `06A`. It does not
import `tools/math`; it is checked against the gimbal in `verify.py` part H.

Three points define an exact plane:

    P = Hand,  A = HandTip,  B = HandThumb
    a = A - P,  b = B - P
    u = unit(a)                     in-plane hand axis
    v = unit(b - u (b . u))         in-plane thumb side
    n = u x v                       palm normal

Four points are overdetermined. The fourth point (Wrist) enters through the
area-weighted polygon normal (Newell), in the order Wrist -> Hand -> HandTip ->
HandThumb:

    n_raw = (Hand - Wrist) x (Tip - Wrist)
          + (Tip - Wrist) x (Thumb - Wrist)

For a coplanar quad this is 2 * area * n; for a non-planar quad it is the sum of
the two triangle area vectors, which is the stable area-weighted plane normal.
It is oriented to agree with the three-point palm normal, so the sign of the
hand frame never flips when the wrist is added.

The forward map is `X(s, t) = P + s a + t b` for three points, or
`X(s, t) = P + s u + t v` for the four-point plane. The inverse map solves the
2x2 Gram system (three points) or reads the orthonormal coordinates (four
points). Two points leave a one-parameter family of planes; three points are
unique unless collinear; four points are a least-squares-style fit.
"""

from __future__ import annotations

import math

import numpy as np

EPS = 1e-12


def _unit(v):
    v = np.asarray(v, dtype=float)
    n = float(np.linalg.norm(v))
    return v / n if n > EPS else np.zeros(3)


def _clamp(x, lo=-1.0, hi=1.0):
    return lo if x < lo else hi if x > hi else x


def signed_angle(a, b, axis):
    """Signed angle from `a` to `b` about `axis`, both projected onto its plane."""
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


def normal_from_four(wrist, hand, tip, thumb):
    """Area-weighted normal of Wrist -> Hand -> Tip -> Thumb (Newell fan).

    The fan is taken from the wrist, so the two triangles are W-H-Tip and
    W-Tip-Thumb. The W terms cancel and the result is the sum of their area
    vectors.
    """
    w = np.asarray(wrist, float)
    h = np.asarray(hand, float)
    a = np.asarray(tip, float)
    b = np.asarray(thumb, float)
    return np.cross(h - w, a - w) + np.cross(a - w, b - w)


class HandPlane:
    """One computed plane and its orthonormal in-plane frame."""

    def __init__(self, P, A, B, normal=None, wrist=None):
        self.P = np.asarray(P, dtype=float)
        self.A = np.asarray(A, dtype=float)
        self.B = np.asarray(B, dtype=float)
        self.a = self.A - self.P
        self.b = self.B - self.P
        self.cross = np.cross(self.a, self.b)
        self.area = float(np.linalg.norm(self.cross))
        self.wrist = None if wrist is None else np.asarray(wrist, float)
        self.orthonormal = normal is not None

        if normal is None:
            # Exact three-point plane.
            self.hand_len = float(np.linalg.norm(self.a))
            self.u = _unit(self.a)
            self.across_vec = self.b - self.u * float(np.dot(self.b, self.u))
            self.across = float(np.linalg.norm(self.across_vec))
            self.v = _unit(self.across_vec)
            self.n = np.cross(self.u, self.v)
        else:
            # Four-point plane: the normal is supplied; the hand axis is the
            # tip direction projected into that plane.
            n = _unit(normal)
            hand_in_plane = self.a - n * float(np.dot(self.a, n))
            self.hand_len = float(np.linalg.norm(hand_in_plane))
            self.u = _unit(hand_in_plane)
            self.v = np.cross(n, self.u)
            self.n = n
            self.across_vec = self.b - self.u * float(np.dot(self.b, self.u))
            self.across = float(np.linalg.norm(self.across_vec))

        self.fan_length = 0.0
        self.bone_length = (float(np.linalg.norm(self.wrist - self.P))
                            if self.wrist is not None else 0.0)
        self.wrist_residual = (float(np.dot(self.n, self.wrist - self.P))
                               if self.wrist is not None else 0.0)
        # Hand-shape values, both scale-free: the fingertip extension and the
        # largest out-of-plane residual of the tip and thumb.
        if self.wrist is not None:
            self.scale = max(float(np.linalg.norm(self.wrist - self.P)), 0.05)
        else:
            self.scale = max(float(np.linalg.norm(self.a)),
                             float(np.linalg.norm(self.b)), 0.05)
        self.extension_ratio = float(np.linalg.norm(self.a)) / self.scale
        self.span_ratio = float(np.linalg.norm(self.A - self.B)) / self.scale
        # Flatness is about the hand points, not the wrist: a wrist centre can
        # sit off the palm plane without the palm being curled. The wrist is
        # still part of the plane fit; its offset is `wrist_residual`.
        residuals = [abs(float(np.dot(self.n, self.a))),
                     abs(float(np.dot(self.n, self.b)))]
        self.flat_ratio = max(residuals) / self.scale
        self.open = self.extension_ratio >= 0.60
        self.flat = self.flat_ratio <= 0.25
        # Gram matrix of the two in-plane directions (three-point basis).
        self.gram = np.array([[float(np.dot(self.a, self.a)),
                              float(np.dot(self.a, self.b))],
                             [float(np.dot(self.a, self.b)),
                              float(np.dot(self.b, self.b))]])
        self.det = float(np.linalg.det(self.gram))

    @property
    def valid(self):
        return self.hand_len > 1e-6 and self.across > 1e-6

    def coordinates(self, X):
        """Inverse parametric map: X -> (s, t)."""
        X = np.asarray(X, float)
        if self.orthonormal:
            return self.coordinates_uv(X)
        if abs(self.det) < 1e-18:
            return None
        rhs = np.array([float(np.dot(self.a, X - self.P)),
                        float(np.dot(self.b, X - self.P))])
        return tuple(float(x) for x in np.linalg.solve(self.gram, rhs))

    def point(self, s, t):
        if self.orthonormal:
            return self.P + s * self.u + t * self.v
        return self.P + s * self.a + t * self.b

    def coordinates_uv(self, X):
        """Coordinates on the orthonormal `(u, v)` axes: X ~= P + s u + t v."""
        d = np.asarray(X, float) - self.P
        return float(np.dot(d, self.u)), float(np.dot(d, self.v))


def plane_from_three(P, A, B):
    """The unique plane through P, A, B; None when the three points are collinear."""
    plane = HandPlane(P, A, B)
    return plane if plane.valid else None


def fit_plane_from_four(wrist, hand, tip, thumb):
    """The area-weighted plane through Wrist, Hand, HandTip and HandThumb.

    The normal is the Newell fan normal, oriented to agree with the three-point
    palm normal `(tip - hand) x (thumb - hand)`. Returns None when the fan
    collapses or the in-plane hand axis is unusable. This does not apply the
    expanded/flat hand-shape gate; `plane_from_four` does.
    """
    raw = normal_from_four(wrist, hand, tip, thumb)
    if float(np.linalg.norm(raw)) < 1e-9:
        return None
    n = _unit(raw)
    palm_three = np.cross(np.asarray(tip, float) - np.asarray(hand, float),
                          np.asarray(thumb, float) - np.asarray(hand, float))
    if float(np.dot(n, palm_three)) < 0.0:
        n = -n
    plane = HandPlane(hand, tip, thumb, normal=n, wrist=wrist)
    plane.fan_length = float(np.linalg.norm(raw))
    return plane if plane.valid else None


def plane_from_four(wrist, hand, tip, thumb, open_ratio=0.60, flat_ratio=0.25):
    """The shippable four-point hand plane: geometry plus the shape gate.

    Returns None when the fan collapses, the projected hand axis or thumb
    across is unusable, the tip-thumb span is below `open_ratio` of the longer
    hand segment, or the largest out-of-plane residual is above `flat_ratio`
    of that segment. That is the condition that leaves the wrist angles
    undefined and lets the existing channel hold / auto-neutral path park the
    part.
    """
    plane = fit_plane_from_four(wrist, hand, tip, thumb)
    if plane is None:
        return None
    plane.open = plane.extension_ratio >= open_ratio
    plane.flat = plane.flat_ratio <= flat_ratio
    # Match the shipped model/C# gates exactly: the 15 mm palm gate, the 1 mm
    # projected hand axis and the 1e-6 m2 Newell fan. The geometry-only
    # `fit_plane_from_four` stays looser for diagnostics.
    return plane if (plane.open and plane.flat
                     and plane.bone_length >= 0.02
                     and plane.across >= 0.015
                     and plane.hand_len >= 0.001
                     and plane.fan_length >= 1e-6) else None


def plane_family_from_two(P, A, phi_deg):
    """One member of the one-parameter family of planes through the line P->A.

    `phi` rotates the normal about that line. Every member contains P and A;
    none is preferred by the two points alone.
    """
    P = np.asarray(P, float)
    A = np.asarray(A, float)
    a = A - P
    u = _unit(a)
    # A deterministic seed perpendicular to u: the world axis least aligned with u.
    axes = np.eye(3)
    seed = axes[int(np.argmin(np.abs(axes @ u)))]
    n0 = _unit(seed - u * float(np.dot(seed, u)))
    phi = math.radians(phi_deg)
    n = math.cos(phi) * n0 + math.sin(phi) * np.cross(u, n0)
    v = np.cross(n, u)
    return {"P": P, "A": A, "u": u, "v": v, "n": n, "phi": phi_deg}


def coordinates_from_two(P, X, a, b):
    """Inverse coordinates for a known plane: the 2-point case (P, X)."""
    P = np.asarray(P, float)
    X = np.asarray(X, float)
    a = np.asarray(a, float)
    b = np.asarray(b, float)
    gram = np.array([[float(np.dot(a, a)), float(np.dot(a, b))],
                     [float(np.dot(a, b)), float(np.dot(b, b))]])
    det = float(np.linalg.det(gram))
    if abs(det) < 1e-18:
        return None
    rhs = np.array([float(np.dot(a, X - P)), float(np.dot(b, X - P))])
    return tuple(float(x) for x in np.linalg.solve(gram, rhs))


def wrist_from_plane(hinge, fore, plane):
    """Elbow roll, wrist pitch and wrist yaw from the hand plane."""
    if plane is None or not plane.valid:
        return None
    h = _unit(hinge)
    f = _unit(fore)
    n = plane.n
    u = plane.u
    # Plane twist about the forearm: the same signed angle the elbow module uses.
    er = signed_angle(np.cross(f, h), n, f)
    # Forearm tilt out of the plane.
    sin_wp = float(np.dot(f, n))
    wp = math.degrees(math.asin(_clamp(sin_wp)))
    # Forearm shadow in the plane, and its in-plane angle to the hand axis.
    q = f - n * sin_wp
    wy = signed_angle(q, u, n)
    return {"er": er, "wp": wp, "wy": wy, "sin_wp": sin_wp,
            "shadow": q, "normal": n, "hand_axis": u, "thumb_axis": plane.v}


def wrist_from_points(hinge, fore, P, A, B):
    """Convenience wrapper: build the exact three-point plane and solve."""
    return wrist_from_plane(hinge, fore, plane_from_three(P, A, B))


def wrist_from_four_points(hinge, fore, wrist, hand, tip, thumb,
                           open_ratio=0.60, flat_ratio=0.25):
    """Convenience wrapper: build the gated four-point plane and solve."""
    return wrist_from_plane(hinge, fore,
                            plane_from_four(wrist, hand, tip, thumb,
                                            open_ratio, flat_ratio))
