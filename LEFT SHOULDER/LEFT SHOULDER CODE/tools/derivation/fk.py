"""Forward kinematics: seven joints, unit links, physical gimbal order.

    ShoulderPitch -> ShoulderYaw -> ShoulderRoll -> ElbowPitch
                  -> ElbowRoll -> WristPitch -> WristYaw

Proximal to distal, which is also the servo order per part
(`AGENTS.md` section 9: L shoulder 3/4/5, L elbow 6/7, L wrist 8/9).

Composition
-----------
A real servo stack carries every distal axis on the link in front of it.  So
joint *k* turns about `R_{k-1} · k̂`, where `R_{k-1}` is everything proximal.
That is implemented here by left-multiplying as the chain grows, which is how
the hardware behaves, and it is *not* a copy of the solver's matrix products.

Two ways to build the same arm
------------------------------
The chain is written twice, on purpose:

* `fk_arm` runs all seven joints through **one** `Chain`.
* `fk_arm_split` runs them as **three** sub-chains joined at the two frames a
  real mechanism hands over: the elbow entry frame (after the shoulder roll,
  before the bend) and the wrist entry frame (after the elbow roll).

They must agree, and `verify.py` part F makes that a test.  The splits are also
the cheap way to check an IK block: a joint can only be informed by the angles
proximal to it, so the shoulder block is swept over `(p, y, r, ep)` with no
wrist dimensions to multiply through, and the wrist block over `(er, wp, wy)`
alone.  Splitting turns one 7-dimensional sweep into a 4- and a 3-dimensional
one, which is why the split runs are orders of magnitude faster at the same
coverage per channel.

Neutral frame
-------------
Right-handed, with the axes named the way the parts are:

    x̂ = r   toward the subject's right shoulder   (lateral)
    ŷ = f   out of the chest                      (forward)
    ẑ = u   up                                    (vertical)

At zero the upper arm points along ŷ, the elbow plane along x̂, and the palm
faces the body (thumb forward, so the hand frame's x is x̂ too).

Link lengths
------------
All one. The solver normalises every segment before it reads a direction, so a
unit arm is exactly the model the inverse sees; lengths would only add a scale
factor that cancels.
"""

from __future__ import annotations

import numpy as np

# Neutral-frame axes as columns, so AX[:, 0] is x̂ and so on.
AX = np.eye(3)

SIDES = ("left", "right")

#: The seven angles, in chain order. Used by the sweeps and the verifier.
KEYS = ("p", "y", "r", "ep", "er", "wp", "wy")

THUMB_OFFSET = 0.50      # along the hand frame's x, i.e. the thumb side
TIP_OFFSET = 0.80        # along the hand frame's z, i.e. the fingertip side


#: +1 right, -1 left. Yaw is positive *outward* on both arms, so the vertical
#: rotation is `-sigma * yaw`.
def side_sign(side: str) -> float:
    return 1.0 if side == "right" else -1.0


def rodrigues(axis, degrees: float) -> np.ndarray:
    """Right-hand rotation about `axis` by `degrees`."""
    k = np.asarray(axis, dtype=float)
    n = float(np.linalg.norm(k))
    if n < 1e-12:
        return np.eye(3)
    k = k / n
    a = np.radians(degrees)
    c, s = np.cos(a), np.sin(a)
    kx = np.array([[0.0, -k[2], k[1]],
                   [k[2], 0.0, -k[0]],
                   [-k[1], k[0], 0.0]])
    return np.eye(3) * c + s * kx + (1.0 - c) * np.outer(k, k)


class Chain:
    """A serial chain whose axes are carried by the links proximal to them."""

    def __init__(self, frame):
        self.R = np.array(frame, dtype=float)

    def joint(self, local_axis, degrees: float) -> None:
        """Rotate about the axis as it stands after every earlier joint."""
        self.R = rodrigues(self.R @ local_axis, degrees) @ self.R

    def direction(self, local_axis) -> np.ndarray:
        """A neutral-frame direction, carried into the world."""
        return self.R @ local_axis


# ===========================================================================
# 2. Shoulder block:  ShoulderPitch -> ShoulderYaw -> ShoulderRoll -> ElbowPitch
# ===========================================================================

def shoulder_chain(side: str, angles: dict, frame):
    """Joints 1-4 through one chain. Returns the chain and its frames.

    `frame` is the torso basis, so every direction below comes back in world
    coordinates.  Starting the chain from it is the whole point: the angles are
    torso-relative, so an FK that ignores the torso can only be checked against
    an IK that ignores it too.
    """
    sigma = side_sign(side)
    ch = Chain(frame)

    ch.joint(AX[:, 0], angles["p"])              # 1 pitch, about the lateral axis
    ch.joint(AX[:, 2], -sigma * angles["y"])     # 2 yaw, about the vertical
    upper = ch.direction(AX[:, 1])               # upper arm: forward at zero
    hinge_zero = ch.direction(AX[:, 0])          # elbow plane before roll

    # Roll is innermost, so its axis *is* the upper arm. That is why roll can
    # turn the elbow plane without moving the arm.
    ch.joint(AX[:, 1], angles["r"])              # 3 roll, about the upper arm
    hinge = ch.direction(AX[:, 0])               # elbow plane after roll

    ch.joint(AX[:, 0], angles["ep"])             # 4 elbow, about the hinge
    fore = ch.direction(AX[:, 1])                # forearm direction

    return ch, {"upper": upper, "hinge": hinge, "hinge_zero": hinge_zero,
                "fore": fore}


def shoulder_fk(frame, side: str, angles: dict) -> dict:
    """The shoulder block on its own, plus the frame it hands to the elbow.

    `entry` is the frame as it stands between the shoulder roll and the elbow
    bend: x on the hinge, z on the upper arm.  That is the handover point a real
    mechanism has, and it is what lets the elbow block start without knowing
    anything about pitch, yaw or roll.
    """
    _, sh = shoulder_chain(side, angles, np.asarray(frame, dtype=float))
    hinge, upper = sh["hinge"], sh["upper"]
    return {
        "upper": upper,
        "hinge": hinge,
        "hinge_zero": sh["hinge_zero"],
        "fore": sh["fore"],
        # x on the hinge, y closing the frame, z on the upper arm
        "entry": np.column_stack([hinge, np.cross(upper, hinge), upper]),
    }


# ===========================================================================
# 3. Elbow block:   ElbowPitch -> ElbowRoll -> (WristPitch -> WristYaw)
# ===========================================================================

def elbow_fk(entry, angles: dict) -> dict:
    """The distal chain from the shoulder handover frame.

    `entry` is `shoulder_fk(...)["entry"]`, so the elbow bend is the first joint
    this block applies - exactly where the mechanism's second part starts.

    Note the frame convention, because this is where the two forms differ on
    paper.  `entry` puts the limb on **z** (x on the hinge, z on the upper arm),
    which is the convention `pre` and the hand frame use.  The whole chain's own
    rotation matrix carries the limb on **y**, so a direction read off the wrong
    column is the one mistake this split can make - and part F is what catches
    it.
    """
    ch = Chain(entry)
    ch.joint(AX[:, 0], angles["ep"])             # 4 elbow, about the hinge
    pre = ch.R.copy()                            # forearm frame before its roll
    fore = ch.direction(AX[:, 2])                # the limb rides on z here
    ch.joint(AX[:, 2], angles["er"])             # 5 elbow roll, about the forearm
    return {"pre": pre, "fore": fore, "after_er": ch.R.copy()}


# ===========================================================================
# 4. Wrist block:   WristPitch -> WristYaw
# ===========================================================================

def wrist_fk(after_er, angles: dict) -> np.ndarray:
    """The last two joints, from the frame the elbow roll leaves behind."""
    ch = Chain(after_er)
    ch.joint(AX[:, 0], angles["wp"])             # 6 wrist pitch, carried lateral
    ch.joint(AX[:, 1], angles["wy"])             # 7 wrist yaw, carried forward
    return ch.R


# ===========================================================================
# 1. Whole chain, and the split form that must equal it
# ===========================================================================

def wrist_chain(hinge, fore, angles: dict):
    """Joints 5-7 of the whole chain. Returns the hand frame and the pre frame."""
    pre = np.column_stack([hinge, np.cross(fore, hinge), fore])
    ch = Chain(pre)
    ch.joint(AX[:, 2], angles["er"])             # 5 elbow roll, about the forearm
    ch.joint(AX[:, 0], angles["wp"])             # 6 wrist pitch, carried lateral
    ch.joint(AX[:, 1], angles["wy"])             # 7 wrist yaw, carried forward
    return ch.R, pre


def points(shoulder, upper, fore, post) -> dict:
    """Place the six measured points from the two link directions and the hand."""
    shoulder = np.asarray(shoulder, dtype=float)
    hand_dir = post[:, 2]
    elbow = shoulder + upper
    wrist = elbow + fore
    hand = wrist + hand_dir
    return {
        "shoulder": shoulder,
        "elbow": elbow,
        "wrist": wrist,
        "hand": hand,
        "hand_tip": hand + TIP_OFFSET * hand_dir,
        "thumb": hand + THUMB_OFFSET * post[:, 0],
        "upper": upper,
        "fore": fore,
        "hand_dir": hand_dir,
        "post": post,
    }


def fk_arm(frame, shoulder, angles: dict, side: str) -> dict:
    """All seven joints through one chain. Links are unit length."""
    _, sh = shoulder_chain(side, angles, np.asarray(frame, dtype=float))
    post, pre = wrist_chain(sh["hinge"], sh["fore"], angles)
    out = points(shoulder, sh["upper"], sh["fore"], post)
    out.update({"hinge": sh["hinge"], "hinge_zero": sh["hinge_zero"],
                "pre": pre})
    return out


def fk_arm_split(frame, shoulder, angles: dict, side: str) -> dict:
    """The same arm as three sub-chains, joined at the two handover frames.

    Shoulder pitch -> yaw -> roll -> elbow pitch, then elbow pitch -> elbow roll
    -> wrist pitch -> wrist yaw, then wrist pitch -> wrist yaw.  The joints that
    appear twice are the ones the parts share, and each block recomputes them
    from its own entry frame rather than receiving a matrix.
    """
    sh = shoulder_fk(frame, side, angles)
    el = elbow_fk(sh["entry"], angles)
    post = wrist_fk(el["after_er"], angles)
    out = points(shoulder, sh["upper"], el["fore"], post)
    out.update({"hinge": sh["hinge"], "hinge_zero": sh["hinge_zero"],
                "pre": el["pre"], "entry": sh["entry"]})
    return out
