"""Ideal shoulder-roll poses: built by forward kinematics from chosen angles.

The captured poses in the placeholder are human, so their true roll is whatever
the subject's shoulder happened to be doing. These are the opposite: a canonical
torso with the arm placed at a chosen pitch/yaw and a *chosen* roll, reconstructed
by the same forward model the solver inverts. Solving them must return exactly the
angles they were built from, so any deviation is maths, not sensor noise.

They also label the orientation the way the reference captures do:

    cross[1] = shoulderLine x (shoulder -> elbow)
    cross[2] = torsoDown    x (shoulder -> elbow)

Both are perpendicular to the upper arm, so together they span the plane the roll
is measured in. With a canonical torso (shoulder line = +X, torso down = -Y):

    cross[1] = (0, -nz,  ny)      sign follows the arm's vertical placement
    cross[2] = (-nz, 0,  nx)      sign follows the arm's lateral placement

Run: uv run --project . ideal_poses.py
"""
import numpy as np
import ik_calc as m

# Canonical body: upright, symmetric, 0.36 m between the shoulders.
BASE = {
    "spine_shoulder": np.array([0.0, 0.0, 0.0]),
    "spine_mid": np.array([0.0, -0.20, 0.0]),
    "shoulder_l": np.array([-0.18, 0.0, 0.0]),
    "shoulder_r": np.array([0.18, 0.0, 0.0]),
    "neck": np.array([0.0, 0.07, 0.0]),
    "head": np.array([0.0, 0.21, 0.0]),
}

LENGTHS = (0.28, 0.26, 0.09)

# The six orientation families. Roll is 0 in all of them, which is the value the
# solver should return once the reference is right.
POSES = {
    "j": ("up + out", 45.0, 45.0),
    "k": ("up + in", 45.0, -45.0),
    "l": ("down + out", -45.0, 45.0),
    "m": ("down + in", -45.0, -45.0),
    "n": ("level out", 0.0, 70.0),
    "o": ("level forward", 0.0, 0.0),
    "p": ("up + back", 135.0, 45.0),
    "q": ("down + back", -135.0, 45.0),
}

CHAIN = {"p": None, "y": None, "r": 0.0, "ep": 45.0, "er": 0.0, "wp": 0.0, "wy": 0.0}


def build(pitch, yaw):
    """Both arms, the same angles, reconstructed from the canonical torso."""
    lat, fwd, up, down = m.torso_axes(BASE)
    pose = dict(BASE)
    for side in ("left", "right"):
        angles = dict(CHAIN, p=pitch, y=yaw)
        ax = m.forward_axes(angles, lat, fwd, up, side)
        shoulder = BASE[f"shoulder_{side[0]}"]
        elbow = shoulder + ax["n"] * LENGTHS[0]
        wrist = elbow + ax["f"] * LENGTHS[1]
        hand = wrist + ax["post"][:, 2] * LENGTHS[2]
        pose[f"elbow_{side[0]}"] = elbow
        pose[f"wrist_{side[0]}"] = wrist
        pose[f"hand_{side[0]}"] = hand
        pose[f"hand_tip_{side[0]}"] = hand + ax["post"][:, 2] * 0.07
        pose[f"thumb_{side[0]}"] = hand + ax["post"][:, 0] * 0.05
    return pose


def crosses(pose, side):
    """The two reference cross products, in world axes."""
    s = pose[f"shoulder_{side[0]}"]
    e = pose[f"elbow_{side[0]}"]
    upper = e - s
    line = pose["shoulder_r"] - pose["shoulder_l"]
    down = pose["spine_mid"] - pose["spine_shoulder"]
    return np.cross(line, upper), np.cross(down, upper)


def sign_text(v):
    return ", ".join("+" if x > 1e-6 else ("-" if x < -1e-6 else "0") for x in v)


def main():
    print(f"{'pose':<5}{'family':<16}{'pitch':>7}{'yaw':>6}{'roll':>7}"
          f"{'cross1':>22}{'cross2':>22}{'solved roll':>13}")
    out = {}
    for name, (family, pitch, yaw) in POSES.items():
        pose = build(pitch, yaw)
        c1, c2 = crosses(pose, "left")
        got = m.solve(pose, "left")
        print(f"{name:<5}{family:<16}{pitch:>7.0f}{yaw:>6.0f}{0.0:>7.1f}"
              f"{sign_text(c1):>22}{sign_text(c2):>22}{got['r']:>13.2f}")
        out[name] = pose

    # Rebuild check: the solver must return the angles the pose was built from.
    worst = 0.0
    for name, (family, pitch, yaw) in POSES.items():
        for side in ("left", "right"):
            got = m.solve(out[name], side)
            worst = max(worst, abs(m.wrap180(got["p"] - pitch)),
                        abs(m.wrap180(got["y"] - yaw)), abs(m.wrap180(got["r"] - 0.0)))
    print(f"\nworst |built - solved| = {worst:.2e} deg")

    # C# literals, in the placeholder's joint order.
    order = ["spine_shoulder", "neck", "head",
             "shoulder_l", "elbow_l", "wrist_l", "hand_l",
             "shoulder_r", "elbow_r", "wrist_r", "hand_r",
             "spine_mid", "hand_tip_l", "thumb_l", "hand_tip_r", "thumb_r"]
    lines = []
    for name, pose in out.items():
        family = POSES[name][0]
        lines.append(f"            // {name} - ideal, {family}, roll 0")
        lines.append("            new Vector3[]")
        lines.append("            {")
        for i in range(0, 16, 4):
            cells = ", ".join(
                f"new Vector3({pose[k][0]:.3f}f, {pose[k][1]:.3f}f, {pose[k][2]:.3f}f)"
                for k in order[i:i + 4])
            lines.append("                " + cells + ",")
        lines.append("            },")
    snippet = "\n".join(lines)
    (m.HERE / "ideal_poses_cs.txt").write_text(snippet, encoding="utf-8")
    print(snippet)


if __name__ == "__main__":
    main()
