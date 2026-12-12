import numpy as np
import ik_calc as m

SWAP = {"shoulder_l": "shoulder_r", "elbow_l": "elbow_r", "wrist_l": "wrist_r",
        "hand_l": "hand_r", "hand_tip_l": "hand_tip_r", "thumb_l": "thumb_r",
        "shoulder_r": "shoulder_l", "elbow_r": "elbow_l", "wrist_r": "wrist_l",
        "hand_r": "hand_l", "hand_tip_r": "hand_tip_l", "thumb_r": "thumb_l"}

def mirror(p):
    q = {}
    for k, v in p.items():
        if isinstance(v, np.ndarray):
            q[SWAP.get(k, k)] = v * np.array([-1.0, 1.0, 1.0])
        else:
            q[k] = v
    return q

cases = [
    {"p": -20.0, "y": 30.0, "r": 25.0, "ep": 60.0, "er": 15.0, "wp": 10.0, "wy": -12.0},
    {"p": 0.0, "y": 85.0, "r": 90.0, "ep": 20.0, "er": 0.0, "wp": 0.0, "wy": 0.0},
    {"p": 40.0, "y": 60.0, "r": -70.0, "ep": 100.0, "er": -40.0, "wp": 25.0, "wy": 30.0},
]
for want in cases:
    pose = m.build_case(want, "left")
    a = m.solve(pose, "left")
    b = m.solve(mirror(pose), "right")
    print("want", {k: round(v, 1) for k, v in want.items()})
    for k in ("p", "y", "r", "ep", "er", "wp", "wy"):
        print(f"  {k:3} left {a[k]:9.3f}   right {b[k]:9.3f}   diff {a[k]-b[k]:9.3f}")
