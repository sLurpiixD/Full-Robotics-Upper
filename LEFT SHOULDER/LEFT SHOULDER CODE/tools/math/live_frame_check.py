"""Compare live C# solver frames with the Python oracle.

Each sample is a frame captured from the debugger: the smoothed joints that went
into `IkSolver.Solve` and the `result.DisplayAngles` it produced. DisplayAngles is
already un-mirrored (Neutral removed, Invert applied) and wrapped, so it is the
physical joint angle and can be compared with `solve()` directly.

The C# blends a low-confidence roll toward the angle the channel already held, so
each sample is re-solved with the same history: the previous frame's values.
"""
import numpy as np
import ik_calc as m

SAMPLES = {
    # placeholder pose g: arms raised, elbows above the shoulders
    "pose g": {
        "joints": {
            "spine_shoulder": [0.104, -0.073, 1.852],
            "spine_mid": [0.097, -0.269, 1.8],
            "shoulder_l": [-0.025, 0.02, 1.849],
            "shoulder_r": [0.228, 0.02, 1.872],
            "elbow_l": [-0.108, 0.245, 1.817],
            "elbow_r": [0.286, 0.28, 1.856],
            "wrist_l": [-0.113, 0.515, 1.778],
            "wrist_r": [0.301, 0.5009999, 1.846],
            "hand_l": [-0.11, 0.564, 1.787],
            "hand_r": [0.3, 0.554, 1.844],
            "thumb_l": [-0.061, 0.503, 1.766],
            "thumb_r": [0.234, 0.5369999, 1.847],
        },
        # result.DisplayAngles, channels 3..16
        "display": [68.7104, 23.78849, 94.60142, 19.01326, -79.78487, 19.12769,
                    1.008792, 70.91815, 9.06507, -79.52227, 8.722179, -94.08428,
                    -0.2525904, 4.971247],
    },
    # placeholder pose c: arms forward and out, the launch pose
    "pose c": {
        "joints": {
            "spine_shoulder": [0.09, -0.023, 1.643],
            "spine_mid": [0.093, -0.241, 1.68],
            "shoulder_l": [-0.075, 0.026, 1.63],
            "shoulder_r": [0.257, 0.03, 1.659],
            "elbow_l": [-0.207, -0.004, 1.459],
            "elbow_r": [0.425, -0.01, 1.45],
            "wrist_l": [-0.281, 0.014, 1.246],
            "wrist_r": [0.515, 0.012, 1.254],
            "hand_l": [-0.312, 0.021, 1.131],
            "hand_r": [0.543, 0.029, 1.155],
            "thumb_l": [-0.275, 0.047, 1.096],
            "thumb_r": [0.63, 0.029, 1.147],
        },
        "display": [0.2938461, 42.28396, 51.52214, 22.27976, -84.92145, -3.008875,
                    2.982569, -1.703804, 33.23561, -37.45509, 20.08054, 49.68017,
                    2.888887, -9.037667],
    },
}

KEYS = ["p", "y", "r", "ep", "er", "wp", "wy"]


def build(joints):
    """Pose dict for the oracle; the wrist, hand and tip build the palm plane."""
    pose = {k: np.array(v, dtype=float) for k, v in joints.items()}
    for side in ("l", "r"):
        hand = pose[f"hand_{side}"]
        pose[f"hand_tip_{side}"] = hand + m.norm(hand - pose[f"wrist_{side}"]) * 0.07
    return pose


def main():
    worst = 0.0
    for name, sample in SAMPLES.items():
        pose = build(sample["joints"])
        print(f"\n{name}")
        print(f"  {'side':<6} {'joint':<4} {'C#':>9} {'oracle':>9} {'diff':>9}  hold")
        for side in ("left", "right"):
            # the previous frame held the same value: pose is static, so reusing the
            # solved angle is exactly the history the C# saw
            previous = {k: v for k, v in
                        zip(KEYS, [sample["display"][KEYS.index(k) + (0 if side == "left" else 7)]
                                   for k in KEYS])}
            got = m.solve(pose, side, previous=previous)
            for i, key in enumerate(KEYS):
                channel = (0 if side == "left" else 7) + i
                shown = sample["display"][channel]
                want = got[key]
                diff = m.wrap180(shown - want)
                hold = ""
                if key == "p" and not got["pitch_observable"]:
                    hold = "pitch"
                elif key == "r" and got["roll_weight"] < 0.999:
                    hold = "roll"
                elif key in ("er", "wp", "wy") and not got["wrist_ok"]:
                    hold = "wrist"
                if not hold:
                    worst = max(worst, abs(diff))
                print(f"  {side:<6} {key:<4} {shown:9.3f} {want:9.3f} {diff:9.3f}  {hold}")
    print(f"\nworst agreeing channel: {worst:.2e} degrees")


if __name__ == "__main__":
    main()
