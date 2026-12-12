"""The six reference captures, transcribed exactly, against the solver model.

Sources: bin/Demos/test/screenshots/Zero or Start Reference or Min Deg Roll
{Shoulder,Elbow}. The panel prints joint positions in metres (camera space) and
the IK angles; if `current` matches `printed` for every row, the transcription and
the model agree and the poses are safe to bake into the placeholder.
"""
import numpy as np
import ik_calc as m

POSES = {
    "sh1": {
        "spine_shoulder": [0.152, 0.180, 1.436], "spine_mid": [0.152, -0.054, 1.415],
        "neck": [0.152, 0.255, 1.440], "head": [0.156, 0.417, 1.463],
        "shoulder_l": [-0.019, 0.129, 1.402], "shoulder_r": [0.346, 0.125, 1.410],
        "elbow_l": [-0.145, -0.012, 1.278], "elbow_r": [0.478, -0.027, 1.358],
        "wrist_l": [0.094, -0.091, 1.205], "wrist_r": [0.258, -0.094, 1.227],
        "hand_l": [0.151, -0.099, 1.209], "hand_r": [0.200, -0.106, 1.214],
        "hand_tip_l": [0.226, -0.111, 1.207], "thumb_l": [0.157, -0.139, 1.208],
        "hand_tip_r": [0.139, -0.108, 1.195], "thumb_r": [0.205, -0.141, 1.208],
        "printed": {"l": {"p": -55, "y": 34, "r": 88, "ep": 100, "er": 54},
                    "r": {"p": -75, "y": 39, "r": -68, "ep": 103, "er": 107}},
    },
    "sh2": {
        "spine_shoulder": [0.161, 0.189, 1.433], "spine_mid": [0.158, -0.037, 1.415],
        "neck": [0.162, 0.262, 1.436], "head": [0.167, 0.425, 1.451],
        "shoulder_l": [-0.037, 0.160, 1.450], "shoulder_r": [0.368, 0.154, 1.456],
        "elbow_l": [-0.239, 0.195, 1.474], "elbow_r": [0.559, 0.169, 1.523],
        "wrist_l": [-0.293, 0.205, 1.243], "wrist_r": [0.642, 0.206, 1.333],
        "hand_l": [-0.303, 0.204, 1.155], "hand_r": [0.659, 0.215, 1.253],
        "hand_tip_l": [-0.321, 0.214, 1.066], "thumb_l": [-0.244, 0.195, 1.134],
        "hand_tip_r": [0.682, 0.219, 1.153], "thumb_r": [0.596, 0.208, 1.208],
        "printed": {"l": {"p": 126, "y": 78, "r": -140, "ep": 83, "er": -91},
                    "r": {"p": 160, "y": 71, "r": 115, "ep": 85, "er": -94}},
    },
    "sh3": {
        "spine_shoulder": [0.155, 0.172, 1.460], "spine_mid": [0.149, -0.067, 1.427],
        "neck": [0.156, 0.249, 1.468], "head": [0.156, 0.408, 1.508],
        "shoulder_l": [-0.007, 0.152, 1.403], "shoulder_r": [0.323, 0.096, 1.407],
        "elbow_l": [-0.046, 0.058, 1.210], "elbow_r": [0.454, 0.093, 1.235],
        "wrist_l": [0.150, 0.096, 1.202], "wrist_r": [0.254, 0.132, 1.177],
        "hand_l": [0.197, 0.101, 1.181], "hand_r": [0.180, 0.123, 1.173],
        "hand_tip_l": [0.279, 0.112, 1.180], "thumb_l": [0.174, 0.060, 1.203],
        "hand_tip_r": [0.100, 0.122, 1.153], "thumb_r": [0.155, 0.127, 1.131],
        "printed": {"l": {"p": -34, "y": 11, "r": 63, "ep": 95, "er": -15},
                    "r": {"p": -8, "y": 35, "r": -80, "ep": 111, "er": 85}},
    },
    "el1": {
        "spine_shoulder": [0.147, 0.179, 1.522], "spine_mid": [0.145, -0.052, 1.488],
        "neck": [0.148, 0.254, 1.530], "head": [0.165, 0.436, 1.570],
        "shoulder_l": [-0.005, 0.101, 1.498], "shoulder_r": [0.294, 0.088, 1.473],
        "elbow_l": [-0.102, 0.169, 1.315], "elbow_r": [0.325, 0.155, 1.268],
        "wrist_l": [0.001, 0.171, 1.050], "wrist_r": [0.214, 0.169, 1.007],
        "hand_l": [0.019, 0.183, 0.951], "hand_r": [0.259, 0.170, 0.957],
        "hand_tip_l": [0.126, 0.177, 0.928], "thumb_l": [0.009, 0.143, 0.932],
        "hand_tip_r": [0.189, 0.183, 0.918], "thumb_r": [0.219, 0.203, 0.934],
        "printed": {"l": {"p": 11, "y": 22, "r": 112, "ep": 52, "er": -6},
                    "r": {"p": 10, "y": 12, "r": -116, "ep": 34, "er": -46}},
    },
    "el2": {
        "spine_shoulder": [0.148, 0.179, 1.523], "spine_mid": [0.145, -0.051, 1.487],
        "neck": [0.148, 0.254, 1.531], "head": [0.166, 0.433, 1.572],
        "shoulder_l": [-0.006, 0.100, 1.498], "shoulder_r": [0.294, 0.090, 1.475],
        "elbow_l": [-0.104, 0.168, 1.316], "elbow_r": [0.306, 0.170, 1.273],
        "wrist_l": [-0.003, 0.172, 1.050], "wrist_r": [0.206, 0.174, 1.008],
        "hand_l": [0.013, 0.183, 0.954], "hand_r": [0.253, 0.172, 0.958],
        "hand_tip_l": [0.122, 0.162, 0.927], "thumb_l": [0.018, 0.157, 0.929],
        "hand_tip_r": [0.185, 0.181, 0.923], "thumb_r": [0.240, 0.147, 0.934],
        "printed": {"l": {"p": 11, "y": 23, "r": 112, "ep": 51, "er": -24},
                    "r": {"p": 13, "y": 7, "r": -131, "ep": 31, "er": -68}},
    },
    "el3": {
        "spine_shoulder": [0.151, 0.164, 1.530], "spine_mid": [0.148, -0.070, 1.497],
        "neck": [0.152, 0.239, 1.537], "head": [0.162, 0.401, 1.558],
        "shoulder_l": [-0.028, 0.115, 1.457], "shoulder_r": [0.330, 0.105, 1.450],
        "elbow_l": [-0.085, -0.071, 1.343], "elbow_r": [0.365, -0.073, 1.335],
        "wrist_l": [-0.058, -0.252, 1.241], "wrist_r": [0.336, -0.247, 1.221],
        "hand_l": [-0.037, -0.312, 1.210], "hand_r": [0.305, -0.304, 1.181],
        "hand_tip_l": [0.033, -0.368, 1.182], "thumb_l": [-0.081, -0.340, 1.260],
        "hand_tip_r": [0.250, -0.340, 1.148], "thumb_r": [0.262, -0.325, 1.200],
        "printed": {"l": {"p": -66, "y": 13, "r": 96, "ep": 22, "er": 31},
                    "r": {"p": -65, "y": 11, "r": -88, "ep": 17, "er": -128}},
    },
}


def arrays(spec):
    return {k: np.array(v, dtype=float) for k, v in spec.items() if isinstance(v, list)}


def main():
    print(f"{'pose':<5}{'side':<6}{'p':>16}{'y':>12}{'r':>14}{'ep':>12}{'er':>14}")
    worst = 0.0
    for name, spec in POSES.items():
        pose = arrays(spec)
        for side, tag in (("left", "l"), ("right", "r")):
            got = m.solve(pose, side)
            want = spec["printed"][tag]
            cells = []
            for key in ("p", "y", "r", "ep", "er"):
                d = m.wrap180(got[key] - want[key])
                worst = max(worst, abs(d))
                cells.append(f"{want[key]:5.0f}->{got[key]:6.1f}")
            print(f"{name:<5}{side:<6}" + "".join(f"{c:>16}" for c in cells))
    print(f"\nworst |printed - model| = {worst:.1f} deg")


if __name__ == "__main__":
    main()
