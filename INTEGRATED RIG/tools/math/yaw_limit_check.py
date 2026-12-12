import numpy as np, ik_calc as m
BASE = {"spine_shoulder": np.array([0.,0.,0.]), "spine_mid": np.array([0.,-0.20,0.]),
        "shoulder_l": np.array([-0.18,0.,0.]), "shoulder_r": np.array([0.18,0.,0.]),
        "neck": np.array([0.,0.07,0.]), "head": np.array([0.,0.21,0.])}
L = (0.28, 0.26, 0.09)
def build(pitch, yaw):
    lat, fwd, up, down = m.torso_axes(BASE); p = dict(BASE)
    for side in ("left","right"):
        ax = m.forward_axes({"p":pitch,"y":yaw,"r":0.,"ep":45.,"er":0.,"wp":0.,"wy":0.}, lat, fwd, up, side)
        s = BASE[f"shoulder_{side[0]}"]
        e = s + ax["n"]*L[0]; w = e + ax["f"]*L[1]; h = w + ax["post"][:,2]*L[2]
        p[f"elbow_{side[0]}"]=e; p[f"wrist_{side[0]}"]=w; p[f"hand_{side[0]}"]=h
        p[f"hand_tip_{side[0]}"]=h+ax["post"][:,2]*0.07
        p[f"thumb_{side[0]}"]=h+ax["post"][:,0]*0.05
    return p

def walk(pitch_in, yaws):
    prev = {"p": pitch_in, "y": 0.0, "r": 0.0, "ep": 0.0, "er": 0.0, "wp": 0.0, "wy": 0.0}
    rows = []
    for y in yaws:
        got = m.solve(build(pitch_in, float(y)), "left", previous=prev)
        rows.append((y, got["y"], got["p"]))
        prev = got
    return rows

for pitch_in in (30.0, 0.0):
    print(f"pitch held at {pitch_in:.0f} deg, sweeping yaw 60..96:")
    for y, yo, po in walk(pitch_in, [60, 75, 82, 86, 88, 90, 94]):
        print(f"   yaw in {y:>3} -> yaw {yo:6.2f}   pitch {po:7.2f}")
    print()
