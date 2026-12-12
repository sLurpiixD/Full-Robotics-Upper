import numpy as np, ik_calc as m

BASE = {"spine_shoulder": np.array([0.,0.,0.]), "spine_mid": np.array([0.,-0.20,0.]),
        "shoulder_l": np.array([-0.18,0.,0.]), "shoulder_r": np.array([0.18,0.,0.]),
        "neck": np.array([0.,0.07,0.]), "head": np.array([0.,0.21,0.])}
L = (0.28, 0.26, 0.09)

def build(pitch, yaw, roll, ep, er, wp, wy):
    lat, fwd, up, down = m.torso_axes(BASE); p = dict(BASE)
    for side in ("left","right"):
        ax = m.forward_axes({"p":pitch,"y":yaw,"r":roll,"ep":ep,"er":er,"wp":wp,"wy":wy},
                            lat, fwd, up, side)
        s = BASE[f"shoulder_{side[0]}"]
        e = s + ax["n"]*L[0]; w = e + ax["f"]*L[1]; h = w + ax["post"][:,2]*L[2]
        p[f"elbow_{side[0]}"]=e; p[f"wrist_{side[0]}"]=w; p[f"hand_{side[0]}"]=h
        p[f"hand_tip_{side[0]}"]=h+ax["post"][:,2]*0.07
        p[f"thumb_{side[0]}"]=h+ax["post"][:,0]*0.05
    return p

# Walk the wrist pitch through its limit feeding each frame the previous result,
# which is what the app does. The built elbow roll is 0 throughout.
print(f"{'ep':>4}{'wp in':>7}{'wp out':>8}{'er out':>9}{'wy out':>9}")
worst = 0.0
for ep in (30, 50, 90):
    prev = {"p": 20.0, "y": 20.0, "r": 0.0, "ep": float(ep), "er": 0.0, "wp": 0.0, "wy": 0.0}
    for wp in range(0, 101, 10):
        got = m.solve(build(20.0, 20.0, 0.0, float(ep), 0.0, float(wp), 0.0), "left", previous=prev)
        worst = max(worst, abs(m.wrap180(got["er"])))
        print(f"{ep:>4}{wp:>7}{got['wp']:>8.2f}{got['er']:>9.2f}{got['wy']:>9.2f}")
        prev = got
print(f"\nworst |elbow roll| walking through the limit = {worst:.2f} deg (built 0)")
