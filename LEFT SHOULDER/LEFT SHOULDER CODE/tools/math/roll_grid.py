import numpy as np, ik_calc as m

BASE = {"spine_shoulder": np.array([0.,0.,0.]), "spine_mid": np.array([0.,-0.20,0.]),
        "shoulder_l": np.array([-0.18,0.,0.]), "shoulder_r": np.array([0.18,0.,0.]),
        "neck": np.array([0.,0.07,0.]), "head": np.array([0.,0.21,0.])}
L = (0.28, 0.26, 0.09)

def build(pitch, yaw, roll):
    lat, fwd, up, down = m.torso_axes(BASE)
    p = dict(BASE)
    for side in ("left","right"):
        ax = m.forward_axes({"p":pitch,"y":yaw,"r":roll,"ep":45.,"er":0.,"wp":0.,"wy":0.},
                            lat, fwd, up, side)
        s = BASE[f"shoulder_{side[0]}"]
        e = s + ax["n"]*L[0]; w = e + ax["f"]*L[1]; h = w + ax["post"][:,2]*L[2]
        p[f"elbow_{side[0]}"]=e; p[f"wrist_{side[0]}"]=w; p[f"hand_{side[0]}"]=h
        p[f"hand_tip_{side[0]}"]=h+ax["post"][:,2]*0.07
        p[f"thumb_{side[0]}"]=h+ax["post"][:,0]*0.05
    return p

def scan(roll_built, pstep=5, ystep=5):
    worst = 0.; where = None; over1 = 0; total = 0
    for pitch in range(-180, 181, pstep):
        for yaw in range(-90, 91, ystep):
            pose = build(float(pitch), float(yaw), roll_built)
            for side in ("left","right"):
                got = m.solve(pose, side)
                err = abs(m.wrap180(got["r"] - roll_built))
                total += 1
                if err > 1.0: over1 += 1
                if err > worst: worst, where = err, (pitch, yaw, side)
    return worst, where, over1, total

for rb in (0.0, 45.0, -45.0):
    worst, where, over1, total = scan(rb)
    print(f"roll built {rb:>6.1f}:  worst |err| {worst:8.3f} deg at pitch/yaw/side {where}"
          f"   over 1 deg: {over1}/{total}")
