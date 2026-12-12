import numpy as np, ik_calc as m

# Canonical body, both arms built from the same forward model as the ideal poses.
BASE = {"spine_shoulder": np.array([0.,0.,0.]), "spine_mid": np.array([0.,-0.20,0.]),
        "shoulder_l": np.array([-0.18,0.,0.]), "shoulder_r": np.array([0.18,0.,0.]),
        "neck": np.array([0.,0.07,0.]), "head": np.array([0.,0.21,0.])}
L = (0.28, 0.26, 0.09)

def build(pitch, yaw):
    lat, fwd, up, down = m.torso_axes(BASE)
    p = dict(BASE)
    for side in ("left","right"):
        ax = m.forward_axes({"p":pitch,"y":yaw,"r":0.,"ep":45.,"er":0.,"wp":0.,"wy":0.},
                            lat, fwd, up, side)
        s = BASE[f"shoulder_{side[0]}"]
        e = s + ax["n"]*L[0]; w = e + ax["f"]*L[1]; h = w + ax["post"][:,2]*L[2]
        p[f"elbow_{side[0]}"]=e; p[f"wrist_{side[0]}"]=w; p[f"hand_{side[0]}"]=h
        p[f"hand_tip_{side[0]}"]=h+ax["post"][:,2]*0.07
        p[f"thumb_{side[0]}"]=h+ax["post"][:,0]*0.05
    return p

def roll_at(pitch, yaw):
    return m.solve(build(pitch, yaw), "left")["r"]

# Paths between adjacent ideal conditions (pitch, yaw), 1 degree steps.
paths = {
 "j->n (up+out -> level out)": ((45,45),(0,70)),
 "n->o (level out -> forward)": ((0,70),(0,0)),
 "j->p (up+out -> up+back)": ((45,45),(135,45)),
 "l->q (down+out -> down+back)": ((-45,45),(-135,45)),
 "j->k (out -> in, same pitch)": ((45,45),(45,-45)),
}
print(f"{'path':<34}{'samples':>9}{'max step':>10}{'max roll':>10}")
for name,(a,b) in paths.items():
    steps = int(max(abs(b[0]-a[0]), abs(b[1]-a[1])))
    vals = [roll_at(a[0]+(b[0]-a[0])*i/steps, a[1]+(b[1]-a[1])*i/steps) for i in range(steps+1)]
    jumps = [abs(m.wrap180(vals[i+1]-vals[i])) for i in range(len(vals)-1)]
    print(f"{name:<34}{len(vals):>9}{max(jumps):>10.3f}{max(abs(v) for v in vals):>10.1f}")
