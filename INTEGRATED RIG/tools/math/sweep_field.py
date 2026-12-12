import numpy as np, ik_calc as m

BASE = {"spine_shoulder": np.array([0.,0.,0.]), "spine_mid": np.array([0.,-0.20,0.]),
        "shoulder_l": np.array([-0.18,0.,0.]), "shoulder_r": np.array([0.18,0.,0.]),
        "neck": np.array([0.,0.07,0.]), "head": np.array([0.,0.21,0.])}

def pose_from_dirs(n, f, thumb_dir):
    """Arm geometry straight from the two bone directions, no angles involved."""
    p = dict(BASE)
    for side in ("left","right"):
        s = BASE[f"shoulder_{side[0]}"]
        nn = n if side == "left" else np.array([-n[0], n[1], n[2]])
        ff = f if side == "left" else np.array([-f[0], f[1], f[2]])
        td = thumb_dir if side == "left" else np.array([-thumb_dir[0], thumb_dir[1], thumb_dir[2]])
        e = s + nn*0.28; w = e + ff*0.26; h = w + ff*0.09
        p[f"elbow_{side[0]}"]=e; p[f"wrist_{side[0]}"]=w; p[f"hand_{side[0]}"]=h
        p[f"hand_tip_{side[0]}"]=h+ff*0.07
        # Thumb sits on the palm side: push it across the hand axis.
        p[f"thumb_{side[0]}"]=h + m.norm(td - ff*np.dot(td,ff))*0.05
    return p

def roll(n, f, thumb):
    return m.solve(pose_from_dirs(n, f, thumb), "left")["r"]

# Sweep the upper arm along a great circle while the elbow bends toward a fixed
# world direction, which is the situation where a region-based offset would jump.
print(f"{'sweep':<40}{'samples':>9}{'max step':>10}{'range':>12}")
sweeps = {
 "arm sweeps front->out->back (horizontal)": [(-0.2,0.,-1.),(1.,0.,-0.2),(0.3,0.,1.0),(-1.,0.,0.3)],
 "arm sweeps down->front->up":               [(-0.2,-1.,-0.3),(0.,0.,-1.),(0.,1.,-0.3)],
 "arm sweeps across the body":                [(-1.,0.,-0.4),(0.,0.,-1.),(1.,0.,-0.4)],
}
bend = np.array([0.,0.,-1.])   # elbow bends toward forward
for name, waypoints in sweeps.items():
    pts = [np.array(w, dtype=float) for w in waypoints]
    vals = []
    for a, b in zip(pts[:-1], pts[1:]):
        for t in np.linspace(0., 1., 60, endpoint=False):
            n = m.norm(a*(1-t) + b*t)
            # Elbow plane: bend direction is the component of `bend` across the arm.
            f = m.norm(bend - n*np.dot(bend, n))
            vals.append(roll(n, f, bend))
    jumps = [abs(m.wrap180(vals[i+1]-vals[i])) for i in range(len(vals)-1)]
    print(f"{name:<40}{len(vals):>9}{max(jumps):>10.2f}{max(vals)-min(vals):>12.1f}")
