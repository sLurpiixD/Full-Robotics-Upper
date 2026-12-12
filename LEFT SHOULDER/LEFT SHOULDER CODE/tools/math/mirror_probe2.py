import numpy as np, ik_calc as m
SWAP_L2R = {"shoulder_l":"shoulder_r","elbow_l":"elbow_r","wrist_l":"wrist_r","hand_l":"hand_r","hand_tip_l":"hand_tip_r","thumb_l":"thumb_r",
            "shoulder_r":"shoulder_l","elbow_r":"elbow_l","wrist_r":"wrist_l","hand_r":"hand_l","hand_tip_r":"hand_tip_l","thumb_r":"thumb_l"}
def mirror(p):
    q={}
    for k,v in p.items():
        q[SWAP_L2R.get(k,k)] = v*np.array([-1.,1.,1.]) if isinstance(v,np.ndarray) else v
    return q

def pre_frame(hinge, f, side):
    p = m.basis(hinge, np.cross(f,hinge), f)
    if side == "right":
        p = p.copy(); p[:,0] = -p[:,0]; p[:,1] = -p[:,1]
    return p

def solve2(p, side):
    prev={}
    af=m.arm_frame(p,side)
    n,f,hand,thumb=af["n"],af["f"],af["hand"],af["thumb"]
    lat,fwd,up=af["lat"],af["fwd"],af["up"]
    out=np.array([-1.,0,0]) if False else None
    outward = lat if side=="left" else lat
    # reuse m.solve for p/y/r/ep, then recompute wrist with the mirrored pre
    base=m.solve(p,side)
    hinge = m.rotate(m.shoulder_hinge(lat,up,base["p"],base["y"],side), n, base["r"])
    pre=pre_frame(hinge,f,side)
    post=m.hand_axes(hand,thumb,hinge)
    mm=pre.T@post
    wp=np.degrees(np.arcsin(m.clamp(float(mm[2,1]))))
    wy=np.degrees(np.arctan2(-float(mm[2,0]),float(mm[2,2])))
    er=np.degrees(np.arctan2(-float(mm[0,1]),float(mm[1,1])))
    return dict(p=base["p"],y=base["y"],r=base["r"],ep=base["ep"],er=er,wp=wp,wy=wy)

cases=[{"p":-20.,"y":30.,"r":25.,"ep":60.,"er":15.,"wp":10.,"wy":-12.},
       {"p":0.,"y":85.,"r":90.,"ep":20.,"er":0.,"wp":0.,"wy":0.},
       {"p":40.,"y":60.,"r":-70.,"ep":100.,"er":-40.,"wp":25.,"wy":30.}]
for want in cases:
    pose=m.build_case(want,"left")
    a=solve2(pose,"left"); b=solve2(mirror(pose),"right")
    print("want",want)
    for k in ("p","y","r","ep","er","wp","wy"):
        print(f"  {k:3} left {a[k]:8.2f}  right {b[k]:8.2f}  diff {m.wrap180(a[k]-b[k]):8.2f}")
