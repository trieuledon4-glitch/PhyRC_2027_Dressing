"""Doc cac KHOP (joint) cua file model robot: ten, loai, truc, 2 than noi, vi tri/huong khung khop (hieu chuan tinh - duoc phep)."""
from pxr import Usd, UsdPhysics
import numpy as np
st = Usd.Stage.Open('/project/assets/custom/robots/stretch_4/stretch_4.usd')
for p in st.Traverse():
    if p.IsA(UsdPhysics.Joint):
        j = UsdPhysics.Joint(p); n = p.GetName()
        if not any(k in n for k in ('lift', 'arm', 'wrist', 'gripper', 'grasp', 'camera', 'mast')):
            continue
        ax = p.GetAttribute('physics:axis').Get() if p.HasAttribute('physics:axis') else None
        b0 = [str(x) for x in j.GetBody0Rel().GetTargets()]; b1 = [str(x) for x in j.GetBody1Rel().GetTargets()]
        print(f"{n} | {p.GetTypeName()} | axis {ax} | {b0} -> {b1} | pos0 {j.GetLocalPos0Attr().Get()} rot0 {j.GetLocalRot0Attr().Get()} | pos1 {j.GetLocalPos1Attr().Get()} rot1 {j.GetLocalRot1Attr().Get()}")
