"""Doc file model robot (assets/custom/robots/stretch_4/stretch_4.usd, hieu chuan TINH - duoc phep) -> vi tri gripper_camera_link
so voi cac khau quanh kep (o tu the mac dinh). Chay bang python cua Isaac (pxr). Ghi ket qua ra /output/phan_tich/camera_co_tay.txt"""
from pxr import Usd, UsdGeom
import numpy as np
st = Usd.Stage.Open('/project/assets/custom/robots/stretch_4/stretch_4.usd')
cache = UsdGeom.XformCache()
out = []
for p in st.Traverse():
    n = p.GetName().lower()
    if p.IsA(UsdGeom.Xformable) and any(k in n for k in ('camera', 'grasp', 'gripper', 'finger', 'wrist', 'link_dw', 'link_arm_l0', 'fingertip', 'link_lift', 'base_link', 'tcp')):
        M = np.array(cache.GetLocalToWorldTransform(p)).T          # USD hang-vector -> cot
        out.append(f"{p.GetPath()} | {p.GetTypeName()} | t = {np.round(M[:3, 3], 4).tolist()} | R cot = {np.round(M[:3, :3], 4).tolist()}")
print('\n'.join(out))
print(len(out), 'prim')
