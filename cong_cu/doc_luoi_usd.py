import numpy as np
from pxr import Usd, UsdGeom
for name in ("t_shirt.usd", "t_shirt_short.usd"):
    st = Usd.Stage.Open("/a/" + name)
    for p in st.Traverse():
        if p.GetTypeName() == "Mesh":
            m = UsdGeom.Mesh(p)
            pts = np.asarray(m.GetPointsAttr().Get(), float)
            print(name, p.GetPath(), len(pts), [c.GetName() for c in p.GetChildren()])
            if name == "t_shirt_short.usd":
                counts = np.asarray(m.GetFaceVertexCountsAttr().Get(), int)
                idx = np.asarray(m.GetFaceVertexIndicesAttr().Get(), int)
                sub = {}
                for c in p.GetChildren():
                    s = UsdGeom.Subset(c)
                    if s and s.GetIndicesAttr().Get() is not None:
                        sub[c.GetName()] = np.asarray(s.GetIndicesAttr().Get(), int)
                np.savez("/o/luoi_ao.npz", pts=pts, counts=counts, idx=idx, **{"sub_" + k: v for k, v in sub.items()})
                print("LUU", list(sub), counts.min(), counts.max())
