#!/usr/bin/env python3
"""CHAN DOAN (hat ao = GT): MAT CAT dung doc moi cang tay (ban tay -> khuyu): hat ao trong +-5 cm ngang quanh cang tay,
truc ngang = doc cang tay (cm), truc dung = do cao (cm). Lop TRUOC = do, lop SAU = xanh, khac (tay ao) = xam; cang tay = duong den day.
Dung: python3 cong_cu/mat_cat_tay.py <slot.npz> <anh ra.png> [lan cham cung seed]"""
import sys, io, json, glob, contextlib, importlib.util, numpy as np
sys.path.insert(0, 'cong_cu'); import kiem_tay_khe as K
src = open('cong_cu/so_trang_thai_ao.py').read().split("r1 = json.load")[0]; G = {}
with contextlib.redirect_stdout(io.StringIO()):
    exec(src, G)
s_ = importlib.util.spec_from_file_location('p', 'participant/policy_ot.py'); P = importlib.util.module_from_spec(s_)
with contextlib.redirect_stdout(io.StringIO()):
    s_.loader.exec_module(P)
EV = sys.argv[3] if len(sys.argv) > 3 else 'xo61_s312_*'
meta = json.load(open(glob.glob(f'output/evaluation/{EV}/episodes/*/result.json')[0]))['metadata']
with contextlib.redirect_stdout(io.StringIO()):
    f_, l_, dau, arms = G['khung'](meta)
d = np.load(sys.argv[1]); X = [d[k] for k in d.files if d[k].ndim == 2 and d[k].shape[1] == 3 and d[k].shape[0] > 1000][0].astype(float)
LAB = G['LAB']
W, H, S = 300, 220, 4.0                 # px; 4 px/cm
def _R(ax, a):
    c, s = np.cos(a), np.sin(a)
    return {'x': np.array([[1, 0, 0], [0, c, -s], [0, s, c]]), 'y': np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]), 'z': np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])}[ax]


def tam_kep(r):
    """Tam kep the gioi tu goc khop luu trong moc (dong hoc thuan tu stretch_4.usd)."""
    if f'r{r}_jpos' not in d.files:
        return None
    jp = d[f'r{r}_jpos'].astype(float); pos = d[f'r{r}_root_pos'].astype(float); q = d[f'r{r}_root_quat'].astype(float)
    Ry = _R('z', jp[8]); Rp = Ry @ _R('y', jp[9]); Rr = Rp @ _R('x', jp[10])
    pg = np.array([0.1709 + jp[4:8].sum(), 0, 0.2234 + jp[3]]) + Ry @ np.array([0, -0.0422, -0.0452]) + Rp @ np.array([0.0422, -0.0452, 0]) + Rr @ np.array([0.2532, 0, 0])
    return pos + _R('z', P._yaw_q(q)) @ pg


KEP = [tam_kep(0), tam_kep(1)]
khung = []
for h in ('left', 'right'):
    vai, khuyu, cotay, bantay = [np.asarray(x, float) for x in arms[h]]
    u = khuyu - bantay; u[2] = 0; u /= np.linalg.norm(u); ngang = np.array([-u[1], u[0], 0.0])
    img = np.full((H, W, 3), 255, np.uint8)
    rel = X - bantay; a = rel @ u; b = rel @ ngang; z = X[:, 2] - bantay[2]
    m = (np.abs(b) < 0.05) & (a > -0.25) & (a < 0.45) & (np.abs(z) < 0.25)
    for i in np.nonzero(m)[0]:
        px = int(40 + 100 * a[i] * S / 1.0 * 1.0 / 1.0 * 0.75); py = int(H / 2 - 100 * z[i] * S * 0.75)
        if 0 <= px < W and 0 <= py < H:
            img[max(py - 1, 0):py + 2, max(px - 1, 0):px + 2] = (220, 0, 0) if LAB[i] > 0 else ((0, 0, 220) if LAB[i] < 0 else (150, 150, 150))
    for p_ in (bantay, cotay, khuyu):
        q = p_ - bantay; px = int(40 + 100 * (q @ u) * S * 0.75); py = int(H / 2 - 100 * q[2] * S * 0.75)
        img[max(py - 3, 0):py + 4, max(px - 3, 0):px + 4] = 0
    for t in np.linspace(0, 1, 60):
        q = (cotay + t * (khuyu - cotay)) - bantay if t else 0 * bantay
        q = bantay + t * (khuyu - bantay) - bantay; px = int(40 + 100 * (q @ u) * S * 0.75); py = int(H / 2 - 100 * q[2] * S * 0.75)
        img[max(py - 1, 0):py + 2, max(px - 1, 0):px + 2] = 0
    for k_, gk in enumerate(KEP):                      # kep robot (xanh la = R0, cam = R1), chieu vao mat cat
        if gk is None:
            continue
        q = gk - bantay; px = int(40 + 100 * (q @ u) * S * 0.75); py = int(H / 2 - 100 * q[2] * S * 0.75)
        if 0 <= px < W and 0 <= py < H:
            img[max(py - 4, 0):py + 5, max(px - 4, 0):px + 5] = (0, 170, 0) if k_ == 0 else (255, 140, 0)
        print(f"  tay {h}: kep R{k_} so dau ngon: doc cang tay {100 * (q @ u):+5.1f} cm, ngang {100 * (q @ ngang):+5.1f} cm, cao {100 * q[2]:+5.1f} cm")
    for ten_, p_ in (('dau ngon', bantay), ('co tay', cotay)):      # lop truoc / sau o tren hay duoi truc tay tai diem nay
        mm = np.linalg.norm((X - p_)[:, :2] @ np.array([[ngang[0]], [ngang[1]]]), axis=1) < 0.05
        mm &= np.abs((X - p_) @ u) < 0.04
        for lb_, tl_ in ((1, 'TRUOC'), (-1, 'SAU')):
            zz = X[mm & (LAB == lb_), 2] - p_[2]
            if len(zz):
                print(f"  tay {h} tai {ten_}: lop {tl_:5s} cao {100 * np.median(zz):+5.1f} cm (tu {100 * zz.min():+.1f} den {100 * zz.max():+.1f}), {len(zz)} hat")
    khung.append(img); khung.append(np.full((H, 6, 3), 255, np.uint8))
P.save_png(sys.argv[2], np.concatenate(khung[:-1], 1))
print('ok')
