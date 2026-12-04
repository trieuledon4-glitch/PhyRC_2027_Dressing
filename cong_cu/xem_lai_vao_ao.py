#!/usr/bin/env python3
"""CHAN DOAN (hat ao = GT, CHI de hieu, khong dua so vao policy): ban lai 883feb (50/50, ma sat 0.35) luc TAY VAO AO.
Moi 2 s: (1) moi kep dang giu LOP nao (hat ao trong 3 cm quanh tam 2 dau ngon: truoc/sau/khac, co thuoc GAU khong);
(2) tai CO TAY va BAN TAY moi ben: lop truoc / lop sau nam TREN hay DUOI tay (trung vi cao do so voi tay, cm);
(3) vi tri kep so ban tay ben gan: doc tay / ngang / cao (cm)."""
import sys, io, json, contextlib, numpy as np
sys.path.insert(0, 'cong_cu'); import kiem_tay_khe as K
P0, TRI, LAB, HEM, LOOPS = K.luoi(); GAU = set(np.asarray(LOOPS[0]).ravel().tolist())
G = np.load('teleop_ban/teleop_gon.npz', allow_pickle=True)
Z = np.load('output/phan_tich/teleop_883feb.npz')
meta = json.load(open('teleop_ban/nhan_883feb/20261123T080043_232212Z_8ce6c4/result.json'))['metadata']
A = meta['arms_world_m']; A = eval(A) if isinstance(A, str) else A
ARM = {h: np.array(A[h], float) for h in A}          # [vai, khuyu, co tay, ban tay]
tt = Z['simulation_time_s'][:, 0]; BP = Z['base_pose_world'].reshape(-1, 2, 7); FT = Z['fingertip_position_base'].reshape(-1, 2, 2, 3).mean(2)
def yaw(q): return np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
def kep(i, r):
    a = yaw(BP[i, r, 3:7]); c, s = np.cos(a), np.sin(a); f = FT[i, r]
    return BP[i, r, :3] + np.array([c * f[0] - s * f[1], s * f[0] + c * f[1], f[2]])
t0, t1, dt = (float(x) for x in (sys.argv[1:4] if len(sys.argv) > 3 else (20, 58, 2)))
print("t   | R0 giu: truoc/sau/khac (gau) | R1 giu | TRAI co tay: truoc/sau cao | ban tay | PHAI co tay | ban tay | kep R0 so ban tay T (doc,ngang,cao) | R1 so ban tay P")
for tq in np.arange(t0, t1 + 1e-6, dt):
    j = int(np.abs(G['g0_t'] - tq).argmin()); X = G['g0_positions'][j].astype(float); i = int(np.abs(tt - tq).argmin())
    out = [f"{tq:4.0f}"]
    for r in (0, 1):
        k = kep(i, r); m = np.linalg.norm(X - k, axis=1) < 0.03; idx = np.nonzero(m)[0]
        out.append(f"{(LAB[idx] > 0).sum():3d}/{(LAB[idx] < 0).sum():3d}/{(LAB[idx] == 0).sum():3d} ({sum(1 for q in idx if q in GAU):2d})")
    for h in ('left', 'right'):
        vai, khuyu, cotay, bantay = ARM[h]; u = khuyu - bantay; u[2] = 0; u /= np.linalg.norm(u); n = np.array([-u[1], u[0], 0])
        for p in (cotay, bantay):
            rel = X - p; m = (np.abs(rel @ n) < 0.05) & (np.abs(rel @ u) < 0.03) & (np.abs(rel[:, 2]) < 0.3)
            f_ = rel[m & (LAB > 0), 2]; b_ = rel[m & (LAB < 0), 2]
            out.append(f"{'%+5.1f' % (100 * np.median(f_)) if len(f_) else '   --'}/{'%+5.1f' % (100 * np.median(b_)) if len(b_) else '   --'}")
    for r, h in ((0, 'left'), (1, 'right')):
        vai, khuyu, cotay, bantay = ARM[h]; u = khuyu - bantay; u[2] = 0; u /= np.linalg.norm(u); n = np.array([-u[1], u[0], 0])
        q = kep(i, r) - bantay; out.append(f"({100 * q @ u:+4.0f},{100 * q @ n:+4.0f},{100 * q[2]:+4.0f})")
    print(" | ".join(out))
