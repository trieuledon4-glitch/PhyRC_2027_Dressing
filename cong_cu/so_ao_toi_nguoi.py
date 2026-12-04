#!/usr/bin/env python3
"""CHAN DOAN (hat ao + nguoi GT, CHI de hieu): so trang thai AO luc TOI NGUOI giua lan cua minh (slot npz) va ban lai (teleop_gon).
In: (1) moi kep om cho nao tren ao (toa do ao phang: ngang x, cao y tu gau; lop truoc/sau);
(2) vong GAU: tam so 2 ban tay (truoc/trai/cao cm), ban kinh, PHAP TUYEN mieng gau (huong mieng ao mo ra) so huong VE PHIA TAY;
(3) lop truoc / lop sau o vung gan gau (<= 12 cm tren ao phang): do cao trung binh so ban tay."""
import sys, json, glob, numpy as np
sys.path.insert(0, 'cong_cu'); import kiem_tay_khe as K
P0, TRI, LAB, HEM, LOOPS = K.luoi(); HEM = np.asarray(HEM)
y_gau = P0[HEM, 1].mean()
def R_(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
def mo_ta(ten, X, arms, keps):
    L, Rr = np.array(arms['left'], float), np.array(arms['right'], float)
    tay = (L[3] + Rr[3]) / 2; l = L[3] - Rr[3]; l[2] = 0; l /= np.linalg.norm(l)
    f = np.array([-l[1], l[0], 0.0]); 
    if f @ (tay - (L[0] + Rr[0]) / 2) < 0: f = -f              # f: tu vai ve phia ban tay (huong mat)
    print(f"== {ten}")
    for r, (k, idx) in enumerate(keps):
        if idx is None:
            idx = np.nonzero(np.linalg.norm(X - k, axis=1) < 0.03)[0]
        if len(idx) == 0:
            print(f"  R{r}: khong om ao"); continue
        q = P0[idx]
        print(f"  R{r} om {len(idx)} hat: ao phang x {100*q[:,0].mean():+.0f} cm, cao tu gau {100*(q[:,1].mean()-y_gau):+.0f} cm, "
              f"truoc/sau {(LAB[idx]>0).sum()}/{(LAB[idx]<0).sum()} | kep so tay: truoc {100*(k-tay)@f:+.0f} trai {100*(k-tay)@l:+.0f} cao {100*(k-tay)[2]:+.0f}")
    C = X[HEM]; c = C.mean(0); U, S, Vt = np.linalg.svd(C - c); n = Vt[2]
    ve_tay = tay - c; ve_tay /= np.linalg.norm(ve_tay)
    if n @ ve_tay < 0: n = -n
    d = c - tay
    print(f"  GAU: tam so tay truoc {100*d@f:+.0f} trai {100*d@l:+.0f} cao {100*d[2]:+.0f} cm, ban kinh {100*np.linalg.norm(C-c,axis=1).mean():.0f} cm, "
          f"do det {S[2]/S[0]:.2f}; mieng gau quay: ve tay {np.degrees(np.arccos(np.clip(n@ve_tay,-1,1))):.0f} do, len tren {np.degrees(np.arcsin(np.clip(n[2],-1,1))):+.0f} do")
    m = (P0[:, 1] - y_gau) < 0.12
    for nm, s_ in (('truoc', LAB > 0), ('sau', LAB < 0)):
        Q = X[m & s_]
        print(f"  lop {nm} gan gau: cao {100*(Q[:,2].mean()-tay[2]):+.0f} cm so tay, truoc {100*((Q-tay)@f).mean():+.0f} cm")
# 1) lan cua minh: moc_den_nguoi seed 312
import importlib.util, io, contextlib
d = np.load(sys.argv[1] if len(sys.argv) > 1 else 'output/states_toi/seed312/ms035/slot_moc_den_nguoi.npz')
meta = json.load(open(glob.glob('output/evaluation/xo70_s312_*/episodes/*/result.json')[0]))['metadata']
A = meta['arms_world_m']; A = eval(A) if isinstance(A, str) else A
keps = [(None, d[f'r{r}_grab_idx'][d[f'r{r}_grab_idx'] >= 0]) for r in (0, 1)]
keps = [(X_, i_) for X_, i_ in keps]
X = d['g0_pos'].astype(float)
keps = [(X[i_].mean(0) if len(i_) else np.zeros(3), i_ if len(i_) else None) for _, i_ in keps]
mo_ta('MINH moc_den_nguoi seed 312', X, A, keps)
# 2) ban lai 883feb
G = np.load('teleop_ban/teleop_gon.npz', allow_pickle=True); Z = np.load('output/phan_tich/teleop_883feb.npz')
mt = json.load(open('teleop_ban/nhan_883feb/20261123T080043_232212Z_8ce6c4/result.json'))['metadata']
A2 = mt['arms_world_m']; A2 = eval(A2) if isinstance(A2, str) else A2
tt = Z['simulation_time_s'][:, 0]; BP = Z['base_pose_world'].reshape(-1, 2, 7); FT = Z['fingertip_position_base'].reshape(-1, 2, 2, 3).mean(2)
def yaw(q): return np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
for T in (14, 18, 21, 23):
    j = int(np.abs(G['g0_t'] - T).argmin()); i = int(np.abs(tt - T).argmin())
    kk = []
    for r in (0, 1):
        a = yaw(BP[i, r, 3:7]); kk.append((BP[i, r, :3] + R_(a) @ FT[i, r], None))
    mo_ta(f'LAI 883feb t {T}', G['g0_positions'][j].astype(float), A2, kk)
