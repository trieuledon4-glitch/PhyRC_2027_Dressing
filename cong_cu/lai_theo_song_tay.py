#!/usr/bin/env python3
"""03/12 SACH LUAT: vi tri 2 kep trong ban lai (policy.hdf5 cong khai: base_pose_world + fingertip_position_base) theo khung SONG TAY
cua policy (diem_song_tay: s doc ngang tu dau ngon, ra_ngoai, cao so song tay) – nguoi UOC LUONG BANG CAMERA DAU (uoc_luong_nguoi), KHONG dung GT.
Dung: python3 cong_cu/lai_theo_song_tay.py <teleop npz> t0 t1 dt"""
import sys, io, contextlib, importlib.util, numpy as np
s_ = importlib.util.spec_from_file_location('p', 'participant/policy_ot.py'); P = importlib.util.module_from_spec(s_)
with contextlib.redirect_stdout(io.StringIO()):
    s_.loader.exec_module(P)
Z = np.load(sys.argv[1]); t0, t1, dt = (float(x) for x in sys.argv[2:5])
tt = Z['simulation_time_s'][:, 0]; BP = Z['base_pose_world'].reshape(-1, 2, 7); FT = Z['fingertip_position_base'].reshape(-1, 2, 2, 3).mean(2)
idx = Z['idx']; ti = tt[idx]
H0 = {k: Z[k] for k in ('r0_head_rgb', 'r0_head_depth', 'r1_head_rgb', 'r1_head_depth')}
# 1) uoc luong nguoi bang camera dau o cac anh t 8..25 s, lay trung vi
ests = []
for j in np.nonzero((ti > 5) & (ti < 30))[0]:
    rgb = np.zeros((5, 256, 256, 3), np.uint8); dep = np.zeros((5, 256, 256, 1), np.float32)
    rgb[3], rgb[4] = H0['r0_head_rgb'][j], H0['r1_head_rgb'][j]
    dep[3, ..., 0], dep[4, ..., 0] = H0['r0_head_depth'][j], H0['r1_head_depth'][j]
    with contextlib.redirect_stdout(io.StringIO()):
        e = P.uoc_luong_nguoi(dict(rgb=rgb, depth=dep, base_pose_world=BP[idx[j]]))
    if e is not None and e[3] < 0.02 and e[4] > 300:
        ests.append(e[:3])
E = np.median(np.array(ests), 0); print(f"nguoi (camera dau, {len(ests)} anh): dau ({E[0]:.3f},{E[1]:.3f}) PSI {E[2]:.1f} do")
with contextlib.redirect_stdout(io.StringIO()):
    P.dat_nguoi(*E)
def kep(i, r):
    a = P._yaw_q(BP[i, r, 3:7]); c, s = np.cos(a), np.sin(a); f = FT[i, r]
    return BP[i, r, :3] + np.array([c * f[0] - s * f[1], s * f[0] + c * f[1], f[2]])
def song(ben, p):
    i_ = 0 if ben == "T" else 1; kh_ = "P" if ben == "T" else "T"
    a0 = np.array([*P.B2_NGUOI["ngon " + ben][:2], P.TAY_Z["ngon"][i_]])
    uh = np.asarray(P.B2_NGUOI["khuyu " + ben][:2], float) - a0[:2]; uh /= np.linalg.norm(uh); ra = np.array([-uh[1], uh[0]])
    if (np.asarray(P.B2_NGUOI["ngon " + ben][:2]) - np.asarray(P.B2_NGUOI["ngon " + kh_][:2])) @ ra < 0: ra = -ra
    d = p - a0; s = float(d[:2] @ uh)
    return s, float(d[:2] @ ra), float(d[2] - np.interp(max(s, 0.0), P.SONG_S, P.SONG_DZ))
print("  t  | R0 so tay TRAI (s, ra_ngoai, cao_so_song) cm | R1 so tay PHAI | kep dong R0/R1")
for tq in np.arange(t0, t1 + 1e-6, dt):
    i = int(np.abs(tt - tq).argmin())
    a = song("T", kep(i, 0)); b = song("P", kep(i, 1)); g = Z['gripper_close_command'][i].ravel()
    print(f"{tq:5.1f} | ({100*a[0]:+5.0f},{100*a[1]:+5.0f},{100*a[2]:+5.0f}) | ({100*b[0]:+5.0f},{100*b[1]:+5.0f},{100*b[2]:+5.0f}) | {int(g[0])}/{int(g[1])}")
