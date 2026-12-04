#!/usr/bin/env python3
"""DO TU DU LIEU CONG KHAI (policy_gon.npz = obs + action cong khai cua ban lai; RULES: training on demonstrations of public observations and actions).
Doan QUA DAU (R0 nang gau qua dau -> keo ra sau -> ha): de / kep / lift / arm / co tay 2 robot trong KHUNG NGUOI UOC LUONG BANG CAMERA
(uoc_luong_nguoi cua policy tren anh camera dau cua chinh ban lai - KHONG dung GT). Moc thoi gian chon tu chan doan (chi de biet xem luc nao).
Dung: python3 cong_cu/do_r0_qua_dau.py lai3 47,48,49,50,51,52,54
"""
import sys, importlib.util, numpy as np
sys.path.insert(0, 'cong_cu')
import hoc_tu_demo as H                      # nap(), uoc_nguoi() (camera), de_ngam()

L = sys.argv[1]; ts = [float(x) for x in sys.argv[2].split(',')]
D = H.nap(f'teleop_ban/{L}/policy_gon.npz'); h, kq = H.uoc_nguoi(D)
P = H.P
P.dat_nguoi(*h[:3])                          # diem co the (camera) theo nguoi uoc luong -> vai T
ps = np.radians(h[2]); fw = np.array([np.sin(ps), -np.cos(ps)]); le = np.array([np.cos(ps), np.sin(ps)])
V = np.array(P.B2_NGUOI['vai T'][:2]); VZ = P.TL_VAI_Z
t = D['simulation_time_s'][:, 0]; JP = D['joint_position'].reshape(-1, 2, 13)
print(f'{L}: nguoi uoc luong (camera, {len(kq)} anh) dau ({h[0]:+.3f},{h[1]:+.3f}) huong {h[2]:+.1f} do | vai T camera ({V[0]:+.3f},{V[1]:+.3f}, z {VZ})')
print('  t    | R0: de so DAU (sau-, trai+)  huong | kep so VAI T: truoc trai  dz  | lift  arm  co tay(pitch) kep | R1 kep so DAU truoc trai z  kep')
for T in ts:
    i = int(np.argmin(abs(t - T))); s = []
    (b0, y0, g0), (b1, y1, g1) = H.de_ngam(D, i)
    rb = b0 - h[:2]; rg = g0[:2] - V; ay = np.degrees(np.arctan2(np.sin(y0 - ps), np.cos(y0 - ps)))
    lift0 = JP[i, 0, 3]; arm0 = JP[i, 0, 4:8].sum(); pit0 = JP[i, 0, 9]
    r1g = g1[:2] - h[:2]
    print(f' {t[i]:5.1f} | de ({rb @ fw:+.2f},{rb @ le:+.2f}) {ay:+5.0f} | kep ({rg @ fw:+.2f},{rg @ le:+.2f},{g0[2] - VZ:+.2f}) z {g0[2]:.2f} | '
          f'{lift0:.2f} {arm0:.2f} {pit0:+.2f} {"DONG" if D["gripper_close_command"][i][0] else "mo  "} | '
          f'({r1g @ fw:+.2f},{r1g @ le:+.2f},{g1[2]:.2f}) {"DONG" if D["gripper_close_command"][i][1] else "mo"}')
