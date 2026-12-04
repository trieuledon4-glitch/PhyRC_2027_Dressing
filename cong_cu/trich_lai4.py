#!/usr/bin/env python3
"""LUAT (nguon so lieu cho policy): trich DUONG DI 2 robot cua ban lai (mac dinh lai4) CHI tu du lieu CONG KHAI policy_gon.npz
(base_pose_world, fingertip_position_base, joint_position, gripper_close_command, anh camera dau) + NGUOI UOC LUONG BANG CAMERA
(uoc_luong_nguoi cua policy, khung mau dat chi tu camera 01/12). KHONG dung result.json / samples / teleop_gon / audit.
Toa do in ra (khung nguoi camera): f = truoc mat, l = sang trai nguoi, z the gioi.
  kep R0 so VAI TRAI camera (V_), kep R1 so GIUA 2 DAU NGON camera (M_)  -> dung truc tiep lam r0/r1 cua buoc XO
  de R0 so V_, de R1 so M_ (f,l) + huong than so 'truoc mat' (do)          -> dung lam khoa_de0/khoa_de1 [f,l,huong]
  lift, arm, co tay pitch; lenh kep (D = dong, m = mo)
Dung: python3 cong_cu/trich_lai4.py [lai4] [t1,t2,...]
"""
import sys, numpy as np
sys.path.insert(0, 'cong_cu')
import hoc_tu_demo as H
P = H.P

L = sys.argv[1] if len(sys.argv) > 1 else 'lai4'
ts = [float(x) for x in sys.argv[2].split(',')] if len(sys.argv) > 2 else list(range(8, 84, 2))
D = H.nap(f'teleop_ban/{L}/policy_gon.npz'); h, kq = H.uoc_nguoi(D)
P.dat_nguoi(*h[:3])
ps = np.radians(h[2]); fw = np.array([np.sin(ps), -np.cos(ps)]); le = np.array([np.cos(ps), np.sin(ps)])
B = P.B2_NGUOI
V = np.array([*B['vai T'][:2], P.TL_VAI_Z])
M = np.array([(B['ngon T'][0] + B['ngon P'][0]) / 2, (B['ngon T'][1] + B['ngon P'][1]) / 2, P.XT_TAY[2]])
t = D['simulation_time_s'][:, 0]; JP = D['joint_position'].reshape(-1, 2, 13)
print(f'# {L}: nguoi CAMERA ({len(kq)} anh) dau ({h[0]:+.3f},{h[1]:+.3f}) huong {h[2]:+.1f} | V_ ({V[0]:+.3f},{V[1]:+.3f}) M_ ({M[0]:+.3f},{M[1]:+.3f})')
print('#  t   | R0 kep so V_ (f,l,dz) | R0 de so V_ (f,l) huong | lift arm pitch | R1 kep so M_ (f,l,dz) | R1 de so M_ (f,l) huong | lift arm pitch | kep')
for T in ts:
    i = int(np.argmin(abs(t - T))); (b0, y0, g0), (b1, y1, g1) = H.de_ngam(D, i); s = []
    for r, (b, y, g, O) in enumerate(((b0, y0, g0, V), (b1, y1, g1, M))):
        d = g - O; db = b - O[:2]; ay = np.degrees(np.arctan2(np.sin(y - ps), np.cos(y - ps))) + 90.0   # huong so 'truoc mat' (khoa_de)
        ay = (ay + 180) % 360 - 180
        s.append(f'({d[:2] @ fw:+.2f},{d[:2] @ le:+.2f},{d[2]:+.2f}) | ({db @ fw:+.2f},{db @ le:+.2f}) {ay:+4.0f} | '
                 f'{JP[i, r, 3]:.2f} {JP[i, r, 4:8].sum():.2f} {JP[i, r, 9]:+.2f}')
    k = D['gripper_close_command'][i]
    print(f'{t[i]:6.1f} | ' + ' | '.join(s) + f' | {"D" if k[0] else "m"}{"D" if k[1] else "m"}')
