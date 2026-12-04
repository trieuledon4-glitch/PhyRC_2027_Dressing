#!/usr/bin/env python3
"""Test offline GIU ARM (CHI KHI PHAT TRIEN, khong can Isaac, ~1 s).
Mo hinh do choi cua 1 robot trong B4_DI: de tien b4_v (gia toc gioi han 1.32 m/s^2 nhu moi truong); AO KEO arm DUOI RA
ti le alpha x quang de di (log 11/11: arm 0.07 -> 0.35 khi de di 37 cm, alpha ~ 0.75); dong co arm keo arm ve
muc tieu (muc tieu tich phan lenh x 1.21 m/s nhu moi truong) nhung chi THANG duoc luc ao mot phan (hieu_luc: 0 = khong thang noi).
Dung ham giu_arm_lenh va quy tac dung tien (arm lech > arm_lech/2) giong policy.
Dung: python3 cong_cu/test_giu_arm.py participant/policy.py participant/gd3_b4_giu.json
"""
import importlib.util, json, sys
import numpy as np

pol, js = sys.argv[1], sys.argv[2]
spec = importlib.util.spec_from_file_location("pol", pol)
P = importlib.util.module_from_spec(spec); spec.loader.exec_module(P)
import contextlib, io
with contextlib.redirect_stdout(io.StringIO()):
    P.apply_params(js)
print(f"giu_arm {P.GIU_ARM} arm_gain {P.ARM_GAIN} arm_clip {P.ARM_CLIP} arm_lech {P.ARM_LECH} b4_v {P.B4_V} b4_tien {P.B4_TIEN}")
dt = 1 / 30
LIM = max(0.02, 0.75 * P.ARM_LECH) + 0.002   # nguong cho phep: 2 cm cu, hoac 0.75*arm_lech (dung tien) + 2 mm vuot do giam toc
ok_all = True
for alpha, hl, san in [(a_, h_, 0.0) for a_ in (0.3, 0.75, 1.0) for h_ in (0.0, 0.5, 1.0)] + [(0.3, 1.0, 0.0115), (0.3, 1.0, 0.016)]:
        # san: arm KHONG ve gan ref hon 'san' m (sim 12/11: R1 ref 0.0095 sat gioi han duoi, dung lai o lech 1.15 cm)
        ref = 0.07; arm = ref; tgt = ref; s = 0.0; v = 0.0; t = 0.0; lmax = 0.0; cho_t = 0.0; cho = False; t0 = 0.0; ket = ''
        while s < P.B4_TIEN - 1e-3 and t < 3 * P.B4_TIEN / P.B4_V:
            lech = abs(ref - arm)
            cu = cho
            cho = P.GIU_ARM and P.ARM_LECH > 0 and lech > (0.6 if cu else 0.75) * P.ARM_LECH
            if cho and not cu:
                t0 = t
            if cho and t - t0 > P.ARM_CHO_MAX:
                ket = ' (KET THUC: arm khong ve duoc)'
                break
            v_cmd = 0.0 if cho else P.B4_V
            v += np.clip(v_cmd - v, -1.32 * dt, 1.32 * dt)
            s += v * dt
            cho_t += dt if cho else 0.0
            a4 = P.giu_arm_lenh(ref, arm) if P.GIU_ARM else 0.0
            tgt = float(np.clip(tgt + a4 * 1.21 * dt, 0.0, 0.52))
            arm += alpha * v * dt                                   # ao keo arm duoi ra
            arm += hl * np.clip(tgt - arm, -1.21 * dt, 1.21 * dt)   # dong co keo ve (hieu luc hl)
            arm = max(arm, ref + san) if s > 0.2 else arm
            lmax = max(lmax, abs(ref - arm))
            t += dt
        ok = lmax <= LIM + 1e-9
        ok_all &= ok
        print(f"  ao keo {alpha:.2f}, dong co thang {hl:.1f}, san {100 * san:.2f} cm: arm lech max {100 * lmax:4.1f} cm, di {100 * s:4.1f} cm trong {t:5.1f} s "
              f"(cho {cho_t:5.1f} s) -> {'DAT' if ok else 'HONG'}{ket or ('' if s >= P.B4_TIEN - 1e-3 else ' (HET GIO)')}")
print("--- GIU ARM:", f"DAT (lech <= {100 * LIM:.1f} cm moi ca)" if ok_all else "HONG")
