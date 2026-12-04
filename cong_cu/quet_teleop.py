#!/usr/bin/env python3
"""CHAN DOAN: quet trang thai ong tay theo thoi gian cua 1 ban teleop (chi in khi trang thai doi).
Dung: python3 cong_cu/quet_teleop.py RESULT_JSON teleop_gon.npz [buoc_s]"""
import json, sys
import numpy as np
sys.path.insert(0, 'cong_cu')
import do_ong_tay as D

arms = json.load(open(sys.argv[1]))['metadata']['arms_world_m']
d = np.load(sys.argv[2]); gt, G = d['g0_t'], d['g0_positions']
b = float(sys.argv[3]) if len(sys.argv) > 3 else 0.5
prev, tl = None, -1e9
for j in range(len(gt)):
    if gt[j] - tl < b: continue
    tl = gt[j]; X = G[j].astype(float)
    m = {h: D.do_tay(X, arms[h], h) for h in ('left', 'right')}
    k = (m['left']['tay_o'], m['right']['tay_o'])
    if k != prev:
        print(f"t {gt[j]:6.1f} | " + ' || '.join(f"{'TRAI' if h=='left' else 'PHAI'}: {m[h]['tay_o']:<21s} mieng {m[h]['kc']:3.0f}cm goc {m[h]['goc']:4.0f}" for h in ('left','right')))
        prev = k
