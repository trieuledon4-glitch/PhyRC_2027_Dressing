#!/usr/bin/env python3
"""CHAN DOAN: vi tri 2 kep robot trong HE NGUOI (f = theo huong mat, l = sang trai nguoi, dz) so voi giua 2 dau ngon.
Dung: python3 cong_cu/teleop_theo_nguoi.py RESULT_JSON teleop_gon.npz T0 T1 [buoc]"""
import json, sys
import numpy as np
A = json.load(open(sys.argv[1]))['metadata']['arms_world_m']
d = np.load(sys.argv[2]); t = d['t']
t0, t1 = float(sys.argv[3]), float(sys.argv[4]); b = float(sys.argv[5]) if len(sys.argv) > 5 else 1.0
L = {h: np.array(A[h], float) for h in A}
O = (L['left'][3] + L['right'][3]) / 2
l = L['left'][0] - L['right'][0]; l[2] = 0; l /= np.linalg.norm(l)
f = np.array([-l[1], l[0], 0.])            # vuong goc, chon chieu tu vai -> dau ngon
if f @ (O - (L['left'][0] + L['right'][0]) / 2) < 0: f = -f
vaiT = L['left'][0]
def hn(p, o=O): r = p - o; return f"({r@f:+.2f},{r@l:+.2f},{r[2]:+.2f})"
print('he nguoi: f', np.round(f, 2), 'l', np.round(l, 2), '| R1 so voi giua dau ngon, R0 so voi giua dau ngon va [vai T]')
for T in np.arange(t0, t1 + 1e-6, b):
    i = min(np.searchsorted(t, T), len(t) - 1); s = []
    for r in ('r0', 'r1'):
        Lk = d[f'{r}_links'][i]; J = d[f'{r}_joint_positions'][i]
        g = (Lk[49, :3] + Lk[51, :3]) / 2
        at = '*' if d[f'{r}_attachment_present'][i] else ' '
        x = f"{r} {hn(g)}{at} lift{J[3]:.2f} arm{J[4:8].sum():.2f} kep{J[11]:.2f}"
        if r == 'r0': x += f" [vaiT {hn(g, vaiT)}]"
        s.append(x)
    print(f"{t[i]:6.1f} | " + ' | '.join(s))
