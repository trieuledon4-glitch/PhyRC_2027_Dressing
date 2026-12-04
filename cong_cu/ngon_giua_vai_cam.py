#!/usr/bin/env python3
"""Do bang CAMERA (4 camera gop 3D, chinh xac ~1 cm so voi hat ao) theo dung cach gan nhan: diem vai trong 8 cm quanh DAU NGON.
Mat phang vai cuc bo (PCA) -> khoang cach co dau tu dau ngon toi tung diem vai theo phap tuyen -> vai o CA 2 phia (bi kep giua) hay 1 phia.
Danh gia bang nhan hat ao (CHI chan doan); vi tri dau ngon tam lay GT (sau thay bang uoc luong camera).
Dung: python3 cong_cu/ngon_giua_vai_cam.py <thu muc anh> <thu muc moc> [lan cham cung seed]"""
import sys, io, os, glob, contextlib, numpy as np
src = open('cong_cu/vai_tren_duoi_cam.py').read().split('\nfor f in sorted')[0]
sys.argv = sys.argv[:3] + ['0.06'] + sys.argv[3:]
g = {'__name__': 'x'}
with contextlib.redirect_stdout(io.StringIO()):
    exec(src, g)
A_DIR, M_DIR = g['A_DIR'], g['M_DIR']; G = g['G']; arms = g['arms']
for f in sorted(glob.glob(f'{A_DIR}/cam_*.npz')):
    ten = os.path.basename(f)[4:-4]; n = ten if ten.startswith('moc_') else 'moc_' + ten
    if not os.path.exists(f'{M_DIR}/slot_{n}.npz'):
        continue
    c = np.load(f); V = g['diem_vai'](c); X = g['hat'](f'{M_DIR}/slot_{n}.npz')
    for h in ('left', 'right'):
        tp = np.asarray(arms[h][3], float); nh = G['D'].do_tay(X, arms[h], h)['tay_o']
        Q = V[np.linalg.norm(V - tp, axis=1) < 0.08]
        if len(Q) < 30:
            print(f"{n:14s} tay {'TP'[h == 'right']} | {nh[:26]:26s} | vai quanh ngon {len(Q):5d} -> IT VAI", flush=True); continue
        cq = Q.mean(0); w, vv = np.linalg.eigh(np.cov((Q - cq).T)); nrm = vv[:, 0]
        s = (Q - tp) @ nrm
        a, b = float(np.mean(s > 0.01)), float(np.mean(s < -0.01))
        print(f"{n:14s} tay {'TP'[h == 'right']} | {nh[:26]:26s} | vai quanh ngon {len(Q):5d} | phia + {100 * a:3.0f}% phia - {100 * b:3.0f}% | min(2 phia) {100 * min(a, b):3.0f}%", flush=True)
