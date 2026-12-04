#!/usr/bin/env python3
"""KIEM tin hieu 'AO PHU LEN TAY' chi bang CAMERA: vai tu 4 camera (gop 3D) + TRUC TAY tu uoc luong nguoi bang camera
(docs/diem_nguoi_camera.json, khung nguoi; nguoi = log [NGUOI] cua lan chay). Dem diem vai TREN cang tay (ong R quanh ngon->khuyu).
Nhan hat ao CHI de danh gia. Dung: python3 cong_cu/ao_phu_tay_cam.py"""
import sys, io, os, json, glob, contextlib, numpy as np
src = open('cong_cu/vai_tren_duoi_cam.py').read().split('\nfor f in sorted')[0]
sys.argv = ['x', 'a', 'b', '0.06']; g = {'__name__': 'x'}
with contextlib.redirect_stdout(io.StringIO()):
    exec(src, g)
P, G = g['P'], g['G']
g['DUNG_CO_TAY'] = os.environ.get('CO_TAY', '0') == '1'
DN = json.load(open('docs/diem_nguoi_camera.json'))
LAN = [('output/anh/lan_1202_151040', 'output/states_toi/seed312/ms035_x64', (-0.050, 0.518, 3.9), 'xo61_s312_*'),
       ('output/anh/lan_1203_035146', 'output/states_toi/seed312/ms035_x67', (-0.050, 0.518, 3.9), 'xo61_s312_*'),
       ('output/anh/lan_1203_015103', 'output/states_toi/seed43/ms035_x65', (0.083, 0.490, -27.6), 'ms035_moc_tl_vao_cho_xo54d_1129_2331')]


def diem(ten, ng):
    f, l, z = DN[ten]; xy = P.nguoi_sang_the_gioi(f, l, ng); return np.array([xy[0], xy[1], z])


ra = []
for A, M, ng, EV in LAN:
    meta = json.load(open(glob.glob(f'output/evaluation/{EV}/episodes/*/result.json')[0]))['metadata']
    with contextlib.redirect_stdout(io.StringIO()):
        _, _, _, arms = G['khung'](meta)
    for f in sorted(glob.glob(f'{A}/cam_*.npz')):
        ten = os.path.basename(f)[4:-4]; n = ten if ten.startswith('moc_') else 'moc_' + ten
        if not os.path.exists(f'{M}/slot_{n}.npz'):
            continue
        c = np.load(f); V = g['diem_vai'](c); X = g['hat'](f'{M}/slot_{n}.npz')
        for h, k in (('left', 'T'), ('right', 'P')):
            nh = G['D'].do_tay(X, arms[h], h)['tay_o']
            a0, a1 = diem('ngon ' + k, ng), diem('khuyu ' + k, ng)
            u = a1 - a0; L = np.linalg.norm(u); u /= L
            t = (V - a0) @ u; d = V - (a0 + np.outer(np.clip(t, 0, L), u)); r = np.linalg.norm(d, axis=1)
            m = (t > 0) & (t < L) & (r < 0.06)
            tren = int((m & (d[:, 2] > 0.02)).sum())
            ra.append((nh, tren)); print(f"{os.path.basename(M):10s} {n:12s} {k} | {nh[:26]:26s} | vai TREN cang tay (truc camera) {tren:5d}", flush=True)
def lop(s):
    return 'TRONG' if 'THAN AO' in s else ('NGOAI' if 'NGOAI' in s else ('PHU (tren ca 2)' if 'TREN ca 2' in s else 'gan lop truoc'))
print('--- tom tat:')
for L_ in ('TRONG', 'NGOAI', 'PHU (tren ca 2)', 'gan lop truoc'):
    v = sorted(x for s, x in ra if lop(s) == L_)
    print(f"{L_:16s} n {len(v):2d} | {v}")
