#!/usr/bin/env python3
"""Y NGUOI DUNG: 2 lop gau = 2 DAI VANG, giua la vai xanh. Tay da vao mieng ao <=> cang tay nam GIUA 2 dai vang (1 tren, 1 duoi).
Diem VANG tu 4 camera gop 3D (camera dau: diem_cam_dau; co tay: dong hoc tu stretch_4.usd), truc tay = dau ngon -> khuyu tu CAMERA (B2_NGUOI).
Dem vang trong ong ban kinh R quanh doan [dau ngon - 10 cm, khuyu], TREN / DUOI truc. Nhan hat ao CHI de danh gia."""
import sys, io, os, json, glob, contextlib, numpy as np, importlib.util
s_ = importlib.util.spec_from_file_location('p', 'participant/policy_ot.py'); P = importlib.util.module_from_spec(s_)
with contextlib.redirect_stdout(io.StringIO()):
    s_.loader.exec_module(P); P.apply_params('participant/xo68.json')
src = open('cong_cu/vai_tren_duoi_cam.py').read().split('\nfor f in sorted')[0]
sys.argv = ['x', 'a', 'b', '0.06']; g = {'__name__': 'x'}
with contextlib.redirect_stdout(io.StringIO()):
    exec(src, g)
G = g['G']
LAN = [('output/anh/lan_1202_151040', 'output/states_toi/seed312/ms035_x64', (-0.050, 0.518, 3.9), 'xo61_s312_*'),
       ('output/anh/lan_1203_035146', 'output/states_toi/seed312/ms035_x67', (-0.050, 0.518, 3.9), 'xo61_s312_*'),
       ('output/anh/lan_1203_015103', 'output/states_toi/seed43/ms035_x65', (0.083, 0.490, -27.6), 'ms035_moc_tl_vao_cho_xo54d_1129_2331')]


def vang_3d(c):
    W_all = []
    for k in (0, 1):
        W, col = g['diem_cam_co_tay'](c['rgb'][k], c['depth'][k][..., 0], c['jp'][k], c['base'][k]); W_all.append(W[(col[:, 0] > 150) & (col[:, 1] > 130) & (col[:, 2] < 90)])
    for k, r in ((2, 0), (3, 1)):
        W, col, _ = P.diem_cam_dau(c['rgb'][k], c['depth'][k][..., 0], c['base'][r]); W_all.append(W[(col[:, 0] > 150) & (col[:, 1] > 130) & (col[:, 2] < 90)])
    return np.concatenate(W_all)


R = float(os.environ.get('R', '0.10')); ra = []
for A, M, ng, EV in LAN:
    with contextlib.redirect_stdout(io.StringIO()):
        P.dat_nguoi(*ng)
    meta = json.load(open(glob.glob(f'output/evaluation/{EV}/episodes/*/result.json')[0]))['metadata']
    with contextlib.redirect_stdout(io.StringIO()):
        _, _, _, arms = G['khung'](meta)
    da = set()
    for f in sorted(glob.glob(f'{A}/cam_*.npz')):
        ten = os.path.basename(f)[4:-4]; n = ten if ten.startswith('moc_') else 'moc_' + ten
        if n in da or not os.path.exists(f'{M}/slot_{n}.npz'):
            continue
        da.add(n); c = np.load(f); Y = vang_3d(c); X = g['hat'](f'{M}/slot_{n}.npz')
        for h, k in (('left', 'T'), ('right', 'P')):
            nh = G['D'].do_tay(X, arms[h], h)['tay_o']; i_ = 0 if k == 'T' else 1
            a0 = np.array([*P.B2_NGUOI['ngon ' + k][:2], P.TAY_Z['ngon'][i_]]); a1 = np.array([*P.B2_NGUOI['khuyu ' + k][:2], P.TAY_Z['khuyu'][i_]])
            u = a1 - a0; L = np.linalg.norm(u); u /= L
            t = (Y - a0) @ u; d = Y - (a0 + np.outer(np.clip(t, 0, L), u)); m = (t > -0.10) & (t < L) & (np.linalg.norm(d, axis=1) < R)
            tren, duoi = int((m & (d[:, 2] > 0.01)).sum()), int((m & (d[:, 2] < -0.01)).sum())
            ra.append((nh, tren, duoi, os.path.basename(M), n, k))
def lop(s):
    return 'TRONG' if 'THAN AO' in s else ('NGOAI' if 'NGOAI' in s else ('PHU (tren ca 2)' if 'TREN ca 2' in s else 'gan lop truoc'))
for L_ in ('TRONG', 'PHU (tren ca 2)', 'NGOAI', 'gan lop truoc'):
    v = [(x[1], x[2]) for x in ra if lop(x[0]) == L_]
    print(f"{L_:16s} n {len(v):2d} | min(tren,duoi): {sorted(min(a, b) for a, b in v)}")
print("chi tiet TRONG:", [(x[3][-3:], x[4][-5:], x[5], x[1], x[2]) for x in ra if lop(x[0]) == "TRONG"])
for L_ in ("TRONG", "PHU (tren ca 2)", "NGOAI", "gan lop truoc"):
    print(f"  {L_:16s} max(tren,duoi): {sorted(max(x[1], x[2]) for x in ra if lop(x[0]) == L_)}")
