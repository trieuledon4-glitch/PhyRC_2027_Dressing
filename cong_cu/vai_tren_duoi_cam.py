#!/usr/bin/env python3
"""THU Y THAY: gop camera vao 3D. Diem VAI (xanh/vang) tu 2 camera DAU (rgb+depth da ghi trong cam_xo_NN.npz) -> toa do the gioi
(diem_cam_dau cua policy) -> dem diem vai TREN va DUOI cang tay (trong ong ban kinh R quanh doan ban tay->khuyu).
GIAI DOAN 1 (chi de danh gia tin hieu): truc tay lay tu GT (arms_world_m) va nhan hat ao. Neu tach duoc -> giai doan 2 thay truc tay bang camera.
Dung: python3 cong_cu/vai_tren_duoi_cam.py <thu muc anh co cam_xo_NN.npz> <thu muc moc hat> [R=0.12]"""
import sys, io, os, json, glob, contextlib, importlib.util, numpy as np
sys.path.insert(0, 'cong_cu')
s_ = importlib.util.spec_from_file_location('p', 'participant/policy_ot.py'); P = importlib.util.module_from_spec(s_)
with contextlib.redirect_stdout(io.StringIO()):
    s_.loader.exec_module(P)
src = open('cong_cu/so_trang_thai_ao.py').read().split("r1 = json.load")[0]; G = {}
with contextlib.redirect_stdout(io.StringIO()):
    exec(src, G)
A_DIR, M_DIR = sys.argv[1], sys.argv[2]; R = float(sys.argv[3]) if len(sys.argv) > 3 else 0.12
EV = sys.argv[4] if len(sys.argv) > 4 else 'xo61_s312_*'          # lan cham cung seed (lay khung tay GT de DANH GIA)
meta = json.load(open(glob.glob(f'output/evaluation/{EV}/episodes/*/result.json')[0]))['metadata']
with contextlib.redirect_stdout(io.StringIO()):
    f_, l_, dau, arms = G['khung'](meta)


def hat(f):
    d = np.load(f); return [d[k] for k in d.files if d[k].ndim == 2 and d[k].shape[1] == 3 and d[k].shape[0] > 1000][0].astype(float)


F_CT = 128.0 / np.tan(np.radians(35.0))          # camera co tay HFOV 70 do (config/policy_interface.json)


def _R(ax, a):
    c, s = np.cos(a), np.sin(a)
    return {'x': np.array([[1, 0, 0], [0, c, -s], [0, s, c]]), 'y': np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]),
            'z': np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])}[ax]


def cam_co_tay(jp, bp):
    """Dong hoc thuan tu file model robot (stretch_4.usd, tu the 0): yaw(Z) tai (0.1709,0,0.2234)+[arm,0,lift]; pitch(Y) lech (0,-0.0422,-0.0452);
    roll(X) lech (0.0422,-0.0452,0); gripper_camera_link lech (0.0192,0,0.057), truc cam: x=(0,0,1) y=(-1,0,0) z=(0,-1,0).
    Quang hoc (config): mat tai goc link, nhin (-0.075,-0.35,0), len (1,0,0). Tra ve (vi tri, R cot [phai, xuong, truoc]) trong THE GIOI."""
    lift, arm = float(jp[3]), float(jp[4:8].sum()); yw, pt, rl = [float(x) for x in jp[8:11]]
    Ry = _R('z', yw); Rp = Ry @ _R('y', pt); Rr = Rp @ _R('x', rl)
    p = np.array([0.1709 + arm, 0.0, 0.2234 + lift]) + Ry @ np.array([0, -0.0422, -0.0452]) + Rp @ np.array([0.0422, -0.0452, 0]) + Rr @ np.array([0.0192, 0, 0.057])
    Rc = Rr @ np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]], float)          # cot = truc link camera (the base)
    f = Rc @ np.array([-0.075, -0.35, 0.0]); f /= np.linalg.norm(f); up = Rc @ np.array([1.0, 0, 0])
    r = np.cross(f, up); r /= np.linalg.norm(r); d = np.cross(f, r)
    a = P._yaw_q(np.asarray(bp, float)[3:7]); Rb = _R('z', a)
    return np.asarray(bp[:3], float) + Rb @ p, Rb @ np.stack([r, d, f], 1)


def diem_cam_co_tay(rgb, dep, jp, bp):
    o, Rw = cam_co_tay(jp, bp); hh, ww = dep.shape
    v, u = np.mgrid[0:hh, 0:ww]; ok = (dep > 0.03) & (dep < 1.5)
    d = dep[ok]; Pc = np.stack([(u[ok] - ww / 2) / F_CT * d, (v[ok] - hh / 2) / F_CT * d, d], -1)
    return o + Pc @ Rw.T, rgb[ok].astype(np.int16)


DUNG_CO_TAY = True


def diem_vai(c):
    W_all = []
    if DUNG_CO_TAY and 'jp' in c.files:
        for k in (0, 1):
            W, col = diem_cam_co_tay(c['rgb'][k], c['depth'][k][..., 0], c['jp'][k], c['base'][k])
            R_, G_, B_ = col[:, 0], col[:, 1], col[:, 2]
            xanh = (B_ > 120) & (B_ > R_ + 60) & (B_ > G_ + 60); vang = (R_ > 150) & (G_ > 130) & (B_ < 90)
            W_all.append(W[xanh | vang])
    for k, r in ((2, 0), (3, 1)):            # trong file: 0,1 co tay; 2,3 dau R0,R1
        W, col, uv = P.diem_cam_dau(c['rgb'][k], c['depth'][k][..., 0], c['base'][r])
        R_, G_, B_ = col[:, 0], col[:, 1], col[:, 2]
        xanh = (B_ > 120) & (B_ > R_ + 60) & (B_ > G_ + 60); vang = (R_ > 150) & (G_ > 130) & (B_ < 90)
        W_all.append(W[xanh | vang])
    return np.concatenate(W_all)


for f in sorted(glob.glob(f'{A_DIR}/cam_*.npz')):
    ten = os.path.basename(f)[4:-4]; n = ten if ten.startswith('moc_') else 'moc_' + ten
    if not os.path.exists(f'{M_DIR}/slot_{n}.npz'):
        continue
    c = np.load(f); V = diem_vai(c)
    X = hat(f'{M_DIR}/slot_{n}.npz')
    for h in ('left', 'right'):
        vai_, khuyu, cotay, bantay = [np.asarray(x, float) for x in arms[h]]
        nh = G['D'].do_tay(X, arms[h], h)['tay_o']
        a0, a1 = bantay, khuyu; u = (a1 - a0); Lu = np.linalg.norm(u); u = u / Lu
        t = (V - a0) @ u; Q = a0 + np.outer(np.clip(t, 0, Lu), u); d = V - Q; r = np.linalg.norm(d, axis=1)
        m = (t > 0) & (t < Lu) & (r < R)
        tren = int((m & (d[:, 2] > 0.02)).sum()); duoi = int((m & (d[:, 2] < -0.02)).sum())
        print(f"buoc {n} tay {'T' if h == 'left' else 'P'} | {nh[:28]:28s} | vai quanh cang tay (R {R:.2f}): TREN {tren:5d} DUOI {duoi:5d}", flush=True)
