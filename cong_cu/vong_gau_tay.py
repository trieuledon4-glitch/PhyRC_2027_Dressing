#!/usr/bin/env python3
"""CHAN DOAN (hat ao = GT, KHONG vao policy): KIEM Y "tay xuyen qua VONG GAU <=> tay vao than ao" (topo, Koganti 2017).
Di doc tay: ngoai ban tay 30 cm (s<0) -> ban tay (s=0) -> co tay -> khuyu (s=1) -> vai (s=2). Goc khoi (solid angle) cua vong gau nhin tu diem tren tay
nhay ~4pi khi tay cat mat cang boi vong (quat tu tam vong) -> vi tri cat = tien do s. So voi nhan hat ao (THAN AO / NGOAI / ...).
Dung: python3 cong_cu/vong_gau_tay.py"""
import sys, io, json, glob, os, re, contextlib, numpy as np
sys.path.insert(0, 'cong_cu')
src = open('cong_cu/so_trang_thai_ao.py').read().split("r1 = json.load")[0]; G = {}
with contextlib.redirect_stdout(io.StringIO()):
    exec(src, G)
RJ = {43: 'ms035_moc_tl_vao_cho_xo54d_1129_2331', 312: 'xo61_s312_1201_0608'}


def hat(f):
    d = np.load(f); return [d[k] for k in d.files if d[k].ndim == 2 and d[k].shape[1] == 3 and d[k].shape[0] > 1000][0].astype(float)


def goc_khoi(p, L):
    """Goc khoi cua da giac kin L (n,3) nhin tu p, mat = quat tam giac tu tam vong (Van Oosterom-Strackee)."""
    c = L.mean(0); a = L - p; b = np.roll(L, -1, 0) - p; cc = c - p
    tong = 0.0
    for x, y in zip(a, b):
        r1, r2, r3 = cc, x, y
        n1, n2, n3 = np.linalg.norm(r1), np.linalg.norm(r2), np.linalg.norm(r3)
        tu = np.dot(r1, np.cross(r2, r3)); mau = n1 * n2 * n3 + np.dot(r1, r2) * n3 + np.dot(r1, r3) * n2 + np.dot(r2, r3) * n1
        tong += 2 * np.arctan2(tu, mau)
    return tong


def duong_tay(A):
    vai, khuyu, cotay, bantay = [np.asarray(x, float) for x in A]
    ngoai = bantay + 0.30 * (bantay - khuyu) / np.linalg.norm(bantay - khuyu)
    pts, ss = [], []
    for (p0, p1, s0, s1) in ((ngoai, bantay, -1.0, 0.0), (bantay, cotay, 0.0, 0.5), (cotay, khuyu, 0.5, 1.0), (khuyu, vai, 1.0, 2.0)):
        n = max(int(np.linalg.norm(p1 - p0) / 0.004), 2)
        for k in range(n):
            w = k / n; pts.append(p0 + w * (p1 - p0)); ss.append(s0 + w * (s1 - s0))
    pts.append(vai); ss.append(2.0)
    return np.array(pts), np.array(ss)


def cat(L, A):
    P, S = duong_tay(A); om = np.array([goc_khoi(p, L) for p in P])
    j = np.nonzero(np.abs(np.diff(om)) > 2 * np.pi)[0]
    return [round(float(S[i]), 2) for i in j]


ra = []
for s, ev in RJ.items():
    meta = json.load(open(glob.glob(f'output/evaluation/{ev}/episodes/*/result.json')[0]))['metadata']
    with contextlib.redirect_stdout(io.StringIO()):
        f_, l_, dau, arms = G['khung'](meta)
    for f in sorted(glob.glob(f'output/states_toi/seed{s}/*/slot_moc_*.npz')):
        if not re.match(r'slot_moc_(b4|b6|xo)_\d+\.npz', os.path.basename(f)):
            continue
        try:
            X = hat(f)
        except Exception:
            continue
        L = X[G['GAU']]
        for h in ('left', 'right'):
            nh = G['D'].do_tay(X, arms[h], h)['tay_o']
            c = cat(L, arms[h])
            ra.append(dict(seed=s, f=f.split('/')[-2] + '/' + os.path.basename(f)[9:-4], tay=h, nhan=nh, cat=c))
            print(f"{s} {ra[-1]['f']:28s} {h:5s} | {nh[:30]:30s} | cat vong gau tai s = {c}", flush=True)
json.dump(ra, open('output/phan_tich/vong_gau_tay.json', 'w'), ensure_ascii=False, indent=0)
