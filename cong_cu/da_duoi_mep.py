#!/usr/bin/env python3
"""CHAN DOAN: tin hieu camera DAU 'da tay nam DUOI duong mep vang (gau)' = tay vao trong ao? So voi nhan hat ao (output/phan_tich/nhan_all.jsonl)."""
import sys, json, os, numpy as np
sys.path.insert(0, 'cong_cu'); from doc_png import doc_png


def da_duoi_tren(I, cam):
    p = I[:, 260 * cam:260 * cam + 256].astype(np.int16); R, G, B = p[..., 0], p[..., 1], p[..., 2]
    da = (R > 150) & (R > G + 15) & (G > B + 5) & (R - B > 40)
    vang = (R > 150) & (G > 130) & (B < 90)
    duoi = tren = 0
    for c in np.nonzero(da.any(0))[0]:
        yv = np.nonzero(vang[:, c])[0]
        if len(yv) == 0:
            continue
        yl = np.median(yv); ys = np.nonzero(da[:, c])[0]
        duoi += int((ys > yl + 2).sum()); tren += int((ys < yl - 2).sum())
    return duoi, tren


def lop(n):
    if 'THAN AO' in n: return 1
    if 'NGOAI' in n or 'TREN ca 2' in n: return 0
    return None


R = [json.loads(l) for l in open('output/phan_tich/nhan_all.jsonl')]
out = []
cache = {}
for r in R:
    y = lop(r['nhan'])
    if y is None:
        continue
    if r['anh'] not in cache:
        I = doc_png(r['anh']); cache[r['anh']] = {c: da_duoi_tren(I, c) for c in (3, 4)}
    out.append((y, r['robot'], r['seed'], cache[r['anh']]))
for rb in (0, 1):
    for cam in (3, 4):
        print(f'--- tay {"T" if rb == 0 else "P"} | camera dau {"R0" if cam == 3 else "R1"}')
        for y in (1, 0):
            v = [o[3][cam] for o in out if o[1] == rb and o[0] == y]
            fr = sorted(round(d / (d + t), 2) for d, t in v if d + t > 20)
            print('   ', 'TRONG' if y else 'NGOAI', f'n {len(v)} (co da {len(fr)})', 'ti le da DUOI mep:', fr)
