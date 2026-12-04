#!/usr/bin/env python3
"""CHAN DOAN (GT hat ao, KHONG vao policy): gom MOI moc hat (b4_/b6_/xo_) cua moi seed, ghep anh cung su kien (theo gio ghi file),
nhan tay T/P tu hat ao + dac trung camera co tay (nhan_tay_vao_ao.dac_trung). In jsonl ra stdout."""
import sys, json, glob, os, io, re, contextlib, numpy as np
sys.path.insert(0, 'cong_cu'); from doc_png import doc_png
import nhan_tay_vao_ao as N
G = N.g
RJ = {43: 'ms035_moc_tl_vao_cho_xo54d_1129_2331', 312: 'xo61_s312_1201_0608', 88: 'zip54_tu0_s88'}
idx = {}
for p in glob.glob('output/anh/lan_*/t*_*.png'):
    m = re.match(r't[\d.]+_(.*)\.png', os.path.basename(p))
    if m:
        idx.setdefault(m.group(1), []).append((os.path.getmtime(p), p))
for s, ev in RJ.items():
    meta = json.load(open(glob.glob(f'output/evaluation/{ev}/episodes/*/result.json')[0]))['metadata']
    with contextlib.redirect_stdout(io.StringIO()):
        f_, l_, dau, arms = G['khung'](meta)
    for f in glob.glob(f'output/states_toi/seed{s}/*/slot_moc_*.npz'):
        m = re.match(r'slot_moc_(b4|b6|xo)_(\d+)\.npz', os.path.basename(f))
        if not m:
            continue
        k, n = m.group(1), int(m.group(2))
        E = f'B5_XO_{n + 1:02d}' if k == 'xo' else f'{k.upper()}_{n:02d}'
        tf = os.path.getmtime(f); c = [(abs(t - tf), p) for t, p in idx.get(E, []) if abs(t - tf) < 120]
        if not c:
            continue
        p = min(c)[1]
        try:
            X = N.hat(f)
        except Exception:
            continue
        tay = [G['D'].do_tay(X, arms[h], h)['tay_o'] for h in ('left', 'right')]
        I = doc_png(p)
        for r in (0, 1):
            print(json.dumps(dict(seed=s, dir=f.split('/')[-2], su_kien=E, robot=r, nhan=tay[r], anh=p, **N.dac_trung(I[:, 260 + 260 * r:516 + 260 * r])), ensure_ascii=False), flush=True)
