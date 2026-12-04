#!/usr/bin/env python3
"""Lap bang tu cac moc moc_b4_XX / moc_b5_XX trong 1 thu muc thu (CHI KHI PHAT TRIEN).
Moi moc: trang thai tay trai/phai tai GIUA BAN TAY va CO TAY (dung cong_cu/kiem_tay_khe.py) + MEP GAU do doc theo tay
(dau ngon -> co tay -> khuyu -> vai): 'gau' = gau da qua dau ngon bao nhieu cm, 'khuyu'/'vai' = gau con cach khuyu/vai bao nhieu cm
(am = gau da qua khuyu/vai). Tay coi la 'GIUA' neu giua ban tay HOAC co tay la GIUA 2 lop.
Dung: python3 cong_cu/bang_doc_tay.py output/states_toi/seed42/thu_b4_d0 [thu_muc2 ...]
"""
import glob, json, os, re, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import kiem_tay_khe as K

P0, T, lab, hem, _ = K.luoi()
tj = 'output/states_toi/seed42/tay_nguoi.json'
if os.path.exists(tj):
    arms = json.load(open(tj))
else:
    rj = sorted(glob.glob('output/evaluation/*s42*/episodes/*/result.json'), key=os.path.getmtime)[-1]
    arms = json.load(open(rj))['metadata']['arms_world_m']


def cm_(x):
    return 'xa' if x is None else f'{x * 100:+.0f}'


for d in sys.argv[1:]:
    slots = [os.path.join(os.path.dirname(d), 'slot_moc_tay_vao_khe.npz')] + \
        sorted(glob.glob(os.path.join(d, 'slot_moc_b[456]_*.npz')), key=lambda s: (re.findall(r'moc_(b\d)_', s)[0], int(re.findall(r'_(\d+)\.npz', s)[0])))
    print(f'=== {d}')
    print('  cm | TRAI ban/co tay  gau khuyu vai | PHAI ban/co tay  gau khuyu vai')
    giu = {'left': None, 'right': None}
    ra = {'left': None, 'right': None}
    for sp in slots:
        cm = 0 if 'tay_vao_khe' in sp else int(re.findall(r'_(\d+)\.npz', sp)[0])
        nh = 'goc' if 'tay_vao_khe' in sp else re.findall(r'moc_(b\d)_', sp)[0]
        X = np.load(sp)['g0_pos'].astype(float)
        dong = f'  {nh} {cm:2d} |'
        for ten in ('left', 'right'):
            k = K.doc_tay(X, arms[ten], lab, hem)
            sg = k['s_gau']
            dong += (f" {k['kb']:>5s}/{k['kc']:<5s} {cm_(sg):>4s} {cm_(None if sg is None else k['s_khuyu'] - sg):>5s} "
                     f"{cm_(None if sg is None else k['s_vai'] - sg):>4s} |")
            if k['giua']:
                if ra[ten] is None:
                    giu[ten] = f'{nh} {cm}'
            elif ra[ten] is None and giu[ten] is not None:
                ra[ten] = (f'{nh} {cm}', k['kb'] if k['kb'] not in ('-', '1 lop') else k['kc'])
        print(dong)
    for ten in ('left', 'right'):
        print(f"  {'TRAI' if ten == 'left' else 'PHAI'}: GIUA 2 lop toi {giu[ten]} cm; "
              f"{'ra khoi khe o ' + str(ra[ten][0]) + ' cm, ra ' + ra[ten][1] if ra[ten] else 'chua ra khoi khe'}")
