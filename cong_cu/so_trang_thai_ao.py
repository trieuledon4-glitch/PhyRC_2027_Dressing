#!/usr/bin/env python3
"""CHAN DOAN: so trang thai AO (lo co, gau, 2 cua tay) so voi nguoi: robot (slot) vs ban lai (teleop_gon). Chi de so sanh, khong dua vao policy."""
import json, sys, glob, numpy as np
sys.path.insert(0, 'cong_cu'); import kiem_tay_khe as K
import do_ong_tay as D
P0, TRI, LAB, HEM, LOOPS = K.luoi(); GAU, CO = LOOPS[0], LOOPS[1]
def khung(meta):
    A = meta['arms_world_m']; A = eval(A) if isinstance(A, str) else A
    L = {h: np.array(A[h], float) for h in A}; l = L['left'][0] - L['right'][0]; l[2] = 0; l /= np.linalg.norm(l)
    f = np.array([-l[1], l[0], 0]); O = (L['left'][3] + L['right'][3]) / 2
    if f @ (O - (L['left'][0] + L['right'][0]) / 2) < 0: f = -f
    return f, l, np.array(meta['neck_chain_world_m'][2], float), {h: [list(map(float, q)) for q in A[h]] for h in A}
def mo_ta(ten, X, meta):
    f, l, dau, arms = khung(meta)
    out = [ten]
    for nm, idx in (('lo CO', CO), ('GAU', GAU)):
        C = X[idx]; c = C.mean(0); r = np.linalg.norm(C - c, axis=1).mean(); d = c - dau
        out.append(f"{nm}: truoc {d@f:+.2f} trai {d@l:+.2f} cao {d[2]:+.2f} so dau, ban kinh {r:.2f}")
    for h in ('left', 'right'):
        m = D.do_tay(X, arms[h], h)
        out.append(f"cua tay {'T' if h=='left' else 'P'}: cach dau ngon {m['kc']:.0f} cm, goc {m['goc']:.0f} do, {m['tay_o']}")
    print(' | '.join(out))
r1 = json.load(open(glob.glob('teleop_ban/eval/*/result.json')[0]))['metadata']
r2 = json.load(open('teleop_ban/eval2/result.json'))['metadata']
rr = json.load(open(glob.glob('output/evaluation/ms035_moc_tl_vao_cho_cam2_*/episodes/*/result.json')[0]))['metadata']
d1 = np.load('teleop_ban/teleop_gon.npz'); d2 = np.load('teleop_ban/teleop_gon2.npz')
for T in (50, 52, 53, 53.9, 56):
    j = int(np.argmin(abs(d1['g0_t'] - T))); mo_ta(f'LAI1 t{d1["g0_t"][j]:.1f}', d1['g0_positions'][j].astype(float), r1)
for T in (120, 130, 134, 136, 140):
    j = int(np.argmin(abs(d2['g0_t'] - T))); mo_ta(f'LAI2 t{d2["g0_t"][j]:.1f}', d2['g0_positions'][j].astype(float), r2)
for sp in sys.argv[1:]:
    mo_ta('ROBOT ' + sp.split('/')[-1][5:-4], np.load(sp)['g0_pos'].astype(float), rr)
