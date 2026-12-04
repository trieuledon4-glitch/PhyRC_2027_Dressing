#!/usr/bin/env python3
"""CHI KHI PHAT TRIEN: bang "TU THE CHUAN" theo KHUNG NGUOI tu cac moc (slot_<moc>.npz). KHONG chay sim, KHONG dua vao policy.
Khung nguoi (giong policy): goc = DAU nguoi (x, y), huong mat psi; truoc fw = (sin psi, -cos psi), trai le = (cos psi, sin psi).
Vi tri nguoi THAT lay tu placement_human trong slot (chi de do; policy dung uoc_luong_nguoi()).
Moi moc in cho R0, R1: de (truoc, trai, goc than - psi), lift, arm, co tay (yaw, pitch, roll), kep (truoc, trai, z).
  python3 cong_cu/bang_tu_the.py                 -> bang mau seed 42 (lan 50/50) + seed 43 (lan lien 14/11) + do lech
  python3 cong_cu/bang_tu_the.py slotA.npz ...   -> chi in cac moc nay
"""
import os, sys
import numpy as np

# Dau nguoi seed 42 (NGUOI_42 trong policy) -> doi sang khung "dat nguoi" (placement_human) de tinh dau o seed bat ky
NGUOI_42 = (-0.0856, 0.4938, 21.5)
S42 = 'output/states_toi/seed42/'
S43 = 'output/states_toi/seed43/'
# (ten buoc, moc seed 42 lan 50/50, moc seed 43 cung buoc)
CAP = [
    ('MO_KHE_XONG (truoc khi toi nguoi)', S42 + 'slot_moc_mo_khe_xong.npz', S43 + 'slot_moc_mo_khe_xong.npz'),
    ('DEN_NGUOI (ao toi truoc tay)',      S42 + 'slot_moc_den_nguoi.npz', S43 + 'slot_moc_r1dat_den_nguoi.npz'),
    ('LUI_DE (rut arm + lui de)',         S42 + 'slot_moc_lui_de.npz', None),
    ('TAY_VAO_KHE',                       S42 + 'slot_moc_tay_vao_khe.npz', S43 + 'slot_moc_rut_tay_vao_khe.npz'),
    ('GAN_VAI (sau B4+B6)',               S42 + 'slot_moc_gan_vai.npz', S43 + 'thu_lien/slot_moc_b6_18.npz'),
    ('R1_DAY (R1 day xong)',              S42 + 'slot_moc_r1_day.npz', S43 + 'thu_lien/slot_moc_r1_day.npz'),
    # moc QD (b5_qd*) chi luu hat ao, khong co robot/nguoi -> khong dua vao bang
    ('NECK_OK (sau khi ha, 50/50)',       S42 + 'slot_moc_neck_ok.npz', None),
]


def yaw_q(q):
    w, x, y, z = q
    return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def wrapd(a):
    return (a + 180.0) % 360.0 - 180.0


def _dat(M):
    """placement 4x4 (vector hang: p_the_gioi = p @ M[:3,:3] + M[3,:3]) -> (A 2x2, t 2, psi do)."""
    A = M[:2, :2]
    return A, M[3, :2], np.degrees(np.arctan2(M[0, 1], M[0, 0]))


_z42 = np.load(S42 + 'slot_moc_den_nguoi.npz')
_A, _t, _ = _dat(_z42['placement_human'])
DAU_LOCAL = (np.array(NGUOI_42[:2]) - _t) @ np.linalg.inv(_A)   # dau trong khung dat nguoi


def nguoi(z):
    A, t, psi = _dat(z['placement_human'])
    dau = DAU_LOCAL @ A + t
    return dau, psi


def tu_the(path):
    z = np.load(path)
    dau, psi = nguoi(z)
    p = np.radians(psi)
    fw, le = np.array([np.sin(p), -np.cos(p)]), np.array([np.cos(p), np.sin(p)])
    X = z['g0_pos'].astype(float)
    out = dict(dau=dau, psi=psi, r=[])
    for r in (0, 1):
        b = z[f'r{r}_root_pos'][:2] - dau
        jp = z[f'r{r}_jpos']
        k = X[z[f'r{r}_grab_idx']].mean(0) if f'r{r}_grab_idx' in z.files and z[f'r{r}_grab_idx'].size else None
        out['r'].append(dict(
            de=(b @ fw, b @ le), goc=wrapd(np.degrees(yaw_q(z[f'r{r}_root_quat'])) - psi),
            lift=jp[3], arm=float(jp[4:8].sum()), ct=(jp[8], jp[9], jp[10]), ngon=jp[11],
            kep=None if k is None else ((k[:2] - dau) @ fw, (k[:2] - dau) @ le, k[2])))
    return out


def in_dong(ten, k):
    s = f"  {ten:<4} nguoi ({k['dau'][0]:+.3f},{k['dau'][1]:.3f}) {k['psi']:+5.1f}"
    print(s)
    for r, q in enumerate(k['r']):
        kep = '   (khong giu)        ' if q['kep'] is None else f"kep tr {q['kep'][0]:+.3f} ta {q['kep'][1]:+.3f} z {q['kep'][2]:.3f}"
        print(f"     R{r}: de truoc {q['de'][0]:+.3f} trai {q['de'][1]:+.3f} goc {q['goc']:+7.1f} | lift {q['lift']:.3f} arm {q['arm']:.3f} "
              f"co tay ({q['ct'][0]:+.2f},{q['ct'][1]:+.2f},{q['ct'][2]:+.2f}) | {kep}")


def lech(a, b):
    s = []
    for r in (0, 1):
        qa, qb = a['r'][r], b['r'][r]
        dd = 100 * np.hypot(qb['de'][0] - qa['de'][0], qb['de'][1] - qa['de'][1])
        dg = wrapd(qb['goc'] - qa['goc'])
        dk = '' if qa['kep'] is None or qb['kep'] is None else \
            f", kep {100 * np.hypot(qb['kep'][0] - qa['kep'][0], qb['kep'][1] - qa['kep'][1]):.1f} cm (z {100 * (qb['kep'][2] - qa['kep'][2]):+.1f})"
        ok = 'DAT' if dd < 3 and abs(dg) < 5 else 'LECH'
        s.append(f"R{r} de {dd:.1f} cm, goc {dg:+.1f} do{dk} [{ok}]")
    return ' | '.join(s)


if __name__ == '__main__':
    if len(sys.argv) > 1:
        for f in sys.argv[1:]:
            print(os.path.relpath(f)); in_dong('', tu_the(f))
        sys.exit()
    for ten, a, b in CAP:
        print(f"== {ten}")
        ka = tu_the(a); in_dong('s42', ka)
        if b and os.path.exists(b):
            kb = tu_the(b); in_dong('s43', kb)
            print(f"     s43 so voi s42: {lech(ka, kb)}")
