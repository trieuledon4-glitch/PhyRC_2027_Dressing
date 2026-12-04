#!/usr/bin/env python3
"""CHI KHI PHAT TRIEN: do 2 KEP so voi 2 BAN TAY nguoi trong 1 moc (slot_<moc>.npz).
Kep r = trung binh cac hat ao kep r dang giu (r*_grab_idx). Ban tay = giua co tay va dau ngon (tay_nguoi.json cung seed, VI TRI THAT - chi de do).
In: goc giua duong noi 2 kep (R0 -> R1) va duong noi 2 ban tay (TRAI -> PHAI) tren mat san (do, |.| < 90),
    tam 2 kep lech tam 2 ban tay (ngang, cm; them doc theo huong mat nguoi / ngang nguoi), cao hon bao nhieu, khoang cach 2 kep / 2 ban tay.
  python3 cong_cu/do_kep_tay.py output/states_toi/seed43/slot_moc_den_nguoi.npz [slot2 ...]
"""
import json, os, sys
import numpy as np


def do(slot):
    z = np.load(slot)
    tay = json.load(open(os.path.join(os.path.dirname(slot), 'tay_nguoi.json')))
    X = z['g0_pos'].astype(float)
    kep = [X[z[f'r{r}_grab_idx']].mean(0) for r in (0, 1)]
    ban = [(np.array(tay[h][2]) + np.array(tay[h][3])) / 2 for h in ('left', 'right')]
    vk = kep[1][:2] - kep[0][:2]; vb = ban[1][:2] - ban[0][:2]
    goc = np.degrees(np.arctan2(vk[0] * vb[1] - vk[1] * vb[0], vk @ vb))
    goc = (goc + 90) % 180 - 90
    ck, cb = (kep[0] + kep[1]) / 2, (ban[0] + ban[1]) / 2
    nc = np.array(tay['neck_chain'][-1]); dau = nc[:2]
    fw = cb[:2] - dau; fw /= np.linalg.norm(fw); le = np.array([-fw[1], fw[0]])
    d = ck[:2] - cb[:2]
    return dict(goc=goc, lech=100 * np.hypot(*d), truoc=100 * d @ fw, ngang=100 * d @ le, cao=100 * (ck[2] - cb[2]),
                dk=np.linalg.norm(kep[1] - kep[0]), db=np.linalg.norm(ban[1] - ban[0]))


if __name__ == '__main__':
    for s in sys.argv[1:]:
        k = do(s)
        print(f"{os.path.relpath(s)}: goc 2 kep / 2 ban tay {k['goc']:+.1f} do | tam lech {k['lech']:.1f} cm "
              f"(ve phia truoc nguoi {k['truoc']:+.1f}, ngang {k['ngang']:+.1f}), cao hon {k['cao']:+.1f} cm | 2 kep {k['dk']:.3f} m, 2 ban tay {k['db']:.3f} m")
