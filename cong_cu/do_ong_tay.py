#!/usr/bin/env python3
"""CHAN DOAN XO ONG TAY (CHI KHI PHAT TRIEN - KHONG dua vao policy). Cung 1 bo chi so cho robot va nguoi lai.

Moi tay:
  - kc_cua   : khoang cach dau ngon -> TAM mieng ong tay (cm), tach doc cang tay (+ = ve phia khuyu) va ngang truc tay
  - goc      : goc giua truc ong tay (nach -> mieng) va huong cang tay (khuyu -> dau ngon), do; 0 = ong tay nam doc tay dung chieu
  - tay_o    : ban tay dang o dau: "ONG TAY (da ra)", "ONG TAY (chua ra)", "THAN AO (giua 2 lop)", "NGOAI AO"
  - det      : mieng ong tay det bao nhieu = truc ngan / truc dai cua vong mieng (1 = tron, ~0 = bep)
  - xoan     : |cos| giua mat phang mieng va truc ong tay (1 = mieng vuong goc truc, khong xoan; nho = mieng bi lat/xoan)
Nach ong tay: tren luoi ao goc (ao trai phang), ong tay la phan |x| > mep than (than rong = do rong gau); nach = dai hat sat mep than.

Dung:
  robot : python3 cong_cu/do_ong_tay.py slot RESULT_JSON SLOT1.npz [SLOT2.npz ...]
  teleop: python3 cong_cu/do_ong_tay.py teleop RESULT_JSON teleop_gon.npz T1 [T2 ...]   (T = giay)
"""
import json
import sys

import numpy as np

sys.path.insert(0, 'cong_cu')
import kiem_tay_khe as K

P0, TRI, LAB, HEM, LOOPS = K.luoi()
_od = sorted(LOOPS, key=lambda L: P0[L, 0].mean())
CUA = {'left': _od[0], 'right': _od[-1]}          # giong bo cham / do_cua: vong x nho nhat = tay trai
THAN = float(np.abs(P0[HEM, 0]).max())            # nua do rong than ao (gau)
NACH = {}
for h, cf in CUA.items():
    sx = np.sign(P0[cf, 0].mean())
    band = (sx * P0[:, 0] > THAN - 0.012) & (sx * P0[:, 0] < THAN + 0.012) & (P0[:, 1] > P0[cf, 1].min() - 0.01)
    NACH[h] = np.where(band)[0]


def do_tay(X, arm, h):
    sh, el, wr, tp = [np.array(q, float) for q in arm]
    u = (el - tp) / np.linalg.norm(el - tp)                       # dau ngon -> khuyu
    R = X[CUA[h]]
    c = R.mean(0)
    w, v = np.linalg.eigh(np.cov((R - c).T))
    n = v[:, 0]                                                   # phap tuyen mat mieng
    det = float(np.sqrt(max(w[1], 0) / max(w[2], 1e-12)))
    a = X[NACH[h]].mean(0)
    truc = (c - a) / np.linalg.norm(c - a)                        # nach -> mieng (mac dung: chi ve phia ban tay)
    goc = float(np.degrees(np.arccos(np.clip(truc @ (-u), -1, 1))))
    xoan = float(abs(n @ truc))
    rel = c - tp
    doc = float(rel @ u)
    ngang = float(np.linalg.norm(rel - doc * u))
    k = K.do_cua(X, arm, [CUA[h]])
    if k['trong']:
        tay_o = 'ONG TAY (da ra)' if k['ra'] else 'ONG TAY (chua ra)'
    else:
        kq = K.phan_loai(tp, X, LAB, 0.08)[0]
        tay_o = 'THAN AO (giua 2 lop)' if 'GIUA' in kq else ('NGOAI AO' if ('NGOAI' in kq or 'khong' in kq) else kq.split('[')[0].strip())
    return dict(kc=100 * float(np.linalg.norm(rel)), doc=100 * doc, ngang=100 * ngang, goc=goc, tay_o=tay_o, det=det, xoan=xoan)


def in_dong(ten, X, arms):
    out = []
    for h in ('left', 'right'):
        m = do_tay(X, arms[h], h)
        out.append(f"{'TRAI' if h == 'left' else 'PHAI'}: mieng cach dau ngon {m['kc']:4.0f} cm (doc {m['doc']:+4.0f}, ngang {m['ngang']:3.0f}) "
                   f"| goc ong-cang tay {m['goc']:4.0f} do | tay o: {m['tay_o']:<21s} | det {m['det']:.2f} | xoan {m['xoan']:.2f}")
    print(f"{ten:>14s} | " + ' || '.join(out))


def main():
    mode, rj = sys.argv[1], sys.argv[2]
    arms = json.load(open(rj))['metadata']['arms_world_m']
    if mode == 'slot':
        for sp in sys.argv[3:]:
            in_dong(sp.split('/')[-1].replace('slot_moc_', '').replace('.npz', ''), np.load(sp)['g0_pos'].astype(float), arms)
    else:
        d = np.load(sys.argv[3])
        gt, G = d['g0_t'], d['g0_positions']
        for T in sys.argv[4:]:
            j = int(np.argmin(abs(gt - float(T))))
            in_dong(f't {gt[j]:.1f}s', G[j].astype(float), arms)


if __name__ == '__main__':
    main()
