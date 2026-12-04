#!/usr/bin/env python3
"""CHAN DOAN (hat ao, CHI dev): kep giu may lop + cach giua ao bao xa. Dung: kiem_kep_2_lop.py slot.npz [...]
Tieu chuan "giong anh": moi kep lop truoc >= 30 %, |x| >= 23 cm (mep hong ao +-24 cm)."""
import sys, numpy as np
sys.path.insert(0, 'cong_cu'); import kiem_tay_khe as K
P0, TRI, LAB, HEM, LOOPS = K.luoi(); yg = P0[np.asarray(HEM), 1].mean()
for f in sys.argv[1:]:
    z = np.load(f); kq = []
    for r in (0, 1):
        g = z[f'r{r}_grab_idx']; g = np.unique(g[g >= 0])
        if len(g) == 0:
            kq.append(f"R{r}: KHONG KEP"); continue
        tr = (LAB[g] > 0).mean(); x = abs(P0[g, 0].mean())
        ok = tr >= 0.30 and x >= 0.23
        kq.append(f"R{r}: |x| {100*x:.1f} cm, cao tu gau {100*(P0[g,1].mean()-yg):+.0f} cm, lop truoc {100*tr:.0f}% -> {'DAT' if ok else 'CHUA'}")
    print(f, '|', ' | '.join(kq))
