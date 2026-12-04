#!/usr/bin/env python3
"""LUAT: dinh KHUNG NGUOI chi tu hinh dang mau camera (MAU_NGUOI = dam diem camera dau seed 42).
- Huong "truoc mat" = mat phang DOI XUNG trai-phai cua dam diem (nguoi gan doi xung) -> tim goc quay + do lech ngang
  lam nho sai so doi xung (khoang cach diem phan chieu toi diem gan nhat).
- Goc = tam cum diem cao nhat (dinh dau / toc), chieu len mat dat.
In: goc + huong moi so voi khung cu (dang dung), va sai so doi xung. KHONG dung GT.
Dung: python3 cong_cu/khung_nguoi_camera.py
"""
import importlib.util, numpy as np

s = importlib.util.spec_from_file_location('p', 'participant/policy_ot.py'); P = importlib.util.module_from_spec(s); s.loader.exec_module(P)
M = np.asarray(P.MAU_NGUOI, float)               # khung cu: (truoc, trai, z) m


def sai_doi_xung(Q, th, d):
    """Phan chieu qua mat phang qua (0, d) huong goc th (trong mp f-l), sai so trung binh toi diem gan nhat."""
    c, s_ = np.cos(th), np.sin(th)
    f = Q[:, 0] * c + Q[:, 1] * s_; l = -Q[:, 0] * s_ + Q[:, 1] * c - d      # khung quay
    R = np.stack([f, -l, Q[:, 2]], 1); A = np.stack([f, l, Q[:, 2]], 1)
    dd = np.sqrt(((R[:, None, :] - A[None, :, :]) ** 2).sum(-1)).min(1)
    return float(np.median(dd))


def main():
    Q = M[(M[:, 2] > 0.75)]                         # than tren + tay + dau (bo chan/ghe it doi xung hon)
    tot = (1e9, 0, 0)
    for th in np.radians(np.arange(-10, 10.01, 0.5)):
        for d in np.arange(-0.04, 0.0401, 0.005):
            e = sai_doi_xung(Q, th, d)
            if e < tot[0]:
                tot = (e, th, d)
    e0 = sai_doi_xung(Q, 0.0, 0.0)
    th0, d0 = tot[1], tot[2]
    for th in np.radians(np.arange(np.degrees(th0) - 0.5, np.degrees(th0) + 0.51, 0.1)):     # tinh
        for d in np.arange(d0 - 0.005, d0 + 0.0051, 0.001):
            e = sai_doi_xung(Q, th, d)
            if e < tot[0]:
                tot = (e, th, d)
    e, th, d = tot
    dinh = M[M[:, 2] > M[:, 2].max() - 0.04]
    print(f'so diem mau {len(M)}, dung {len(Q)} diem (z > 0.75)')
    print(f'sai so doi xung: khung cu {100 * e0:.2f} cm -> khung doi xung {100 * e:.2f} cm')
    print(f'KHUNG MOI so voi khung cu: quay {np.degrees(th):+.2f} do, lech ngang {100 * d:+.1f} cm')
    print(f'dinh dau (cum cao nhat {len(dinh)} diem): truoc {100 * dinh[:, 0].mean():+.1f} cm, trai {100 * dinh[:, 1].mean():+.1f} cm (khung cu)')
    return th, d, dinh[:, :2].mean(0)


if __name__ == '__main__':
    main()
