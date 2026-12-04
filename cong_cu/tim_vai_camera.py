#!/usr/bin/env python3
"""LUAT: tim VAI (khop vai) CHI tu camera dau (anh luc dau bai, output/nguoi/s<SEED>.npz) + uoc_luong_nguoi().
GT (arms_world_m trong result.json) CHI de KIEM sai so cac cach uoc luong - khong dua so GT nao vao policy.
In: voi moi seed, sai so (cm, khung nguoi f/l/z) cua cach DANG DUNG (hang so B2_NGUOI) va cac cach moi tinh tu dam diem camera.
Dung: python3 cong_cu/tim_vai_camera.py
"""
import sys, json, glob, numpy as np
sys.path.insert(0, 'cong_cu')
import diem_nguoi_camera as C          # diem_mau(), khung(), P (policy)
P = C.P
GT = {42: 'full_c7', 43: 'full_e12', 44: 'full_e9_s44', 45: 'full_e11_ban1', 46: 'full_e10_ban3', 47: 'sm9'}


def gt_khop(s):
    f = glob.glob(f'output/evaluation/{GT[s]}/episodes/*/result.json')[0]
    A = json.load(open(f))['metadata']['arms_world_m']
    return {'T': np.array(A['left'], float), 'P': np.array(A['right'], float)}   # [vai, khuyu, co tay, ban tay]


def may_diem(s):
    d = np.load(f'output/nguoi/s{s}.npz'); den, da, hs = [], [], []
    for k in range(d['rgb'].shape[0]):
        rgb = [None] * 5; dep = [None] * 5
        for c in (3, 4):
            rgb[c], dep[c] = d['rgb'][k, c], d['depth'][k, c]
        h = P.uoc_luong_nguoi({'rgb': rgb, 'depth': dep, 'base_pose_world': d['base'][k].reshape(-1)})
        if h is None:
            continue
        hs.append(h)
        for r, c in enumerate((3, 4)):
            a, b = C.diem_mau(d['rgb'][k, c], d['depth'][k, c], d['base'][k][r]); den.append(a); da.append(b)
    h = np.median(np.array([x[:3] for x in hs]), 0)
    T = C.khung(h)
    return h, T(np.concatenate(den)), T(np.concatenate(da))


def main():
    print('seed | tay | GT vai (f,l,z) khuyu | DANG DUNG sai (cm) | CACH MOI sai (cm)')
    tong = {'cu': [], 'moi': []}
    for s in sorted(GT):
        h, den, da = may_diem(s); T = C.khung(h); G = gt_khop(s)
        P.dat_nguoi(*h); B = P.B2_NGUOI
        for ten, sg in (('T', 1), ('P', -1)):
            g = T(G[ten][:2]); gv, gk = g[0], g[1]
            cu = T(np.array([[*B['vai ' + ten][:2], P.TL_VAI_Z]]))[0]
            kh = T(np.array([[*B['khuyu ' + ten][:2], 0.99]]))[0]
            # CACH MOI: diem den canh tay TREN (giua khuyu va than), cat lat theo truc canh tay, lay TAM moi lat (khong lay mep),
            # noi suy thang tu khuyu qua cac tam -> vai = diem tren duong do o khoang cach L_TREN tu khuyu (do dai canh tay tren tu camera: khuyu - tam lat xa nhat)
            m = (sg * den[:, 1] > 0.05) & (den[:, 2] > 0.82) & (den[:, 2] < 1.10) & (den[:, 0] < kh[0] + 0.02) & (den[:, 0] > kh[0] - 0.40) \
                & (np.abs(den[:, 1] - kh[1]) < 0.15)
            Q = den[m]
            if len(Q) < 30:
                print(f'{s} {ten} it diem ({len(Q)})'); continue
            # tam theo lat f: moi 3 cm lay trung vi (l, z)
            fs = np.arange(Q[:, 0].min(), Q[:, 0].max(), 0.03); tam = []
            for a in fs:
                q = Q[(Q[:, 0] >= a) & (Q[:, 0] < a + 0.03)]
                if len(q) >= 5:
                    tam.append([a + 0.015, np.median(q[:, 1]), np.median(q[:, 2])])
            tam = np.array(tam)
            v_moi = tam[np.argmin(tam[:, 0])] if len(tam) else cu
            e_cu = 100 * (cu - gv); e_moi = 100 * (v_moi - gv)
            tong['cu'].append(np.linalg.norm(e_cu[:2])); tong['moi'].append(np.linalg.norm(e_moi[:2]))
            print(f'{s} {ten} | GT vai ({gv[0]:+.3f},{gv[1]:+.3f},{gv[2]:.3f}) khuyu ({gk[0]:+.3f},{gk[1]:+.3f},{gk[2]:.3f}) | '
                  f'cu {e_cu[0]:+5.1f} {e_cu[1]:+5.1f} {e_cu[2]:+5.1f} | moi {e_moi[0]:+5.1f} {e_moi[1]:+5.1f} {e_moi[2]:+5.1f} (n {len(Q)}, lat {len(tam)})')
    print(f"TB sai xy: cu {np.mean(tong['cu']):.1f} cm | moi {np.mean(tong['moi']):.1f} cm")


if __name__ == '__main__':
    main()
