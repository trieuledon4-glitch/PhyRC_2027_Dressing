#!/usr/bin/env python3
"""LAM SACH LUAT: tinh cac DIEM CO THE nguoi (dau ngon, co tay, khuyu, vai 2 tay, dau) CHI tu anh camera DAU (RGB + depth) + base_pose_world
(output/nguoi/s<SEED>.npz do chinh robot chup luc dau bai) + uoc_luong_nguoi() cua policy -> toa do trong KHUNG NGUOI UOC LUONG
(f = huong mat, l = sang trai nguoi, z = do cao the gioi). Trung binh nhieu seed. In kem diem DANG DUNG (B2_NGUOI, lay tu file cham seed 42)
de SO SANH (chi so sanh, khong dung tinh).
Dung: python3 cong_cu/diem_nguoi_camera.py 42 43 44 45 46 47
"""
import sys, importlib.util, numpy as np

spec = importlib.util.spec_from_file_location('pol', 'participant/policy_ot.py'); P = importlib.util.module_from_spec(spec); spec.loader.exec_module(P)


def diem_mau(rgb, dep, bp):
    """giong diem_nguoi_cam_dau nhung tra rieng DEN (soc/toc/quan) va DA."""
    rgb = np.asarray(rgb)[..., :3]; dep = np.asarray(dep, float).reshape(rgb.shape[:2]); hh, ww = dep.shape
    v, u = np.mgrid[0:hh, 0:ww]; ok = dep > 0.05; d = dep[ok]; col = rgb[ok].astype(np.int16)
    Pc = np.stack([(u[ok] - ww / 2) / P.CAM_DAU_F * d, (v[ok] - hh / 2) / P.CAM_DAU_F * d, d], -1)
    pb = Pc @ P.CAM_DAU_R.T + P.CAM_DAU_T; a = P._yaw_q(np.asarray(bp, float)[3:7]); ca, sa = np.cos(a), np.sin(a)
    W = np.stack([bp[0] + ca * pb[:, 0] - sa * pb[:, 1], bp[1] + sa * pb[:, 0] + ca * pb[:, 1], bp[2] + pb[:, 2]], -1)
    mx, mn = col.max(1), col.min(1)
    den = (mx < 75) & (mx - mn < 25); da = (col[:, 0] > 150) & (col[:, 0] > col[:, 2] + 25) & (col[:, 1] > col[:, 2])
    z = (W[:, 2] > 0.55) & (W[:, 2] < 1.4)
    return W[den & z], W[da & z]


def khung(h):
    ps = np.radians(h[2]); fw = np.array([np.sin(ps), -np.cos(ps)]); le = np.array([np.cos(ps), np.sin(ps)])
    return lambda Q: np.stack([(Q[:, :2] - h[:2]) @ fw, (Q[:, :2] - h[:2]) @ le, Q[:, 2]], -1)


def mot_seed(s):
    d = np.load(f'output/nguoi/s{s}.npz'); kq = []
    for k in range(d['rgb'].shape[0]):
        rgb = [None] * 5; dep = [None] * 5
        for c in (3, 4):
            rgb[c], dep[c] = d['rgb'][k, c], d['depth'][k, c]
        o = {'rgb': rgb, 'depth': dep, 'base_pose_world': d['base'][k].reshape(-1)}
        h = P.uoc_luong_nguoi(o)
        if h is None:
            continue
        T = khung(h); den, da = [], []
        for r, c in enumerate((3, 4)):
            a, b = diem_mau(d['rgb'][k, c], d['depth'][k, c], d['base'][k][r]); den.append(a); da.append(b)
        kq.append((h, T(np.concatenate(den)), T(np.concatenate(da))))
    return kq


def diem(den, da):
    """dau ngon = diem DA xa nhat phia truoc (phan vi 97) moi ben; co tay = DA o mep sau cua ban tay; vai = diem DEN cua canh tay (z > 0.85)
    gan than nhat; dau = toc (DEN, z cao nhat)."""
    out = {}
    for ten, sg in (('T', 1), ('P', -1)):
        h = da[(sg * da[:, 1] > 0.0) & (da[:, 2] > 0.95)]
        if len(h) < 20:
            continue
        f97 = np.percentile(h[:, 0], 97); tip = h[h[:, 0] > f97 - 0.02].mean(0); out['ngon ' + ten] = tip
        co = h[h[:, 0] < np.percentile(h[:, 0], 8)].mean(0); out['co tay ' + ten] = co
        tay = den[(sg * den[:, 1] > 0.08) & (den[:, 2] > 0.85) & (den[:, 0] < co[0]) & (np.abs(den[:, 1] - co[1]) < 0.12)]
        if len(tay) > 20:
            out['vai ' + ten] = tay[tay[:, 0] < np.percentile(tay[:, 0], 5)].mean(0)
    toc = den[den[:, 2] > np.percentile(den[:, 2], 98)]
    out['dau (toc)'] = toc.mean(0)
    return out


def main():
    seeds = [int(x) for x in sys.argv[1:]] or [42, 43, 44, 45, 46, 47]
    tat = {}
    for s in seeds:
        for h, den, da in mot_seed(s):
            for k, v in diem(den, da).items():
                tat.setdefault(k, []).append(v)
            print(f'seed {s}: nguoi uoc luong ({h[0]:+.3f},{h[1]:+.3f}) {h[2]:+.1f} do, {len(den)} diem den, {len(da)} diem da')
    # diem DANG DUNG trong policy (B2_NGUOI seed 42, file cham) doi sang khung nguoi seed 42 (NGUOI_42) - CHI DE SO SANH
    T42 = khung(np.array(P.NGUOI_42, float))
    print('\n diem | CAMERA (trung binh +- lech chuan, so seed) f l z | DANG DUNG (file cham) f l | chenh f l (cm)')
    for k in sorted(tat):
        a = np.array(tat[k]); m = a.mean(0); sd = a.std(0)
        cu = P.B2_NGUOI.get(k)
        s_cu = ''
        if cu is not None:
            c = T42(np.array([[cu[0], cu[1], 0.0]]))[0]; s_cu = f'| {c[0]:+.3f} {c[1]:+.3f} | {100 * (m[0] - c[0]):+5.1f} {100 * (m[1] - c[1]):+5.1f}'
        print(f' {k:10s} | {m[0]:+.3f} {m[1]:+.3f} {m[2]:.3f} (+-{100 * sd[0]:.1f},{100 * sd[1]:.1f} cm, n {len(a)}) {s_cu}')


if __name__ == '__main__':
    main()
