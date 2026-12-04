#!/usr/bin/env python3
"""HOC TU DEMO - CHI DUNG DU LIEU CONG KHAI (policy.hdf5 trich gon = policy_gon.npz) - dung LUAT (RULES.md: training on demonstrations
of public observations and actions).
- Vi tri nguoi: uoc_luong_nguoi() CUA POLICY chay tren anh camera DAU cua chinh lan lai (khong dung result.json / audit / full_teleop).
- Vi tri de + ngam 2 robot: base_pose_world + fingertip_position_base (cong khai), doi sang the gioi giong policy.
- In: (1) nguoi uoc luong, (2) de + ngam moi robot trong KHUNG NGUOI UOC LUONG (goc = dau uoc luong, f = huong mat, l = sang trai nguoi).
result.json CHI dung de KIEM sai so uoc luong (in rieng, danh dau KIEM) - khong dung de tinh dich.
Dung: python3 cong_cu/hoc_tu_demo.py teleop_ban/lai3/policy_gon.npz [teleop_ban/lai3/result.json] [--t 48,50,52 ...]
"""
import sys, json, importlib.util, numpy as np

spec = importlib.util.spec_from_file_location('pol', 'participant/policy_ot.py'); P = importlib.util.module_from_spec(spec); spec.loader.exec_module(P)


def nap(path):
    d = np.load(path); k0 = sorted({k.split('/')[0] for k in d.files})[0]
    return {k.split('/', 1)[1]: d[k] for k in d.files if k.startswith(k0 + '/')}


def obs_anh(D, j):
    """obs cho uoc_luong_nguoi tai anh thu j (anh lay moi 20 buoc)."""
    i = int(D['anh_idx'][j])
    rgb = [None] * 5; dep = [None] * 5
    rgb[3], rgb[4] = D['robot_0_head_rgb'][j], D['robot_1_head_rgb'][j]
    dep[3], dep[4] = D['robot_0_head_depth'][j].astype(np.float32), D['robot_1_head_depth'][j].astype(np.float32)
    return {'rgb': rgb, 'depth': dep, 'base_pose_world': D['base_pose_world'][i]}, i


def uoc_nguoi(D, t_max=40.0):
    """Chay uoc_luong_nguoi tren cac anh truoc t_max (ao chua che nguoi); lay trung vi cac lan khop tot."""
    t = D['simulation_time_s'][:, 0]; kq = []
    for j in range(len(D['anh_idx'])):
        o, i = obs_anh(D, j)
        if t[i] > t_max:
            break
        try:
            r = P.uoc_luong_nguoi(o)
        except Exception:
            r = None
        if r is not None and r[3] < 0.03:
            kq.append((t[i], *r))
    if not kq:
        return None, []
    a = np.array([k[1:4] for k in kq])
    return np.median(a, 0), kq


def de_ngam(D, i):
    """the gioi: de (x,y,yaw) va ngam (giua 2 dau ngon, x,y,z) cua 2 robot o buoc i (giong kep_the_gioi cua policy)."""
    BP = D['base_pose_world'][i].reshape(2, 7); FT = D['fingertip_position_base'][i].reshape(2, 2, 3); out = []
    for r in (0, 1):
        yw = P._yaw_q(BP[r, 3:7]); c, s = np.cos(yw), np.sin(yw)
        fx, fy, fz = FT[r, :, 0].mean(), FT[r, :, 1].mean(), FT[r, :, 2].mean()
        g = np.array([BP[r, 0] + c * fx - s * fy, BP[r, 1] + s * fx + c * fy, fz])
        out.append((BP[r, :2].copy(), yw, g))
    return out


def main():
    a = [x for x in sys.argv[1:] if not x.startswith('--')]
    ts = [float(x) for x in sys.argv[sys.argv.index('--t') + 1].split(',')] if '--t' in sys.argv else []
    D = nap(a[0]); h, kq = uoc_nguoi(D)
    if h is None:
        print('KHONG uoc luong duoc nguoi'); return
    print(f'NGUOI uoc luong (camera, {len(kq)} anh): dau ({h[0]:+.3f},{h[1]:+.3f}) huong {h[2]:+.1f} do')
    if len(a) > 1:                                       # CHI KIEM sai so, khong dung tinh dich
        m = json.load(open(a[1]))['metadata']; hs = m.get('human_spawn', {})
        print(f'   KIEM (result.json, chi so sanh): human_spawn {hs}')
    ps = np.radians(h[2]); fw = np.array([np.sin(ps), -np.cos(ps)]); le = np.array([np.cos(ps), np.sin(ps)])
    t = D['simulation_time_s'][:, 0]; jp = D['joint_position']
    for T in ts:
        i = int(np.argmin(abs(t - T))); s = []
        for r, (b, yw, g) in enumerate(de_ngam(D, i)):
            rb = b - h[:2]; rg = g[:2] - h[:2]
            ay = np.degrees(np.arctan2(np.sin(yw - ps), np.cos(yw - ps)))
            s.append(f'R{r} de f {rb @ fw:+.2f} l {rb @ le:+.2f} huong {ay:+4.0f} | ngam f {rg @ fw:+.2f} l {rg @ le:+.2f} z {g[2]:.2f} | kep {"DONG" if D["gripper_close_command"][i][r] else "mo  "}')
        print(f'{t[i]:6.1f} | ' + ' || '.join(s))


if __name__ == '__main__':
    main()
