#!/usr/bin/env python3
"""KIEM ban gon == ban goc: nap CUNG trang thai policy (moc *_policy.pkl) vao 2 ban, cho xem CUNG chuoi obs (anh that + tu the robot tu moc,
gia lap kin vong theo lenh ban goc), so lenh tung buoc. Chi dung du lieu local, khong chay sim.
Dung: python3 cong_cu/so_lenh_ban_gon.py <policy goc> <ckpt goc> <policy gon> <ckpt gon> <thu muc moc> <so buoc> <moc1,moc2,...> <thu muc anh>..."""
import sys, glob, io, json, copy, pickle, contextlib, importlib.util, numpy as np
sys.path.insert(0, 'cong_cu'); from doc_png import doc_png
pg, cg, pn, cn, D, N, mocs = sys.argv[1:8]; N = int(N); anh_dirs = sys.argv[8:]
import numpy.core as _nc                       # pkl luu bang numpy 2 (docker) -> doc bang numpy 1 (may chu)
sys.modules.setdefault('numpy._core', _nc)
for _m in ('multiarray', 'numeric', '_multiarray_umath'):
    if hasattr(_nc, _m):
        sys.modules.setdefault('numpy._core.' + _m, getattr(_nc, _m))
KHONG_NAP = {"dir", "vn", "vinfo", "vid_t", "snap_t", "events", "moc_can", "hat_can", "dung_ngoai", "co_do", "co_dung", "r_dinh", "cua_ra"}


def nap(f, c, ten):
    s = importlib.util.spec_from_file_location(ten, f); M = importlib.util.module_from_spec(s); sys.modules[ten] = M; s.loader.exec_module(M)
    with contextlib.redirect_stdout(io.StringIO()):
        M.apply_params(c); pol = M.load_policy(c, None, None)
    return M, pol


anh = []
for d in anh_dirs:
    anh += [doc_png(f) for f in sorted(glob.glob(d + '/t*.png'))]
print('so anh', len(anh))
tong_lech = 0
for moc_ in mocs.split(','):
    moc, nhay_i = (moc_.split('@')[0], int(moc_.split('@')[1])) if '@' in moc_ else (moc_, None)
    MA, A = nap(pg, cg, 'phyrc_submitted_policy'); MB, B = nap(pn, cn, 'gon_')
    meta = json.load(open(f'{D}/{moc}.json')) if moc != '0' else {'t': 0.0}
    if moc != '0':
        d = pickle.load(open(f'{D}/{moc}_policy.pkl', 'rb'))
        for k, v in d.items():
            if k in KHONG_NAP:
                continue
            setattr(A, k, copy.deepcopy(v))
            vb = copy.deepcopy(v)
            if isinstance(vb, list) and vb and all(type(x).__name__ == 'Arm' for x in vb):
                nb = []
                for x in vb:
                    y = object.__new__(MB.Arm); y.__dict__.update(x.__dict__); nb.append(y)
                vb = nb
            setattr(B, k, vb)
        # nhu khi THI (khong co chay_moc): khong bat vao_lai. Moc luu bang cau hinh cu dang o 'B2_*' (khong the xay ra voi cau hinh VAO)
        # -> dat ve 'XONG' = dung nhip VAO bat dau khi chay tu giay 0.
        for P_ in (A, B):
            if str(getattr(P_, 'xt_pha', '') or '').startswith('B2_'):
                P_.xt_pha = 'XONG'
        print(f'  {moc}: mode {A.mode} xt_pha {getattr(A, "xt_pha", None)}')
        z = np.load(f'{D}/slot_{moc}.npz')
        BP = np.stack([np.concatenate([z[f'r{r}_root_pos'], z[f'r{r}_root_quat']]) for r in (0, 1)]).astype(float)
        JP = np.stack([z[f'r{r}_jpos'] for r in (0, 1)]).astype(float)
    else:
        BP = np.array([[-1.0, -0.14, 0, 0.7071, 0, 0, -0.7071], [1.07, -0.14, 0, 0.7071, 0, 0, -0.7071]], float)
        JP = np.zeros((2, 13)); JP[:, 3] = 0.5; JP[:, 11] = 0.5
    rng = np.random.default_rng(1); lech = 0; trang = set(); t0 = float(meta['t'])
    for k in range(N):
        I = anh[(k // 20) % len(anh)]
        rgb = np.stack([I[:, 260 * c:260 * c + 256] for c in range(5)])
        dep = (rng.random((5, 256, 256, 1)) * 2 + 0.3).astype(np.float32)
        FT = np.zeros((2, 2, 3)); FT[:, :, 0] = 0.3 + JP[:, 4:8].sum(1)[:, None]; FT[:, 0, 1] = 0.03; FT[:, 1, 1] = -0.03
        FT[:, :, 2] = JP[:, 3][:, None] + 0.1 + rng.random((2, 2)) * 0.01
        obs = dict(rgb=rgb, depth=dep, depth_valid=np.ones_like(dep, bool), joint_position=JP.reshape(-1).copy(), base_pose_world=BP.reshape(-1).copy(),
                   fingertip_position_base=FT.reshape(-1), simulation_time_s=np.array([t0 + k * 0.05]))
        if nhay_i is not None and k == 1 and getattr(A, 'xo_vao_dang', False):      # nhay vao giua VAO (ca 2 ban)
            for P_ in (A, B):
                P_.xo_i, P_.xo_bd = nhay_i, None
        with contextlib.redirect_stdout(io.StringIO()) as oa:
            a = A(dict(obs))
        with contextlib.redirect_stdout(io.StringIO()) as ob:
            b = B(dict(obs))
        trang.add(f"{A.mode}/{getattr(A, 'xt_pha', '-')}" + (f"#{getattr(A, 'xo_i', '')}" if getattr(A, 'xt_pha', '') == 'B5_XO_BUOC' else ''))
        if 'loi' in ob.getvalue() and 'loi' not in oa.getvalue():
            print('  BAN GON LOI:', [l for l in ob.getvalue().splitlines() if 'loi' in l][:2])
        if not np.allclose(a, b, atol=1e-6):
            lech += 1
            if lech <= 3:
                print(f'  LECH buoc {k} {A.mode}/{getattr(A, "xt_pha", "-")}', np.round(a - b, 3).tolist())
        JP[:, 3] = np.clip(JP[:, 3] + a[:, 3] * 0.05 * 0.5, 0.2, 1.1); JP[:, 4:8] = np.clip(JP[:, 4:8] + a[:, 4:5] * 0.05 / 4 * 0.5, 0, 0.13)
        JP[:, 8:11] += a[:, 5:8] * 0.05; JP[:, 11] = np.where(a[:, 8] > 0.5, 0.1, np.where(a[:, 8] < -0.5, 0.5, JP[:, 11]))
        c_, s_ = np.cos(0), np.sin(0)
        BP[:, 0] += a[:, 0] * 0.05 * 0.3; BP[:, 1] += a[:, 1] * 0.05 * 0.3
    tong_lech += lech
    print(f'{moc_}: {N} buoc, LECH {lech} | pha di qua ({len(trang)}): {sorted(trang)[:14]}{" ..." if len(trang) > 14 else ""}')
print('TONG LECH', tong_lech)
