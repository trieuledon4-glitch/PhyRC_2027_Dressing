#!/usr/bin/env python3
"""KIEM TRA TAY NGUOI vs 2 LOP AO (CHI DUNG KHI PHAT TRIEN - KHONG dua vao policy).

Doc:  - vi tri hat ao trong 1 diem luu (slot_<moc>.npz, khoa g0_pos)
      - luoi ao goc (cong_cu/luoi_ao_short.npz, trich tu Assets/.../Modelink/t_shirt_short.usd bang cong_cu/doc_luoi_usd.py)
        -> chia luoi giong moi truong (midpoint_refine, 4020 -> 15878 hat) -> nhan MAT TRUOC / MAT SAU
           (giong garment_face_labels cua moi truong: dau phap tuyen theo truc mong nhat cua dang ao goc)
      - khung tay nguoi (arms_world_m: vai, khuyu, co tay, dau ngon) tu result.json cua 1 lan chay cung seed.
Bao cho moi tay: tai cac diem tren tay (dau ngon, giua ban tay, co tay, giua cang tay, khuyu):
      GIUA 2 lop / TREN ca 2 / DUOI ca 2 / NGOAI ca 2 (2 lop dung dung) / chi gan 1 lop / khong co vai,
      va TAY VAO SAU bao nhieu cm tinh tu MEP GAU (mep gau = vong bien cua vung 'hem', do doc truc tay tu dau ngon).
Cach dung:
  python3 cong_cu/kiem_tay_khe.py output/states_toi/seed42/slot_moc_tay_vao_khe.npz [--ket-qua RESULT_JSON] [--r 0.08]
  (bo --ket-qua: tu tim result.json moi nhat trong output/evaluation/*s42*/ cung seed)
"""
import argparse, glob, json, os, sys
import numpy as np

GOC = os.path.dirname(os.path.abspath(__file__))


def midpoint_refine(points, triangles):          # chep y nguyen .runtime/PhyRC_Sim/Env_Config/Garment/RefineSurfaceMesh.py
    pairs = np.stack((triangles[:, [0, 1]], triangles[:, [1, 2]], triangles[:, [2, 0]]), axis=1)
    edges, inverse = np.unique(np.sort(pairs.reshape(-1, 2), axis=1), axis=0, return_inverse=True)
    ab, bc, ca = (inverse.reshape(-1, 3) + len(points)).T
    a, b, c = triangles.T
    refined = np.stack((np.stack((a, ab, ca), 1), np.stack((ab, b, bc), 1),
                        np.stack((ca, bc, c), 1), np.stack((ab, bc, ca), 1)), 1).reshape(-1, 3)
    return np.concatenate((points, points[edges].mean(1))), refined


def nhan_mat(pts, tri):                           # nhu garment_face_labels
    nm = np.zeros_like(pts)
    n = np.cross(pts[tri[:, 1]] - pts[tri[:, 0]], pts[tri[:, 2]] - pts[tri[:, 0]])
    for k in range(3):
        np.add.at(nm, tri[:, k], n)
    nm /= np.maximum(np.linalg.norm(nm, axis=1, keepdims=True), 1e-12)
    ax = int(np.argmin(pts.max(0) - pts.min(0)))
    s = np.sign(nm[:, ax]); s[s == 0] = 1
    return s.astype(int)


def vong_bien(tri):
    d = np.concatenate((tri[:, [0, 1]], tri[:, [1, 2]], tri[:, [2, 0]]))
    _, inv, cnt = np.unique(np.sort(d, 1), axis=0, return_inverse=True, return_counts=True)
    e = d[cnt[inv.ravel()] == 1]
    nxt = dict(map(tuple, e))
    loops = []
    while nxt:
        s0 = next(iter(nxt)); lp, cur = [], s0
        while cur in nxt:
            lp.append(cur); cur = nxt.pop(cur)
        loops.append(np.array(lp))
    return loops


def luoi():
    z = np.load(os.path.join(GOC, 'luoi_ao_short.npz'))
    pts, tri = z['pts'].astype(float), z['idx'].reshape(-1, 3).astype(np.int64)
    P, T = midpoint_refine(pts, tri)
    lab = nhan_mat(P, T)
    hem_f = (z['sub_hem'][:, None] * 4 + np.arange(4)).ravel()
    hem_v = np.zeros(len(P), bool); hem_v[T[hem_f].ravel()] = True
    loops = vong_bien(T)
    loop_hem = max(loops, key=lambda L: (hem_v[L].mean(), len(L)))
    return P, T, lab, loop_hem, loops


def phan_loai(p, X, lab, R):
    d = np.linalg.norm(X - p, axis=1)
    f_, b_ = (d < R) & (lab > 0), (d < R) & (lab < 0)
    nf, nb = int(f_.sum()), int(b_.sum())
    if nf < 5 and nb < 5:
        return 'khong co vai', nf, nb, None
    if nf < 5 or nb < 5:
        L = f_ if nf >= 5 else b_
        c = X[L].mean(0)
        w, v = np.linalg.eigh(np.cov((X[L] - c).T)); nrm = v[:, 0]
        s = float((p - c) @ nrm) * np.sign(nrm[2] if abs(nrm[2]) > 1e-6 else 1)
        return f"chi gan lop {'TRUOC' if nf >= 5 else 'SAU'} ({'tren' if s > 0 else 'duoi'} no {abs(s) * 100:.1f} cm)", nf, nb, None
    cF, cB = X[f_].mean(0), X[b_].mean(0)
    w, v = np.linalg.eigh(np.cov((np.concatenate((X[f_] - cF, X[b_] - cB))).T)); nrm = v[:, 0]
    if (cF - cB) @ nrm < 0:
        nrm = -nrm                                   # nrm: tu lop SAU -> lop TRUOC
    dF, dB = float((p - cF) @ nrm), float((p - cB) @ nrm)
    gap = float((cF - cB) @ nrm)
    if dB > 0 and dF < 0:
        kq = 'GIUA 2 lop'
    else:
        phia = nrm if dF >= 0 else -nrm              # huong ra ngoai ca 2 lop ve phia p
        if phia[2] > 0.5:
            kq = 'TREN ca 2'
        elif phia[2] < -0.5:
            kq = 'DUOI ca 2'
        else:
            kq = f"NGOAI ca 2 (phia lop {'TRUOC' if dF >= 0 else 'SAU'}, 2 lop dung)"
    return kq + f" [khe {gap * 100:.1f} cm, cach T {dF * 100:+.1f} S {dB * 100:+.1f}]", nf, nb, nrm


def ngan(kq):
    for a_, b_ in (('GIUA', 'GIUA'), ('TREN', 'TREN'), ('DUOI', 'DUOI'), ('NGOAI', 'NGOAI'), ('chi gan lop', '1 lop'), ('khong co vai', '-')):
        if kq.startswith(a_):
            return b_
    return kq[:6]


def doc_tay(X, arm, lab, hem, R=0.08):
    """1 tay: trang thai giua ban tay / co tay + vi tri MEP GAU do DOC THEO TAY (duong gay khuc dau ngon -> co tay -> khuyu -> vai).
    s = quang duong doc tay tinh tu dau ngon (m). Tra ve dict: kb, kc, giua, s_gau, s_khuyu, s_vai (s_gau None neu gau khong quanh tay)."""
    sh, el, wr, tp = [np.array(q, float) for q in arm]
    P = [tp, wr, el, sh]
    L = [float(np.linalg.norm(P[i + 1] - P[i])) for i in range(3)]
    s0 = [0.0, L[0], L[0] + L[1]]
    H = X[hem]
    best_lat = np.full(len(H), 9.0); best_s = np.zeros(len(H))
    for i in range(3):
        d = P[i + 1] - P[i]
        t = (H - P[i]) @ d / (L[i] ** 2)
        t = np.clip(t, -0.25 / L[0] if i == 0 else 0.0, 1.0)
        lat = np.linalg.norm(H - (P[i] + np.outer(t, d)), axis=1)
        m = lat < best_lat
        best_lat[m] = lat[m]; best_s[m] = s0[i] + t[m] * L[i]
    g = best_lat < 0.15
    kb = ngan(phan_loai(0.5 * (tp + wr), X, lab, R)[0])
    kc = ngan(phan_loai(wr, X, lab, R)[0])
    return dict(kb=kb, kc=kc, giua='GIUA' in (kb, kc), s_gau=float(np.median(best_s[g])) if g.sum() else None,
                s_khuyu=L[0] + L[1], s_vai=sum(L))


DAU_CAO = 0.12    # UOC LUONG: dinh dau cao hon khop dau (neck_chain[2]) ~12 cm (metadata khong co be mat dau)


def lo_co(P, loops):
    """Vong bien LO CO AO giong bo cham (evaluation_geometry.GarmentGeometry): 2 vong co x trung binh lon/nho nhat = 2 tay ao,
    trong 2 vong con lai vong co CHU VI NHO HON = co ao."""
    od = sorted(loops, key=lambda L: P[L, 0].mean())
    return min(od[1:-1], key=lambda L: np.linalg.norm(np.diff(np.vstack((P[L], P[L[:1]])), axis=0), axis=1).sum())


def do_co(X, co, neck_chain, yaw_nguoi_deg=21.5):
    """Tam lo co ao so voi DINH DAU (khop dau + DAU_CAO). Huong nguoi: truoc = (sin yaw, -cos yaw), TRAI nguoi = (cos yaw, sin yaw).
    Tra ve dict: ngang (m, lech ngang), truoc/trai (m, + = phia truoc / phia tay trai nguoi), cao (m, + = tam lo co CAO hon dinh dau),
    tam (xyz), r (ban kinh trung binh lo co)."""
    c = X[co].mean(0)
    dau = np.array(neck_chain[-1], float); dinh = dau + np.array([0, 0, DAU_CAO])
    ps = np.radians(yaw_nguoi_deg)
    tr, ti = np.array([np.sin(ps), -np.cos(ps)]), np.array([np.cos(ps), np.sin(ps)])
    d = c[:2] - dinh[:2]
    return dict(ngang=float(np.hypot(*d)), truoc=float(d @ tr), trai=float(d @ ti), cao=float(c[2] - dinh[2]),
                tam=c, r=float(np.linalg.norm(X[co] - c, axis=1).mean()))


def mo_ta_co(k):
    return (f"lo co lech ngang {100 * k['ngang']:.0f} cm ({'truoc' if k['truoc'] >= 0 else 'sau'} {100 * abs(k['truoc']):.0f}, "
            f"{'trai' if k['trai'] >= 0 else 'phai'} {100 * abs(k['trai']):.0f}), "
            f"{'CAO hon' if k['cao'] >= 0 else 'THAP hon'} dinh dau {100 * abs(k['cao']):.0f} cm (ban kinh lo {100 * k['r']:.0f} cm)")


def cua_tay_ao(P, loops):
    """2 vong cua tay ao giong bo cham: 2 vong co x trung binh nho nhat / lon nhat tren ao goc."""
    od = sorted(loops, key=lambda L: P[L, 0].mean())
    return [od[0], od[-1]]


def do_cua(X, arm, cuffs):
    """1 tay vs 2 cua tay ao: tim cho truc tay (dau ngon -> co tay -> khuyu -> vai) XUYEN mat phang vong cua tay ao, diem xuyen nam TRONG vong
    (< 1.15 x ban kinh trung binh). Tra ve dict: cua (0/1 hoac None), s (m doc tay tu dau ngon toi diem xuyen), s_co (dau ngon -> co tay),
    trong (tay xuyen qua cua tay ao), ra (ban tay RA KHOI cua: diem xuyen qua co tay ve phia khuyu), gan (khoang cach tam cua gan nhat -> dau ngon)."""
    sh, el, wr, tp = [np.array(q, float) for q in arm]
    Pp = [tp, wr, el, sh]
    L = [float(np.linalg.norm(Pp[i + 1] - Pp[i])) for i in range(3)]
    s0 = [0.0, L[0], L[0] + L[1]]
    tot = None
    for ci, cf in enumerate(cuffs):
        R = X[cf]; c = R.mean(0)
        w, v = np.linalg.eigh(np.cov((R - c).T)); n = v[:, 0]
        r = float(np.linalg.norm(R - c, axis=1).mean())
        for i in range(3):
            a_, b_ = Pp[i], Pp[i + 1]
            da, db = float((a_ - c) @ n), float((b_ - c) @ n)
            if da == db or da * db > 0:
                continue
            u = da / (da - db)
            q = a_ + u * (b_ - a_)
            if np.linalg.norm(q - c) < 1.15 * r:
                sx = s0[i] + u * L[i]
                if tot is None or sx < tot['s']:
                    tot = dict(cua=ci, s=sx, r=r)
    gan = min(float(np.linalg.norm(X[cf].mean(0) - tp)) for cf in cuffs)
    if tot is None:
        return dict(cua=None, s=None, s_co=L[0], trong=False, ra=False, gan=gan)
    return dict(cua=tot['cua'], s=tot['s'], s_co=L[0], trong=True, ra=bool(tot['s'] > L[0]), gan=gan)


def mo_ta_cua(k):
    if not k['trong']:
        return f"CHUA qua cua tay ao (tam cua gan nhat cach dau ngon {100 * k['gan']:.0f} cm)"
    return (f"qua cua {k['cua']} o {100 * k['s']:.0f} cm tu dau ngon (co tay {100 * k['s_co']:.0f} cm) -> "
            + ('BAN TAY DA RA' if k['ra'] else 'ban tay con trong cua'))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('slots', nargs='+')
    ap.add_argument('--ket-qua', default=None)
    ap.add_argument('--r', type=float, default=0.08, help='ban kinh tim hat vai quanh moi diem tay (m)')
    a = ap.parse_args()
    P0, T, lab, hem, loops = luoi()
    rj = a.ket_qua or sorted(glob.glob('output/evaluation/*s42*/episodes/*/result.json'), key=os.path.getmtime)[-1]
    md = json.load(open(rj)).get('metadata', {})
    arms = md['arms_world_m']
    for sp in a.slots:
        z = np.load(sp)
        X = z['g0_pos'].astype(float)
        if len(X) != len(P0):
            sys.exit(f'{sp}: {len(X)} hat, luoi co {len(P0)}')
        print(f'=== {sp}  (khung tay: {rj})')
        for ten in ('left', 'right'):
            sh, el, wr, tp = [np.array(q) for q in arms[ten]]
            u = (el - tp) / np.linalg.norm(el - tp)
            print(f"  TAY {'TRAI' if ten == 'left' else 'PHAI'}:")
            for nhan, p in (('dau ngon', tp), ('giua ban tay', 0.5 * (tp + wr)), ('co tay', wr),
                            ('giua cang tay', 0.5 * (wr + el)), ('khuyu', el)):
                kq, nf, nb, _ = phan_loai(p, X, lab, a.r)
                print(f"    {nhan:14s}: {kq}  (hat gan: truoc {nf}, sau {nb})")
            H = X[hem]
            v = H - tp
            t = v @ u
            lat = np.linalg.norm(v - np.outer(t, u), axis=1)
            gan = (lat < 0.15) & (t > -0.25) & (t < 0.60)
            if gan.sum():
                print(f"    MEP GAU quanh tay: {int(gan.sum())} diem, sau tinh tu dau ngon: tv {np.median(t[gan]) * 100:+.1f} cm "
                      f"(min {t[gan].min() * 100:+.1f}, max {t[gan].max() * 100:+.1f}); duong (+) = gau da qua dau ngon ve phia khuyu")
            else:
                print(f"    MEP GAU khong quanh tay (diem gau gan nhat cach truc tay {lat.min() * 100:.1f} cm)")


if __name__ == '__main__':
    main()
