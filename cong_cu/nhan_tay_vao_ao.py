#!/usr/bin/env python3
"""CHAN DOAN (dung hat ao = GT, KHONG dua vao policy): moi buoc XO -> nhan tay T/P (THAN AO / NGOAI / TREN...) + dac trung anh camera CO TAY
(chi RGB, giong policy doc duoc) de tim nguong camera phan biet 'tay da vao giua 2 lop ao'.
Dung: python3 cong_cu/nhan_tay_vao_ao.py <thu muc moc hat> <thu muc anh> [nhan]
Luu y: moc xo_NN luu CUOI buoc NN = anh B5_XO_(NN+1) (chup DAU buoc NN+1)."""
import sys, json, glob, os, io, contextlib, numpy as np
sys.path.insert(0, 'cong_cu'); from doc_png import doc_png
src = open('cong_cu/so_trang_thai_ao.py').read().split("r1 = json.load")[0]; g = {}
with contextlib.redirect_stdout(io.StringIO()):
    exec(src, g)
meta = json.load(open(glob.glob('output/evaluation/xo55h_s312_*/episodes/*/result.json')[0]))['metadata']
f_, l_, dau, arms = g['khung'](meta)


def hat(f):
    d = np.load(f); return [d[k] for k in d.files if d[k].ndim == 2 and d[k].shape[1] == 3 and d[k].shape[0] > 1000][0].astype(float)


def dac_trung(p):
    """p: anh 256x256 camera co tay. den = soc ao nguoi, da, xanh = vai ao, vang = vien gau."""
    p = p.astype(np.int16); mx, mn = p.max(-1), p.min(-1); R, G, B = p[..., 0], p[..., 1], p[..., 2]
    den = (mx < 75) & (mx - mn < 25)
    trang = (mn > 170) & (mx - mn < 30)                    # soc trang tay ao nguoi (va nen sang!) -> chi dem gan den
    xanh = (B > 120) & (B > R + 60) & (B > G + 60)
    vang = (R > 150) & (G > 130) & (B < 90)
    da = (R > 150) & (R > G + 15) & (G > B + 5) & (R - B > 40)
    # tay 'kep giua': cot co den VA co xanh ca tren lan duoi diem den
    cs = np.nonzero(den.any(0))[0]; kep = 0
    for c in cs:
        ys = np.nonzero(den[:, c])[0]; xs = np.nonzero(xanh[:, c])[0]
        if len(xs) and xs.min() < ys.min() and xs.max() > ys.max():
            kep += 1
    return dict(den=int(den.sum()), xanh=int(xanh.sum()), vang=int(vang.sum()), da=int(da.sum()), cot_kep=kep,
                den_tren=int(den[:128].sum()), den_duoi=int(den[128:].sum()))


def main():
    D, A = sys.argv[1], sys.argv[2]; nhan = sys.argv[3] if len(sys.argv) > 3 else os.path.basename(D.rstrip('/'))
    for f in sorted(glob.glob(D + '/slot_moc_xo_*.npz')):
        n = int(f[-6:-4]); im = glob.glob(f'{A}/t*_B5_XO_{n + 1:02d}.png')
        if not im:
            continue
        X = hat(f); tay = [g['D'].do_tay(X, arms[h], h)['tay_o'] for h in ('left', 'right')]
        I = doc_png(im[0]); p0, p1 = I[:, 260:516], I[:, 520:776]
        for r, (tt, p) in enumerate(((tay[0], p0), (tay[1], p1))):
            print(json.dumps(dict(lan=nhan, buoc=n, robot=r, tay='T' if r == 0 else 'P', nhan=tt, **dac_trung(p)), ensure_ascii=False))


if __name__ == '__main__':
    main()
