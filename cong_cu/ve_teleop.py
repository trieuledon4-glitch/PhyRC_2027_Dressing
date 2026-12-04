#!/usr/bin/env python3
"""Ve lai teleop tu teleop_gon.npz (khong can matplotlib): moi thoi diem 2 khung: NHIN TU TREN (x,y) va NHIN NGANG TU SAU LUNG (x,z; tay trai ben trai anh).
Xanh = ao, vang = 2 cua tay ao, cam = gau, den = tay nguoi (vai-khuyu-co tay-ngon), do = kep R0, xanh la = kep R1.
python3 cong_cu/ve_teleop.py teleop_ban/teleop_gon.npz teleop_ban/eval/<id>/result.json OUT.png 24 30 40 42 50 55 70 84"""
import sys, json, zlib, struct
import numpy as np
sys.path.insert(0, 'cong_cu'); import kiem_tay_khe as K

def png(path, img):
    h, w, _ = img.shape
    raw = b''.join(b'\x00' + img[i].tobytes() for i in range(h))
    def ch(t, d): return struct.pack('>I', len(d)) + t + d + struct.pack('>I', zlib.crc32(t + d) & 0xffffffff)
    open(path, 'wb').write(b'\x89PNG\r\n\x1a\n' + ch(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0)) + ch(b'IDAT', zlib.compress(raw, 6)) + ch(b'IEND', b''))

def line(im, p, q, c, r=1):
    n = int(max(abs(q[0] - p[0]), abs(q[1] - p[1]))) + 1
    for s in np.linspace(0, 1, n):
        x, y = int(p[0] + s * (q[0] - p[0])), int(p[1] + s * (q[1] - p[1]))
        im[max(0, y - r):y + r + 1, max(0, x - r):x + r + 1] = c

# chu so 3x5 de ghi thoi gian
DIG = {'0': '111101101101111', '1': '010110010010111', '2': '111001111100111', '3': '111001111001111', '4': '101101111001001',
       '5': '111100111001111', '6': '111100111101111', '7': '111001001001001', '8': '111101111101111', '9': '111101111001111',
       's': '000011100001110', ' ': '0' * 15}
def chu(im, x, y, txt, c=(0, 0, 0), k=4):
    for i, ch_ in enumerate(txt):
        b = DIG.get(ch_, DIG[' '])
        for j in range(15):
            if b[j] == '1':
                yy, xx = y + (j // 3) * k, x + i * 4 * k + (j % 3) * k
                im[yy:yy + k, xx:xx + k] = c

def main():
    d = np.load(sys.argv[1]); arms = json.load(open(sys.argv[2]))['metadata']['arms_world_m']; out = sys.argv[3]
    T = [float(x) for x in sys.argv[4:]]
    P0, Tr, lab, hem, loops = K.luoi(); od = sorted(loops, key=lambda L: P0[L, 0].mean()); cuf = np.r_[od[0], od[-1]]
    t, gt, G = d['t'], d['g0_t'], d['g0_positions']
    S, W = 3.2, 340                      # px/cm... 1 m = S*100 px
    tiles = []
    for T_ in T:
        j = int(np.argmin(abs(gt - T_))); i = int(np.argmin(abs(t - T_))); X = G[j].astype(float)
        row = []
        for view in ('tren', 'truoc'):
            im = np.full((W, W, 3), 255, np.uint8)
            if view == 'tren':                       # x phai, y len (nguoi nhin -y: hang tren = sau lung)
                f = lambda P: (W / 2 + (P[0] + 0.05) * S * 100, W / 2 - (P[1] - 0.15) * S * 100)
            else:                                    # nhin tu truoc mat (tu -y): x sang TRAI anh = trai nguoi o ben phai anh
                f = lambda P: (W / 2 - (P[0] + 0.05) * S * 100, W - (P[2] - 0.55) * S * 100)
            for idx, c in ((np.arange(len(X))[::3], (90, 110, 230)), (hem, (240, 140, 40)), (cuf, (230, 200, 0))):
                for P in X[idx]:
                    x, y = f(P)
                    if 0 <= x < W and 0 <= y < W:
                        im[int(y), int(x)] = c if c != (90, 110, 230) else im[int(y), int(x)] // 2 + np.array(c, np.uint8) // 2
            for h in ('left', 'right'):
                pts = [f(np.array(p)) for p in arms[h]]
                for a, b in zip(pts[:-1], pts[1:]):
                    line(im, a, b, (0, 0, 0), 2)
            for r, c in (('r0', (220, 0, 0)), ('r1', (0, 170, 0))):
                L = d[f'{r}_links'][i]; g = (L[49, :3] + L[51, :3]) / 2; b = L[0, :3]
                gx, gy = f(g); bx, by = f(np.r_[b[:2], 0.6 if view == 'truoc' else b[2]])
                im[max(0, int(gy) - 5):int(gy) + 6, max(0, int(gx) - 5):int(gx) + 6] = c
            chu(im, 8, 8, f'{T_:.0f}s')
            im[:, -1] = 120; im[-1, :] = 120
            row.append(im)
        tiles.append(np.concatenate(row, 1))
    png(out, np.concatenate(tiles, 0))
    print(out, len(T), 'moc')

if __name__ == "__main__":
    main()
