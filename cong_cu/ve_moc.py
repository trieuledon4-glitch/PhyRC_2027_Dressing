#!/usr/bin/env python3
"""Ve ao + tay nguoi tu cac slot_moc_*.npz (hat ao) - 2 khung/moc: tren xuong va ngang tu sau lung. Xanh ao, vang cua tay, cam gau, den tay.
python3 cong_cu/ve_moc.py RESULT_JSON OUT.png SLOT1 SLOT2 ..."""
import sys, json
import numpy as np
sys.path.insert(0, 'cong_cu'); import kiem_tay_khe as K
from ve_teleop import png, line, chu

arms = json.load(open(sys.argv[1]))['metadata']['arms_world_m']; out = sys.argv[2]
P0, Tr, lab, hem, loops = K.luoi(); od = sorted(loops, key=lambda L: P0[L, 0].mean()); cuf = np.r_[od[0], od[-1]]
cx, cy = np.mean([arms['left'][0][0], arms['right'][0][0]]), np.mean([arms['left'][0][1], arms['right'][0][1], arms['left'][3][1]])
W, S = 340, 320
tiles = []
for n, sp in enumerate(sys.argv[3:]):
    X = np.load(sp)['g0_pos'].astype(float); row = []
    for view in ('tren', 'ngang'):
        im = np.full((W, W, 3), 255, np.uint8)
        f = (lambda P: (W / 2 + (P[0] - cx) * S, W / 2 - (P[1] - cy) * S)) if view == 'tren' else (lambda P: (W / 2 - (P[0] - cx) * S, W - (P[2] - 0.55) * S))
        for idx, c in ((np.arange(len(X))[::3], (150, 160, 240)), (hem, (240, 140, 40)), (cuf, (230, 200, 0))):
            for P in X[idx]:
                x, y = f(P)
                if 0 <= x < W and 0 <= y < W:
                    im[int(y), int(x)] = c
        for h in ('left', 'right'):
            pts = [f(np.array(p)) for p in arms[h]]
            for a, b in zip(pts[:-1], pts[1:]):
                line(im, a, b, (0, 0, 0), 2)
        chu(im, 8, 8, sp.split('_')[-1].split('.')[0])
        im[:, -1] = 120; im[-1, :] = 120
        row.append(im)
    tiles.append(np.concatenate(row, 1))
png(out, np.concatenate(tiles, 0)); print(out)
