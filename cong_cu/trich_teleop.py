#!/usr/bin/env python3
"""TRICH GON 1 lan teleop (thu muc output/full_teleop/<run-id>/ gom chunk_*.npz) -> 1 file nho de gui.

Giu: thoi gian, khop + de + lenh + kep cua 2 robot o MOI frame; vi tri hat ao + nguoi + ghe moi --moi frame (mac dinh 10).
Cach dung (tren may co du lieu, chi can python3 + numpy):
    python3 trich_teleop.py output/full_teleop/<run-id> teleop_gon.npz
"""
import glob
import os
import sys

import numpy as np

ROBOT = ('links', 'joint_positions', 'joint_velocities', 'root_linear_velocity', 'root_angular_velocity',
         'controls', 'grab_cloth', 'attachment_present')


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    src, dst = sys.argv[1], sys.argv[2]
    moi = int(sys.argv[sys.argv.index('--moi') + 1]) if '--moi' in sys.argv else 10
    files = sorted(glob.glob(os.path.join(src, 'chunk_*.npz')))
    if not files:
        sys.exit(f'khong thay chunk_*.npz trong {src}')
    out = {'t': []}
    for r in ('r0', 'r1'):
        for k in ROBOT:
            out[f'{r}_{k}'] = []
    out['g0_t'], out['g0_positions'], out['human'], out['chair'] = [], [], [], []
    n = 0
    for f in files:
        try:
            d = np.load(f)
            d['stack/simulation_time_s']
        except Exception as e:
            print(f'bo qua {os.path.basename(f)}: {e}')
            continue
        t = d['stack/simulation_time_s']
        out['t'].append(t)
        for r in ('r0', 'r1'):
            for k in ROBOT:
                out[f'{r}_{k}'].append(d[f'stack/{r}_{k}'])
        for i in range(len(t)):
            if n % moi == 0:
                out['g0_t'].append(t[i])
                out['g0_positions'].append(d['stack/g0_positions'][i].astype(np.float16))
                out['human'].append(d['stack/static_Human'][i])
                out['chair'].append(d['stack/static_Chair'][i])
            n += 1
    res = {}
    for k, v in out.items():
        res[k] = np.concatenate(v) if k in ('t',) or (k.startswith('r') and k[1].isdigit()) else np.stack(v)
    np.savez_compressed(dst, **res)
    print(f'{len(files)} chunk, {n} frame, t {res["t"][0]:.2f} -> {res["t"][-1]:.2f} s, ao moi {moi} frame '
          f'({len(res["g0_t"])} lan) -> {dst} ({os.path.getsize(dst) / 1e6:.1f} MB)')


if __name__ == '__main__':
    main()
