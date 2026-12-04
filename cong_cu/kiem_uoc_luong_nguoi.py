#!/usr/bin/env python3
"""CHI KHI PHAT TRIEN: kiem uoc_luong_nguoi() cua policy tren anh da chup (cong_cu/chup_nguoi.py -> output/nguoi/s<SEED>.npz).
Vi tri THAT (chi de so, KHONG dua vao policy): khop dau neck_chain_world_m[-1] + human_spawn.yaw_deg trong result.json cac lan chay cu.
  python3 cong_cu/kiem_uoc_luong_nguoi.py participant/policy.py 42 43 44 45
"""
import glob, importlib.util, json, sys, time
import numpy as np

spec = importlib.util.spec_from_file_location('pol', sys.argv[1]); P = importlib.util.module_from_spec(spec); spec.loader.exec_module(P)
seeds = [int(s) for s in sys.argv[2:]]

THAT = {}
for f in glob.glob('output/evaluation/*/episodes/*/result.json'):
    try:
        m = json.load(open(f))['metadata']; hs = m.get('human_spawn', {})
        if hs.get('randomized') and m.get('neck_chain_world_m'):
            THAT[int(m['seed'])] = (m['neck_chain_world_m'][-1][0], m['neck_chain_world_m'][-1][1], hs['yaw_deg'])
    except Exception:
        pass

print(f"{'seed':>4} {'lech':>4} | {'uoc x':>7} {'uoc y':>6} {'uoc huong':>9} | {'that x':>7} {'that y':>6} {'huong':>6} | {'sai cm':>6} {'sai do':>6} | diem  khop  giay")
for s in seeds:
    z = np.load(f'output/nguoi/s{s}.npz')
    for c in range(len(z['lech'])):
        obs = {'rgb': z['rgb'][c], 'depth': z['depth'][c][..., None], 'base_pose_world': z['base'][c]}
        t0 = time.time(); k = P.uoc_luong_nguoi(obs); dt = time.time() - t0
        if k is None:
            print(f"{s:>4} {int(z['lech'][c]):>4} | KHONG DU DIEM"); continue
        hx, hy, ps, res, n = k
        t = THAT.get(s)
        sai = '' if t is None else f"{100 * np.hypot(hx - t[0], hy - t[1]):6.1f} {ps - t[2]:+6.1f}"
        tt = '  (khong co)          ' if t is None else f"{t[0]:+7.3f} {t[1]:6.3f} {t[2]:+6.1f}"
        print(f"{s:>4} {int(z['lech'][c]):>4} | {hx:+7.3f} {hy:6.3f} {ps:+9.1f} | {tt} | {sai} | {n:4d} {100 * res:4.1f}cm {dt:4.2f}")
