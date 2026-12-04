#!/usr/bin/env python3
"""CHI KHI PHAT TRIEN (KHONG dua vao policy): chup anh camera DAU 2 robot nhin ve phia nguoi o 1 seed, de kiem tra uoc_luong_nguoi().
Moi truong reset(seed) -> 2 robot QUAY TAI CHO ve phia diem nguoi danh nghia (0, 0.45) (+ lech yaw --lech do) -> dung yen -> luu npz:
  rgb (5,256,256,3), depth (5,256,256), base_pose_world (2,7), human_spawn (json) cho moi lan chup.
Chay trong container:  ./run.sh python /project/cong_cu/chup_nguoi.py --seed 43 --ra /output/nguoi/s43.npz
"""
import argparse, json, sys
from pathlib import Path

ROOT = Path('/project') if Path('/project/src/PhyRC_Sim').is_dir() else Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/PhyRC_Sim'))
sys.path.insert(0, str(ROOT / 'scripts'))

ap = argparse.ArgumentParser()
ap.add_argument('--seed', type=int, required=True)
ap.add_argument('--ra', type=Path, required=True)
ap.add_argument('--lech', type=float, nargs='*', default=[0.0, 12.0], help='chup them khi lech huong (do) so voi huong toi nguoi')
a = ap.parse_args()

import numpy as np
from Policy.environment import DressingEnv

env = DressingEnv(profile='actor_rgbd', max_episode_steps=2000)
obs, info = env.reset(seed=a.seed)
print('[CHUP] human_spawn', json.dumps(info.get('human_spawn')), flush=True)


def yaw_of(q):
    w, x, y, z = q
    return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def wrap(v):
    return float((v + np.pi) % (2 * np.pi) - np.pi)


chup = []
for lech in a.lech:
    on = 0
    for k in range(400):
        bp = np.asarray(obs['base_pose_world'], dtype=float)
        act = np.zeros((2, 9), dtype=np.float32)
        e = []
        for r in range(2):
            yt = np.arctan2(0.45 - bp[r, 1], 0.0 - bp[r, 0]) + np.radians(lech) * (1 if r == 0 else -1)
            er = wrap(yt - yaw_of(bp[r, 3:7]))
            e.append(abs(er))
            act[r, 2] = float(np.clip(2.0 * er, -0.5, 0.5))
        on = on + 1 if max(e) < 0.01 else 0
        if on >= 20:
            break
        obs, _, _, _, info = env.step(act.reshape(env.action_space.shape))
    for _ in range(10):                                  # dung yen
        obs, _, _, _, info = env.step(np.zeros(env.action_space.shape, dtype=np.float32))
    bp = np.asarray(obs['base_pose_world'], dtype=float)
    print(f'[CHUP] lech {lech:+.0f} do sau {k} buoc: de R0 ({bp[0,0]:.2f},{bp[0,1]:.2f}) yaw {np.degrees(yaw_of(bp[0,3:7])):.1f} '
          f'| R1 ({bp[1,0]:.2f},{bp[1,1]:.2f}) yaw {np.degrees(yaw_of(bp[1,3:7])):.1f}', flush=True)
    chup.append(dict(rgb=np.asarray(obs['rgb']), depth=np.asarray(obs['depth'])[..., 0], base=bp, lech=lech))

a.ra.parent.mkdir(parents=True, exist_ok=True)
np.savez_compressed(a.ra, rgb=np.stack([c['rgb'] for c in chup]), depth=np.stack([c['depth'] for c in chup]),
                    base=np.stack([c['base'] for c in chup]), lech=np.array([c['lech'] for c in chup]),
                    seed=a.seed, human_spawn=json.dumps(info.get('human_spawn')))
print('[CHUP] luu', a.ra, flush=True)
env.close() if hasattr(env, 'close') else None
