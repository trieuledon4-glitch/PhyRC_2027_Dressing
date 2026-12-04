# Bimanual Robot-Assisted Dressing in Isaac Sim — PhyRC 2027 Challenge (Phase 1)

A hand-designed, vision-based controller in which two **Stretch 4** mobile manipulators pick up a T-shirt from a randomly chosen table,
carry it to a seated manikin and dress the manikin, entirely inside NVIDIA Isaac Sim.
The policy uses only the observations allowed by the challenge rules: RGB-D images from five cameras, joint states and each robot's own base pose.

<p align="center"><img src="docs/img/final_state_seed43.jpg" width="85%"><br>
<em>Final state, seed 43: both arms through the sleeves, head through the neck opening, V-neck facing front (50/50).</em></p>

> **Tiếng Việt.** Dự án điều khiển hai robot Stretch 4 gắp áo trên bàn và mặc cho ma-nơ-canh trong mô phỏng Isaac Sim (vòng 1 PhyRC 2027).
> Với luật ban đầu (ma sát áo – người bằng 0), bài nộp đạt **50/50 điểm** khi chạy trọn bài từ giây 0 và 50/50 ở cả bốn vị trí bàn.
> Nhật ký thử nghiệm: [`docs/notes/nhat_ky_thu.md`](docs/notes/nhat_ky_thu.md).

## Results

Frictionless garment–human contact (original rules), official evaluator, 50 points maximum:

| Seed | Table | Run | Score | Points / s |
|---:|:---:|---|:---:|---:|
| 0 | 1 | full episode from t = 0 (submitted policy) | **50 / 50** | 0.3284 |
| 42 | 0 | from the "arrived at human" checkpoint | 50 / 50 | 0.3535 |
| 43 | 2 | from the "arrived at human" checkpoint | 50 / 50 | 0.3640 |
| 35 | 3 | from the "arrived at human" checkpoint | 50 / 50 | 0.3383 |

First garment–human contact happens after the checkpoint, so points/s for checkpoint runs is comparable to a full run.

<p align="center"><img src="docs/img/score_timeline_seed0.png" width="80%"><br>
<em>Total score versus simulation time for the full seed-0 episode.</em></p>

After the organisers raised the garment–human friction coefficient to 0.35 (scoring milestone of 1 Dec 2026), the same strategy dropped to 5/50.
A redesigned threading strategy (`participant/policy_ot.py`) reached 25/50 under the strict rules (pickup, all three sleeve items and the left upper arm), before the project was stopped.

## Method

<p align="center"><img src="docs/img/pipeline.png" width="95%"></p>

1. **Human pose estimation** – coloured points from both head cameras are back-projected with the pinhole model and aligned to a rigid 3D template by
   multi-start 2D ICP with a closed-form SVD step (error ≤ 1 cm / ≤ 2° over 9 seeds).
2. **Dual-arm grasp** – the head camera locates the hem corners, the gripper is placed on the hem and held still until the environment attaches the cloth;
   success is checked by counting cloth pixels between the fingers on the wrist camera.
3. **Carry, rotate and open the hem** – formation control keeps the gripper distance constant while the pair rotates; wrist angles are chosen to maximise the measured hem gap.
4. **Approach and arm threading (B2, B4, B6)** – all targets are defined in a human-centric frame, so the same plan transfers across seeds.
5. **Over-the-head and pull-down (B5)** – one robot supports the front of the shirt while the other slowly carries the neck opening over the head and lowers it.

Every state of the finite-state machine has a timeout, and the policy runs at 8–13 ms per step (limit ≈ 65 ms).

## Repository layout

| Path | Content |
|---|---|
| `participant/policy.py` | Main policy (frictionless rules) |
| `participant/policy_v2.py` | Same policy with hang-proof timeouts and camera-based search direction |
| `participant/policy_ot.py` | Policy redesigned for garment–human friction 0.35 |
| `participant/*.json` | Parameter sets: `gd5_qd_cham.json` (best, frictionless), `gd4_tranh.json` (seed-0 run), `xo12/xo14/xo25/xo53.json` (friction) |
| `participant/lam_sach_nop.py` | Builds a compact single-file submission |
| `cong_cu/` | Offline diagnostic tools, see [`cong_cu/README.md`](cong_cu/README.md) |
| `test_offline.py` | Offline regression test of the grasp logic, no simulator needed |
| `chay_moc.py`, `chay_tu_moc.sh` | Save / resume simulation checkpoints for fast iteration |
| `docs/` | Figures, competition rules; `docs/notes/` holds our experiment log and working notes |
| `src/`, `scripts/`, `config/`, `assets/` | Simulation environment provided by the organisers (RIRO Lab, Apache 2.0) |

## Running

Setup of the simulator (Docker, GPU) follows the organisers' guide in [`README_ORGANIZER.md`](README_ORGANIZER.md).

```bash
# quick checks (no simulator)
python3 -m py_compile participant/policy.py
python3 test_offline.py participant/policy.py participant/gd1_gap.json

# full evaluation with the official scorer
./run.sh python /scripts/evaluate_policy.py \
  --policy /project/participant/policy.py \
  --checkpoint /project/participant/gd5_qd_cham.json \
  --seeds 43 --seconds 900 --output /output/evaluation/demo

# friction 0.35 (rules from 1 Dec 2026)
export STRETCH4_HUMAN_CONTACT_FRICTION=0.35
```

One simulated second takes about 40–50 s of wall-clock time, so a full episode runs for several hours.

## Acknowledgements

The simulation environment, assets and evaluation scripts are provided by the PhyRC 2027 Challenge organisers ([RIRO Lab](https://github.com/rirolab/PhyRC_2027_Challenge)),
licensed under Apache 2.0 (see `LICENSE`, `NOTICE`, `THIRD_PARTY.md`). The controller in `participant/` and the tools in `cong_cu/` are our own work.
