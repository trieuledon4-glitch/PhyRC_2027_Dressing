# `cong_cu/` — offline tools

*(cong cu = "tools")*

These are small scripts we wrote while developing the policy: to measure things, check ideas and read logs.
**None of them is imported by the policy.** The submitted controller (`participant/policy*.py`) runs on its own.

> **Rule on ground truth.** Some tools read simulator-internal data. That includes garment particle positions in checkpoints (`slot_*.npz`), the true human pose, the evaluator's `samples.jsonl`/`result.json` and teleoperation recordings.
> These tools are for **diagnosis only**. Under the challenge rules, the policy may use only RGB-D images, joint states and its own base pose.
> Numbers that went into the policy come from the rules or from the camera-based human estimate.
> Tools marked **GT** below use ground-truth data.

## Running

Most tools run on the host with `python3` and need only `numpy`:

```bash
python3 cong_cu/xem_samples.py output/evaluation/<run>/episodes/<ep>/samples.jsonl
python3 cong_cu/so_trang_thai_ao.py output/states_toi/seed43/ms035/slot_<name>.npz
```

Tools that open USD assets or video (`doc_*_usd`, `doc_camera_co_tay.py`, `doc_khop_robot.py`, `cat_anh_video.py`) run inside the container. The repository is mounted read-only at `/project`, so write results to `/output/...`:

```bash
./run.sh python /project/cong_cu/doc_khop_robot.py
```

Paths and options are documented at the top of each file.

## Human pose from cameras

| File | Purpose |
|---|---|
| `diem_nguoi_camera.py` | Body keypoints in the world frame from the head cameras + `uoc_luong_nguoi()`, averaged over seeds and compared with the evaluator's body points (result stored in `docs/diem_nguoi_camera.json`) |
| `khung_nguoi_camera.py` | Human-centric frame from colour symmetry in the head images |
| `tim_vai_camera.py` | Shoulder positions from the head camera |
| `chup_nguoi.py` | Saves head-camera images at the start of an episode |
| `kiem_uoc_luong_nguoi.py` | Error of the ICP human-pose estimate against ground truth over many seeds (**GT**) |
| `tay_nguoi.py` | Arm shape from the overview/head cameras; checks whether the hand is inside the shirt |

## Garment and sleeve state (GT, diagnosis)

| File | Purpose |
|---|---|
| `so_trang_thai_ao.py` | Neck hole, hem and cuffs relative to the head and hands at a checkpoint |
| `so_ao_toi_nguoi.py` | Garment state on arrival at the human, robot run vs. teleoperation |
| `kiem_tay_khe.py` | Whether a hand lies between the two garment layers |
| `do_ong_tay.py` | Sleeve metrics (opening size, depth of the hand inside) |
| `do_cua_tay.py`, `do_cua_theo_moc.py`, `do_vong_cua.py` | Cuff-opening measurements, single checkpoint or series |
| `kiem_kep_2_lop.py` | Whether a gripper holds one or both garment layers |
| `mat_cat_tay.py` | Garment cross-section along the forearm |
| `vong_gau_tay.py` | Hem-loop topology around the arm (after Koganti et al., 2017) |
| `da_duoi_mep.py` | Skin visible below the yellow hem, as a progress signal |
| `nhan_tay_vao_ao.py`, `nhan_tay_tat_ca.py` | Label "hand in shirt" with GT and collect wrist-camera features, used to validate camera signals |
| `do_kep_tay.py` | Gripper positions relative to the hands |
| `bang_doc_tay.py` | Table of forearm-pass metrics from the B4/B5 checkpoints |
| `bang_tu_the.py` | Canonical robot poses expressed in the human frame |
| `xem_lai_vao_ao.py` | Replays the arm-entry phase of one teleoperation episode |
| `so_lech_buoc.py` | Camera points vs. ground truth, per step (debug) |

## Camera-only signals (candidates for the policy)

| File | Purpose |
|---|---|
| `ao_phu_tay_cam.py` | Is cloth covering the forearm? |
| `vai_tren_duoi_cam.py` | Is the cloth above or below the forearm? (3D fusion of two cameras) |
| `vang_kep_tay.py` | Forearm between the two yellow hem bands |
| `ngon_giua_vai_cam.py` | Fingertip position relative to the cloth plane (PCA fit) |

## Teleoperation and public demonstrations (reference only)

| File | Purpose |
|---|---|
| `cat_teleop.py`, `trich_teleop.py` | Cut / compact `policy.hdf5` and `full_teleop` recordings into small `.npz` files |
| `trich_camera_demo.py` | Camera poses from a demonstration |
| `trich_lai4.py` | Robot paths of the public `lai4` demo in the camera-estimated human frame (output saved as `docs/notes/lai4_duong_di.txt`) |
| `hoc_tu_demo.py` | Statistics from the public demonstrations |
| `do_r0_qua_dau.py` | The over-the-head segment in the public data |
| `lai_theo_song_tay.py` | Gripper paths in the frame of the forearm ridge |
| `quet_teleop.py`, `teleop_cua_tay.py`, `teleop_dong_thoi_gian.py` | Sleeve and cuff state over time in teleoperation |
| `teleop_theo_nguoi.py` | Gripper paths in the human frame |
| `ve_teleop.py` | Plots of teleoperation trajectories |

## Robot model and assets

| File | Purpose |
|---|---|
| `doc_camera_co_tay.py` | Wrist-camera intrinsics/extrinsics from the robot USD |
| `doc_khop_robot.py` | Joint names, limits and axes from the robot USD |
| `doc_luoi_usd.py` | T-shirt mesh from the USD asset |
| `luoi_ao_short.npz` | Cached shirt mesh used by the garment tools |

## Readers and plotting

| File | Purpose |
|---|---|
| `xem_samples.py` | Prints the evaluator's `samples.jsonl` as a score timeline |
| `doc_hdf5.py` | Prints the structure of an HDF5 file |
| `doc_png.py` | Minimal PNG reader (zlib + numpy, no Pillow) |
| `cat_anh_video.py` | Extracts frames from an `.mp4` |
| `ve_moc.py` | Draws the garment and arms from checkpoint files |

## Testing and packaging

| File | Purpose |
|---|---|
| `test_giu_arm.py` | Offline toy test of the arm-hold logic |
| `lam_gon_chi_gap.py` | Builds a compact grasp-only policy from `policy.py` (AST pruning) |
| `so_lenh_ban_gon.py` | Checks that the compact build outputs the same actions as the original |
