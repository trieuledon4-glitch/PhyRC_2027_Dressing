#!/usr/bin/env python3
"""Cat du lieu CONG KHAI tu policy.hdf5 cua ban lai tay -> file npz nho (CHI dung offline).
Lay moi BUOC buoc: anh rgb + depth 2 camera DAU, base_pose_world, joint_position, fingertip_position_base,
gripper_close_command, simulation_time_s. Them anh camera TONG QUAN o 20 buoc dau (luc ao chua che nguoi).
Chay trong docker (can h5py):
  docker run --rm --entrypoint bash -v $PWD:/w phyrc-2027:isaac-6.0.1 -c \
    '/isaac-sim/python.sh /w/cong_cu/cat_teleop.py /w/teleop_ban/883feb/<run>/policy.hdf5 /w/output/phan_tich/teleop_883feb.npz 10'
"""
import sys
import numpy as np
import h5py

src, out = sys.argv[1], sys.argv[2]
buoc = int(sys.argv[3]) if len(sys.argv) > 3 else 10
f = h5py.File(src, "r")
g = f["data/demo_0/obs"]
n = g["simulation_time_s"].shape[0]
idx = np.arange(0, n, buoc)
D = {}
for k in ("base_pose_world", "joint_position", "fingertip_position_base", "gripper_close_command", "simulation_time_s"):
    D[k] = np.asarray(g[k][:])                     # day du moi buoc (nho)
D["idx"] = idx
for r in (0, 1):
    D[f"r{r}_head_rgb"] = np.asarray(g[f"robot_{r}_head_rgb"][idx])
    D[f"r{r}_head_depth"] = np.asarray(g[f"robot_{r}_head_depth"][idx])[..., 0].astype(np.float16)
    D[f"r{r}_head_valid"] = np.asarray(g[f"robot_{r}_head_depth_valid"][idx])[..., 0]
k0 = idx                                       # 03/12: anh tong quan MOI anh (de kiem tay trong ao)
D["ov_idx"] = k0
D["ov_rgb"] = np.asarray(g["overview_rgb"][k0])
D["ov_depth"] = np.asarray(g["overview_depth"][k0])[..., 0]
D["ov_valid"] = np.asarray(g["overview_depth_valid"][k0])[..., 0]
np.savez_compressed(out, **D)
print("xong", out, "so buoc", n, "so anh", len(idx), "t cuoi", float(D["simulation_time_s"][-1, 0]))
