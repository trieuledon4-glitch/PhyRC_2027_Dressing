#!/usr/bin/env python3
"""CHI KHI PHAT TRIEN: trich tu policy.hdf5 + audit.hdf5 (1 demo) -> npz: tu the camera (world_from_optical), noi tai, base_pose,
joint_position, anh dau R0/R1 (rgb + depth), metadata human_spawn. ./run.sh python /project/cong_cu/trich_camera_demo.py <thu_muc_dataset> <ra.npz>"""
import sys, json, h5py, numpy as np
d, ra = sys.argv[1], sys.argv[2]
with h5py.File(f"{d}/policy.hdf5", "r") as P, h5py.File(f"{d}/audit.hdf5", "r") as A:
    o = P["data/demo_0/obs"]; a = A["demo_0"]
    meta = a.attrs.get("metadata_json", "{}")
    np.savez_compressed(ra, cam=a["camera_world_from_optical"][:], K=a["camera_intrinsics"][:], base=o["base_pose_world"][:],
                        jp=o["joint_position"][:], t=o["simulation_time_s"][:, 0],
                        rgb0=o["robot_0_head_rgb"][:], rgb1=o["robot_1_head_rgb"][:],
                        dep0=o["robot_0_head_depth"][:, :, :, 0], dep1=o["robot_1_head_depth"][:, :, :, 0], meta=np.array(str(meta)))
print("xong", ra)
