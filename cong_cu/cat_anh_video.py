#!/usr/bin/env python3
"""Cat anh tu 1 video mp4 (CHI KHI PHAT TRIEN; chay trong container co cv2):
  ./run.sh python /project/cong_cu/cat_anh_video.py /output/anh/lan_1111_051401/demo7_mac_ao.mp4 /output/anh/demo7_khung --moi 0.5
In so khung, fps, thoi luong; luu khung moi --moi giay vao thu muc ra (ten = giay tinh tu dau video) + 1 tam ghep tong.
"""
import argparse, os
import cv2
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('vao')
ap.add_argument('ra')
ap.add_argument('--moi', type=float, default=0.5)
ap.add_argument('--tu', type=float, default=0.0)
ap.add_argument('--den', type=float, default=1e9)
a = ap.parse_args()
cap = cv2.VideoCapture(a.vao)
fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
print(f'video {a.vao}: {n} khung, {fps:.2f} fps, {n / fps:.1f} s, {w}x{h}', flush=True)
os.makedirs(a.ra, exist_ok=True)
i, sau, luu = 0, a.tu, []
while True:
    ok, f = cap.read()
    if not ok:
        break
    ts = i / fps
    if ts >= sau - 1e-6 and ts <= a.den:
        p = os.path.join(a.ra, f'v{ts:06.2f}.png')
        cv2.imwrite(p, f)
        luu.append((ts, f))
        sau += a.moi
    i += 1
print(f'luu {len(luu)} khung vao {a.ra}', flush=True)
