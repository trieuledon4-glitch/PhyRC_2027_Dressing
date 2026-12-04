# Cài máy mới (chuyển nguyên văn từ CLAUDE.md ngày 28/11)

## 🖥️ CÀI MÁY MỚI (ghi 12/11 từ log apt, git, run.sh – máy hiện tại `isaac-sim-vm2`)
**Máy:** GCP `g2-standard-8` (8 vCPU, 32 GB RAM, GPU **NVIDIA L4**), zone `asia-southeast1-c`, Ubuntu 22.04.5, kernel 6.8.0-gcp, đĩa 146 GB
(hiện dùng 97 GB: image Isaac 32 GB ×2 tag cùng lớp, `output/` 8.3 GB). Nên đĩa ≥ 150 GB.

**Các bước đã làm (theo `/var/log/apt/history.log`):**
1. 15/10 – Driver NVIDIA 580 (bản server, có module cho kernel GCP):
   `sudo apt-get install -y nvidia-headless-no-dkms-580-server linux-modules-nvidia-580-server-gcp` rồi `sudo apt install -y nvidia-driver-580-server`
   → `nvidia-smi` báo driver 580.178.04, CUDA 13.0.
2. 15/10 – Công cụ: `sudo apt-get install -y git curl ca-certificates gnupg python3 xauth util-linux unzip tmux`.
3. 15/10 – Docker CE từ repo Docker (`/etc/apt/sources.list.d/docker.list`): `docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin`
   (hiện 29.9.2); thêm user vào nhóm `docker` (`sudo usermod -aG docker $USER`, đăng xuất/vào lại).
4. 15/10 – NVIDIA Container Toolkit (repo `/etc/apt/sources.list.d/nvidia-container-toolkit.list`): `sudo apt-get install -y nvidia-container-toolkit`
   (1.20.1), rồi `sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker`
   → `/etc/docker/daemon.json` có runtime `nvidia` (`"path": "nvidia-container-runtime"`). FILE NGOÀI REPO đã sửa.
5. 15/10 – Desktop từ xa (không bắt buộc): `sudo apt install -y xfce4 lightdm x11vnc`. 21/10 cài lại gói docker (cùng lệnh bước 3).
   Có repo `tailscale` (tailscale 1.104.2) để truy cập riêng. 05/11 `python3-numpy`, 11/11 `zip` (công cụ dev + đóng gói nộp bài).
6. Repo: `git clone` repo của mình (origin `github.com/trieuledon4-glitch/PhyRC_2027_Challenge`, upstream ban tổ chức tới commit `447f353`),
   `git config credential.helper store` (token lưu trong `~/.git-credentials` – KHÔNG commit).
7. Theo README: `./run.sh doctor` → `./run.sh build` (image `phyrc-2027:isaac-6.0.1` 32 GB từ `nvcr.io/nvidia/isaac-sim:6.0.1`) → `./run.sh prepare`
   (chép `src/PhyRC_Sim` → `.runtime/PhyRC_Sim`, robot/người vào `.runtime/`; cache Isaac ở `cache/`).

**Chỗ đã sửa để chạy Isaac Sim / xem qua WebRTC (máy không màn hình):**
- `run.sh` (bản gốc `run.sh.bak`): thêm `./run.sh gui --stream` và `replay --stream` → không cần X11, đặt `STRETCH4_LIVESTREAM=1`, lấy IP ngoài
  từ metadata GCP (hoặc `ISAACSIM_HOST`), cổng tín hiệu **49100/TCP**, media **47998/UDP**, mount `sitecustomize/sitecustomize.py` vào container;
  `export_policy_dataset` ép `STRETCH4_LIVESTREAM=0`.
- `sitecustomize/sitecustomize.py` (bản gốc `.bak`): (a) bật extension `omni.physx.demos` khi có `import omni.physxdemos` (có sẵn từ upstream);
  (b) THÊM phần livestream WebRTC – chỉ chạy khi `STRETCH4_LIVESTREAM=1`, bọc `SimulationApp` (headless + `omni.kit.livestream.app`, streamType webrtc).
- Tường lửa GCP: mở 49100/TCP và 47998/UDP cho IP của mình (chưa kiểm lại được từ VM). Xem bằng Isaac Sim WebRTC Streaming Client.
- ⚠️ `src/PhyRC_Sim/Env_StandAlone/Teleop_TShirt_Stretch4_Env.py` trong repo ĐÃ BỊ SỬA (commit `0cf4933`, lúc thử WebRTC đầu tiên): `SimulationApp`
  ép `headless True` + `livestream 2` + **IP cứng `35.198.231.175`** + bật các extension livestream. Bản đang CHẠY THẬT là `.runtime/` (bản GỐC,
  `headless` theo `STRETCH4_HEADLESS`) vì `prepare` chạy trước khi sửa. TRÊN MÁY MỚI: trước `./run.sh prepare` phải trả file này về bản gốc
  `git checkout 447f353 -- src/PhyRC_Sim/Env_StandAlone/Teleop_TShirt_Stretch4_Env.py`, nếu không sim sẽ cố stream tới IP cũ.
  (Đây là file của ban tổ chức – CLAUDE.md cấm sửa trong lúc làm; chỉ trả về bản gốc khi cài máy.)

**Ngoài repo cần mang theo khi chuyển máy:** `output/states_toi/seed42/` (mốc – các mốc chính đã có trên GitHub bằng `git add -f`),
`output/anh` (ảnh, 5.3 GB – không có trên GitHub), `~/.git-credentials` (tạo lại token), `/etc/docker/daemon.json` (tạo lại bằng `nvidia-ctk`).
Xem video/ảnh: `cd output/anh/lan_.../video && python3 -m http.server 8765` rồi mở cổng đó (đã dùng 8765, 8774–8788).
**Kiểm tra máy mới chạy được:** `nvidia-smi` thấy L4 → `docker run --rm --gpus all ubuntu nvidia-smi` → `./run.sh doctor` → `./run.sh smoke`
→ `python3 test_offline.py participant/policy.py participant/gd1_gap.json | grep "=====\|---"` (4 dòng CAM DUOC).
- 12/11 R1 KẸP CỔ ÁO (json `b5_ck`, `participant/gd3_kep_co.json`, sao lưu `policy_1112_1604.py`; runner gửi `r_dinh` + vành lỗ cổ;
  log `output/moc/s42_moc_r1_day_1112_1604.txt`, mốc `thu_kep_co/moc_ck_xong`): A) R1 tới vành cổ (cách 3.9 cm) → kẹp → `grabbed 256 particles` lần 1 (1.5 s) ĐẠT;
  B) nâng lift1 1.13 → lỗ cổ cao hơn đỉnh đầu 17 cm ĐẠT; mang qua đầu: kẹp R1 kẹt ở trước đầu ~19 cm (arm 0.39/0.50, đế R1 tiến 15 cm), lỗ cổ dừng
  trước mặt 21 cm (áo căng giữa R1, R0 giữ gấu ĐỨNG YÊN sau lưng và 2 tay người); C) R1 hạ + thả, R0 hạ 0.198 → **30/50, 1.36 điểm/s, Neck 0**.
  Bộ chấm: CUỐI bước B (trước khi hạ, t=341.7) 2 tay ĐÃ VÀO ỐNG (T/P, phủ 0.88/0.95) – lần đầu có tay trong ống TRƯỚC khi hạ; bàn tay ra khi hạ (343.0).
  Tiếp (chưa làm): trong bước B cho R0 đi theo (lùi + hạ gấu) để áo trượt dọc tay → cổ áo qua đầu.
- 12/11 CK v2 (`participant/gd3_kep_co2.json`, sao lưu `policy_1112_1646.py`, R0 nâng max rồi đi qua đầu cùng lúc R1 kẹp cổ; log `output/moc/s42_moc_r1_day_1112_1646.txt`,
  ảnh `output/anh/lan_1112_164908/`): R0 nâng kéo CẢ ÁO ra trước – arm R1 0.32 → 0, R0 0.03 → 0.24, lỗ cổ 38 → 68 cm trước đầu; hạ chỉ tới lift0 0.81 → **5/50**. BỎ cách R1 kẹp cổ (không có trong demo).
- KIỂM TRA TAY VÀO ỐNG trên mốc cũ (do_cua, không chạy sim): trước R1 đẩy cả 2 tay CHƯA vào ống; ngay sau R1 đẩy (`moc_r1_day`) tay TRÁI đã lọt cửa tay áo,
  PHẢI chưa (cửa cách 10 cm); R0 đi 18 cm (`thu_b5_day/moc_b5_18`) CẢ 2 BÀN TAY ĐÃ RA khỏi cửa tay áo TRƯỚC khi hạ. → R1 đẩy theo demo làm đúng việc xỏ tay.
  Phương án tiếp: giữ demo (R1 đẩy), R0 chỉ qua đầu + hạ khi `[CUA]` báo cả 2 bàn tay đã ra; còn lại chỉ là cổ áo qua đầu (Neck).
- 12/11 CHỜ 2 TAY RA KHỎI CỬA TAY ÁO RỒI MỚI HẠ (sao lưu `policy_1112_1716.py`; json `b5_qd_cho_cua`, `b5_qd_cua_max` 4; `participant/gd3_qd_cua.json` = qua_dau2 + chờ;
  runner đặt `policy.cua_ra` từ `[CUA]` (CHỈ KHI PHÁT TRIỂN); log `output/moc/s42_moc_r1_day_1112_1716.txt`, mốc `thu_qd_cua/`): suốt 8 s R0 giữ áo trên đầu
  tay TRÁI KHÔNG vào cửa tay áo (cửa cách đầu ngón 8–9 cm), tay PHẢI lọt 4–7 cm, bàn tay chưa ra → hết giờ chờ vẫn hạ. CẢ 2 BÀN TAY RA chỉ trong 0.5 s đầu
  HẠ NHANH (giống demo7). 30/50 (sleeve 10.4 s, upper L/R 10.8 s), Neck 0; lỗ cổ lúc hạ 31 cm trước/−10 cm → sau hạ ~15 cm trước/−20 cm. Chờ KHÔNG giúp.
- NGUYÊN NHÂN HẠ KHI CHƯA QUA ĐẦU (lần 1716): kẹp R0 trước đầu +16 → +2 cm trong 8 s (đích −12), đế chậm dần (2 s cuối 1 cm, áo căng giữ lại);
  luật "QUA quá b5_qd_ha_t vẫn hạ" (tự thêm ở v2) ép hạ; lệnh R1 rút arm 0.10 đánh nhau với bộ giữ arm → arm R1 giật 0.15/0.06/0.14/0.02/0.18 (demo: R1 0.45 đứng yên tới cuối).
  **VIỆC NGÀY MAI (chờ người dùng ra lệnh, CHƯA chạy):** json đã chuẩn bị `participant/gd3_qd_r1giu.json` = qua_dau2 + `b5_qd_r1_arm −1` (R1 KHÔNG rút, đứng đẩy như demo)
  + `b5_qd_ha_t 20` (gần như bỏ ép hạ). Cần sửa nhỏ policy (sao lưu trước): QUA đứng yên > ~3 s mà kẹp chưa sau đỉnh đầu → in "KHONG QUA DUOC DAU", dừng, KHÔNG hạ.
  Chạy: `KIEM_TAY=1 LUU_VAO=thu_qd_r1giu ./chay_tu_moc.sh 42 moc_r1_day 45 participant/gd3_qd_r1giu.json`. Xem `[QD]` (kẹp so đầu), `[CO]` lúc hạ, arm R1, Neck.

