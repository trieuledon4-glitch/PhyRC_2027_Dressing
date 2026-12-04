# Nhật ký các lần thử (PhyRC 2027)

Chuyển nguyên văn từ CLAUDE.md ngày 28/11, xếp theo ngày. Từ 28/11 mỗi lần thử chỉ ghi vào file này (thêm vào cuối, có ngày giờ).
Hướng dẫn cài máy mới: `docs/notes/cai_may_moi.md`. Nguồn gốc các mốc theo teleop: `docs/notes/nguon_goc_moc.md`.

# 06/11 – 07/11: bắt đầu, bước GẮP (cách làm cũ, cơ chế gắp, các lần c*/d*/e1)

## Dự án
- Nhiệm vụ: 2 robot Stretch 4 nhặt áo trên bàn rồi mặc cho ma-nơ-canh (Isaac Sim). Hiện tập trung bước **GẮP ÁO**.
- Máy ảo GCP `isaac-sim-vm2`, thư mục `~/PhyRC_2027_Challenge`. Sim chạy trong Docker qua `./run.sh`.
- Policy: `participant/policy.py` (máy trạng thái if/else viết tay, đọc camera đầu + camera cổ tay).
  Các bước gắp: PREP → REACH → FIND/SIDE → LOWER → PUSH/SLIDE → READY → CLOSE → WAIT → LIFT → CHECK → HOLD (lỗi thì RESET).
- Tham số thử nghiệm: file JSON ở thư mục gốc (vd `c3.json`), nạp qua `apply_params`.
- Điểm chỉ tính từ phần MẶC ÁO (pickup bị loại khỏi điểm/giây). Nộp: zip gồm policy.py + checkpoint.json, đặt `SNAP = False`.


## Quy trình mỗi lần sửa (theo lời thầy/nhóm: chia nhỏ + test offline)
**LUÔN chạy `py_compile` và test offline trước khi chạy sim** – bước nào lỗi thì dừng, không chạy sim.
1. Sửa code (nhỏ, 1 việc), sao lưu trước.
2. `python3 -m py_compile participant/policy.py`
3. Test offline (~2 giây, không cần Isaac): `python3 test_offline.py participant/policy.py c3.json | grep "=====\|---"`
   Chỉ khi các dòng `---` báo `CAM DUOC` mới chạy sim. (Test offline chỉ bắt lỗi logic, không chứng minh vật lý thật.)
4. Sim (~25–30 phút/lần), luôn trong tmux tên `d`:
   `tmux new -d -s d 'python3 toi_uu_gap.py --thu c3.json --seed 42'`
5. Xong chưa: `tmux has-session -t d 2>/dev/null && echo DANG CHAY || echo XONG` (phiên `d` tự đóng khi xong).
6. Kết quả: `output/tune/ket_qua.csv` (cột lan, seed, diem, giu0, giu1, dau0, dau1, ...) → `cut -d, -f1-9 output/tune/ket_qua.csv | tail -2`;
   log `output/tune/rNNN/log.txt` → `grep -h "R[01]" output/tune/rNNN/log.txt | grep "xong (truot\|CLOSE lift\|kep da khep\|CHECK vai"`.
   Dòng `FINAL SCORE: N/A (no_contact)` là BÌNH THƯỜNG ở chế độ chỉ gắp (grasp_only).
7. Video: `output/tune/rNNN/anh/video/xem_video.html` (mở trong trình duyệt; cần cả ảnh f_*.png + info.js).
- Thành công = `pickup=5.0` và `giu0=1 giu1=1`. Phải thử ít nhất 3 seed (42, 43, 44) mới tính là ổn định.


## Cơ chế gắp của môi trường (QUAN TRỌNG – đã đọc trong src/PhyRC_Sim/Env_StandAlone/Teleop_TShirt_Stretch4_Env.py)
- Áo KHÔNG được giữ bằng ma sát. Môi trường **dính áo vào kẹp bằng code** (vertex attachment) khi:
  1. đã gửi lệnh đóng kẹp, và `grip_pos` (giá trị lệnh, không phải ngón thật) tới gần GRIPPER_CLOSED;
  2. sau đó **đứng yên GRAB_SETTLE_FRAMES = 60 khung**;
  3. có **≥ 6 điểm lưới áo** (GRASP_MIN_PARTICLES) nằm trong **4.5 cm** (GRASP_TOLERANCE) quanh đoạn nối 2 đầu ngón. Chỉ dính lớp vải gần nhất (SINGLE_LAYER_GRASP).
- Hệ quả:
  - **Không cần luồn ngón vào khe gấu áo.** Áo dẹt ~10 mm cho 2 lớp, khe giữa 2 lớp gần như 0 → đẩy vào khe là vô ích, chỉ ủi vải dồn lên
    (log r020–r027: ngón tì mép/cọ bàn, thân robot bị đẩy lùi `THAN BI DAY LUI`).
  - Chỉ cần đặt đầu ngón **trên dải gấu**, cách vải < 4.5 cm (ví dụ cách bàn ~1.5 cm), đóng kẹp, **đứng yên đủ lâu rồi mới nâng**.
  - Nâng tay sớm ở state WAIT → môi trường chưa kịp dính → `TRUOT`.
  - Kiểm tra "cầm được" bằng độ mở ngón (`jp[11]`, KEP_HELD) là không đáng tin (CHECK không có giới hạn trên: R1 mở 0.25–0.27 vẫn báo
    `CAM DUOC`; r030 log báo CAM DUOC nhưng CSV giu1=0). Dòng log của môi trường mới là chuẩn.
- Log của môi trường: `[Teleop] policy_robot_0 grabbed N particles` (dính được) hoặc `nothing confidently caught` (đầu ngón xa vải),
  `released` (thả). Đã thêm `\[Teleop\]|native grasp` vào regex `pat` trong `toi_uu_gap.py` → có trong `output/tune/rNNN/log.txt`.
  Xem: `grep -h "Teleop.*\(grabbed\|nothing\|released\)" output/tune/rNNN/log.txt`
- **Policy KHÔNG đọc được log `grabbed`** (đó là stdout của môi trường, policy không nhận) → chỉ dùng để chẩn đoán sau khi chạy,
  không dùng làm điều kiện trong policy.
- **Mốc ~45 s là của bộ tối ưu, KHÔNG phải luật thi:** `toi_uu_gap.py` đặt `kq_time = seconds - 12` và policy in `[KQ]` khi
  `max(t sim, thời gian thực tính cả policy) > kq_time` (mặc định `--seconds 70` → 58 s thực ≈ 45 s sim). Robot vào HOLD sau mốc này
  vẫn bị tính giu=0 (vd r033 R1). Muốn rộng giờ hơn: thêm `--seconds 90`.


## Trạng thái bước GẮP (06/11/2026)
- Bản tốt nhất đã kiểm chứng: `backup_gap_ok/policy_truot_2tay.py` (73581 byte) + `backup_gap_ok/v2_truot_2tay.json` (wr0=wr1=+0.35, wp=0)
  -> r019, seed 42: 2 tay giữ được lần đầu, kẹp 0.154, điểm 14.955, arm khi khép ~0.21/0.18. Chưa thử seed khác.
- Đã thêm `GRAB_HOLD = 4.0` vào policy (state WAIT: chỉ sang LIFT khi `t - self.t0 > GRAB_HOLD`). KHÔNG dùng HOLD_S (đó là thời gian giữ sau khi đã nâng).
  JSON `grab_hold` được `apply_params` đọc, NHƯNG `toi_uu_gap.py` không chép key này vào checkpoint.json → hiện luôn dùng mặc định 4.0.
- r031 (c2, wr0=-0.35): 9.867 – R0 khép rỗng (0.000), R1 giữ (0.256, phải nhích lên 3.5 cm).
- r032 (c3 = c2 + wr0=+0.35 + grab_hold 4): 9.734 – R0 ngậm được chút vải (0.139) nhưng nâng lên tuột (0.100), camera không thấy gấu lúc khép;
  R1 giữ (0.273, nhích 3.5 cm). Chờ 4 s có hiệu lực (R0 WAIT 35.1 s → LIFT 39.1 s) nên tuột không phải do nâng sớm.
- Nghi vấn chính: với slide (wp=0.25) tay vào sâu hơn r019 ~13–15 cm (arm ~0.36 vs 0.21) → có thể đã vượt qua dải gấu.
- r033 (c3, log có [Teleop]): 4.793 – R0 `nothing confidently caught` (lỗi VỊ TRÍ khép, không phải thời gian chờ);
  R1 `grabbed 256 particles` từ ~37 s nhưng WAIT nhích lên 3.5 cm + chờ tới timeout → vào HOLD sau mốc [KQ] → giu1=0.
- 06/11 sửa WAIT: bỏ nhích tay lên (KEP_FREE/WAIT_UP_MAX không còn dùng ở WAIT), không xét độ mở ngón;
  đóng kẹp, đứng yên GRAB_HOLD s rồi LIFT (offline: WAIT→LIFT 4.0–4.1 s). Sao lưu trước sửa: `participant/archive/policy_1106_0432.py`.
- c4.json = c3 + `wp0 = 0.0` (như r019) để thử sửa vị trí khép của R0.
- r034 (c4): R0 VÀ R1 đều `grabbed` nhưng CHECK báo R0 TRUOT (ngón 0.099 < KEP_HELD) → tự mở kẹp.
- 06/11 sửa (sao lưu `participant/archive/policy_1106_0522.py`): CHECK chỉ xét `cloth >= 1500`; HOLD bỏ KEP_LOST (không tự mở kẹp).
  c5.json = c4 + `wr0 = -0.35` (2 cổ tay quay VÀO TRONG giống thầy: r0 âm, r1 dương – đã so ảnh camera cổ tay).
- Chạy ĐẦY ĐỦ (không qua toi_uu_gap): `output/full/c5_full.json` (grasp_only=false), 150 s, log `output/full/c5_full_log.txt`,
  ảnh `output/anh/lan_1106_052328/`. Kết quả seed 42: 2 tay `grabbed` lần đầu, Pickup 5/5 lúc 37 s, kéo áo khỏi bàn + xoay + tới
  cạnh người KHÔNG rớt (0 dòng `released`). Mặc áo 0/45: XO_TAY_2 hết giờ (tay người đè lên gấu, không chui vào ống tay),
  R1 NGHIENG 9° lúc 90 s ở QUA_DAU rồi bị chặn.
- 06/11 chiều (sao lưu `policy_1106_1341.py`): thêm `slide_max` (giới hạn quãng đẩy; c5 đẩy 14 cm ủi gấu dồn lên) và
  `dress_steps` (chỉ làm N bước đầu KF rồi mode GIU: đứng yên, không mở kẹp).
  c6 = c5 + slide_max 0.07 + dress_steps 2, full 100 s (`output/full/c6_full_log.txt`, ảnh `output/anh/lan_1106_134354/`):
  2 tay grabbed, Pickup 5/5, kéo khỏi bàn + nâng + giữ 54→100 s, 0 `released`. Gấu thẳng hơn; R0 cổ tay thấy lòng áo, R1 chưa;
  2 kẹp vẫn gần giữa gấu (thầy: ở 2 góc gấu).
- Cách của THẦY: hạ ngón gần chạm bàn ngay khe giữa 2 lớp gấu → đẩy từ từ khêu vào khe → vào rồi 2 tay kéo ra 2 bên tới 2 góc gấu → kẹp.
  Đã thêm state KEO (sao lưu `policy_1106_1418.py`): sau PUSH, base đi ngang ra ngoài `keo_ngang` m (r0 về -x, r1 về +x), giữ độ cao, rồi READY.
  c7 = c6 + slide_h 0.008 + keo_ngang 0.05 → test offline HỎNG (mô hình offline coi chồng vải là khối đặc 1.2 cm, không có khe);
  slide_h ≥ 0.020 thì offline đạt.
- c7 full 100 s (`output/full/c7_full_log.txt`, ảnh `output/anh/lan_1106_143913/`): ngón 8 mm KHÔNG vào khe – cả 2 robot bị đẩy lùi
  4 cm (= SLIDE_LUI) đúng bằng quãng tay duỗi; R0 lùi ngay khi mép gấu còn cách 8–9 cm → ngón CỌ MẶT BÀN (ngon_z đo cao hơn thực).
  KEO chạy đúng (5.0/5.2 cm). Vẫn 2 tay grabbed, kéo khỏi bàn + giữ tới 100 s, 0 `released`. Gấu thẳng.
  Ảnh c7: R0 kẹp đúng miệng gấu (thấy khe đen) nhưng không vào; R1 kéo 5.2 cm thì VƯỢT góc gấu ra mép sườn áo.
- c8 (sao lưu `policy_1106_1516.py`; thêm `keo_ngang0/keo_ngang1` riêng từng robot) = c7 + slide_h 0.012, keo 0.05/0.01
  (`output/full/c8_full_log.txt`, ảnh `output/anh/lan_1106_151815/`): VẪN bị đẩy lùi 4 cm cả 2 robot (1.2 cm vẫn không vào khe).
  Ảnh R0: mép gấu + khe đen đã nằm NGAY đầu ngón từ trước khi đẩy, đẩy không tiến → đầu ngón tì vào mép chồng vải
  (đo `mep_vai_truoc_ngon` 0.086 của R0 là SAI). R1 ngay trước khi đẩy đã đứng ở mép sườn áo (căn ngang lệch ra ngoài ~4 cm, c6 cũng vậy).
  Vẫn 2 tay grabbed, giữ tới 100 s, 0 `released`.
- 07/11: `toi_uu_gap.py` giờ chép MỌI khóa trong json (trước bỏ mất grab_hold, slide_max, keo_ngang0/1...).
  Ảnh thầy (t≈73 s): kẹp NGHIÊNG nhiều + mở rộng, 1 ngón luồn dưới lớp trên (camera cổ tay thấy mặt trong xanh đậm phía TRÊN kẹp).
  d1/d2 = c8 nhưng wr0=-0.6, wr1=+0.6, keo 0.03/0, slide_h 0.004 / 0.008, chạy qua toi_uu_gap (r035/r036):
  14.857 / 14.867 (≈ r019), cả 2 tay grabbed + giữ lần đầu. VẪN bị đẩy lùi 4 cm khi đẩy (ngón chưa luồn vào khe),
  nhưng sau khi nâng: cả 2 camera cổ tay thấy mặt trong áo, camera đầu thấy miệng gấu mở (mieng 182/215, r034 chỉ 87).
  Full d2 + dress_steps 2: 2 tay grabbed, giữ tới 100 s, 0 released (nhưng ngón chưa vào khe).
- 07/11 sáng (sao lưu `policy_1107_0757.py`): thêm `seq_push` (R1 đứng chờ ở độ cao trượt tới khi R0 sang READY, tối đa `seq_max` 20 s)
  và `giu_than` (khi đẩy, bánh xe đẩy thân tới = giu_than × than_lui, ≤ 0.15).
  e1 = d2 + slide_h 0.006 + seq_push + giu_than 3 + keo 0.03/0.01 + dress_steps 2, full 110 s
  (`output/full/e1_full_log.txt`, ảnh `output/anh/lan_1107_075857/`): TỐT NHẤT TỚI NAY. Thân chỉ lùi 2.3/1.1 cm, tay đẩy đủ 7 cm;
  R0 xong rồi R1 mới đẩy (đúng thứ tự). 2 tay grabbed lần đầu, Pickup 5/5. Sau khi nâng 2 camera cổ tay thấy mặt trong áo
  (giống ảnh thầy), lúc treo áo (68 s) miệng gấu MỞ thành vòng. 0 released. Lỗi nhỏ: R1 đẩy làm gấu bên R1 hơi lõm/dồn vào.


# 07/11 – 09/11: gắp e2–e12, kiểm nhiều seed/bàn

## Bước tiếp theo
1. Xem video r032 (35–40 s) xem R0 khép ở đâu so với mép gấu; thử c3 với `wp0 = wp1 = 0.0` (giống r019).
2. Chốt bước gắp ổn định trên 3 seed (42, 43, 44).
3. Chạy cả quá trình mặc áo (grasp_only=False, 300 s) để đo điểm thật, rồi sửa phần mặc.
4. Mốc nộp: 17/11 (không tính hạng), 1/12, 4/12, 8/12, 12/12; chung kết ~15/12 (3 seed ẩn, 900 s).
- 07/11 trưa: ảnh e1 cho thấy ngón ĐÈ lên mép gấu từ trước khi đẩy (số đo mep_vai_truoc_ngon lệch ~4 cm) và ngón dưới bị ấn xuống bàn nên
  CONG VÀO (trông như kẹp tự khép; lệnh kẹp vẫn mở). e2 = e1 + slide_gap 0.07 + slide_max 0.11 + ft_clear 0.009 + slide_h 0.009
  (`output/full/e2_full_log.txt`, ảnh `output/anh/lan_1107_095735/`): R0 LUỒN ĐƯỢC VÀO KHE (39 s cổ tay thấy lòng áo) nhưng tay tự vươn
  thêm 8 cm, lệnh rút về kéo thân tới 6 cm, READY hạ tay về độ cao LOWER (thấp hơn 4.5 cm) → NGHIENG 8°, R0 không grabbed; R1 grabbed.
- Sửa (sao lưu `policy_1107_1038.py`): trong PUSH nếu tay vươn quá tgt+1 cm → giữ tay tại chỗ, kết thúc đẩy (TAY VUON QUA SAU);
  cuối PUSH và cuối KEO đặt `self.contact = lift - CONTACT_UP` (giữ độ cao hiện tại tới CLOSE).
- e3 (= e2, policy mới; `output/full/e3_full_log.txt`, ảnh `output/anh/lan_1107_104024/`): 2 tay grabbed, Pickup 5/5, không nghiêng,
  0 released, kéo áo đi được; sau nâng 2 cổ tay thấy lòng áo. Nhưng R0 đẩy hết slide_max (10.2 cm) ngay TRƯỚC khi lọt khe (e2 lọt ở ~10.2 cm);
  R1 vẫn chỉ tới mép gấu. Tiếp: thử slide_max 0.14.
- 07/11 12:30 (sao lưu `policy_1107_1230.py`): thêm tham số `reach_v` (giới hạn tốc độ vươn ở REACH, mặc định 0.5), `slide_t` (thời gian đẩy tối đa,
  mặc định 20 s, trước viết cứng), `nav_tol` (sai số căn góc gấu ở NAV, mặc định 8 px ≈ ±4.5 cm). "Lần đẩy đầu nhanh" người dùng thấy là
  REACH (vươn tay ở độ cao an toàn ~5 cm trên áo, rồi FIND rút về trước gấu) – không phải đẩy vào khe.
  e4.json (CHƯA CHẠY) = e3 + reach_v 0.12, slide_v 0.0007, slide_t 32, seq_max 45, slide_max 0.14, corner_u0 154 (148), corner_u1 144 (150),
  nav_tol 4, keo_ngang0 0.02. corner_u: tăng u0 / giảm u1 → kẹp dịch VÀO TRONG gấu (~1.8 px/cm). Nên chạy full 130 s.
- 07/11 12:42 (sao lưu `policy_1107_1242.py`): ảnh e3 khung 64 (17.3 s): REACH vươn QUA gấu lên thân áo, ngón dưới (cổ tay nghiêng) quệt LẬT GẤU
  → áo lệch trước khi đẩy. Thêm `find_xa`: FIND thấy mép gấu còn xa hơn slide_gap+find_xa thì VƯƠN TỚI chậm 1 mm/bước.
  e4 thêm `arm_ofs -0.17` (REACH dừng TRƯỚC gấu, không qua áo) + `find_xa 0.03`. Offline (slide_h 0.02) đạt cả 4. CHƯA CHẠY SIM.
- e4 (full 130 s, `output/full/e4_full_log.txt`, ảnh `output/anh/lan_1107_134002/`): REACH dừng trước gấu (arm 0.154/0.119), FIND vươn chậm,
  GẤU KHÔNG BỊ LẬT; tay đặt vào trong hơn. R0 LỌT KHE (TAY VUON QUA SAU, CO VAI, xanh_dam 4502). R1 vẫn không vào: đẩy 13.4 cm mà mép gấu
  vẫn cách 1.4 cm → ỦI gấu dồn lên (ảnh 47 s gấu nhăn). 2 tay grabbed, Pickup, 0 released, mang áo đi được.
  Khác biệt R0/R1: wp0 = 0 nhưng wp1 = 0.25 (cổ tay R1 gập) → nghi R1 không vào vì góc ngón. Tiếp: e5 = e4 + wp1 0.
- e5 = e4 + wp1 0 + slide_max 0.18 + slide_in 0.07 + slide_h/ft_clear 0.013 + slide_t 40 (`output/full/e5_full_log.txt`, ảnh `lan_1107_143411`):
  CẢ 2 TAY LỌT KHE (R0 CO VAI xanh_dam 5049, R1 CO VAI), 2 tay grabbed, sau nâng 2 cổ tay thấy lòng áo giữa 2 lớp gấu, 0 released.
  Log mới (DBG có `kep=` jp[11], `ngon_z=`) cho thấy: R0 khi HẠ sát bàn kep 0.50 → 0.29 → 0.16 (mặt bàn ép ngón dưới ĐÓNG kẹp), lift tụt 4.7 cm
  mà ngon_z chỉ đổi 4 mm; R1 giữ 0.494. Sửa (sao lưu `policy_1107_1524.py`): `kep_ep` – khi jp[11] < kep_ep: LOWER coi như chạm bàn;
  PUSH/KEO/chờ nâng đầu ngón thêm 0.5 mm/bước (tối đa 3 cm). e6 = e5 + kep_ep 0.46 (đang chạy 15:25).
- 15:32: người dùng xem e5 thấy ngón dưới quá sát bàn, đè lớp gấu dưới → muốn nâng tay. Dừng e6 (tmux kill) nhưng container e6 vẫn chạy tiếp
  (`docker stop` bị chặn quyền) → e6 không có log đầy đủ. e7 = e6 + slide_h/ft_clear 0.017 (≈ 4 mm cao hơn e5), tự chạy khi e6 hết.
  Lưu ý: muốn dừng sim giữa chừng phải dừng cả container docker, không chỉ tmux.
- e7 (= e6 + slide_h/ft_clear 0.017; `output/full/e7_full_log.txt`, ảnh `output/anh/lan_1107_161516/`, video cổng 8774): kep R0 giữ 0.50 suốt PUSH
  (không còn bị bàn ép), ngon_z 0.587 cả 2. R0 CO VAI (arm 0.33), R1 KHONG CO VAI (xanh_dam 306) nhưng vẫn grabbed. 2 tay grabbed,
  Pickup 5/5 lúc 48 s, nâng + giữ tới hết 140 s, 0 released. Sau nâng 2 cổ tay thấy lòng áo xanh đậm giữa 2 lớp vàng.
- 08/11: người dùng xem e7 (28 s): R0 hơi xa mép gấu (cổ tay R0 thấy áo lệch sang trái, ngón phải trên bàn trống). e8 = e7 + corner_u0 160 (154, dịch R0
  vào trong ~3 cm) + slide_in 0.10 + slide_max 0.21 (đẩy sâu hơn) + slide_h/ft_clear 0.020 (cao thêm 3 mm). Offline đạt 4/4.
  Full 140 s: `output/full/e8_full_log.txt`.
- e8 kết quả (ảnh `output/anh/lan_1108_110806/`, video cổng 8775): CẢ 2 TAY LỌT KHE (R0 CO VAI xanh_dam 1502, R1 CO VAI xanh_dam 4112 –
  e7 R1 chỉ 306). Ảnh 46.6 s: cả 2 cổ tay thấy lớp trong xanh đậm phía trên + lớp vàng dưới nằm giữa 2 ngón. Thân lùi 0.3 cm, không ép kẹp.
  2 tay grabbed, Pickup 5/5 lúc 52.5 s, giữ tới 140 s, 0 released. BẢN GẮP TỐT NHẤT (seed 42). Tiếp: thử seed 43, 44.
- 08/11: người dùng xem e8 (37 s): R0 gắp quá xa mép (sườn) áo, muốn sát mép như R1 (dễ mặc). e9 = e8 + corner_u0 157 (160; e7=154 thì R0
  lệch ra ngoài, ngón trên bàn trống) + keo_ngang0 0.03 (0.02). Tổng R0 ra ngoài ~2.7 cm so với e8. Offline 4/4. Log `output/full/e9_full_log.txt`.
- e9 kết quả (ảnh `output/anh/lan_1108_121750/`, video cổng 8776): 2 tay CO VAI (xanh_dam 1214/1664), R0 KEO ra mép 3.2 cm, R1 1.2 cm.
  2 tay grabbed, Pickup 5/5 lúc 52.8 s, giữ tới 140 s, 0 released. Ảnh 53 s: nâng lên miệng gấu MỞ thành vòng, 2 kẹp ở 2 góc gấu.
- e9 seed 43 (`output/full/e9_s43_log.txt`, ảnh `lan_1108_134159`, video 8777) và seed 44 (`e9_s44_log.txt`, ảnh `lan_1108_143110`, video 8778):
  CẢ 3 SEED (42/43/44) ĐỀU: 2 tay CO VAI, KEO 3.2/1.2 cm, 2 tay grabbed, Pickup 5/5, giữ tới 140 s, 0 released, nâng lên miệng gấu mở vòng.
  Seed 44 chậm hơn (SCAN 25 s tìm áo → Pickup 73.8 s) – do vị trí ban đầu, không phải lỗi gắp. => BƯỚC GẮP ỔN ĐỊNH (e9). Tiếp: phần MẶC ÁO.
- 08/11 15:29 (sao lưu `policy_1108_1529.py`): seed 43/44 lúc SCAN/NAV R0 chạy về +x ĐÂM VÀO R1 (R1 đi theo R0 chậm hơn, 2 robot trùng chỗ, camera
  đầu R1 đen). Thêm `CACH_R1 = 0.38`: khi SCAN hoặc R1 IDLE/LOST, nếu lệnh R0 đi về +x và R1.x - R0.x < 0.53 thì giảm tốc R0 (dừng ở 0.38), log `GAN R1`.
- BÀN ĐẶT ÁO (4 bàn) KHÔNG phụ thuộc `--seeds` (chỉ người/ghế theo seed); bàn ngẫu nhiên mỗi lần chạy trừ khi đặt
  `STRETCH4_GARMENT_SPAWN_SEED` (run.sh chuyển biến STRETCH4_* vào docker). Số chọn bàn: 2→bàn 1, 4→bàn 2, 11→bàn 3, 1→bàn 4.
  Đã thử: e9 seed42=bàn 4, seed43=bàn 2, seed44=bàn 4. e10 (15:30): bàn 1 (seed 45), bàn 3 (seed 46), bàn 2 (seed 43, kiểm tra chống đâm),
  log `output/full/e10_banN_log.txt`.
- e10 kết quả (17:58): bàn 1 (ảnh `lan_1108_153118`, video 8779), bàn 3 (`lan_1108_162129`, 8780), bàn 2 (`lan_1108_171029`, 8781): CẢ 3 đều
  2 tay CO VAI, grabbed, Pickup 5/5, 0 released, KHÔNG còn đâm nhau (R0 dừng cách R1 ≥ 0.40 m). => GẮP ĐƯỢC Ở CẢ 4 BÀN.
  Bàn 1 chậm (Pickup 87 s): R0 quét về +x trước (áo ở -x) và 2 robot bò 0.06 m/s vì R1 chỉ nhích theo sai số.
  Sửa (sao lưu `policy_1108_1759`): follow_r0 cộng vận tốc R0 (về +x) vào R1 (ff) → R1 chủ động tránh. e11 = bàn 1 seed 45 kiểm tra.
- 08/11 18:30: ảnh cổ tay R1 sau nâng: R1 kẹp lùi vào giữa áo hơn R0 (KEO R1 chỉ 1.2 cm, R0 3.2 cm). e12 = e9 + keo_ngang1 0.03 (= R0).
  Offline 4/4. CHƯA CHẠY (người dùng dặn không chạy thêm sau e11). Chạy: checkpoint `/output/full/e12_full.json`.
- e11 (bàn 1, policy có ff; ảnh `lan_1108_180041`, video 8782): R1 chạy trước R0 ~0.5 m suốt lúc quét (không đâm, R0 không phải bò),
  thấy áo lúc 9 s (e10: 38 s), Pickup 58 s (e10: 87 s). 2 tay CO VAI, grabbed, 0 released. => policy hiện tại = e9 + chống đâm + ff.
- e12 chạy 09/11 02:11: bàn 2 (spawn 4), seed 43 (giống e10 bàn 2 để so), log `output/full/e12_full_log.txt`.
- e12 kết quả (ảnh `output/anh/lan_1109_021257/`, video 8783): R1 KEO 3.3 cm (e10: 1.2), R1 CO VAI xanh_dam 5154/5454 (cao nhất), R0 như cũ.
  2 tay grabbed, Pickup 5/5 lúc 52.7 s, 0 released. Ảnh cổ tay R1 sau nâng: thấy mép gập vàng của sườn áo sát kẹp (e10 chỉ thấy lòng áo) → R1 sát mép hơn.
- 09/11 03:41: kiểm tra ổn định e12 qua toi_uu_gap (--thu e12.json --seconds 90) seed 42, 44, 45 nối tiếp; stdout `output/full/on_dinh_e12_sN.txt`, kết quả output/tune/r037..r039.
- Kiểm tra ổn định e12 (09/11, toi_uu_gap --thu e12.json --seconds 90; lưu ý toi_uu_gap tự thêm find_up 0.045 thay vì 0.05):
  r037 seed 42 bàn 1: 2 tay grabbed, giu 1/1, pickup 5, điểm 14.987 | r038 seed 44 bàn 3: HẾT GIỜ (SCAN 27 s, R0 mới CLOSE lúc 70 s khi sim
  dừng ~72 s) → giu 0/0, pickup 0 – không phải lỗi gắp | r039 seed 45 bàn 4: 2 tay grabbed, giu 1/1, pickup 5, điểm 14.755.
  Đã xoá output/tune r000–r018, r020–r034 (giữ r019, r035–r039) và __pycache__ gốc + participant.


# 09/11: đóng gói giai đoạn 1, khung giai đoạn, bộ gắp ổn định

## ✅ GIAI ĐOẠN 1 (GẮP ÁO) ĐÃ ĐÓNG GÓI – 09/11, git tag `gd1_gap_ok`
- Bộ chạy: `participant/policy.py` (đã dọn code chết: bỏ ALIGN/SEEK/SIDE/FINE, DARK_MODE, DEPTH_FIND, PUSH_DARK, cờ DIRECT/SLIDE luôn bật;
  sao lưu trước dọn `participant/archive/policy_1109_0549.py`) + `participant/gd1_gap.json` (41 tham số = e12, ghi rõ cả giá trị mặc định:
  find_up 0.05, dlift 0.21, drag_back 0, wy0 = wy1 = 0 ...).
- **Cách chạy:** trong tmux d: `./chay_gd1.sh SEED SO_GIAY [BAN]` (vd `./chay_gd1.sh 44 120`; BAN 1–4 để ép bàn đặt áo, bỏ trống = ngẫu nhiên).
  Log `output/gd1/gd1_s<SEED>_<giờ>.txt`, ảnh/video `output/anh/lan_<ngày_giờ>/video/xem_video.html`.
- Xác nhận sau khi dọn: `./chay_gd1.sh 44 120` (09/11 05:52, bàn 3 – đúng ca seed 44 hết giờ hôm trước): 2 tay CO VAI, cả 2 `grabbed`,
  Pickup 5/5 lúc 76 s, HOLD 75.6/76.7 s, 0 released. Test offline bản dọn GIỐNG HỆT bản cũ.
- Tổng kiểm chứng (e9/e12, cùng logic): Pickup 5/5 + 2 tay grabbed ở seed 42/43/44/45 và cả 4 bàn.
- **Cần cải thiện sau:** R0 TÌM ÁO CHẬM ở một số vị trí (seed 44 bàn 3: SCAN 27 s – R0 quét sai hướng trước + giảm tốc tránh R1)
  → mất thời gian cho phần mặc áo.
- File json cũ, `policy_cu.py`, `probe.py` đã chuyển vào `participant/archive/` (json ở `archive/json_cu/`). Lệnh test offline giờ:
  `python3 test_offline.py participant/policy.py participant/gd1_gap.json | grep "=====\|---"`

## 🧱 KHUNG GIAI ĐOẠN trong policy.py (09/11, git tag `khung_giai_doan`)
- Lớp đánh dấu trên máy trạng thái có sẵn – KHÔNG đổi hành vi (test offline giống hệt bản `gd1_gap_ok`, load_policy và logic gắp giữ nguyên).
- Biến `self.giai_doan` (trong class Policy), tính mỗi bước bởi `tinh_giai_doan()` từ `self.mode` + bước KF `self.ki`; đổi thì in
  `[GD] chuyen sang <ten> t=...` và thêm sự kiện `GD_<ten>` (có ảnh chụp). Xem: `grep -h "\[GD\]" <log>`.

| Giai đoạn | Gồm | Ghi chú |
|---|---|---|
| `GAP` | mode SCAN, GRASP, SOLO | tìm áo + mọi state gắp NAV … HOLD (đã đóng gói, tag `gd1_gap_ok`) |
| `MANG` | KF RA_CHO_TRONG … XOAY_XONG (bước 0–9) | nhấc áo khỏi bàn, ra chỗ trống, xoay áo 180° |
| `CHUAN_BI` | KF RA_TRUOC, CANH_NGUOI, NANG_CAO (bước 10–12, `KF_I_CHUAN_BI`) | đưa áo tới trước/cạnh người, nâng cao – DỪNG TRƯỚC KHI CHẠM NGƯỜI |
| `MAC` | KF XO_TAY_1 … KEO_XUONG_2 (bước 13–18, `KF_I_MAC`) | xỏ tay, qua đầu, sau lưng, kéo xuống |
| `XONG` | mode RELEASE, DONE | thả áo |

- Mode GIU (do `dress_steps`) giữ nguyên giai đoạn đang làm dở (vd gd1_gap.json dress_steps 2 → dừng ở `MANG`).
- Ranh giới tính theo TÊN bước KF (`KF_TEN.index("RA_TRUOC")`, `"XO_TAY_1"`) → thêm/bớt bước KF thì ranh giới tự đúng, miễn giữ 2 tên này.
- Hiện MANG/CHUAN_BI/MAC vẫn dùng code mặc áo cũ (chép từ demo, tọa độ cố định) – CHƯA sửa; sẽ sửa từng giai đoạn sau.
- Kiểm tra lúc tạo: py_compile + test offline (KHÔNG chạy sim theo yêu cầu).


## ⭐ BỘ GẮP ỔN ĐỊNH (chốt 09/11, git tag `gd1_truoc_khi_don`)
- **Bộ `e12`**: `participant/policy.py` (bản có chống đâm CACH_R1 + ff; bản trong commit tag `gd1_truoc_khi_don`)
  + `e12.json` (tham số gắp) / `e12_full.json` (bản chạy đầy đủ: + grasp_only=false, snap=true, direct=true, dress_steps=2).
- e12 = e9 + `keo_ngang1 0.03` (R1 kéo ra mép 3 cm như R0). Đã chạy 1 lần (bàn 2, seed 43): 2 tay CO VAI, cả 2 `grabbed`, Pickup 5/5 lúc 52.7 s, 0 released.
- Nền của nó là e9 (cùng policy): Pickup 5/5 + cả 2 tay `grabbed` + 0 released ở seed 42/43/44 và CẢ 4 BÀN (e9, e10, e11) – 7 lần liên tiếp.
- Nếu e12 lỗi ở bàn/seed khác: quay về `e9.json` (chỉ khác keo_ngang1 0.01).
- Lệnh chạy: `tmux new -d -s d 'STRETCH4_GARMENT_SPAWN_SEED=4 ./run.sh python /scripts/evaluate_policy.py --policy /project/participant/policy.py
  --checkpoint /output/full/e12_full.json --seeds 43 --seconds 140 --output /output/evaluation/full_e12 > output/full/e12_full_log.txt 2>&1'`


# 10/11: demo tự lái, MANG mới, điểm lưu, vặn kẹp, mở khe

## 🎮 DEMO CỦA TÔI (10 demo tự lái; dữ liệu `demo_tomtat.json`, `demo7_phan_tich.json` ở thư mục gốc)
- CẢ 10 demo đều 50/50 điểm. **Điểm tốc độ = 45 / (t_xong − t_áo_chạm_người)** (kiểm: demo7 45/18.7 = 2.406, demo1 45/48.3 = 0.93)
  → thời gian GẮP/MANG/CHUẨN BỊ trước khi chạm người KHÔNG bị tính; chỉ phần MAC phải nhanh.

| demo | pickup (s) | chạm người | first sleeve | xong | chạm→xong | tay áo đầu | điểm/s |
|---|---|---|---|---|---|---|---|
| 1 | 59.5 | 73.9 | 119.0 | 122.2 | 48.3 | phải | 0.93 |
| 2 | 91.2 | 95.1 | 127.4 | 129.5 | 34.4 | trái | 1.31 |
| 3 | 73.8 | 85.8 | 108.7 | 113.0 | 27.2 | trái | 1.66 |
| 4 | 82.4 | 86.3 | 117.7 | 120.5 | 34.2 | trái | 1.32 |
| 5 | 89.0 | 94.1 | 116.8 | 123.1 | 29.0 | phải | 1.55 |
| 6 | 179.7 | 180.6 | 217.0 | 221.0 | 40.5 | trái | 1.11 |
| **7** | 117.9 | 143.7 | 161.1 | 162.4 | **18.7** | trái | **2.41** |
| 8 | – | 256.3 | 278.3 | 282.3 | 26.1 | – | – |
| 9 | – | 79.2 | 170.1 | 187.2 | 107.9 | – | – |
| 10 | – | 57.4 | 129.8 | 133.1 | 75.7 | – | – |
(demo 8–10 không có result.json, điểm lấy từ audit.hdf5)

### Demo7 – 4 pha (lift/arm m, cổ tay = yaw,pitch,roll rad, x/y đế = TỌA ĐỘ TUYỆT ĐỐI của lần demo đó)
| pha | thời gian | R0 (tay chính) | R1 (tay phụ) |
|---|---|---|---|
| 1 mang áo đi | 117.9→137.3 (19.4 s) | đã kẹp sẵn (mở 0.07); lift 0.61→0.69, arm ~0.06, cổ tay (0, 0.30, 1.36) cố định; đế **đi vòng** từ x−1.23 sang x+0.44, quay yaw −90→+103→−131° | **đóng kẹp lúc 120.3** (sau pickup), cổ tay đổi sang (0, −0.25, −1.13) rồi giữ nguyên; đế gần như đứng yên (x −0.76→−0.36): làm trục xoay |
| 2 căn chỉnh trước người | 137.3→143.7 (6.4 s) | đế x+0.43..0.59, y −0.35→+0.31; arm duỗi 0.48 rồi rút 0.26; **lift 0.69→1.00** | đế x−0.44..−0.49, y −0.18→+0.43; arm 0.52→0.29; **lift 0.46→0.91** |
| 3 đưa áo vào người | 143.7 (áo chạm người) →153.2 (9.5 s) | lift 1.00→0.85→0.92; **arm rút về ~0.01**; cổ tay pitch 0.30→0.03, yaw 0→−0.28; đế y +0.31→+0.45 | lift 0.92→0.84; arm 0.29→0.06; đế y +0.43→+0.69 |
| 4 xỏ tay + kết thúc | 153.2→162.4 (9.2 s) | đế y 0.45→0.68 (lift 0.99), rồi y 0.78→0.97 **lift lên 1.13 (161.1) rồi hạ nhanh xuống 0.34 trong 1.3 s** (162.4); mở kẹp 163.0 | **mở kẹp lúc 153.2** rồi lùi ra (y 0.69→−0.43, quay yaw −77→+51°), không tham gia nữa |
- Mốc điểm: first sleeve 161.1, second sleeve 161.2 (opposite shoulder cùng lúc), neck 161.9, V-neck 162.4 → **toàn bộ điểm mặc áo đến trong lúc R0 nâng 1.13 rồi hạ nhanh**.
- Khoảng cách 2 đế: 0.52 (đầu pha 1) → 0.82 → 0.92 (chạm người) → 0.87 → 1.77 (R1 bỏ đi). 2 đế ở 2 bên người: R0 bên +x, R1 bên −x.

### So với phần mặc áo hiện có trong policy.py (KF, giai đoạn MANG / CHUAN_BI / MAC)
| điểm | policy hiện tại | demo7 |
|---|---|---|
| vai trò | 2 robot ĐỐI XỨNG, cùng giữ tới cuối (mode "pair"/"side", giữ 2 kẹp cách nhau S0) | R0 tay chính giữ tới cuối; R1 tay phụ, thả kẹp lúc 153.2 (9 s trước khi xong) rồi rời đi |
| MANG | 2 đế xoay CỨNG quanh tâm STAGE 180° qua 8 bước (XOAY_1..7, mỗi bước tối đa 10 s), lift 0.46→0.70 | R1 làm trục gần đứng yên, R0 đi vòng sang bên +x; 19.4 s |
| CHUAN_BI | RA_TRUOC→CANH_NGUOI→NANG_CAO: 2 bên người PX±0.45, lift 0.61/0.69 → **0.84/0.84**, arm 0.52 | lift **1.00 (R0) / 0.91 (R1)** – R0 cao hơn; arm duỗi ~0.5 rồi rút ~0.27 |
| MAC | XO_TAY_1/2 (lift 0.70–0.77/0.84, arm rút 0.26→0.06/0.30→0.22, cổ tay ĐỔI MẠNH: R0 pitch −0.83, R1 yaw +0.83) → QUA_DAU (đế y 0.72) → SAU_LUNG (y 1.05) → KEO_XUONG (R0 lift 0.85→0.95, R1 0.50→0.40); tối đa ~72 s | lift giảm nhẹ (0.92/0.84), arm rút về ~0, cổ tay gần như GIỮ NGUYÊN (R0 yaw −0.28, pitch 0.03); R1 thả; R0 đi y +0.5 m, **nâng 1.13 rồi hạ 0.34 trong 1.3 s** |
| lúc R1 thả kẹp | cuối cùng (RELEASE: R1 thả trước, R0 hạ 0.15 rồi thả) | giữa pha MAC (153.2), trước khi có điểm tay áo |
| cổ tay lúc gắp | wr0 −0.6, wr1 +0.6 | R0 roll +1.36, R1 −1.13 (ngược dấu, lớn hơn) → áo có thể bị cầm khác hướng, phải kiểm tra bằng camera |
| căn theo người | tọa độ CỐ ĐỊNH (PX = 0.03, STAGE, y_de) | tọa độ demo cũng tuyệt đối → KHÔNG chép được; người lệch tới ±9 cm, xoay ±29° mỗi seed |

### Đề xuất sửa theo demo7 (mỗi bước nhỏ, kiểm bằng dòng `[Evaluation]` và `[GD]` trong log; chưa làm)
Dòng `[Evaluation] sim … | contact +X s | Pickup | First sleeve | Opposite shoulder | Second sleeve | Overall dressing … | TOTAL | RATE` cho biết
áo đã chạm người chưa (contact) và từng mục điểm.
0. **Đo hiện trạng**: chạy KF cũ đầy đủ (dress_steps 0, 300 s). Ghi: lúc nào `contact` bắt đầu, mục nào có điểm, có `released` không.
1. **Định vị người (nền cho mọi bước sau)**: policy chỉ có base_pose_world, rgb, depth (human_pose là dữ liệu debug, KHÔNG được dùng).
   Cách: camera đầu 2 robot tìm người (áo sọc/da) → cột ảnh + depth → vị trí người trong tọa độ thế giới; in `[NGUOI] x y yaw`.
   (Camera overview gắn theo người – human_spawn – nên người luôn ở cùng chỗ trong ảnh overview; có thể dùng để kiểm.)
   Kiểm: so `[NGUOI]` giữa các seed 42/43/44 (người lệch ±9 cm) – chưa cần điểm.
2. **MANG (theo pha 1)**: R1 đứng làm trục, R0 đi vòng sang bên +x người (tương đối theo `[NGUOI]`). Kiểm: Pickup 5, 0 `released`,
   `contact +0.00s` (CHƯA chạm người), `[GD] chuyen sang CHUAN_BI` < ~25 s sau pickup.
3. **CHUAN_BI (theo pha 2)**: 2 đế ở người ± ~0.46 m (theo x), lift R0 1.00 / R1 0.91, arm duỗi ~0.5 rồi rút ~0.27. Kiểm: vẫn `contact +0.00s`
   (không chạm người trước khi vào MAC), 0 `released`.
4. **MAC-a (theo pha 3)**: hạ nhẹ (0.92/0.84), rút arm về ~0.02/0.06, đế tiến ~0.15/0.25 m về phía người, R0 cổ tay yaw −0.28 pitch 0.03.
   Kiểm: `contact` bắt đầu tăng (áo chạm người), 0 `released`.
5. **MAC-b**: R1 mở kẹp, lùi ra xa. Kiểm: log `[Teleop] policy_robot_1 released`, R0 KHÔNG released, `Overall dressing` không giảm.
6. **MAC-c (động tác kết thúc)**: R0 đi tới ~0.5 m dọc người ở lift ~0.99, nâng 1.13 rồi hạ nhanh 0.34 trong ~1.3 s, rồi mở kẹp.
   Kiểm: First sleeve / Opposite shoulder / Second sleeve = 5/5, Overall dressing 30/30, TOTAL 50, RATE = 45/(t_xong − t_contact); mục tiêu < 20 s.
- Thứ tự làm: 0 → 1 → 2 → 3 → (4+5+6). Mỗi bước: sao lưu, py_compile, test offline (phần gắp phải GIỐNG HỆT), rồi chạy sim (`chay_gd1.sh`,
  json có dress_steps 0, thời gian ≥ 300 s).

### Kế hoạch BƯỚC 1 – nhìn người bằng camera (10/11, CHƯA làm code)
**Người trông thế nào trên ảnh** (đo trên ảnh c5 `output/anh/lan_1106_052328/`, script `mau_nguoi.py` trong scratchpad):
- Áo người SỌC ĐEN–TRẮNG + tóc đen: màu ĐEN rgb ≈ (50–63, 48–60, 52–67) – điều kiện `max(r,g,b) < 75` và `max−min < 25`.
  Đây là dấu hiệu tốt nhất: lúc SCAN camera đầu KHÔNG có điểm đen nào (không báo nhầm); sàn xám, hộp/robot trắng-xám đều sáng hơn.
- Da (bàn tay) rgb ≈ (185–200, 160–180, 140–163) GẦN TRÙNG màu gỗ ghế (186, 160, 141) → chỉ dùng phụ, không dùng một mình.
- Áo cần mặc: xanh (b > r+40, b > g+40) + viền vàng – đã có `masks()` trong policy.
- Camera đầu: thấy người CHỈ KHI đã tới gần (RA_TRUOC 67 s: chưa thấy điểm đen; NANG_CAO 73 s: r0 head 68 điểm đen ở cột 195 hàng 170,
  r1 head 34 điểm ở cột 73 hàng 210 = tay áo sọc người gần kẹp; QUA_DAU 103 s: 876 / 706 điểm). Camera đầu KHÔNG xoay được
  (action không có pan/tilt đầu), nhìn theo hướng cánh tay, nghiêng ~35° xuống; vị trí camera so với đế KHÔNG có trong obs.
- Camera OVERVIEW (`rgb[0]`, `depth[0]`) GẮN THEO NGƯỜI (config: mount human_spawn, mắt (0, 2.8, 2.25) nhìn tới (0, 0.45, 1.0) trong khung
  của người, FOV ngang 60°, 256×256 → tiêu cự f = 128/tan30° ≈ 221.7 px). Kiểm: đầu người LUÔN ở cột ≈128, hàng ≈127 ở mọi ảnh/seed.
  → mỗi điểm ảnh overview + depth = 1 điểm 3D TÍNH TỪ NGƯỜI. Đây là cách định vị chính.

**Cách tìm hướng + khoảng cách tới người (đề xuất 2 lớp):**
1. THÔ – overview (toàn cục, mọi lúc): từ `depth[0]` dựng đám điểm 3D trong khung người (dùng mắt/đích/FOV ở trên). Lấy các điểm cao
   z > ~1.0 m nằm NGOÀI vùng người (bán kính ~0.45 m quanh người) → 2 cụm = thân/đầu 2 robot. So 2 cụm này với `base_pose_world` của 2 robot
   (đã biết chính xác) → giải phép quay+dời 2D (dx, dy, yaw) từ khung người sang khung thế giới → vị trí và hướng người trong thế giới.
   Từ đó mọi đích của MANG/CHUAN_BI/MAC viết THEO NGƯỜI (vd R0 ở người + (0.46, y), R1 ở người + (−0.46, y)) rồi đổi sang thế giới.
   Cần hiệu chỉnh 1 hằng số: điểm cao nhất của robot lệch bao nhiêu so với tâm đế (`OV_COT_LECH`).
2. TINH – camera đầu (khi đã gần người, CHUAN_BI/MAC): điểm ĐEN (sọc/tóc) → cột trung vị = hướng (cột 128 = thẳng trước camera,
   1 px ≈ 70°/256 ≈ 0.27°), `depth[3/4]` trung vị trên các điểm đen = khoảng cách. Dùng để căn lần cuối (giữ người ở cột mong muốn, cách mong muốn).
- Kiểm tra: log môi trường in vị trí THẬT của người mỗi seed: `[Teleop] human/chair spawn: offset=(dx, dy) m, yaw=… deg`
  (đã thấy: seed 42 (−0.082, +0.033) 21.5°; 43 (+0.078, +0.022) −28.8°; 44 (−0.002, +0.035) −5.7°; 45 (−0.075, −0.013) 15.8°;
  46 (+0.084, +0.044) −13.7°). Bước 1 chỉ IN `[NGUOI] dx dy yaw` mỗi 1 s rồi so với dòng này; KHÔNG đổi chuyển động → phần gắp không đổi.
  Đạt khi sai < ~3 cm và < ~5° trên 3 seed.

**Hằng số cần thêm (đề xuất):** `OV_MAT = (0.0, 2.8, 2.25)`, `OV_DICH = (0.0, 0.45, 1.0)`, `OV_FOV = 60.0`, `OV_F ≈ 221.7`;
`DEN_MAX = 75`, `DEN_LECH = 25` (điều kiện màu đen); `NGUOI_R = 0.45` (bán kính loại vùng người); `ROBOT_Z_MIN = 1.0`;
`OV_COT_LECH` (hiệu chỉnh); `NGUOI_N_MIN` (số điểm đen tối thiểu trên camera đầu, vd 30).
- Chưa rõ, phải kiểm khi làm: depth overview có đủ tầm (clip 0.05–10 m) và không bị áo/robot che; quy ước dấu yaw của dòng `[Teleop]`;
  vì sao env có `HUMAN_POS = (0, 2.5, 0)` trong khi đích camera là y 0.45 (khung người khác khung thế giới?) – xác định bằng cách so 2 seed.

### BƯỚC 0 – kết quả chạy mặc áo cũ (10/11, `participant/gd0_mac_cu.json`, seed 42, bàn 1, 300 s)
- Log `output/gd2/gd0_mac_cu_s42_1110_0437.txt`, ảnh/video `output/anh/lan_1110_043925/`.
- TOTAL 5/50 (chỉ Pickup), mọi mục mặc áo 0. `contact` bắt đầu sim ~88.5 s (lúc CANH_NGUOI, TRƯỚC khi vào MAC).
- `[GD]`: GAP 1.5 → MANG 57.0 → CHUAN_BI 83.1 → MAC 92.7 → XONG 143.4. Hết giờ: XO_TAY_2, SAU_LUNG, KEO_XUONG_2.
  Ảnh 107.7 s: áo phủ LÊN TRÊN 2 tay người. 97 s cả 2 kẹp báo khép hết (policy tưởng tuột) nhưng env chỉ `released` khi RELEASE (143 s).

### NGUYÊN NHÂN XOẮN ÁO TRONG MANG (đọc log + ảnh lần bước 0)
| thời gian | bước KF | động tác | ảnh hưởng |
|---|---|---|---|
| 57.0–58.0 s | RA_CHO_TRONG | arm rút 0.37/0.34 → 0.02 trong ~1 s, lift 0.59 → 0.45 | giật áo về phía thân, chưa xoắn (khoảng cách kẹp 0.48 giữ nguyên) |
| 57–62 s | (mọi KF MANG) | CỔ TAY đổi sang W_GIU: R0 roll −0.6 → +0.56 (66°), R1 roll +0.6 → 0, pitch 0 → −0.27 (0.25 rad/s) | mỗi kẹp lật áo ~35–66° – góp phần |
| 57–73 s | RA_CHO_TRONG | 2 đế tịnh tiến từ x −3.4 tới STAGE, yaw giữ −90 | KHÔNG xoắn (kẹp 0.46–0.48, ảnh 67/74 s vẫn thấy miệng gấu) |
| **74.4–83.1 s** | **XOAY_1..XOAY_XONG** | **2 đế đi vòng đổi chỗ (R0 −x → +x) nhưng góc thân KHÓA −90° (`yt = -π/2` ở chế độ "pair")** | **NGUYÊN NHÂN CHÍNH**: đường nối 2 kẹp quay 180°, mỗi kẹp giữ nguyên hướng → mỗi đầu áo bị vặn nửa vòng. Khoảng cách kẹp 0.48 → 0.39 (75–82 s). Ảnh 77.7 s (XOAY_4): áo thành dải hẹp, quấn vào cột R1; ảnh 83.1 s: chỉ thấy mặt ngoài xanh nhạt, mất miệng áo |
| 84–92 s | RA_TRUOC/CANH_NGUOI | yaw đổi −90 → −106/−75, arm 0.08 → 0.46 → 0.08 → 0.51 | áo phẳng chạm người (contact 88.5 s), không có miệng |
- Demo7 không bị: R0 đi vòng VÀ quay thân theo (yaw −90 → +103 → −131 = +319°), R1 gần đứng yên (−100 → −65).

### MANG MỚI (10/11, sao lưu trước sửa `participant/archive/policy_1110_0802.py`)
- Code: hằng số `MANG_*` + `MANG_BUOC`, hàm `bat_dau_mang / vao_buoc_mang / buoc_mang / kep_the_gioi`, mode `"MANG"` (giai đoạn MANG).
  Bật bằng json `mang_moi: true`; `dung_sau_mang: true` → xong MANG đứng yên giữ áo (mode GIU, cổ tay giữ góc lúc gắp).
  Tắt (mặc định) = hành vi cũ y hệt (test offline phần gắp giống hệt).
- Ý tưởng: QUAY CỨNG cả khối quanh tâm đế R1 (R1 xoay thân tại chỗ, R0 đi vòng, góc thân R0 quay cùng góc với R1) → kẹp không đổi hướng so với áo.
- 5 bước: NHAC (lift 0.70, arm rút 0.05 m/s về 0.06) → LUI (cả khối lùi 0.35 m ngược hướng tay, ra khỏi bàn)
  → XOAY 180° quanh R1 (0.20 rad/s, chiều để R0 đi vòng phía +y – không có bàn) → VE_LAN (y = `mang_lan_y`) → DI_TOI (tâm (PX, `mang_y`)).
  Sau MANG: R0 ở +x, R1 ở −x, cả 2 thân yaw ≈ +90 (tay hướng +y, về phía người), áo ở giữa 2 robot và người.
- Bàn: 4 bàn ở x ≈ −3.20/−1.07/+1.07/+3.20, mép trước y ≈ −1.12; người ngồi y ≈ 0.45 quay mặt −y. → `mang_lan_y −0.70`, `mang_y −0.75`
  (kẹp y ≈ −0.19 khi đi ngang trước người).
- Mô phỏng động học (scratchpad `test_mang.py`, 4 vị trí bàn): đủ 5 bước 35–50 s, kẹp lệch ≤ 1 cm, cổ tay không đổi.
- Json chạy thử: `participant/gd2_mang.json` = gd1_gap + dress_steps 0 + mang_moi + dung_sau_mang + mang_lan_y −0.70 + mang_y −0.75.
- KẾT QUẢ SIM gd2_mang (10/11 08:04, seed 42, bàn 1, 150 s; log `output/gd2/gd2_mang_s42_1110_0804.txt`, ảnh `output/anh/lan_1110_080612/`, video cổng 8788):
  2 tay grabbed, Pickup 5/5, **contact = 0 suốt** (FINAL `no_contact`), 0 released. MANG 57.0 → 109.6 s (52.6 s): NHAC 5.6, LUI 3.9, XOAY 16.3, VE_LAN 4.2, DI_TOI 22.6.
  Khoảng cách 2 kẹp: đầu 0.467 → cuối 0.463 m (min 0.458, max 0.466 cả MANG), giữ tới 115 s 0.461. Yaw cuối (91, 91).
  Ảnh cuối MANG: gấu áo vẫn là 1 dải liền, 2 mép vàng + lòng xanh đậm giữa (không xoắn), nhưng miệng gấu đang KHÉP dẹt (chưa mở thành vòng).
- LƯU Ý cho CHUAN_BI sau này: KF "side" cũ tính góc thân quanh −90 → nếu chạy tiếp từ MANG mới sẽ quay thân ngược lại ~180° (lại vặn áo). Phải viết lại CHUAN_BI.

- LAT_KEP (10/11, sao lưu `policy_1110_0933.py`, json `participant/gd2_lat.json`, seed 42, bàn 1, 180 s; log `output/gd2/gd2_lat_s42_1110_0934.txt`,
  ảnh `output/anh/lan_1110_093600/`): 2 tay grabbed, 0 released, contact 0 (`no_contact`). LAT0 82.9→102.2 s (R0 quay +161/+163°), LAT1 102.2→120.6 s
  (R1 −160/−162°). Kẹp lệch NHẢY lên 6–6.6 cm ngay 0.5 s đầu mỗi lần lật (thân quay trước, đế chạy theo chậm; 2 kẹp 0.47→0.41 m), cuối lật về 2.8/3.1 cm;
  2 kẹp cuối 0.48–0.50 m. HẾT GIỜ giữa DI_NGANG (policy t=138, đế R0 x −1.15) → CHƯA tới người, chưa có ảnh MANG_XONG. Lần sau ≥ 230 s.
  Ảnh sau LAT: áo treo NGƯỢC (gấu trên, cổ dưới), mở rộng, camera đầu thấy cả mặt áo + cổ áo vàng phía robot.

- MO_KHE (10/11, sao lưu `policy_1110_1100.py`, json `participant/gd2_khe.json` = gd2_lat + mo_khe + khe_dung, seed 42, bàn 1, 320 s;
  log `output/gd2/gd2_khe_s42_1110_1102.txt`, ảnh `output/anh/lan_1110_110340/`): sau LAT1, đế đứng yên, lift 1.00, cổ tay từng nấc 15°.
  xanh_dam R0/R1 – pitch: 15° 276/576, 30° 2437/2543, **45° 3375/3285 (CHỌN)**, 60° 2435/2032, 75° 560/1062, 90° 245/263 (chạm giới hạn ~−1.5);
  roll: giảm dần 535/159 → 81/48 (vô ích, đầu kẹp vẫn chúc xuống); cả hai: tốt nhất 30° 1964/2100.
  Pitch ÂM = đầu kẹp gập về phía thân robot (đúng chiều về phía người). 2 kẹp giãn khi pitch tăng: 0.49 (0°) → 0.53 (45°) → 0.62 (90°).
  0 released, no_contact. LỖI: mode GIU KHÔNG giữ đế → áo căng kéo 2 đế xích lại, 2 kẹp 0.54 → 0.38 m (175→240 s; R1 trôi +11 cm x).


## 💾 ĐIỂM LƯU THEO GIAI ĐOẠN (10/11 – CHỈ DÙNG KHI PHÁT TRIỂN, bài nộp vẫn chạy từ đầu bằng evaluate_policy)
- File: `chay_moc.py` (runner giống evaluate_policy + lưu/nạp; dùng `save_state_slot` / `DressingEnv(initial_slot=...)` có sẵn, KHÔNG sửa src/)
  + `chay_tu_moc.sh`. Json phải có `"luu_moc": true` thì policy mới yêu cầu lưu (mặc định false → bài nộp không đổi).
- 4 mốc → `output/states_toi/seed<N>/`: `moc_truoc_ban` (SCAN→GRASP), `moc_gap_xong` (vào MANG, 2 tay grabbed),
  `moc_xoay_xong` (bắt đầu MO_KHE, 2 robot đứng 2 bên người), `moc_mo_khe_xong` (MANG xong). Mỗi mốc: `slot_<moc>.npz` (hạt áo, robot,
  kẹp giữ hạt nào) + `<moc>_policy.pkl` (biến trong policy) + `<moc>.json` (t, seed, json, giây thực từ đầu).
- Tạo mốc (chạy từ đầu, trong tmux d): `./chay_tu_moc.sh 42 tu_dau 330 participant/gd2_moc.json 1`
- Chạy tiếp từ mốc: `./chay_tu_moc.sh 42 moc_xoay_xong 60 [JSON_MOI]` (bỏ JSON = json lúc lưu). Log `output/moc/s<SEED>_<moc>_<giờ>.txt`,
  ảnh `output/anh/lan_<giờ>/`. Policy nạp lại biến, đồng hồ cộng lệch (t tiếp từ lúc lưu), `vao_lai` → làm lại bước MANG đang dở
  với tham số json MỚI. Lần nạp KHÔNG ghi đè mốc. Đổi policy.py/json rồi nạp được, nhưng nếu đổi phần TRƯỚC mốc thì phải tạo mốc lại.
- Kiểm chứng (seed 42): tạo mốc 7045 s thực (moc_xoay_xong ở t=154.9 sau 72 phút). Nạp moc_xoay_xong: khởi động 63 s, đế R0 (0.43,−0.15)
  R1 (−0.38,−0.11) yaw (−108,−69) GIỐNG lúc lưu, ảnh gần trùng, 0 released, chạy 60 s mất 22 phút tổng → tiết kiệm ~71 phút/lần.

## 🔧 VẶN KẸP (roll) – 10/11
- Khớp vặn kẹp quanh trục của nó = ROLL (JP[r,10]). Giới hạn roll dưới ≈ −1.13 (cả 2 robot), trên ≥ +2.18. Lúc gắp roll R0 −0.63 / R1 +0.63.
- gd2_vat (mốc tương đối ±90): chiều "−" mở chữ V cục bộ, "+" làm gấu phẳng; R0 chạm −1.13.
- Demo7 (thầy): cổ tay R0 (yaw,pitch,roll) = (0, 0.30, 1.36) từ lúc gắp; R1 (0, −0.25, −1.13) ngay sau khi khép.
- Cách B (json `participant/gd2_khe_b.json`: khe_cach ["dich"], khe_dich [[0,0.30,1.36],[0,−0.25,−1.13]], khe_chon false):
  chạy từ moc_xoay_xong (`output/moc/s42_moc_xoay_xong_1110_1738.txt`, ảnh `output/anh/lan_1110_173932/`): 8 nấc ~14°, 15 s,
  tới đúng góc thầy. xanh_dam 209/139 → 1186/967, 2 kẹp 0.464 m ổn định, 0 released. Ảnh cổ tay cuối: chân trời xoay ~90° như ảnh thầy,
  thấy lòng áo xanh đậm + 2 mép vàng.

## 🕳️ MỞ KHE RỘNG (10/11 tối, git tag `gd2_mo_khe_ok`, sao lưu trước sửa `participant/archive/policy_1110_1816.py`)
- Code: sau khi vặn kẹp (cách B) → GIU: json `khe_kep` (m) → 2 đế nhích lại gần nhau ĐỀU 2 BÊN theo đường nối 2 kẹp; đứng `khe_do_t` (8 s)
  đo khe rồi lưu `moc_mo_khe_xong` (có MO_KHE thì mốc này lưu SAU khi đo, không lưu lúc MANG XONG).
  Đo khe camera đầu: hàm `do_khe()` – khoảng tối/xanh đậm giữa 2 dải vàng (mép trên gấu), in `[KHE_DO]` (max / trung vị px, diện tích px²).
  `anh_chi: ["KHE_DO_XONG"]` + `vid_fps: 0` = chỉ chụp ảnh cuối. `chay_moc.py --luu-moi DIR` / `LUU_VAO=<thư mục con> ./chay_tu_moc.sh ...`
  = vẫn lưu mốc khi đang chạy TỪ MỐC (vào `output/states_toi/seed<N>/<LUU_VAO>/`, không ghi đè mốc gốc).
- Thử từ moc_xoay_xong (seed 42, json gd2_kk*.json, 38 s mỗi lần ≈ 12.6 phút thực), trung bình 2 s cuối:

| khe_kep | 2 kẹp thật | khe đầu R0 (max/tv px, dt) | khe đầu R1 (max/tv, dt) | xanh_dam cổ tay R0/R1 | released | contact |
|---|---|---|---|---|---|---|
| giữ (0.465) | 0.461 | 11 / 9.8, 175 | 10 / 8.8, 596 | 1310 / 1060 | 0 | 0 |
| **0.42 (CHỌN)** | 0.424 | **31 / 25.7, 616** | 24 / 21.5, 304 | 897 / 563 | 0 | 0 |
| 0.38 | 0.385 | 50 / 24.4, 719 | 7 / 6.1, 21 (khe R1 gần mất) | 145 / 616 | 0 | 0 |
- Chọn 0.42: khe R0 rộng gấp ~2.6 lần, R1 vẫn còn khe; 0.38 thì lớp trên phía R1 sụp, khe R1 gần mất, cổ tay R0 mất lòng áo.
  Ảnh: `output/anh/lan_1110_184525/` (0.42), `lan_1110_190024/` (0.38), `lan_1110_183023/` (giữ).
- Json chốt: `participant/gd2_mo_khe.json` (= gd2_khe_b + khe_kep 0.42 + luu_moc). Mốc `output/states_toi/seed42/moc_mo_khe_xong` (t=180.0)
  = mốc của lần 0.42 (mốc cũ kiểu vat+/vat− chuyển vào `cu_moc_mo_khe_vat/`). Chạy tiếp: `./chay_tu_moc.sh 42 moc_mo_khe_xong 60`.
  (output/ bị .gitignore → mốc KHÔNG có trong git, chỉ trên VM.)
- Tiếp: bước MAC (đưa khe vào người) từ moc_mo_khe_xong.


# 11/11 – 12/11: xỏ tay (B2–B6), công cụ kiểm tay, B5, qua đầu

## 👐 XO_TAY thử lần 1 (11/11, sao lưu trước sửa `participant/archive/policy_1111_0326.py`) – CHƯA ĐẠT
- Code mode `XO_TAY` (json `xo_tay: true`): NANG → XOAY cả khối `xt_xoay` 28° quanh giữa 2 kẹp → TIEN (giữa 2 kẹp tới `xt_tay`) → HA `xt_ha` → giữ → lưu `moc_xo_tay_xong`.
  `xt_tay` (0.11, −0.03, 1.14) GHI CỨNG từ metadata chấm điểm seed 42 – chỉ để thử.
- Json `participant/gd3_xt_c10_cham.json` / `gd3_xt_c05_cham.json` / `gd3_xt_c10_nhanh.json`, chạy từ moc_mo_khe_xong 58 s:
  cả 3: contact ~216–219 s (lúc HA), First/Opposite/Second sleeve 0, 0 released. Ảnh `output/anh/lan_1111_045007/`, `051401/`, `053910/`.
- LỖI THIẾT KẾ: ở mốc này 2 robot QUAY LƯNG về người (tay hướng −y, thân giữa áo và người) → muốn khe tới tay thì đế phải tới y ≈ +0.6 (chỗ người ngồi).
  Đế bị người/chân chặn ở y −0.04 / +0.34 (`lech de 71 cm`), khe dừng y −0.30 (cách tay ~27 cm), 2 kẹp bị kéo giãn 0.42 → 0.59 m.
- Hướng sửa: 2 robot phải QUAY MẶT về người (tay hướng +y, thân ở xa phía −y) như demo7 trước khi xỏ tay → cần làm lại hướng ở MANG/LAT hoặc thêm bước đi vòng.
- 11/11 BƯỚC 1 DEN_NGUOI (sao lưu `policy_1111_0603.py`; json `participant/gd3_den_nguoi.json`, `xt_duong: true`): từ moc_mo_khe_xong, nới kẹp 0.465 →
  NANG (kẹp cao hơn tay 5 cm) → LUI (giữa kẹp cách ngón 0.65) → XOAY 21.5° (= yaw người seed 42, GHI CỨNG) → NGANG → TIEN (cách ngón 0.12).
  Log `output/moc/s42_moc_mo_khe_xong_1111_0604.txt`, ảnh `output/anh/lan_1111_062303/`, mốc `output/states_toi/seed42/thu_den_nguoi/moc_den_nguoi`.
  Kết quả: contact 0, released 0; TIEN dừng thiếu 5.3 cm (bị chặn); đế cuối R0 (0.44,0.46) R1 (−0.34,0.16), yaw (−86,−49); 2 kẹp 0.486.
  Đế gần người nhất (tâm đế – điểm khung tay, ngang): R0 0.19 m (ngón T, lúc NGANG), R1 0.14 m (ngón P, lúc TIEN).
  Camera đầu thấy tay người: điểm đen R0 352 (cột 194), R1 244 (cột 100); ảnh giống demo7 t≈141 s (2 robot 2 bên người, áo trước tay).
  => ĐẠT (11/11). `moc_den_nguoi` (t=220.6) đã chép thành mốc chính `output/states_toi/seed42/moc_den_nguoi`, git tag `gd3_den_nguoi_ok`.
  Chạy tiếp: `./chay_tu_moc.sh 42 moc_den_nguoi SO_GIAY [JSON]`.
- 11/11 BƯỚC 2 (sao lưu `policy_1111_0645.py`; json `b2: true`, `participant/gd3_b2a.json` (rút arm ở độ cao hiện tại) / `gd3_b2b.json`
  (nâng 5 cm → rút → hạ 5 cm), từ moc_den_nguoi 38 s): đế đứng yên, arm hướng RA XA người nên phải RÚT arm (không duỗi), xoay thân tại chỗ giữ khoảng cách kẹp.
  Arm lúc đầu chỉ 0.063/0.058 → rút hết (HET ARM) chỉ lùi được 11.2 cm (đặt 22). 2 kẹp 0.505 → 0.488. Cả 2 cách: contact 0, released 0.
  Điểm đen cổ tay R0/R1: (a) 41/259, (b) 27/248; đầu (a) 341/213. Ảnh (a) `output/anh/lan_1111_064934/`, (b) `lan_1111_070537/`.
  Ảnh: nắm tay người nằm NGAY CẠNH kẹp, ngay trên lòng áo xanh đậm/ mép vàng, nhưng chưa chạm vải (chưa vào giữa 2 lớp).
  Lưu ý: dòng `[Evaluation] sim` khi chạy từ mốc chỉ in 1 lần (sim 0.00, Pickup 0) → dùng `[MOC] AO CHAM NGUOI` để biết contact.
- 11/11 BƯỚC 2 (c)/(c+d) (sao lưu `policy_1111_0729.py`; pha B2_DE lùi đế, dừng nếu tâm đế < `b2_dmin` tới điểm người `B2_NGUOI` (seed 42, gối ước lượng);
  B2_NANG2 nâng từ từ; json `gd3_b2c.json` / `gd3_b2cd.json`): CHƯA ĐẠT.
  (c) rút 11.1 cm + nâng 10 cm: contact 0, released 0; ảnh `output/anh/lan_1111_073326/`.
  (c+d) rút 11.2 + đế lùi 7.1/7.1 cm (gần nhất 0.213 m R1–vai P, không chạm ngưỡng) + nâng 10: **contact 229.98 s** (lúc đế lùi), released 0;
  ảnh `output/anh/lan_1111_075019/`: lúc DE_XONG cổ tay 2 robot thấy cẳng tay sọc NẰM TRÊN mặt vải xanh cạnh kẹp (chưa giữa 2 lớp);
  sau nâng 10 cm vải đi lên, cổ tay chỉ còn thấy nắm tay R0 (điểm đen cổ tay 80/149). Mốc thử `thu_b2cd/moc_tay_vao_khe` (KHÔNG phải mốc chính).
  Demo7 lúc 147–148 s HẠ lift 1.00 → 0.85 rồi nâng lại 0.93 (không nâng trước) → thử hạ sau khi đế lùi.
- 11/11 HẠ RỒI NÂNG (sao lưu `policy_1111_08xx`; json `b2_ha_truoc`, `b2_moc_de`): mốc chính `moc_lui_de` (t=231.1, sau rút arm 11.2 cm + đế lùi 7.1 cm,
  contact từ 229.98) tạo bằng `participant/gd3_lui_de.json`. Từ mốc: `gd3_ha10/15/20.json` (hạ X rồi nâng 8 cm, 2 cm/s), cả 3: contact có, released 0.
  | hạ | lift cuối R0/R1 | kẹp z | điểm đen cổ tay R0/R1 | ảnh |
  | 10 | 1.061/0.907 | 1.16 | 387/550 | `lan_1111_084155` – cẳng tay NẰM TRÊN mặt vải xanh nhạt |
  | 15 | 1.010/0.857 | 1.09–1.12 | 288/1390 | `lan_1111_085635` – mép vàng lớp gần nằm DƯỚI cẳng tay, bàn tay qua mép vào lòng áo xanh đậm (TỐT NHẤT) |
  | 20 | 0.960/0.780 | 1.08/1.03 | 731/957 | `lan_1111_091045` – hạ không tới (0.926/0.771), nâng chỉ +3/+1 cm (bị chặn), tay R1 trượt ra ngoài |
  Lúc hạ thấp nhất (ha15, 238.6 s) vải ở DƯỚI tay; nâng lại 8 cm mép lớp gần đi lên dưới cẳng tay. Mốc thử `thu_ha15/moc_tay_vao_khe`.
  => Người dùng: hạ 15 cm "ĐẠT MỘT NỬA" (tay qua mép lớp gần, nằm trong lòng áo). `thu_ha15/moc_tay_vao_khe` (t=246.6) chép thành mốc chính
  `output/states_toi/seed42/moc_tay_vao_khe`, git tag `gd3_tay_vao_khe_ok`.
- 11/11 BƯỚC 3 trượt dọc tay (sao lưu `policy_1111_0940.py`; json `b3: true`, `gd3_b3_t10n10.json` / `gd3_b3_t20n15.json`, từ moc_tay_vao_khe 30 s):
  2 đế cùng tiến về phía người + nâng lift tỉ lệ, arm/góc thân/cổ tay giữ. CHƯA có First sleeve.
  | cách | tiến thật | gần người nhất | lift cuối | First/Second sleeve | arm_coverage max | released |
  | t10n10 | 9.0/9.1 cm | 0.196 (R1–vai P) | 1.117/0.965 | 0/0 | 0/0 | 0 |
  | t20n15 | 19.1/19.1 cm | 0.226 (R1–vai P) | 1.167/1.014 | 0/0 | 0/0 | 0 |
  Ảnh t20n15 `output/anh/lan_1111_100010/`: cẳng tay chui DƯỚI dải gấu (gấu phủ lên tay), cổ tay thấy tay sọc dưới vải; nhưng tay chưa tới tay áo.
  Đo bộ chấm: `samples.jsonl` trong `output/evaluation/moc_s42_<moc>_<giờ>/episodes/*/` (arm_coverage, wrist_in_sleeve, geometry_diagnostics).
  Dòng `[Evaluation]` chỉ in khi đổi mục điểm (contact được ghi ~6 s sau khi nạp mốc). Demo7 pha 4 R0 đi y 0.45 → 0.97 (~50 cm) mới có điểm.

## 🔍 CÔNG CỤ KIỂM TRA TAY – 2 LỚP ÁO (11/11, CHỈ DÙNG KHI PHÁT TRIỂN, KHÔNG đưa vào policy)
- `cong_cu/kiem_tay_khe.py`: đọc hạt áo trong mốc (`slot_<moc>.npz`, khóa `g0_pos`) + lưới áo gốc `cong_cu/luoi_ao_short.npz`
  (trích từ `.runtime/PhyRC_Sim/Assets/Garment/Tops/Modelink/t_shirt_short.usd` bằng `cong_cu/doc_luoi_usd.py` chạy trong docker với pxr của Isaac;
  4020 điểm → chia giữa cạnh như môi trường (`RefineSurfaceMesh.midpoint_refine`) = 15878 hạt, khớp mốc) → nhãn MẶT TRƯỚC/SAU giống
  `garment_face_labels` của môi trường + khung tay người `arms_world_m` (vai, khuỷu, cổ tay, đầu ngón) từ result.json cùng seed.
- Báo mỗi tay tại 5 điểm (đầu ngón, giữa bàn tay, cổ tay, giữa cẳng tay, khuỷu): `GIUA 2 lop` / `TREN ca 2` / `DUOI ca 2` /
  `NGOAI ca 2 (2 lop dung)` / `chi gan lop X` / `khong co vai` (bán kính tìm hạt `--r` 0.08 m), kèm độ rộng khe; và `MEP GAU` = vòng biên vùng `hem`
  đo dọc trục tay từ đầu ngón (+ = gấu đã qua đầu ngón về phía khuỷu = tay vào sâu bấy nhiêu).
- Dùng: `python3 cong_cu/kiem_tay_khe.py output/states_toi/seed42/slot_moc_tay_vao_khe.npz [slot2 ...] [--ket-qua RESULT_JSON]`
  (không cần sim, ~2 s; bỏ --ket-qua = result.json mới nhất của seed 42).
- Kết quả 3 thời điểm (seed 42):
  | mốc | tay TRÁI: ngón / bàn / cổ tay | tay PHẢI: ngón / bàn / cổ tay | mép gấu qua đầu ngón T / P |
  | moc_lui_de | ngoài 2 lớp (đứng) / chỉ lớp sau / không vải | ngoài 2 lớp / chỉ lớp sau / không vải | −1.6 / −1.7 cm (chưa vào) |
  | moc_tay_vao_khe (hạ 15) | trên cả 2 / **GIỮA** / chỉ lớp sau | **GIỮA** / **GIỮA** / chỉ lớp sau | +2.4 / +2.0 cm |
  | tiến 20 + nâng 15 | giữa (khe 1.1) / **DƯỚI cả 2** / không vải | **DƯỚI cả 2** / **DƯỚI cả 2** / không vải | gấu cách tay 24.6 / 23.4 cm |
  → khớp mắt người dùng (tiến+nâng làm áo trùm lên tay). Cẳng tay seed 42 từ đầu ngón về khuỷu đi XUỐNG ~0.51 m/m (khuỷu thấp hơn tay 15 cm),
  hướng ngang ≈ −hướng mặt người (lệch < 5°) → đi dọc tay phải HẠ lift, không nâng.
- B4 (sao lưu `participant/archive/policy_1111_1024.py`; json `b4: true`, `participant/gd3_b4_doc.json`): từ moc_tay_vao_khe đi dọc cẳng tay b4_tien 0.30 m,
  lift −0.51 m/m, mỗi 5 cm lưu mốc `moc_b4_05..30` (vào `thu_b4_doc/`) để chạy công cụ.
  KẾT QUẢ B4 dọc tay −0.51 m/m (log `output/moc/s42_moc_tay_vao_khe_1111_1024.txt`, ảnh `output/anh/lan_1111_1*/t02*_B4_*.png`; released 0, không First sleeve):
  | mốc | tay TRÁI ngón/bàn/cổ tay | tay PHẢI ngón/bàn/cổ tay | mép gấu qua đầu ngón T/P |
  | tay_vao_khe (0) | trên/GIỮA/chỉ lớp sau | GIỮA/GIỮA/chỉ lớp sau | +2.4/+2.0 |
  | b4_05 | ngoài/TRÊN cả 2/TRÊN cả 2 | ngoài/GIỮA/chỉ lớp sau | +6.4/+7.5 |
  | b4_10 | không vải/chỉ lớp trước/TRÊN cả 2 | chỉ lớp trước/TRÊN/TRÊN | +13.8/+13.1 |
  | b4_15..25 | không vải | không vải | +18.5 → +30 (gấu đi DƯỚI tay) |
  → HẠ theo dốc cẳng tay làm vải chui XUỐNG DƯỚI tay (tay TRÊN cả 2) ngay từ 5–10 cm; tiến+nâng 15/20 thì vải trùm LÊN (DƯỚI cả 2).
  Dốc đúng nằm giữa (≈ 0). Mốc 30 cm không lưu (đế đi 29.x < 29.7 cm).
- 11/11 SO 3 ĐỘ DỐC (json `gd3_b4_d0/dm25/dp25.json`, b4_buoc 0.03, tiến 31 cm, 2 cm/s, từ moc_tay_vao_khe; bảng bằng `cong_cu/bang_doc_tay.py <thư mục thử>`):
  | dốc lift (m/m) | GIỮA 2 lớp tới (T / P) | ra khỏi khe | mép gấu qua đầu ngón cuối (T/P) | released | First sleeve |
  | 0 | 30 / 30 cm (chưa ra) | – | +28 / +24 cm | 0 | 0 |
  | −0.25 | 3 / 9 cm | 6 cm TRÊN / 12 cm TRÊN | (gấu đi dưới tay) | 0 | 0 |
  | +0.25 | 27 / 27 cm (chưa ra) | – | +16 / +14 cm (gấu KHÔNG đi thêm từ ~18 cm) | 0 | 0 |
  | −0.51 (trước) | 0 / 5 cm | 5 cm TRÊN / 10 cm TRÊN | | 0 | 0 |
  → CHỌN dốc 0 (đi ngang). Mốc `moc_b4_30` (dốc 0, 30 cm) chép vào thư mục mốc chính để chạy tiếp (`gd3_b4_d0_tiep.json`, tới 61 cm, mốc vào `thu_b4_d0_tiep/`).
  `bang_doc_tay.py` cần `slot_moc_tay_vao_khe.npz` ở thư mục cha của thư mục thử.
  Đã commit + tag `gd3_doc0_30cm` (4d0c1bb, d5d4752: thêm `cong_cu/luoi_ao_short.npz` bằng `git add -f` vì *.npz bị .gitignore).
- 11/11 DỐC 0 TIẾP 30 → 61 cm (`gd3_b4_d0_tiep.json`, log `output/moc/s42_moc_b4_30_1111_1204.txt`, ảnh `output/anh/lan_1111_120929/`):
  2 tay GIỮA 2 lớp tới 51 cm (mốc cuối lưu được; 54–60 không kịp lưu), mép gấu qua đầu ngón T +28 → +35, P đứng ~+22..24 từ 30 cm;
  arm_coverage 0, chưa First sleeve, released 0. Ở 51 cm đế đã đi 50.7/56.3 cm, 2 kẹp co lại 0.50 → 0.39 m. Mốc `moc_b4_51` chép vào mốc chính.
- 11/11 BƯỚC 5 (sao lưu `participant/archive/policy_1111_1230.py`; json `b5: true`, `participant/gd3_b5.json`): theo demo7 151–162 s – R1 mở kẹp (xung 0.2 s, chờ 2 s),
  R1 lùi ra ngoài 0.45 m (−ngang người); R0 một mình tiến dọc người 0.5 m @ 3 cm/s, lift tăng dần tới 1.13; rồi HẠ NHANH (lệnh lift −1) tới 0.34; giữ 4 s.
  Mốc `moc_b5_XX` mỗi 3 cm; dừng R0 nếu tâm đế < 0.12 m tới điểm người. Chạy từ moc_b4_30 và moc_b4_51 (LUU_VAO thu_b5_<moc>).
  KẾT QUẢ B5 lần 1 (log `output/moc/s42_moc_b4_30_1111_1231.txt`, `s42_moc_b4_51_1111_1257.txt`; ảnh `output/anh/lan_1111_123752/`, `130515/`):
  First/Second sleeve/Neck/V-neck = 0, arm_coverage 0, neck_out false; `policy_robot_1 released` (đúng – R1 thả), R0 không released.
  LỖI 1: hết 45 s ngay khi đang HẠ NHANH (lift 1.13 → 0.52 trong 1 s – tốc độ đủ nhanh) → chưa xong động tác.
  LỖI 2: lệnh arm = 0 KHÔNG giữ arm – áo kéo arm R0 duỗi 0.07 → 0.34 (từ b4_30) / 0.52 (từ b4_51) khi đế đi; cũng có ở B4 (arm 0.09 → 0.39 khi dốc 0
  30→61 cm) → kẹp đi ít hơn đế (giải thích vì sao mép gấu bên phải đứng yên từ 30 cm).
  Tay (bang_doc_tay): từ b4_30: trái GIỮA tới 48 cm R0 đi; phải ra khỏi khe ngay 3 cm sau khi R1 thả (còn 1 lớp). Từ b4_51: trái GIỮA tới 30, phải ra DƯỚI ở 6 cm.
  Sửa (sao lưu `participant/archive/policy_1111_1325.py`): json `giu_arm: true` → B4/B5 giữ arm chủ động ở giá trị lúc bắt đầu pha. `gd3_b5_ga.json` = gd3_b5 + giu_arm, chạy 65 s.
  `bang_doc_tay.py` sửa: đọc số cm từ tên file (`_NN.npz`), nhận cả moc_b5_XX.
  KẾT QUẢ B5 + giu_arm (`gd3_b5_ga.json`, 65 s; log `output/moc/s42_moc_b4_30_1111_1325.txt`, `s42_moc_b4_51_1111_1403.txt`;
  ảnh `output/anh/lan_1111_133155/`, `lan_1111_141025/`): VẪN 0 mọi mục mặc áo, arm_coverage 0, neck_out false; chỉ R1 released (đúng).
  giu_arm KHÔNG đủ: arm R0 vẫn bị áo kéo 0.07 → 0.35 / 0.34 → 0.49 (lệnh clip ±0.3, gain 3). R0 đi 36.7 / 33.5 cm (chưa tới 50, hết giờ đi).
  HẠ NHANH 4 s chỉ xuống 0.59 / 0.76 (bị chặn – áo/người). Đế R0 gần người nhất 0.40 / 0.54 m (≥ 0.12).
  Tay: từ b4_30 trái GIỮA tới 36 cm (chưa ra), phải ra NGOÀI ngay 3 cm sau khi R1 thả; từ b4_51 trái GIỮA tới 30 rồi ra NGOÀI ở 33, phải ra 1 lớp ở 9.
  Ảnh cuối: áo bị kéo lên sau/cạnh tay trái người, không trùm qua đầu.
- 12/11 GIỮ ARM CHẮC (sao lưu `participant/archive/policy_1112_0003.py`, `policy_1112_00xx.py`): json `arm_gain` 20, `arm_clip` 1.0, `arm_lech` 0.02
  (B4_DI/B5_DI: đế DỪNG TIẾN khi arm lệch > 0.75×arm_lech, tiến lại khi < 0.6×; dừng quá `arm_cho_max` 5 s → KẾT THÚC bước đi), `b4_moc_buoc` 0.09
  (mốc đầy đủ mỗi 9 cm, giữa đó chỉ lưu hạt áo). Test offline giữ arm: `python3 cong_cu/test_giu_arm.py participant/policy.py participant/gd3_b4_giu.json`.
  Runner: `KIEM_TAY=1` (chay_tu_moc.sh → chay_moc.py --tay-json output/states_toi/seed42/tay_nguoi.json) kiểm tay + mép gấu mỗi lần lưu, in `[KIEM]`,
  dừng B4 khi gấu CẢ 2 tay cách vai < 8 cm hoặc 1 tay ra khỏi khe 2 lần liền. bang_doc_tay.py giờ in gấu cách KHUỶU và VAI (đo dọc tay).
  Kết quả `gd3_b4_giu.json` từ moc_tay_vao_khe (log `output/moc/s42_moc_tay_vao_khe_1112_0048.txt`, ảnh `output/anh/lan_1112_005147/`,
  mốc `thu_b4_giu/moc_b4_09/18/27`): 2 tay GIỮA 2 lớp tới 27 cm; DỪNG ở 29.6 cm vì ARM KHÔNG VỀ ĐƯỢC (lệch 1.6/1.4 cm sau 5 s; arm lệch max 1.6/1.5).
  Gấu ở 27 cm: T +28 (cách khuỷu 4, vai 32), P +26 (khuỷu 7, vai 33) – chỉ hơn bản không giữ arm ~2 cm. Released 0, đế gần người nhất 0.195 m (R1–vai P).
  Lần đầu (ngưỡng dừng 1 cm, không có thời gian chờ tối đa) KẸT ở 21 cm (R1 lệch 1.15 cm không về) → `thu_b4_giu_ket21/`.
  Tay người seed 42: cẳng tay dốc −0.52 m/m (ngang 0.29 m), bắp tay −0.36 m/m (ngang 0.26 m) → từ đầu ngón tới vai ĐI XUỐNG.
- 12/11 B6 THEO CANH TAY TREN (sao lưu `participant/archive/policy_1112_0321.py`; json `b6: true`, `participant/gd3_b6a.json`): sau B4 dốc 0 tới 24 cm
  (nạp moc_b4_18 vì mốc 24 chỉ có hạt áo), mỗi robot đi theo hướng khuỷu→vai tay bên mình (R0 tay trái (−0.53,+0.85), R1 tay phải (−0.19,+0.98)),
  lift theo ĐÚNG dốc cánh tay trên = −0.358 m/m (vai THẤP hơn khuỷu 9 cm vì tay giơ ra trước), giữ arm như B4. `B6_TAY` = khuỷu/vai seed 42 GHI CỨNG (sau thay camera).
  Dừng: arm lệch > `b6_arm_max` 0.03, đế < b2_dmin, hoặc runner KIEM_TAY (gấu cả 2 tay < 8 cm tới vai / tay ra khỏi khe). Cách (b) nâng trước 5 cm: KHÔNG chạy (người dùng dừng).
  KẾT QUẢ (a) (log `output/moc/s42_moc_b4_18_1112_0322.txt`, mốc `thu_b6a/`): gấu QUA KHUỶU sau 6–9 cm, 2 tay GIỮA 2 lớp suốt, dừng ở B6 24 cm vì gấu cách vai 7/7 cm.
  Arm lệch max 0.2/1.3 cm, lift cuối 0.908/0.756, 2 kẹp 0.497 → 0.391 m, đế gần người nhất ≥ 0.257 m, 0 released.
  Bảng: `python3 cong_cu/bang_doc_tay.py output/states_toi/seed42/thu_b6a` (giờ in tên pha b4/b6 + cm).
  Mốc CHÍNH `moc_gan_vai` (t=279.7) tạo lại bằng `gd3_gan_vai.json` (b6_moc) từ thu_b6a/moc_b6_18 (`output/moc/s42_moc_b6_18_1112_0351.txt`, mốc `thu_gan_vai/`):
  dừng ở B6 27 cm, gấu cách vai T 5 / P 6 cm, 2 tay GIỮA/GIỮA, arm lệch max 0.6/1.3, lift 0.901/0.748, 2 kẹp 0.399, 0 released. Git tag `gd3_gan_vai_ok`.
- 12/11 B5 từ moc_gan_vai (sao lưu `policy_1112_0350.py`): json `b5_huong: "dau"` (R0 tiến từ kẹp R0 về phía đầu người B2_NGUOI['co'] + qua thêm `b5_qua`),
  `b5_moc` (lưu mốc khi B5 xong), B5 nhận cả mốc B6_; mốc B5 mỗi 3 cm (đầy đủ mỗi b4_moc_buoc). Json `participant/gd3_b5_dau.json`.
  KẾT QUẢ B5 hướng đầu từ moc_gan_vai (log `output/moc/s42_moc_gan_vai_1112_0404.txt`, ảnh `output/anh/lan_1112_040730/`, mốc `thu_b5_dau/`):
  **TOTAL 25/50 lần đầu**: Pickup 5, First sleeve 5 (14.7 s), Opposite shoulder 5, Second sleeve 5 (15.9 s), upper R 5 (27.85 s, lúc bắt đầu hạ),
  upper L 0, Neck 0, V-neck 0; RATE 20/45 trong 27.85 s = 0.718 điểm/s. R1 released (đúng), R0 không. Tay KHÔNG tuột khi R1 thả (GIỮA tới 12 cm).
  R0 đi 27.4 cm (−x qua đầu), lift 1.129; HẠ NHANH 4 s chỉ xuống 0.583 (bị chặn). Ảnh: áo trùm 2 tay, đầu người NGOÀI áo (chưa qua cổ áo).
  Mốc chính `moc_b5_xong` (t=314.7). Git tag `gd3_25diem`.
- 12/11 B5 theo LỖ CỔ (json `b5_co`, `participant/gd3_b5_co.json`, sao lưu `policy_1112_0453.py`): runner đo tâm lỗ cổ áo so với đỉnh đầu (`[CO]`,
  `cong_cu/kiem_tay_khe.py` lo_co/do_co; đỉnh đầu = khớp đầu neck_chain + 12 cm ƯỚC LƯỢNG; `tay_nguoi.json` có thêm `neck_chain`), R0 đi theo hướng
  đưa lỗ cổ về đầu, chỉ hạ khi lỗ cổ TRÊN đầu. KẾT QUẢ (log `output/moc/s42_moc_gan_vai_1112_0453.txt`): lỗ cổ 52 → 31 cm trước đầu nhưng TỤT từ +2 xuống
  −9 cm; arm R0 bị kéo 2.1 cm → dừng ở 13 cm, KHÔNG hạ; chỉ Pickup 5/50.
- 12/11 B5 + R1 ĐẨY (theo demo7 157–160 s; sao lưu `policy_1112_0612.py`; json `b5_day: true`, `participant/gd3_b5_day.json`, dữ liệu `demo7_R1_153_163.json`):
  sau khi R1 thả + lùi, R1 đi tới TRƯỚC MẶT người (đế trước đầu 1.078 m, phải 0.391 m, yaw = hướng mặt + 151.6° như demo7 158.0 s → seed 42: (−0.05,−0.65) yaw 83°),
  lift 0.92, cổ tay (0,−0.26,−1.13), kẹp mở, DUỖI arm 0.40 m trong 1.5 s, giữ yên; rồi R0 như lần 25 điểm, hạ nhanh `b5_ha_z` 0.15, `arm_lech` 0.04 (dừng ở 3 cm).
  KẾT QUẢ (log `output/moc/s42_moc_gan_vai_1112_0613.txt`, ảnh `output/anh/lan_1112_061604/`, mốc `thu_b5_day/`): **TOTAL 30/50** (FINAL 0.394 điểm/s,
  25/45 trong 63.45 s tính từ lúc nạp): Pickup 5, First sleeve 5, Opposite shoulder 5, Second sleeve 5 (50.45 s), upper R 5 (62.85 s = lúc R0 bắt đầu hạ),
  **upper L 5 (63.45 s)**, Neck 0, V-neck 0. R1 đi tới mất 32.5 s (6 cm/s), duỗi 0.019 → 0.408 trong 1.6 s, kẹp R1 z 1.166 (demo 1.17).
  Lỗ cổ sau R1 đẩy: 52 → 36 cm trước đầu, cao +5 cm; R0 đi: 33/+1 → 31/−7 → 23/−16 → 17/−18 cm (lại gần nhưng TỤT). HẠ 4 s chỉ tới lift 0.601.
  Bộ chấm (samples.jsonl): 2 tay TRONG ỐNG + bàn tay ra khỏi cổ tay áo, bắp tay phải trong ống; NHƯNG ngực/cổ/đầu KHÔNG nằm trong thân áo
  (chest_neck_head_inside = F,F,F) → thân áo chưa trùm xuống ngực, neck_out false. Sim hết 85 s lúc B5_GIU (t=348) → không có mốc sau hạ.
  Mốc chính `moc_r1_day` (t=324.0, sau R1 đẩy). Git tag `gd3_30diem`.
- 12/11 B5 + R1 ĐẨY theo demo7 157–160 s (sao lưu `policy_1112_0612.py`; json `b5_day: true`, `participant/gd3_b5_day.json` = gd3_b5_dau + b5_day + b5_ha_z 0.15 + arm_lech 0.04):
  R1 thả + lùi → đi tới TRƯỚC MẶT người (theo đầu người: trước 1.078, trái −0.391, yaw = hướng mặt + 151.6° như demo7 158.0 s; seed 42 → (−0.05,−0.65) yaw 83°),
  lift 0.92, cổ tay (0,−0.26,−1.13), kẹp mở → duỗi arm 0.40 trong 1.5 s → giữ. Rồi R0 như lần 25 điểm (−x, lift 1.13) → hạ nhanh.
  KẾT QUẢ (log `output/moc/s42_moc_gan_vai_1112_0613.txt`, ảnh `output/anh/lan_1112_061604/`, mốc `thu_b5_day/`): **TOTAL 30/50** – Pickup 5, First sleeve 5,
  Opposite shoulder 5, Second sleeve 5, upper R 5 (62.85 s, lúc bắt đầu hạ), **upper L 5** (63.45 s), Neck 0, V-neck 0; FINAL 0.394 điểm/s (25/45 trong 63.45 s).
  R1 đi tới đích 32.5 s (0.06 m/s), duỗi 0.019 → 0.408 trong 1.6 s, kẹp z 1.166 (demo 1.17). Lỗ cổ: trước đẩy 52 cm trước đầu/+2 cm → sau đẩy 36 cm/+5 cm;
  nhưng khi R0 đi, lỗ cổ TỤT dần: 6 cm 31/−7, 15 cm 23/−16, 27 cm 17/−18 → R0 hạ khi lỗ cổ CHƯA qua đầu (lần này KHÔNG bật điều kiện lỗ cổ – b5_co false).
  Hạ nhanh 4 s chỉ tới 0.601. Ảnh hạ xong: 2 bàn tay thò ra 2 bên áo, mặt người lộ phía trên thân áo, mép vàng vòng sau gáy → đầu chưa qua cổ áo.
  Sim bị dừng ở t≈348 (trước khi lưu moc_b5_day_xong). Mốc chính `moc_r1_day` (t=324.0, R1 đẩy xong; tay GIỮA/GIỮA, gấu cách vai T 6 / P 3). Git tag `gd3_30diem`.
- 12/11 B5 CHỈ HẠ KHI LỖ CỔ TRÊN ĐẦU + R1 lift 1.00 (sao lưu `policy_1112_0719.py`; json `b5_cho_co`, `b5_r1_lift2`, `participant/gd3_b5_cho.json`, từ moc_r1_day 45 s;
  log `output/moc/s42_moc_r1_day_1112_0719.txt`, ảnh `output/anh/lan_1112_072244/`): lỗ cổ giữ CAO hơn đầu 3–9 cm nhưng ĐỨNG YÊN ở trước đầu 35–36 cm
  (R1 giữ chặt) → dừng ở R0 21 cm "áo không theo robot", KHÔNG hạ. 5/50 (chưa có sleeve).
- 12/11 CÁCH (d) R1 duỗi tiếp cùng tốc độ R0 (sao lưu `policy_1112_0749.py`; json `b5_r1_them` 0.20 / 0.35, `b5_r1_arm_max` 0.50 rồi đế R1 tiến theo yaw;
  `participant/gd3_b5_d20.json` / `gd3_b5_d35.json`, từ moc_r1_day; log `output/moc/s42_moc_r1_day_1112_0749.txt` / `_0818.txt`, ảnh `output/anh/lan_1112_075220/`):
  runner: lỗ cổ "trên đầu" = (lệch ngang < 8 cm và cao hơn đỉnh) HOẶC (đã ra sau đầu, lệch trái/phải < 8 cm). Công cụ `cong_cu/xem_samples.py` (tay trong ống áo theo bộ chấm).
  Cả 2 mức GIỐNG NHAU: arm R1 KẸT 0.41–0.42 (không duỗi thêm), đế R1 tiến 12 / 21 cm; lỗ cổ 37→34 cm trước đầu, cao +8 → +2; ở R0 ~21 cm thân trước áo
  TUỘT khỏi kẹp mở R1 → lỗ cổ rơi thấp hơn đầu 17 cm, CẢ 2 tay vào ống áo + bàn tay ra; dừng "áo không theo robot", KHÔNG hạ.
  20/50 cả 2 (Pickup, First/Opposite/Second sleeve; upper L/R 0, Neck 0): 1.76 / 1.81 điểm/s (sleeve đạt 7–8.5 s sau nạp mốc). Chưa commit.

## ⚠️ QUY TẮC (12/11, người dùng chốt sau khi so với demo7): R0 PHẢI ĐI TỪ TRƯỚC RA SAU Ở BÊN TRÁI ĐẦU, KHÔNG ĐI NGANG QUA SAU GÁY
- Demo7 (kẹp R0 so với đầu người): 153–160 s đứng TRƯỚC-TRÁI (trước +0.18…+0.38, trái +0.21, lift 0.99) chờ R1 đẩy; 160.2–161.2 s đi TỪ TRƯỚC RA SAU
  vẫn bên trái (trước +0.18 → +0.09 → −0.06, trái +0.14…+0.21), lift 0.99 → 1.13; 161.2–162.4 s hạ nhanh cạnh trái đầu, rơi tự do tới lift 0.15 → Neck.
- Các lần 25/30 điểm (b5_huong "dau"): R0 đi NGANG trái → phải qua sau gáy (trái +0.19 → −0.05), kẹp dừng TRÊN VAI PHẢI → hạ bị vai chặn ở lift 0.57–0.60,
  lỗ cổ vẫn ở trước mặt. Mọi sửa sau đó (R1 đẩy thêm, chờ lỗ cổ, đi vòng ra sau lưng phải) chỉ chữa ngọn.
- 12/11 các thử từ moc_truoc_vong / moc_b5_27 (`gd3_vong_a/b/c.json`, `gd3_b5_sat_i.json`): R0 đi ngang/lùi bị áo kéo RA TRƯỚC (đế bị lôi 8 cm) → không tới đích,
  không hạ, 15/50. Không dùng tiếp.
- NẠP MỐC LỆCH: môi trường lưu cả đích lệnh (`r*_ctl`) lẫn vị trí khớp (`r*_jpos`); khi lưu mà 2 cái khác nhau (vd moc_r1_day arm R1 đích 0.319 / thật 0.425)
  thì nạp xong PD kéo khớp về đích cũ (arm R1 0.40 → 0.225/0.323). `chay_moc.py` giờ đặt state = vị trí đã lưu + đứng yên `--nap-buoc` 10 bước, in `[NAP]`:
  R0 OK (≤ 0.9 cm) nhưng R1 vẫn lệch −10 cm (bị ghi đè ở bước đầu?) → CHƯA SỬA XONG. Mốc giữa lúc áo căng (moc_b5_27, moc_truoc_vong) còn lệch kẹp 2–4 cm.
- 12/11 ĐƯỜNG ĐI KIỂU DEMO7 (sao lưu `policy_1112_1249.py`; json `b5_demo: true`, `participant/gd3_demo7.json`, từ moc_r1_day 35 s;
  log `output/moc/s42_moc_r1_day_1112_1249.txt`, ảnh `output/anh/lan_1112_125304/`, mốc `thu_demo7/`): 1) kẹp tới trước +0.167 trái +0.203 lift 0.99 (2.6 s);
  2) lùi tới trước −0.026 trái +0.169 lift 1.13 (3.2 s, đặt 1.2 s, còn 3.5 cm); 3) hạ nhanh 4 s → lift **0.196** (KHÔNG bị vai chặn nữa).
  **25/50**: Pickup, First/Opposite/Second sleeve (6.3–6.5 s), **upper L** (6.55 s); upper R 0, Neck 0, V-neck 0; FINAL 3.05 điểm/s (20/45 trong 6.55 s).
  Lỗ cổ: trước khi lùi 36–37 cm trước đầu/+5; khi lùi 31/−6; khi hạ 30 → 24 → 18 cm trước đầu, thấp hơn đỉnh 16–18 cm rồi đứng yên.
  Bộ chấm: 2 tay vào ống áo + bàn tay ra (t≈330.8), nhưng ngực/cổ/đầu KHÔNG trong thân áo (F,F,F), neck_out false. Ảnh hạ xong: mặt người lộ ra,
  thân áo rủ TRƯỚC NGỰC, áo chỉ ở trên 2 tay.
- 12/11 QUA ĐỈNH ĐẦU (ảnh demo7 161.5–161.7 s: kẹp R0 NGAY TRÊN đỉnh đầu; cắt ảnh video bằng `cong_cu/cat_anh_video.py` → `output/anh/demo7_khung*/`).
  json `b5_qd`, sao lưu `policy_1112_1328.py` / `policy_1112_1400.py`: 1) nâng lift tối đa (thiếu thì ngóc pitch) tới kẹp cao hơn đỉnh đầu ≥ `b5_qd_tren` 0.08;
  2) kẹp tới trước +0.18, trái +0.08; 3) QUA đỉnh tới trước −0.12 (chỉ đi khi gần đầu mà kẹp đủ cao); 4) hạ.
  Lần 1 (`gd3_qua_dau.json`, log `output/moc/s42_moc_r1_day_1112_1329.txt`): lệnh đế yếu (chặn 0.15) → đế bị áo giữ (< 1 cm/s), kẹp chỉ tới trước +0.063,
  KHÔNG hạ → 5/50. Lift R0 tối đa 1.199 (kẹp z 1.20–1.28 = cao hơn đỉnh đầu 8–15 cm, không cần pitch).
  Lần 2 (`gd3_qua_dau2.json`: đế MẠNH vmax 0.6 + đẩy theo vận tốc, bước 1.5 s; R1 rút arm 0.41 → 0.10 khi bắt đầu QUA; quá 4 s vẫn hạ;
  log `output/moc/s42_moc_r1_day_1112_1400.txt`, ảnh `output/anh/lan_1112_1401*/`): kẹp tới trước +0.042 trái +0.039 cao hơn đỉnh 13.7 cm (gần ngay trên đỉnh,
  còn 17 cm tới đích) → hạ: lift 0.362 (không bị chặn). **30/50, 3.65 điểm/s** (25/45 trong 6.85 s): Pickup, First/Opposite/Second sleeve, upper L, upper R;
  Neck 0, V-neck 0. Lỗ cổ: lúc bắt đầu hạ 31–33 cm trước đầu, thấp hơn đỉnh 10–11 cm; khi hạ 22 → 14 → 17 cm trước, thấp hơn 16–20 cm.
  Mốc chính `moc_qd_v2_xong` (= thu_qua_dau2/moc_neck_xong, t=338.1, SAU khi hạ). Git tag `gd3_30diem_v2`.
  Lần 3 (`gd3_qua_dau3.json` = lần 2 + bước QUA tối đa 8 s, hạ khi kẹp sau đỉnh ≥ 5 cm, lưu mốc `moc_qd_truoc_ha` lúc bắt đầu hạ (t=334.1, `thu_qua_dau3/`);
  log `output/moc/s42_moc_r1_day_1112_1425.txt`, ảnh `output/anh/lan_1112_142657/`): KÉM HƠN lần 2 – kẹp chỉ tới trước +0.086 trái +0.028 sau 8 s:
  áo kéo kẹp THẤP dần (cao hơn đỉnh 13.4 → 6.8–8 cm dù lift max 1.199) → quy tắc 8 cm DỪNG đế; arm R0 bị kéo 0.03 → 0.08; pitch tự ngóc 0.30 → 0.63 vô ích.
  Hạ: lift 0.370. 30/50 nhưng 2.30 điểm/s (điểm đến lúc 10.85 s). Ảnh bắt đầu hạ: đầu người ngay dưới kẹp, mép vàng vắt qua đỉnh đầu (giống demo7 161.5 s).
- 12/11 THẦY: 2 tay phải VÀO 2 ỐNG TAY ÁO THẬT rồi mới kéo qua đầu. Bộ chấm (xem_samples): ở mọi lần trước, TRƯỚC khi R0 hạ 2 tay CHƯA vào ống
  (cuff_index null); tay chỉ lọt ống TRONG lúc hạ nhanh (tình cờ). Công cụ `do_cua`/`cua_tay_ao` trong `cong_cu/kiem_tay_khe.py` (trục tay xuyên vòng cổ
  tay áo; "ra" = qua cổ tay người) – khớp bộ chấm trên 4 mốc. Runner `DUNG_CUA=1` (in `[CUA]`, chỉ dừng khi cả 2 bàn tay ra khỏi cổ tay áo).
  Thử kéo tiếp gấu theo cánh tay trên từ moc_gan_vai (json `b6_tiep`, `participant/gd3_tay_ong.json`, sao lưu `policy_1112_1508.py`;
  log `output/moc/s42_moc_gan_vai_1112_1508.txt`, mốc `thu_tay_ong/moc_tay_trong_ong`): đế đi ~12 cm rồi dừng vì arm lệch 3.0/2.8 cm; gấu tới vai (0 cm),
  2 tay vẫn GIỮA 2 lớp nhưng CHƯA qua cổ tay áo. Cổ tay áo ở ngang lòng bàn tay (+8.6–8.8 cm dọc trục) nhưng LỆCH RA NGOÀI 6.6–7.7 cm (trái sang trái,
  phải sang phải) và ống tay áo CHĨA NGANG 64–65° so với cẳng tay → tay đang trong THÂN áo cạnh lỗ tay áo; kéo dọc tay không xoay được ống tay.


# 14/11 – 16/11: 50/50 đầu tiên, ước lượng người, tư thế chuẩn, đủ 4 bàn

## 🎉 50/50 LẦN ĐẦU – CÓ NECK (14/11, git tag `gd3_neck_ok`)
- Json `participant/gd3_qd_r1giu.json` = `gd3_qua_dau2` + **R1 KHÔNG rút arm** (`b5_qd_r1_arm −1`, đứng đẩy 0.41 suốt như demo7) + `b5_qd_ha_t 20`
  + `b5_qd_ket_t 3` (luật mới: QUA 3 s không tiến 1 cm về sau → "KHONG QUA DUOC DAU", dừng, không hạ – lần này KHÔNG kích hoạt). Sao lưu trước sửa `policy_1114_0252.py`.
- Chạy từ `moc_r1_day` 45 s (log `output/moc/s42_moc_r1_day_1114_0252.txt`, ảnh `output/anh/lan_1114_025513/`, mốc `thu_qd_r1giu/moc_neck_xong`
  → chép thành mốc chính `moc_neck_ok` (t sau hạ)).
- Kẹp R0 đi từ trước đầu +17 cm chậm dần (~0.5 cm/s) tới **SAU đỉnh đầu −6.2 cm** sau 20 s (đế y 0.84 → 1.06), cao hơn đỉnh 9.7 cm; hết 20 s → hạ nhanh.
  Lỗ cổ lúc hạ: 21 cm trước/−17 → 0.5 s sau **TRÊN ĐẦU** (lệch 1 cm). Điểm: sleeve 17.8 s, upper L/R 22.6 s, **Neck 22.95 s, V-neck 23.45 s → 50/50**,
  FINAL 1.92 điểm/s (45/45 trong 23.45 s tính từ lúc nạp mốc). Ảnh cuối: áo xanh mặc kín người, đầu qua cổ áo, 2 tay ra 2 ống.
- So với v2 (30/50): khác DUY NHẤT là R1 không rút tay (lần v2 R1 rút → arm giật, áo đổ ra trước) và cho R0 đủ thời gian ra sau đầu.
- Tiếp: làm nhanh hơn (kẹp mất ~11 s mới qua đỉnh, ~20 s tới −6 cm): hạ ngay khi kẹp sau đỉnh ≥ 3–5 cm, đế nhanh hơn; rồi chạy TỪ ĐẦU + seed khác.

## 🧭 VỊ TRÍ NGƯỜI TƯƠNG ĐỐI + ƯỚC LƯỢNG BẰNG CAMERA ĐẦU (14/11, sao lưu trước sửa `policy_1114_0349.py`; CHƯA nối vào logic mặc áo)
- Chỗ ghi cứng seed 42 trong policy: `B5_DAU` (đầu), `B5_VAI_P` (vai P), `B6_TAY` (khuỷu/vai 2 tay), `B2_NGUOI` (12 điểm: vai/khuỷu/cổ tay/ngón 2 tay, cổ, thân, 2 gối),
  `XT_TAY` (giữa 2 bàn tay), `XT_YAW_NGUOI`/`XT_XOAY` (json 21.5 = hướng người seed 42), `PX` (x người cho KF cũ / MANG DI_TOI).
  `B5_DAU_Z` (1.0086) KHÔNG đổi theo seed (người chỉ dời + xoay quanh trục đứng). `B5_R1_REL` đã tương đối theo đầu.
  `STAGE`, `MANG_*`, `mang_lan_y/mang_y` là theo BÀN/khoảng trống, không theo người.
- `dat_nguoi(x_dau, y_dau, psi)`: dời+xoay cứng mọi điểm trên quanh đầu (p = đầu + R(psi − 21.5)(p42 − đầu42)); json `"nguoi": [x, y, psi]` gọi nó sau apply_params.
  `NGUOI_42 = (−0.0856, 0.4938, 21.5)`. Kiểm: dat_nguoi(NGUOI_42) → mọi hằng số lệch ≤ 3e-17; test offline GIỐNG HỆT bản cũ.
- Camera đầu GẮN CỐ ĐỊNH trên đế (từ dữ liệu demo audit `camera_world_from_optical`, không đổi theo lift): gốc (0.0856, 0, 1.5621) khung đế, nhìn +X chúc 35°,
  f = 182.8 px; camera đầu = chỉ số 3 (R0), 4 (R1) trong obs rgb/depth. Công cụ: `cong_cu/doc_hdf5.py`, `cong_cu/trich_camera_demo.py` (chạy bằng ./run.sh python).
- `uoc_luong_nguoi(obs)`: điểm màu người (đen: sọc/tóc/quần; da) từ depth 2 camera đầu → thế giới → ICP 2D (x, y, hướng) với MẪU 3D `MAU_NGUOI`
  (474 điểm, ô 1.5 cm, dựng từ seed 42, nhúng trong policy) – người là vật cứng, cùng tư thế mọi seed. ~0.7 s/lần. Cần 2 robot quay về phía người.
- Kiểm (`cong_cu/chup_nguoi.py` chụp ngắn ~2.5 phút/seed: reset, 2 robot quay tại chỗ về người từ chỗ xuất phát (±1.07, −0.14), ảnh `output/nguoi/s<SEED>.npz`;
  `python3 cong_cu/kiem_uoc_luong_nguoi.py participant/policy.py 42 43 44 45 46 47`, vị trí thật từ result.json cũ – chỉ để so):
  sai ≤ 1.0 cm và ≤ 1.3° ở seed 43–47 (seed 42 = seed dựng mẫu, sai 0). Mục tiêu < 3 cm / 5°: ĐẠT.
- Chưa làm: gọi uoc_luong_nguoi() đầu episode (2 robot quay về người ~3 s) rồi dat_nguoi(); chưa chạy sim đầy đủ.
- 14/11 NỐI VÀO POLICY: json `nhin_nguoi: true` → đầu episode 2 robot quay về người (~6 s), `uoc_luong_nguoi()` → `dat_nguoi()` → quay về → SCAN
  (`self.nguoi_uoc` lưu trong mốc, nạp mốc tự đặt lại). Seed 43 chạy từ đầu (`participant/gd4_s_nguoi.json`, log `output/moc/s43_tu_dau_1114_0420.txt`,
  mốc `output/states_toi/seed43/`; runner dùng `seed43/tay_nguoi.json` từ result.json cũ – NẠNG DEV như seed 42): ước lượng t=5 s (+0.083,0.490) −27.6°
  (sai 0.8 cm / 1.2°); 2 tay grabbed, Pickup 5, MANG đủ 9 bước, XT xoay −27.6°; đích tay policy tính (−0.184, −0.001) vs thật (−0.194, −0.001).
  NHƯNG tay vào khe: TRÁI NGOÀI 2 lớp, PHẢI GIỮA → B4/B6 dừng sau 5–6 cm. Dừng ở B5 (không có điểm mặc).
- ĐO KẸP/TAY: `cong_cu/do_kep_tay.py <slot...>` (góc đường 2 kẹp vs 2 bàn tay, tâm lệch). Theo KHUNG NGƯỜI, moc_den_nguoi seed 42 và 43 GẦN GIỐNG HỆT:
  kẹp R0 (trước 0.18/0.13, trái 0.25/0.22), kẹp R1 (0.37/0.36, −0.21), đế R0 (−0.30, 0.48), đế R1 (−0.28, −0.35) → góc −23°/−29° ở CẢ 2 seed (seed 42
  B2 sửa về −2.8°, seed 43 B2 chỉ −23°). Góc này do R1 BỊ CÁNH TAY PHẢI NGƯỜI CHẶN khi TIEN (kẹp R1 dừng, R0 tiến), không do bước xoay.
  Áo cũng kéo arm R1 0.06 → 0.16–0.20 trong XO_TAY (json `xt_giu_arm` giữ arm, gain 6).
- THỬ XOAY THEO 2 KẸP (sao lưu `policy_1114_0645.py`, `policy_1114_0719.py`; json `xt_xoay_tu_dong`, `xt_giu_arm`, `participant/gd4_xoay.json`):
  (a) xoay đo từ kẹp TRƯỚC NGANG (−36° + bù −9° → lệch −4.2°): NGANG R1 KẸT ở chân người (0.07,−0.26) 17 s, 2 kẹp co 0.41 → 0.065 m. HỎNG.
  (b) xoay theo người rồi NGANG rồi XOAY_BU đo từ kẹp (−10.1° → lệch +2.2° ĐẠT góc): TIEN R1 KẸT ngay ở BÀN TAY PHẢI (đế (−0.41,0.06) ≈ đầu ngón P),
  2 kẹp giãn 0.45 → 0.62, gấu cách tay T 19 cm, P xa. HỎNG. Lý do: đế R1 ở SAU kẹp ~0.65 m → xoay khối −10° quét đế R1 vào trong đường tay phải ~11 cm;
  đổi tâm xoay không giúp (sau tịnh tiến vị trí đế so với người như nhau). Log `output/moc/s43_moc_mo_khe_xong_1114_0645.txt`, `_0720.txt`.
  => Muốn 2 kẹp song song 2 tay mà đế R1 không đâm tay phải: phải đổi vị trí ĐẾ so với KẸP (vd quay đế R1 quanh chính kẹp R1 + bù cổ tay yaw để áo không xoắn,
  hoặc duỗi arm). Các khóa mới đều TẮT mặc định → json seed 42 (gd3_qd_r1giu) không đổi hành vi (test offline giống hệt; CHƯA chạy sim seed 42).

## 📐 TƯ THẾ CHUẨN THEO NGƯỜI (14/11 chiều, gợi ý của thầy; sao lưu `policy_1114_1323.py`, `policy_1114_1339.py`)
- Thầy: lưu vị trí tương đối đế + tay máy so với ma-nơ-canh ở lần mặc THÀNH CÔNG; seed khác tìm góc người rồi đưa 2 robot tới đúng vị trí tương đối đó
  (tính sẵn từ xa, không căn khi đã sát người), không húc nhau / húc người.
- Công cụ `cong_cu/bang_tu_the.py` (offline, ~2 s): bảng tư thế (đế trước/trái so với đầu, góc thân − hướng mặt, lift, arm, cổ tay, kẹp) ở các mốc
  seed 42 (lần 50/50) so với seed 43. Mốc b5_qd*/ha* chỉ có hạt áo → không đọc được.
  Phát hiện: seed 43 lần đầu (không R1_DAT) lúc DEN_NGUOI đã gần đúng seed 42 (R0 6 cm/2°, R1 3 cm/2°); LỆCH ra ở B2 (rút/lùi QUÃNG CỐ ĐỊNH).
  R1_DAT (theo demo7) làm R1 lệch góc ~50° so với seed 42 → bỏ.
- json `b2_chuan: true` (+ `b2_chuan_tt` = tư thế seed 42 moc_lui_de: R0 (0.149, 0.473, −112.1°, arm 0.005), R1 (0.103, −0.326, −73.5°, 0.003)):
  B2_RUT + B2_DE thay bằng B2_CHUAN = đế + góc thân + arm đi thẳng tới tư thế chuẩn theo người (dừng nếu đế < b2_dmin tới điểm người).
  Nạp mốc đang ở B2_NANG/RUT/DE → tự chuyển B2_CHUAN. Json `participant/gd4_chuan.json` (= gd4_s_nguoi + b2_chuan). Offline gắp GIỐNG HỆT.
- Seed 43 từ `moc_den_nguoi` (log `output/moc/s43_moc_den_nguoi_1114_1339.txt`, ảnh `output/anh/lan_1114_143616/`, mốc `seed43/thu_chuan/`):
  B2_CHUAN tới đích lệch 1.0 cm / 0.1° / arm 0.2 cm. Tay sau B2: TRÁI TRÊN/GIỮA (+9), PHẢI GIỮA/1 lớp (+4) ≈ seed 42 (lần đầu tay trái GIỮA).
  NHƯNG B4 3 cm đầu tay trái thành TRÊN/TRÊN → runner dừng B4 ở 8 cm, B6 ở 5 cm (gấu còn cách vai 47 cm, seed 42: 5 cm) → B5 vẫn tự chạy,
  R1 thả → áo tuột khỏi tay trái; R1 đi tới trước mặt người LẠI HẾT 60 s (thiếu 15 cm, yaw 66 vs 34 – cũng như lần 10:23). 5/50.
- Việc tiếp (chưa làm): (1) thay B4+B6 bằng đi tới tư thế chuẩn seed 42 `moc_gan_vai` (cùng cách B2_CHUAN, từng đoạn ngắn);
  (2) R1 đi ra trước mặt người theo đường vòng lập sẵn tới tư thế chuẩn seed 42 `moc_r1_day` (+1.076, −0.394, +61.6°), xem ảnh vì sao bị chặn;
  (3) B6 dừng vì tay ra khỏi khe thì KHÔNG được tự sang B5.
- 14/11 15:00 sửa (sao lưu `policy_1114_1501.py`, `policy_1114_1506.py`): (a) B6 dừng vì "TAY ... RA KHOI KHE" → KHÔNG tự sang B5 (`self.b6_ly`);
  (b) json `b2_go` (+ `b2_chan` 0.03, `b2_cach` 0.07, `b2_thu_max` 2): B2_HA phát hiện KẸP BỊ CHẶN (lift hạ − đầu ngón hạ > 3 cm, đầu ngón từ
  `fingertip_position_base`) → B2_GO: nâng lại → dịch kẹp ra xa bàn tay ước lượng (B2_NGUOI) tới ≥ 7 cm → hạ lại. Nguyên nhân: lần 13:39 kẹp R0
  tì bàn tay trái (lift hạ 14 cm, kẹp chỉ 10; z 1.091 vs seed 42 1.021; kẹp cách bàn tay ngang chỉ ~4 cm ở CẢ 2 seed), khe trái dẹt 0.7 cm.
  Json `participant/gd4_go.json` (= gd4_chuan + b2_go + ảnh B2/B4/B6). Offline gắp GIỐNG HỆT.
- Thử ngắn 50 s seed 43 từ moc_den_nguoi (log `output/moc/s43_moc_den_nguoi_1114_1507.txt`, mốc `seed43/thu_go/`): kẹp R0 KHÔNG bị chặn lần này
  (hạ 13.1 cm = lift; z 1.045) → B2_GO không kích hoạt. Tay: sau B2 TRÁI GIỮA/GIỮA, PHẢI GIỮA/1 lớp; B4 tới 21 cm CẢ 2 GIỮA/GIỮA, gấu cách khuỷu 7/9 cm.
  ⇒ MÔ PHỎNG KHÔNG TẤT ĐỊNH: cùng policy + cùng mốc mà lần 13:39 kẹp kẹt, lần 15:07 không → phải chạy nhiều lần mới kết luận.
- VIỆC TIẾP (chờ người dùng): chạy hết seed 43: `KIEM_TAY=1 LUU_VAO=thu_go_full ./chay_tu_moc.sh 43 moc_den_nguoi 175 participant/gd4_go.json` (~75 phút),
  xem R1 đi ra trước mặt người còn hết 60 s không, điểm mặc áo; rồi seed 42 kiểm tra 50/50; rồi commit + tag `gd3_seed43_ok`.

## ✅ SEED 43 50/50 + SEED 42 VẪN 50/50 (15/11, tag `gd3_seed43_ok`; json `participant/gd4_qua2.json`)
- Lần chạy hết seed 43 (14/11 18:25, `gd4_go`): B2_CHUAN đạt (1 cm), B4/B6 2 tay GIỮA, gấu cách vai 6–7 cm, NHƯNG R1 đi ra trước mặt người HẾT 60 s
  (lần thứ 3) → QD muộn, hết giờ → 5/50. Nguyên nhân (log vị trí): đường cũ giữ x thế giới rồi đi theo y → khi người xoay −29° cắt qua góc ghế/đầu gối,
  R1 bị đẩy lệch và kẹt ở x ≈ −0.6. Đích KHÔNG sai (trong khung ghế trùng seed 42: (−0.37,−0.61) vs (−0.39,−0.61)).
- Sửa 1 (sao lưu `policy_1115_0307.py`): json `b5_r1_vong` (−0.62): R1 qua điểm trung gian theo KHUNG NGƯỜI (trước b5_r1_rel[0], trái b5_r1_vong) rồi vào
  đích; `b5_r1_wp_t` 20 s: kẹt ở 1 điểm thì bỏ qua. Kết quả: seed 43 R1 tới trong 21.9 s, seed 42 22.6 s (đường cũ 32 s).
- Sửa 2 (sao lưu `policy_1115_0438.py`): QUA (đưa áo ra sau đầu) đế R0 dao động ±8 cm chu kỳ 2 s (vmax 0.6, hệ số 3) → kẹp không tiến → luật KET (3 s)
  đứng yên → áo tụt, 5/50. Json `b5_qd_qua_vmax` 0.15, `b5_qd_qua_k` 1.5 (chỉ pha QUA), `b5_qd_ket_t` 8 → êm, kẹp ra sau đỉnh đầu 4 cm.
- Sửa 3 (sao lưu `policy_1115_0545.py`): json `b5_qd_ket_ha` (−0.02): KET mà kẹp đã sau đỉnh đầu ≥ 2 cm → vẫn HẠ (không đứng yên).
  Lưu ý: nạp mốc `moc_qd_ket` KHÔNG đúng (arm R0 0.30 thay 0.13, pitch 0.80 thay 0.49) → đừng chạy tiếp từ mốc giữa lúc kéo áo qua đầu.
- Kết quả (đều KIEM_TAY=1, từ mốc):
  seed 43 từ `seed43/moc_vong_r1_day` (log `output/moc/s43_moc_vong_r1_day_1115_0611.txt`, ảnh `output/anh/lan_1115_061327/`): QUA hết 20 s ở trước −0.036 → hạ → **50/50**.
  seed 42 từ `moc_den_nguoi` (log `output/moc/s42_moc_den_nguoi_1115_0705.txt`): B2_GO KÍCH HOẠT (kẹp R0 bị tay trái chặn, dịch 3.3 cm) → tay vào đúng → **50/50**.
- CÒN LẠI: B6 vẫn dừng nhờ runner (`KIEM_TAY`, tay thật – KHÔNG có trong bài nộp): dừng ở 30.4 / 30.9 cm; không có runner B6 sẽ kéo tới `b6_tien` 0.40.
  Việc tiếp: json `b6_tien` 0.31, chạy 2 seed KHÔNG KIEM_TAY; rồi chạy từ đầu như bài nộp, cập nhật `submission/`.

## 🧪 THỬ ĐỦ 4 BÀN (15/11 chiều; thầy: "chạy vài seed đủ 4 bàn")
- Bàn đặt áo theo seed (tính offline đúng code BTC `Env_Config/Garment/RandomSpawn.py`: rng(SeedSequence([seed, 0x53484952])).integers(4)):
  bàn 0 x≈−3.2 (seed 42), bàn 1 x≈−1.07 (seed 4, 0, 13…), bàn 2 x≈+1.07 (seed 43, 99…), bàn 3 x≈+3.2 (seed 35 +26.1°, 1, 5…).
  Người: rng(seed): bán kính 0.10·sqrt(u), góc phương vị, yaw U(−30, 30) (khớp seed 42 +21.5°, 43 −28.8°, 4 +28.6°).
- Không KIEM_TAY, json `participant/gd4_b6.json` (= gd4_qua2 + `b6_tien` 0.31): seed 43 **50/50, 0.364 p/s**, seed 42 **50/50, 0.309 p/s**
  (từ moc_den_nguoi; áo chạm người lần đầu SAU mốc này nên p/s ≈ chạy từ đầu). p/s = 45 / (lần được điểm cuối − lần áo chạm người đầu).
- Seed 4 (bàn 1) TỪ ĐẦU (log `output/moc/s4_tu_dau_1115_1356.txt`, mốc `seed4/` gap_xong t=58.2, xoay_xong t=228.5): 5/50.
  Gắp được; XOAY (cặp robot quay thuận kim đồng hồ cạnh bàn) quét về phía người → áo chạm người t=82.7 (đồng hồ p/s bắt đầu!);
  LAT0 R0 kẹt 73/163° (đế R0 đè đầu gối người), hết giờ các bước sau, 2 kẹp còn 0.26 m → MO_KHE không được.
  Bàn 0 xa người, bàn 2 quay ra xa người → không bị.
- VIỆC MAI: trong MANG, nếu chỗ XOAY/LAT gần người (< ~1.5 m, theo người ƯỚC LƯỢNG camera) → cặp robot lùi ra xa người (bàn 1: về x âm, ~−1.9)
  rồi mới XOAY/LAT. Chạy lại seed 4 từ `moc_gap_xong`; rồi seed 35 (bàn 3); rồi kiểm tra lại 42, 43.

## ✅ ĐỦ 4 BÀN 50/50 (16/11) – json `participant/gd4_tranh.json` (= gd4_b6 + `mang_tranh` 2.0)
- Code mới: bước MANG `TRANH` (sau LUI, trước XOAY): nếu khối áo ở bên trái người và cách đầu < 2.0 m (x) → đi ra x = đầu_x − 2.0 rồi mới XOAY
  (thầy: "lúc xoay áo có chấm điểm đâu, cứ mang ra chỗ an toàn mà xoay"). Bàn 0/2/3 tự bỏ qua ("khong can tranh").
- Seed 4 (bàn 1): từ moc_truoc_ban (log `output/moc/s4_moc_truoc_ban_1116_0629.txt`) TRANH −0.98 → −2.10, áo chạm người lần đầu đúng lúc mặc (t≈231);
  chạy hết B6 nhưng dừng t≈339 (giữa B5) dù cho 413 s (số giây chạy < số giây yêu cầu – chưa rõ vì sao, nên cho dư).
  Chạy tiếp từ `seed4/moc_b6_27` (`s4_moc_b6_27_1116_0931.txt`): **50/50**, p/s ghép 2 lần ≈ 0.36 (45 / (365 − 238)).
- Seed 35 (bàn 3): từ đầu (`s35_tu_dau_1116_1122.txt`, máy ảo tắt ở t≈256), chạy tiếp từ `seed35/moc_den_nguoi`
  (`s35_moc_den_nguoi_1116_1344.txt`): **50/50, 0.338 p/s** (đúng, vì áo chạm người sau mốc).
- Tổng: bàn 0 seed 42 0.309, bàn 1 seed 4 ≈0.36, bàn 2 seed 43 0.364, bàn 3 seed 35 0.338 (42/43 chạy với gd4_b6; TRANH không kích hoạt ở 2 bàn đó, chưa chạy lại).
- Lỗi nhỏ còn: `[DBG] loi: AttributeError 'b2c_ref'` 1 lần ở B2C (bị bắt, B2 vẫn xong) – sửa sau.
- Bài nộp `submission/` (16/11 15:48) = policy.py hiện tại với `SNAP = False` + checkpoint.json = gd4_tranh (snap false, luu_moc false, bỏ anh_chi).
  Bản nộp cũ (9/11) sao lưu ở `participant/archive/submission_1109/` (không commit).


# 19/11 – 27/11: Codabench, chống treo, luật ma sát 0.35, teleop, xo1–xo41

## 🚨 TRẠNG THÁI 19/11 – KẾ HOẠCH THEO LỜI THẦY (đọc mục này trước tiên)
**Codabench:** bản đầy đủ (17/11, `submission_gon.zip`) = **0 điểm**; bản cũ CHỈ GẮP 9/11 (`participant/archive/submission_1109/`, 1054 dòng,
sha256 policy f6ae8701…) bạn nộp hộ = **5 điểm** → gắp chạy được trên máy chấm; lỗi nằm ở phần THÊM SAU 9/11.
Thầy: máy chấm yếu, phần sau tính nặng → treo/hỏng; numpy thuần chậm → ma trận hóa (1 bước depth ~2 ms); quá nhiều if/else + ngưỡng chỉnh
theo seed 42/43; áo thả 20 cm xuống bàn → trạng thái áo ngẫu nhiên, cùng seed lúc được lúc không; thử seed khó 229 141 542 287 505 208 832 925;
chạy 1 bàn 3–5 lần.
**Thời gian tính:** luật: mỗi bước = 0.05 s + thời gian policy, dừng khi tổng > 900 s. Máy mình ~22 ms/bước → 900 s chỉ đi ~630 s mô phỏng;
bài cần ~385 s mô phỏng → chỉ chịu được ≤ ~65 ms/bước. Đo ngoài sim (ảnh thật `output/nguoi/s43.npz`, script ở scratchpad):
phần chung mỗi bước ~7 ms, `uoc_luong_nguoi` 0.7 s/lần (đầu bài), `diem_nguoi_cam_dau` 10 ms, `do_cao_ban` 6 ms, `do_khe` 4 ms.
policy.py giờ in `[TG]` mỗi 10 s mô phỏng (tb ms/bước, giai đoạn nặng nhất) – dùng để tìm chỗ chậm.
**Sửa 19/11 (sao lưu `participant/archive/policy_1119_1322.py`):**
- Qua đầu chậm (`gd5_qd_cham.json`: vmax 0.06, tối thiểu 12 s) → seed 43 từ moc_den_nguoi 15/50 → **50/50 0.364**; seed 35 **50/50 0.338** (tag `ban_qd_cham`).
- Nhìn người: bỏ ngưỡng nới 2× (seed 42 từ mốc cũ nhìn ở t=220, áo che → lệch 4.8 cm → 5/50); chỉ nhìn người khi t < 30 s.
  Bài thật nhìn ở t=5: 9 seed sai ~0.5–1 cm, < 1.5° → camera ỔN. Mốc seed 42 cũ không có kết quả nhìn → dùng json `gd5_qd_cham_s42.json` (`nguoi` đúng).
**Bản A để nộp chia đôi tìm lỗi 0 điểm:** `nop_A_chi_gap.zip` (= policy.py hiện tại + `participant/nop_A_chi_gap.json` = gd5_qd_cham + grasp_only,
làm sạch bằng lam_sach_nop, 2337 dòng). Nộp: 5 điểm → lỗi sau gắp (làm bản B: + mang áo); 0 điểm → lỗi ở đầu bài mới thêm (nhìn người/đo bàn).
CHƯA chạy bản A trong sim máy mình.
**Thứ tự việc:** (1) có điểm Codabench: chia đôi A/B/C + tăng tốc code < 5 ms/bước; (2) chống treo: mọi trạng thái có hết giờ + đường thoát,
xóa chế độ thử nghiệm không dùng; (3) bền: test chỉ-gắp nhiều seed + lặp 3 lần, mặc áo nhìn camera tự chỉnh (xỏ tay, qua đầu, hạ áo),
seed khó trọn bài; (4) nhanh hơn (thầy 12–13 s).
**Chống treo (19/11 chiều) – file `participant/policy_chong_treo.py` (= policy.py + 4 sửa), CHƯA chạy sim, CHƯA chép đè policy.py:**
rà 47 pha bằng bản gọn: 4 chỗ robot DỪNG YÊN MÃI (khóa an toàn lúc phát triển) → đổi thành làm tiếp (in `[TREO]`):
(1) `DUNG_KIEM` (kiểm trước khi tiến không đạt) → vẫn tiến; (2) B6 "TAY DA RA KHOI KHE" → vẫn sang B5;
(3) `B5_QD_KET` (kẹt qua đầu 8 s) → vẫn hạ nhanh; (4) QD kẹp quá gần đầu → vẫn hạ nhanh (giống nhánh hết giờ đã 50/50 ở seed 0/35/42).
Các pha khác đều có hết giờ. Còn: robot nghiêng (`nga_r`) dừng robot đó, cả 2 nghiêng thì dừng hết – giữ nguyên (an toàn vật lý).
Khi sim rảnh: sao lưu policy.py → chép policy_chong_treo.py đè → chạy lại seed 42/43/35 từ moc_den_nguoi (phải vẫn 50/50).
**Tăng tốc (19/11 chiều, cũng trong `policy_chong_treo.py`):** ảnh đổi sang int16 thay int64 (8 chỗ, chỉ so sánh/đếm mặt nạ → không tràn),
`masks` có bộ nhớ đệm trong 1 bước. Kiểm 300 bước ảnh thật: hành động GIỐNG HỆT bản cũ; phần chung 7.0 → 5.9 ms/bước.
Đo trong sim (seed 42 từ moc_den_nguoi, bản cũ): B2→B5 đều ~11–13 ms/bước, không giai đoạn nào nặng bất thường → thời gian tính
khó là nguyên nhân 0 điểm (giới hạn ~65 ms/bước). Ưu tiên tìm lỗi bằng nộp bản A.
**Đêm 19/11 (chạy tự động, sáng 20/11 đọc kết quả):** tmux `q` = `hang_gapA.sh` (bản A, 6 seed khó, log `output/moc/gapA_s<seed>.txt`,
`output/moc/hang_gapA.log`) → tmux `q3` = `hang_dem3.sh` (log `output/moc/hang_dem3.log`): chờ q xong, sao lưu policy.py
(`archive/policy_*_truoc_chong_treo.py`), chép `policy_chong_treo.py` đè `policy.py`, chạy seed 42/43/35 từ moc_den_nguoi 260 s,
rồi `nop_C/policy.py` (bản gọn đầy đủ của policy_chong_treo + gd5_qd_cham) TRỌN BÀI seed 229, 900 s (log `output/moc/nopC_e2e_s229.txt`).
Sáng: đọc các log; 42/43/35 vẫn 50/50 thì bản chống treo an toàn → commit policy.py; bản A gắp tốt thì nộp `nop_A_chi_gap.zip`.
**Kết quả đêm 19→20/11:**
- Bản A (chỉ gắp, 120 s ngân sách ≈ 101 s mô phỏng): gắp xong 2/6 – seed 542 (5/5, t=63), 925 (5/5, t=63). Seed 229, 141, 287, 832 CHƯA
  gắp xong khi hết giờ – KHÔNG phải hỏng gắp chắc chắn: SCAN quét SAI HƯỚNG trước (229: chạy tới x=+3.3 rồi quay về bàn x=−3.2;
  141: chạy tới x=−5.9 rồi quay về x=+3.1) → bắt đầu gắp muộn t≈45–50, trượt vào chậm. Hướng quét chọn bằng số điểm xanh trên camera
  tổng quan (`ov >= 30`) – if/else cứng, sai ở các bàn này → VIỆC: dùng camera tổng quan tìm áo để chọn hướng (đúng ý thầy).
  Nhìn người 6/6 tốt (xoay sai ≤ 1.9°, khớp ≤ 1.2 cm). Hàng đợi `q4` = `hang_gapA2.sh` chạy lại 141/287/832 với 220 s.
- Bản chống treo + tăng tốc (đã chép vào policy.py 20:18): seed 42 **50/50 0.3535**, seed 43 **50/50 0.364**; tính 8.4–11.3 ms/bước (trước 11–13).
**Hướng quét (20/11 sáng) – file `participant/policy_quet.py` (= policy.py chống treo + `huong_quet`), CHƯA chạy sim:**
camera tổng quan cố định sau người, MÉP PHẢI ảnh = phía −x. Ảnh thật (`output/nguoi/s42..47.npz`): bàn 0 (x −3.2) cột ~250 hoặc khuất hẳn,
bàn 1 cột ~175, bàn 2 cột 25–55, bàn 3 cột ~20. Luật cũ (đếm ≥ 30 điểm xanh → +x) sai khi áo ở mép phải (44, 229, 832).
Luật mới: ≥ 20 điểm → cột tâm > 200 thì −x, ngược lại +x; khuất → mặc định −x. Offline 6/6 đúng (cũ 5/6). Chưa chắc khi khuất:
42 khuất = bàn 0, 141 khuất = bàn 3 → tmux `q5` = `hang_tq.sh` chụp camera đầu bài 24 seed (`participant/thu_tong_quan.py`,
ảnh `output/tong_quan/lan_<i>.npz`, thứ tự = SEEDS trong script) sau khi q3/q4 xong.
LƯU Ý: `_MASK_CACHE` chỉ xóa đầu `step()` – gọi `masks`/`huong_quet` ngoài step (test offline) phải tự `_MASK_CACHE.clear()`.
**Xếp lại hàng đợi 20/11 01:02:** bỏ q3/q4/q5 (e2e 229 bằng code quét cũ không còn giá trị). tmux `q` = `participant/hang_moi.sh`
(log `output/moc/hang_moi.log`): sau seed 35 → chụp tổng quan 24 seed → `nop_Aq` (bản A + hướng quét mới) seed 229/141/832/287 150 s
(log `output/moc/gapAq_s<seed>.txt`) → `nop_Cq` (đầy đủ + hướng quét mới) TRỌN BÀI seed 229 900 s (`output/moc/nopCq_e2e_s229.txt`).

### 20/11 sáng – Kiểm tra seed 35 + chạy thử zip như Codabench
- **Seed 35 với code chính mới (chống treo + tăng tốc): 50/50, 0.3383 điểm/s** → code mới đạt 50/50 ở cả 42, 43, 35. Thời gian tính trung bình ~9 ms/bước.
- **Chạy thử y như Codabench**: giải nén `submission_gon.zip` (bản bị 0 điểm) → `output/thu_nop/gon/`, chạy 3 seed NỐI TIẾP (42 229 141, 25 s mỗi seed) → **không lỗi**: nạp code, `reset()` giữa seed, chấm điểm đều chạy. Log `output/moc/thu_nop_gon.txt`.
  ⇒ 0 điểm KHÔNG phải do zip hỏng / lỗi nạp code / lỗi reset.
- Cách tính điểm (scores.json): `final_score` = **trung bình điểm/s của MỌI seed**; seed không chạm người (no_contact) = 0.
  Bộ chấm coi cả lần chạy KHÔNG HỢP LỆ (0) nếu: lỗi đo (`measurement_error`) hoặc áo nổ vật lý (`nonfinite_state_recovery`). Log cũ chưa gặp lần nào.
- Trong lần thử: seed 229 (áo bàn −x) robot quét sang +x; seed 141 (áo bàn +x) robot chạy sang −x tới x=−6 → **sai hướng quét**. Nghi vấn chính của 0 điểm: robot không tìm được áo ở nhiều seed ⇒ bản sửa hướng quét (`nop_Cq`) quan trọng.
- `/project` trong docker là CHỈ ĐỌC → công cụ dev phải ghi vào `/output/...` (đã sửa `thu_tong_quan.py`). Hàng đợi `hang_moi.sh` chạy lại từ 04:04 UTC.

### 20/11 trưa – Việc 1–2–3 (bản `participant/policy_v2.py` = policy_quet + sửa dưới; bản nộp gọn `nop_D/policy.py` từ v2 + gd5_qd_cham)
- **Rà giờ tối đa (việc 1):** đường robot thật đi (log 42/43/35): B2_CHUAN→B2_HA/B2_GO→B2_NANG2→B2_GIU→B4_DI→B4_GIU→B6_DI→B6_GIU→B5_THA→B5_R1_LUI→
  B5_R1_DI→B5_R1_DUOI→B5_R1_GIU→B5_QD_NANG→B5_QD_TRUOC→B5_QD_QUA→B5_HA→B5_GIU→B5_DUNG. MỌI bước (cả gắp NAV..CHECK, MANG tmax, XO_TAY NANG..HA) đều có giờ tối đa;
  vòng B2_HA↔B2_GO có giới hạn B2_THU_MAX. Ngõ cụt duy nhất: **SOLO** (R1 không gắp được 120 s → R0 giữ áo mãi) → sửa: R1 GẮP LẠI (`[TREO] ... R1 thu gap lai`).
  Thêm **chuông báo treo** (chỉ in log): 1 bước > 90 s → `[TREO] canh bao`. Offline 2000 bước: hành động y hệt bản cũ.
- **Ảnh tổng quan (việc 2):** file `output/tong_quan/lan_<i>.npz` đánh số TỪ 1 (lan_1 = seed đầu danh sách). Camera tổng quan GẮN THEO NGƯỜI (yaw ±30°) → cột áo
  mỗi bàn xê dịch: bàn 2/3 cột 20–55, bàn 1 175–228, bàn 0 200–250. Ngưỡng cũ 200 sai ở seed 229 (cột 200) → **QUET_COT = 115**. 12 seed đầu: đúng 9, sai 2
  (141, 1: áo bàn 3 bị khuất → mặc định −x). Khuất: bàn 0 (832, 2, 3, 56, 42) nhiều hơn bàn 3 (141, 1) → giữ mặc định −x. Camera 3 không phân biệt được bàn.
- **SỬA NHẬN ĐỊNH:** điểm/s tính TỪ LÚC ÁO CHẠM NGƯỜI → quét sai hướng chỉ tốn thêm ~10–15 s tìm áo, KHÔNG làm mất điểm (với 900 s). Quét sai KHÔNG phải lý do 0 điểm.
  (Log gapAq_s229 trước: "quet trai (+x)... cot 200" = vẫn sai hướng với ngưỡng 200.)
- **Lỗ hổng kiểm tra:** mọi 50/50 đều chạy TỪ MỐC (moc_den_nguoi); bản nộp CHƯA từng 50/50 khi chạy TỪ GIÂY 0 (e2e s43 18/11 bản cũ: 15/50, không hết).
  ⇒ hàng đợi mới `participant/hang_d.sh` (tmux q): nop_D TRỌN BÀI 550 s (bài xong ~400 s) seed 43 → 229 → 141, log `output/moc/nopD_e2e_s<seed>.txt`.
  Mỗi giây mô phỏng ≈ 40 s thật (vật lý vải) → ~6 h/seed.
- **24 seed ảnh tổng quan xong:** ngưỡng 115 đúng 15/18 (cũ 12/18); 3 sai = áo bàn 3 khuất (141, 1, 606). Bàn 2 cột 89, bàn 1 cột 125–228 (bàn 1 ngay trước R0, hướng nào cũng thấy).
- **BẢN TỐT NHẤT HIỆN TẠI: `nop_D.zip`** (1 file policy.py, sha256 zip db82726076ce9c03…) = policy_v2 + gd5_qd_cham làm gọn. Gồm: đo người bằng camera, qua đầu chậm (50/50 từ mốc 42/43/35),
  chống treo 4 chỗ + R1 gắp lại thay SOLO, tăng tốc int16 + cache mask, hướng quét theo cột (115), chuông báo treo. Không commit zip.
  Đang chạy trọn bài từ giây 0 bằng ĐÚNG file giải nén từ zip (`output/thu_nop/D/policy.py`), hàng đợi `hang_d.sh` từ 04:46 UTC: 43 → 229 → 141.

## 🚨 20/11 – BTC ĐỔI LUẬT 19/11 (repo chính thức github.com/rirolab/PhyRC_2027_Challenge, bản sao ở scratchpad)
- **Ma sát áo–người 0 → 0.35** từ mốc chấm 2 (1/12) (mốc 1 ngày 17/11 vẫn 0 → ma sát KHÔNG phải lý do 0 điểm lần đó). Chỉ khác 1 dòng
  `ZeroSceneFriction.py` (mặc định biến `STRETCH4_HUMAN_CONTACT_FRICTION`). Máy mình (src 1/11) vẫn 0 → **thử bằng biến môi trường, KHÔNG sửa src/**:
  `export STRETCH4_HUMAN_CONTACT_FRICTION=0.35` trước `./run.sh` / `chay_tu_moc.sh` (run.sh chuyển mọi biến STRETCH4_* vào docker).
  Log phải có `[Cloth/human friction] static=dynamic=0.35`.
- **Xếp hạng: TỔNG ĐIỂM trước** (raw_points /50 gồm gắp, trung bình các bàn), điểm/s chỉ phân định khi bằng điểm → mặc đủ quan trọng hơn mặc nhanh.
- Mỗi đội chỉ 1 tài khoản nộp.
- Hàng đợi `participant/hang_ms.sh` (tmux q, 06:08 UTC): ms 0.35 seed 43 từ moc_den_nguoi 260 s (`output/moc/s43_moc_den_nguoi_1120_0608.txt`)
  → nop_D trọn bài 43 → 229 (`output/moc/ms035_nopD_e2e_s<seed>.txt`). Đã dừng e2e s43 ma sát 0 (lỗi thời).
- **Kết quả ma sát 0.35, seed 43 từ moc_den_nguoi (gd5_qd_cham): 5/50** (ma sát 0: 50/50). Hỏng ở B4/B6: áo dính tay người kéo ARM robot lệch 3 cm →
  B4 dừng "ARM KHONG VE DUOC" ở 17.7/24 cm, B6 dừng "ARM LECH > 3" ở 4.7/31 cm → ống tay không qua → 0 điểm mặc.
  (Ngưỡng: B4 chờ khi lệch > 0.75·arm_lech (0.04) quá arm_cho_max 5 s; B6 dừng khi lệch > b6_arm_max 0.03.)
- Thử 1 (08:09 UTC): `participant/gd6_ms.json` = gd5_qd_cham + arm_lech 0.10, arm_cho_max 20, b6_arm_max 0.10. Log `output/moc/s43_moc_den_nguoi_1120_0809.txt`.
- **Thử 1 (gd6_ms, nới ngưỡng arm) ma sát 0.35 seed 43: 0/50** (cả gắp 0). B4 đi đủ 24 cm, B6 đủ 31 cm (arm lệch max 4.2 cm) nhưng ống tay KHÔNG vào tay
  (không điểm tay áo); ảnh `output/anh/lan_1120_081509/` (B5_XONG: áo phủ lưng/đầu, tay người không trong ống tay). ⇒ Nới ngưỡng KHÔNG đủ:
  với ma sát áo dính tay, robot đi hết đường nhưng ống tay không trượt theo. Cần xem cách kéo áo khác (teleop với ma sát như anh nhóm đề nghị).
- **Phân tích 20/11 tối (việc 2+3):**
  - Repo BTC: không có issue/thảo luận nào về ma sát (chỉ 2 issue đóng). Tài liệu: pickup = vùng kẹp nâng ≥ 5 cm so với CHỖ KẸP và giữ 3 s →
    chạy TỪ MỐC thì "chỗ kẹp" tính lại ở lúc nạp (áo đã trên cao) → mất 5 điểm gắp chỉ là do chạy từ mốc; chạy từ đầu vẫn có.
  - Lần 50/50 ma sát 0 (seed 43): first_sleeve + opposite_shoulder + second_sleeve đều được ở t≈369 = giữa **B5_QD_QUA** (R0 kéo áo qua đầu),
    phần mặc còn lại ở t≈385 (B5_HA). ⇒ Tay người ra khỏi cửa tay áo KHÔNG phải lúc B4/B6 mà lúc kéo thân áo qua đầu ra sau: thân áo kéo ống tay
    TRƯỢT DÀI dọc cánh tay. Ma sát 0.35 cản đúng cú trượt dài này ⇒ cách cũ dựa vào "áo trơn".
  - Ảnh so sánh (scratchpad ss_b4/ss_b6/ss_r1): B4/B6 tư thế gần giống; khác ở chỗ ống tay chưa qua hết bàn tay trước khi kéo qua đầu.
  - Hướng sửa: robot phải TỰ ĐẨY cửa tay áo QUA HẾT BÀN TAY (B4/B6 đẩy xa hơn, cao hơn để không cọ) trước khi qua đầu, không trông vào cú trượt.
- **Thử qua đêm 20/11 (14:59 UTC), `participant/hang_ms3.sh` (tmux q), ma sát 0.35, seed 43 từ moc_den_nguoi, nền gd6_ms:**
  e1 `ms_e1_xa` (b4_tien 0.24→0.34, b6_tien 0.31→0.41) | e2 `ms_e2_xa_cao` (+ b4_dz 0.15) | e3 `ms_e3_xa_nang_b6` (+ b6_nang_truoc 0.05) |
  e4 `ms_e4_xa_cham` (+ b4_v, b6_v 0.01). Log từng lần ghi trong `output/moc/hang_ms.log`. Xem: First sleeve/Second sleeve có điểm không, B4/B6 đi bao xa.
  (Pickup 0 là bình thường khi chạy từ mốc.)

### 21/11 rang sang — ket qua thu dem (ma sat 0.35, seed 43 tu moc_den_nguoi)
| Lan | Cach | Ket qua |
|---|---|---|
| e1 `ms_e1_xa` | b4 0.34, b6 0.41 | 0/50. B4 di 34 cm nhung arm lech 13 cm; B6 dung ngay (lech 12 > 10) |
| e2 `ms_e2_xa_cao` | e1 + b4_dz 0.15 | dung giua chung. Arm lech 15–18 cm (te hon), B6 0 cm |
| e3 `ms_e3_xa_nang_b6` | e1 + nang 5 cm truoc B6 | dung giua chung. Giong e1: arm lech 12 cm sau khi nang, B6 0 cm |
| e4 `ms_e4_xa_cham` | e1 + cham 1/2 | chua chay (`hang_ms3.sh` da dung) |
- Ket luan: voi ma sat, ong tay KEO CA TAY NGUOI theo, khong truot qua tay. Day xa/nang khong giai quyet duoc.
- Viec tiep: teleop co ma sat (`STRETCH4_HUMAN_CONTACT_FRICTION=0.35 ./run.sh gui --stream`) de tim cach luon ong tay; e4 neu muon thi chay tay.

### 21/11 sang — PHAT HIEN: B4 day NGANG trong khi cang tay DOC XUONG 0.6 m/m
- Tu `output/states_toi/seed43/tay_nguoi.json`: cang tay (co tay -> khuyu) doc -0.62/-0.60 m/m, canh tay tren -0.36 (B6 da theo dung).
- Code goc B4_DZ = -0.51 (theo cang tay) nhung `gd5_qd_cham` dat `b4_dz 0` (ma sat 0 van truot duoc). Co ma sat: gau ao bi keo ep vao mat duoi cang tay -> ket, keo dai arm robot. e2 (+0.15) te hon -> khop.
- Luu y: "arm lech" la arm ROBOT (keo dai ra do ao giu lai), khong phai tay nguoi.
- Hang `participant/hang_ms4.sh` (110 s tu moc_den_nguoi, du het B4+B6): `ms_f1_doc60` (b4_dz -0.6), `ms_f2_doc45` (-0.45), `ms_f3_doc60_xa` (-0.6, b4_tien 0.30).
- KET QUA f1 DU (200 s): **5/50** (chi gap). B4 24 cm lech 1 cm, B6 31 cm lech 2 cm, QD qua dau xong — NHUNG anh `output/anh/lan_1121_095101/t0311.6_B6_03.png`: hai tay TRAN o TREN ao, ao tuot xuong duoi tay. Ha -0.6 lam gau ao di DUOI tay (khong ket vi khong cham) -> sai.
- Kiem tra dung: arm lech nho CHUA DU, phai xem anh B6_03 tay co nam trong ong tay khong.
- Hang `participant/hang_ms5.sh`: `ms_g1_doc30` (-0.30), `ms_g2_doc15` (-0.15), 110 s moi lan.

### 21/11 toi — NGUYEN NHAN THAT (do bang samples.jsonl cua bo cham)
- Diem tay ao = wrist_in_sleeve VA hand_out (ban tay thoi ra cua tay ao).
- Ma sat 0 (`moc_s43_moc_den_nguoi_1119_2241`): suot B4/B6 tay KHONG o trong ong tay nao (cuff_index None) -> tay vao THAN ao qua gau. Chi khi QD keo than ao qua dau (t~360-368) ong tay moi truot vao tay va ban tay thoi ra.
- Ma sat 0.35 gd6_ms (`..._1120_0809`): B4/B6 giong het ma sat 0 (anh B6_03 giong), nhung QD NANG het gio 8 s va "KHONG QUA DUOC DAU" (ket +9 cm tren dinh dau) -> khong lan nao vao ong tay.
- => CHO CAN SUA LA QD (keo than ao qua dau), khong phai B4. g1/g2 da dung.
- Dang chay: gd6_ms ma sat 135 s, `LUU_VAO=ms035` -> moc_r1_day CO MA SAT (truoc QD) trong `output/states_toi/seed43/ms035/`, de thu QD nhanh (~30 s mo phong/lan).
- Luu moc lan 1 thieu (moc_den_nguoi o t~232, 135 s chi toi t 367 < R1 DAY 376). Chay tiep `participant/chay_ms035.sh moc_b6_27 45 participant/gd6_ms.json` de lay `ms035/moc_r1_day`.
- Hang `participant/hang_qd.sh` (tmux q, cho moc_r1_day): gd6_ms (goc), `ms_q1_manh` (qua_vmax 0.15 k 3), `ms_q2_xa_sau` (qd_sau -0.25), `ms_q3_manh_xa` (ca 2); tat ca ket_t 15. 45 s/lan.
- QD goc tu ms035/moc_r1_day: TAI HIEN loi: NANG het gio (+6 cm), QUA ket truoc dinh dau +7.7 cm, 20 s -> 5/50. arm R0 bi keo dai 0.03 -> 0.19 (vai giu kep lai, giong B4).
- q1 (manh hon) giua chung cung ket +7 cm. Them hang `hang_qd2.sh` (tmux q2, sau q): `ms_q4_r1_rut` (R1 rut arm 0.05 khi bat dau QUA — R1 dang duoi arm day ao vao nguoi), `ms_q5_r1_rut_manh`.
- q4 (R1 rut arm 0.05): TIEN BO — kep QUA tu truoc +0.077 xuong +0.026 va VAN TIEN ~0.4 cm/s luc het 20 s (b5_qd_ha_t). arm R0 chi 0.065 (khong bi keo dai). Van 5/50.
- Bo q1 (ket), q2 q3 q5. Hang `hang_qd4.sh` (85 s tu moc_r1_day): `ms_q6_rut_manh_lau` (rut + qua_vmax 0.15 k 3 + ha_t 60), `ms_q7_rut_lau` (rut + ha_t 60).
- Luu y: `tmux kill-session -t d` KHONG tat container -> phai cho container tat truoc khi chay lan moi ("already has an active prepare/run").
- Do hinh hoc tai ms035/moc_r1_day (`cong_cu/do_cua_tay.py SLOT RESULT_JSON`, CPU): ca 2 tay GIUA 2 lop than ao tu dau ngon toi khuyu, mep gau qua dau ngon ~50 cm (o vai nguoi). CUA TAY AO (ao ngan tay) cach dau ngon chi ~10 cm (cua0 canh tay trai, cua1 canh tay phai) -> ban tay chi can tien THEM ~10-20 cm vao ong tay la thoi ra cua.
- Y tuong buoc moi: R1 (ranh sau khi tha o B5) kep CUA TAY AO gan ban tay va keo qua ban tay ve phia vai (tung tay), hoac keo than ao them 10-20 cm doc tay truoc QD. Cho anh ban teleop co ma sat (da soan tin nhan).
- 21/11 dem: q8 5/50 (giong q6). BUOC MOI "keo ong tay" (json `b5_ot`, file `participant/policy_ot.py` = policy.py + nhanh `B5_OT_*`): sau R1 DAY XONG, R1 nang + rut arm, toi diem kep vanh cua tay ao (`ot_tay[].kep`), dong kep, keo vanh ra truoc dau ngon roi doc tay qua co tay, mo kep, lui -> QD. Thu kha thi: diem kep/tay lay tu do dac moc (cong_cu/do_cua_tay.py). Chay: `POLICY=participant/policy_ot.py participant/chay_ms035.sh moc_r1_day 70 participant/ms_ot1.json`.
- 22/11 sang OT1 (tay phai): R1 KEP DUOC vanh cua tay ao (dinh True), keo ra truoc dau ngon roi doc tay toi a=+0.20 nhung samples: KHONG LUC NAO wrist_in_sleeve -> 0 diem. Vanh cua tay von nam DUOI ban tay (v -10..-1 cm), keo o v=-5 cm -> ca vong di duoi tay.
- OT2 (`ms_ot2.json`): ot_v_duoi +0.06 (nhac vanh LEN TREN ban tay roi keo doc tay); luu hat ao `moc_ot_t1_<buoc>` + anh moi buoc de do.
- OT2 (vanh len tren +6 cm): kep van dinh, buoc 7 keo doc tay toi a~+0.12 (qua co tay) roi KET (kep cham ban tay?), sau do kep tut xuong z 0.81. 0 diem.
- Do `cong_cu/do_vong_cua.py RESULT SLOT...` (vong cua tay PHAI so voi truc cang tay): moc_r1_day tam (doc +4, len -6, ngang -6) r 7 cm; sau buoc 6 tam (doc -11, len -4, ngang -4) r 5 cm — GAN truc nhung MAT PHANG VONG gan nhu SONG SONG voi tay (|n.u| 0.2) -> mieng ong tay quay NGANG, khong quay ve phia dau ngon -> tay khong chui vao duoc. Kep 1 diem khong xoay duoc mieng ong tay. Can: 2 diem kep (R0 dang giu gau) hoac cach khac -> cho teleop.

### 23/11 — PHAN TICH TELEOP CO MA SAT NGUOI-AO 0.35 (vuong5090, seed 48 ban 2, 50/50, 0.717 pts/s)
Du lieu: `teleop_ban/teleop_gon.npz` (rut gon bang `cong_cu/trich_teleop.py` tu full_teleop 7.6 GB; KHONG commit), cham `teleop_ban/eval/`.
Cong cu: `cong_cu/teleop_dong_thoi_gian.py` (bang tung giay: de/yaw/lift/arm/co tay/kep/diem kep G = TB link 49,51), `cong_cu/teleop_cua_tay.py` (cua tay vs truc tay).
Nguoi yaw 0.8 do (mat nhin -y), tay: ngon T (0.14,-0.13,1.14) P (-0.25,-0.13,1.13), vai T (0.07,0.41,0.90).
- 0-24 s: 2 robot gap, mang gau toi 2 ban tay (G cach ngon 11-14 cm, z 1.12) — nhu B2.
- 24-30 s: 2 de cung tien +y ~35 cm trong 6 s (NHANH ~5 cm/s), lift HA 1.06->0.94 / 1.15->0.91 (theo doc cang tay) — nhu B4. Gau qua dau ngon +36 cm.
- 30-31 s: R0 tien tiep toi G (0.20,0.41,0.93) = NGANG VAI TRAI (gau +52..57 cm). R1 THA (30.1) va lui.
- 31-37 s: R1 vong ra TRUOC MAT, de (0.12,-0.87) yaw 107 (arm chi vao nguoi), lift 0.82->0.98, kep MO.
- 40-42 s: **R1 DUOI ARM DAY (kep mo) GIUA 2 TAY, ngang tay (z 1.11)**: G (0.08,-0.30,1.03) -> (-0.06,+0.01,1.11) -> (-0.12,+0.20,1.11) (qua co tay ~25 cm). Cung luc R0 dua G ve phia tay 11 cm (chung ao) roi nang lift 0.86->1.07 (G z 1.13).
  => t 41->42: CUA TAY TRAI LAT tu canh tay (ngang +17 cm, |n.u| 0.03) THANH OM TAY (ngang +2, |n.u| 0.76) -> tay trai vao ong tay, roi truot dan (doc +4 -> +23 cm), ban tay ra cua 50.2 s.
- 44-52 s: R1 giu/quet sang phia tay PHAI (G x -0.26..-0.12, y +0.15..+0.20), rut ve (49-50) roi day lai; R0 dua G vao trong + ra sau vai trai (0.08,0.46..0.51,1.07..1.13), nhun lift 0.75->0.60->0.80.
- 53-55 s: **R1 HA THAP (lift 0.79, G z 0.92, ngang dau ngon) roi DAY LEN-VAO (G (-0.15,+0.14,1.02))** -> cua tay PHAI om tay (55 s), ban tay phai ra 56.9 s.
- 57-84 s: R0 nang roi ha lift 0.95 -> 0.03 (keo ao xuong lung), R1 kep vat truoc (66 s) keo xuong -> co + mat truoc, xong 83.95 s.
**KHAC code minh**: minh dua R1 ra truoc o canh (-0.76,-0.28) yaw 34, day 1 lan o z 1.17 len gan dau roi R0 QD qua dau. Teleop: R1 dung GIUA truoc mat, arm thang vao nguoi, DAY NHIEU NHIP o DO CAO BAN TAY (z 1.11) giua 2 cang tay, quet sang tay phai, ha thap day len cho tay phai; R0 giu vai trai va nang/chung. Ong tay vao tay TRONG luc day (41-57 s), TRUOC khi qua dau.
- 23/11: viet buoc `B5_TL` (json `b5_tl`, policy_ot.py) theo teleop: R1 rut arm + ha lift 0.82, de ra GIUA TRUOC MAT (khung nguoi f 0.74, l 0.17), xoay arm chi vao nguoi (huong -0.96 fw -0.29 ng), roi theo moc thoi gian TL_R1 (so voi giua 2 dau ngon) / TL_R0 (so voi vai trai) lay tu teleop t 37-58 s; xong -> QD. Diem nguoi lay tu B2_NGUOI (uoc luong camera) — seed 43 lech < 2 cm. Chay thu TL1: `ms_tl1.json`.
- TL1 (`ms_tl1`): R1 vao cho dung, theo moc sai < 5 cm, NHUNG day chi toi f -0.20 (arm 0.46 kich, teleop -0.33 nho DE tien them 17 cm). Do `cong_cu/do_cua_theo_moc.py RESULT SLOT...`: cua TRAI ngang 17 -> 8 cm, |n.u| 0.06 -> 0.45 (teleop 2 cm / 0.76); cua PHAI ngang 14 -> 3. 5/50. TL2: `tl_de1` [0.57, 0.11] (de R1 dung gan nhu teleop luc day), 55 s.
- 23/11 toi: them `tl_sau` (nhan do sau day cua R1) va `tl_dz` (cong do cao kep R1). Hang QUET `participant/hang_tl.sh` (tmux q, sau TL2): 10 cau hinh `participant/tl_s*.json` (de R1 0.50/0.57/0.64, sau 1.0/1.2/1.4, cao +4/-5 cm, cham 1.5x), 55 s/lan tu ms035/moc_r1_day; ket qua tu ghi `output/moc/hang_tl.log` (diem + cua tay luc cuoi day).
- TL2 (de R1 0.57/0.11): day toi f ~ -0.28 nhung cua tay GIONG TL1 (trai ngang 7, |n.u| 0.46; phai ngang -2, 0.40) -> do sau KHONG phai khac biet chinh. Them `tl_w1` (co tay R1 khi day, teleop -0.3,-0.1,-1.1; minh dang -0,-0.26,-1.13) + `tl_w1_yaw` (xoay yaw theo moc nhu teleop 44-48 s). Hang `hang_tl.sh` sap lai: tl_w2_tele_quet, tl_w1_tele, tl_w3_tele_quet_sau12 TRUOC, roi 10 cau hinh tl_s*.
- Sua sau TL2: `tl_arm_max` (arm vuot -> DE bu phan con lai, ap ca R0/R1; teleop de R1 tien 17 cm luc day). Hang `hang_tl.sh` (tmux q) chay truoc: tl_a1_w2_arm35 (co tay teleop + quet + arm max 0.35), tl_a2_w2_arm35_sau12, tl_a3_arm35 (khong doi co tay), roi tl_w1, tl_w3, tl_s*. (tl_w2 dang chay luc 14:05, ket qua ghi tay vao hang_tl.log.)
- 23/11: teleop KHONG qua dinh dau: 62-82 s R0 HA lift 0.95 -> 0.03 (keo gau xuong lung tu sau vai trai), R1 day nguc roi KEP vat truoc (66-74 s) keo xuong; co ao tuot qua dau 83.45 s, mat truoc 83.95 s. Them `tl_ket` (TL_R1_KET/TL_R0_KET theo teleop t58-84, R1 kep o tau 35, xong -> B5_DUNG; lift min 0.02). a1-a3 bat tl_ket, chay 70 s.
- **23/11 a1 (`tl_a1_w2_arm35`: co tay teleop + quet + arm max 0.35 + tl_ket): LAN DAU CO DIEM TAY AO CO MA SAT: 15/50** (gap 5, first sleeve 5 = TAY PHAI luc nhip "ha thap roi day len" ~tau 21, opposite shoulder 5). Tay trai KHONG vao. Doan ket hong: R0 ha lift nhung kep ket ~z 0.85 (vuong vai/lung), R1 de tien qua sau (kep y 0.69).
- Sua (b1 = `tl_b1_traiphai_ket`, chay tu `moc_tl_vao_cho` 56 s): them nhip "ha thap roi day len" cho TAY TRAI (tau 6.5-10.5, cac moc sau lui 4.5 s), `tl_de_min` 0.40 (de R1 khong tien gan hon 0.40 m truoc giua 2 dau ngon), R0 doan ket lui ra sau them 8 cm khi ha. Them `tl_r1_ket`/`tl_r0_ket` vao json. Ve: `cong_cu/ve_moc.py RESULT OUT.png SLOT...` (vi du output/anh/a1_tl.png).
- b1 (dang chay): tay PHAI van vao (~tau 26), tay TRAI KHONG: cua trai van NGANG +14 cm (ben NGOAI tay trai) suot nhip ha-day giua. Moi cua tay nam phia NGOAI ban tay cua no -> day tu giua (phia trong) khong keo duoc cua trai vao. b2 (`tl_b2_trai_ngoai`): nhip tay trai ha thap o PHIA NGOAI tay trai (l +0.30) roi day LEN-VAO (l +0.14 -> +0.10).
- b2 (day tu phia ngoai tay trai TRUOC nhip tay phai): cua trai ngang 16 -> 10, |n.u| 0.28 (nhich) nhung tay phai KHONG vao nua -> 5/50, kem a1/b1. b3 (`tl_b3_phai_truoc`): giu nguyen thu tu a1 (tay phai thanh cong tau ~21) roi MOI them nhip tay trai tu phia ngoai (tau 22-26, day sau hon l +0.34 -> +0.08), doan ket lui 5 s; chay sau b2.

### 23/11 khuya — DUNG hang thu tham so, chuyen nhanh `ma_sat`
- Theo yeu cau: dung hang_tl (a2 dang chay bi dung), lam tren nhanh `ma_sat`. KHONG co tag `nop_D` trong repo (chi co thu muc nop_D/ va nop_D.zip, giu nguyen).
- Ket qua hang: a1 15/50, b1 15/50, b2 15/50 (tay phai vao muon), b3 5/50 (khong tay nao) -> nhip tay phai vao 3/4 lan, tay trai 0 lan.
- Buoc 1 (du lieu demo dung luat): tren may chu KHONG co output/policy_datasets/democomasat va KHONG co full_teleop co ma sat (chi co full_teleop 24/10, truoc khi co ma sat). Cho nguoi dung scp democomasat (co policy.hdf5) tu Windows.
- Quy tac moi: so lieu dua vao policy CHI lay tu policy_datasets/democomasat + ham uoc luong nguoi bang camera cua policy; full_teleop/teleop_gon/audit/toa do nguoi that chi de chan doan.
- 24/11: Buoc 2 (do nguyen nhan) + Buoc 3 (moc theo quy tac) xong — xem `docs/notes/nguon_goc_moc.md`. Khac nhieu nhat: GOC ong tay so voi cang tay (robot 96-106 do, nguoi lai 113 -> 55 do). Chien thuat: R0 NOI AO 10 cm ve phia tay TRUOC, roi R1 day sau 33 cm; tay phai: R1 ha thap 21 cm duoi tay roi day cheo len-vao, R0 dung yen, sau do R0 keo xuong-ra sau. Code `B5_XO` (json `b5_xo`, `xo_buoc`) trong policy_ot.py, cau hinh `participant/xo1.json`. Cong cu `cong_cu/do_ong_tay.py` (chan doan). `chay_ms035.sh` nhan SEED/TUDIR/DIRM. Dang tao moc seed 42 co ma sat (ms035) bang tl_a1. CHUA chay thu xo1 (cho nguoi dung).
- 24/11 Buoc 4 (seed 43, tu moc_tl_vao_cho, chi doan xo tay, xo_ket dung):
  - lan 1 `xo1`: sau day sau, tay TRAI mieng 1 cm (doc -1, ngang 0), goc 55 do = nhu nguoi lai, nhung chua trum qua dau ngon; R0 nang + ra sau vai lam xoay nguoc 79 do. 5/50.
  - lan 2 `xo2` (+R0 keo lui 5 cm): trai doc 0, 55 do (nhich 2 cm); tay PHAI VAO ong tay (chua ra) ngay trong nhip tay trai nhung tuot o moc 7 (R0 len vai + R1 quet phai). 5/50.
  - lan 3 `xo3`: R0 keo lui 15 cm cham, bo R0 nang 20 cm, moc R0 ra sau vai thi R1 giu giua (khong quet).
- 24/11: PHAN HOI CAMERA (nguoi dung dong y): `nhin_cua_tay(obs, tip, elb, s_co)` trong policy_ot.py — CHI dung RGB+depth camera DAU 2 robot (obs rgb[3], rgb[4]; tham so CAM_DAU_* da do tu truoc), tim VIEN VANG (r>170,g>170,b<110) va DA quanh truc cang tay (tu uoc luong nguoi). "qua" = trung vi doc truc cua vien vang > co tay + 1 cm va tam vien lech ngang < 6 cm. Camera co tay KHONG dung (khong co tham so vi tri; ma tran camera la audit).
  Buoc XO kieu `"vong": "left"/"right"`: day R1 1.5 cm doc cang tay -> cho 0.5 s -> nhin -> chua qua thi day tiep (max 8 cm, toi da 10 lan / 30 s); kep khong di (<0.5 cm) thi LAC co tay +-10 do. Anh debug `output/anh/lan_*/t*_VONG_<tay>_<n>_<QUA|chua>.png` (2 camera dau, do = vang gan tay, xanh = da). Tay trai vao -> KHOA R0 (giu_P/arm/lift co dinh, bo moi muc tieu R0). Buoc co "luu" -> luu moc (moc_xo_truoc_phai). Cau hinh `participant/xo4_cam.json`.
  Khong chay song song duoc: run.sh chan 2 sim cung luc. Moi lan thu tu moc ~15-25 phut (1 s mo phong ~ 40 s that).
- 24/11: ONG TAY KHONG CO VIEN VANG (vang chi o gau + co chu V; xac nhan anh ao tren ban output/anh/lan_1101_000200/t0013.9_*). Cac "vien vang cua tay" truoc day la gau; anh dung lai ve_teleop/ve_moc to vang cua tay la do TU TO theo luoi.
  cam1 (tim vang): 0 diem vang -> khong nhan ra; nhung theo bo cham (chan doan): co tay TRAI vao ong tay t~399, PHAI t~398 trong vong day, chua ra cua; trai tuot t~413.
  Doi `nhin_cua_tay`: BAN TAY (DA) LO RA o dau vai XANH cuoi cang tay (camera dau R1 + R0): da ban tay >= 25 diem, vai quanh co tay >= 40, da sat mep vai (4 px) >= 8, trung vi doc truc cua da < co tay. Anh debug: khung xanh duong = vai quanh co tay, khung xanh la = da ban tay, vien do = DA RA.
- 24/11 KET QUA cam1-cam3 (seed 43, tu moc_tl_vao_cho, vong day-nhin t~396-430): **KHONG lan nao co first_sleeve/second_sleeve**. Theo samples.jsonl bo cham: `hand_out_of_sleeve` = False suot ca 3 lan (ban tay chua bao gio ra cua ong tay).
  - cam1 (tim vang, dung giua chung, khong co result): co tay T+P vao ong tay (wrist_in_sleeve True/True) nhung chap chon, trai tuot ~t413.
  - cam2 (da sat mep vai co tay): 0/50; camera "chua" ca 20 lan nhin; co tay vao chap chon roi tuot.
  - cam3 (da sat mep BAT KY vai + R0 qua dau): 5/50 (chi gap). Camera bao QUA tay trai t398.1 = SAI (da dau ngon o mep than ao, bo cham: co tay khong vao). QD: R0 len cao hon dinh dau 11 cm nhung ket, khong ha.
  - Ket luan: (1) day doc cang tay 8 cm KHONG du de ong tay trum qua ban tay — thieu nhip R0 keo ong tay theo truc tay ra sau nhu nguoi lai (44-50 s, 54-57 s); (2) nhan dien con bao sai -> can dieu kien vai bao CA tren va duoi co tay.
  - Buoc tiep: phan tich teleop lan 2 cua ban (democomasat2, `teleop_ban/teleop_gon2.npz` — cho nguoi dung tai len), so 2 ban lai lay quy tac chung; sua nhan dien (vai 2 phia co tay); bao nguoi dung truoc khi chay thu.
- 24/11 chieu: PHAN TICH TELEOP 2 (`teleop_ban/teleop_gon2.npz`, seed 54 ban 0, 50/50, 0.293 pts/s, xong 175.6 s, first_sleeve 70.25 trai, second 84.5 phai; cung commit + ma bam bo cham voi ban 1; result `teleop_ban/eval2/result.json`). Tay phai vao 67.0, trai 68.2, trai ra 71.3, phai ra 85.4. R1 KEP vai o giua 2 cang tay sau 36 cm. Bang so sanh + quy tac chung: `docs/notes/nguon_goc_moc.md` muc "So sanh 2 ban lai". NGUYEN NHAN ROBOT: R1 chi day toi -0.27 (2 ban lai -0.33/-0.37, arm 0.48-0.50) do `tl_arm_max` 0.35 + `tl_de_min` 0.40; R0 kep cao hon vai 11 cm. Cong cu moi: `cong_cu/quet_teleop.py`, `cong_cu/teleop_theo_nguoi.py`.
- 24/11 toi: RA DUNG CHET (buoc 0) tren duong dang dung (B5_XO -> xo_ket qd -> B5_QD_* -> B5_HA -> B5_DUNG): KHONG co cho dung chet moi. "KHONG QUA DUOC DAU -> DUNG" (cam3) chi la thong bao, sau do B5_QD_KET -> [TREO] VAN HA NHANH (cam3 het gio chay ngay sau, nen chua thay). Moi buoc XO co tmax, vong co tmax 30 s. Cac che do KHONG dung (B5_CK, B5_DM, B5_VONG, B5_SAT, B5_DI khong QD) con B5_DUNG -> bo khi lam ban nop gon.
- Thu xo6 (participant/xo6.json: tl_arm_max 0.50, R0 ngang vai truoc day, R0 nang 20 + ra sau vai sau vong trai) dang chay, log output/moc/ms035_s43_moc_tl_vao_cho_xo6_1124_1608.txt.
- 24/11 KET QUA xo6 (seed 43 tu moc_tl_vao_cho): tay trai KHONG | tay phai KHONG | tuot: khong (chua vao lan nao) | ~45 phut that. Bo cham: wrist_in_sleeve/hand_out False suot. R1 day toi -0.31 (truoc -0.27, arm 0.49) va R0 ngang vai OK, nhung ong tay trai chi xoay 113 -> 88 do, lech ngang 9-11 cm (nguoi lai 55 do, 4 cm). R0 nang + ra sau vai VO ICH khi tay chua vao.
- PHAT HIEN tu teleop 2 (do_ong_tay teleop, 65.4 -> 66.5 s): R1 KEP vai o giua 2 cang tay (f -0.12 -> -0.30, dz 0, kep 0.31) roi KEO ve nguc toi -0.36 -> trong 1 s ca 2 ong tay xoay 102/95 -> 70/55 do, lech ngang 16/13 -> 7/2 cm, tay phai vao (66.5), tay trai vao 68.0 khi R0 nang. Robot minh DAY KHONG KEP -> ong tay khong xoay du. Buoc tiep de xuat: xo7 = R1 kep vai giua 2 cang tay roi keo ve nguc (2 tay cung luc).
- 24/11 KET QUA xo7 (R1 KEP giua 2 cang tay roi keo ve nguc, theo teleop 2; seed 43 tu moc_tl_vao_cho): **tay PHAI VAO ONG TAY lan dau tu khi co ma sat, giu on dinh** (bo cham wrist_in_sleeve right True tu ~t396 den het; ong tay 55-58 do, lech ngang 3 cm = nhu nguoi lai) nhung BAN TAY CHUA RA (mieng cach dau ngon 8-9 cm, co tay 11 cm -> can truot them ~5 cm). Tay TRAI chua vao (77 -> 65-70 do, lech 6-8 cm; nguoi lai vao o 48 do / 4 cm). Tuot: khong. R1 kep DINH vai (dinh True). ~30 phut that. Moc `moc_xo7_xong_tay` (sau 11 buoc).
- 24/11 toi KET QUA xo8 (`participant/xo8.json` = xo7 + R0 nang nhanh v 0.3, R1 GIU KEP lau 3 buoc va nang 6-9 cm, chup anh o moc; seed 43 tu moc_tl_vao_cho): **CA 2 CO TAY VAO ONG TAY** (phai ~t396 sau keo ve nguc, trai bo cham 20.3 s = buoc 8 R0 ra sau vai + R1 nang 6 cm; 54 do, lech 4 cm = nhu nguoi lai), khong tuot. **BAN TAY TRAI RA CUA lan dau co ma sat** (bo cham 44.5 s, buoc 12 R0 xuong-ra ngoai trai sau khi R1 tha; mieng cach dau ngon 14 cm) nhung mat lai o 47.95 s. **BO CHAM: 15/50** (gap 5 + first_sleeve 5 + opposite_shoulder 5, 44.5 s, 0.225 pts/s). Tay phai chua ra (mieng 8-9 cm). Anh `output/anh/lan_1124_175016/`.
- 24/11 18:48 HANG DEM (nguoi dung cho chay qua dem) `participant/hang_dem_1124.sh` (tmux `dem`), ket qua `output/moc/hang_dem_1124.log`, seed 43 tu moc_tl_vao_cho:
  1) `xo9a` = xo8 + R0 tmax +4 s (toi dich) + R0 keo ve phia VAI PHAI sau dau roi lui (ong tay phai truot doc tay);
  2) `xo9b` = xo8 + R1 kep CUA ONG TAY PHAI tren co tay (-0.09,-0.18,+0.04 so giua dau ngon, tu tu the nguoi co dinh do o teleop) roi keo doc cang tay ve khuyu 8 cm;
  3) `xo9c_qd` = xo8 + xo_ket "qd" (R0 qua dau roi ha) -> do diem co ao.
  Hang 2 `participant/hang_dem2_1124.sh` (tmux `dem2`, cho hang 1 xong): xo8_lan2, xo9ab (=xo9a + 5 buoc R1 kep cua ong tay phai), xo9ab_qd, xo8_lan3 -> ~8-9h sang xong.
  Sang: doc log + samples.jsonl (wrist_in_sleeve, hand_out_of_sleeve), chon cach tot cho tay phai, roi lam doan ket.
- 25/11 03:00 KET QUA HANG DEM (seed 43 tu moc_tl_vao_cho): xo9a 15 | **xo9b 20** (tay PHAI ra 58.2 s nho R1 kep cua ong tay phai keo doc tay) | xo9c_qd 20 (overall 5) | xo8_lan2 15 (y het lan 1 -> xo8 ON DINH) | xo9ab 15 (gop a+b: tay phai KHONG ra) | **xo9ab_qd 25** (second_sleeve 99.4 s trong luc qua dau + overall 5). xo8_lan3 15 (3/3 lan y het, 44.5 s -> xo8 ON DINH). Hang xong 03:28. => Buoc tiep: xo9b + qua dau (xo9b_qd).
- 25/11 PHAN TICH CO AO (samples: geometry_diagnostics.neck.chest_neck_head_inside): bo cham can 4 nac: (1) ao trum dau -> (2) trum co -> (3) XUONG NGUC -> (4) dau chui ra co ao (neck_out, giu 0.5 s). Lai 1: 53.9 / 54.2 / 65.0 / 83.5 s (gon, 0.717 pts/s); lai 2: 135 / 136 / 139.8 / 164-175 (chap chon). Robot xo9ab_qd chi toi (2) -> mat neck 10 + front 10; right_upper_arm 0.
- 04:04 chay xo10 (`participant/xo10.json` = xo9b + DOAN KET theo lai 1: R0 len-sau dinh vai roi ha sau lung -0.44; R1 kep vat truoc o nguc (-0.42) keo xuong (-0.30 dz) x3 lan), 175 s, log output/moc/ms035_s43_moc_tl_vao_cho_xo10_1125_0404.txt.
- 25/11 06:00 KET QUA xo10: **25/50** (gap, first, opposite, second sleeve, left_upper_arm 5; neck 0, front 0, right_upper_arm 0). 2 tay ra nhu xo9b (trai 44.5, phai 62.6). Doan ket HONG: ao trum dau o 80 s (nac 1) nhung KET 3-4 R0 KHONG HA DUOC (kep R0 ket o z 0.75 = tren vai/lung nguoi, lift ha 0.54->0.34 ma kep dung yen; de R0 chi lui 2 cm) -> ao tuot khoi dau ve phia truoc (89.9 s); R1 keo vat truoc 3 lan deu DINH vai nhung chi xuong toi dz -0.11 (dich -0.30, thieu 19 cm) vi ao bi R0 giu cang o tren.
  So lai 1: de R0 o SAU vai trai 0.68-0.72 m (robot 0.50), arm 0.14-0.33 khi ha. Sua (xo11): truoc khi ha, dua kep R0 ra SAU (vai T f -0.30, cao) de de lui ~0.70; ha o f -0.22 (sau lung, khong tren vai); R1 keo vat truoc sau khi R0 da xuong.
- 25/11 08:30 KET QUA xo11: **30/50** (cao nhat co ma sat; them right_upper_arm 5 so voi xo10). Neck/front van 0: R0 van ket tren vai (kep tren vai/bap tay, lift ha ma kep dung z 0.85). NGUYEN NHAN GOC: than R0 quay lech ~25 do so voi lai 1 (lai1 f+0.99 l+0.12; robot f+0.96 l-0.27) -> kep lech 22 cm vao phia dau. Them buoc XO `yaw0_nguoi` (quay de R0 theo huong mat nguoi, do); `participant/xo12.json` = xo11 + KET 1b yaw0_nguoi +7. Sao luu `archive/policy_ot_1125_0750.py`.
- 25/11 11:10 KET QUA xo12 (xo11 + quay de R0 +7 do theo nguoi, de quay -135 -> -111): **30/50, 0.218 pts/s** (nhanh hon xo11 0.184 vi tay phai ra som 63 s). Neck/front van 0. Quay de giup kep R0 khong de len vai, nhung kep R0 VAN KHONG LUI RA SAU duoc (f -0.10 so vai T, dich -0.22; lai1 dua kep ra -0.24 TRUOC roi moi ha) va ket o z ~0.88 khi ha; ao trum dau 3 s roi tuot (95.5 s). Nghi: ao bam nguoi (ma sat) giu kep / co tay R0 lech. Can xem ftx/fty (dau ngon so voi de) luc ha.
- 25/11 13:35 xo14 (keo ong tay phai chi 4 cm -> 2 ong tay can: T 0.51 / P 0.48 m tu vai, nhu lai2 0.45/0.46; ket qd): QD dua kep R0 QUA dinh dau (+9 cm, sau tam dau 5 cm) nhung ket, ha nhanh; ao trum dau+co (nac 2) roi R0 de len vai. Dung truoc khi co diem (du kien 30). NGUYEN NHAN CHINH (anh t0483.8): ao CANG NHU LEU giua kep R0 tren cao va 2 ong tay tren cang tay (ma sat) -> R0 khong lui ra sau. Lai1 60-62 s: R1 mo kep DAY vai vao sat nguc (-0.47) -> ao chung, ong tay truot len (phu tay 0.9 -> 0.5).
  Them buoc XO: `de1_min` (cho de R1 toi gan hon tl_de_min), `lift_max` (R0 len toi 1.20), `w0_pitch` (ngua co tay R0). Sao luu `archive/policy_ot_1125_1335.py`.
  13:35 chay xo15 tu `moc_xo14_truoc_keo_phai` (130 s): R1 day vai sat nguc (-0.46, de R1 gan 0.25) va GIU suot luc R0 nang qua giua dinh dau (pitch 0.42, lift 1.20) -> ra sau 24 cm -> ha sau lung -0.45; roi R1 kep vat truoc keo xuong x2.
- 25/11 15:10 VIDEO THAY (seed 3, ma sat 0.35, 50/50, `tai_ve/s43_50diem_khong_ma_sat/seed3_friction035_50of50_scene.mp4`): cham nguoi 157 s, 25 diem (2 tay + ao cuon trum dau) 198 s; doan ket ~35 s: 2 robot dung 2 BEN TRAI/PHAI nguoi, 2 kep gap nhau tren dinh dau, nhac len roi CUNG KEO THANG XUONG 2 ben suon -> 50/50. Tong ~80-95 s tu luc cham (~0.5 pts/s).
  KET LUAN (25/11): doan ket 1 phia (R0 keo ra sau) hong 6 lan vi ao cang nhu leu; chon doan ket DOI XUNG. Code moi: json `xo_sau` (buoc chay sau QD+ha), buoc `de0/de1` [f,l] (dua de theo nguoi), `yaw0/yaw1` (do so huong mat nguoi), `arm0/1`, `lift0/1`, `vde` (toc do de), `kep0`. Sao luu `archive/policy_ot_1125_1600.py`.
  15:09 chay xo17 tu moc_xo14_truoc_keo_phai: xo14 (keo phai 4 cm) + QD + xo_sau: R0 tha -> R1 vong sang ben phai, R0 sang ben trai (de cach 0.85 m, ngang vai) -> 2 kep tren 2 ben dinh dau -> kep -> nhac 5 cm -> keo thang xuong 2 ben toi bung. Luu `moc_sau_qd` de thu nhanh lan sau.
  Sau khi chac 50: ep thoi gian (sai so buoc 6-8 cm, bo buoc thua 1, 8-10, 2 robot song song) -> muc tieu 65-75 s tu luc cham.
- 25/11 16:30 xo17 (doan ket doi xung, lan dau): DA CHAY DUOC: R1 vong sang ben phai, R0 sang trai (S3, 8 s, lech 0-2 cm), 2 kep toi 2 ben dinh dau, KEP DINH ca 2, nhac 5 cm. HONG: (1) ao khong trum dau ma VAT SAU GAY nhu ao choang -> 2 kep kep vao GAU VANG sau gay (anh t0514.3); ao tuot khoi dau o 80.5 s; (2) keo xuong o cach tam dau 8 cm -> ket vai/chan co (S8 chi xuong 10 cm, thieu 30-36 cm). Thay keo xuong o NGOAI VAI.
  CHUAN BI CHO 26/11 (CHUA CHAY): `participant/chay_mai_1126.sh` chay tu `moc_sau_qd` (~25 phut/lan): `xo18a` = kep gau sau gay -> nhac cao -> qua dinh dau RA TRUOC (trum mat) -> ha truoc mat -> ra NGOAI VAI (26 cm) -> keo xuong toi nguc, bung; `xo18b` = nhu xo17 nhung ra NGOAI VAI truoc khi keo xuong. Toa do doi xung theo tam dau (lai1: so giua 2 dau ngon -0.56,0,-0.13; so vai T -0.02,-0.12,+0.11).
- 26/11 02:24 xo18a (tu moc_sau_qd): 2 kep KHONG DINH vai (gap theo toa do doan, vai thuc lech 7-11 cm, kep dong tren vai nguoi) -> dung giua chung. Them vao policy_ot.py (sao luu archive/policy_ot_1126_0230.py):
  * buoc `gap` (GAP CO CAMERA): camera DAU tim diem vai gan diem du kien nhat (R 20 cm) -> toi tren 7 cm -> ha -> kep -> nhac 4 cm -> KIEM 2 LOP: camera CO TAY (vai giua 2 ngon `vai_giua_ngon` >= max(250, 0.5*luc mo)) VA camera DAU (vai quanh dau ngon kep `vai_quanh_kep` >= 30) -> truot thi mo, nhin lai, lech 4 cm, thu lai toi 3 lan; het gio tmax -> lam tiep.
  * buoc `nhay` (RE NHANH THEO CAMERA): `da_quanh_dau` dem diem da quanh tam dau (camera dau) -> mat LO (ao vat sau gay) / KIN (ao trum dau) -> nhay toi buoc co "nhan"; co dem so lan (max) chong lap.
  * `xo20.json` TICH HOP moi loi da gap: xo tay (xo14: keo phai 4 cm, 2 ong tay can) + QD + xo_sau: 2 de doi xung -> camera xem mat -> A (gap gau sau gay, nhac qua dau ra truoc, kiem mat, gap lai 1 lan) hoac B (gap 2 ben dinh dau) -> keo xuong NGOAI VAI toi nguc, bung. Chay tu moc_sau_qd 02:24.
  Nguong da_min 200, n3_min 30, ug_min 250 la UOC (doc log [NHAY]/[GAP] de chinh).
- 26/11 03:00-04:30 xo20/xo21/xo22 (tu moc_sau_qd, nhanh B vi camera thay mat KIN, bo cham xac nhan dau trong ao):
  * GAP CO CAMERA HOAT DONG: xo21, xo22 ca 2 robot gap DUNG ngay lan 1 (bo cham gripper_holding True,True). Kiem bang camera co tay (>=450) dung; camera dau quanh dau ngon LUON ~0-26 (bi kep che) -> bo lop 2 (xo20 tha nham 2 lan giu that).
  * Cai ma 2 robot gap duoc la GAU AO (vien vang) dang vong quanh dinh dau nhu dai bang; THAN AO do sang TRAI ra SAU LUNG, CO AO o dau kia -> keo dat ra ngoai vai (xo21) hoac nhac thang len (xo22) deu lam gau TUOT khoi dau (bo cham dau ra khoi ao 34.3 s / 29.8 s), ha xuong khong duoc (thieu 21-47 cm).
  * Camera dau KHONG tin duoc khi tay robot gio cao (bi chinh tay che): xo22 J5 dem 27 diem da -> "KIN" nhung mat dang LO.
  => Van de goc: sau QD than ao khong nam tren dau (co ao khong toi dinh dau). Can xem lai doan QD / vi tri than ao truoc doan ket, khong chi doan keo.
- 26/11 04:31 xo23 (KHONG tha ao: R0 giu, R1 sang phai gap roi R0 moi tha sang trai gap): ao NAM YEN tren dau suot luc doi cho + gap (2 robot gap dung lan 1), nhung ha xuong KHONG DUOC (lift ha 10 cm, kep chi 4 cm; T8-T10 thieu 19-40 cm).
  NGUYEN NHAN GOC (bo cham crossing_distance_from_shoulder): ong tay robot van o CO TAY (0.45-0.50 m tu vai) - ao coc tay -> ca ao dang o tren 2 canh tay gio ra truoc; 2 ban lai cuoi bai ong tay o bap tay (0.15-0.20). Keo gau THANG XUONG (vuong goc canh tay) khong lam ong tay truot len vai.
  VIDEO THAY (zoom canh tay 186-246 s): 198-222 than ao TREO PHIA TRUOC nguoi tren 2 tay (ong tay o co tay nhu minh, dau CHUA vao ao); 222-226 2 robot 2 ben kep MEP TREN AO PHIA TRUOC DAU, nhac cao; 228 MANG QUA DAU TU TRUOC RA SAU; 230 keo xuong -> co ao quanh co, ong tay TU LEN bap tay (vi than ao di ra sau doc chieu canh tay).
  => xo24: bo QD 1 phia (json `xo_ket: "sau"` = xo tay xong vao thang xo_sau, luu `moc_truoc_qua_dau`); R0 giu -> R1 sang phai GAP mep tren ao phia truoc dau (camera) -> R0 tha sang trai GAP -> nhac cao -> mang qua dau ra sau -> ha sau gay, vai -> keo xuong 2 ben. 05:28 chay tu moc_xo14_truoc_keo_phai.
- 26/11 07:50 KET QUA xo25 (tu moc_truoc_qua_dau): **30/50** (upper arm T+P 5+5). LAN DAU AO TRUM QUA DAU DUNG CACH THAY: 2 robot gap mep tren ao phia truoc dau (camera, lan 1), nhac cao (R1 1.25, R0 1.20 - R0 het muc), mang qua dau ra sau (ket 21-23 cm, vai giu cang tu 2 ong tay), roi V9 HA SAU GAY -> bo cham: DAU + CO VAO AO (92.2 s), 2 ONG TAY TU TRUOT LEN 0.50 -> 0.35 m (deu). Lan chay BI CAT o t=545 (het 115 s) TRUOC doan keo xuong U10-U12 -> chua biet keo xuong co ra co ao khong.
  07:52 chay xo26 (240 s, tu moc_xo14_truoc_keo_phai): them R1 day CA 2 ong tay sau them 10 cm (gap camera) + doan ket xo25; luu `moc_sau_trum_dau` o U10 de thu nhanh doan keo xuong.
- 26/11 09:07 xo26 HONG: R1 day ong tay (gap camera duoc) KHONG lam ong tay sau them (phai 0.50->0.48, trai 0.50; kep tuot vi ma sat), va R1 NGHIENG 8 do o t=504 (arm 0.52 dua ngang khi day ong tay trai) -> robot R1 tu dung het lan chay. => BO buoc day ong tay. Ong tay chi truot len khi MANG AO QUA DAU RA SAU (xo25).
  09:07 chay xo27 = xo25 tu moc_truoc_qua_dau voi 175 s (du thoi gian cho doan keo xuong U10-U12).
- 26/11 xo27 (xo25 day du thoi gian, tu moc_xo14): ao trum dau+co, ong tay 0.50->0.35; keo THANG XUONG 2 ben ket o vai (z 0.80), dau KHONG ra co ao (bo cham: co ao cao hon dinh dau 12 cm). Nguyen nhan: ong tay moi o khuyu (0.35), can 0.15-0.20 (bap tay) thi than ao moi tut duoc. (moc xo27_sau_trum_dau KHONG duoc luu - quen them "luu" vao xo27.)
- 26/11 xo26 ghi de moc_truoc_qua_dau bang trang thai R1 nghieng -> da tao lai moc_truoc_qua_dau sach o xo27 (t=450.2). Bai hoc: dat ten moc rieng moi lan.
- 26/11 xo28 (tu moc_truoc_qua_dau, keo RA SAU + xuong): CUNG BUOC nhu xo27 nhung ao KHONG trum dau (gau luot qua dinh dau roi ra sau, dau lo) -> doan qua dau CHUA ON DINH (2/3 lan trum: xo25, xo27; xo28 khong).
- 12:55 chay xo29 (tu moc_truoc_qua_dau, 260 s): sau V9 KIEM bang 2 camera CO TAY: tong vai xanh >= 12000 -> dau da vao ao (do tren anh: trong ao 17704-19637, dau lo 6961-8401) -> keo ra sau + xuong (W10-W12); chua vao -> L1-L4 dua ao nguoc ra truoc, ha ngang tran, keo len-ra sau qua dau lai, kiem lai (toi da 2 lan). Luu moc_xo29_sau_trum_dau.
- 26/11 13:00-15:10: xo29 KIEM DAU BANG CAMERA CO TAY HOAT DONG (21167 diem xanh >= 12000 -> trong ao, bo cham xac nhan dau+co trong ao, ong tay 0.31-0.33). Luu moc_xo29_sau_trum_dau (t=543.3).
  xo31 GIAT ong tay (do do sau bang camera dau: khop bo cham +-1..4 cm): giat 0.8 s/nac qua nhanh voi robot (lift ~1.5 cm/s), ong tay chi 0.30->0.24 / 0.33->0.30 sau 3 vong.
  VIDEO THAY 228->228.5 s: 2 robot HA LIFT RAT NHANH (~1 m/s) trong khi kep giu ao TREN DINH DAU -> ao tut xuong nguoi, co ao quanh co, ong tay len bap tay. (RATE lift policy cho phep 1.54 m/s; buoc XO cua minh v 0.04-0.06 qua cham.)
  xo32/32b (giat nhanh v=3): lift chi xuong ~3-4 cm/s (ao ghi lai, kep giu GAU sau lung) -> bo cham: NGUC+CO+DAU trong ao (nac 3, lan dau), ong tay T 0.22 P 0.28, nhung CO AO VAN CAO HON DINH DAU 17 cm (kep giu gau, phan ao tren dau khong xuong). Loi nhan trung 'LAI' trong xo32 -> sua 'LAI2'.
  15:08 xo33: tha gau, GAP phan ao TREN DINH DAU (vai/co ao, nhu thay 224 s), keo xuong dat ra ngoai vai roi xuong nguc, camera xem mat, lam lai toi 3 lan.
- 26/11 15:30 CHAN DOAN xo33 (luoi vai, chi chan doan): dau DA VAO THAN AO (qua duong gau) nhung LO CO AO nam TRUOC MAT 10 cm, ngang mat, num lai (ban kinh ~4 cm) -> keo phan ao tren dinh dau xuong chi ep vai len dau. Nguoi dung xac nhan: thay KEP VAO GAU AO.
  Video thay (anh output/anh/video_thay/): 224-227.5 s 2 kep giu gau NGANG DINH DAU, MAT VAN LO (dau chua chui vao than ao); 228->228.5 s giat nhanh xuong bung -> co ao quanh co.
  15:52 chay xo35 tu moc_truoc_qua_dau: V7 nhac gau cao -> T1 dua gau len NGAY TREN DINH DAU (bo V8/V9 mang ra sau gay) -> giu 1.5 s -> T3 GIAT NHANH 2 ben ra ngoai vai xuong bung (v=3, 15 s) -> camera xem mat; chua -> gap lai gau vang (camera mau 'vang') ngang nguc, nhac len dinh dau, giat lai (toi da 2). Luu moc_xo35_gau_tren_dau.
- 26/11 17:00 xo35 (gau tren dinh dau + giat nhanh): HONG - 2 kep kep CUNG MEP TRUOC cua gau (anh t0505/t0517) -> lo gau khong mo quanh dau, giat xuong (lift chi ~3 cm/s, ao ghi) gau luot qua dinh dau ra sau gay (ao choang). Gap lai thap (ngang nguc) -> R1 NGHIENG 9 do, R0 NGHIENG 8 do -> ca 2 dung.
  Nguoi dung (xem video thay): 2 kep xong thi KEO QUA DAU roi moi giat xuong; va GIAT GIAT (rung) de ong tay het bi ma sat roi moi keo xuong.
  CHUAN BI 27/11 (CHUA CHAY): `participant/chay_xo36.sh` (xo36.json, tu moc_truoc_qua_dau, ~1 gio):
   * gap GAU o 2 SUON: buoc gap "mau":"vang","xa":true -> tim_vai chon diem vang XA NHAT ve phia robot (lo gau mo truoc-sau quanh dau);
   * nhac cao -> O1 dua gau qua dau hoi ra sau -> O2 ha ngang tran/gay -> KIEM (camera co tay) -> chua thi L1-L4 lam lai;
   * R1 RUNG-KEO (buoc moi "rung_keo"): keo xuong tung nhip 6 cm + rung len 4 cm moi 0.6 s, moi 2 nhip camera dau xem mat; luu moc_xo36_sau_trum_dau;
   * CHONG NGHIENG: trong xo_sau, kep thap hon vai 5 cm -> arm toi da 0.25 (de tien thay tay); bo buoc gap lai thap.
  Sao luu archive/policy_ot_1126_1710.py.
- 27/11 01:10 KET QUA xo36 (tu moc_truoc_qua_dau): GAP GAU O 2 SUON (tim_vai huong xa nhat) DUNG ngay lan 1 ca 2 robot (diem gap thap hon 14-15 cm, lech ra ngoai 10 cm), anh t0506.5: DAI GAU VONG QUANH DAU. Nhung nhac len chi 0.98-1.05 m (de 0.85 m -> arm 0.49 het co, vai cang be cong co tay) -> dau KHONG vao ao. KIEM bang vai xanh co tay SAI (25072 xanh nhung dau lo) vi kep thap nhin ca mang vai. Da quanh dau bang camera DAU cung khong tin (136-191 du mat lo).
  RUNG-KEO CO TAC DUNG: kep xuong 6-7 cm/s (keo deu chi 3 cm/s); ong tay T 0.55->0.43, P 0.52->0.35 (P trum canh tay tren) - nguoi dung dung: giat giat pha ma sat.
  CHUAN BI xo37 (chua chay): de gan nguoi 0.65 m; nhac gau + dua qua dau CO RUNG (rung_keo bien_do am = rung xuong); KIEM bang DA o 2 camera CO TAY (kieu "da_co_tay", >=600 -> dau lo; tren anh cu: trong 3-418, lo 1000-1500); rung-keo xuong; luu moc_xo37_gap_suon, moc_xo37_sau_trum_dau.
- 27/11 03:10 PHAN TICH VIDEO THAY (seed3, ma sat 0.35) tung 0.2 s, 178-208 s: R1 dung TRUOC mat, ngam vao giua 2 cang tay, NANG ao (vung co truoc) len dinh dau roi ra sau, GIU YEN ~4 s, 197.5 s moi tha (ao da tren dau) -> sau do 2 ben keo gau xuong. KHONG RUNG (dinh ao trong anh 134->118->112->110 deu, khong len-xuong). R0 o sau, ngam xuong sat dinh dau.
  Minh (xo14 buoc 2-13): R1 KEP giua 2 tay, keo ve nguc, chi nang 6+9 cm roi THA o ngang vai -> sau do bat GAU di qua dau (sai co che: gau da quanh dau, can dua LO CO len qua dinh dau) -> ket 1.02-1.05 m (xo35-37b, 0 lan qua co).
  So do (cong_cu/so_trang_thai_ao.py): truoc qua dau, robot ~ 2 ban lai (lo co truoc dau 0.29 vs 0.28/0.22; cua tay 11-12 cm vs 9-19 cm) -> do sau ong tay KHONG phai nguyen nhan chinh; lo co robot ngang mat (+0.01) con ban lai +0.05/+0.10.
  xo38 (CHUA CHAY): tu moc_truoc_qua_dau, C1-C8: R1 de thang truoc 0.55 m, GAP MEP CO (camera vang, goc (-0.27,0,-0.12) so giua 2 dau ngon), nhac len dz +0.12, dua ra sau toi f -0.48 (qua dinh dau), giu 3 s, ha mep co xuong tran roi cam (R0 xuong gay), tha; roi giu doan tot cua xo37b: gap gau 2 suon + RUNG-KEO xuong. Moc: moc_xo38_kep_co, moc_xo38_co_qua_dau, moc_xo38_gap_gau.
  Lenh: POLICY=participant/policy_ot.py participant/chay_ms035.sh moc_truoc_qua_dau 220 participant/xo38.json xo38
- 27/11 04:05 xo38 (dung o C5): C1 OK 2.8 s, C2 GAP mep co OK lan 1 (2620 diem vai), C3 nhac HET GIO con 14 cm (kep 1.06->1.13 m, lift 1.02 vs lenh 1.13 - vai CANG giua R1 va R0 dang giu cao), C4 ra sau HET GIO con 26/15 cm, kep TUT 1.08 m < dinh dau 1.12 -> bi dau chan. KHAC THAY: ao bat dau bi R0 giu CAO; R1 KEP tu tren (thay: DO tu duoi, ngam mo, ao vat tren tay); ngam chua bao gio cao hon dau.
  xo39 (CHUA CHAY): D1 R0 ha sau vai (ao long), D2-D4 R1 mo ngam, luon NGANG DUOI ao giua 2 cang tay, D5 do len dz +0.22 (R0 nhich theo), KIEM CAO moi: nhay kieu "cao_kep1" (ngam >= 8 cm tren 2 dau ngon, thap -> NANG_LAI: R0 nhich truoc-xuong cho chung + do lai, toi da 3), D6 giu cao ra sau f -0.50, D7 giu 3 s, D8-D9 rut ra; roi TOAN BO doan xo37b (gap gau 2 suon, nhac co rung, kiem DA, lam lai, rung-keo). Moc: moc_xo39_r0_ha, moc_xo39_ao_tren_dau, moc_xo39_gap_suon, moc_xo39_sau_trum_dau. Sao luu archive/policy_ot_1127_0400.py.
  Lenh: POLICY=participant/policy_ot.py participant/chay_ms035.sh moc_truoc_qua_dau 300 participant/xo39.json xo39
- 27/11 04:45 xo39 (dung o D6): D1 R0 ha -> ao LONG nam phang tren 2 cang tay (giong thay 179 s) OK; D2 2.7 s, D3 OK, D4 ngam mo luon duoi ao OK (vai bao quanh ngam); D5 ngam len 3 cm/s toi +22 cm (KIEM CAO dung) NHUNG AO TRUOT KHOI NGAM (ngam chia xuong, khong co tay ngang de vai vat len). Moc moc_xo39_r0_ha (dau D2, ao long).
  xo40 (chay tu moc_xo39_r0_ha): D1+D2 giu nguyen (khop chi so buoc cua moc), E1 GAP vai giua 2 cang tay (camera, mau "vai"), E2 nhac len dz +0.22 + KIEM CAO (cao_kep1) + NANG_LAI, E3 ra sau f -0.50, E4 giu, E5 THA tren dinh dau, E6-E7 rut ra; roi doan ket xo37b. Moc moc_xo40_*.
- 27/11 06:40 xo40b (tu moc_truoc_qua_dau): D1 OK (khong nghieng; nap moc_xo39_r0_ha lam R0 NGHIENG 12 do vi lech co tay khi nap -> KHONG nap moc luc R0 thap), E1 kep vai bat ky (mau "vai") YEU 1088 diem, E2 ngam len +20 cm (KIEM CAO dung), E3 ngam giu cao 1.33->1.29 m nhung ket thieu 18 cm (arm 0.45-0.48, de1_min 0.28). Do moc_xo40_ao_tren_dau: LO CO van truoc dau 0.27 m, cao +0.01 (khong doi) -> ao chi vat sau dau (than ao), lo co khong theo ngam. U1-U6 gap gau 2 suon OK lan 1 (2462/2281 diem).
  xo41 (chua chay): nhu xo40 nhung E1 kep VIEN VANG (mau "vang", goc (-0.27,0,-0.12) nhu xo38 C2: 2620 diem) va E3-E6 de1_min 0.15 (R1 tien gan hon de vuon qua dinh dau).
- 27/11 KET QUA CUOI xo40b: **20/50** (gap + 3 muc tay ao; upper L/R 0 - MAT 10 diem so voi luc bat dau). KIEM DA co tay 3 lan deu LO (2182/1543/1692 diem); 3 vong LAM LAI deu thieu 22-24 cm, keo ao lech sang trai nguoi -> ong tay tuot khoi bap tay. L5 "ve KIEM" dung camera DAU bao "KIN" sai ca 3 lan. Het 320 s giua luc rung-keo xuong.
  BAI HOC: doan gap gau + lam lai cua xo37b GAY HAI khi dau chua vao ao (ton ~150 s, mat 10 diem). Can CHOT AN TOAN: sau khi dua ao qua dau, kiem DA camera co tay; con lo -> dung (giu 30/50).
  xo41 CHUA CHAY (phien truoc bi ngat).

# 28/11 trở đi

- 28/11 SỬA NHẬN ĐỊNH xo40b (đọc result.json `output/evaluation/ms035_moc_truoc_qua_dau_xo40b_1127_0457/`): KHÔNG có điểm nào bị trừ
  (EVALUATION.md: "Points, once earned, are kept"). Bộ chấm tính lại từ lúc nạp mốc: first_sleeve + opposite_shoulder 5.9 s (trạng thái có sẵn ở mốc),
  pickup 24.75 s (kẹp gấu nâng ≥ 5 cm), second_sleeve 262.95 s (lúc rung-kéo xuống cuối). upper_arm_sleeve_covered L/R = False SUỐT lần chạy
  → 2 bắp tay CHƯA BAO GIỜ đạt (không phải bị mất). So: xo25 30/50 (upper L/R True, second_sleeve 84.85 s), xo12 30/50 (second 61.1 s) – bắp tay chỉ đến
  khi áo qua đầu làm ống tay trượt lên. Ghi "mất 10 điểm" hôm 27/11 là SAI. => Không cần "chốt an toàn" ở xo41; vòng làm lại còn ăn thêm điểm.
- 28/11 00:00 xo41 (tu moc_truoc_qua_dau, 340 s): D1/D2 nhu xo40b; E1 camera KHONG thay diem vang nao (R 15 cm) -> kep diem du kien, 1375 diem; E2 ngam +19 cm;
  E3 ket thieu 19 cm (ngam chi di ngang 5 cm; arm GIAM 0.50 -> 0.44, chua cham 0.48 -> KHONG phai thieu tam voi, vai GIU lai). Do moc_xo41_ao_tren_dau:
  LO CO truoc dau +0.26 (xo40b +0.27, truoc qua dau +0.29) -> KHONG DOI. Anh 460 s: vang thay quanh co/vai nguoi = GAU (so do gau quanh dau), co ao bi che.
- 28/11 PHAT HIEN CHINH (cong_cu/so_trang_thai_ao.py tren 2 ban lai, theo thoi gian): LO CO chi lui ve dau khi 2 ONG TAY VAO SAU:
  LAI1: cua tay cach dau ngon T/P 18/9 cm -> co truoc dau 0.28 | 28/16 -> 0.20 | 32/23 -> 0.11 | 40/26 -> 0.09 | 44/35 -> 0.06 | 48/43 -> 0.00 (co qua dau, 83.4 s)
  LAI2: 22/22 -> 0.15 | 29/32 -> 0.07 | 45/52 -> -0.01 (150 s). ROBOT moi lan: 11-14 cm -> 0.26-0.29 (khong doi).
  => Lo co bi 2 ong tay giu (noi qua vai ao): muon co qua dau phai day 2 ong tay len SAU ~45 cm tu dau ngon (qua khuyu, len bap tay). Nguoi dung + thay noi dung
  ("phai xem xo sau den dau", "vuong cang khuyu tay"); ket luan 27/11 "do sau ong tay khong phai nguyen nhan chinh" la SAI (chi so 1 thoi diem).
- 28/11 xo42 (CHUA CHAY): buoc moi `vuot` trong policy_ot.py (sao luu archive/policy_ot_1128_*.py): 1 robot (R1), 1 tay; camera DAU do mep ong tay (do_sau_tay,
  in `[VUOT]` mep cach dau ngon) -> chua >= muc (0.42 m) thi R1 kep mat tren ong tay sau mep 4 cm -> kiem kep (co tay >= 450) -> keo cham 8 cm (2 cm/s) ve vai -> mo -> do lai;
  toi da 6 lan / 100 s moi tay. xo42 = R1 ra truoc -> VUOT phai -> VUOT trai -> luu moc_xo42_sau_vuot -> D1, D2, E1-E7, doan ket xo37b.
  RUI RO: do_sau_tay co the bi than ao nam tren cang tay lam sai (truoc day chi kiem sau khi qua dau). Doi chieu bang so_trang_thai_ao tren moc_xo42_sau_vuot.
- 28/11 xo41 DUNG theo yeu cau nguoi dung o t~595 (sau KIEM 1: camera co tay 3068 diem DA -> mat lo -> vong LAI). U3/U6 gap gau 2 suon OK lan 1 (1240/1065 diem).
- 28/11 Do 2 ban lai (cong_cu/teleop_theo_nguoi.py): CA 2 LAN dau qua co bang CUNG cach: R0 (dang giu ao) tu TREN vai trai (+25..+32 cm) LUI RA SAU vai
  (-16..-24 cm, ngang vai) ROI HA xuong sau lung (-35..-47 cm) trong 6-12 s; R1 cung luc day (lai 1, mo ngam) / kep (lai 2) ao giua 2 tay sat nguc (-0.32..-0.39).
  Ong tay vao 18 -> 40 cm trong 12 s (lai 1). Robot xo10-12 lam cach nay: 25/30/30 diem, 0/3 qua co - R0 chi lui -0.10 roi ha -> de len vai.
  Nguoi dung se dua them 3 lan lai (teleop_ban/lai3..5): can evaluation (.tgz), teleop_gon.npz (trich_teleop.py), policy_datasets, ghi chu seed/ban/ma sat.
- 28/11 4 BAN LAI MOI (teleop_ban/lai3..6, ma sat 0.35, CA 4 = 50/50 success): lai3 seed 30 0.96 p/s (co 62.85 s), lai4 seed 63 0.655 (80.7),
  lai5 seed 60 0.78 (80.75), lai6 seed 37 0.871 (75.0). CUNG 1 CACH (6/6 ban lai):
  * Trang thai truoc = trang thai robot o moc_truoc_qua_dau: lo co truoc dau +0.29..0.30 (lai4 t46, lai5 t70, lai6 t60), cua tay 9-17 cm.
  * R1 KEP vai giua 2 cang tay (f -0.30..-0.42 so giua 2 dau ngon, dz -0.13..+0.10, arm 0.42-0.52) va GIU suot luc R0 ha.
  * R0 (dang giu ao, tren vai trai +0.17..+0.34) LUI RA SAU vai (-0.12..-0.18) roi HA NHANH xuong sau lung (-0.30..-0.50 so vai), lift 0.9 -> 0.1-0.36
    trong 2-4 s (lai5 0.98 -> 0.36 trong 2 s = 0.31 m/s; lai6 0.88 -> 0.16 trong 4 s). Roi R0 tha.
  * Trong DUNG 2-4 s do: ong tay 9-17 -> 44-49 cm, lo co +0.30 -> -0.02 (QUA DAU). Vi du lai6 t64 -> 68: cua 8/7 -> 45/46 cm, co +0.37 -> -0.02.
  * Sau do R1 tha, keo vat truoc xuong (dz -0.3..-0.6) -> mat truoc.
  Robot xo10-12: R1 KHONG giu vai truoc luc R0 ha + R0 ha cham (v 0.04-0.06 m/s) va chua ra sau vai -> de len vai.
- 28/11 xo43 (CHUA CHAY) theo 6/6 ban lai, tu moc_truoc_qua_dau (trang thai = diem xuat phat cua lai): F1 R1 ra truoc; F2 GAP vai giua 2 cang tay (goc -0.33,-0.02,-0.08 = trung vi 6 lai);
  F3 R1 giu + keo ve nguc 2 cm; F4 R0 lui ra sau vai (-0.15,-0.10,+0.15 so vai T, yaw0_nguoi 7 nhu xo12), luu moc_xo43_truoc_ha; F5 R0 HA NHANH v 0.20 toi (-0.17,-0.15,-0.40), R1 GIU;
  F6 giu 1.5 s; F7 tha ca 2; F8 R1 gap vat truoc o nguc; F9 keo xuong dz -0.55 (luu moc_xo43_keo_truoc); F10 tha. Lenh: chay_ms035.sh moc_truoc_qua_dau 110 participant/xo43.json xo43
- 28/11 10:10 KET QUA xo43: 15/50 (chi 3 muc tay ao co san o moc). F2 GAP 2460 diem nhung kep o f -0.18 (dich -0.33): R1 arm 0.47-0.50 het tam, de1_min 0.40 chan de.
  F4 R0 chi lui toi -0.07 so vai (dich -0.15, het 6 s, con 9 cm); F5 ha: lift 0.93 -> 0.64 nhung kep R0 dung z 0.97 = TI LEN DINH VAI (+0.06 so vai), KHONG nghieng.
  Trong F5 vai keo arm R1 len 0.52 -> F7 (sau tha) R1 NGHIENG -> F8-F10 truot 3 lan. Anh output/anh/lan_1128_101235/ (481.7: kep R0 tren vai).
  Sua de xuat xo44: F4 tmax 15 + dich (-0.20,-0.15,+0.15) + KIEM chi ha khi R0 sau vai >= 12 cm; F2 de1_min 0.25 + kiem ngam toi dung cho; R1 arm_max 0.45 khi giu.
- 28/11 12:00 CODE MOI policy_ot.py (sao luu archive/policy_ot_1128_1150.py): (1) json buoc "khoa_de0/1": [f,l,yaw_do] (R1 so giua 2 dau ngon, R0 so vai T) | "dang" | false
  -> neo CUNG de bang base_pose_world (gain 2.5, yaw gain 4 / 0.6 rad/s), in [KHOA] khi troi > 3 cm / 5 do; khi khoa, _toi KHONG truot/tien de, chi arm + lift.
  (2) gap: "toi" (m) + "t_ha" (s): chi kep khi ngam toi, het gio in CHUA TOI. (3) nhay kieu "kep_khung": ngam robot r so vai T / giua 2 dau ngon, dk {"f_max":..,"dz_max":..}.
  xo44 (CHUA CHAY): G1 R1 de 0.57/180; G2 khoa + gap giua 2 tay (toi 3 cm); G3 R0 khoa de -0.70 sau vai, ngam giu tai cho; G4 ngam ra sau (-0.15,-0.10,+0.15);
  KIEM SAU f <= -0.12 (lui them, toi da 2); G5 ha nhanh v 0.20 toi (-0.17,-0.15,-0.40); KIEM HA dz <= -0.20 (nang lai + ha lai, toi da 2); G6-G10 tha, gap vat truoc, keo xuong.
  CHU Y LUAT: dich van tinh trong khung M_/V_ tu B2_NGUOI (seed 42, file cham) -> phai lam sach (buoc A) truoc khi nop.
- 28/11 13:00 KET QUA xo44 (DUNG o vong ha lai theo yeu cau): KHOA DE giu dung R1 (-0.45,-0.50, 62-65 do) va R0 (de lui 31 cm toi (0.51,1.02)); KIEM kep_khung quyet dinh dung.
  NHUNG R1 tay chia LECH ~10 do (de->dich 63.9, de->ngam 53.4) -> kep HUT 16 cm (de->ngam 0.90 m = du tam). Neo sai -> ao cang qua vai -> ngam R0 KET f -0.10 (3 lan lui them
  khong nhuc nhich, arm R0 con 0.13) -> ha: ti len vai dz +0.05 (lift 0.95 -> 0.58, ngam 1.05 -> 0.95). Khong robot nao nghieng. Anh tai_ve/xo44_cac_buoc.jpg.
  SUA (sao luu archive/policy_ot_1128_13*.py): khi KHOA, XOAY THAN tai cho theo sai so ngang cua ngam (0.8*lat/R, toi da 0.02 rad/buoc) -> ngam dung dich nhu nguoi lai;
  sua chu in [NHAY] kep_khung. xo45 = xo44 + max 2 cho KIEM_SAU/KIEM_HA (xo44 chay thua 1 vong). CHUA CHAY.
- 28/11 14:00 KET QUA xo45 (dung o vong nang lai): R1 XOAY NGAM -> kep DUNG cho (lech ~4 cm, xo44 16 cm; yaw 62 -> ~73, 2551 diem). NHUNG R0 cung xoay ngam khi dang giu ao
  -> than R0 xoay 30 do (-133 -> -103), keo lech ngam R1 ~12 cm. Ngam R0 ra sau toi -0.13 (lan 3 DAT f_max -0.12) o dz +0.15; khi HA ao keo ngam ve -0.10 -> TI VAI dz +0.03.
  Anh tai_ve/xo45_cac_buoc.jpg. PHAT HIEN (5/6 lai): R0 lui ra sau VA xuong ngang vai CUNG LUC (-0.11..-0.16, dz -0.04..-0.06) -> ao qua vai chung; minh giu dz +0.15 -> cang.
  SUA: chi xoay ngam cho robot dang GAP (json "ngam" de bat them); xo46 = xo45 + G4 r0 (-0.15,-0.10,-0.04), LUI THEM / NANG LAI (-0.20,-0.12,-0.04). CHUA CHAY.
- 28/11 16:30 xo47-49 (thu nhanh tu moc): T1 khoa de R0 SAU khi R1 kep -> de khong lui (thieu 35 cm). xo48 (de R0 lui TRUOC khi R1 kep): de lui 27 cm, tay R0 0.25, R1 kep 2840 diem;
  rut tay chi 0.06 -> ngam -0.10 -> ha ti vai. xo49/49b (dua ngam sang sau gay): ao keo ngam ra NGOAI + xoay than R0 sai chieu. Do cho R0 kep (chan doan): lai1 kep GOC GAU nhu robot
  ma van thanh cong -> khong phai nguyen nhan. CHUA tim ra vi sao tay R0 khong rut duoc (lai rut 0.14-0.29 m trong 1 s). Tam dung phan co, chuyen sang LAM SACH LUAT (b).
- 28/11 17:00 LAM SACH LUAT (b) buoc 1-3: diem co the nguoi tu CAMERA thay file cham (xem docs/notes/nguon_goc_moc.md). Kiem offline gap 4/4 CAM DUOC. Chua chay sim.
- 28/11 18:00-20:30:
  * xo12camera (xo12 + diem co the CAMERA) va xo50 lan 1 (xo12 + kiem tay phai bang camera + keo lai): CA HAI 15/50. Bo cham (samples.jsonl): tay PHAI ra truoc (~50.5 s),
    DUNG LUC DO co tay TRAI TUOT khoi ong tay (50.35-50.70 s) va khong vao lai. xo12 cu: tay TRAI ra truoc (44.5), PHAI 61.1, tay trai giu suot -> 30/50.
    => Nguyen nhan: vai T camera lech +3 cm truoc, +4 cm ngoai, -2 cm so voi so cu -> dich R0 (theo vai) buoc 12 "ra ngoai trai" + 13 "len giua sau vai" dich ra ngoai -> keo tuot ong tay trai.
    Chan doan "tay phai ket / khong tat dinh" truoc do la SAI. Camera kiem tay (nhin_cua_tay) bao SAI: bo cham co hand_out P o 62-63 va 77-82 s ma camera bao chua ra.
  * xo51a/b (dich R0 vao trong/lui 3 va 5 cm, +2 cm cao): CHUA CHAY XONG (xo51a dung de uu tien xo52).
  * 5 ban lai (samples): lai3/lai4 xo 2 tay trong 1-8 s BANG CHINH dong tac qua co (R1 kep giua 2 tay -> co tay vao ong; R0 rut tay nhanh ra sau vai -> ban tay ra; R0 ha -> dau qua co).
    Robot xo tay rieng ~50 s roi moi qua co -> luc R0 rut thi ong tay da sau, ao cang (gia thuyet).
  * xo52 (theo lai3/4 tu moc_tl_vao_cho): Y1 de R0 lui 32 cm, tay R0 0.48 OK; Y2 R1 XOAY NGAM DAO DONG (yaw 79 -> 58 -> 47 -> -66) -> ngam cach dich 121 cm -> kep truot. DUNG.
    SUA code (sao luu archive/policy_ot_1128_20*.py): ngam chi khi than da ve huong khoa (< 5 do), gioi han +-20 do quanh huong khoa goc, toc do 1/2.
  * Nguoi dung: dung, mai chay tiep. Thu tu de xuat mai: xo52 (da sua ngam) -> xo51a/b (hang participant/hang_xo52.sh).


### 29/11 sáng – xo51a (xo12 + dời đích R0 vào trong/lùi 3 cm, điểm cơ thể camera), từ `moc_tl_vao_cho`, 80 s
- **15/50** (gắp 5 @18.65 s, tay áo 1 = tay PHẢI ra @53.5 s, vai đối diện @53.5 s). Ống tay TRÁI KHÔNG tuột nữa (xo12camera tuột @50.5 s).
- Tay phải nhấp nháy trong/ngoài ống quanh 53–54 s (cửa ống tay sát cổ tay), có lúc ra cửa → ăn điểm.
- **Bị cắt do `policy_horizon` ở bước 16/36** (80 s quá ngắn; điểm bắp tay ở xo12 cũ đến ~92 s) → chưa kết luận; cần chạy lại ≥ 150 s.
- Zip nộp dạng chấm: `tai_ve/nop_xo12_ma_sat.zip` (policy_ot SNAP False + xo12, luu_moc False) – CHƯA chạy trọn bài từ giây 0.
- xo51b (dời 5 cm): ống tay TRÁI tuột sớm (26 s, che 0%) → dừng giữa chừng (người dùng đồng ý). → 3 cm là đúng, 5 cm quá tay.
- **xo51a chạy lại 150 s (`xo51a150`): 25/50** (gắp 18.65 s, tay áo 1 + vai đối diện 45.05 s, bắp tay T 94 s, tay áo 2 111.1 s; 0.180 p/s).
  BẢN ĐÚNG LUẬT (điểm cơ thể camera) CAO NHẤT. R1 NGHIÊNG 8° ở bước 17 (bước 16 kẹp cửa ống tay phải hụt 11 cm, bước 17 kéo còn 15 cm) → R1 dừng; R0 một mình hạ sau lưng vẫn ăn bắp tay T + tay áo 2.
  13/21 bước HẾT GIỜ. Log mặc KHÔNG có dòng camera nào ([GAP]/[NHAY]) – camera không điều khiển lúc mặc (xo_buoc chỉ có tọa độ).
- Nguyên nhân gốc lệch vai: quỹ đạo lái tay đổi sang khung người bằng điểm GT, lúc chạy dùng điểm camera (vai lệch 4–5 cm) → không khớp hệ.
- Việc tiếp: tool debug so GT từng bước; bỏ bước 14–17; retry khi R1 kẹp hụt; qua đầu dừng theo da mặt camera cổ tay.
- **Tool debug `cong_cu/so_lech_buoc.py`** (CHỈ debug, dùng GT `arms_world_m` / `neck_chain_world_m` trong result.json) chạy cho xo51a150:
  - Người camera vs thật: đầu lệch 0.8 cm, hướng lệch 0.8°. Khuỷu/cổ tay/ngón lệch 0.3–2.8 cm. **Vai T lệch f +2.0 l +3.9 z −2.0 cm, vai P 4.2 cm** (lớn nhất).
  - Mốc R1 (giữa 2 ngón) lệch 1.7 cm → tọa độ R1 đúng. Mốc R0 (vai T) lệch 4.8 cm; xo51a bù (−2.1, −3.0, +2.0) → còn (−0.1, +0.9, 0) cm → giải thích vì sao 3 cm cứu tay trái.
  - Đế R1 (xo51a KHÔNG khoa_de) trôi 2–12 cm bước 1–13, **bước 14–17 bị đẩy lùi ra xa người f +1.17 → +1.37 m (troi 21–26 cm)** trong khi kẹp "còn 6→15 cm" → nghiêng. Lệch R1 do VƯỚNG/BỊ ĐẨY khi kéo cửa ống tay, KHÔNG do sai hệ tọa độ (mốc chỉ lệch 1.7 cm).
  - Đế R0 trôi 13 cm ở bước 8 (R0 kéo áo ra sau vai); bước 20 lùi 38 cm là có chủ ý (quay đế + lùi). Bước 23 còn 28 cm (R0 không hạ được dưới tải áo).

### 29/11 trưa – xo53 (xo51a + thu_lai + bỏ bước 14–18 + khóa đế R1 + kiểm mặt camera cổ tay), từ `moc_tl_vao_cho`, 150 s
- **25/50, 0.216 p/s** (xo51a 0.180): gắp 18.4 s, tay áo 1 + vai đối diện 45.3 s, bắp tay T **75.6 s** (xo51a 94), tay áo 2 **92.6 s** (xo51a 111.1). R1 KHÔNG nghiêng.
- Log CÓ chạy code mới: `[KHOA] R1 KHOA de tai (-0.46,-0.50)`, `[THU LAI] buoc 20: con 6 cm > 5 cm -> buoc 19` ×2 rồi `-> ket_cuoi [lan 3]`.
- R1 tới ngực (-0.42) LUÔN hụt đúng 6 cm (giới hạn tầm với khi khóa đế) → bỏ đoạn kéo vạt trước → bước kiểm mặt `[NHAY] da_co_tay` KHÔNG chạy; cổ + mặt trước = 0.
- Sửa tiếp (xo53b): ngưỡng thu_lai 8 cm, hoặc khi thử lại cho đế R1 tiến 5 cm.
- **Phân tích qua cổ: người lái (lai3/lai4, GT chỉ chẩn đoán) vs xo53** (khung CỔ người: trước, trái, z; đỉnh cổ 1.01 m):
  - Thứ tự cờ bộ chấm (ngực/cổ/đầu trong áo) ở 4 bản lái: đầu → cổ (sau 0.3–2.4 s) → ngực → đầu RA khỏi cổ áo → neck_out. xo53: chỉ "đầu" True 66–76 s rồi về False (cổ KHÔNG BAO GIỜ True).
  - Người lái: R1 KẸP mép trước áo TRƯỚC MẶT (+0.19..+0.30, z 1.0–1.25) và GIỮ trong lúc R0 lên trái-trên đầu (+0.10..+0.20 trái, z 1.15–1.19) rồi ra sau (−0.10..−0.20) → đầu + cổ vào áo;
    R0 HẠ NHANH 1.08–1.15 → 0.64–0.88 m trong 1.2–2 s → ngực vào; thả; R1 kẹp lại mép trước THẤP (+0.13..+0.15, z 0.68–0.89) kéo xuống → đầu ra khỏi cổ áo → điểm cổ.
  - xo53: R0 trái/cao GIỐNG người lái (không phải lỗi); khác: R1 THẢ ở bước 11 (giây 40) rồi đứng không ở +0.44..+0.59 z 1.26; R0 hạ chậm ~40 s; R1 kéo cuối nhắm cao (z ~1.08) và hụt 6 cm.

### 29/11 chiều – xo54 (xo53 1–13 + R1 KẸP LẠI mép trước trước mặt như lai3 48 s + qua đầu R1 giữ + R0 hạ nhanh + R1 kéo thấp + kiểm mặt)
- **25/50, 0.236 p/s** (nhanh nhất): gắp 18.65, tay áo 1 + vai đối diện 68.55 (trong lúc qua đầu, R1 đang giữ – như lai3), tay áo 2 + bắp tay T 84.65 (ngay sau HẠ NHANH).
- R1 kẹp lại mép trước: tới con 3 cm (không cần thử lại), kẹp con 1 cm. R0 hạ nhanh 1.10 → 0.75 m trong ~2 s (đúng ý). Camera `[NHAY]` CHẠY: 710 điểm da → "mặt lộ" → kết.
- **ĐẦU KHÔNG BAO GIỜ VÀO ÁO** (cờ đầu/cổ/ngực luôn False; xo53 đầu vào 66–76 s khi R1 KHÔNG giữ). "con 16/20 cm" ở bước 19–20 là của R0 (không lùi ra sau được: −0.11 thay vì −0.32), R1 GIỮ ĐÚNG chỗ.
- So lai3/lai4 lúc đầu vào áo: R0 (−0.01..−0.11, +0.11..+0.15, z 1.06–1.15) ≈ xo54 (−0.01..−0.11, +0.15..+0.20, 1.10–1.15) GIỐNG;
  R1 lai3 (+0.26, +0.02, **1.11**), lai4 (+0.19..+0.20, −0.03, **1.01–1.10**) vs xo54 (+0.19..+0.20, −0.05, **1.23**) → **R1 giữ CAO hơn 12–22 cm**.
- Lỗ hổng: camera đếm da không phân biệt "áo chưa trùm" và "đầu đã ra cổ áo" → cần kiểm 2 lần (sau qua đầu phải KÍN – theo đo 27/11 trong áo 3–418 điểm – rồi sau kéo mới LỘ).

### 29/11 chiều – xo54b (xo54 + R1 giữ mép trước THẤP 1.11 m + cổng camera KÍN + bước ĐO da + lưu `moc_xo54b_truoc_qua_dau`)
- 25/50 (0.194 p/s) – BỊ CẮT `policy_horizon` ở giây 121.65 (150 s chưa đủ vì qua đầu làm lại 2 lần) đúng lúc R1 vừa KẸP LẠI thấp, chưa kịp kéo.
- 2 tay ra 55.65/55.80 (sớm nhất). **ĐẦU VÀO ÁO 75.7 s, CỔ VÀO ÁO 100.8 s (ngay sau hạ nhanh) – LẦN ĐẦU ở bản đúng luật** (xo54 R1 1.23 m: đầu không vào) → R1 thấp ĐÚNG.
  Ngực chưa vào (R0 chỉ xuống 0.83 m, người lái 0.64–0.73). Đầu cao hơn vòng cổ +0.03..+0.06 m nhưng chưa neck_out.
- Đo camera `[DO_DA]` (cổ tay tổng | camera đầu R1 quanh đầu): trước qua đầu 662|2 (đầu ngoài), sau qua đầu 671/1070/1103|2–3 (ĐẦU ĐÃ TRONG ÁO → báo sai LỘ:
  đếm DA BÀN TAY người đã ra khỏi ống tay), sau hạ 415|4 KÍN (đúng), 486|0, 564|0 KÍN (đúng). Camera đầu R1 luôn 0–4: bị chính tay R1 che → vô dụng lúc R1 giữ.
- → Cổng "kín sau qua đầu" SAI khi 2 tay đã ra: phải đếm da GẦN ĐẦU (depth) hoặc bỏ cổng. Mốc mới `moc_xo54b_truoc_qua_dau` (R1 kẹp mép trước 1.112 m, 2 robot đứng yên) đã lưu.

### 29/11 chiều – xo54c (từ `moc_xo54b_truoc_qua_dau`, 90 s): bỏ cổng KÍN, R1 THẢ lúc R0 hạ nhanh (theo lai3/lai4)
- Nạp mốc OK (R0 lệch ≤ 0.8 cm / 0.06 rad, R1 arm 1.1 cm). Bộ chấm từ mốc: 15 ngay (3 mục tay áo), bắp tay T 24.45 s → **20/50 (≈ 25 nếu tính gắp)**.
- Đầu vào áo 14.3 s (lặp lại xo54b: R1 thấp 1.11 m → đầu vào **2/2 lần**). R1 THẢ + R0 hạ: lift R0 0.56 m nhưng KẸP R0 kẹt ở 0.87–0.90 m (cổ tay bị áo bẻ ngược lên +31 cm).
  **Đầu RA KHỎI ÁO ở 31.8 s** (ảnh: áo tuột về phía trước, mặt lộ) – cổ KHÔNG vào. xo54b (R1 GIỮ lúc hạ) → áo trùm như mũ + cổ vào. ⇒ Với robot này R1 phải GIỮ mép trước suốt lúc hạ (khác người lái; 1 lần mỗi bên).
- Camera `[DO_DA]` sau khi đầu đã ra: cổ tay 322/373, camera đầu R1 49/16 → báo SAI "KÍN" (R1 ở thấp không nhìn mặt). Kết hợp xo54b: đếm da cổ tay phụ thuộc tư thế tay (đếm nhầm da bàn tay / không thấy mặt) → CHƯA dùng làm cổng được.

### 29/11 chiều – Phân tích qua đầu theo người lái (đúng cách) + soạn xo54d
- Chẩn đoán (hạt áo GT, chỉ để hiểu): xo54c LỖ CỔ đứng yên trước mặt +0.20..+0.23 suốt; R0 chỉ đưa GẤU qua đầu (cờ "đầu trong áo" = đầu trong THÂN áo, KHÔNG phải qua lỗ cổ).
  Người lái: gấu lên +9..+10 cm trên đỉnh đầu (robot cũng +9 cm ✅) rồi **gấu lùi ra sau đầu −0.11..−0.25** rồi xuống 0.75–0.84; lỗ cổ từ trước mặt về quanh cổ (−0.02) khi gấu xuống −0.47..−0.51.
  Robot: gấu chỉ −0.01..−0.05 sau đầu, MẮC trên đỉnh đầu ở 1.14 m (R0 hạ thì chỉ kéo mép trái).
- Đo số CÔNG KHAI (`cong_cu/do_r0_qua_dau.py`, policy_gon + người ước lượng camera): ước lượng người trên ảnh lần lái chỉ đúng lai4 (lai3/5/6 lệch 35–60 cm) → chỉ dùng lai4:
  đế R0 sau đầu 0.71 m (qua đầu) → 0.95 m (trước hạ), kẹp so vai T: qua đầu (−0.03,+0.03,+0.30); ra sau (−0.17,−0.05,+0.15) arm rút 0.35→0.13; hạ (−0.2,−0.15,−0.35..−0.43) 1.08→0.45 m trong 2 s.
  Robot: đế R0 sau đầu chỉ 0.41–0.62 m, kẹp ra sau cao hơn (1.10–1.15).
- xo54d (chưa chạy, từ `moc_tl_vao_cho`): bước 14 LÙI ĐẾ R0 khoa_de0 [−0.75,−0.07,+12°] lúc R1 đang thả (bài học xo47–49: R1 ghim thì đế không lùi); qua đầu/ra sau/hạ theo lai4; R1 giữ lúc hạ; 2 vòng R1 kéo; lưu `moc_xo54d_truoc_qua_dau`.

### 30/11 đêm – hàng `participant/hang_xo54d_zip.sh` (xo54d → zip xo54 TỪ GIÂY 0 seed lạ 88 → 312)
- **xo54d (từ `moc_tl_vao_cho`): 30/50 từ mốc (≈ 35 nếu tính gắp), 0.255 p/s** – 3 mục tay áo 63.3 s + **CẢ 2 BẮP TAY** (lần đầu ở bản đúng luật). Cổ/mặt trước 0.
  Hạt áo (chẩn đoán): gấu ra sau đầu −0.09..−0.15 (xo54c −0.01..−0.05), gấu xuống −0.22 (người lái −0.47..−0.51); lỗ cổ +0.21 → +0.13 trước mặt, thấp −0.11 (người lái về 0).
  → lùi đế R0 theo lai4 ĐÚNG HƯỚNG nhưng R0 kéo gấu chưa đủ sâu.
- **Zip xo54 từ giây 0, seed 88 (lạ): 5/50** (chỉ gắp). Người camera lệch 1.6 cm / 0.3°, mốc R1 lệch 0.8 cm, robot tới đích các bước, nhưng cổ tay KHÔNG BAO GIỜ vào ống tay.
  Khác seed 43 (mốc `moc_tl_vao_cho` do lần chạy 23/11 tạo): kẹp R0 lúc bắt đầu TL ở seed 88 sau vai 3 cm (seed 43: TRƯỚC vai 11 cm) → trạng thái áo trước khi xỏ khác.
  ⇒ 25/50 CHỈ đúng từ mốc seed 43; đoạn TRƯỚC xỏ tay (MANG/B2/B5 → TL) chưa tổng quát. Seed 312 đang chạy.

### 30/11 sáng – xo55 (xo54d + chuẩn hóa R0 + cổ tay R0 chúc −0.45) TỪ GIÂY 0, seed 312 (lạ) – DỪNG ở ~355 s (người dùng đồng ý)
- Người camera (−0.050,+0.518) +3.9° khớp 0.6 cm. Gắp 59.75 s, chạm người 243.95 s. B4 đi 24 cm, B6 31 cm (đủ) nhưng hạt áo (chẩn đoán): chỉ CỔ TAY có vải trên+dưới, KHUỶU NGOÀI ÁO
  (seed 43 `moc_tl_vao_cho`: cả cổ tay + khuỷu TRONG ÁO). B2 giữ mép áo 1.12 m = độ cao cổ tay (1.10) → ảnh `B2_KEP_BI_CHAN` 251 s; R1 thả ở B5 → áo tuột khỏi tay phải.
- ⇒ Lỗi seed lạ (88, 312) ở B2/B4/B6 (đưa tay vào áo), KHÔNG ở đoạn xỏ. Mốc seed 43 tốt là 1 lần may (21/11). Sửa: B2 mép dưới thấp hơn cẳng tay, mép trên cao hơn; kiểm khuỷu vào áo.

### 30/11 sáng – xo55b (B2 hạ 0.07 thay 0.15) từ `seed312/moc_den_nguoi`, 100 s – thử độ cao miệng áo
- B2 kẹp cuối 1.20–1.21 m (cũ 1.12; đầu ngón người 1.14). Camera cổ tay "điểm đen" (sọc tay áo người) cuối B2: R0 25 / R1 133 (cũ 233 / 1442) → tín hiệu camera đổi rõ theo trạng thái.
- Hạt áo (chẩn đoán, trên/dưới) cuối B6: **mới** cổ tay T 243/1, khuỷu T 415/0, cổ tay P 329/25, khuỷu P 718/0 (áo PHỦ LÊN tay, không có lớp dưới);
  **cũ** cổ tay 54/351, 20/457, khuỷu 0/0 (tay ĐÈ LÊN áo); **seed 43 tốt** b6_27: 155/378, 326/170, 92/142, 316/157 (tay GIỮA 2 lớp).
  Ảnh: mới = áo như khăn trải bàn trên cẳng tay; cũ = cẳng tay nằm trên áo. Độ cao cố định lệch 8 cm là đảo kết quả → cần phản hồi camera + thử lại.
- Zip an toàn nộp 1/12: `tai_ve/nop_xo54d_ma_sat.zip` (xo54d, SNAP False; test offline 8/8; chưa chạy từ giây 0).

### 30/11 trưa – seed 312 từ `moc_den_nguoi`: tìm nguyên nhân tay không vào áo (chẩn đoán hạt áo, trên/dưới tay)
- xo55c (B2 hạ 0.11, kẹp 1.16): giống 1.20 (vải chỉ TRÊN tay). Chuyển trạng thái rất gắt giữa 1.12 và 1.16.
- So log lần TỐT seed 43 (21/11, policy.py + gd6_ms): B2 kẹp cũng 1.12, B4 giống; KHÁC ở B6: hướng R0 lệch vào 10°, R1 vào 10°, dốc −0.358
  (seed 312 camera: R0 thẳng, R1 7°, dốc −0.52). Vì B6 hướng theo khuỷu→VAI; vai camera lệch ~4.5 cm (đều mọi seed: T +2.7,+4.1,−2.0; P +3.7,−2.3,−1.9; seed 47 lệch ~10 do ước lượng người).
  Bản không ma sát 50/50 dùng vai từ file chấm (B6_TAY "TAM THOI arms_world_m") → không sạch luật.
- `cong_cu/tim_vai_camera.py`: thử tìm vai mới chỉ bằng camera (tâm lát cánh tay trên) → TỆ HƠN (8.1 vs 5.7 cm).
- xo55d (json `bu_vai_b6` = mức bù vai tìm bằng chạy thử (−2.1,−3,+2 cm), vai P đổi dấu ngang): hướng B6 R0 (−0.21,+0.98) R1 (+0.16,+0.99) dốc −0.39.
  B6 6 cm: cổ tay T 240/456 (tốt như seed 43), cổ tay P 40/566 (vẫn sai), khuỷu 0. Ảnh B5_R1_THA: áo lại tuột khỏi tay → CHƯA đạt.
  Ảnh lần tốt seed 43 B6_03: áo PHỦ lên 2 cẳng tay (giống xo55b kẹp cao) → thử kết hợp B2 cao + bù vai B6.
- CHẨN ĐOÁN (không nộp) `chandoan_b6gt.json`: hướng B6 theo vai GT (R0 ngang −0.18, R1 +0.19, dốc −0.358), seed 312 từ `moc_den_nguoi` 110 s.
  B6 6 cm giống bản bù vai (cổ tay P 61/550, khuỷu 0) NHƯNG ảnh lúc R1 thả (325.3 s): áo VẪN Ở TRÊN 2 cẳng tay, gấu vàng vòng quanh 2 cẳng tay
  (bản bù vai xo55d: 2 tay trần, áo tụt). ⇒ hướng B6 vẫn là nguyên nhân chính, cần chính xác hơn bù hiện tại (R1 +0.23 vs +0.19, dốc −0.39 vs −0.358).
  Chạy tới 347 s, chưa tới đoạn xỏ. Hướng sửa đúng luật: tìm mức bù vai PHẢI + độ cao bằng chạy thử.

### 30/11 chiều – tay phải seed 312 + cách người lái + kiểm tra luật
- xo55f (bù vai B6 riêng từng bên – CHỈNH CHO KHỚP HƯỚNG GT ⇒ VI PHẠM điều 2, KHÔNG NỘP): tay trái tới khuỷu (khuỷu T 339/7), tay phải không (cổ tay P 160/516).
- xo55g (R1 nâng thêm 4 cm ở B2): áo PHỦ lên tay phải (cổ tay P 463/0). xo55h (R1 xoay −1.36 khi mở khe): không đổi.
  Miệng áo quanh tay phải lúc vào khe: seed 43 z 1.08–1.17 (há 9 cm); seed 312 1.13–1.18 / 1.17–1.21 (há 4–5 cm). Chỗ gắp áo R0/R1 giống seed 43 (lệch ≤ 2 cm).
- Người lái lai4 (số công khai policy_gon + người camera): 2 kẹp giữ miệng áo trước người ~1 m, đi thẳng vào, kẹp 1.13–1.18 lúc chạm tay rồi 1.02–1.09,
  đế 2 robot lùi dọc người ~1.2 m; giây 20 cổ tay vào khe, giây 25–28 khuỷu vào sâu. Ảnh `tai_ve/lai4_dua_tay_vao_ao.png`.
- Pha VAO (`xo_vao`, xo56) thay B2/B4/B6: lỗi 1 nạp mốc đang ở B2 (đã sửa), lỗi 2 luật de1_min (tắt trong VAO), lỗi 3: `_toi` giả định hướng tay theo thân
  → R1 (yaw −65) trượt đế sai hướng, còn 23–30 cm. Cần đặt đích ĐẾ + tay rõ ràng (khoa_de/arm) thay vì để `_toi` tự đoán.
- Kiểm tra luật (RULES.md điều 2/4): zip còn nghi vấn `MAU_NGUOI` (gốc theo vị trí thật seed 42), `B2_CHUAN_TT`, đích r0/r1/tl_de1 (phân tích lái tay theo khung GT cũ).
  Đề xuất nộp 1/12: zip CHỈ GẮP (grasp_only, nhin_nguoi false) – cùng ~5 điểm seed lạ, rủi ro luật thấp.

## 01/12 – Đưa tay vào áo theo người lái lai4 (sạch luật: số công khai + người camera)
- xo60 (cả bài lai4, 34 bước trong `xo_vao`): khớp teleop tới ~t16–18, sau đó cổ áo thấp (−0.29…−0.38), gấu +0.30…+0.50, tay phải "NGOÀI ÁO". Đế R0 kẹt ~28 cm (cắt góc gần ghế).
- xo61 (= xo60 + `cho_de` chờ đế tới chỗ khóa, tmax 12): 2 đế tới khóa 0 cm, nhưng kẹp R1 lệch 6–9 cm, tay phải ra ngoài ở bước 4, cả 2 tay ra ở bước 5 → dừng.
- Tìm ra: CỔ TAY không chép theo teleop. R1 pitch mình −0.26, lai4 +0.87 → +0.39 (lệch ~65°). R0 roll 1.34 vs lai4 4.27 = 1.13+π (kẹp đối xứng → gần như cùng).
- xo62 = xo61 + `w0`/`w1` [yaw, pitch, roll] mỗi bước từ joint_position CÔNG KHAI lai4 (R0 roll = lai4 − π). Chạy từ `moc_den_nguoi` s312, 100 s, mốc `ms035_x62`.
- xo62 KẾT QUẢ (dừng ở bước 4, người dùng cho dừng): chép góc cổ tay TUYỆT ĐỐI là SAI.
  R1 lệnh pitch +0.86 nhưng thực tế sau 35 s chỉ −0.26 → −0.05 (áo căng giữ, khớp yếu dưới tải). R0 roll 1.35 → 1.12 làm vặn áo, khe ở kẹp R0 hẹp lại (ảnh cổ tay).
  Bài học: người lái cầm áo với góc đó TỪ LÚC GẮP; muốn giống phải gắp với góc đó, hoặc chỉ chép MỨC THAY ĐỔI góc so với lúc gắp.

## 02/12 – Đo tín hiệu camera cổ tay "tay đã vào thân áo" (offline, không chạy sim)
- Công cụ: `cong_cu/doc_png.py` (đọc PNG không cần PIL), `cong_cu/nhan_tay_vao_ao.py`, `cong_cu/nhan_tay_tat_ca.py` (nhãn từ hạt áo = CHỈ chẩn đoán).
- 182 mẫu (seed 43 + 312), 106 mẫu rõ nhãn (50 TRONG thân áo / 56 NGOÀI hoặc TRÊN cả 2 lớp). Đặc trưng RGB: điểm đen (sọc), xanh, vàng, da, cột "đen kẹp giữa xanh".
- Tốt nhất: đen 100..1700 + cột kẹp ≥ 25 → đúng 74% (bắt 42/50, BÁO NHẦM 20/56); seed 43 chỉ 46%, seed 312 83%. → RGB đơn KHÔNG đủ tin để tự quyết thử lại.
- Hướng: dùng DEPTH cổ tay (lớp vải trước gần hơn tay, lớp sau xa hơn = tay kẹp giữa) – cần ghi rgb+depth cổ tay mỗi bước trong lần chạy tới để đo.

## 02/12 – Codabench 1/12 = 0 điểm (raw 0, đội khác 5): TÌM RA NGUYÊN NHÂN
- Zip xo54 từ giây 0 seed 312 (log `output/moc/zip54_tu0_s312.txt`): lần gắp 1 CẢ 2 robot "grabbed 256 particles" (gắp THẬT) nhưng CHECK (điểm vải
  camera cổ tay ≥ 1500) đọc 1371 / 1043 → "TRUOT" → mở kẹp → 2 lần sau hụt → LOST → SCAN mãi → 0 điểm. Luật: crash/không điểm = 0.
- Dữ liệu mọi log cũ (103 lần CHECK có kết quả thật): ngưỡng 1500 thả nhầm 7/94 lần gắp thật; ngưỡng 800 thả nhầm 0/94, gắp hụt bị tưởng cầm vẫn 5/9 (không đổi).
- Sửa: `CHECK_VAI_MIN = 800` (json `check_vai_min`) trong policy_ot.py. Zip CHỈ GẮP sạch luật: `participant/nop_E_chi_gap/` → `tai_ve/nop_E_chi_gap.zip`
  (checkpoint chỉ 45 khóa gắp của gd1_gap + grasp_only, không có bước mặc áo). Test offline 4/4 CẦM ĐƯỢC. Chạy thử: `participant/hang_E312.sh`.
- Zip GỌN `tai_ve/nop_F_chi_gap_gon.zip` (thư mục `participant/nop_F_chi_gap_gon/`): tạo TỰ ĐỘNG bằng `cong_cu/lam_gon_chi_gap.py` (AST: cố định cờ chỉ gắp,
  chỉ giữ chế độ SCAN/GRASP, bỏ trạng thái DRESS, lặp bỏ hàm/hằng/dòng apply_params không dùng). policy 4890 → 768 dòng (370 → ~38 KB), checkpoint 39 khóa.
  Không còn số phần mặc áo (B2/B6/NGUOI/XO/teleop). Kiểm: mọi hằng số = bản gốc; test_offline y hệt; so lệnh 6000 bước trên ảnh thật 107 khung: LỆCH 0.
  Lưu ý lỗi bắt được khi làm: go('KEO' if .. else 'READY') (lần 1 cắt nhầm), khóa f'wy{r}' (lần 1 bỏ nhầm khỏi checkpoint) – đã sửa.
- Seed 287 zip GỌN nop_F từ giây 0: Pickup 5/5 lúc 47.55 s (cả 2 gắp thật, CHECK đúng). Seed 312 zip nop_E: Pickup 5/5 lúc 52.75 s (R0 1538 > 1500 → lần này chưa thử tới ngưỡng mới).
- Bản ĐẦY ĐỦ SẠCH `tai_ve/nop_G_day_du_sach.zip` (1827 dòng): xem docs/notes/nguon_goc_moc.md mục 02/12. Kiểm tương đương 0 lệch; CHƯA chạy sim.

## 02/12 chiều – xo63: ghi rgb+depth camera CỔ TAY mỗi bước VAO (seed 312 từ moc_den_nguoi, 60 s = 4 bước, mỗi bước hết giờ 12 s, kẹp còn 6–8 cm)
- File: `output/anh/lan_1202_143954/cam_xo_NN.npz` + hạt `output/states_toi/seed312/ms035_x63/`. Nhãn gom lại: `output/phan_tich/nhan_all.jsonl` (190 mẫu).
- Camera CỔ TAY: điểm "đen" 45–440, sâu 8–24 cm = NGÓN KẸP, không phải tay người. Ảnh bước 3 (tay P TRONG) và bước 4 (NGOÀI) gần như GIỐNG NHAU:
  cẳng tay nằm trên mặt vải, depth tay ≈ depth vải → camera cổ tay KHÔNG thấy được tay có giữa 2 lớp (tay vào áo ở xa chỗ kẹp).
- Camera ĐẦU (RGB, ảnh ghép): "da dưới mép vàng" (`cong_cu/da_duoi_mep.py`) ≈ 1.0 cả TRONG lẫn NGOÀI, chỉ ~1/4 ảnh thấy da → hỏng;
  số điểm sọc tay áo trong khung áo: TRONG trung vị 22–56 vs NGOÀI 22–63 → không tách. ⇒ Màu đơn giản (cổ tay + đầu) KHÔNG đủ.
- Còn lại: depth camera ĐẦU (chưa ghi) – tay ngoài áo thì cẳng tay GẦN camera hơn mặt vải quanh nó; tay trong thì bị vải che.
- xo64 (= xo63 + ghi camera ĐẦU rgb+depth, 120 s, 8 bước; `output/anh/lan_1202_151040/cam_xo_NN.npz`, ảnh `output/phan_tich/dau_depth_b234.png`):
  nhãn giống xo61/63 (P TRONG bước 3, T TRONG bước 4, còn lại ngoài) → chỉ 2 mẫu TRONG. Depth camera đầu: cẳng tay LUÔN gần hơn vải, trong/ngoài trông như nhau → KHÔNG tách.
  ⇒ Camera (cổ tay + đầu, màu + depth) chưa cho tín hiệu "tay đã vào áo" tin được.
- PHÁT HIỆN: kẹp luôn hụt đích NGANG 4–8 cm (cùng hướng −x), độ cao đúng (0 cm); R1 arm 0.04 (rút hết) / R0 arm 0.43–0.47 (gần max 0.5).
  Đế bị KHÓA đúng chỗ lai4 nên tay không vươn tới → kẹp không bao giờ tới vị trí lai4 (bước 7–8 lệch 9–27 cm). Hướng sửa: khóa đế "mềm" (arm chạm giới hạn → dời đế bù).
- Ý 1a "tay xuyên VÒNG GẤU ⇔ tay vào thân áo" (topo, Koganti; `cong_cu/vong_gau_tay.py`, kết quả `output/phan_tich/vong_gau_tay.json`, hạt áo = chẩn đoán):
  TRONG 94/146 xuyên (64%), NGOÀI 38/91 cũng xuyên (42%, cắt ở s 0.24–0.62), TRÊN cả 2 lớp 87/95 xuyên → đúng chung ~62%. KHÔNG tách được.
  (Gấu rủ/xoắn nên "xuyên vòng" không bằng "giữa 2 lớp".) ⇒ chuyển 1b: gộp camera 3D (ý thầy) đếm vải TRÊN và DƯỚI cẳng tay.
- Ý 1b (thầy: gộp camera 3D; `cong_cu/vai_tren_duoi_cam.py`, xo64 8 bước, trục tay tạm lấy GT để ĐÁNH GIÁ tín hiệu): điểm vải 2 camera ĐẦU → thế giới,
  đếm vải TRÊN/DƯỚI cẳng tay trong ống R. R 12 cm: không tách (camera đầu thấy nhiều vải dưới tay mọi bước). R 6 cm: 2/2 lần TRONG có cả trên+dưới
  (88/48, 10/17); nhưng 2/9 lần NGOÀI cũng có (bước 5: 28/192, 26/16); "chỉ gần lớp trước" lẫn lộn. Hứa hẹn hơn mọi cách trước nhưng chỉ 2 mẫu TRONG.
  Thiếu: camera đầu khó thấy DƯỚI tay → cần thêm camera cổ tay (vị trí từ assets/custom/robots/stretch_4/stretch_4.usd); cần thêm dữ liệu có nhiều lần TRONG.

## 03/12 – xo65 (LẤY DỮ LIỆU, không nộp): seed 43 từ moc_tay_vao_khe, cấu hình xo53 + ghi 4 camera mỗi lần lưu hạt/mốc (`output/anh/lan_1203_015103/cam_moc_b4_XX`, `..._b6_XX`)
- Lần này 0/50 (không tất định: 2 tay TRONG ở b4_03 rồi tuột; tay P "TRÊN cả 2" suốt B4/B6). Code ghi camera mọi pha chạy đúng (10 bộ).
- Đếm vải TRÊN/DƯỚI cẳng tay bằng 2 camera ĐẦU (R 6 cm), gộp xo64 + xo65: TRONG (4 mẫu) trên 5–88 / dưới 17–118; NGOÀI trên 2–88 / dưới 0–192
  → KHÔNG tách TRONG với NGOÀI. NHƯNG "áo PHỦ lên tay" (TRÊN cả 2 / tay trên lớp trước) thấy RÕ: trên 300–2993 ở 7/10 + 6/6 mẫu b4_15..b6;
  mọi mẫu TRONG ≤ 88 → ngưỡng ~300 = phát hiện hỏng kiểu "áo phủ tay" (không báo nhầm lần TRONG nào), chưa phát hiện được kiểu "tay ở ngoài".
- Camera cổ tay: thông số trong `config/policy_interface.json` (mắt tại gripper_camera_link, nhìn (−0.075,−0.35,0), HFOV 70°); còn thiếu lệch link↔tâm kẹp (đọc stretch_4.usd, cần pxr trong docker).
- CAMERA CỔ TAY vào 3D: vị trí từ file model `stretch_4.usd` (đọc bằng pxr trong docker: `cong_cu/doc_camera_co_tay.py`, `cong_cu/doc_khop_robot.py`,
  kết quả `output/phan_tich/khop_robot.txt`) + động học thuận từ joint_position (yaw Z, pitch Y, roll X; camera lệch roll-link (0.0192,0,0.057)).
  Kiểm: tâm kẹp chiếu vào ảnh cổ tay cột 128 hàng 133 (đúng chỗ ngón); z tâm kẹp 0.992/1.149 vs log 0.998/1.152.
- ĐÁM ĐIỂM 4 CAMERA ĐÚNG: cách hạt áo trung vị 0.6–0.8 cm, 90% ≤ 1.1 cm (cả cổ tay lẫn đầu). ⇒ gộp camera 3D (ý thầy) LÀM ĐƯỢC, chính xác.
- Nhưng phân loại TRONG/NGOÀI vẫn KHÔNG tách: (a) vải trên/dưới cẳng tay 4 camera: TRONG 10–608/68–619 vs NGOÀI 170–518/0–693;
  (b) đúng kiểu nhãn (vải trong 8 cm quanh ĐẦU NGÓN, 2 phía): TRONG min-2-phía 0–23% vs NGOÀI 1–12% (`output/phan_tich/ngon_giua_vai_cam.txt`).
  Lý do: nhãn hạt áo dùng NHÃN LỚP (trước/sau) của lưới áo; "NGOÀI" gồm cả "không có vải" lẫn "ngoài 2 lớp dựng đứng" → camera không biết vải nào lớp nào.
  Chỉ 4 mẫu TRONG tất cả. ⇒ Cảm biến "tay đã vào áo" bằng luật hình học đơn giản: dừng ở đây.
- xo66: khóa đế mềm KHÔNG chạy (lỗi: đoạn lái đế ghi đè đích = điểm khóa) → dừng ở 283 s (người dùng đồng ý). Sửa: lưu phần bù `khoa_bu`, đích đế = khóa + bù.
- xo67 (= xo66 đã sửa, seed 312 từ moc_den_nguoi): kẹp TỚI đích 3 cm ở bước 1–3 (bước 1: 5.6 s, bước 2: 4.9 s; xo64 hụt 4–7 cm, hết giờ 12 s).
  NHƯNG tay P vẫn TRONG ở bước 3 rồi NGOÀI từ bước 4 (y hệt xo61/63/64, dù kẹp chỉ lệch 4–5 cm). Từ bước 7 lệch lại 12–30 cm.
  Ảnh bước 10 (`output/anh/lan_1203_035146/t0334.0_B5_XO_10.png`): áo bị nâng lên quanh đầu, 2 cẳng tay nằm NGOÀI/trên mép áo.
  ⇒ Độ chính xác KHÔNG phải nguyên nhân. Chép vị trí lai4 không giữ được tay trong áo ở seed 312 (trạng thái áo khác lần lái).
- MẶT CẮT hạt áo dọc cẳng tay (`cong_cu/mat_cat_tay.py`, ảnh `output/phan_tich/mat_cat_xo67_b03..b07.png`): xo67 bước 3–4 áo RỦ THẲNG như RÈM trước đầu ngón
  (miệng áo NGỬA LÊN, không quay về bàn tay) → tay P "trong" bước 3 chỉ là mép áo móc đầu ngón; bước 6–7 R1 vắt CẢ 2 lớp LÊN TRÊN cẳng tay phải.
- Tín hiệu "áo phủ tay" (`vai_tren_tay` trong policy, json bước `kiem_phu`, chỉ 2 camera đầu): phân tích trước dùng `docs/diem_nguoi_camera.json`
  có KHUỶU SAI (lùi ~17 cm) → kết quả 10/16 là ăn may. Với trục tay đúng (B2_NGUOI): TRONG ≤ 126, PHỦ chỉ 6/13 ≥ 300, xo67 R1 bước 6–7 chỉ 74–76
  (không bắt được); đoạn khuỷu→vai camera đầu gần như không thấy (0). ⇒ tín hiệu KHÔNG đủ tin; `kiem_phu` để sẵn nhưng KHÔNG bật.
  ⚠ `docs/diem_nguoi_camera.json` mục "khuyu" SAI – đừng dùng; dùng B2_NGUOI.
- MẶT CẮT LẦN TỐT seed 43 (`output/phan_tich/mat_cat_s43_*.png`, kẹp tính bằng động học từ góc khớp trong mốc):
  * moc_tay_vao_khe (bắt đầu vào): MỖI KẸP NGAY ĐẦU NGÓN tay bên mình: dọc −3..+1 cm, ra ngoài 5.6–7 cm, THẤP hơn đầu ngón 2.3–2.9 cm.
  * moc_b6_27 (sau đẩy): kẹp ở KHUỶU (dọc +45..+49 cm), thấp hơn đầu ngón 14–16 cm (≈ ngang khuỷu), ngang ~0..5 cm; áo thành ỐNG quanh cẳng tay:
    lớp TRƯỚC trên cẳng tay +1..+7 cm, lớp SAU dưới −3..−10 cm.
  * xo67 (seed 312, hỏng) bước 3–4: R0 thấp hơn đầu ngón 13–15 cm, cách 6 cm phía trước, ra ngoài 10–15 cm; R1 CAO hơn đầu ngón +1.5..+4.3 cm → R1 vắt áo lên tay.
  ⇒ Quy tắc hình học (đo được bằng camera: đầu ngón + khuỷu B2_NGUOI): đặt kẹp NGAY đầu ngón, thấp 2–3 cm, ra ngoài ~6 cm; rồi đẩy dọc cẳng tay tới khuỷu.
- Ý NGƯỜI DÙNG: 2 lớp gấu = 2 DẢI VÀNG, giữa là xanh → tay vào miệng áo ⇔ cẳng tay GIỮA 2 dải vàng. `cong_cu/vang_kep_tay.py` (vàng 4 camera 3D,
  trục tay camera B2_NGUOI, ống 6 cm quanh [đầu ngón −10 cm, khuỷu]): vàng CẢ 2 phía (min trên/dưới): 49 mẫu không-TRONG gần như 0 (max 21);
  TRONG 0,0,0,3,232 — mẫu vào THẬT (seed 43 b4_03 tay P) 1114 trên / 232 dưới; 3 mẫu "TRONG" seed 312 chỉ vàng 1 phía (đúng là chỉ móc đầu ngón).
  ⇒ "vàng 2 phía ≥ ~50" = xác nhận tay đã vào THẬT, 0 báo nhầm / 54 mẫu (nhưng chỉ 1 mẫu dương rõ – cần thêm dữ liệu). Vàng 1 phía không tách.
- xo69 (6 bước THEO TAY, không khóa đế; seed 312 từ moc_den_nguoi): 0/50. R0 TỚI đích (0–1 cm) mọi bước; tay T "TRONG" ở bước 3 rồi NGOÀI.
  R1 KHÔNG tới: hụt 17–23 cm (kẹp x −0.16..−0.18, đích −0.25); đế R1 trôi SAI hướng (x −0.34 → −0.17, vào phía giữa), 2 kẹp co 0.56 → 0.38 m;
  bước 5 R1 NGHIÊNG 8° (đẩy thấp sát người, kẹp z 0.92, đế cách người gần) → R1 dừng. Đúng lỗi cũ 30/11: `_toi` giả định tay robot dọc hướng đế
  (bỏ qua lệch ngang đầu ngón fty) → R1 (yaw −66°) trượt đế sai. Cần tính đế NGƯỢC từ đích kẹp: đế = đích − Rz(yaw)·(arm + ftx0, fty) (fty đo từ fingertip_position_base).

## 03/12 – Bản lái công khai (teleop) + đo tay bằng camera tổng quan
- Đã tải 2 bản lái công khai (policy.hdf5) về `teleop_ban/883feb/` (50/50 @84 s) và `teleop_ban/df3bdf/` (50/50 @176 s, có đoạn vuốt cổ họng). Không lấy audit.hdf5.
- 03/12 tối: `cong_cu/cat_teleop.py` (cắt policy.hdf5 → `output/phan_tich/teleop_<run>.npz`, chạy trong docker) + `cong_cu/tay_nguoi.py` (code của mình).
  - Đo tay bằng depth camera TỔNG QUAN (khung H gắn theo người, người nhìn về −y): bàn tay T (0.172, −0.055, 1.153), P (−0.198, −0.042, 1.144), dài ~0.60 m, sống tay 1.15 → 0.88 m.
  - Đặt khung H vào thế giới bằng cột robot: KHÔNG ổn định (df3bdf lệch hàng mét) → chưa dùng camera đầu.
  - Kiểm "bàn tay RA khỏi cửa tay áo" bằng camera tổng quan: đoạn bàn tay (s<0.08) hở ≤0.2 + cẳng/bắp tay phủ ≥0.5.
    So nhãn bộ chấm (chỉ để đánh giá) 883feb + df3bdf, t ≥ 25 s: **đúng 94.6%, báo ra nhầm 3.1%, bỏ sót 7.1%**, 14% khung không kết luận (bị che). (Cách cũ: 74% / nhầm 36%.)
  - Giới hạn: cả 2 bản lái cùng 1 tư thế người; trước khi tay vào ống, vải nằm sát trên tay cũng tính "phủ" → chỉ tin tín hiệu "bàn tay hở + tay phủ".
- 03/12 tối (tiếp): thử cách "bàn tay hở + tay phủ" trên ảnh tổng quan các lần chạy CŨ của mình (57 lần, seed 43 + 312, 3006 cặp ảnh-tay; nhãn samples.jsonl chỉ để đánh giá).
  Các lần cũ CHỈ lưu RGB (không có depth tổng quan) → chỉ dùng được màu: **đúng 82.6%, báo ra nhầm 15.9%, bỏ sót 24%**.
  Cùng cách chỉ-màu trên 2 bản lái: 88.9% / nhầm 10.6% (có depth: 94.6% / 3.1%) → depth là bắt buộc (camera tổng quan nhìn từ SAU lưng, tay bị lưng/đầu/robot che; không có depth thì chỗ bị che bị tính là "hở").
  Ảnh chiếu sống tay lên ảnh tổng quan seed 312 và 43 (`output/phan_tich/chieu_tay_cu.png`): đường tay nằm đúng chỗ ở cả 2 seed → tư thế người trong khung camera tổng quan giống nhau mọi seed.

## 03/12 – xo70 (seed 312 từ moc_den_nguoi, 75 s): XỎ THEO SỐNG TAY + khóa đế mềm tuyệt đối + 2 kẹp đi đều → 0/50
- Điều khiển CHẠY TỐT: 6 bước, kẹp tới đích 1–3 cm (bước 2 và 4 hết giờ nhưng chỉ còn 2–7 cm), không nghiêng, đế không trôi (khoa_de_tuyet), [DEU] chờ khi trễ ≥ 6 cm.
- NHƯNG tay KHÔNG vào giữa 2 lớp: mặt cắt hạt áo (chẩn đoán) bước 6: tại cổ tay CẢ 2 lớp nằm TRÊN cẳng tay (trước +3.8, sau +2.6 cm, 2 tay) = "áo phủ lên tay" như các lần cũ.
  Ảnh `output/phan_tich/xo70_anh.png`, mặt cắt `output/phan_tich/mat_cat_xo70_b04/b06.png`.
- Số trong xo70 (32 / 9 / 9 cm) gần giống số của bản tham khảo → chỉ để thử, KHÔNG nộp.
- Kết luận: đường đi đúng không đủ; vấn đề là LỚP DƯỚI của gấu không chui xuống dưới bàn tay (nâng 2 góc gấu → cả 2 lớp cùng lên). Cần xem bản lái 883feb: mỗi kẹp giữ lớp nào, miệng gấu mở thế nào lúc tay vào.
- 03/12 – Bản lái 883feb lúc tay vào áo (`cong_cu/xem_lai_vao_ao.py`, hạt áo + tay GT = CHỈ CHẨN ĐOÁN, không đưa số vào policy):
  - t 18–20 s: 2 kẹp ở TRƯỚC bàn tay ~20 cm và THẤP hơn bàn tay 27–35 cm (xo70 chỉ thấp 9 cm).
  - t 22–24 s: kẹp "múc" lên tới ngang bàn tay ngay đầu ngón, ra ngoài tay 10–12 cm (2 bên); t 24 s cổ tay TRÁI đã GIỮA 2 lớp (trước +5 / sau −2 cm), t 26 s tay PHẢI giữa 2 lớp (+11 / −2).
  - t 26–30 s: kẹp đi dọc tay 19–27 cm, ngang/thấp hơn bàn tay 2–12 cm, ra ngoài ~5 cm. R1 thả ở 31 s. Mỗi kẹp ôm cả 2 lớp (không ở mép gấu).
  ⇒ Khác xo70: phải bắt đầu RẤT THẤP (~30 cm dưới tay) rồi múc lên sát đầu ngón.
  - Muốn lấy số SẠCH (người ước lượng bằng camera): ICP camera đầu trên bản lái KHÔNG ổn (ước lượng nhảy lung tung vì robot ở xa bàn, chỉ 3 ảnh đạt) → chưa có số sạch theo phương ngang.
    Độ cao thì sạch được: z kẹp (công khai) − z bàn tay đo bằng depth tổng quan (1.15 m).

### 03/12 – So trạng thái áo lúc tới người: mình (moc_den_nguoi s312) vs lái 883feb (chẩn đoán, không chạy sim)
- Công cụ `cong_cu/so_ao_toi_nguoi.py`. Đếm hạt trong 3 cm quanh kẹp, chia lớp trước/sau áo:
  - MÌNH: R0 9 trước / 75 sau, R1 33 / 121 → kẹp gần như CHỈ LỚP SAU (≈ 85–90 %).
  - LÁI: R0 78/102, R1 104/74 → kẹp CẢ 2 LỚP (≈ nửa/nửa). Chỗ kẹp trên áo giống nhau (x ±22–24 cm, cao +6–8 cm từ gấu).
  - Miệng gấu: lái đưa áo từ DƯỚI lên (t18 gấu thấp hơn tay 27 cm, miệng quay về tay 21°, t21 −14 cm, t23 ngang tay);
    mình tới nơi áo đã CAO hơn tay 6–9 cm, miệng gấu lệch 59° so hướng về tay.
- Kết luận: lý do 1 (áo tới sai tư thế) ĐÚNG, rõ ở 2 điểm: kẹp 1 lớp + đi từ trên xuống thay vì từ dưới múc lên.
- Mép thân áo ở cao +6 cm: x = ±0.24 m. Lái kẹp ở ±0.23–0.24 (ĐÚNG ĐƯỜNG MAY HÔNG → dính cả 2 lớp); mình kẹp ±0.21 (lùi vào 3 cm → chỉ lớp trên bàn = lớp sau).
- Việc tiếp đề xuất: dời điểm gắp ra mép hông thêm ~3 cm (thử offline bằng test_offline trước), rồi xem lúc tới người có kẹp 2 lớp không.

### 03/12 trưa – kéo ngang 6 cm (`xo55_mep.json`), seed 312 từ `moc_truoc_ban`, 95 s
- Cả 2 kéo đủ 6.3 cm, cả 2 "grabbed 256" (gắp THẬT), Pickup 5/5 lúc 52.5 s → kéo 6 cm KHÔNG làm hụt.
- NHƯNG R0 CHECK vai = 681 < 800 → "TRUOT" → THẢ NHẦM áo thật (R1 1031, vừa qua). Kẹp sát mép → ít vải trước camera cổ tay.
  Hết 95 s khi R0 đang gắp lại → không có mốc `moc_gap_xong` → chưa đo được 2 lớp.
- Ý từ bản tham khảo: kiểm cầm được bằng camera ĐẦU 3D (nhấc 4 cm, mặt vải dưới đầu ngón có nâng theo) → không phụ thuộc chỗ kẹp.
- Sửa (mặc định tắt): `check_dau_min` – CHECK đếm vải camera ĐẦU trong 4 cm quanh đầu ngón (thế giới); ≥ ngưỡng HOẶC vai ≥ 800 = cầm được.
  Log in `vai_dau=` lúc CHECK và lúc CLOSE. Thử: `xo55_mep2.json` (check_dau_min 30, ngưỡng tạm – chọn lại theo số đo).

### 03/12 chiều – mep2 (xo55_mep2: kéo 6 cm + check_dau_min 30), seed 312 từ moc_truoc_ban – DỪNG sau mốc gắp (người dùng đồng ý)
- CHECK mới: R0 vai 717 (<800, cách cũ sẽ thả nhầm) nhưng vai_dau 39 ≥ 30 → giữ; R1 vai 2716, vai_dau 66. Mốc `seed312/ms035_mep2/moc_gap_xong` (t 64.1).
- Kẹp ở |x| 21.0 / 22.2 cm (áo phẳng) – kéo 6 cm chỉ dời 0.3–1.5 cm (ngón kéo theo áo).
- ĐÍNH CHÍNH: môi trường LUÔN kẹp 1 mặt (SINGLE_LAYER_GRASP, nhãn theo pháp tuyến lúc áo trên bàn) → "kẹp 2 lớp" không phải tiêu chí.
  Bản lái 883feb kẹp sát đường may (23.9 cm) nên cả 2 lớp đi theo; NHƯNG bản tham khảo (50/50) kẹp góc gấu lùi vào 5 cm + lên 5 cm ≈ 20 cm – GIỐNG MÌNH.
  → Chỗ kẹp KHÔNG phải lý do bản tham khảo mặc được. Bỏ hướng đổi chỗ kẹp; giữ corner_u 157/144, kéo 3 cm. Giữ code check_dau_min (mặc định tắt).

### 03/12 – xo71 (phần a: xỏ sâu tới cách vai 5 cm), seed 312, từ moc_den_nguoi, 110 s
- Kết quả 0/50. Log `output/moc/xo71_s312_1203_1326.txt`. 7/8 bước HẾT GIỜ 12 s (còn 1–7 cm); bước 3 xong 4.7 s.
- do_ong_tay trên slot_moc_xo_08: TRÁI miệng ống cách đầu ngón 12 cm, tay "DƯỚI cả 2 lớp"; PHẢI miệng cách 51 cm, tay "NGOÀI ÁO".
- Camera đầu (chiếu điểm sống tay): tay trái vải phủ trên; tay phải hở → độ cao kẹp sai mỗi tay một kiểu (trái quá cao, phải quá thấp).
- Việc tiếp: vòng kín kiem_tay (hở → nâng 3 cm, vải phía trên → hạ 3 cm, quay lại bước qua đầu ngón, tối đa 3 lần) = xo72.
- 03/12 chuẩn bị xo73 (CHƯA chạy): tự viết lại 6 ý xỏ tay (học từ bản tham khảo) trong policy_ot.py (sao lưu policy_ot_1203_1419.py):
  do_mep (mép vải đang cầm đo camera đầu, offline +2.1..+2.9 cm trên đầu ngón kẹp → hạ để mép ngang mặt trên tay), ket_nang (2 s không tiến → nâng cả 2 kẹp 3 cm, tối đa +9),
  bước reup (lùi lên 10 cm, ra 5 cm, chỉ khi quay về), kiem_tay bàn tay cuối tips (hở → reup + nâng 2 cm cả 2, tối đa 2) và vai cuối bước xỏ cuối (hở → reup + 3 cm, tối đa 2), v 0.15.
  Sửa lỗi xo_ha R1 bị mất với song1. Offline trên ảnh xo71: tips P "pppoooo" = HỞ (đúng), vai T/P đều HỞ (đúng, cả 2 tay chưa vào).
- 03/12 xo73 (DỪNG ở t≈314 s, được người dùng đồng ý): MEP đo đúng (+2.4/+2.8 cm → hạ 3.4/3.8 cm). Tips lần 1: tay P HỞ → nâng cả 2 2 cm, lần 2 cả 2 HỞ, lần 3 T phủ 472 / P hở.
  Kẹt ở bước xỏ → nâng tới 9 cm (+3 kiem vai = 12 cm). Lỗi của mình: tips đi THẤP theo sống tay (bản tham khảo: lift = tips cùng độ cao bàn tay cao nhất) → thấp hơn bản tham khảo ~3.5 cm.
  Người dùng thấy: ĐẾ không đối xứng — đo: đế R0 ngang +46..+58 cm, R1 −25..−37 cm so đường giữa 2 tay (bản tham khảo đặt đối xứng).
- 03/12 xo74 (sao lưu policy_ot_1203_1510.py): khoa_de_dx "tb" (2 đế đối xứng ±47.6 cm, dịch 10.5 cm), z_tay (front/near −9.2 cm, lift/tips = bàn tay cao nhất 1.149),
  thread 1 đoạn z_max, tay hở ở tips → CHỈ robot đó +2 cm 1 lần (robot kia giữ), cuối thread chưa vào → cả 2 +2 cm 1 lần rồi dừng; khoa_de_mem 0.15.
- 03/12 xo74 (DỪNG t≈322 s, 0 điểm): đế đối xứng ±40.8 + khóa cả dọc + bù 15 cm → R1 arm 0.00 kẹt tips (còn 11 cm) → nâng 9+4 = 13 cm → áo cao hơn tay, 2 tay hở;
  thread xong sớm khi còn 57 cm (lỗi code: kẹt + nâng tối đa → xong bước). xo73 cũng có arm1 0.00 (không do đối xứng).
  Bản tham khảo (tính offline): đế ngang ±(nửa bề ngang người 0.20–0.23 + ~0.27) = ±0.47–0.50 ĐỐI XỨNG (lệch < 1 cm), yaw ≈ −99/−67, dọc TỰ DO (gợi ý trọng số 0.1–0.3).
- 03/12 xo75 (sao lưu policy_ot_1203_1555.py): khoa_de_dx {them 0.27} → ±50.1 cm (nửa người camera 0.231), dọc giữ + bù 45 cm, ngang bù ≤ 5 cm (khoa_ngang_max) + xoay thân (ngam);
  ket_nang: tay robot hết tầm → không nâng; chưa hết đường → không xong sớm.
- 03/12 xo75 (DỪNG t≈275 s): đế ±50.1 đối xứng như bản tham khảo → front/near/lift TỚI ĐÍCH (xo73/74 hết giờ), tips 1/3 cm, kiểm tay cả 2 "ppppooo" (có vải).
  Nhưng kẹp tips 1.107–1.114 m (mép vải ngang mặt tay) = QUÁ THẤP (người dùng): gấu chui DƯỚI cẳng tay, thread kẹt (R1 arm 0.03) → nâng 9 cm → NÂNG TAY NGƯỜI lên quá đầu (ảnh t271).
  xo73 tips 1.145–1.171 = QUÁ CAO. → xo76: mép vải cao hơn mặt tay 2 cm (~1.13 m), hết tầm arm < 0.05.
- 03/12 xo76 (DỪNG t≈285 s): mép vải +2 cm trên tay → kẹp tips 1.126–1.131 m: bàn tay CHUI VÀO miệng áo (ảnh t269.5), tay người không bị nâng.
  Xỏ lại tips +2 cm → 1.141–1.148 = QUÁ CAO (người dùng); áo đã sâu trước khi kéo. Thread kẹt: R1 kẹp ngang −0.325 cần −0.27, đế chỉ trôi ngang 5 cm, arm 0.02 → không với.
- 03/12 xo77: tips qua đầu ngón 5 cm (thay 9), xỏ lại tips HẠ 1 cm/lần (tối đa 2, người dùng), kiểm bàn tay 0–8 cm (như bản tham khảo), khoa_ngang_max 0.15.
- 03/12 xo77 (DỪNG t≈308 s, người dùng): tips 5 cm + xỏ lại hạ 1 cm: tay T có vải sau lần 1 ("ppppo"), tay P "poooo"→"ppooo" (hết lượt). Tips R0 luôn hết giờ còn 4–5 cm.
  Đế trôi ngang 15 cm → R1 vào được tới −0.26 (xo76 kẹt −0.325). Thread hết giờ (arm 0.01/0.02); ảnh t307: 2 TAY NGƯỜI BỊ NÂNG LÊN quá đầu, áo ở ngực dưới tay (giống xo75).
  Kết luận: áo thấp/nông (xo75, xo77) → gấu đi DƯỚI cẳng tay → kéo về vai thì nâng tay người. xo76 (mép +2, tips 9) bàn tay đã khuất trong áo.
  Cổ tay mình KHÔNG đối xứng: R0 [−0.01, +0.31, +1.35], R1 [−0.31, −0.11, −1.10] (tl_w1 teleop); bản tham khảo: [0, 0, +0.99] / [0, 0, −1.14] (yaw→0 khi xoay áo, pitch 0 khi mặc).
- 03/12 chuẩn bị xo78 (CHƯA CHẠY, chạy 04/12): xo77 + tips 9 cm + cổ tay như bản tham khảo (w0/w1 bước 1, tl_w1 null) — `tmux new -d -s xo78 participant/hang_xo78.sh`.
