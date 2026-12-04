# Nguồn gốc các mốc xỏ ống tay (bước `B5_XO`, file `participant/xo1.json`)

Bước xỏ ống tay khi có **ma sát người–áo 0,35** (luật từ 1/12/2026). Code: `participant/policy_ot.py`, nhánh `B5_XO_BUOC`. Bật bằng `"b5_xo": true`.

## Nguyên tắc

- **Nguồn ý tưởng:** bản lái tay của vuong5090 ngày 23/11/2026 (`full_teleop 20261123T080035_769920Z_883feb`, seed 48, bàn 2, ma sát người–áo 0,35, ngón kẹp 0,5, được **50/50**, 0,717 điểm/s).
  - Dữ liệu này **chỉ dùng để hiểu chiến thuật**, qua bản rút gọn `teleop_ban/teleop_gon.npz` và các công cụ chẩn đoán `cong_cu/do_ong_tay.py` và `cong_cu/teleop_dong_thoi_gian.py`.
  - **Không** chép quỹ đạo, và **không** dùng toạ độ người thật làm số trong policy.
- **Mọi mốc là quy tắc theo người**, tính lúc chạy từ vị trí người do **camera của policy ước lượng** (`B2_NGUOI`, `XT_TAY`, hướng `XT_YAW_NGUOI`):
  - R1: so với **điểm giữa 2 đầu ngón tay**. `f` = khoảng cách theo hướng mặt người (dương = phía trước đầu ngón, âm = vào phía ngực), `l` = sang trái người, `dz` = cao hơn đầu ngón.
  - R0: so với **vai trái** (`r0`), hoặc **dịch tương đối** so với chỗ kẹp R0 đang đứng lúc bắt đầu bước (`r0_doi`).
- Các con số (cm) được làm tròn từ bản lái để thành quy tắc dễ đọc.
- **Mỗi mốc có kiểm tra đạt.** Hai kẹp phải tới mục tiêu, cách dưới 3 cm theo vị trí khớp và đế của robot, thì mới giữ `giu` giây rồi sang mốc sau. Mỗi mốc có **timeout** (`tmax`).
  - Hiện **chưa** có kiểm tra trạng thái ống tay bằng camera, đây là việc sau.

## Chẩn đoán: vì sao robot hỏng (Bước 2, đo bằng `cong_cu/do_ong_tay.py`)

| Chỉ số (tay TRÁI) | Robot b1 (seed 43): trước đẩy → sau đẩy | Người lái: trước đẩy (37 s) → sau đẩy (42 s) |
|---|---|---|
| Miệng ống tay cách đầu ngón | 17 → 14 cm | 22 → **5 cm** |
| Lệch ngang khỏi trục tay | 16 → 13 cm | 18 → **4 cm** |
| **Góc ống tay so với cẳng tay** | 102 → **96°** (vẫn vuông góc) | 113 → **55°** (xoay về dọc tay) |
| Bàn tay ở đâu | thân áo → thân áo | thân áo → **ống tay** |
| Độ dẹt miệng (1 = tròn) | 0,20 → 0,28 | 0,11 → 0,47 |
| Độ xoắn (1 = không xoắn) | 0,96 → 0,98 | 0,95 → 0,97 |

**Khác nhiều nhất là góc ống tay so với cẳng tay.** Ở người lái, ống tay xoay khoảng 60° về dọc tay, còn ở robot gần như không xoay. Ống tay không bị xoắn ở cả hai bên.

## Chiến thuật người lái (đo từng 0,3 giây)

**Tay trái, 40–43 s:**
1. R1 đẩy vào giữa 2 cẳng tay tới 24 cm qua đầu ngón. Ống tay **không đổi** (113°).
2. R1 **lùi** về 15 cm, **cùng lúc R0 đưa kẹp về phía bàn tay khoảng 10 cm** (nới áo). Góc bắt đầu giảm (100°).
3. R1 **đẩy sâu** tới 33 cm. **Ống tay xoay 100° → 55°, lệch ngang 15 → 4 cm, tay chui vào ống tay.**
4. Sau đó R0 mới nâng lên khoảng 20 cm.

→ **Phải nới áo phía R0 trước, rồi mới đẩy sâu.** Code cũ nới áo cùng lúc với đẩy và nâng R0 quá sớm.

**Tay trái, 44–50 s:** R1 quét sang phía tay phải, R0 đưa kẹp ra sau đỉnh vai trái. Ống tay trượt dọc tay (miệng từ +4 lên +12 cm theo trục), bàn tay trái ra khỏi cửa ống tay lúc 50,2 s.

**Tay phải, 52–57 s:**
1. R1 hạ xuống **ngang đầu ngón, thấp hơn tay khoảng 21 cm**.
2. R1 **đẩy chéo lên và vào trong** tới 31 cm qua đầu ngón, thấp hơn tay 11 cm, **R0 đứng yên**. Ống tay phải xoay 63° → 44° và tay chui vào (54,2 s).
3. **R0 kéo xuống và ra sau** (từ +25 xuống +7 cm so với vai, lùi 15 cm), ống tay trượt dọc tay. Bàn tay phải ra lúc 56,9 s.

## Các mốc trong `xo1.json`

| # | Mốc (quy tắc) | R1 (f, l, dz) m | R0 | Lý do / nguồn |
|---|---|---|---|---|
| 1 | R1 trước đầu ngón | +0.17, +0.13, −0.11 | – | Vị trí chờ của người lái lúc 38–39 s |
| 2 | **TRÁI 1:** đẩy giữa 2 cẳng tay tới 24 cm qua đầu ngón | −0.24, −0.04, −0.03 | – | 40,0–40,7 s |
| 3 | **TRÁI 2: nới áo.** R1 lùi về 15 cm, R0 đưa kẹp 10 cm về phía bàn tay | −0.15, −0.01, −0.03 | dịch +0.10 theo hướng mặt | 41,0–41,3 s (quyết định) |
| 4 | **TRÁI 3:** đẩy sâu 33 cm, giữ 1 s | −0.33, −0.07, −0.03 | – | 41,6–41,9 s: ống tay xoay ôm tay |
| 5 | **TRÁI 4:** R0 nâng 20 cm | – | dịch dz +0.20 | 42,5–43,1 s |
| 6 | **TRÁI 5:** R0 ra sau đỉnh vai trái, R1 quét sang tay phải (cổ tay R1 xoay +0,25 rad) | −0.31, −0.21, −0.03 | vai T: −0.09, 0, +0.19 | 44–48 s: ống tay trượt dọc tay |
| 7 | **TRÁI 6:** R1 về giữa | −0.28, −0.13, −0.03 | – | 47 s |
| 8 | R1 lùi | −0.12, −0.07, −0.03 | – | 49–50 s |
| 9 | **PHẢI 1:** R1 hạ thấp ngang đầu ngón, dưới tay 21 cm | 0.00, −0.02, −0.21 | – | 52,7–53,0 s |
| 10 | **PHẢI 2:** đẩy chéo lên-vào, R0 đứng yên | −0.31, −0.08, −0.11 | – | 53,4–54,2 s: ống tay phải ôm tay |
| 11 | **PHẢI 3:** R0 kéo xuống-ra sau, R1 lùi về 21 cm | −0.21, −0.03, −0.11 | vai T: −0.15, 0, +0.07 | 54,7–56,9 s: ống tay trượt, tay ra |
| 12 | R1 lùi ra trước | −0.04, −0.04, −0.11 | – | 57,4 s |

**Thông số chung** (cũng lấy từ bản lái):
- R1 đứng giữa trước mặt, cách đầu ngón 57 cm (`tl_de1`), tay robot chĩa vào người.
- Cổ tay R1 (−0,3; −0,1; −1,1) rad.
- Đế R1 tự tiến khi tay robot duỗi quá 0,35 m (`tl_arm_max`), nhưng không tiến gần hơn 0,40 m trước đầu ngón (`tl_de_min`).

Sau mốc 12: `xo_ket` = `"qd"` (R0 giơ cao kéo áo qua đầu rồi hạ: bản dự phòng Bước 5) hoặc `"dung"` (dừng yên, dùng khi chỉ test đoạn xỏ tay).

## So sánh 2 bản lái có ma sát (24/11)

Bản 2: `teleop_ban/teleop_gon2.npz` (full_teleop 20261123T122849, dài 176,8 s). Bộ chấm: **seed 54, bàn 0, 50/50, 0,293 điểm/s** (mặc xong 175,6 s; first_sleeve trái 70,25 s, second_sleeve phải 84,5 s). Cùng commit `5ebf2b9` và cùng mã băm bộ chấm/vật lý với bản 1 (ma sát 0,35 theo ghi chú của người lái). Vị trí tay người tính từ bản 1 + dịch/xoay người khớp bộ chấm (sai số 0).
Công cụ: `cong_cu/quet_teleop.py` (trạng thái ống tay theo thời gian), `cong_cu/teleop_theo_nguoi.py` (kẹp robot trong hệ người).

| | Bản 1 (seed 48) | Bản 2 | Robot cam2 (seed 43) |
|---|---|---|---|
| Thứ tự vào | trái 41,7 → phải 54,0 | **phải 67,0 → trái 68,2** gần như cùng lúc | không tay nào ra |
| R0 trước khi đẩy (so với vai T: f, l, dz) | +0,03, +0,12, +0,03 | +0,08, +0,11, −0,03 | **+0,10, +0,07, +0,11** (cao hơn 10 cm) |
| R0 nới về phía tay | +11 cm (41–42 s) | +10 cm và nâng 20 cm (67–68 s) | +8 cm |
| R1 ở giữa 2 cẳng tay (so với giữa 2 đầu ngón) | **−0,33**, −0,06, −0,03 (không kẹp) | **−0,36**, 0, 0 (KẸP vải ở đó) | **−0,27**, −0,04, −0,03 (thiếu 7 cm, hết giờ, tay robot 0,37) |
| Tay robot R1 khi đẩy | 0,50 | 0,48–0,50 | 0,34–0,37 (bị giới hạn `tl_arm_max` 0,35 và đế dừng ở `tl_de_min` 0,40) |
| Sau khi vào | R0 nâng 20 cm rồi ra sau vai T tới (−0,08, +0,02, +0,20) → trái ra 51,0 | R0 nâng 20 cm rồi ra sau vai T tới (−0,10, +0,03, +0,12) → trái ra 71,3 | – |
| Tay phải ra | R1 hạ thấp rồi đẩy chéo lên, R0 kéo xuống-ra sau → 57,7 | R1 giữ kẹp ở giữa, sau đó thả (83 s), R0 kéo → 85,4 | – |

**Quy tắc chung của cả 2 bản:**
1. R0 giữ áo sát vai trái, ngang vai (dz ≈ 0), không cao hơn.
2. R1 vào giữa 2 cẳng tay, ngang tay, **sâu 33–37 cm** qua đầu ngón, tay robot duỗi gần hết (0,48–0,50).
3. Đúng lúc đó R0 nới 10 cm về phía tay. Khi tay vào thì R0 nâng 20 cm và kéo ra sau vai trái 5–10 cm → bàn tay trái ra cửa.

**Robot thiếu:** đẩy R1 chưa đủ sâu (−0,27 so với −0,33/−0,37) vì giới hạn duỗi tay 0,35. R0 lại kẹp cao hơn vai 11 cm.

## 28/11 – LÀM SẠCH LUẬT: điểm cơ thể người chỉ từ CAMERA
Trước 28/11 các hằng số `NGUOI_42`, `B2_NGUOI`, `B5_DAU`, `B5_DAU_Z`, `B5_VAI_P`, `B6_TAY`, `XT_TAY`, `TL_VAI_Z` lấy từ file chấm (metadata seed 42) → vi phạm RULES.md mục cấm 2/4.
Nay thay bằng số đo từ CAMERA ĐẦU 2 robot (RGB + depth) + `base_pose_world` (được phép):
- Nguồn ảnh: `output/nguoi/s42..s47.npz` (robot tự chụp lúc đầu bài, `cong_cu/chup_nguoi.py`), 12 ảnh.
- Vị trí + hướng người mỗi ảnh: `uoc_luong_nguoi()` của policy (ICP với mẫu `MAU_NGUOI`).
- Điểm cơ thể trong khung người ước lượng (`cong_cu/diem_nguoi_camera.py`, kết quả `docs/diem_nguoi_camera.json`):
  đầu ngón = điểm DA xa nhất phía trước (gộp 6 seed); cổ tay = đầu trước của tay áo SỌC ĐEN; vai = điểm sọc đen phía sau ở 2 bên (|l| 0.10–0.30, z 0.86–1.05);
  khuỷu = quy tắc 55% đoạn vai → cổ tay; đỉnh tóc = điểm đen cao nhất quanh đầu; gối = mặt trước ống quần (z 0.30–0.62); cổ/thân = vị trí đầu ước lượng.
- `NGUOI_42` = vị trí người seed 42 do camera ước lượng (−0.0855, 0.4935, 21.6°) – chỉ là khung tham chiếu để `dat_nguoi()` dời/xoay.
- So với số cũ (chỉ để kiểm, KHÔNG dùng tính): đầu ngón ≤ 0.6 cm, cổ tay ≤ 1.7 cm, khuỷu ≤ 0.7 cm, vai 2–4 cm (camera thấy MẶT NGOÀI vai), gối 5–6 cm (mặt trước), đỉnh đầu −5.5 cm.
CÒN PHẢI LÀM SẠCH (chưa xong 28/11):
- Các ĐÍCH trong json (xo_buoc/xo_sau: r0/r1 so với vai/đầu ngón, tl_de1, b2_chuan_tt…) đã được rút ra từ phân tích teleop dùng khung người của file chấm → cần tính lại từ `policy_gon.npz` (dữ liệu công khai của lần lái) với khung người ước lượng bằng camera.
- `MAU_NGUOI`: điểm đo bằng camera nhưng gốc/hướng của mẫu được đặt theo vị trí thật seed 42 → nên đặt lại theo hình dạng của chính mẫu.

## 01/12 – Khung người CHỈ bằng camera (dọn luật điều 2/4)
- Trước: `MAU_NGUOI` (mẫu 3D người, điểm camera seed 42) có GỐC/HƯỚNG đặt theo vị trí người THẬT seed 42 (file chấm) → nghi vấn.
- Nay: khung mẫu đặt **chỉ từ hình dạng đám điểm camera** (`cong_cu/khung_nguoi_camera.py`): hướng "trước mặt" = mặt phẳng ĐỐI XỨNG trái–phải
  (làm nhỏ sai số đối xứng: 1.31 → 1.02 cm), gốc = tâm cụm điểm đỉnh đầu gần mặt phẳng đối xứng. So khung cũ: quay −1.30°, gốc lệch (−1.9, −0.9) cm.
- `NGUOI_42` = ước lượng CAMERA seed 42 với mẫu mới: (−0.100, 0.509, 20.3°). Các hằng số tọa độ thế giới seed 42 (điểm cơ thể camera) giữ nguyên
  (phép dời giữa 2 seed không phụ thuộc cách đặt khung). Kiểm (chỉ so sánh, không dùng tính): đầu camera lệch cổ thật 0.5–1.4 cm ở seed 42–46.
- CÒN LẠI cần làm sạch: `B2_CHUAN_TT`, đích `xo_buoc` r0/r1, `tl_de1` (từ phân tích lái tay theo khung GT cũ) → tính lại từ `policy_gon` + người camera.

## 01/12 – Đường đi lai4 (nguồn SẠCH cho mọi đích mới)
- `cong_cu/trich_lai4.py lai4` → `docs/notes/lai4_duong_di.txt`: chỉ dùng `teleop_ban/lai4/policy_gon.npz` (quan sát + hành động CÔNG KHAI) và người ước lượng
  bằng CAMERA trên ảnh camera đầu của chính lần lái (khung mẫu camera 01/12). Kẹp R0 so vai trái camera (V_), kẹp R1 so giữa 2 đầu ngón camera (M_),
  đế (f,l) + hướng so 'trước mặt' theo đúng định dạng `r0/r1` và `khoa_de0/1` của bước XO. Không dùng result.json / samples / teleop_gon / audit.
- lai3/5/6: ước lượng người trên ảnh lần lái SAI (robot nhìn bàn) → KHÔNG dùng. Lần lái 1/2 (teleop 1, 2): không có ảnh camera → KHÔNG dùng được.

## 02/12 – Bản ĐẦY ĐỦ SẠCH LUẬT (`participant/nop_G_day_du_sach/`, zip `tai_ve/nop_G_day_du_sach.zip`)
- Cấu hình nguồn `participant/day_du_sach.json` = xo61 (VAO 34 bước lai4 + `cho_de`) với: `xt_yaw_nguoi = xt_xoay = 20.3` (= NGUOI_42 CAMERA, trước là 21.5 = góc
  thật seed 42), BỎ `xo_buoc`, `tl_de1`, `b5_sat_rel`, `b5_dm_*`, `b5_qd_truoc/sau`; `b2/b4/b6/b2_chuan = false`; `check_vai_min 800`; snap/luu_moc tắt.
- Đường chạy từ giây 0: SCAN → GRASP → MANG (đích theo y lúc gắp, `lat_kep`) → GIU → XO_TAY (theo điểm cơ thể CAMERA) → VAO (lai4) → dừng (B5_DUNG).
  VAO chen vào ngay nhịp XO_TAY "XONG" → B2/B4/B6/B5 cũ KHÔNG chạy.
- policy.py tạo TỰ ĐỘNG bằng `cong_cu/lam_gon_chi_gap.py <goc> <ra> day_du` (cố định cờ theo checkpoint, phân tích chế độ + pha `xt_pha` tới được,
  bỏ mọi code/hằng không dùng). Đầu vào dựng lại: `participant/archive/nop_G_build/`. Kết quả: KHÔNG còn `B2_CHUAN_TT`, `B6_TAY`, `TL_DE1`, `xo_buoc`,
  `B5_QD_*`, `B5_SAT_*`. Còn lại chỉ số từ CAMERA (`B2_NGUOI`, `B5_DAU`, `MAU_NGUOI`, `NGUOI_42`) + lai4 + tham số chỉnh bằng chạy thử.
- Kiểm tương đương (`cong_cu/so_lenh_ban_gon.py`): 122 hằng số = bản gốc; test_offline y hệt; nạp cùng trạng thái ở giây 0 + 5 mốc seed 312
  (trước bàn, gắp xong, xoay xong, mở khe xong, tới người) + nhảy vào VAO bước 10/16/20/27/31: phủ SCAN, GRASP, MANG, GIU, XO_TAY, VAO 0–34, B5_DUNG → LỆCH 0 lệnh.
