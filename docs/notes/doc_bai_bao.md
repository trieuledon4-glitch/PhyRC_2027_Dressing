# Đọc bài báo mặc áo (02/12) – đã đọc NGUYÊN VĂN, chỉ ghi phần dùng được cho PhyRC

Không mở được (cần PDF từ người dùng): Kapusta 2016 (GT repo 403), Tamei 2011 (IEEE trả phí), Twardon 2018 (core.ac.uk 403).

| Bài | Đọc | Ý dùng được |
|---|---|---|
| Liu 2026 (2607.10999) | hết chữ | áo khoác, kẹp vai áo trong; tọa độ s 0 tay→1 khuỷu→2 vai; KHÔNG có số nào (bước, ngưỡng, ma sát, thành công) |
| Zhao 2025 (2508.12274) | hết | 2 robot 1 ống tay: che tay trên ~93% vs ~59% (12 lần, 1 người, áo đã ở cửa tay, vòng hở) |
| Wang 2023 (2306.12372) | hết | ma sát 0.3; luật tay (pháp tuyến kẹp = mặt phẳng tay, đi theo cẳng tay rồi cánh tay trên, qua 3 điểm trên ngón/khuỷu/vai) = 0.32 vs học 0.68; kẹt khi kẹp quá cao / rẽ khuỷu sớm (không số) |
| Erickson 2018 (1709.09735) | hết | miệng áo 15 cm trước nắm tay, vuông góc cẳng tay (cả tay: 10 cm trên nắm tay); 98.75% NHỜ cảm biến lực; qua khuỷu bằng xoay |
| Clegg 2020 (1909.06682) | hết | người tự chui → không dùng cho cổ |
| Wang 2022 (2208.05632) | hết | đoán lực từ đám điểm bằng mạng; không điều khiển, không dùng độ lệch lệnh–thật |
| Koganti 2017 (T-RO 33(4)) | hết (PDF) | **tọa độ topo**: độ xoắn (writhe, tích phân liên kết Gauss) giữa VÒNG cổ áo và đoạn đầu/thân, vòng tay áo và đoạn tay → biết "đầu qua cổ", "tay trong ống". Vòng áo lấy từ marker (mocap), KHÔNG có ngưỡng số |
| Joshi 2019 (Adv. Robotics 33(22)) | hết (PDF) | áo KHÔNG tay, người thật: 93/100. Qua đầu: KÉO GIÃN 2 bên mở cổ khi qua đầu → kéo THẲNG xuống thân. Lỗi chính: áo tuột khỏi kẹp khi kéo |

## Ý mới đáng thử cho PhyRC (chưa kiểm)
1. **Vòng gấu vàng × cẳng tay (topo, Koganti):** tay vào thân áo ⇔ đoạn cẳng tay (camera) xuyên qua vòng gấu (viền vàng thấy ở camera đầu + depth).
   Kiểm offline trước bằng hạt áo (chỉ chẩn đoán): vòng gấu có "móc" qua cẳng tay đúng lúc nhãn TRONG không. Nếu đúng → làm bản camera.
2. **Vòng cổ vàng (chữ V) × trục đầu:** đầu qua cổ ⇔ trục đầu xuyên vòng cổ; theo dõi tâm vòng cổ so đỉnh đầu.
3. **Độ lệch controller_target − joint_position (lift/arm)** thay cảm biến lực (ý của người dùng; Kapusta chưa đọc được). Ghi trong lần chạy tới.
4. Qua đầu: kéo giãn ngang mở cổ khi qua đầu rồi kéo thẳng xuống (Joshi, định tính).
⚠ Dò tham số bằng ĐIỂM CHẤM = dùng điểm tạo đích hành động → cấm (RULES.md dòng 14). Dò bằng thước đo camera tự tính.

## 3 bài người dùng ghi chú thêm (`ghi_chu_3_bai.md`, 02/12)
- Twardon 2018 (RA-L, đội mũ len, từ bản tóm tắt toàn văn): đầu = elip khớp từ đám điểm depth (sai 2.6–3.6 mm); tay robot ở 1 cm trên mặt đầu,
  vị trí theo (θ: sau gáy → trước mặt, φ: cao/thấp quanh đầu), 2 tay ĐỐI XỨNG, B-spline ~6 điểm theo θ; Active-CMA-ES 72 lần → 10/10 đội được,
  5/10 mép không gập; đường học được: từ SAU GÁY ra TRƯỚC MẶT, độ cao vừa chạm không tuột; thêm bước kéo ngược ra sau khi kéo quá xuống mặt.
- Kapusta 2016 (chỉ tóm tắt): HMM CHỈ từ lực đầu tay robot phân 3 kết quả (hụt / mắc / vào trọn), ~98.6% với người và tốc độ mới.
- Tamei 2011 (chỉ tóm tắt): áo phông qua đầu ma nơ canh, phần thưởng trên topology coordinates, dạy 1 lần + RL vài lần thử.
⚠ Ghi chú đề nghị "dò bằng CEM, mục tiêu neck + front_orientation (điểm chấm)" → TRÁI RULES.md: điểm/nhãn thành công chỉ để chọn demo + phân tích,
  "must not be used as policy inputs or to create action targets"; mục cấm 1–2: thông tin kiểm tra hình học của bộ chấm không được dùng tạo đích.
  ⇒ Nếu dò tham số: mục tiêu phải TỰ TÍNH từ camera (vd đếm da mặt hở ở camera cổ tay – đã kiểm ĐÚNG; vòng cổ vàng quanh trục đầu).
