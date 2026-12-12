# KẾ HOẠCH HOÀN THÀNH DỰ ÁN (1 TUẦN NHANH — 2 TUẦN CHẮC CHẮN)

**Ngày lập kế hoạch:** 05/12/2026  
**Mục tiêu hoàn thành:**
- **Mốc nhanh nhất (Tuần 1):** `12/12/2026` — Hoàn thiện đủ 3 trụ cột (**Model AI + Phần cứng + Mô phỏng**), chạy được full demo.
- **Mốc chậm nhất (Tuần 2):** `19/12/2026` — Dự phòng giao hàng trễ, tối ưu độ ổn định gắp–thả ≥ 90%, quay video backup và chốt báo cáo/slide bảo vệ.

---

## 1. Sơ Đồ Lộ Trình 3 Nhánh Song Song

```mermaid
flowchart LR
    subgraph W1["TUẦN 1: HOÀN THIỆN CỐT LÕI (06/12 - 12/12)"]
        D12["Ngày 1-2 (06-07/12)\n• Đẩy Voice AI sang Pi 5\n• Ghép song song Vision+Voice+STM32\n• Đặt nốt bệ 60x60 + dây 22AWG"]
        D34["Ngày 3-4 (08-09/12)\n• Dựng Mô phỏng 3D 6-DOF (FK/IK)\n• Đồng bộ Digital Twin với AI/STM32\n• Xuất biểu đồ đánh giá 2 model AI"]
        D5["Ngày 5 (10/12)\n• Lắp bệ 60x60cm + 4 ô phân loại\n• Đấu nguồn 5V 20A + cầu chì + tụ\n• Thay dây servo 22AWG chống nhiễu"]
        D67["Ngày 6-7 (11-12/12)\n• Hiệu chuẩn 4 góc khay C1-C4\n• Code & test Pick-and-Place tự động\n• Chạy trọn bộ Demo 3 kịch bản"]
        D12 --> D34 --> D5 --> D67
    end

    subgraph W2["TUẦN 2: DỰ PHÒNG & CHỐT BẢO VỆ (13/12 - 19/12)"]
        D89["Ngày 8-9 (13-14/12)\n• Đệm trễ giao hàng (nếu có)\n• Tinh chỉnh kẹp trụ tròn & tam giác"]
        D1011["Ngày 10-11 (15-16/12)\n• Stress-test 30-50 lượt liên tiếp\n• Test môi trường ồn + nhiệt độ Pi/Servo"]
        D1214["Ngày 12-14 (17-19/12)\n• Quay video demo dự phòng\n• Chốt báo cáo, slide & tổng duyệt"]
        D89 --> D1011 --> D1214
    end

    D67 --> D89
```

---

## 2. Lộ Trình Chi Tiết Từng Ngày

### TUẦN 1 — Hoàn Thành Nhanh Toàn Bộ 3 Trụ Cột (`06/12 → 12/12`)

#### Ngày 1–2 (`06–07/12`) — Ghép Song Song 2 Model AI trên Pi 5 + Chốt Đồ Phần Cứng
- **Trụ cột Model AI & Phần mềm:**
  - Chép `voice_cmd_v1.onnx` + `voice_cmd_v1.json` + `audio_dsp.py` sang Raspberry Pi 5 (`/home/huypham/robot_ai/voice_cmd_v1/`).
  - Cắm micro USB `AB17X` vào Pi 5, kiểm tra tốc độ thực tế (`~2–3 ms/lệnh`) và đo FPS khi chạy song song với `WristSegNet v2`.
  - Xây dựng script hợp nhất **`pi_robot_ai.py`**: 3 luồng độc lập (**Vision 25 FPS** + **Voice VAD/PTT** + **UART2 STM32**).
  - Test trực tiếp trên robot hiện tại (tải nhẹ từng khớp): nói *"Quay sang trái / phải"*, *"Mở / Đóng kẹp"*, *"Gắp chữ nhật xanh dương"* (camera khóa mục tiêu & xoay đế bám), *"Robot dừng lại"* (ngắt khẩn).
- **Trụ cột Phần cứng:**
  - Đặt mua ngay các món còn thiếu (nếu chưa mua): tấm đế `60×60 cm` (`mica 8 mm` đen/xám nhám hoặc `MDF 12–15 mm`), dây nối dài servo `22AWG`, dây nguồn `16AWG`, dây AC 220V, cầu chì `10A`, tụ `1000 µF / 16V`, đệm cao su kẹp, trụ đồng `M2.5/M3`.
- **Tiêu chí đạt (Done):** Pi 5 chạy song song 2 AI không tụt FPS (`≥ 22 FPS`), nhận lệnh giọng nói qua mic USB ổn định và điều khiển khớp đế/kẹp qua STM32 thành công.

---

#### Ngày 3–4 (`08–09/12`) — Hoàn Thiện Phần MÔ PHỎNG 3D + Số Liệu Báo Cáo AI
*(Làm trọn vẹn trên laptop, không bị phụ thuộc tiến độ giao hàng phần cứng!)*
- **Trụ cột Mô phỏng (chọn 1 trong 3 hướng ở Mục 3 bên dưới):**
  - Dựng mô hình cánh tay **6-DOF đúng kích thước khâu cơ khí thật** đặt trên bàn làm việc **`60 × 60 cm`** (đủ khay gắp `24×16 cm`, 4 mốc `C1–C4`, 4 ô phân loại `9×9 cm` và các khối hình 3D đủ màu).
  - Cài đặt **Động học thuận (Forward Kinematics — bảng DH)** và **Động học nghịch (Inverse Kinematics)** + kiểm tra giới hạn khớp (`0–180°`) và quỹ đạo nội suy mượt (tránh va chạm bàn).
  - Kết nối chế độ **Mô phỏng tương tác / Digital Twin**:
    - *Chế độ Offline:* Nhập lệnh hoặc nói trực tiếp vào micro laptop (`VoiceCmdNet`) → cánh tay 3D tự tính IK, vươn tới gắp đúng khối và thả đúng ô phân loại!
    - *Chế độ Live Twin (điểm cộng lớn):* Nhận góc 6 khớp từ Pi 5/STM32 để cánh tay 3D di chuyển song song theo robot thật.
- **Trụ cột Model AI (tài liệu khoa học):**
  - Chạy script xuất bảng & biểu đồ chuẩn báo cáo: **Confusion Matrix**, **F1-score từng lớp**, **đường cong Loss/Accuracy**, **so sánh tốc độ CPU Pi 5 khi chạy 1 AI vs 2 AI song song**.
- **Tiêu chí đạt (Done):** Chạy mượt mô phỏng 3D gắp–thả đủ 4 hình khối, có bảng thông số DH + biểu đồ quỹ đạo góc khớp và bộ biểu đồ đánh giá 2 model AI.

---

#### Ngày 5 (`10/12`) — Lắp Ráp Phần Cứng Lên Bệ `60 × 60 cm` & Nguồn `5V 20A`
- **Trụ cột Phần cứng:**
  - In/đánh dấu vị trí từ bản vẽ [vung_lam_viec_60x60cm.png](file:///D:/wrist_seg_v2/vung_lam_viec_60x60cm.png) lên mặt đế `60×60 cm`, dán decal đen/xám nhám vùng khay gắp, gắn 4 ô phân loại và 4 chân đệm cao su.
  - Bắt chặt đế robot (lót long đền bản rộng), lắp nổi Pi 5 + STM32 + PCA9685 trên trụ đồng ở khoang sau.
  - Thay toàn bộ dây servo hàn cũ bằng **dây nối dài đúc sẵn `22AWG`**, bọc gọn cùng cáp CSI camera dọc thân cánh tay.
  - Hàn/lắp tụ `1000 µF` lên mạch PCA9685, đấu nguồn **`5V 20A`** qua **cầu chì `10A` + công tắc ngắt nhanh** vào cọc `V+/GND` của PCA9685 (dây `16AWG`, nối chung mass điểm sao với STM32/Pi 5).
  - Dán cao su chống trượt lên 2 má ngàm kẹp.
- **Tiêu chí đạt (Done):** Test chạy đồng thời cả 6 khớp bằng tay cầm PS2 và bàn phím — **không sụt áp, không reset STM32, không rung giật nhiễu PWM**.

---

#### Ngày 6 (`11/12`) — Hiệu Chuẩn Không Gian (`C1–C4`) & Gắp–Thả Tự Động
- **Trụ cột Tích hợp Phần cứng ↔ AI:**
  - Chạy tool hiệu chuẩn **`calibrate_robot.py`**: dùng bàn phím/PS2 đưa đầu kẹp tới đúng:
    1. Tư thế quan sát toàn khay (`OBSERVE`),
    2. 4 điểm mốc góc khay (`C1, C2, C3, C4`) ở độ cao gắp,
    3. Vị trí thả của 4 ô phân loại (`Vuông`, `Tam giác`, `Trụ tròn`, `Chữ nhật`),
    4. Góc mở kẹp & góc đóng kẹp an toàn (không kẹt tải MG90S).
  - Tích hợp máy trạng thái **Pick & Place** vào `pi_robot_ai.py`:
    `OBSERVE → LOCK TARGET → PRE-GRASP → DESCEND → GRIP → LIFT → MOVE TO BIN → RELEASE → OBSERVE`
  - Dùng nội suy song tuyến từ 4 góc `C1–C4` kết hợp tinh chỉnh lệch tâm bằng camera cổ tay (Visual Servoing) để kẹp trúng tâm khối.
- **Tiêu chí đạt (Done):** Robot tự gắp trúng và thả đúng ô cho cả 4 loại hình khối đặt ở vị trí bất kỳ trên khay.

---

#### Ngày 7 (`12/12`) — **MỐC HOÀN THÀNH NHANH (1 TUẦN): FULL DEMO**
- Chạy nghiệm thu trọn vẹn **4 kịch bản trình diễn hội đồng**:
  1. **Gắp chỉ định bằng giọng nói:** *"Gắp khối chữ nhật xanh dương"*, *"Gắp trụ tròn xanh lá"*, *"Gắp tam giác màu trắng"*...
  2. **Phân loại tự động toàn khay:** *"Robot phân loại tất cả"* (đặt 4–6 khối hỗn hợp → tự phân loại sạch vào 4 ô).
  3. **Điều khiển trực tiếp 6 khớp bằng giọng nói:** *"Quay sang trái / phải"*, *"Nâng lên / Hạ xuống"*, *"Vươn ra / Thu lại"*, *"Mở / Đóng kẹp"*, *"Về vị trí gốc"*.
  4. **An toàn khẩn cấp:** Nói *"Robot dừng lại"* hoặc bấm `SELECT` trên tay cầm PS2 → dừng lập tức.

---

### TUẦN 2 — Dự Phòng, Tinh Chỉnh Độ Ổn Định & Bảo Vệ (`13/12 → 19/12`)

| Giai đoạn | Công việc trọng tâm |
|---|---|
| **Ngày 8–9 (`13–14/12`)** | • Thời gian dự phòng nếu nguồn `5V 20A` hoặc tấm `60×60 cm` giao trễ 2–3 ngày.<br>• Tinh chỉnh riêng độ mở/lực kẹp và độ cao hạ tay cho 2 khối khó nhất (**trụ tròn** dễ lăn và **tam giác** có cạnh nghiêng). |
| **Ngày 10–11 (`15–16/12`)** | • **Stress-test 30–50 lượt gắp liên tiếp:** đo tỉ lệ thành công thực tế (mục tiêu `≥ 90%`), kiểm tra nhiệt độ Pi 5 & 3 servo `MG996R`.<br>• Test nhận diện giọng nói trong môi trường ồn (bật nhạc/tiếng nói chuyện xung quanh) để chọn ngưỡng `min_conf` tối ưu + kiểm tra nút **Push-to-Talk** dự phòng cho hội trường đông người.<br>• Test đồng bộ **Mô phỏng 3D Digital Twin** chạy song song với cánh tay thật. |
| **Ngày 12–13 (`17–18/12`)** | • Quay **video demo chất lượng cao** (góc toàn cảnh bàn robot + ghi màn hình camera AI & mô phỏng 3D) để dự phòng nếu hôm bảo vệ có sự cố bất khả kháng.<br>• Hoàn thiện báo cáo đồ án (chèn kiến trúc 2 mạng tự build, bảng DH động học, bảng thông số thực nghiệm) và Slide thuyết trình. |
| **Ngày 14 (`19/12`)** | • **MỐC CHẬM NHẤT (2 TUẦN):** Tổng duyệt thuyết trình + chạy thử toàn hệ thống, chuẩn bị sẵn hộp đồ dự phòng (`1× MG996R`, `1× MG90S`, cầu chì `10A`, pin PS2 mới, băng dính/tua-vít). |

---

## 3. Lựa Chọn Công Cụ Cho Trụ Cột "MÔ PHỎNG"

Để làm xong nhanh trong **Ngày 3–4** và đạt điểm tối đa trước hội đồng, bạn chọn 1 trong 3 hướng sau:

| Phương án | Ưu điểm nổi bật | Thời gian dựng | Phù hợp khi |
|---|---|---:|---|
| **A. Web 3D Digital Twin (`Three.js` + Python IK)** *(Khuyên dùng)* | Cực đẹp, mở trực tiếp trên trình duyệt không cần cài nặng; nối trực tiếp `VoiceCmdNet` để **nói vào mic → robot 3D tự gắp thả ngay**, lại chiếu song song góc robot thật cực ấn tượng | ~1 ngày | Bạn muốn demo mượt, trực quan, gắn chặt với hệ thống AI hiện tại |
| **B. `PyBullet` (Python Physics Simulator)** | Có **vật lý thật** (trọng lực, ma sát ngàm kẹp, khối gỗ đổ/lăn thật), xuất được mô hình URDF chuẩn robot học | ~1.5 ngày | Hội đồng muốn xem mô phỏng động lực học & tiếp xúc vật lý thật |
| **C. MATLAB / Simulink (Robotics System Toolbox)** | Chuẩn học thuật kinh điển (bảng DH, đồ thị góc/vận tốc/gia tốc khớp, vùng làm việc 3D) | ~1.5 ngày | Giảng viên hướng dẫn yêu cầu bắt buộc nộp file `.m` / `.slx` MATLAB |

---

## 4. Checklist Nghiệm Thu Cuối Cùng (3 Trụ Cột)

- [ ] **Model AI:** 2 model tự build (`WristSegNet v2` + `VoiceCmdNet v1`) chạy song song trên Pi 5 (`≥ 22 FPS` vision + `~2–3 ms` voice), kèm đầy đủ biểu đồ đánh giá.
- [ ] **Phần cứng:** Bệ `60×60 cm` chắc chắn, nguồn `5V 20A` + cầu chì `10A` + dây `22AWG` chạy 6 khớp mượt không nhiễu, gắp–phân loại thành công cả 4 hình khối.
- [ ] **Mô phỏng:** Mô hình 6-DOF đúng kích thước + động học thuận/nghịch (FK/IK) + quỹ đạo gắp thả 4 ô + đồng bộ được với giọng nói/robot thật.
