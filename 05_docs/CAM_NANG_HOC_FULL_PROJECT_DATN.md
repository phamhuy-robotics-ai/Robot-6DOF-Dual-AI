# CẨM NANG HỌC FULL PROJECT ĐỒ ÁN TỐT NGHIỆP: CÁNH TAY ROBOT 6-DOF DUAL-AI

> **Mục tiêu tài liệu:** Giúp bạn nắm chắc **100% toàn bộ đồ án từ mạch điện, cơ khí, STM32, AI Thị giác, AI Giọng nói, Động học, Điều khiển học thuật đến Web App & Unity 3D** — hiểu bản chất từng dòng code mình làm và tự tin trả lời mọi câu hỏi phản biện của Hội đồng.

![Sơ đồ khối kiến trúc điều khiển phân tầng vòng kín](./figures_datn/fig04_hierarchical_closed_loop_architecture.png)

---

## PHẦN 1: TỔNG QUAN KIẾN TRÚC HỆ THỐNG (NHÌN BỨC TRANH LỚN)

### 1.1. Ý tưởng cốt lõi của đề tài
Xây dựng một **cánh tay robot 6 bậc tự do (6-DOF, mẫu *Fabri Creator Brazo 4.0*)** có khả năng **nhìn bằng camera cổ tay** và **nghe lệnh tiếng Việt 100% ngoại tuyến (Offline, không cần Internet/Cloud)** để tự động nhận dạng, bám mục tiêu và gắp phân loại các khối gỗ theo **hình dạng** (`Vuông`, `Tam giác`, `Trụ tròn`, `Chữ nhật`) và **màu sắc** (`Đỏ`, `Vàng`, `Xanh lá`, `Xanh dương`, `Trắng`).

### 1.2. Tại sao phải tách thành 2 bộ não: Raspberry Pi 5 + STM32F103C8T6?
Đây là câu hội đồng **rất hay hỏi** — câu trả lời cực kỳ thuyết phục:
* **Raspberry Pi 5 (Tầng trí tuệ & điều khiển cấp cao – Linux):**
  * Rất mạnh về CPU (`ARM Cortex-A76 4 nhân`) để chạy song song **2 mạng nơ-ron sâu ONNX** (`WristSegNet v2` ~40 FPS + `VoiceCmdNet v1` ~2.5 ms), tính Động học thuận/nghịch, Lọc Kalman 2D, Suy diễn mờ Fuzzy-PID 49 luật, Nội suy TPS và phát Web Server/PWA.
  * **Nhược điểm của Linux:** Không phải hệ điều hành thời gian thực cứng (*Hard Real-Time*), dễ bị giật xung PWM nếu tự tạo xung trực tiếp cho 6 servo.
* **STM32F103C8T6 + PCA9685 (Tầng chấp hành thời gian thực – Bare-metal 50 Hz):**
  * Chuyên lo điều khiển phần cứng thời gian thực chuẩn chu kỳ **`20 ms` (`50 Hz`)**, xuất xung PWM phần cứng qua IC `PCA9685` (12-bit chính xác, không rung giật), đọc tay cầm **PS2** trực tiếp không cần Pi, khóa cứng giới hạn góc an toàn và tự ngắt lực (`Auto-OFF`) bảo vệ servo.
* **Cầu nối giữa 2 tầng:** Giao tiếp **UART2 (`115200 bps, 8N1`)** qua giao thức ASCII rõ ràng (`PING`, `STATUS`, `ALL`, `SPEED`, `LIMIT`, `STOP`, `OFF`).

---

## PHẦN 2: PHẦN CỨNG CƠ KHÍ, ĐIỆN – ĐIỆN TỬ & MẠCH PCB REV P2.1

### 2.1. Kết cấu cơ khí 6-DOF (*Fabri Creator Brazo 4.0*)
Cấu hình chuỗi động học **Y – P – P – R – P + Gripper** (5 khớp định vị/định hướng + 1 kẹp):
* `J1` (Kênh `CH0` – `MG996R`): Xoay đế (*Base Yaw*), chiều cao đế $L_1 = 150\text{ mm}$.
* `J2` (Kênh `CH1` – `MG996R`): Khớp vai (*Shoulder Pitch*), chiều dài cánh tay trên $L_2 = 160\text{ mm}$.
* `J3` (Kênh `CH2` – `MG996R`): Khớp khuỷu (*Elbow Pitch*), chiều dài cẳng tay $L_3 = 110\text{ mm}$.
* `J4` (Kênh `CH5` – `MG996R`): Xoay cẳng tay (*Forearm Roll*).
* `J5` (Kênh `CH10` – `MG996R`): Gập cổ tay (*Wrist Pitch*), khoảng cách từ `J5` đến tâm kẹp **TCP** là $L_{45} = 120\text{ mm}$.
* `J6` (Kênh `CH15` – `MG90S`): Ngàm kẹp song song 4 thanh truyền + bánh răng, độ mở tối đa `60 mm`.

### 2.2. Hệ thống nguồn điện & Mạch Carrier PCB tự thiết kế (`Rev P2.1`, `100×90 mm`)
* **Tách riêng nhánh nguồn động lực & nguồn logic (rất quan trọng!):**
  * **Nguồn động lực Servo:** Nguồn tổ ong **`5V – 20A`** đi qua giắc chịu dòng lớn **`XT60`** cấp riêng cho đường `V+` của `PCA9685` và 6 servo (`5× MG996R` lúc khởi động có thể rút đỉnh `8–12 A`, dùng nguồn nhỏ sẽ bị sụt áp reset mạch).
  * **Nguồn Pi 5:** Adapter riêng `5V – 5A USB-C` để Pi 5 không bao giờ sụt áp khi servo gồng tải.
  * **Đẳng thế GND chung:** Toàn bộ `GND` của Nguồn 5V 20A, STM32, PCA9685 và Pi 5 đều nối chung 1 điểm chuẩn để tín hiệu UART/I2C/PWM không bị nhiễu.
  * **Tụ điện lọc nguồn** trên đường `5V Servo` giúp hấp thụ xung dòng khởi động đột ngột.

### 2.3. Sơ đồ đấu nối chân chuẩn (Học thuộc bảng này để hỏi chân nào trả lời ngay chân đó!)

| Module | Kết nối với | Chân vật lý cụ thể | Giao thức / Chức năng |
| :--- | :--- | :--- | :--- |
| **PCA9685 (16-ch PWM)** | STM32F103 | `PB6` (SCL), `PB7` (SDA), `PB0` (OE mức thấp), địa chỉ `0x40` | I2C1 `100 kHz`, xuất PWM `50 Hz` (`500–2500 µs`) |
| **Tay cầm PS2 Receiver** | STM32F103 | `PB12` (ATT/CS), `PB13` (CLK), `PB14` (DAT + Pull-up), `PB15` (CMD) | SPI mềm Mode 3 (`~31 kHz`) |
| **Raspberry Pi 5 ↔ STM32** | UART2 | STM32 `PA2` (TX) ↔ Pi `GPIO15` (RX), STM32 `PA3` (RX) ↔ Pi `GPIO14` (TX), `GND` chung | UART `/dev/ttyAMA0`, `115200 bps 8N1` |
| **Camera OV5647** | Raspberry Pi 5 | Cổng CSI `CAM0` (cáp dẹt 22-pin ↔ 15-pin), gắn cổ tay (*Eye-in-Hand*) | MIPI CSI-2, `640×480 @ 30 FPS`, xoay 180° |
| **Loa I2S MAX98357A (`4Ω 3W`)** | Raspberry Pi 5 | `VIN→Pin 2 (5V)`, `GND→Pin 6`, `BCLK→GPIO18 (Pin 12)`, `LRC→GPIO19 (Pin 35)`, `DIN→GPIO21 (Pin 40)` | I2S DAC (`dtoverlay=max98357a`) |
| **USB Micro** | Raspberry Pi 5 | Cổng USB Pi 5 (`ALSA plughw:3,0`) | Thu âm `16 kHz, 16-bit mono` |

---

## PHẦN 3: FIRMWARE NHÚNG STM32F103C8T6 (`main.c`)

Mã nguồn: `03_stm32_firmware/PS2_Robot_F103/Core/Src/main.c` (biên dịch Keil MDK-ARM).

### 3.1. Các cơ chế an toàn & thông minh trên STM32
1. **Khởi động mềm lệch pha (*Staggered Soft-Arm*):** Khi bật điện hoặc cấp lực, STM32 bật lần lượt từng khớp cách nhau `20–80 ms` thay vì bật cùng lúc 6 servo → triệt tiêu xung dòng khởi động gây sụt áp.
2. **Nội suy mượt mỗi `20 ms` (`servo_motion_step`):** Mỗi chu kỳ `50 Hz`, góc hiện tại `cur_angle[i]` chỉ nhích tối đa `uart_step_deg` (`SPEED = 3°/20ms = 150°/s`) về `goal_angle[i]` → cánh tay đi êm, không giật.
3. **Lá chắn khóa góc phần cứng (`LIMIT`) & Watchdog `Auto-OFF` (`IDLEOFF`):** Chặn cứng mọi góc vượt `[joint_min, joint_max]` và tự ngắt xung `FULL_OFF` trên PCA9685 khi không có thao tác sau `60–90 s` để servo không bao giờ bị nóng cháy cuộn dây.
4. **Hợp nhất Tay cầm PS2 + UART2 không xung đột:**
   * Khi Pi 5 gửi lệnh UART, STM32 tự động nhường quyền (`ps2_armed = 0`).
   * Bấm **`START`** trên tay cầm PS2 bất cứ lúc nào để lấy lại quyền điều khiển tay (tự lấy tâm nghỉ của 4 trục analog, hỗ trợ cả chế độ Analog `0x73` lẫn dự phòng nút bấm Digital `0x41`); bấm **`SELECT`** để thả lực khẩn cấp (`OFF`).
5. **Mã đèn LED xanh `PC13` giúp chẩn đoán nhanh tại chỗ:**
   * *Nháy rất nhanh (`80 ms`):* Lỗi I2C / mất nguồn `PCA9685`.
   * *Chớp ngắn 1 nhịp/giây:* Chưa thấy receiver PS2.
   * *Nháy đều `0.5 s`:* PS2 đã kết nối, đang chờ bấm `START` (hoặc chờ lệnh Pi 5).
   * *Sáng đứng:* Đang hoạt động / đã `ARM`.

---

## PHẦN 4: TRÍ TUỆ NHÂN TẠO THỊ GIÁC (`WristSegNet v2`)

Mã nguồn: `04_pi5_deploy/pi_wrist_live.py`, `postprocess.py`, `wrist_seg_v2.onnx`.

### 4.1. Kiến trúc & Điểm đóng góp riêng (Không dùng YOLO có sẵn!)
* **Loại mô hình:** Mạng phân đoạn thực thể nhẹ (*Lightweight Anchor-Free Instance Segmentation* kiểu YOLACT/Prototype-based) do chính đồ án thiết kế, thu thập bộ dữ liệu ảnh từ chính camera cổ tay `OV5647` và **huấn luyện từ đầu (*from scratch*)** bằng PyTorch, sau đó xuất sang **`ONNX Runtime`** chạy thuần CPU Raspberry Pi 5.
* **Đầu vào:** Ảnh `640×480` resize về **`320×240`** (chuẩn hóa float32).
* **4 đầu ra của mạng ONNX:** `scores` (xác suất 4 lớp hình dạng), `boxes` (khung bao), `coeffs` (hệ số tổ hợp tuyến tính mặt nạ), `protos` (bản đồ đặc trưng nguyên mẫu `80×60`).
* **Tốc độ thực tế trên Pi 5:** Chỉ **~22–26 ms/khung hình (`~38–44 FPS`)** trên 2 luồng CPU.

### 4.2. Chuỗi hậu xử lý thông minh trong `postprocess.py` (~1.5 ms)
1. **NMS & Tái tạo mặt nạ (`mask`):** Nhân tổ hợp tuyến tính `coeffs × protos` để thu được mặt nạ pixel chính xác của từng khối gỗ, kèm làm mượt đường biên bằng nội suy `bicubic` + bộ lọc 1D vòng tròn.
2. **Phân loại màu sắc HSV hiệu chuẩn riêng cho cảm biến OV5647 (`classify_hsv_colors`):**
   * Thực hiện phép co mặt nạ (`cv2.erode`) để bỏ viền nền gỗ, sau đó bỏ phiếu đa số trong không gian màu `HSV` cho 5 màu (`Đỏ`, `Vàng`, `Xanh lá`, `Xanh dương`, `Trắng`).
   * *Ưu điểm:* Tách riêng bài toán học Hình dạng (mạng CNN) và Màu sắc (HSV) giúp nhận diện đúng mọi tổ hợp Hình × Màu mà không cần nhân số lớp mạng lên 20 lần.
3. **Trích xuất điểm gắp an toàn nhất (`cv2.distanceTransform`):**
   * Tính bản đồ khoảng cách Euclidean từ mọi pixel bên trong mặt nạ ra tới mép vật; điểm có giá trị lớn nhất chính là **tâm đường tròn nội tiếp lớn nhất (`grip_pixel`)** — đảm bảo điểm đặt kẹp luôn nằm sâu trong phần thịt chắc nhất của khối (đặc biệt hiệu quả với hình tam giác, không bị lệch ra góc nhọn!).
4. **Phân tích hướng & phát hiện khối nằm ngang (`cv2.minAreaRect`):**
   * Tìm hình chữ nhật bao nhỏ nhất quanh đường viền vật để trích xuất tâm hình học `rect_center`, chiều dài/rộng (`long_px, short_px`), tỷ lệ dài rộng `aspect_ratio` và **góc trục hẹp nhất (`grasp_angle_deg`)**.
   * Nếu `aspect_ratio >= 1.25` và `|grasp_angle_deg| >= 48°`, hệ thống lập tức gắn cờ **`[NGANG]` (`lying_horizontal = True`)** để bộ hoạch định tư thế gắp tự điều chỉnh cách tiếp cận!
5. **Lọc nhiễu thông minh:**
   * Bỏ qua các vòng tròn phân loại in sẵn ở mép trái/phải ảnh (`is_edge_drop_circle`).
   * Trước khi gắp, lấy **trung vị 5 khung hình liên tiếp** (`_sample_stable_target`) để loại bỏ nhiễu nhảy đơn khung.

---

## PHẦN 5: TRÍ TUỆ NHÂN TẠO GIỌNG NÓI (`VoiceCmdNet v1`) & LOA PHẢN HỒI

Mã nguồn: `04_pi5_deploy/audio_dsp.py`, `pi_voice_live.py`, `voice_cmd_v1.onnx`, `Cai_Va_Test_Loa_MAX98357A.sh`.

### 5.1. Xử lý tín hiệu âm thanh thuần NumPy (`audio_dsp.py`)
* Thu âm từ USB Mic ở tần số **`16 kHz, 16-bit mono`**, cửa sổ lệnh **`2.5 giây`** (`40.000 mẫu`).
* **Lọc tăng cường tần số cao (*Pre-emphasis*, $\alpha = 0.97$):** $y[n] = x[n] - 0.97 x[n-1]$ giúp làm nổi bật các phụ âm gió đặc trưng tiếng Việt (`s`, `x`, `tr`, `ch`, `th`).
* **Biến đổi STFT & Băng lọc Mel:** Khung `25 ms` (`400 mẫu`), bước nhảy `10 ms` (`160 mẫu`), `N_FFT = 512`, `64` dải tần Mel (`80 Hz – 7600 Hz`) → tạo ảnh phổ **Log-Mel Spectrogram kích thước `(1, 64, 251)`** hoàn toàn bằng NumPy (không cần cài `librosa`/`torchaudio` nặng nề trên Pi).

### 5.2. Mạng CNN đa đầu ra (*Multi-Head Speech CNN*)
* Mạng `VoiceCmdNet v1` (~478 KB ONNX, suy luận chỉ **~2.5 ms**) nhận ảnh Log-Mel và đồng thời dự đoán **3 đầu ra**:
  1. `intent` (13 lớp: 12 lệnh điều khiển + 1 lớp `nhieu_nen` để bác bỏ tiếng ồn/nói chuyện thường).
  2. `shape` (5 lớp: `none` + 4 hình).
  3. `color` (6 lớp: `none` + 5 màu).
* **Kiểm tra hợp lệ miền vật lý (`VALID_BLOCK_PAIRS`):** Tự loại các tổ hợp không tồn tại trong bộ khối thực tế (ví dụ *"khối vuông màu xanh dương"*) và lọc ngưỡng tin cậy `min_confidence = 0.65`.

### 5.3. Tự nghe rảnh tay 24/7 (`VAD`) & Khóa bán song công chống vọng (*Half-Duplex*)
* Micro luôn đọc vòng đệm (*ring buffer*) mỗi `100 ms` và tự đo độ ồn nền `floor_rms` lúc khởi động để đặt ngưỡng kích hoạt thích nghi: `trigger_rms = max(0.025, 2.5 × floor_rms)`.
* Khi giọng nói vượt ngưỡng (hoặc người dùng bấm nút PTT), hệ thống tự gom đủ `2.5 s` và gọi ONNX phân loại.
* **Khóa chống vọng (*Half-Duplex Mute*):** Trong suốt lúc loa `MAX98357A` đang phát câu trả lời tiếng Việt (`voice_clips/*.wav`) cộng thêm `0.45 s` đuôi vang, bộ nhận diện `VAD` tạm khóa để robot **không bao giờ tự nghe nhầm tiếng nói của chính mình**.

---

## PHẦN 6: ĐỘNG HỌC ROBOT 6-DOF & HIỆU CHUẨN THỊ GIÁC LAI

Mã nguồn: `04_pi5_deploy/kinematics_control.py`, `pi_robot_ai.py`. *(Xem công thức ma trận đầy đủ tại [CO_SO_LY_THUYET_DONG_HOC_VA_DIEU_KHIEN.md](file:///D:/Robot_6DOF_AI/05_docs/CO_SO_LY_THUYET_DONG_HOC_VA_DIEU_KHIEN.md)).*

### 6.1. Động học Thuận Denavit–Hartenberg (Standard DH) & Chỉ số Yoshikawa
* **Bản chất dễ nhớ:** Cho trước 6 góc khớp hiện tại $[S_1..S_6]$, ta đổi sang góc động học $[q_1..q_5]$ rồi nhân liên tiếp 5 ma trận biến đổi thuần nhất $4 \times 4$:
  $$T_0^{\text{TCP}}(\mathbf{q}) = A_1(q_1)\,A_2(q_2)\,A_3(q_3)\,R_x(q_4)\,A_5(q_5)$$
  Cột cuối của ma trận cho ngay tọa độ thực $(X, Y, Z)$ của tâm kẹp tính bằng milimet so với tâm đế robot!
* **Chỉ số khả năng thao tác Yoshikawa:** $w(\mathbf{q}) = \sqrt{\det(J_v J_v^T)}$. Khi cánh tay duỗi quá thẳng (gần điểm kỳ dị *Singularity*), $w(\mathbf{q}) \to 0$ và Web App tự cảnh báo để tránh mất bậc tự do.

### 6.2. Động học Nghịch 2 Giai đoạn (Giải tích + Tinh chỉnh Jacobian DLS)
* **Bản chất dễ nhớ:** Ngược lại — muốn đưa đầu kẹp tới tọa độ Đề-các $(X, Y, Z)$ với góc chúi $\phi$, phải tìm góc 6 khớp:
  1. **Giai đoạn 1 (Tách biến hình học giải tích):** Tính ngay góc đế $q_1 = \text{atan2}(Y, X)$, lùi từ TCP về tâm cổ tay `J5` $(r_w, z_w)$, rồi dùng **định lý cosin** cho tam giác 2 khâu $(L_2, L_3)$ chọn nhánh **khuỷu nâng cao (*Elbow-Up*)** để thân tay không va thành khay gỗ.
  2. **Giai đoạn 2 (Tinh chỉnh lặp Levenberg–Marquardt DLS):** Lặp 5 bước $\Delta\mathbf{q} = J_v^T(J_v J_v^T + \lambda^2 I)^{-1}\mathbf{e}_p$ giúp hội tụ chính xác `< 0.05 mm` và không bao giờ nổ ma trận gần điểm kỳ dị.

### 6.3. Tại sao khi gắp bằng Camera phải dùng Hiệu chuẩn Lai `Homography + Thin-Plate Spline (TPS)`?
* **Vấn đề thực tế trên phần cứng giá rẻ:** Khung in 3D có độ võng đàn hồi, servo RC có độ rơ bánh răng `~2°`, camera cổ tay nhìn xiên `45°` gây thị sai độ cao, và khớp đế `J1` quét theo **cung tròn tọa độ cực** chứ không đi thẳng theo hình chữ nhật của khay gỗ!
* **Giải pháp 2 bước cực chuẩn:**
  1. **Biến đổi phối cảnh (*Projective Homography* $H_{3\times3}$):** Chiếu điểm ảnh $(g_x, g_y)$ từ 4 góc khay `C1–C4` về tọa độ chuẩn hóa $(u, v) \in [0, 1]^2$.
  2. **Nội suy Mặt mỏng điều chuẩn (*Thin-Plate Spline – TPS*):** Thêm 1–3 điểm mẫu thật ở giữa khay (tổng 5–7 điểm) giúp học trực tiếp bề mặt cong phi tuyến của cánh tay thực. Kết quả: **giảm sai số vị trí giữa khay từ `16.6 – 29.5 mm` xuống còn `3.0 – 4.4 mm`!**

![So sánh độ chính xác TPS và Bilinear](./figures_datn/fig02_tps_vs_bilinear_accuracy.png)

### 6.4. Cơ chế Khử rơ răng 1 chiều khi về `OBSERVE` (`_move_to_observe_canonical`)
* Nếu thả vật ở ô bên trái rồi quay về `OBSERVE`, bánh răng tì bên trái; thả ô bên phải quay về thì tì bên phải → camera bị lệch `30–60 px`!
* **Giải pháp:** Mọi lần quay về `OBSERVE` đều tự động nhấc cao vai `J2`, đi tới **điểm neo chuẩn cao hơn `OBSERVE`** (`+6° J1, +8° J2, +6° J3, +6° J5`), rồi **hạ dứt khoát 1 chiều** vào `OBSERVE` → khung xanh camera trùng khít 100% mọi lần!

---

## PHẦN 7: ĐIỀU KHIỂN HỌC THUẬT & HOẠCH ĐỊNH GẮP THÔNG MINH

### 7.1. Bộ lọc Kalman 2D Vận tốc không đổi (`KalmanTargetTracker2D`)
* **Vai trò:** Lọc nhiễu rung tâm ảnh từ camera, ước lượng vận tốc di chuyển $[v_x, v_y]$ của khối vật, **bù trước độ trễ truyền thông `22 ms`** và tự dự đoán giữ mục tiêu khi bị che khuất thoáng qua `1–2` khung hình.

### 7.2. So sánh 3 Thuật toán Điều khiển Bám Thị giác Vòng kín (IBVS)
Người dùng có thể chuyển đổi trực tiếp ngay trên Web App để so sánh `RMSE`, `Sai số xác lập (Ess)`, `Độ vọt lố (%)` và `Thời gian xác lập (Ts)`:

| Bộ điều khiển | Bản chất toán học | Ưu điểm nổi bật trên robot thật |
| :--- | :--- | :--- |
| **1. PID Kinh điển** | $u = K_p e + K_i I_{\text{clip}} + K_d D_{\text{LPF}}$ (có Deadband + Anti-Windup) | Đơn giản, làm mốc chuẩn (*Baseline*) để so sánh định lượng |
| **2. Fuzzy-PID Tự chỉnh 49 luật (Mamdani)** *(Mặc định)* | Dùng 7×7 = 49 luật mờ từ $(E, EC)$ tự chỉnh trực tuyến $K_p(k), K_i(k), K_d(k)$ | **Thông minh nhất:** Xa tâm thì tăng $K_p$ bám nhanh, gần tâm thì giảm $K_p$ + tăng $K_d$ để **không vọt lố**, tăng nhẹ $K_i$ để thắng ma sát tĩnh! |
| **3. Trượt Động học Lyapunov (KSMC)** | Mặt trượt $s = e + \lambda \int e\,dt$, luật $u = u_{\max}\text{sat}(s/\Phi) + K_d D_f$ | **Bền vững nhất:** Chứng minh ổn định chặt bằng hàm Lyapunov $V=\frac{1}{2}s^2$, lớp biên $\Phi$ triệt rung hộp số (*chattering*) |

![Mặt luật mờ Mamdani 49 luật và đáp ứng 3 bộ điều khiển](./figures_datn/fig03_fuzzy_pid_surface_and_step_response.png)

### 7.3. Quỹ đạo Đa thức Bậc 5 Cực tiểu Độ giật (*Minimum-Jerk Quintic*)
* Công thức chuẩn hóa: $s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$ ($\tau = t/T \in [0, 1]$).
* Đảm bảo **vận tốc và gia tốc tại điểm đầu và điểm cuối đều bằng `0`** → cánh tay khởi hành êm, không làm rung khung nhựa in 3D, cả 6 khớp về đích đồng thời. Đồng thời lược bỏ các bước bò `< 4°` ở đuôi quỹ đạo để thắng ma sát tĩnh của servo analog `MG996R`, và riêng bước đóng/mở kẹp `J6` chạy trực tiếp hết lực kèm **`✊ Siết thêm (8°–12°)`** để kẹp chặt không trượt.

![So sánh quỹ đạo bậc 5 Quintic và tuyến tính](./figures_datn/fig01_quintic_vs_linear_trajectory.png)

### 7.4. Hoạch định Tư thế Gắp Khả thi 3 Tầng & Kiểm chứng Vòng kín (`plan_feasible_grasp_pose`)
Sau mỗi lần gắp thả, robot quay về `OBSERVE` tự nhìn lại vị trí cũ (vòng kín cấp tác vụ). Nếu phát hiện khối gỗ **vẫn còn trên khay** (đặc biệt với khối dài, tam giác, trụ nằm ngang):
1. **Tầng 1 (Tư thế gắp tối ưu):** Kết hợp tâm nội tiếp + tâm hình học `minAreaRect`, tự căn nghiêng cổ tay `J4` (`±20°` kèm bù `J1`); nếu phát hiện `[NGANG]` thì tự cúi cổ tay `J5 (-5°)` và tăng lực siết `+3°`.
2. **Tầng 2 (Tư thế dự phòng #2):** Dịch sang tâm hình học `rect_center`, hạ sâu `J2 (-3°)`, cúi gắt `J5 (-6°)`, xoay đổi mặt cổ tay `J4` và siết thêm `+5°`.
3. **Tầng 3 (*Active Pre-Grasp Re-orientation Nudge*):** Nếu khối nằm ngang hoàn toàn quá độ mở ngàm → robot tự động hạ chạm mép khối **gạt nhẹ xoay ~30–45°** về hướng khả thi, quay lên `OBSERVE` chụp lại tư thế mới rồi gắp gọn!

---

## PHẦN 8: WEB APP PWA, UNITY 3D DIGITAL TWIN & 15 CÂU HỎI PHẢN BIỆN

### 8.1. Hệ sinh thái phần mềm
* **Web / PWA nền trắng sáng (`pi_web_app.py` + `web_ui.html`):** Hỗ trợ nhiều điện thoại/laptop kết nối cùng lúc qua **Mã QR**, phân quyền **Khách / Admin PIN (`1234`)**, nút **`🛑 STOP`** luôn mở mọi thiết bị, xuất bảng số liệu thực nghiệm **UTF-8 CSV**, tự khởi động `systemd` + tự phát **Hotspot dự phòng `Robot_6DOF_AI`** nếu lên phòng bảo vệ không có Wi-Fi.
* **Unity 3D Digital Twin (`08_unity_digital_twin` + `RealPi5SyncClient.cs`):** Mô hình 3D chuẩn kích thước thật (`L1=15, L2=16, L3=11, L45=12 cm`, cơ cấu kẹp bánh răng 4 thanh truyền chuẩn), hỗ trợ vừa mô phỏng độc lập vừa bấm 1 nút **`Pi 5 Sync`** để xoay đồng bộ thời gian thực theo 6 khớp robot thật qua `GET /api/state`.

---

### 8.2. Bộ 15 Câu Hỏi – Đáp "Tủ" Phản Biện Hội Đồng ĐATN

1. **Hội đồng: "Đề tài em có điểm gì mới so với các cánh tay robot 6-DOF có sẵn?"**
   > Dạ có 3 điểm đóng góp chính: (1) Em tự thiết kế và huấn luyện từ đầu **2 mô hình AI nhẹ chạy 100% Offline** trên Pi 5 (cả thị giác `WristSegNet v2` ~40 FPS lẫn giọng nói tiếng Việt `VoiceCmdNet v1` 13 lệnh rảnh tay 24/7, không dùng YOLO hay Google Cloud); (2) Tích hợp đầy đủ chuỗi **Động học DH + IK DLS + Hiệu chuẩn TPS + Kalman 2D + so sánh 3 thuật toán điều khiển Fuzzy-PID 49 luật / Trượt Lyapunov KSMC / PID + Gắp thích nghi 3 tầng**; (3) Tự thiết kế **mạch PCB Rev P2.1**, hệ thống Web/PWA đa thiết bị và **Unity 3D Digital Twin** đồng bộ trực tiếp.

2. **"Tại sao em dùng cả Raspberry Pi 5 lẫn STM32F103? Sao không dùng 1 con cho gọn?"**
   > Dạ vì Pi 5 chạy Linux rất mạnh để suy luận 2 mạng Deep Learning ONNX và tính toán ma trận, nhưng Linux không phải hệ điều hành thời gian thực cứng để băm xung PWM ổn định cho 6 servo. STM32F103 + PCA9685 đảm nhiệm tầng chấp hành thời gian thực `50 Hz`, khởi động mềm chống sụt áp, khóa cứng giới hạn góc và hỗ trợ lái tay cầm PS2 độc lập ngay cả khi tắt Pi.

3. **"Tại sao không dùng nguồn 5V 2A hay lấy nguồn từ Pi cấp cho servo?"**
   > Dạ 5 servo `MG996R` có dòng kẹt mỗi con lên tới `2–2.5 A`; khi nhiều khớp cùng khởi động có thể rút dòng đỉnh `8–12 A`. Do đó em tách riêng nguồn tổ ong **`5V – 20A`** qua giắc chịu dòng `XT60` kèm tụ lọc cho tầng công suất servo, nguồn riêng cho Pi 5 và nối chung GND để chống sụt áp reset vi điều khiển.

4. **"Động học thuận và động học nghịch của em chạy theo thuật toán nào, ở đâu?"**
   > Dạ chạy trực tuyến trên Raspberry Pi 5 (`kinematics_control.py`, hiển thị trực tiếp trên Web App) và đồng bộ với Unity 3D. Động học thuận theo chuẩn **Denavit–Hartenberg (DH)** kèm giám sát chỉ số **Yoshikawa $w(\mathbf{q})$** phát hiện kỳ dị; Động học nghịch giải bằng **tách biến hình học giải tích (định lý cosin, ưu tiên nhánh khuỷu nâng cao)** kết hợp 5 bước lặp tinh chỉnh **Jacobian Levenberg–Marquardt (DLS)** đạt sai số `< 0.05 mm`.

5. **"Tại sao khi gắp vật bằng camera em lại kết hợp Homography + Thin-Plate Spline (TPS) thay vì chỉ dùng IK thuần túy?"**
   > Dạ khung in 3D và servo RC giá rẻ có độ rơ bánh răng ~2° và độ võng dưới tải, đồng thời khớp đế `J1` quét theo cung tròn cực trong khi khay gỗ là hình chữ nhật. Nội suy phẳng 4 góc bị sai số tới `17–30 mm` ở giữa khay; khi kết hợp **Homography + TPS (5–7 điểm)**, hệ thống bù trực tiếp độ cong phi tuyến thực tế, hạ sai số xuống còn **`3.0–4.4 mm`**.

6. **"Hệ thống của em là vòng hở hay vòng kín (Feedback)? Thuật toán điều khiển là gì?"**
   > Dạ là hệ **điều khiển phân tầng đóng vòng kép**: (1) Vòng bám mục tiêu thị giác (IBVS) dùng **Bộ lọc Kalman 2D** đầu vào và hỗ trợ so sánh trực tuyến **3 bộ điều khiển**: **Fuzzy-PID 49 luật Mamdani** (điều khiển thông minh), **Trượt động học Lyapunov KSMC** (điều khiển bền vững) và **PID rời rạc**; (2) Vòng gắp thả có **phản hồi thị giác cấp tác vụ** tự quay lại kiểm tra sau gắp và kích hoạt hoạch định gắp lại 3 tầng nếu phát hiện trượt.

7. **"Vì sao em dùng Trượt động học (KSMC) và Fuzzy-PID ở mức vị trí/thị giác mà không làm Computed-Torque hay SMC mức mô-men xoắn?"**
   > Dạ vì chấp hành thực tế là RC Servo `MG996R/MG90S` nhận xung vị trí PWM `50 Hz` qua `PCA9685` — vòng điều khiển dòng điện và mô-men xoắn nằm đóng kín bên trong mạch servo, không có tín hiệu encoder/dòng trả về STM32. Thiết kế điều khiển thông minh/bền vững ở mức **thị giác – động học** kết hợp quỹ đạo bậc 5 là hoàn toàn đúng bản chất vật lý phần cứng.

8. **"Chứng minh ổn định của bộ điều khiển trượt KSMC như thế nào?"**
   > Dạ chọn mặt trượt tích phân $s = e + \lambda\int e\,dt$ ($\lambda > 0$) và hàm ứng viên Lyapunov $V(s) = \frac{1}{2}s^2 > 0$. Với luật tiếp cận $u = u_{\max}\text{sat}(s/\Phi)$, ngoài lớp biên $|s| > \Phi$ ta luôn có $\dot{V} = s\dot{s} \le -\eta|s| < 0$ đảm bảo sai số hội tụ hữu hạn vào dải biên và tiệm cận về 0; hàm bão hòa $\text{sat}(s/\Phi)$ thay cho $\text{sgn}(s)$ giúp triệt tiêu hiện tượng rung hộp số (*chattering*).

9. **"Tại sao phải dùng quỹ đạo đa thức bậc 5 (Quintic) thay vì đi thẳng tuyến tính?"**
   > Dạ nội suy bậc 1 gây bước nhảy vận tốc ở đầu và cuối tạo xung gia tốc lớn làm rung khung nhựa in 3D và dễ rơi khối gỗ. Đa thức bậc 5 $s(\tau)=10\tau^3-15\tau^4+6\tau^5$ đảm bảo cả vận tốc và gia tốc tại $t=0$ và $t=T$ đều bằng 0 (*Minimum-Jerk*), đồng thời các khớp về đích đồng bộ.

10. **"Tại sao em phải thêm cơ chế khử rơ răng 1 chiều khi về tư thế OBSERVE?"**
    > Dạ khi thả vật ở ô bên trái (`J1 ≈ 150°`) so với ô bên phải (`J1 ≈ 20°`), lúc quay thẳng về `OBSERVE` bánh răng servo ăn khớp ở hai má ngược nhau gây sai lệch vị trí camera `3°–5°`. Đưa tay qua một điểm neo cố định cao hơn rồi hạ dứt khoát theo **đúng 1 chiều** giúp triệt tiêu hoàn toàn độ rơ (*backlash*) ở vị trí quan sát.

11. **"Nếu khối gỗ (như hình chữ nhật, tam giác, trụ tròn) nằm ngang không gắp được thì robot xử lý sao?"**
    > Dạ từ mặt nạ phân đoạn của `WristSegNet v2`, thuật toán dùng `cv2.minAreaRect` đo tỷ lệ dài/rộng và góc trục hẹp để nhận biết khối `[NGANG]`. Bộ hoạch định 3 tầng sẽ: (1) căn nghiêng cổ tay `J4` + cúi kẹp + siết thêm; (2) nếu vòng kín báo vẫn trượt thì chuyển sang tư thế dự phòng (tâm hình học + hạ sâu `-3° J2` + đổi góc cổ tay + siết thêm); (3) nếu vẫn kẹt ngang quá độ mở ngàm thì thực hiện **gạt nhẹ mép khối xoay 30–45° (*Active Pre-Grasp Nudge*)**, quan sát lại rồi gắp!

12. **"Mô hình Vision AI của em lấy tâm gắp thế nào? Có hay bị nhầm màu dưới ánh đèn không?"**
    > Dạ `WristSegNet v2` xuất mặt nạ từng khối gỗ, sau đó áp dụng phép biến đổi khoảng cách `cv2.distanceTransform` để lấy tâm đường tròn nội tiếp lớn nhất (an toàn ngay cả với hình tam giác nhọn). Màu sắc được phân loại bằng bỏ phiếu đa số trong không gian HSV trên vùng đã co biên (`erode`) hiệu chuẩn riêng cho cảm biến `OV5647`, kết hợp lọc trung vị 5 khung hình.

13. **"Mô hình giọng nói tiếng Việt hoạt động ra sao khi có tiếng ồn hoặc khi loa robot đang phát?"**
    > Dạ âm thanh `16 kHz / 2.5 s` qua lọc tăng cường phụ âm cao (*Pre-emphasis*) rồi trích xuất ảnh phổ **Log-Mel `64×251`** đưa vào mạng CNN đa đầu ra `VoiceCmdNet v1`. Trong tập huấn luyện em có đưa lớp `nhieu_nen` để bác bỏ tạp âm/nói chuyện thường; đồng thời tích hợp **khóa bán song công (*Half-Duplex*)** tự tắt nghe lúc loa `MAX98357A` đang nói để không tự nghe nhầm tiếng mình.

14. **"Nếu mang robot lên phòng bảo vệ mất Wi-Fi thì điều khiển Web App kiểu gì?"**
    > Dạ em đã viết dịch vụ nền `systemd` kèm kịch bản **Hotspot dự phòng an toàn**: sau khi cấp nguồn 25 giây, nếu Pi 5 không thấy Wi-Fi quen thì tự động phát điểm truy cập Wi-Fi riêng `Robot_6DOF_AI` (`10.42.0.1:8080`), chỉ cần quét mã QR bằng điện thoại hoặc laptop là điều khiển ngay hoàn toàn Offline.

15. **"Hạn chế hiện tại của đồ án và hướng phát triển tiếp theo là gì?"**
    > Dạ hạn chế lớn nhất đến từ phần cứng chi phí thấp dùng RC Servo PWM không có phản hồi góc thực/lực kẹp và cổ tay 5 bậc chưa có trục xoay ngàm độc lập sau khớp gập. Hướng phát triển là nâng cấp lên **Serial Bus Servo / Encoder từ tính + cảm biến lực FSR**, kết hợp **camera chiều sâu RGB-D** để gắp vật 3D chồng đè và ứng dụng **bộ lọc Kalman 2D** đã làm cho bài toán **gắp vật trên băng tải chuyển động**.
