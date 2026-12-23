# LỘ TRÌNH HỌC TOÀN BỘ DỰ ÁN ROBOT 6-DOF DUAL-AI (TỪ A → Z ĐỂ BẢO VỆ ĐỒ ÁN TỐT NGHIỆP)

Lộ trình này được thiết kế **không giới hạn thời gian**, chia thành **10 Giai đoạn từ gốc đến ngọn** (Phần cứng → Điện tử & PCB → Cơ khí & Động học → Firmware STM32 → Vision AI → Voice AI → Điều khiển & Hiệu chuẩn → Web/Backend → Unity Digital Twin → Phản biện Hội đồng).  
Mỗi giai đoạn đều chỉ rõ **file thật trong dự án để mở ra đọc trực tiếp** và **mục tiêu tự kiểm tra (Checkpoint)** để bạn nắm chắc 100% trước khi sang bước tiếp theo.

---

## GIAI ĐOẠN 0: Nắm Bản Đồ Tổng Thể Hệ Thống (Big Picture)

### Kiến thức cần hiểu
1. **Kiến trúc 3 tầng chuẩn Robot học:**
   - **Tầng 1 — Nhận thức & Quyết định (Raspberry Pi 5):** Chạy Camera OV5647 + `WristSegNet v2` (ONNX), Micro USB + `VoiceCmdNet v1` (ONNX), Loa `MAX98357A`, thuật toán Động học FK/IK, Hiệu chuẩn TPS, Bám vật IBVS (Fuzzy-PID/PID/KSMC + Kalman), Quỹ đạo Quintic bậc 5 và Web Control Station.
   - **Tầng 2 — Điều khiển thời gian thực (STM32F103C8T6):** Nhận lệnh góc qua `UART2 (115200 8N1)` hoặc tay cầm `PS2` không dây → nội suy góc mượt theo chu kỳ cứng `20 ms (50 Hz)` → phát xung PWM 12-bit qua `I2C1` tới chip `PCA9685` → tự giám sát sập nguồn `PCA9685` mỗi `250 ms` và Watchdog `Auto-OFF`.
   - **Tầng 3 — Chấp hành & Cơ khí (Brazo 4.0 6-DOF):** 3 servo Digital 20kg `TD-8120MG` cho khớp chịu tải (`J1 Đế, J2 Vai, J3 Khuỷu`) + `MG996R / MG90S` cho cổ tay & kẹp (`J4, J5, J6`), khung 3D + ngàm kẹp song song 4 thanh bọc đệm cao su ma sát.
2. **Luồng dữ liệu khép kín của 1 lệnh hoàn chỉnh** (VD: bạn nói *"Gắp khối vuông đỏ"*):
   `Mic USB (16 kHz)` → `Log-Mel Spectrogram` → `VoiceCmdNet v1` → `Intent=gap_vat, Shape=vuong, Color=do` → `Loa MAX98357A báo lệnh` → `Về OBSERVE (khử rơ 1 chiều)` → `OV5647 + WristSegNet v2 (lọc trung vị 5 khung)` → `Nội suy cong TPS 9 điểm (pixel → 6 góc servo)` → `Lập kế hoạch gắp + Quỹ đạo bậc 5 + Soft-Plunge` → `UART2 → STM32 → I2C1 → PCA9685 → 6 Servo` → `Về OBSERVE kiểm tra thị giác vòng kín (nếu còn vật thì tự Retry)`.

### File nên đọc
- `README.md` (gốc dự án)

### Checkpoint tự kiểm tra
- [ ] Vẽ lại được sơ đồ khối toàn hệ thống lên giấy trắng trong 2 phút, ghi đúng từng chuẩn giao tiếp (`CSI`, `USB`, `I2S`, `UART2 115200`, `I2C1 0x40`, `SPI PS2`, `PWM 50 Hz`, `HTTP/MJPEG`).

---

## GIAI ĐOẠN 1: Phần Cứng, Nguồn Điện & Mạch Carrier PCB Rev P2.1

### Kiến thức cần hiểu sâu
1. **Bài toán Nguồn điện & Chống sụt áp (Brownout) — Điểm ăn điểm cực lớn khi bảo vệ:**
   - 6 servo (nhất là 3 con `TD-8120MG 20kg`) khi khởi động hoặc kẹt tải rút dòng đỉnh có thể lên tới **6–10 A**.
   - Nếu cấp chung nguồn yếu hoặc dây mảnh → điện áp `5V` tụt đột ngột xuống `< 3.5V` → chip `PCA9685` bị reset về trạng thái ngủ (`MODE1 = 0x11`, tắt PWM) làm robot rũ tay nằm bệt!
   - **Giải pháp phần cứng trên Carrier PCB Rev P2.1 (`100 × 90 mm`, đồng dày `2 oz`):**
     - Nguồn công suất lớn `5V 20A` + cầu chì `10A` + nút **E-Stop `LA38-11ZS`** ngắt cứng nguồn `+5V` servo bên ngoài bo trước đầu nối `XT60-F`.
     - **2 tụ hóa `2200 µF`** đặt ngay thanh nguồn servo để xả dòng tức thời triệt tiêu xung sụt áp.
     - **Star-Ground (Mass hình sao):** nối chung GND giữa Nguồn 5V – STM32 – PCA9685 – Pi 5 tại 1 điểm để dòng lớn của servo không làm nhiễu tín hiệu UART2/I2C1.
2. **Nguyên lý điều khiển Servo RC & Chip `PCA9685`:**
   - Servo `180°` (`TD-8120MG`, `MG996R`, `MG90S`) nhận xung PWM tần số **`50 Hz` (chu kỳ `20 ms = 20.000 µs`)**.
   - Độ rộng xung tuyến tính từ **`500 µs` (`0°`) → `1500 µs` (`90°`) → `2500 µs` (`180°`)**.
   - `PCA9685` có độ phân giải **12-bit (`0..4095` ticks)** cho 1 chu kỳ `20 ms` → mỗi tick ≈ `4.88 µs`:
     $$\text{pulse\_us} = 500 + \frac{\text{angle} \times 2000}{180}, \qquad \text{ticks} = \text{round}\left(\frac{\text{pulse\_us} \times 4096}{20000}\right)$$
   - Chân **`OE` (`PB0`, mức LOW kích hoạt)**: cho phép STM32 ngắt cứng toàn bộ ngõ ra PWM ngay khi khởi động để chống giật tay.
   - **Sự khác biệt thực tế giữa `MG996R` (Analog) và `TD-8120MG` (Digital 20kg):**
     - `MG996R` dùng mạch analog 50 Hz, lực thực ở 5V ~6–8 kg·cm, vùng chết (deadband) `3°–5°` → rơ lớn (`±2 cm` ở đầu kẹp).
     - `TD-8120MG` dùng vi điều khiển số băm xung nội bộ tần số cao (~330 Hz), lực kéo `18.5 kg·cm @ 4.8V` (`21.8 kg·cm @ 6.6V`), deadband `~0.3°` → giữ góc cứng gấp 3–4 lần!
3. **Ngoại vi âm thanh & hình ảnh trên Pi 5:**
   - **Camera `OV5647`** qua cáp CSI + thư viện `Picamera2` (`640×480 @ 30 FPS`, lật `180°` do gắn ngược trên cổ tay).
   - **Mic USB** thu âm `16 kHz / 16-bit mono` qua ALSA `arecord`.
   - **Mạch khuếch đại I2S `MAX98357A`** kéo loa `4Ω / 3W` phát 20 file giọng nói tiếng Việt offline qua `aplay`.

### File cần đọc kỹ
- `07_pcb_kicad_v2/README.md`
- `07_pcb_kicad_v2/01_specs/rev_p2_minimal_spec.md`
- `07_pcb_kicad_v2/03_manufacturing/BOM.csv`
- `07_pcb_kicad_v2/03_manufacturing/board_layout_preview.svg`

### Checkpoint tự kiểm tra
- [ ] Giải thích được từng chân nối: `PB6/PB7` (I2C1), `PB0` (PCA_OE), `PA2/PA3` (UART2), `PB12..PB15` (PS2), 6 kênh PWM trên PCA9685 (`CH0, CH1, CH2, CH5, CH10, CH15`).
- [ ] Tính nhẩm được giá trị `ticks` PCA9685 cho góc `0°`, `90°`, `180°`.
- [ ] Giải thích được vì sao phải nâng cấp 3 khớp `J1, J2, J3` lên `TD-8120MG` trong khi `J4, J6` vẫn giữ cũ được.

---

## GIAI ĐOẠN 2: Cơ Khí, Hệ Tọa Độ & Động Học 6-DOF (FK, IK, Jacobian)

### Kiến thức cần hiểu sâu
1. **Cấu hình động học Brazo 4.0 (Y-P-P-R-P + Gripper):**
   - Chiều dài khâu thực tế (`kinematics_control.py`): `L1 = 150 mm` (đế → vai), `L2 = 160 mm` (cánh tay trên), `L3 = 110 mm` (cẳng tay), `L45 = 120 mm` (cổ tay → tâm kẹp TCP).
   - Quy ước hệ trục tọa độ gốc `{0}` (quy tắc bàn tay phải): `+X` hướng về trước khay, `+Y` sang trái, `+Z` thẳng đứng lên trên.
   - Quy đổi góc Servo thực `[S1..S6]` ↔ góc động học `(q1..q5)` qua `servo_to_kinematic_deg()`.
2. **Động học Thuận (Forward Kinematics — chuẩn Denavit–Hartenberg):**
   - 4 tham số DH của mỗi khâu $(\theta_i, d_i, a_i, \alpha_i)$ và ma trận biến đổi thuần nhất $4 \times 4$:
     $$A_i = \text{Rot}_z(\theta_i)\,\text{Trans}_z(d_i)\,\text{Trans}_x(a_i)\,\text{Rot}_x(\alpha_i)$$
   - Tích chuỗi $T_0^5 = A_1 A_2 A_3 R_x(q_4) A_5 \Rightarrow$ cột 4 cho tọa độ TCP $(X, Y, Z)$, cột 1 cho hướng tiếp cận đầu kẹp (`pitch_deg`).
3. **Ma trận Jacobian & Chỉ số linh hoạt Yoshikawa $w(q)$:**
   - Ma trận Jacobian vị trí $J_v \in \mathbb{R}^{3 \times 5}$ tính bằng sai phân hữu hạn trung tâm (`compute_position_jacobian()`).
   - Chỉ số Yoshikawa:
     $$w(q) = \sqrt{\det(J_v J_v^T)}$$
   - Ý nghĩa: khi $w(q) \to 0$ (ví dụ khuỷu tay duỗi thẳng $q_3 \approx 0°$ hoặc $r \approx 0$), cánh tay rơi vào **điểm kỳ dị (Singularity)** → mất bậc tự do và vận tốc khớp tăng vô cực.
4. **Động học Ngược (Inverse Kinematics — Giải tích tách cổ tay + DLS Jacobian):**
   - **Bước 1 (Tách cổ tay — Geometric Decoupling):** Từ $(x, y, z, \phi)$ tính góc đế $q_1 = \text{atan2}(y, x)$, lùi về tâm cổ tay $(r_w, z_w)$, dùng định lý cosin giải $(q_2, q_3)$ (ưu tiên nhánh **Elbow-Up** để cánh tay không quẹt bàn), suy ra $q_5 = \phi - q_2 - q_3$.
   - **Bước 2 (Tinh chỉnh lặp Damped Least-Squares / Levenberg-Marquardt):** Khử sai số số học còn dư để sai số $FK \leftrightarrow IK$ đạt mức sub-millimeter!

### File cần đọc kỹ
- `04_pi5_deploy/kinematics_control.py` (dòng 1–350)

### Checkpoint tự kiểm tra
- [ ] Đọc bảng DH 5 khâu trong `build_dh_table()` và giải thích được từng thông số `d_mm, a_mm, alpha_deg`.
- [ ] Giải thích được tại sao khi giải IK phải ưu tiên nghiệm **Elbow-Up** thay vì **Elbow-Down**.
- [ ] Biết dùng Tab **6 Khớp** trên Web để kiểm chứng `FK ↔ IK` trực tiếp trước mặt giảng viên.

---

## GIAI ĐOẠN 3: Firmware Nhúng STM32F103C8T6 (`main.c`)

### Kiến thức cần hiểu sâu
1. **Kiến trúc vòng lặp thời gian thực không chặn (Non-blocking Superloop):**
   - `HAL_GetTick()` chia nhịp cứng **`CONTROL_PERIOD_MS = 20 ms` (50 Hz)** cho cập nhật góc servo, đọc tay cầm PS2 và gửi/nhận UART2 qua ngắt (`HAL_UART_Receive_IT`) + Ring Buffer `rx_buf[256]`.
2. **An toàn nguồn & Tự hồi phục phần cứng:**
   - **Staggered Soft-Start (`80 ms/khớp`):** Khi cấp lực toàn bộ 6 khớp, bật lần lượt từng servo cách nhau `80 ms` thay vì bật đồng loạt 6 con cùng 1 ms → giảm dòng đỉnh khởi động xuống 1/4!
   - **Khôi phục kẹt bus I2C (`i2c1_bus_recover()`):** Nếu PCA9685 giữ chân `SDA` ở mức LOW do nhiễu, STM32 chuyển tạm `PB6/PB7` sang GPIO, bắn **9 xung clock SCL + điều kiện STOP**, rồi reset thanh ghi `I2C1 SWRST` và khởi tạo lại I2C1.
   - **Giám sát Brownout tự động (`pca_check_and_recover()`, chạy mỗi `250 ms`):** Đọc thanh ghi `MODE1 (0x00)` của PCA9685 — bình thường `SLEEP=0, AI=1` (`(mode1 & 0x30) == 0x20`). Nếu nguồn sụt làm `PCA9685` tự reset về `0x11`, STM32 lập tức tự `pca_init()` và nạp lại góc `cur_angle[0..5]` trong **`< 5 ms`** → tay không bao giờ bị nằm bệt mất lực!
   - **Watchdog `IDLEOFF` + Giới hạn cứng `LIMIT`:** Bảo vệ servo ngay ở tầng vi điều khiển kể cả khi Pi 5 bị treo.
3. **Bộ lệnh giao thức ASCII qua UART2 (`115200 8N1`):**
   - `<1..6> <0..180>`, `REL <j> <d>`, `ALL <a1..a6>`, `SPEED <1..180>`, `STOP`, `HOME`, `OFF`, `PING`, `STATUS`, `LIMIT <j> <lo> <hi>`, `IDLEOFF <sec>`, `REINIT`.
4. **Đọc tay cầm PS2 không dây (`Bit-banged SPI ~31 kHz`):**
   - Cơ chế dùng chung an toàn giữa **PS2** và **Pi 5 UART2** (nút `START` bật lực, `SELECT` tắt lực, tự ngắt `PS2_LOST_DISARM_MS = 2500 ms` nếu mất sóng).

### File cần đọc kỹ
- `03_stm32_firmware/PS2_Robot_F103/Core/Src/main.c` (đọc trọn 944 dòng — code C rất sạch và rõ ràng!)

### Checkpoint tự kiểm tra
- [ ] Giải thích được cơ chế ngắt UART + Ring Buffer để không mất byte lệnh khi STM32 đang điều khiển I2C.
- [ ] Giải thích được tại sao `pca_check_and_recover()` lại kiểm tra `(mode1 & 0x30U) == 0x20U`.
- [ ] Mở Keil, tự Build (F7) và giải thích được cách thêm 1 lệnh UART mới vào `handle_uart_line()`.

---

## GIAI ĐOẠN 4: AI Thị Giác — `WristSegNet v2` & Hậu Xử Lý

### Kiến thức cần hiểu sâu
1. **Vì sao tự thiết kế `WristSegNet v2` từ đầu (`0.91 MB`) thay vì dùng YOLOv8-seg có sẵn?**
   - YOLOv8n-seg nặng ~`12–15 MB` (~`3.4M` tham số), chạy CPU Pi 5 chỉ ~`8–12 FPS`.
   - **`WristSegNet v2`** tự thiết kế từ con số 0 bằng PyTorch chỉ **~`0.91 MB` ONNX**, đạt **Macro F1 = `0.9044`** và chạy tới **`35–40 FPS` (~25 ms/khung)** chỉ bằng 2 nhân CPU trên Pi 5 (dư 2 nhân cho Voice AI + Web Server!).
2. **Kiến trúc mạng `WristSegNet v2` (`01_vision_ai/model.py`):**
   - **Đầu vào:** Ảnh letterbox `320 × 240 × 3`.
   - **Backbone:** Stem `Conv 3×3 (s=2)` → các khối **Inverted Residual (Depthwise-Separable Conv + SiLU)** giảm kích thước `s=4 (P2: 80×60) → s=8 (P3: 40×30) → s=16 (P4: 20×15)` → khối **`SPPF`** mở rộng vùng cảm thụ toàn khung hình.
   - **Neck (FPN 3 tầng, 48 kênh):** Hợp nhất đặc trưng ngữ nghĩa sâu `P4 → P3 → P2`.
   - **Head (Anchor-Free kiểu FCOS + Mask Prototypes kiểu YOLACT):**
     - `ProtoNet` trên `P2 (80×60)` sinh ra **16 mặt nạ nguyên mẫu (`protos`)**.
     - `DetectHead` tách nhánh phân loại (`cls_tower`, 4 hình: `chu_nhat, tam_giac, tru_tron, vuong`, bias Focal Loss $p=0.01$) và hồi quy khung + hệ số mặt nạ (`reg_tower`: 4 tọa độ box + 16 hệ số `coeffs`).
     - Mặt nạ từng vật được tái tạo siêu nhanh bằng 1 phép nhân ma trận: $\text{Mask}_i = \sigma(\text{coeffs}_i \cdot \text{protos})$.
3. **Pipeline Hậu xử lý tốc độ cao (`04_pi5_deploy/postprocess.py`):**
   - `NMSBoxes` lọc trùng theo từng lớp.
   - **Tối ưu tốc độ Pi 5:** thay vì upsample cả ảnh `640×480` cho từng vật, chỉ crop đúng vùng ROI của vật rồi nội suy `INTER_CUBIC` + làm mượt đường viền 1D → tốn chỉ ~`0.15 ms/vật`.
   - **Tìm điểm gắp tối ưu (`grip_pixel`):** dùng **`cv2.distanceTransform`** tìm **tâm đường tròn nội tiếp lớn nhất** bên trong mask — tốt hơn centroid thông thường cho khối tam giác/lõm vì luôn nằm chắc chắn bên trong thân vật!
   - **Phân loại màu HSV hiệu chỉnh riêng cho cảm biến OV5647:** 5 màu (`do, vang, xanh_la, xanh_duong, trang`).
4. **Lớp lọc thực địa & Bổ sung thông minh (`04_pi5_deploy/pi_robot_ai.py`):**
   - Chặn vòng tròn thả in trên giấy (`is_edge_drop_circle()`), lọc vùng khay gỗ `build_detection_roi_polygon()` (`+5%` quanh `C1–C4`), lọc vệt sáng mảnh ở khe thành gỗ.
   - **Chuẩn hóa theo danh mục vật lý (`VALID_BLOCK_PAIRS`):** sửa nhầm `chu_nhat | trang → tam_giac | trang`, `tru_tron | do → tam_giac/vuong`.
   - **Hybrid In-Tray Fallback (`detect_intray_fallback_blocks()`):** kết hợp HSV + cạnh sắc Sobel để vớt sạch khối đỏ nhỏ và khối trắng trên cả nền khay gỗ nâu lẫn giấy trắng.

### File cần đọc kỹ
- `01_vision_ai/model.py`
- `01_vision_ai/train.py` (xem hàm loss & augmentation)
- `04_pi5_deploy/postprocess.py`
- `04_pi5_deploy/pi_wrist_live.py`
- `04_pi5_deploy/pi_robot_ai.py` (hàm `is_edge_drop_circle`, `filter_valid_objects`, `detect_intray_fallback_blocks`)

### Checkpoint tự kiểm tra
- [ ] Giải thích được cách `coeffs (N×16)` nhân `protos (16×60×80)` tạo ra mask cho từng khối gỗ.
- [ ] Giải thích được vì sao dùng **Distance Transform** thay cho trung bình tọa độ (Centroid) để lấy điểm gắp.
- [ ] Giải thích được 2 tầng bảo vệ giúp camera không nhận nhầm vòng tròn màu in trên mặt bàn giấy.

---

## GIAI ĐOẠN 5: AI Giọng Nói Tiếng Việt Offline — `VoiceCmdNet v1`

### Kiến thức cần hiểu sâu
1. **Tiền xử lý âm thanh thuần NumPy (`04_pi5_deploy/audio_dsp.py`) — Không cần PyTorch/Librosa trên Pi 5:**
   - Cửa sổ ghi âm `2.5 giây` ở `16.000 Hz` (`40.000` mẫu PCM 16-bit).
   - Cắt khung `WIN = 400` (`25 ms`), bước nhảy `HOP = 160` (`10 ms`) → biến đổi FFT (`N_FFT = 512`) → lọc qua **64 bộ lọc Mel (`80 Hz – 7600 Hz`)** → lấy Log → tạo ảnh **Log-Mel Spectrogram `(1, 64, 251)`**.
2. **Kiến trúc mạng `VoiceCmdNet v1` (`02_voice_ai/model.py`, `~0.46 MB` ONNX, suy luận `~2–5 ms`):**
   - **Stem 2D Depthwise-Separable Conv:** rút gọn trục tần số từ `64 → 4` dải tần.
   - **Chiếu sang chuỗi thời gian 1D (`96 kênh`):** đi qua các khối **Dilated TCN (dilation 1, 2, 4)** + **Squeeze-and-Excitation (SE1D)** để nhìn trọn câu nói `2.5s` mà vẫn siêu nhẹ.
   - **Attentive Statistics Pooling:** tự học trọng số chú ý vào đúng đoạn có tiếng người nói, bỏ qua khoảng lặng đầu/cuối câu, xuất cả trung bình (`mean`) và độ lệch chuẩn (`std`).
   - **3 đầu phân loại đa nhiệm song song (Multi-Task Heads):**
     - `Intent` (13 lớp: `nhieu_nen, gap_vat, phan_loai, dung_lai, ve_goc, sang_trai, sang_phai, nang_len, ha_xuong, vuon_ra, thu_lai, mo_kep, dong_kep`)
     - `Shape` (5 lớp) + `Color` (6 lớp) → kết hợp kiểm tra hợp lệ theo `VALID_BLOCK_PAIRS`.
3. **Cơ chế thu âm thực tế (`_voice_worker` trong `pi_web_app.py`):**
   - **Auto-VAD thích nghi:** lúc khởi động đo 0.8s độ ồn nền phòng (`ambient RMS`) → đặt ngưỡng kích hoạt động `trigger_rms`.
   - **Khóa mic bán song công (Half-Duplex):** khi loa `MAX98357A` đang phát giọng phản hồi (`speaker.is_speaking()`), tạm bỏ qua mic + `0.45s` đuôi vọng để robot không tự nghe tiếng của chính mình!

### File cần đọc kỹ
- `04_pi5_deploy/audio_dsp.py`
- `02_voice_ai/model.py`
- `04_pi5_deploy/pi_voice_live.py`
- `04_pi5_deploy/pi_web_app.py` (hàm `_voice_worker` và `_handle_voice_intent`)

### Checkpoint tự kiểm tra
- [ ] Giải thích được tại sao phải chuyển sóng âm 1D sang **Log-Mel Spectrogram 2D** trước khi đưa vào mạng CNN.
- [ ] Giải thích được tác dụng của **Attentive Statistics Pooling** và **Half-Duplex VAD mute**.

---

## GIAI ĐOẠN 6: Hiệu Chuẩn Camera–Robot (TPS), Quỹ Đạo & Chiến Lược Gắp Thông Minh

### Kiến thức cần hiểu sâu
1. **Tại sao dùng Homography + Thin-Plate Spline (TPS) thay vì giải thuần IK 3D từ camera đơn?**
   - Camera đơn 2D (`OV5647`) không có chiều sâu (không phải camera RGB-D như RealSense), lại gắn trên cổ tay có góc nghiêng và sai số lắp ráp cơ khí của cánh tay 3D.
   - **Bước 1 (Homography 2D):** Chiếu tứ giác méo phối cảnh `C1–C2–C3–C4` trên ảnh về hình vuông chuẩn $(u, v) \in [0, 1]^2$.
   - **Bước 2 (Nội suy cong Thin-Plate Spline — TPS với $N \ge 5$ điểm):** Do cánh tay quay theo cung tròn (hàm `sin/cos` phi tuyến), nội suy song tuyến tính 4 góc sẽ bị võng `2–3 cm` ở giữa khay. TPS giải hệ phương trình tuyến tính với hàm cơ sở bán kính $\phi(r^2) = \frac{1}{2} r^2 \ln(r^2)$ và chuẩn hóa Tikhonov ($\lambda = 10^{-3}$), giúp mặt nội suy đi sát qua toàn bộ **9 điểm chuẩn (`C1–C4, P1–P5`)** với độ cong mượt mà nhất!
2. **Các kỹ thuật cơ–điều khiển bù sai số thực tế (`pi_robot_ai.py` & `pi_web_app.py`):**
   - **Khử rơ bánh răng 1 chiều (3-Axis Anti-Backlash Slow Seat):** Luôn lấy đà `+7° J1, -6° J3, +6° J5` rồi hạ tì chậm `SPEED 1` để mọi bánh răng luôn ép đúng 1 mặt răng cố định, không vượt lố.
   - **Quỹ đạo bậc 5 tối thiểu độ giật (Minimum-Jerk Quintic):**
     $$s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5, \quad \tau \in [0, 1]$$
     Đảm bảo vận tốc và gia tốc ở điểm đầu và điểm cuối đều bằng **0** ($s'(0)=s'(1)=s''(0)=s''(1)=0$) → chuyển động cực êm, không hất văng khối gỗ!
   - **Soft-Plunge & Double-Tap Passive Centering:** Hạ thẳng đứng chậm (`SPEED 1`) ôm khối → nhấp nắn tâm nhẹ đưa khối vào giữa 2 má kẹp → siết lực giữ (`grip_close - squeeze`).
   - **Lập kế hoạch gắp theo hình dáng (`plan_feasible_grasp_pose()`):**
     - Khối dựng đứng cao (`vuong/tru_tron`): kéo tâm gắp hướng tâm xuống chân đế + nâng `J2` bù phối cảnh.
     - Khối tam giác nằm: hạ sâu `-6° J2` ôm sát đáy rộng; chữ nhật & trụ tròn: gập cổ tay `+7° J5` + lùi `+6 px`.
     - Khối nằm ngang dài: tự động mở kẹp rộng thêm `+24° J6`.
   - **Xác nhận thị giác vòng kín (Closed-Loop Task Verification) & Retry thích nghi:** Sau mỗi lần thả, quay về `OBSERVE` kiểm tra lại vị trí cũ — nếu khối vẫn còn đó thì tự động thử tư thế dự phòng #2, rồi tự gạt xoay chỉnh tư thế khối (Attempt #3 Active Pre-Grasp Nudge)!

### File cần đọc kỹ
- `04_pi5_deploy/pi_robot_ai.py` (`interpolate_tray_angles`, `plan_feasible_grasp_pose`, `TrayLockAligner`)
- `04_pi5_deploy/kinematics_control.py` (`execute_quintic_move`)
- `04_pi5_deploy/pi_web_app.py` (`_move_to_observe_canonical`, `_move_to_pregrasp_antibacklash`, `_execute_pick_and_place`)

### Checkpoint tự kiểm tra
- [ ] Giải thích được công thức Quintic $10\tau^3 - 15\tau^4 + 6\tau^5$ tại sao êm hơn nội suy tuyến tính.
- [ ] Giải thích được vì sao thêm 5 điểm `P1–P5` (TPS 9 điểm) giảm sai số giữa khay từ `2–3 cm` xuống `< 3 mm`.
- [ ] Giải thích được nguyên lý **Khử rơ 1 chiều (One-Way Anti-Backlash)**.

---

## GIAI ĐOẠN 7: Điều Khiển Thị Giác Vòng Kín (IBVS) — Kalman 2D, PID, Fuzzy-PID & KSMC

### Kiến thức cần hiểu sâu
1. **Lọc Kalman 2D (`KalmanTargetTracker2D` trong `kinematics_control.py`):**
   - Vector trạng thái 4 chiều $\mathbf{x} = [x, y, v_x, v_y]^T$ theo mô hình vận tốc không đổi (Constant Velocity).
   - 2 bước lặp mỗi khung hình: **Dự đoán (Predict)** → **Cập nhật (Update)** → vừa làm mượt nhiễu tâm ảnh 2D, vừa ước lượng được vận tốc di chuyển $v = \sqrt{v_x^2 + v_y^2}$ để biết khi nào vật đã đứng yên!
2. **So sánh 3 bộ điều khiển IBVS (`DiscretePIDController`):**
   - **PID Kinh điển:** $u = K_p e + K_i \int e\,dt + K_d \dot{e}$ kèm chống bão hòa tích phân (Anti-Windup) và lọc thông thấp khâu vi phân $D$. Nhược điểm: hệ số cố định, nếu đặt $K_p$ lớn thì nhanh nhưng dễ vọt lố; $K_p$ nhỏ thì chậm.
   - **Fuzzy-PID Tự chỉnh Mamdani (49 luật `7×7`):** Lấy đầu vào là sai số `e` và tốc độ biến thiên sai số `de/dt` → mờ hóa 7 tập mờ (`NB..PB`) → tra 3 bảng luật (`49` luật) → giải mờ trọng tâm → **tự động tinh chỉnh `Kp, Ki, Kd` theo thời gian thực** (khi xa tăng `Kp` bám nhanh, khi gần giảm `Kp` tăng `Kd` phanh êm không vọt lố!).
   - **Điều khiển Trượt Động học KSMC (Lyapunov Sliding Mode Control):** Định nghĩa mặt trượt $s = e + \lambda \int e\,dt$, luật điều khiển $u = u_{\max}\text{sat}(s/\Phi) + k_d \dot{e}$ dùng hàm bão hòa `sat` với lớp biên $\Phi$ để triệt tiêu hiện tượng rung lắc (Chattering) trong khi vẫn bền vững trước nhiễu.
3. **Kỹ thuật chống nhiễu Tracking thực tế (`_vision_worker`):**
   - Lọc 3 khung hình liên tiếp (bỏ qua nhiễu chớp), khóa mục tiêu gần nhất (`150 px`), vùng chết trễ **Hysteresis Deadband** (chống rung biên), giữ `J4` ổn định và tự đếm `1.5s` đứng yên → tự kích hoạt gắp!

### File cần đọc kỹ
- `04_pi5_deploy/kinematics_control.py` (dòng 350–747: `KalmanTargetTracker2D`, `fuzzy_mamdani_tune`, `DiscretePIDController`)
- `04_pi5_deploy/pi_web_app.py` (dòng 2535–2780)

### Checkpoint tự kiểm tra
- [ ] Vẽ/giải thích được khối **Fuzzy-PID** khác **PID kinh điển** ở đâu và lớp biên $\Phi$ trong **KSMC** dùng để làm gì.
- [ ] Đọc hiểu 4 chỉ số đánh giá đáp ứng trên Web (`RMSE`, `Ess`, `Overshoot %`, `Settling Time Ts`).

---

## GIAI ĐOẠN 8: Kiến Trúc Phần Mềm Đa Luồng Pi 5 & Web PWA

### Kiến thức cần hiểu sâu
1. **Mô hình 4 luồng chạy song song trong `pi_web_app.py`:**
   - `vision-worker`: Đọc camera OV5647 → chạy `WristSegNet v2` → chạy Kalman/IBVS Tracking → vẽ overlay → nén JPEG đánh thức `frame_cond`.
   - `voice-worker`: Đọc dòng âm thanh `arecord` từng lát `100 ms` → Auto-VAD / Push-to-Talk → chạy `VoiceCmdNet v1` → đẩy lệnh vào `cmd_queue`.
   - `cmd-worker`: Lấy lệnh tuần tự từ `cmd_queue` (Pick, Sort All, Voice, Home, Observe, IK Move, Test) để **không bao giờ 2 luồng gửi UART đè nhau**; đồng thời chạy Watchdog `Auto-OFF`.
   - `ThreadingHTTPServer`: Phục vụ nhiều trình duyệt (Laptop + Điện thoại) song song qua REST API + MJPEG stream.
2. **Cơ chế đồng bộ an toàn luồng (Thread Safety):**
   - `RLock` (`state_lock`) bảo vệ `self.state` & `self.calib`; `Condition` (`frame_cond`) phát khung hình mới cho nhiều client mà không tốn CPU poll; `Event` (`abort_event`) giúp nút **STOP** cắt ngang tức thì mọi chu trình gắp đang chạy!

### File cần đọc kỹ
- `04_pi5_deploy/pi_web_app.py` (cấu trúc lớp `RobotWebController` và `RobotHTTPHandler`)
- `04_pi5_deploy/web_ui.html` (cách giao tiếp `fetch('/api/state')`, `postJSON`, vẽ đồ thị Canvas, Click-to-Pick)
- `05_docs/HUONG_DAN_SU_DUNG_WEB.md`

### Checkpoint tự kiểm tra
- [ ] Giải thích được tại sao phải có hàng đợi `cmd_queue` + `cmd-worker` riêng thay vì gọi lệnh UART trực tiếp trong luồng HTTP.
- [ ] Giải thích được cách nút `STOP` dừng khẩn cấp ngay cả khi robot đang chạy giữa chừng quỹ đạo Quintic.

---

## GIAI ĐOẠN 9: Mô Phỏng Digital Twin Unity 6 & Cầu Nối AI (`08_unity_digital_twin/`)

### Kiến thức cần hiểu sâu
1. Vai trò của **Digital Twin**: kiểm chứng thuật toán FK/IK, giao thức UART2, trình tự phân loại 4 ô và 13 lệnh giọng nói **trước khi chạy lên phần cứng thật** để đảm bảo an toàn tuyệt đối.
2. Cách Unity kết nối model ONNX thật (`bridge/unity_ai_bridge.py` qua HTTP `127.0.0.1:8765`), cơ chế an toàn `safetyEpoch` chặn phản hồi trễ sau E-STOP, và bộ kiểm thử tự động (`13 EditMode + 7 PlayMode + 10 Bridge tests`).

### File cần đọc kỹ
- `08_unity_digital_twin/README.md`
- `08_unity_digital_twin/KICH_BAN_DEMO_UNITY.md`
- `08_unity_digital_twin/bridge/unity_ai_bridge.py`

---

## GIAI ĐOẠN 10: Ngân Hàng 25 Câu Hỏi Phản Biện Hội Đồng ĐATN (Kèm Hướng Trả Lời Ăn Điểm)

### Nhóm A — Phần cứng & Nhúng
1. **Vì sao phải dùng thêm STM32F103 mà không nối trực tiếp PCA9685 vào Raspberry Pi 5?**
   > *Trả lời:* Linux trên Pi 5 không phải hệ điều hành thời gian thực cứng (RTOS) và đang gánh 2 mạng AI + Web server. Tách STM32F103 xử lý chu kỳ cứng `20 ms (50 Hz)`, đọc tay cầm PS2, giới hạn góc, Watchdog `Auto-OFF` và tự hồi phục `PCA9685` giúp hệ thống an toàn tuyệt đối ngay cả khi Pi 5 treo hoặc mất mạng.
2. **Tại sao mạch nguồn phải có 2 tụ `2200 µF`, cầu chì `10A` và đồng `2 oz`?**
   > *Trả lời:* 6 servo rút dòng khởi động lớn đột ngột dễ gây sụt áp làm reset `PCA9685` / STM32; 2 tụ `2200 µF` đóng vai trò nguồn đệm tức thời, đồng `2 oz` giảm sụt áp trên đường mạch nguồn, còn cầu chì `10A` + E-Stop ngắt nguồn bảo vệ chống chập cháy.
3. **Nếu nguồn sụt làm `PCA9685` bị reset giữa lúc robot đang gắp thì chuyện gì xảy ra?**
   > *Trả lời:* Em đã lập trình watchdog `pca_check_and_recover()` chạy mỗi `250 ms` đọc thanh ghi `MODE1` của `PCA9685` — nếu phát hiện bit `SLEEP` bật lại, STM32 tự khôi phục bus I2C (9 xung SCL), khởi tạo lại `PCA9685` và nạp lại 6 góc hiện tại trong `< 5 ms`.
4. **Tại sao phải đổi 3 khớp `J1, J2, J3` từ `MG996R` sang `TD-8120MG`?**
   > *Trả lời:* `J1, J2, J3` chịu tải cánh tay dài ~32 cm quyết định trực tiếp độ lặp lại đầu kẹp; `MG996R` là servo analog có vùng chết `3°–5°` (~`±2 cm` sai số), còn `TD-8120MG` là servo Digital 20kg có vùng chết `~0.3°` và lực giữ gấp ~3 lần.
5. **Làm sao chống giật cánh tay lúc mới bật nguồn?**
   > *Trả lời:* Kéo chân `PCA_OE` lên HIGH khi boot, ghi `FULL_OFF` toàn bộ 16 kênh trước khi bật `OE`, và bật lực tuần tự từng khớp cách nhau `80 ms` (Staggered Soft-Start).

### Nhóm B — Động học & Điều khiển
6. **Vì sao robot của em đã có Động học ngược (IK) mà lúc gắp trên khay lại dùng Homography + TPS?**
   > *Trả lời:* IK giải tích chuẩn cho không gian 3D khi biết chính xác $(X, Y, Z)$, rất hữu ích để điều khiển tọa độ trong Tab 6 Khớp & mô phỏng Unity. Tuy nhiên với camera đơn 2D gắn cổ tay trên cánh tay in 3D (có độ võng cơ khí, sai số lệch góc lắp sừng), phép ánh xạ trực tiếp **Homography + Thin-Plate Spline 9 điểm** tự hấp thụ toàn bộ sai số hình học + biến dạng ống kính + độ võng cơ khí, cho độ chính xác thực tế `< 3 mm` trên toàn khay.
7. **Giải thích ý nghĩa của chỉ số Yoshikawa $w(q)$?**
   > *Trả lời:* $w(q) = \sqrt{\det(J_v J_v^T)}$ đo độ "thoải mái" linh hoạt của cánh tay; khi $w(q) \to 0$ là tiến sát điểm kỳ dị (duỗi thẳng khuỷu hoặc tâm đế), hệ thống cảnh báo trên giao diện và chặn nghiệm IK nguy hiểm.
8. **Quỹ đạo bậc 5 (Quintic) hơn gì so với gửi thẳng góc đích tới servo?**
   > *Trả lời:* $s(\tau) = 10\tau^3 - 15\tau^4 + 6\tau^5$ cho vận tốc và gia tốc liên tục bằng 0 tại đầu và cuối, giảm giật quán tính (jerk), bảo vệ bánh răng servo và không làm văng khối gỗ khi di chuyển nhanh.
9. **Khử rơ bánh răng 1 chiều (Anti-Backlash) hoạt động thế nào?**
   > *Trả lời:* Trước khi dừng ở `OBSERVE` hoặc `Pre-grasp`, phần mềm luôn lùi trước một góc nhỏ vượt vùng chết (`6°–7°`) rồi tì chậm (`SPEED 1`) vào đích từ đúng 1 chiều cố định, khiến các răng bánh răng luôn áp sát cùng một mặt răng.
10. **So sánh PID, Fuzzy-PID và KSMC trong bài toán bám vật IBVS của em?**
    > *Trả lời:* PID đơn giản nhưng hệ số cố định; Fuzzy-PID dùng 49 luật Mamdani tự chỉnh `Kp, Ki, Kd` theo `(e, de/dt)` giúp bám nhanh khi xa và phanh êm khi gần; KSMC dựa trên ổn định Lyapunov bền vững với nhiễu và dùng lớp biên `Phi` để chống chattering. Web có đồ thị và 4 chỉ số (`RMSE, Ess, Overshoot, Ts`) để so sánh trực tiếp.
11. **Lọc Kalman 2D giúp ích gì khi bám vật?**
    > *Trả lời:* Giảm rung tâm segmentation giữa các khung hình, dự đoán vị trí khi vật bị che thoáng qua 1–2 khung và ước lượng vận tốc $(v_x, v_y)$ để phát hiện chính xác lúc vật đứng yên (`1.5s`) rồi tự chuyển sang gắp.

### Nhóm C — AI Thị Giác & Giọng Nói
12. **Điểm mới/tự làm của 2 mô hình AI trong đồ án là gì?**
    > *Trả lời:* Cả **`WristSegNet v2` (`0.91 MB`)** và **`VoiceCmdNet v1` (`0.46 MB`)** đều được thiết kế kiến trúc nhẹ từ đầu bằng PyTorch, tự thu thập & gán nhãn bộ dữ liệu thực tế (ảnh camera cổ tay OV5647 & giọng nói tiếng Việt), huấn luyện và xuất sang **ONNX Runtime** chạy hoàn toàn **Offline 100%** trên CPU Raspberry Pi 5 mà không cần GPU hay Internet/Cloud!
13. **Tại sao em dùng Instance Segmentation thay vì chỉ dùng Object Detection (Bounding Box)?**
    > *Trả lời:* Bounding box chỉ cho hình chữ nhật đứng nên không biết góc xoay của khối nằm nghiêng và hay lấy nhầm màu nền gỗ. Segmentation cho mặt nạ từng pixel của vật → trích xuất chuẩn màu HSV bên trong vật, góc xoay (`minAreaRect`) và tâm gắp nội tiếp (`Distance Transform`).
14. **Làm sao camera phân biệt khối gỗ thật trên khay với các vòng tròn hình mẫu in trên mặt giấy?**
    > *Trả lời:* Kết hợp 3 lớp: (1) Vùng quan tâm ROI bám sát khay gỗ `C1–C4`, (2) Bộ lọc `is_edge_drop_circle()` loại vòng tròn lớn có icon/chữ trắng ở giữa hoặc ló ở viền, (3) Khi Tracking thêm lọc 3 khung hình liên tiếp và loại màu `unknown`.
15. **Tại sao khi dựng đứng khối trụ/vuông hay bị lệch so với lúc đặt nằm, và em giải quyết thế nào?**
    > *Trả lời:* Do hiện tượng **thị sai phối cảnh (Perspective Parallax)** của camera đơn nhìn nghiêng: mặt trên khối cao 5–6 cm chiếu lệch ngược lên trên ảnh `15–25 px` so với chân đế. Phần mềm tự phát hiện chiều cao khung bao vượt chuẩn theo từng hàng `gy` để kéo tâm gắp hướng tâm về chân đế và tự nâng `J2` ôm ngang thân giữa.
16. **Tại sao khối tam giác trắng nằm ngang dễ bị nhận nhầm là hình chữ nhật trắng?**
    > *Trả lời:* Lăng trụ tam giác nằm nhìn từ trên xuống có hình chiếu gần giống hình chữ nhật. Hệ thống kết hợp tri thức danh mục khối (`VALID_BLOCK_PAIRS` không có chữ nhật trắng) + bộ phát hiện bổ sung khối trắng sắc cạnh trên nền gỗ nâu để nhận diện chính xác cả tam giác lớn và nhỏ.
17. **Voice AI có hoạt động được trong phòng ồn hay khi loa đang phát không?**
    > *Trả lời:* Có 3 cơ chế: (1) Auto-VAD tự đo độ ồn nền phòng lúc khởi động, (2) Khóa mic bán song công (`Half-Duplex`) tắt lắng nghe trong lúc loa `MAX98357A` đang nói, (3) Có sẵn nút **Push-to-Talk (`Nói ngay 2.5s`)** để dùng khi môi trường quá ồn.

### Nhóm D — Web, Hệ Thống & Hạn Chế – Hướng Phát Triển
18. **Web điều khiển dùng công nghệ gì và dữ liệu lưu ở đâu?**
    > *Trả lời:* Backend thuần Python (`ThreadingHTTPServer` không phụ thuộc framework nặng), Frontend 1 file PWA (`HTML5/CSS3/Vanilla JS`) kết nối qua REST API + MJPEG `/video_feed`. Dữ liệu calib & cấu hình lưu bền vững dạng JSON (`robot_calib.json`, `app_config.json`) trên Pi 5, còn telemetry/thực nghiệm lưu trong RAM và xuất ra CSV.
19. **Nếu có nhiều điện thoại cùng quét QR vào Web thì có xung đột điều khiển không?**
    > *Trả lời:* Mọi thao tác robot đi qua hàng đợi `cmd_queue` tuần tự và khóa `RLock`; hệ thống phân quyền rõ **Admin (PIN)** và **Khách**, Admin có thể bật 1 chạm chế độ **Khách: Chỉ xem** để khách chỉ xem camera/biểu đồ, trong khi nút **STOP khẩn cấp** luôn mở cho mọi thiết bị vì an toàn.
20. **Vì sao robot biết được mình vừa gắp thành công hay bị trượt?**
    > *Trả lời:* Nhờ cơ chế **Xác nhận thị giác vòng kín (Closed-Loop Task Verification)**: sau khi thả, tay quay lại `OBSERVE` kiểm tra lại vị trí `[gx, gy]` cũ — nếu khối biến mất là thành công, nếu vẫn còn thì tự kích hoạt **Retry #2** (tư thế dự phòng) và **Attempt #3** (gạt xoay khối).
21. **Ngàm kẹp ban đầu bị trơn với khối gỗ sơn bóng, em xử lý thế nào?**
    > *Trả lời:* Kết hợp phần cơ khí (bọc lớp đệm xốp 2 mm + bề mặt cao su nhám tăng hệ số ma sát và ôm cong) với phần mềm (`grip_squeeze_deg` siết thêm vượt điểm chạm + tự mở rộng `+24° J6` cho khối nằm ngang + `Soft-Relax` nhả nhẹ chống nóng MG90S).
22. **Hạn chế hiện tại của hệ thống là gì và hướng phát triển tương lai?** *(Câu hỏi gần như CHẮC CHẮN được hỏi!)*
    > *Trả lời trung thực & thuyết phục:*
    > - *Hạn chế:* (1) Khớp `J5` vẫn dùng micro servo nên còn độ rơ nhẹ khi gánh camera; (2) Dùng camera đơn 2D nên phụ thuộc ánh sáng phòng và độ cao vật đặt; (3) Chưa có cảm biến lực ở đầu kẹp (hiện dùng siết góc mở vòng + xác nhận thị giác vòng kín).
    > - *Hướng phát triển:* (1) Nâng cấp toàn bộ 6 khớp sang servo Digital/Serial Bus có phản hồi góc thực (closed-loop encoder); (2) Tích hợp camera chiều sâu RGB-D để ước lượng tư thế 6D (6D Pose Estimation) cho vật bất kỳ kích thước; (3) Thêm cảm biến lực FSR ở má kẹp để gắp vật dễ vỡ.

---

## Gợi ý thứ tự thực hành học lại (tự đi theo tốc độ của bạn)
1. **Đọc trước:** Giai đoạn `0 → 1 → 3` (nắm chắc mạch điện, nguồn, STM32 — cầm board thật đối chiếu từng chân).
2. **Đọc tiếp:** Giai đoạn `2 → 6 → 7` (vừa đọc `kinematics_control.py` + `pi_robot_ai.py`, vừa mở Web thật bấm Tab 6 Khớp & Bám vật để thấy công thức chạy sống trước mắt!).
3. **Đọc tiếp:** Giai đoạn `4 → 5 → 8 → 9` (mở `model.py` của Vision & Voice + `pi_web_app.py`, tự chạy thử `pi_self_test.py` xem FPS & latency).
4. **Chốt bảo vệ:** Tự đóng tài liệu lại và trả lời thành tiếng toàn bộ **22 câu hỏi ở Giai đoạn 10** + tự demo 1 lượt kịch bản 5 phút (Giọng nói → Click-to-Pick → Phân loại tất cả → Bám 6 khớp so sánh Fuzzy-PID/PID/KSMC → FK/IK → E-Stop).
