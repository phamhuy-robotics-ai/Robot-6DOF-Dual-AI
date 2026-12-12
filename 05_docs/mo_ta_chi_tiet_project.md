# MÔ TẢ CHI TIẾT DỰ ÁN: CÁNH TAY ROBOT 6-DOF PHÂN LOẠI KHỐI HÌNH & ĐIỀU KHIỂN GIỌNG NÓI TIẾNG VIỆT (OFFLINE EDGE AI)

---

## 1. Tổng Quan & Mục Tiêu Đề Tài

Dự án xây dựng một **hệ thống cánh tay robot 6 bậc tự do (6-DOF)** có khả năng:
1. **Nhìn và nhận diện thời gian thực** các khối hình học theo **hình dáng** (`chu_nhat`, `tam_giac`, `tru_tron`, `vuong`), **màu sắc vật lý**, **đường viền phân đoạn (instance segmentation)** và **tâm điểm gắp tối ưu** thông qua camera gắn cổ tay (**Eye-in-Hand**).
2. **Nghe và hiểu lệnh giọng nói tiếng Việt offline** không cần Internet — vừa hỗ trợ ra lệnh tự động (*phân loại tất cả*, *gắp đúng khối hình + màu*, *về gốc*, *dừng khẩn cấp*), vừa hỗ trợ **điều khiển trực tiếp 6 khớp** (*quay sang trái/phải*, *nâng lên/hạ xuống*, *vươn ra/thu lại*, *mở/đóng kẹp*).
3. **Chạy song song cả 2 mô hình AI ngay trên CPU Raspberry Pi 5** (không cần GPU rời, không dùng dịch vụ Cloud) và điều khiển mượt 6 servo thông qua vi điều khiển **STM32F103C8T6 + PCA9685**, đồng thời hỗ trợ điều khiển thủ công qua **tay cầm không dây PS2** hoặc bàn phím máy tính.

> [!IMPORTANT]
> **Điểm nổi bật về mặt học thuật & kỹ thuật:** Toàn bộ 2 mô hình AI (**`WristSegNet v2`** và **`VoiceCmdNet v1`**) đều được **tự thiết kế kiến trúc từ đầu bằng PyTorch thuần** (không dùng YOLO, không dùng trọng số pretrained có sẵn), huấn luyện trên dữ liệu thực tế của dự án rồi xuất sang **ONNX Runtime** siêu nhẹ để chạy thời gian thực trên thiết bị nhúng.

---

## 2. Kiến Trúc Tổng Thể Hệ Thống

```mermaid
flowchart LR
    subgraph SENSORS["Cảm biến đầu vào"]
        CAM["Camera OV5647\n(Eye-in-Hand, xoay 180°)"]
        MIC["Micro USB\n(AB17X USB Audio, 16 kHz)"]
        PS2["Tay cầm không dây PS2\n(Điều khiển thủ công / Ngắt khẩn)"]
    end

    subgraph PI5["Raspberry Pi 5 (4 GB RAM, 4 nhân CPU)"]
        V["Luồng 1 — Vision AI (2 nhân)\nWristSegNet v2 ONNX\n~25.8 FPS | 0.91 MB"]
        A["Luồng 2 — Voice AI (Event-driven)\nVoiceCmdNet v1 ONNX\n~2-3 ms/lệnh | 0.46 MB"]
        CTRL["Luồng 3 — Bộ điều phối\nHợp nhất lệnh Voice + Tọa độ Vision\n(Ưu tiên ngắt khẩn Dừng lại)"]
        V --> CTRL
        A --> CTRL
    end

    subgraph MCU["Bộ điều khiển thời gian thực"]
        STM["STM32F103C8T6 (Blue Pill)\nFirmware hợp nhất PS2 + UART2"]
        PCA["Mạch PWM PCA9685\n16 kênh 12-bit, 50 Hz"]
        SERVOS["Cánh tay 6-DOF\n3x MG996R + 3x MG90S"]
        PSU["Nguồn công suất 5V 20A\n(Cầu chì 10A, Star-Ground)"]
    end

    CAM -->|"CSI 22-pin"| V
    MIC -->|"USB 16 kHz"| A
    CTRL -->|"UART2 115200 8N1\n(PA2/PA3)"| STM
    PS2 -->|"SPI mềm\n(PB12-PB15)"| STM
    STM -->|"I2C1 0x40\n(PB6/PB7, PB0 OE)"| PCA
    PSU -->|"Cấp nguồn riêng cho servo"| PCA
    PCA -->|"CH0, 1, 2, 5, 10, 15"| SERVOS
```

### Phân bổ tài nguyên chạy song song 2 AI trên Raspberry Pi 5
- **Luồng Thị giác (`WristSegNet v2`):** Chạy cố định trên **2 nhân CPU** (`--threads 2`), đạt thực tế **`25.82 AI FPS`** (đỉnh `30.6 FPS`, kể cả khi mở màn hình xem trực tiếp qua TigerVNC), để trống hoàn toàn **2 nhân CPU còn lại**.
- **Luồng Giọng nói (`VoiceCmdNet v1`):** Chạy theo cơ chế **sự kiện (VAD + Push-to-Talk)**. Lúc phòng im lặng chỉ đo biên độ RMS tốn `<1% CPU`; chỉ khi phát hiện có người nói mới chạy suy luận trong **`~2–3 ms`** → không gây tụt FPS của camera.

---

## 3. Phần Cứng & Sơ Đồ Đấu Nối

### 3.1. Danh mục phần cứng chính
| Thành phần | Model / Thông số | Vai trò trong hệ thống |
|---|---|---|
| Máy tính nhúng AI | **Raspberry Pi 5 (4 GB)** | Chạy song song 2 mô hình ONNX (`WristSegNet` + `VoiceCmdNet`) & điều phối thuật toán |
| Camera cổ tay | **OV5647 (CSI, cáp 22-pin A-A)** | Gắn ngược 180° trên cổ tay robot (phần mềm tự xoay lại 180°), nhìn cận cảnh khay khối |
| Micro thu lệnh | **AB17X USB Audio** | Thu âm 16 kHz chuẩn cho cả huấn luyện lẫn chạy live trên Pi 5 |
| Vi điều khiển | **STM32F103C8T6 (Blue Pill)** | Giải mã tay cầm PS2, nhận lệnh UART2, nội suy góc mượt 50 Hz và điều khiển PCA9685 |
| Mạch phát xung PWM | **PCA9685 (I2C `0x40`, 50 Hz)** | Điều khiển 6 servo độc lập, hỗ trợ chân `OE` ngắt PWM an toàn |
| 6 Động cơ Servo | **3× MG996R** (J1–J3) + **3× MG90S** (J4–J6) | Đế (`CH0`), Vai (`CH1`), Khuỷu (`CH2`), Gập cổ tay (`CH5`), Xoay cổ tay (`CH10`), Kẹp (`CH15`) |
| Tay cầm điều khiển | **PS2 Wireless 2.4 GHz** | Điều khiển thủ công từng khớp, dạy điểm hiệu chuẩn và ngắt khẩn (`SELECT`) |
| Nguồn động lực | **5V 20A** (đang nâng cấp từ 5V 2A) | Cấp riêng cho thanh `V+` của PCA9685 qua cầu chì 10A, chung mass điểm sao (Star-Ground) |

### 3.2. Bảng nối chân chi tiết (Pinout)
- **Pi 5 ↔ STM32 (UART2 `115200 8N1`):**
  - Pi 5 **Pin 8 (`TXD`, `/dev/ttyAMA0`)** → STM32 **`PA3` (`RX2`)**
  - Pi 5 **Pin 10 (`RXD`)** → STM32 **`PA2` (`TX2`)**
  - Pi 5 **Pin 6 (`GND`)** ↔ STM32 **`GND`**
- **STM32 ↔ PCA9685 (I2C1 `0x40`):**
  - **`PB6`** → `SCL` | **`PB7`** → `SDA` | **`PB0`** → `OE` (tích cực mức THẤP)
  - Ánh xạ 6 khớp: `J1→CH0`, `J2→CH1`, `J3→CH2`, `J4→CH5`, `J5→CH10`, `J6→CH15`
- **STM32 ↔ Tay cầm PS2:**
  - **`PB12`** = `ATT` | **`PB13`** = `CLK` | **`PB14`** = `DAT` | **`PB15`** = `CMD`
- **LED trạng thái:** **`PC13`** (tích cực mức THẤP)

---

## 4. Vùng Làm Việc Cơ Khí (`60 × 60 cm`)

Mặt bàn mica/gỗ kích thước **`60 × 60 cm`** được thiết kế bản vẽ chuẩn tỉ lệ 1:1 tại [vung_lam_viec_60x60cm.png](file:///D:/wrist_seg_v2/vung_lam_viec_60x60cm.png):
- **Tâm đế cánh tay robot:** Tọa độ `(30, 22) cm` (vùng với tối ưu từ bán kính `R = 11 cm` đến `R = 31 cm`).
- **Khay gắp vật (Pick Tray):** Kích thước `24 × 16 cm`, tâm tại `(30, 44) cm`, gắn sẵn **4 điểm mốc hiệu chuẩn `C1–C4`** để ánh xạ tọa độ pixel camera ↔ góc 6 khớp.
- **4 Ô phân loại (Sorting Bins `9 × 9 cm`):** Bố trí đối xứng 2 bên tại bán kính `R = 21–25.2 cm` tương ứng 4 nhóm hình (`Vuông`, `Tam giác`, `Trụ tròn`, `Chữ nhật`).
- **Khoang điện tử phía sau (`y = 0..14 cm`):** Chứa nguồn `5V 20A`, STM32 + PCA9685 và Raspberry Pi 5 + USB Mic, tách xa vùng chuyển động cơ khí.

![Bản vẽ vùng làm việc 60x60 cm](C:/Users/Admin/.gemini/antigravity/brain/ff1e4a6a-564e-4fc4-af4e-2008b41efff6/vung_lam_viec_60x60cm.png)

---

## 5. Mô Hình AI 1 — Thị Giác Máy Tính (`WristSegNet v2`)

### 5.1. Kiến trúc mạng tự thiết kế (`D:\wrist_seg_v2`)
- **Đầu vào:** Ảnh RGB kích thước **`320 × 240`** (tự xoay 180° do camera gắn ngược).
- **Tổng số tham số:** **`223.472` tham số** | File ONNX: **`0.91 MB`** (sai số cực đại so với PyTorch chỉ `9.16 × 10⁻⁵`).
- **Cấu trúc 4 khối chính** ([model.py](file:///D:/wrist_seg_v2/model.py)):
  1. **Backbone:** Chuỗi khối **Inverted Residual (Depthwise-Separable Conv)** + **SPPF** giúp trích xuất đặc trưng đa tỉ lệ cực nhẹ trên CPU.
  2. **Neck (Lite FPN 48 kênh):** Hợp nhất đặc trưng 2 mức độ phân giải (**stride 8** và **stride 16**).
  3. **DetectHead không neo (Anchor-Free):** Dự đoán trực tiếp tâm vật thể, khung bao (CIoU), xác suất 4 lớp hình khối và 16 hệ số mặt nạ (mask coefficients).
  4. **ProtoNet (16 prototype ở `80 × 60`):** Tổ hợp tuyến tính với hệ số mặt nạ để tạo **instance segmentation mask** riêng cho từng khối ngay cả khi nhiều khối đặt sát nhau.

### 5.2. Bộ phân loại màu sắc & Xử lý hậu kỳ tối ưu cho OV5647
- **Phân loại màu sắc HSV hiệu chuẩn riêng cho OV5647** ([postprocess.py](file:///D:/wrist_seg_v2/postprocess.py)):
  - Khắc phục triệt để hiện tượng lệch cân bằng trắng (AWB) của cảm biến OV5647 (màu trắng bị ám xanh lam nhạt, trụ tròn xanh lá đậm bị tối).
  - Ràng buộc theo danh mục khối vật lý thực tế: `vuong` (đỏ, trắng), `tam_giac` (đỏ, trắng), `tru_tron` (xanh lá, trắng), `chu_nhat` (đỏ, vàng, xanh lá, xanh dương).
  - **Độ chính xác nhận màu trên 1.216 khối tập `valid`:** **`99.2%`**, `0` trường hợp `unknown` trên khối `tru_tron`.
- **Tối ưu tốc độ & độ mượt đường viền:** Tính màu và điểm gắp (`distanceTransform`) trên lưới nhanh `160 × 120`, đồng thời nội suy bicubic cục bộ theo ROI + khử răng cưa (`cv2.LINE_AA`) để viền phân đoạn sắc nét mà vẫn giữ tốc độ cao.

### 5.3. Kết quả huấn luyện & Đánh giá thực tế
Huấn luyện từ đầu **150 epoch** trên RTX 4060 Laptop GPU bằng tập dữ liệu COCO **`Robot Blocks 2000`** (`199` ảnh test, ngưỡng `threshold = 0.55`, tiêu chí `Mask IoU ≥ 0.50`):

| Lớp hình khối | Precision | Recall | F1-Score |
|---|---:|---:|---:|
| `tru_tron` (Trụ tròn) | 0.9670 | 0.9362 | **0.9514** |
| `chu_nhat` (Chữ nhật) | 0.9547 | 0.9248 | **0.9395** |
| `tam_giac` (Tam giác) | 0.9730 | 0.7883 | **0.8710** |
| `vuong` (Vuông) | 0.9639 | 0.7692 | **0.8556** |
| **Tổng hợp (Macro F1)** | — | — | **`0.9044`** |
| **Báo giả trên ảnh trống (`empty_fp`)** | — | — | **`0 / 6`** |

- **Benchmark trực tiếp trên Raspberry Pi 5** (`--threads 2`, bật hiển thị trực tiếp qua TigerVNC):
  - **Tốc độ trung bình:** **`25.82 AI FPS`** (đỉnh **`30.6 FPS`**)
  - **Độ trễ toàn quy trình:** `p50 = 38.42 ms` | `p95 = 45.77 ms`
- **Kiểm chứng điều khiển sống với cánh tay robot:** Đã xác minh chạy bám mục tiêu **`chu_nhat:xanh_duong`** mượt mà trên khớp đế `J1` qua UART2 ([pi_vision_stm32.py](file:///D:/wrist_seg_v2/pi_vision_stm32.py)).

---

## 6. Mô Hình AI 2 — Nhận Diện Giọng Nói Tiếng Việt Offline (`VoiceCmdNet v1`)

### 6.1. Kiến trúc mạng tự thiết kế (`D:\voice_cmd_v1`)
- **Tiền xử lý DSP thuần NumPy** ([audio_dsp.py](file:///D:/voice_cmd_v1/audio_dsp.py)): Không phụ thuộc `librosa`/`torchaudio`; thu âm mono `16 kHz` cửa sổ **`2.5 giây`** (`40.000` mẫu) → lọc nhấn cao âm (pre-emphasis `0.97` làm rõ phụ âm tiếng Việt `s, x, tr, ch, th`) → phổ **Log-Mel Spectrogram `(1 × 64 × 251)`** chuẩn hóa bất biến âm lượng.
- **Tổng số tham số:** **`115.185` tham số** | File ONNX: **`~0.46 MB`** | Độ trễ suy luận: **`~1–3 ms`**.
- **Cấu trúc mạng đa đầu (Multi-Head)** ([model.py](file:///D:/voice_cmd_v1/model.py)):
  1. **2D Depthwise-Separable Conv Stem:** Quét đặc trưng thời gian–tần số trên ảnh phổ `64 × 251`, nén trục tần số thành chuỗi 1D `96 kênh`.
  2. **1D Dilated TCN + Squeeze-and-Excitation (SE):** Mở rộng trường tiếp nhận (dilation `1, 2, 4`) bao phủ trọn câu lệnh `2.5 giây`.
  3. **Attentive Statistics Pooling:** Tự học trọng số chú ý vào phần có tiếng nói và bỏ qua khoảng im lặng đầu/cuối.
  4. **3 đầu phân loại song song:** `Intent (13 lớp)` + `Shape (5 lớp)` + `Color (6 lớp)`.

### 6.2. Tập 13 nhãn lệnh hỗ trợ đầy đủ (27 mẫu câu chuẩn)
| Nhóm lệnh | Số lượng | Các nhãn lệnh & câu mẫu tiêu biểu |
|---|---:|---|
| **Hệ thống** | 3 | `phan_loai` (*Robot phân loại tất cả*), `dung_lai` (*Robot dừng lại*), `ve_goc` (*Robot về vị trí gốc*) |
| **Điều khiển trực tiếp 6 khớp** | 8 | `sang_trai` (*Quay sang trái*), `sang_phai` (*Quay sang phải*), `nang_len` (*Nâng tay lên*), `ha_xuong` (*Hạ tay xuống*), `vuon_ra` (*Vươn ra trước*), `thu_lai` (*Thu tay lại*), `mo_kep` (*Mở kẹp ra*), `dong_kep` (*Đóng kẹp lại*) |
| **Gắp khối theo hình + màu** | 1 | `gap_vat` kết hợp 10 cặp hình–màu vật lý thật (vd: *Gắp khối vuông màu đỏ*, *Lấy khối chữ nhật xanh dương*...) |
| **Lọc nhiễu / Nói ngoài lề** | 1 | `nhieu_nen` (tiếng quạt, tiếng servo, tiếng gõ bàn, nói chuyện tự do ngoài lệnh → ngăn robot tự chạy nhầm) |

### 6.3. Quy trình thu thập dữ liệu & Huấn luyện
- **Công cụ thu âm GUI tự viết:** [voice_recorder_app.py](file:///D:/voice_cmd_v1/voice_recorder_app.py) + bộ mở nhanh [Mo_App_Thu_Am.bat](file:///D:/voice_cmd_v1/Mo_App_Thu_Am.bat) — tự nhận micro USB `AB17X`, hiển thị dạng sóng thời gian thực, đo ngưỡng vỡ tiếng/nhỏ tiếng, nghe lại tức thì, tự động thu nhiễu nền hàng loạt.
- **Kế hoạch dữ liệu:** **1.360 file `.wav` thật** từ **7 người nói** (Bạn ở 3 khoảng cách/tốc độ + 3 Nữ + 3 Nam, 9 folder) kết hợp **235 mẫu TTS bổ trợ** ([generate_tts_data.py](file:///D:/voice_cmd_v1/generate_tts_data.py)) và tăng cường dữ liệu khi train (dịch thời gian `±0.45s`, biến thiên tốc độ, thay đổi âm lượng, trộn nhiễu nền thật, SpecAugment).
- **Chế độ chạy thực tế trên Pi 5** ([pi_voice_live.py](file:///D:/voice_cmd_v1/pi_voice_live.py)): Hỗ trợ song song cả **Auto-VAD** (tự lắng nghe khi có tiếng nói) và **Push-to-Talk** (nhấn `Enter` để thu cưỡng bức trong phòng hội trường ồn).

---

## 7. Firmware STM32F103 & Giao Thức Điều Khiển

Firmware trong [main.c](file:///C:/Users/Admin/Desktop/PS2_Robot_F103/Core/Src/main.c) (biên dịch bằng Keil MDK-ARM v5, `0 Error, 0 Warning`, đã nạp và kiểm chứng thực tế):
- **Khởi động an toàn chống sụt áp:** Toàn bộ 6 kênh PWM mặc định `FULL_OFF` khi cấp nguồn; khi kích hoạt (`START` hoặc `HOME`) sẽ cấp xung lần lượt từng khớp cách nhau `80 ms` (staggered soft-arm).
- **Hoạt động hợp nhất PS2 + UART2:** Nhận lệnh UART2 ngay cả khi không bật tay cầm PS2; nút `SELECT` trên PS2 luôn có thể ngắt khẩn tất cả servo.
- **Giao thức ASCII qua UART2 (`115200 8N1`, kết thúc bằng `\n`):**
  - `<1..6> <0..180>` — Di chuyển mượt khớp `1..6` tới góc chỉ định.
  - `ALL <a1> <a2> <a3> <a4> <a5> <a6>` — Đồng bộ di chuyển cả 6 khớp.
  - `SPEED <1..180>` — Chỉnh tốc độ tối đa mỗi chu kỳ `20 ms` (mặc định `180` = tức thì; giảm xuống `2..8` để bám mục tiêu cực êm).
  - `HOME` / `OFF` / `PING` / `STATUS` — Về vị trí giữa `90°` / thả lỏng servo / kiểm tra kết nối / đọc trạng thái góc hiện tại.

---

## 8. Cấu Trúc Thư Mục Mã Nguồn

| Module | Đường dẫn | Các tệp cốt lõi |
|---|---|---|
| **Vision AI (`WristSegNet v2`)** | `D:\wrist_seg_v2\` | [model.py](file:///D:/wrist_seg_v2/model.py), [dataset.py](file:///D:/wrist_seg_v2/dataset.py), [train.py](file:///D:/wrist_seg_v2/train.py), [evaluate.py](file:///D:/wrist_seg_v2/evaluate.py), [export_onnx.py](file:///D:/wrist_seg_v2/export_onnx.py), [postprocess.py](file:///D:/wrist_seg_v2/postprocess.py), [pi_wrist_live.py](file:///D:/wrist_seg_v2/pi_wrist_live.py), [pi_vision_stm32.py](file:///D:/wrist_seg_v2/pi_vision_stm32.py) |
| **Voice AI (`VoiceCmdNet v1`)** | `D:\voice_cmd_v1\` | [audio_dsp.py](file:///D:/voice_cmd_v1/audio_dsp.py), [model.py](file:///D:/voice_cmd_v1/model.py), [train.py](file:///D:/voice_cmd_v1/train.py), [export_onnx.py](file:///D:/voice_cmd_v1/export_onnx.py), [voice_recorder_app.py](file:///D:/voice_cmd_v1/voice_recorder_app.py), [pi_voice_live.py](file:///D:/voice_cmd_v1/pi_voice_live.py), [KE_HOACH_THU_1000_MAU.md](file:///D:/voice_cmd_v1/KE_HOACH_THU_1000_MAU.md) |
| **Firmware STM32** | `C:\Users\Admin\Desktop\PS2_Robot_F103\` | [main.c](file:///C:/Users/Admin/Desktop/PS2_Robot_F103/Core/Src/main.c) (kèm bản sao lưu `main_ps2_test_backup.c`, `main_v5_ps2_backup.c`) |
| **Công cụ test phụ trợ** | `C:\Users\Admin\Desktop\Test_Servo_Arduino\` | [Test_Servo_Arduino.ino](file:///C:/Users/Admin/Desktop/Test_Servo_Arduino/Test_Servo_Arduino.ino) (test độc lập 1 servo chân `D2`) |
| **Bản triển khai trên Pi 5** | `/home/huypham/robot_ai/wrist_seg_v2` | Đóng gói sẵn từ [WristSegV2_Pi.zip](file:///D:/wrist_seg_v2/runs/v2_320/WristSegV2_Pi.zip) |

---

## 9. Tiến Độ Hiện Tại & Lộ Trình Hoàn Thiện

- [x] **Hoàn tất Vision AI (`WristSegNet v2`):** Tự thiết kế, train 150 epoch (`Macro F1 = 0.9044`), hiệu chuẩn màu OV5647 (`99.2%`), kiểm chứng live trên Pi 5 đạt **`25.82 FPS`**.
- [x] **Hoàn tất Firmware STM32 + Giao tiếp Pi 5:** Nạp firmware hợp nhất PS2 + UART2, kiểm chứng điều khiển thủ công 6 khớp và bám mục tiêu tự động trên khớp đế.
- [x] **Hoàn tất kiến trúc Voice AI (`VoiceCmdNet v1`) & App thu âm 13 nhãn lệnh:** Đã thu xong folder đầu tiên (`luot_1_ban_gan`: **160 / 160 file `.wav`**).
- [ ] **Đang thực hiện — Thu đủ bộ dữ liệu giọng nói & Train `VoiceCmdNet v1`:** Hoàn tất 8 folder còn lại → huấn luyện trên RTX 4060 (~3 phút) → xuất `voice_cmd_v1.onnx` chạy thử trực tiếp trên Pi 5.
- [ ] **Chờ phần cứng — Lắp nguồn `5V 20A` & Đi dây chống nhiễu:** Thay nguồn tạm `5V 2A`, đi dây công suất riêng cho 6 servo để vận hành đủ tải không rung/nhiễu.
- [ ] **Tích hợp cuối — Chạy song song `Vision + Voice + Gắp thả tự động`:** Hiệu chuẩn 4 mốc khay `C1–C4` trên mặt bàn `60 × 60 cm` và ghép toàn bộ chu trình gắp–phân loại + điều khiển trực tiếp 6 khớp bằng giọng nói trên Pi 5.
