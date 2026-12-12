# Đặc tả Vision (OV5647 / WristSegNet v2) & Voice (VoiceCmdNet v1) cho Mô phỏng Unity 6

- **Dự án:** Cánh tay robot 6-DOF phân loại khối hình & điều khiển giọng nói tiếng Việt (Raspberry Pi 5)
- **Mục tiêu:** Cung cấp đầu vào kỹ thuật chính xác 100% từ code thật cho giai đoạn triển khai Unity 6 (Vision PiP, vật liệu khối hình, bàn làm việc 60×60 cm, hiệu chuẩn `C1–C4`, HUD, Voice 13 lệnh và cầu nối `unity_ai_bridge.py`).
- **Nguồn đối chiếu trực tiếp:**
  - `D:\wrist_seg_v2\postprocess.py`, `pi_wrist_live.py`, `pi_vision_stm32.py`, `export_onnx.py`, `vung_lam_viec_60x60cm.png`, `runs\v2_320\wrist_seg_v2.json`, `runs\v2_320\eval_report.json`
  - `D:\voice_cmd_v1\audio_dsp.py`, `model.py`, `pi_voice_live.py`, `export_onnx.py`, `KE_HOACH_THU_1000_MAU.md`
- **Trạng thái file ONNX hiện tại:**
  - `WristSegNet v2`: **Đã có sẵn** tại `D:\wrist_seg_v2\runs\v2_320\wrist_seg_v2.onnx` (và `wrist_seg_v2.json`, test Macro-F1 = `0.9044`, `empty_fp = 0` tại `threshold = 0.55`).
  - `VoiceCmdNet v1`: Thư mục `D:\voice_cmd_v1\runs\` hiện **chưa có** `voice_cmd_v1.onnx` → `unity_ai_bridge.py` cần tự nạp `voice_cmd_v1.onnx` khi có mặt, đồng thời hỗ trợ chế độ giả lập/test văn bản hoặc mẫu `.wav` khi chưa xuất ONNX.

---

## 1. Bảng 10 cặp hình–màu vật lý hợp lệ & Màu chuẩn Unity Material

### 1.1. Danh mục 10 cặp hình–màu hợp lệ (`VALID_BLOCK_PAIRS`)

Khớp trực tiếp với `VALID_BLOCK_PAIRS` trong `D:\voice_cmd_v1\audio_dsp.py` và 4 ô phân loại trên `D:\wrist_seg_v2\vung_lam_viec_60x60cm.png`:

| STT | Nhãn hình (`shape`) | Nhãn màu (`color`) | Ô phân loại đích | Mã màu Unity Material đề xuất |
|---:|---|---|---|---|
| 1 | `vuong` (Khối vuông) | `do` (Đỏ) | Ô 1 — Khối vuông | `#D72626` |
| 2 | `vuong` (Khối vuông) | `trang` (Trắng) | Ô 1 — Khối vuông | `#F2F3F5` |
| 3 | `tam_giac` (Tam giác) | `do` (Đỏ) | Ô 2 — Tam giác | `#D72626` |
| 4 | `tam_giac` (Tam giác) | `trang` (Trắng) | Ô 2 — Tam giác | `#F2F3F5` |
| 5 | `tru_tron` (Trụ tròn) | `xanh_la` (Xanh lá) | Ô 4 — Trụ tròn | `#24983E` |
| 6 | `tru_tron` (Trụ tròn) | `trang` (Trắng) | Ô 4 — Trụ tròn | `#F2F3F5` |
| 7 | `chu_nhat` (Chữ nhật) | `do` (Đỏ) | Ô 3 — Chữ nhật | `#D72626` |
| 8 | `chu_nhat` (Chữ nhật) | `vang` (Vàng) | Ô 3 — Chữ nhật | `#EEC61C` |
| 9 | `chu_nhat` (Chữ nhật) | `xanh_la` (Xanh lá) | Ô 3 — Chữ nhật | `#24983E` |
| 10 | `chu_nhat` (Chữ nhật) | `xanh_duong` (Xanh dương) | Ô 3 — Chữ nhật | `#1A56D6` |

- **Lưu ý không dùng YOLO:** Hệ thống sử dụng `WristSegNet v2` (`CLASSES = ("chu_nhat", "tam_giac", "tru_tron", "vuong")`) cho mặt nạ hình dạng và `classify_hsv_colors()` trong `postprocess.py` cho 5 màu (`COLORS = ("unknown", "do", "vang", "xanh_la", "xanh_duong", "trang")`).
- Các cặp ngoài bảng trên (ví dụ `vuong + xanh_duong`, `tru_tron + do`, `chu_nhat + trang`, ...) là **không hợp lệ về mặt vật lý** và bị `VoiceCommandPredictor.predict()` từ chối với `note = "invalid_pair:{shape}+{color}"`.

### 1.2. Giá trị RGB chuẩn cho Unity Material (đã kiểm chứng với `postprocess.py`)

Luật HSV trong `D:\wrist_seg_v2\postprocess.py` (`classify_hsv_colors`, OpenCV `H ∈ [0..179], S ∈ [0..255], V ∈ [0..255]`):
- `do`: `(H <= 15 hoặc H >= 155) & S >= 80 & V >= 40`
- `vang`: `16 <= H <= 37 & S >= 85 & V >= 70`
- `trang`: `V >= 130 & (S <= 80 hoặc (80 <= H <= 108 & S <= 188 & V >= 140))` *(nhánh bù ám cyan cho OV5647)*
- `xanh_la`: `(~is_white) & 38 <= H <= 93 & S >= 90 & V >= 32`
- `xanh_duong`: `(~is_white) & 94 <= H <= 138 & V >= 35 & (S >= 190 hoặc (V < 140 & S >= 150))`

Bảng màu sRGB dưới đây đã được chạy kiểm chứng trực tiếp qua `classify_hsv_colors()` trên dải độ sáng `0.55× → 1.10×` (đạt 100% đúng lớp màu):

| Nhãn màu | Hex sRGB | sRGB `(R, G, B)` | Unity `Color(r, g, b)` | OpenCV HSV chuẩn `(H, S, V)` | Biên an toàn với `postprocess.py` |
|---|---|---|---|---|---|
| `do` | `#D72626` | `(215, 38, 38)` | `(0.843, 0.149, 0.149)` | `(0, 210, 215)` | Tâm vùng đỏ, tránh biên vàng (`H=16`) |
| `vang` | `#EEC61C` | `(238, 198, 28)` | `(0.933, 0.776, 0.110)` | `(24, 225, 238)` | Tâm dải `[16..37]`, `V` cao vượt xa `70` |
| `xanh_la` | `#24983E` | `(36, 152, 62)` | `(0.141, 0.596, 0.243)` | `(67, 195, 152)` | Giữa `[38..93]`, tách hẳn vùng bù cyan `[80..108]` |
| `xanh_duong` | `#1A56D6` | `(26, 86, 214)` | `(0.102, 0.337, 0.839)` | `(110, 224, 214)` | `H=110 > 108` và `S=224 >> 190`, không bị nuốt vào `trang` |
| `trang` | `#F2F3F5` | `(242, 243, 245)` | `(0.949, 0.953, 0.961)` | `(110, 3, 245)` | `S=3 << 80`, chịu tối tới `0.55×` vẫn `V >= 135 >= 130` |

**Lưu ý thiết lập Material & Ánh sáng trong Unity 6 để `WristSegNet v2 + postprocess.py` nhận chuẩn:**
1. Dùng vật liệu **nhám (Matte)**: `Metallic = 0.0`, `Smoothness = 0.15–0.25` để tránh lóa specular biến mặt khối màu thành `trang` (`S <= 80, V >= 130`).
2. Ánh sáng bàn làm việc dùng màu trắng trung tính (`#FFFFFF`, ~5500K), có ánh sáng môi trường đủ sáng (`Ambient` đều) để mặt bên khối `trang` không tụt dưới `V < 130`.
3. Nền khay gắp dùng màu gỗ sáng / kem nhạt ít bão hòa (vd: `#EAD8B4`, nhám), tương đồng nền bàn thực tế trong tập train `Robot Blocks 2000`.
4. **Màu viền HUD overlay theo hình (`CLASS_BGR` trong `postprocess.py`, đã quy đổi sang RGB cho Unity UI):**
   - `chu_nhat`: `#FFB428` `RGB(255, 180, 40)`
   - `tam_giac`: `#5AD741` `RGB(90, 215, 65)`
   - `tru_tron`: `#37A5FF` `RGB(55, 165, 255)`
   - `vuong`: `#EB5FD2` `RGB(235, 95, 210)`

---

## 2. Thông số Camera cổ tay OV5647 & Bàn làm việc 60×60 cm

### 2.1. Thông số Camera cổ tay OV5647 (Pi Camera v1.3) trong Unity

| Tham số | Giá trị chuẩn | Ghi chú đối chiếu code & Unity |
|---|---|---|
| Cảm biến thực tế | OmniVision OV5647 (1/4", ống kính 3.6 mm f/2.9) | Gắn trên cổ tay gần ngàm kẹp (Eye-in-Hand) |
| Tỷ lệ khung hình | `4 : 3` | Khớp native `640×480` và ONNX `320×240` |
| Độ phân giải RenderTexture (Unity PiP / Bridge) | **`320 × 240`** *(hoặc `640 × 480` rồi resize `320 × 240`)* | `wrist_seg_v2.onnx` nhận `images: (1, 3, 240, 320)`; `postprocess.py` chạy HSV + grip trên lưới `160 × 120` |
| **Vertical FOV (`Camera.fieldOfView` trong Unity)** | **`41.4°`** | Unity dùng **Vertical FOV** làm tham số chính |
| **Horizontal FOV tham chiếu** | **`53.5°`** *(từ 4:3 + VFOV 41.4° ra ~53.1°–53.5°)* | Phù hợp chuẩn OV5647 (`53.5° × 41.4°`) |
| Tốc độ khung hình mô phỏng | `30 FPS` | Khớp `controls={"FrameRate": 30.0}` trong `pi_vision_stm32.py` |
| Chiều ảnh (`flip180`) | Ảnh từ Unity gửi sang Bridge **để xuôi (`flip180 = false`)** | Trên robot thật camera gắn ngược nên `pi_wrist_live.py` xoay `180°`; trong Unity đặt camera thuận chiều |
| Thứ tự kênh màu vào ONNX | **BGR** (OpenCV convention) | `preprocess_bgr()` và `classify_hsv_colors()` đều nhận ảnh **BGR**; Bridge dùng `cv2.imdecode(..., cv2.IMREAD_COLOR)` từ JPEG/PNG sẽ ra đúng BGR |
| Khoảng cách soi toàn khay gắp (`24×16 cm`) | **`d ≈ 28–30 cm`** vuông góc phía trên tâm khay `(30, 44) cm` | Ở `d = 29 cm`: vùng nhìn ~`29.2 × 21.9 cm`, bao trọn khay `24 × 16 cm` và 4 mốc `C1–C4` |
| Ngưỡng mặc định `WristSegNet v2` | `threshold = 0.55`, `nms_iou = 0.45`, `max_objects = 12`, `color_min = 0.40` | Khớp `wrist_seg_v2.json` & `postprocess.py` |

### 2.2. Bản đồ tọa độ bàn làm việc `60 × 60 cm` (từ `vung_lam_viec_60x60cm.png`)

Hệ tọa độ bản vẽ `2D` trên mặt bàn:
- Gốc `(X = 0, Y = 0) cm` ở **góc dưới-trái** (phía mạch điện/nguồn); `X ∈ [0, 60] cm` sang phải; `Y ∈ [0, 60] cm` tiến về phía khay gắp.
- **Quy đổi đề xuất sang Unity World (mét, Y-up, mặt bàn tại `y_unity = 0`):**
  - `x_unity = (X_cm - 30.0) * 0.01` *(đặt tâm đế robot tại `x_unity = 0` cho tiện đối xứng, hoặc đặt gốc bàn tại `(0, 0, 0)` với `x_unity = X_cm * 0.01` — cần thống nhất 1 quy ước duy nhất giữa Unity và Bridge)*
  - `z_unity = (Y_cm - 22.0) * 0.01` *(nếu lấy tâm đế robot làm gốc `(0, 0, 0)` thì tâm khay nằm ngay tại `(0, 0, +0.22 m)`)*

| Thành phần | Tâm `(X, Y)` (cm) | Kích thước / Phạm vi (cm) | Khoảng cách tới đế `R` (cm) | Ghi chú |
|---|---|---|---|---|
| **Tấm nền bàn làm việc** | `(30.0, 30.0)` | `60.0 × 60.0` (`X: 0..60`, `Y: 0..60`) | — | Lưới chuẩn `5 cm` |
| **Đế Robot 6-DOF** | **`(30.0, 22.0)`** | Đường kính `Ø11.0 cm` (4 lỗ M4) | `0.0` | `R_min = 12 cm` (vùng chết), vùng gắp tối ưu `R = 14–28 cm`, `R_max = 32 cm` |
| **Khay gắp vật (Pick Tray)** | **`(30.0, 44.0)`** | **`24.0 × 16.0`** (`X: 18.0..42.0`, `Y: 36.0..52.0`) | `22.0` | Nằm trọn vùng nhìn OV5647 & vùng với tối ưu |
| **Mốc hiệu chuẩn `C1` (trên-trái)** | **`(20.5, 49.5)`** | Tâm dấu thập đỏ trong khay | `29.1` | Cách mép trong khay `2.5 cm` theo X và Y |
| **Mốc hiệu chuẩn `C2` (trên-phải)** | **`(39.5, 49.5)`** | Tâm dấu thập đỏ trong khay | `29.1` | Khung `C1–C4` rộng `19.0 × 11.0 cm`, tâm `(30.0, 44.0)` |
| **Mốc hiệu chuẩn `C3` (dưới-trái)** | **`(20.5, 38.5)`** | Tâm dấu thập đỏ trong khay | `19.0` | Dùng cho phép biến đổi Homography `pixel → cm` |
| **Mốc hiệu chuẩn `C4` (dưới-phải)** | **`(39.5, 38.5)`** | Tâm dấu thập đỏ trong khay | `19.0` | Thứ tự chuẩn: `[C1, C2, C4, C3]` (cùng chiều kim đồng hồ) |
| **Ô 1 — Khối vuông (`vuong`)** | **`(9.0, 36.0)`** | **`9.0 × 9.0`** (`X: 4.5..13.5`, `Y: 31.5..40.5`) | `25.2` | Đỏ / Trắng |
| **Ô 2 — Tam giác (`tam_giac`)** | **`(9.0, 23.0)`** | **`9.0 × 9.0`** (`X: 4.5..13.5`, `Y: 18.5..27.5`) | `21.0` | Đỏ / Trắng |
| **Ô 3 — Chữ nhật (`chu_nhat`)** | **`(51.0, 36.0)`** | **`9.0 × 9.0`** (`X: 46.5..55.5`, `Y: 31.5..40.5`) | `25.2` | 4 màu (Đỏ / Vàng / X.Lá / X.Dương) |
| **Ô 4 — Trụ tròn (`tru_tron`)** | **`(51.0, 23.0)`** | **`9.0 × 9.0`** (`X: 46.5..55.5`, `Y: 18.5..27.5`) | `21.0` | X.Lá / Trắng |
| **Khu mạch điện & nguồn** | `Y < 13.5` | 3 khối `16 × 9 cm`: Nguồn 5V 20A (trái), STM32+PCA9685+PS2 (giữa), RPi 5 (phải) | — | Vùng cấm va chạm phía sau tay máy |

### 2.3. Quy tắc chuyển đổi điểm gắp (`grip_pixel` → tọa độ bàn & AI Tracking)

- **Gắp vật bằng Homography (tư thế soi khay cố định):**
  Từ 4 tọa độ pixel `(u_i, v_i)` của `C1..C4` trên ảnh camera cổ tay và 4 tọa độ bàn `[(20.5, 49.5), (39.5, 49.5), (20.5, 38.5), (39.5, 38.5)]`, tính ma trận `H = cv2.getPerspectiveTransform(src_px, dst_cm)` → quy đổi trực tiếp `grip_pixel = [gx, gy]` (tâm biến đổi khoảng cách `distanceTransform` lớn nhất bên trong mask) sang `(X_cm, Y_cm)` trên mặt khay.
- **Theo dõi bằng thị giác J1 (`pi_vision_stm32.py`):**
  - Chọn vật khớp `(target_shape, target_color)` có `|gx - frame_w * 0.5|` nhỏ nhất.
  - Sai số ngang `err_px = gx - frame_w * 0.5`, vùng chết `deadband_px = 20` (ở `640 px`, tương đương `10 px` ở `320 px`), hệ số tỉ lệ `kp_deg = 0.07 deg/px` (tại `640 px`), bước tối đa `max_step_deg = 12.0 deg`, chu kỳ gửi tối thiểu `30 ms`.

---

## 3. Đặc tả `VoiceCmdNet v1` — 13 Nhãn Lệnh & 27 Câu Mẫu Tiếng Việt

### 3.1. Thông số đầu vào DSP & Mô hình (`audio_dsp.py`, `export_onnx.py`, `pi_voice_live.py`)

- **Audio đầu vào:** `16,000 Hz`, mono, 16-bit PCM (`float32` chuẩn hóa `[-1.0, 1.0]`), độ dài **`2.5 giây`** (`40,000` mẫu).
- **Trích đặc trưng Log-Mel (pure NumPy):** Pre-emphasis `0.97`, `N_FFT = 512`, `WIN_LENGTH = 400` (25 ms, Hanning), `HOP_LENGTH = 160` (10 ms), `N_MELS = 64` (`80–7600 Hz`), chuẩn hóa `(x - mean) / max(std, 0.6)` → tensor `log_mel` kích thước **`(1, 1, 64, 251)`** `float32`.
- **Đầu ra ONNX (`voice_cmd_v1.onnx`):** `intent_probs` `(1, 13)`, `shape_probs` `(1, 5)`, `color_probs` `(1, 6)`, `attn_weights` `(1, T)`.
- **Ngưỡng mặc định:** `min_confidence = 0.65`, `vad_rms_threshold = 0.025`, `trigger_rms = max(vad_rms, floor_rms * 2.8)`, `cooldown = 0.8s`.

### 3.2. Danh sách đầy đủ 13 nhãn `INTENTS` & ánh xạ hành động Robot trong Unity

Thứ tự index khớp 100% tuple `INTENTS` trong `D:\voice_cmd_v1\audio_dsp.py`:

| Index | Nhãn `intent` | Nhóm | Dùng `shape`/`color`? | Hành động Robot tương ứng trong Unity |
|---:|---|---|---:|---|
| 0 | `nhieu_nen` | Âm tính / Nhiễu | Không (`none`) | **TỪ CHỐI TUYỆT ĐỐI** (`accepted = false`), không gửi lệnh robot, ghi log HUD màu xám |
| 1 | `gap_vat` | Gắp theo chỉ định | **Có** | Tìm khối khớp `(shape, color)` trên khay qua Vision → gắp và thả đúng ô phân loại (Ô 1–4 theo `shape`) |
| 2 | `phan_loai` | Hệ thống | Không (`none`) | Chạy chu trình tự động quét khay và gắp phân loại **lần lượt tất cả** khối đang có về đúng Ô 1–4 |
| 3 | `dung_lai` | Hệ thống | Không (`none`) | Dừng khẩn cấp / hủy hàng đợi lệnh hiện tại, giữ nguyên góc các khớp (`ESTOP / STOP`) |
| 4 | `ve_goc` | Hệ thống | Không (`none`) | Đưa cả 6 khớp mượt về tư thế `HOME` (mặc định `ALL 90 90 90 90 90 90` hoặc tư thế quan sát khay chuẩn) |
| 5 | `sang_trai` | Điều khiển trực tiếp | Không (`none`) | Xoay đế `J1 (Base)` sang trái 1 bước cố định (vd: `±15°` theo quy ước chiều trục J1 trong Unity) |
| 6 | `sang_phai` | Điều khiển trực tiếp | Không (`none`) | Xoay đế `J1 (Base)` sang phải 1 bước cố định |
| 7 | `nang_len` | Điều khiển trực tiếp | Không (`none`) | Nâng đầu kẹp lên (`+ΔZ` qua IK hoặc tăng/giảm phối hợp `J2 Shoulder / J3 Elbow`) |
| 8 | `ha_xuong` | Điều khiển trực tiếp | Không (`none`) | Hạ đầu kẹp xuống (`-ΔZ` qua IK, giới hạn an toàn không đâm xuyên mặt bàn `y_unity >= min_z`) |
| 9 | `vuon_ra` | Điều khiển trực tiếp | Không (`none`) | Vươn tay tới trước (`+ΔR` dọc hướng `J1`, kẹp trong giới hạn `R <= 32 cm`) |
| 10 | `thu_lai` | Điều khiển trực tiếp | Không (`none`) | Thu tay lùi về (`-ΔR` dọc hướng `J1`, kẹp trong giới hạn `R >= 12 cm`) |
| 11 | `mo_kep` | Điều khiển trực tiếp | Không (`none`) | Mở ngàm kẹp `J6 (Gripper)` và nhả vật nếu đang giữ |
| 12 | `dong_kep` | Điều khiển trực tiếp | Không (`none`) | Đóng ngàm kẹp `J6 (Gripper)` và kẹp giữ vật trong vùng ngàm |

**Thứ tự slot phụ trong `audio_dsp.py`:**
- `SHAPES = ("none", "chu_nhat", "tam_giac", "tru_tron", "vuong")`
- `COLORS = ("none", "do", "vang", "xanh_la", "xanh_duong", "trang")`

### 3.3. Quy tắc kiểm duyệt đầu ra giọng nói (Domain Validation — khớp `pi_voice_live.py`)

Mọi kết quả dự đoán từ `VoiceCmdNet v1` đều phải qua bộ lọc sau trước khi gửi vào Robot Controller:
1. Nếu `intent == "nhieu_nen"` → **`accepted = false`**, bỏ qua hoàn toàn (không chạy robot).
2. Nếu `confidence.intent < min_conf` (`0.65`) → **`accepted = false`**, bỏ qua.
3. Nếu `intent != "gap_vat"` → ép `shape = "none"`, `color = "none"`.
4. Nếu `intent == "gap_vat"`:
   - `shape == "none"` **và** `color == "none"` → **`accepted = false`**, `note = "missing_target"`.
   - Cả `shape != "none"` và `color != "none"`, nhưng `color not in VALID_BLOCK_PAIRS[shape]` → **`accepted = false`**, `note = "invalid_pair:{shape}+{color}"`.
   - Nếu chỉ có 1 trong 2 (`shape` hoặc `color`), vẫn hợp lệ (`accepted = true`): Unity lọc theo thuộc tính đã cho và chọn khối gần tâm khung hình nhất.

### 3.4. Bảng đầy đủ 27 câu mẫu tiếng Việt (`RECORDING_PROMPTS`)

Khớp từng ký tự với `RECORDING_PROMPTS` trong `D:\voice_cmd_v1\audio_dsp.py` và `KE_HOACH_THU_1000_MAU.md`:

| STT | Câu mẫu tiếng Việt | `intent` | `shape` | `color` | Kết quả kiểm duyệt |
|---:|---|---|---|---|---|
| 1 | `Robot phân loại tất cả` | `phan_loai` | `none` | `none` | Chấp nhận → Phân loại tất cả |
| 2 | `Robot dừng lại` | `dung_lai` | `none` | `none` | Chấp nhận → Dừng robot |
| 3 | `Robot về vị trí gốc` | `ve_goc` | `none` | `none` | Chấp nhận → Về HOME |
| 4 | `Quay sang trái` | `sang_trai` | `none` | `none` | Chấp nhận → Quay J1 trái |
| 5 | `Quay sang phải` | `sang_phai` | `none` | `none` | Chấp nhận → Quay J1 phải |
| 6 | `Nâng tay lên` | `nang_len` | `none` | `none` | Chấp nhận → Nâng tay |
| 7 | `Hạ tay xuống` | `ha_xuong` | `none` | `none` | Chấp nhận → Hạ tay |
| 8 | `Vươn ra trước` | `vuon_ra` | `none` | `none` | Chấp nhận → Vươn tay |
| 9 | `Thu tay lại` | `thu_lai` | `none` | `none` | Chấp nhận → Thu tay |
| 10 | `Mở kẹp ra` | `mo_kep` | `none` | `none` | Chấp nhận → Mở J6 |
| 11 | `Đóng kẹp lại` | `dong_kep` | `none` | `none` | Chấp nhận → Đóng J6 |
| 12 | `Gắp khối vuông màu đỏ` | `gap_vat` | `vuong` | `do` | Chấp nhận → Gắp → Ô 1 |
| 13 | `Gắp khối vuông màu trắng` | `gap_vat` | `vuong` | `trang` | Chấp nhận → Gắp → Ô 1 |
| 14 | `Gắp khối tam giác màu đỏ` | `gap_vat` | `tam_giac` | `do` | Chấp nhận → Gắp → Ô 2 |
| 15 | `Gắp khối tam giác màu trắng` | `gap_vat` | `tam_giac` | `trang` | Chấp nhận → Gắp → Ô 2 |
| 16 | `Gắp trụ tròn xanh lá` | `gap_vat` | `tru_tron` | `xanh_la` | Chấp nhận → Gắp → Ô 4 |
| 17 | `Gắp trụ tròn màu trắng` | `gap_vat` | `tru_tron` | `trang` | Chấp nhận → Gắp → Ô 4 |
| 18 | `Gắp chữ nhật màu đỏ` | `gap_vat` | `chu_nhat` | `do` | Chấp nhận → Gắp → Ô 3 |
| 19 | `Gắp chữ nhật màu vàng` | `gap_vat` | `chu_nhat` | `vang` | Chấp nhận → Gắp → Ô 3 |
| 20 | `Gắp chữ nhật xanh lá` | `gap_vat` | `chu_nhat` | `xanh_la` | Chấp nhận → Gắp → Ô 3 |
| 21 | `Gắp chữ nhật xanh dương` | `gap_vat` | `chu_nhat` | `xanh_duong` | Chấp nhận → Gắp → Ô 3 |
| 22 | `Lấy hình vuông đỏ` | `gap_vat` | `vuong` | `do` | Chấp nhận → Gắp → Ô 1 |
| 23 | `Lấy hình trụ xanh lá` | `gap_vat` | `tru_tron` | `xanh_la` | Chấp nhận → Gắp → Ô 4 |
| 24 | `Lấy khối chữ nhật xanh dương` | `gap_vat` | `chu_nhat` | `xanh_duong` | Chấp nhận → Gắp → Ô 3 |
| 25 | `Lấy tam giác trắng` | `gap_vat` | `tam_giac` | `trang` | Chấp nhận → Gắp → Ô 2 |
| 26 | `Một hai ba bốn năm sáu` | `nhieu_nen` | `none` | `none` | **Từ chối** (`accepted = false`) |
| 27 | `Hôm nay thử nghiệm cánh tay máy` | `nhieu_nen` | `none` | `none` | **Từ chối** (`accepted = false`) |

---

## 4. Định dạng gói dữ liệu cho Cầu nối Python (`unity_ai_bridge.py`)

### 4.1. Giao thức khuyến nghị

- **Local HTTP + JSON (FastAPI / `http.server` trên `127.0.0.1:8765`)** (hoặc WebSocket cùng schema JSON nếu muốn stream liên tục). HTTP trên `localhost` đơn giản, không cần thư viện ngoài phía Unity (dùng `UnityWebRequest` có sẵn trong Unity 6), độ trễ loopback < 1–2 ms cho ảnh JPEG `320×240` (~8–15 KB).
- Khi khởi chạy `unity_ai_bridge.py`:
  - Tự nạp `D:\wrist_seg_v2\runs\v2_320\wrist_seg_v2.onnx` + `postprocess.py` (`WristONNXDetector`).
  - Tự nạp `D:\voice_cmd_v1\runs\v1\voice_cmd_v1.onnx` + `audio_dsp.py` (`VoiceCommandPredictor`) nếu file tồn tại; nếu chưa có ONNX thì trả `"voice_mode": "rule_fallback"` ở `/health` và hỗ trợ chấm lệnh theo 27 câu mẫu tiếng Việt qua `/voice/parse_text` để Unity test trọn luồng ngay.

### 4.2. `GET /health` — Kiểm tra trạng thái Bridge & Model

```json
{
  "ok": true,
  "bridge_version": "1.0",
  "vision": {
    "loaded": true,
    "model": "wrist_seg_v2.onnx",
    "input_size": [320, 240],
    "threshold": 0.55
  },
  "voice": {
    "loaded": false,
    "mode": "rule_fallback",
    "model": "voice_cmd_v1.onnx",
    "sample_rate": 16000,
    "duration_sec": 2.5,
    "min_confidence": 0.65
  }
}
```

### 4.3. `POST /vision/infer` — Suy luận ảnh Camera cổ tay OV5647

**Request (JSON):**
```json
{
  "frame_id": 1042,
  "width": 320,
  "height": 240,
  "encoding": "jpeg_base64",
  "flip180": false,
  "threshold": 0.55,
  "color_min": 0.40,
  "image_b64": "<base64 JPEG/PNG từ RenderTexture 320x240>",
  "calib_px": {
    "C1": [42.0, 34.0],
    "C2": [278.0, 34.0],
    "C3": [42.0, 186.0],
    "C4": [278.0, 186.0]
  }
}
```
*(Trường `calib_px` là tùy chọn; khi Unity gửi kèm tọa độ pixel 4 mốc `C1–C4`, Bridge tự tính Homography trả thêm `table_cm` cho từng khối. Lưu ý Unity `Texture2D.ReadPixels` có gốc dưới-trái, cần đảm bảo ảnh encode JPEG/PNG đã đúng chiều top-left như ảnh thường trước khi gửi).*

**Response (JSON — khớp cấu trúc `decode_and_extract_fast` trong `postprocess.py`):**
```json
{
  "ok": true,
  "frame_id": 1042,
  "frame_size": [320, 240],
  "objects": [
    {
      "id": 0,
      "shape": "vuong",
      "score": 0.942,
      "color": "do",
      "color_fraction": 0.918,
      "valid_pair": true,
      "target_bin": 1,
      "grip_pixel": [162, 118],
      "box": [138, 94, 186, 142],
      "ambiguous": false,
      "table_cm": [30.2, 44.1],
      "contour_px": [[139, 96], [185, 96], [185, 141], [139, 141]]
    }
  ],
  "timing_ms": {
    "preprocess_ms": 0.4,
    "model_ms": 9.8,
    "decode_ms": 0.6,
    "color_grip_ms": 0.9,
    "total_ms": 11.7
  }
}
```
- `target_bin`: Ánh xạ cứng theo bản vẽ bàn `60×60 cm` (`vuong → 1`, `tam_giac → 2`, `chu_nhat → 3`, `tru_tron → 4`).
- `contour_px`: Danh sách điểm viền mượt (lấy từ `_smooth_roi_contours`, có thể giảm mẫu bằng `approxPolyDP` hoặc gửi dạng mảng `[x, y]` để Unity vẽ overlay lên PiP HUD).

### 4.4. `POST /voice/infer` — Suy luận lệnh giọng nói (`VoiceCmdNet v1`)

**Request (JSON — hỗ trợ 3 kiểu đầu vào linh hoạt):**
```json
{
  "request_id": "v_0017",
  "input_type": "pcm16_base64",
  "sample_rate": 16000,
  "audio_b64": "<base64 PCM 16-bit mono LE 2.5s (40000 samples) hoặc WAV>",
  "text": null,
  "min_conf": 0.65
}
```
- `input_type`:
  - `"pcm16_base64"`: Buffer `AudioClip` từ micro Unity (`16 kHz`, mono, `S16_LE`, 2.5s).
  - `"wav_base64"`: File `.wav` 16 kHz mono (dùng để phát lại 27 câu mẫu đã thu trong `D:\voice_cmd_v1\data\`).
  - `"text"`: Chuỗi câu tiếng Việt trong 27 câu mẫu (dùng khi kiểm thử nhanh trên UI Unity hoặc khi chưa có `voice_cmd_v1.onnx`).

**Response (JSON — khớp 100% đầu ra `VoiceCommandPredictor.predict()` trong `pi_voice_live.py`):**
```json
{
  "ok": true,
  "request_id": "v_0017",
  "mode": "onnx",
  "accepted": true,
  "intent": "gap_vat",
  "shape": "vuong",
  "color": "do",
  "confidence": {
    "intent": 0.964,
    "shape": 0.951,
    "color": 0.973
  },
  "note": "ok",
  "timing_ms": {
    "dsp_ms": 0.85,
    "model_ms": 2.15
  }
}
```
- Khi nhận `nhieu_nen` hoặc cặp không hợp lệ:
  - Ví dụ nhiễu: `"accepted": false, "intent": "nhieu_nen", "shape": "none", "color": "none", "note": "ok"` → Unity **không** kích hoạt robot.
  - Ví dụ sai cặp: `"accepted": false, "intent": "gap_vat", "shape": "vuong", "color": "xanh_duong", "note": "invalid_pair:vuong+xanh_duong"` → Unity từ chối và báo cảnh báo trên HUD.
