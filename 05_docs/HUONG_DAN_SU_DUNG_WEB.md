# HƯỚNG DẪN SỬ DỤNG CHI TIẾT WEB CONTROL STATION (ROBOT 6-DOF DUAL-AI)

Tài liệu này giải thích toàn diện **cách khởi chạy, cấu trúc giao diện, cơ chế lưu trữ dữ liệu (Database/File), hệ thống phân quyền, luồng API và quy trình hiệu chuẩn (Calibrate)** của ứng dụng Web điều khiển Cánh tay Robot 6-DOF chạy trên Raspberry Pi 5.

---

## 1. Cách khởi động & Truy cập Web

### Bước 1: Khởi chạy server trên Raspberry Pi 5
```bash
cd ~/robot_ai/robot_6dof
bash Chay_Web_Robot.sh
```
Lệnh trên chạy file `pi_web_app.py` bằng môi trường ảo `~/robot_ai/wrist_seg_v2/.venv/bin/python3`, kết nối STM32 qua `/dev/ttyAMA0` (`115200 bps`), mở Camera OV5647, nạp 2 model AI (`wrist_seg_v2.onnx` + `voice_cmd_v1.onnx`), mở loa `MAX98357A` và mở Web Server tại cổng **`8080`**.

### Bước 2: Mở trên Laptop hoặc Điện thoại (cùng Wi-Fi / LAN)
- **Địa chỉ chính:** `http://192.168.2.12:8080` *(hoặc thay bằng IP thực tế của Pi 5, hoặc `http://HuyPham.local:8080`)*
- **Trang in/quét mã QR cho người khác vào xem:** `http://192.168.2.12:8080/qr`
- **Cài như App điện thoại (PWA):** Trên Chrome/Safari điện thoại → chọn *"Thêm vào màn hình chính (Add to Home Screen)"*.
- **Mã PIN Quản trị (Admin) mặc định:** `1234` *(có thể đổi trong Tab Quản trị)*.

---

## 2. Kiến trúc Web & Dữ liệu (Database) lưu ở đâu?

> **Câu hỏi Hội đồng rất hay hỏi:** *"Web của em dùng Database gì? Dữ liệu calib, cấu hình, nhật ký lưu ở đâu?"*

### Vì sao KHÔNG dùng MySQL / MongoDB mà dùng File-Based JSON Storage?
Trên hệ thống nhúng thời gian thực (Raspberry Pi 5 đang chạy đồng thời 2 mạng Neural AI + xử lý ảnh 40 FPS + điều khiển servo 28–50 Hz), việc cài hệ quản trị CSDL nặng (MySQL/PostgreSQL) tốn RAM, chậm I/O và dễ lỗi dịch vụ khi rút nguồn đột ngột. Thay vào đó, hệ thống thiết kế theo kiến trúc **Zero-Dependency Embedded Storage (thuần Python stdlib + JSON/PNG + In-Memory Telemetry)** — khởi động trong **< 2 giây**, dễ sao lưu bằng 1 lệnh `cp`, không bao giờ hỏng DB.

### Bản đồ chi tiết toàn bộ nơi lưu trữ dữ liệu

| Dữ liệu | Nơi lưu cụ thể | Loại lưu trữ | Khi nào ghi / xóa? |
|---|---|---|---|
| **Dữ liệu Hiệu chuẩn (Calib 9 điểm TPS, OBSERVE, 4 Ô thả, góc kẹp, giới hạn khớp)** | `~/robot_ai/robot_6dof/robot_calib.json` *(trên thẻ nhớ Pi 5)* | **File JSON bền vững** *(tắt máy không mất)* | Tự động lưu ngay (`_persist_calib()`) mỗi khi bạn bấm Lưu bất kỳ mục nào trong Tab Calib. |
| **Mã PIN Quản trị & Chế độ khóa Khách** | `~/robot_ai/robot_6dof/app_config.json` *(trên thẻ nhớ Pi 5)* | **File JSON bền vững** | Tự động lưu khi Admin đổi mã PIN hoặc bật/tắt *"Khách: Chỉ xem"*. |
| **Ảnh mẫu Khóa Khay Thị Giác (Visual Tray-Lock)** | `~/robot_ai/robot_6dof/tray_lock_ref.png` *(trên thẻ nhớ Pi 5)* | **File ảnh PNG bền vững** | Lưu khi bấm *"🔒 Chụp Khóa Khay"* ở Bước 3D; tự xóa khi lưu `OBSERVE` mới. |
| **Bản sao lưu Calib chuẩn (nếu bạn tự backup)** | `~/robot_ai/robot_6dof/robot_calib_chuan.json` | **File JSON backup** | Phục hồi bất cứ lúc nào bằng `cp robot_calib_chuan.json robot_calib.json`. |
| **Trạng thái thời gian thực** *(6 góc khớp, FPS, danh sách vật đang thấy, cờ STM32/PCA/PS2)* | **RAM của tiến trình `pi_web_app.py`** (`RobotWebController.state`) | **In-Memory** *(bảo vệ bằng `RLock`)* | Cập nhật liên tục 28–40 lần/giây; trình duyệt đọc mỗi `250 ms` (4 Hz) qua `GET /api/state`. |
| **Nhật ký hoạt động (Logs)** | **RAM** (`self.logs`, `deque(maxlen=80)`) | **In-Memory vòng tròn** | Giữ 80 dòng log mới nhất, hiển thị 30 dòng gần nhất trên Web + in ra Terminal Pi 5. |
| **Lịch sử thực nghiệm gắp & đáp ứng PID/Fuzzy/KSMC** | **RAM** (`self.exp_records` tối đa 200 chu trình, `self.pid_ibvs.history` 90 điểm) | **In-Memory → Xuất file CSV** | Tải về máy tính dưới dạng file Excel/CSV tại `GET /api/experiment/csv`. |
| **Phiên đăng nhập Admin & Danh sách thiết bị Online** | **RAM** (`self.admin_tokens`, `self.clients`) + **Trình duyệt (`localStorage` / `sessionStorage`)** | **Token ngẫu nhiên 256-bit** (`X-Admin-Token`) | Thiết bị tự xóa khỏi danh sách online sau 10s không kết nối; token lưu trên trình duyệt nếu tick *"Ghi nhớ quyền Admin"*. |
| **Luồng hình ảnh Camera trực tiếp** | **RAM** (`self.latest_jpeg` + `Condition`) | **MJPEG Stream** (`GET /video_feed`) | Đẩy từng khung ảnh JPEG nén chất lượng `78%` tới tất cả trình duyệt đang mở đồng thời. |

### Cấu trúc bên trong file `robot_calib.json` (quan trọng nhất!)
```json
{
  "observe": [70, 100, 170, 140, 147, 150],
  "grip_open": 150,
  "grip_close": 50,
  "grip_squeeze_deg": 16,
  "lift_j2_delta": 18,
  "lift_j3_delta": -10,
  "grasp_trim": [0, 0, 0, 0, 0, 0],
  "joint_limits": [[0,180],[0,180],[0,180],[0,180],[0,180],[0,180]],
  "corners": {
    "C1": {"pixel": [145, 143], "angles": [80, 6, 144, 143, 36, 114]},
    "C2": {"pixel": [503, 117], "angles": [58, 8, 136, 137, 44, 114]},
    "C3": {"pixel": [557, 381], "angles": [49, 22, 180, 109, 100, 114]},
    "C4": {"pixel": [133, 421], "angles": [94, 23, 178, 143, 101, 114]}
  },
  "extra_points": [
    {"name": "P1", "pixel": [344, 247], "angles": [70, 26, 180, 133, 66, 114]}
  ],
  "bins": {
    "vuong": [131, 23, 170, 140, 62, 114],
    "tam_giac": [159, 32, 180, 140, 81, 114],
    "tru_tron": [0, 32, 180, 100, 75, 114],
    "chu_nhat": [17, 23, 170, 140, 62, 114]
  },
  "slot_snap_enabled": false,
  "slot_snap_radius_px": 85,
  "tray_lock_enabled": false,
  "eye_in_hand_enabled": false
}
```

---

## 3. Hướng dẫn chi tiết từng khu vực trên Giao diện Web

### A. Thanh trạng thái & An toàn trên cùng (Header Bar)
- **`👥 N`**: Số thiết bị (laptop/điện thoại) đang mở web cùng lúc.
- **5 Đèn trạng thái (Xanh = OK, Vàng = Chưa kết nối/Giả lập):**
  - `STM32 OK`: Kết nối UART2 tới STM32F103 thông suốt.
  - `CAM OK`: Camera OV5647 đang hoạt động.
  - `MIC OK`: Micro USB + Voice AI sẵn sàng.
  - `CALIB OK`: Đã đủ 4 góc `C1–C4` hợp lệ + ít nhất 1 ô thả.
  - `🛡️ 180s` / `❄️ OFF`: Đếm ngược **Auto-OFF** tự thả lực toàn bộ 6 servo khi không thao tác để chống nóng/cháy servo.
- **Nút phân quyền & Tiện ích:**
  - `👤 Khách • PIN 🔒` / `👑 Admin`: Mở hộp thoại nhập PIN (`1234`) để mở khóa Tab **Calib** và Tab **Quản trị**.
  - `📱 Mã QR`: Hiện mã QR mời điện thoại khác quét vào điều khiển chung.
  - `⚡ Giữ lực` (`HOLD`): Cấp lại xung PWM giữ nguyên góc hiện tại.
  - `🔓 Thả` (`OFF`): Ngắt PWM toàn bộ 6 servo (`FULL_OFF` trên PCA9685) để tay rũ mềm, nguội servo.
  - `🛑 STOP`: **Dừng khẩn cấp tức thì** — luôn được phép bấm từ **MỌI thiết bị** (kể cả khi Khách đang bị khóa Chỉ xem!).

---

### B. Cột trái — Khung Camera Cổ tay & Nhật ký
1. **Khung hình trực tiếp (`640×480` MJPEG, ~35–40 FPS):**
   - **Khung xanh lá đậm (`C1–C2–C3–C4`)**: 4 góc đã hiệu chuẩn của khay gỗ.
   - **Viền xanh ngọc mảnh (`+5%`)**: Vùng nhận diện hợp lệ (`ROI`) ôm khít khay gỗ, loại bỏ hoàn toàn vòng tròn in trên giấy ở bên ngoài.
   - **Các chấm tím (`P1, P2, P3, P4, P5`)**: Các điểm bù cong phi tuyến **Thin-Plate Spline (TPS)**.
   - **Vòng tròn xanh lá lớn quanh `C/P`** *(chỉ hiện khi bật `Khóa Ô Chuẩn 100%`)*: Vùng bắt dính 100% góc đã dạy.
   - **Đường viền màu + Chấm đỏ tâm gắp**: Kết quả phân đoạn thực thể (`WristSegNet v2`) + tâm hình tròn nội tiếp (`Distance Transform`).
2. **Tính năng CHẠM / CLICK ĐỂ GẮP ĐÚNG VẬT (Click-to-Pick):**
   - Khi đang ở **Tab 1 (`🤖 AI & Lệnh`)**, chỉ cần **click trực tiếp vào bất kỳ khối gỗ nào trên màn hình camera** hoặc **bấm vào các thẻ nút xanh bên dưới camera** (`🎯 vuong 87% • do`) → robot tự động đi gắp **chính xác cái khối ở vị trí đó** rồi bỏ vào đúng ô phân loại!
3. **Nhật ký hoạt động (`📟 Nhật ký hoạt động`):**
   - Hiển thị 30 dòng log mới nhất (góc khớp, chiến lược gắp `[GRASP PLAN]`, kết quả xác nhận vòng kín `[FEEDBACK OK]`, lệnh giọng nói `[VOICE]`).
   - Nút `🔍 STATUS` gọi lệnh `STATUS` hỏi thẳng trạng thái thực từ STM32.
   - Khi đăng nhập **Admin**, hiện thêm ô gõ **lệnh UART2 trực tiếp** (VD: `1 90`, `SPEED 3`, `REINIT`, `OFF`).

---

### C. 4 Tab Chức năng ở Cột phải

#### Tab 1: `🤖 AI & Lệnh` *(Khách & Admin đều dùng được)*
1. **Giọng nói Tiếng Việt (`VoiceCmdNet v1`):**
   - `🟢 Tự nghe liên tục: BẬT/TẮT`: Chế độ Auto-VAD rảnh tay 24/7 — tự đo độ ồn nền phòng và kích hoạt ghi 2.5s khi bạn cất tiếng nói.
   - `🎤 Nói ngay (2.5s)`: Chế độ bấm nút Push-to-Talk (hữu ích khi phòng bảo vệ ồn ào).
   - **Thanh Mức Mic (RMS):** vạch đỏ là ngưỡng kích hoạt tự động.
2. **Gắp vật & Phân loại tự động:**
   - Chọn **`Hình`** + **`Màu`** → bấm **`🎯 Gắp vật đã chọn`**.
   - **`♻️ Phân loại tất cả`**: Tự động gắp lần lượt toàn bộ các khối trong khay bỏ vào đúng 4 ô phân loại cho tới khi khay trống.
   - **`👁️ Bám 6 khớp`**: Bật bám mục tiêu thời gian thực (`28 Hz`, hỗ trợ cả cầm khối trên tay lẫn di chuyển trên khay); tick **`Vật đứng yên 1.5s → Tự động tiến tới GẮP`** để tự khóa mục tiêu và gắp luôn!
   - **`🏠 Về gốc`**: Thu tay gọn gàng về tư thế nghỉ cân bằng (`[obs_j1, 96, 72, obs_j4, 92, open]`).
   - **`👀 Nhìn khay`**: Đưa tay về đúng tư thế `OBSERVE` bằng quỹ đạo khử rơ 1 chiều.
3. **So sánh Điều khiển Thị giác Vòng kín (IBVS + Kalman):**
   - Chuyển nóng 3 thuật toán ngay khi đang bám vật: **`🧠 Fuzzy-PID (49 luật)`**, **`📐 PID Kinh điển`**, **`⚡ Trượt KSMC`**.
   - Vẽ đồ thị sai số `e(t)` trực tiếp và tính 4 chỉ số đánh giá học thuật: **RMSE**, **Sai số xác lập (`Ess`)**, **Độ vọt lố (`Overshoot %`)**, **Thời gian xác lập (`Ts`)**.
4. **Lệnh điều khiển nhanh:** 8 nút giả lập nhanh các lệnh di chuyển (trái/phải/nâng/hạ/vươn/thu/mở/đóng kẹp).

#### Tab 2: `🕹️ 6 Khớp` *(Điều khiển thủ công + Động học DH)*
1. **Động học Thuận Denavit–Hartenberg (TCP Thực):** Hiển thị tức thời tọa độ đầu kẹp `(X, Y, Z)` mm, bán kính `R`, góc nghiêng `Pitch`, chỉ số linh hoạt **Yoshikawa `w(q)`** (cảnh báo khi gần điểm kỳ dị), và nút **`Bảng DH`** xem bảng tham số 5 khâu.
2. **Điều khiển 6 khớp (`J1–J6`) & Thanh tốc độ (`Speed 1–6`):** Kéo thanh trượt hoặc bấm `-5 / +5` từng khớp.
3. **Động học Ngược (IK — Giải tích + DLS Jacobian):** Nhập tọa độ mục tiêu `(X, Y, Z, Pitch)` → bấm **`📐 Xem nghiệm IK`** để kiểm tra góc khớp & sai số `FK↔IK (mm)` → bấm **`🚀 Chạy Quintic`** để robot di chuyển theo quỹ đạo bậc 5 mượt mà tới đúng tọa độ đó.

#### Tab 3: `🔒 Calib` *(Chỉ dành cho Quản trị viên — Admin)*
- **Lái nhanh 6 khớp & Kẹp thử tại chỗ:** Nút phối hợp (`Hạ thấp / Nâng cao / Vươn xa / Thu gần`), nút jog `-10 / -3 / +3 / +10` từng khớp, `Kẹp thử khối`, `Mở kẹp ra`.
- **Bước 1 — Lưu góc Mở & Đóng kẹp (`J6`):** Lưu `grip_open` (hiện `150°`) và `grip_close` (hiện `50°`). Lưu `grip_open` tự đồng bộ cho cả `OBSERVE` và mọi chu trình gắp/thả mà không cần calib lại các góc!
- **Bước 2 — Lưu tư thế Nhìn khay (`OBSERVE`):** Tư thế chuẩn nhìn rõ cả 4 góc khay gỗ. *(Tuyệt đối không đổi `OBSERVE` sau khi đã calib `C1–C4`!)*.
- **Bước 3 — Hiệu chuẩn 4 góc khay (`C1 → C2 → C3 → C4` theo chiều kim đồng hồ):**
  - Mỗi góc gồm 2 phần tách biệt: **`🔴 AI` / `Chấm`** (tọa độ pixel trên ảnh ở `OBSERVE`) và **`🤖 Góc`** (6 góc servo ôm đúng khối ở góc đó). Nút **`▶`** đưa tay hạ chậm chống rơ tới kiểm tra lại góc đã lưu.
  - Nút **`🎯 Thử hạ kẹp mở`**: Dùng để test độ chính xác nội suy (hạ ngàm mở mà không bóp khối).
- **Bước 3B — Tinh chỉnh siêu chuẩn TPS (`P1..Pn`):** Thêm các điểm bù giữa khay & 4 cạnh để khử độ cong cung tròn cánh tay (từ 5 điểm trở lên tự chuyển từ nội suy song tuyến tính sang **Thin-Plate Spline**).
- **Bước 3C — Bù lệch nhanh toàn khay (`grasp_trim`):** Dịch đồng loạt cả mặt phẳng gắp (`±2° J1/J2/J3`, `±3° J5`) mà không cần chấm lại 4 góc.
- **Bước 3D — Sửa Lệch 1-Chạm, Khóa Ô Chuẩn & Tray-Lock:**
  - **`✨ Sửa lệch chỗ vừa thử (Tự học TPS)`**: Sau khi bấm `Thử hạ kẹp mở` thấy lệch nhẹ → nhích 6 khớp vào giữa khối → bấm 1 nút là tự học điểm mới!
  - **`📌 Khóa Ô Chuẩn 100%`**: Dành cho lúc bảo vệ đồ án — đặt khối vào trong vòng xanh lá quanh `C1–C4 / P1–Pn` là robot bay thẳng góc đã dạy (0 mm sai số nội suy).
  - **`🔒 Chụp Khóa Khay` / `🔓 Tray-Lock`**: Bù dịch chuyển khung khay bằng biên Sobel (mặc định TẮT với servo Digital `TD-8120MG` cho TPS thuần không nhiễu).
- **Bước 4 — Lưu 4 ô thả phân loại:** Lưu góc thả cho `Vuông`, `Tam giác`, `Trụ tròn`, `Chữ nhật`.
- **Bước 5 — Độ nhấc (`Nhấc J2`, `Nhấc J3`) & Lực siết thêm (`✊ Siết thêm`)**: Khuyến nghị `Siết thêm = 10°–12°` khi đã bọc cao su chống trượt lên ngàm kẹp.

#### Tab 4: `🔒 Quản trị` *(Chỉ dành cho Admin)*
- Quản lý danh sách thiết bị đang kết nối, bật/tắt chế độ **`👀 Khách: CHỈ XEM`**, đổi **Mã PIN Quản trị**.
- Tinh chỉnh thông số học thuật: `Kp, Ki, Kd, Deadband`, bật/tắt **Kalman 2D**, **Quỹ đạo Quintic bậc 5**, **Retry vòng kín**, tải file thực nghiệm CSV (`GET /api/experiment/csv`).
- **Lá chắn Bảo vệ Servo:** Cài giới hạn góc `[Min..Max]` cho từng khớp (đẩy trực tiếp xuống STM32 bằng lệnh `LIMIT`), thời gian `Auto-OFF`, góc `Soft-Relax` chống nóng kẹp.
- **Chẩn đoán phần cứng:** Đảo chiều xoay đế (`base_dir`), chỉnh ngưỡng tự tin AI (`threshold`), lật camera `180°`, test rung từng khớp, test phát âm thanh loa `MAX98357A`.

---

## 4. Tóm tắt toàn bộ REST API của Backend (`pi_web_app.py`)

| Phương thức | Endpoint | Quyền | Chức năng |
|---|---|---|---|
| `GET` | `/` | Công khai | Trả về giao diện PWA `web_ui.html` |
| `GET` | `/qr` | Công khai | Trang hiển thị mã QR kết nối nhanh |
| `GET` | `/video_feed` | Công khai | Luồng video MJPEG trực tiếp (`multipart/x-mixed-replace`) |
| `GET` | `/api/state` | Công khai | Trả JSON toàn bộ trạng thái robot, FK, PID, detections, calib, logs |
| `GET` | `/api/experiment/csv` | Công khai | Tải file báo cáo thực nghiệm UTF-8 CSV |
| `POST` | `/api/auth/login` / `logout` | Công khai | Đăng nhập Admin bằng PIN → nhận `X-Admin-Token` |
| `POST` | `/api/cmd` | Khách / Admin | Thực thi `STOP` (mọi người), `PICK` (có thể kèm `gx, gy`), `SORT_ALL`, `TOGGLE_TRACK`, `HOME`, `OBSERVE`, `OPEN_GRIP`, `CLOSE_GRIP`, `SPEED`, `OFF`, `HOLD`, `VOICE_PTT`, `SET_CTRL_MODE`, `RAW` (Admin)... |
| `POST` | `/api/servo`, `/api/all` | Khách / Admin | Điều khiển 1 khớp hoặc đồng thời 6 khớp |
| `POST` | `/api/ik/preview`, `/api/ik/goto` | Khách / Admin | Tính & chạy Động học ngược 6-DOF |
| `POST` | `/api/calib/*` | **Chỉ Admin** | Lưu `save`, `goto`, `test_point`, `extra_px/save/delete`, `correct_last`, `trim`, `slot_snap`, `lock_tray_ref`, `tray_lock_toggle`, `reset` |
| `POST` | `/api/safety`, `/api/control/pid`, `/api/admin/*` | **Chỉ Admin** | Cập nhật giới hạn an toàn, tham số PID/Fuzzy/KSMC/Kalman, đổi PIN & phân quyền Khách |
