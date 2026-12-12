# Hướng Dẫn Kết Nối Raspberry Pi 5 & Kế Hoạch Xây Dựng AI Giọng Nói

## Phần 1: Hướng dẫn chi tiết kết nối Raspberry Pi 5

### Thông tin mặc định của Pi 5 hiện tại
- **Hostname (tên máy):** `HuyPham` → Tên miền nội bộ tự động: **`HuyPham.local`**
- **Username:** `huypham`
- **Thư mục làm việc AI trên Pi:** `/home/huypham/robot_ai/wrist_seg_v2`

---

### A. 3 cách nối mạng giữa Laptop Windows và Pi 5

#### Cách 1: Bắt chung Wi-Fi (ở nhà / phòng Lab)
1. Cho cả Laptop và Pi 5 kết nối vào cùng 1 mạng Wi-Fi.
2. Mở **TigerVNC Viewer**, nhập thẳng:
   ```text
   HuyPham.local
   ```
   *(Dùng `HuyPham.local` giúp tự tìm đúng Pi kể cả khi router cấp lại IP mới).*
3. Nếu muốn kiểm tra số IP cụ thể trên PowerShell của Laptop:
   ```powershell
   ping -4 -n 1 HuyPham.local
   ```

#### Cách 2: Phát Wi-Fi (Mobile Hotspot) từ Laptop (dùng khi mang đi demo/bảo vệ không có Wi-Fi quen)
1. Trên Windows: mở **Settings → Network & internet → Mobile hotspot → Bật ON**.
   *(Nên đặt cố định Tên mạng & Mật khẩu để Pi tự động bắt mỗi khi cấp nguồn).*
2. Đợi 20–30 giây cho Pi kết nối vào Hotspot (sẽ hiện `1 of 8 devices connected` kèm địa chỉ IP kiểu `192.168.137.x` ngay phía dưới trang cài đặt Mobile Hotspot).
3. Mở **TigerVNC**, nhập địa chỉ `192.168.137.x` hiện ra ở bước 2 (hoặc `HuyPham.local`).

#### Cách 3: Cắm dây mạng LAN trực tiếp Laptop ↔ Pi 5 (ổn định nhất khi hội trường nhiễu Wi-Fi)
1. Cắm cáp LAN nối thẳng cổng Ethernet của Laptop với cổng Ethernet của Pi 5.
2. Sau ~10 giây, mở **TigerVNC** hoặc **SSH** gõ thẳng `HuyPham.local` (nhờ giao thức mDNS Link-Local, hai máy tự nhìn thấy nhau không cần bộ phát Wi-Fi).
3. Nếu muốn chia sẻ thêm Internet từ Wi-Fi của Laptop qua dây LAN cho Pi (để `pip install`):
   - Nhấn `Win + R` → gõ `ncpa.cpl` → Enter.
   - Chuột phải vào **Wi-Fi** → **Properties** → tab **Sharing** → tích chọn *Allow other network users to connect...* và chọn **Ethernet**.

---

### B. Các lệnh thao tác nhanh từ PowerShell trên Laptop

1. **Mở Terminal điều khiển Pi từ xa qua SSH (siêu nhẹ, không ngốn CPU Pi như VNC):**
   ```powershell
   ssh huypham@HuyPham.local
   ```

2. **Chép file từ Laptop sang Pi (`scp`):**
   ```powershell
   scp D:\wrist_seg_v2\runs\v2_320\WristSegV2_Pi.zip huypham@HuyPham.local:~/robot_ai/
   ```

3. **Lấy file kết quả/ảnh từ Pi về Laptop:**
   ```powershell
   scp huypham@HuyPham.local:~/robot_ai/wrist_seg_v2/ket_qua.jpg D:\wrist_seg_v2\
   ```

4. **Chạy model thị giác trên Pi 5:**
   ```bash
   cd ~/robot_ai/wrist_seg_v2
   source .venv/bin/activate
   python3 pi_wrist_live.py --model wrist_seg_v2.onnx --threads 2
   ```

---

### C. Xử lý nhanh khi TigerVNC báo lỗi không kết nối được
- **Lỗi `10060 (Timed out)`:** Laptop và Pi đang khác mạng (quên bật Mobile Hotspot, Pi chưa khởi động xong, hoặc gõ IP cũ `192.168.137.2` trong khi Pi đang bắt Wi-Fi `192.168.2.x`). Chạy `ping -4 -n 1 HuyPham.local` để lấy đúng IP hiện tại.
- **Lỗi `10061 (Connection refused)`:** Mạng đã thông nhưng dịch vụ VNC trên Pi chưa chạy. Vào `ssh huypham@HuyPham.local`, gõ `sudo raspi-config` → **Interface Options → VNC → Enable** (hoặc `sudo reboot`).

---

## Phần 2: Kế hoạch xây dựng Model AI Xử lý Giọng Nói tự viết (`VoiceCmdNet`)

### 1. Mục tiêu thiết kế
- **Tự xây kiến trúc 100% bằng PyTorch → xuất ONNX**, không phụ thuộc dịch vụ đám mây (chạy offline hoàn toàn trên Pi 5).
- **Tài nguyên CPU trên Pi 5:** `WristSegNet` đang dùng 2 nhân (`--threads 2`), nên `VoiceCmdNet` tận dụng 2 nhân còn lại (`--threads 2`), thời gian suy luận mục tiêu **< 5 ms / câu lệnh**.
- **Kết hợp mượt với Thị giác:** Giải mã câu nói thành bộ điều khiển có cấu trúc `(Hành động, Hình dạng, Màu sắc)` khớp trực tiếp với đầu ra của `WristSegNet`.

### 2. Kiến trúc đề xuất: `VoiceCmdNet` (Multi-Head Audio Spectrogram Network)
Thay vì coi mỗi câu dài là 1 lớp cứng nhắc, ta tách câu lệnh thành **3 nhánh đầu ra song song (Slot-Intent)**:

- **Đầu vào âm thanh:** Thu âm mono `16,000 Hz` dài `2.0 giây` → biến đổi thành ảnh phổ **Log-Mel Spectrogram `64 dải tần × 200 khung thời gian`**.
- **Backbone nhẹ (~120K–180K tham số, < 0.7 MB ONNX):**
  - `2D Depthwise Separable Conv` trích đặc trưng tần số - thời gian.
  - `1D Dilated Temporal Conv` (TCN) mở rộng vùng nghe toàn câu 2 giây.
  - `Attention Pooling` tự động tập trung vào đoạn có tiếng người, bỏ qua khoảng lặng đầu/cuối.
- **3 Head dự đoán đồng thời:**
  1. **`Intent` (Hành động - 5 lớp):** `gap_vat` | `phan_loai` | `dung_lai` | `ve_goc` | `nhieu_nen` (tiếng ồn/nói chuyện ngoài lề).
  2. **`Shape` (Hình khối - 5 lớp):** `none` | `chu_nhat` | `tam_giac` | `tru_tron` | `vuong`.
  3. **`Color` (Màu sắc - 6 lớp):** `none` | `do` | `vang` | `xanh_la` | `xanh_duong` | `trang`.

**Ưu điểm lớn:** Người nói có thể nói *"gắp khối vuông đỏ"* hoặc *"lấy hình vuông màu đỏ"* mạng đều bắt được `Intent=gap_vat, Shape=vuong, Color=do`, tốn ít mẫu thu âm hơn 3–4 lần và kiểm soát chặt các tổ hợp hợp lệ.

### 3. Lộ trình thực hiện 5 giai đoạn

1. **Giai đoạn 1 — Chuẩn bị Micro & Chốt tập lệnh (Buổi 1):**
   - Cắm USB Micro vào Pi 5, kiểm tra thu âm `16 kHz` bằng `arecord` / `sounddevice`.
   - Chốt bảng câu lệnh chuẩn (các tổ hợp gắp theo hình/màu + dừng + về gốc + phân loại tự động).
2. **Giai đoạn 2 — Thu dữ liệu giọng thật & Tiếng ồn nền (Buổi 1–2):**
   - Dùng script nhắc câu tự động trên Laptop/Pi để thu giọng thật (~15–20 lần/mẫu câu, khoảng 25–30 phút).
   - **Quan trọng:** Thu thêm 3–5 phút tiếng ồn phòng + **tiếng servo MG996R/MG90S đang chạy** làm lớp `nhieu_nen` và trộn vào dữ liệu train để tiếng động cơ robot không gây nhận nhầm lệnh.
   - Bổ sung dữ liệu bằng TTS nhiều giọng + Augmentation (dịch thời gian, đổi tốc độ `0.9x–1.1x`, trộn nhiễu, SpecAugment).
3. **Giai đoạn 3 — Xây `VoiceCmdNet` & Train trên RTX 4060 tại `D:\voice_cmd_v1` (Buổi 2):**
   - Viết `audio_features.py`, `model.py`, `train.py`, `export_onnx.py`.
   - Train trên RTX 4060 (~3–5 phút cho 100 epoch), kiểm tra độ chính xác trên tập test và đảm bảo `false_trigger = 0` trên tiếng ồn servo.
4. **Giai đoạn 4 — Chạy thực tế trên Pi 5 với cơ chế đánh thức nhẹ (Buổi 3):**
   - Dùng bộ phát hiện tiếng nói (VAD theo ngưỡng năng lượng hoặc nút bấm / từ khóa kích hoạt): bình thường tốn < 1% CPU, chỉ khi có người nói mới cắt 2 giây âm thanh chạy ONNX (~3 ms).
5. **Giai đoạn 5 — Hợp nhất `Voice + Vision + STM32` (Buổi 4):**
   - Luồng khép kín: Giọng nói ra `{gap_vat, tru_tron, xanh_la}` → tìm khớp trong danh sách khối `WristSegNet` đang thấy trên camera cổ tay → lấy `grip_pixel` → đổi sang tọa độ robot → gửi UART xuống STM32 thực hiện gắp–thả.
