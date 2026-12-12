# Kịch Bản Demo 5 Phút · Phần Mềm Mô Phỏng Unity 6 (Robot 6-DOF RPi5)

*Dùng cho buổi báo cáo / bảo vệ đồ án hoặc chạy thử nhanh bằng `Builds\Robot6DOF_Sim.exe`.*

---

## Chuẩn bị trước khi trình chiếu (1 phút)
1. *(Tùy chọn bật AI ONNX thật)* Nhấp đúp `bridge\Start_AI_Bridge.bat` để khởi chạy cầu nối `127.0.0.1:8765` nạp sẵn `D:\wrist_seg_v2\runs\v2_320\wrist_seg_v2.onnx`.
2. Nhấp đúp **`Builds\Robot6DOF_Sim.exe`** (hoặc bấm **Play** trên `MainSimulation.unity` trong Unity `6000.5.6f1`).
3. Xác nhận trạng thái ban đầu trên thanh trên là **`CHỜ ARM`** (PWM đang tắt an toàn, mô phỏng đúng cơ chế bảo vệ khi mới cấp nguồn).

---

## 6 bước trình diễn mượt mà (5 phút)

### Bước 1 · Giới thiệu mặt bàn `60 × 60 cm` & góc nhìn Camera (30 giây)
- Kéo chuột phải xoay 360° quanh mặt bàn `60 × 60 cm` để hội đồng thấy đầy đủ: đế robot `(30, 22) cm`, khay gắp `24 × 16 cm` có 10 khối hình–màu vật lý + mốc `C1–C4`, 4 ô phân loại đối xứng, khu điện tử phía sau (nguồn 5V 20A, bo PCB, Raspberry Pi 5, loa, hộp E-STOP).
- Bấm chuyển nhanh các nút **`Toàn cảnh` → `Trên xuống` → `Cận khay` → `Cổ tay`** để giới thiệu camera cổ tay OV5647 PiP (320×240, phát hiện 10 khối + tọa độ Homography `C1–C4`).

### Bước 2 · Kích hoạt hệ thống (`ARM`) & Kiểm tra UART2 `main.c` (30 giây)
- Bấm nút xanh **`ARM`** trên thanh trên → trạng thái chuyển sang sẵn sàng.
- Gõ lệnh **`PING`** rồi **`STATUS`** vào khung **Terminal UART2** (góc dưới phải) → chỉ vào phản hồi `OK PONG` và `OK STATUS ...` tương thích trực tiếp với firmware `PS2_Robot_F103/Core/Src/main.c`.

### Bước 3 · Gắp theo lệnh giọng nói tiếng Việt (`hình + màu`) & Phản hồi loa (1 phút)
- Gõ vào ô **Giọng nói tiếng Việt**: **`Gắp khối vuông màu đỏ`** (hoặc bấm nút nhanh **`Gắp vuông đỏ`**).
- Quan sát:
  - Thanh dưới cùng hiện phụ đề **`Robot trả lời`** (mô phỏng loa `MAX98357A + 4Ω 3W`) và sáng đèn **`MIC: KHÓA (ĐANG NÓI)`** (bán song công chống dội âm).
  - Cánh tay 6-DOF tính IK, vươn tới khối vuông đỏ trong khay, kẹp, nhấc và thả đúng vào **Ô 1 - Vuông** → bộ đếm bên trái tăng `Đúng: 1`.
- Thử tiếp lệnh nhiễu: bấm **`Test Nhiễu nền`** hoặc gõ **`hôm nay trời đẹp quá`** → chỉ rõ hệ thống từ chối an toàn (`nhieu_nen`), robot không chạy nhầm.

### Bước 4 · Trình diễn An toàn Dừng khẩn cấp (`E-STOP`) & Chống chạy lại lệnh cũ (1 phút)
- Bấm **`Phân loại tất cả`** để robot bắt đầu tự động gắp khối.
- Khi cánh tay đang di chuyển giữa chừng, bấm nút đỏ **`E-STOP`** (hoặc gõ **`Robot dừng lại`** / nhấn `Esc`) → robot **dừng ngay lập tức trong 0 ms**, xóa đích cũ và khóa PWM.
- Bấm **`Nhả E-STOP`** → **`ARM`** → nhấn mạnh trước hội đồng rằng **robot đứng yên an toàn, KHÔNG tự chạy lại lệnh cũ** cho đến khi nhận lệnh mới.

### Bước 5 · Chạy trọn chu trình Phân loại toàn bộ khay (1 phút 30 giây)
- Bấm **`Reset Khay`** → **`ARM`** → **`Phân loại tất cả`**.
- Quan sát cánh tay gắp lần lượt toàn bộ 10 khối vào đúng 4 ô phân loại; bộ đếm đạt **`Ô 1: 2 | Ô 2: 2 | Ô 3: 4 | Ô 4: 2`** (Sai = 0).

### Bước 6 · Bật Cầu nối Live AI (`HTTP 8765`) & Điều khiển thủ công (30 giây)
- Nếu đã bật `Start_AI_Bridge.bat`, bấm nút **`Bridge AI: Local`** chuyển sang **`HTTP 8765`** để chiếu trực tiếp kết quả suy luận từ tệp **`wrist_seg_v2.onnx`** thật lên khung PiP.
- Kéo thử thanh trượt `J1–J6` hoặc nhấn phím `A/D`, `W/S`, `Space` để minh họa chế độ điều khiển thủ công thay tay cầm PS2.

---

## Bảng tra nhanh 13 nhãn lệnh tiếng Việt (27 câu mẫu chuẩn)
- **Hệ thống (3):** `Robot phân loại tất cả` (`phan_loai`) · `Robot dừng lại` (`dung_lai`) · `Robot về vị trí gốc` (`ve_goc`)
- **6 khớp (8):** `Quay sang trái` · `Quay sang phải` · `Nâng tay lên` · `Hạ tay xuống` · `Vươn ra trước` · `Thu tay lại` · `Mở kẹp ra` · `Đóng kẹp lại`
- **Gắp vật (1 × 10 cặp hợp lệ):** `Gắp khối vuông màu đỏ/trắng` · `Gắp khối tam giác màu đỏ/trắng` · `Gắp khối trụ tròn màu xanh lá/trắng` · `Gắp khối chữ nhật màu đỏ/vàng/xanh lá/xanh dương`
- **Từ chối an toàn (1):** `nhieu_nen` (câu ngoài lệnh hoặc cặp hình–màu không tồn tại như *khối vuông xanh dương*)
