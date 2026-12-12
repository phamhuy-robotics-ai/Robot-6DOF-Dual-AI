# Phần Mềm Mô Phỏng Unity 6 · Cánh Tay Robot 6-DOF Raspberry Pi 5

> **Trạng thái nghiệm thu độc lập (Hoà · 05/12/2026 — `04_verification/unity_qa_report.md`):** **PASS trong phạm vi mô phỏng**
> - **Unity `6000.5.6f1`:** 0 lỗi biên dịch · **EditMode 13/13 PASS** · **PlayMode 7/7 PASS** · **Fixture QA độc lập 4/4 PASS**
> - **Cầu nối Python AI Bridge (`127.0.0.1:8765`):** **10/10 PASS** (nạp trực tiếp `D:\wrist_seg_v2\runs\v2_320\wrist_seg_v2.onnx`)
> - **Bản chạy độc lập Windows x64:** `Builds\Robot6DOF_Sim.exe` (build exit 0, smoke test cửa sổ sống 12s, đóng exit 0, `Player.log` 0 lỗi; DLL SHA-256 `b58faf1194d307f040a66ebf2ddc3ef8cc7cd9b8c2b81d35a8967cf02c959bbd`)

---

## 1. Cách chạy nhanh trong 30 giây

### Cách 1: Chạy trực tiếp bản `.exe` *(không cần mở Unity)*
1. Mở thư mục `C:\Users\Admin\Desktop\Robot_6DOF_RPi5_Unity_Sim\Builds\`.
2. Nhấp đúp **`Robot6DOF_Sim.exe`** *(lưu ý: khi chép sang máy khác, phải copy nguyên cả thư mục `Builds\`, không tách riêng file `.exe`)*.
3. Bấm nút xanh **`ARM`** trên thanh trên cùng rồi bấm **`Phân loại tất cả`** (hoặc gõ lệnh tiếng Việt / UART2).

### Cách 2: Mở trong Unity Hub (`6000.5.6f1`)
1. Mở **Unity Hub** → **Add project from disk** → chọn `C:\Users\Admin\Desktop\Robot_6DOF_RPi5_Unity_Sim`.
2. Mở bằng phiên bản **Unity `6000.5.6f1`**, mở scene `Assets/Scenes/MainSimulation.unity` và bấm **Play**.
3. Nếu cần dựng lại scene từ đầu: trên thanh menu chọn **`HuyRobotics → Build Main Simulation Scene`**.

### Cách 3: Bật Cầu nối AI Python thật (`WristSegNet v2` ONNX)
1. Nhấp đúp **`bridge\Start_AI_Bridge.bat`** (hoặc chạy `python bridge\unity_ai_bridge.py`).
2. Trong ứng dụng Unity, bấm nút **`Bridge AI: Local`** ở góc trên phải để chuyển sang **`HTTP 8765`** — khung PiP OV5647 sẽ nhận trực tiếp kết quả suy luận từ `D:\wrist_seg_v2\runs\v2_320\wrist_seg_v2.onnx` (và tự động nạp `voice_cmd_v1.onnx` khi bạn xuất model giọng nói).

---

## 2. Tính năng đã hoàn thiện & Phạm vi xác minh

| Phân hệ | Mô tả & Bằng chứng xác minh |
|---|---|
| **Bàn `60 × 60 cm` tỉ lệ 1:1** | Phủ đúng bản vẽ gốc `vung_lam_viec_60x60cm.png`: đế robot `(30, 22) cm`, khay `24 × 16 cm` tại `(30, 44) cm` với 4 mốc `C1–C4`, 4 ô `9 × 9 cm` (`Ô 1 Vuông`, `Ô 2 Tam giác`, `Ô 3 Chữ nhật`, `Ô 4 Trụ tròn`) có bộ đếm đúng/sai tự động (test phân loại đủ 10 khối cho `2/2/4/2`), khu điện tử phía sau `y = 0..14 cm`. |
| **Cánh tay 6-DOF + FK/IK** | 6 khớp (`CH0/1/2/5/10/15`), nội suy mượt 50 Hz (20 ms/tick), staggered soft-arm 80 ms. FK↔IK góc liên tục đạt sai số tối đa **`0,000075 mm`** trên 1.403 pose hợp lệ *(làm tròn sang góc nguyên UART sai số max `4,263 mm` — nguồn `docs/PHASE1_HANDOFF.md`)*. |
| **Giao thức STM32 (`main.c`) & E-STOP** | Hỗ trợ đầy đủ `<1..6> <0..180>`, `ALL <a1..a6>`, `SPEED <1..180>`, `HOME`, `OFF`, `PING`, `STATUS` ngay trong Terminal UART2. Nút **E-STOP** xóa hàng đợi/đích cũ, chặn phản hồi HTTP trễ bằng `safetyEpoch`, và yêu cầu **Nhả E-STOP → ARM → lệnh mới** mới bật lại PWM. |
| **Camera cổ tay OV5647 PiP** | Gắn tại `Arm.WristCameraMount`, độ phân giải `320 × 240`, Vertical FOV `41,4°`, vẽ bounding box + tâm gắp + nhãn `hình:màu` + Homography `C1–C4`. Hỗ trợ chế độ Nội bộ (mặc định) và Live ONNX (`HTTP 8765`). |
| **13 nhãn Giọng nói tiếng Việt & TTS** | Đủ 13 nhãn / 27 câu mẫu tiếng Việt (có dấu & không dấu): 3 lệnh hệ thống, 8 lệnh 6 khớp, `gap_vat` (10 cặp hợp lệ) và lọc cứng `nhieu_nen` / `conf < 0.65` / cặp không hợp lệ. Phản hồi âm thanh giả lập `MAX98357A + loa 4Ω 3W` kèm khóa mic bán song công (`Robot dừng lại` luôn dừng cục bộ tức thì 0 ms). |
| **Điều khiển thủ công & Camera** | 6 thanh trượt `J1–J6` + `SPEED`, bàn phím (`A/D`, `W/S`, `Q/E`, `R/F`, `Z/C`, `Space`, `H`, `Esc`), hỗ trợ Gamepad/PS2, 4 góc camera + Orbit chuột phải/zoom/pan. |

### Phạm vi rõ ràng (tránh nhầm lẫn khi bảo vệ / demo)
- **Giọng nói (`VoiceCmdNet v1`):** Hiện chạy qua nhập văn bản tiếng Việt / nút lệnh nhanh (parser 13 nhãn + 27 câu mẫu) vì `D:\voice_cmd_v1\runs\` chưa có tệp `voice_cmd_v1.onnx`. Khi xuất `voice_cmd_v1.onnx`, `unity_ai_bridge.py` đã hỗ trợ sẵn đường nạp ONNX và `audio_dsp.py`.
- **Thị giác (`WristSegNet v2`):** Chế độ Bridge ONNX cấp kết quả phát hiện/nhãn hiển thị trực tiếp lên khung PiP; chu trình gắp–thả tự động trong mô phỏng sử dụng trực tiếp vị trí khối 3D trong scene (chưa chạy closed-loop gắp hoàn toàn bằng tọa độ pixel ONNX).
- **Cơ khí 6-DOF:** Chiều dài các khâu và giới hạn khớp là tham số mô phỏng theo vùng với `R = 12..32 cm`; cần đo tay máy thật để tinh chỉnh nếu dùng làm Digital Twin điều khiển phần cứng thật.

---

## 3. Cấu trúc thư mục dự án

```text
Robot_6DOF_RPi5_Unity_Sim\
├── Builds\Robot6DOF_Sim.exe             # Bản chạy Windows 64-bit độc lập (giữ nguyên cả thư mục Builds\)
├── Assets\
│   ├── Scenes\MainSimulation.unity      # Scene hoàn chỉnh (mở lên bấm Play chạy ngay)
│   ├── Scripts\Core\                    # Động học FK/IK, STM32 protocol, 6-DOF arm, Spawner, State Machine (Lu)
│   ├── Scripts\Integration\             # OV5647 PiP, Voice 13 lệnh + safetyEpoch, TTS, HTTP Bridge Client (Lĩnh)
│   ├── Scripts\UI\                      # HUD tiếng Việt, Orbit Camera, Bàn phím/Gamepad (Lĩnh)
│   ├── Editor\UnitySimSceneSetup.cs     # Menu dựng lại toàn bộ scene tự động
│   └── Tests\ (EditMode & PlayMode)     # 13 EditMode + 7 PlayMode tests
├── bridge\
│   ├── unity_ai_bridge.py               # HTTP AI Bridge (127.0.0.1:8765) nạp thật WristSegNet v2 ONNX
│   ├── Start_AI_Bridge.bat              # Bật nhanh bridge trên Windows
│   └── test_bridge.py                   # Bộ kiểm thử loopback 10/10 PASS
├── docs\
│   ├── vision_voice_sim_spec.md         # Đặc tả 10 cặp hình–màu, C1–C4, 13 nhãn Voice (Văn)
│   └── PHASE1_HANDOFF.md                # Hợp đồng API & số liệu kiểm chứng FK/IK (Lu)
├── 04_verification\
│   ├── unity_qa_report.md               # Biên bản nghiệm thu độc lập GĐ 3 PASS (Hoà)
│   ├── G1-workbench-preview.png         # Ảnh bàn 3D GĐ 1
│   └── G2-hud-preview.png               # Ảnh giao diện HUD & OV5647 PiP đang chạy
├── KICH_BAN_DEMO_UNITY.md               # Kịch bản trình diễn 5 phút & 27 câu mẫu tiếng Việt (Nhân)
└── README.md                            # Tài liệu này (Nhân)
```

---

## 4. Phím tắt điều khiển nhanh

| Phím / Chuột | Tác dụng |
|---|---|
| `A / D` | Quay khớp đế `J1` sang trái / phải |
| `W / S` | Nâng / hạ khớp vai `J2` |
| `Q / E` | Vươn / thu khớp khuỷu `J3` |
| `R / F` | Gập / ngửa cổ tay `J4` |
| `Z / C` | Xoay cổ tay `J5` |
| `Space` | Đóng / mở kẹp `J6` |
| `H` | Đưa cánh tay về vị trí gốc `HOME (90°)` |
| `Esc` | Kích hoạt dừng khẩn **E-STOP** tức thì |
| Chuột phải / Cuộn / Giữa | Xoay Orbit / Zoom / Pan quanh bàn `60 × 60 cm` |
