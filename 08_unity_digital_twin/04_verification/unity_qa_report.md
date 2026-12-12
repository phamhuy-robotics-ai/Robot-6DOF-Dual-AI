# Unity Sim GĐ 3 · Báo cáo kiểm thử độc lập

## Tái nghiệm thu bản vá Voice

**PASS trong phạm vi mô phỏng GĐ 3.** Hai lỗi Voice Bridge chặn lần nghiệm thu đầu đã qua kiểm tra hồi quy. Bản Windows x64 cuối đã được build, đặt tại đường dẫn bàn giao và kiểm tra khởi chạy/đóng sạch.

| Hạng mục | Kết quả | Bằng chứng |
|---|---|---|
| Unity EditMode | Đạt **13/13**, exit 0 | Unity `6000.5.6f1 (0e0577a1a2ac)`, bản sao sạch từ `Assets/Packages/ProjectSettings`. [XML](G3-recheck-editmode.xml) · [Log](G3-recheck-editmode.log) |
| Unity PlayMode | Đạt **7/7**, exit 0 | Batchmode Direct3D 11. Giữ kết quả phân loại vật lý **2/2/4/2** và cả hai ca Voice hồi quy với fixture HTTP giữ phản hồi. [XML](G3-recheck-playmode.xml) · [Log](G3-recheck-playmode.log) |
| Fixture QA độc lập | Đạt **4/4**, exit 0 | Chạy lại hai ca từng thất bại với fixture QA cũ và bổ sung hai ca OFF/Reset. Kết quả bên dưới. [XML](G3-recheck-independent-voice.xml) · [Log](G3-recheck-independent-voice.log) |
| Python Bridge | Đạt **10/10**, exit 0 | Nạp thật WristSegNet v2 qua `onnx_cv2_dnn`. Khay rỗng 0 phát hiện nhầm, Homography C1–C4, 13 nhãn và 27 câu mẫu có dấu/bỏ dấu đều đạt. [Log](G3-recheck-python-bridge.log) |
| HUD | Đạt ở ảnh kiểm 1280 × 720 | Các nhãn PiP nằm trong khung, phần chữ tiếng Việt của HUD đọc được. Một số nhãn PiP vẫn đè lên hình khối hoặc chữ in trên khay trong ảnh thu nhỏ. [Ảnh HUD cập nhật](G2-hud-preview.png) |
| Windows Standalone x64 | Đạt build và smoke | Unity báo `Build Finished, Result: Success` và exit 0. PE `0x8664`, giữ đủ scene và thư viện. Chạy từ đúng đường dẫn cuối, cửa sổ Direct3D 12 phản hồi sau 12 giây và đóng bằng WM_CLOSE, exit 0. [Build log](G3-recheck-build.log) · [Player.log](G3-recheck-player.log) · [Smoke log](G3-recheck-player-smoke.log) |

### Kết quả an toàn Voice

- **Blocker đã đóng.** Gửi lệnh phân loại và giữ phản hồi, thực hiện E-STOP → nhả → ARM, sau đó trả phản hồi hợp lệ. Callback báo `stale_after_safety_event` và `Locked`, robot giữ Idle, PWM tắt. Fixture bổ sung cũng xác nhận phản hồi đang chờ bị bỏ sau khi UART đã trả `OK OFF` và sau Reset khay. Hai ca bổ sung kiểm cả sáu kênh PWM.
- **Major đã đóng.** Khi khóa bán song công đang hoạt động và Bridge bật, “Quay sang trái” bị chặn. “Robot dừng lại” chuyển sang `EmergencyStopped` đồng bộ trong cùng lần gọi, quan sát trước khi chờ frame hoặc mở phản hồi. Fixture không nhận yêu cầu HTTP cho lệnh dừng. Đây là kiểm tra thứ tự thực thi trong mô phỏng.

### Bản bàn giao và phạm vi

- Bản cuối [Builds/Robot6DOF_Sim.exe](../Builds/Robot6DOF_Sim.exe). Khi chuyển máy, giữ đủ thư mục `Builds`, gồm `Robot6DOF_Sim_Data`, `UnityPlayer.dll` và các thư viện. Bản build trước được giữ riêng trong thư mục tạm QA.
- Định danh bản vá bằng SHA-256 của `Robot6DOF_Sim_Data/Managed/HuyRobotics.Sim.dll`, `b58faf1194d307f040a66ebf2ddc3ef8cc7cd9b8c2b81d35a8967cf02c959bbd`. Assembly mới chứa `safetyEpoch` và `InvalidatePendingRequests`. Hash launcher Unity `e0f2357d8e9db65fc9f144e51124e3b366089de2d8496979070510e2282c8596` giống lần đầu. Bản build được tạo trước khi thêm fixture độc lập vào bản sao.
- Player.log có 0 lỗi ứng dụng, 0 ngoại lệ và 0 crash. Có dòng chẩn đoán không làm gián đoạn `d3d12: failed to query info queue interface (0x80004002)`. Unity Editor vẫn ghi cảnh báo/lỗi dịch vụ cấp phép và mạng. Test và build kết thúc với exit 0.
- Phạm vi demo đã kiểm gồm Voice qua văn bản, Vision ONNX hiển thị trên PiP và gắp theo khối mô phỏng trong scene. Chế độ Voice hiện là `rule_fallback`. Mic thật, nhận dạng giọng nói ONNX và điều khiển gắp bằng tọa độ ONNX chưa được nghiệm thu trong lượt này.

## Lịch sử kiểm thử lần đầu

Kết quả và lỗi dưới đây ghi lại bản trước khi vá. Hai lỗi an toàn Voice được thay bằng kết quả tái nghiệm thu ở trên.

**FAIL nghiệm thu GĐ 3.** Bản Windows x64 build thành công và khởi chạy được. Chế độ Bridge có lỗi chặn bàn giao. Phản hồi Voice phát trước E-STOP có thể bắt đầu phân loại sau khi nhả chốt và ARM, dù chưa nhập lệnh mới. Lệnh dừng bằng văn bản qua Bridge cũng chờ HTTP mới tác động. Chuyển hai lỗi này cho Lĩnh, phối hợp Lu ở luồng chuyển trạng thái.

### Kết quả

| Hạng mục | Kết quả | Bằng chứng |
|---|---|---|
| Import sạch và EditMode | Đạt · 13/13 | Unity `6000.5.6f1 (0e0577a1a2ac)`, import từ bản sao `Assets/Packages/ProjectSettings` chưa có `Library`, test exit 0. [XML](G3-editmode.xml) · [Log](G3-editmode.log) |
| PlayMode có đồ họa | Đạt · 5/5 | Batchmode + Direct3D 11, exit 0. Test vật lý xếp đủ 10 cặp vào ô 1/2/3/4 với số đúng **2/2/4/2**, số sai 0. Có test giữ góc, xóa job và byte UART cũ qua E-STOP → nhả → ARM ở đường cục bộ. [XML](G3-playmode.xml) · [Log](G3-playmode.log) |
| Hình học và firmware UART | Đạt trong mô phỏng | Bàn `0,60 × 0,60 m`. Quy đổi trục X/Z theo tọa độ bản vẽ, kiểm tâm đế, khay, 4 ô, vùng với và IK trong EditMode. Đối chiếu `main.c` cho `<1..6> <góc>`, `ALL`, `SPEED`, `HOME`, `OFF`, `PING` và `STATUS`, có ca sai tham số và byte lỗi. Phạm vi là emulator trong Unity. [EditMode](G3-editmode.xml) |
| Voice cục bộ và Python Bridge | Đạt ở chế độ văn bản · 10/10 Bridge | `python bridge/test_bridge.py` exit 0. `wrist_seg_v2.onnx` nạp thật qua `onnx_cv2_dnn`, kiểm JPEG/raw BGR, ảnh mẫu, khay rỗng và C1–C4. So khớp 13 nhãn, 27 câu có dấu và 27 câu bỏ dấu, từ chối `nhieu_nen`, `conf < 0.65` và `invalid_pair`. Khóa bán song công từ chối lệnh thường khi phát phản hồi, dừng cục bộ vượt khóa. [Log Python](G3-python-bridge.log) · [Unity](G3-playmode.xml) |
| An toàn Voice qua HTTP | **Chưa đạt · 0/2** | Hai ca bổ sung trong bản sao QA. Lỗi được tái lập ở callback và state machine thật khi giữ phản hồi HTTP bằng fixture. [XML](G3-voice-safety.xml) · [Log](G3-voice-safety.log) |
| HUD | Đạt cho bố cục chính, có lỗi nhỏ | Mở trực tiếp ảnh 1280 × 720. Dấu tiếng Việt hiển thị đúng ở các nút, bộ đếm và phụ đề, các panel chính tách rõ. Một số nhãn nhỏ trong PiP sát hoặc chạm chữ trên khay, nhãn hàng dưới sát biên ảnh. [Ảnh đã kiểm](G2-hud-preview.png) |
| Windows x64 | Đạt build và smoke | `Build Finished, Result: Success`, exit 0. PE `0x8664`, scene `Assets/Scenes/MainSimulation.unity`. Player khởi tạo Direct3D 12 trên RTX 4060 Laptop, cửa sổ Unity phản hồi sau 12 giây, đóng bằng WM_CLOSE với exit 0. Gói khoảng 104,3 MiB. [Build log](G3-build.log) · [Player.log](G3-player.log) · [Smoke](G3-player-smoke.log) |

### Lỗi cần xử lý

**Blocker · Lệnh cũ chạy sau ARM, Lĩnh phối hợp Lu.** Bật Bridge AI, ARM, gửi “Phân loại tất cả” và giữ phản hồi `/voice/infer`. Khi yêu cầu còn chờ, nhấn E-STOP → nhả chốt → ARM. Trả JSON hợp lệ `phan_loai`, confidence 0,98. Quan sát `Accepted` và `IsBusy=True` ngay sau xử lý phản hồi, dù người dùng chưa gửi lệnh mới. Kỳ vọng bỏ phản hồi cũ và giữ robot ở trạng thái chờ lệnh. Callback trong `VoiceCommandRouter.cs` (dòng 344–365) không gắn yêu cầu với lần ARM hiện hành. Ca `DiscardsPendingMotionAcrossEStopReleaseAndArm` có thể chạy lại bằng fixture đính kèm mục kiểm thử GĐ 3.

**Major · Dừng qua Voice Bridge chờ HTTP, Lĩnh.** Bật Bridge AI, để robot phát phản hồi, nhập “Quay sang trái” để thấy khóa `half_duplex_muted`, rồi nhập “Robot dừng lại”. Giữ phản hồi `/voice/infer`. Mô phỏng chưa vào `EmergencyStopped` trong lúc phản hồi còn chờ, chuyển trạng thái khi fixture trả `dung_lai`. Kỳ vọng dừng ngay qua đường cục bộ độc lập với Bridge. Nút E-STOP trực tiếp có đường gọi cục bộ. Ca `LiveStopDuringSpeechDoesNotWaitForHttp` xác nhận khác biệt.

**Major · Phạm vi demo AI, Lĩnh.** Unity đưa câu văn bản qua Bridge và có dữ liệu Vision cho PiP. Lệnh gắp hiện chọn `BlockEntity` trong scene bằng `machine.ExecutePickBlock`. Tọa độ `table_cm` từ ONNX chưa đi vào lệnh gắp. Nếu demo cần chứng minh ONNX điều khiển gắp, tiêu chí này chưa đạt. Tài liệu nên gọi đúng demo hiện có là hiển thị Vision và mô phỏng gắp theo khối trong scene.

**Chưa kiểm tra · Mic thật và nhận dạng tiếng nói ONNX.** Unity chỉ có đường nhập văn bản và nút mẫu, khóa `IsSpeaking` đã được kiểm trên đường này. Không tìm thấy ONNX Voice trong `D:/voice_cmd_v1`. Bridge đang báo `voice=rule_fallback loaded=False`. Hai ca WAV và PCM16 xác nhận xử lý dữ liệu/fallback. Độ chính xác nhận dạng người nói và mic phần cứng chưa được nghiệm thu.

### Log và tái lập

- Log build, EditMode và PlayMode thành công không có lỗi compiler C#, `NullReferenceException` hoặc `MissingReferenceException`. Editor vẫn ghi lỗi token Unity Licensing và lỗi mạng Unity Services, Player ghi chẩn đoán D3D12 info queue, các lượt đạt đều kết thúc bình thường.
- Lần PlayMode đầu dùng `-nographics` bị crash sau tải scene ở chế độ Null graphics, exit `-1073741819`. Lần chạy năm test với `-batchmode -force-d3d11` thành công. Dùng cấu hình có đồ họa cho test PiP. [Log headless](G3-playmode-headless.log)
- Smoke đầu tiên không thấy cửa sổ qua `Process.MainWindowHandle` vì player chạy ẩn. Đã chạy lại, tìm cửa sổ Unity theo PID, kiểm phản hồi và đóng bình thường. [Lượt đầu](G3-player-smoke-hidden-initial.log) · [Lượt xác nhận](G3-player-smoke.log)
- Dùng `Unity.exe -batchmode -nographics -projectPath <bản sao> -runTests -testPlatform EditMode -testResults <xml> -logFile <log>`. PlayMode thay `-nographics` bằng `-force-d3d11` và đổi platform thành `PlayMode`. Hai ca an toàn dùng `-testFilter HuyRobotics.Sim.Tests.G3VoiceSafetyTests` khi thêm fixture vào assembly PlayMode **trong bản sao**.
- Build bằng `Unity.exe -batchmode -quit -nographics -projectPath <bản sao> -buildWindows64Player <đường dẫn exe> -logFile <log>`. Giữ cả thư mục `Builds` khi chuyển máy vì player cần `Robot6DOF_Sim_Data`, `UnityPlayer.dll` và các thư viện đi kèm.

Bản thử lần đầu (đã được thay bằng bản tái nghiệm thu ở trên). SHA-256 `e0f2357d8e9db65fc9f144e51124e3b366089de2d8496979070510e2282c8596`. SHA-256 scene `ef2393082233d81cb7511ad93db38ae0c59e029bc257fd64f8e73db5e2266f93`. Build được tạo trước khi thêm fixture chỉ dùng cho QA.
