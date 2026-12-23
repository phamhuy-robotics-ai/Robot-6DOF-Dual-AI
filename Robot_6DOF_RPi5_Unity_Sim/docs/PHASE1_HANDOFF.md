# Unity Sim Giai đoạn 1

Mở project root trong Unity Hub bằng **6000.5.6f1** (revision `0e0577a1a2ac`). Mở [MainSimulation.unity](../Assets/Scenes/MainSimulation.unity) rồi bấm Play. Trong Hierarchy, chọn **Simulation Core**. Menu ngữ cảnh của component **Pick Place State Machine** có **Simulation → ARM**, **Sort all**, **Home**, **E-STOP**, **Release E-STOP** và **Reset tray**. Khi chạy scene lần đầu, hệ thống chờ ARM và cả sáu PWM đều tắt. ARM cấp quyền xử lý lệnh mới. Hộp nút trên bàn là mô hình 3D.

Menu Unity **HuyRobotics/Build Main Simulation Scene** hoặc phương thức batch `HuyRobotics.Sim.Editor.UnitySimSceneSetup.BuildMainSimulationScene` dựng lại cây đối tượng của bàn. Build giữ đường dẫn, GUID của scene và asset mesh/material đã sinh. Để phát triển Giai đoạn 2, đặt controller mới ở root riêng bên ngoài **Huy Robotics · Servo Simulation** hoặc dùng một scene dẫn xuất. Giữ các tham chiếu Giai đoạn 2 trỏ vào core đã lưu và nối lại nếu dựng lại cây bằng menu.

- [RobotConfig.cs](../Assets/Scripts/Core/RobotConfig.cs), [Kinematics6DOF.cs](../Assets/Scripts/Core/Kinematics6DOF.cs) chứa quy ước, giới hạn và FK/IK.
- [STM32ProtocolEmulator.cs](../Assets/Scripts/Core/STM32ProtocolEmulator.cs) xử lý byte stream và đồng hồ mô phỏng.
- [RobotArm6DOF.cs](../Assets/Scripts/Core/RobotArm6DOF.cs), [PickPlaceStateMachine.cs](../Assets/Scripts/Core/PickPlaceStateMachine.cs), [BlockEntity.cs](../Assets/Scripts/Core/BlockEntity.cs), [BlockSpawner.cs](../Assets/Scripts/Core/BlockSpawner.cs), [SortingBinSensor.cs](../Assets/Scripts/Core/SortingBinSensor.cs) nối protocol, pose scene, vật thể và quy trình phân loại.
- [Workbench3DBuilder.cs](../Assets/Scripts/Scene/Workbench3DBuilder.cs), [UnitySimSceneSetup.cs](../Assets/Editor/UnitySimSceneSetup.cs) dựng và lưu scene. [Ảnh bàn 3D](../04_verification/G1-workbench-preview.png) và [ảnh kiểm tra chiếu bằng](../04_verification/G1-top-alignment.png) được render trực tiếp bằng Unity với Direct3D 12.

## Bản vẽ và hình học

Gốc bản vẽ ở góc trái dưới của bàn. +X sang phải, +Y hướng từ đế về khay khi nhìn từ trên xuống. Công thức `DrawingToWorld((X,Y),h) = (X/100,h,Y/100)` sử dụng X,Y theo cm và h theo mét. Phép ngược lấy `(world.x*100,world.z*100)`. Bán kính TCP tính trong mặt phẳng bàn theo `sqrt((X-30)^2+(Y-22)^2)` cm. Tâm đế (30,22) cm, đường kính 11 cm, bàn 60×60 cm, khay 24×16 cm tâm (30,44) cm. Mặt bàn y=0 m, đáy khay và ô gắp/thả y=0,002 m.

| Vị trí | Tâm (X,Y) cm | R cm từ đế |
| --- | --- | ---: |
| 1 Vuông | (9,36) | 25,239 |
| 2 Tam giác | (9,23) | 21,024 |
| 3 Chữ nhật | (51,36) | 25,239 |
| 4 Trụ tròn | (51,23) | 21,024 |
| Khay | (30,44) | 22,000 |
| C1, C2 | (20.5, 49.5), (39.5, 49.5) | 29,095 mỗi mốc |
| C3, C4 | (20.5, 38.5), (39.5, 38.5) | 19,039 mỗi mốc |

Bốn ô rộng 9×9 cm. Bán kính ghi trên bản vẽ là giá trị làm tròn đúng tại bốn tâm. Vùng kiểm tra TCP là 12–32 cm. Hai góc xa của khay (18,52) và (42,52) có R=32,31 cm. Cạnh sau của ô 2 và 4 xuống tới Y=18,5 cm, thấp hơn đường Y=22 cm qua đế, nên có chỗ đòi hỏi yaw quá ±90°. Mô phỏng giữ nguyên khay, ô và mốc, lấy mẫu vị trí vật ngẫu nhiên có seed trong hai hàng phía trong khay và ưu tiên vị trí thả hướng +Y trong hai ô bên. Tâm mỗi ô vẫn được kiểm tra độc lập. Nếu hết vị trí trống có IK hợp lệ, quy trình báo lý do và bỏ qua vật khi phân loại hàng loạt.

PNG gốc 2220×2270 px được sao chép nguyên byte vào [Assets/Textures](../Assets/Textures/vung_lam_viec_60x60cm.png), SHA-256 `DD8222059C53E5AD90600126E83F7BD511257B680EC1A999496245DD4BAC27BE`. Pixel các góc mốc khung được lấy theo x/y=171 và 2089 từ trên trái. UV đổi Y thành `1 − pixelY/2270` và chỉ dùng hình vuông của bản vẽ lên mặt bàn 0,60×0,60 m. Đối chiếu viền ảnh và tâm dấu đỏ C1–C4 tại (826,507), (1434,507), (826,858), (1434,858) px. Ảnh chiếu bằng xác nhận chiều +Y nằm phía trên và vị trí đế, khay, mốc, bốn ô khớp với họa tiết.

Thông số động học servo dưới đây là giả định mô phỏng. Các nguồn đọc được gồm bản vẽ vị trí bàn, firmware và bảng vật của VoiceCmdNet. Chưa có bảng kích thước tay và giới hạn chặn cơ khí đã đo. Mô hình này sử dụng bộ tham số riêng cho tay servo, tách với Dobot CR10A.

| Tham số | Mô phỏng |
| --- | --- |
| L1 | 73 mm, chiều cao trục vai |
| L2, L3 | 180 mm vai → khuỷu và 170 mm khuỷu → cổ tay |
| L4, L5 | 31 mm từ gập cổ tay → xoay cổ tay và 38 mm từ trục xoay → TCP, cùng trục dụng cụ |
| Hướng nhìn OV5647 | `Arm.WristCameraMount.forward` song song `Arm.Tcp.forward`, nhìn xuống bàn ở tư thế gắp. Giá đỡ lệch 37 mm theo tool +Y, dịch 14 mm theo tool +Z từ J5. |
| Home protocol | 90° ở cả sáu kênh, tượng trưng cho pose hình học bên dưới. Giá trị -1 trong protocol là PWM tắt. |

| Khớp | PCA9685 | Zero raw → góc hình học | Giới hạn mô phỏng (°) | Home hình học (°) | Chiều dương |
| --- | --- | ---: | --- | ---: | --- |
| J1 đế | CH0 | −90° | [−90,90] | 0 | +Y bản vẽ quay về +X, Unity +Y yaw |
| J2 vai | CH1 | −10° | [−5,145] | 80 | nâng theo trục local −X |
| J3 khuỷu | CH2 | −165° | [−155,5] | −75 | nâng theo trục local −X |
| J4 gập cổ tay | CH5 | −150° | [−145,25] | −60 | nâng theo trục local −X |
| J5 xoay cổ tay | CH10 | −90° | [−85,85] | 0 | quanh tool local +Z |
| J6 kẹp | CH15 | 0° | [20,160] | 90 | tăng khoảng cách hai ngàm |

IK xuống bàn dùng pitch tổng −90° và kiểm tra cả hai nhánh khuỷu. Kết quả trả mã cho target ngoài vành, nằm trên trục yaw, cổ tay ngoài tầm, khuỷu thẳng/gập suy biến hoặc quá giới hạn. Lớp UART giữ raw 0..180 theo firmware. Visual kẹp raw vào giới hạn cơ khí giả định trước khi áp lên hierarchy. Bộ điều khiển gắp/thả dùng các pose hợp lệ rồi làm tròn sang byte stream góc nguyên. Chuyển động trong khay/ô có waypoint đi xuống và nâng thẳng đứng. Tay chuyển ô ở cao độ 90 mm. Mô hình dùng tiếp xúc vật–bàn/khay/ô, chốt liên kết động học khi vật vào vùng giữa ngàm và trả Rigidbody về động lực học với vận tốc 0 khi nhả. Mesh tay và ngàm phục vụ trình diễn. Kiểm chứng hiện tại giới hạn ở động học, vùng bắt vật và chạm bề mặt bàn/khay/ô. Phép thử chưa đánh giá va chạm toàn cánh tay, lực kẹp hay tải trọng.

### Vật trong khay

`D:\voice_cmd_v1\audio_dsp.py` dòng 42–48 khai báo Physical block inventory và khớp nhãn trên PNG.

| ID | Hình | Màu |
| ---: | --- | --- |
| 1 | `vuong` | `do`, `trang` |
| 2 | `tam_giac` | `do`, `trang` |
| 3 | `chu_nhat` | `do`, `vang`, `xanh_la`, `xanh_duong` |
| 4 | `tru_tron` | `xanh_la`, `trang` |

Hộp vuông/chữ nhật dùng BoxCollider, lăng trụ tam giác và trụ tròn dùng convex MeshCollider. Reset xóa instance cũ, hủy job và bỏ block đang giữ trước khi spawn lại, đồng thời đặt lại bộ đếm. Mỗi ô đếm một lần cho mỗi instance đã nhả lại gần đáy ô. Nhiều collider trên cùng Rigidbody và re-entry không nhân bộ đếm.

## API Giai đoạn 2

Namespace `HuyRobotics.Sim`, assembly `HuyRobotics.Sim`. Bind `PickPlaceStateMachine` trên **Simulation Core** bằng tham chiếu Inspector. Gọi tất cả API scene trên Unity main thread trong Play Mode. Callback được gọi đồng bộ trên cùng main thread. Có thể đưa yêu cầu từ thread nhận dữ liệu vào queue của adapter và xử lý ở Unity Update. Không gọi trực tiếp `Arm.ApplyPose` để thực hiện lệnh vì phương thức chỉ áp pose lên mô hình để kiểm tra hình học.

| API | Hành vi |
| --- | --- |
| `ExecuteCommand(string intent, string shape = null, string color = null)` | `phan_loai`, `gap_vat`, `ve_goc`, `dung_lai`. Hành động được trim và so chữ thường. Shape/color dùng ID chính xác trong bảng. |
| `ExecutePickBlock(string, string)` hoặc `ExecutePickBlock(BlockShape, BlockColor)` | Gắp một vật đúng cặp từ khay, thả vào ô theo shape và về home. |
| `StartSortAll()`, `GoHome()` | Phân loại snapshot các vật có mặt trên khay khi gọi, hoặc đưa tay về pose home. Chỉ một quy trình hoạt động. |
| `TriggerEStop()`, `ReleaseEStop()`, `ArmSystem()` | Chốt dừng, nhả chốt để chờ ARM, rồi ARM. E-STOP hủy job, queue, target, partial RX và UART soft-arm ngay, tắt mọi PWM và thả vật đang giữ với vận tốc 0. ARM không có PWM cho tới khi lệnh chuyển động mới hợp lệ. Lặp/sai thứ tự trả `InvalidTransition`. |
| `SubmitUart(ReadOnlySpan<byte>)`, `SubmitPs2(Ps2Frame)` | Đầu vào transport khi không có job cấp cao. UART có thể truyền một phần hoặc nhiều dòng và giữ delimiter điều khiển theo firmware. Dùng `OnUartReply` nhận dòng trả về kèm LF. |
| `OnLog`, `OnStateChanged`, `OnUartReply` | `Action<string>`, `Action<PickPlaceState>`, `Action<string>`. Lấy trạng thái hiện tại từ `State`, `Safety`, `IsBusy` khi đăng ký. |
| `ProtocolSnapshot()`, `Arm.Tcp`, `Arm.WristCameraMount` | Snapshot tách khỏi bộ nhớ nội bộ, cùng pose Transform TCP và mốc gắn camera cho tích hợp. |
| `Spawner.Blocks`, `Spawner.ResetTray(int seed)`, `Bins[i]` | Instance có hình, màu, kích thước, Rigidbody, cờ IsHeld. Reset theo seed xác định. Sensor báo Correct/Incorrect và AcceptedShape. |

`Accepted` xác nhận yêu cầu đã vào bộ điều khiển. Theo dõi `OnStateChanged` để biết khi nào job hoàn tất. `Busy` khi một job, UART chưa kết thúc, hoặc reset đang chạy. `Locked` khi chờ ARM hoặc dừng. `Invalid` cho intent/cặp không hỗ trợ, `NotFound` khi không còn vật tương ứng, `Unreachable` nếu không lập được đường gắp/thả hợp lệ, `NotReady` khi component chưa hoạt động. Hết vật đưa state về Idle với state events `Approach → PreGrasp → Descend → CloseGripper → Lift → MoveToBin → Release → ReturnHome → Idle`. Nếu giải mã đúng nhưng bắt hụt, hook `OnLog` báo lỗi và tay quay về home. Khi adapter báo mất kết nối, có thể gọi `TriggerEStop()` nếu tác vụ cần dừng. Luồng UART mô phỏng không tự tạo watchdog. Firmware gốc giữ mục tiêu lần nhận cuối.

## Đối chiếu STM32

Nguồn chỉ đọc `C:\Users\Admin\Desktop\PS2_Robot_F103\Core\Src\main.c`, dòng 1–653, SHA-256 `5BE5168691518592B7A063B3A445A2C4E4C2071614E42DB0C7C6EA757A0709AE`.

| Dòng `main.c` | Mô phỏng / quyết định |
| --- | --- |
| 34–43, 52–80 | 6 servo, tick 20 ms, UART 115200 8N1, ring 256 byte với 255 byte chứa thực, line 96 byte gồm NUL. Raw hiện tại/đích ban đầu −1, speed 180°/tick. Phần comment 18–22 ghi 1..30/default 6, triển khai dùng 1..180/default 180. |
| 94–167, 565–567 | PCA9685 danh định 50 Hz, CH0/1/2/5/10/15, FULL_OFF khi raw < 0. Hàm snapshot tính số tick xung với công thức 500–2500 µs. PCA mô phỏng ở trạng thái OK. I²C vật lý, OE pin và retry phần cứng không nằm trong emulator. |
| 169–217 | OFF hủy goals và PS2 arming ngay. HOME/START bật từng kênh đang tắt ở 90°, cách 80 ms và chờ 80 ms sau kênh cuối. HOME đặt cả sáu goal về 90°, START giữ mục tiêu ở giá trị hiện tại của các kênh đã bật. Kênh bật lần đầu chép goal tức thì ở tick. Kênh đã bật tiến tối đa SPEED mỗi tick. |
| 219–275 | Emulator nhận PS2 frame đã giải mã gồm valid, button mask, LX/LY/RX/RY. Bit-bang và lệnh cấu hình receiver nằm ở lớp phần cứng. |
| 277–337 | START/SELECT theo cạnh báo từ valid frame trước. Frame hợp lệ đầu tiên không phát cạnh. Invalid frame xóa lịch sử cạnh và báo ps2=0. Deadband 22, LX/L−Y/R−Y/RX, nút trái/phải và R1/R2, step 12/10/10/14/14/14, clamp 0..180. |
| 339–400 | Byte nạp vào ring như ISR. Overflow hoặc lỗi RX mô phỏng được bằng `SignalReceiveError()`. TX dùng chuỗi dựng sẵn (không mô phỏng timeout/điện mức UART). |
| 402–449 | Lệnh chữ hoa case-sensitive, số thập phân có dấu tùy chọn, token tách bằng dấu cách hoặc phẩy sau khi lọc byte. PING → `OK PONG\n`. STATUS → `OK STATUS pca=1 ps2=… armed=… spd=… s1=… s2=… s3=… s4=… s5=… s6=…\n`. Trường armed trong STATUS chỉ báo arming PS2. Lấy chốt simulator từ snapshot Safety. |
| 450–491 | OFF → `OK OFF\n`, HOME → `OK HOME\n` sau khi soft-arm, SPEED → `OK SPEED=n\n` (1..180), ALL → `OK ALL\n`, lệnh một kênh → `OK Sj=a\n`. ALL đủ 6 số với góc hỏng → `ERR ANGLE\n`, >8 token → `ERR ARGS\n`, lệnh còn lại sai → `ERR CMD\n`. |
| 493–527 | LF kết thúc, CR bỏ qua ở mọi vị trí. Byte ngoài ASCII in được 32..126, kể cả tab, hủy dòng tới LF. Dòng dài trên 95 byte, RX lỗi hoặc tràn ring được bỏ qua, không trả lỗi riêng. Mỗi lượt service tối đa 128 byte. |
| 529–581 | Mỗi bước firmware phục vụ UART trước rồi PS2 và nội suy. Mô phỏng nhận `AdvanceBy(ms)` với đồng hồ đơn điệu, tương đương lịch 20 ms mà không bị rollover UINT32. Chỉ mô phỏng các khoảng 80 ms soft-arm và bỏ độ trễ khởi tạo HAL, giao tiếp PS2 và I²C. Snapshot có trạng thái LED danh định. |
| 584–653 | Cấu hình clock/GPIO/I²C, Error_Handler, nháy LED lỗi là nhiệm vụ phần cứng. |

Các lệnh UART chuyển động hợp lệ nhận `ERR ESTOP\n` khi nút dừng đang chốt, hoặc `ERR ARM\n` khi đã nhả và đang chờ ARM. UART OFF vẫn hủy PWM và không có chức năng nhả chốt. Pure emulator mặc định cho phép lệnh UART từ trạng thái PWM OFF để kiểm tương đương firmware. Scene tạo emulator ở chế độ chờ ARM để việc mở lại scene không tự ARM.

## UPM và kiểm chứng

Editor 6000.5.6f1 cài sẵn ba package chính thức. [Manifest](../Packages/manifest.json) và [lock](../Packages/packages-lock.json) giữ cả ba dependency dạng built-in đã resolve.

| Package | Phiên bản | Vai trò |
| --- | --- | --- |
| `com.unity.test-framework` | 1.7.0 | Unity Test Runner |
| `com.unity.ugui` | 2.5.0 | uGUI và runtime `Unity.TextMeshPro` |
| `com.unity.textmeshpro` | 5.0.0 | shim chính thức của Editor. `package.json` trong Editor ghi `type: shim` và phụ thuộc uGUI 2.0.0 tối thiểu. UPM resolve uGUI 2.5.0 mà scene đã pin. |

Bằng chứng TMP gồm lock file, `Editor\Data\Resources\PackageManager\BuiltInPackages\com.unity.textmeshpro\package.json`, và bài EditMode thực sự nạp kiểu `TMPro.TMP_Text` từ `Unity.TextMeshPro`. Xem danh sách [core packages của Unity 6000.5](https://docs.unity.com/en-us/engine/6000.5/manual/packages-list/packages-all/pack-core).

Các đường dẫn log, XML, stdout/stderr và exit code nằm trong [04_verification](../04_verification/). Mẫu EditMode phủ lưới 2 cm toàn mặt bàn 0–60 cm tại bốn độ cao 11, 50, 90 và 160 mm. 1.403/3.844 pose có nghiệm, 608/961 tọa độ XY không có nghiệm ở cả bốn cao độ. Phân loại 2.441 pose vô nghiệm gồm 1.364 ngoài vành, 1.060 quá giới hạn khớp, 13 ngoài tầm cổ tay, 4 singular yaw. Sai số FK↔IK góc liên tục tối đa 0,000075 mm trên toàn mẫu và 0,000033 mm tại 10 pose của năm tâm, dưới 2 mm. Sai số sau làm tròn từng kênh sang góc UART nguyên tối đa 4,262836 mm. Ở R=32 cm, riêng bước yaw 1° đã cho sai lệch tiếp tuyến đến xấp xỉ 2,8 mm. Vì vậy dung sai 2 mm được kiểm chứng cho thuật toán FK↔IK liên tục, còn thử gắp/thả kiểm tra đường UART nguyên và bộ đếm thật của scene.

- Import/compile và dựng scene: `-batchmode -quit -projectPath <root> -logFile <log>` với thêm `-executeMethod HuyRobotics.Sim.Editor.UnitySimSceneSetup.BuildMainSimulationScene` để chạy menu từ batch.
- EditMode/PlayMode: `-batchmode -projectPath <root> -runTests -testPlatform EditMode|PlayMode -testResults <xml> -logFile <log>`. Dùng đường dẫn Windows với dấu gạch chéo ngược. Test Runner tự thoát sau khi ghi XML.
- PlayMode chạy scene đã lưu. Kịch bản gồm gắp đúng vuông đỏ, trọn lượt xếp 10 vật thành 2/2/4/2, reset khi tay đang cầm vật, E-STOP giữa lượt rồi nhả/ARM/lệnh mới, và một vật sai ô với nhiều collider/re-entry.

| Lượt chạy cuối | Exit | Kết quả |
| --- | ---: | --- |
| [Import/compile](../04_verification/G1-import-final.log) | 0 | 6000.5.6f1. Import và compile thành công. |
| [Dựng lại scene](../04_verification/G1-build-final.log) | 0 | Built-in. GUID của scene và SHA-256 file mesh/material ổn định khi dựng lại. |
| [Render Direct3D 12](../04_verification/G1-preview-final.log) | 0 | Đã kiểm tra ảnh bàn 3D và ảnh chiếu bằng. |
| [EditMode XML](../04_verification/G1-editmode-final.xml) · [log](../04_verification/G1-editmode-final.log) | 0 | 9 đạt, 0 lỗi, 0 bỏ qua. |
| [PlayMode XML](../04_verification/G1-playmode-final.xml) · [log](../04_verification/G1-playmode-final.log) | 0 | 4 đạt, 0 lỗi, 0 bỏ qua. |

Log cuối không ghi lỗi shader, lỗi C# hoặc lỗi resolve UPM. Licensing báo thiếu access token để cập nhật, sau đó Unity đọc được entitlement và hoàn tất. Lượt bootstrap đầu đã chuyển đường dẫn project về dạng Windows native. Lượt dựng lại đầu phát hiện Unity đổi tên mesh chính theo basename asset. Lượt cuối đã xác nhận dựng lại thành công. Các tệp `*.stdout.txt` và `*.stderr.txt` được lưu riêng (trống ở các lượt cuối vì Unity ghi vào `-logFile`). Kích thước, giới hạn cơ khí và độ chính xác trên thiết bị thật vẫn cần dữ liệu đo trước khi dùng ngoài mô phỏng.
