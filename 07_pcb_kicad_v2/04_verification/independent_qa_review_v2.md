# Kiểm thử độc lập PCB Rev P2

**CONDITIONAL PASS — đề xuất đặt số lượng nhỏ bo trần để thử bàn.** Kiểm tra độc lập chưa phát hiện lỗi schematic, layout hoặc CAM buộc sửa trước khi làm mẫu. Trước khi đặt, cần xưởng xác nhận DFM cho FR-4 hai lớp, 1,60 mm, đồng thành phẩm 70 µm mỗi mặt (2 oz), và đối chiếu bản in 1:1 với đầu nối, đế cầu chì, socket, tụ và module đúng mã. Ưu tiên khoảng hở quanh amp, cọc BTL và XH LED. Trạng thái hồ sơ vẫn là **P2 – REVIEW ONLY**, Huy quyết định phát hành đặt mẫu.

**Blocker trước khi cấp tải servo ở mức thiết kế.** Đường servo **chưa đạt tiêu chí 5 V / 20 A qua carrier**. 20 A là thông số nguồn. F1 là 10 A time-lag, còn 10 A của biến thể LA38 có tài liệu là dòng nhiệt quy ước Ith. Tài liệu HL nêu DC-13 24 V/3,6 A và 220 V/0,6 A, chưa xác lập khả năng đóng/cắt ở 5 V với xung nạp 4.400 µF và tải servo. Chốt đúng biến thể LA38/cọc 5,08 mm, dải dòng servo thực, dây, fuse/holder và bảo vệ trước khi thử có tải. Nếu yêu cầu đường mạch mang 20 A hoặc mẫu LA38 không đạt phép thử, phải đổi phần cứng đường công suất trước khi vận hành. [Thông số LA38 biến thể HL](https://pdf.elecfans.com/p/10972290.html) · [F1 Schurter](https://www.schurter.com/en/part/0001.2514) · [Đế F1](https://www.schurter.com/en/part/0031.8201)

| Tiêu chí | Kết quả | Bằng chứng |
|---|---|---|
| ERC và DRC parity | Đạt | KiCad CLI 10.0.8 trên bản sao EDA, cả hai mã thoát 0. ERC 0 lỗi/0 cảnh báo. DRC 0 vi phạm/0 kết nối hở/0 sai khác schematic. Dùng cấu hình dự án, trong đó có các kiểm tra ở mức Ignore như lọc footprint và footprint thiếu courtyard. |
| Netlist và pad | Đạt | Đọc XML xuất mới và PCB bằng bộ phân tích độc lập. Khớp 57 ref và 169 cặp ref/pin–net hai chiều, kể cả no-connect. U1 có hai pad vật lý số 2 (chân và tab), cùng `3V3_PS2`. |
| ZIP Gerber/khoan | Đạt | CRC hợp lệ, đủ 7 lớp F/B.Cu, F/B.Mask, F/B.Silkscreen, Edge.Cuts và 2 Excellon riêng PTH/NPTH. Cả 9 tệp trong ZIP trùng bản rời và trùng tái xuất sau khi bỏ tiêu đề thời gian. Biên 100 × 90 mm. Khớp tọa độ và đường kính 208 PTH (gồm 52 via) và 9 NPTH (4 × Ø2,50, 1 × Ø2,70, 4 × Ø3,20 mm) theo pad/via PCB. |
| Mặt lắp và 3D | Đạt ở CAD | 57 footprint trên F.Cu. Tìm thấy đủ 55/55 tham chiếu model thuộc 46 footprint. Hàn/lắp thực tế và độ khớp cơ khí chưa kiểm tra. |
| STM32, UART, PS2, PCA | Đạt khi đối chiếu | PB6/PB7 là SCL/SDA I²C1 100 kHz (cả cấu hình MSP), PB0 → OE active-low. PB12/13/14/15 lần lượt ATT/CLK/DAT/CMD, DAT qua 1 kΩ. Pi TX → PA3 RX và PA2 TX → Pi RX, mỗi nhánh 220 Ω, USART2 115200 8N1. `0x40` là địa chỉ 7 bit của PCA với A0–A5 mở. Dò qua mảng 220 Ω trên Eagle Rev C tới JP2.10, JP2.7, JP2.4, JP1.7, JP6.4, JP5.1, tương ứng CH0/1/2/5/10/15 tại J1…J6. [Pinout Adafruit 815](https://learn.adafruit.com/16-channel-pwm-servo-driver/pinouts) |
| OE với module 815 Rev C nguyên trạng | Đạt theo tính toán | `R_OE1` 1,8 kΩ (1%) kéo lên 3V3_LOGIC, R7 10 kΩ kéo xuống GND. PB0 high-Z cho `3,30 × 10/(10+1,8) = 2,797 V`, cao hơn 2,31 V khoảng 0,487 V. Với R7 giả định ±5% và R_OE1 ±1%, còn khoảng 2,77 V ở 3,30 V, hoặc 2,52 V ở 3,00 V trước dòng rò. Ngưỡng OE là `0,7 × VDD` và dòng kéo xuống PB0 danh định khoảng 1,83 mA. Dạng sóng boot/reset/brownout và VOL chưa đo. [NXP, bảng 14](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf#page=39) · [Eagle Adafruit](https://github.com/adafruit/Adafruit-16-Channel-PWM-Servo-Driver-PCB) |
| Đường nguồn và NT1 | Đạt topology, chưa kiểm tra tải | J_PWR1.2 → F1 → J_ESTOP1.2 → NC ngoài bo → J_ESTOP1.1 → V_SERVO với C1/C2 song song sau NC. Dò đồng tới cả sáu header, bus 6,20 mm (V_SERVO B.Cu và PGND F.Cu), nhánh 1,50 mm. PGND servo về J_PWR1.1. NT1 là net-tie đồng F.Cu 1/2/3 cho PGND/GND_LOGIC/GND_AUDIO. Dây UART và I²S có thể nối hai ground lại tại Pi. Cần đo sụt áp, inrush, nhiệt, thời gian xả và kiểm tra đường hồi qua cáp thật. |
| LED DC và Audio | Đạt khi đối chiếu | 5V_AUX → F2 → JP_LED1 → J_LED1.1 5 V DC, chân 2 GND_LOGIC. F3 cấp MAX98357A. I²S 3,3 V đi trực tiếp từ Pi GPIO18/19/21 tới BCLK/LRC/DIN, cần xác nhận pin mux trên Pi 5. Dây breakout X1.2 VO+ → J_AMP_BTL1.1 → J_SPK1.1, X1.1 VO− → J_AMP_BTL1.2 → J_SPK1.2. Hai net loa riêng và cả hai đầu loa để nổi khỏi GND/chassis. [Sơ đồ ứng dụng Analog Devices](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX98357A-MAX98357B.pdf#page=30) |
| Chống cắm nhầm | Đạt pinout, chưa kiểm tra mẫu | J_LED1 / J_UART_PI1 / J_I2S_PI1 / J_PS2 dùng JST XH có vỏ khóa 2/3/4/6P, pitch **2,50 mm**. Dùng đúng BnB-XH-A và XHP-n. KF301 2P pitch 5,08 mm dùng chung hình thức cho AUX, E-STOP và hai cọc BTL, nên phải đánh nhãn hai đầu dây và đo từng chân. XT60 pad 1 PGND, pad 2 +5 V. J1…J6 là header 2,54 mm, pad 1/2/3 = S / + / −, cần kiểm chiều và số kênh trước khi cắm. [JST XH](https://www.jst-mfg.com/product/index.php?lang=2&series=277) |
| Vật tư và thử bàn | Chưa kiểm tra | Chưa thử lô linh kiện thực. Chốt U1/C12 theo datasheet đúng hãng, kiểm ESR, dao động và tải tối thiểu 3V3_PS2. Xác nhận tiếp điểm LA38, đầu nối, shunt, socket, nhiệt và dây theo checklist. |

**Đánh đổi Rev P2 và firmware B3.** Thiết kế bỏ TXU0101 và chốt E-STOP/relay K1 điện tử. Nút LA38-11ZS dùng tiếp điểm NC cơ cắt trực tiếp V_SERVO, nguồn logic có thể vẫn còn và bus servo xả dần. Nhả nút có thể cấp lại nguồn khi PWM cũ vẫn còn. Trước khi nhả NC, ngắt nguồn servo phía trước, giữ cơ cấu ở vị trí an toàn, xóa mục tiêu cũ và xác nhận ngõ ra đã tắt. Giữ khuyến nghị cập nhật B3 trước khi vận hành robot. `main.c` hiện giữ mục tiêu khi mất UART/PS2, và chỉ phát hiện lỗi I²C khi có giao dịch. Khi đã tới góc đích, vòng điều khiển có thể không ghi I²C nên PWM cũ tiếp tục. Sau ba lần ghi lỗi, OE vẫn giữ đến lần init kế tiếp. Init đặt PCA về FULL_OFF nhưng giữ `cur_angle[]` và `goal_angle[]` trong RAM, nên đích đang chờ có thể chạy lại hoặc `STATUS` có thể báo góc cũ khi đầu ra đã tắt. Tái lập với **servo rút ra**. Phát PWM thử, gây mất UART/PS2/I²C. Thử lỗi I²C khi đang giữ góc và khi gửi góc mới, rồi so OE/PWM với `STATUS` lúc lỗi và hồi phục. B3 cần xác nhận timeout, vô hiệu PWM và xóa mục tiêu cũ, yêu cầu lệnh ARM mới, kiểm tra giới hạn khớp và vùng làm việc. Xem `main.c` dòng 95–139, 195–216, 289–302, 499–529 và 564–581.

**Tệp phụ.** `03_manufacturing/p2_render_size_probe.png` có ở lượt liệt kê đầu và đã vắng mặt khi kiểm tra lại. Tệp này không có trong ZIP. Tôi không thực hiện xóa tệp.

## Tái lập kiểm tra số

Trong bản sao `02_eda` có sẵn `.kicad_pro` và thư viện dự án, gọi executable `C:/Users/Admin/AppData/Local/Programs/KiCad/10.0/bin/kicad-cli.exe` với các lệnh sau. Xuất vào thư mục tạm đã tạo. Đối chiếu từng `(ref, pin, net)` từ XML với pad PCB (gộp pad cùng số khi cùng net, bỏ NPTH). Đối chiếu khoan với `(đường kính, x, 90 − y)` từ pad/via PCB theo gốc plot.

```text
sch erc --exit-code-violations -o erc.rpt Robot_6DOF_RPi5_V2.kicad_sch
pcb drc --schematic-parity --exit-code-violations --format json -o drc.json Robot_6DOF_RPi5_V2.kicad_pcb
sch export netlist --format kicadxml -o netlist.xml Robot_6DOF_RPi5_V2.kicad_sch
pcb export gerbers --layers F.Cu,B.Cu,F.Mask,B.Mask,F.Silkscreen,B.Silkscreen,Edge.Cuts --use-drill-file-origin --subtract-soldermask -o fab/ Robot_6DOF_RPi5_V2.kicad_pcb
pcb export drill --drill-origin plot --excellon-separate-th -o fab/ Robot_6DOF_RPi5_V2.kicad_pcb
```

SHA-256 PCB `0c9f189d0ba54f51140dfbcea382b6eb7f8f2bd7127f971e3486d38ed22f9108`. ZIP `2d92fb79ec8e9453d2ae9a0d30e4674423521b3950c41d5ac892c2e49bc7dbdb`. Firmware `5be5168691518592b7a063b3a445a2c4e4c2071614e42db0c7c6ea757a0709ae`.

[Đặc tả P2](../01_specs/rev_p2_minimal_spec.md) · [Checklist thử bàn](bringup_checklist_v2.md)
