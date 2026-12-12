# Carrier robot servo 6DOF Raspberry Pi 5 · Rev P2.1

**Bản để Hòa review. Chưa duyệt chế tạo, lắp dây nguồn, nạp firmware hoặc chạy robot.**

Bo 100 × 90 mm, FR-4 hai lớp, dày 1,60 mm, đồng thành phẩm danh định 70 µm mỗi mặt (2 oz). Tất cả thân linh kiện lắp từ Top. Tọa độ lắp đặt tính từ góc dưới trái khi nhìn Top, +X sang phải, +Y về hàng servo, +Z ra khỏi bo. Tọa độ KiCad tính từ góc trên trái, x sang phải, y xuống dưới. Đổi sang hệ lắp đặt bằng X = x, Y = 90 − y, đơn vị mm. Hồ sơ này áp dụng cho carrier servo, tách khỏi Rev P1 và Dobot CR10A.

## Cấu hình

| Khối | Cấu hình P2.1 |
|---|---|
| Nguồn chính · −X | J_PWR1 AMASS XT60-M đứng, pad 1 PGND, pad 2 +5 V vào F1.1. F1 là đế Schurter 0031.8201 với cầu chì ống 5×20 mm 10 A. F1.2 cấp V_SERVO, C1/C2 2.200 µF/16 V, C3 104, R_DIS1 1 kΩ, D1 LED xanh 5 mm qua R_SER1 1 kΩ. |
| Servo · +Y | J1…J6 là header đực đứng 1×3, 2,54 mm. Nhìn Top với hàng servo ở trên, mỗi giắc từ trái sang phải là S, +, −. Kênh lần lượt CH0, CH1, CH2, CH5, CH10, CH15. |
| AUX · −X | J_AUX_IN1 là cọc xanh KF301-5.08-2P duy nhất trên carrier, pad 1 +5 V AUX, pad 2 PGND. JP_PWR_SEL1 2,54 mm, thứ tự trên xuống 1 AUX, 2 COM, 3 MAIN. Một shunt ở 1–2 chọn AUX riêng có giới hạn dòng, 2–3 chọn MAIN từ V_SERVO sau F1. |
| I²S · +X | J_I2S_PI1 XH 4P, 2,50 mm. Pad 1 GND_AUDIO, 2 Pi GPIO18 BCLK (pin 12), 3 Pi GPIO19 LRC (pin 35), 4 Pi GPIO21 DOUT (pin 40) vào DIN amp. |
| UART · +X | J_UART_PI1 XH 3P, 2,50 mm. Pad 1 GND_LOGIC, 2 Pi GPIO14 TX (pin 8) → R_RX1 220 Ω → Blue Pill PA3, 3 Pi GPIO15 RX (pin 10) ← R_TX1 220 Ω ← Blue Pill PA2. |
| LED · −Y | J_LED1 XH 2P, 2,50 mm, pad 1 +5 V LED, pad 2 GND_LOGIC. COM → F2 RUEF110 1,10 A Ihold → JP_LED1 2,54 mm 1–2 → J_LED1.1 và C5 470 µF/16 V. Giữ topology P2. |
| PS2 · −Y | J_PS2 XH 6P, 2,50 mm, thứ tự GND_LOGIC / 3V3_PS2 / ATT / CLK / DAT / CMD. U1 AMS1117-3.3 SOT-223, pin 1 GND, pin 2 và tab VOUT, pin 3 COM. C11/C12 100 µF/16 V, D2 đỏ 3 mm qua R_PSLED1 1 kΩ, DAT nối tiếp R_DAT1 1 kΩ vào PB14. ATT/CLK/CMD từ PB12/PB13/PB15. Giữ topology P2 và bỏ C13. |
| Logic | Blue Pill STM32F103C8T6 MOD_STM1 với C9 104 trên 5V_AUX. MOD_PCA1 Adafruit 815 Rev C, 3V3_LOGIC từ Blue Pill, PB6 SCL, PB7 SDA, PB0 OE active-low, địa chỉ 7-bit 0x40 với A0–A5 mở. JP4 module chỉ nối 2–6. V+ bỏ trống, kể cả cọc V+ sẵn trên breakout. |
| Audio · dưới trái | COM → F3 RUEF135 1,35 A Ihold → MOD_AMP1 Adafruit 3006 MAX98357A, C7 470 µF/16 V và C8 104. SD và GAIN hở phía carrier. Loa 4 Ω 3 W đấu đúng hai cực VO+/VO− của X1 ngay trên module. |
| Ground và đo | NT1 là điểm star duy nhất trên copper carrier, nối PGND, GND_LOGIC và GND_AUDIO. TP1 V_SERVO, TP2 PGND, TP3 3V3_LOGIC, TP4 PCA_OE_N. H1–H4 Ø3,20 mm NPTH cho M3. |

Chỉ có C3, C8 và C9 là tụ gốm 104. BOM có 36 linh kiện rời hàn và 8 đoạn đế cái 2,54 mm, đúng mục tiêu. Loại số đếm chi tiết tại [hồ sơ chế tạo](../03_manufacturing/MANUFACTURING_NOTES.md).

## Dừng khẩn ngoài carrier

```text
Ngoài carrier                                           Trên carrier
Nguồn 5 V / 20 A, + → bảo vệ chọn theo dây tại nguồn
                    → khối ngắt E-stop NC được duyệt → XT60-F (+) ║ J_PWR1.2 → F1 → V_SERVO
Nguồn 0 V ─────────────────────────────────────────→ XT60-F (−) ║ J_PWR1.1 → PGND
```

Yêu cầu chức năng là mở đường +5 V **trước** XT60-F khi nhấn E-stop. Phương án dự kiến dùng tiếp điểm NC latching LA38-11ZS trên dây dương, chỉ được lắp trực tiếp nếu chứng từ đúng nhà sản xuất, mã block NC và phép thử chứng minh khả năng **đóng và ngắt DC** ở 5 V với dòng làm việc, tải motor, xung nạp và lỗi khả dĩ. Hiện chưa xác minh đúng biến thể/lô và khả năng đóng cắt. Dòng 10 A trên listing hoặc Ith là thông số nhiệt. Tài liệu ví dụ cho HL-LA38A-11ZS ghi DC-13 24 V/3,6 A và 220 V/0,6 A, không làm cơ sở suy ra 5 V/10 A. Nếu không đủ chứng cứ, Huy cần chốt một thiết bị ngắt DC phù hợp hoặc khối ngắt DC do NC điều khiển và cơ chế rearm trước khi lắp dây. [Hồ sơ biến thể HL](https://pdf.elecfans.com/p/10972290.html) · [Hồ sơ dòng LA38 của HUYU](https://www.huyu.com.cn/static/upload/file/20220505/1651731660642857.pdf)

F1 nằm sau XT60. Bảo vệ dây từ nguồn 20 A, khối ngắt, dây ra và XT60-F cần chọn riêng tại nguồn theo ampacity, chiều dài, nhiệt độ, dòng ngắn mạch dự kiến, đặc tính nguồn giới hạn dòng và phối hợp với F1. Cầu chì 10 A không mang nghĩa rail hoặc cọc chịu được 10 A liên tục. Chốt strain relief, đầu cos, cực tính, gauge dây và ứng xử khi NC hàn dính hoặc nguồn mất. [Đế F1](https://www.schurter.com/en/part/0031.8201) · [Cartridge F1](https://www.schurter.com/en/part/0001.2514) · [Bản vẽ XT60-M](https://s3.amazonaws.com/snapeda/datasheet/XT60-M_AMASS.pdf#page=2)

| Trạng thái | Điều cần xác nhận |
|---|---|
| E-stop mở, jumper AUX | V_SERVO bị tách nguồn chính, tụ và servo vẫn chứa năng lượng. AUX, logic, PTC, Pi hoặc PWM có thể tiếp tục hoạt động. E-stop không có tín hiệu trạng thái gửi PB0. |
| E-stop mở, jumper MAIN | COM lấy sau F1 nên cùng mất đường cấp chính. C1/C2 có thể giữ COM, logic và PWM trong quá trình tụt áp. Nếu Pi, USB/SWD hoặc các đường IO còn cấp, có thể phát sinh hồi tiếp qua rail hoặc diode bảo vệ. |
| Chế độ nguồn lỗi | Kiểm tra cấp nguồn ngược qua Blue Pill USB VBUS, Pi UART/I²S và PS2, cả khi một phía mất nguồn. Dây UART/I²S không mang đường cấp Pi 5 V, nhưng đường dữ liệu và GND vẫn nối. Kiểm tra VBUS theo đúng board Blue Pill. |
| Nhả nút hoặc nguồn phục hồi | Đường +5 V có thể tự đóng lại. PWM hoặc mục tiêu trước dừng có thể còn. Cần Huy chọn quy trình/kiến trúc khóa rearm, xác nhận điều kiện cho phép lấy lệnh mới, và đo V_SERVO, OE, sáu PWM qua tất cả thứ tự nguồn trên tải giả trước khi duyệt. |

Tụ 4,4 mF danh định ở 5 V lưu ≈55 mJ và điện tích ≈22 mC. R_DIS1 cho τ≈4,4 s và 5→1 V ≈7,1 s nếu chỉ qua 1 kΩ, chưa xét dung sai, tải, hồi tiếp hoặc năng lượng tái sinh của servo. V_SERVO có thể còn năng lượng khi LED đã tối. Đo TP1–TP2 trước chạm hoặc đổi dây. Mô hình đóng mạch giản lược với tổng trở 50–200 mΩ cho dòng tức thời lý tưởng khoảng 100–25 A, trước giới hạn nguồn, ESR, điện cảm dây và tải. Đo inrush, bounce, thời gian cắt và nhiệt trên fixture đã giới hạn dòng.

## OE và các nhánh phụ

- Adafruit 815 Rev C có R7 10 kΩ kéo OE xuống GND. Với PB0 high-Z, cùng rail PCA VDD = 3,30 V, rail và GND ổn định, không hồi tiếp, R_OE1 1,8 kΩ 1% cho V_OE ≈ 3,30 × 10/(10+1,8) = **2,797 V**, cao hơn VIH(min) của OE = 0,7 × VDD = **2,31 V**. Nếu giả định R7 ±5% thì trường hợp xấu 9,5/(9,5+1,818) ≈ 0,8394, dư ≈0,418 V tại VDD = 3,0 V trước rò. Rò hút tổng 1 µA giả định giảm ≈1,5 mV. PB0 low phải sink xấp xỉ 1,83 mA danh định, tối đa khoảng 2,02 mA ở rail 3,6 V với R_OE1 −1%. Đo VOL và cả ngưỡng khi rail lên/xuống. Khi OE high, PCA đưa ngõ ra về trạng thái do MODE2/OUTNE quy định. Mức chân đầu ra phụ thuộc cấu hình PCA. Divider chỉ có hiệu lực khi VDD nằm trong vùng dữ liệu và PB0 high-Z. [NXP PCA9685](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf) · [Eagle Adafruit Rev C](vendor/Adafruit_PCA9685_rev_C.brd)
- Tài liệu Rev P2 đã đọc snapshot `PS2_Robot_F103/Core/Src/main.c` SHA-256 `5BE5168691518592B7A063B3A445A2C4E4C2071614E42DB0C7C6EA757A0709AE`. Với snapshot đó, PB0 đặt cao khi khởi tạo và chỉ thấp sau init PCA/FULL_OFF. Ba lỗi I²C đặt lại cờ nhưng PB0 chỉ cao ở lần init sau, còn PWM cũ có thể tiếp tục. Thử lại có thể áp `goal_angle[]` giữ trong RAM. UART 115200 8N1 không có timeout lệnh trong luồng đã rà, PS2 mất frame không xóa `ps2_armed` hay mục tiêu. Đây là bằng chứng kế thừa, cần đối chiếu đúng firmware đang định dùng. Xác nhận timeout, mục tiêu cũ, giới hạn từng khớp và đích ngoài vùng làm việc bằng dry-run trước duyệt thử phần cứng.
- U1 cấp riêng PS2 3V3. Hãng AMS khuyến nghị 22 µF tantalum cho ổn định rộng. 100 µF nhôm hiện được đặt theo brief, cần xác minh đúng nhà sản xuất silicon, ESR theo nhiệt độ, tải tối thiểu khi rút receiver, ripple, dropout và nhiệt. R_DAT1 nối tiếp không tạo pull-up nếu receiver có DAT open-drain. Đối chiếu pinout và mức của receiver thực. [AMS1117](https://www.thegioiic.com/upload/documents/1740385794_AMS1117.pdf)
- RUEF110/RUEF135 có Ihold 1,10/1,35 A ở 20 °C, Itrip 2,20/2,70 A. Đo derating trong vỏ, hiện tượng tự phục hồi và inrush. JP_PWR_SEL1 mang tổng của LED, amp, Blue Pill, PS2 cộng xung nạp. Chốt header/shunt mated theo dòng và nhiệt độ, không lấy thông số nguồn làm dòng cho phép của jumper. J_LED1 cấp 5 V cho tải có hạn dòng phù hợp. [Littelfuse RUEF](https://www.littelfuse.com/assetdocs/resettable-ptc-ruef-datasheet?assetguid=2139d828-f887-4a2a-9b25-01ddf761ab3a)
- MAX98357A với breakout PID 3006 có ngưỡng logic phù hợp Pi 3,3 V tại điều kiện datasheet, cần đo VOH/VOL và độ lệch ground tại đầu cáp thực. GAIN hở cho 9 dB theo breakout; SD có R1 1 MΩ lên VIN. Cọc module X1.2 là VO+ bên trái và X1.1 VO− bên phải khi nhìn Top theo bố trí carrier. Đi cặp ngắn tới loa, giữ hai cực nổi và không gắn ground scope vào VO±. PCA có cọc V+ sẵn nhưng bỏ trống. Cả hai cọc này thuộc module và không được tính là cọc KF301 của carrier. [MAX98357A datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX98357A-MAX98357B.pdf) · [Eagle Adafruit 3006](vendor/Adafruit_MAX98357_3006.brd)
- NT1 là một điểm nối trên carrier. Hai dây GND của Pi nối lại trên Pi, USB/SWD, chassis và hai nguồn có thể tạo vòng ngoài bo hoặc đường hồi song song. Cần sơ đồ nối đất toàn hệ và kiểm dòng hồi, offset ground khi servo đổi tải. Đầu GND_AUDIO là mass amp và I²S, hai cực loa vẫn nổi.

## Đồng và cơ khí

V_SERVO có đường trục 6,20 mm B.Cu dài 101,317 mm từ F1.2 đến nhánh cuối. PGND có đường trục 6,20 mm F.Cu dài 87,380 mm từ J_PWR1.1. J_PWR1.2 đến F1.1 đi F.Cu 6,20 mm dài 10,621 mm. Mỗi servo có nhánh V_SERVO 1,50 × 14,50 mm và nhánh PGND 1,50 × 5,20 mm. Hai trục và 12 nhánh này không đổi lớp qua via. F1 có land Ø3,00 mm, khoan Ø1,30 mm, các pad XT60 rộng 6,20 mm, khoan Ø4,50 mm. Header servo có land Ø/kích thước 1,70 mm, khoan Ø1,00 mm. Tiếp điểm, barrel, chân và mối hàn là các vị trí cổ chai. Nhánh MAIN tới jumper 1,15 mm và các nhánh AUX không mang toàn dòng servo. Có một via V_SERVO trên nhánh cục bộ ngoài trục. Xem [đo từ PCB lưu trên đĩa](../04_verification/independent_parity.json).

Với đồng 70 µm ở 20 °C, 6,20 mm tương đương 39,7 µΩ/mm, 1,50 mm tương đương 164 µΩ/mm. Ba đoạn rộng nối tải xa nhất sàng lọc khoảng 7,9 mΩ. Hai nhánh của một servo cộng khoảng 3,2 mΩ. Tính này chưa gồm fuse, tiếp điểm, dây, mạ, mối hàn hay tự gia nhiệt. Dòng từng servo, dòng đồng thời, sụt áp và nhiệt trong hộp cần đánh giá với tải giả và nhà gia công.

XT60 và JST XH chính hãng có phân cực/hình khóa, còn XH 2/3/4/6P phân biệt qua số chân và housing. Header servo 3P 2,54 mm cùng kiểu có thể cắm nhầm kênh hoặc đảo chiều. Dấu S/+/- và CH0…CH15 chỉ hỗ trợ thao tác. JP_PWR_SEL1 cần một shunt, đổi khi cả nguồn và USB đã tắt và rail đã xả. THT xuyên xuống đáy, nên mặt đặt bo cần standoff đo theo chân, thiếc, đầu vít và độ võng. [Bản vẽ JST XH](https://www.jst-mfg.com/product/pdf/eng/eXH.pdf) · [Khoảng hở và giới hạn model](../03_manufacturing/MANUFACTURING_NOTES.md)

## Cổng duyệt

1. Huy quyết định phần ngắt DC và bảo vệ đoạn dây trước bo, phạm vi dòng tải và thử tải giả, xử lý hồi tiếp USB/Pi/AUX và rearm an toàn khi nhả nút hoặc nguồn phục hồi.
2. Hòa đối chiếu đúng MPN, lô PCB/module, giắc và hướng khóa, lối dây loa/dụng cụ, tản nhiệt, ESR, khoảng hở standoff và DFM 2 oz. [Nguồn mua và bản vẽ](procurement_sources.md)
3. Huy duyệt riêng mọi bước thử phần cứng. [Checklist thử bàn](../04_verification/bringup_checklist_v2.md) · [Bằng chứng EDA và CAM](../04_verification/automated_erc_drc_report.md)
