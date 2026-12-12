# QA độc lập PCB Rev P2.1

**CONDITIONAL PASS cho hồ sơ thiết kế.** KiCad, parity, pinout trên bo, BOM và bố trí Top đạt. Tiêu chí “không thể cắm nhầm” **chưa đạt** vì sáu header servo có thể đảo chiều hoặc đổi kênh. Còn các điều kiện về ngắt DC, B3 và lắp thử 1:1 trên mẫu. Huy duyệt riêng chế tạo, lắp điện và chạy robot.

Kiểm ngày 05/12/2026 bằng KiCad 10.0.8 trên snapshot của bo đã lưu. SHA-256 PCB là 32b3ddafe91d986921ccc3db0c487e69ecd2792fdb0434435b4114cae90e6bc2. Đối chiếu 82 tệp EDA và model trong phạm vi snapshot, 0 sai lệch SHA-256 so với nguồn sau khi chạy. Dùng tọa độ KiCad nhìn Top, gốc góc trên trái, x sang phải, y xuống dưới, đơn vị mm. [Manifest SHA-256](source_sha256.csv) · [Xác minh hash](input_hash_check.log) · [Đặc tả P2.1](../../01_specs/rev_p2_minimal_spec.md)

## Tiêu chí nghiệm thu

| Tiêu chí | Kết quả | Bằng chứng |
|---|---|---|
| Một KF301 xanh trên carrier | **Đạt** | J_AUX_IN1 duy nhất. J_AMP_BTL1, J_SPK1, J_ESTOP1 và K1 vắng mặt trong schematic và PCB. Cọc xanh dương trên PCA và amp là phần của module. |
| Đường E-stop ngoài bo và loa trực tiếp | **Đạt trên hồ sơ** | E-stop NC trên dây +5 V trước XT60-F theo đặc tả. Trên bo, J_PWR1.2 qua F1 tới V_SERVO. Loa 4 Ω / 3 W đi từ X1 module amp trực tiếp. |
| Các cổng cắm dây ở biên | **Đạt trên CAD** | Servo phía trên, XT60/AUX/JP_PWR_SEL1 bên trái, I²S/UART bên phải, LED/PS2 và miệng cọc loa gần mép dưới. JP_LED1 ngay sau J_LED1. Cổng bảo trì của Blue Pill và các socket module nằm theo bố trí lắp ráp. |
| Thao tác cắm/rút và chống nhầm | **Chưa đạt chống nhầm. Chưa kiểm tra trên mẫu** | XT60 và XH có khóa hình học theo model. Servo cắm đảo hoặc nhầm kênh. Cọc vít, dây crimp sai thứ tự và jumper vẫn phụ thuộc người lắp. |
| Khoảng 36 linh kiện rời, lắp Top | **Đạt** | 36 món hàn + 8 đoạn socket + 3 module, PCB có 48 footprint trên F.Cu gồm 9 đặc trưng PCB. Có 142 pad xuyên lỗ mạ, 9 NPTH, 11 pad SMD gồm pad đo và net-tie. |
| ERC/DRC 0 trên KiCad 10.0.8 | **Đạt** | ERC 0, DRC 0, unconnected 0, schematic-parity 0. Lệnh trả 0 với cả ba mức error, warning, exclusion. Cấu hình dự án có một số quy tắc đặt Ignore, được ghi nguyên trong JSON. |
| 3D đủ và khớp bố trí | **Đạt trên hồ sơ** | 39 footprint có linh kiện/module, 48 liên kết 3D tới 28 tệp riêng, 0 thiếu hoặc rỗng. Ảnh mới Top, isometric, Bottom đã mở và kiểm bằng mắt. Kích thước cơ khí của mẫu, chân/thiếc và fit trong vỏ còn **Chưa kiểm tra**. |

[BOM](../../03_manufacturing/BOM.csv) · [Bảng pad, footprint, model và khoảng hở](audit.json) · [ERC](erc.json) · [DRC + parity](drc_parity.json) · [Top](render_top.png) · [Góc nghiêng](render_iso.png) · [Bottom](render_bottom.png)

## Đối chiếu điện

- **Parity độc lập.** Đọc lại PCB bằng pcbnew và xuất XML trực tiếp từ schematic bằng KiCad CLI. So hai chiều được 48/48 reference, value và footprint ID, cùng 152/152 bộ (reference, số chân, net) có tên, bao gồm net no-connect. U1 chân 2 và tab dùng chung số chân và net 3V3_PS2. [Netlist xuất mới](netlist.xml) · [Kết quả so sánh](audit.json)
- **MAIN, AUX và mass.** J_PWR1.1 là PGND ở phía vát theo model, J_PWR1.2 là +5 V MAIN vào F1.1. F1.2, C1+/C2+, TP1, JP_PWR_SEL1.3 và cả sáu chân servo số 2 cùng V_SERVO. JP_PWR_SEL1.1 nối trực tiếp J_AUX_IN1.1, cọc này nhận **+5 V AUX danh định**, chân 2 PGND. Shunt 1–2 chọn AUX, 2–3 chọn MAIN sau F1. Hai shunt có thể chập hai nguồn dương qua COM. PGND, GND_LOGIC, GND_AUDIO gặp tại NT1 trên carrier. Loại XT60, cực đúc và hồi đất toàn hệ cần xác nhận trên bộ dây thật. [PCB và net](audit.json) · [AMASS](https://s3.amazonaws.com/snapeda/datasheet/XT60-M_AMASS.pdf)
- **LED và PS2.** COM → F2 → JP_LED1 → J_LED1.1 (+5 V LED) và C5+, J_LED1.2 GND_LOGIC. U1 nhận COM chân 3, GND chân 1, chân 2/tab cấp 3V3_PS2 cho J_PS2.2. J_PS2 từ chân 1 đến 6 là GND, 3,3 V, ATT, CLK, DAT, CMD. PB12/13/14/15 đúng tuyến, DAT qua R_DAT1 1 kΩ. Xác nhận pinout receiver thật, pull-up nếu DAT open-drain và ổn định U1 với ESR/tải thật. [Bảng pad](audit.json) · [Đặc tả](../../01_specs/rev_p2_minimal_spec.md)
- **Pi, STM32 và PCA.** UART Pi TX GPIO14/chân vật lý 8 → R_RX1 220 Ω → PA3, Pi RX GPIO15/chân 10 ← R_TX1 220 Ω ← PA2. I²S có GND_AUDIO, GPIO18 BCLK/chân 12, GPIO19 LRC/chân 35 và GPIO21 DOUT/chân 40 đến DIN amp. STM32 pad 23 nhận 5V_AUX, pad 21 cấp 3V3_LOGIC, pad 18 NC. PB7→SDA, PB6→SCL, PB0→OE. So Eagle trực tiếp với tọa độ thực trên PCB cho JP4.2–6 và sáu kênh. JP4.1 V+ thiếu contact carrier theo thiết kế. J1–J6 chân 1 lần lượt CH0/1/2/5/10/15 qua JP2.10/JP2.7/JP2.4/JP1.7/JP6.4/JP5.1 của PCA. Module có R7 10 kΩ kéo xuống, carrier kéo lên 3V3 qua 1,8 kΩ. Với PB0 high-Z và VDD ổn định 3,30 V, OE dự kiến 2,797 V, cao hơn VIH tối thiểu 2,31 V. Khi brownout, cần đo OE/PWM thực. [Tọa độ Eagle và pad](audit.json) · [PCA9685](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf) · [Pin Pi](https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/computers/raspberry-pi/gpio-on-raspberry-pi.adoc)
- **Amp và loa.** COM → F3 → MOD_AMP1.1 VIN, chân 2 GND_AUDIO, 3 SD và 4 GAIN hở trên carrier, chân 5/6/7 là DIN/BCLK/LRCLK. Eagle xác nhận SD được kéo lên VIN qua R1 1 MΩ. X1.2 là VO+ bên trái (x 16,92), X1.1 là VO− bên phải (x 20,42), cùng y 82,954. BTL giữ nổi cả hai cực. Cọc V+ của PCA để trống. Datasheet công bố có thể tới 3,2 W với 4 Ω ở 5 V tại điểm 10% THD. Mức âm lượng/nhiệt cho loa 3 W còn tùy loa và tín hiệu thật. [Eagle 3006](../../01_specs/vendor/Adafruit_MAX98357_3006.brd) · [Datasheet Analog Devices](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX98357A-MAX98357B.pdf)

## Cơ khí ở tỷ lệ 1:1 trên CAD

Bo danh định 100 × 90 × 1,60 mm. Dưới đây là khoảng giữa mép các courtyard chiếu Top, trừ khi ghi rõ phép đo khác. Đối chiếu ảnh Top, isometric, Bottom mới và ảnh isometric bàn giao. Chưa có bo, housing gắn dây, vỏ và dụng cụ mẫu để đo vật lý. [SVG bố trí gốc](../../03_manufacturing/board_layout_preview.svg) · [Số đo](audit.json) · [Hướng dẫn có bản đặt lên giấy 1:1](huong_dan_cam_day_rev_p21.html#fit)

| Vùng | Đã xác minh trên CAD/render | Cần thử trên mẫu |
|---|---|---|
| Servo J1–J6 | Pin 1 ở trái mỗi giắc, tâm dãy y=7. Tâm–tâm kênh kế nhau 13,30 mm, hở courtyard 5,18 mm. J1/J2 cách courtyard tụ gần nhất 3,23 mm. Có đường cắm từ +Z và hướng dây về mép trên. | Cắm/rút cùng lúc đủ sáu đầu, xác nhận chiều/từng kênh và bán kính uốn quanh hai tụ cao. |
| XT60, AUX và JP_PWR_SEL1 | XT60 đứng, lối từ +Z, cách AUX 6,35 mm và F1 0,35 mm. Miệng AUX hướng trái, vít từ Top. AUX cách JP_PWR_SEL1 1,60 mm. | Cắm XT60-F khi đã lắp fuse, thao tác nhấc cartridge, lắp ferrule AUX và tháo shunt khi bộ dây ở đúng vị trí. |
| I²S và UART | Dãy chân đi trên → dưới, chân 1 trên. Cùng vào từ +Z. Mặt có ngàm trong model về mép phải, cách nhau 0,20 mm theo courtyard, tới courtyard PCA 1,775 mm. UART tới R_TX1 0,05 mm theo hình chiếu. | Khóa/rút lần lượt hai XHP 4P/3P khi đầu còn lại đang cắm. Kiểm gờ khóa, ngón tay/dụng cụ, bẻ dây về mép phải. Dùng đủ housing đúng số chân và pitch 2,50 mm. |
| LED, JP_LED1 và PS2 | LED/PS2 pin 1 trái, cắm +Z, hình dạng ngàm trong render ở phía trong bo. Courtyard cách mép dưới danh định 0,10 mm. LED cách JP_LED1 0,33 mm, C11 0,30 mm, amp 0,39 mm. PS2 cách C12 1,00 mm. Hai hộp giới hạn PS2/R_PSLED1 chạm biên x=69,85, DRC 0. | Xác nhận lẫy không cấn shunt khi rút LED. Cắm PS2 khi Blue Pill đã lắp, kiểm cả đầu 6P, chân hàn, sát R_PSLED1 và khe mép vỏ. JST ghi PTH Ø1 cho 2P, Ø0,90–1,00 cho ≥3P. PCB đặt Ø1 và Ø0,95 theo nhóm, cần xác nhận đường kính sau mạ và lô thật. |
| Loa X1 | Hai lỗ dây nhìn về mép dưới-trái. Mặt mở trên model y≈86,17, còn ≈3,83 mm tới mép y=90. Khoảng x từ trục vít phải tới biên trái courtyard LED là 7,73 mm. H4/washer bên trái, biên phải x=8,50, cách trục trái 8,42 mm. Dải chiếu tâm dây x=16,92–20,42 thông tới mép dưới. Hai trục vít thẳng từ +Z trên render. | Với amp và LED lắp đủ, thử tua-vít đúng cỡ, ferrule vừa cọc, bán kính uốn và khóa dây với nắp vỏ. Kiểm tên VO trên module thật. |
| Đáy và module | Bottom chỉ thấy chân/lỗ, mặt đồng và phụ kiện xuyên bo. Blue Pill USB quay phải, SWD trái trên model. PCA đặt đúng hàng JP4 và bốn lỗ. VRML là mô hình danh định. | Đo độ nhô lớn nhất của chân, thiếc và vít tới đáy vỏ, độ võng và sai số. Mốc khảo sát trụ 6 mm trừ đuôi 2,5 mm còn 3,5 mm trước khi trừ dung sai, chưa phải giá trị đo. Kiểm USB, nút reset, cấp ngược VBUS và chiều cao module thực. |

[Nguồn ngàm và kích thước JST](https://www.jst-mfg.com/product/pdf/eng/eXH.pdf) · [Hồ sơ chế tạo](../../03_manufacturing/MANUFACTURING_NOTES.md)

## Phát hiện và mức độ

| Mức | Trạng thái | Phát hiện và cách tái lập |
|---|---|---|
| **Nghiêm trọng · Chặn duyệt cấp điện** | **Chưa kiểm tra** | LA38-11ZS, đường nguồn trước F1, ngắt năng lượng và hồi tiếp chưa có xác nhận trên đúng phần cứng. Huy cần xác nhận các điều kiện ở mục dưới. |
| **Nghiêm trọng · B3** | **Chưa đạt trong mã STM32 đã đọc. Tích hợp STM32/Pi chưa kiểm tra** | Không có tín hiệu E-stop về PB0. Với AUX, PCA có thể giữ PWM khi V_SERVO mất. main.c dòng 468–486 nhận đích UART mà không kiểm cờ ARM mới, dòng 295–298 giữ trạng thái arm và đích khi mất frame PS2, dòng 95–109 chỉ hạ cờ pca_ok sau lỗi ghi I²C. Dòng 117–139 khởi tạo FULL_OFF nhưng không xóa đích RAM, vòng 565–580 chạy lại khi pca_ok. Với cấu hình thử được Huy duyệt, rút servo, dùng tải giả và logic analyzer, ghi V_SERVO/OE/sáu PWM khi mất rồi phục hồi MAIN với AUX còn nguồn, I²C, UART và PS2. So hành vi với yêu cầu xóa lệnh cũ, thời gian timeout, ARM mới có chủ ý, giới hạn từng khớp và từ chối đích ngoài vùng làm việc. Snapshot main.c SHA-256 5BE5168691518592B7A063B3A445A2C4E4C2071614E42DB0C7C6EA757A0709AE. |
| **Cao · Chống cắm nhầm servo** | **Chưa đạt** | Trên CAD, xoay plug 1×3 180° ở bất kỳ J1–J6 sẽ đổi S/PGND trong khi + vẫn giữa. Đổi plug J1 sang J2 vẫn vừa cơ khí và điều khiển nhầm khớp. Kiểm tái lập nguội trên mẫu, không cấp điện. Giảm rủi ro bằng khóa cực tính cho từng đầu và khóa theo vị trí hoặc một loom cố định các đầu. Nếu giữ header, dán nhãn J/CH hai đầu, đánh dấu S/+/−, kiểm điểm–điểm và thử từng kênh an toàn. |
| **Cao · Cực tính và chọn nguồn** | **Chưa đạt chống nhầm tuyệt đối** | KF301 nhận dây rời theo cả hai thứ tự, shunt thứ hai có thể nối hai nguồn, socket 1×7 amp và 2×20 Blue Pill cho phép quay. Xác nhận hướng VIN/USB, thông mạch +/−, chỉ cấp đúng một shunt chọn nguồn. Khi kiểm JST, test cả thứ tự crimp và hướng ngàm. |
| **Trung bình · Lắp và bảo trì** | **Chưa kiểm tra trên mẫu** | Khe I²S/UART 0,20 mm, LED/JP_LED1 0,33 mm, mặt đáy và đường thao tác loa cần kiểm trên mẫu 1:1. Dùng mẫu 100 × 90 mm trong HTML để định vị trước, rồi thử đúng giắc/cáp/vỏ thực. |
| **Trung bình · Nhánh phụ và tải** | **Chưa kiểm tra trên mẫu** | Chốt giới hạn dòng/shunt và nhiệt với tải đồng thời, PTC và tụ lúc nạp. Kiểm ổn định PS2 3V3, DAT, pinout receiver, loa 3 W và khớp chân/khoảng hở module theo đúng lô. |

[Checklist thử bàn P2.1](../bringup_checklist_v2.md) · [Nguồn và điều kiện mua đúng biến thể](../../01_specs/procurement_sources.md)

## Điều kiện Huy cần xác nhận trước khi lắp E-stop thật

1. **LA38-11ZS.** Xác nhận đúng hãng, mã block NC, hành vi giữ cơ khí và khả năng đóng/cắt DC ở 5 V theo dòng thường xuyên, tải servo/cảm, dòng khởi động do 4,4 mF, bounce và lỗi khả dĩ. Xác nhận cách xử lý tiếp điểm hàn dính. Tài liệu HUYU tách Ith 10 A khỏi Ie theo loại tải. [Tài liệu LA38 HUYU](https://www.huyu.com.cn/static/upload/file/20220505/1651731660642857.pdf)
2. **Dây phía nguồn trước F1.** Chốt bảo vệ tại nguồn cho nhánh +5 V đến NC/khối ngắt và XT60-F theo khả năng chịu dòng của dây, đầu nối, chiều dài, nhiệt, đặc tính nguồn và khả năng ngắt dòng sự cố. Xác nhận phối hợp với F1 sau XT60, strain relief và cực ở đầu cáp.
3. **Thời gian dừng và xả.** Chọn ngưỡng/giới hạn thời gian dừng và thời gian an toàn trước thao tác. Xác nhận bằng đồ thị TP1–TP2 khi thử tải giả, các thứ tự nguồn, tải/tái sinh dự kiến và dung sai. Với 4.400 µF, 1 kΩ và riêng nhánh xả, ước tính τ=4,4 s, từ 5 tới 1 V khoảng 7,08 s và năng lượng ban đầu 55 mJ. Số đo xả và ngưỡng an toàn thực còn mở.
4. **Cấp ngược.** Xác nhận trên cả chế độ AUX/MAIN với USB Blue Pill, SWD, Pi UART/I²S, PS2 và các tổ hợp một phía mất nguồn. Đo V_SERVO, COM, 3V3, dòng cấp ngược, OE và PWM. Chốt sơ đồ các đường hồi giữa Pi, hai nguồn, carrier và chassis.
5. **Chạy lại sau nhả NC hoặc mất/khôi phục điện.** Chốt điều kiện khóa chuyển động, ARM chủ ý mới và loại bỏ PWM/đích cũ ở STM32/Pi. Đo trạng thái khi PSU, MAIN, AUX, Pi và USB phục hồi theo nhiều thứ tự; xác nhận nhả nút chỉ cho phép một thao tác chạy chủ ý sau đó. [Hướng dẫn reset E-stop của Pilz](https://www.pilz.com/en-US/support/faq/standards/articles/180045)

## Tái lập

Từ gốc dự án, dùng PowerShell và KiCad 10.0.8. Báo cáo đã chạy trên bản sao đầy đủ schematic, PCB, project, hai bảng thư viện, thư viện cục bộ và model. Có thể dùng trực tiếp các input gốc ở lệnh dưới, hoặc thay $eda bằng đường dẫn của snapshot. KiCad DRC kiểm bản PCB đã lưu, không bật refilling và không save. Các JSON ghi rõ các quy tắc Ignore của dự án.

~~~powershell
$k = "$env:LOCALAPPDATA/Programs/KiCad/10.0/bin/kicad-cli.exe"
$py = "$env:LOCALAPPDATA/Programs/KiCad/10.0/bin/python.exe"
$out = (Resolve-Path '04_verification/hoa_qa_p21').Path
$eda = (Resolve-Path '02_eda').Path
$b = Join-Path $eda 'Robot_6DOF_RPi5_V2'
& $k version
& $k sch erc --severity-all --exit-code-violations --format json -o "$out/erc.json" "$b.kicad_sch"
& $k pcb drc --severity-all --all-track-errors --schematic-parity --exit-code-violations --format json -o "$out/drc_parity.json" "$b.kicad_pcb"
& $k sch export netlist --format kicadxml -o "$out/netlist.xml" "$b.kicad_sch"
& $py -B "$out/audit_p21.py" (Get-Location).Path "$b.kicad_pcb"
& $k pcb render --side top --quality high --background opaque --width 1740 --height 1500 --zoom 0.94 -o "$out/render_top.png" "$b.kicad_pcb"
& $k pcb render --side top --rotate '324,0,30' --quality high --background opaque --width 1600 --height 1120 --zoom 0.88 -o "$out/render_iso.png" "$b.kicad_pcb"
& $k pcb render --side bottom --rotate '25,0,12' --quality high --background opaque --width 1500 --height 1050 -o "$out/render_bottom.png" "$b.kicad_pcb"
~~~

[Log ERC](erc.log) · [Log DRC](drc.log) · [Script kiểm](audit_p21.py) · [Hướng dẫn HTML mới](huong_dan_cam_day_rev_p21.html). Màu dây trong HTML là quy ước đề xuất, cần đo thông mạch từ đầu cáp thật.
