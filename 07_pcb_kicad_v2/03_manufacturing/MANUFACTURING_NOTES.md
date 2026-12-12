# Rev P2.1 · Hồ sơ chế tạo để review

**Chưa phát hành gia công.** Hòa kiểm bản 1:1 và các điểm dưới đây. Huy duyệt riêng chế tạo và thử.

## Bo và CAM

- 100 × 90 mm, FR-4 hai lớp, 1,60 mm, đồng thành phẩm 70 µm mỗi mặt. Xưởng xác nhận khoảng cách đồng/biên, solder mask web, dung sai khoan và mạ PTH với quy trình 2 oz. U1 lắp SMD Top. Xuất F.Paste riêng nếu xưởng cần stencil.
- CAM đi kèm 7 Gerber F/B.Cu, F/B.Mask, F/B.Silkscreen, Edge.Cuts và 2 Excellon PTH/NPTH tách file. Gốc plot góc dưới trái, mm. Nội dung ZIP được so byte với các file CAM và tọa độ khoan với PCB. [ZIP CAM](Robot_6DOF_RPi5_V2_gerbers.zip) · [Kiểm chứng native](../04_verification/automated_erc_drc_report.md)
- Bốn lỗ M3 H1–H4 Ø3,20 NPTH. Bốn NPTH Ø2,50 cho giá PCA và một Ø2,70 cho chốt định vị F1 là lỗ chức năng riêng. Chừa đường kính 7 mm cho washer/trụ M3. PCA cần đối chiếu spacing 55,88 × 19,05 mm và chiều cao socket đã ghép, dùng trụ cách điện. Hình bao chân Ø2,50 phải so lại với dung sai lỗ và vít của lô thực.
- Top là mặt lắp thân linh kiện. Đuôi XT60, THT, thiếc và fastener có thể nhô mặt đáy. Kiểm chân đã cắt, đế và vỏ ở 1:1. Khoảng cách tới đáy vỏ phải tính thêm dung sai, võng bo, đầu vít và tải dây. Mốc ban đầu để Hòa so fit là trụ ≥6 mm, với giả định đuôi đã hàn ≤2,5 mm. Chiều cao trên bo phải tính tụ 20,5 mm, stack PCA/amp, đầu cắm, bán kính uốn và chiều thao tác tháo cầu chì.

## Tiếp cận và phân cực

| Vị trí | Kiểm hình học và kiểm mẫu |
|---|---|
| +Y J1…J6 | Nhìn Top, tiếp cận thẳng từ +Z, nhãn S/+/- từ trái sang phải cho CH0/1/2/5/10/15. Cùng header trần 3P 2,54 mm nên có thể đảo chiều hoặc nhầm kênh. Dán theo kênh và đối chiếu từng sợi phía plug. |
| −X XT60 và AUX | XT60-M đứng, tiếp cận +Z, mặt chamfer ở đầu pad 1 PGND theo model. Pad 2 +5 V trùng phía dấu + đúc trên model. So mẫu và continuity trước lên nguồn. KF301 pad 1 +5 V / pad 2 PGND, dây vào ngang từ trái, vít tiếp cận từ Top. JP_PWR_SEL1 ngay dưới cọc, 1 AUX / 2 COM / 3 MAIN từ trên xuống. |
| +X I²S/UART | JST XH đứng, pin 1 ở đầu trên mỗi dãy, pad vuông trong CAD. Mô hình bên phải xoay 90° so với bản trái–phải trên cạnh dưới để theo hàng pad. Tiếp cận +Z và giữ dây ra +X sau bán kính uốn. Hai housing liền nhau có khoảng cách courtyard danh định 0,20 mm. Cần thử cả hai housing có dây, lấy tay/bắt dụng cụ được và chốt hướng lẫy thật. |
| −Y LED/PS2 | XH pin 1 ở phía trái mỗi dãy khi nhìn Top, gần dấu pin 1 hoặc pad vuông. JP_LED1 và F2/C5 ngay vùng LED, cơ khí shunt cần đo khi đầu LED cắm. Tiếp cận XH từ +Z, đưa dây về −Y. Bốn size XH 2/3/4/6P cùng pitch 2,50 mm có housing phân cực và khác số chân. Xác nhận bằng đúng housing/XHP, đặc biệt nếu dùng hàng tương thích hoặc crimp rời. |
| −Y phía trái amp | X1 trên MOD_AMP1 mở cổng dây về −Y, tua-vít từ +Z. Theo Eagle, khi nhìn Top, tiếp điểm trái là X1.2 VO+, phải là X1.1 VO−. Mặt mở model ở y≈86,17 mm, còn ≈3,83 mm tới mép bo và có đường đi tiếp ra khỏi bo. Biên phải courtyard amp x=27,76 mm, ngay sau vùng dây loa mới tới đầu XH LED x=28,15 mm. H4 và washer/trụ nằm bên trái đường X1. So cả đầu ferrule, đầu tua-vít, chiều tút dây, bán kính uốn và khe vỏ với mẫu. Cọc loa nối trực tiếp loa 4 Ω/3 W nổi, không nối VO± với GND. |
| Module | PCA dựng trên 5 đoạn socket, JP4.1 V+ không có chân carrier. Blue Pill 2×20 qua hai socket, USB quay +X, SWD ở phía đối diện trên model. Cần cắm thử đầu USB, boot/reset và kiểm VBUS. Amp qua 1×7, giữ tư thế bộ cọc lên trên. |

F2/C5 và U1 gần biên Blue Pill. Khoảng cách hình chiếu courtyard F2 tới Blue Pill và C5 khoảng 0,60 mm về X. C7 cách mép dưới vùng PCA khoảng 0,57 mm theo Y, C7 tới U1 khoảng 0,15 mm theo Y. J_LED1 cách JP_LED1 khoảng 0,33 mm theo Y theo hình bao bo trần. Đây là khoảng cách giữa courtyard danh định. Đo lại thao tác sau khi lắp dây và dung sai linh kiện thực.

## BOM thực đếm

| Nhóm | Số lượng | Cách đếm |
|---|---:|---|
| Linh kiện rời hàn carrier | 36 | 14 đầu cắm/header jumper, 9 tụ, 7 điện trở, 2 LED, 1 đế cầu chì F1, 2 PTC và 1 U1. |
| Đoạn đế cái 2,54 mm hàn carrier | 8 | Blue Pill 2 × 1×20, PCA 1×5 + 1×3 + ba 1×1, amp 1×7. |
| Module cắm | 3 | PCA9685 815 Rev C, Blue Pill, MAX98357A PID 3006. |
| Đặc trưng PCB | 9 | Bốn pad đo, H1–H4, một net-tie đồng NT1. Các lỗ chức năng khác thuộc footprint PCA/F1. |
| Fuse cartridge / shunt | 1 / 2 | Rời, không hàn. |
| Cơ khí / ngoài bo | 20 / 10 | Trụ/vít M3 và PCA riêng với các cụm ngoài bo trong BOM. |
| Phụ kiện gắn module | 9 | Bao gồm cọc 3,5 mm của amp và các đoạn header xuống socket. Cọc V+ trên PCA thuộc module, để trống. |

BOM có 48 reference PCB. So mục tiêu 36 rời + 8 socket, sai lệch bằng 0. [BOM CSV](BOM.csv) · [Nguồn linh kiện](../01_specs/procurement_sources.md)

## Kiểm ba ảnh 3D xuất từ KiCad 10.0.8

- [Top isometric](board_3d_top_iso.png). Xác nhận XT60 đứng, cartridge trong đế, hai tụ servo, một cọc xanh trên carrier, ba module cắm và cọc BTL trên amp hướng ra mép dưới. Nhìn được cửa cọc AUX về trái và vùng tua-vít từ trên. Cọc xanh là KF301 trên carrier; hai cọc tông xanh dương trong ảnh là cọc có sẵn của PCA và amp.
- [Top](board_3d_top.png). Đọc được sáu kênh S/+/- và bốn góc M3, xác định nhóm XH 2/3/4/6P, hai jumper, pin đầu của các dãy và hướng USB. Cọc BTL có dấu + trái và − phải. Một số chữ và pad giữa hai module nằm trong bóng hình chiếu, kiểm lại bằng [SVG PCB](board_layout_preview.svg) và file board.
- [Bottom isometric](board_3d_bottom_iso.png). Xác nhận đuôi xuyên lỗ, đuôi XT60 rõ hơn các chân nhỏ, lỗ cơ khí và trục V_SERVO B.Cu. Các thân linh kiện hiện ở phía kia của bo. Chiều nhô thiếc và khoảng hở đáy phải đo trên mẫu.

Model liên kết phủ đủ 39 footprint có thân hoặc assembly, 48 liên kết tới 28 model khác nhau. Pad đo, net-tie và NPTH không cần model linh kiện. STEP stock KiCad được đóng kèm, VRML của module và một số linh kiện là hình bao danh định. Điểm chân/module Adafruit được so với Eagle. Độ phủ model không xác nhận từng kích thước cơ khí, vật liệu, socket mated, chiều dài đuôi, housing/cáp hoặc lối vặn trong vỏ. Cần fixture 1:1 của Hòa. [Nguồn model stock](../02_eda/3dmodels/kicad-stock/SOURCE.md)

## Tái tạo và kiểm tra

Dùng Python đi kèm KiCad 10.0.8, cờ `-B`, chạy `02_eda/generate_and_verify_v2.py`. Script dùng NumPy, Pillow và pcbnew. Dùng `--checks-only` khi chỉ cần schematic, board, BOM và báo cáo; chạy mặc định để cập nhật CAM và render. Render raytrace native được cắt giữa tới 1920 × 1200, giữ nguyên tỉ lệ. [Báo cáo và lệnh kiểm](../04_verification/automated_erc_drc_report.md)

Trước khi duyệt thử, đối chiếu sơ đồ E-stop ngoài bo, dây phía trước F1, hold-up V_SERVO và điều kiện rearm. [Đặc tả P2.1](../01_specs/rev_p2_minimal_spec.md) · [Checklist thử bàn](../04_verification/bringup_checklist_v2.md)
