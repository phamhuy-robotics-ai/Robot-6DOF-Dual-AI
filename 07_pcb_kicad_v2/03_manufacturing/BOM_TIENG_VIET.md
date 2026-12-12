# BOM carrier · Rev P2.1

Danh sách đặt mua chi tiết theo [BOM.csv](BOM.csv). Có 36 linh kiện rời hàn carrier, cộng 8 đoạn socket cái 2,54 mm, 3 module cắm, 1 cartridge cầu chì, 2 shunt, 20 chi tiết cơ khí và 9 phụ kiện gắn trên module. Bo có 4 pad đo, 4 lỗ M3 và 1 net-tie bằng đồng.

- **Nguồn chính và servo.** XT60-M đứng, đế Schurter 0031.8201 + cartridge 5×20 10 A, C1/C2 2.200 µF 16 V, C3 104, R_DIS1/R_SER1 1 kΩ, D1 5 mm xanh, 6 header đực 3P 2,54 mm.
- **Nguồn phụ và LED.** KF301 5,08 mm xanh 2P, JP_PWR_SEL1 3P và JP_LED1 2P 2,54 mm, RUEF110, C5 470 µF/16 V, JST XH 2P 2,50 mm.
- **Pi và audio.** XH 4P I²S, XH 3P UART, hai điện trở UART 220 Ω, MAX98357A Adafruit 3006, RUEF135, C7 470 µF/16 V, C8 104. Cọc loa 3,5 mm 2P thuộc module, đi loa trực tiếp.
- **PCA/STM32.** Adafruit 815 Rev C và Blue Pill, C9 104, R_OE1 1,8 kΩ 1%. Socket gồm hai 1×20, một 1×5, một 1×3, ba 1×1 và một 1×7 dùng cho amp.
- **PS2.** XH 6P 2,50 mm, AMS1117-3.3 SOT-223, C11/C12 100 µF/16 V, R_DAT1 và R_PSLED1 1 kΩ, D2 đỏ 3 mm.
- **Ngoài bo.** Loa 4 Ω/3 W, LA38-11ZS/khối ngắt NC, XT60-F và dây. Phương án ngắt DC và bảo vệ dây trước bo đang chờ Huy duyệt.

[Điều kiện chọn linh kiện và nguồn mua](../01_specs/procurement_sources.md) · [Cơ khí và thống kê](MANUFACTURING_NOTES.md)
