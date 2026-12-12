# Checklist thử bàn · Rev P2.1

**Kế hoạch để Huy duyệt. Chưa thực hiện với phần cứng.** Ghi số bo, đúng MPN/lô, nguồn, giới hạn dòng, nhiệt độ, số lần/ngưỡng và phiên bản firmware cho mỗi phép thử. Chuẩn bị DMM, nguồn giới hạn dòng, tải giả, oscilloscope và đầu dò vi sai BTL.

## Đo nguội

- [ ] Cắt nguồn MAIN/AUX và USB/SWD. Dùng TP1–TP2 xác nhận V_SERVO đã xả trước đổi dây. So print 1:1, vỏ, trụ, phần chân THT nhô xuống, đầu XT60, hướng khóa XH, đầu tua-vít và khoảng uốn dây loa. U1 pin 2/tab là VOUT, tụ hóa pad 1 dương và LED pad 1 cathode.
- [ ] Tháo F1 và hai shunt. Đo J_PWR1.2 → F1.1, F1.2 → TP1/C1+/C2+/J1…J6.2/JP_PWR_SEL1.3, J_PWR1.1 → TP2/J1…J6.3, JP_PWR_SEL1.1 → J_AUX_IN1.1. Hai phía đế F1 phải hở khi cartridge rời. Kiểm ngắn mạch 5 V–GND sau khi phép đo ổn định.
- [ ] Xác nhận MPN LA38/khối ngắt DC, NC latching nhấn hở, bảo vệ dây phía nguồn và cực ở XT60-F. Hoàn thành đánh giá DC/inrush và rearm trước lắp loom. Đo riêng dây loa tới X1.2 VO+ và X1.1 VO−, hai dây phải tách khỏi chassis/GND khi rời module và loa.

## Logic, LED và audio có tải giả

- [ ] Giữ MAIN/servo rút ra. Cấp riêng nguồn AUX có giới hạn dòng với shunt 1–2, giữ JP_LED1 hở. Kiểm 5V_AUX, 3V3_LOGIC TP3 và 3V3_PS2 tại J_PS2.2. Đo tín hiệu theo GND của nhánh, TP2 là PGND. Kiểm U1 lúc receiver rời/cắm và tải thay đổi, ghi dao động, dropout và nhiệt.
- [ ] Gắn Blue Pill, PCA, V+ trống. Đo TP4 khi PB0 high-Z và rail TP3=3,30 V, kỳ vọng xấp xỉ 2,80 V, cao hơn 2,31 V. Nếu PB0 active-low, xác nhận VOL <0,3 × VDD và trạng thái thực của sáu S. Bắt dạng sóng OE lúc boot/reset/brownout. Dò SCL/SDA tại PCA JP4.4/.3 bằng probe phù hợp; P2.1 không có pad I²C riêng.
- [ ] Với servo rời, kiểm 100 kHz/ACK 0x40, cấu hình UART 115200 8N1 và giao tiếp Pi qua TX/RX 3,3 V, lệnh PING/OFF theo phiên bản firmware sẽ dùng. Kiểm từng PWM ứng với kênh, PS2 DAT idle và tình trạng mất kết nối. Kiểm không thêm nguồn USB VBUS song song AUX, thử các tình huống một phía Pi bị tắt khi các cáp vẫn gắn theo fixture.
- [ ] Cắt nguồn, gắn JP_LED1 1–2 và tải giả có giới hạn. Đo rail J_LED1, dòng, sụt áp và nhiệt F2/shunt. Nối cặp BTL trực tiếp từ cọc module tới tải phù hợp; cấp AUX giới hạn, đo VIN/SCK/LRC/DIN theo cấu hình Pi, đo BTL bằng đầu dò vi sai. Kiểm F3 và phản ứng tự phục hồi. Không nối ground probe vào ngõ BTL.

## E-stop và phục hồi với tải giả

- [ ] Sau phê duyệt phần ngắt DC và bảo vệ dây, dùng fixture và nguồn bàn giới hạn dòng. Giữ servo rời, chỉ dùng tải giả đã duyệt. Kiểm trạng thái E-stop mở trước cấp nguồn, sau khi nhả, khi ấn trong tải, và mất/khôi phục nguồn với jumper AUX rồi MAIN.
- [ ] Đo inrush, sụt áp, dòng/ngắt DC và nhiệt tại khối ngắt, F1/đế, XT60, dây và servo header. Capture V_SERVO TP1–TP2, TP3, OE TP4 và sáu PWM khi mở NC và trong quá trình xả hoặc có hồi tiếp USB/Pi/AUX. Xác nhận thời gian về mức an toàn đo được; mốc 5 V xuống 1 V là ước tính 7,1 s khi chỉ xả qua 1 kΩ và tụ danh định. Ghi về việc D1 tắt trước khi rail xả hoàn toàn.
- [ ] Lặp theo đúng firmware dự kiến, với các trường hợp mất UART/PS2, lỗi I²C, treo logic, cấp nguồn lệch thứ tự, mất nguồn Pi và mục tiêu cũ. Ghi trạng thái khi nguồn quay lại và cách ngăn khởi động lại. Huy chốt tiêu chí rearm và kiểm giới hạn khớp trên mô phỏng trước khi cân nhắc thử servo.
