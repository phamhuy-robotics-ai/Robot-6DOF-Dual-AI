# BOM TIẾNG VIỆT CHI TIẾT — PCB CARRIER 6-DOF REV P2.1 (100 × 90 mm)

*Nguồn đối chiếu: `03_manufacturing/BOM.csv` và `03_manufacturing/MANUFACTURING_NOTES.md` (100% khớp 48 reference trên PCB Rev P2.1).*

---

## PHẦN 1: LINH KIỆN HÀN RỜI LÊN BO (36 món — xếp theo thứ tự nên hàn từ thấp đến cao)

| STT | Ký hiệu trên bo | Tên linh kiện & thông số cần mua | SL | Vị trí trên bo (nhìn mặt Top) | Chức năng & lưu ý khi mua/hàn |
|---:|---|---|---:|---|---|
| 1 | `U1` | **IC ổn áp dán AMS1117-3.3 (vỏ SOT-223)** | 1 | Giữa-dưới trái (trên `J_LED1`) | Hạ áp 5V → 3,3V riêng cho đầu thu PS2. **Linh kiện dán (SMD) duy nhất**; hàn đầu tiên, kiểm kỹ không dính thiếc chân 2–3. |
| 2 | `R_DIS1`, `R_SER1`, `R_PSLED1`, `R_DAT1` | **Điện trở 1 kΩ — 1/4 W (chân cắm)** | 4 | `R_DIS1` cạnh F1; `R_SER1` gần D1; `R_PSLED1` & `R_DAT1` mép dưới phải | `R_DIS1`: xả tụ servo; `R_SER1`/`R_PSLED1`: hạn dòng LED D1/D2; `R_DAT1`: bảo vệ đường DAT tay cầm PS2. |
| 3 | `R_RX1`, `R_TX1` | **Điện trở 220 Ω — 1/4 W (chân cắm)** | 2 | Mép phải, cạnh cổng `J_UART_PI1` | Hạn dòng/bảo vệ 2 đường UART TX/RX giữa Raspberry Pi 5 và STM32. |
| 4 | `R_OE1` | **Điện trở 1,8 kΩ — sai số 1% — 1/4 W (chân cắm)** | 1 | Giữa bo, cạnh Blue Pill & PCA9685 | Kéo lên 3,3V cho chân `OE` của PCA9685 để mặc định khóa PWM khi STM32 chưa khởi động xong. |
| 5 | `C3`, `C8`, `C9` | **Tụ gốm 100 nF (mã 104) X7R (chân cắm)** | 3 | `C3` gần tụ servo; `C8` gần amp; `C9` gần Blue Pill | Lọc nhiễu cao tần cho nguồn servo, nguồn amp MAX98357A và STM32. Không phân cực. |
| 6 | `D1` | **Đèn LED xanh lá Ø5 mm** | 1 | Góc trên bên phải (dưới `J5–J6`) | Báo có nguồn servo `V_SERVO`. Chân ngắn/cạnh vát (`K`) vào chân 1 (trái). |
| 7 | `D2` | **Đèn LED đỏ Ø3 mm** | 1 | Góc dưới bên phải (cạnh `J_PS2`) | Báo có nguồn `3.3V_PS2` từ IC `U1`. Chân ngắn/cạnh vát (`K`) vào chân 1 (trái). |
| 8 | `J1` – `J6` | **Header đực thẳng 1×3 chân (bước 2,54 mm)** | 6 | Hàng ngang sát mép trên (trái→phải: CH0, CH1, CH2, CH5, CH10, CH15) | Cắm 6 dây servo (`J1–J3` MG996R; `J4–J6` MG90S). Mua 1 thanh 1×40 bẻ ra rất rẻ. |
| 9 | `JP_PWR_SEL1` | **Header đực thẳng 1×3 chân (bước 2,54 mm)** | 1 | Mép trái, ngay dưới cọc xanh `AUX 5V` | Chọn nguồn cho mạch điều khiển (`2–3 MAIN` dùng chung nguồn tổ ong; `1–2 AUX` dùng nguồn phụ). |
| 10 | `JP_LED1` | **Header đực thẳng 1×2 chân (bước 2,54 mm)** | 1 | Mép dưới trái, ngay phía sau `J_LED1` | Đóng/mở nguồn 5V ra cổng đèn LED phụ (cắm 1 shunt để bật). |
| 11 | `J_LED1` | **Đế đực đứng JST-XH 2P (B2B-XH-A, bước 2,50 mm)** | 1 | Mép dưới trái (bên phải loa) | Cấp nguồn 5V ra đèn LED phụ chiếu sáng khay gắp (tùy chọn). |
| 12 | `J_UART_PI1` | **Đế đực đứng JST-XH 3P (B3B-XH-A, bước 2,50 mm)** | 1 | Mép phải (bên dưới `I2S`) | Giao tiếp UART2 (115200) nối Raspberry Pi 5 ↔ STM32. |
| 13 | `J_I2S_PI1` | **Đế đực đứng JST-XH 4P (B4B-XH-A, bước 2,50 mm)** | 1 | Mép phải (bên trên `UART`) | Truyền tín hiệu âm thanh số I²S từ Raspberry Pi 5 → module loa MAX98357A. |
| 14 | `J_PS2` | **Đế đực đứng JST-XH 6P (B6B-XH-A, bước 2,50 mm)** | 1 | Mép dưới giữa | Kết nối 6 dây SPI 3,3V tới đầu thu tay cầm không dây PS2 2.4GHz. |
| 15 | `J_AUX_IN1` | **Domino/cọc vít xanh lá KF301-2P (bước 5,08 mm)** | 1 | Mép trái giữa (`AUX 5V`) | **Cọc xanh duy nhất trên bo** — đấu nguồn 5V phụ tách riêng nếu cần (để trống khi shunt ở 2–3 MAIN). |
| 16 | `F2` | **Cầu chì tự phục hồi PTC RUEF110 (1,10 A, bước 5,08 mm)** | 1 | Dưới trái, cạnh `C5` | Bảo vệ quá dòng/ngắn mạch cho nhánh đèn LED phụ `J_LED1`. |
| 17 | `F3` | **Cầu chì tự phục hồi PTC RUEF135 (1,35 A, bước 5,08 mm)** | 1 | Trái dưới, phía trên module tím | Bảo vệ quá dòng/ngắn mạch cho nhánh khuếch đại loa MAX98357A. |
| 18 | `C11`, `C12` | **Tụ hóa 100 µF — 16 V (đường kính Ø6,3 mm)** | 2 | Mép dưới, giữa `J_LED1` và `J_PS2` | Tụ lọc đầu vào (`C11`) và đầu ra (`C12`) giúp IC `U1` ổn áp 3,3V không dao động. **Đúng cực +/−!** |
| 19 | `C5`, `C7` | **Tụ hóa 470 µF — 16 V (đường kính Ø8 × cao 12,5 mm)** | 2 | `C5` sau `J_LED1`; `C7` giữa trái trên `U1` | Lọc nguồn & chống sụt áp cục bộ cho nhánh LED (`C5`) và module loa (`C7`). **Đúng cực +/−!** |
| 20 | `C1`, `C2` | **Tụ hóa 2200 µF — 16 V (đường kính Ø10 × cao 20,5 mm)** | 2 | Góc trên trái (dưới `J1–J3`) | Tụ tích năng lượng chống sụt áp khi 6 servo giật dòng khởi động. **Đúng cực +/−!** |
| 21 | `F1` | **Đế cầu chì ống 5×20 mm gắn PCB (Schurter 0031.8201)** | 1 | Bên trái, dưới `XT60` | Giữ ống cầu chì 10 A bảo vệ toàn bộ đường nguồn động lực `V_SERVO`. |
| 22 | `J_PWR1` | **Giắc nguồn đực AMASS XT60-M loại đứng gắn PCB** | 1 | Mép trên trái (`5V IN`) | Nhận nguồn chính 5V 20A từ nguồn tổ ong (qua E-stop). **Cạnh vát quay lên trên (`−` PGND).** |

---

## PHẦN 2: ĐẾ CÁI (FEMALE HEADER 2,54 mm) HÀN TRÊN BO ĐỂ CẮM 3 MODULE (8 đoạn)

| STT | Ký hiệu trên bo | Quy cách đoạn đế cái (bước 2,54 mm) | SL | Vị trí trên bo | Chức năng |
|---:|---|---|---:|---|---|
| 23 | `Socket MOD_STM1` | **Header cái 1×20 chân** | 2 | Góc dưới bên phải (2 hàng song song cách 15,24 mm) | Cắm tháo nhanh bo STM32 Blue Pill. |
| 24 | `Socket MOD_AMP1` | **Header cái 1×7 chân** | 1 | Góc dưới bên trái | Cắm tháo nhanh module âm thanh MAX98357A. |
| 25 | `Socket MOD_PCA1` | **1×5** (1 đoạn) + **1×3** (1 đoạn) + **1×1** (3 đoạn) | 5 | Giữa bo | Cắm module PCA9685: 1×5 nối 5 chân điều khiển (chừa trống chân V+); 1×3 nối CH0–CH2; ba đế 1×1 nối CH5, CH10, CH15. |

*(Mẹo mua ở VN: mua 2–3 thanh **Header cái 1×40 chân bước 2,54 mm** rồi dùng kìm cắt gọt đúng các đoạn trên cho rẻ và dễ tìm.)*

---

## PHẦN 3: MODULE CẮM SẴN, CẦU CHÌ RỜI & SHUNT (6 món — không hàn trực tiếp lên carrier)

| STT | Ký hiệu | Tên linh kiện cần mua | SL | Vị trí lắp | Chức năng & lưu ý |
|---:|---|---|---:|---|---|
| 26 | `MOD_STM1` | **Bo STM32F103C8T6 Blue Pill** (kèm 2 thanh header đực 1×20 hàn quay xuống) | 1 | Góc dưới phải (cổng USB quay sang phải) | Vi điều khiển trung tâm đọc PS2/UART và lái PCA9685. |
| 27 | `MOD_PCA1` | **Module PWM 16 kênh PCA9685** (chuẩn Adafruit 815 Rev C, I2C `0x40`) | 1 | Giữa bo (cọc xanh V+ quay lên trên, **để trống**) | Phát xung PWM 50 Hz cho 6 servo (CH0/1/2/5/10/15). Kiểm đúng khoảng cách lỗ ốc 55,88×19,05 mm. |
| 28 | `MOD_AMP1` | **Module khuếch đại I²S MAX98357A màu tím** (chuẩn Adafruit 3006) | 1 | Góc dưới trái (cọc loa xanh 2P quay xuống mép dưới) | Giải mã âm thanh I²S từ Pi 5 khuếch đại ra loa 4Ω 3W. |
| 29 | `FUSE_F1` | **Ống cầu chì thủy tinh 5×20 mm — 10 A loại chậm (Time-lag)** | 1 | Gắn vào đế `F1` | Bảo vệ cháy dây/mạch khi kẹt servo hoặc ngắn mạch (nên mua 3–5 ống dự phòng). |
| 30 | `SHUNT_PWR`, `SHUNT_LED` | **Chốt cắm jumper (Shunt) 2,54 mm màu đen** | 2 | `JP_PWR_SEL1` (cắm `2–3 MAIN`) và `JP_LED1` (nếu dùng LED) | Chọn nguồn nuôi mạch điều khiển và bật/tắt cổng LED phụ. |

---

## PHẦN 4: CƠ KHÍ & DÂY CÁP NGOÀI BO

| STT | Nhóm | Tên phụ kiện cần mua | SL | Vị trí sử dụng | Chức năng & lưu ý |
|---:|---|---|---:|---|---|
| 31 | Cơ khí bo | **Trụ đồng/nhựa cách điện M3 (cao ≥ 6 mm) + ốc & long đen M3 (Ø ≤ 7 mm)** | 4 bộ | 4 lỗ góc `H1–H4` (Ø3,2 mm) | Nâng bo khỏi mặt bàn/khung kim loại để chân hàn mặt đáy không chạm chập. |
| 32 | Cơ khí PCA | **Trụ nhựa cách điện M2.5 (cao khớp socket) + ốc M2.5** | 4 trụ + 8 ốc | 4 lỗ Ø2,5 mm dưới `MOD_PCA1` | Giữ cố định bo PCA9685 không bị lung lay. |
| 33 | Nguồn & E-stop | **Giắc cái `XT60-F` + dây điện 14 AWG (đỏ/đen) + nút E-stop `LA38-11ZS` NC** | 1 bộ | Nối nguồn tổ ong 5V 20A → E-stop → `J_PWR1` | Cấp nguồn động lực 5V và ngắt khẩn cấp trên dây dương `+5V`. |
| 34 | Âm thanh | **Loa 4 Ω — 3 W** + cặp dây loa | 1 bộ | Bắt thẳng vào cọc xanh `X1` trên `MOD_AMP1` | Phát phản hồi giọng nói tiếng Việt từ robot. |
| 35 | Dây cáp JST-XH | **Phích cái JST-XH 2,50 mm + dây bấm sẵn:** loại `2P`, `3P`, `4P`, `6P` | Mỗi loại 1 | `J_LED1` (2P), `J_UART_PI1` (3P), `J_I2S_PI1` (4P), `J_PS2` (6P) | Nối LED phụ, UART Pi 5, I²S Pi 5 và đầu thu PS2 (mua dây bấm sẵn 1 đầu JST-XH, 1 đầu DuPont cái rất tiện cắm Pi 5!). |
| 36 | Tùy chọn | **Đèn LED dây 5V trắng trung tính (5000K–5500K, 1–4 W)** | 1 (tùy chọn) | Cắm vào `J_LED1` | Chiếu sáng phụ cho camera OV5647 nếu khu vực làm việc thiếu sáng. |

---

*Ghi chú: 9 chi tiết còn lại trong `BOM.csv` (`H1–H4` lỗ khoan, `NT1` cầu đồng Star-Ground, `TP1–TP4` 4 pad đo đồng trần) đã có sẵn trên bo PCB in ra — **không cần mua**.*
