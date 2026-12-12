# HƯỚNG DẪN CẮM DÂY BREADBOARD CHI TIẾT FULL PROJECT (ROBOT 6-DOF DUAL AI)

Tài liệu này khớp **100% từng chân** với firmware STM32 đã nâng cấp & biên dịch sẵn (`PS2_Robot_F103`) và code chạy song song 2 AI trên Raspberry Pi 5 (`pi_robot_ai.py`).

---

## 1. Quy Tắc Vàng An Toàn Điện (Đọc Trước Khi Cắm!)

> [!CAUTION]
> **KHÔNG BAO GIỜ cho dòng động lực `5V 20A` của 6 servo đi qua lỗ breadboard!**
> Thanh đồng trong breadboard chỉ chịu tối đa **`1–1.5A`** (chỉ dùng cho tín hiệu logic `3.3V`, I2C, UART, PS2). Nếu cho `5V 20A` chạy qua breadboard sẽ nóng chảy nhựa và sụt áp reset STM32.

1. **Tách riêng 3 đường nguồn — CHUNG 1 MASS (`GND`) điểm sao (Star-Ground):**
   - **Nguồn 1 — Pi 5:** Cấp riêng qua cổng USB-C (`5V 5A`).
   - **Nguồn 2 — Logic STM32 + PCA9685 + PS2:** Cấp `5V` vào chân `5V` (hoặc USB/ST-Link) của STM32 → lấy chân **`3.3V`** của STM32 cấp ra thanh ray Đỏ trên breadboard để nuôi **PCA9685 (`VCC`)** và **đầu thu PS2 (`3.3V`)**.
   - **Nguồn 3 — Động lực 6 Servo (`5V 20A`):** Đi thẳng bằng **dây to `16AWG`** từ nguồn tổ ong `5V 20A` → qua **Công tắc `15–20A`** → qua **Cầu chì `10A`** → vào thẳng **cọc xanh `V+ / GND` trên mạch PCA9685**!
2. **Đầu thu PS2 CHỈ CHẠY `3.3V`** — tuyệt đối **không** cắm vào `5V` (cháy chip thu ngay lập tức).
3. **STM32 và Raspberry Pi 5 đều dùng mức logic `3.3V`** → nối thẳng UART2 (`PA2/PA3`) sang Pi 5 (`Pin 8/10`) **không cần mạch chuyển mức**.

---

## 2. Sơ Đồ Đấu Nối Tổng Thể

```mermaid
flowchart LR
    subgraph AC["Nguồn động lực Servo (Dây to 16AWG — KHÔNG qua breadboard)"]
        PSU["Nguồn tổ ong 5V 20A\n(+V / COM)"]
        SW["Công tắc 15-20A\n+ Cầu chì 10A"]
        PSU -->|"+5V (16AWG Đỏ)"| SW
    end

    subgraph BB["BREADBOARD 830 LỖ (Chỉ đi tín hiệu & nguồn logic 3.3V)"]
        RAIL33["Thanh Ray ĐỎ: +3.3V Logic"]
        RAILGND["Thanh Ray XANH: GND Chung (Star-Ground)"]
        STM["STM32F103C8T6 (Blue Pill)\nCắm vắt rãnh giữa hàng 1-20"]
        PS2["Đầu thu PS2 (3.3V)\nPB12=ATT, PB13=CLK\nPB14=DAT, PB15=CMD"]
        STM -->|"3.3V"| RAIL33
        STM -->|"G"| RAILGND
        RAIL33 --> PS2
        RAILGND --> PS2
        STM <-->|"PB12..PB15"| PS2
    end

    subgraph PCA_BLK["Mạch PWM PCA9685 (0x40)"]
        PCA["PCA9685\n+ Tụ 1000uF 16V ở lỗ tụ V+"]
        S16["6 Servo (dây 22AWG)\nCH0, CH1, CH2, CH5, CH10, CH15"]
        PCA --> S16
    end

    subgraph PI["Raspberry Pi 5 (Nguồn USB-C riêng)"]
        PI5["Pi 5 GPIO\nPin 8 TXD | Pin 10 RXD | Pin 6 GND"]
        CAM["Camera OV5647 (CSI A-A)"]
        MIC["Micro USB AB17X"]
        CAM --> PI5
        MIC --> PI5
    end

    SW -->|"+5V vào cọc xanh V+"| PCA
    PSU -->|"GND (16AWG Đen) vào cọc xanh GND"| PCA
    PCA -.->|"1 dây nối về GND chung"| RAILGND

    RAIL33 -->|"VCC logic"| PCA
    RAILGND -->|"GND logic"| PCA
    STM <-->|"PB6=SCL, PB7=SDA, PB0=OE"| PCA

    PI5 -->|"Pin 8 TXD -> PA3 RX2"| STM
    STM -->|"PA2 TX2 -> Pin 10 RXD"| PI5
    PI5 -.->|"Pin 6 GND"| RAILGND
```

---

## 3. Bố Trí Trên Breadboard 830 Lỗ (Cắm Từ Trái Sang Phải)

- **Thanh ray Đỏ hàng trên (`+`):** Quy ước duy nhất là **`+3.3V`**.
- **Thanh ray Xanh hàng trên & hàng dưới (`-`):** Nối thông 2 thanh xanh với nhau bằng 1 dây đen → dùng làm **thanh `GND` chung toàn hệ thống**.
- **Hàng `1 → 20` (vắt ngang rãnh giữa):** Cắm **STM32F103C8T6 (Blue Pill)** sao cho cổng Micro-USB hướng ra mép trái và 4 chân nạp ST-Link hướng sang phải (hoặc ngược lại cho tiện tay).
- **Hàng `25 → 35`:** Cắm **Adapter/Đầu thu PS2** (hoặc nối dây cái-đực từ đầu thu vào hàng `25–30`).
- **Mạch PCA9685 & Nguồn `5V 20A`:** Đặt rời trên mặt đế (bắt trụ đồng), chỉ kéo **5 dây logic** (`VCC, GND, SCL, SDA, OE`) vào breadboard!

---

## 4. Bảng Nối Dây Chi Tiết Từng Chân (Cắm Đúng 100%)

### Cụm A — Cấp nguồn thanh ray Breadboard (từ STM32)
| Từ chân | Đến vị trí trên Breadboard | Màu dây gợi ý | Ghi chú |
|---|---|---|---|
| STM32 `3.3V` | Thanh ray **Đỏ (`+3.3V`)** | Cam / Đỏ | Nguồn logic `3.3V` cho PCA9685 & PS2 |
| STM32 `G` (GND) | Thanh ray **Xanh (`GND`)** | Đen | Mass gốc của STM32 |
| Nguồn `5V` (USB máy tính hoặc nguồn 5V sạch) | Cổng Micro-USB STM32 *(hoặc chân `5V`)* | — | Nuôi riêng board STM32 *(tuyệt đối không nối chân `5V` này vào thanh ray `3.3V`!)* |

### Cụm B — STM32 ↔ PCA9685 (Bus I2C1 + Ngắt an toàn OE)
| Chân STM32 | Chân hàng header trên PCA9685 | Ghi chú |
|---|---|---|
| Thanh ray **Đỏ (`+3.3V`)** | **`VCC`** | Nuôi chip điều khiển PCA9685 *(không phải cọc `V+`)* |
| Thanh ray **Xanh (`GND`)** | **`GND`** | Chung mass logic |
| **`PB6`** | **`SCL`** | Xung nhịp I2C1 (`100 kHz`) |
| **`PB7`** | **`SDA`** | Dữ liệu I2C1 (địa chỉ `0x40`) |
| **`PB0`** | **`OE`** | Tích cực mức THẤP (`LOW` = bật PWM, `HIGH` = ngắt an toàn khi lỗi) |

> [!TIP]
> **Gắn tụ chống sụt áp trên PCA9685:** Hàn/cắm 1 tụ hóa **`1000 µF` hoặc `2200 µF / 16V`** vào đúng vòng tròn trắng có dấu `+` / `-` ngay trên mạch PCA9685 (chân dài vào `+`, chân có vạch trắng sọc âm vào `-`).

### Cụm C — Nguồn công suất `5V 20A` → PCA9685 → 6 Servo (KHÔNG QUA BREADBOARD)
1. **Nguồn `5V 20A` → Cọc xanh (Terminal Block) trên PCA9685:**
   - `+V` nguồn `5V 20A` → **Công tắc `15–20A`** → **Cầu chì `10A`** → cọc xanh **`V+`** trên PCA9685 *(dây đỏ `16AWG`)*.
   - `COM (GND)` nguồn `5V 20A` → cọc xanh **`GND`** trên PCA9685 *(dây đen `16AWG`)*.
   - **Dây nối mass điểm sao:** Nối thêm 1 dây đen từ cọc `COM (GND)` của nguồn `5V 20A` (hoặc chân `GND` header PCA9685) vào **thanh ray Xanh (`GND`) trên breadboard**.
   - *(Nếu hôm nay/ngày mai bạn vẫn đang test tạm bằng nguồn **`5V 2A`** trước khi nguồn `5V 20A` về, vẫn đấu vào đúng cọc xanh `V+ / GND` này và chỉ chạy từng khớp nhẹ với `--speed 2` hoặc `3`.)*

2. **Cắm 6 Servo vào đúng kênh trên PCA9685** *(dùng dây nối dài `22AWG`)*:
   > **Chiều cắm jack 3 chân trên PCA9685:**
   > - Hàng chân **ĐEN (ngoài cùng)** = `GND` (dây **Nâu / Đen** của servo)
   > - Hàng chân **ĐỎ (ở giữa)** = `V+` (dây **Đỏ** của servo)
   > - Hàng chân **VÀNG (trong cùng gần chip)** = `PWM` (dây **Cam / Vàng** của servo)

   | Khớp Robot | Loại Servo | Kênh trên PCA9685 | Lệnh UART / Phím |
   |---|---|---|---|
   | **Khớp 1 — Đế xoay (Base)** | `MG996R` | **`CH0`** | `1 <góc>` / `A, D` |
   | **Khớp 2 — Vai (Shoulder)** | `MG996R` | **`CH1`** | `2 <góc>` / `W, S` |
   | **Khớp 3 — Khuỷu (Elbow)** | `MG996R` | **`CH2`** | `3 <góc>` / `I, K` |
   | **Khớp 4 — Gập cổ tay (Wrist Pitch)** | `MG90S` | **`CH5`** | `4 <góc>` / `J, L` |
   | **Khớp 5 — Xoay cổ tay (Wrist Roll)** | `MG90S` | **`CH10`** | `5 <góc>` / `U, O` |
   | **Khớp 6 — Ngàm kẹp (Gripper)** | `MG90S` | **`CH15`** | `6 <góc>` / `Z, X` |

### Cụm D — STM32 ↔ Đầu Thu Tay Cầm Không Dây PS2
| Chân trên Đầu thu PS2 | Nối vào đâu | Lưu ý |
|---|---|---|
| **`VCC` (`3.3V`)** | Thanh ray **Đỏ (`+3.3V`)** | **Tuyệt đối không cắm `5V`!** |
| **`GND`** | Thanh ray **Xanh (`GND`)** | — |
| **`CS` / `ATT`** | **`PB12`** | Chip Select |
| **`CLK`** | **`PB13`** | Clock |
| **`DAT` / `DI`** | **`PB14`** | Data từ PS2 về STM32 |
| **`CMD` / `DO`** | **`PB15`** | Lệnh từ STM32 ra PS2 |
| *(Chân `ACK`, `NC`, `7-9V`)* | **Bỏ trống** | Không cần nối |

### Cụm E — Raspberry Pi 5 ↔ STM32 (Giao tiếp UART2 `115200 8N1`)
*(Đếm chân trên hàng 40-pin GPIO của Pi 5: hàng ngoài cùng sát mép board là các chân số CHẴN `2, 4, 6, 8, 10...` tính từ đầu gần khe thẻ nhớ / góc trên trái!)*

| Chân trên Raspberry Pi 5 | Chân trên STM32 | Chức năng |
|---|---|---|
| **Pin 6 (`GND`)** *(chân thứ 3 hàng ngoài)* | Thanh ray **Xanh (`GND`)** | Chung mass UART (bắt buộc!) |
| **Pin 8 (`GPIO14 / TXD`)** *(chân thứ 4 hàng ngoài)* | **`PA3`** (`RX2`) | Pi 5 gửi lệnh xuống STM32 *(nối chéo TX→RX)* |
| **Pin 10 (`GPIO15 / RXD`)** *(chân thứ 5 hàng ngoài)* | **`PA2`** (`TX2`) | STM32 phản hồi `OK STATUS` lên Pi 5 *(nối chéo RX←TX)* |

### Cụm F — Ngoại vi cắm trực tiếp lên Raspberry Pi 5
- **Camera OV5647:** Cắm vào cổng `CAM/DISP 0` (hoặc `1`) bằng **cáp 22-pin loại `(A-A)`** (2 đầu cùng mặt đồng, mặt tiếp điểm đồng quay đúng phía lá tiếp xúc trong socket — *tuyệt đối không dùng cáp `(A-B)`*).
- **Micro USB (`AB17X USB Audio`):** Cắm vào bất kỳ cổng USB 2.0/3.0 nào trên Pi 5.

### Cụm G — Nạp code STM32 bằng ST-Link V2
| Chân ST-Link V2 | Chân cuối đuôi STM32 Blue Pill |
|---|---|
| `SWDIO` | `DIO` (`SWDIO`) |
| `SWCLK` | `DCLK` (`SWCLK`) |
| `GND` | `GND` |
| `3.3V` | `3.3V` *(chỉ cắm khi không cấp USB cho STM32)* |

---

## 5. Checklist 5 Bước Kiểm Tra TRƯỚC Khi Bật Nguồn `5V 20A`

1. [ ] **Kiểm tra nguồn PS2:** Đầu thu PS2 đang nối đúng thanh **`+3.3V`** (không phải `5V`).
2. [ ] **Kiểm tra nối chéo UART:** `Pi Pin 8 (TXD) → PA3`, `Pi Pin 10 (RXD) → PA2`, `Pi Pin 6 → GND`.
3. [ ] **Kiểm tra chiều 6 jack servo trên PCA9685:** Tất cả 6 dây **Nâu/Đen** đều nằm ở hàng chân **ngoài cùng (`GND`)**, dây **Cam/Vàng** ở hàng **trong cùng (`PWM`)**.
4. [ ] **Kiểm tra cực nguồn `5V 20A` & tụ `1000 µF`:** Dùng đồng hồ đo chắc chắn đầu ra nguồn tổ ong đúng **`5.0V – 5.2V`** (chỉnh chiết áp trên nguồn tổ ong nếu lệch quá `5.5V`!) và đúng cực `+ / -` trước khi đấu vào cọc xanh PCA9685.
5. [ ] **Test Logic trước — Bật Servo sau:** Cắm nguồn STM32 + Pi 5 trước (chưa bật công tắc `5V 20A`) → thấy đèn `PC13` trên STM32 nháy chậm `1 Hz` (báo đã nhận PCA9685 OK!) → chạy `PING` trên Pi 5 trả về `OK PONG` → **lúc đó mới bật công tắc `5V 20A`**!
