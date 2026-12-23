# CƠ SỞ LÝ THUYẾT ĐỘNG HỌC, HIỆU CHUẨN THỊ GIÁC VÀ ĐIỀU KHIỂN PHÂN CẤP CÁNH TAY ROBOT 6 BẬC TỰ DO

*(Tài liệu học thuật đối chiếu trực tiếp 1:1 với mã nguồn thực thi trên Raspberry Pi 5 và STM32F103C8T6 dùng cho Báo cáo & Bảo vệ Đồ án Tốt nghiệp)*

![Sơ đồ khối kiến trúc điều khiển phân tầng vòng kín](./figures_datn/fig04_hierarchical_closed_loop_architecture.png)

---

## 1. Mô hình Động học Cánh tay Robot 6-DOF (*Fabri Creator Brazo 4.0*)

### 1.1. Cấu hình cơ khí và quy ước hệ trục tọa độ
Cánh tay robot sử dụng cấu trúc chuỗi hở nối tiếp 5 khớp định vị – định hướng (**Y–P–P–R–P**) và 1 khớp chấp hành kẹp gắp (`J6`):
* $L_1 = 150\text{ mm}$: Chiều cao từ mặt bàn gỗ đến tâm trục khớp vai `J2`.
* $L_2 = 160\text{ mm}$: Chiều dài khâu cánh tay trên (`J2` $\to$ `J3`).
* $L_3 = 110\text{ mm}$: Chiều dài khâu cẳng tay (`J3` $\to$ `J5`, tích hợp khớp xoay dọc trục `J4`).
* $L_{45} = L_4 + L_5 = 120\text{ mm}$: Khoảng cách từ trục gập cổ tay `J5` đến tâm điểm tác động cuối **TCP (Tool Center Point)** giữa hai ngàm kẹp.

Hệ tọa độ gốc $\{0\}$ đặt tại tâm đế robot trên mặt bàn làm việc tuân theo quy tắc bàn tay phải:
* Trục $+X_0$: Hướng thẳng ra phía trước về tâm khay gắp vật (*Pick Zone*).
* Trục $+Y_0$: Hướng sang bên trái (theo chiều tăng góc khớp đế `S1`).
* Trục $+Z_0$: Hướng thẳng đứng từ mặt bàn lên trên.

Quan hệ chuyển đổi tuyến tính từ góc lệnh RC Servo thực tế $\mathbf{s} = [S_1, S_2, S_3, S_4, S_5]^T \in [0^\circ, 180^\circ]^5$ sang biến khớp động học $\mathbf{q} = [q_1, q_2, q_3, q_4, q_5]^T$:

$$
\begin{aligned}
q_1 &= S_1 - 90^\circ, \qquad q_2 = S_2 + 10^\circ, \qquad q_3 = -(S_3 + 55^\circ), \\
q_4 &= S_4 - 139^\circ, \qquad q_5 = S_5 - 120^\circ
\end{aligned}
$$

---

### 1.2. Động học Thuận theo chuẩn Denavit–Hartenberg (Standard DH)
Bảng tham số **Denavit–Hartenberg (DH)** của chuỗi động học (triển khai trực tiếp tại `build_dh_table()` và `forward_kinematics_dh()` trong `04_pi5_deploy/kinematics_control.py`):

| Khâu $i$ | Khớp vật lý | $\theta_i$ (độ) | $d_i$ (mm) | $a_i$ (mm) | $\alpha_i$ (độ) |
| :---: | :--- | :---: | :---: | :---: | :---: |
| **1** | `J1` – Xoay đế (*Base Yaw*) | $q_1$ | $L_1 = 150$ | $0$ | $+90^\circ$ |
| **2** | `J2` – Khớp vai (*Shoulder Pitch*) | $q_2$ | $0$ | $L_2 = 160$ | $0^\circ$ |
| **3** | `J3` – Khớp khuỷu (*Elbow Pitch*) | $q_3$ | $0$ | $L_3 = 110$ | $0^\circ$ |
| **4** | `J4` – Xoay cẳng tay (*Forearm Roll*) | $q_4$ | $0$ | $0$ | $-90^\circ$ |
| **5** | `J5` – Gập cổ tay & TCP (*Wrist Pitch*) | $q_5$ | $0$ | $L_{45} = 120$ | $0^\circ$ |

Ma trận biến đổi thuần nhất tổng quát của từng khâu DH:

$$
A_i(\theta_i, d_i, a_i, \alpha_i) =
\begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\
0 & \sin\alpha_i & \cos\alpha_i & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

Ma trận tư thế đầu kẹp TCP trong hệ tọa độ gốc $\{0\}$:

$$
T_0^{\text{TCP}}(\mathbf{q}) = A_1(q_1)\,A_2(q_2)\,A_3(q_3)\,R_x(q_4)\,A_5(q_5) =
\begin{bmatrix}
\mathbf{R}_0^{\text{TCP}}(\mathbf{q}) & \mathbf{p}_{\text{TCP}}(\mathbf{q}) \\
\mathbf{0}^T & 1
\end{bmatrix}
$$

Từ đó suy ra trực tiếp tọa độ Đề-các $\mathbf{p}_{\text{TCP}} = [X, Y, Z]^T$, bán kính vươn $R = \sqrt{X^2 + Y^2}$ và góc chúi đầu kẹp $\phi = \text{atan2}(r_{31}, \sqrt{r_{11}^2 + r_{21}^2})$.

#### Chỉ số khả năng thao tác Yoshikawa (Manipulability & Giám sát kỳ dị)
Từ ma trận **Jacobian vận tốc dài** $J_v(\mathbf{q}) = \frac{\partial \mathbf{p}_{\text{TCP}}}{\partial \mathbf{q}} \in \mathbb{R}^{3 \times 5}$, hệ thống tính trực tuyến chỉ số **Yoshikawa**:

$$
w(\mathbf{q}) = \sqrt{\det\!\left(J_v(\mathbf{q})\,J_v(\mathbf{q})^T\right)}
$$

Khi cánh tay tiến gần cấu hình duỗi thẳng hoàn toàn hoặc gập sát kỳ dị, $w(\mathbf{q}) \to 0$, giao diện Web App lập tức bật cảnh báo để bảo vệ cơ cấu.

---

### 1.3. Động học Nghịch: Tách biến hình học kết hợp Tinh chỉnh Jacobian DLS
Bài toán Động học nghịch (hàm `inverse_kinematics_6dof()` trong `kinematics_control.py`) tìm vector khớp $\mathbf{q}$ từ vị trí mục tiêu $(X, Y, Z)$ và góc tiếp cận $\phi$ qua **2 giai đoạn**:

1. **Giai đoạn 1 – Giải tích khép kín (Geometric Kinematic Decoupling):**
   * Góc xoay đế:
     $$q_1 = \text{atan2}(Y, X), \qquad r = \sqrt{X^2 + Y^2}$$
   * Tách tâm khớp cổ tay `J5` trong mặt phẳng hướng kính $(r, z)$:
     $$r_w = r - L_{45}\cos\phi, \qquad z_w = (Z - L_1) - L_{45}\sin\phi$$
   * Áp dụng định lý cosin cho tam giác phẳng 2 khâu $(L_2, L_3)$ (ưu tiên nhánh **khuỷu nâng cao – Elbow-Up** $q_3 < 0$ để thân tay luôn cao hơn thành khay gỗ):
     $$\cos q_3 = \frac{r_w^2 + z_w^2 - L_2^2 - L_3^2}{2 L_2 L_3}, \qquad q_3 = -\arccos(\cos q_3)$$
     $$q_2 = \text{atan2}(z_w, r_w) - \text{atan2}(L_3\sin q_3,\, L_2 + L_3\cos q_3), \qquad q_5 = \phi - q_2 - q_3$$

2. **Giai đoạn 2 – Tinh chỉnh lặp Levenberg–Marquardt Damped Least-Squares (DLS):**
   Để khử hoàn toàn sai số làm tròn và ghép kênh xoay 3D của `J4`, nghiệm giải tích được tinh chỉnh 5 bước lặp với hệ số tắt dần $\lambda^2 = 25.0$ (ổn định tuyệt đối ngay cả lân cận điểm kỳ dị):

   $$\Delta \mathbf{q}^{(k)} = J_v^T\!\left(J_v J_v^T + \lambda^2 I_3\right)^{-1} \left(\mathbf{p}_{\text{target}} - \mathbf{p}_{\text{FK}}(\mathbf{q}^{(k)})\right)$$

   Đảm bảo sai số khép kín $\left\|\mathbf{p}_{\text{target}} - \mathbf{p}_{\text{FK}}(\mathbf{q}^*)\right\|_2 < 0.05\text{ mm}$ trước khi lượng tử hóa sang độ nguyên của RC Servo.

---

## 2. Hiệu chuẩn Thị giác Lai: Projective Homography + Thin-Plate Spline (TPS)

### 2.1. Vì sao phải kết hợp Động học lý thuyết với Hiệu chuẩn phi tham số TPS?
Trên phần cứng giá rẻ sử dụng khung nhựa in 3D và động cơ RC Servo `MG996R`/`MG90S`:
* Độ rơ bánh răng (*gear backlash*) đạt $\pm 1.5^\circ \sim 2.5^\circ$ và độ đàn hồi dưới tải trọng cánh tay gây độ võng đầu kẹp $10 \sim 18\text{ mm}$.
* Camera `OV5647` gắn trên cổ tay (*Eye-in-Hand*) nhìn nghiêng góc $\approx 45^\circ$ gây sai số thị sai theo chiều cao vật (*Height Parallax*).
* Quỹ đạo quét ngang của khớp đế `J1` là **cung tròn cực** $(r, \theta)$ trong khi khay gỗ là hình chữ nhật Đề-các, khiến phép nội suy phẳng 4 góc cổ điển bị lệch cung tròn tại vùng tâm khay trung bình **16.6 – 29.5 mm** (cực đại **33.6 – 44.4 mm** tùy khoảng đặt khay).

### 2.2. Mô hình toán học Homography – Thin-Plate Spline
Từ 4 đỉnh vùng gắp trên ảnh $\{(x_i, y_i)\}_{i=1}^4$, ma trận biến đổi phối cảnh $H \in \mathbb{R}^{3 \times 3}$ ánh xạ tâm gắp ảnh $(g_x, g_y)$ về mặt phẳng chuẩn hóa $(u, v) \in [0, 1]^2$:

$$
\begin{bmatrix} \tilde{u} \\ \tilde{v} \\ \tilde{w} \end{bmatrix} = H \begin{bmatrix} g_x \\ g_y \\ 1 \end{bmatrix}, \qquad u = \frac{\tilde{u}}{\tilde{w}},\quad v = \frac{\tilde{v}}{\tilde{w}}
$$

Với tập $N \ge 5$ điểm mẫu hiệu chuẩn thực tế $\{(\mathbf{u}_i, \mathbf{q}_i)\}_{i=1}^N$ (4 góc + các điểm bù cung tròn giữa khay), hàm ánh xạ khớp phi tuyến được xấp xỉ bởi **Spline bản mỏng điều chuẩn (Regularized Thin-Plate Spline)** cực tiểu hóa năng lượng uốn cong bậc hai:

$$
\mathbf{q}(u, v) = \mathbf{a}_0 + \mathbf{a}_1 u + \mathbf{a}_2 v + \sum_{i=1}^{N} \mathbf{w}_i\,\phi\!\left(\|\mathbf{u} - \mathbf{u}_i\|_2\right), \qquad \phi(r) = r^2 \ln r
$$

Các trọng số $(\mathbf{W}, \mathbf{A})$ được giải trực tiếp từ hệ phương trình tuyến tính đối xứng có điều chuẩn $\mu = 10^{-4}$:

$$
\begin{bmatrix}
K + \mu I_N & P \\
P^T & \mathbf{0}_{3 \times 3}
\end{bmatrix}
\begin{bmatrix} \mathbf{W} \\ \mathbf{A} \end{bmatrix}
=
\begin{bmatrix} \mathbf{Q} \\ \mathbf{0}_{3 \times 6} \end{bmatrix}
$$

![So sánh độ chính xác Homography + TPS và Bilinear 4 góc](./figures_datn/fig02_tps_vs_bilinear_accuracy.png)

**Kết quả định lượng (kiểm chứng trực tiếp bằng mô hình Động học DH):**
* Nội suy song tuyến 4 góc phẳng: sai số trung bình **16.6 mm** (tới **29.5 mm** khi đặt khay xa), cực đại **33.6 – 44.4 mm**.
* Nội suy **5 điểm TPS** (+1 điểm tâm khay): sai số trung bình giảm còn **7.2 – 8.0 mm**.
* Nội suy **7 điểm TPS**: sai số trung bình giảm còn **3.0 – 4.4 mm** (nhỏ hơn nhiều so với độ mở ngàm kẹp `60 mm`, đảm bảo ôm trúng khối gỗ ổn định).

---

## 3. Ước lượng Trạng thái Kalman 2D & Bộ 3 Thuật toán Điều khiển Thị giác Vòng kín

Hệ thống triển khai đầy đủ chuỗi ước lượng trạng thái tối ưu và **3 thuật toán điều khiển phản hồi thị giác (IBVS)** cho phép chuyển đổi trực tiếp trên giao diện Web để khảo sát so sánh định lượng:

### 3.1. Bộ lọc Kalman 2D Vận tốc không đổi (`KalmanTargetTracker2D`)
Để khử nhiễu phân đoạn đơn khung hình, ước lượng vận tốc di chuyển của vật trên ảnh và bù trễ truyền thông camera $\to$ UART ($\tau_d \approx 22\text{ ms}$), vector trạng thái được định nghĩa là $\mathbf{x}_k = [g_x, g_y, v_x, v_y]^T$:

$$
\mathbf{x}_{k|k-1} = F_k \mathbf{x}_{k-1|k-1}, \qquad P_{k|k-1} = F_k P_{k-1|k-1} F_k^T + Q_k
$$

$$
F_k =
\begin{bmatrix}
1 & 0 & \Delta t & 0 \\
0 & 1 & 0 & \Delta t \\
0 & 0 & 0.985 & 0 \\
0 & 0 & 0 & 0.985
\end{bmatrix},
\qquad
H =
\begin{bmatrix}
1 & 0 & 0 & 0 \\
0 & 1 & 0 & 0
\end{bmatrix}
$$

Khi có phép đo tâm gắp $\mathbf{z}_k = [z_x, z_y]^T$ từ `WristSegNet v2`, hệ số lợi Kalman tối ưu và trạng thái hậu nghiệm được cập nhật:

$$
\begin{aligned}
K_k &= P_{k|k-1} H^T \left(H P_{k|k-1} H^T + R\right)^{-1} \\
\mathbf{x}_{k|k} &= \mathbf{x}_{k|k-1} + K_k \left(\mathbf{z}_k - H \mathbf{x}_{k|k-1}\right), \qquad P_{k|k} = (I_4 - K_k H) P_{k|k-1}
\end{aligned}
$$

Tọa độ đầu ra được bù trước độ trễ $\hat{\mathbf{g}}_k = [\hat{x}_k + \hat{v}_{x,k}\tau_d,\; \hat{y}_k + \hat{v}_{y,k}\tau_d]^T$, đồng thời duy trì dự đoán ngoại suy tối đa 2 khung hình liên tiếp nếu vật bị che khuất thoáng qua.

---

### 3.2. Thuật toán 1 – PID Rời rạc Kinh điển (Anti-Windup + Lọc đạo hàm LPF)
Sai số tâm ảnh có hướng $e[k] = d \cdot (\hat{g}_x[k] - \frac{W}{2})$ được xử lý với vùng chết $|e[k]| \le e_{\text{db}}$, kẹp chống bão hòa tích phân (*Anti-Windup*) và bộ lọc thông thấp bậc 1 cho khâu đạo hàm:

$$
\begin{aligned}
I[k] &= \text{clip}\!\left(I[k-1] + e[k]\Delta t,\; -\frac{u_{I,\max}}{K_i},\; +\frac{u_{I,\max}}{K_i}\right) \\
D_f[k] &= \alpha_d D_f[k-1] + (1 - \alpha_d)\frac{e[k] - e[k-1]}{\Delta t} \\
\Delta q_1[k] &= \text{clip}\!\left(K_p e[k] + K_i I[k] + K_d D_f[k],\; -u_{\max},\; +u_{\max}\right)
\end{aligned}
$$

---

### 3.3. Thuật toán 2 – Điều khiển Mờ Tự chỉnh PID 49 Luật (Mamdani Self-Tuning Fuzzy-PID)
Trên cơ cấu RC Servo có ma sát tĩnh phi tuyến và độ rơ bánh răng, một bộ hệ số $(K_p, K_i, K_d)$ cố định luôn gặp mâu thuẫn: $K_p$ lớn giúp bám nhanh khi vật ở xa nhưng gây vọt lố/rung quanh tâm; $K_p$ nhỏ thì êm nhưng chậm và dễ kẹt ma sát tĩnh.

Hệ thống giải quyết triệt để bằng bộ suy diễn mờ **Mamdani 2 đầu vào – 3 đầu ra (49 luật mờ)** chỉnh định trực tuyến $(K_p[k], K_i[k], K_d[k])$ ở mỗi chu kỳ lấy mẫu (`fuzzy_mamdani_tune()` trong `kinematics_control.py`):
* **Biến ngôn ngữ vào:** Sai số chuẩn hóa $E = \text{clip}(e / 220, -1, 1)$ và tốc độ biến thiên sai số $EC = \text{clip}(D_f / 750, -1, 1)$, chia thành 7 tập mờ tam giác đều: `NB (-3)`, `NM (-2)`, `NS (-1)`, `ZE (0)`, `PS (+1)`, `PM (+2)`, `PB (+3)`.
* **Hợp thành Mamdani (toán tử T-norm `min`) & Giải mờ trọng tâm (Centroid):**
  $$\mu_{i,j}(E, EC) = \min\!\left(\mu_{A_i}(E),\, \mu_{B_j}(EC)\right), \qquad \Delta K_\star = \frac{\sum_{i,j} \mu_{i,j}\, R^{(\star)}_{i,j}}{3 \sum_{i,j} \mu_{i,j}} \in [-1, +1]$$
* **Luật cập nhật hệ số thích nghi trực tuyến:**
  $$K_p[k] = K_{p0}(1 + 0.48\,\Delta K_p), \quad K_i[k] = K_{i0}(1 + 0.65\,\Delta K_i), \quad K_d[k] = K_{d0}(1 + 0.55\,\Delta K_d)$$

Bảng 49 luật mờ cho hệ số khuếch đại tỷ lệ $\Delta K_p$ (tương tự cho $\Delta K_i$ triệt bão hòa tích phân khi ở xa và $\Delta K_d$ tăng giảm chấn khi tiến sát tâm):

| $E \backslash EC$ | **NB** | **NM** | **NS** | **ZE** | **PS** | **PM** | **PB** |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **NB** | `+3 (PB)` | `+3 (PB)` | `+2 (PM)` | `+2 (PM)` | `+1 (PS)` | `0 (ZE)` | `0 (ZE)` |
| **NM** | `+3 (PB)` | `+2 (PM)` | `+2 (PM)` | `+1 (PS)` | `+1 (PS)` | `0 (ZE)` | `-1 (NS)` |
| **NS** | `+2 (PM)` | `+2 (PM)` | `+1 (PS)` | `+1 (PS)` | `0 (ZE)` | `-1 (NS)` | `-1 (NS)` |
| **ZE** | `+1 (PS)` | `+1 (PS)` | `0 (ZE)` | `-1 (NS)` | `0 (ZE)` | `+1 (PS)` | `+1 (PS)` |
| **PS** | `-1 (NS)` | `-1 (NS)` | `0 (ZE)` | `+1 (PS)` | `+1 (PS)` | `+2 (PM)` | `+2 (PM)` |
| **PM** | `-1 (NS)` | `0 (ZE)` | `+1 (PS)` | `+1 (PS)` | `+2 (PM)` | `+2 (PM)` | `+3 (PB)` |
| **PB** | `0 (ZE)` | `0 (ZE)` | `+1 (PS)` | `+2 (PM)` | `+2 (PM)` | `+3 (PB)` | `+3 (PB)` |

---

### 3.4. Thuật toán 3 – Điều khiển Trượt Động học bền vững (Lyapunov Kinematic SMC – KSMC)
Để đảm bảo tính bền vững trước nhiễu ánh sáng và bất định hệ số khuếch đại thị giác (pixel/độ thay đổi theo khoảng cách vật), mặt trượt tích phân được thiết kế:

$$
s(t) = e(t) + \lambda \int_0^t e(\tau)\,d\tau, \qquad (\lambda > 0)
$$

Chọn **hàm ứng viên Lyapunov** xác định dương $V(s) = \frac{1}{2} s^2$. Khi điều khiển vận tốc góc khớp đế $\dot{q}_1$ tuân theo luật tiếp cận có lớp biên $\Phi > 0$ (thay hàm $\text{sgn}(s)$ gián đoạn bằng hàm bão hòa liên tục $\text{sat}(s/\Phi)$ để khử hoàn toàn hiện tượng rung *chattering* trên hộp số servo):

$$
\Delta q_1[k] = \text{clip}\!\left(u_{\text{smc}}\,\text{sat}\!\left(\frac{s[k]}{\Phi}\right) + K_{d,\text{smc}} D_f[k],\; -u_{\max},\; +u_{\max}\right), \qquad \text{sat}(z) = \text{clip}(z, -1, 1)
$$

Ngoài lớp biên $|s| > \Phi$, đạo hàm hàm Lyapunov thỏa mãn điều kiện trượt chặt $\dot{V}(s) = s \dot{s} \le -\eta |s| < 0$, đảm bảo quỹ đạo sai số hội tụ hữu hạn về dải biên $|s| \le \Phi$ và trượt tiệm cận theo hàm mũ $e(t) \to 0$ với hằng số thời gian $1/\lambda$.

![Mặt luật mờ Mamdani 49 luật và so sánh đáp ứng quá độ 3 bộ điều khiển](./figures_datn/fig03_fuzzy_pid_surface_and_step_response.png)

---

### 3.5. Quỹ đạo Đa thức Bậc 5 Cực tiểu Độ giật & Phản hồi Đóng vòng Cấp tác vụ
1. **Quỹ đạo Đa thức Bậc 5 (*Minimum-Jerk Quintic Polynomial*):**
   Cả 6 khớp được đồng bộ hóa thời gian theo đa thức bậc 5 thỏa mãn điều kiện biên êm tuyệt đối $\dot{q}(0) = \dot{q}(T) = \ddot{q}(0) = \ddot{q}(T) = 0$:

   $$
   \mathbf{q}(t) = \mathbf{q}_0 + (\mathbf{q}_f - \mathbf{q}_0)\left(10\tau^3 - 15\tau^4 + 6\tau^5\right), \qquad \tau = \frac{t}{T} \in [0, 1]
   $$

   ![So sánh quỹ đạo đa thức bậc 5 Quintic và nội suy tuyến tính](./figures_datn/fig01_quintic_vs_linear_trajectory.png)

2. **Phản hồi thị giác đóng vòng cấp tác vụ (*Task-Level Closed-Loop Verification & Auto-Retry*) và Xuất CSV thực nghiệm:**
   Sau mỗi chu trình gắp – thả, robot quay về tư thế `OBSERVE` kiểm tra vùng điểm gắp ($\|\mathbf{g}_{\text{post}} - \mathbf{g}_{\text{pick}}\|_2 \le 26\text{ px}$). Nếu khối gỗ vẫn còn tại chỗ do trượt ngàm, hệ thống tự động hạ bù khớp vai ($\Delta J_2 = -3^\circ$) để gắp lại, đồng thời ghi nhật ký từng lần thử và xuất trực tiếp tệp `thuc_nghiem_robot_6dof.csv` phục vụ vẽ bảng kết quả chương Thực nghiệm ĐATN.

---

## 4. Cẩm nang Trả lời Nhanh 6 Câu Hỏi Phản Biện Hội Đồng

1. **"Động học thuận/nghịch của em viết theo phương pháp nào và chạy ở đâu?"**
   > Dạ em xây dựng Động học thuận theo chuẩn **Denavit–Hartenberg (DH)** kèm giám sát chỉ số khả năng thao tác **Yoshikawa** $w(\mathbf{q})$, và Động học nghịch bằng **tách biến hình học giải tích kết hợp lặp Jacobian Damped Least-Squares (DLS)**. Cả hai đều chạy trực tuyến thời gian thực trên Raspberry Pi 5 (`kinematics_control.py`, hiển thị trực tiếp tọa độ TCP $X,Y,Z$ trên Web App) đồng bộ với bản Digital Twin trên Unity.

2. **"Tại sao khi gắp vật bằng camera em không chỉ dùng IK thuần túy mà lại kết hợp Homography + Thin-Plate Spline (TPS)?"**
   > Dạ vì cơ cấu thực tế dùng khung in 3D và servo RC giá rẻ có độ rơ bánh răng $\sim 2^\circ$ và độ đàn hồi dưới tải, nếu chỉ dùng IK lý thuyết sẽ có sai số hệ thống. Việc kết hợp **Homography + Thin-Plate Spline (TPS)** giúp hệ thống học trực tiếp mặt cong phi tuyến từ thực nghiệm, giảm sai số giữa khay xuống còn `3.0 – 4.4 mm` mà vẫn giữ FK/IK chuẩn để giám sát miền làm việc và kỳ dị.

3. **"Hệ thống của em dùng thuật toán điều khiển gì? Là điều khiển thông minh hay điều khiển phản hồi kinh điển?"**
   > Dạ hệ thống kết hợp cả **ước lượng tối ưu, điều khiển thông minh và điều khiển bền vững** trong kiến trúc phân tầng đóng vòng: đầu vào tâm ảnh đi qua **Bộ lọc Kalman 2D** để ước lượng vận tốc và bù trễ; vòng bám mục tiêu hỗ trợ chuyển đổi trực tuyến giữa **3 thuật toán** gồm **Mamdani Self-Tuning Fuzzy-PID 49 luật mờ** (điều khiển thông minh), **Trượt động học KSMC theo Lyapunov** (điều khiển bền vững) và **PID rời rạc kinh điển**, kèm tính toán trực tiếp chỉ số `RMSE`, `Ess`, `Overshoot %` và `Ts` trên giao diện.

4. **"Tại sao em dùng Trượt động học (Kinematic SMC) và Fuzzy-PID mà không dùng Computed-Torque hay SMC mức mô-men xoắn?"**
   > Dạ vì cơ cấu chấp hành của đồ án là động cơ RC Servo `MG996R`/`MG90S` nhận xung vị trí PWM `50 Hz` qua IC `PCA9685` (mạch vòng dòng điện/mô-men xoắn nằm đóng kín bên trong vi mạch nội của servo, không xuất dòng hay encoder ra STM32). Do đó, thiết kế điều khiển ở **mức động học & thị giác (Visual/Kinematic-level Fuzzy-PID và KSMC)** kết hợp quỹ đạo bậc 5 là chính xác tuyệt đối về mặt vật lý điều khiển và trung thực 100% với phần cứng thực tế.

5. **"Tại sao em chọn quỹ đạo đa thức bậc 5 (Quintic) thay vì nội suy tuyến tính?"**
   > Dạ nội suy bậc 1 có bước nhảy vận tốc ở đầu/cuối tạo xung gia tốc lớn làm rung khung nhựa in 3D và kéo dòng khởi động cao. Đa thức bậc 5 đảm bảo cả vận tốc và gia tốc tại $t=0$ và $t=T$ đều bằng `0` (*Minimum-Jerk*), đồng thời kết hợp hạ/nhấc thẳng đứng để ngàm kẹp không quệt ngang làm đổ vật.

6. **"Điểm đóng góp AI riêng của đồ án là gì?"**
   > Dạ toàn bộ 2 mô hình AI (`WristSegNet v2` phân đoạn hình dạng + điểm gắp và `VoiceCmdNet v1` nhận dạng 13 lệnh tiếng Việt) đều do em tự thiết kế kiến trúc nhẹ, tự thu thập dữ liệu và tự huấn luyện từ đầu (*from scratch*, không dùng YOLO có sẵn), xuất ONNX chạy song song 100% Offline trên CPU Raspberry Pi 5 ở tốc độ `~38–44 FPS`.
