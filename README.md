# 6-DOF Dual-AI Robotic Arm (Raspberry Pi 5 + STM32F103 + Custom Vision & Voice ONNX)

Complete end-to-end hardware, embedded firmware, dual offline edge-AI models, PWA web control station, custom Carrier PCB Rev P2.1, 3D-printable enclosures, printable 1:1 workspace map, and Unity 6 digital twin for a **6-DOF Robotic Arm (Fabri Creator Brazo 4.0 — upgraded with `TD-8120MG` 20kg Digital Servos on J1–J3)**.

---

## Repository Structure (9 Modules)

| Folder | Description |
|---|---|
| `01_vision_ai/` | **WristSegNet v2 (Version 1)** — Custom from-scratch PyTorch → ONNX (`0.91 MB`) anchor-free instance segmentation + HSV color + distance-transform grasp-point detector (`~35–40 FPS` on Raspberry Pi 5 CPU, Macro F1 = `0.9044`, 4 shapes × 5 colors). |
| `02_voice_ai/` | **VoiceCmdNet v1 (Version 1)** — Custom from-scratch PyTorch → ONNX (`0.46 MB`) offline Vietnamese voice command recognizer (13 intents, 2.5s window, `~2–15 ms` on Pi 5) + recorded dataset. |
| `03_stm32_firmware/` | **STM32F103C8T6 (Blue Pill)** firmware driving `PCA9685` (`I2C1`, `500–2500 µs` @ 50 Hz), `UART2` (`115200 8N1` to Pi 5), wireless PS2 receiver, staggered soft-start, per-joint angle limits, idle Auto-OFF watchdog, and **250 ms automatic PCA9685 brownout & I2C1 bus recovery** (`REINIT`). |
| `04_pi5_deploy/` | **Raspberry Pi 5 All-in-One Deployment** — Bright White PWA Web Control Station (`pi_web_app.py` + `web_ui.html`), unified controller (`pi_robot_ai.py`), Pure C++17 ctypes bridge (`pi_cpp_engine.py`), academic kinematics/control (`kinematics_control.py`: DH FK, Analytical+DLS IK, Fuzzy-PID/PID/KSMC, Kalman 2D, Quintic minimum-jerk), 9-point TPS + 1-Click Auto-Correct + Slot-Snap + Click-to-Pick + 28 Hz Hysteresis Tracking, both ONNX models, 20 offline Vietnamese voice clips (`voice_clips/`), and deploy scripts (`Chay_Web_Robot.sh` for Version 1 ONNX, `Chay_Web_Robot_CPP.sh` for Version 2 Pure C++17). |
| `05_docs/` | 1:1 printable `600 × 600 mm` workspace decal (`decal_in_1_1_60x60cm.pdf/png`), system architecture documentation, hardware bring-up guides, and [Web Control Station Manual](05_docs/HUONG_DAN_SU_DUNG_WEB.md). |
| `06_3d_enclosure_stl/` | 6 watertight, support-free 3D-printable STL enclosures (`Main PCB Rev P2.1`, `E-Stop LA38-11ZS`, `Raspberry Pi 5`) + 3D previews. |
| `07_pcb_kicad_v2/` | **Carrier PCB Rev P2.1 (`100 × 90 mm`, 2 oz copper)** — KiCad 10 schematics/layout, manufacturing Gerbers (`Robot_6DOF_RPi5_V2_gerbers.zip`), BOM, star-ground power bus (`2 × 2200 µF` + `10A` fuse), and assembly guides. |
| `08_unity_digital_twin/` | **Unity 6 Digital Twin** (`6000.5.6f1`) matching Fabri Creator Brazo 4.0 links (`L1=150, L2=160, L3=110, L4+L5=120 mm`), live ONNX HTTP AI Bridge (`127.0.0.1:8765`), and automated EditMode/PlayMode test suites. |
| `09_pure_cpp_ai_v2/` | **Version 2: 100% Pure C++17 + OpenMP Dual-AI Engine (ZERO PyTorch / ZERO ONNX)** — Complete from-scratch `MicroDL` C++17 library (Forward + Analytical Backpropagation + Adam + BN-Folding) implementing both `WristSegNet v2` and `VoiceCmdNet v1` for both standalone training and real-time Raspberry Pi 5 hardware inference (`--engine cpp`). |

---

## Key Capabilities & Recent Upgrades

- **Precision Manipulation & Calibration:**
  - Upgraded primary load joints `J1 (Base)`, `J2 (Shoulder)`, `J3 (Elbow)` to **TD-8120MG 20kg Digital Servos** (`180°`, `500–2500 µs`).
  - **9-Point Thin-Plate Spline (TPS)** spatial mapping (`C1–C4` + `P1–P5`) + **1-Click Teach-by-Correction** + **100% Slot-Snap Mode** + **3-Axis 1-Way Anti-Backlash Slow Seat** + **Soft-Plunge Quintic descent**.
  - **Shape-Aware Grasp Planner:** automatic wide-open `J6` (`+24°`) for horizontally lying blocks, deep base grasp (`-6° J2`) for lying triangular prisms, wrist-fold compensation (`+7° J5`) for cylinders & rectangles, and tall-block perspective parallax compensation.
  - **Hybrid In-Tray Vision:** `WristSegNet v2` ONNX + inventory-consistent shape refinement (`VALID_BLOCK_PAIRS`) + dual-background (wood & white mat) red/white block recovery.
- **Interactive Web Control Station (PWA + Multi-User QR):**
  - **Click-to-Pick** directly on any detected block on the live video feed or detection chips.
  - **28 Hz Visual Tracking** (`Fuzzy-PID` / `PID` / `KSMC` + `Kalman 2D`) with hand-held close-up block support, 3-frame anti-flicker gate, hysteresis deadband, and automatic `1.5s` dwell-to-pick.
  - **Role-Based Access Control:** Guest mode + Admin PIN unlock + Guest Read-Only lock + instant QR code invite (`/qr`).

---

## Quick Start on Raspberry Pi 5

- **Version 1 (ONNX Runtime — Default, untouched):**
  ```bash
  cd ~/robot_ai/robot_6dof
  bash Chay_Web_Robot.sh
  ```
- **Version 2 (100% Pure C++17 — Zero PyTorch / Zero ONNX):**
  ```bash
  cd ~/robot_ai/robot_6dof/09_pure_cpp_ai_v2 && bash build_pi5.sh
  cd ~/robot_ai/robot_6dof && bash Chay_Web_Robot_CPP.sh
  ```

Then open `http://<Pi5-IP>:8080` (e.g., `http://192.168.2.12:8080` or `http://HuyPham.local:8080`) on any laptop or phone browser.

## Documentation

- 📘 [**Web Control Station & Calibration Manual (UI, API, Calibration, Storage)**](05_docs/HUONG_DAN_SU_DUNG_WEB.md)
- 🛠️ [**Carrier PCB Rev P2.1 Specification & Verification**](07_pcb_kicad_v2/01_specs/rev_p2_minimal_spec.md)
- ⚡ [**Pure C++17 Zero-PyTorch Dual-AI Engine (`09_pure_cpp_ai_v2`)**](09_pure_cpp_ai_v2/README.md)
