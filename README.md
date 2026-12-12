# 6-DOF Dual-AI Robotic Arm (Raspberry Pi 5 + STM32F103 + Custom Vision & Voice ONNX)

Complete end-to-end hardware, embedded firmware, dual offline edge-AI models, web control station, custom PCB, 3D-printable enclosures, printable workspace map, and Unity 6 digital twin for a **6-DOF Robotic Arm (Fabri Creator Brazo 4.0)**.

## Repository Structure (8 Modules)

| Folder | Description |
|---|---|
| `01_vision_ai/` | **WristSegNet v2** — 100% custom from-scratch PyTorch → ONNX (`0.91 MB`) instance segmentation + HSV color + grasp-point detector (`~25–27 FPS` on Raspberry Pi 5 CPU, Macro F1 = `0.9044`, 4 shapes × 5 colors). |
| `02_voice_ai/` | **VoiceCmdNet v1** — 100% custom from-scratch PyTorch → ONNX (`0.46 MB`) offline Vietnamese voice command recognizer (13 intents, 2.5s window, `~2–15 ms` on Pi 5) + recorded dataset. |
| `03_stm32_firmware/` | **STM32F103C8T6 (Blue Pill)** firmware driving PCA9685 (`I2C1`), UART2 (`115200 8N1` to Pi 5), PS2 receiver, soft-start, per-joint angle limits, and idle Auto-OFF watchdog. |
| `04_pi5_deploy/` | **Raspberry Pi 5 All-in-One Deployment** — Web Control Station (`pi_web_app.py` + `web_ui.html`), unified CLI/OpenCV controller (`pi_robot_ai.py`), interactive 5-step calibrator (`calibrate_robot.py`), both ONNX models, 20 offline Vietnamese feedback clips (`voice_clips/` for `MAX98357A`), and 1-click deploy script (`Day_Code_Len_Pi5.bat`). |
| `05_docs/` | 1:1 printable `600 × 600 mm` workspace decal (`decal_in_1_1_60x60cm.pdf/png`), breadboard bring-up diagrams, and gripper anti-slip guide. |
| `06_3d_enclosure_stl/` | 6 watertight, support-free 3D-printable STL enclosures (`Main PCB Rev P2.1`, `E-Stop LA38-11ZS`, `Raspberry Pi 5`) + 3D previews. |
| `07_pcb_kicad_v2/` | **Carrier PCB Rev P2.1 (`100 × 90 mm`, 2 oz copper)** — KiCad schematics/layout, manufacturing Gerbers (`Robot_6DOF_RPi5_V2_gerbers.zip`), BOM, star-ground power bus (`2 × 2200 µF` + `10A` fuse), and assembly guides. |
| `08_unity_digital_twin/` | **Unity 6 Digital Twin** (`6000.5.6f1`) matching exact Fabri Creator Brazo 4.0 links (`L1=15, L2=16, L3=11, L4+L5=12 cm`), 4-bar parallel gripper kinematics, live dual-AI ONNX WebSocket bridge, and automated EditMode/PlayMode tests. |

## Quick Start on Raspberry Pi 5

```bash
cd ~/robot_ai/robot_6dof
bash Chay_Web_Robot.sh
```

Then open `http://<Pi5-IP>:8080` (e.g., `http://192.168.137.2:8080`) on any laptop or phone browser.
