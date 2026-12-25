# Phiên Bản 2 — Dual-AI Thuần C++17 (ZERO PyTorch • ZERO TensorFlow • ZERO ONNX Runtime)

Thư mục này là **Phiên bản 2** của hệ thống AI trên Robot 6-DOF (song song hoàn toàn với **Phiên bản 1 ONNX** đang hoạt động ổn định trong `04_pi5_deploy/`).

- **Không dùng bất kỳ thư viện Deep Learning nào (`torch`, `tensorflow`, `keras`, `onnxruntime` = 0 dòng!)**.
- Tự xây dựng toàn bộ **Deep Learning Framework (`MicroDL`) bằng C++17 thuần + OpenMP**:
  - Đầy đủ cả **Lan truyền xuôi (`forward`)**, **Lan truyền ngược giải tích (`backward`)**, và **Bộ tối ưu `Adam`** để **huấn luyện từ con số 0 (from scratch)** trực tiếp trên dữ liệu thật!
  - Đầy đủ cả **Biên dịch thư viện động `.so`** (`libwrist_seg_cpp.so`, `libvoice_cmd_cpp.so`) gọi trực tiếp vào **Web Control Station & Robot thật trên Raspberry Pi 5** qua cờ `--engine cpp` (`Chay_Web_Robot_CPP.sh`)!

---

## 1. Cấu trúc mã nguồn

| Tệp | Vai trò |
|---|---|
| `include/micro_dl.hpp` | Lõi Deep Learning thuần C++17: `Tensor`, `Param` (kèm `Adam`), `Conv2d` (thường + Depthwise + Pointwise 1x1 nhanh), `BatchNorm` (2D/1D + gập trọng số BN-Folding), `ConvBNAct`, `MaxPool2d` (argmax), `upsample_nearest`, `Conv1d` (hỗ trợ `dilation=1,2,4` & `groups`), `Linear`, `CrossEntropy`, `.wbin` serializer. |
| `src/wrist_seg_cpp.cpp` | Kiến trúc 1-đối-1 của **WristSegNet v2** (`InvertedResidual` + `SPPF` + `FPN` + `ProtoNet 16 kênh` + `Decoupled DetectHead` stride 8/16), gồm cả `Focal + Smooth-L1 + Mask BCE` training & C ABI (`wrist_create`, `wrist_infer`, `wrist_destroy`). |
| `src/voice_cmd_cpp.cpp` | Kiến trúc 1-đối-1 của **VoiceCmdNet v1** (`2D DWConv Stem` + `Proj1D` + `3× Dilated TCN d=1,2,4` + `SE1D` + `AttentiveStatsPool` + `3 Heads: 13 Intent / 5 Shape / 6 Color`), gồm cả Multi-Task Cross-Entropy training & C ABI (`voice_create`, `voice_infer`, `voice_destroy`). |
| `tools/prepare_dataset_bin.py` | Đóng gói tập dữ liệu ảnh COCO → `.wds` và tập dữ liệu giọng nói `.wav` → `.vds` (thuần NumPy + OpenCV, **0 dòng PyTorch**). |
| `tools/convert_onnx_to_wbin.py` | Trích xuất trọng số `.wbin` từ model đã train (thuần Python protobuf parser, **0 dòng PyTorch**) + kiểm chứng sai số tuyệt đối `--verify` so với Phiên bản 1. |
| `build_pi5.sh` | Biên dịch tự động cả 2 file `.so` và 2 file trainer `train_wrist_cpp`, `train_voice_cpp` trên Raspberry Pi 5 (`-O3 -std=c++17 -fopenmp -march=native`) và chạy `--selftest`. |

---

## 2. Chạy thử & So sánh trực tiếp Phiên bản 1 vs Phiên bản 2 trên Pi 5

### Bước A — Biên dịch trên Raspberry Pi 5 (tự động test Forward + Backprop + Adam)
```bash
cd ~/robot_ai/robot_6dof/09_pure_cpp_ai_v2
bash build_pi5.sh
```

### Bước B — Tạo file trọng số `.wbin` & Kiểm chứng độ khớp toán học (`max|Δ| < 1e-4`)
**Cách 1 (Huấn luyện từ đầu 100% thuần C++17 — không đụng PyTorch):**
```bash
# Ví dụ huấn luyện VoiceCmdNet từ file .wav thật bằng C++17 thuần:
~/robot_ai/wrist_seg_v2/.venv/bin/python3 tools/prepare_dataset_bin.py voice \
  --data-dir ~/robot_ai/voice_dataset --out build/voice_dataset.vds
./build/train_voice_cpp --train build/voice_dataset.vds ../voice_cmd_v1.wbin 40 8 0.002

# Ví dụ huấn luyện WristSegNet từ ảnh COCO thật bằng C++17 thuần:
~/robot_ai/wrist_seg_v2/.venv/bin/python3 tools/prepare_dataset_bin.py vision \
  --data-dir ~/robot_ai/vision_dataset/train --out build/wrist_dataset.wds --max-samples 200
./build/train_wrist_cpp --train build/wrist_dataset.wds ../wrist_seg_v2.wbin 30 0.001
```

**Cách 2 (Nạp ngay trọng số đã huấn luyện tối ưu sang `.wbin` để áp xuống phần cứng robot & so sánh FPS/độ chính xác tức thì):**
```bash
cd ~/robot_ai/robot_6dof/09_pure_cpp_ai_v2
~/robot_ai/wrist_seg_v2/.venv/bin/python3 tools/convert_onnx_to_wbin.py \
  --wrist-onnx ../wrist_seg_v2.onnx --wrist-out ../wrist_seg_v2.wbin \
  --voice-onnx ../voice_cmd_v1.onnx --voice-out ../voice_cmd_v1.wbin \
  --verify

# Đo tốc độ thuần C++17 trên CPU ARM Cortex-A76 của Pi 5:
OMP_NUM_THREADS=4 ./build/train_wrist_cpp --bench ../wrist_seg_v2.wbin
OMP_NUM_THREADS=4 ./build/train_voice_cpp --bench ../voice_cmd_v1.wbin
```

### Bước C — Chạy lên Phần cứng Robot thật & Chọn bản tốt hơn!
- **Chạy Phiên bản 1 (ONNX — bản gốc giữ nguyên 100%):**
  ```bash
  cd ~/robot_ai/robot_6dof
  bash Chay_Web_Robot.sh
  ```
- **Chạy Phiên bản 2 (Thuần C++17 — Zero PyTorch / Zero ONNX):**
  ```bash
  cd ~/robot_ai/robot_6dof
  bash Chay_Web_Robot_CPP.sh
  ```

Trên góc trái khung hình camera Web (`http://192.168.2.12:8080`) sẽ hiển thị rõ `WristSegNet [ONNX v1]` hoặc `WristSegNet [Pure C++17 v2]` kèm FPS & thời gian suy luận thực tế (ms) để so sánh trực tiếp!
