# WristSegNet v2 — Kiến trúc tự xây cho Raspberry Pi 5 (24–30 FPS)

Model instance segmentation tự xây hoàn toàn bằng PyTorch (không dùng YOLO, không cần MMDetection/MMCV), thiết kế riêng cho camera cổ tay OV5647 trên Raspberry Pi 5.

## Kiến trúc
- **Input:** `320 × 240` (tỷ lệ 4:3 khớp camera `640 × 480`).
- **Backbone:** Inverted Residual (Depthwise Separable) 4 tầng (`stride 2 -> 4 -> 8 -> 16`) + **SPPF** ở stride 16 để nhìn bao quát toàn khung hình.
- **Neck:** Lite FPN 48 kênh (`P4 -> P3 -> P2`).
- **Heads:**
  - `ProtoNet` ở stride 4 (`80 × 60`, 16 prototypes).
  - `DetectHead` anchor-free ở 2 tầng (`stride 8` và `stride 16`) dự đoán class (4 hình), box (CIoU), và 16 hệ số mask.
- **Runtime trên Pi 5:** ONNX Runtime đa luồng (nhanh gấp 2.5–4× TorchScript).

## Quy trình chạy từng bước trên Windows (RTX 4060)

Mở PowerShell tại `D:\wrist_seg_v2`:

### Bước 1: Kiểm tra nhanh 1 epoch (Smoke test)
```powershell
$py = "$env:USERPROFILE\Documents\ChatGPT\Project Robot & AI\RTMDet_Wrist_384_Windows_Code\.runtime\venv\Scripts\python.exe"
$data = "$env:USERPROFILE\Downloads\Robot Blocks 2000.v1-data.coco-segmentation"
& $py -u train.py --data $data --work-dir .\runs\smoke --smoke
```

### Bước 2: Train đầy đủ (150 epoch, batch 16)
```powershell
& $py -u train.py --data $data --work-dir .\runs\v2_320 --epochs 150 --batch-size 16 --workers 2 --val-every 5
```
*(Nếu dừng giữa chừng, chạy lại lệnh trên và thêm `--resume` ở cuối).*

### Bước 3: Xuất ONNX
```powershell
& $py -u export_onnx.py --checkpoint .\runs\v2_320\best.pt --output .\runs\v2_320\wrist_seg_v2.onnx
```

### Bước 4: Chọn ngưỡng tốt nhất trên valid & đo F1 trên test
```powershell
& $py -u evaluate.py --onnx .\runs\v2_320\wrist_seg_v2.onnx --data $data --output .\runs\v2_320\eval_report.json
```

### Bước 5: Chép sang Raspberry Pi 5 và chạy live
Chép 4 file sang cùng 1 thư mục trên Pi 5:
- `runs\v2_320\wrist_seg_v2.onnx`
- `runs\v2_320\wrist_seg_v2.json`
- `postprocess.py`
- `pi_wrist_live.py`

Trên Raspberry Pi 5:
```bash
pip install onnxruntime opencv-python numpy
# Chạy preview trực tiếp
python3 pi_wrist_live.py --model wrist_seg_v2.onnx --threads 4

# Đo tốc độ thực 30 giây (headless)
python3 pi_wrist_live.py --model wrist_seg_v2.onnx --headless --seconds 30 --threads 4
```
