# VoiceCmdNet v1 — Model AI Giọng Nói tự xây cho Raspberry Pi 5

Kiến trúc mạng nơ-ron đa đầu ra (`Intent + Shape + Color`) tự viết 100% bằng PyTorch thuần trên phổ `Log-Mel Spectrogram` (thuần NumPy, **không cần cài `torchaudio` hay `pyaudio` trên Pi 5**).

## Quy trình thực hiện từng bước

### Bước 1: Thu giọng thật & tiếng ồn phòng trực tiếp bằng Mic gắn trên Pi 5
1. Đẩy 2 file thu âm từ Laptop sang Pi 5:
   ```powershell
   ssh huypham@HuyPham.local "mkdir -p ~/robot_ai/voice_cmd_v1"
   scp D:\voice_cmd_v1\audio_dsp.py D:\voice_cmd_v1\pi_record_voice.py huypham@HuyPham.local:~/robot_ai/voice_cmd_v1/
   ```
2. Cắm USB Mic vào Pi 5, mở Terminal trên Pi chạy:
   ```bash
   cd ~/robot_ai/voice_cmd_v1
   python3 pi_record_voice.py --out-dir ./pi_voice_data --repeats 4
   ```
   *(Mất khoảng ~5–7 phút đọc các câu lệnh hiển thị trên màn hình + 20 giây thu tiếng ồn nền/servo).*
3. Kéo dữ liệu vừa thu từ Pi 5 về ổ `D:` trên Laptop:
   ```powershell
   New-Item -ItemType Directory -Force D:\voice_cmd_v1\data\real_pi | Out-Null
   scp -r huypham@HuyPham.local:~/robot_ai/voice_cmd_v1/pi_voice_data/* D:\voice_cmd_v1\data\real_pi\
   ```

### Bước 2: Sinh thêm dữ liệu đa giọng nói tiếng Việt trên Laptop (tăng độ tổng quát)
```powershell
cd D:\voice_cmd_v1
$py = "$env:USERPROFILE\Documents\ChatGPT\Project Robot & AI\RTMDet_Wrist_384_Windows_Code\.runtime\venv\Scripts\python.exe"
& $py -m pip install edge-tts miniaudio
& $py -u generate_tts_data.py --out-dir .\data\tts_vi
```

### Bước 3: Train `VoiceCmdNet` trên RTX 4060 (~2–3 phút) & Xuất ONNX
```powershell
& $py -u train.py --data-dirs .\data\real_pi .\data\tts_vi --work-dir .\runs\v1 --epochs 80
& $py -u export_onnx.py --checkpoint .\runs\v1\best.pt --output .\runs\v1\voice_cmd_v1.onnx
```

### Bước 4: Đưa model lên Pi 5 chạy trực tiếp (Hỗ trợ cả VAD tự động + Nhấn phím Push-to-Talk)
```powershell
scp D:\voice_cmd_v1\runs\v1\voice_cmd_v1.onnx D:\voice_cmd_v1\runs\v1\voice_cmd_v1.json D:\voice_cmd_v1\pi_voice_live.py huypham@HuyPham.local:~/robot_ai/voice_cmd_v1/
```
Trên Pi 5 (dùng chung `.venv` đã có `onnxruntime` của `wrist_seg_v2`):
```bash
source ~/robot_ai/wrist_seg_v2/.venv/bin/activate
cd ~/robot_ai/voice_cmd_v1

# Chế độ kết hợp (Vừa tự bắt tiếng nói VAD, vừa cho nhấn Enter để Push-to-Talk):
python3 pi_voice_live.py --model voice_cmd_v1.onnx --mode both --threads 2

# Chế độ chỉ Push-to-Talk (an toàn tuyệt đối khi hội trường cực ồn):
python3 pi_voice_live.py --model voice_cmd_v1.onnx --mode ptt --threads 2
```
