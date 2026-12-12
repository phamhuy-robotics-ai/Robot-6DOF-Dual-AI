"""Interactive USB Microphone Recorder on Raspberry Pi 5 (uses built-in ALSA `arecord`).

No PyAudio/PortAudio compilation needed! Works out-of-the-box on Raspberry Pi OS.

Usage on Raspberry Pi 5:
    python3 pi_record_voice.py --out-dir ./pi_voice_data --repeats 4
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import time
from pathlib import Path

import numpy as np

from audio_dsp import DURATION_SEC, NUM_SAMPLES, RECORDING_PROMPTS, SAMPLE_RATE, save_wav_16k


def detect_alsa_mic() -> str:
    """Auto-detect the first USB / capture microphone from `arecord -l`."""
    try:
        res = subprocess.run(["arecord", "-l"], capture_output=True, text=True, check=True)
    except FileNotFoundError as exc:
        raise RuntimeError("`arecord` not found. Run `sudo apt install alsa-utils` on Pi.") from exc

    cards = []
    for line in res.stdout.splitlines():
        m = re.match(r"card\s+(\d+):\s*([^\[]+)\[([^\]]+)\],\s*device\s+(\d+):", line)
        if m:
            card_id, short_name, full_name, dev_id = m.groups()
            is_usb = "usb" in short_name.lower() or "usb" in full_name.lower()
            cards.append((is_usb, f"plughw:{card_id},{dev_id}", f"{short_name.strip()} ({full_name.strip()})"))

    if not cards:
        raise RuntimeError(
            "Không tìm thấy Micro nào qua `arecord -l`! Hãy kiểm tra đã cắm chặt USB Mic vào Pi 5 chưa."
        )
    # Prefer USB microphone
    cards.sort(key=lambda x: x[0], reverse=True)
    _, alsa_dev, desc = cards[0]
    print(f"[MIC] Đã nhận diện Micro: {desc} -> ALSA device `{alsa_dev}`", flush=True)
    return alsa_dev


def record_clip_alsa(device: str, seconds: float = DURATION_SEC) -> np.ndarray:
    """Record exact 16 kHz 16-bit mono clip via ALSA `arecord`."""
    n_samples = int(round(SAMPLE_RATE * seconds))
    n_bytes = n_samples * 2
    cmd = [
        "arecord",
        "-q",
        "-D", device,
        "-f", "S16_LE",
        "-r", str(SAMPLE_RATE),
        "-c", "1",
        "-t", "raw",
    ]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    try:
        raw = b""
        while len(raw) < n_bytes:
            chunk = proc.stdout.read(n_bytes - len(raw))
            if not chunk:
                break
            raw += chunk
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=0.5)
        except subprocess.TimeoutExpired:
            proc.kill()

    if len(raw) < n_bytes:
        err = proc.stderr.read().decode("utf-8", errors="ignore")
        raise RuntimeError(f"Ghi âm thất bại từ {device}: {err}")
    pcm = np.frombuffer(raw[:n_bytes], dtype=np.int16).astype(np.float32) / 32768.0
    return pcm


def level_bar(wav: np.ndarray) -> str:
    peak = float(np.max(np.abs(wav)))
    rms = float(np.sqrt(np.mean(wav ** 2)))
    bars = int(min(20, round(peak * 25)))
    status = "OK" if peak >= 0.04 else "QUÁ NHỎ (nói to/gần mic hơn!)"
    return f"[{'#' * bars}{'-' * (20 - bars)}] peak={peak:.2f} rms={rms:.3f} -> {status}"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, default=Path("pi_voice_data"))
    parser.add_argument("--device", type=str, help="ALSA device, e.g. plughw:1,0 (auto-detected if omitted)")
    parser.add_argument("--repeats", type=int, default=4, help="Số lần đọc lặp lại mỗi mẫu câu (mặc định: 4)")
    parser.add_argument("--noise-clips", type=int, default=12, help="Số đoạn nhiễu nền/servo 2s cần thu")
    args = parser.parse_args()

    device = args.device or detect_alsa_mic()
    out_dir = args.out_dir.resolve()
    clips_dir = out_dir / "clips"
    clips_dir.mkdir(parents=True, exist_ok=True)
    manifest_path = out_dir / "manifest.jsonl"

    existing = {}
    if manifest_path.is_file():
        for line in manifest_path.read_text(encoding="utf-8").splitlines():
            if line.strip():
                row = json.loads(line)
                existing[row["file"]] = row

    print("\n=== BƯỚC KIỂM TRA MICRO NHANH (1.5 giây) ===")
    input("Nhấn [Enter] rồi nói 'Alo một hai ba' để kiểm tra âm lượng mic...")
    test_wav = record_clip_alsa(device, 1.5)
    print("Kết quả Mic:", level_bar(test_wav))

    # Part 1: Background & servo noise
    pending_noise = [i for i in range(args.noise_clips) if f"noise_{i:03d}.wav" not in existing]
    if pending_noise:
        print(f"\n=== PHẦN 1: THU TIẾNG ỒN PHÒNG / SERVO ({len(pending_noise)} đoạn x 2 giây) ===")
        print("Giữ im lặng (có thể cho tay máy/servo cử động nhẹ để thu tiếng ồn động cơ).")
        input("Nhấn [Enter] để tự động thu liên tiếp tiếng ồn nền...")
        for idx in pending_noise:
            fname = f"noise_{idx:03d}.wav"
            print(f"  Đang thu nhiễu nền {idx + 1}/{args.noise_clips}...", end=" ", flush=True)
            wav = record_clip_alsa(device, DURATION_SEC)
            save_wav_16k(clips_dir / fname, wav)
            row = {
                "file": fname,
                "source": "real_pi",
                "intent": "nhieu_nen",
                "shape": "none",
                "color": "none",
                "text": "[background_noise]",
            }
            existing[fname] = row
            with manifest_path.open("a", encoding="utf-8") as f:
                f.write(json.dumps(row, ensure_ascii=False) + "\n")
            print(f"Xong (rms={float(np.sqrt(np.mean(wav**2))):.4f})")

    # Part 2: Spoken commands
    tasks = []
    for take in range(1, args.repeats + 1):
        for p_idx, (intent, shape, color, text) in enumerate(RECORDING_PROMPTS):
            fname = f"cmd_t{take:02d}_p{p_idx:02d}_{intent}_{shape}_{color}.wav"
            if fname not in existing:
                tasks.append((take, p_idx, fname, intent, shape, color, text))

    if not tasks:
        print(f"\nĐã thu đủ toàn bộ mẫu trong {out_dir}! Sẵn sàng chép về Laptop để train.")
        return

    print(f"\n=== PHẦN 2: THU GIỌNG LỆNH THẬT ({len(tasks)} câu x 2.0 giây) ===")
    print("Hướng dẫn: Nhấn [Enter] -> chờ chữ '>>> NÓI NGAY <<<' -> đọc câu hiển thị bình thường.")
    print("Gõ 'q' rồi Enter nếu muốn tạm nghỉ (lần sau chạy lại sẽ tiếp tục từ câu đang dở).\n")

    i = 0
    while i < len(tasks):
        take, p_idx, fname, intent, shape, color, text = tasks[i]
        cmd_in = input(f"[{i + 1}/{len(tasks)} | Lượt {take}/{args.repeats}] Chuẩn bị đọc:  \"{text}\"  -> Nhấn [Enter]: ").strip().lower()
        if cmd_in == "q":
            print("Đã lưu tiến độ. Chạy lại lệnh cũ để thu tiếp bất cứ lúc nào!")
            return

        print("  >>> NÓI NGAY (2.0s)... <<<", flush=True)
        wav = record_clip_alsa(device, DURATION_SEC)
        print("  " + level_bar(wav))

        retry = input("  Nhấn [Enter] để lưu, hoặc gõ 'r' + Enter để đọc lại câu vừa rồi: ").strip().lower()
        if retry == "r":
            continue

        save_wav_16k(clips_dir / fname, wav)
        row = {
            "file": fname,
            "source": "real_pi",
            "intent": intent,
            "shape": shape,
            "color": color,
            "text": text,
        }
        existing[fname] = row
        with manifest_path.open("a", encoding="utf-8") as f:
            f.write(json.dumps(row, ensure_ascii=False) + "\n")
        i += 1
        time.sleep(0.05)

    print(f"\nHOÀN TẤT! Đã lưu {len(existing)} file âm thanh tại: {out_dir}")


if __name__ == "__main__":
    main()
