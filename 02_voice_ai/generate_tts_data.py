"""Generate multi-speaker Vietnamese command dataset via Microsoft Neural TTS (`edge-tts`).

Complements your real Pi USB-mic recordings with diverse phrasing, speaking rates, and male/female
voices so VoiceCmdNet generalizes cleanly without needing hours of manual recording.

Requirements on Windows:
    pip install edge-tts miniaudio
"""

from __future__ import annotations

import argparse
import asyncio
import json
from pathlib import Path

import numpy as np

from audio_dsp import DURATION_SEC, NUM_SAMPLES, SAMPLE_RATE, VALID_BLOCK_PAIRS, pad_or_trim, save_wav_16k


VOICES = ("vi-VN-NamMinhNeural", "vi-VN-HoaiMyNeural")
RATES = ("-12%", "+0%", "+14%")

SHAPE_WORDS = {
    "vuong": ("khối vuông", "hình vuông", "vuông"),
    "tam_giac": ("khối tam giác", "hình tam giác", "tam giác"),
    "tru_tron": ("khối trụ tròn", "hình trụ tròn", "trụ tròn", "hình trụ"),
    "chu_nhat": ("khối chữ nhật", "hình chữ nhật", "chữ nhật"),
}
COLOR_WORDS = {
    "do": ("màu đỏ", "đỏ"),
    "vang": ("màu vàng", "vàng"),
    "xanh_la": ("màu xanh lá", "xanh lá", "xanh lá cây"),
    "xanh_duong": ("màu xanh dương", "xanh dương", "xanh nước biển"),
    "trang": ("màu trắng", "trắng"),
}


def build_utterance_catalog():
    items = []
    # 1. Pick specific shape + color
    prefixes = ("gắp", "robot gắp", "lấy", "hãy gắp")
    for shape, colors in VALID_BLOCK_PAIRS.items():
        for color in colors:
            for sw in SHAPE_WORDS[shape]:
                for cw in COLOR_WORDS[color]:
                    for pf in prefixes[:2]:
                        items.append(("gap_vat", shape, color, f"{pf} {sw} {cw}"))
            # Also add extra natural prefixes
            items.append(("gap_vat", shape, color, f"lấy cho tôi {SHAPE_WORDS[shape][0]} {COLOR_WORDS[color][0]}"))
            items.append(("gap_vat", shape, color, f"hãy lấy {SHAPE_WORDS[shape][1]} {COLOR_WORDS[color][1]}"))

    # 2. System commands (phan_loai, dung_lai, ve_goc)
    for txt in (
        "phân loại tất cả", "robot phân loại tất cả", "bắt đầu phân loại",
        "phân loại các khối", "tự động phân loại", "chia loại khối hình",
    ):
        items.append(("phan_loai", "none", "none", txt))

    for txt in (
        "dừng lại", "robot dừng lại", "tạm dừng", "đứng yên", "ngừng hoạt động", "khoan đã dừng lại",
    ):
        items.append(("dung_lai", "none", "none", txt))

    for txt in (
        "về vị trí gốc", "robot về vị trí gốc", "quay về vị trí ban đầu",
        "về gốc tọa độ", "đưa tay về vị trí nghỉ", "về home",
    ):
        items.append(("ve_goc", "none", "none", txt))

    # 2b. Direct 6-DOF motion commands
    motion_phrases = {
        "sang_trai": (
            "quay sang trái", "xoay sang trái", "sang trái", "robot quay trái", "qua trái",
        ),
        "sang_phai": (
            "quay sang phải", "xoay sang phải", "sang phải", "robot quay phải", "qua phải",
        ),
        "nang_len": (
            "nâng tay lên", "nâng lên", "đưa tay lên", "robot nâng lên", "lên cao hơn",
        ),
        "ha_xuong": (
            "hạ tay xuống", "hạ xuống", "đưa tay xuống", "robot hạ xuống", "xuống thấp hơn",
        ),
        "vuon_ra": (
            "vươn ra trước", "tiến tới trước", "vươn tay ra", "đưa ra trước", "tiến tới",
        ),
        "thu_lai": (
            "thu tay lại", "lùi lại", "rút tay về", "thu về sau", "kéo tay lại",
        ),
        "mo_kep": (
            "mở kẹp ra", "mở kẹp", "nhả vật ra", "thả ra", "mở tay kẹp",
        ),
        "dong_kep": (
            "đóng kẹp lại", "đóng kẹp", "kẹp lại", "kẹp chặt lại", "đóng tay kẹp",
        ),
    }
    for intent, phrases in motion_phrases.items():
        for txt in phrases:
            items.append((intent, "none", "none", txt))

    # 3. Out-of-domain negative speech (`nhieu_nen`)
    for txt in (
        "một hai ba bốn năm sáu", "alo alo kiểm tra micro", "hôm nay trời đẹp quá",
        "cánh tay đang chạy ổn định", "xin chào mọi người", "chưa cần làm gì đâu",
        "để kiểm tra lại camera xem sao", "bình thường thôi nhé", "ok cảm ơn bạn",
    ):
        items.append(("nhieu_nen", "none", "none", txt))

    return items


async def synthesize_all(out_dir: Path, concurrency: int = 6):
    import edge_tts
    import miniaudio

    clips_dir = out_dir / "clips"
    clips_dir.mkdir(parents=True, exist_ok=True)
    manifest_path = out_dir / "manifest.jsonl"

    existing = set()
    if manifest_path.is_file():
        for line in manifest_path.read_text(encoding="utf-8").splitlines():
            if line.strip():
                existing.add(json.loads(line)["file"])

    catalog = build_utterance_catalog()
    jobs = []
    idx = 0
    for intent, shape, color, text in catalog:
        # System & negative commands get all voice x rate combinations; pick commands rotate cleanly
        combos = [(v, r) for v in VOICES for r in RATES]
        if intent == "gap_vat":
            combos = combos[idx % 2 :: 2]  # 3 diverse speaker/rate combos per phrasing
        for v_idx, (voice, rate) in enumerate(combos):
            fname = f"tts_{idx:04d}_{v_idx}_{intent}_{shape}_{color}.wav"
            if fname not in existing:
                jobs.append((fname, voice, rate, intent, shape, color, text))
        idx += 1

    print(f"Tổng mẫu TTS cần tạo mới: {len(jobs)} (đã có sẵn: {len(existing)})", flush=True)
    if not jobs:
        return

    sem = asyncio.Semaphore(concurrency)
    lock = asyncio.Lock()
    done = 0

    async def worker(job):
        nonlocal done
        fname, voice, rate, intent, shape, color, text = job
        async with sem:
            comm = edge_tts.Communicate(text=text, voice=voice, rate=rate)
            mp3_bytes = b""
            async for chunk in comm.stream():
                if chunk["type"] == "audio":
                    mp3_bytes += chunk["data"]
            decoded = miniaudio.decode(mp3_bytes, nchannels=1, sample_rate=SAMPLE_RATE)
            pcm = np.frombuffer(decoded.samples, dtype=np.int16).astype(np.float32) / 32768.0
            # Center active speech inside 2.0s window with slight random padding
            if len(pcm) < NUM_SAMPLES:
                pad_left = (NUM_SAMPLES - len(pcm)) // 2
                canvas = np.zeros(NUM_SAMPLES, dtype=np.float32)
                canvas[pad_left:pad_left + len(pcm)] = pcm
                pcm = canvas
            else:
                pcm = pad_or_trim(pcm, NUM_SAMPLES)

            save_wav_16k(clips_dir / fname, pcm)
            row = {
                "file": fname,
                "source": "tts",
                "intent": intent,
                "shape": shape,
                "color": color,
                "text": text,
            }
            async with lock:
                with manifest_path.open("a", encoding="utf-8") as f:
                    f.write(json.dumps(row, ensure_ascii=False) + "\n")
                done += 1
                if done % 50 == 0 or done == len(jobs):
                    print(f"  Đã sinh {done}/{len(jobs)} file TTS...", flush=True)

    await asyncio.gather(*(worker(j) for j in jobs))
    print(f"Hoàn tất dữ liệu TTS tại: {out_dir}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, default=Path("data/tts_vi"))
    args = parser.parse_args()
    asyncio.run(synthesize_all(args.out_dir.resolve()))


if __name__ == "__main__":
    main()
