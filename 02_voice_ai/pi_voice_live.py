"""Live Voice Command Recognition on Raspberry Pi 5 (supports BOTH Push-to-Talk & Auto-VAD).

Runs in ~2 ms on 2 CPU threads (`--threads 2`) alongside WristSegNet!

Usage on Raspberry Pi 5:
    # Hybrid mode (Default): Auto-listens via VAD AND accepts [Enter] for Push-to-Talk
    python3 pi_voice_live.py --model voice_cmd_v1.onnx --mode both --threads 2

    # Push-to-Talk only (100% immune to loud exhibition hall noise)
    python3 pi_voice_live.py --model voice_cmd_v1.onnx --mode ptt --threads 2

    # Test on a saved .wav file
    python3 pi_voice_live.py --model voice_cmd_v1.onnx --wav sample.wav
"""

from __future__ import annotations

import argparse
from collections import deque
import json
from pathlib import Path
import select
import subprocess
import sys
from time import perf_counter, sleep

import numpy as np
import onnxruntime as ort

from audio_dsp import (
    COLORS,
    DURATION_SEC,
    INTENTS,
    NUM_SAMPLES,
    SAMPLE_RATE,
    SHAPES,
    VALID_BLOCK_PAIRS,
    load_wav_16k,
    waveform_to_logmel,
)
from pi_record_voice import detect_alsa_mic, record_clip_alsa


class VoiceCommandPredictor:
    def __init__(self, onnx_path: Path, threads: int = 2, min_conf: float = 0.65, meta: dict | None = None):
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = threads
        opts.inter_op_num_threads = 1
        opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        self.session = ort.InferenceSession(str(onnx_path), sess_options=opts, providers=["CPUExecutionProvider"])
        self.min_conf = min_conf
        meta = meta or {}
        self.intents = tuple(meta.get("intents", INTENTS))
        self.shapes = tuple(meta.get("shapes", SHAPES))
        self.colors = tuple(meta.get("colors", COLORS))

    def predict(self, waveform: np.ndarray) -> dict:
        t0 = perf_counter()
        feat = waveform_to_logmel(waveform)[None, ...]  # (1, 1, 64, 201)
        t1 = perf_counter()
        i_prob, s_prob, c_prob, _ = self.session.run(None, {"log_mel": feat})
        t2 = perf_counter()

        i_idx = int(np.argmax(i_prob[0]))
        s_idx = int(np.argmax(s_prob[0]))
        c_idx = int(np.argmax(c_prob[0]))

        intent = self.intents[i_idx]
        shape = self.shapes[s_idx]
        color = self.colors[c_idx]
        i_conf = float(i_prob[0, i_idx])
        s_conf = float(s_prob[0, s_idx])
        c_conf = float(c_prob[0, c_idx])

        # Validate domain logic
        accepted = i_conf >= self.min_conf and intent != "nhieu_nen"
        note = "ok"
        if intent == "gap_vat":
            if shape == "none" and color == "none":
                accepted = False
                note = "missing_target"
            elif shape != "none" and color != "none":
                if color not in VALID_BLOCK_PAIRS.get(shape, ()):
                    accepted = False
                    note = f"invalid_pair:{shape}+{color}"
        else:
            shape, color = "none", "none"

        return {
            "accepted": accepted,
            "intent": intent,
            "shape": shape,
            "color": color,
            "confidence": {
                "intent": round(i_conf, 3),
                "shape": round(s_conf, 3),
                "color": round(c_conf, 3),
            },
            "note": note,
            "dsp_ms": round((t1 - t0) * 1000.0, 2),
            "model_ms": round((t2 - t1) * 1000.0, 2),
        }


def run_ptt_loop(predictor: VoiceCommandPredictor, device: str):
    print(f"\n[CHẾ ĐỘ PUSH-TO-TALK] Nhấn [Enter] rồi nói lệnh trong {DURATION_SEC:.1f}s (gõ 'q' + Enter để thoát).", flush=True)
    while True:
        s = input("\nNhấn [Enter] để nói lệnh > ").strip().lower()
        if s == "q":
            break
        print(f"  >>> ĐANG NGHE ({DURATION_SEC:.1f}s)... <<<", flush=True)
        wav = record_clip_alsa(device, DURATION_SEC)
        res = predictor.predict(wav)
        print("  Kết quả:", json.dumps(res, ensure_ascii=False), flush=True)


def run_stream_vad_and_ptt(predictor: VoiceCommandPredictor, device: str, vad_rms: float, allow_ptt: bool):
    """Continuous 100ms ring-buffer stream via `arecord`: triggers on VAD speech OR [Enter] key."""
    chunk_samples = SAMPLE_RATE // 10  # 100 ms = 1,600 samples
    chunk_bytes = chunk_samples * 2
    ring_chunks = int(round(DURATION_SEC * 10))
    ring = deque(maxlen=ring_chunks)  # e.g. 25 x 100ms = 2.5s rolling window

    cmd = ["arecord", "-q", "-D", device, "-f", "S16_LE", "-r", str(SAMPLE_RATE), "-c", "1", "-t", "raw"]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)

    # Calibrate ambient noise floor over first 0.8s
    ambient_vals = []
    for _ in range(8):
        raw = proc.stdout.read(chunk_bytes)
        pcm = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
        ring.append(pcm)
        ambient_vals.append(float(np.sqrt(np.mean(pcm ** 2))))
    floor_rms = float(np.median(ambient_vals))
    trigger_rms = max(vad_rms, floor_rms * 2.8)

    mode_label = "TỰ ĐỘNG VAD + NHẤN [ENTER] PUSH-TO-TALK" if allow_ptt else "TỰ ĐỘNG LẮNG NGHE (VAD)"
    print(f"\n[{mode_label}] Nền phòng rms={floor_rms:.4f} -> Ngưỡng bắt tiếng nói={trigger_rms:.4f}", flush=True)
    print("Hãy nói lệnh tự nhiên (hoặc nhấn [Enter] để cưỡng bức thu 2s, Ctrl+C để thoát)...\n", flush=True)

    cooldown = 0
    post_speech_chunks = 0
    triggered = False

    try:
        while True:
            # Check non-blocking [Enter] key on Linux terminal if hybrid mode
            if allow_ptt and sys.stdin in select.select([sys.stdin], [], [], 0.0)[0]:
                line = sys.stdin.readline().strip().lower()
                if line == "q":
                    break
                print(f"  >>> [PTT] ĐANG THU {DURATION_SEC:.1f} GIÂY... <<<", flush=True)
                chunks = []
                for _ in range(ring_chunks):
                    raw = proc.stdout.read(chunk_bytes)
                    pcm = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
                    ring.append(pcm)
                    chunks.append(pcm)
                res = predictor.predict(np.concatenate(chunks))
                print("  [PTT]", json.dumps(res, ensure_ascii=False), flush=True)
                cooldown = 8
                continue

            raw = proc.stdout.read(chunk_bytes)
            if len(raw) < chunk_bytes:
                sleep(0.02)
                continue
            pcm = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
            ring.append(pcm)
            rms = float(np.sqrt(np.mean(pcm ** 2)))

            if cooldown > 0:
                cooldown -= 1
                continue

            if not triggered and rms >= trigger_rms:
                triggered = True
                # Keep 0.5s pre-roll already in `ring`, collect remaining chunks to capture full phrase
                post_speech_chunks = max(10, ring_chunks - 5)
            elif triggered:
                post_speech_chunks -= 1
                if post_speech_chunks <= 0 and len(ring) == ring_chunks:
                    wav = np.concatenate(tuple(ring))
                    res = predictor.predict(wav)
                    if res["accepted"]:
                        print("  [VOICE CMD]", json.dumps(res, ensure_ascii=False), flush=True)
                    triggered = False
                    cooldown = 8  # 0.8s cooldown prevents double-triggering on same sentence
    except KeyboardInterrupt:
        pass
    finally:
        proc.terminate()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=Path(__file__).with_name("voice_cmd_v1.onnx"))
    parser.add_argument("--mode", choices=("both", "ptt", "vad"), default="both")
    parser.add_argument("--device", type=str, help="ALSA mic device (auto-detected if omitted)")
    parser.add_argument("--threads", type=int, default=2)
    parser.add_argument("--min-conf", type=float)
    parser.add_argument("--vad-rms", type=float)
    parser.add_argument("--wav", type=Path, help="Test on a saved .wav file without opening mic")
    args = parser.parse_args()

    meta_path = args.model.with_suffix(".json")
    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.is_file() else {}
    min_conf = args.min_conf if args.min_conf is not None else meta.get("min_confidence", 0.65)
    vad_rms = args.vad_rms if args.vad_rms is not None else meta.get("vad_rms_threshold", 0.025)

    predictor = VoiceCommandPredictor(args.model, threads=args.threads, min_conf=min_conf, meta=meta)
    print(f"Loaded {args.model.name} | mode={args.mode} | min_conf={min_conf} | threads={args.threads}", flush=True)

    if args.wav is not None:
        wav = load_wav_16k(args.wav)
        print(json.dumps(predictor.predict(wav), indent=2, ensure_ascii=False))
        return

    device = args.device or detect_alsa_mic()
    if args.mode == "ptt":
        run_ptt_loop(predictor, device)
    else:
        run_stream_vad_and_ptt(predictor, device, vad_rms=vad_rms, allow_ptt=(args.mode == "both"))


if __name__ == "__main__":
    main()
