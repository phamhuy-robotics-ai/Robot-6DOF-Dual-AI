"""Test VoiceCmdNet ONNX live directly on Windows laptop using the USB mic (AB17X).

Supports:
  - Press [Enter] to record 2.5s and see predicted Intent + Shape + Color + Confidence + Latency.
  - Type 'q' + Enter to quit.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np
import onnxruntime as ort

from audio_dsp import (
    COLORS,
    DURATION_SEC,
    INTENTS,
    SAMPLE_RATE,
    SHAPES,
    VALID_BLOCK_PAIRS,
    waveform_to_logmel,
)
from voice_recorder_app import list_microphones, record_audio


INTENT_VI = {
    "nhieu_nen": "NHIỄU / BỎ QUA",
    "gap_vat": "GẮP VẬT",
    "phan_loai": "PHÂN LOẠI TẤT CẢ",
    "dung_lai": "DỪNG LẠI KHẨN CẤP",
    "ve_goc": "VỀ VỊ TRÍ GỐC",
    "sang_trai": "QUAY SANG TRÁI",
    "sang_phai": "QUAY SANG PHẢI",
    "nang_len": "NÂNG TAY LÊN",
    "ha_xuong": "HẠ TAY XUỐNG",
    "vuon_ra": "VƯƠN RA TRƯỚC",
    "thu_lai": "THU TAY LẠI",
    "mo_kep": "MỞ KẸP RA",
    "dong_kep": "ĐÓNG KẸP LẠI",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=Path(__file__).resolve().parent / "runs" / "v1" / "voice_cmd_v1.onnx")
    parser.add_argument("--min-conf", type=float, default=0.65)
    parser.add_argument("--threads", type=int, default=2)
    args = parser.parse_args()

    if not args.model.is_file():
        print(f"[LỖI] Chưa thấy file model: {args.model}")
        print("Hãy chờ bước train & xuất ONNX hoàn tất trước!")
        return

    meta_path = args.model.with_suffix(".json")
    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.is_file() else {}
    intents = tuple(meta.get("intents", INTENTS))
    shapes = tuple(meta.get("shapes", SHAPES))
    colors = tuple(meta.get("colors", COLORS))

    opts = ort.SessionOptions()
    opts.intra_op_num_threads = args.threads
    opts.inter_op_num_threads = 1
    opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    sess = ort.InferenceSession(str(args.model), sess_options=opts, providers=["CPUExecutionProvider"])

    mics = list_microphones()
    print("=" * 64)
    print(f"  TEST LIVE VOICECMDNET ONNX ({args.model.name})")
    print("=" * 64)
    for i, (dev_id, lbl) in enumerate(mics):
        print(f"  [{i}] {lbl}")
    sel = input(f"\nChọn số micro (nhấn Enter chọn mặc định [0] = {mics[0][1]}): ").strip()
    mic_idx = int(sel) if sel.isdigit() and 0 <= int(sel) < len(mics) else 0
    dev_id, dev_lbl = mics[mic_idx]
    print(f"\nĐang dùng micro: {dev_lbl}")
    print(f"Nhấn [Enter] rồi nói lệnh trong {DURATION_SEC:.1f} giây (gõ 'q' + Enter để thoát).\n")

    while True:
        cmd = input("Nhấn [Enter] để nói lệnh > ").strip().lower()
        if cmd == "q":
            break
        print(f"  >>> ĐANG NGHE ({DURATION_SEC:.1f}s)... HÃY NÓI! <<<", flush=True)
        wav = record_audio(dev_id, DURATION_SEC)
        peak = float(np.max(np.abs(wav)))
        rms = float(np.sqrt(np.mean(wav ** 2)))

        t0 = perf_counter()
        feat = waveform_to_logmel(wav)[None, ...]
        t1 = perf_counter()
        i_prob, s_prob, c_prob, _ = sess.run(None, {"log_mel": feat})
        t2 = perf_counter()

        i_idx = int(np.argmax(i_prob[0]))
        s_idx = int(np.argmax(s_prob[0]))
        c_idx = int(np.argmax(c_prob[0]))
        intent, shape, color = intents[i_idx], shapes[s_idx], colors[c_idx]
        ic, sc, cc = float(i_prob[0, i_idx]), float(s_prob[0, s_idx]), float(c_prob[0, c_idx])

        accepted = ic >= args.min_conf and intent != "nhieu_nen"
        note = "CHẤP NHẬN ✔"
        if intent == "nhieu_nen":
            note = "BỎ QUA (Nhiễu nền / Ngoài lề)"
        elif ic < args.min_conf:
            note = f"BỎ QUA (Độ tự tin thấp {ic:.2f} < {args.min_conf})"
        elif intent == "gap_vat":
            if shape == "none" and color == "none":
                accepted = False
                note = "BỎ QUA (Thiếu tên hình/màu)"
            elif shape != "none" and color != "none" and color not in VALID_BLOCK_PAIRS.get(shape, ()):
                accepted = False
                note = f"BỎ QUA (Cặp không tồn tại: {shape} + {color})"

        target = f" → Hình: {shape} | Màu: {color}" if intent == "gap_vat" else ""
        print(
            f"  [KẾT QUẢ] {INTENT_VI.get(intent, intent)} ({intent}){target}\n"
            f"            Trạng thái : {note}\n"
            f"            Độ tự tin  : intent={ic:.3f} | shape={sc:.3f} | color={cc:.3f}\n"
            f"            Âm lượng   : peak={peak:.2f} rms={rms:.3f} | Tốc độ: DSP={(t1-t0)*1000:.2f}ms + AI={(t2-t1)*1000:.2f}ms\n",
            flush=True,
        )


if __name__ == "__main__":
    main()
