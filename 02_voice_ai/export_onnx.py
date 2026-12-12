"""Export trained VoiceCmdNet checkpoint (EMA weights) to ONNX for Raspberry Pi 5."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import onnxruntime as ort
import torch

from audio_dsp import COLORS, INTENTS, N_MELS, NUM_FRAMES, SHAPES
from model import VoiceCmdNet, VoiceCmdONNXWrapper


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, default=Path("runs/v1/best.pt"))
    parser.add_argument("--output", type=Path, default=Path("runs/v1/voice_cmd_v1.onnx"))
    parser.add_argument("--opset", type=int, default=13)
    args = parser.parse_args()

    ckpt = torch.load(str(args.checkpoint), map_location="cpu")
    model = VoiceCmdNet().eval()
    model.load_state_dict(ckpt["ema"] if "ema" in ckpt else ckpt["model"], strict=True)
    wrapper = VoiceCmdONNXWrapper(model).eval()

    dummy = torch.zeros(1, 1, N_MELS, NUM_FRAMES, dtype=torch.float32)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    torch.onnx.export(
        wrapper,
        dummy,
        str(args.output),
        opset_version=args.opset,
        input_names=["log_mel"],
        output_names=["intent_probs", "shape_probs", "color_probs", "attn_weights"],
        do_constant_folding=True,
    )

    with torch.no_grad():
        pt_outs = [t.numpy() for t in wrapper(dummy)]
    sess = ort.InferenceSession(str(args.output), providers=["CPUExecutionProvider"])
    ort_outs = sess.run(None, {"log_mel": dummy.numpy()})
    max_diff = max(float(np.max(np.abs(a - b))) for a, b in zip(pt_outs, ort_outs))

    meta = {
        "intents": INTENTS,
        "shapes": SHAPES,
        "colors": COLORS,
        "duration_sec": 2.5,
        "num_frames": NUM_FRAMES,
        "min_confidence": 0.65,
        "vad_rms_threshold": 0.025,
    }
    args.output.with_suffix(".json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    size_mb = args.output.stat().st_size / (1024 * 1024)
    print(f"Exported {args.output} ({size_mb:.2f} MB) | max diff vs PyTorch: {max_diff:.2e}", flush=True)


if __name__ == "__main__":
    main()
