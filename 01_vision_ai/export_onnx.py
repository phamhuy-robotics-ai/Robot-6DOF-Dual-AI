"""Export trained WristSegNet checkpoint (EMA weights) to ONNX for Raspberry Pi 5."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import onnxruntime as ort
import torch

from model import INPUT_H, INPUT_W, WristSegNet, WristSegONNXWrapper


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--opset", type=int, default=13)
    args = parser.parse_args()

    ckpt = torch.load(str(args.checkpoint), map_location="cpu")
    model = WristSegNet().eval()
    weights = ckpt.get("ema", ckpt["model"])
    model.load_state_dict(weights, strict=True)

    wrapper = WristSegONNXWrapper(model).eval()
    dummy = torch.zeros(1, 3, INPUT_H, INPUT_W, dtype=torch.float32)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    torch.onnx.export(
        wrapper,
        dummy,
        str(args.output),
        opset_version=args.opset,
        input_names=["images"],
        output_names=["scores", "boxes", "coeffs", "protos"],
        do_constant_folding=True,
    )

    # Verify ONNX output matches PyTorch output numerically
    with torch.no_grad():
        pt_outs = [t.numpy() for t in wrapper(dummy)]
    sess = ort.InferenceSession(str(args.output), providers=["CPUExecutionProvider"])
    ort_outs = sess.run(None, {"images": dummy.numpy()})
    max_diff = max(float(np.max(np.abs(a - b))) for a, b in zip(pt_outs, ort_outs))
    size_mb = args.output.stat().st_size / (1024 * 1024)
    print(f"Exported {args.output} ({size_mb:.2f} MB) | max diff vs PyTorch: {max_diff:.2e}")


if __name__ == "__main__":
    main()
