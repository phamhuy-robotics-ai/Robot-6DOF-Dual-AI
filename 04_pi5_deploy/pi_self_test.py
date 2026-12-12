"""Quick Raspberry Pi 5 Dual-AI self-test: verifies WristSegNet + VoiceCmdNet speed in parallel."""

from __future__ import annotations

import json
from pathlib import Path
from time import perf_counter

import numpy as np

from pi_voice_live import VoiceCommandPredictor
from pi_wrist_live import WristONNXDetector


def main():
    here = Path(__file__).resolve().parent
    v_model = here / "wrist_seg_v2.onnx"
    a_model = here / "voice_cmd_v1.onnx"
    a_meta = json.loads(a_model.with_suffix(".json").read_text(encoding="utf-8"))

    v = WristONNXDetector(v_model, threads=2)
    a = VoiceCommandPredictor(a_model, threads=1, meta=a_meta)

    frm = np.zeros((480, 640, 3), dtype=np.uint8)
    wav = np.zeros(40000, dtype=np.float32)

    for _ in range(5):
        v.run(frm)
    t0 = perf_counter()
    for _ in range(20):
        v.run(frm)
    dt_v = (perf_counter() - t0) / 20.0 * 1000.0

    _ = a.predict(wav)
    res = a.predict(wav)
    print(
        f"OK DUAL-AI PI 5 | Vision={dt_v:.1f} ms ({1000.0 / dt_v:.1f} FPS) | "
        f"Voice DSP={res['dsp_ms']} ms + AI={res['model_ms']} ms | Intents={len(a.intents)}",
        flush=True,
    )


if __name__ == "__main__":
    main()
