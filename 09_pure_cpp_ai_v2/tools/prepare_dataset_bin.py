"""Pack real Vision (COCO) and Voice (WAV + manifest.jsonl) datasets into pure binary files
for 100% from-scratch C++17 training (`train_wrist_cpp` and `train_voice_cpp`)!

ZERO PyTorch (`import torch` is NEVER used!). Only Python stdlib + NumPy + OpenCV (`cv2`).

Usage:
    # 1) Pack Voice dataset -> voice_dataset.vds
    python3 tools/prepare_dataset_bin.py voice \
        --data-dir ../02_voice_ai/dataset \
        --out build/voice_dataset.vds

    # 2) Pack Vision COCO dataset -> wrist_dataset.wds
    python3 tools/prepare_dataset_bin.py vision \
        --data-dir ../01_vision_ai/dataset/train \
        --out build/wrist_dataset.wds \
        --max-samples 300
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import struct
import sys

import cv2
import numpy as np

# Reuse our pure-NumPy audio DSP from 04_pi5_deploy (zero torch, zero torchaudio!)
DEPLOY_DIR = Path(__file__).resolve().parent.parent.parent / "04_pi5_deploy"
if DEPLOY_DIR.is_dir():
    sys.path.insert(0, str(DEPLOY_DIR))
from audio_dsp import COLORS, INTENTS, SHAPES, load_wav_16k, waveform_to_logmel  # noqa: E402


CLASSES = ("chu_nhat", "tam_giac", "tru_tron", "vuong")
INPUT_W, INPUT_H = 320, 240
PROTO_W, PROTO_H = 80, 60


def pack_voice_dataset(data_dir: Path, out_path: Path, max_samples: int = 0):
    manifests = []
    if (data_dir / "manifest.jsonl").is_file():
        manifests.append(data_dir / "manifest.jsonl")
    else:
        manifests.extend(sorted(data_dir.rglob("manifest.jsonl")))
    if not manifests:
        raise FileNotFoundError(f"No manifest.jsonl found under {data_dir}")

    rows = []
    for mf in manifests:
        for line in mf.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if not line:
                continue
            rec = json.loads(line)
            wav_name = rec["file"]
            wav_path = mf.parent / wav_name
            if not wav_path.is_file():
                wav_path = mf.parent / "clips" / wav_name
            if not wav_path.is_file():
                wav_path = mf.parent / "wavs" / wav_name
            if not wav_path.is_file():
                continue
            if rec.get("intent") not in INTENTS:
                continue
            rows.append((wav_path, rec))

    if max_samples > 0:
        rows = rows[:max_samples]
    if not rows:
        raise RuntimeError("No valid WAV records found!")

    out_path.parent.mkdir(parents=True, exist_ok=True)
    specs = []
    labels = []
    T_ref = None
    for wav_path, rec in rows:
        wav = load_wav_16k(wav_path)
        lm = waveform_to_logmel(wav)[0].astype(np.float32)  # (64, T)
        if T_ref is None:
            T_ref = lm.shape[1]
        if lm.shape[1] != T_ref:
            fixed = np.zeros((64, T_ref), dtype=np.float32)
            w_min = min(T_ref, lm.shape[1])
            fixed[:, :w_min] = lm[:, :w_min]
            lm = fixed
        specs.append(lm)
        labels.append((
            INTENTS.index(rec["intent"]),
            SHAPES.index(rec.get("shape", "none")),
            COLORS.index(rec.get("color", "none")),
        ))

    with out_path.open("wb") as f:
        f.write(struct.pack("<II", len(specs), T_ref))
        for (yi, ys, yc), lm in zip(labels, specs):
            f.write(struct.pack("<iii", yi, ys, yc))
            f.write(np.ascontiguousarray(lm, dtype=np.float32).tobytes())

    print(f"[PACK VOICE] Wrote {len(specs)} spectrograms (64x{T_ref}) -> {out_path} ({out_path.stat().st_size / 1e6:.2f} MB)")


def pack_vision_dataset(split_dir: Path, out_path: Path, max_samples: int = 0):
    ann_path = split_dir / "_annotations.coco.json"
    if not ann_path.is_file():
        raise FileNotFoundError(f"Missing {ann_path}")
    raw = json.loads(ann_path.read_text(encoding="utf-8-sig"))
    cat_to_idx = {cat["id"]: CLASSES.index(cat["name"]) for cat in raw["categories"] if cat["name"] in CLASSES}

    anns_by_img: dict[int, list] = {}
    for ann in raw["annotations"]:
        if ann.get("iscrowd", 0):
            continue
        ci = cat_to_idx.get(ann["category_id"])
        polys = ann.get("segmentation")
        if ci is None or not isinstance(polys, list) or not polys:
            continue
        anns_by_img.setdefault(ann["image_id"], []).append((ci, polys))

    images = raw["images"]
    if max_samples > 0:
        images = images[:max_samples]

    out_path.parent.mkdir(parents=True, exist_ok=True)
    valid_items = []
    for info in images:
        p = split_dir / info["file_name"]
        if p.is_file():
            valid_items.append((p, anns_by_img.get(info["id"], [])))

    with out_path.open("wb") as f:
        f.write(struct.pack("<I", len(valid_items)))
        for img_path, anns in valid_items:
            bgr = cv2.imread(str(img_path))
            h, w = bgr.shape[:2]
            scale = min(INPUT_W / w, INPUT_H / h)
            nw, nh = max(1, int(round(w * scale))), max(1, int(round(h * scale)))
            resized = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
            canvas = np.full((INPUT_H, INPUT_W, 3), 114, dtype=np.uint8)
            canvas[:nh, :nw] = resized
            rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
            nchw = np.ascontiguousarray(np.transpose(rgb, (2, 0, 1)), dtype=np.float32)
            f.write(nchw.tobytes())

            sx, sy = nw / w, nh / h
            packed_objs = []
            for ci, polys in anns:
                m_full = np.zeros((INPUT_H, INPUT_W), dtype=np.uint8)
                for ring in polys:
                    pts = np.asarray(ring, dtype=np.float32).reshape(-1, 2)
                    pts[:, 0] *= sx
                    pts[:, 1] *= sy
                    if len(pts) >= 3:
                        cv2.fillPoly(m_full, [np.round(pts).astype(np.int32)], 1)
                ys, xs = np.where(m_full > 0)
                if xs.size < 16:
                    continue
                x1, y1, x2, y2 = float(xs.min()), float(ys.min()), float(xs.max()), float(ys.max())
                m_small = cv2.resize(m_full.astype(np.float32), (PROTO_W, PROTO_H), interpolation=cv2.INTER_AREA)
                m_small = (m_small >= 0.5).astype(np.float32)
                packed_objs.append((ci, x1, y1, x2, y2, m_small))

            f.write(struct.pack("<I", len(packed_objs)))
            for ci, x1, y1, x2, y2, ms in packed_objs:
                f.write(struct.pack("<iffff", ci, x1, y1, x2, y2))
                f.write(np.ascontiguousarray(ms, dtype=np.float32).tobytes())

    print(f"[PACK VISION] Wrote {len(valid_items)} samples -> {out_path} ({out_path.stat().st_size / 1e6:.2f} MB)")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="task", required=True)
    p_v = sub.add_parser("voice")
    p_v.add_argument("--data-dir", type=Path, required=True)
    p_v.add_argument("--out", type=Path, required=True)
    p_v.add_argument("--max-samples", type=int, default=0)

    p_i = sub.add_parser("vision")
    p_i.add_argument("--data-dir", type=Path, required=True)
    p_i.add_argument("--out", type=Path, required=True)
    p_i.add_argument("--max-samples", type=int, default=0)

    args = ap.parse_args()
    if args.task == "voice":
        pack_voice_dataset(args.data_dir, args.out, args.max_samples)
    else:
        pack_vision_dataset(args.data_dir, args.out, args.max_samples)


if __name__ == "__main__":
    main()
