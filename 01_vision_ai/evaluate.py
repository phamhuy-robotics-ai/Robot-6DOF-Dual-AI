"""Select optimal threshold on valid and evaluate exported ONNX model on test."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np
import onnxruntime as ort
from pycocotools import mask as coco_mask

from postprocess import CLASSES, decode_predictions, preprocess_bgr


THRESHOLDS = (0.20, 0.25, 0.30, 0.35, 0.40, 0.45, 0.50, 0.55, 0.60, 0.70)


def eval_onnx_split(session: ort.InferenceSession, split_dir: Path, thresholds: tuple[float, ...], input_w: int, input_h: int):
    input_name = session.get_inputs()[0].name
    raw = json.loads((split_dir / "_annotations.coco.json").read_text(encoding="utf-8-sig"))
    cat_names = {c["id"]: c["name"] for c in raw["categories"]}
    anns_by_img: dict[int, list] = {}
    for ann in raw["annotations"]:
        if not ann.get("iscrowd", 0) and cat_names.get(ann["category_id"]) in CLASSES:
            anns_by_img.setdefault(ann["image_id"], []).append(ann)

    counts = {t: {c: [0, 0, 0] for c in CLASSES} for t in thresholds}
    empty_fp = dict.fromkeys(thresholds, 0)
    empty_imgs = 0
    times_ms = []
    min_thr = min(thresholds)

    for idx, item in enumerate(raw["images"]):
        img = cv2.imread(str(split_dir / item["file_name"]))
        if img is None:
            continue
        h, w = img.shape[:2]

        t0 = perf_counter()
        tensor_np, scale, valid_size = preprocess_bgr(img, input_w, input_h)
        scores, boxes, coeffs, protos = session.run(None, {input_name: tensor_np})
        preds_all = decode_predictions(
            scores, boxes, coeffs, protos, (h, w), scale, valid_size,
            threshold=min_thr, input_w=input_w, input_h=input_h,
        )
        dt = (perf_counter() - t0) * 1000.0
        if idx > 0:
            times_ms.append(dt)

        img_anns = anns_by_img.get(item["id"], [])
        if not img_anns:
            empty_imgs += 1
            for t in thresholds:
                empty_fp[t] += sum(s >= t for _, s, _, _ in preds_all)

        for cname in CLASSES:
            gt_rles = [
                coco_mask.merge(coco_mask.frPyObjects(a["segmentation"], h, w))
                for a in img_anns if cat_names[a["category_id"]] == cname
            ]
            pred_cls = [
                (s, coco_mask.encode(np.asfortranarray(m, dtype=np.uint8)))
                for c, s, _, m in preds_all if c == cname
            ]
            if not pred_cls:
                for t in thresholds:
                    counts[t][cname][2] += len(gt_rles)
                continue
            ious = coco_mask.iou([r for _, r in pred_cls], gt_rles, [0] * len(gt_rles)) if gt_rles else np.zeros((len(pred_cls), 0))
            used = set()
            matches = []
            for (s, _), row in zip(pred_cls, ious):
                avail = [i for i, v in enumerate(row) if v >= 0.50 and i not in used]
                if avail:
                    used.add(max(avail, key=lambda i: row[i]))
                matches.append((s, bool(avail)))
            for t in thresholds:
                acc = [m for s, m in matches if s >= t]
                tp = sum(acc)
                counts[t][cname][0] += tp
                counts[t][cname][1] += len(acc) - tp
                counts[t][cname][2] += len(gt_rles) - tp

    summary = {}
    for t in thresholds:
        by_cls = {}
        for c, (tp, fp, fn) in counts[t].items():
            by_cls[c] = {
                "tp": tp, "fp": fp, "fn": fn,
                "precision": round(tp / max(1, tp + fp), 4),
                "recall": round(tp / max(1, tp + fn), 4),
                "f1": round(2 * tp / max(1, 2 * tp + fp + fn), 4),
            }
        summary[str(t)] = {
            "macro_f1": round(sum(v["f1"] for v in by_cls.values()) / len(by_cls), 4),
            "empty_fp": empty_fp[t],
            "by_class": by_cls,
        }

    return {
        "images": len(raw["images"]),
        "empty_images": empty_imgs,
        "cpu_p50_ms": round(float(np.percentile(times_ms, 50)), 2) if times_ms else None,
        "cpu_p95_ms": round(float(np.percentile(times_ms, 95)), 2) if times_ms else None,
        "scores": summary,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--onnx", type=Path, required=True)
    parser.add_argument("--data", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--threads", type=int, default=4)
    args = parser.parse_args()

    opts = ort.SessionOptions()
    opts.intra_op_num_threads = args.threads
    opts.inter_op_num_threads = 1
    opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    session = ort.InferenceSession(str(args.onnx), sess_options=opts, providers=["CPUExecutionProvider"])
    _, _, input_h, input_w = session.get_inputs()[0].shape

    val_res = eval_onnx_split(session, args.data / "valid", THRESHOLDS, int(input_w), int(input_h))
    best_thr = max(
        THRESHOLDS,
        key=lambda t: (val_res["scores"][str(t)]["macro_f1"], -val_res["scores"][str(t)]["empty_fp"], t),
    )
    test_res = eval_onnx_split(session, args.data / "test", (best_thr,), int(input_w), int(input_h))

    report = {
        "onnx": args.onnx.name,
        "input_size": [int(input_w), int(input_h)],
        "threshold": best_thr,
        "mask_iou": 0.50,
        "validation": val_res,
        "test": test_res,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    args.onnx.with_suffix(".json").write_text(
        json.dumps({"threshold": best_thr, "input_size": [int(input_w), int(input_h)], "max_objects": 12}, indent=2),
        encoding="utf-8",
    )
    print(json.dumps({
        "threshold": best_thr,
        "valid": val_res["scores"][str(best_thr)],
        "test": test_res["scores"][str(best_thr)],
        "test_cpu_p95_ms": test_res["cpu_p95_ms"],
    }, indent=2))


if __name__ == "__main__":
    main()
