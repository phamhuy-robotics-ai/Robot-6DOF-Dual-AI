"""Train WristSegNet from scratch on COCO segmentation dataset (RTX 4060 / CUDA)."""

from __future__ import annotations

import argparse
import copy
import json
import math
import random
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np
import torch
from pycocotools import mask as coco_mask
from torch.utils.data import DataLoader

from dataset import CocoBlocksDataset, collate_fn
from model import CLASSES, INPUT_H, INPUT_W, WristSegLoss, WristSegNet, decode_boxes, flatten_outputs, make_grid_points
from postprocess import decode_predictions, preprocess_bgr


class ModelEMA:
    """Exponential Moving Average of weights for smoother, higher-confidence inference."""

    def __init__(self, model: torch.nn.Module, decay: float = 0.995):
        self.ema = copy.deepcopy(model).eval()
        self.decay = decay
        self.updates = 0
        for p in self.ema.parameters():
            p.requires_grad_(False)

    @torch.no_grad()
    def update(self, model: torch.nn.Module):
        self.updates += 1
        d = self.decay * (1.0 - math.exp(-self.updates / 200.0))
        msd = model.state_dict()
        for k, v in self.ema.state_dict().items():
            if v.dtype.is_floating_point:
                v.mul_(d).add_(msd[k].detach(), alpha=1.0 - d)
            else:
                v.copy_(msd[k])


def set_seed(seed: int):
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    torch.cuda.manual_seed_all(seed)


@torch.inference_mode()
def evaluate_split(model: WristSegNet, data_root: Path, split: str, device: torch.device, threshold: float = 0.35):
    """Evaluate macro F1 (mask IoU >= 0.50) and false positives on empty images."""
    model.eval()
    split_dir = Path(data_root) / split
    raw = json.loads((split_dir / "_annotations.coco.json").read_text(encoding="utf-8-sig"))
    cat_names = {c["id"]: c["name"] for c in raw["categories"]}
    anns_by_img: dict[int, list] = {}
    for ann in raw["annotations"]:
        if not ann.get("iscrowd", 0) and cat_names.get(ann["category_id"]) in CLASSES:
            anns_by_img.setdefault(ann["image_id"], []).append(ann)

    points, strides = make_grid_points(INPUT_H, INPUT_W, device=device)
    counts = {c: [0, 0, 0] for c in CLASSES}  # tp, fp, fn
    empty_fp = 0
    empty_imgs = 0

    for item in raw["images"]:
        img = cv2.imread(str(split_dir / item["file_name"]))
        if img is None:
            continue
        h, w = img.shape[:2]
        tensor_np, scale, valid_size = preprocess_bgr(img, INPUT_W, INPUT_H)
        x = torch.from_numpy(tensor_np).to(device)
        head_outs, protos = model(x)
        cls_logits, reg_raw, coeffs = flatten_outputs(head_outs)
        scores = torch.sigmoid(cls_logits).cpu().numpy()
        boxes = decode_boxes(reg_raw, points, strides).cpu().numpy()
        preds = decode_predictions(
            scores, boxes, coeffs.cpu().numpy(), protos.cpu().numpy(),
            (h, w), scale, valid_size, threshold=threshold,
        )

        img_anns = anns_by_img.get(item["id"], [])
        if not img_anns:
            empty_imgs += 1
            empty_fp += len(preds)

        for cname in CLASSES:
            gt_rles = [
                coco_mask.merge(coco_mask.frPyObjects(a["segmentation"], h, w))
                for a in img_anns if cat_names[a["category_id"]] == cname
            ]
            pred_rles = [
                coco_mask.encode(np.asfortranarray(m, dtype=np.uint8))
                for c, _, _, m in preds if c == cname
            ]
            if not pred_rles:
                counts[cname][2] += len(gt_rles)
                continue
            if not gt_rles:
                counts[cname][1] += len(pred_rles)
                continue
            ious = coco_mask.iou(pred_rles, gt_rles, [0] * len(gt_rles))
            used = set()
            tp = 0
            for row in ious:
                avail = [i for i, v in enumerate(row) if v >= 0.50 and i not in used]
                if avail:
                    used.add(max(avail, key=lambda i: row[i]))
                    tp += 1
            counts[cname][0] += tp
            counts[cname][1] += len(pred_rles) - tp
            counts[cname][2] += len(gt_rles) - tp

    by_class = {}
    for cname, (tp, fp, fn) in counts.items():
        p = tp / max(1, tp + fp)
        r = tp / max(1, tp + fn)
        f1 = 2 * tp / max(1, 2 * tp + fp + fn)
        by_class[cname] = {"tp": tp, "fp": fp, "fn": fn, "precision": round(p, 4), "recall": round(r, 4), "f1": round(f1, 4)}
    macro_f1 = sum(v["f1"] for v in by_class.values()) / len(by_class)
    return {
        "threshold": threshold,
        "macro_f1": round(macro_f1, 4),
        "empty_images": empty_imgs,
        "empty_fp": empty_fp,
        "by_class": by_class,
    }


def make_scheduler(optimizer, total_steps: int):
    warmup = min(300, max(10, total_steps // 15))

    def lr_lambda(step: int) -> float:
        if step < warmup:
            return 0.1 + 0.9 * (step / warmup)
        prog = min(1.0, (step - warmup) / max(1, total_steps - warmup))
        return 0.02 + 0.98 * 0.5 * (1.0 + math.cos(math.pi * prog))

    return torch.optim.lr_scheduler.LambdaLR(optimizer, lr_lambda)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, required=True, help="Path to COCO dataset root")
    parser.add_argument("--work-dir", type=Path, default=Path("runs/wrist_seg_v2"))
    parser.add_argument("--epochs", type=int, default=150)
    parser.add_argument("--batch-size", type=int, default=16)
    parser.add_argument("--lr", type=float, default=2e-3)
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--val-every", type=int, default=5)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--resume", action="store_true")
    parser.add_argument("--smoke", action="store_true", help="Run 1 quick epoch on 64 images to verify pipeline")
    args = parser.parse_args()

    set_seed(args.seed)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"Device: {device} ({torch.cuda.get_device_name(0) if device.type == 'cuda' else 'CPU'})", flush=True)

    args.work_dir.mkdir(parents=True, exist_ok=True)
    train_ds = CocoBlocksDataset(args.data, "train", augment=True)
    if args.smoke:
        train_ds.samples = train_ds.samples[:64]
        args.epochs = 1
        args.val_every = 1
        args.workers = 0

    train_loader = DataLoader(
        train_ds,
        batch_size=args.batch_size,
        shuffle=True,
        num_workers=args.workers,
        pin_memory=(device.type == "cuda"),
        persistent_workers=(args.workers > 0),
        collate_fn=collate_fn,
    )

    model = WristSegNet().to(device)
    params = sum(p.numel() for p in model.parameters())
    print(f"WristSegNet | params: {params:,} | input: {INPUT_W}x{INPUT_H} | train imgs: {len(train_ds)}", flush=True)

    criterion = WristSegLoss().to(device)
    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=1e-2)
    scheduler = make_scheduler(optimizer, len(train_loader) * args.epochs)
    scaler = torch.cuda.amp.GradScaler(enabled=(device.type == "cuda"))
    ema = ModelEMA(model)

    start_epoch = 1
    best_f1 = -1.0
    last_ckpt = args.work_dir / "last.pt"
    best_ckpt = args.work_dir / "best.pt"
    history_path = args.work_dir / "metrics.jsonl"

    if args.resume:
        if not last_ckpt.is_file():
            raise FileNotFoundError(f"Cannot resume, missing {last_ckpt}")
        ckpt = torch.load(str(last_ckpt), map_location="cpu")
        model.load_state_dict(ckpt["model"])
        ema.ema.load_state_dict(ckpt["ema"])
        ema.updates = ckpt["ema_updates"]
        optimizer.load_state_dict(ckpt["optimizer"])
        scheduler.load_state_dict(ckpt["scheduler"])
        scaler.load_state_dict(ckpt["scaler"])
        start_epoch = ckpt["epoch"] + 1
        best_f1 = ckpt["best_f1"]
        print(f"Resumed from epoch {start_epoch - 1} (best_f1={best_f1:.4f})", flush=True)

    for epoch in range(start_epoch, args.epochs + 1):
        t0 = perf_counter()
        model.train()
        totals = {"loss": 0.0, "loss_cls": 0.0, "loss_box": 0.0, "loss_mask": 0.0}

        for step, (images, targets) in enumerate(train_loader, 1):
            images = images.to(device, non_blocking=True)
            optimizer.zero_grad(set_to_none=True)
            with torch.cuda.amp.autocast(enabled=(device.type == "cuda")):
                head_outs, protos = model(images)
                loss, parts = criterion(head_outs, protos, targets)

            scaler.scale(loss).backward()
            scaler.unscale_(optimizer)
            torch.nn.utils.clip_grad_norm_(model.parameters(), 10.0)
            before = scaler.get_scale()
            scaler.step(optimizer)
            scaler.update()
            if scaler.get_scale() >= before:
                scheduler.step()
            ema.update(model)

            for k, v in parts.items():
                totals[k] += float(v.item())

        avg = {k: round(v / len(train_loader), 4) for k, v in totals.items()}
        dt = round(perf_counter() - t0, 1)
        row = {"epoch": epoch, "sec": dt, "lr": round(optimizer.param_groups[0]["lr"], 6), "train": avg}

        improved = False
        if epoch % args.val_every == 0 or epoch == args.epochs:
            val_metrics = evaluate_split(ema.ema, args.data, "valid", device, threshold=0.35)
            row["valid"] = val_metrics
            score = val_metrics["macro_f1"]
            if score > best_f1:
                best_f1 = score
                improved = True

        state = {
            "epoch": epoch,
            "best_f1": best_f1,
            "classes": CLASSES,
            "input_size": [INPUT_W, INPUT_H],
            "model": model.state_dict(),
            "ema": ema.ema.state_dict(),
            "ema_updates": ema.updates,
            "optimizer": optimizer.state_dict(),
            "scheduler": scheduler.state_dict(),
            "scaler": scaler.state_dict(),
        }
        torch.save(state, str(last_ckpt))
        if improved:
            torch.save(state, str(best_ckpt))

        with history_path.open("a", encoding="utf-8") as f:
            f.write(json.dumps(row) + "\n")
        val_str = f" | val F1={row['valid']['macro_f1']:.4f} empty_fp={row['valid']['empty_fp']}" if "valid" in row else ""
        print(f"Epoch {epoch:3d}/{args.epochs} ({dt:4.1f}s) | loss={avg['loss']:.4f} (cls={avg['loss_cls']:.3f} box={avg['loss_box']:.3f} mask={avg['loss_mask']:.3f}){val_str}", flush=True)

    print(f"Done! Best valid F1: {best_f1:.4f} | Saved in {args.work_dir}", flush=True)


if __name__ == "__main__":
    main()
