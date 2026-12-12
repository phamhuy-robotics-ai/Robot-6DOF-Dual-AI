"""COCO instance segmentation dataset with wrist-camera augmentations."""

from __future__ import annotations

import json
import random
from pathlib import Path

import cv2
import numpy as np
import torch
from torch.utils.data import Dataset

from model import CLASSES, INPUT_H, INPUT_W


PROTO_H = INPUT_H // 4
PROTO_W = INPUT_W // 4


def letterbox(image: np.ndarray, out_w: int = INPUT_W, out_h: int = INPUT_H, pad_val: int = 114):
    """Resize preserving aspect ratio and pad bottom/right to (out_h, out_w)."""
    h, w = image.shape[:2]
    scale = min(out_w / w, out_h / h)
    new_w = max(1, int(round(w * scale)))
    new_h = max(1, int(round(h * scale)))
    resized = cv2.resize(image, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((out_h, out_w, 3), pad_val, dtype=np.uint8)
    canvas[:new_h, :new_w] = resized
    return canvas, (new_w / w, new_h / h)


def polygons_to_mask(polygons, height: int, width: int) -> np.ndarray:
    mask = np.zeros((height, width), dtype=np.uint8)
    for ring in polygons:
        pts = np.asarray(ring, dtype=np.float32).reshape(-1, 2)
        pts = np.round(pts).astype(np.int32)
        if len(pts) >= 3:
            cv2.fillPoly(mask, [pts], 1)
    return mask


class CocoBlocksDataset(Dataset):
    """Reads Roboflow COCO segmentation splits including empty-tray negative images."""

    def __init__(self, data_root: Path, split: str, augment: bool = False):
        self.split_dir = Path(data_root) / split
        self.augment = augment
        ann_path = self.split_dir / "_annotations.coco.json"
        if not ann_path.is_file():
            raise FileNotFoundError(f"Missing COCO annotation file: {ann_path}")
        raw = json.loads(ann_path.read_text(encoding="utf-8-sig"))

        cat_to_idx = {}
        for cat in raw["categories"]:
            if cat["name"] in CLASSES:
                cat_to_idx[cat["id"]] = CLASSES.index(cat["name"])
        if len(cat_to_idx) != len(CLASSES):
            raise ValueError(f"{split}: expected all 4 classes {CLASSES}, got {raw['categories']}")

        anns_by_img: dict[int, list] = {}
        for ann in raw["annotations"]:
            if ann.get("iscrowd", 0):
                continue
            cls_idx = cat_to_idx.get(ann["category_id"])
            if cls_idx is None:
                continue
            polys = ann.get("segmentation")
            if not isinstance(polys, list) or not polys:
                continue
            anns_by_img.setdefault(ann["image_id"], []).append((cls_idx, polys))

        self.samples = []
        for img in raw["images"]:
            self.samples.append({
                "id": img["id"],
                "file_name": img["file_name"],
                "width": img["width"],
                "height": img["height"],
                "anns": anns_by_img.get(img["id"], []),
            })

    def __len__(self) -> int:
        return len(self.samples)

    def _apply_photometric(self, img: np.ndarray) -> np.ndarray:
        """Brightness/contrast/saturation jitter without shifting hue (preserves block colors)."""
        out = img.astype(np.float32)
        if random.random() < 0.7:
            alpha = random.uniform(0.80, 1.20)  # contrast
            beta = random.uniform(-24.0, 24.0)  # brightness
            out = np.clip(out * alpha + beta, 0, 255)
        if random.random() < 0.5:
            hsv = cv2.cvtColor(out.astype(np.uint8), cv2.COLOR_BGR2HSV).astype(np.float32)
            hsv[..., 1] = np.clip(hsv[..., 1] * random.uniform(0.82, 1.18), 0, 255)
            out = cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2BGR).astype(np.float32)
        if random.random() < 0.15:
            out = cv2.GaussianBlur(out, (3, 3), 0)
        return out.astype(np.uint8)

    def __getitem__(self, idx: int):
        sample = self.samples[idx]
        img_path = self.split_dir / sample["file_name"]
        img = cv2.imread(str(img_path))
        if img is None:
            raise FileNotFoundError(f"Cannot read image: {img_path}")
        orig_h, orig_w = img.shape[:2]

        # Letterbox image to 320x240
        canvas, (sx, sy) = letterbox(img, INPUT_W, INPUT_H)

        # Build masks directly in 320x240 space
        labels = []
        masks = []
        for cls_idx, polys in sample["anns"]:
            scaled_polys = []
            for ring in polys:
                pts = np.asarray(ring, dtype=np.float32).reshape(-1, 2)
                pts[:, 0] *= sx
                pts[:, 1] *= sy
                scaled_polys.append(pts.reshape(-1))
            m = polygons_to_mask(scaled_polys, INPUT_H, INPUT_W)
            if m.sum() >= 16:
                labels.append(cls_idx)
                masks.append(m)

        if self.augment:
            # Horizontal & vertical flips (all 4 shapes are symmetric under both)
            if random.random() < 0.5:
                canvas = cv2.flip(canvas, 1)
                masks = [cv2.flip(m, 1) for m in masks]
            if random.random() < 0.5:
                canvas = cv2.flip(canvas, 0)
                masks = [cv2.flip(m, 0) for m in masks]

            # Random affine: rotation + wrist distance scale + translation
            if random.random() < 0.75:
                angle = random.uniform(-18.0, 18.0)
                scale = random.uniform(0.75, 1.25)
                tx = random.uniform(-0.08, 0.08) * INPUT_W
                ty = random.uniform(-0.08, 0.08) * INPUT_H
                mat = cv2.getRotationMatrix2D((INPUT_W * 0.5, INPUT_H * 0.5), angle, scale)
                mat[0, 2] += tx
                mat[1, 2] += ty
                canvas = cv2.warpAffine(
                    canvas, mat, (INPUT_W, INPUT_H),
                    flags=cv2.INTER_LINEAR, borderValue=(114, 114, 114),
                )
                masks = [
                    cv2.warpAffine(m, mat, (INPUT_W, INPUT_H), flags=cv2.INTER_NEAREST, borderValue=0)
                    for m in masks
                ]

            canvas = self._apply_photometric(canvas)

        # Extract tight boxes & downsample masks to proto resolution (80x60)
        final_boxes = []
        final_labels = []
        final_masks = []
        for cls_idx, m in zip(labels, masks):
            ys, xs = np.where(m > 0)
            if len(xs) < 16:
                continue
            x1, x2 = float(xs.min()), float(xs.max() + 1)
            y1, y2 = float(ys.min()), float(ys.max() + 1)
            if (x2 - x1) < 4 or (y2 - y1) < 4:
                continue
            m_proto = cv2.resize(m, (PROTO_W, PROTO_H), interpolation=cv2.INTER_AREA)
            m_proto = (m_proto >= 0.5).astype(np.float32)
            if m_proto.sum() < 1:
                continue
            final_boxes.append([x1, y1, x2, y2])
            final_labels.append(cls_idx)
            final_masks.append(m_proto)

        tensor = torch.from_numpy(np.ascontiguousarray(canvas)).permute(2, 0, 1).float().div_(255.0)
        if final_boxes:
            target = {
                "boxes": torch.tensor(final_boxes, dtype=torch.float32),
                "labels": torch.tensor(final_labels, dtype=torch.long),
                "masks": torch.from_numpy(np.stack(final_masks, axis=0)),
            }
        else:
            target = {
                "boxes": torch.zeros((0, 4), dtype=torch.float32),
                "labels": torch.zeros((0,), dtype=torch.long),
                "masks": torch.zeros((0, PROTO_H, PROTO_W), dtype=torch.float32),
            }
        return tensor, target


def collate_fn(batch):
    images = torch.stack([item[0] for item in batch], dim=0)
    targets = [item[1] for item in batch]
    return images, targets
