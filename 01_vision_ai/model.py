"""WristSegNet: Lightweight anchor-free instance segmenter for Raspberry Pi 5.

Designed from scratch for 320x240 wrist-camera input (~25-35+ FPS via ONNX Runtime on Pi 5):
- Backbone: Depthwise-separable Inverted Residual blocks (stride 4 -> 8 -> 16) + SPPF
  for full-frame receptive field.
- Neck: Lightweight 3-level FPN (P4 -> P3 -> P2) at 48 channels.
- Heads:
  - ProtoNet on P2 (stride 4, 80x60) producing 16 mask prototypes.
  - Decoupled anchor-free detection + mask-coefficient heads on P3 (stride 8) and P4 (stride 16).
"""

from __future__ import annotations

import math
import torch
from torch import nn
from torch.nn import functional as F


CLASSES = ("chu_nhat", "tam_giac", "tru_tron", "vuong")
INPUT_W = 320
INPUT_H = 240
NUM_PROTOS = 16
STRIDES = (8, 16)


class ConvBNAct(nn.Sequential):
    def __init__(self, in_ch: int, out_ch: int, k: int = 3, s: int = 1, g: int = 1):
        super().__init__(
            nn.Conv2d(in_ch, out_ch, k, stride=s, padding=k // 2, groups=g, bias=False),
            nn.BatchNorm2d(out_ch),
            nn.SiLU(inplace=True),
        )


class DWConv(nn.Sequential):
    def __init__(self, in_ch: int, out_ch: int, k: int = 3, s: int = 1):
        super().__init__(
            ConvBNAct(in_ch, in_ch, k=k, s=s, g=in_ch),
            ConvBNAct(in_ch, out_ch, k=1, s=1),
        )


class InvertedResidual(nn.Module):
    def __init__(self, in_ch: int, out_ch: int, stride: int = 1, expand: int = 2):
        super().__init__()
        mid = in_ch * expand
        self.use_res = stride == 1 and in_ch == out_ch
        self.block = nn.Sequential(
            ConvBNAct(in_ch, mid, k=1, s=1),
            ConvBNAct(mid, mid, k=3, s=stride, g=mid),
            nn.Conv2d(mid, out_ch, 1, bias=False),
            nn.BatchNorm2d(out_ch),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        out = self.block(x)
        return x + out if self.use_res else out


class SPPF(nn.Module):
    """Spatial Pyramid Pooling - Fast: expands receptive field to cover full 320x240 frame."""

    def __init__(self, ch: int, k: int = 5):
        super().__init__()
        mid = ch // 2
        self.cv1 = ConvBNAct(ch, mid, k=1)
        self.pool = nn.MaxPool2d(kernel_size=k, stride=1, padding=k // 2)
        self.cv2 = ConvBNAct(mid * 4, ch, k=1)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        x = self.cv1(x)
        y1 = self.pool(x)
        y2 = self.pool(y1)
        y3 = self.pool(y2)
        return self.cv2(torch.cat((x, y1, y2, y3), dim=1))


class DetectHead(nn.Module):
    def __init__(self, in_ch: int, num_classes: int, num_protos: int):
        super().__init__()
        self.cls_tower = nn.Sequential(DWConv(in_ch, in_ch), DWConv(in_ch, in_ch))
        self.reg_tower = nn.Sequential(DWConv(in_ch, in_ch), DWConv(in_ch, in_ch))
        self.cls_out = nn.Conv2d(in_ch, num_classes, 1)
        self.reg_out = nn.Conv2d(in_ch, 4, 1)
        self.coeff_out = nn.Conv2d(in_ch, num_protos, 1)

        # Focal-loss prior bias (p = 0.01) for stable training from scratch
        prior_bias = -math.log((1.0 - 0.01) / 0.01)
        nn.init.constant_(self.cls_out.bias, prior_bias)
        nn.init.constant_(self.reg_out.bias, 1.0)

    def forward(self, x: torch.Tensor):
        cls_feat = self.cls_tower(x)
        reg_feat = self.reg_tower(x)
        return self.cls_out(cls_feat), self.reg_out(reg_feat), self.coeff_out(reg_feat)


class WristSegNet(nn.Module):
    def __init__(
        self,
        num_classes: int = len(CLASSES),
        num_protos: int = NUM_PROTOS,
        fpn_ch: int = 48,
    ):
        super().__init__()
        self.num_classes = num_classes
        self.num_protos = num_protos

        # Backbone (input 320x240)
        self.stem = ConvBNAct(3, 16, k=3, s=2)  # 160x120 (s=2)
        self.stage2 = nn.Sequential(
            InvertedResidual(16, 32, stride=2, expand=2),  # 80x60 (s=4)
            InvertedResidual(32, 32, stride=1, expand=2),
        )
        self.stage3 = nn.Sequential(
            InvertedResidual(32, 64, stride=2, expand=2),  # 40x30 (s=8)
            InvertedResidual(64, 64, stride=1, expand=2),
            InvertedResidual(64, 64, stride=1, expand=2),
        )
        self.stage4 = nn.Sequential(
            InvertedResidual(64, 96, stride=2, expand=2),  # 20x15 (s=16)
            InvertedResidual(96, 96, stride=1, expand=2),
            InvertedResidual(96, 96, stride=1, expand=2),
            SPPF(96, k=5),
        )

        # Lightweight FPN Neck
        self.lat4 = ConvBNAct(96, fpn_ch, k=1)
        self.lat3 = ConvBNAct(64, fpn_ch, k=1)
        self.lat2 = ConvBNAct(32, fpn_ch, k=1)
        self.smooth3 = DWConv(fpn_ch, fpn_ch)
        self.smooth2 = DWConv(fpn_ch, fpn_ch)

        # Mask Prototype Head at stride 4 (80x60)
        self.proto_head = nn.Sequential(
            DWConv(fpn_ch, fpn_ch),
            DWConv(fpn_ch, fpn_ch),
            nn.Conv2d(fpn_ch, num_protos, 1),
        )

        # Detection + Mask Coeff Heads at stride 8 (40x30) and stride 16 (20x15)
        self.head3 = DetectHead(fpn_ch, num_classes, num_protos)
        self.head4 = DetectHead(fpn_ch, num_classes, num_protos)

    def forward(self, x: torch.Tensor):
        c2 = self.stage2(self.stem(x))
        c3 = self.stage3(c2)
        c4 = self.stage4(c3)

        p4 = self.lat4(c4)
        p3 = self.smooth3(self.lat3(c3) + F.interpolate(p4, size=c3.shape[-2:], mode="nearest"))
        p2 = self.smooth2(self.lat2(c2) + F.interpolate(p3, size=c2.shape[-2:], mode="nearest"))

        protos = self.proto_head(p2)  # (B, 16, 60, 80)
        out3 = self.head3(p3)         # stride 8:  (B, C, 30, 40)
        out4 = self.head4(p4)         # stride 16: (B, C, 15, 20)
        return (out3, out4), protos


def make_grid_points(input_h: int = INPUT_H, input_w: int = INPUT_W, device=None):
    """Return concatenated (x, y) centers and strides for all detection cells."""
    all_points = []
    all_strides = []
    for s in STRIDES:
        gh, gw = input_h // s, input_w // s
        ys = (torch.arange(gh, device=device, dtype=torch.float32) + 0.5) * s
        xs = (torch.arange(gw, device=device, dtype=torch.float32) + 0.5) * s
        yy, xx = torch.meshgrid(ys, xs, indexing="ij")
        pts = torch.stack((xx, yy), dim=-1).reshape(-1, 2)
        all_points.append(pts)
        all_strides.append(torch.full((gh * gw,), float(s), device=device, dtype=torch.float32))
    return torch.cat(all_points, dim=0), torch.cat(all_strides, dim=0)


def flatten_outputs(head_outs):
    """Flatten multi-scale head outputs to (B, N, C) tensors."""
    cls_list, reg_list, coeff_list = [], [], []
    for cls_map, reg_map, coeff_map in head_outs:
        b = cls_map.shape[0]
        cls_list.append(cls_map.permute(0, 2, 3, 1).reshape(b, -1, cls_map.shape[1]))
        reg_list.append(reg_map.permute(0, 2, 3, 1).reshape(b, -1, 4))
        coeff_list.append(coeff_map.permute(0, 2, 3, 1).reshape(b, -1, coeff_map.shape[1]))
    return (
        torch.cat(cls_list, dim=1),
        torch.cat(reg_list, dim=1),
        torch.cat(coeff_list, dim=1),
    )


def decode_boxes(reg_raw: torch.Tensor, points: torch.Tensor, strides: torch.Tensor) -> torch.Tensor:
    """Convert raw LTRB predictions to (x1, y1, x2, y2) in input pixel coordinates."""
    ltrb = F.softplus(reg_raw) * strides[None, :, None]
    x1 = (points[None, :, 0] - ltrb[..., 0]).clamp(0.0, float(INPUT_W))
    y1 = (points[None, :, 1] - ltrb[..., 1]).clamp(0.0, float(INPUT_H))
    x2 = (points[None, :, 0] + ltrb[..., 2]).clamp(0.0, float(INPUT_W))
    y2 = (points[None, :, 1] + ltrb[..., 3]).clamp(0.0, float(INPUT_H))
    return torch.stack((x1, y1, x2, y2), dim=-1)


class WristSegONNXWrapper(nn.Module):
    """Export wrapper that bakes sigmoid and box decoding into the ONNX graph."""

    def __init__(self, model: WristSegNet):
        super().__init__()
        self.model = model
        points, strides = make_grid_points(INPUT_H, INPUT_W)
        self.register_buffer("points", points)
        self.register_buffer("strides", strides)

    def forward(self, x: torch.Tensor):
        head_outs, protos = self.model(x)
        cls_logits, reg_raw, coeffs = flatten_outputs(head_outs)
        scores = torch.sigmoid(cls_logits)
        boxes = decode_boxes(reg_raw, self.points, self.strides)
        return scores, boxes, coeffs, protos


def ciou_loss(pred: torch.Tensor, target: torch.Tensor, eps: float = 1e-7) -> torch.Tensor:
    """Complete IoU loss between (N, 4) xyxy boxes."""
    px1, py1, px2, py2 = pred.unbind(-1)
    tx1, ty1, tx2, ty2 = target.unbind(-1)

    pw = (px2 - px1).clamp(min=eps)
    ph = (py2 - py1).clamp(min=eps)
    tw = (tx2 - tx1).clamp(min=eps)
    th = (ty2 - ty1).clamp(min=eps)

    ix1 = torch.maximum(px1, tx1)
    iy1 = torch.maximum(py1, ty1)
    ix2 = torch.minimum(px2, tx2)
    iy2 = torch.minimum(py2, ty2)
    inter = (ix2 - ix1).clamp(min=0) * (iy2 - iy1).clamp(min=0)
    union = pw * ph + tw * th - inter + eps
    iou = inter / union

    cx1 = torch.minimum(px1, tx1)
    cy1 = torch.minimum(py1, ty1)
    cx2 = torch.maximum(px2, tx2)
    cy2 = torch.maximum(py2, ty2)
    c2 = (cx2 - cx1).pow(2) + (cy2 - cy1).pow(2) + eps

    pcx, pcy = (px1 + px2) * 0.5, (py1 + py2) * 0.5
    tcx, tcy = (tx1 + tx2) * 0.5, (ty1 + ty2) * 0.5
    rho2 = (pcx - tcx).pow(2) + (pcy - tcy).pow(2)

    v = (4.0 / (math.pi ** 2)) * torch.pow(torch.atan(tw / th) - torch.atan(pw / ph), 2)
    with torch.no_grad():
        alpha = v / (1.0 - iou + v + eps)
    ciou = iou - (rho2 / c2 + alpha * v)
    return (1.0 - ciou).mean()


def focal_loss(logits: torch.Tensor, targets: torch.Tensor, alpha: float = 0.25, gamma: float = 2.0) -> torch.Tensor:
    bce = F.binary_cross_entropy_with_logits(logits, targets, reduction="none")
    prob = torch.sigmoid(logits)
    pt = targets * prob + (1.0 - targets) * (1.0 - prob)
    weight = (targets * alpha + (1.0 - targets) * (1.0 - alpha)) * (1.0 - pt).pow(gamma)
    return (weight * bce).sum()


class WristSegLoss(nn.Module):
    """Anchor-free multi-scale loss: Focal (cls) + CIoU (box) + Cropped BCE+Dice (mask)."""

    def __init__(self, cls_weight: float = 1.5, box_weight: float = 2.5, mask_weight: float = 2.0):
        super().__init__()
        self.cls_weight = cls_weight
        self.box_weight = box_weight
        self.mask_weight = mask_weight
        points, strides = make_grid_points(INPUT_H, INPUT_W)
        self.register_buffer("points", points)
        self.register_buffer("strides", strides)

    def _assign_single(self, gt_boxes: torch.Tensor):
        """Assign each grid cell to at most one GT index (-1 if background)."""
        num_cells = self.points.shape[0]
        if gt_boxes.numel() == 0:
            return torch.full((num_cells,), -1, dtype=torch.long, device=self.points.device)

        px = self.points[:, 0:1]  # (N, 1)
        py = self.points[:, 1:2]
        st = self.strides[:, None]

        gx1, gy1, gx2, gy2 = gt_boxes[:, 0], gt_boxes[:, 1], gt_boxes[:, 2], gt_boxes[:, 3]
        gw = (gx2 - gx1).clamp(min=1.0)
        gh = (gy2 - gy1).clamp(min=1.0)
        gcx = (gx1 + gx2) * 0.5
        gcy = (gy1 + gy2) * 0.5
        areas = gw * gh
        max_dim = torch.maximum(gw, gh)

        # Point inside GT box AND within 1.5*stride of box center
        in_box = (px >= gx1[None]) & (px <= gx2[None]) & (py >= gy1[None]) & (py <= gy2[None])
        in_center = (
            ((px - gcx[None]).abs() <= 1.5 * st)
            & ((py - gcy[None]).abs() <= 1.5 * st)
        )
        # Scale routing with overlap [56, 112] px
        scale_ok = (
            ((st == 8.0) & (max_dim[None] <= 112.0))
            | ((st == 16.0) & (max_dim[None] >= 56.0))
        )
        valid = in_box & in_center & scale_ok

        # Guarantee every GT gets at least 1 positive cell (nearest center point)
        has_pos = valid.any(dim=0)
        if not has_pos.all():
            dist2 = (px - gcx[None]).pow(2) + (py - gcy[None]).pow(2)
            nearest = dist2.argmin(dim=0)
            missing = torch.where(~has_pos)[0]
            valid[nearest[missing], missing] = True

        # If a cell matches multiple GTs, pick the smallest-area GT
        cost = torch.where(valid, areas[None].expand(num_cells, -1), torch.full_like(valid, 1e9, dtype=torch.float32))
        min_area, matched = cost.min(dim=1)
        matched = torch.where(min_area < 1e8, matched, torch.full_like(matched, -1))
        return matched

    def forward(self, head_outs, protos, targets):
        cls_logits, reg_raw, coeffs = flatten_outputs(head_outs)
        pred_boxes = decode_boxes(reg_raw, self.points, self.strides)

        batch_size = cls_logits.shape[0]
        device = cls_logits.device
        cls_targets = torch.zeros_like(cls_logits)

        pos_boxes_pred = []
        pos_boxes_gt = []
        mask_losses = []
        total_pos = 0

        proto_h, proto_w = protos.shape[-2:]
        scale_x = proto_w / float(INPUT_W)
        scale_y = proto_h / float(INPUT_H)

        for b in range(batch_size):
            gt_boxes = targets[b]["boxes"].to(device)
            gt_labels = targets[b]["labels"].to(device)
            gt_masks = targets[b]["masks"].to(device)  # (G, 60, 80) float

            matched = self._assign_single(gt_boxes)
            pos_idx = torch.where(matched >= 0)[0]
            if pos_idx.numel() == 0:
                continue

            gt_idx = matched[pos_idx]
            total_pos += pos_idx.numel()
            cls_targets[b, pos_idx, gt_labels[gt_idx]] = 1.0
            pos_boxes_pred.append(pred_boxes[b, pos_idx])
            pos_boxes_gt.append(gt_boxes[gt_idx])

            # Cap mask samples per image to keep training fast & balanced
            if pos_idx.numel() > 64:
                perm = torch.randperm(pos_idx.numel(), device=device)[:64]
                m_pos = pos_idx[perm]
                m_gt = gt_idx[perm]
            else:
                m_pos = pos_idx
                m_gt = gt_idx

            # (K, 16) @ (16, 60*80) -> (K, 60, 80)
            p_flat = protos[b].flatten(1)
            pred_mask_logits = (coeffs[b, m_pos] @ p_flat).reshape(-1, proto_h, proto_w)
            target_masks = gt_masks[m_gt]

            # Crop mask loss to GT bounding boxes (in proto coordinates)
            boxes_p = gt_boxes[m_gt]
            x1 = (boxes_p[:, 0] * scale_x).floor().clamp(0, proto_w - 1)
            y1 = (boxes_p[:, 1] * scale_y).floor().clamp(0, proto_h - 1)
            x2 = (boxes_p[:, 2] * scale_x).ceil().clamp(1, proto_w)
            y2 = (boxes_p[:, 3] * scale_y).ceil().clamp(1, proto_h)

            xs = torch.arange(proto_w, device=device, dtype=torch.float32)[None, None, :]
            ys = torch.arange(proto_h, device=device, dtype=torch.float32)[None, :, None]
            in_gt_box = (
                (xs >= x1[:, None, None])
                & (xs < x2[:, None, None])
                & (ys >= y1[:, None, None])
                & (ys < y2[:, None, None])
            ).float()

            bce = F.binary_cross_entropy_with_logits(pred_mask_logits, target_masks, reduction="none")
            bce_cropped = (bce * in_gt_box).sum(dim=(1, 2)) / in_gt_box.sum(dim=(1, 2)).clamp(min=1.0)

            probs = torch.sigmoid(pred_mask_logits) * in_gt_box
            tgt = target_masks * in_gt_box
            inter = (probs * tgt).sum(dim=(1, 2))
            denom = probs.sum(dim=(1, 2)) + tgt.sum(dim=(1, 2)) + 1.0
            dice = 1.0 - (2.0 * inter + 1.0) / denom

            mask_losses.append((bce_cropped + dice).mean())

        norm = max(1, total_pos)
        loss_cls = focal_loss(cls_logits, cls_targets) / norm
        loss_box = (
            ciou_loss(torch.cat(pos_boxes_pred, dim=0), torch.cat(pos_boxes_gt, dim=0))
            if pos_boxes_pred
            else cls_logits.sum() * 0.0
        )
        loss_mask = (
            torch.stack(mask_losses).mean()
            if mask_losses
            else protos.sum() * 0.0
        )
        total = self.cls_weight * loss_cls + self.box_weight * loss_box + self.mask_weight * loss_mask
        return total, {
            "loss": total.detach(),
            "loss_cls": loss_cls.detach(),
            "loss_box": loss_box.detach(),
            "loss_mask": loss_mask.detach(),
        }
