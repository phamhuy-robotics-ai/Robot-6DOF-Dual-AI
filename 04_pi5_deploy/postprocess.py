"""Shared NumPy/OpenCV post-processing for evaluation and Raspberry Pi 5 runtime.

Includes:
- Exact full-resolution mask decoding (for COCO IoU evaluation).
- Fast hybrid pipeline for Pi 5:
  * 160x120 grid for HSV color + distance-transform grip point (~0.5 ms).
  * Native-resolution ROI bicubic logit upsampling for smooth, anti-aliased contours (~0.15 ms/block).
- OV5647-calibrated HSV color rules (99.2% accuracy across white, dark green, red, yellow, blue).
"""

from __future__ import annotations

from time import perf_counter
import cv2
import numpy as np


CLASSES = ("chu_nhat", "tam_giac", "tru_tron", "vuong")
COLORS = ("unknown", "do", "vang", "xanh_la", "xanh_duong", "trang")
CLASS_BGR = {
    "chu_nhat": (40, 180, 255),
    "tam_giac": (65, 215, 90),
    "tru_tron": (255, 165, 55),
    "vuong": (210, 95, 235),
}


def preprocess_bgr(image: np.ndarray, input_w: int = 320, input_h: int = 240, pad_val: int = 114):
    """Letterbox BGR image to (1, 3, H, W) float32 in [0, 1] and return scale factors."""
    h, w = image.shape[:2]
    scale = min(input_w / w, input_h / h)
    new_w = max(1, int(round(w * scale)))
    new_h = max(1, int(round(h * scale)))
    resized = cv2.resize(image, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((input_h, input_w, 3), pad_val, dtype=np.uint8)
    canvas[:new_h, :new_w] = resized
    tensor = np.ascontiguousarray(canvas.transpose(2, 0, 1)[None], dtype=np.float32) * (1.0 / 255.0)
    return tensor, (new_w / w, new_h / h), (new_w, new_h)


def _nms_and_crop_protos(
    scores: np.ndarray,
    boxes: np.ndarray,
    coeffs: np.ndarray,
    protos: np.ndarray,
    valid_size: tuple[int, int],
    threshold: float,
    nms_iou: float,
    max_objects: int,
    input_w: int,
    input_h: int,
):
    """Shared NMS + prototype matrix multiply returning cropped valid-region logits."""
    scores = scores[0]
    boxes = boxes[0]
    coeffs = coeffs[0]
    protos = protos[0]

    rows, labels = np.where(scores >= threshold)
    if len(rows) == 0:
        return []

    cand_scores = scores[rows, labels]
    cand_boxes = boxes[rows]
    cand_coeffs = coeffs[rows]

    kept = []
    for cls_id in np.unique(labels):
        cls_mask = np.where(labels == cls_id)[0]
        b = cand_boxes[cls_mask]
        xywh = np.column_stack((
            b[:, 0], b[:, 1],
            np.maximum(1.0, b[:, 2] - b[:, 0]),
            np.maximum(1.0, b[:, 3] - b[:, 1]),
        ))
        indices = cv2.dnn.NMSBoxes(xywh.tolist(), cand_scores[cls_mask].tolist(), threshold, nms_iou)
        if len(indices):
            for i in np.asarray(indices).reshape(-1):
                kept.append(cls_mask[int(i)])

    if not kept:
        return []

    kept.sort(key=lambda idx: float(cand_scores[idx]), reverse=True)
    kept = kept[:max_objects]

    sel_scores = cand_scores[kept]
    sel_labels = labels[kept]
    sel_boxes = cand_boxes[kept]
    sel_coeffs = cand_coeffs[kept]

    proto_c, proto_h, proto_w = protos.shape
    logits = (sel_coeffs @ protos.reshape(proto_c, -1)).reshape(-1, proto_h, proto_w)

    sx_p = proto_w / float(input_w)
    sy_p = proto_h / float(input_h)
    valid_w, valid_h = valid_size
    crop_pw = max(1, int(round(valid_w * sx_p)))
    crop_ph = max(1, int(round(valid_h * sy_p)))

    items = []
    for i in range(len(kept)):
        bx1, by1, bx2, by2 = sel_boxes[i]
        px1 = max(0, int(np.floor(bx1 * sx_p)))
        py1 = max(0, int(np.floor(by1 * sy_p)))
        px2 = min(proto_w, int(np.ceil(bx2 * sx_p)))
        py2 = min(proto_h, int(np.ceil(by2 * sy_p)))
        if px2 <= px1 or py2 <= py1:
            continue
        m_small = np.full((proto_h, proto_w), -6.0, dtype=np.float32)
        m_small[py1:py2, px1:px2] = logits[i, py1:py2, px1:px2]
        items.append((int(sel_labels[i]), float(sel_scores[i]), sel_boxes[i], m_small[:crop_ph, :crop_pw]))
    return items


def decode_predictions(
    scores: np.ndarray,
    boxes: np.ndarray,
    coeffs: np.ndarray,
    protos: np.ndarray,
    orig_shape: tuple[int, int],
    scale: tuple[float, float],
    valid_size: tuple[int, int],
    threshold: float = 0.35,
    nms_iou: float = 0.45,
    max_objects: int = 12,
    input_w: int = 320,
    input_h: int = 240,
):
    """Full-resolution mask decoding (used by evaluate.py and train.py)."""
    items = _nms_and_crop_protos(
        scores, boxes, coeffs, protos, valid_size,
        threshold, nms_iou, max_objects, input_w, input_h,
    )
    orig_h, orig_w = orig_shape
    results = []
    for cls_id, score, sbox, valid_logits in items:
        upsampled = cv2.resize(valid_logits, (orig_w, orig_h), interpolation=cv2.INTER_LINEAR)
        mask = upsampled > 0.0
        if not mask.any():
            continue
        bx1, by1, bx2, by2 = sbox
        ox1 = max(0, min(orig_w - 1, int(round(bx1 / scale[0]))))
        oy1 = max(0, min(orig_h - 1, int(round(by1 / scale[1]))))
        ox2 = max(1, min(orig_w, int(round(bx2 / scale[0]))))
        oy2 = max(1, min(orig_h, int(round(by2 / scale[1]))))
        results.append((CLASSES[cls_id], score, (ox1, oy1, ox2, oy2), mask))
    return results


def classify_hsv_colors(frame_bgr: np.ndarray) -> np.ndarray:
    """OV5647-calibrated pixel HSV color map for the 5 block colors."""
    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    hue, sat, val = cv2.split(hsv)
    color = np.zeros(hue.shape, dtype=np.uint8)

    is_red = ((hue <= 16) | (hue >= 152)) & (sat >= 65) & (val >= 36)
    is_yellow = (hue >= 16) & (hue <= 37) & (sat >= 85) & (val >= 70)
    is_white = (val >= 130) & (
        (sat <= 80)
        | ((hue >= 80) & (hue <= 108) & (sat <= 188) & (val >= 140))
    )
    is_green = (~is_white) & (hue >= 38) & (hue <= 93) & (sat >= 90) & (val >= 32)
    is_blue = (
        (~is_white)
        & (hue >= 94)
        & (hue <= 138)
        & (val >= 35)
        & ((sat >= 190) | ((val < 140) & (sat >= 150)))
    )

    color[is_red] = 1
    color[is_yellow] = 2
    color[is_green] = 3
    color[is_blue] = 4
    color[is_white] = 5
    return color


def _smooth_roi_contours(
    valid_logits: np.ndarray,
    box_orig: tuple[int, int, int, int],
    orig_w: int,
    orig_h: int,
):
    """Upsample ONLY the object's bounding-box ROI with bicubic interpolation for smooth contours."""
    vh, vw = valid_logits.shape
    ox1, oy1, ox2, oy2 = box_orig
    # Add small margin so border smoothing never clips contour edges
    rx1 = max(0, ox1 - 6)
    ry1 = max(0, oy1 - 6)
    rx2 = min(orig_w, ox2 + 6)
    ry2 = min(orig_h, oy2 + 6)
    rw, rh = rx2 - rx1, ry2 - ry1
    if rw < 4 or rh < 4:
        return []

    # Corresponding proto patch with 1-cell context margin
    px1 = max(0, int(np.floor(rx1 * vw / float(orig_w))) - 1)
    py1 = max(0, int(np.floor(ry1 * vh / float(orig_h))) - 1)
    px2 = min(vw, int(np.ceil(rx2 * vw / float(orig_w))) + 1)
    py2 = min(vh, int(np.ceil(ry2 * vh / float(orig_h))) + 1)
    patch = valid_logits[py1:py2, px1:px2]
    if patch.size == 0:
        return []

    # Gentle Gaussian smoothing on float logits removes 80x60 grid staircase before zero-crossing
    patch_smooth = cv2.GaussianBlur(patch, (3, 3), 0.75)

    # Exact crop from proto patch to native (rw, rh) ROI using bicubic interpolation
    up_w = max(4, int(round((px2 - px1) * orig_w / float(vw))))
    up_h = max(4, int(round((py2 - py1) * orig_h / float(vh))))
    patch_up = cv2.resize(patch_smooth, (up_w, up_h), interpolation=cv2.INTER_CUBIC)

    off_x = int(round(px1 * orig_w / float(vw)))
    off_y = int(round(py1 * orig_h / float(vh)))
    cx1 = max(0, rx1 - off_x)
    cy1 = max(0, ry1 - off_y)
    roi_logits = patch_up[cy1:cy1 + rh, cx1:cx1 + rw]
    if roi_logits.shape[0] == 0 or roi_logits.shape[1] == 0:
        return []

    roi_mask = (roi_logits > 0.0).astype(np.uint8)
    contours, _ = cv2.findContours(roi_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours:
        return []

    ox_shift = off_x + cx1
    oy_shift = off_y + cy1
    kernel_1d = np.array([1.0, 2.0, 3.0, 2.0, 1.0], dtype=np.float32) / 9.0
    smoothed = []
    for c in contours:
        if len(c) < 12 or cv2.contourArea(c) < 36:
            continue
        pts = c[:, 0, :].astype(np.float32)
        # Circular 1D smoothing removes 1-px raster staircase while keeping curves & corners crisp
        pad_pts = np.vstack((pts[-2:], pts, pts[:2]))
        xs = np.convolve(pad_pts[:, 0], kernel_1d, mode="valid") + ox_shift
        ys = np.convolve(pad_pts[:, 1], kernel_1d, mode="valid") + oy_shift
        smooth_c = np.round(np.stack((xs, ys), axis=-1)).astype(np.int32)[::2, None, :]
        smoothed.append(smooth_c)
    return smoothed


def decode_and_extract_fast(
    frame_bgr: np.ndarray,
    scores: np.ndarray,
    boxes: np.ndarray,
    coeffs: np.ndarray,
    protos: np.ndarray,
    scale: tuple[float, float],
    valid_size: tuple[int, int],
    threshold: float = 0.55,
    nms_iou: float = 0.45,
    max_objects: int = 12,
    color_min: float = 0.40,
    input_w: int = 320,
    input_h: int = 240,
    work_w: int = 160,
):
    """Fast Pi 5 pipeline: 160x120 color+grip + native-resolution bicubic ROI contours (~1.5 ms)."""
    orig_h, orig_w = frame_bgr.shape[:2]
    t0 = perf_counter()
    items = _nms_and_crop_protos(
        scores, boxes, coeffs, protos, valid_size,
        threshold, nms_iou, max_objects, input_w, input_h,
    )
    if not items:
        return [], (perf_counter() - t0) * 1000.0, 0.0

    work_h = max(1, int(round(orig_h * (work_w / float(orig_w)))))
    sx_out = orig_w / float(work_w)
    sy_out = orig_h / float(work_h)

    decoded = []
    for cls_id, score, sbox, valid_logits in items:
        up = cv2.resize(valid_logits, (work_w, work_h), interpolation=cv2.INTER_LINEAR)
        mask = up > 0.0
        if not mask.any():
            continue
        bx1, by1, bx2, by2 = sbox
        ox1 = max(0, min(orig_w - 1, int(round(bx1 / scale[0]))))
        oy1 = max(0, min(orig_h - 1, int(round(by1 / scale[1]))))
        ox2 = max(1, min(orig_w, int(round(bx2 / scale[0]))))
        oy2 = max(1, min(orig_h, int(round(by2 / scale[1]))))
        decoded.append((CLASSES[cls_id], score, (ox1, oy1, ox2, oy2), mask, valid_logits))

    t1 = perf_counter()
    if not decoded:
        return [], (t1 - t0) * 1000.0, 0.0

    small_bgr = cv2.resize(frame_bgr, (work_w, work_h), interpolation=cv2.INTER_AREA)
    color_map = classify_hsv_colors(small_bgr)
    erode_k = np.ones((3, 3), np.uint8)
    objects = []

    for shape, score, box, mask, valid_logits in decoded:
        binary = mask.astype(np.uint8)
        inner = cv2.erode(binary, erode_k, borderType=cv2.BORDER_CONSTANT, borderValue=0)
        sample = inner.astype(bool)
        if int(sample.sum()) < 6:
            sample = mask

        votes = np.bincount(color_map[sample], minlength=len(COLORS))
        best_c = int(votes[1:].argmax()) + 1
        colored_pixels = int(votes[1:].sum())
        total_pixels = max(1, int(votes.sum()))
        frac_total = float(votes[best_c]) / total_pixels
        frac_valid = float(votes[best_c]) / max(1, colored_pixels)
        white_inner_frac = float(votes[5]) / total_pixels if len(votes) > 5 else 0.0
        chosen_color = (
            COLORS[best_c]
            if (frac_total >= color_min or (colored_pixels >= 6 and frac_valid >= 0.65 and frac_total >= 0.25))
            else "unknown"
        )

        padded = np.pad(binary, 1)
        dist = cv2.distanceTransform(padded, cv2.DIST_L2, 3)[1:-1, 1:-1]
        _, _, _, (gx, gy) = cv2.minMaxLoc(dist)
        grip_x = int(round((gx + 0.5) * sx_out))
        grip_y = int(round((gy + 0.5) * sy_out))

        contours_orig = _smooth_roi_contours(valid_logits, box, orig_w, orig_h)

        # Compute exact minimum-area bounding box orientation for horizontal/rotated blocks
        # grasp_angle_deg in (-90, +90]: 0 deg = narrow side is left-right (ideal parallel jaw fit);
        # +/-90 deg = long side is horizontal left-right (lying flat sideways -> needs pose adaptation!)
        rect_cx, rect_cy = grip_x, grip_y
        short_px = float(min(box[2] - box[0], box[3] - box[1]))
        long_px = float(max(box[2] - box[0], box[3] - box[1]))
        grasp_angle_deg = 0.0
        if contours_orig:
            biggest = max(contours_orig, key=cv2.contourArea)
            if len(biggest) >= 5:
                (rcx, rcy), (rw, rh), r_ang = cv2.minAreaRect(biggest)
                rect_cx = int(np.clip(round(rcx), 0, orig_w - 1))
                rect_cy = int(np.clip(round(rcy), 0, orig_h - 1))
                if rw >= rh:
                    long_px, short_px = float(rw), float(rh)
                    narrow_ang = float(r_ang) + 90.0
                else:
                    long_px, short_px = float(rh), float(rw)
                    narrow_ang = float(r_ang)
                while narrow_ang > 90.0:
                    narrow_ang -= 180.0
                while narrow_ang <= -90.0:
                    narrow_ang += 180.0
                grasp_angle_deg = narrow_ang
        aspect_ratio = long_px / max(1.0, short_px)
        lying_horizontal = bool(aspect_ratio >= 1.25 and abs(grasp_angle_deg) >= 48.0)

        objects.append((
            {
                "shape": shape,
                "score": round(score, 3),
                "color": chosen_color,
                "color_fraction": round(frac_total, 3),
                "white_inner_frac": round(white_inner_frac, 3),
                "grip_pixel": [grip_x, grip_y],
                "rect_center": [rect_cx, rect_cy],
                "grasp_angle_deg": round(grasp_angle_deg, 1),
                "short_px": round(short_px, 1),
                "long_px": round(long_px, 1),
                "aspect_ratio": round(aspect_ratio, 2),
                "lying_horizontal": lying_horizontal,
                "box": list(box),
                "ambiguous": False,
            },
            contours_orig,
        ))

    for i, (s1, _, _, m1, _) in enumerate(decoded):
        for j, (s2, _, _, m2, _) in enumerate(decoded[:i]):
            if s1 != s2:
                inter = np.count_nonzero(m1 & m2)
                if inter >= 0.65 * np.count_nonzero(m1 | m2):
                    objects[i][0]["ambiguous"] = True
                    objects[j][0]["ambiguous"] = True

    t2 = perf_counter()
    return objects, (t1 - t0) * 1000.0, (t2 - t1) * 1000.0
