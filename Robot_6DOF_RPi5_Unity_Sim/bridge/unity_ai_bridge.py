"""Local HTTP AI Bridge (127.0.0.1:8765) for Robot 6-DOF Unity 6 Simulation.

Connects Unity 6 (OV5647 Wrist Camera PiP + Vietnamese Voice UI) with:
- WristSegNet v2 (`D:\\wrist_seg_v2\\runs\\v2_320\\wrist_seg_v2.onnx` + `postprocess.py`)
  via onnxruntime -> OpenCV DNN ONNX -> HSV+contour fallback.
- VoiceCmdNet v1 (`D:\\voice_cmd_v1\\runs\\...\\voice_cmd_v1.onnx` + `audio_dsp.py`)
  via onnxruntime -> Vietnamese rule/text parser fallback (13 intents, 27 canonical prompts,
  strict domain validation for nhieu_nen / conf < 0.65 / missing_target / invalid_pair).

Stdlib `http.server` with zero heavy web framework dependencies.
"""

from __future__ import annotations

import argparse
import base64
import importlib.util
import io
import json
import math
import os
import re
import sys
import threading
import time
import unicodedata
import wave
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from time import perf_counter
from typing import Any
from urllib.parse import urlparse

try:
    import numpy as np
except Exception:  # pragma: no cover
    np = None

try:
    import cv2
except Exception:  # pragma: no cover
    cv2 = None

try:
    import onnxruntime as ort
except Exception:
    ort = None


BRIDGE_VERSION = "1.0"
DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 8765

DEFAULT_VISION_DIR = Path(r"D:\wrist_seg_v2")
DEFAULT_VISION_MODEL = DEFAULT_VISION_DIR / "runs" / "v2_320" / "wrist_seg_v2.onnx"
DEFAULT_VOICE_DIR = Path(r"D:\voice_cmd_v1")

# Canonical labels synced 100% with D:\wrist_seg_v2\postprocess.py and D:\voice_cmd_v1\audio_dsp.py
VISION_CLASSES = ("chu_nhat", "tam_giac", "tru_tron", "vuong")
VISION_COLORS = ("unknown", "do", "vang", "xanh_la", "xanh_duong", "trang")

VOICE_INTENTS = (
    "nhieu_nen",
    "gap_vat",
    "phan_loai",
    "dung_lai",
    "ve_goc",
    "sang_trai",
    "sang_phai",
    "nang_len",
    "ha_xuong",
    "vuon_ra",
    "thu_lai",
    "mo_kep",
    "dong_kep",
)
VOICE_SHAPES = ("none", "chu_nhat", "tam_giac", "tru_tron", "vuong")
VOICE_COLORS = ("none", "do", "vang", "xanh_la", "xanh_duong", "trang")

# 10 physical block pairs (docs/vision_voice_sim_spec.md section 1.1)
VALID_BLOCK_PAIRS: dict[str, tuple[str, ...]] = {
    "vuong": ("do", "trang"),
    "tam_giac": ("do", "trang"),
    "tru_tron": ("xanh_la", "trang"),
    "chu_nhat": ("do", "vang", "xanh_la", "xanh_duong"),
}

# Target sorting bin mapping on 60x60 cm workspace (docs/vision_voice_sim_spec.md section 2.2)
TARGET_BIN_BY_SHAPE: dict[str, int] = {
    "vuong": 1,
    "tam_giac": 2,
    "chu_nhat": 3,
    "tru_tron": 4,
}

# Canonical calibration markers C1..C4 in table cm (docs/vision_voice_sim_spec.md section 2.2)
CALIB_TABLE_CM: dict[str, tuple[float, float]] = {
    "C1": (20.5, 48.5),  # top-left
    "C2": (39.5, 48.5),  # top-right
    "C3": (20.5, 39.0),  # bottom-left
    "C4": (39.5, 39.0),  # bottom-right
}

SAMPLE_RATE = 16000
DURATION_SEC = 2.5
NUM_SAMPLES = int(round(SAMPLE_RATE * DURATION_SEC))  # 40,000 samples

# Exact 27 recording prompts from D:\voice_cmd_v1\audio_dsp.py
RECORDING_PROMPTS: list[tuple[str, str, str, str]] = [
    ("phan_loai", "none", "none", "Robot phân loại tất cả"),
    ("dung_lai", "none", "none", "Robot dừng lại"),
    ("ve_goc", "none", "none", "Robot về vị trí gốc"),
    ("sang_trai", "none", "none", "Quay sang trái"),
    ("sang_phai", "none", "none", "Quay sang phải"),
    ("nang_len", "none", "none", "Nâng tay lên"),
    ("ha_xuong", "none", "none", "Hạ tay xuống"),
    ("vuon_ra", "none", "none", "Vươn ra trước"),
    ("thu_lai", "none", "none", "Thu tay lại"),
    ("mo_kep", "none", "none", "Mở kẹp ra"),
    ("dong_kep", "none", "none", "Đóng kẹp lại"),
    ("gap_vat", "vuong", "do", "Gắp khối vuông màu đỏ"),
    ("gap_vat", "vuong", "trang", "Gắp khối vuông màu trắng"),
    ("gap_vat", "tam_giac", "do", "Gắp khối tam giác màu đỏ"),
    ("gap_vat", "tam_giac", "trang", "Gắp khối tam giác màu trắng"),
    ("gap_vat", "tru_tron", "xanh_la", "Gắp trụ tròn xanh lá"),
    ("gap_vat", "tru_tron", "trang", "Gắp trụ tròn màu trắng"),
    ("gap_vat", "chu_nhat", "do", "Gắp chữ nhật màu đỏ"),
    ("gap_vat", "chu_nhat", "vang", "Gắp chữ nhật màu vàng"),
    ("gap_vat", "chu_nhat", "xanh_la", "Gắp chữ nhật xanh lá"),
    ("gap_vat", "chu_nhat", "xanh_duong", "Gắp chữ nhật xanh dương"),
    ("gap_vat", "vuong", "do", "Lấy hình vuông đỏ"),
    ("gap_vat", "tru_tron", "xanh_la", "Lấy hình trụ xanh lá"),
    ("gap_vat", "chu_nhat", "xanh_duong", "Lấy khối chữ nhật xanh dương"),
    ("gap_vat", "tam_giac", "trang", "Lấy tam giác trắng"),
    ("nhieu_nen", "none", "none", "Một hai ba bốn năm sáu"),
    ("nhieu_nen", "none", "none", "Hôm nay thử nghiệm cánh tay máy"),
]


def _now_ms() -> int:
    return int(time.time() * 1000)


def _load_python_module(module_name: str, file_path: Path):
    """Dynamically load a module from an external project folder without polluting sys.path."""
    if not file_path.is_file():
        return None
    try:
        spec = importlib.util.spec_from_file_location(module_name, str(file_path))
        if spec is None or spec.loader is None:
            return None
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod
    except Exception:
        return None


def is_valid_pair(shape: str, color: str) -> bool:
    return color in VALID_BLOCK_PAIRS.get(shape, ())


def normalize_vietnamese(text: str) -> str:
    """Lowercase, strip Vietnamese accents (including d-stroke), collapse spaces/punctuation."""
    if not text:
        return ""
    s = text.strip().replace("đ", "d").replace("Đ", "D")
    s = unicodedata.normalize("NFD", s)
    s = "".join(ch for ch in s if unicodedata.category(ch) != "Mn")
    s = s.lower()
    s = re.sub(r"[^a-z0-9\s]", " ", s)
    s = re.sub(r"\s+", " ", s).strip()
    return s


# Built-in copy of OV5647-calibrated HSV rules (fallback if D:\wrist_seg_v2\postprocess.py unavailable)
def _fallback_classify_hsv_colors(frame_bgr: "np.ndarray") -> "np.ndarray":
    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    hue, sat, val = cv2.split(hsv)
    color = np.zeros(hue.shape, dtype=np.uint8)

    is_red = ((hue <= 15) | (hue >= 155)) & (sat >= 80) & (val >= 40)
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


def compute_homography(calib_px: Any) -> tuple["np.ndarray | None", str | None]:
    """Build 3x3 pixel->table_cm Homography matrix from 4 calibration markers C1..C4."""
    if calib_px is None or np is None:
        return None, None

    ordered_keys = ("C1", "C2", "C3", "C4")
    src_pts: list[list[float]] = []
    dst_pts: list[list[float]] = []

    if isinstance(calib_px, dict):
        # Accept case-insensitive keys C1..C4
        upper_map = {str(k).upper(): v for k, v in calib_px.items()}
        for k in ordered_keys:
            if k not in upper_map:
                return None, f"missing_calib_marker:{k}"
            pt = upper_map[k]
            if not isinstance(pt, (list, tuple)) or len(pt) < 2:
                return None, f"invalid_calib_marker:{k}"
            src_pts.append([float(pt[0]), float(pt[1])])
            dst_pts.append(list(CALIB_TABLE_CM[k]))
    elif isinstance(calib_px, (list, tuple)) and len(calib_px) == 4:
        for k, pt in zip(ordered_keys, calib_px):
            if not isinstance(pt, (list, tuple)) or len(pt) < 2:
                return None, f"invalid_calib_marker:{k}"
            src_pts.append([float(pt[0]), float(pt[1])])
            dst_pts.append(list(CALIB_TABLE_CM[k]))
    else:
        return None, "invalid_calib_px_format"

    src = np.asarray(src_pts, dtype=np.float32)
    dst = np.asarray(dst_pts, dtype=np.float32)

    # Check non-degenerate area (avoid collinear points)
    quad_area = 0.5 * abs(
        (src[1, 0] - src[0, 0]) * (src[2, 1] - src[0, 1])
        - (src[2, 0] - src[0, 0]) * (src[1, 1] - src[0, 1])
    ) + 0.5 * abs(
        (src[2, 0] - src[3, 0]) * (src[1, 1] - src[3, 1])
        - (src[1, 0] - src[3, 0]) * (src[2, 1] - src[3, 1])
    )
    if quad_area < 25.0:
        return None, "degenerate_calib_quad"

    if cv2 is not None:
        H = cv2.getPerspectiveTransform(src, dst)
        return H.astype(np.float64), None

    # Pure-NumPy DLT fallback
    A = []
    b = []
    for (x, y), (u, v) in zip(src_pts, dst_pts):
        A.append([x, y, 1.0, 0.0, 0.0, 0.0, -u * x, -u * y])
        b.append(u)
        A.append([0.0, 0.0, 0.0, x, y, 1.0, -v * x, -v * y])
        b.append(v)
    try:
        sol = np.linalg.solve(np.asarray(A, dtype=np.float64), np.asarray(b, dtype=np.float64))
    except np.linalg.LinAlgError:
        return None, "singular_homography"
    H = np.array(
        [[sol[0], sol[1], sol[2]], [sol[3], sol[4], sol[5]], [sol[6], sol[7], 1.0]],
        dtype=np.float64,
    )
    return H, None


def apply_homography(H: "np.ndarray | None", gx: float, gy: float) -> list[float] | None:
    if H is None or np is None:
        return None
    vec = H @ np.array([float(gx), float(gy), 1.0], dtype=np.float64)
    if abs(vec[2]) < 1e-9:
        return None
    return [round(float(vec[0] / vec[2]), 2), round(float(vec[1] / vec[2]), 2)]


def _simplify_contour_points(contours: list[Any], max_points: int = 36) -> list[list[int]]:
    """Return a clean JSON list of [x, y] contour vertices from the largest contour."""
    if not contours or cv2 is None or np is None:
        return []
    largest = max(contours, key=lambda c: float(cv2.contourArea(c)) if len(c) >= 3 else 0.0)
    if len(largest) < 3:
        return []
    peri = cv2.arcLength(largest, True)
    approx = cv2.approxPolyDP(largest, max(1.0, 0.012 * peri), True)
    pts = approx.reshape(-1, 2)
    if len(pts) > max_points:
        idx = np.linspace(0, len(pts) - 1, max_points, dtype=int)
        pts = pts[idx]
    return [[int(p[0]), int(p[1])] for p in pts]


class VisionEngine:
    """WristSegNet v2 ONNX inference engine with automatic OpenCV-DNN & HSV-contour fallback."""

    def __init__(
        self,
        model_path: Path | None = None,
        vision_dir: Path = DEFAULT_VISION_DIR,
        threads: int = 2,
        default_threshold: float = 0.55,
        default_color_min: float = 0.40,
        default_max_objects: int = 12,
        force_fallback: bool = False,
    ):
        self.vision_dir = Path(vision_dir)
        self.model_path = Path(model_path) if model_path is not None else DEFAULT_VISION_MODEL
        self.threads = max(1, int(threads))
        self.input_w = 320
        self.input_h = 240
        self.default_threshold = float(default_threshold)
        self.default_color_min = float(default_color_min)
        self.default_max_objects = int(default_max_objects)

        self._lock = threading.Lock()
        self._ort_session = None
        self._ort_input_name = None
        self._cv_net = None
        self._postprocess = None
        self.mode = "hsv_contour_fallback"
        self.loaded = False
        self.load_error: str | None = None

        # Load metadata JSON if available
        meta_path = self.model_path.with_suffix(".json")
        if meta_path.is_file():
            try:
                meta = json.loads(meta_path.read_text(encoding="utf-8"))
                if "threshold" in meta:
                    self.default_threshold = float(meta["threshold"])
                if "max_objects" in meta:
                    self.default_max_objects = int(meta["max_objects"])
                if "input_size" in meta and len(meta["input_size"]) == 2:
                    self.input_w = int(meta["input_size"][0])
                    self.input_h = int(meta["input_size"][1])
            except Exception:
                pass

        # Load D:\wrist_seg_v2\postprocess.py if available
        self._postprocess = _load_python_module(
            "wrist_seg_v2_postprocess", self.vision_dir / "postprocess.py"
        )

        if force_fallback:
            self.load_error = "forced_fallback"
            return

        if not self.model_path.is_file():
            self.load_error = f"model_not_found:{self.model_path}"
            return

        if np is None or cv2 is None:
            self.load_error = "missing_numpy_or_cv2"
            return

        # 1) Try onnxruntime first (matches Raspberry Pi 5 runtime)
        if ort is not None:
            try:
                opts = ort.SessionOptions()
                opts.intra_op_num_threads = self.threads
                opts.inter_op_num_threads = 1
                opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
                self._ort_session = ort.InferenceSession(
                    str(self.model_path), sess_options=opts, providers=["CPUExecutionProvider"]
                )
                inp = self._ort_session.get_inputs()[0]
                self._ort_input_name = inp.name
                if len(inp.shape) == 4:
                    self.input_h = int(inp.shape[2])
                    self.input_w = int(inp.shape[3])
                self.mode = "onnx_ort"
                self.loaded = True
                return
            except Exception as exc:
                self.load_error = f"ort_load_failed:{exc}"

        # 2) Try OpenCV DNN ONNX backend (runs real wrist_seg_v2.onnx without onnxruntime!)
        try:
            net = cv2.dnn.readNetFromONNX(str(self.model_path))
            self._cv_net = net
            self.mode = "onnx_cv2_dnn"
            self.loaded = True
            self.load_error = None
            return
        except Exception as exc:
            self.load_error = f"cv2_dnn_load_failed:{exc}"

    def health_info(self) -> dict[str, Any]:
        return {
            "loaded": self.loaded,
            "mode": self.mode,
            "fallback": not self.loaded,
            "model": self.model_path.name,
            "model_path": str(self.model_path) if self.model_path.is_file() else None,
            "postprocess_loaded": self._postprocess is not None,
            "input_size": [self.input_w, self.input_h],
            "threshold": self.default_threshold,
            "color_min": self.default_color_min,
            "max_objects": self.default_max_objects,
            "classes": list(VISION_CLASSES),
            "colors": list(VISION_COLORS),
            "load_error": self.load_error,
        }

    def decode_image(self, payload: dict[str, Any]) -> "np.ndarray":
        if np is None or cv2 is None:
            raise RuntimeError("numpy and opencv-python are required for vision inference")

        b64_data = (
            payload.get("image_b64")
            or payload.get("image_base64")
            or payload.get("image")
        )
        if not b64_data or not isinstance(b64_data, str):
            raise ValueError("Missing 'image_b64' field")

        # Strip optional data URI prefix
        if "," in b64_data and b64_data.lstrip().startswith("data:"):
            b64_data = b64_data.split(",", 1)[1]

        try:
            raw = base64.b64decode(b64_data, validate=False)
        except Exception as exc:
            raise ValueError(f"Invalid base64 image data: {exc}") from exc

        if not raw:
            raise ValueError("Empty image payload")

        encoding = str(payload.get("encoding", "auto")).lower()
        width = int(payload.get("width", self.input_w) or self.input_w)
        height = int(payload.get("height", self.input_h) or self.input_h)

        is_encoded = encoding in ("jpeg_base64", "jpg_base64", "png_base64", "jpeg", "jpg", "png")
        if encoding == "auto":
            # Detect PNG (\x89PNG) or JPEG (\xff\xd8) or BMP (BM) header
            is_encoded = raw.startswith(b"\x89PNG") or raw.startswith(b"\xff\xd8") or raw.startswith(b"BM")

        if is_encoded:
            arr = np.frombuffer(raw, dtype=np.uint8)
            frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if frame is None:
                raise ValueError("Failed to decode PNG/JPEG image bytes")
        elif encoding in ("bgr_base64", "bgr", "rgb_base64", "rgb", "auto"):
            expected = width * height * 3
            if len(raw) != expected:
                # Try cv2.imdecode as last resort
                arr = np.frombuffer(raw, dtype=np.uint8)
                frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                if frame is None:
                    raise ValueError(
                        f"Raw image byte length {len(raw)} does not match {width}x{height}x3 ({expected})"
                    )
            else:
                frame = np.frombuffer(raw, dtype=np.uint8).reshape((height, width, 3)).copy()
                if encoding in ("rgb_base64", "rgb"):
                    frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        else:
            raise ValueError(f"Unsupported encoding: {encoding}")

        if bool(payload.get("flip180", False)):
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        return frame

    def _classify_colors(self, frame_bgr: "np.ndarray") -> "np.ndarray":
        if self._postprocess is not None and hasattr(self._postprocess, "classify_hsv_colors"):
            return self._postprocess.classify_hsv_colors(frame_bgr)
        return _fallback_classify_hsv_colors(frame_bgr)

    def _run_onnx(
        self,
        frame_bgr: "np.ndarray",
        threshold: float,
        color_min: float,
        max_objects: int,
    ) -> tuple[list[tuple[dict[str, Any], list[Any]]], dict[str, float]]:
        if self._postprocess is None:
            raise RuntimeError("postprocess.py not available for ONNX decoding")

        t0 = perf_counter()
        tensor, scale, valid_size = self._postprocess.preprocess_bgr(
            frame_bgr, self.input_w, self.input_h
        )
        t1 = perf_counter()

        with self._lock:
            if self._ort_session is not None:
                scores, boxes, coeffs, protos = self._ort_session.run(
                    None, {self._ort_input_name: tensor}
                )
            elif self._cv_net is not None:
                self._cv_net.setInput(tensor)
                scores, boxes, coeffs, protos = self._cv_net.forward(
                    ["scores", "boxes", "coeffs", "protos"]
                )
            else:
                raise RuntimeError("No ONNX backend loaded")
        t2 = perf_counter()

        objects, decode_ms, color_grip_ms = self._postprocess.decode_and_extract_fast(
            frame_bgr,
            scores,
            boxes,
            coeffs,
            protos,
            scale,
            valid_size,
            threshold=threshold,
            max_objects=max_objects,
            color_min=color_min,
            input_w=self.input_w,
            input_h=self.input_h,
        )
        t3 = perf_counter()
        timing = {
            "preprocess_ms": round((t1 - t0) * 1000.0, 2),
            "model_ms": round((t2 - t1) * 1000.0, 2),
            "decode_ms": round(float(decode_ms), 2),
            "color_grip_ms": round(float(color_grip_ms), 2),
            "total_ms": round((t3 - t0) * 1000.0, 2),
        }
        return objects, timing

    def _run_hsv_fallback(
        self,
        frame_bgr: "np.ndarray",
        threshold: float,
        color_min: float,
        max_objects: int,
    ) -> tuple[list[tuple[dict[str, Any], list[Any]]], dict[str, float]]:
        """Classical HSV + contour fallback calibrated to OV5647 colors and 4 block shapes."""
        t0 = perf_counter()
        h, w = frame_bgr.shape[:2]
        frame_area = float(h * w)
        hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
        color_map = self._classify_colors(frame_bgr)

        # Estimate dominant border background BGR & HSV so white blocks separate from cream/wood tray
        border = np.concatenate(
            [
                frame_bgr[0:6, :, :].reshape(-1, 3),
                frame_bgr[-6:, :, :].reshape(-1, 3),
                frame_bgr[:, 0:6, :].reshape(-1, 3),
                frame_bgr[:, -6:, :].reshape(-1, 3),
            ],
            axis=0,
        )
        bg_bgr = np.median(border, axis=0).astype(np.float32)
        diff_bg = np.linalg.norm(frame_bgr.astype(np.float32) - bg_bgr[None, None, :], axis=2)

        t1 = perf_counter()
        kernel_open = np.ones((3, 3), np.uint8)
        kernel_close = np.ones((5, 5), np.uint8)
        min_area = max(140.0, frame_area * 0.002)
        max_area = frame_area * 0.45

        candidates: list[tuple[dict[str, Any], list[Any]]] = []

        # Color IDs: 1=do, 2=vang, 3=xanh_la, 4=xanh_duong, 5=trang
        for cid in (1, 2, 3, 4, 5):
            if cid == 5:
                # White blocks: low saturation + bright + clearly distinct from cream/wood table bg
                sat = hsv[:, :, 1]
                val = hsv[:, :, 2]
                mask = ((color_map == 5) & (sat <= 35) & (val >= 170) & (diff_bg >= 18.0)).astype(np.uint8)
            else:
                mask = ((color_map == cid) & (diff_bg >= 20.0)).astype(np.uint8)

            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel_open)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel_close)

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                area = float(cv2.contourArea(cnt))
                if area < min_area or area > max_area:
                    continue
                peri = float(cv2.arcLength(cnt, True))
                if peri < 1e-3:
                    continue

                x, y, bw, bh = cv2.boundingRect(cnt)
                if bw < 10 or bh < 10:
                    continue

                approx = cv2.approxPolyDP(cnt, 0.04 * peri, True)
                n_vert = len(approx)
                circularity = (4.0 * math.pi * area) / (peri * peri)
                (_, _), (rw, rh), _ = cv2.minAreaRect(cnt)
                min_side = max(1.0, min(rw, rh))
                max_side = max(rw, rh)
                aspect = max_side / min_side
                rect_extent = area / max(1.0, rw * rh)

                if n_vert == 3 or (n_vert <= 5 and rect_extent < 0.62 and circularity < 0.72):
                    shape = "tam_giac"
                    score = 0.88 if n_vert == 3 else 0.76
                elif n_vert == 4 and rect_extent >= 0.74:
                    if aspect <= 1.28:
                        shape = "vuong"
                        score = 0.90
                    else:
                        shape = "chu_nhat"
                        score = 0.90
                elif circularity >= 0.78 or (n_vert >= 6 and circularity >= 0.70):
                    shape = "tru_tron"
                    score = min(0.94, 0.72 + 0.22 * circularity)
                else:
                    if aspect <= 1.28:
                        shape = "vuong"
                    else:
                        shape = "chu_nhat"
                    score = 0.74

                if score < threshold:
                    continue

                obj_mask = np.zeros((h, w), dtype=np.uint8)
                cv2.drawContours(obj_mask, [cnt], -1, 1, thickness=-1)
                eroded = cv2.erode(obj_mask, kernel_open, borderType=cv2.BORDER_CONSTANT, borderValue=0)
                sample = eroded.astype(bool)
                if int(sample.sum()) < 6:
                    sample = obj_mask.astype(bool)

                votes = np.bincount(color_map[sample], minlength=len(VISION_COLORS))
                best_c = int(votes[1:].argmax()) + 1
                total_px = max(1, int(votes.sum()))
                frac_total = float(votes[best_c]) / total_px
                chosen_color = VISION_COLORS[best_c] if frac_total >= color_min else "unknown"

                padded = np.pad(obj_mask, 1)
                dist = cv2.distanceTransform(padded, cv2.DIST_L2, 3)[1:-1, 1:-1]
                _, _, _, (gx, gy) = cv2.minMaxLoc(dist)

                candidates.append(
                    (
                        {
                            "shape": shape,
                            "score": round(float(score), 3),
                            "color": chosen_color,
                            "color_fraction": round(frac_total, 3),
                            "grip_pixel": [int(gx), int(gy)],
                            "box": [int(x), int(y), int(x + bw), int(y + bh)],
                            "ambiguous": False,
                        },
                        [cnt],
                    )
                )

        candidates.sort(key=lambda item: item[0]["score"], reverse=True)
        candidates = candidates[:max_objects]
        t2 = perf_counter()

        timing = {
            "preprocess_ms": round((t1 - t0) * 1000.0, 2),
            "model_ms": 0.0,
            "decode_ms": round((t2 - t1) * 1000.0, 2),
            "color_grip_ms": 0.0,
            "total_ms": round((t2 - t0) * 1000.0, 2),
        }
        return candidates, timing

    def infer(self, payload: dict[str, Any]) -> dict[str, Any]:
        frame_bgr = self.decode_image(payload)
        frame_h, frame_w = frame_bgr.shape[:2]

        threshold = float(payload.get("threshold", self.default_threshold))
        color_min = float(payload.get("color_min", self.default_color_min))
        max_objects = int(payload.get("max_objects", self.default_max_objects))
        backend_req = str(payload.get("backend", "auto")).lower()

        H, calib_warning = compute_homography(payload.get("calib_px"))

        used_mode = self.mode
        if backend_req == "hsv_fallback":
            raw_objects, timing = self._run_hsv_fallback(frame_bgr, threshold, color_min, max_objects)
            used_mode = "hsv_contour_fallback"
        elif self.loaded and backend_req in ("auto", "onnx"):
            raw_objects, timing = self._run_onnx(frame_bgr, threshold, color_min, max_objects)
        else:
            raw_objects, timing = self._run_hsv_fallback(frame_bgr, threshold, color_min, max_objects)
            used_mode = "hsv_contour_fallback"

        formatted_objects: list[dict[str, Any]] = []
        for idx, (obj, contours) in enumerate(raw_objects):
            shape = str(obj["shape"])
            color = str(obj["color"])
            score = round(float(obj["score"]), 3)
            gx, gy = int(obj["grip_pixel"][0]), int(obj["grip_pixel"][1])
            box = [int(v) for v in obj["box"]]
            valid = is_valid_pair(shape, color)
            target_bin = TARGET_BIN_BY_SHAPE.get(shape, 0)
            table_cm = apply_homography(H, gx, gy)
            contour_px = _simplify_contour_points(contours)

            formatted_objects.append(
                {
                    "id": idx,
                    "shape": shape,
                    "score": score,
                    "conf": score,
                    "color": color,
                    "color_fraction": round(float(obj.get("color_fraction", 0.0)), 3),
                    "valid_pair": valid,
                    "target_bin": target_bin,
                    "grip_pixel": [gx, gy],
                    "center_px": [gx, gy],
                    "box": box,
                    "bbox_px": box,
                    "ambiguous": bool(obj.get("ambiguous", False)),
                    "table_cm": table_cm,
                    "contour_px": contour_px,
                }
            )

        resp: dict[str, Any] = {
            "ok": True,
            "mode": used_mode,
            "frame_id": payload.get("frame_id", 0),
            "timestamp_ms": _now_ms(),
            "frame_size": [frame_w, frame_h],
            "object_count": len(formatted_objects),
            "objects": formatted_objects,
            "timing_ms": timing,
        }
        if "timestamp_ms" in payload:
            resp["client_timestamp_ms"] = payload["timestamp_ms"]
        if calib_warning is not None:
            resp["calib_warning"] = calib_warning
        return resp


class VoiceEngine:
    """VoiceCmdNet v1 ONNX + Vietnamese rule/text parser with strict domain validation."""

    def __init__(
        self,
        model_path: Path | None = None,
        voice_dir: Path = DEFAULT_VOICE_DIR,
        threads: int = 2,
        default_min_conf: float = 0.65,
    ):
        self.voice_dir = Path(voice_dir)
        self.threads = max(1, int(threads))
        self.default_min_conf = float(default_min_conf)
        self.intents = VOICE_INTENTS
        self.shapes = VOICE_SHAPES
        self.colors = VOICE_COLORS

        self._lock = threading.Lock()
        self._ort_session = None
        self._cv_net = None
        self._audio_dsp = _load_python_module(
            "voice_cmd_v1_audio_dsp", self.voice_dir / "audio_dsp.py"
        )

        self.model_path = self._resolve_model_path(model_path)
        self.mode = "rule_fallback"
        self.loaded = False
        self.load_error: str | None = None

        # Precompute exact normalized lookup for all 27 canonical prompts
        self._exact_prompt_map: dict[str, tuple[str, str, str]] = {}
        for intent, shape, color, phrase in RECORDING_PROMPTS:
            self._exact_prompt_map[normalize_vietnamese(phrase)] = (intent, shape, color)

        if self.model_path is None or not self.model_path.is_file():
            self.load_error = "voice_onnx_not_found"
            return

        # Load metadata JSON if available alongside ONNX
        meta_path = self.model_path.with_suffix(".json")
        if meta_path.is_file():
            try:
                meta = json.loads(meta_path.read_text(encoding="utf-8"))
                self.intents = tuple(meta.get("intents", self.intents))
                self.shapes = tuple(meta.get("shapes", self.shapes))
                self.colors = tuple(meta.get("colors", self.colors))
                if "min_confidence" in meta:
                    self.default_min_conf = float(meta["min_confidence"])
            except Exception:
                pass

        # 1) Try onnxruntime first
        if ort is not None:
            try:
                opts = ort.SessionOptions()
                opts.intra_op_num_threads = self.threads
                opts.inter_op_num_threads = 1
                opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
                self._ort_session = ort.InferenceSession(
                    str(self.model_path), sess_options=opts, providers=["CPUExecutionProvider"]
                )
                self.mode = "onnx"
                self.loaded = True
                return
            except Exception as exc:
                self.load_error = f"voice_ort_load_failed:{exc}"

        # 2) Try OpenCV DNN ONNX fallback if available
        if cv2 is not None:
            try:
                net = cv2.dnn.readNetFromONNX(str(self.model_path))
                self._cv_net = net
                self.mode = "onnx_cv2_dnn"
                self.loaded = True
                self.load_error = None
                return
            except Exception as exc:
                self.load_error = f"voice_cv2_load_failed:{exc}"

    def _resolve_model_path(self, explicit: Path | None) -> Path | None:
        if explicit is not None:
            return Path(explicit)
        candidates = [
            self.voice_dir / "runs" / "v1" / "voice_cmd_v1.onnx",
            self.voice_dir / "voice_cmd_v1.onnx",
        ]
        for cand in candidates:
            if cand.is_file():
                return cand
        runs_dir = self.voice_dir / "runs"
        if runs_dir.is_dir():
            matches = sorted(runs_dir.rglob("*.onnx"))
            if matches:
                return matches[0]
        return None

    def health_info(self) -> dict[str, Any]:
        return {
            "loaded": self.loaded,
            "mode": self.mode,
            "fallback": not self.loaded,
            "model": self.model_path.name if self.model_path else "voice_cmd_v1.onnx",
            "model_path": str(self.model_path) if (self.model_path and self.model_path.is_file()) else None,
            "audio_dsp_loaded": self._audio_dsp is not None,
            "sample_rate": SAMPLE_RATE,
            "duration_sec": DURATION_SEC,
            "min_confidence": self.default_min_conf,
            "intents_count": len(self.intents),
            "intents": list(self.intents),
            "load_error": self.load_error,
        }

    @staticmethod
    def validate_prediction(
        intent: str,
        shape: str,
        color: str,
        i_conf: float,
        s_conf: float,
        c_conf: float,
        min_conf: float,
    ) -> dict[str, Any]:
        """Exact domain validation matching D:\\voice_cmd_v1\\pi_voice_live.py and spec section 3.3."""
        if intent not in VOICE_INTENTS:
            intent = "nhieu_nen"
        if shape not in VOICE_SHAPES:
            shape = "none"
        if color not in VOICE_COLORS:
            color = "none"

        note = "ok"
        if intent == "nhieu_nen":
            accepted = False
            shape = "none"
            color = "none"
            note = "ok"
        elif i_conf < min_conf:
            accepted = False
            if intent != "gap_vat":
                shape = "none"
                color = "none"
            note = "low_confidence"
        elif intent == "gap_vat":
            accepted = True
            if shape == "none" and color == "none":
                accepted = False
                note = "missing_target"
            elif shape != "none" and color != "none":
                if not is_valid_pair(shape, color):
                    accepted = False
                    note = f"invalid_pair:{shape}+{color}"
        else:
            accepted = True
            shape = "none"
            color = "none"

        return {
            "accepted": accepted,
            "intent": intent,
            "shape": shape,
            "color": color,
            "target_bin": TARGET_BIN_BY_SHAPE.get(shape, 0) if (accepted and intent == "gap_vat") else 0,
            "confidence": {
                "intent": round(float(i_conf), 3),
                "shape": round(float(s_conf), 3),
                "color": round(float(c_conf), 3),
            },
            "note": note,
        }

    def _extract_shape(self, norm: str) -> tuple[str, float]:
        if re.search(r"\b(?:hinh\s+|khoi\s+)?chu\s+nhat\b", norm):
            return "chu_nhat", 0.96
        if re.search(r"\b(?:hinh\s+|khoi\s+)?tam\s+giac\b", norm):
            return "tam_giac", 0.96
        if re.search(r"\b(?:tru\s+tron|hinh\s+tru|khoi\s+tru|ong\s+tru|hinh\s+tron|tru)\b", norm):
            return "tru_tron", 0.96
        if re.search(r"\b(?:hinh\s+|khoi\s+)?vuong\b", norm):
            return "vuong", 0.96
        return "none", 0.95

    def _extract_color(self, norm: str) -> tuple[str, float]:
        # Multi-word colors MUST be matched before single-word colors
        if re.search(r"\bxanh\s+(?:la|luc|cay)\b", norm):
            return "xanh_la", 0.96
        if re.search(r"\bxanh\s+(?:duong|nuoc\s+bien|bien|da\s+troi|lam)\b", norm):
            return "xanh_duong", 0.96
        if re.search(r"\b(?:mau\s+)?vang\b", norm):
            return "vang", 0.96
        if re.search(r"\b(?:mau\s+)?trang\b", norm):
            return "trang", 0.96
        if re.search(r"\b(?:mau\s+)?do\b", norm):
            return "do", 0.96
        return "none", 0.95

    def parse_text(self, text: str, min_conf: float | None = None) -> dict[str, Any]:
        t0 = perf_counter()
        eff_min_conf = self.default_min_conf if min_conf is None else float(min_conf)
        norm = normalize_vietnamese(text)

        if not norm:
            res = self.validate_prediction("nhieu_nen", "none", "none", 0.95, 0.95, 0.95, eff_min_conf)
            res["timing_ms"] = {"dsp_ms": 0.0, "model_ms": round((perf_counter() - t0) * 1000.0, 2)}
            return res

        # 1) Exact match to any of the 27 canonical prompts (with or without accents)
        if norm in self._exact_prompt_map:
            intent, shape, color = self._exact_prompt_map[norm]
            i_conf = 0.98 if intent != "nhieu_nen" else 0.96
            res = self.validate_prediction(intent, shape, color, i_conf, 0.97, 0.97, eff_min_conf)
            res["timing_ms"] = {"dsp_ms": 0.0, "model_ms": round((perf_counter() - t0) * 1000.0, 2)}
            return res

        # 2) Rule-based intent parser (Vietnamese accented & unaccented)
        intent = "nhieu_nen"
        shape = "none"
        color = "none"
        i_conf, s_conf, c_conf = 0.91, 0.95, 0.95

        # System intents
        if re.search(r"\b(?:dung\s+lai|dung\s+khan\s+cap|dung\s+ngay|ngung\s+lai|estop|stop)\b", norm) or norm == "dung":
            intent, i_conf = "dung_lai", 0.96
        elif re.search(r"\b(?:phan\s+loai|xep\s+loai|tu\s+dong\s+phan\s+loai)\b", norm):
            intent, i_conf = "phan_loai", 0.95
        elif re.search(r"\b(?:ve\s+vi\s+tri\s+goc|ve\s+goc|ve\s+home|ve\s+ban\s+dau|vi\s+tri\s+goc|home)\b", norm):
            intent, i_conf = "ve_goc", 0.95
        # Gripper intents (check before generic motion words)
        elif re.search(r"\b(?:mo\s+kep|nha\s+vat|nha\s+ra|tha\s+vat|tha\s+ra|mo\s+ngam)\b", norm):
            intent, i_conf = "mo_kep", 0.95
        elif re.search(r"\b(?:dong\s+kep|kep\s+lai|kep\s+chat|bop\s+kep|dong\s+ngam)\b", norm):
            intent, i_conf = "dong_kep", 0.95
        # Direct 6-DOF motion intents
        elif re.search(r"\b(?:sang\s+trai|quay\s+trai|xoay\s+trai|re\s+trai|ben\s+trai)\b", norm):
            intent, i_conf = "sang_trai", 0.95
        elif re.search(r"\b(?:sang\s+phai|quay\s+phai|xoay\s+phai|re\s+phai|ben\s+phai)\b", norm):
            intent, i_conf = "sang_phai", 0.95
        elif re.search(r"\b(?:nang\s+tay\s+len|nang\s+len|nang\s+tay|dua\s+len|len\s+cao|nang\s+cao)\b", norm):
            intent, i_conf = "nang_len", 0.95
        elif re.search(r"\b(?:ha\s+tay\s+xuong|ha\s+xuong|ha\s+tay|dua\s+xuong|xuong\s+thap|ha\s+thap)\b", norm):
            intent, i_conf = "ha_xuong", 0.95
        elif re.search(r"\b(?:vuon\s+ra|vuon\s+tay|vuon\s+toi|tien\s+toi|dua\s+ra\s+truoc)\b", norm):
            intent, i_conf = "vuon_ra", 0.95
        elif re.search(r"\b(?:thu\s+tay|thu\s+lai|keo\s+lai|rut\s+lai|lui\s+lai)\b", norm):
            intent, i_conf = "thu_lai", 0.95
        # Pick intent
        elif re.search(r"\b(?:gap|lay|nhat|chon|bat)\b", norm):
            intent = "gap_vat"
            shape, s_conf = self._extract_shape(norm)
            color, c_conf = self._extract_color(norm)
            i_conf = 0.94 if (shape != "none" or color != "none") else 0.85
        # Low-confidence ambiguous single-word fragment (tests conf < 0.65 rejection)
        elif norm in ("trai", "phai", "len", "xuong", "kep"):
            weak_map = {
                "trai": "sang_trai",
                "phai": "sang_phai",
                "len": "nang_len",
                "xuong": "ha_xuong",
                "kep": "dong_kep",
            }
            intent = weak_map[norm]
            i_conf = 0.50

        res = self.validate_prediction(intent, shape, color, i_conf, s_conf, c_conf, eff_min_conf)
        res["timing_ms"] = {"dsp_ms": 0.0, "model_ms": round((perf_counter() - t0) * 1000.0, 2)}
        return res

    def _decode_audio_waveform(self, payload: dict[str, Any], input_type: str) -> "np.ndarray":
        if np is None:
            raise RuntimeError("numpy is required for audio decoding")

        b64_data = (
            payload.get("audio_b64")
            or payload.get("wav_base64")
            or payload.get("pcm16_base64")
        )
        if not b64_data or not isinstance(b64_data, str):
            raise ValueError("Missing audio base64 data ('audio_b64', 'wav_base64', or 'pcm16_base64')")

        try:
            raw = base64.b64decode(b64_data, validate=False)
        except Exception as exc:
            raise ValueError(f"Invalid base64 audio data: {exc}") from exc

        if not raw:
            raise ValueError("Empty audio payload")

        if input_type == "wav_base64" or raw[:4] == b"RIFF":
            with wave.open(io.BytesIO(raw), "rb") as wf:
                ch = wf.getnchannels()
                sr = wf.getframerate()
                sw = wf.getsampwidth()
                if sw != 2:
                    raise ValueError(f"Only 16-bit PCM WAV is supported (got sample width {sw})")
                frames = wf.readframes(wf.getnframes())
            pcm = np.frombuffer(frames, dtype=np.int16).astype(np.float32) / 32768.0
            if ch > 1:
                pcm = pcm.reshape(-1, ch).mean(axis=1)
        else:
            sr = int(payload.get("sample_rate", SAMPLE_RATE) or SAMPLE_RATE)
            if len(raw) % 2 != 0:
                raw = raw[:-1]
            pcm = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0

        if sr != SAMPLE_RATE and len(pcm) > 1:
            new_len = int(round(len(pcm) * SAMPLE_RATE / float(sr)))
            pcm = np.interp(
                np.linspace(0.0, 1.0, new_len, endpoint=False),
                np.linspace(0.0, 1.0, len(pcm), endpoint=False),
                pcm,
            ).astype(np.float32)
        return pcm

    def _run_audio_onnx(self, waveform: "np.ndarray", min_conf: float) -> dict[str, Any]:
        if self._audio_dsp is None:
            raise RuntimeError("audio_dsp.py is required for VoiceCmdNet ONNX feature extraction")
        t0 = perf_counter()
        feat = self._audio_dsp.waveform_to_logmel(waveform)[None, ...]  # (1, 1, 64, 251)
        t1 = perf_counter()

        with self._lock:
            if self._ort_session is not None:
                i_prob, s_prob, c_prob, _ = self._ort_session.run(None, {"log_mel": feat})
            elif self._cv_net is not None:
                self._cv_net.setInput(feat)
                outs = self._cv_net.forward(self._cv_net.getUnconnectedOutLayersNames())
                i_prob, s_prob, c_prob = outs[0], outs[1], outs[2]
            else:
                raise RuntimeError("No voice ONNX session loaded")
        t2 = perf_counter()

        i_idx = int(np.argmax(i_prob[0]))
        s_idx = int(np.argmax(s_prob[0]))
        c_idx = int(np.argmax(c_prob[0]))
        intent = self.intents[i_idx]
        shape = self.shapes[s_idx]
        color = self.colors[c_idx]
        i_conf = float(i_prob[0, i_idx])
        s_conf = float(s_prob[0, s_idx])
        c_conf = float(c_prob[0, c_idx])

        res = self.validate_prediction(intent, shape, color, i_conf, s_conf, c_conf, min_conf)
        res["timing_ms"] = {
            "dsp_ms": round((t1 - t0) * 1000.0, 2),
            "model_ms": round((t2 - t1) * 1000.0, 2),
        }
        return res

    def infer(self, payload: dict[str, Any]) -> dict[str, Any]:
        request_id = payload.get("request_id", "")
        min_conf = float(payload.get("min_conf", self.default_min_conf))

        input_type = payload.get("input_type")
        if not input_type:
            if payload.get("text") is not None:
                input_type = "text"
            elif payload.get("wav_base64") is not None:
                input_type = "wav_base64"
            elif payload.get("pcm16_base64") is not None or payload.get("audio_b64") is not None:
                input_type = "pcm16_base64"
            else:
                raise ValueError("Provide 'text', 'wav_base64', 'pcm16_base64', or 'audio_b64'")
        input_type = str(input_type).lower()

        if input_type == "text":
            text = str(payload.get("text") or "")
            res = self.parse_text(text, min_conf=min_conf)
            # Optional explicit confidence override check? No—rule parser handles real confidences.
            used_mode = "rule_fallback"
        elif input_type in ("wav_base64", "pcm16_base64"):
            waveform = self._decode_audio_waveform(payload, input_type)
            rms = float(np.sqrt(np.mean(waveform ** 2))) if len(waveform) > 0 else 0.0
            if self.loaded:
                res = self._run_audio_onnx(waveform, min_conf=min_conf)
                used_mode = self.mode
            elif payload.get("text"):
                # Optional paired text hint for Unity simulation when voice ONNX is not yet exported
                t0 = perf_counter()
                if self._audio_dsp is not None:
                    _ = self._audio_dsp.waveform_to_logmel(waveform)
                dsp_ms = round((perf_counter() - t0) * 1000.0, 2)
                res = self.parse_text(str(payload["text"]), min_conf=min_conf)
                res["timing_ms"]["dsp_ms"] = dsp_ms
                used_mode = "rule_fallback"
            else:
                # Fail safely when audio is provided without voice_cmd_v1.onnx
                t0 = perf_counter()
                if self._audio_dsp is not None:
                    _ = self._audio_dsp.waveform_to_logmel(waveform)
                dsp_ms = round((perf_counter() - t0) * 1000.0, 2)
                res = {
                    "accepted": False,
                    "intent": "nhieu_nen",
                    "shape": "none",
                    "color": "none",
                    "target_bin": 0,
                    "confidence": {"intent": 0.0, "shape": 0.0, "color": 0.0},
                    "note": "voice_onnx_not_loaded",
                    "timing_ms": {"dsp_ms": dsp_ms, "model_ms": 0.0},
                }
                used_mode = "rule_fallback"
            res["audio_rms"] = round(rms, 4)
        else:
            raise ValueError(f"Unsupported input_type: {input_type}")

        out = {
            "ok": True,
            "request_id": request_id,
            "timestamp_ms": _now_ms(),
            "mode": used_mode,
        }
        out.update(res)
        return out


class UnityAIBridgeServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(
        self,
        server_address: tuple[str, int],
        vision_engine: VisionEngine,
        voice_engine: VoiceEngine,
        verbose: bool = True,
    ):
        self.vision_engine = vision_engine
        self.voice_engine = voice_engine
        self.verbose = verbose
        super().__init__(server_address, BridgeRequestHandler)


class BridgeRequestHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, format: str, *args: Any) -> None:
        if getattr(self.server, "verbose", True):
            super().log_message(format, *args)

    def _send_json(self, status: int, data: dict[str, Any]) -> None:
        body = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Connection", "close")
        self.end_headers()
        self.wfile.write(body)

    def _read_json_body(self) -> dict[str, Any]:
        length = int(self.headers.get("Content-Length", "0") or "0")
        if length <= 0:
            return {}
        if length > 25 * 1024 * 1024:
            raise ValueError("Payload exceeds 25 MB limit")
        raw = self.rfile.read(length)
        try:
            obj = json.loads(raw.decode("utf-8"))
        except Exception as exc:
            raise ValueError(f"Invalid JSON body: {exc}") from exc
        if not isinstance(obj, dict):
            raise ValueError("JSON root must be an object")
        return obj

    def do_OPTIONS(self) -> None:
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Content-Length", "0")
        self.send_header("Connection", "close")
        self.end_headers()

    def do_GET(self) -> None:
        path = urlparse(self.path).path.rstrip("/") or "/"
        if path in ("/", "/health"):
            srv: UnityAIBridgeServer = self.server  # type: ignore[assignment]
            self._send_json(
                200,
                {
                    "ok": True,
                    "bridge_version": BRIDGE_VERSION,
                    "timestamp_ms": _now_ms(),
                    "vision": srv.vision_engine.health_info(),
                    "voice": srv.voice_engine.health_info(),
                },
            )
            return
        self._send_json(404, {"ok": False, "error": "not_found", "path": path})

    def do_POST(self) -> None:
        path = urlparse(self.path).path.rstrip("/")
        srv: UnityAIBridgeServer = self.server  # type: ignore[assignment]

        try:
            payload = self._read_json_body()
        except ValueError as exc:
            self._send_json(400, {"ok": False, "error": "bad_request", "message": str(exc)})
            return

        if path == "/vision/infer":
            try:
                result = srv.vision_engine.infer(payload)
                self._send_json(200, result)
            except ValueError as exc:
                self._send_json(400, {"ok": False, "error": "invalid_vision_request", "message": str(exc)})
            except Exception as exc:
                self._send_json(500, {"ok": False, "error": "vision_infer_failed", "message": str(exc)})
            return

        if path in ("/voice/infer", "/voice/parse_text"):
            if path == "/voice/parse_text" and "input_type" not in payload:
                payload["input_type"] = "text"
            try:
                result = srv.voice_engine.infer(payload)
                self._send_json(200, result)
            except ValueError as exc:
                self._send_json(400, {"ok": False, "error": "invalid_voice_request", "message": str(exc)})
            except Exception as exc:
                self._send_json(500, {"ok": False, "error": "voice_infer_failed", "message": str(exc)})
            return

        self._send_json(404, {"ok": False, "error": "not_found", "path": path})


def create_server(
    host: str = DEFAULT_HOST,
    port: int = DEFAULT_PORT,
    vision_model: Path | None = None,
    voice_model: Path | None = None,
    vision_dir: Path = DEFAULT_VISION_DIR,
    voice_dir: Path = DEFAULT_VOICE_DIR,
    threads: int = 2,
    threshold: float = 0.55,
    min_conf: float = 0.65,
    force_vision_fallback: bool = False,
    verbose: bool = True,
) -> UnityAIBridgeServer:
    if cv2 is not None:
        cv2.setNumThreads(1)
    vision_engine = VisionEngine(
        model_path=vision_model,
        vision_dir=vision_dir,
        threads=threads,
        default_threshold=threshold,
        force_fallback=force_vision_fallback,
    )
    voice_engine = VoiceEngine(
        model_path=voice_model,
        voice_dir=voice_dir,
        threads=threads,
        default_min_conf=min_conf,
    )
    return UnityAIBridgeServer((host, port), vision_engine, voice_engine, verbose=verbose)


def main() -> None:
    parser = argparse.ArgumentParser(description="Local HTTP AI Bridge for Unity 6 6-DOF Robot Simulation")
    parser.add_argument("--host", default=DEFAULT_HOST)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--vision-model", type=Path, default=DEFAULT_VISION_MODEL)
    parser.add_argument("--voice-model", type=Path, default=None)
    parser.add_argument("--vision-dir", type=Path, default=DEFAULT_VISION_DIR)
    parser.add_argument("--voice-dir", type=Path, default=DEFAULT_VOICE_DIR)
    parser.add_argument("--threads", type=int, default=2)
    parser.add_argument("--threshold", type=float, default=0.55)
    parser.add_argument("--min-conf", type=float, default=0.65)
    parser.add_argument("--force-vision-fallback", action="store_true")
    parser.add_argument("--quiet", action="store_true")
    args = parser.parse_args()

    server = create_server(
        host=args.host,
        port=args.port,
        vision_model=args.vision_model,
        voice_model=args.voice_model,
        vision_dir=args.vision_dir,
        voice_dir=args.voice_dir,
        threads=args.threads,
        threshold=args.threshold,
        min_conf=args.min_conf,
        force_vision_fallback=args.force_vision_fallback,
        verbose=not args.quiet,
    )

    vh = server.vision_engine.health_info()
    ah = server.voice_engine.health_info()
    print(f"[Unity AI Bridge v{BRIDGE_VERSION}] Listening on http://{args.host}:{args.port}", flush=True)
    print(
        f"  Vision: loaded={vh['loaded']} mode={vh['mode']} model={vh['model']} "
        f"postprocess={vh['postprocess_loaded']} thr={vh['threshold']}",
        flush=True,
    )
    print(
        f"  Voice : loaded={ah['loaded']} mode={ah['mode']} model={ah['model']} "
        f"min_conf={ah['min_confidence']} intents={ah['intents_count']}",
        flush=True,
    )
    print("  Endpoints: GET /health | POST /vision/infer | POST /voice/infer | POST /voice/parse_text", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[Unity AI Bridge] Shutting down...", flush=True)
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
