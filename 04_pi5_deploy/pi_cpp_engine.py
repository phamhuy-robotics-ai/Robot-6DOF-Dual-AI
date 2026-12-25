"""Pure C++17 Inference Bridge for Raspberry Pi 5 (Version 2 — ZERO PyTorch, ZERO ONNX Runtime!).

Loads the natively compiled OpenMP C++17 shared libraries (`libwrist_seg_cpp.so` &
`libvoice_cmd_cpp.so`) via Python standard-library `ctypes`, exposing the EXACT SAME
`.run()` and `.predict()` interfaces as `WristONNXDetector` and `VoiceCommandPredictor`.

That lets `pi_web_app.py` switch seamlessly between:
  - Version 1 (Default): `--engine onnx` (`Chay_Web_Robot.sh`)
  - Version 2 (Pure C++17): `--engine cpp` (`Chay_Web_Robot_CPP.sh`)
so both engines can be benchmarked & tested directly on the real 6-DOF robot hardware!
"""

from __future__ import annotations

import ctypes
import os
from pathlib import Path
from time import perf_counter

import numpy as np

from audio_dsp import COLORS, INTENTS, SHAPES, VALID_BLOCK_PAIRS, waveform_to_logmel
from postprocess import decode_and_extract_fast, preprocess_bgr


def _find_shared_lib(filename: str, extra_dirs: list[Path] | None = None) -> Path:
    here = Path(__file__).resolve().parent
    candidates = []
    if extra_dirs:
        for d in extra_dirs:
            candidates.append(Path(d) / filename)
    candidates.extend([
        here / filename,
        here / "09_pure_cpp_ai_v2" / "build" / filename,
        here.parent / "09_pure_cpp_ai_v2" / "build" / filename,
    ])
    for p in candidates:
        if p.is_file():
            return p
    searched = "\n  - ".join(str(p) for p in candidates)
    raise FileNotFoundError(
        f"Missing compiled C++17 library `{filename}`.\n"
        f"Build it first on Pi 5 with:\n  cd ~/robot_ai/robot_6dof/09_pure_cpp_ai_v2 && bash build_pi5.sh\n"
        f"Searched:\n  - {searched}"
    )


class WristCPPDetector:
    """Drop-in Pure C++17 replacement for `WristONNXDetector` (Zero PyTorch / Zero ONNX)."""

    def __init__(
        self,
        wbin_path: Path,
        lib_dir: Path | None = None,
        threads: int = 3,
        threshold: float = 0.55,
        max_objects: int = 12,
    ):
        os.environ.setdefault("OMP_NUM_THREADS", str(max(1, int(threads))))
        lib_path = _find_shared_lib("libwrist_seg_cpp.so", [lib_dir] if lib_dir else None)
        self.lib_path = lib_path
        self.lib = ctypes.CDLL(str(lib_path))
        self.lib.wrist_create.argtypes = [ctypes.c_char_p]
        self.lib.wrist_create.restype = ctypes.c_void_p
        self.lib.wrist_infer.argtypes = [ctypes.c_void_p] + [ctypes.POINTER(ctypes.c_float)] * 5
        self.lib.wrist_infer.restype = ctypes.c_int
        self.lib.wrist_destroy.argtypes = [ctypes.c_void_p]

        self.handle = self.lib.wrist_create(str(wbin_path).encode("utf-8"))
        if not self.handle:
            raise RuntimeError(f"wrist_create failed for {wbin_path}")

        self.input_h = 240
        self.input_w = 320
        self.threshold = float(threshold)
        self.max_objects = int(max_objects)

        # Pre-allocate contiguous output buffers (zero per-frame heap churn!)
        self._scores = np.empty((1, 1500, 4), dtype=np.float32)
        self._boxes = np.empty((1, 1500, 4), dtype=np.float32)
        self._coeffs = np.empty((1, 1500, 16), dtype=np.float32)
        self._protos = np.empty((1, 16, 60, 80), dtype=np.float32)

    def __del__(self):
        h = getattr(self, "handle", None)
        if h and getattr(self, "lib", None):
            try:
                self.lib.wrist_destroy(h)
            except Exception:
                pass
            self.handle = None

    def run(self, frame_bgr: np.ndarray, color_min: float = 0.40):
        t0 = perf_counter()
        tensor, scale, valid_size = preprocess_bgr(frame_bgr, self.input_w, self.input_h)
        tensor = np.ascontiguousarray(tensor, dtype=np.float32)
        t1 = perf_counter()
        rc = self.lib.wrist_infer(
            self.handle,
            tensor.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            self._scores.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            self._boxes.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            self._coeffs.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            self._protos.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        )
        if rc != 0:
            raise RuntimeError(f"wrist_infer C++ returned error code {rc}")
        t2 = perf_counter()
        objects, decode_ms, color_grip_ms = decode_and_extract_fast(
            frame_bgr,
            self._scores,
            self._boxes,
            self._coeffs,
            self._protos,
            scale,
            valid_size,
            threshold=self.threshold,
            max_objects=self.max_objects,
            color_min=color_min,
            input_w=self.input_w,
            input_h=self.input_h,
        )
        t3 = perf_counter()
        stages = {
            "preprocess_ms": (t1 - t0) * 1000.0,
            "model_ms": (t2 - t1) * 1000.0,
            "decode_ms": decode_ms,
            "color_grip_ms": color_grip_ms,
            "total_ms": (t3 - t0) * 1000.0,
        }
        return objects, stages


class VoiceCPPPredictor:
    """Drop-in Pure C++17 replacement for `VoiceCommandPredictor` (Zero PyTorch / Zero ONNX)."""

    def __init__(
        self,
        wbin_path: Path,
        lib_dir: Path | None = None,
        threads: int = 2,
        min_conf: float = 0.65,
        meta: dict | None = None,
    ):
        os.environ.setdefault("OMP_NUM_THREADS", str(max(1, int(threads))))
        lib_path = _find_shared_lib("libvoice_cmd_cpp.so", [lib_dir] if lib_dir else None)
        self.lib_path = lib_path
        self.lib = ctypes.CDLL(str(lib_path))
        self.lib.voice_create.argtypes = [ctypes.c_char_p]
        self.lib.voice_create.restype = ctypes.c_void_p
        self.lib.voice_infer.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_float),
            ctypes.c_int,
            ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_float),
            ctypes.POINTER(ctypes.c_float),
        ]
        self.lib.voice_infer.restype = ctypes.c_int
        self.lib.voice_destroy.argtypes = [ctypes.c_void_p]

        self.handle = self.lib.voice_create(str(wbin_path).encode("utf-8"))
        if not self.handle:
            raise RuntimeError(f"voice_create failed for {wbin_path}")

        self.min_conf = float(min_conf)
        meta = meta or {}
        self.intents = tuple(meta.get("intents", INTENTS))
        self.shapes = tuple(meta.get("shapes", SHAPES))
        self.colors = tuple(meta.get("colors", COLORS))

        self._p_int = np.empty(len(self.intents), dtype=np.float32)
        self._p_shp = np.empty(len(self.shapes), dtype=np.float32)
        self._p_col = np.empty(len(self.colors), dtype=np.float32)

    def __del__(self):
        h = getattr(self, "handle", None)
        if h and getattr(self, "lib", None):
            try:
                self.lib.voice_destroy(h)
            except Exception:
                pass
            self.handle = None

    def predict(self, waveform: np.ndarray) -> dict:
        t0 = perf_counter()
        feat = np.ascontiguousarray(waveform_to_logmel(waveform), dtype=np.float32)  # (1, 64, T)
        T = int(feat.shape[-1])
        t1 = perf_counter()
        rc = self.lib.voice_infer(
            self.handle,
            feat.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            T,
            self._p_int.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            self._p_shp.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            self._p_col.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
        )
        if rc != 0:
            raise RuntimeError(f"voice_infer C++ returned error code {rc}")
        t2 = perf_counter()

        i_idx = int(np.argmax(self._p_int))
        s_idx = int(np.argmax(self._p_shp))
        c_idx = int(np.argmax(self._p_col))

        intent = self.intents[i_idx]
        shape = self.shapes[s_idx]
        color = self.colors[c_idx]
        i_conf = float(self._p_int[i_idx])
        s_conf = float(self._p_shp[s_idx])
        c_conf = float(self._p_col[c_idx])

        accepted = i_conf >= self.min_conf and intent != "nhieu_nen"
        note = "ok"
        if intent == "gap_vat":
            if shape == "none" and color == "none":
                accepted = False
                note = "missing_target"
            elif shape != "none" and color != "none":
                if color not in VALID_BLOCK_PAIRS.get(shape, ()):
                    accepted = False
                    note = f"invalid_pair:{shape}+{color}"
        else:
            shape, color = "none", "none"

        return {
            "accepted": accepted,
            "intent": intent,
            "shape": shape,
            "color": color,
            "confidence": {
                "intent": round(i_conf, 3),
                "shape": round(s_conf, 3),
                "color": round(c_conf, 3),
            },
            "note": note,
            "dsp_ms": round((t1 - t0) * 1000.0, 2),
            "model_ms": round((t2 - t1) * 1000.0, 2),
        }
