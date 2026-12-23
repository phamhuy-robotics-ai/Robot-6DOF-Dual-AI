"""Live camera & continuous 24-30 FPS wrist-camera inference on Raspberry Pi 5 (ONNX Runtime).

Optimizations for Raspberry Pi 5:
- Dedicated camera capture thread (`LatestFrame`) so AI never stalls waiting for VSync.
- Dedicated display loop when GUI preview is enabled so VNC rendering doesn't block AI inference.
- 160x120 mask/color/grip post-processing (~1 ms even with 8 blocks).
- Default `--threads 3` leaves 1 Cortex-A76 core free for Picamera2 + TigerVNC.
"""

from __future__ import annotations

import argparse
from collections import deque
import json
from pathlib import Path
from threading import Condition, Event, Thread
from time import perf_counter

import cv2
import numpy as np
import onnxruntime as ort

from postprocess import CLASS_BGR, decode_and_extract_fast, preprocess_bgr


WINDOW = "WristSegNet ONNX | Q: quit"


class LatestFrame:
    """Continuously grabs the newest camera buffer on a background thread."""

    def __init__(self, camera, flip180: bool = True):
        self.camera = camera
        self.flip180 = flip180
        self.cond = Condition()
        self.frame = None
        self.seq = 0
        self.closed = False
        self.error = None
        self.thread = Thread(target=self._loop, name="picam-reader", daemon=True)

    def _loop(self):
        try:
            while not self.closed:
                arr = self.camera.capture_array()
                if self.flip180:
                    arr = cv2.rotate(arr, cv2.ROTATE_180)
                with self.cond:
                    self.frame = arr
                    self.seq += 1
                    self.cond.notify_all()
        except Exception as exc:
            with self.cond:
                self.error = exc
                self.cond.notify_all()

    def get_next(self, last_seq: int):
        with self.cond:
            if not self.cond.wait_for(lambda: self.seq != last_seq or self.error is not None or self.closed, timeout=3.0):
                raise TimeoutError("Camera did not deliver a frame within 3s.")
            if self.error is not None:
                raise RuntimeError("Camera capture failed") from self.error
            return self.seq, self.frame

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *_):
        self.closed = True
        with self.cond:
            self.cond.notify_all()
        self.thread.join(timeout=1.5)


def paint(frame: np.ndarray, objects, caption: str):
    view = frame.copy()
    if objects:
        overlay = view.copy()
        for obj, contours in objects:
            if contours:
                cv2.fillPoly(overlay, contours, CLASS_BGR[obj["shape"]])
        cv2.addWeighted(view, 0.76, overlay, 0.24, 0, dst=view)
    for idx, (obj, contours) in enumerate(objects):
        bgr = CLASS_BGR[obj["shape"]]
        if contours:
            cv2.drawContours(view, contours, -1, bgr, 2, lineType=cv2.LINE_AA)
        gx, gy = obj["grip_pixel"]
        # Draw narrow-axis grasp alignment line computed via minAreaRect
        if "grasp_angle_deg" in obj and obj.get("aspect_ratio", 1.0) >= 1.18:
            ang_rad = np.deg2rad(float(obj["grasp_angle_deg"]))
            dx = int(round(16.0 * np.cos(ang_rad)))
            dy = int(round(16.0 * np.sin(ang_rad)))
            line_col = (0, 180, 255) if obj.get("lying_horizontal") else (255, 255, 0)
            cv2.line(view, (gx - dx, gy - dy), (gx + dx, gy + dy), line_col, 2, lineType=cv2.LINE_AA)
        cv2.circle(view, (gx, gy), 4, (0, 0, 255), -1, lineType=cv2.LINE_AA)
        label = f"{obj['shape']} {obj['score']:.2f} | {obj['color']}"
        if obj.get("lying_horizontal"):
            label += " [NGANG]"
        if obj["ambiguous"]:
            label += " ?"
        origin = (min(gx + 6, max(0, view.shape[1] - 250)),
                  max(36, min(gy + 16 * (idx % 3) - 6, view.shape[0] - 6)))
        cv2.putText(view, label, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(view, label, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.rectangle(view, (0, 0), (view.shape[1], 30), (24, 24, 24), -1)
    cv2.putText(view, caption, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
    return view


class WristONNXDetector:
    def __init__(self, onnx_path: Path, threads: int = 3, threshold: float = 0.55, max_objects: int = 12):
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = threads
        opts.inter_op_num_threads = 1
        opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        self.session = ort.InferenceSession(str(onnx_path), sess_options=opts, providers=["CPUExecutionProvider"])
        self.input_name = self.session.get_inputs()[0].name
        _, _, h, w = self.session.get_inputs()[0].shape
        self.input_h, self.input_w = int(h), int(w)
        self.threshold = threshold
        self.max_objects = max_objects

    def run(self, frame_bgr: np.ndarray, color_min: float = 0.40):
        t0 = perf_counter()
        tensor, scale, valid_size = preprocess_bgr(frame_bgr, self.input_w, self.input_h)
        t1 = perf_counter()
        scores, boxes, coeffs, protos = self.session.run(None, {self.input_name: tensor})
        t2 = perf_counter()
        objects, decode_ms, color_grip_ms = decode_and_extract_fast(
            frame_bgr, scores, boxes, coeffs, protos, scale, valid_size,
            threshold=self.threshold, max_objects=self.max_objects,
            color_min=color_min, input_w=self.input_w, input_h=self.input_h,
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


def run_camera(detector: WristONNXDetector, args):
    from picamera2 import Picamera2

    timings = deque(maxlen=3600)
    latest_ui = deque(maxlen=1)
    stop_event = Event()
    state = {"frames": 0, "started": 0.0, "elapsed": 0.0}

    def ai_worker(stream: LatestFrame):
        seq = 0
        for _ in range(8):
            if stop_event.is_set():
                return
            seq, frm = stream.get_next(seq)
            detector.run(frm, args.color_min)

        started = report_at = perf_counter()
        state["started"] = started
        frames = report_frames = 0
        fps = 0.0
        try:
            while not stop_event.is_set() and (args.seconds is None or perf_counter() - started < args.seconds):
                seq, frm = stream.get_next(seq)
                objects, stages = detector.run(frm, args.color_min)
                timings.append(stages)
                frames += 1
                report_frames += 1
                now = perf_counter()
                if now - report_at >= 1.0:
                    fps = report_frames / (now - report_at)
                    report_at, report_frames = now, 0
                    colors_str = ", ".join(f"{o['shape']}:{o['color']}" for o, _ in objects)
                    extra = f" [{colors_str}]" if colors_str else ""
                    print(
                        f"{fps:.1f} AI FPS | total {stages['total_ms']:.1f}ms (net {stages['model_ms']:.1f}ms, post {stages['decode_ms']+stages['color_grip_ms']:.1f}ms) | {len(objects)} objs{extra}",
                        flush=True,
                    )
                if not args.headless:
                    caption = f"AI {fps:.1f} FPS | {stages['total_ms']:.1f}ms | {len(objects)} blocks | Q: quit"
                    latest_ui.append((seq, frm, objects, caption))
        finally:
            state["frames"] = frames
            state["elapsed"] = max(perf_counter() - started, 1e-6)
            stop_event.set()

    with Picamera2() as camera:
        config = camera.create_video_configuration(
            main={"size": (args.cam_w, args.cam_h), "format": "RGB888"},
            controls={"FrameRate": args.camera_fps},
            buffer_count=4,
            queue=False,
        )
        camera.configure(config)
        camera.start()

        with LatestFrame(camera, flip180=not args.no_flip) as stream:
            if args.headless:
                try:
                    ai_worker(stream)
                except KeyboardInterrupt:
                    stop_event.set()
            else:
                worker = Thread(target=ai_worker, args=(stream,), name="ai-worker", daemon=True)
                worker.start()
                cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
                shown_seq = -1
                try:
                    while not stop_event.is_set():
                        if latest_ui:
                            seq, frm, objects, caption = latest_ui[0]
                            if seq != shown_seq:
                                cv2.imshow(WINDOW, paint(frm, objects, caption))
                                shown_seq = seq
                        if cv2.waitKey(8) & 0xFF in (ord("q"), 27):
                            stop_event.set()
                            break
                except KeyboardInterrupt:
                    stop_event.set()
                finally:
                    stop_event.set()
                    worker.join(timeout=2.0)
                    cv2.destroyAllWindows()

    frames = state["frames"]
    elapsed = max(state["elapsed"], 1e-6)
    summary = {
        "frames": frames,
        "seconds": round(elapsed, 2),
        "camera_fps_target": args.camera_fps,
        "ai_fps": round(frames / elapsed, 2),
        "p50_ms": {k: round(float(np.percentile([r[k] for r in timings], 50)), 2) for k in timings[0]} if timings else {},
        "p95_ms": {k: round(float(np.percentile([r[k] for r in timings], 95)), 2) for k in timings[0]} if timings else {},
    }
    print(json.dumps(summary, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=Path(__file__).with_name("wrist_seg_v2.onnx"))
    parser.add_argument("--threshold", type=float)
    parser.add_argument("--max-objects", type=int, default=12)
    parser.add_argument("--color-min", type=float, default=0.40)
    parser.add_argument("--threads", type=int, default=2)
    parser.add_argument("--cam-w", type=int, default=640)
    parser.add_argument("--cam-h", type=int, default=480)
    parser.add_argument("--camera-fps", type=float, default=35.0)
    parser.add_argument("--no-flip", action="store_true", help="Tắt xoay 180 độ nếu gắn camera đúng chiều")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--seconds", type=float)
    parser.add_argument("--image", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()

    meta_path = args.model.with_suffix(".json")
    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.is_file() else {}
    threshold = args.threshold if args.threshold is not None else meta.get("threshold", 0.55)

    cv2.setNumThreads(1)
    detector = WristONNXDetector(args.model, threads=args.threads, threshold=threshold, max_objects=args.max_objects)
    print(f"Loaded {args.model.name} | input {detector.input_w}x{detector.input_h} | thr={threshold} | threads={args.threads}", flush=True)

    if args.image is not None:
        frame = cv2.imread(str(args.image))
        if frame is None:
            raise FileNotFoundError(args.image)
        objects, stages = detector.run(frame, args.color_min)
        print(json.dumps({"stages_ms": {k: round(v, 2) for k, v in stages.items()},
                          "objects": [o for o, _ in objects]}, indent=2))
        if args.output is not None:
            view = paint(frame, objects, f"{stages['total_ms']:.1f}ms | {len(objects)} blocks")
            cv2.imwrite(str(args.output), view)
        return

    run_camera(detector, args)


if __name__ == "__main__":
    main()
