"""All-in-One Web Control Station for 6-DOF Dual-AI Robot Arm on Raspberry Pi 5.

Zero extra pip dependencies (uses Python stdlib ThreadingHTTPServer + existing Pi 5 venv).
Combines:
  - Live MJPEG Camera + WristSegNet v2 ONNX (~25 FPS) + Tray ROI overlay
  - Offline Vietnamese Voice AI (VoiceCmdNet v1 ONNX, Push-to-Talk & Auto-VAD)
  - Offline Vietnamese Speaker Feedback (MAX98357A via aplay)
  - 6-DOF Manual Control, Speed, Gripper, AI Visual Tracking, Autonomous Pick & Sort All
  - Step-by-Step Interactive Calibration (click C1..C4 on live video, save robot_calib.json)
  - Hardware Diagnostics (per-joint safe test, speaker test, mic test, raw STM32 console)

Usage on Raspberry Pi 5:
    cd ~/robot_ai/robot_6dof
    ~/robot_ai/wrist_seg_v2/.venv/bin/python3 pi_web_app.py --port /dev/ttyAMA0 --speed 3 --http-port 8080

Then open on Laptop / Phone / Pi Browser:
    http://<IP-Pi-5>:8080   (e.g. http://192.168.137.2:8080 or http://HuyPham.local:8080)

Demo / Dry-run on Windows or without hardware:
    python pi_web_app.py --demo --no-stm32 --no-voice --no-speaker --http-port 8080
"""

from __future__ import annotations

import argparse
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
from pathlib import Path
from queue import Empty, Queue
import secrets
import socket
import subprocess
from threading import Condition, Event, Lock, RLock, Thread
from time import perf_counter, sleep, strftime, time
from urllib.parse import parse_qs, urlparse
import zipfile

import cv2
import numpy as np

from audio_dsp import DURATION_SEC, SAMPLE_RATE
from kinematics_control import (
    DEFAULT_SERVO_NEUTRAL,
    DiscretePIDController,
    KalmanTargetTracker2D,
    execute_quintic_move,
    forward_kinematics_dh,
    inverse_kinematics_6dof,
    plan_trajectory_studio,
)
from pi_record_voice import detect_alsa_mic
from pi_robot_ai import (
    DummySTM32Link,
    INTENT_DISPLAY,
    SpeakerPlayer,
    TrayLockAligner,
    build_detection_roi_polygon,
    detect_intray_fallback_blocks,
    filter_valid_objects,
    find_nearest_calib_anchor,
    interpolate_tray_angles,
    is_edge_drop_circle,
    is_valid_corner_quad,
    plan_feasible_grasp_pose,
    shift_calib_corners,
    wait_until_arrived,
)
from pi_vision_stm32 import SimpleSTM32Link, pick_target
from pi_voice_live import VoiceCommandPredictor
from pi_wrist_live import LatestFrame, WristONNXDetector, paint
try:
    from pi_cpp_engine import VoiceCPPPredictor, WristCPPDetector
except Exception:
    WristCPPDetector = None
    VoiceCPPPredictor = None
from postprocess import COLORS as HSV_COLOR_NAMES, classify_hsv_colors
from qr_gen import qr_to_ascii, qr_to_svg


JOINT_NAMES = (
    "J1 Đế (CH0)",
    "J2 Vai (CH1)",
    "J3 Khuỷu (CH2)",
    "J4 Xoay cổ tay (CH5)",
    "J5 Gập cổ tay (CH10)",
    "J6 Kẹp (CH15)",
)

# Default full 0..180 range for calibration (user can tighten per-joint limits in Tab 3 after calibration)
DEFAULT_JOINT_LIMITS = [
    [0, 180],  # J1 Base (CH0)
    [0, 180],  # J2 Shoulder (CH1)
    [0, 180],  # J3 Elbow (CH2)
    [0, 180],  # J4 Wrist Roll (CH5)
    [0, 180],  # J5 Wrist Pitch (CH10)
    [0, 180],  # J6 Gripper (CH15)
]

SHAPE_VI = {
    "all": "Tất cả",
    "none": "Bất kỳ",
    "vuong": "Vuông",
    "chu_nhat": "Chữ nhật",
    "tam_giac": "Tam giác",
    "tru_tron": "Trụ tròn",
}

COLOR_VI = {
    "all": "Tất cả",
    "none": "Bất kỳ",
    "do": "Đỏ",
    "vang": "Vàng",
    "xanh_la": "Xanh lá",
    "xanh_duong": "Xanh dương",
    "trang": "Trắng",
}


def get_local_ips() -> list[str]:
    ips = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        if ip and ip not in ips:
            ips.append(ip)
    except Exception:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip and not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
    except Exception:
        pass
    return ips or ["127.0.0.1"]


def _corner_has_px(corners: dict, key: str) -> bool:
    c = corners.get(key) if isinstance(corners, dict) else None
    return isinstance(c, dict) and isinstance(c.get("pixel"), (list, tuple)) and len(c["pixel"]) == 2


def _corner_has_angles(corners: dict, key: str) -> bool:
    c = corners.get(key) if isinstance(corners, dict) else None
    return isinstance(c, dict) and isinstance(c.get("angles"), (list, tuple)) and len(c["angles"]) == 6


def _corners_are_crossed(corners: dict) -> bool:
    """Detect if C1-C2-C3-C4 pixels form a self-intersecting bowtie (e.g., Z-order instead of clockwise)."""
    if not all(_corner_has_px(corners, k) for k in ("C1", "C2", "C3", "C4")):
        return False
    pts = [corners[k]["pixel"] for k in ("C1", "C2", "C3", "C4")]

    def cross(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    signs = []
    for i in range(4):
        z = cross(pts[i], pts[(i + 1) % 4], pts[(i + 2) % 4])
        if abs(z) > 1e-3:
            signs.append(1 if z > 0 else -1)
    return bool(signs) and not (all(s > 0 for s in signs) or all(s < 0 for s in signs))


def _corners_have_duplicate_px(corners: dict) -> bool:
    """Detect if any two saved corner pixels are virtually identical (< 25 px apart)."""
    pts = [corners[k]["pixel"] for k in ("C1", "C2", "C3", "C4") if _corner_has_px(corners, k)]
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            dx = float(pts[i][0]) - float(pts[j][0])
            dy = float(pts[i][1]) - float(pts[j][1])
            if (dx * dx + dy * dy) < (25.0 * 25.0):
                return True
    return False


def _corners_j1_swapped(corners: dict) -> bool:
    """Detect if J1 (base) left-right direction of C4->C3 is reversed compared to C1->C2."""
    if not all(_corner_has_angles(corners, k) for k in ("C1", "C2", "C3", "C4")):
        return False
    d_far = float(corners["C1"]["angles"][0]) - float(corners["C2"]["angles"][0])
    d_near = float(corners["C4"]["angles"][0]) - float(corners["C3"]["angles"][0])
    return abs(d_far) >= 8.0 and abs(d_near) >= 8.0 and (d_far * d_near) < 0.0


def _corners_near_limit(corners: dict) -> list[str]:
    """List saved corners where J2 or J5 is jammed near hard mechanical stop (<= 8 deg or >= 172 deg)."""
    flagged = []
    for k in ("C1", "C2", "C3", "C4"):
        if not _corner_has_angles(corners, k):
            continue
        ang = corners[k]["angles"]
        reasons = []
        if int(ang[1]) <= 8 or int(ang[1]) >= 172:
            reasons.append(f"J2={int(ang[1])}°")
        if int(ang[4]) <= 8 or int(ang[4]) >= 172:
            reasons.append(f"J5={int(ang[4])}°")
        if reasons:
            flagged.append(f"{k} ({', '.join(reasons)})")
    return flagged


def _device_label_from_ua(ua: str) -> str:
    u = (ua or "").lower()
    if "iphone" in u:
        return "iPhone"
    if "ipad" in u:
        return "iPad"
    if "android" in u:
        return "Android"
    if "windows" in u:
        return "Windows"
    if "macintosh" in u or "mac os" in u:
        return "Mac"
    if "linux" in u:
        return "Linux / Pi"
    return "Thiết bị khác"


MANIFEST_JSON = json.dumps(
    {
        "name": "Robot 6-DOF Dual-AI Controller",
        "short_name": "Robot 6-DOF",
        "description": "App điều khiển cánh tay Robot 6-DOF Dual-AI (Vision + Voice Offline) qua Wi-Fi / Hotspot",
        "start_url": "/",
        "scope": "/",
        "display": "standalone",
        "orientation": "portrait-primary",
        "background_color": "#f8fafc",
        "theme_color": "#ffffff",
        "icons": [
            {"src": "/icon-192.png", "sizes": "192x192", "type": "image/png", "purpose": "any maskable"},
            {"src": "/icon-512.png", "sizes": "512x512", "type": "image/png", "purpose": "any maskable"},
        ],
    },
    ensure_ascii=False,
).encode("utf-8")

SW_JS = b"""// Minimal installable PWA Service Worker (never caches /api or /video_feed)
self.addEventListener('install', () => self.skipWaiting());
self.addEventListener('activate', (event) => event.waitUntil(self.clients.claim()));
self.addEventListener('fetch', (event) => {
  const url = new URL(event.request.url);
  if (url.pathname.startsWith('/api/') || url.pathname === '/video_feed') {
    return;
  }
  event.respondWith(fetch(event.request));
});
"""


def render_qr_poster_html(urls: list[str], default_url: str, hostname: str) -> bytes:
    opts = "".join(
        f'<option value="{u}"{" selected" if u == default_url else ""}>{u}</option>'
        for u in urls
    )
    html = f"""<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Mã QR Kết Nối • Robot 6-DOF Dual-AI</title>
<style>
  * {{ box-sizing: border-box; margin: 0; padding: 0; }}
  body {{
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    background: #f1f5f9;
    color: #0f172a;
    min-height: 100vh;
    display: flex;
    align-items: center;
    justify-content: center;
    padding: 20px;
  }}
  .poster {{
    background: #ffffff;
    border: 1px solid #cbd5e1;
    border-radius: 20px;
    max-width: 480px;
    width: 100%;
    padding: 28px 24px;
    text-align: center;
    box-shadow: 0 12px 32px rgba(15, 23, 42, 0.08);
  }}
  .tag {{
    display: inline-block;
    font-size: 12px;
    font-weight: 700;
    color: #0369a1;
    background: #e0f2fe;
    padding: 4px 12px;
    border-radius: 99px;
    margin-bottom: 10px;
  }}
  h1 {{ font-size: 22px; margin-bottom: 6px; }}
  p.sub {{ font-size: 14px; color: #475569; margin-bottom: 18px; }}
  .qr-box {{
    display: inline-block;
    padding: 14px;
    background: #fff;
    border: 2px solid #0f172a;
    border-radius: 16px;
    margin-bottom: 16px;
  }}
  .qr-box img {{ width: 250px; height: 250px; display: block; }}
  .url-row {{
    display: flex;
    gap: 8px;
    margin-bottom: 14px;
  }}
  select {{
    flex: 1;
    padding: 10px;
    border-radius: 10px;
    border: 1px solid #cbd5e1;
    font-size: 14px;
    font-family: ui-monospace, Consolas, monospace;
    background: #f8fafc;
  }}
  button, a.btn {{
    display: inline-flex;
    align-items: center;
    justify-content: center;
    gap: 6px;
    padding: 10px 16px;
    border-radius: 10px;
    border: 1px solid #cbd5e1;
    background: #0f172a;
    color: #fff;
    font-weight: 600;
    font-size: 14px;
    text-decoration: none;
    cursor: pointer;
  }}
  button.secondary {{ background: #f8fafc; color: #0f172a; }}
  .steps {{
    text-align: left;
    background: #f8fafc;
    border: 1px solid #e2e8f0;
    border-radius: 12px;
    padding: 14px 16px;
    font-size: 13.5px;
    line-height: 1.65;
    color: #334155;
    margin-bottom: 16px;
  }}
  .actions {{ display: flex; gap: 8px; justify-content: center; flex-wrap: wrap; }}
  @media print {{
    body {{ background: #fff; }}
    .actions, .url-row button {{ display: none; }}
  }}
</style>
</head>
<body>
<div class="poster">
  <div class="tag">ROBOT 6-DOF DUAL-AI • APP ĐIỀU KHIỂN</div>
  <h1>Quét mã QR để kết nối Robot</h1>
  <p class="sub">Chạy trực tiếp trên iPhone, Android &amp; Laptop — không cần cài file APK</p>
  <div class="qr-box">
    <img id="qr-img" src="/api/qr.svg?url={default_url}" alt="QR Code kết nối Robot">
  </div>
  <div class="url-row">
    <select id="url-sel" onchange="updateQR()">{opts}</select>
    <button class="secondary" onclick="copyUrl()">Sao chép</button>
  </div>
  <div class="steps">
    <strong>Hướng dẫn kết nối nhanh (3 bước):</strong><br>
    1. Kết nối điện thoại vào <strong>cùng Wi-Fi / Hotspot</strong> với Robot (<code>{hostname}</code>).<br>
    2. Mở <strong>Camera điện thoại</strong> (hoặc Zalo) quét mã QR ở trên.<br>
    3. Bấm <strong>"Cài thành App / Thêm vào MH chính"</strong> để mở toàn màn hình như ứng dụng thật.
  </div>
  <div class="actions">
    <a class="btn" href="/">Mở App Điều Khiển</a>
    <button class="secondary" onclick="window.print()">In thẻ QR</button>
  </div>
</div>
<script>
function updateQR() {{
  const u = document.getElementById('url-sel').value;
  document.getElementById('qr-img').src = '/api/qr.svg?url=' + encodeURIComponent(u);
}}
function copyUrl() {{
  const u = document.getElementById('url-sel').value;
  navigator.clipboard?.writeText(u).then(() => alert('Đã sao chép: ' + u)).catch(() => prompt('Link:', u));
}}
</script>
</body>
</html>"""
    return html.encode("utf-8")


class RobotWebController:
    """Thread-safe central controller powering the HTTP API and MJPEG stream."""

    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.here = Path(__file__).resolve().parent
        self.calib_path: Path = args.calib
        self.config_path: Path = self.here / "app_config.json"
        self.trajectories_path: Path = self.here / "trajectories.json"
        self.capture_dir: Path = self.here / "captured_dataset"
        self.tcp_trail: deque[list[float]] = deque(maxlen=180)
        self._last_trail_xyz: list[float] | None = None
        self.saved_trajectories: list[dict] = self._load_saved_trajectories()
        self.traj_state: dict = {
            "running": False,
            "name": "",
            "step": 0,
            "total_steps": 0,
            "progress_pct": 0,
            "loop": False,
            "planned_xyz": [],
        }

        # Multi-user auth (Guest mode by default + Admin PIN unlock)
        self.admin_pin: str = str(args.admin_pin).strip() or "1234"
        self.guest_readonly: bool = False
        self.admin_tokens: dict[str, dict] = {}
        self.clients: dict[str, dict] = {}
        if self.config_path.is_file():
            try:
                cfg = json.loads(self.config_path.read_text(encoding="utf-8"))
                if cfg.get("admin_pin") and not args.admin_pin_explicit:
                    self.admin_pin = str(cfg["admin_pin"]).strip()
                self.guest_readonly = bool(cfg.get("guest_readonly", False))
            except Exception:
                pass

        self.stop_event = Event()
        self.abort_event = Event()
        self.ptt_trigger = Event()
        self.state_lock = RLock()
        self.frame_cond = Condition()

        self.logs: deque[str] = deque(maxlen=80)
        self.latest_jpeg: bytes | None = None
        self.frame_seq = 0
        self.latest_objects: list = []
        self.latest_raw_objects: list = []
        self.latest_closeup_objects: list = []
        self.latest_bgr: np.ndarray | None = None
        self._eih_detected_px: list[int] | None = None

        self.cmd_queue: Queue = Queue(maxsize=12)

        # Calibration state (auto-persisted to robot_calib.json on every change)
        self.calib_saved_on_disk = False
        self.calib_unmask_roi = False
        self.calib = self._default_calib()
        if self.calib_path.is_file():
            try:
                loaded = json.loads(self.calib_path.read_text(encoding="utf-8"))
                self.calib.update(loaded)
                # One-time clean migration: disable unstable wrist-tilt Eye-in-Hand by default in favor of
                # 1-Way Anti-Backlash + 1-Click TPS Auto-Correct + 100% Slot-Snap mode.
                if "slot_snap_enabled" not in loaded:
                    self.calib["eye_in_hand_enabled"] = False
                    self.calib["slot_snap_enabled"] = False
                self.calib_saved_on_disk = True
                self.log(f"[CALIB] Đã nạp {self.calib_path.name}")
            except Exception as exc:
                self.log(f"[CALIB] Lỗi đọc {self.calib_path.name}: {exc}")

        self.last_motion_ts = perf_counter()
        self.last_click_ts = 0.0
        self._click_fresh = False
        self._tps_pending_px: list[int] | None = None
        self._last_pick_px: list[int] | None = None
        self._stm32_safety_synced = False
        self.servos_energized = False
        self.idle_off_sec = int(args.idle_off_sec)
        self.grip_relax_deg = 2
        self._grip_seq = 0

        # Academic Control Layer: Kalman 2D + Multi-Mode IBVS (PID / Fuzzy-PID / KSMC) + Quintic + Closed-Loop Retry
        self.kalman_2d = KalmanTargetTracker2D()
        self.pid_ibvs = DiscretePIDController(
            kp=float(args.kp_deg),
            ki=0.004,
            kd=0.005,
            deadband_px=int(args.deadband_px),
            max_step_deg=float(args.max_step_deg),
            mode="fuzzy_pid",
        )
        self.use_quintic: bool = True
        self.closed_loop_retry: bool = True
        self.exp_records: deque[dict] = deque(maxlen=200)
        self.exp_summary = {
            "total": 0,
            "ok_first": 0,
            "ok_retry": 0,
            "unverified": 0,
            "by_shape": {"vuong": 0, "tam_giac": 0, "tru_tron": 0, "chu_nhat": 0},
        }

        self._track_stable_since: float | None = None
        self._track_last_px: tuple[int, int] | None = None
        self._track_anchor_pose: list[int] = [90, 96, 40, 139, 95, int(args.grip_open)]
        self._track_cmd_f: list[float] | None = None
        self._track_err_ema: list[float] = [0.0, 0.0]
        self._track_speed_boosted: bool = False
        self._track_saved_speed: int = int(args.speed)
        self._track_cand_px: tuple[float, float] | None = None
        self._track_cand_hits: int = 0
        self._track_lost_since: float | None = None
        self._track_locked_x: bool = False
        self._track_locked_y: bool = False
        self._eye_in_hand_aligning: bool = False
        self.tray_lock = TrayLockAligner(self.calib_path.with_name("tray_lock_ref.png"))
        self._tray_lock_shift: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._tray_lock_frame_cnt: int = 0
        self._latest_observe_bgr: np.ndarray | None = None
        self._at_observe_since: float | None = None

        # Runtime state snapshot exposed to browser
        self.state = {
            "angles": [90, 90, 90, 90, 90, int(self.calib.get("grip_open", args.grip_open))],
            "joint_limits": [list(pair) for pair in self.calib.get("joint_limits", DEFAULT_JOINT_LIMITS)],
            "idle_off_sec": self.idle_off_sec,
            "idle_remaining_sec": self.idle_off_sec,
            "servos_energized": False,
            "grip_relax_deg": self.grip_relax_deg,
            "speed": int(args.speed),
            "stm32_connected": False,
            "pca_ok": 0,
            "ps2_ok": 0,
            "ps2_armed": 0,
            "moving": 0,
            "camera_ok": False,
            "vision_ok": False,
            "voice_ok": False,
            "speaker_ok": not args.no_speaker,
            "speaker_enabled": not args.no_speaker,
            "mic_device": None,
            "speaker_device": None,
            "voice_mode": args.voice_mode,
            "voice_listening": False,
            "voice_rms": 0.0,
            "voice_trigger_rms": 0.025,
            "voice_banner": "🟢 Tự nghe liên tục ĐANG BẬT — nói lệnh bất cứ lúc nào!",
            "last_voice": None,
            "ai_track": False,
            "track_auto_pick": True,
            "track_lock_pct": 0,
            "busy_task": "",
            "base_dir": int(args.base_dir),
            "target_shape": "all",
            "target_color": "all",
            "threshold": float(args.threshold),
            "flip180": not bool(args.no_flip),
            "fps": 0.0,
            "infer_ms": 0.0,
            "detections": [],
            "clicked_px": [320, 240],
            "note": "Hệ thống đã sẵn sàng",
            "demo_mode": bool(args.demo),
            "ai_engine": str(getattr(args, "engine", "onnx")),
        }

        ai_engine = str(getattr(args, "engine", "onnx")).lower()

        # 1. Vision AI model (Version 1: ONNX Runtime | Version 2: Pure C++17 Zero-PyTorch)
        self.detector = None
        if ai_engine == "cpp":
            wbin_v = getattr(args, "vision_wbin", self.here / "wrist_seg_v2.wbin")
            if WristCPPDetector is not None and wbin_v.is_file():
                try:
                    self.detector = WristCPPDetector(
                        wbin_v,
                        lib_dir=getattr(args, "cpp_lib_dir", None),
                        threads=max(2, int(args.vision_threads)),
                        threshold=args.threshold,
                    )
                    self.state["vision_ok"] = True
                    self.log(f"[VISION C++17 v2] Đã nạp {wbin_v.name} (Pure C++17 / Zero PyTorch / Zero ONNX, thr={args.threshold:.2f})")
                except Exception as exc:
                    self.log(f"[VISION C++17 v2] Lỗi nạp Pure C++17: {exc}")
            else:
                self.log(f"[VISION C++17 v2] Thiếu file {wbin_v} hoặc libwrist_seg_cpp.so")
        elif args.vision_model.is_file():
            try:
                self.detector = WristONNXDetector(
                    args.vision_model, threads=args.vision_threads, threshold=args.threshold
                )
                self.state["vision_ok"] = True
                self.log(f"[VISION ONNX v1] Đã nạp {args.vision_model.name} (threshold={args.threshold:.2f})")
            except Exception as exc:
                self.log(f"[VISION] Không nạp được ONNX: {exc}")
        else:
            self.log(f"[VISION] Không thấy model {args.vision_model}")

        # 2. Voice AI model + Mic (Version 1: ONNX Runtime | Version 2: Pure C++17 Zero-PyTorch)
        self.voice_predictor = None
        self.mic_dev = None
        self.vad_rms = 0.025
        voice_path = getattr(args, "voice_wbin", self.here / "voice_cmd_v1.wbin") if ai_engine == "cpp" else args.voice_model
        if not args.no_voice and voice_path.is_file():
            try:
                meta_path = args.voice_model.with_suffix(".json")
                if not meta_path.is_file():
                    meta_path = voice_path.with_suffix(".json")
                vmeta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.is_file() else {}
                min_conf = args.voice_min_conf if args.voice_min_conf is not None else vmeta.get("min_confidence", 0.65)
                self.vad_rms = args.vad_rms if args.vad_rms is not None else vmeta.get("vad_rms_threshold", 0.025)
                if ai_engine == "cpp":
                    if VoiceCPPPredictor is None:
                        raise RuntimeError("pi_cpp_engine unavailable")
                    self.voice_predictor = VoiceCPPPredictor(
                        voice_path,
                        lib_dir=getattr(args, "cpp_lib_dir", None),
                        threads=max(1, int(args.voice_threads)),
                        min_conf=min_conf,
                        meta=vmeta,
                    )
                    tag = "VOICE C++17 v2"
                else:
                    self.voice_predictor = VoiceCommandPredictor(
                        args.voice_model, threads=args.voice_threads, min_conf=min_conf, meta=vmeta
                    )
                    tag = "VOICE ONNX v1"
                self.mic_dev = args.mic_device or detect_alsa_mic()
                self.state["voice_ok"] = True
                self.state["mic_device"] = self.mic_dev
                self.log(f"[{tag}] Đã nạp {voice_path.name} | mic={self.mic_dev}")
            except Exception as exc:
                self.log(f"[VOICE] Không khởi tạo được Voice AI: {exc}")
        else:
            self.state["voice_banner"] = "Voice AI đang tắt (--no-voice)"

        # 3. Speaker MAX98357A
        self.speaker = SpeakerPlayer(
            clips_dir=args.voice_clips,
            device=args.speaker_device,
            enabled=not args.no_speaker,
        )
        self.state["speaker_device"] = self.speaker.device

        # 4. STM32 UART2 Link
        if args.no_stm32:
            self.link = DummySTM32Link()
            self.state["stm32_connected"] = False
            self.log("[STM32] Chế độ giả lập (--no-stm32)")
        else:
            try:
                self.link = SimpleSTM32Link(args.port, args.baud)
                # Flush first byte after boot if any
                _ = self.link.send("PING")
                self.link.send(f"SPEED {args.speed}")
                st = self.link.get_status()
                self.state["stm32_connected"] = bool(st)
                self._apply_stm32_status(st)
                if self.state["stm32_connected"]:
                    self._stm32_safety_synced = True
                    self.sync_safety_to_stm32()
                self.log(f"[STM32] Đã kết nối {args.port} | pca={st.get('pca', 0)} ps2={st.get('ps2', 0)}")
            except Exception as exc:
                self.link = DummySTM32Link()
                self.state["stm32_connected"] = False
                self.log(f"[STM32] Lỗi mở {args.port} ({exc}) -> chuyển sang chế độ giả lập")

        self._threads: list[Thread] = []

    def _default_calib(self) -> dict:
        return {
            "observe": [90, 90, 90, 90, 90, int(self.args.grip_open)],
            "grip_open": int(self.args.grip_open),
            "grip_close": int(self.args.grip_close),
            "lift_j2_delta": 18,
            "lift_j3_delta": -10,
            "grasp_trim": [0, 0, 0, 0, 0, 0],
            "joint_limits": [list(p) for p in DEFAULT_JOINT_LIMITS],
            "corners": {},
            "extra_points": [],
            "bins": {},
        }

    def clamp_angle(self, idx_1based: int, angle: int) -> int:
        i = max(0, min(5, int(idx_1based) - 1))
        with self.state_lock:
            lo, hi = self.state["joint_limits"][i]
        return max(int(lo), min(int(hi), int(round(angle))))

    _last_idle_poll: float = 0.0

    def _mark_motion(self):
        with self.state_lock:
            self.last_motion_ts = perf_counter()
            self.servos_energized = True
            self.state["servos_energized"] = True
            self.state["idle_remaining_sec"] = self.idle_off_sec

    def sync_safety_to_stm32(self):
        """Push safe per-joint limits and idle watchdog to STM32 (harmless if older firmware)."""
        if not self.state.get("stm32_connected"):
            return
        with self.state_lock:
            limits = [list(p) for p in self.state["joint_limits"]]
            idle_s = int(self.idle_off_sec)
        for j, (lo, hi) in enumerate(limits, 1):
            self.link.send(f"LIMIT {j} {int(lo)} {int(hi)}")
        # Give STM32 +15s margin above Pi watchdog so Pi logs cleanly first
        stm_idle = (idle_s + 15) if idle_s > 0 else 0
        self.link.send(f"IDLEOFF {stm_idle}")

    def update_safety_settings(self, body: dict) -> dict:
        with self.state_lock:
            if "joint_limits" in body and isinstance(body["joint_limits"], list) and len(body["joint_limits"]) == 6:
                cleaned = []
                for pair in body["joint_limits"]:
                    lo = max(0, min(175, int(pair[0])))
                    hi = max(lo + 5, min(180, int(pair[1])))
                    cleaned.append([lo, hi])
                self.state["joint_limits"] = cleaned
                self.calib["joint_limits"] = [list(p) for p in cleaned]
            if "idle_off_sec" in body:
                self.idle_off_sec = max(0, min(600, int(body["idle_off_sec"])))
                self.state["idle_off_sec"] = self.idle_off_sec
                self.last_motion_ts = perf_counter()
            if "grip_relax_deg" in body:
                self.grip_relax_deg = max(0, min(8, int(body["grip_relax_deg"])))
                self.state["grip_relax_deg"] = self.grip_relax_deg
            self.state["note"] = f"Đã cập nhật bảo vệ Servo (Auto-OFF={self.idle_off_sec}s, Nhả kẹp={self.grip_relax_deg}°)"
        self.sync_safety_to_stm32()
        self.log(f"[SAFETY] Cập nhật giới hạn góc & Auto-OFF={self.idle_off_sec}s, grip_relax={self.grip_relax_deg}°")
        return {"ok": True}

    def log(self, msg: str):
        line = f"[{strftime('%H:%M:%S')}] {msg}"
        print(line, flush=True)
        with self.state_lock:
            self.logs.append(line)

    def _load_saved_trajectories(self) -> list[dict]:
        if self.trajectories_path.is_file():
            try:
                data = json.loads(self.trajectories_path.read_text(encoding="utf-8"))
                if isinstance(data, list):
                    return data[:40]
            except Exception:
                pass
        return []

    def _persist_saved_trajectories(self):
        try:
            self.trajectories_path.write_text(
                json.dumps(self.saved_trajectories, indent=2, ensure_ascii=False),
                encoding="utf-8",
            )
        except Exception as exc:
            self.log(f"[TRAJ] Lỗi lưu trajectories.json: {exc}")

    def _kinematic_cfg(self) -> dict:
        """Return effective servo->kinematic neutral mapping for DH FK/IK & 3D Digital Twin."""
        base = dict(DEFAULT_SERVO_NEUTRAL)
        with self.state_lock:
            custom = self.calib.get("twin_neutral")
            if isinstance(custom, dict):
                for k in ("s1_zero", "s2_offset", "s3_zero", "s4_zero", "s5_zero"):
                    if k in custom and custom[k] is not None:
                        try:
                            base[k] = float(custom[k])
                        except Exception:
                            pass
            else:
                # Auto-adapt J3 zero offset when user replaced MG996R with TD-8120MG mounted at high angle (e.g. obs[2] > 115)
                obs = self.calib.get("observe")
                if isinstance(obs, (list, tuple)) and len(obs) >= 5 and float(obs[2]) > 115.0:
                    base["s1_zero"] = float(obs[0])
                    base["s2_offset"] = round(98.0 - float(obs[1]), 1)
                    base["s3_zero"] = round(float(obs[2]) - 92.0, 1)
                    base["s4_zero"] = float(obs[3])
                    base["s5_zero"] = round(float(obs[4]) + 28.0, 1)
        return base

    def _append_tcp_trail(self, tcp_mm: list[float]):
        if not tcp_mm or len(tcp_mm) < 3:
            return
        pt = [round(float(tcp_mm[0]), 1), round(float(tcp_mm[1]), 1), round(float(tcp_mm[2]), 1)]
        if self._last_trail_xyz is not None:
            dx = pt[0] - self._last_trail_xyz[0]
            dy = pt[1] - self._last_trail_xyz[1]
            dz = pt[2] - self._last_trail_xyz[2]
            if (dx * dx + dy * dy + dz * dz) < 6.25:  # >= 2.5 mm movement
                return
        self._last_trail_xyz = pt
        self.tcp_trail.append(pt)

    def _on_live_angles_step(self, wp: list[int]):
        """Callback invoked at ~22 Hz during Quintic moves so Web 3D Digital Twin tracks 1:1 in real time."""
        cfg = self._kinematic_cfg()
        fk = forward_kinematics_dh(wp, cfg=cfg)
        with self.state_lock:
            self.state["angles"] = [int(x) for x in wp[:6]]
            self._append_tcp_trail(fk["tcp_mm"])

    def _apply_stm32_status(self, st: dict):
        if not st:
            return
        need_safety_sync = False
        updated_angles: list[int] | None = None
        with self.state_lock:
            # PS2 joystick motion happens entirely inside STM32 (invisible to Pi commands):
            # treat any reported movement / angle change while PS2 is armed as user activity,
            # otherwise the Pi Auto-OFF watchdog sends OFF and silently DISARMS the PS2 controller!
            prev_angles = list(self.state["angles"])
            new_angles = [st.get(f"s{i + 1}", -1) for i in range(6)]
            angles_changed = any(
                isinstance(v, int) and 0 <= v <= 180 and v != prev_angles[i] for i, v in enumerate(new_angles)
            )
            if int(st.get("moving", 0)) == 1 or (int(st.get("armed", 0)) == 1 and angles_changed):
                self.last_motion_ts = perf_counter()
            if not isinstance(self.link, DummySTM32Link):
                if not self.state["stm32_connected"]:
                    self.state["stm32_connected"] = True
                if not self._stm32_safety_synced:
                    self._stm32_safety_synced = True
                    need_safety_sync = True
            self.state["pca_ok"] = int(st.get("pca", self.state["pca_ok"]))
            self.state["ps2_ok"] = int(st.get("ps2", self.state["ps2_ok"]))
            self.state["ps2_armed"] = int(st.get("armed", self.state["ps2_armed"]))
            self.state["moving"] = int(st.get("moving", 0))
            if "spd" in st:
                self.state["speed"] = int(st["spd"])
            any_on = False
            for i in range(6):
                v = st.get(f"s{i + 1}", -1)
                if isinstance(v, int) and 0 <= v <= 180:
                    self.state["angles"][i] = v
                    any_on = True
            if angles_changed and any_on:
                updated_angles = list(self.state["angles"])
            if self.state["stm32_connected"]:
                self.servos_energized = any_on
                self.state["servos_energized"] = any_on
        if updated_angles is not None:
            fk = forward_kinematics_dh(updated_angles, cfg=self._kinematic_cfg())
            with self.state_lock:
                self._append_tcp_trail(fk["tcp_mm"])
        if need_safety_sync:
            self.sync_safety_to_stm32()

    def sync_stm32(self) -> dict:
        st = self.link.get_status()
        self._apply_stm32_status(st)
        return st

    def _grip_angles(self) -> tuple[int, int]:
        with self.state_lock:
            go = int(self.calib.get("grip_open", self.args.grip_open))
            gc = int(self.calib.get("grip_close", self.args.grip_close))
        return go, gc

    def is_calib_ready(self) -> bool:
        with self.state_lock:
            corners = self.calib.get("corners", {})
            bins = self.calib.get("bins", {})
            return (
                all(_corner_has_px(corners, k) and _corner_has_angles(corners, k) for k in ("C1", "C2", "C3", "C4"))
                and is_valid_corner_quad(corners)
                and not _corners_j1_swapped(corners)
                and len(bins) >= 1
            )

    # ---------- High-level Motion & Safety Commands ----------

    def emergency_stop(self, reason: str = "DỪNG KHẨN CẤP (STOP)"):
        self.abort_event.set()
        with self.state_lock:
            self.state["ai_track"] = False
            self.state["busy_task"] = ""
            self.state["note"] = reason
        self._restore_track_speed()
        self.link.send("STOP")
        self.sync_stm32()
        self.speaker.say("dung_lai", interrupt=True)
        self.log(f"[STOP] {reason}")

    def hold_all_servos(self):
        """Immediately lock/re-energize all 6 servos at their current angles to stop gravity droop."""
        st = self.sync_stm32()
        with self.state_lock:
            angles = list(self.state["angles"])
        for i in range(6):
            v = st.get(f"s{i + 1}", -1)
            if isinstance(v, int) and 0 <= v <= 180:
                angles[i] = v
        safe = [self.clamp_angle(i + 1, int(angles[i])) for i in range(6)]
        self.abort_event.set()
        with self.state_lock:
            self.state["ai_track"] = False
            self.state["angles"] = list(safe)
            self.state["note"] = f"🔒 Đã khóa giữ lực 6 khớp tại {safe}"
        rep = self.link.send("ALL " + " ".join(str(x) for x in safe))
        self._mark_motion()
        self.log(f"[HOLD] Khóa giữ lực 6 khớp {safe} -> {rep}")

    def _restore_track_speed(self):
        self._track_cmd_f = None
        if self._track_speed_boosted:
            self._track_speed_boosted = False
            spd = max(1, min(12, int(self._track_saved_speed)))
            self.link.send(f"SPEED {spd}")
            with self.state_lock:
                self.state["speed"] = spd

    def release_all_servos(self, reason: str = "Đã thả lực toàn bộ 6 servo (OFF)"):
        self.abort_event.set()
        self._restore_track_speed()
        with self.state_lock:
            self.state["ai_track"] = False
            self.state["busy_task"] = ""
            self.servos_energized = False
            self.state["servos_energized"] = False
            self.state["idle_remaining_sec"] = 0
            self.state["note"] = reason
        rep = self.link.send("OFF")
        self.sync_stm32()
        self.log(f"[OFF] {reason} ({rep})")

    def release_single_servo(self, idx_1based: int):
        idx_1based = max(1, min(6, int(idx_1based)))
        rep = self.link.send(f"RELEASE {idx_1based}")
        self.sync_stm32()
        with self.state_lock:
            self.state["note"] = f"Đã thả lực riêng khớp J{idx_1based}"
        self.log(f"[RELEASE] J{idx_1based} -> {rep}")

    def set_speed(self, spd: int):
        spd = max(1, min(12, int(spd)))
        rep = self.link.send(f"SPEED {spd}")
        with self.state_lock:
            self.state["speed"] = spd
            self.state["note"] = f"Tốc độ an toàn = {spd} deg/20ms"
        self.log(f"[SPEED] {spd} -> {rep}")

    def set_single_servo(self, idx_1based: int, angle: int):
        idx_1based = max(1, min(6, int(idx_1based)))
        safe_angle = self.clamp_angle(idx_1based, angle)
        self.abort_event.set()
        with self.state_lock:
            self.state["ai_track"] = False
        rep = self.link.set_servo(idx_1based, safe_angle)
        self._mark_motion()
        with self.state_lock:
            self.state["angles"][idx_1based - 1] = safe_angle
            clamped_note = " (đã khóa giới hạn an toàn)" if safe_angle != int(angle) else ""
            self.state["note"] = f"{JOINT_NAMES[idx_1based - 1]} -> {safe_angle}°{clamped_note}"
        self.log(f"[SERVO] S{idx_1based} -> {safe_angle}° ({rep})")

    def jog_joint(self, idx_1based: int, delta_deg: int):
        idx_1based = max(1, min(6, int(idx_1based)))
        self.abort_event.set()
        with self.state_lock:
            self.state["ai_track"] = False
        st = self.link.get_status()
        raw_cur = st.get(f"s{idx_1based}", -1)
        if isinstance(raw_cur, int) and 0 <= raw_cur <= 180:
            cur_a = raw_cur
        else:
            with self.state_lock:
                cur_a = int(self.state["angles"][idx_1based - 1])
        target_a = self.clamp_angle(idx_1based, cur_a + delta_deg)
        rep = self.link.set_servo(idx_1based, target_a)
        self._mark_motion()
        with self.state_lock:
            self.state["angles"][idx_1based - 1] = target_a
            self.state["note"] = f"J{idx_1based}: {cur_a}° -> {target_a}° ({delta_deg:+d}°)"
        self.log(f"[JOG] J{idx_1based}: {cur_a} -> {target_a} ({delta_deg:+d}) | {rep}")

    def set_all_servos(self, angles: list[int], label: str = "ALL"):
        if len(angles) < 6:
            return
        vals = [self.clamp_angle(i + 1, int(angles[i])) for i in range(6)]
        self.abort_event.set()
        with self.state_lock:
            self.state["ai_track"] = False
        rep = self.link.send("ALL " + " ".join(str(x) for x in vals))
        self._mark_motion()
        with self.state_lock:
            self.state["angles"] = list(vals)
            self.state["note"] = f"{label}: {vals}"
        self.log(f"[{label}] {vals} -> {rep}")

    def _execute_go_home(self):
        """Compact, graceful Quintic return to upright HOME without awkward wrist twist or table scraping."""
        self.abort_event.clear()
        go, _ = self._grip_angles()
        with self.state_lock:
            obs = self.calib.get("observe")
            cur_pose = list(self.state["angles"])
            self.state["ai_track"] = False
            self.state["busy_task"] = "Về tư thế gốc gọn (HOME)"
        self._restore_track_speed()

        # Keep base centered toward workspace & wrist J4 naturally straight (no awkward 50-deg twist!)
        home_j1 = int(obs[0]) if isinstance(obs, (list, tuple)) and len(obs) >= 4 else 90
        home_j4 = int(obs[3]) if isinstance(obs, (list, tuple)) and len(obs) >= 4 else 140
        home_pose = [
            self.clamp_angle(1, home_j1),
            self.clamp_angle(2, 96),
            self.clamp_angle(3, 72),
            self.clamp_angle(4, home_j4),
            self.clamp_angle(5, 92),
            self.clamp_angle(6, go),
        ]

        try:
            # Stage 1: If arm is currently low near the tray, tuck & lift straight up gently first
            if cur_pose[1] < 45:
                tuck_up = [
                    self.clamp_angle(1, cur_pose[0]),
                    self.clamp_angle(2, max(cur_pose[1] + 38, 68)),
                    self.clamp_angle(3, max(cur_pose[2], 62)),
                    home_pose[3],
                    home_pose[4],
                    go,
                ]
                if not self._move_pose_smooth(tuck_up, "Thu tay gọn lên cao...", dwell=0.06, speed_override=2):
                    return

            # Stage 2: Single synchronized Quintic minimum-jerk glide so all 6 joints arrive together smoothly!
            ok = self._move_pose_smooth(home_pose, "🏠 Về tư thế gốc gọn êm (Quintic)...", dwell=0.12, speed_override=2)
            if ok:
                with self.state_lock:
                    self.state["note"] = f"🏠 Đã về tư thế gốc gọn: {home_pose}"
                self.log(f"[HOME] Smooth compact -> {home_pose}")
        finally:
            with self.state_lock:
                self.state["busy_task"] = ""

    def go_home(self, blocking: bool = False):
        self.speaker.say("ve_goc")
        if blocking:
            self._execute_go_home()
        else:
            self.abort_event.set()
            self.enqueue_task({"kind": "go_home"})

    def _move_to_observe_canonical(
        self,
        obs: list[int],
        label: str = "Về tư thế OBSERVE (khử rơ răng 1 chiều)...",
        dwell: float = 0.38,
        keep_track: bool = False,
    ) -> bool:
        """Canonical single-direction anti-backlash homing to OBSERVE.

        Eliminates MG996R directional gear backlash, gravity-sag hysteresis when returning from
        left/right/low bins (J1=0..172, J2=4), and 1-deg Quintic stiction stalls by ALWAYS:
          1) Lifting J2 straight up if currently low (prevents hitting tray or pulling CSI cable),
          2) Moving to a fixed high pre-load anchor (+6 J1, +8 J2 above, +6 J3, +6 J5),
          3) Executing a crisp direct STM32 dynamic stroke down/into OBSERVE on the exact same gear flank.
        """
        if self.abort_event.is_set() or self.stop_event.is_set():
            return False
        safe_obs = [self.clamp_angle(i + 1, int(obs[i])) for i in range(6)]
        with self.state_lock:
            cur_pose = list(self.state["angles"])
            if not keep_track:
                self.state["ai_track"] = False
            self.state["note"] = label

        # Already seated at OBSERVE -> re-send ALL safe_obs cleanly (always re-energizes servos without jumping!)
        if all(abs(cur_pose[i] - safe_obs[i]) <= 3 for i in range(5)):
            self.link.send("ALL " + " ".join(str(x) for x in safe_obs))
            self._mark_motion()
            if not wait_until_arrived(self.link, self.abort_event, timeout=2.0):
                return False
            with self.state_lock:
                self.state["angles"] = list(safe_obs)
            if dwell > 0:
                sleep(dwell)
            return not (self.abort_event.is_set() or self.stop_event.is_set())

        # Strong 1-way anti-backlash preload (+14 J1, +8 J2, +6 J3, +8 J5) guarantees clearing base turret friction
        # & servo deadband whether returning from left bins (J1=159) OR right bins (J1=0)!
        d1 = 14 if safe_obs[0] <= 165 else -14
        d2 = 8 if safe_obs[1] <= 171 else -8
        d3 = 6 if safe_obs[2] <= 173 else -6
        d5 = 8 if safe_obs[4] <= 171 else -8
        pre_obs = [
            self.clamp_angle(1, safe_obs[0] + d1),
            self.clamp_angle(2, safe_obs[1] + d2),
            self.clamp_angle(3, safe_obs[2] + d3),
            safe_obs[3],
            self.clamp_angle(5, safe_obs[4] + d5),
            safe_obs[5],
        ]

        # Stage 1: Only if shoulder is very low (< 26 deg, e.g. down inside tray), lift gently to clear blocks first
        if cur_pose[1] < 26 and safe_obs[1] > 45:
            clear_pose = list(cur_pose)
            clear_pose[1] = self.clamp_angle(2, max(cur_pose[1] + 28, 36))
            clear_pose[5] = safe_obs[5]
            if not self._move_pose_smooth(clear_pose, "Nhấc nhẹ khỏi mặt bàn...", dwell=0.04):
                return False

        # Stage 2: Smooth Quintic arc to pre_obs preload anchor, pause 0.14s to settle momentum cleanly
        if not self._move_pose_smooth(pre_obs, label, dwell=0.14):
            return False

        # Stage 3: Crisp direct STM32 1-way final seat onto OBSERVE (NO slow 1-deg Quintic stiction creep!)
        # Always approaches OBSERVE on the exact same tooth flank with full servo torque!
        self._mark_motion()
        self.link.send("ALL " + " ".join(str(x) for x in safe_obs))
        if not wait_until_arrived(self.link, self.abort_event, timeout=2.5, on_status=self._apply_stm32_status):
            return False
        self._on_live_angles_step(safe_obs)
        self.sync_stm32()
        if dwell > 0:
            sleep(dwell)
        return not (self.abort_event.is_set() or self.stop_event.is_set())

    def _execute_observe_canonical(self, label: str = "OBSERVE (khử rơ răng 1 chiều)"):
        self.abort_event.clear()
        with self.state_lock:
            obs = list(self.calib.get("observe", [90, 90, 90, 90, 90, self.args.grip_open]))
            self.state["busy_task"] = "Về OBSERVE chuẩn"
        try:
            ok = self._move_to_observe_canonical(obs, label=label, dwell=0.32)
            if ok:
                with self.state_lock:
                    self.state["note"] = f"OBSERVE chuẩn (đã khử rơ răng): {obs}"
                self.log(f"[OBSERVE] Canonical anti-backlash -> {obs}")
        finally:
            with self.state_lock:
                self.state["busy_task"] = ""

    def go_observe(self, blocking: bool = False):
        if blocking:
            self._execute_observe_canonical()
        else:
            self.abort_event.set()
            self.enqueue_task({"kind": "observe_canonical", "label": "Về tư thế OBSERVE (khử rơ răng)..."})

    def open_gripper(self):
        go, _ = self._grip_angles()
        self.speaker.say("mo_kep")
        self.set_single_servo(6, go)

    def close_gripper(self):
        go, gc = self._grip_angles()
        self.speaker.say("dong_kep")
        self.set_single_servo(6, gc)
        relax = int(self.grip_relax_deg)
        if relax > 0:
            # Soft-relax MG90S by 2 deg toward open after 0.42s to stop stall heating while keeping grip!
            with self.state_lock:
                self._grip_seq += 1
                my_seq = self._grip_seq
            step_dir = 1 if go >= gc else -1
            target_gc = self.clamp_angle(6, gc)
            relax_angle = self.clamp_angle(6, target_gc + step_dir * relax)
            def _soft_relax():
                sleep(0.42)
                if self.stop_event.is_set():
                    return
                with self.state_lock:
                    if self._grip_seq == my_seq and self.servos_energized and self.state["angles"][5] == target_gc:
                        self.link.set_servo(6, relax_angle)
                        self.state["angles"][5] = relax_angle
                        self.state["note"] = f"Đóng kẹp {target_gc}° -> tự nhả giảm nóng {relax_angle}°"
            Thread(target=_soft_relax, daemon=True).start()

    def send_raw_uart(self, cmd: str) -> str:
        cmd = cmd.strip()
        if not cmd:
            return ""
        rep = self.link.send(cmd)
        self.sync_stm32()
        self.log(f"[RAW] > {cmd}  <-  {rep}")
        return rep

    def enqueue_task(self, payload: dict):
        try:
            self.cmd_queue.put_nowait(payload)
        except Exception:
            self.log("[QUEUE] Hàng đợi lệnh đang đầy, bỏ qua lệnh trùng.")

    # ---------- Autonomous Pick-and-Place & Voice Execution ----------

    def _move_pose_smooth(
        self,
        pose: list[int],
        label: str,
        dwell: float = 0.16,
        speed_override: int | None = None,
    ) -> bool:
        """Move all 6 joints using Quintic Minimum-Jerk trajectory (or linear STM32 ramp) with abort safety."""
        if self.abort_event.is_set() or self.stop_event.is_set():
            return False
        safe_pose = [self.clamp_angle(i + 1, int(pose[i])) for i in range(6)]
        with self.state_lock:
            cur_pose = list(self.state["angles"])
            spd = int(speed_override) if speed_override is not None else int(self.state["speed"])
            use_q = bool(self.use_quintic)
            self.state["note"] = label
        self._mark_motion()
        # If ONLY J6 (gripper) changes, send directly so MG90S closes/opens crisply with full torque
        # instead of creeping slowly through Quintic waypoints and stalling early against the block.
        only_grip_move = all(cur_pose[i] == safe_pose[i] for i in range(5)) and (cur_pose[5] != safe_pose[5])
        if only_grip_move:
            self.link.send("ALL " + " ".join(str(x) for x in safe_pose))
        elif use_q:
            ok = execute_quintic_move(
                self.link,
                cur_pose,
                safe_pose,
                self.abort_event,
                speed_setting=spd,
                on_step=self._on_live_angles_step,
            )
            if not ok:
                return False
        else:
            self.link.send("ALL " + " ".join(str(x) for x in safe_pose))
        if not wait_until_arrived(self.link, self.abort_event, on_status=self._apply_stm32_status):
            return False
        self._on_live_angles_step(safe_pose)
        self.sync_stm32()
        if dwell > 0:
            sleep(dwell)
        return not (self.abort_event.is_set() or self.stop_event.is_set())

    def _sample_stable_target(
        self,
        target_shape: str,
        target_color: str,
        n_samples: int = 5,
        near_px: tuple[int, int] | None = None,
    ) -> dict | None:
        """5-frame temporal median filter on target grip_pixel (optionally locked to exact clicked near_px)."""
        matched: list[dict] = []
        gxs: list[int] = []
        gys: list[int] = []
        for k in range(n_samples):
            with self.state_lock:
                objs_snap = list(self.latest_objects)
            t = None
            if near_px is not None and objs_snap:
                nx, ny = float(near_px[0]), float(near_px[1])
                best_d2 = 95.0 * 95.0
                for o, _ in objs_snap:
                    if target_shape not in ("all", "none") and o.get("shape") != target_shape:
                        continue
                    if target_color not in ("all", "none") and o.get("color") != target_color:
                        continue
                    ox, oy = float(o["grip_pixel"][0]), float(o["grip_pixel"][1])
                    d2 = (ox - nx) ** 2 + (oy - ny) ** 2
                    if d2 < best_d2:
                        best_d2 = d2
                        t = o
                # Relax color/shape filter if slight classification flicker occurred at exact clicked spot
                if t is None:
                    best_d2 = 75.0 * 75.0
                    for o, _ in objs_snap:
                        ox, oy = float(o["grip_pixel"][0]), float(o["grip_pixel"][1])
                        d2 = (ox - nx) ** 2 + (oy - ny) ** 2
                        if d2 < best_d2:
                            best_d2 = d2
                            t = o
            else:
                t = pick_target(objs_snap, target_shape, target_color, 640)
            if t is not None:
                matched.append(t)
                gxs.append(int(t["grip_pixel"][0]))
                gys.append(int(t["grip_pixel"][1]))
            if k + 1 < n_samples:
                sleep(0.03)
        if not matched:
            return None
        best = dict(matched[-1])
        best["grip_pixel"] = [int(round(float(np.median(gxs)))), int(round(float(np.median(gys))))]
        rcxs = [int((m.get("rect_center") or m["grip_pixel"])[0]) for m in matched]
        rcys = [int((m.get("rect_center") or m["grip_pixel"])[1]) for m in matched]
        best["rect_center"] = [int(round(float(np.median(rcxs)))), int(round(float(np.median(rcys))))]
        # Circular median of 180-deg-periodic grasp orientation angle eliminates single-frame minAreaRect jitter
        angs_rad = np.deg2rad([2.0 * float(m.get("grasp_angle_deg", 0.0)) for m in matched])
        ang_med = 0.5 * float(np.degrees(np.arctan2(float(np.median(np.sin(angs_rad))), float(np.median(np.cos(angs_rad))))))
        best["grasp_angle_deg"] = round(ang_med, 1)
        best["aspect_ratio"] = round(float(np.median([float(m.get("aspect_ratio", 1.0)) for m in matched])), 2)
        best["lying_horizontal"] = bool(best["aspect_ratio"] >= 1.25 and abs(best["grasp_angle_deg"]) >= 48.0)
        boxes = [m["box"] for m in matched if isinstance(m.get("box"), (list, tuple)) and len(m["box"]) == 4]
        if boxes:
            b_arr = np.asarray(boxes, dtype=np.float64)
            best["box"] = [int(round(float(np.median(b_arr[:, k])))) for k in range(4)]
        return best

    def _detect_closeup_hsv_block(
        self,
        ref_xy: tuple[int, int],
        target_color: str = "all",
        max_dist_px: float = 290.0,
    ) -> list[int] | None:
        """Close-up HSV colored-block centroid fallback when a block at 5-8 cm is too big for ONNX."""
        with self.state_lock:
            frm = None if self.latest_bgr is None else self.latest_bgr.copy()
        if frm is None:
            return None
        fh, fw = frm.shape[:2]
        small = cv2.resize(frm, (320, 240), interpolation=cv2.INTER_AREA)
        sx_scale = fw / 320.0
        sy_scale = fh / 240.0
        cmap = classify_hsv_colors(small)
        # Supplement with indoor/night-tolerant HSV mask for dark green/blue/red/yellow wooden blocks on white mat
        hsv_s = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        h_s, s_s, v_s = cv2.split(hsv_s)
        non_white_mat = (s_s >= 52) & (v_s >= 26)
        cmap[(cmap == 0) & non_white_mat & ((h_s <= 15) | (h_s >= 155))] = 1
        cmap[(cmap == 0) & non_white_mat & (h_s >= 16) & (h_s <= 37) & (v_s >= 55)] = 2
        cmap[(cmap == 0) & non_white_mat & (h_s >= 38) & (h_s <= 93)] = 3
        cmap[(cmap == 0) & non_white_mat & (h_s >= 94) & (h_s <= 138)] = 4
        # Exclude bottom gripper-jaw strip (bottom ~28 px) & tiny border noise
        cmap[224:, :] = 0
        cmap[:, :8] = 0
        cmap[:, 312:] = 0

        color_map = {"do": 1, "vang": 2, "xanh_la": 3, "xanh_duong": 4}
        wanted_ids = [color_map[target_color]] if target_color in color_map else [1, 2, 3, 4]
        rx, ry = float(ref_xy[0]), float(ref_xy[1])
        kernel = np.ones((5, 5), dtype=np.uint8)
        best = None
        for cid in wanted_ids:
            mask = (cmap == cid).astype(np.uint8) * 255
            if int(np.count_nonzero(mask)) < 220:
                continue
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            n_lbl, lbls, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
            for idx in range(1, n_lbl):
                area = int(stats[idx, cv2.CC_STAT_AREA])
                if area < 240 or area > 42000:
                    continue
                bx, by, bw, bh = (
                    int(stats[idx, cv2.CC_STAT_LEFT]),
                    int(stats[idx, cv2.CC_STAT_TOP]),
                    int(stats[idx, cv2.CC_STAT_WIDTH]),
                    int(stats[idx, cv2.CC_STAT_HEIGHT]),
                )
                # Reject flat printed sorting circles that have big white icon/text inside
                roi_c = cmap[by:by + bh, bx:bx + bw]
                white_frac = float(np.mean(roi_c == 5)) if roi_c.size else 0.0
                if white_frac >= 0.16 and max(bw, bh) >= 60:
                    continue
                cx = float(cents[idx][0]) * sx_scale
                cy = float(cents[idx][1]) * sy_scale
                d = float(np.hypot(cx - rx, cy - ry))
                if d <= max_dist_px:
                    score = d - min(area, 4000) * 0.005
                    if best is None or score < best[0]:
                        best = (score, int(round(cx)), int(round(cy)))
        if best is None:
            return None
        return [best[1], best[2]]

    def _sample_closeup_block(
        self,
        ref_xy: tuple[int, int],
        target_shape: str = "all",
        target_color: str = "all",
        n_samples: int = 4,
        max_dist_px: float = 290.0,
    ) -> tuple[int, int, str] | None:
        """Sample close-up wrist camera target near ref_xy (unfiltered ONNX + HSV close-up fallback)."""
        rx, ry = float(ref_xy[0]), float(ref_xy[1])
        gxs: list[int] = []
        gys: list[int] = []
        src = "ONNX"
        for k in range(n_samples):
            with self.state_lock:
                raw_snap = list(self.latest_closeup_objects)
            cands = []
            for o, _ in raw_snap:
                ox, oy = int(o["grip_pixel"][0]), int(o["grip_pixel"][1])
                if oy > 460:
                    continue
                d = float(np.hypot(ox - rx, oy - ry))
                if d <= max_dist_px:
                    shape_pen = 0.0 if (target_shape == "all" or o["shape"] == target_shape) else 35.0
                    color_pen = 0.0 if (target_color == "all" or o.get("color") == target_color) else 45.0
                    cands.append((d + shape_pen + color_pen, ox, oy))
            if cands:
                cands.sort(key=lambda t: t[0])
                gxs.append(cands[0][1])
                gys.append(cands[0][2])
            if k + 1 < n_samples:
                sleep(0.03)
        if gxs:
            return (int(round(float(np.median(gxs)))), int(round(float(np.median(gys)))), src)

        # Fallback: HSV colored-block centroid when camera is 5-8 cm close (block too large for CNN)
        hsv_xs: list[int] = []
        hsv_ys: list[int] = []
        for k in range(max(2, n_samples - 1)):
            pt = self._detect_closeup_hsv_block(ref_xy, target_color=target_color, max_dist_px=max_dist_px)
            if pt is not None:
                hsv_xs.append(pt[0])
                hsv_ys.append(pt[1])
            if k + 1 < max(2, n_samples - 1):
                sleep(0.03)
        if hsv_xs:
            return (int(round(float(np.median(hsv_xs)))), int(round(float(np.median(hsv_ys)))), "HSV")
        return None

    def _align_eye_in_hand_pregrasp(
        self,
        pre_grasp: list[int],
        grasp: list[int],
        target_shape: str,
        calib_snap: dict,
        target_color: str = "all",
    ) -> tuple[bool, list[int], list[int]]:
        """Stage 2 Closed-Loop Eye-in-Hand Visual Micro-Centering right above the block before plunging.

        Eliminates MG996R gear backlash, TPS interpolation residual, and minor tray shifts by
        actively steering J1 (left/right) and J2/J3 (forward/back) with online Jacobian sign-verification
        until the wrist camera locks the block within +-13 px (< 2 mm) of [hx, hy]!
        """
        hover_px = calib_snap.get("hover_target_px")
        eih_on = bool(calib_snap.get("eye_in_hand_enabled", False))
        if not eih_on or not (isinstance(hover_px, (list, tuple)) and len(hover_px) == 2):
            return True, list(pre_grasp), list(grasp)

        hx, hy = int(hover_px[0]), int(hover_px[1])
        cur_pre = list(pre_grasp)
        cur_grasp = list(grasp)
        tot_dj1 = 0
        tot_dj2 = 0
        tot_dj3 = 0

        with self.state_lock:
            sx = int(self.state["base_dir"])
            sy = 1
            self._eye_in_hand_aligning = True
            self._eih_detected_px = None

        prev_ex: int | None = None
        prev_ey: int | None = None
        prev_dj1 = 0
        prev_dj3 = 0
        flipped_x = False
        flipped_y = False

        try:
            sleep(0.45)
            for it in range(1, 10):
                if self.abort_event.is_set() or self.stop_event.is_set():
                    return False, cur_pre, cur_grasp
                meas = self._sample_closeup_block(
                    (hx, hy),
                    target_shape=target_shape,
                    target_color=target_color,
                    n_samples=4,
                    max_dist_px=310.0,
                )
                if meas is None:
                    if it == 1:
                        self.log(
                            f"[EYE-IN-HAND] Không thấy vật ở tầm cận cảnh (ONNX+HSV=0 | pre={cur_pre[:5]} tgt={[hx, hy]}) -> giữ nguyên góc TPS"
                        )
                    break
                gx, gy, src = meas
                with self.state_lock:
                    self._eih_detected_px = [gx, gy]
                ex = gx - hx
                ey = gy - hy

                # Online 1-step Jacobian sign verification: if a move pushed the block FURTHER away,
                # automatically flip that axis sign so the loop NEVER diverges on any camera mounting!
                if prev_ex is not None and prev_dj1 != 0 and not flipped_x:
                    if abs(ex) > abs(prev_ex) + 10 and (ex * prev_ex > 0):
                        sx = -sx
                        flipped_x = True
                        self.log(f"[EIH AUTO-SIGN] Đảo chiều trục X (J1): ex {prev_ex:+d} -> {ex:+d}px")
                if prev_ey is not None and prev_dj3 != 0 and not flipped_y:
                    if abs(ey) > abs(prev_ey) + 10 and (ey * prev_ey > 0):
                        sy = -sy
                        flipped_y = True
                        self.log(f"[EIH AUTO-SIGN] Đảo chiều trục Y (J3): ey {prev_ey:+d} -> {ey:+d}px")

                if abs(ex) <= 13 and abs(ey) <= 13:
                    msg = f"🎯 Eye-in-Hand KHÓA TÂM ({src})! err=({ex:+d},{ey:+d})px | bù J1={tot_dj1:+d}° J2={tot_dj2:+d}° J3={tot_dj3:+d}°"
                    with self.state_lock:
                        self.state["note"] = msg
                    self.log(f"[EIH OK] {msg}")
                    break

                # Compute crisp micro-steps large enough to overcome MG996R analog slack
                dj1 = 0
                if abs(ex) > 13:
                    raw1 = ex * sx * 0.055
                    if abs(raw1) < 2.0:
                        raw1 = 2.0 if raw1 > 0 else -2.0
                    dj1 = int(np.clip(round(raw1), -6, 6))

                dj3 = 0
                dj2 = 0
                if abs(ey) > 13:
                    raw3 = ey * sy * 0.058
                    if abs(raw3) < 2.0:
                        raw3 = 2.0 if raw3 > 0 else -2.0
                    dj3 = int(np.clip(round(raw3), -5, 5))
                    dj2 = int(np.clip(round(ey * sy * 0.022), -2, 2))

                # Enforce +-22 deg safety envelope AND matched clamping so pre_grasp & grasp shift identically!
                dj1 = int(np.clip(tot_dj1 + dj1, -22, 22)) - tot_dj1
                dj2 = int(np.clip(tot_dj2 + dj2, -12, 12)) - tot_dj2
                dj3 = int(np.clip(tot_dj3 + dj3, -22, 22)) - tot_dj3

                def _matched_delta(j_1based: int, v_pre: int, v_grp: int, req: int) -> int:
                    if req == 0:
                        return 0
                    d_pre = self.clamp_angle(j_1based, v_pre + req) - v_pre
                    d_grp = self.clamp_angle(j_1based, v_grp + req) - v_grp
                    return d_pre if abs(d_pre) <= abs(d_grp) else d_grp

                dj1 = _matched_delta(1, cur_pre[0], cur_grasp[0], dj1)
                dj2 = _matched_delta(2, cur_pre[1], cur_grasp[1], dj2)
                dj3 = _matched_delta(3, cur_pre[2], cur_grasp[2], dj3)
                if dj1 == 0 and dj2 == 0 and dj3 == 0:
                    self.log(f"[EIH LIMIT] Đạt giới hạn khớp (err={ex:+d},{ey:+d}px) -> dừng căn")
                    break

                prev_ex, prev_ey = ex, ey
                prev_dj1, prev_dj3 = dj1, dj3
                tot_dj1 += dj1
                tot_dj2 += dj2
                tot_dj3 += dj3

                cur_pre[0] += dj1
                cur_pre[1] += dj2
                cur_pre[2] += dj3

                cur_grasp[0] += dj1
                cur_grasp[1] += dj2
                cur_grasp[2] += dj3

                self.log(
                    f"[EIH #{it}] {src} blk=[{gx},{gy}] tgt=[{hx},{hy}] err=({ex:+d},{ey:+d})px "
                    f"-> dJ1={dj1:+d} dJ2={dj2:+d} dJ3={dj3:+d}"
                )
                with self.state_lock:
                    self.state["note"] = (
                        f"🎯 Căn tâm cận cảnh ({it}/9 | {src}): ex={ex:+d} ey={ey:+d}px -> "
                        f"bù J1={tot_dj1:+d}° J3={tot_dj3:+d}°"
                    )
                self.link.send("ALL " + " ".join(str(x) for x in cur_pre))
                self._mark_motion()
                if not wait_until_arrived(self.link, self.abort_event, timeout=1.6):
                    return False, cur_pre, cur_grasp
                with self.state_lock:
                    self.state["angles"] = list(cur_pre)
                sleep(0.20)
            else:
                self.log(
                    f"[EIH DONE] Hoàn tất 9 nhịp căn tâm (bù tổng J1={tot_dj1:+d}° J2={tot_dj2:+d}° J3={tot_dj3:+d}°)"
                )
        finally:
            with self.state_lock:
                self._eye_in_hand_aligning = False
                self._eih_detected_px = None
        return True, cur_pre, cur_grasp

    def _execute_learn_hover(self):
        """1-Click Auto-Learn Eye-in-Hand close-up hover reticle [hx, hy].

        User clamps/embraces 1 wooden block dead-center -> clicks 'Học tâm ngắm' ->
        Robot opens jaws, lifts straight UP to pre-grasp hover height, detects the block right below,
        and saves exact [hx, hy] + hover_lift_j2 into robot_calib.json!
        """
        self.abort_event.clear()
        self.sync_stm32()
        go, _ = self._grip_angles()
        with self.state_lock:
            grasp_pose = list(self.state["angles"])
            lift_j2 = max(20, int(self.calib.get("lift_j2_delta", 18)))
            lift_j3 = int(self.calib.get("lift_j3_delta", -10))
            self.state["ai_track"] = False
            self.state["busy_task"] = "Học tâm ngắm Eye-in-Hand"
            self._eye_in_hand_aligning = True
            self.state["note"] = "1/3 Đang mở kẹp tại vị trí khối mẫu..."

        try:
            # 1) Open gripper gently without disturbing the block
            open_here = list(grasp_pose)
            open_here[5] = go
            self.link.send("ALL " + " ".join(str(x) for x in open_here))
            self._mark_motion()
            if not wait_until_arrived(self.link, self.abort_event, timeout=2.0):
                return
            sleep(0.30)

            # 2) Lift straight UP + tilt wrist J5 up +14 deg so block sits dead-center (y ~ 240-310)
            # instead of hugging the top edge of the camera frame!
            found_px = None
            used_lift_j2 = lift_j2
            hover_lift_j5 = 14
            for cand_j2 in (lift_j2, min(42, lift_j2 + 8)):
                hover_pose = list(open_here)
                hover_pose[1] = self.clamp_angle(2, open_here[1] + cand_j2)
                hover_pose[2] = self.clamp_angle(3, open_here[2] + lift_j3)
                hover_pose[4] = self.clamp_angle(5, open_here[4] + hover_lift_j5)
                hover_pose[5] = go
                with self.state_lock:
                    self.state["note"] = f"2/3 Nhấc thẳng lên (+{cand_j2}° J2, +{hover_lift_j5}° J5) để camera nhìn giữa khối..."
                self.link.send("ALL " + " ".join(str(x) for x in hover_pose))
                self._mark_motion()
                if not wait_until_arrived(self.link, self.abort_event, timeout=2.5):
                    return
                with self.state_lock:
                    self.state["angles"] = list(hover_pose)
                sleep(0.55)

                px = self._sample_closeup_block((320, 260), target_shape="all", target_color="all", n_samples=5, max_dist_px=310.0)
                if px is not None:
                    found_px = [int(px[0]), int(px[1])]
                    used_lift_j2 = cand_j2
                    self.log(f"[EYE-IN-HAND LEARN] Bắt được khối cận cảnh bằng {px[2]} tại {found_px}")
                    break

            if found_px is None:
                msg = "❌ Camera cận cảnh chưa thấy khối gỗ! Hãy đặt khối rõ màu hơn hoặc giảm độ nghiêng cổ tay rồi thử lại."
                with self.state_lock:
                    self.state["note"] = msg
                self.log(f"[EYE-IN-HAND] {msg}")
                return

            with self.state_lock:
                self.calib["hover_target_px"] = [int(found_px[0]), int(found_px[1])]
                self.calib["hover_lift_j2"] = int(used_lift_j2)
                self.calib["hover_lift_j3"] = int(lift_j3)
                self.calib["hover_lift_j5"] = int(hover_lift_j5)
                self.calib["eye_in_hand_enabled"] = True
                self.state["note"] = (
                    f"✅ Đã học Tâm ngắm cận cảnh Eye-in-Hand = {found_px} (Nhấc +{used_lift_j2}° J2, +{hover_lift_j5}° J5)! "
                    f"Từ giờ mọi lần gắp sẽ tự căn tâm chính xác < 2 mm!"
                )
            self._persist_calib()
            self.speaker.say("hoan_thanh")
            self.log(
                f"[EYE-IN-HAND] LEARNED hover_target_px={found_px} hover_lift_j2={used_lift_j2} hover_lift_j5={hover_lift_j5}"
            )
        finally:
            with self.state_lock:
                self._eye_in_hand_aligning = False
                self.state["busy_task"] = ""

    def _move_to_pregrasp_antibacklash(self, pre_grasp: list[int], label: str, dwell: float = 0.14) -> bool:
        """Multi-Axis 1-Way Anti-Backlash Pre-Grasp Approach (J1 +7°, J3 -6°, J5 +6° + Slow Seat SPEED 1).

        Clears full MG996R/DS3218 3-4 deg deadband & gear play and seats gently without overshoot bounce,
        guaranteeing identical tooth flanks on every pick, test-reach, and ▶ calibrated jump!
        """
        safe_pre = [self.clamp_angle(i + 1, int(pre_grasp[i])) for i in range(6)]
        d1 = 12 if safe_pre[0] <= 167 else -12
        d3 = -6 if safe_pre[2] >= 7 else 6
        d5 = 6 if safe_pre[4] <= 173 else -6
        preload = list(safe_pre)
        preload[0] = self.clamp_angle(1, safe_pre[0] + d1)
        preload[2] = self.clamp_angle(3, safe_pre[2] + d3)
        preload[4] = self.clamp_angle(5, safe_pre[4] + d5)

        if not self._move_pose_smooth(preload, f"{label} (khử rơ răng 3 trục J1/J3/J5...)", dwell=0.10):
            return False
        if self.abort_event.is_set() or self.stop_event.is_set():
            return False
        # Crisp direct STM32 1-way final seat onto exact pre_grasp tooth flanks (eliminates J1 friction stall!)
        self._mark_motion()
        self.link.send("ALL " + " ".join(str(x) for x in safe_pre))
        if not wait_until_arrived(self.link, self.abort_event, timeout=2.2, on_status=self._apply_stm32_status):
            return False
        self._on_live_angles_step(safe_pre)
        if dwell > 0:
            sleep(dwell)
        return not (self.abort_event.is_set() or self.stop_event.is_set())

    def _measure_observe_tray_shift(self, calib_snap: dict) -> tuple[float, float, float]:
        """Compute fresh Visual Tray-Lock shift (dx, dy, score) on the latest settled OBSERVE frame."""
        if not bool(calib_snap.get("tray_lock_enabled", False)) or not self.tray_lock.has_reference:
            return 0.0, 0.0, 0.0
        with self.state_lock:
            frm = self._latest_observe_bgr.copy() if self._latest_observe_bgr is not None else None
        if frm is None:
            return 0.0, 0.0, 0.0
        dx, dy, sc = self.tray_lock.estimate_shift(frm, calib_snap.get("corners", {}))
        with self.state_lock:
            self._tray_lock_shift = (dx, dy, sc)
        if sc >= 0.78:
            return dx, dy, sc
        return 0.0, 0.0, sc

    def _execute_pick_and_place(
        self,
        target_shape: str,
        target_color: str,
        sort_all: bool,
        near_px: tuple[int, int] | None = None,
    ):
        self.abort_event.clear()
        with self.state_lock:
            self.state["ai_track"] = False
            self.state["busy_task"] = "Phân loại tất cả" if sort_all else f"Gắp {SHAPE_VI.get(target_shape, target_shape)}"
            calib_snap = json.loads(json.dumps(self.calib))
            allow_retry = bool(self.closed_loop_retry)

        try:
            obs = calib_snap.get("observe", [90, 90, 90, 90, 90, self.args.grip_open])
            grip_open = int(calib_snap.get("grip_open", self.args.grip_open))
            grip_close = int(calib_snap.get("grip_close", self.args.grip_close))
            # Anti-slip preload: command the jaws a few degrees PAST the contact angle so MG90S
            # actively squeezes the block during the ~3 s carry (contact-angle target = zero force = slip!)
            base_squeeze = max(0, min(20, int(calib_snap.get("grip_squeeze_deg", 8))))
            close_dir = -1 if grip_open > grip_close else 1
            lift_j2 = int(calib_snap.get("lift_j2_delta", 18))
            lift_j3 = int(calib_snap.get("lift_j3_delta", -10))
            bins = calib_snap.get("bins", {})
            retry_attempt = 0

            while not self.stop_event.is_set() and not self.abort_event.is_set():
                if not self._move_to_observe_canonical(obs, "1/8: Về tư thế quan sát khay (OBSERVE chống rơ)...", dwell=0.38):
                    break

                target = self._sample_stable_target(
                    target_shape, target_color, n_samples=5, near_px=(None if sort_all else near_px)
                )
                if target is None:
                    msg = "Hoàn thành phân loại (khay trống)" if sort_all else f"Không thấy khối {SHAPE_VI.get(target_shape, target_shape)}"
                    with self.state_lock:
                        self.state["note"] = msg
                    self.speaker.say("hoan_thanh" if sort_all else "khong_thay")
                    self.log(f"[PICK] {msg}")
                    break

                with self.state_lock:
                    lims_snap = [list(p) for p in self.state["joint_limits"]]

                raw_gx, raw_gy = int(target["grip_pixel"][0]), int(target["grip_pixel"][1])
                tl_dx, tl_dy, tl_sc = self._measure_observe_tray_shift(calib_snap)
                if bool(calib_snap.get("tray_lock_enabled", False)) and self.tray_lock.has_reference and tl_sc >= 0.78 and (abs(tl_dx) >= 0.5 or abs(tl_dy) >= 0.5):
                    gx = int(np.clip(round(raw_gx - tl_dx), 0, 639))
                    gy = int(np.clip(round(raw_gy - tl_dy), 0, 479))
                    target = dict(target)
                    target["grip_pixel"] = [gx, gy]
                    if isinstance(target.get("rect_center"), (list, tuple)) and len(target["rect_center"]) == 2:
                        target["rect_center"] = [
                            int(np.clip(round(float(target["rect_center"][0]) - tl_dx), 0, 639)),
                            int(np.clip(round(float(target["rect_center"][1]) - tl_dy), 0, 479)),
                        ]
                    self.log(
                        f"[TRAY-LOCK] Bù rơ OBSERVE: dx={tl_dx:+.1f}px dy={tl_dy:+.1f}px (score={tl_sc:.2f}) "
                        f"| px=[{raw_gx},{raw_gy}] -> cal=[{gx},{gy}]"
                    )
                else:
                    gx, gy = raw_gx, raw_gy
                with self.state_lock:
                    self._last_pick_px = [int(gx), int(gy)]
                if bool(calib_snap.get("slot_snap_enabled", False)):
                    snapped = find_nearest_calib_anchor(
                        calib_snap, gx, gy, max_dist_px=float(calib_snap.get("slot_snap_radius_px", 85.0))
                    )
                    if snapped is not None:
                        self.log(f"[SLOT SNAP] Khóa 100% vào điểm neo {snapped[0]} (cách {snapped[1]}px) -> {snapped[2]}")
                cycle_t0 = perf_counter()
                was_retry = retry_attempt > 0
                plan = plan_feasible_grasp_pose(
                    calib_snap,
                    target,
                    attempt=retry_attempt,
                    joint_limits=lims_snap,
                    base_squeeze=base_squeeze,
                    auto_orient=True,
                )
                bin_pose = bins.get(target["shape"])
                if plan is None or bin_pose is None:
                    msg = f"Thiếu dữ liệu Calibrate cho '{target['shape']}' (vào tab Calibrate lưu C1–C4 & Ô thả!)"
                    with self.state_lock:
                        self.state["note"] = msg
                    self.log(f"[PICK] {msg}")
                    break

                eff_lift_j2 = max(lift_j2, 20)

                # Active Pre-Grasp Re-orientation Nudge (Attempt 2: rotate sideways/wedged block & re-observe!)
                if plan["mode"] == "nudge_reorient":
                    n_start = list(plan["nudge_start"])
                    n_end = list(plan["nudge_end"])
                    n_above = list(n_start)
                    n_above[1] = self.clamp_angle(2, n_start[1] + eff_lift_j2)
                    n_above[2] = self.clamp_angle(3, n_start[2] + lift_j3)
                    n_above[5] = grip_close
                    n_start[5] = grip_close
                    n_end[5] = grip_close
                    n_retreat = list(n_end)
                    n_retreat[1] = self.clamp_angle(2, n_end[1] + eff_lift_j2)
                    n_retreat[2] = self.clamp_angle(3, n_end[2] + lift_j3)
                    n_retreat[5] = grip_open

                    self.log(f"[ADAPTIVE NUDGE] {plan['strategy_label']}")
                    nudge_steps = [
                        (f"Tự chỉnh tư thế khối {SHAPE_VI.get(target['shape'], target['shape'])}...", n_above, 0.14),
                        ("Hạ chạm mép khối để xoay góc gắp", n_start, 0.16),
                        ("Gạt nhẹ xoay khối về tư thế khả thi", n_end, 0.18),
                        ("Nhấc tay & quan sát lại tư thế mới", n_retreat, 0.14),
                    ]
                    nudge_ok = True
                    for n_lbl, n_pose, n_dwell in nudge_steps:
                        if not self._move_pose_smooth(n_pose, n_lbl, dwell=n_dwell):
                            nudge_ok = False
                            break
                    if not nudge_ok:
                        break
                    # Reset to Attempt 1 (deeper firm grasp) on the freshly rotated block!
                    retry_attempt = 1
                    continue

                grasp = list(plan["grasp"])
                squeeze = int(plan["squeeze_deg"])
                extra_open = int(plan.get("extra_open_deg", 0))
                open_dir = -close_dir
                eff_grip_open = self.clamp_angle(6, int(np.clip(grip_open + open_dir * extra_open, 4, 178)))
                grip_hold = self.clamp_angle(6, grip_close + close_dir * squeeze)
                strat_lbl = str(plan["strategy_label"])
                self.log(
                    f"[GRASP PLAN] Attempt #{retry_attempt + 1}: {strat_lbl} | px={plan['pixel']} -> {grasp} (J6 mở={eff_grip_open}°)"
                )

                eff_lift_j2 = max(int(calib_snap.get("lift_j2_delta", lift_j2)), lift_j2, 26)
                eff_lift_j3 = int(calib_snap.get("lift_j3_delta", lift_j3))
                eff_lift_j5 = int(calib_snap.get("hover_lift_j5", 0)) if bool(calib_snap.get("eye_in_hand_enabled", False)) else 0

                # High synchronized pre-grasp ensures J1 finishes rotating BEFORE lowering onto the block
                pre_grasp = list(grasp)
                pre_grasp[1] = int(np.clip(grasp[1] + eff_lift_j2, 0, 180))
                pre_grasp[2] = int(np.clip(grasp[2] + eff_lift_j3, 0, 180))
                pre_grasp[4] = int(np.clip(grasp[4] + eff_lift_j5, 0, 180))
                pre_grasp[5] = eff_grip_open

                # Step 2/8: Move above target block with 1-Way Anti-Backlash J1 preload!
                if not self._move_to_pregrasp_antibacklash(
                    pre_grasp,
                    f"2/8 {strat_lbl}: {target['shape']} {plan['pixel']}",
                    dwell=0.14,
                ):
                    break

                # Step 2.5/8: Closed-Loop Eye-in-Hand Close-Up Visual Micro-Centering (eliminates backlash!)
                ok_eih, pre_grasp, grasp = self._align_eye_in_hand_pregrasp(
                    pre_grasp, grasp, target["shape"], calib_snap, target_color=str(target.get("color", "all"))
                )
                if not ok_eih:
                    break

                grasp_open = list(grasp)
                grasp_open[5] = eff_grip_open

                grasp_closed = list(grasp)
                grasp_closed[5] = grip_hold

                # Pure vertical lift first (J1 stationary!) so block clears tray rim cleanly
                lift_closed = list(pre_grasp)
                lift_closed[5] = grip_hold

                bin_above = list(bin_pose)
                bin_above[1] = self.clamp_angle(2, bin_pose[1] + eff_lift_j2)
                bin_above[2] = self.clamp_angle(3, bin_pose[2] + eff_lift_j3)
                bin_above[5] = grip_hold

                bin_drop = list(bin_pose)
                bin_drop[5] = grip_hold

                bin_release = list(bin_pose)
                bin_release[5] = eff_grip_open

                bin_retreat = list(bin_above)
                bin_retreat[1] = self.clamp_angle(2, max(bin_pose[1] + max(eff_lift_j2, 32), 34))
                bin_retreat[5] = eff_grip_open

                # Passive Mechanical Centering (Double-Tap): softly nudge block into jaw centerline before clamping!
                # Skip intermediate narrow nudge on wide horizontal blocks (extra_open > 0) so wide ends stay centered.
                steps = [
                    ("3/8 Hạ chậm thẳng đứng ôm khối (Soft-Plunge êm)", grasp_open, 0.22, 1),
                ]
                if extra_open == 0 and abs(grip_open - grip_close) >= 25:
                    grip_nudge = self.clamp_angle(6, int(round(0.76 * grip_close + 0.24 * grip_open)))
                    grip_reopen = self.clamp_angle(6, int(round(0.52 * grip_close + 0.48 * grip_open)))
                    grasp_nudge = list(grasp)
                    grasp_nudge[5] = grip_nudge
                    grasp_reopen = list(grasp)
                    grasp_reopen[5] = grip_reopen
                    steps.append(("3.5/8 Nhấp nắn tâm tự động (Double-Tap Centering)", grasp_nudge, 0.20, None))
                    steps.append(("3.6/8 Nhả nhẹ ổn định khối giữa 2 ngàm", grasp_reopen, 0.14, None))
                steps.extend(
                    [
                        (f"4/8 Đóng kẹp siết chặt vật (J6={grip_hold}°, siết thêm {squeeze}°)", grasp_closed, 0.58, None),
                        ("5/8 Nhấc thẳng đứng khỏi khay", lift_closed, 0.16, 2),
                        (f"6/8 Quỹ đạo bậc 5 tới ô {SHAPE_VI.get(target['shape'], target['shape'])}", bin_above, 0.16, None),
                        ("7/8 Hạ xuống ô thả", bin_drop, 0.18, 2),
                        ("8/8 Mở kẹp thả vật", bin_release, 0.30, None),
                        ("Rút tay êm lên cao", bin_retreat, 0.10, None),
                    ]
                )
                completed_cycle = True
                for label, pose, dwell, spd_ov in steps:
                    if not self._move_pose_smooth(pose, label, dwell=dwell, speed_override=spd_ov):
                        completed_cycle = False
                        break
                if not completed_cycle:
                    break

                # Closed-Loop Task-Level Visual Verification: canonical anti-backlash return to OBSERVE!
                if not self._move_to_observe_canonical(obs, "Về OBSERVE chuẩn (khử rơ răng) & kiểm tra sau gắp...", dwell=0.38):
                    break
                tl_dx2, tl_dy2, tl_sc2 = self._measure_observe_tray_shift(calib_snap)
                with self.state_lock:
                    post_objs = [o for o, _ in self.latest_objects]
                still_there = any(
                    o["shape"] == target["shape"]
                    and (
                        ((float(o["grip_pixel"][0]) - (tl_dx2 if tl_sc2 >= 0.78 else 0.0) - gx) ** 2)
                        + ((float(o["grip_pixel"][1]) - (tl_dy2 if tl_sc2 >= 0.78 else 0.0) - gy) ** 2)
                    ) <= (32 * 32)
                    for o in post_objs
                )
                if still_there and allow_retry and retry_attempt < 2:
                    retry_attempt += 1
                    next_desc = (
                        "tìm tư thế gắp khả thi #2 (đổi góc J4/J5 + hạ sâu -3° J2 + siết +5°)"
                        if retry_attempt == 1
                        else "gạt xoay chỉnh lại tư thế khối (Active Pre-Grasp Nudge)"
                    )
                    warn_retry = f"Phản hồi vòng kín: Khối {target['shape']} vẫn ở [{gx},{gy}] -> Tự {next_desc}!"
                    with self.state_lock:
                        self.state["note"] = warn_retry
                    self.log(f"[FEEDBACK RETRY #{retry_attempt}] {warn_retry}")
                    continue

                cycle_dt = round(perf_counter() - cycle_t0, 2)
                verified_ok = not still_there
                with self.state_lock:
                    self.exp_summary["total"] += 1
                    if verified_ok:
                        bs = self.exp_summary.setdefault(
                            "by_shape", {"vuong": 0, "tam_giac": 0, "tru_tron": 0, "chu_nhat": 0}
                        )
                        if target["shape"] in bs:
                            bs[target["shape"]] += 1
                    if verified_ok and not was_retry:
                        self.exp_summary["ok_first"] += 1
                    elif verified_ok and was_retry:
                        self.exp_summary["ok_retry"] += 1
                    else:
                        self.exp_summary["unverified"] += 1
                    self.exp_records.append(
                        {
                            "time": strftime("%H:%M:%S"),
                            "shape": target["shape"],
                            "color": target["color"],
                            "gx": gx,
                            "gy": gy,
                            "grasp": list(grasp),
                            "duration_s": cycle_dt,
                            "retried": int(was_retry),
                            "verified_ok": int(verified_ok),
                            "quintic": int(self.use_quintic),
                        }
                    )

                retry_attempt = 0
                self.log(
                    f"[FEEDBACK OK] Xác nhận thị giác vòng kín: Đã gắp {target['shape']} ({target['color']}) "
                    f"khỏi [{gx},{gy}] ({cycle_dt}s)!"
                )

                if not sort_all:
                    with self.state_lock:
                        self.state["note"] = f"Đã gắp & xác nhận vòng kín xong {target['shape']} ({target['color']})"
                    self.speaker.say("hoan_thanh")
                    break
        finally:
            self.sync_stm32()
            with self.state_lock:
                self.state["busy_task"] = ""

    def _execute_ik_move(self, target_angles: list[int], xyz_mm: list[float]):
        self.abort_event.clear()
        with self.state_lock:
            self.state["ai_track"] = False
            self.state["busy_task"] = f"IK -> ({xyz_mm[0]:.0f},{xyz_mm[1]:.0f},{xyz_mm[2]:.0f})mm"
        try:
            ok = self._move_pose_smooth(
                target_angles,
                f"Quỹ đạo IK bậc 5 -> TCP ({xyz_mm[0]:.0f}, {xyz_mm[1]:.0f}, {xyz_mm[2]:.0f}) mm",
                dwell=0.10,
            )
            if ok:
                self.log(f"[IK MOVE] TCP=({xyz_mm[0]:.1f}, {xyz_mm[1]:.1f}, {xyz_mm[2]:.1f})mm -> {target_angles}")
        finally:
            with self.state_lock:
                self.state["busy_task"] = ""

    def _execute_trajectory(
        self,
        waypoints: list[dict],
        speed: int,
        loop: bool,
        use_quintic: bool,
        name: str,
        planned_xyz: list[list[float]] | None = None,
    ):
        """Execute a multi-waypoint or Cartesian preset trajectory on real hardware with live 3D sync."""
        self.abort_event.clear()
        total = len(waypoints)
        if total < 1:
            return
        with self.state_lock:
            self.state["ai_track"] = False
            self.state["busy_task"] = f"Quỹ đạo: {name}"
            self.traj_state.update({
                "running": True,
                "name": name,
                "step": 0,
                "total_steps": total,
                "progress_pct": 0,
                "loop": bool(loop),
                "planned_xyz": list(planned_xyz or []),
            })
        self.log(f"[TRAJ START] '{name}' ({total} điểm, speed={speed}, quintic={use_quintic}, loop={loop})")
        try:
            cycle_num = 0
            while not self.stop_event.is_set() and not self.abort_event.is_set():
                cycle_num += 1
                for idx, wp in enumerate(waypoints, 1):
                    if self.abort_event.is_set() or self.stop_event.is_set():
                        break
                    pose = [self.clamp_angle(j + 1, int(round(float(wp["angles"][j])))) for j in range(6)]
                    dwell = max(0.0, min(5.0, float(wp.get("dwell_s", 0.05))))
                    lbl = str(wp.get("name") or f"Điểm {idx}")
                    with self.state_lock:
                        cur_pose = list(self.state["angles"])
                        self.traj_state["step"] = idx
                        self.traj_state["progress_pct"] = int(round((idx / float(total)) * 100.0))
                        cyc_tag = f" [Vòng {cycle_num}]" if loop else ""
                        self.state["note"] = f"🛤️ Quỹ đạo '{name}'{cyc_tag}: {idx}/{total} — {lbl}"
                    self._mark_motion()
                    only_grip = all(cur_pose[j] == pose[j] for j in range(5)) and (cur_pose[5] != pose[5])
                    if use_quintic and not only_grip:
                        ok = execute_quintic_move(
                            self.link,
                            cur_pose,
                            pose,
                            self.abort_event,
                            speed_setting=speed,
                            dt_sec=0.045,
                            on_step=self._on_live_angles_step,
                        )
                        if not ok:
                            break
                    else:
                        self.link.send("ALL " + " ".join(str(x) for x in pose))
                    if not wait_until_arrived(self.link, self.abort_event, timeout=4.0, on_status=self._apply_stm32_status):
                        break
                    self._on_live_angles_step(pose)
                    if dwell > 0.01:
                        t_dw = perf_counter()
                        while (perf_counter() - t_dw) < dwell:
                            if self.abort_event.is_set() or self.stop_event.is_set():
                                break
                            sleep(0.03)
                if not loop:
                    break
            if not self.abort_event.is_set() and not self.stop_event.is_set():
                with self.state_lock:
                    self.state["note"] = f"✅ Hoàn thành quỹ đạo '{name}' ({total} điểm)!"
                self.log(f"[TRAJ DONE] '{name}' hoàn tất!")
                self.speaker.say("hoan_thanh")
        finally:
            self.sync_stm32()
            with self.state_lock:
                self.traj_state["running"] = False
                self.state["busy_task"] = ""

    def _execute_test_reach(self, gx: int, gy: int):
        """Safe open-gripper reach test to verify C1–C4 calibration accuracy without crushing a block."""
        self.abort_event.clear()
        with self.state_lock:
            self.state["ai_track"] = False
            self.state["busy_task"] = f"Thử chạm [{gx},{gy}]"
            calib_snap = json.loads(json.dumps(self.calib))
        try:
            tl_dx, tl_dy, tl_sc = self._measure_observe_tray_shift(calib_snap)
            if bool(calib_snap.get("tray_lock_enabled", False)) and self.tray_lock.has_reference and tl_sc >= 0.78 and (abs(tl_dx) >= 0.5 or abs(tl_dy) >= 0.5):
                cal_gx = int(np.clip(round(gx - tl_dx), 0, 639))
                cal_gy = int(np.clip(round(gy - tl_dy), 0, 479))
                self.log(
                    f"[TRAY-LOCK TEST] Bù rơ OBSERVE: dx={tl_dx:+.1f}px dy={tl_dy:+.1f}px (score={tl_sc:.2f}) "
                    f"| [{gx},{gy}] -> cal=[{cal_gx},{cal_gy}]"
                )
                gx, gy = cal_gx, cal_gy
            with self.state_lock:
                self._last_pick_px = [int(gx), int(gy)]
            if bool(calib_snap.get("slot_snap_enabled", False)):
                snapped = find_nearest_calib_anchor(
                    calib_snap, gx, gy, max_dist_px=float(calib_snap.get("slot_snap_radius_px", 85.0))
                )
                if snapped is not None:
                    self.log(f"[SLOT SNAP TEST] Khóa 100% vào điểm neo {snapped[0]} (cách {snapped[1]}px)")
            grasp = interpolate_tray_angles(calib_snap, gx, gy)
            if grasp is None:
                with self.state_lock:
                    self.state["note"] = "Không tính được góc chạm — kiểm tra lại 4 góc C1–C4!"
                return
            grip_open = int(calib_snap.get("grip_open", self.args.grip_open))
            lift_j2 = max(int(calib_snap.get("lift_j2_delta", 18)), 26)
            lift_j3 = int(calib_snap.get("lift_j3_delta", -10))
            lift_j5 = int(calib_snap.get("hover_lift_j5", 0)) if bool(calib_snap.get("eye_in_hand_enabled", False)) else 0

            pre_grasp = list(grasp)
            pre_grasp[1] = int(np.clip(grasp[1] + lift_j2, 0, 180))
            pre_grasp[2] = int(np.clip(grasp[2] + lift_j3, 0, 180))
            pre_grasp[4] = int(np.clip(grasp[4] + lift_j5, 0, 180))
            pre_grasp[5] = grip_open

            safe_pre = [self.clamp_angle(i + 1, pre_grasp[i]) for i in range(6)]
            if not self._move_to_pregrasp_antibacklash(
                safe_pre, f"1/2 Tiến lên trên điểm [{gx},{gy}] (khử rơ 1 chiều)...", dwell=0.14
            ):
                return

            # Apply Closed-Loop Eye-in-Hand Visual Centering during test reach too!
            ok_eih, safe_pre, grasp = self._align_eye_in_hand_pregrasp(safe_pre, grasp, "all", calib_snap)
            if not ok_eih:
                return

            grasp_open = [self.clamp_angle(i + 1, grasp[i]) for i in range(6)]
            grasp_open[5] = grip_open
            if not self._move_pose_smooth(
                grasp_open,
                f"3/3 Hạ chậm ngàm mở ôm thử điểm [{gx},{gy}] -> {grasp_open}",
                dwell=0.20,
                speed_override=1,
            ):
                return
            self.log(f"[CALIB TEST] Hạ ngàm mở tới px=[{gx},{gy}] -> {grasp_open}")
        finally:
            with self.state_lock:
                self.state["busy_task"] = ""

    def _execute_goto_cal_point(self, pose: list[int], label: str):
        """Move to a taught C1..C4 / P1..Pn pose using the EXACT SAME anti-backlash + Soft-Plunge as real picks!"""
        self.abort_event.clear()
        with self.state_lock:
            self.state["ai_track"] = False
            self.state["busy_task"] = f"Đi tới {label}"
            calib_snap = json.loads(json.dumps(self.calib))
        try:
            grip_open = int(calib_snap.get("grip_open", self.args.grip_open))
            lift_j2 = max(int(calib_snap.get("lift_j2_delta", 18)), 26)
            lift_j3 = int(calib_snap.get("lift_j3_delta", -10))
            grasp_open = [self.clamp_angle(i + 1, int(pose[i])) for i in range(6)]
            grasp_open[5] = grip_open

            pre_grasp = list(grasp_open)
            pre_grasp[1] = self.clamp_angle(2, grasp_open[1] + lift_j2)
            pre_grasp[2] = self.clamp_angle(3, grasp_open[2] + lift_j3)
            pre_grasp[5] = grip_open

            if not self._move_to_pregrasp_antibacklash(
                pre_grasp, f"1/2 Tiến lên trên {label} (khử rơ 1 chiều)...", dwell=0.14
            ):
                return
            if not self._move_pose_smooth(
                grasp_open, f"2/2 Hạ chậm êm tới {label} -> {grasp_open}", dwell=0.18, speed_override=1
            ):
                return
            self.log(f"[GOTO_CAL] {label} (anti-backlash + Soft-Plunge) -> {grasp_open}")
        finally:
            with self.state_lock:
                self.state["busy_task"] = ""

    def _execute_joint_test(self, idx_1based: int):
        self.abort_event.clear()
        with self.state_lock:
            self.state["ai_track"] = False
            self.state["busy_task"] = f"Test khớp {idx_1based}"
        try:
            st = self.sync_stm32()
            cur = st.get(f"s{idx_1based}", 90)
            if not isinstance(cur, int) or cur < 0:
                cur = 90
            delta = 10 if idx_1based != 6 else 14
            hi = self.clamp_angle(idx_1based, cur + delta)
            lo = self.clamp_angle(idx_1based, cur - delta)
            cur = self.clamp_angle(idx_1based, cur)
            for tgt in (hi, lo, cur):
                if self.abort_event.is_set() or self.stop_event.is_set():
                    break
                self.link.set_servo(idx_1based, tgt)
                self._mark_motion()
                wait_until_arrived(self.link, self.abort_event, timeout=2.0)
                self.sync_stm32()
                sleep(0.15)
            self.log(f"[TEST] Hoàn tất test an toàn khớp {idx_1based}")
        finally:
            with self.state_lock:
                self.state["busy_task"] = ""

    def _move_relative_sync(self, deltas: list[int], label: str):
        """Execute a bold, unmistakable synchronized multi-joint move for voice/quick commands."""
        st = self.sync_stm32()
        with self.state_lock:
            cur = list(self.state["angles"])
            self.state["ai_track"] = False
        for i in range(6):
            v = st.get(f"s{i + 1}", -1)
            if isinstance(v, int) and 0 <= v <= 180:
                cur[i] = v
        target = [self.clamp_angle(i + 1, cur[i] + int(deltas[i])) for i in range(6)]
        self.abort_event.clear()
        self.link.send("ALL " + " ".join(str(x) for x in target))
        self._mark_motion()
        wait_until_arrived(self.link, self.abort_event, timeout=2.6, on_status=self._apply_stm32_status)
        self._on_live_angles_step(target)
        with self.state_lock:
            self.state["note"] = f"{label}: {cur[:5]} -> {target[:5]}"
        self.sync_stm32()
        self.log(f"[VOICE MOVE] {label}: {cur[:5]} -> {target[:5]}")

    def _execute_track_prepare(self):
        """Lift arm UP into panoramic observation posture before 6-DOF active visual tracking begins."""
        self.abort_event.clear()
        go, _ = self._grip_angles()
        with self.state_lock:
            obs = list(self.calib.get("observe", [90, 95, 42, 139, 92, go]))
            self.state["busy_task"] = "Ngửa tay quan sát bám vật..."
        try:
            # Start tracking right at calibrated OBSERVE posture (works for ANY servo horn offset on J1..J5!)
            track_pose = [
                self.clamp_angle(1, obs[0]),
                self.clamp_angle(2, obs[1]),
                self.clamp_angle(3, obs[2]),
                self.clamp_angle(4, obs[3]),
                self.clamp_angle(5, obs[4]),
                self.clamp_angle(6, go),
            ]
            self._track_anchor_pose = list(track_pose)
            ok = self._move_to_observe_canonical(
                track_pose,
                label="👁️ Đang đưa tay về tư thế quan sát để bám mượt (6 khớp)...",
                dwell=0.22,
                keep_track=True,
            )
            with self.state_lock:
                self.pid_ibvs.reset()
                self.kalman_2d.reset()
                self._track_stable_since = None
                self._track_last_px = None
                self._track_cand_px = None
                self._track_cand_hits = 0
                self._track_lost_since = None
                self._track_locked_x = False
                self._track_locked_y = False
                self._track_cmd_f = [float(x) for x in track_pose]
                self._track_err_ema = [0.0, 0.0]
                self.state["track_lock_pct"] = 0
                should_boost = bool(ok and self.state["ai_track"])
                if should_boost:
                    self.state["note"] = (
                        f"👁️ Đang bám mượt ({self.pid_ibvs.mode.upper()}) — di chuyển khối để camera bám theo, "
                        f"đứng yên 1.6s sẽ tự gắp!"
                    )
            if should_boost:
                # STM32 SPEED 2 (2 deg / 20ms) gives silky zero-chatter continuous glide at 28 Hz!
                with self.state_lock:
                    self._track_saved_speed = int(self.state["speed"])
                self.link.send("SPEED 2")
                self._track_speed_boosted = True
        finally:
            with self.state_lock:
                self.state["busy_task"] = ""

    def _handle_voice_intent(self, res: dict):
        intent = res["intent"]
        shape = res.get("shape", "none")
        color = res.get("color", "none")
        ic = float(res.get("confidence", {}).get("intent", 1.0))
        ms = float(res.get("model_ms", 0.0))
        step = max(24, int(self.args.voice_step_deg))

        banner = f"{INTENT_DISPLAY.get(intent, intent)}"
        if intent == "gap_vat":
            banner += f" [{SHAPE_VI.get(shape, shape)} / {COLOR_VI.get(color, color)}]"
        banner += f" ({ic * 100:.0f}%, {ms:.1f}ms)"
        with self.state_lock:
            self.state["voice_banner"] = banner
            self.state["last_voice"] = {
                "intent": intent,
                "shape": shape,
                "color": color,
                "conf": round(ic, 3),
                "ms": round(ms, 1),
                "time": strftime("%H:%M:%S"),
            }
            bdir = self.state["base_dir"]
        self.log(f"[VOICE] {banner}")

        if intent == "dung_lai":
            self.emergency_stop("DỪNG KHẨN CẤP BẰNG GIỌNG NÓI")
            return
        if intent == "ve_goc":
            if self.calib_saved_on_disk and "observe" in self.calib:
                self.speaker.say("ve_goc")
                self.go_observe(blocking=True)
            else:
                self.go_home()
            return
        if intent == "sang_trai":
            self.speaker.say("sang_trai")
            self._move_relative_sync([-step * bdir, 0, 0, 0, 0, 0], f"⬅ Quay sang trái ({step}°)")
            return
        if intent == "sang_phai":
            self.speaker.say("sang_phai")
            self._move_relative_sync([+step * bdir, 0, 0, 0, 0, 0], f"➡ Quay sang phải ({step}°)")
            return
        if intent == "nang_len":
            self.speaker.say("nang_len")
            self._move_relative_sync([0, +28, -18, 0, +18, 0], "⬆ Nâng tay lên cao")
            return
        if intent == "ha_xuong":
            self.speaker.say("ha_xuong")
            self._move_relative_sync([0, -28, +18, 0, -18, 0], "⬇ Hạ tay xuống thấp")
            return
        if intent == "vuon_ra":
            self.speaker.say("vuon_ra")
            self._move_relative_sync([0, -24, -26, 0, +16, 0], "↗ Vươn tay ra trước")
            return
        if intent == "thu_lai":
            self.speaker.say("thu_lai")
            self._move_relative_sync([0, +24, +26, 0, -16, 0], "↙ Thu tay về gần")
            return
        if intent == "mo_kep":
            self.open_gripper()
            return
        if intent == "dong_kep":
            self.close_gripper()
            return
        if intent == "gap_vat":
            t_shape = shape if shape != "none" else "all"
            t_color = color if color != "none" else "all"
            clip = f"gap_{t_shape}" if t_shape in ("vuong", "chu_nhat", "tam_giac", "tru_tron") else "gap_vat"
            self.speaker.say(clip)
            with self.state_lock:
                self.state["target_shape"] = t_shape
                self.state["target_color"] = t_color
            if self.is_calib_ready():
                self._execute_pick_and_place(t_shape, t_color, sort_all=False)
            else:
                with self.state_lock:
                    self.state["ai_track"] = True
                    self.state["note"] = f"Khóa bám mục tiêu {SHAPE_VI.get(t_shape, t_shape)} (chưa có calib gắp)"
            return
        if intent == "phan_loai":
            self.speaker.say("phan_loai")
            with self.state_lock:
                self.state["target_shape"] = "all"
                self.state["target_color"] = "all"
            if self.is_calib_ready():
                self._execute_pick_and_place("all", "all", sort_all=True)
            else:
                with self.state_lock:
                    self.state["ai_track"] = True
                    self.state["note"] = "Chưa calibrate C1–C4 & Ô thả -> chuyển sang bám mục tiêu"
            return

    def _command_worker(self):
        while not self.stop_event.is_set():
            # Idle Auto-OFF watchdog: protects servos from ever sitting stalled/heating when forgotten
            with self.state_lock:
                en = self.servos_energized
                lim = self.idle_off_sec
                busy = bool(self.state["busy_task"])
                ai_on = bool(self.state["ai_track"])
                elapsed = perf_counter() - self.last_motion_ts
                if en and lim > 0 and not busy and not ai_on:
                    rem = max(0, int(round(lim - elapsed)))
                    self.state["idle_remaining_sec"] = rem
                    trigger_off = elapsed >= lim
                else:
                    self.state["idle_remaining_sec"] = lim if (en and lim > 0) else 0
                    trigger_off = False
            if trigger_off:
                self.release_all_servos(f"Tự động thả lực (Auto-OFF) sau {lim}s không thao tác để bảo vệ servo!")

            # Fast live STATUS poll (~6.5 Hz when moving/energized/PS2 armed, ~2 Hz idle)
            # so Web 3D Digital Twin mirrors manual jog, STM32 ramps & PS2 joystick 1:1 in real time!
            now_t = perf_counter()
            with self.state_lock:
                fast_poll = bool(self.state.get("moving") or self.state.get("ps2_armed") or self.servos_energized)
            poll_dt = 0.14 if fast_poll else 0.45
            if not busy and (now_t - self._last_idle_poll) >= poll_dt:
                self._last_idle_poll = now_t
                try:
                    self.sync_stm32()
                except Exception:
                    pass

            try:
                item = self.cmd_queue.get(timeout=0.08)
            except Empty:
                continue
            kind = item.get("kind")
            if kind == "voice":
                self._handle_voice_intent(item["res"])
            elif kind == "pick":
                t_shape = item.get("shape", "all")
                t_color = item.get("color", "all")
                sort_all = bool(item.get("sort_all", False))
                near_px = item.get("near_px")
                if sort_all:
                    self.speaker.say("phan_loai")
                else:
                    clip = f"gap_{t_shape}" if t_shape in ("vuong", "chu_nhat", "tam_giac", "tru_tron") else "gap_vat"
                    self.speaker.say(clip)
                with self.state_lock:
                    self.state["target_shape"] = t_shape
                    self.state["target_color"] = t_color
                if self.is_calib_ready():
                    self._execute_pick_and_place(t_shape, t_color, sort_all=sort_all, near_px=near_px)
                else:
                    with self.state_lock:
                        self.state["ai_track"] = True
                        self.state["note"] = "Chưa có robot_calib.json -> bật chế độ AI bám mục tiêu"
            elif kind == "test_joint":
                self._execute_joint_test(int(item["idx"]))
            elif kind == "test_reach":
                self._execute_test_reach(int(item["gx"]), int(item["gy"]))
            elif kind == "goto_cal_point":
                self._execute_goto_cal_point(list(item["pose"]), str(item.get("label", "CAL")))
            elif kind == "ik_move":
                self._execute_ik_move(list(item["angles"]), list(item["xyz_mm"]))
            elif kind == "trajectory":
                self._execute_trajectory(
                    list(item["waypoints"]),
                    int(item.get("speed", 3)),
                    bool(item.get("loop", False)),
                    bool(item.get("use_quintic", True)),
                    str(item.get("name", "Quỹ đạo")),
                    item.get("planned_xyz"),
                )
            elif kind == "observe_canonical":
                self._execute_observe_canonical(str(item.get("label", "OBSERVE (khử rơ răng)")))
            elif kind == "go_home":
                self._execute_go_home()
            elif kind == "track_prepare":
                self._execute_track_prepare()
            elif kind == "learn_hover":
                self._execute_learn_hover()

    # ---------- Voice Worker (USB Mic + VoiceCmdNet v1) ----------

    def _voice_worker(self):
        chunk_samples = SAMPLE_RATE // 10  # 100ms
        chunk_bytes = chunk_samples * 2
        ring_chunks = int(round(DURATION_SEC * 10))
        ring = deque(maxlen=ring_chunks)

        cmd = ["arecord", "-q", "-D", self.mic_dev, "-f", "S16_LE", "-r", str(SAMPLE_RATE), "-c", "1", "-t", "raw"]
        try:
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        except Exception as exc:
            self.log(f"[VOICE] Không mở được arecord: {exc}")
            with self.state_lock:
                self.state["voice_ok"] = False
            return

        ambient = []
        for _ in range(8):
            raw = proc.stdout.read(chunk_bytes)
            if len(raw) < chunk_bytes:
                break
            pcm = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
            ring.append(pcm)
            ambient.append(float(np.sqrt(np.mean(pcm ** 2))))
        floor_rms = float(np.median(ambient)) if ambient else 0.01
        trigger_rms = max(self.vad_rms, floor_rms * 2.5)
        with self.state_lock:
            self.state["voice_trigger_rms"] = round(trigger_rms, 4)
        self.log(f"[VOICE] Ambient rms={floor_rms:.4f} -> VAD trigger={trigger_rms:.4f}")

        cooldown = 0
        post_speech = 0
        triggered = False
        try:
            while not self.stop_event.is_set():
                if self.ptt_trigger.is_set():
                    self.ptt_trigger.clear()
                    with self.state_lock:
                        self.state["voice_listening"] = True
                        self.state["voice_banner"] = f"ĐANG NGHE ({DURATION_SEC:.1f}s) — MỜI BẠN NÓI..."
                    chunks = []
                    for _ in range(ring_chunks):
                        raw = proc.stdout.read(chunk_bytes)
                        if len(raw) < chunk_bytes:
                            break
                        pcm = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
                        ring.append(pcm)
                        chunks.append(pcm)
                    with self.state_lock:
                        self.state["voice_listening"] = False
                    if chunks:
                        audio = np.concatenate(chunks)
                        rms_peak = float(np.sqrt(np.mean(audio ** 2)))
                        res = self.voice_predictor.predict(audio)
                        self.log(f"[VOICE PTT] rms={rms_peak:.4f} -> {res['intent']} ({res['confidence']['intent']:.2f})")
                        if res["accepted"]:
                            if res["intent"] == "dung_lai":
                                self.emergency_stop("DỪNG KHẨN CẤP BẰNG GIỌNG NÓI")
                            else:
                                self.enqueue_task({"kind": "voice", "res": res})
                        else:
                            with self.state_lock:
                                self.state["voice_banner"] = (
                                    f"Chưa rõ ({res['intent']} {res['confidence']['intent']*100:.0f}%) — thử nói lại"
                                )
                            self.speaker.say("noi_lai")
                    cooldown = 8
                    triggered = False
                    continue

                raw = proc.stdout.read(chunk_bytes)
                if len(raw) < chunk_bytes:
                    sleep(0.02)
                    continue
                pcm = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
                ring.append(pcm)
                rms = float(np.sqrt(np.mean(pcm ** 2)))
                with self.state_lock:
                    vmode = self.state["voice_mode"]
                    self.state["voice_rms"] = round(rms, 4)
                if self.speaker.is_speaking():
                    triggered = False
                    cooldown = max(cooldown, 6)
                    continue
                if vmode not in ("both", "vad"):
                    triggered = False
                    continue
                if cooldown > 0:
                    cooldown -= 1
                    continue
                if not triggered and rms >= trigger_rms:
                    triggered = True
                    post_speech = max(10, ring_chunks - 5)
                    with self.state_lock:
                        self.state["voice_listening"] = True
                        self.state["voice_banner"] = "🔴 Đang tự nghe lệnh tiếng Việt..."
                elif triggered:
                    post_speech -= 1
                    if post_speech <= 0 and len(ring) == ring_chunks:
                        audio = np.concatenate(tuple(ring))
                        res = self.voice_predictor.predict(audio)
                        with self.state_lock:
                            self.state["voice_listening"] = False
                        if res["accepted"]:
                            self.log(
                                f"[VOICE AUTO] rms={rms:.4f} -> {res['intent']} ({res['confidence']['intent']:.2f})"
                            )
                            if res["intent"] == "dung_lai":
                                self.emergency_stop("DỪNG KHẨN CẤP BẰNG GIỌNG NÓI")
                            else:
                                self.enqueue_task({"kind": "voice", "res": res})
                        elif res["intent"] != "nhieu_nen":
                            with self.state_lock:
                                self.state["voice_banner"] = (
                                    f"Chưa rõ ({res['intent']} {res['confidence']['intent']*100:.0f}%) — nói rõ hơn chút"
                                )
                        else:
                            with self.state_lock:
                                self.state["voice_banner"] = "🟢 Tự nghe liên tục ĐANG BẬT — mời bạn nói lệnh..."
                        triggered = False
                        cooldown = 8
        finally:
            proc.terminate()

    # ---------- Vision + MJPEG Frame Publisher ----------

    def _draw_overlay_and_publish(self, frm: np.ndarray, objects: list, target: dict | None, fps: float, infer_ms: float):
        with self.state_lock:
            note = self.state["note"]
            c_px = list(self.state["clicked_px"])
            corners = dict(self.calib.get("corners", {}))
            extra_pts = list(self.calib.get("extra_points", []))
            pending_tps = list(self._tps_pending_px) if self._tps_pending_px else None
            tl_dx, tl_dy, tl_sc = self._tray_lock_shift
            tl_ready = self.tray_lock.has_reference
            tl_en = bool(self.calib.get("tray_lock_enabled", False))

        tl_active = bool(tl_en and tl_ready and tl_sc >= 0.78)
        draw_dx = tl_dx if tl_active else 0.0
        draw_dy = tl_dy if tl_active else 0.0
        draw_corners = shift_calib_corners(corners, draw_dx, draw_dy) if tl_active else corners

        mode_tag = "AI TRACK" if self.state["ai_track"] else ("BUSY" if self.state["busy_task"] else "READY")
        eng_tag = "Pure C++17 v2" if self.state.get("ai_engine") == "cpp" else "ONNX v1"
        caption = f"{fps:.1f} FPS ({infer_ms:.0f}ms) | WristSegNet [{eng_tag}] | {mode_tag} | N={len(objects)}"
        view = paint(frm, objects, caption)
        h_v, w_v = view.shape[:2]
        cx = w_v // 2
        cv2.line(view, (cx, 32), (cx, h_v - 4), (255, 255, 0), 1)

        if tl_active:
            tl_txt = f"TRAY-LOCK dx={tl_dx:+.1f} dy={tl_dy:+.1f}px ({int(round(tl_sc * 100))}%)"
            cv2.putText(view, tl_txt, (max(8, w_v - 275), 50), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (80, 255, 160), 2, cv2.LINE_AA)

        # Draw calibrated tray ROI polygon & C1..C4 dots (tray-locked so wireframe sticks onto real wooden tray!)
        if all(_corner_has_px(draw_corners, k) for k in ("C1", "C2", "C3", "C4")):
            poly = np.array(
                [
                    [int(round(draw_corners["C1"]["pixel"][0])), int(round(draw_corners["C1"]["pixel"][1]))],
                    [int(round(draw_corners["C2"]["pixel"][0])), int(round(draw_corners["C2"]["pixel"][1]))],
                    [int(round(draw_corners["C3"]["pixel"][0])), int(round(draw_corners["C3"]["pixel"][1]))],
                    [int(round(draw_corners["C4"]["pixel"][0])), int(round(draw_corners["C4"]["pixel"][1]))],
                ],
                dtype=np.int32,
            )
            quad_ok = is_valid_corner_quad(draw_corners)
            poly_color = (0, 220, 120) if quad_ok else (0, 80, 255)
            if quad_ok:
                exp_roi = build_detection_roi_polygon(draw_corners, frame_w=w_v, frame_h=h_v)
                if exp_roi is not None:
                    cv2.polylines(view, [exp_roi.astype(np.int32)], True, (220, 210, 0), 1, lineType=cv2.LINE_AA)
            cv2.polylines(view, [poly], True, poly_color, 2, lineType=cv2.LINE_AA)
        for cname, cdata in draw_corners.items():
            if not _corner_has_px(draw_corners, cname):
                continue
            px, py = int(round(cdata["pixel"][0])), int(round(cdata["pixel"][1]))
            has_ang = _corner_has_angles(corners, cname)
            dot_col = (0, 230, 120) if has_ang else (0, 220, 255)
            lbl = cname if has_ang else f"{cname}*"
            cv2.circle(view, (px, py), 6, dot_col, -1, lineType=cv2.LINE_AA)
            cv2.putText(view, lbl, (px + 8, py - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.55, dot_col, 2, cv2.LINE_AA)

        # Draw TPS extra accuracy points in magenta (+ green Slot-Snap target rings when Snap mode is ON)
        snap_on = bool(self.calib.get("slot_snap_enabled", False))
        for cname, cdata in draw_corners.items():
            if snap_on and _corner_has_px(draw_corners, cname) and _corner_has_angles(corners, cname):
                cpx, cpy = int(round(cdata["pixel"][0])), int(round(cdata["pixel"][1]))
                cv2.circle(view, (cpx, cpy), 28, (0, 210, 90), 2, lineType=cv2.LINE_AA)
        for ep in extra_pts:
            if isinstance(ep, dict) and isinstance(ep.get("pixel"), (list, tuple)) and len(ep["pixel"]) == 2:
                epx, epy = int(round(ep["pixel"][0] + draw_dx)), int(round(ep["pixel"][1] + draw_dy))
                elbl = str(ep.get("name", "P"))
                if snap_on:
                    cv2.circle(view, (epx, epy), 28, (0, 210, 90), 2, lineType=cv2.LINE_AA)
                cv2.circle(view, (epx, epy), 6, (235, 90, 235), -1, lineType=cv2.LINE_AA)
                cv2.putText(view, elbl, (epx + 8, epy - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 130, 255), 2, cv2.LINE_AA)
        if pending_tps:
            cv2.drawMarker(
                view,
                (int(round(pending_tps[0] + draw_dx)), int(round(pending_tps[1] + draw_dy))),
                (255, 110, 255),
                cv2.MARKER_DIAMOND,
                18,
                2,
            )

        # Draw Eye-in-Hand close-up targeting reticle + live locked close-up block vector
        if self._eye_in_hand_aligning:
            hpx = self.calib.get("hover_target_px")
            if isinstance(hpx, (list, tuple)) and len(hpx) == 2:
                hx, hy = int(hpx[0]), int(hpx[1])
                cv2.circle(view, (hx, hy), 15, (255, 255, 0), 2, lineType=cv2.LINE_AA)
                cv2.drawMarker(view, (hx, hy), (255, 255, 0), cv2.MARKER_CROSS, 26, 2)
                cv2.putText(
                    view,
                    "EYE-IN-HAND TARGET",
                    (max(6, hx - 70), max(46, hy - 22)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.50,
                    (255, 255, 0),
                    2,
                    cv2.LINE_AA,
                )
                if self._eih_detected_px is not None:
                    dx_p, dy_p = int(self._eih_detected_px[0]), int(self._eih_detected_px[1])
                    cv2.line(view, (dx_p, dy_p), (hx, hy), (0, 255, 255), 2, lineType=cv2.LINE_AA)
                    cv2.circle(view, (dx_p, dy_p), 9, (0, 255, 0), -1, lineType=cv2.LINE_AA)

        # Only draw yellow crosshair if user explicitly clicked (never show misleading default [320,240] marker!)
        if self._click_fresh:
            cv2.drawMarker(view, (int(c_px[0]), int(c_px[1])), (0, 255, 255), cv2.MARKER_CROSS, 16, 2)

        # Highlight active locked target + live 6-DOF tracking auto-pick dwell ring
        if target is not None:
            gx, gy = target["grip_pixel"]
            cv2.circle(view, (gx, gy), 13, (0, 255, 255), 2, lineType=cv2.LINE_AA)
            lock_pct = int(self.state.get("track_lock_pct", 0))
            if self.state.get("ai_track") and lock_pct > 0:
                end_ang = int(round(-90 + 3.6 * lock_pct))
                cv2.ellipse(view, (gx, gy), (22, 22), 0, -90, end_ang, (0, 235, 90), 3, lineType=cv2.LINE_AA)
                cv2.putText(
                    view,
                    f"LOCK {lock_pct}%",
                    (max(6, gx - 34), max(46, gy - 28)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.52,
                    (0, 255, 120),
                    2,
                    cv2.LINE_AA,
                )

        ok, enc = cv2.imencode(".jpg", view, [int(cv2.IMWRITE_JPEG_QUALITY), 78])
        if ok:
            with self.frame_cond:
                self.latest_jpeg = enc.tobytes()
                self.frame_seq += 1
                self.frame_cond.notify_all()

    def _make_demo_frame(self, t: float) -> np.ndarray:
        img = np.full((480, 640, 3), (34, 40, 48), dtype=np.uint8)
        # Draw wooden tray rectangle
        cv2.rectangle(img, (110, 80), (530, 400), (145, 185, 215), -1)
        cv2.rectangle(img, (110, 80), (530, 400), (90, 125, 155), 8)
        # Moving blue block for demo
        bx = int(320 + 90 * np.sin(t * 0.8))
        by = 240
        cv2.rectangle(img, (bx - 35, by - 25), (bx + 35, by + 25), (195, 105, 45), -1)
        cv2.putText(
            img,
            "DEMO / NO CAMERA MODE",
            (175, 55),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.75,
            (120, 230, 255),
            2,
            cv2.LINE_AA,
        )
        return img

    def _vision_worker(self):
        last_sent_pose: list[int] | None = None
        last_uart = 0.0
        last_sync = 0.0

        def process_frame(frm: np.ndarray):
            nonlocal last_sent_pose, last_uart, last_sync
            t0 = perf_counter()
            if self.detector is not None:
                with self.state_lock:
                    eih_active = bool(self._eye_in_hand_aligning)
                    base_thr = float(self.state["threshold"])
                    ai_trk = bool(self.state["ai_track"])
                    cur_angles = list(self.state["angles"])
                    cur_j2 = int(cur_angles[1])
                    moving_now = int(self.state.get("moving", 0))
                    busy_now = bool(self.state.get("busy_task"))
                    obs_pose = self.calib.get("observe")
                    obs_j2 = int(obs_pose[1]) if isinstance(obs_pose, (list, tuple)) and len(obs_pose) >= 2 else 95
                    at_observe = (
                        isinstance(obs_pose, (list, tuple))
                        and len(obs_pose) >= 5
                        and all(abs(int(cur_angles[i]) - int(obs_pose[i])) <= 4 for i in range(5))
                    )
                    # During tracking: unmask tray ROI (is_edge_drop_circle + J1 sector clamp already
                    # reject printed mat circles cleanly without causing border flicker!).
                    unmask = self.calib_unmask_roi or ai_trk or eih_active
                    calib_ref = None if unmask else (
                        self.calib if is_valid_corner_quad(self.calib.get("corners", {})) else None
                    )
                    # Inside calibrated C1..C4 Pick Zone (clean background), use higher sensitivity (0.28)
                    # so small/angled red & white triangles are caught reliably without outer-mat false positives!
                    if eih_active:
                        self.detector.threshold = min(base_thr, 0.42)
                    elif calib_ref is not None:
                        self.detector.threshold = min(base_thr, 0.28)
                    else:
                        self.detector.threshold = base_thr

                # Visual Tray-Lock: keep latest OBSERVE frame & measure live (dx, dy) drift ONLY when enabled
                calib_for_filter = calib_ref
                tl_enabled_now = bool(self.calib.get("tray_lock_enabled", False))
                if at_observe and not ai_trk and not eih_active:
                    with self.state_lock:
                        self._latest_observe_bgr = frm.copy()
                    if tl_enabled_now and self.tray_lock.has_reference and calib_ref is not None:
                        self._tray_lock_frame_cnt += 1
                        if self._tray_lock_frame_cnt % 3 == 1:
                            tl_dx, tl_dy, tl_sc = self.tray_lock.estimate_shift(frm, calib_ref.get("corners", {}))
                            with self.state_lock:
                                self._tray_lock_shift = (tl_dx, tl_dy, tl_sc)
                        else:
                            with self.state_lock:
                                tl_dx, tl_dy, tl_sc = self._tray_lock_shift
                        if tl_sc >= 0.78 and (abs(tl_dx) >= 0.5 or abs(tl_dy) >= 0.5):
                            calib_for_filter = dict(calib_ref)
                            calib_for_filter["corners"] = shift_calib_corners(calib_ref["corners"], tl_dx, tl_dy)
                    else:
                        with self.state_lock:
                            self._tray_lock_shift = (0.0, 0.0, 0.0)
                else:
                    self._at_observe_since = None
                    with self.state_lock:
                        self._tray_lock_shift = (0.0, 0.0, 0.0)

                raw_objects, stages = self.detector.run(frm, color_min=0.40)
                # Close-up Eye-in-Hand keeps big zoomed-in blocks (no 112px size cap!), only skipping
                # flat paper printed circles with white icons inside.
                closeup_objs = [
                    (o, c)
                    for o, c in raw_objects
                    if not (
                        str(o.get("color", "")) in ("do", "vang", "xanh_la", "xanh_duong")
                        and float(o.get("white_inner_frac", 0.0)) >= 0.16
                        and float(o.get("score", 0.0)) < 0.82
                    )
                ]
                unmasked_tray = [
                    (o, c)
                    for o, c in raw_objects
                    if not is_edge_drop_circle(o, frm.shape[1], frm.shape[0])
                ]
                if eih_active:
                    objects = closeup_objs
                elif ai_trk:
                    # Hand-held & tray tracking filter directly on raw_objects (NO 112px/15000px² size cap!):
                    # Allows blocks held close in hand (up to 300px, score >= 0.50 with finger occlusion)
                    # while still blocking printed sorting circles (white icons inside / border-peeking) & dark noise!
                    min_trk_score = max(0.50, float(self.detector.threshold))
                    fw_t, fh_t = frm.shape[1], frm.shape[0]
                    clean_trk = []
                    for o, c in raw_objects:
                        if float(o.get("score", 0.0)) < min_trk_score:
                            continue
                        col_t = str(o.get("color", "unknown"))
                        if col_t == "unknown":
                            continue
                        ogx, ogy = int(o["grip_pixel"][0]), int(o["grip_pixel"][1])
                        if ogx < 24 or ogx > (fw_t - 24) or ogy < 18 or ogy > int(fh_t * 0.86):
                            continue
                        bx_t = o.get("box")
                        if isinstance(bx_t, (list, tuple)) and len(bx_t) == 4:
                            x1_t, y1_t, x2_t, y2_t = float(bx_t[0]), float(bx_t[1]), float(bx_t[2]), float(bx_t[3])
                            bw_t = max(1.0, x2_t - x1_t)
                            bh_t = max(1.0, y2_t - y1_t)
                            if min(bw_t, bh_t) < 22.0 or max(bw_t, bh_t) > 300.0:
                                continue
                            if float(o.get("aspect_ratio", 1.0)) > 3.4:
                                continue
                            # Reject flat printed Ø10cm sorting circles (white icon/text inside or peeking at side edge)
                            if (x1_t <= 8 or x2_t >= (fw_t - 8)) and max(bw_t, bh_t) >= 72.0:
                                continue
                            if col_t in ("do", "vang", "xanh_la", "xanh_duong") and float(o.get("white_inner_frac", 0.0)) >= 0.16 and max(bw_t, bh_t) >= 78.0:
                                continue
                        clean_trk.append((o, c))
                    objects = clean_trk
                else:
                    objects = filter_valid_objects(raw_objects, calib_for_filter, frm.shape[0], frm.shape[1])
                    # Hybrid In-Tray Fallback (HSV + 3D shadow/edge geometry): recovers red/white squares
                    # and large/small triangles missed by ONNX on bright white paper mats!
                    if calib_for_filter is not None and abs(cur_j2 - obs_j2) <= 22:
                        fb_objs = detect_intray_fallback_blocks(frm, calib_for_filter, objects)
                        if fb_objs:
                            objects = objects + fb_objs
                            unmasked_tray = unmasked_tray + fb_objs
                infer_ms = float(stages["total_ms"])
            else:
                eih_active = bool(self._eye_in_hand_aligning)
                closeup_objs = []
                unmasked_tray = []
                objects = []
                infer_ms = (perf_counter() - t0) * 1000.0

            fps = 1000.0 / max(1.0, infer_ms) if self.detector is not None else 20.0
            with self.state_lock:
                self.latest_bgr = frm.copy()
                self.latest_closeup_objects[:] = closeup_objs
                self.latest_raw_objects[:] = unmasked_tray
                self.latest_objects[:] = objects
                ai_on = self.state["ai_track"]
                busy = bool(self.state["busy_task"])
                bdir = self.state["base_dir"]
                t_shape = self.state["target_shape"]
                t_color = self.state["target_color"]
                self.state["fps"] = round(fps, 1)
                self.state["infer_ms"] = round(infer_ms, 1)
                self.state["detections"] = [
                    {
                        "shape": o["shape"],
                        "color": o["color"],
                        "score": round(float(o["score"]), 2),
                        "gx": int(o["grip_pixel"][0]),
                        "gy": int(o["grip_pixel"][1]),
                    }
                    for o, _ in objects
                ]

            # Sticky target selection during active tracking: prefer the block nearest to the previously
            # tracked block (within 150 px) so multiple blocks never cause sudden target jumping!
            target = None
            if ai_on and not busy and self._track_last_px is not None and objects:
                lx, ly = self._track_last_px
                best_d2 = 150.0 * 150.0
                for o, _ in objects:
                    if t_shape != "all" and o.get("shape") != t_shape:
                        continue
                    if t_color != "all" and o.get("color") != t_color:
                        continue
                    ox, oy = float(o["grip_pixel"][0]), float(o["grip_pixel"][1])
                    d2 = (ox - lx) ** 2 + (oy - ly) ** 2
                    if d2 < best_d2:
                        best_d2 = d2
                        target = o
            if target is None:
                target = pick_target(objects, t_shape, t_color, frm.shape[1])
            now = perf_counter()
            raw_meas = target["grip_pixel"] if target is not None else None
            kf_xy, kf_info = self.kalman_2d.update(raw_meas, now)
            if target is not None and kf_xy is not None:
                target = dict(target)
                target["raw_grip_pixel"] = list(target["grip_pixel"])
                target["grip_pixel"] = kf_xy
                target["kalman_vx"] = kf_info.get("vx", 0.0)

            if ai_on and not busy and target is not None and (now - last_uart >= 0.035):
                last_uart = now
                self._track_lost_since = None
                gx, gy = int(target["grip_pixel"][0]), int(target["grip_pixel"][1])

                # 3-Frame Temporal Persistence Gate: ignore 1-2 frame false-positive flickers!
                already_locked = (
                    self._track_last_px is not None
                    and float(np.hypot(gx - self._track_last_px[0], gy - self._track_last_px[1])) <= 120.0
                )
                if not already_locked:
                    if (
                        self._track_cand_px is not None
                        and float(np.hypot(gx - self._track_cand_px[0], gy - self._track_cand_px[1])) <= 60.0
                    ):
                        self._track_cand_hits += 1
                    else:
                        self._track_cand_hits = 1
                    self._track_cand_px = (float(gx), float(gy))
                    if self._track_cand_hits < 3:
                        self._draw_overlay_and_publish(frm, objects, target, fps, infer_ms)
                        return
                    self._track_last_px = (gx, gy)
                    self._track_cand_hits = 0

                raw_ex = gx - (frm.shape[1] * 0.5)
                raw_ey = gy - (frm.shape[0] * 0.5)
                v_mag = float(np.hypot(kf_info.get("vx", 0.0), kf_info.get("vy", 0.0)))

                # Smooth EMA at ~28 Hz removes segmentation micro-jitter cleanly
                ex_f = 0.38 * raw_ex + 0.62 * self._track_err_ema[0]
                ey_f = 0.38 * raw_ey + 0.62 * self._track_err_ema[1]
                self._track_err_ema = [ex_f, ey_f]

                with self.state_lock:
                    cur = list(self.state["angles"])
                    lims = [list(p) for p in self.state["joint_limits"]]
                    auto_pick = bool(self.state.get("track_auto_pick", True))
                    saved_spd = int(self.state["speed"])

                if self._track_cmd_f is None:
                    self._track_cmd_f = [float(x) for x in cur]
                cmd_f = self._track_cmd_f
                anchor = self._track_anchor_pose if len(self._track_anchor_pose) >= 5 else cur

                # Keep J1 tracking inside the Pick-Zone sector so camera never swings onto left/right printed bins!
                j1_lo, j1_hi = float(lims[0][0]), float(lims[0][1])
                corners_t = self.calib.get("corners", {})
                if all(_corner_has_angles(corners_t, k) for k in ("C1", "C2", "C3", "C4")):
                    c_j1s = [int(corners_t[k]["angles"][0]) for k in ("C1", "C2", "C3", "C4")]
                    j1_lo = max(j1_lo, float(min(c_j1s) - 22))
                    j1_hi = min(j1_hi, float(max(c_j1s) + 22))

                # 1) Joint 1 (Base Yaw) with Hysteresis Deadband (zero boundary buzz!)
                step_j1 = self.pid_ibvs.update(ex_f, now, direction=bdir, current_s1=float(cmd_f[0]))
                mode_lbl = {"pid": "PID", "fuzzy_pid": "Fuzzy-PID", "smc": "KSMC"}.get(self.pid_ibvs.mode, "IBVS")
                j1_enter = max(18.0, float(self.pid_ibvs.deadband_px) * 0.70)
                j1_exit = j1_enter + 12.0
                if self._track_locked_x:
                    if abs(ex_f) > j1_exit:
                        self._track_locked_x = False
                elif abs(ex_f) <= j1_enter:
                    self._track_locked_x = True
                if not self._track_locked_x:
                    step_j1 = float(np.clip(step_j1 * 0.65, -1.6, 1.6))
                    cmd_f[0] = float(np.clip(cmd_f[0] + step_j1, j1_lo, j1_hi))

                # 2) Relative-Envelope Vertical Gimbal Tracking with Hysteresis Deadband
                j2_anchor = float(anchor[1])
                j3_anchor = float(anchor[2])
                j5_anchor = float(anchor[4])
                j2_lo, j2_hi = float(max(lims[1][0], j2_anchor - 26.0)), float(min(lims[1][1], j2_anchor + 22.0))
                j3_lo, j3_hi = float(max(lims[2][0], j3_anchor - 32.0)), float(min(lims[2][1], j3_anchor + 10.0))
                j5_lo, j5_hi = float(max(lims[4][0], j5_anchor - 45.0)), float(min(lims[4][1], j5_anchor + 25.0))
                j5_enter, j5_exit = 20.0, 32.0
                if self._track_locked_y:
                    if abs(ey_f) > j5_exit:
                        self._track_locked_y = False
                elif abs(ey_f) <= j5_enter:
                    self._track_locked_y = True
                if not self._track_locked_y:
                    # +J5 pitches wrist/camera DOWN (moves bottom objects UP toward image center!)
                    step_j5 = float(np.clip(+ey_f * 0.0095, -1.1, 1.1))
                    cmd_f[4] = float(np.clip(cmd_f[4] + step_j5, j5_lo, j5_hi))

                # Gentle J2/J3 arm-follow ONLY while J5 is actively tracking (never drift after Y is locked!)
                j5_off = cmd_f[4] - j5_anchor
                if (not self._track_locked_y) and abs(j5_off) > 16.0:
                    excess = j5_off - (16.0 if j5_off > 0 else -16.0)
                    follow = float(np.clip(excess * 0.018, -0.25, 0.25))
                    cmd_f[2] = float(np.clip(cmd_f[2] + follow * 0.85, j3_lo, j3_hi))
                    cmd_f[1] = float(np.clip(cmd_f[1] + follow * 0.40, j2_lo, j2_hi))

                # 3) Keep J4 wrist roll steady at OBSERVE anchor during tracking (zero camera horizon tilt!)
                cmd_f[3] = float(anchor[3])

                nxt = [self.clamp_angle(i + 1, int(round(cmd_f[i]))) for i in range(6)]
                moved_any = any(nxt[i] != cur[i] for i in range(5))
                if moved_any and nxt != last_sent_pose:
                    with self.state_lock:
                        self.state["angles"] = list(nxt)
                    self.link.send("ALL " + " ".join(str(x) for x in nxt))
                    self._mark_motion()
                    last_sent_pose = list(nxt)

                # 4) Stationary Target Lock -> Automatic Pick-and-Place!
                # Also allow locking cleanly if J1 or J5 has reached its safe tracking sector limit
                # (since auto-pick always returns to OBSERVE first to measure exact calibrated coordinates!)
                at_lim_x = (cmd_f[0] <= j1_lo + 1.5) or (cmd_f[0] >= j1_hi - 1.5)
                at_lim_y = (cmd_f[4] <= j5_lo + 1.5) or (cmd_f[4] >= j5_hi - 1.5)
                centered_x = (abs(raw_ex) <= 75) or at_lim_x
                centered_y = (abs(raw_ey) <= 85) or at_lim_y
                centered = centered_x and centered_y
                px_drift = 0.0
                if self._track_last_px is not None:
                    px_drift = float(np.hypot(gx - self._track_last_px[0], gy - self._track_last_px[1]))
                self._track_last_px = (gx, gy)
                stationary = centered and (v_mag < 42.0) and (px_drift < 12.0) and (not moved_any)

                dwell_req = 1.5
                if stationary:
                    if self._track_stable_since is None:
                        self._track_stable_since = now
                    dwell_s = now - self._track_stable_since
                    lock_pct = int(min(100, round((dwell_s / dwell_req) * 100.0)))
                    with self.state_lock:
                        self.state["track_lock_pct"] = lock_pct
                        if auto_pick and self.is_calib_ready():
                            self.state["note"] = (
                                f"🎯 Đã khóa vật {target['shape']} đứng yên ({dwell_s:.1f}/{dwell_req:.1f}s) -> Chuẩn bị TỰ GẮP!"
                            )
                        else:
                            self.state["note"] = (
                                f"{mode_lbl} ĐÃ KHÓA TÂM MƯỢT 6 KHỚP: {target['shape']} "
                                f"(ex={raw_ex:+.0f}, ey={raw_ey:+.0f}px)"
                            )
                    if auto_pick and dwell_s >= dwell_req and self.is_calib_ready():
                        self._track_stable_since = None
                        self._restore_track_speed()
                        with self.state_lock:
                            self.state["ai_track"] = False
                            self.state["track_lock_pct"] = 0
                            self.state["note"] = f"🚀 Vật {target['shape']} đã đứng yên -> Tự động tiến tới GẮP!"
                        self.log(f"[TRACK -> AUTO PICK] Khóa mục tiêu {target['shape']} ({target['color']}) đứng yên -> Gắp!")
                        self.enqueue_task(
                            {
                                "kind": "pick",
                                "shape": target["shape"],
                                "color": target["color"],
                                "sort_all": False,
                            }
                        )
                else:
                    self._track_stable_since = None
                    with self.state_lock:
                        self.state["track_lock_pct"] = 0
                        self.state["note"] = (
                            f"{mode_lbl} BÁM MƯỢT 6 KHỚP {target['shape']} ({target['color']}) "
                            f"ex={raw_ex:+.0f} ey={raw_ey:+.0f}px | S1={nxt[0]}° S2={nxt[1]}° S3={nxt[2]}° S5={nxt[4]}°"
                        )
            elif ai_on and not busy and target is None:
                # Hold tracking lock for 0.30s across brief 1-2 frame segmentation blinks before resetting
                if self._track_lost_since is None:
                    self._track_lost_since = now
                elif (now - self._track_lost_since) >= 0.30:
                    self._track_stable_since = None
                    self._track_last_px = None
                    self._track_cand_px = None
                    self._track_cand_hits = 0
                    with self.state_lock:
                        self.state["track_lock_pct"] = 0
                        self.state["note"] = "👁️ Đang quan sát tìm khối gỗ trong tầm camera..."
            elif not busy and (now - last_sync >= 0.6):
                last_sync = now
                self.sync_stm32()

            self._draw_overlay_and_publish(frm, objects, target, fps, infer_ms)

        if self.args.demo:
            t_start = perf_counter()
            while not self.stop_event.is_set():
                frm = self._make_demo_frame(perf_counter() - t_start)
                process_frame(frm)
                sleep(0.05)
            return

        # Real Raspberry Pi 5 Picamera2 loop with automatic self-healing reconnect on CSI flex/EMI glitch
        try:
            from picamera2 import Picamera2
        except Exception as exc:
            self.log(f"[CAMERA] Không có thư viện Picamera2 ({exc}) -> chạy khung nền dự phòng")
            with self.state_lock:
                self.state["camera_ok"] = False
            t_start = perf_counter()
            while not self.stop_event.is_set():
                frm = self._make_demo_frame(perf_counter() - t_start)
                process_frame(frm)
                sleep(0.15)
            return

        t_start = perf_counter()
        while not self.stop_event.is_set():
            try:
                with Picamera2() as camera:
                    cfg = camera.create_video_configuration(
                        main={"size": (640, 480), "format": "RGB888"},
                        controls={"FrameRate": 30.0},
                        buffer_count=4,
                        queue=False,
                    )
                    camera.configure(cfg)
                    camera.start()
                    with self.state_lock:
                        self.state["camera_ok"] = True
                    self.log("[CAMERA] OV5647 Picamera2 đã khởi động (640x480 @ 30 FPS)")

                    with LatestFrame(camera, flip180=False) as stream:
                        seq = 0
                        while not self.stop_event.is_set():
                            seq, frm = stream.get_next(seq)
                            with self.state_lock:
                                do_flip = self.state["flip180"]
                            if do_flip:
                                frm = cv2.rotate(frm, cv2.ROTATE_180)
                            process_frame(frm)
            except Exception as exc:
                self.log(f"[CAMERA] Mất tín hiệu camera ({exc}) -> Tự kết nối lại sau 1.5s...")
                with self.state_lock:
                    self.state["camera_ok"] = False
                retry_end = perf_counter() + 1.5
                while not self.stop_event.is_set() and perf_counter() < retry_end:
                    frm = self._make_demo_frame(perf_counter() - t_start)
                    process_frame(frm)
                    sleep(0.20)

    # ---------- Calibration API Actions ----------

    def _persist_calib(self):
        """Auto-save robot_calib.json immediately so user NEVER loses progress or reverts to old points."""
        try:
            with self.state_lock:
                data = json.loads(json.dumps(self.calib))
            tmp_p = self.calib_path.with_suffix(".json.tmp")
            tmp_p.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
            tmp_p.replace(self.calib_path)
            self.calib_saved_on_disk = True
        except Exception as exc:
            self.log(f"[CALIB] Lỗi tự động lưu {self.calib_path.name}: {exc}")

    def _pick_calib_pixel(self, source: str = "auto", allow_stale_click: bool = False) -> tuple[list[int] | None, str]:
        """Choose calibration pixel without EVER silently reusing a stale pixel from an earlier corner."""
        with self.state_lock:
            objs = list(self.latest_raw_objects) if self.latest_raw_objects else list(self.latest_objects)
            c_px = list(self.state["clicked_px"])
            fresh = bool(self._click_fresh)

        if source == "ai":
            if not objs:
                return None, "Camera chưa thấy khối gỗ nào — hãy đặt khối rõ trong khung hoặc bấm Chấm trực tiếp lên ảnh!"
            best_obj = max((o for o, _ in objs), key=lambda o: float(o.get("score", 0.0)))
            px = [int(best_obj["grip_pixel"][0]), int(best_obj["grip_pixel"][1])]
            return px, f"AI ({SHAPE_VI.get(best_obj['shape'], best_obj['shape'])})"

        if source == "auto" and objs and not fresh:
            best_obj = max((o for o, _ in objs), key=lambda o: float(o.get("score", 0.0)))
            px = [int(best_obj["grip_pixel"][0]), int(best_obj["grip_pixel"][1])]
            return px, f"AI ({SHAPE_VI.get(best_obj['shape'], best_obj['shape'])})"

        if fresh or allow_stale_click:
            with self.state_lock:
                self._click_fresh = False
            return c_px, "Click tay"

        return None, "Chưa có cú click MỚI nào! Hãy bấm '🎯 Chấm' rồi click trực tiếp lên góc đó trên ảnh camera."

    def calib_save_item(self, body: dict) -> dict:
        kind = body.get("kind", "")
        self.sync_stm32()
        with self.state_lock:
            angles = list(self.state["angles"])
            c_px = list(self.state["clicked_px"])

        extra: dict = {}
        if kind == "observe":
            self.tray_lock.clear_reference()
            with self.state_lock:
                self.calib["observe"] = angles
                self._tray_lock_shift = (0.0, 0.0, 0.0)
                self.state["note"] = f"Đã lưu OBSERVE = {angles} (đang tự căn khử rơ răng & khóa khay mới...)"
            self.log(f"[CALIB] OBSERVE = {angles}")
            self.enqueue_task({"kind": "observe_canonical", "label": "Tự căn khử rơ răng cho OBSERVE vừa lưu..."})
        elif kind == "corner_px":
            cname = str(body.get("name", ""))
            if cname not in ("C1", "C2", "C3", "C4"):
                return {"ok": False, "error": "Corner must be C1..C4"}
            if "x" in body and "y" in body and body["x"] is not None and body["y"] is not None:
                px = [
                    max(0, min(639, int(round(float(body["x"]))))),
                    max(0, min(479, int(round(float(body["y"]))))),
                ]
                used_src = "Click trực tiếp"
                with self.state_lock:
                    self._click_fresh = False
            else:
                src = str(body.get("source", "auto"))
                px, used_src = self._pick_calib_pixel(src, allow_stale_click=False)
                if px is None:
                    return {"ok": False, "error": used_src}
            with self.state_lock:
                corners = self.calib.setdefault("corners", {})
                # Block clicking the exact same spot as another corner (e.g. clicking center [320,240] twice!)
                for other_k, other_v in corners.items():
                    if other_k != cname and _corner_has_px(corners, other_k):
                        ox, oy = other_v["pixel"]
                        if ((px[0] - ox) ** 2 + (px[1] - oy) ** 2) < (35 * 35):
                            return {
                                "ok": False,
                                "error": (
                                    f"Điểm [{px[0]}, {px[1]}] bị TRÙNG chỗ với {other_k} [{ox}, {oy}]! "
                                    f"Giữ robot ĐỨNG YÊN ở OBSERVE rồi click vào góc {cname} khác vị trí trên ảnh!"
                                ),
                            }
                entry = corners.setdefault(cname, {})
                entry["pixel"] = px
                self.state["clicked_px"] = list(px)
                self.state["note"] = f"Đã lưu ảnh {cname} = {px} ({used_src})"
            self.log(f"[CALIB] {cname} PIXEL = {px} ({used_src})")
            extra = {"pixel": px, "source": used_src}
        elif kind == "corner_angles":
            cname = str(body.get("name", ""))
            if cname not in ("C1", "C2", "C3", "C4"):
                return {"ok": False, "error": "Corner must be C1..C4"}
            warn_parts = []
            if angles[1] <= 8 or angles[1] >= 172:
                warn_parts.append(f"J2={angles[1]}° sát cữ")
            if angles[4] <= 8 or angles[4] >= 172:
                warn_parts.append(f"J5={angles[4]}° sát cữ")
            with self.state_lock:
                # Always store open-gripper J6 in corner pose even if user test-clamped the block during alignment!
                go_val = int(self.calib.get("grip_open", self.args.grip_open))
                save_ang = list(angles[:5]) + [go_val]
                corners = self.calib.setdefault("corners", {})
                for other_k, other_v in corners.items():
                    if other_k != cname and isinstance(other_v, dict) and other_v.get("angles") == save_ang:
                        warn_parts.append(f"trùng hệt góc {other_k} (nhớ lái tay sang góc mới!)")
                        break
                entry = corners.setdefault(cname, {})
                entry["angles"] = save_ang
                warn_msg = "; ".join(warn_parts)
                self.state["note"] = (
                    f"Đã lưu góc tay {cname} = {save_ang}" + (f" ⚠️ {warn_msg}" if warn_msg else "")
                )
            self.log(f"[CALIB] {cname} ANGLES = {save_ang}" + (f" [WARN: {warn_msg}]" if warn_msg else ""))
            extra = {"angles": save_ang, "warning": warn_msg}
        elif kind == "corner":
            cname = str(body.get("name", ""))
            if cname not in ("C1", "C2", "C3", "C4"):
                return {"ok": False, "error": "Corner must be C1..C4"}
            with self.state_lock:
                self.calib.setdefault("corners", {})[cname] = {"pixel": c_px, "angles": angles}
                self._click_fresh = False
                self.state["note"] = f"Đã lưu {cname}: px={c_px}, angles={angles}"
            self.log(f"[CALIB] {cname}: px={c_px} angles={angles}")
        elif kind == "bin":
            bname = str(body.get("name", ""))
            if bname not in ("vuong", "tam_giac", "tru_tron", "chu_nhat"):
                return {"ok": False, "error": "Invalid bin name"}
            with self.state_lock:
                self.calib.setdefault("bins", {})[bname] = angles
                self.state["note"] = f"Đã lưu Ô thả {SHAPE_VI[bname]} = {angles}"
            self.log(f"[CALIB] BIN_{bname} = {angles}")
        elif kind == "grip_open":
            val = int(body.get("value", angles[5]))
            with self.state_lock:
                self.calib["grip_open"] = val
                if isinstance(self.calib.get("observe"), list) and len(self.calib["observe"]) == 6:
                    self.calib["observe"][5] = val
                self.state["note"] = f"Đã lưu Góc MỞ kẹp = {val}° (tự áp dụng cho toàn bộ C1–C4, P1..Pn & OBSERVE!)"
            self.log(f"[CALIB] grip_open = {val}")
        elif kind == "grip_close":
            val = int(body.get("value", angles[5]))
            with self.state_lock:
                self.calib["grip_close"] = val
                self.state["note"] = f"Đã lưu Góc ĐÓNG kẹp = {val}°"
            self.log(f"[CALIB] grip_close = {val}")
        elif kind == "lift":
            with self.state_lock:
                self.calib["lift_j2_delta"] = int(body.get("lift_j2_delta", self.calib.get("lift_j2_delta", 18)))
                self.calib["lift_j3_delta"] = int(body.get("lift_j3_delta", self.calib.get("lift_j3_delta", -10)))
                if "grip_squeeze_deg" in body:
                    self.calib["grip_squeeze_deg"] = max(0, min(20, int(body["grip_squeeze_deg"])))
            self.log(
                f"[CALIB] lift_j2={self.calib['lift_j2_delta']} lift_j3={self.calib['lift_j3_delta']} "
                f"squeeze={self.calib.get('grip_squeeze_deg', 8)}"
            )
        else:
            return {"ok": False, "error": f"Unknown calib kind: {kind}"}
        self._persist_calib()
        return {"ok": True, "calib": self.get_calib_snapshot(), **extra}

    def calib_clear_corners(self) -> dict:
        """Clear ONLY C1..C4 & extra TPS points (keep OBSERVE, gripper, and bins intact!)."""
        with self.state_lock:
            self.calib["corners"] = {}
            self.calib["extra_points"] = []
            self._click_fresh = False
            self._tps_pending_px = None
            self.calib_unmask_roi = True
            self.state["note"] = "Đã xóa riêng 4 góc C1–C4 & điểm bù TPS (giữ nguyên Kẹp, OBSERVE và 4 Ô thả)!"
        self._persist_calib()
        self.log("[CALIB] Đã xóa riêng 4 góc C1–C4 & điểm bù TPS để chấm lại")
        return {"ok": True, "calib": self.get_calib_snapshot()}

    def calib_extra_px(self, body: dict) -> dict:
        """Step 1 of TPS teach-by-correction: capture live AI block red dot (or explicit click) at OBSERVE."""
        if "x" in body and "y" in body and body["x"] is not None and body["y"] is not None:
            px = [
                max(0, min(639, int(round(float(body["x"]))))),
                max(0, min(479, int(round(float(body["y"]))))),
            ]
            used_src = "Click trực tiếp"
        else:
            px, used_src = self._pick_calib_pixel(str(body.get("source", "ai")), allow_stale_click=False)
            if px is None:
                return {"ok": False, "error": used_src}
        with self.state_lock:
            tl_dx, tl_dy, tl_sc = self._tray_lock_shift
            tl_ready = self.tray_lock.has_reference
            tl_en = bool(self.calib.get("tray_lock_enabled", False))
        if tl_en and tl_ready and tl_sc >= 0.78 and (abs(tl_dx) >= 0.5 or abs(tl_dy) >= 0.5):
            px = [
                max(0, min(639, int(round(px[0] - tl_dx)))),
                max(0, min(479, int(round(px[1] - tl_dy)))),
            ]
        with self.state_lock:
            self._tps_pending_px = list(px)
            self.state["note"] = f"TPS Bước 1/2: Đã khóa tâm khối [{px[0]}, {px[1]}] ({used_src}) — giờ lái kẹp ôm khối rồi bấm Lưu điểm bù!"
        self.log(f"[CALIB TPS] Pending px={px} ({used_src})")
        return {"ok": True, "pixel": px, "source": used_src, "calib": self.get_calib_snapshot()}

    def calib_extra_save(self, body: dict) -> dict:
        """Step 2 of TPS teach-by-correction: bind current 6 servo angles to pending pixel & persist."""
        self.sync_stm32()
        with self.state_lock:
            px = list(self._tps_pending_px) if self._tps_pending_px else None
            go_val = int(self.calib.get("grip_open", self.args.grip_open))
            angles = list(self.state["angles"][:5]) + [go_val]
            if px is None:
                return {"ok": False, "error": "Hãy bấm '🔴 1. Chụp tâm khối AI' ở OBSERVE trước rồi mới lái tay lưu điểm bù!"}
            extra_pts = self.calib.setdefault("extra_points", [])
            # Replace existing extra point if within 20 px, otherwise append new P#
            replaced_name = None
            for ep in extra_pts:
                if isinstance(ep, dict) and isinstance(ep.get("pixel"), list) and len(ep["pixel"]) == 2:
                    if ((ep["pixel"][0] - px[0]) ** 2 + (ep["pixel"][1] - px[1]) ** 2) < (20 * 20):
                        ep["pixel"] = px
                        ep["angles"] = angles
                        replaced_name = ep.get("name", "P")
                        break
            if replaced_name is None:
                used_nums = set()
                for ep in extra_pts:
                    nm = str(ep.get("name", ""))
                    if nm.startswith("P") and nm[1:].isdigit():
                        used_nums.add(int(nm[1:]))
                nxt = 1
                while nxt in used_nums:
                    nxt += 1
                name = str(body.get("name") or f"P{nxt}")
                extra_pts.append({"name": name, "pixel": px, "angles": angles})
            else:
                name = replaced_name
            self._tps_pending_px = None
            total = 4 + len(extra_pts)
            self.state["note"] = f"Đã lưu điểm bù TPS {name}: px={px} -> {angles} (Chế độ TPS {total} điểm!)"
        self._persist_calib()
        self.log(f"[CALIB TPS] SAVED {name}: px={px} angles={angles} (total={total})")
        return {"ok": True, "name": name, "pixel": px, "angles": angles, "calib": self.get_calib_snapshot()}

    def calib_extra_delete(self, body: dict) -> dict:
        name = str(body.get("name", ""))
        with self.state_lock:
            extra_pts = self.calib.setdefault("extra_points", [])
            before = len(extra_pts)
            self.calib["extra_points"] = [ep for ep in extra_pts if str(ep.get("name", "")) != name]
            removed = before - len(self.calib["extra_points"])
            self.state["note"] = f"Đã xóa điểm bù TPS {name}" if removed else f"Không tìm thấy điểm {name}"
        if removed:
            self._persist_calib()
            self.log(f"[CALIB TPS] Deleted {name}")
        return {"ok": True, "removed": removed, "calib": self.get_calib_snapshot()}

    def calib_correct_last(self) -> dict:
        """1-Click Teach-by-Correction: pair last tested/picked AI pixel with current jogged angles -> TPS anchor."""
        self.sync_stm32()
        with self.state_lock:
            px = list(self._last_pick_px) if self._last_pick_px else None
            if px is None:
                return {
                    "ok": False,
                    "error": "Chưa có điểm vừa thử! Hãy về OBSERVE -> bấm '🎯 Thử hạ kẹp mở' trước, nếu lệch thì nhích tay vào giữa khối rồi bấm nút này.",
                }
            go_val = int(self.calib.get("grip_open", self.args.grip_open))
            trim = list(self.calib.get("grasp_trim", [0, 0, 0, 0, 0, 0]))
            if len(trim) < 5:
                trim = (trim + [0] * 6)[:6]
            cur_ang = list(self.state["angles"])
            # Store untrimmed base angles so interpolate_tray_angles + grasp_trim lands at exact cur_ang!
            save_ang = [
                int(np.clip(cur_ang[i] - (int(trim[i]) if i < 5 else 0), 0, 180))
                for i in range(5)
            ] + [go_val]

            extra_pts = self.calib.setdefault("extra_points", [])
            replaced_name = None
            for ep in extra_pts:
                if isinstance(ep, dict) and isinstance(ep.get("pixel"), (list, tuple)) and len(ep["pixel"]) == 2:
                    if ((ep["pixel"][0] - px[0]) ** 2 + (ep["pixel"][1] - px[1]) ** 2) < (24 * 24):
                        ep["pixel"] = px
                        ep["angles"] = save_ang
                        replaced_name = ep.get("name", "P")
                        break
            if replaced_name is None:
                used_nums = set()
                for ep in extra_pts:
                    nm = str(ep.get("name", ""))
                    if nm.startswith("P") and nm[1:].isdigit():
                        used_nums.add(int(nm[1:]))
                nxt = 1
                while nxt in used_nums:
                    nxt += 1
                name = f"P{nxt}"
                extra_pts.append({"name": name, "pixel": px, "angles": save_ang})
            else:
                name = replaced_name
            total = 4 + len(extra_pts)
            self.state["note"] = (
                f"✨ Đã TỰ HỌC sửa lệch {name} tại px={px} -> {save_ang} (Lưới TPS {total} điểm — gắp lại là trúng khít!)"
            )
        self._persist_calib()
        self.speaker.say("hoan_thanh")
        self.log(f"[AUTO-CORRECT TPS] SAVED {name}: px={px} angles={save_ang} (total={total})")
        return {"ok": True, "name": name, "pixel": px, "angles": save_ang, "calib": self.get_calib_snapshot()}

    def calib_update_trim(self, body: dict) -> dict:
        """Global 1-click grasp fine-trim [dJ1..dJ5, 0] to shift entire pick plane without re-picking corners."""
        with self.state_lock:
            cur = list(self.calib.get("grasp_trim", [0, 0, 0, 0, 0, 0]))
            if len(cur) < 6:
                cur = (cur + [0] * 6)[:6]
            if body.get("reset"):
                cur = [0, 0, 0, 0, 0, 0]
            elif isinstance(body.get("delta"), list) and len(body["delta"]) >= 5:
                for i in range(5):
                    cur[i] = int(np.clip(int(cur[i]) + int(body["delta"][i]), -25, 25))
                cur[5] = 0
            elif isinstance(body.get("trim"), list) and len(body["trim"]) >= 5:
                for i in range(5):
                    cur[i] = int(np.clip(int(body["trim"][i]), -25, 25))
                cur[5] = 0
            self.calib["grasp_trim"] = cur
            self.state["note"] = f"Đã cập nhật bù tinh chỉnh gắp toàn khay: ΔJ1..J5 = {cur[:5]}°"
        self._persist_calib()
        self.log(f"[CALIB TRIM] grasp_trim = {cur}")
        return {"ok": True, "grasp_trim": cur, "calib": self.get_calib_snapshot()}

    def update_control_settings(self, body: dict) -> dict:
        """Update IBVS controller mode (PID / Fuzzy-PID / KSMC), Kalman filter, Quintic, and Closed-Loop Retry."""
        with self.state_lock:
            if "mode" in body and str(body["mode"]) in DiscretePIDController.VALID_MODES:
                new_m = str(body["mode"])
                if new_m != self.pid_ibvs.mode:
                    self.pid_ibvs.mode = new_m
                    self.pid_ibvs.clear_history()
            if "kp" in body:
                self.pid_ibvs.kp = float(np.clip(float(body["kp"]), 0.002, 0.15))
            if "ki" in body:
                self.pid_ibvs.ki = float(np.clip(float(body["ki"]), 0.0, 0.05))
            if "kd" in body:
                self.pid_ibvs.kd = float(np.clip(float(body["kd"]), 0.0, 0.05))
            if "deadband_px" in body:
                self.pid_ibvs.deadband_px = int(np.clip(int(body["deadband_px"]), 6, 80))
            if "kalman_enabled" in body:
                self.kalman_2d.enabled = bool(body["kalman_enabled"])
                self.kalman_2d.reset()
            if "use_quintic" in body:
                self.use_quintic = bool(body["use_quintic"])
            if "closed_loop_retry" in body:
                self.closed_loop_retry = bool(body["closed_loop_retry"])
            if body.get("reset_pid"):
                self.pid_ibvs.clear_history()
            if body.get("reset_exp"):
                self.exp_records.clear()
                self.exp_summary = {
            "total": 0,
            "ok_first": 0,
            "ok_retry": 0,
            "unverified": 0,
            "by_shape": {"vuong": 0, "tam_giac": 0, "tru_tron": 0, "chu_nhat": 0},
        }
            self.state["note"] = (
                f"Điều khiển [{self.pid_ibvs.mode.upper()}]: Kp={self.pid_ibvs.kp:.3f}, Ki={self.pid_ibvs.ki:.3f}, Kd={self.pid_ibvs.kd:.3f} "
                f"| Kalman={'BẬT' if self.kalman_2d.enabled else 'TẮT'} | Quintic={'BẬT' if self.use_quintic else 'TẮT'}"
            )
        self.log(
            f"[CONTROL] mode={self.pid_ibvs.mode} PID=({self.pid_ibvs.kp:.4f},{self.pid_ibvs.ki:.4f},{self.pid_ibvs.kd:.4f}) "
            f"db={self.pid_ibvs.deadband_px}px kalman={self.kalman_2d.enabled} quintic={self.use_quintic} retry={self.closed_loop_retry}"
        )
        return {
            "ok": True,
            "pid": self.pid_ibvs.snapshot(),
            "control": {
                "use_quintic": self.use_quintic,
                "closed_loop_retry": self.closed_loop_retry,
                "kalman_enabled": self.kalman_2d.enabled,
            },
        }

    def export_experiment_csv(self) -> bytes:
        """Export UTF-8 BOM CSV containing both Pick-and-Place trial logs and IBVS step-response telemetry."""
        with self.state_lock:
            recs = list(self.exp_records)
            summ = dict(self.exp_summary)
            pid_snap = self.pid_ibvs.snapshot()
        lines = [
            "# BAO CAO THUC NGHIEM ROBOT 6-DOF DUAL-AI (VISION + VOICE + CLOSED-LOOP CONTROL)",
            f"# Tong chu trinh gap,{summ['total']},Thanh cong lan 1,{summ['ok_first']},Phuc hoi vong kin Retry,{summ['ok_retry']}",
            f"# Bo dieu khien IBVS,{pid_snap['mode']},RMSE (px),{pid_snap['metrics']['rmse_px']},Ess (px),{pid_snap['metrics']['ess_px']},Overshoot (%),{pid_snap['metrics']['overshoot_pct']},Settling Ts (s),{pid_snap['metrics']['settling_s']}",
            "",
            "=== BANG 1: NHAT KY CHU TRINH GAP VA PHAN LOAI ===",
            "Thoi_gian,Hinh_dang,Mau_sac,Pixel_X,Pixel_Y,Goc_khop_S1_S6,Thoi_gian_chu_trinh_s,Co_Retry_vong_kin,Xac_nhan_thanh_cong,Quy_dao_Quintic",
        ]
        for r in recs:
            g_str = " ".join(str(x) for x in r["grasp"])
            lines.append(
                f"{r['time']},{r['shape']},{r['color']},{r['gx']},{r['gy']},{g_str},{r['duration_s']},{r['retried']},{r['verified_ok']},{r['quintic']}"
            )
        lines.extend(
            [
                "",
                "=== BANG 2: DAP UNG SAI SO THOI GIAN THUC BO DIEU KHIEN THI GIAC (IBVS) ===",
                "Thoi_gian_s,Thuat_toan,Sai_so_e_px,Tin_hieu_dieu_khien_u_deg,Goc_de_S1_deg",
            ]
        )
        for h in pid_snap["history"]:
            lines.append(f"{h['t']},{h.get('m', pid_snap['mode'])},{h['e']},{h['u']},{h['s1']}")
        return ("\ufeff" + "\n".join(lines) + "\n").encode("utf-8")

    def ik_solve_or_move(self, body: dict, move: bool = False) -> dict:
        """Solve Analytical + DLS Jacobian IK for Cartesian TCP (x_mm, y_mm, z_mm, pitch_deg) and optionally move."""
        cfg = self._kinematic_cfg()
        with self.state_lock:
            cur_angles = list(self.state["angles"])
            lims = [list(p) for p in self.state["joint_limits"]]
        cur_fk = forward_kinematics_dh(cur_angles, cfg=cfg)
        x_mm = float(body.get("x_mm", cur_fk["x_mm"]))
        y_mm = float(body.get("y_mm", cur_fk["y_mm"]))
        z_mm = float(body.get("z_mm", cur_fk["z_mm"]))
        pitch_deg = float(body.get("pitch_deg", cur_fk["pitch_deg"]))
        roll_deg = float(body.get("roll_deg", 0.0))
        grip_deg = float(body.get("grip_deg", cur_angles[5]))

        sol = inverse_kinematics_6dof(
            x_mm=x_mm,
            y_mm=y_mm,
            z_mm=z_mm,
            pitch_deg=pitch_deg,
            roll_deg=roll_deg,
            grip_deg=grip_deg,
            joint_limits=lims,
            cfg=cfg,
        )
        if not sol.get("ok"):
            return sol
        if move:
            self.enqueue_task({"kind": "ik_move", "angles": sol["servo_angles"], "xyz_mm": [x_mm, y_mm, z_mm]})
        return sol

    def trajectory_plan(self, body: dict) -> dict:
        mode = str(body.get("mode", "circle"))
        cfg = self._kinematic_cfg()
        with self.state_lock:
            cur_angles = list(self.state["angles"])
            lims = [list(p) for p in self.state["joint_limits"]]
            calib_snap = json.loads(json.dumps(self.calib))
        res = plan_trajectory_studio(
            mode=mode,
            params=body,
            start_angles=cur_angles,
            joint_limits=lims,
            calib=calib_snap,
            cfg=cfg,
        )
        if res.get("ok"):
            with self.state_lock:
                self.traj_state["planned_xyz"] = list(res.get("sampled_xyz", []))
        return res

    def trajectory_run(self, body: dict) -> dict:
        plan = self.trajectory_plan(body)
        if not plan.get("ok"):
            return plan
        speed = max(1, min(12, int(body.get("speed", self.state.get("speed", 3)))))
        loop = bool(body.get("loop", False))
        use_q = bool(body.get("use_quintic", self.use_quintic))
        if bool(body.get("clear_trail", True)):
            with self.state_lock:
                self.tcp_trail.clear()
                self._last_trail_xyz = None
        self.abort_event.set()
        self.enqueue_task({
            "kind": "trajectory",
            "name": plan["name"],
            "waypoints": plan["waypoints"],
            "planned_xyz": plan["sampled_xyz"],
            "speed": speed,
            "loop": loop,
            "use_quintic": use_q,
        })
        return {
            "ok": True,
            "name": plan["name"],
            "duration_s": plan["duration_s"],
            "point_count": plan["point_count"],
            "plan": plan,
        }

    def trajectory_save(self, body: dict) -> dict:
        name = str(body.get("name", "")).strip()[:48]
        wps = body.get("waypoints", [])
        if not name:
            return {"ok": False, "error": "Vui lòng nhập tên quỹ đạo trước khi lưu!"}
        if not isinstance(wps, list) or len(wps) < 2:
            return {"ok": False, "error": "Cần ít nhất 2 điểm để lưu quỹ đạo!"}
        cleaned = []
        for idx, w in enumerate(wps, 1):
            if not isinstance(w, dict) or not isinstance(w.get("angles"), (list, tuple)) or len(w["angles"]) < 6:
                continue
            cleaned.append({
                "name": str(w.get("name") or f"Điểm {idx}")[:24],
                "angles": [int(max(0, min(180, round(float(a))))) for a in w["angles"][:6]],
                "dwell_s": round(max(0.0, min(5.0, float(w.get("dwell_s", 0.15)))), 2),
            })
        if len(cleaned) < 2:
            return {"ok": False, "error": "Các điểm quỹ đạo không hợp lệ!"}
        tid = "tr_" + secrets.token_hex(4)
        entry = {"id": tid, "name": name, "waypoints": cleaned, "created_at": strftime("%d/%m %H:%M")}
        with self.state_lock:
            self.saved_trajectories = [t for t in self.saved_trajectories if t.get("name") != name]
            self.saved_trajectories.insert(0, entry)
            self.saved_trajectories = self.saved_trajectories[:30]
        self._persist_saved_trajectories()
        self.log(f"[TRAJ SAVE] Đã lưu quỹ đạo '{name}' ({len(cleaned)} điểm)")
        return {"ok": True, "item": entry, "saved_trajectories": list(self.saved_trajectories)}

    def trajectory_delete(self, body: dict) -> dict:
        tid = str(body.get("id", "")).strip()
        with self.state_lock:
            before = len(self.saved_trajectories)
            self.saved_trajectories = [t for t in self.saved_trajectories if t.get("id") != tid]
            deleted = len(self.saved_trajectories) < before
        if deleted:
            self._persist_saved_trajectories()
        return {"ok": True, "saved_trajectories": list(self.saved_trajectories)}

    def clear_tcp_trail(self) -> dict:
        with self.state_lock:
            self.tcp_trail.clear()
            self._last_trail_xyz = None
            self.traj_state["planned_xyz"] = []
        return {"ok": True}

    def get_capture_count(self) -> int:
        if not self.capture_dir.is_dir():
            return 0
        try:
            return sum(1 for p in self.capture_dir.iterdir() if p.is_file() and p.suffix.lower() in (".jpg", ".jpeg", ".png"))
        except Exception:
            return 0

    def capture_raw_dataset_photo(self, tag: str = "") -> dict:
        """Save 100% clean RAW 640x480 BGR camera frame (ZERO overlays/boxes/lines) for Roboflow training."""
        with self.state_lock:
            frm = None if self.latest_bgr is None else self.latest_bgr.copy()
        if frm is None or frm.size == 0:
            return {"ok": False, "error": "Chưa có khung hình từ camera để chụp!"}
        self.capture_dir.mkdir(parents=True, exist_ok=True)
        cnt = self.get_capture_count() + 1
        clean_tag = "".join(ch for ch in str(tag or "").strip().lower() if ch.isalnum() or ch in ("_", "-"))[:18]
        prefix = f"eih_{clean_tag}_" if clean_tag else "eih_"
        fname = f"{prefix}{strftime('%Y%m%d_%H%M%S')}_{cnt:04d}.jpg"
        fpath = self.capture_dir / fname
        ok = bool(cv2.imwrite(str(fpath), frm, [int(cv2.IMWRITE_JPEG_QUALITY), 95]))
        if not ok:
            return {"ok": False, "error": "Không ghi được file ảnh xuống thẻ nhớ Pi 5!"}
        total = self.get_capture_count()
        with self.state_lock:
            self.state["note"] = f"📸 Đã chụp ảnh Raw sạch #{total}: {fname} (640x480, không dính khung AI)"
        self.log(f"[DATASET SNAP] #{total} -> {fpath.name}")
        return {"ok": True, "filename": fname, "count": total}

    def export_captured_dataset_zip(self) -> tuple[bytes, int]:
        buf = io.BytesIO()
        files = sorted(
            [p for p in self.capture_dir.iterdir() if p.is_file() and p.suffix.lower() in (".jpg", ".jpeg", ".png")]
        ) if self.capture_dir.is_dir() else []
        with zipfile.ZipFile(buf, "w", compression=zipfile.ZIP_DEFLATED) as zf:
            for p in files:
                zf.write(p, arcname=p.name)
        return buf.getvalue(), len(files)

    def clear_captured_dataset(self) -> dict:
        removed = 0
        if self.capture_dir.is_dir():
            for p in list(self.capture_dir.iterdir()):
                if p.is_file() and p.suffix.lower() in (".jpg", ".jpeg", ".png"):
                    try:
                        p.unlink()
                        removed += 1
                    except Exception:
                        pass
        self.log(f"[DATASET] Đã xóa {removed} ảnh Raw trong captured_dataset/")
        return {"ok": True, "removed": removed, "count": self.get_capture_count()}

    def update_twin_config(self, body: dict) -> dict:
        mode = str(body.get("mode", "match_observe"))
        with self.state_lock:
            if mode == "standard":
                self.calib.pop("twin_neutral", None)
                msg = "Đã đặt mô hình 3D về thông số DH tiêu chuẩn (Brazo 4.0)!"
            elif mode == "match_observe":
                obs = self.calib.get("observe") or self.state["angles"]
                self.calib["twin_neutral"] = {
                    "s1_zero": float(obs[0]),
                    "s2_offset": round(98.0 - float(obs[1]), 1),
                    "s3_zero": round(float(obs[2]) - 92.0, 1),
                    "s4_zero": float(obs[3]),
                    "s5_zero": round(float(obs[4]) + 28.0, 1),
                }
                msg = f"Đã đồng bộ gốc 3D khớp 1:1 với tư thế OBSERVE thực {list(obs[:5])}!"
            elif mode == "custom" and isinstance(body.get("neutral"), dict):
                cur = self._kinematic_cfg()
                for k in ("s1_zero", "s2_offset", "s3_zero", "s4_zero", "s5_zero"):
                    if k in body["neutral"]:
                        cur[k] = round(float(body["neutral"][k]), 1)
                self.calib["twin_neutral"] = cur
                msg = "Đã cập nhật hệ số gốc mô hình 3D!"
            else:
                return {"ok": False, "error": "Chế độ twin_config không hợp lệ"}
            self.tcp_trail.clear()
            self._last_trail_xyz = None
            self.state["note"] = msg
        self._persist_calib()
        self.log(f"[3D TWIN] {msg}")
        return {"ok": True, "twin_cfg": self._kinematic_cfg()}

    def calib_set_mode(self, active: bool) -> dict:
        with self.state_lock:
            self.calib_unmask_roi = bool(active)
        return {"ok": True, "unmask_roi": self.calib_unmask_roi}

    def calib_goto(self, body: dict) -> dict:
        kind = body.get("kind", "")
        if kind == "observe":
            with self.state_lock:
                has_obs = bool(self.calib.get("observe"))
            if not has_obs:
                return {"ok": False, "error": "Chưa lưu góc tay cho OBSERVE!"}
            self.go_observe(blocking=False)
            return {"ok": True}
        with self.state_lock:
            if kind == "corner":
                c = self.calib.get("corners", {}).get(str(body.get("name", "")))
                pose = c.get("angles") if isinstance(c, dict) else None
            elif kind == "extra":
                nm = str(body.get("name", ""))
                pose = next(
                    (ep.get("angles") for ep in self.calib.get("extra_points", []) if isinstance(ep, dict) and ep.get("name") == nm),
                    None,
                )
            elif kind == "bin":
                pose = self.calib.get("bins", {}).get(str(body.get("name", "")))
            else:
                pose = None
        if not pose:
            return {"ok": False, "error": "Chưa lưu góc tay cho điểm này!"}
        if kind in ("corner", "extra"):
            lbl = str(body.get("name", kind.upper()))
            self.enqueue_task({"kind": "goto_cal_point", "pose": list(pose), "label": lbl})
            return {"ok": True}
        self.set_all_servos(pose, label=f"GOTO_{kind.upper()}")
        return {"ok": True}

    def calib_lock_tray_ref(self) -> dict:
        """Capture & persist current settled OBSERVE frame as Visual Tray-Lock reference (zero OBSERVE drift!)."""
        with self.state_lock:
            frm = self._latest_observe_bgr.copy() if self._latest_observe_bgr is not None else None
        if frm is None:
            return {
                "ok": False,
                "error": "Hãy bấm '👀 Về OBSERVE' để robot đứng đúng tư thế nhìn khay trước khi bấm Khóa Khay!",
            }
        ok = self.tray_lock.capture_reference(frm)
        if not ok:
            return {"ok": False, "error": "Không chụp được ảnh khay chuẩn từ camera!"}
        with self.state_lock:
            self._tray_lock_shift = (0.0, 0.0, 1.0)
            self.calib["tray_lock_enabled"] = True
            self.state["note"] = "🔒 Đã chụp ảnh Khóa Khay Chuẩn & BẬT Tray-Lock!"
        self._persist_calib()
        self.log(f"[TRAY-LOCK] Đã lưu ảnh Khóa Khay Chuẩn -> {self.tray_lock.ref_path}")
        self.speaker.say("hoan_thanh")
        return {"ok": True, "calib": self.get_calib_snapshot()}

    def calib_test_point(self, body: dict) -> dict:
        """Move open gripper to currently detected block (or clicked pixel) to verify C1..C4 accuracy."""
        with self.state_lock:
            corners = self.calib.get("corners", {})
            ok_quad = is_valid_corner_quad(corners) and all(
                _corner_has_angles(corners, k) for k in ("C1", "C2", "C3", "C4")
            )
        if not ok_quad:
            return {"ok": False, "error": "Cần lưu đủ Ảnh & Góc tay hợp lệ cho cả C1–C4 trước khi thử chạm!"}
        if "x" in body and "y" in body and body["x"] is not None and body["y"] is not None:
            px = [
                max(0, min(639, int(round(float(body["x"]))))),
                max(0, min(479, int(round(float(body["y"]))))),
            ]
            used_src = "Click tay"
        else:
            src = str(body.get("source", "auto"))
            px, used_src = self._pick_calib_pixel(src, allow_stale_click=True)
            if px is None:
                return {"ok": False, "error": used_src}
        self.enqueue_task({"kind": "test_reach", "gx": px[0], "gy": px[1]})
        return {"ok": True, "pixel": px, "source": used_src}

    def calib_commit(self) -> dict:
        self._persist_calib()
        with self.state_lock:
            self.calib_unmask_roi = False
            self.state["note"] = f"Đã lưu {self.calib_path.name} thành công!"
        self.log(f"[CALIB] SAVED -> {self.calib_path}")
        self.speaker.say("hoan_thanh")
        return {"ok": True, "path": str(self.calib_path)}

    def calib_reset(self) -> dict:
        with self.state_lock:
            self.calib = self._default_calib()
            self._click_fresh = False
            self.calib_unmask_roi = False
            self.state["note"] = "Đã xóa toàn bộ dữ liệu Calibrate"
        if self.calib_path.is_file():
            self.calib_path.unlink()
            self.calib_saved_on_disk = False
        self.log("[CALIB] Đã reset robot_calib.json")
        return {"ok": True, "calib": self.get_calib_snapshot()}

    def calib_fix_corners(self, mode: str = "auto") -> dict:
        """Swap C3 and C4 (pixels+angles, or only angles/pixels) to fix Z-order vs clockwise mismatch."""
        with self.state_lock:
            corners = self.calib.get("corners", {})
            if "C3" not in corners or "C4" not in corners:
                return {"ok": False, "error": "Cần lưu đủ C3 và C4 trước khi hoán đổi!"}
            crossed = _corners_are_crossed(corners)
            j1_swapped = _corners_j1_swapped(corners)
            eff_mode = mode
            if eff_mode == "auto":
                if crossed and j1_swapped:
                    eff_mode = "both"
                elif crossed:
                    eff_mode = "pixels"
                elif j1_swapped:
                    eff_mode = "angles"
                else:
                    eff_mode = "both"

            if eff_mode == "pixels":
                p3 = corners["C3"].get("pixel")
                p4 = corners["C4"].get("pixel")
                corners["C3"]["pixel"], corners["C4"]["pixel"] = p4, p3
                msg = "Đã hoán đổi tọa độ ảnh C3 ↔ C4 theo chiều kim đồng hồ!"
            elif eff_mode == "angles":
                a3 = corners["C3"].get("angles")
                a4 = corners["C4"].get("angles")
                corners["C3"]["angles"], corners["C4"]["angles"] = a4, a3
                msg = "Đã hoán đổi góc tay J1–J6 của C3 ↔ C4 cho khớp trái-phải!"
            else:
                corners["C3"], corners["C4"] = corners["C4"], corners["C3"]
                msg = "Đã hoán đổi cả Ảnh & Góc tay C3 ↔ C4 theo chiều kim đồng hồ!"
            self.state["note"] = msg
        self._persist_calib()
        self.log(f"[CALIB] {msg} (mode={eff_mode})")
        return {"ok": True, "mode": eff_mode, "calib": self.get_calib_snapshot()}

    def _save_app_config(self):
        try:
            data = {"admin_pin": self.admin_pin, "guest_readonly": self.guest_readonly}
            self.config_path.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
        except Exception as exc:
            self.log(f"[CONFIG] Không lưu được app_config.json: {exc}")

    def is_valid_admin_token(self, token: str | None) -> bool:
        if not token:
            return False
        with self.state_lock:
            return token in self.admin_tokens

    def admin_login(self, pin: str, ip: str, device: str) -> dict:
        if str(pin).strip() != self.admin_pin:
            self.log(f"[AUTH] Sai mã PIN Quản trị từ {ip} ({device})")
            return {"ok": False, "error": "Sai mã PIN Quản trị!"}
        tok = secrets.token_urlsafe(24)
        with self.state_lock:
            self.admin_tokens[tok] = {"ip": ip, "device": device, "ts": time()}
            # Keep last 30 sessions max
            if len(self.admin_tokens) > 30:
                oldest = sorted(self.admin_tokens.items(), key=lambda kv: kv[1]["ts"])[:10]
                for k, _ in oldest:
                    self.admin_tokens.pop(k, None)
        self.log(f"[AUTH] Mở khóa Quản trị thành công từ {ip} ({device})")
        return {"ok": True, "token": tok}

    def admin_logout(self, token: str | None) -> dict:
        with self.state_lock:
            if token:
                self.admin_tokens.pop(token, None)
        return {"ok": True}

    def change_admin_pin(self, old_pin: str, new_pin: str) -> dict:
        old_s = str(old_pin).strip()
        new_s = str(new_pin).strip()
        if old_s != self.admin_pin:
            return {"ok": False, "error": "Mã PIN cũ không đúng!"}
        if len(new_s) < 4 or len(new_s) > 12 or not new_s.isdigit():
            return {"ok": False, "error": "Mã PIN mới phải gồm 4 đến 12 chữ số!"}
        with self.state_lock:
            self.admin_pin = new_s
        self._save_app_config()
        self.log("[AUTH] Đã đổi mã PIN Quản trị thành công")
        return {"ok": True}

    def set_admin_settings(self, body: dict) -> dict:
        with self.state_lock:
            if "guest_readonly" in body:
                self.guest_readonly = bool(body["guest_readonly"])
                self.state["note"] = (
                    "Quản trị viên đã bật chế độ Chỉ Xem cho Khách"
                    if self.guest_readonly
                    else "Đã mở lại quyền điều khiển cho Khách"
                )
        self._save_app_config()
        self.log(f"[ADMIN] guest_readonly={self.guest_readonly}")
        return {"ok": True, "guest_readonly": self.guest_readonly}

    def touch_client(self, client_id: str, ip: str, device: str, is_admin: bool):
        now = time()
        cid = (client_id or f"ip-{ip}")[:40]
        with self.state_lock:
            self.clients[cid] = {
                "id": cid,
                "ip": ip,
                "device": device,
                "role": "Admin" if is_admin else "Khách",
                "ts": now,
            }
            stale = [k for k, v in self.clients.items() if now - v["ts"] > 10.0]
            for k in stale:
                self.clients.pop(k, None)

    def get_connect_info(self) -> dict:
        port = int(self.args.http_port)
        ips = get_local_ips()
        hostname = socket.gethostname()
        urls = [f"http://{ip}:{port}" for ip in ips]
        mdns_url = f"http://{hostname}.local:{port}"
        if mdns_url not in urls:
            urls.append(mdns_url)
        return {
            "ips": ips,
            "port": port,
            "hostname": hostname,
            "urls": urls,
            "default_url": urls[0],
        }

    def get_calib_snapshot(self) -> dict:
        with self.state_lock:
            snap = json.loads(json.dumps(self.calib))
            corners = snap.get("corners", {})
            snap["saved_on_disk"] = self.calib_saved_on_disk
            snap["grasp_trim"] = list(snap.get("grasp_trim", [0, 0, 0, 0, 0, 0]))
            snap["extra_points"] = list(snap.get("extra_points", []))
            snap["tps_pending_px"] = list(self._tps_pending_px) if self._tps_pending_px else None
            snap["last_pick_px"] = list(self._last_pick_px) if self._last_pick_px else None
            snap["hover_target_px"] = list(snap["hover_target_px"]) if isinstance(snap.get("hover_target_px"), (list, tuple)) else None
            snap["hover_lift_j2"] = int(snap.get("hover_lift_j2", snap.get("lift_j2_delta", 20)))
            snap["eye_in_hand_enabled"] = bool(snap.get("eye_in_hand_enabled", False))
            snap["slot_snap_enabled"] = bool(snap.get("slot_snap_enabled", False))
            snap["slot_snap_radius_px"] = int(snap.get("slot_snap_radius_px", 85))
            snap["tray_lock_enabled"] = bool(snap.get("tray_lock_enabled", False))
            snap["tray_lock_ready"] = bool(self.tray_lock.has_reference)
            snap["tray_lock_shift"] = [round(self._tray_lock_shift[0], 1), round(self._tray_lock_shift[1], 1), round(self._tray_lock_shift[2], 2)]
            snap["corners_crossed"] = _corners_are_crossed(corners)
            snap["corners_duplicate_px"] = _corners_have_duplicate_px(corners)
            snap["corners_j1_swapped"] = _corners_j1_swapped(corners)
            snap["corners_near_limit"] = _corners_near_limit(corners)
            snap["corners_complete"] = all(
                _corner_has_px(corners, k) and _corner_has_angles(corners, k)
                for k in ("C1", "C2", "C3", "C4")
            )
            snap["ready"] = (
                snap["corners_complete"]
                and is_valid_corner_quad(corners)
                and not snap["corners_j1_swapped"]
                and len(snap.get("bins", {})) >= 1
            )
            return snap

    def get_state_snapshot(self, is_admin: bool = False) -> dict:
        with self.state_lock:
            snap = json.loads(json.dumps(self.state))
            snap["logs"] = list(self.logs)[-30:]
            snap["is_admin"] = bool(is_admin)
            snap["guest_readonly"] = bool(self.guest_readonly)
            now = time()
            active = [v for v in self.clients.values() if now - v["ts"] <= 10.0]
            snap["online_count"] = max(1, len(active))
            if is_admin:
                snap["clients"] = [
                    {"ip": c["ip"], "device": c["device"], "role": c["role"]}
                    for c in sorted(active, key=lambda x: x["ts"], reverse=True)
                ]
            else:
                snap["clients"] = []
            angles_copy = list(self.state["angles"])
            ctrl_cfg = {
                "use_quintic": bool(self.use_quintic),
                "closed_loop_retry": bool(self.closed_loop_retry),
                "kalman_enabled": bool(self.kalman_2d.enabled),
            }
            pid_snap = self.pid_ibvs.snapshot()
            exp_snap = dict(self.exp_summary)
            traj_snap = dict(self.traj_state)
            saved_traj = list(self.saved_trajectories)
        twin_cfg = self._kinematic_cfg()
        fk_now = forward_kinematics_dh(angles_copy, cfg=twin_cfg)
        with self.state_lock:
            self._append_tcp_trail(fk_now["tcp_mm"])
            trail_copy = list(self.tcp_trail)
        snap["calib"] = self.get_calib_snapshot()
        snap["fk"] = fk_now
        snap["twin_cfg"] = twin_cfg
        snap["tcp_trail"] = trail_copy
        snap["trajectory"] = traj_snap
        snap["saved_trajectories"] = saved_traj
        snap["pid"] = pid_snap
        snap["control"] = ctrl_cfg
        snap["experiment"] = exp_snap
        snap["capture_count"] = self.get_capture_count()
        return snap

    # ---------- Lifecycle ----------

    def start(self):
        t_cmd = Thread(target=self._command_worker, name="cmd-worker", daemon=True)
        t_vis = Thread(target=self._vision_worker, name="vision-worker", daemon=True)
        self._threads = [t_cmd, t_vis]
        t_cmd.start()
        t_vis.start()
        if self.voice_predictor is not None and self.mic_dev:
            t_voi = Thread(target=self._voice_worker, name="voice-worker", daemon=True)
            t_voi.start()
            self._threads.append(t_voi)
        self.speaker.say("ready")

    def stop(self):
        self.stop_event.set()
        self.abort_event.set()
        for t in self._threads:
            t.join(timeout=1.5)
        self.speaker.close()
        self.link.close()


def make_handler(ctrl: RobotWebController, html_path: Path):
    class RobotHTTPHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format, *args):
            # Keep terminal clean (only show robot logs, not 4Hz /api/state polls)
            pass

        def _send_json(self, obj: dict, status: int = 200):
            data = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _read_json(self) -> dict:
            length = int(self.headers.get("Content-Length", "0") or "0")
            if length <= 0:
                return {}
            raw = self.rfile.read(length)
            try:
                return json.loads(raw.decode("utf-8"))
            except Exception:
                return {}

        def _send_bytes(self, data: bytes, content_type: str, cache_control: str = "no-store"):
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", cache_control)
            self.end_headers()
            self.wfile.write(data)

        def _client_meta(self) -> tuple[str, str, str, bool]:
            ip = self.client_address[0] if self.client_address else "?"
            cid = self.headers.get("X-Client-Id", "")
            dev = _device_label_from_ua(self.headers.get("User-Agent", ""))
            tok = self.headers.get("X-Admin-Token", "")
            is_admin = ctrl.is_valid_admin_token(tok)
            return cid, ip, dev, is_admin

        def _require_admin(self, is_admin: bool) -> bool:
            if not is_admin:
                self._send_json(
                    {
                        "ok": False,
                        "need_admin": True,
                        "error": "Chức năng này bị khóa! Vui lòng mở khóa mã PIN Quản trị.",
                    },
                    status=403,
                )
                return False
            return True

        def _require_guest_control(self, is_admin: bool) -> bool:
            if not is_admin and ctrl.guest_readonly:
                self._send_json(
                    {
                        "ok": False,
                        "guest_readonly": True,
                        "error": "Quản trị viên đang bật chế độ Chỉ Xem cho Khách.",
                    },
                    status=403,
                )
                return False
            return True

        def do_GET(self):
            parsed = urlparse(self.path)
            path = parsed.path
            if path in ("/", "/index.html", "/app"):
                self._send_bytes(html_path.read_bytes(), "text/html; charset=utf-8")
                return

            if path == "/manifest.json":
                self._send_bytes(MANIFEST_JSON, "application/manifest+json; charset=utf-8", "public, max-age=3600")
                return

            if path == "/sw.js":
                self._send_bytes(SW_JS, "application/javascript; charset=utf-8", "no-cache")
                return

            if path in ("/icon-192.png", "/apple-touch-icon.png"):
                icon_p = ctrl.here / "icon_192.png"
                if icon_p.is_file():
                    self._send_bytes(icon_p.read_bytes(), "image/png", "public, max-age=86400")
                    return

            if path == "/icon-512.png":
                icon_p = ctrl.here / "icon_512.png"
                if icon_p.is_file():
                    self._send_bytes(icon_p.read_bytes(), "image/png", "public, max-age=86400")
                    return

            if path == "/qr":
                info = ctrl.get_connect_info()
                self._send_bytes(
                    render_qr_poster_html(info["urls"], info["default_url"], info["hostname"]),
                    "text/html; charset=utf-8",
                )
                return

            if path == "/api/connect_info":
                self._send_json(ctrl.get_connect_info())
                return

            if path == "/api/qr.svg":
                qs = parse_qs(parsed.query)
                info = ctrl.get_connect_info()
                target_url = (qs.get("url", [info["default_url"]])[0] or info["default_url"]).strip()[:130]
                svg = qr_to_svg(target_url, box_size=8, border=4).encode("utf-8")
                self._send_bytes(svg, "image/svg+xml; charset=utf-8", "no-store")
                return

            if path == "/api/state":
                cid, ip, dev, is_admin = self._client_meta()
                ctrl.touch_client(cid, ip, dev, is_admin)
                self._send_json(ctrl.get_state_snapshot(is_admin=is_admin))
                return

            if path == "/api/trajectory/list":
                self._send_json({"ok": True, "saved_trajectories": list(ctrl.saved_trajectories)})
                return

            if path == "/api/experiment/csv":
                csv_bytes = ctrl.export_experiment_csv()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/csv; charset=utf-8")
                self.send_header("Content-Disposition", 'attachment; filename="thuc_nghiem_robot_6dof.csv"')
                self.send_header("Content-Length", str(len(csv_bytes)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(csv_bytes)
                return

            if path == "/api/dataset/zip":
                zip_bytes, n_imgs = ctrl.export_captured_dataset_zip()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/zip")
                self.send_header("Content-Disposition", f'attachment; filename="eih_raw_dataset_{n_imgs}imgs.zip"')
                self.send_header("Content-Length", str(len(zip_bytes)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(zip_bytes)
                return

            if path == "/video_feed":
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
                self.end_headers()
                last_seq = -1
                try:
                    while not ctrl.stop_event.is_set():
                        with ctrl.frame_cond:
                            ctrl.frame_cond.wait_for(
                                lambda: ctrl.frame_seq != last_seq or ctrl.stop_event.is_set(), timeout=1.5
                            )
                            if ctrl.stop_event.is_set():
                                break
                            jpg = ctrl.latest_jpeg
                            last_seq = ctrl.frame_seq
                        if not jpg:
                            continue
                        header = (
                            b"--frame\r\n"
                            b"Content-Type: image/jpeg\r\n"
                            + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                        )
                        self.wfile.write(header + jpg + b"\r\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                    pass
                return

            self._send_json({"ok": False, "error": "Not found"}, status=404)

        def do_POST(self):
            path = self.path.split("?", 1)[0]
            body = self._read_json()
            cid, ip, dev, is_admin = self._client_meta()

            # Auth endpoints (always open)
            if path == "/api/auth/login":
                res = ctrl.admin_login(str(body.get("pin", "")), ip, dev)
                self._send_json(res, status=200 if res.get("ok") else 401)
                return

            if path == "/api/auth/logout":
                self._send_json(ctrl.admin_logout(self.headers.get("X-Admin-Token", "")))
                return

            # Admin management endpoints
            if path == "/api/admin/pin":
                if not self._require_admin(is_admin):
                    return
                res = ctrl.change_admin_pin(str(body.get("old_pin", "")), str(body.get("new_pin", "")))
                self._send_json(res, status=200 if res.get("ok") else 400)
                return

            if path == "/api/admin/settings":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.set_admin_settings(body))
                return

            if path == "/api/servo":
                if not self._require_guest_control(is_admin):
                    return
                idx = int(body.get("idx", 1))
                if "delta" in body:
                    ctrl.jog_joint(idx, int(body["delta"]))
                else:
                    ctrl.set_single_servo(idx, int(body.get("angle", 90)))
                self._send_json({"ok": True})
                return

            if path == "/api/all":
                if not self._require_guest_control(is_admin):
                    return
                angles = body.get("angles", [])
                ctrl.set_all_servos(angles, label="ALL")
                self._send_json({"ok": True})
                return

            if path == "/api/cmd":
                act = str(body.get("action", "")).upper()
                # Emergency STOP is ALWAYS permitted from any connected device for physical safety!
                if act == "STOP":
                    ctrl.emergency_stop("DỪNG KHẨN CẤP TỪ APP")
                    self._send_json({"ok": True})
                    return

                # Admin-only hardware/diagnostic commands (SET_VOICE_MODE allowed for regular users on Tab 1!)
                if act in ("RAW", "SET_SPEAKER", "SET_VISION", "FLIP_BASE", "TEST_JOINT", "RELEASE_JOINT"):
                    if not self._require_admin(is_admin):
                        return
                else:
                    if not self._require_guest_control(is_admin):
                        return

                if act == "OFF":
                    ctrl.release_all_servos()
                elif act == "HOLD":
                    ctrl.hold_all_servos()
                elif act == "HOME":
                    ctrl.go_home()
                elif act == "OBSERVE":
                    ctrl.go_observe()
                elif act == "OPEN_GRIP":
                    ctrl.open_gripper()
                elif act == "CLOSE_GRIP":
                    ctrl.close_gripper()
                elif act == "SPEED":
                    ctrl.set_speed(int(body.get("value", 3)))
                elif act == "RAW":
                    rep = ctrl.send_raw_uart(str(body.get("cmd", "")))
                    self._send_json({"ok": True, "reply": rep})
                    return
                elif act == "VOICE_PTT":
                    if ctrl.voice_predictor is None:
                        self._send_json({"ok": False, "error": "Voice AI chưa bật hoặc không có Mic USB"})
                        return
                    ctrl.ptt_trigger.set()
                elif act == "SET_VOICE_MODE":
                    mode = str(body.get("mode", "both"))
                    if mode in ("ptt", "both", "vad"):
                        with ctrl.state_lock:
                            ctrl.state["voice_mode"] = mode
                            ctrl.state["voice_banner"] = (
                                "🟢 Tự nghe liên tục ĐANG BẬT — cứ nói lệnh tự nhiên không cần bấm!"
                                if mode in ("both", "vad")
                                else "🎙️ Đang ở chế độ Bấm nút (PTT) — bấm nút xanh để nói"
                            )
                        ctrl.log(f"[VOICE] Đổi chế độ mic -> {mode}")
                elif act == "VOICE_SIM":
                    # Trigger any of the 12 voice intents directly from app buttons
                    intent = str(body.get("intent", ""))
                    res = {
                        "intent": intent,
                        "shape": str(body.get("shape", "none")),
                        "color": str(body.get("color", "none")),
                        "confidence": {"intent": 1.0},
                        "model_ms": 0.0,
                        "accepted": True,
                    }
                    if intent == "dung_lai":
                        ctrl.emergency_stop("DỪNG KHẨN CẤP")
                    else:
                        ctrl.enqueue_task({"kind": "voice", "res": res})
                elif act == "TOGGLE_TRACK":
                    with ctrl.state_lock:
                        ctrl.state["ai_track"] = not ctrl.state["ai_track"]
                        if "shape" in body:
                            ctrl.state["target_shape"] = str(body["shape"])
                        if "color" in body:
                            ctrl.state["target_color"] = str(body["color"])
                        if "auto_pick" in body:
                            ctrl.state["track_auto_pick"] = bool(body["auto_pick"])
                        on = ctrl.state["ai_track"]
                        ctrl._track_stable_since = None
                        ctrl._track_last_px = None
                        ctrl.state["track_lock_pct"] = 0
                        if on:
                            ctrl.pid_ibvs.reset()
                            ctrl.kalman_2d.reset()
                        ctrl.state["note"] = (
                            f"👁️ Đang ngửa tay lên cao để bật BÁM 6 KHỚP ({ctrl.pid_ibvs.mode.upper()})..."
                            if on
                            else "Đã tắt chế độ Bám vật (IBVS)"
                        )
                    if on:
                        ctrl.enqueue_task({"kind": "track_prepare"})
                    else:
                        ctrl._restore_track_speed()
                    ctrl.log(f"[TRACK] 6-DOF ai_track={on} mode={ctrl.pid_ibvs.mode} auto_pick={ctrl.state['track_auto_pick']}")
                elif act == "SET_TRACK_AUTO_PICK":
                    en = bool(body.get("enabled", True))
                    with ctrl.state_lock:
                        ctrl.state["track_auto_pick"] = en
                        ctrl._track_stable_since = None
                        ctrl.state["track_lock_pct"] = 0
                    ctrl.log(f"[TRACK] track_auto_pick={en}")
                elif act == "SET_CTRL_MODE":
                    m = str(body.get("mode", "fuzzy_pid"))
                    if m in DiscretePIDController.VALID_MODES:
                        with ctrl.state_lock:
                            ctrl.pid_ibvs.mode = m
                            ctrl.pid_ibvs.clear_history()
                            ctrl.state["note"] = f"Đã chuyển bộ điều khiển thị giác sang: {m.upper()}"
                        ctrl.log(f"[CONTROL] Đổi thuật toán IBVS -> {m}")
                elif act == "COUPLED_JOG":
                    d = str(body.get("dir", ""))
                    step = max(1, min(12, int(body.get("step", 4))))
                    if d == "up":
                        ctrl.jog_joint(2, +step)
                        ctrl.jog_joint(3, -max(1, step // 2))
                    elif d == "down":
                        ctrl.jog_joint(2, -step)
                        ctrl.jog_joint(3, +max(1, step // 2))
                    elif d == "out":
                        ctrl.jog_joint(2, -max(1, step // 2))
                        ctrl.jog_joint(3, -step)
                        ctrl.jog_joint(5, +max(1, step // 2))
                    elif d == "in":
                        ctrl.jog_joint(2, +max(1, step // 2))
                        ctrl.jog_joint(3, +step)
                        ctrl.jog_joint(5, -max(1, step // 2))
                elif act == "FLIP_BASE":
                    with ctrl.state_lock:
                        ctrl.state["base_dir"] *= -1
                        bd = ctrl.state["base_dir"]
                        ctrl.state["note"] = f"Đã đảo chiều xoay đế (base_dir={bd:+d})"
                    ctrl.log(f"[BASE] base_dir={bd:+d}")
                elif act == "PICK":
                    near_px = None
                    if body.get("gx") is not None and body.get("gy") is not None:
                        near_px = (
                            max(0, min(639, int(round(float(body["gx"]))))),
                            max(0, min(479, int(round(float(body["gy"]))))),
                        )
                    ctrl.enqueue_task(
                        {
                            "kind": "pick",
                            "shape": str(body.get("shape", "all")),
                            "color": str(body.get("color", "all")),
                            "sort_all": False,
                            "near_px": near_px,
                        }
                    )
                elif act == "SORT_ALL":
                    ctrl.enqueue_task({"kind": "pick", "shape": "all", "color": "all", "sort_all": True})
                elif act == "SPEAKER_TEST":
                    clip = str(body.get("clip", "ready"))
                    ctrl.speaker.say(clip, interrupt=True)
                    ctrl.log(f"[SPEAKER] Test phát {clip}.wav")
                elif act == "SET_SPEAKER":
                    en = bool(body.get("enabled", True))
                    ctrl.speaker.enabled = en
                    with ctrl.state_lock:
                        ctrl.state["speaker_enabled"] = en
                    ctrl.log(f"[SPEAKER] enabled={en}")
                elif act == "SET_VISION":
                    with ctrl.state_lock:
                        if "threshold" in body:
                            ctrl.state["threshold"] = max(0.25, min(0.95, float(body["threshold"])))
                        if "flip180" in body:
                            ctrl.state["flip180"] = bool(body["flip180"])
                    ctrl.log(
                        f"[VISION] threshold={ctrl.state['threshold']:.2f} flip180={ctrl.state['flip180']}"
                    )
                elif act == "TEST_JOINT":
                    ctrl.enqueue_task({"kind": "test_joint", "idx": int(body.get("idx", 1))})
                elif act == "RELEASE_JOINT":
                    ctrl.release_single_servo(int(body.get("idx", 6)))
                else:
                    self._send_json({"ok": False, "error": f"Unknown action {act}"}, status=400)
                    return
                self._send_json({"ok": True})
                return

            if path == "/api/safety":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.update_safety_settings(body))
                return

            if path == "/api/calib/click":
                if not self._require_admin(is_admin):
                    return
                x = max(0, min(639, int(round(float(body.get("x", 320))))))
                y = max(0, min(479, int(round(float(body.get("y", 240))))))
                with ctrl.state_lock:
                    ctrl.state["clicked_px"] = [x, y]
                    ctrl.last_click_ts = perf_counter()
                    ctrl._click_fresh = True
                self._send_json({"ok": True, "clicked_px": [x, y]})
                return

            if path == "/api/calib/mode":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.calib_set_mode(bool(body.get("active", False))))
                return

            if path == "/api/calib/clear_corners":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.calib_clear_corners())
                return

            if path == "/api/calib/extra_px":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.calib_extra_px(body))
                return

            if path == "/api/calib/extra_save":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.calib_extra_save(body))
                return

            if path == "/api/calib/extra_delete":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.calib_extra_delete(body))
                return

            if path == "/api/calib/learn_hover":
                if not self._require_admin(is_admin):
                    return
                ctrl.enqueue_task({"kind": "learn_hover"})
                self._send_json({"ok": True})
                return

            if path == "/api/calib/eye_in_hand":
                if not self._require_admin(is_admin):
                    return
                en = bool(body.get("enabled", False))
                with ctrl.state_lock:
                    ctrl.calib["eye_in_hand_enabled"] = en
                ctrl._persist_calib()
                ctrl.log(f"[EYE-IN-HAND] enabled={en}")
                self._send_json({"ok": True, "eye_in_hand_enabled": en})
                return

            if path == "/api/calib/correct_last":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.calib_correct_last())
                return

            if path == "/api/calib/lock_tray_ref":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.calib_lock_tray_ref())
                return

            if path == "/api/calib/tray_lock_toggle":
                if not self._require_admin(is_admin):
                    return
                en = bool(body.get("enabled", False))
                with ctrl.state_lock:
                    ctrl.calib["tray_lock_enabled"] = en
                    if not en:
                        ctrl._tray_lock_shift = (0.0, 0.0, 0.0)
                    ctrl.state["note"] = "🔒 Đã BẬT Khóa Khay Thị Giác (Tray-Lock)" if en else "🔓 Đã TẮT Tray-Lock (chạy thuần TPS chuẩn không nhiễu)"
                ctrl._persist_calib()
                ctrl.log(f"[TRAY-LOCK] enabled={en}")
                self._send_json({"ok": True, "tray_lock_enabled": en, "calib": ctrl.get_calib_snapshot()})
                return

            if path == "/api/calib/slot_snap":
                if not self._require_admin(is_admin):
                    return
                en = bool(body.get("enabled", False))
                rad = max(35, min(140, int(body.get("radius_px", 85))))
                with ctrl.state_lock:
                    ctrl.calib["slot_snap_enabled"] = en
                    ctrl.calib["slot_snap_radius_px"] = rad
                    ctrl.state["note"] = (
                        f"📌 Đã BẬT Khóa Ô Chuẩn 100% (bán kính {rad}px quanh C1–C4 & P1..Pn)!"
                        if en
                        else "🎯 Đã chuyển sang chế độ Gắp Tự Do TPS toàn khay!"
                    )
                ctrl._persist_calib()
                ctrl.log(f"[SLOT SNAP] enabled={en} radius={rad}px")
                self._send_json({"ok": True, "slot_snap_enabled": en, "slot_snap_radius_px": rad, "calib": ctrl.get_calib_snapshot()})
                return

            if path == "/api/calib/save":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.calib_save_item(body))
                return

            if path == "/api/calib/goto":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.calib_goto(body))
                return

            if path == "/api/calib/test_point":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.calib_test_point(body))
                return

            if path == "/api/calib/commit":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.calib_commit())
                return

            if path == "/api/calib/reset":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.calib_reset())
                return

            if path == "/api/calib/fix_corners":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.calib_fix_corners(str(body.get("mode", "auto"))))
                return

            if path == "/api/calib/trim":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.calib_update_trim(body))
                return

            if path == "/api/control/pid":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.update_control_settings(body))
                return

            if path == "/api/ik/preview":
                self._send_json(ctrl.ik_solve_or_move(body, move=False))
                return

            if path == "/api/ik/goto":
                if not self._require_guest_control(is_admin):
                    return
                res = ctrl.ik_solve_or_move(body, move=True)
                self._send_json(res, status=200 if res.get("ok") else 400)
                return

            if path == "/api/trajectory/plan":
                res = ctrl.trajectory_plan(body)
                self._send_json(res, status=200 if res.get("ok") else 400)
                return

            if path == "/api/trajectory/run":
                if not self._require_guest_control(is_admin):
                    return
                res = ctrl.trajectory_run(body)
                self._send_json(res, status=200 if res.get("ok") else 400)
                return

            if path == "/api/trajectory/save":
                if not self._require_guest_control(is_admin):
                    return
                res = ctrl.trajectory_save(body)
                self._send_json(res, status=200 if res.get("ok") else 400)
                return

            if path == "/api/trajectory/delete":
                if not self._require_guest_control(is_admin):
                    return
                self._send_json(ctrl.trajectory_delete(body))
                return

            if path == "/api/trajectory/clear_trail":
                self._send_json(ctrl.clear_tcp_trail())
                return

            if path == "/api/twin/config":
                if not self._require_guest_control(is_admin):
                    return
                self._send_json(ctrl.update_twin_config(body))
                return

            if path == "/api/dataset/snap":
                res = ctrl.capture_raw_dataset_photo(str(body.get("tag", "")))
                self._send_json(res, status=200 if res.get("ok") else 400)
                return

            if path == "/api/dataset/clear":
                if not self._require_admin(is_admin):
                    return
                self._send_json(ctrl.clear_captured_dataset())
                return

            self._send_json({"ok": False, "error": "Not found"}, status=404)

    return RobotHTTPHandler


def main():
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", type=str, default="0.0.0.0")
    parser.add_argument("--http-port", type=int, default=8080)
    parser.add_argument("--port", type=str, default="/dev/ttyAMA0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--demo", action="store_true", help="Chạy không cần camera Pi (dùng khung hình demo)")
    parser.add_argument("--no-stm32", action="store_true")
    parser.add_argument("--no-voice", action="store_true")
    parser.add_argument("--no-speaker", action="store_true")
    parser.add_argument("--engine", choices=("onnx", "cpp"), default="onnx",
                        help="Chọn AI Engine: 'onnx' (Phiên bản 1 mặc định) hoặc 'cpp' (Phiên bản 2 thuần C++17 không PyTorch/ONNX)")
    parser.add_argument("--vision-model", type=Path, default=here / "wrist_seg_v2.onnx")
    parser.add_argument("--voice-model", type=Path, default=here / "voice_cmd_v1.onnx")
    parser.add_argument("--vision-wbin", type=Path, default=here / "wrist_seg_v2.wbin")
    parser.add_argument("--voice-wbin", type=Path, default=here / "voice_cmd_v1.wbin")
    parser.add_argument("--cpp-lib-dir", type=Path, default=None)
    parser.add_argument("--voice-clips", type=Path, default=here / "voice_clips")
    parser.add_argument("--calib", type=Path, default=here / "robot_calib.json")
    parser.add_argument("--vision-threads", type=int, default=2)
    parser.add_argument("--voice-threads", type=int, default=1)
    parser.add_argument("--voice-mode", choices=("ptt", "both", "vad"), default="both")
    parser.add_argument("--mic-device", type=str, default=None)
    parser.add_argument("--speaker-device", type=str, default=None)
    parser.add_argument("--voice-min-conf", type=float, default=None)
    parser.add_argument("--vad-rms", type=float, default=None)
    parser.add_argument("--voice-step-deg", type=int, default=32)
    parser.add_argument("--grip-open", type=int, default=135)
    parser.add_argument("--grip-close", type=int, default=40)
    parser.add_argument("--threshold", type=float, default=0.48)
    parser.add_argument("--no-flip", action="store_true")
    parser.add_argument("--kp-deg", type=float, default=0.025)
    parser.add_argument("--base-dir", type=int, default=-1, choices=(-1, 1))
    parser.add_argument("--deadband-px", type=int, default=30)
    parser.add_argument("--max-step-deg", type=float, default=3.0)
    parser.add_argument("--speed", type=int, default=3)
    parser.add_argument("--idle-off-sec", type=int, default=180, help="Tự thả lực toàn bộ servo sau N giây không thao tác (0 = tắt)")
    parser.add_argument("--admin-pin", type=str, default=None, help="Mã PIN Quản trị để mở khóa Calib & Bảo vệ (mặc định: 1234)")
    args = parser.parse_args()
    args.admin_pin_explicit = args.admin_pin is not None
    if args.admin_pin is None:
        args.admin_pin = "1234"

    html_path = here / "web_ui.html"
    if not html_path.is_file():
        raise FileNotFoundError(f"Missing {html_path}")

    ctrl = RobotWebController(args)
    ctrl.start()

    class _QuietHTTPServer(ThreadingHTTPServer):
        daemon_threads = True

        def handle_error(self, request, client_address):
            import sys
            exc = sys.exc_info()[1]
            if isinstance(exc, (ConnectionResetError, BrokenPipeError, ConnectionAbortedError, TimeoutError)):
                return
            super().handle_error(request, client_address)

    server = _QuietHTTPServer((args.host, args.http_port), make_handler(ctrl, html_path))
    info = ctrl.get_connect_info()
    print("=" * 64, flush=True)
    eng_banner = "PHIÊN BẢN 2 — PURE C++17 (ZERO PYTORCH / ZERO ONNX)" if args.engine == "cpp" else "PHIÊN BẢN 1 — ONNX RUNTIME (MẶC ĐỊNH)"
    print(f"  ROBOT 6-DOF DUAL-AI APP | {eng_banner}", flush=True)
    for url in info["urls"]:
        print(f"  -> Link mở App:          {url}", flush=True)
    print(f"  -> Trang mã QR in/chiếu: {info['default_url']}/qr", flush=True)
    print(f"  -> Mã PIN Quản trị:      {ctrl.admin_pin}  (Khách vào mặc định bị khóa Calib/Cài đặt)", flush=True)
    print("  -> Bấm Ctrl+C để tắt server.", flush=True)
    print("=" * 64, flush=True)
    try:
        print(f"\n  [QUÉT MÃ QR BẰNG ĐIỆN THOẠI -> {info['default_url']}]", flush=True)
        print(qr_to_ascii(info["default_url"], border=2), flush=True)
    except Exception:
        pass

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nĐang dừng Web Control Station...", flush=True)
    finally:
        server.server_close()
        ctrl.stop()


if __name__ == "__main__":
    main()
