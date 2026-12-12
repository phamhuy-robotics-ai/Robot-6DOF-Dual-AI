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
import json
from pathlib import Path
from queue import Empty, Queue
import socket
import subprocess
from threading import Condition, Event, Lock, RLock, Thread
from time import perf_counter, sleep, strftime

import cv2
import numpy as np

from audio_dsp import DURATION_SEC, SAMPLE_RATE
from pi_record_voice import detect_alsa_mic
from pi_robot_ai import (
    DummySTM32Link,
    INTENT_DISPLAY,
    SpeakerPlayer,
    filter_valid_objects,
    interpolate_tray_angles,
    wait_until_arrived,
)
from pi_vision_stm32 import SimpleSTM32Link, pick_target
from pi_voice_live import VoiceCommandPredictor
from pi_wrist_live import LatestFrame, WristONNXDetector, paint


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


class RobotWebController:
    """Thread-safe central controller powering the HTTP API and MJPEG stream."""

    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.here = Path(__file__).resolve().parent
        self.calib_path: Path = args.calib

        self.stop_event = Event()
        self.abort_event = Event()
        self.ptt_trigger = Event()
        self.state_lock = RLock()
        self.frame_cond = Condition()

        self.logs: deque[str] = deque(maxlen=80)
        self.latest_jpeg: bytes | None = None
        self.frame_seq = 0
        self.latest_objects: list = []

        self.cmd_queue: Queue = Queue(maxsize=12)

        # Calibration state (live editable, saved to robot_calib.json on commit)
        self.calib_saved_on_disk = False
        self.calib = self._default_calib()
        if self.calib_path.is_file():
            try:
                loaded = json.loads(self.calib_path.read_text(encoding="utf-8"))
                self.calib.update(loaded)
                self.calib_saved_on_disk = True
                self.log(f"[CALIB] Đã nạp {self.calib_path.name}")
            except Exception as exc:
                self.log(f"[CALIB] Lỗi đọc {self.calib_path.name}: {exc}")

        self.last_motion_ts = perf_counter()
        self.servos_energized = False
        self.idle_off_sec = int(args.idle_off_sec)
        self.grip_relax_deg = 2
        self._grip_seq = 0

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
            "voice_banner": "Sẵn sàng (Bấm nút Mic hoặc nói lệnh)",
            "last_voice": None,
            "ai_track": False,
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
        }

        # 1. Vision ONNX model
        self.detector = None
        if args.vision_model.is_file():
            try:
                self.detector = WristONNXDetector(
                    args.vision_model, threads=args.vision_threads, threshold=args.threshold
                )
                self.state["vision_ok"] = True
                self.log(f"[VISION] Đã nạp {args.vision_model.name} (threshold={args.threshold:.2f})")
            except Exception as exc:
                self.log(f"[VISION] Không nạp được ONNX: {exc}")
        else:
            self.log(f"[VISION] Không thấy model {args.vision_model}")

        # 2. Voice ONNX model + Mic
        self.voice_predictor = None
        self.mic_dev = None
        self.vad_rms = 0.025
        if not args.no_voice and args.voice_model.is_file():
            try:
                meta_path = args.voice_model.with_suffix(".json")
                vmeta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.is_file() else {}
                min_conf = args.voice_min_conf if args.voice_min_conf is not None else vmeta.get("min_confidence", 0.65)
                self.vad_rms = args.vad_rms if args.vad_rms is not None else vmeta.get("vad_rms_threshold", 0.025)
                self.voice_predictor = VoiceCommandPredictor(
                    args.voice_model, threads=args.voice_threads, min_conf=min_conf, meta=vmeta
                )
                self.mic_dev = args.mic_device or detect_alsa_mic()
                self.state["voice_ok"] = True
                self.state["mic_device"] = self.mic_dev
                self.log(f"[VOICE] Đã nạp {args.voice_model.name} | mic={self.mic_dev}")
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
            "lift_j2_delta": -22,
            "lift_j3_delta": 15,
            "joint_limits": [list(p) for p in DEFAULT_JOINT_LIMITS],
            "corners": {},
            "bins": {},
        }

    def clamp_angle(self, idx_1based: int, angle: int) -> int:
        i = max(0, min(5, int(idx_1based) - 1))
        with self.state_lock:
            lo, hi = self.state["joint_limits"][i]
        return max(int(lo), min(int(hi), int(round(angle))))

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

    def _apply_stm32_status(self, st: dict):
        if not st:
            return
        with self.state_lock:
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
            if self.state["stm32_connected"]:
                self.servos_energized = any_on
                self.state["servos_energized"] = any_on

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
            return all(k in corners for k in ("C1", "C2", "C3", "C4")) and len(bins) >= 1

    # ---------- High-level Motion & Safety Commands ----------

    def emergency_stop(self, reason: str = "DỪNG KHẨN CẤP (STOP)"):
        self.abort_event.set()
        with self.state_lock:
            self.state["ai_track"] = False
            self.state["busy_task"] = ""
            self.state["note"] = reason
        self.link.send("STOP")
        self.sync_stm32()
        self.speaker.say("dung_lai", interrupt=True)
        self.log(f"[STOP] {reason}")

    def release_all_servos(self, reason: str = "Đã thả lực toàn bộ 6 servo (OFF)"):
        self.abort_event.set()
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

    def go_home(self):
        go, _ = self._grip_angles()
        self.speaker.say("ve_goc")
        # Send ALL instead of HOME so STM32 does not silently arm PS2 stick drift
        self.set_all_servos([90, 90, 90, 90, 90, go], label="HOME")

    def go_observe(self):
        with self.state_lock:
            obs = list(self.calib.get("observe", [90, 90, 90, 90, 90, self.args.grip_open]))
        self.set_all_servos(obs, label="OBSERVE")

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

    def _execute_pick_and_place(self, target_shape: str, target_color: str, sort_all: bool):
        self.abort_event.clear()
        with self.state_lock:
            self.state["ai_track"] = False
            self.state["busy_task"] = "Phân loại tất cả" if sort_all else f"Gắp {SHAPE_VI.get(target_shape, target_shape)}"
            calib_snap = json.loads(json.dumps(self.calib))

        try:
            obs = calib_snap.get("observe", [90, 90, 90, 90, 90, self.args.grip_open])
            grip_open = int(calib_snap.get("grip_open", self.args.grip_open))
            grip_close = int(calib_snap.get("grip_close", self.args.grip_close))
            lift_j2 = int(calib_snap.get("lift_j2_delta", -22))
            lift_j3 = int(calib_snap.get("lift_j3_delta", 15))
            bins = calib_snap.get("bins", {})

            while not self.stop_event.is_set() and not self.abort_event.is_set():
                with self.state_lock:
                    self.state["note"] = "1/8: Về tư thế quan sát khay (OBSERVE)..."
                self.link.send("ALL " + " ".join(str(int(x)) for x in obs))
                if not wait_until_arrived(self.link, self.abort_event):
                    break
                sleep(0.35)
                if self.abort_event.is_set():
                    break

                with self.state_lock:
                    objs_snap = list(self.latest_objects)
                target = pick_target(objs_snap, target_shape, target_color, 640)
                if target is None:
                    msg = "Hoàn thành phân loại (khay trống)" if sort_all else f"Không thấy khối {SHAPE_VI.get(target_shape, target_shape)}"
                    with self.state_lock:
                        self.state["note"] = msg
                    self.speaker.say("hoan_thanh" if sort_all else "khong_thay")
                    self.log(f"[PICK] {msg}")
                    break

                gx, gy = target["grip_pixel"]
                grasp = interpolate_tray_angles(calib_snap, gx, gy)
                bin_pose = bins.get(target["shape"])
                if grasp is None or bin_pose is None:
                    msg = f"Thiếu dữ liệu Calibrate cho '{target['shape']}' (vào tab Calibrate lưu C1–C4 & Ô thả!)"
                    with self.state_lock:
                        self.state["note"] = msg
                    self.log(f"[PICK] {msg}")
                    break

                pre_grasp = list(grasp)
                pre_grasp[1] = int(np.clip(grasp[1] + lift_j2, 0, 180))
                pre_grasp[2] = int(np.clip(grasp[2] + lift_j3, 0, 180))
                pre_grasp[5] = grip_open

                grasp_open = list(grasp)
                grasp_open[5] = grip_open

                grasp_closed = list(grasp)
                grasp_closed[5] = grip_close

                grip_relax = gc_relax = self.clamp_angle(6, grip_close + (1 if grip_open >= grip_close else -1) * self.grip_relax_deg)
                lift_closed = list(pre_grasp)
                lift_closed[5] = gc_relax

                bin_above = list(bin_pose)
                bin_above[1] = self.clamp_angle(2, bin_pose[1] + lift_j2)
                bin_above[2] = self.clamp_angle(3, bin_pose[2] + lift_j3)
                bin_above[5] = gc_relax

                bin_drop = list(bin_pose)
                bin_drop[5] = gc_relax

                bin_release = list(bin_pose)
                bin_release[5] = grip_open

                steps = [
                    (f"2/8 Tiếp cận {target['shape']} ({target['color']})", pre_grasp, 0.15),
                    ("3/8 Hạ xuống ôm khối", grasp_open, 0.15),
                    ("4/8 Đóng kẹp giữ vật", grasp_closed, 0.35),
                    ("5/8 Nhả nhẹ giảm nóng & nhấc khối", lift_closed, 0.15),
                    (f"6/8 Đưa tới ô {SHAPE_VI.get(target['shape'], target['shape'])}", bin_above, 0.15),
                    ("7/8 Hạ xuống ô thả", bin_drop, 0.15),
                    ("8/8 Mở kẹp thả vật", bin_release, 0.30),
                    ("Rút tay an toàn", bin_above[:-1] + [grip_open], 0.15),
                ]
                for label, pose, dwell in steps:
                    if self.abort_event.is_set() or self.stop_event.is_set():
                        break
                    safe_pose = [self.clamp_angle(i + 1, pose[i]) for i in range(6)]
                    with self.state_lock:
                        self.state["note"] = label
                    self.link.send("ALL " + " ".join(str(x) for x in safe_pose))
                    self._mark_motion()
                    if not wait_until_arrived(self.link, self.abort_event):
                        break
                    self.sync_stm32()
                    sleep(dwell)

                if not sort_all:
                    with self.state_lock:
                        self.state["note"] = f"Đã gắp xong {target['shape']} ({target['color']})"
                    self.speaker.say("hoan_thanh")
                    self.link.send("ALL " + " ".join(str(int(x)) for x in obs))
                    wait_until_arrived(self.link, self.abort_event)
                    break
        finally:
            self.sync_stm32()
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

    def _handle_voice_intent(self, res: dict):
        intent = res["intent"]
        shape = res.get("shape", "none")
        color = res.get("color", "none")
        ic = float(res.get("confidence", {}).get("intent", 1.0))
        ms = float(res.get("model_ms", 0.0))
        step = int(self.args.voice_step_deg)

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
                self.go_observe()
            else:
                self.go_home()
            return
        if intent == "sang_trai":
            self.speaker.say("sang_trai")
            self.jog_joint(1, -step * bdir)
            return
        if intent == "sang_phai":
            self.speaker.say("sang_phai")
            self.jog_joint(1, +step * bdir)
            return
        if intent == "nang_len":
            self.speaker.say("nang_len")
            self.jog_joint(2, -step)
            self.jog_joint(3, +step)
            return
        if intent == "ha_xuong":
            self.speaker.say("ha_xuong")
            self.jog_joint(2, +step)
            self.jog_joint(3, -step)
            return
        if intent == "vuon_ra":
            self.speaker.say("vuon_ra")
            self.jog_joint(2, +step)
            self.jog_joint(3, +step)
            return
        if intent == "thu_lai":
            self.speaker.say("thu_lai")
            self.jog_joint(2, -step)
            self.jog_joint(3, -step)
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

            try:
                item = self.cmd_queue.get(timeout=0.15)
            except Empty:
                continue
            kind = item.get("kind")
            if kind == "voice":
                self._handle_voice_intent(item["res"])
            elif kind == "pick":
                t_shape = item.get("shape", "all")
                t_color = item.get("color", "all")
                sort_all = bool(item.get("sort_all", False))
                if sort_all:
                    self.speaker.say("phan_loai")
                else:
                    clip = f"gap_{t_shape}" if t_shape in ("vuong", "chu_nhat", "tam_giac", "tru_tron") else "gap_vat"
                    self.speaker.say(clip)
                with self.state_lock:
                    self.state["target_shape"] = t_shape
                    self.state["target_color"] = t_color
                if self.is_calib_ready():
                    self._execute_pick_and_place(t_shape, t_color, sort_all=sort_all)
                else:
                    with self.state_lock:
                        self.state["ai_track"] = True
                        self.state["note"] = "Chưa có robot_calib.json -> bật chế độ AI bám mục tiêu"
            elif kind == "test_joint":
                self._execute_joint_test(int(item["idx"]))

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
        trigger_rms = max(self.vad_rms, floor_rms * 2.8)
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
                with self.state_lock:
                    vmode = self.state["voice_mode"]
                if vmode not in ("both", "vad") or self.speaker.is_speaking():
                    continue
                rms = float(np.sqrt(np.mean(pcm ** 2)))
                if cooldown > 0:
                    cooldown -= 1
                    continue
                if not triggered and rms >= trigger_rms:
                    triggered = True
                    post_speech = max(10, ring_chunks - 5)
                elif triggered:
                    post_speech -= 1
                    if post_speech <= 0 and len(ring) == ring_chunks:
                        res = self.voice_predictor.predict(np.concatenate(tuple(ring)))
                        if res["accepted"]:
                            if res["intent"] == "dung_lai":
                                self.emergency_stop("DỪNG KHẨN CẤP BẰNG GIỌNG NÓI")
                            else:
                                self.enqueue_task({"kind": "voice", "res": res})
                        triggered = False
                        cooldown = 10
        finally:
            proc.terminate()

    # ---------- Vision + MJPEG Frame Publisher ----------

    def _draw_overlay_and_publish(self, frm: np.ndarray, objects: list, target: dict | None, fps: float, infer_ms: float):
        with self.state_lock:
            note = self.state["note"]
            c_px = list(self.state["clicked_px"])
            corners = dict(self.calib.get("corners", {}))

        mode_tag = "AI TRACK" if self.state["ai_track"] else ("BUSY" if self.state["busy_task"] else "READY")
        caption = f"{fps:.1f} FPS ({infer_ms:.0f}ms) | WristSegNet v2 | {mode_tag} | N={len(objects)}"
        view = paint(frm, objects, caption)
        h_v, w_v = view.shape[:2]
        cx = w_v // 2
        cv2.line(view, (cx, 32), (cx, h_v - 4), (255, 255, 0), 1)

        # Draw calibrated tray ROI polygon & C1..C4 dots
        if all(k in corners for k in ("C1", "C2", "C3", "C4")):
            poly = np.array(
                [corners["C1"]["pixel"], corners["C2"]["pixel"], corners["C3"]["pixel"], corners["C4"]["pixel"]],
                dtype=np.int32,
            )
            cv2.polylines(view, [poly], True, (0, 220, 120), 2, lineType=cv2.LINE_AA)
        for cname, cdata in corners.items():
            px, py = int(cdata["pixel"][0]), int(cdata["pixel"][1])
            cv2.circle(view, (px, py), 6, (0, 230, 120), -1, lineType=cv2.LINE_AA)
            cv2.putText(view, cname, (px + 8, py - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 140), 2, cv2.LINE_AA)

        # Draw clicked calibration crosshair
        cv2.drawMarker(view, (int(c_px[0]), int(c_px[1])), (0, 255, 255), cv2.MARKER_CROSS, 16, 2)

        # Highlight active locked target
        if target is not None:
            gx, gy = target["grip_pixel"]
            cv2.circle(view, (gx, gy), 12, (0, 255, 255), 2, lineType=cv2.LINE_AA)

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
        last_sent_s1 = -999
        last_uart = 0.0
        last_sync = 0.0

        def process_frame(frm: np.ndarray):
            nonlocal last_sent_s1, last_uart, last_sync
            t0 = perf_counter()
            if self.detector is not None:
                with self.state_lock:
                    self.detector.threshold = float(self.state["threshold"])
                    calib_ref = self.calib if self.is_calib_ready() else None
                raw_objects, stages = self.detector.run(frm, color_min=0.40)
                objects = filter_valid_objects(raw_objects, calib_ref, frm.shape[0])
                infer_ms = float(stages["total_ms"])
            else:
                objects = []
                infer_ms = (perf_counter() - t0) * 1000.0

            fps = 1000.0 / max(1.0, infer_ms) if self.detector is not None else 20.0
            with self.state_lock:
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

            target = pick_target(objects, t_shape, t_color, frm.shape[1])
            now = perf_counter()
            if ai_on and not busy and target is not None and (now - last_uart >= 0.04):
                last_uart = now
                gx = target["grip_pixel"][0]
                err_px = gx - (frm.shape[1] * 0.5)
                if abs(err_px) > self.args.deadband_px:
                    step_deg = float(np.clip(err_px * self.args.kp_deg * bdir, -self.args.max_step_deg, self.args.max_step_deg))
                    with self.state_lock:
                        lo1, hi1 = self.state["joint_limits"][0]
                        new_a = max(float(lo1), min(float(hi1), float(self.state["angles"][0]) + step_deg))
                        int_a = int(round(new_a))
                        self.state["angles"][0] = int_a
                    if int_a != last_sent_s1:
                        self.link.set_servo(1, int_a)
                        self._mark_motion()
                        last_sent_s1 = int_a
                        with self.state_lock:
                            self.state["note"] = f"AI BÁM {target['shape']} ({target['color']}) err={err_px:+.0f}px S1={int_a}°"
                else:
                    with self.state_lock:
                        self.state["note"] = f"ĐÃ KHÓA {target['shape']} ({target['color']}) S1={self.state['angles'][0]}°"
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

        # Real Raspberry Pi 5 Picamera2 loop (with graceful fallback to synthetic status frame)
        try:
            from picamera2 import Picamera2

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
            self.log(f"[CAMERA] Không mở được camera ({exc}) -> chạy khung nền dự phòng")
            with self.state_lock:
                self.state["camera_ok"] = False
            t_start = perf_counter()
            while not self.stop_event.is_set():
                frm = self._make_demo_frame(perf_counter() - t_start)
                process_frame(frm)
                sleep(0.15)

    # ---------- Calibration API Actions ----------

    def calib_save_item(self, body: dict) -> dict:
        kind = body.get("kind", "")
        st = self.sync_stm32()
        with self.state_lock:
            angles = list(self.state["angles"])
            c_px = list(self.state["clicked_px"])

        if kind == "observe":
            with self.state_lock:
                self.calib["observe"] = angles
                self.state["note"] = f"Đã lưu OBSERVE = {angles}"
            self.log(f"[CALIB] OBSERVE = {angles}")
        elif kind == "corner":
            cname = str(body.get("name", ""))
            if cname not in ("C1", "C2", "C3", "C4"):
                return {"ok": False, "error": "Corner must be C1..C4"}
            with self.state_lock:
                self.calib.setdefault("corners", {})[cname] = {"pixel": c_px, "angles": angles}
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
                self.state["note"] = f"Đã lưu Góc MỞ kẹp = {val}°"
            self.log(f"[CALIB] grip_open = {val}")
        elif kind == "grip_close":
            val = int(body.get("value", angles[5]))
            with self.state_lock:
                self.calib["grip_close"] = val
                self.state["note"] = f"Đã lưu Góc ĐÓNG kẹp = {val}°"
            self.log(f"[CALIB] grip_close = {val}")
        elif kind == "lift":
            with self.state_lock:
                self.calib["lift_j2_delta"] = int(body.get("lift_j2_delta", self.calib.get("lift_j2_delta", -22)))
                self.calib["lift_j3_delta"] = int(body.get("lift_j3_delta", self.calib.get("lift_j3_delta", 15)))
            self.log(f"[CALIB] lift_j2={self.calib['lift_j2_delta']} lift_j3={self.calib['lift_j3_delta']}")
        else:
            return {"ok": False, "error": f"Unknown calib kind: {kind}"}
        return {"ok": True, "calib": self.get_calib_snapshot()}

    def calib_goto(self, body: dict) -> dict:
        kind = body.get("kind", "")
        with self.state_lock:
            if kind == "observe":
                pose = self.calib.get("observe")
            elif kind == "corner":
                c = self.calib.get("corners", {}).get(str(body.get("name", "")))
                pose = c["angles"] if c else None
            elif kind == "bin":
                pose = self.calib.get("bins", {}).get(str(body.get("name", "")))
            else:
                pose = None
        if not pose:
            return {"ok": False, "error": "Chưa lưu điểm này!"}
        self.set_all_servos(pose, label=f"GOTO_{kind.upper()}")
        return {"ok": True}

    def calib_commit(self) -> dict:
        with self.state_lock:
            data = json.loads(json.dumps(self.calib))
        self.calib_path.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
        self.calib_saved_on_disk = True
        with self.state_lock:
            self.state["note"] = f"Đã lưu {self.calib_path.name} thành công!"
        self.log(f"[CALIB] SAVED -> {self.calib_path}")
        self.speaker.say("hoan_thanh")
        return {"ok": True, "path": str(self.calib_path)}

    def calib_reset(self) -> dict:
        with self.state_lock:
            self.calib = self._default_calib()
            self.state["note"] = "Đã xóa dữ liệu Calibrate tạm trong RAM"
        if self.calib_path.is_file():
            self.calib_path.unlink()
            self.calib_saved_on_disk = False
        self.log("[CALIB] Đã reset robot_calib.json")
        return {"ok": True, "calib": self.get_calib_snapshot()}

    def get_calib_snapshot(self) -> dict:
        with self.state_lock:
            snap = json.loads(json.dumps(self.calib))
            snap["saved_on_disk"] = self.calib_saved_on_disk
            snap["ready"] = (
                all(k in snap.get("corners", {}) for k in ("C1", "C2", "C3", "C4"))
                and len(snap.get("bins", {})) >= 1
            )
            return snap

    def get_state_snapshot(self) -> dict:
        with self.state_lock:
            snap = json.loads(json.dumps(self.state))
            snap["logs"] = list(self.logs)[-30:]
        snap["calib"] = self.get_calib_snapshot()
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

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                html = html_path.read_bytes()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(html)
                return

            if path == "/api/state":
                self._send_json(ctrl.get_state_snapshot())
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

            if path == "/api/servo":
                idx = int(body.get("idx", 1))
                if "delta" in body:
                    ctrl.jog_joint(idx, int(body["delta"]))
                else:
                    ctrl.set_single_servo(idx, int(body.get("angle", 90)))
                self._send_json({"ok": True})
                return

            if path == "/api/all":
                angles = body.get("angles", [])
                ctrl.set_all_servos(angles, label="ALL")
                self._send_json({"ok": True})
                return

            if path == "/api/cmd":
                act = str(body.get("action", "")).upper()
                if act == "STOP":
                    ctrl.emergency_stop("DỪNG KHẨN CẤP TỪ WEB")
                elif act == "OFF":
                    ctrl.release_all_servos()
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
                    mode = str(body.get("mode", "ptt"))
                    if mode in ("ptt", "both", "vad"):
                        with ctrl.state_lock:
                            ctrl.state["voice_mode"] = mode
                        ctrl.log(f"[VOICE] Đổi chế độ mic -> {mode}")
                elif act == "VOICE_SIM":
                    # Trigger any of the 12 voice intents directly from web buttons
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
                        on = ctrl.state["ai_track"]
                        ctrl.state["note"] = "AI BÁM VẬT: BẬT" if on else "AI BÁM VẬT: TẮT"
                    ctrl.log(f"[TRACK] ai_track={on}")
                elif act == "FLIP_BASE":
                    with ctrl.state_lock:
                        ctrl.state["base_dir"] *= -1
                        bd = ctrl.state["base_dir"]
                        ctrl.state["note"] = f"Đã đảo chiều xoay đế (base_dir={bd:+d})"
                    ctrl.log(f"[BASE] base_dir={bd:+d}")
                elif act == "PICK":
                    ctrl.enqueue_task(
                        {
                            "kind": "pick",
                            "shape": str(body.get("shape", "all")),
                            "color": str(body.get("color", "all")),
                            "sort_all": False,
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
                            ctrl.state["threshold"] = max(0.30, min(0.95, float(body["threshold"])))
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
                self._send_json(ctrl.update_safety_settings(body))
                return

            if path == "/api/calib/click":
                x = max(0, min(639, int(round(float(body.get("x", 320))))))
                y = max(0, min(479, int(round(float(body.get("y", 240))))))
                with ctrl.state_lock:
                    ctrl.state["clicked_px"] = [x, y]
                self._send_json({"ok": True, "clicked_px": [x, y]})
                return

            if path == "/api/calib/save":
                self._send_json(ctrl.calib_save_item(body))
                return

            if path == "/api/calib/goto":
                self._send_json(ctrl.calib_goto(body))
                return

            if path == "/api/calib/commit":
                self._send_json(ctrl.calib_commit())
                return

            if path == "/api/calib/reset":
                self._send_json(ctrl.calib_reset())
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
    parser.add_argument("--vision-model", type=Path, default=here / "wrist_seg_v2.onnx")
    parser.add_argument("--voice-model", type=Path, default=here / "voice_cmd_v1.onnx")
    parser.add_argument("--voice-clips", type=Path, default=here / "voice_clips")
    parser.add_argument("--calib", type=Path, default=here / "robot_calib.json")
    parser.add_argument("--vision-threads", type=int, default=2)
    parser.add_argument("--voice-threads", type=int, default=1)
    parser.add_argument("--voice-mode", choices=("ptt", "both", "vad"), default="ptt")
    parser.add_argument("--mic-device", type=str, default=None)
    parser.add_argument("--speaker-device", type=str, default=None)
    parser.add_argument("--voice-min-conf", type=float, default=None)
    parser.add_argument("--vad-rms", type=float, default=None)
    parser.add_argument("--voice-step-deg", type=int, default=15)
    parser.add_argument("--grip-open", type=int, default=120)
    parser.add_argument("--grip-close", type=int, default=35)
    parser.add_argument("--threshold", type=float, default=0.72)
    parser.add_argument("--no-flip", action="store_true")
    parser.add_argument("--kp-deg", type=float, default=0.025)
    parser.add_argument("--base-dir", type=int, default=-1, choices=(-1, 1))
    parser.add_argument("--deadband-px", type=int, default=30)
    parser.add_argument("--max-step-deg", type=float, default=3.0)
    parser.add_argument("--speed", type=int, default=3)
    parser.add_argument("--idle-off-sec", type=int, default=60, help="Tự thả lực toàn bộ servo sau N giây không thao tác (0 = tắt)")
    args = parser.parse_args()

    html_path = here / "web_ui.html"
    if not html_path.is_file():
        raise FileNotFoundError(f"Missing {html_path}")

    ctrl = RobotWebController(args)
    ctrl.start()

    server = ThreadingHTTPServer((args.host, args.http_port), make_handler(ctrl, html_path))
    ips = get_local_ips()
    print("=" * 64, flush=True)
    print("  ROBOT 6-DOF DUAL-AI WEB CONTROL STATION ĐANG CHẠY!", flush=True)
    for ip in ips:
        print(f"  -> Mở trên Laptop / Điện thoại:  http://{ip}:{args.http_port}", flush=True)
    print(f"  -> Hoặc:                         http://HuyPham.local:{args.http_port}", flush=True)
    print("  -> Bấm Ctrl+C để tắt server.", flush=True)
    print("=" * 64, flush=True)

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nĐang dừng Web Control Station...", flush=True)
    finally:
        server.server_close()
        ctrl.stop()


if __name__ == "__main__":
    main()
