"""Unified Raspberry Pi 5 Controller: WristSegNet v2 (Vision) + VoiceCmdNet v1 (Voice) + STM32 UART2.

Runs BOTH custom ONNX models in parallel on Raspberry Pi 5 CPU:
  - Thread 1 (Vision, 2 CPU cores): WristSegNet v2 at ~25 FPS (640x480 wrist camera, auto 180 deg flip).
  - Thread 2 (Voice, event-driven): VoiceCmdNet v1 (13 Vietnamese intents, 2.5s window, ~2-3 ms inference)
    supporting Auto-VAD + Push-to-Talk ([V] key in OpenCV window OR [Enter] in terminal).
  - Thread 3 (Robot Controller): Executes all 13 voice commands + keyboard manual + Pick-and-Place
    via STM32F103 UART2 (`/dev/ttyAMA0`, 115200 8N1).

Usage on Raspberry Pi 5:
    # Full Vision + Voice + STM32 (safe slow tracking mode before 5V 20A calibration):
    python3 pi_robot_ai.py --port /dev/ttyAMA0 --speed 3

    # Test Vision + Voice together WITHOUT connecting STM32:
    python3 pi_robot_ai.py --no-stm32

    # Push-to-Talk only (best for noisy exhibition/defense room; press [V] to speak):
    python3 pi_robot_ai.py --port /dev/ttyAMA0 --voice-mode ptt --speed 3

Hotkeys inside OpenCV window:
    V         : Voice Push-to-Talk (record 2.5s command immediately)
    Space     : Emergency FREEZE (`STOP` — holds torque, stops motion safely)
    0         : Torque OFF (`OFF` — releases all servos)
    H         : HOME (or calibrated OBSERVE pose)
    T         : Toggle AI Base Tracking ON / OFF
    F         : Flip Base tracking direction (+1 / -1)
    A/D, W/S, I/K, J/L, U/O, Z/X : Manual jog Joints 1..6
    Q / Esc   : Quit
"""

from __future__ import annotations

import argparse
from collections import deque
import json
from pathlib import Path
from queue import Empty, Queue
import select
import subprocess
import sys
from threading import Event, Lock, Thread
from time import perf_counter, sleep

import cv2
import numpy as np

from audio_dsp import (
    COLORS,
    DURATION_SEC,
    INTENTS,
    SAMPLE_RATE,
    SHAPES,
    VALID_BLOCK_PAIRS,
    waveform_to_logmel,
)
from pi_record_voice import detect_alsa_mic
from pi_voice_live import VoiceCommandPredictor
from pi_wrist_live import LatestFrame, WristONNXDetector, paint
from pi_vision_stm32 import SimpleSTM32Link, pick_target


INTENT_DISPLAY = {
    "nhieu_nen": "NOISE",
    "gap_vat": "PICK",
    "phan_loai": "SORT ALL",
    "dung_lai": "EMERGENCY STOP",
    "ve_goc": "GO HOME",
    "sang_trai": "TURN LEFT",
    "sang_phai": "TURN RIGHT",
    "nang_len": "LIFT UP",
    "ha_xuong": "LOWER DOWN",
    "vuon_ra": "REACH FORWARD",
    "thu_lai": "RETRACT BACK",
    "mo_kep": "OPEN GRIPPER",
    "dong_kep": "CLOSE GRIPPER",
}


class DummySTM32Link:
    """Dry-run stub when running with `--no-stm32`."""

    def __init__(self):
        self.angles = [90, 90, 90, 90, 90, 90]

    def close(self):
        pass

    def send(self, line: str) -> str:
        toks = line.strip().split()
        if not toks:
            return "OK"
        cmd = toks[0].upper()
        if cmd == "HOME":
            self.angles = [90] * 6
            return "OK HOME"
        if cmd == "STOP":
            return "OK STOP"
        if cmd == "OFF":
            return "OK OFF"
        if cmd == "ALL" and len(toks) == 7:
            self.angles = [max(0, min(180, int(x))) for x in toks[1:7]]
            return "OK ALL"
        if cmd == "REL" and len(toks) == 3:
            idx = int(toks[1]) - 1
            self.angles[idx] = max(0, min(180, self.angles[idx] + int(toks[2])))
            return f"OK S{idx + 1}={self.angles[idx]}"
        if len(toks) == 2 and toks[0].isdigit():
            idx = int(toks[0]) - 1
            self.angles[idx] = max(0, min(180, int(toks[1])))
            return f"OK S{idx + 1}={self.angles[idx]}"
        return f"OK SIM({line.strip()})"

    def set_servo(self, idx: int, angle: int) -> str:
        return self.send(f"{idx} {max(0, min(180, int(round(angle))))}")

    def get_status(self) -> dict:
        out = {"pca": 1, "ps2": 0, "armed": 1, "moving": 0, "spd": 4}
        for i, a in enumerate(self.angles, 1):
            out[f"s{i}"] = a
        return out


def interpolate_tray_angles(calib: dict, gx: float, gy: float) -> list[int] | None:
    """Bilinearly map camera grip pixel (gx, gy) -> 6-joint angles using calibrated corners C1..C4."""
    corners = calib.get("corners", {})
    if not all(k in corners for k in ("C1", "C2", "C3", "C4")):
        return None
    # Perspective homography from pixel quad -> unit square (u, v) in [0, 1]^2
    src_pts = np.float32([corners["C1"]["pixel"], corners["C2"]["pixel"], corners["C3"]["pixel"], corners["C4"]["pixel"]])
    dst_pts = np.float32([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
    H = cv2.getPerspectiveTransform(src_pts, dst_pts)
    pt = np.float32([[[gx, gy]]])
    uv = cv2.perspectiveTransform(pt, H)[0, 0]
    u = float(np.clip(uv[0], -0.15, 1.15))
    v = float(np.clip(uv[1], -0.15, 1.15))

    a1 = np.array(corners["C1"]["angles"], dtype=np.float32)
    a2 = np.array(corners["C2"]["angles"], dtype=np.float32)
    a3 = np.array(corners["C3"]["angles"], dtype=np.float32)
    a4 = np.array(corners["C4"]["angles"], dtype=np.float32)
    top = (1.0 - u) * a1 + u * a2
    bot = (1.0 - u) * a4 + u * a3
    ang = (1.0 - v) * top + v * bot
    return [int(np.clip(round(x), 0, 180)) for x in ang]


def wait_until_arrived(link, abort_event: Event, timeout: float = 3.5) -> bool:
    """Poll STM32 STATUS `moving` flag until joints arrive or abort_event triggers."""
    t0 = perf_counter()
    sleep(0.08)
    while not abort_event.is_set() and (perf_counter() - t0) < timeout:
        st = link.get_status()
        if st.get("moving", 0) == 0:
            return True
        sleep(0.05)
    return not abort_event.is_set()


def detect_alsa_speaker() -> str:
    """Auto-detect MAX98357A I2S speaker ALSA device on Raspberry Pi 5."""
    try:
        out = subprocess.check_output(["aplay", "-l"], text=True, stderr=subprocess.DEVNULL)
        for line in out.splitlines():
            if "MAX98357A" in line.upper():
                return "plughw:CARD=MAX98357A,DEV=0"
    except Exception:
        pass
    return "plughw:CARD=MAX98357A,DEV=0"


class SpeakerPlayer:
    """Non-blocking offline Vietnamese voice feedback over MAX98357A (`aplay`)."""

    def __init__(self, clips_dir: Path, device: str | None = None, enabled: bool = True):
        self.clips_dir = clips_dir
        self.enabled = enabled
        self.device = device or detect_alsa_speaker()
        self._queue: Queue = Queue(maxsize=4)
        self._stop = Event()
        self._lock = Lock()
        self._proc = None
        self._speaking_until = 0.0
        self._thread = None
        if self.enabled:
            print(f"[SPEAKER] Enabled | device={self.device} | clips={self.clips_dir}", flush=True)
            self._thread = Thread(target=self._loop, name="speaker-aplay", daemon=True)
            self._thread.start()

    def is_speaking(self) -> bool:
        return perf_counter() < self._speaking_until

    def say(self, key: str, interrupt: bool = False):
        if not self.enabled:
            return
        wav = self.clips_dir / f"{key}.wav"
        if not wav.is_file():
            return
        if interrupt:
            with self._lock:
                if self._proc is not None and self._proc.poll() is None:
                    try:
                        self._proc.terminate()
                    except Exception:
                        pass
            while not self._queue.empty():
                try:
                    self._queue.get_nowait()
                except Empty:
                    break
        try:
            self._queue.put_nowait(wav)
        except Exception:
            pass

    def _loop(self):
        while not self._stop.is_set():
            try:
                wav = self._queue.get(timeout=0.15)
            except Empty:
                continue
            try:
                # Hold half-duplex VAD mute window while speaking + 0.35s tail
                self._speaking_until = perf_counter() + 3.0
                proc = subprocess.Popen(
                    ["aplay", "-q", "-D", self.device, str(wav)],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                with self._lock:
                    self._proc = proc
                proc.wait()
                self._speaking_until = perf_counter() + 0.35
            except Exception as exc:
                print(f"[SPEAKER] Playback error: {exc}", flush=True)
                self._speaking_until = 0.0

    def close(self):
        self._stop.set()
        with self._lock:
            if self._proc is not None and self._proc.poll() is None:
                try:
                    self._proc.terminate()
                except Exception:
                    pass
        if self._thread is not None:
            self._thread.join(timeout=1.0)


def filter_valid_objects(objects, calib: dict | None, frame_h: int):
    """Filter out false positives (black gripper jaws at bottom & circles outside calibrated tray)."""
    tray_poly = None
    if calib:
        corners = calib.get("corners", {})
        if all(k in corners for k in ("C1", "C2", "C3", "C4")):
            pts = np.array(
                [corners["C1"]["pixel"], corners["C2"]["pixel"], corners["C3"]["pixel"], corners["C4"]["pixel"]],
                dtype=np.float32,
            )
            center = pts.mean(axis=0, keepdims=True)
            tray_poly = (center + (pts - center) * 1.12).astype(np.float32)

    kept = []
    for obj, contours in objects:
        if obj.get("color") == "unknown":
            continue
        gx, gy = obj["grip_pixel"]
        if tray_poly is not None:
            if cv2.pointPolygonTest(tray_poly, (float(gx), float(gy)), False) < 0:
                continue
        else:
            # Uncalibrated safety band: ignore black gripper jaws at bottom 20% of image
            if gy > int(frame_h * 0.80):
                continue
        kept.append((obj, contours))
    return kept


def run_unified_robot(args):
    from picamera2 import Picamera2

    # 1. Load Vision model
    detector = WristONNXDetector(args.vision_model, threads=args.vision_threads, threshold=args.threshold)

    # 2. Load Voice model (optional)
    voice_predictor = None
    mic_dev = None
    if not args.no_voice:
        meta_path = args.voice_model.with_suffix(".json")
        vmeta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.is_file() else {}
        min_conf = args.voice_min_conf if args.voice_min_conf is not None else vmeta.get("min_confidence", 0.65)
        vad_rms = args.vad_rms if args.vad_rms is not None else vmeta.get("vad_rms_threshold", 0.025)
        voice_predictor = VoiceCommandPredictor(
            args.voice_model, threads=args.voice_threads, min_conf=min_conf, meta=vmeta
        )
        mic_dev = args.mic_device or detect_alsa_mic()
        print(f"[VOICE] Loaded {args.voice_model.name} | mic={mic_dev} | mode={args.voice_mode} | min_conf={min_conf}", flush=True)
    else:
        vad_rms = 0.025

    # 3. Load optional Pick-and-Place calibration file
    calib = None
    if args.calib and args.calib.is_file():
        calib = json.loads(args.calib.read_text(encoding="utf-8"))
        print(f"[CALIB] Loaded pick-and-place calibration: {args.calib}", flush=True)
    else:
        print("[CALIB] No robot_calib.json found -> Voice PICK commands will LOCK & TRACK target cleanly.", flush=True)

    # 3b. Start offline Vietnamese speaker feedback (MAX98357A)
    speaker = SpeakerPlayer(
        clips_dir=args.voice_clips,
        device=args.speaker_device,
        enabled=not args.no_speaker,
    )

    # 4. Connect STM32 (or Dry-Run simulator stub)
    link = DummySTM32Link() if args.no_stm32 else SimpleSTM32Link(args.port, args.baud)
    if args.speed:
        link.send(f"SPEED {args.speed}")
    st = link.get_status()
    angles = [90.0] * 6
    for i in range(6):
        v = st.get(f"s{i + 1}", -1)
        if isinstance(v, int) and 0 <= v <= 180:
            angles[i] = float(v)

    stop_event = Event()
    abort_event = Event()
    ptt_trigger = Event()
    state_lock = Lock()
    latest_ui = deque(maxlen=1)
    latest_objects: list = []
    cmd_queue: Queue = Queue(maxsize=8)

    shared = {
        "angles": angles,
        "ai_track": False,
        "busy_pick": False,
        "base_dir": int(args.base_dir),
        "target_shape": "all",
        "target_color": "all",
        "note": "READY (Press [V] or speak command)",
        "voice_banner": "VOICE: Listening..." if not args.no_voice else "VOICE: OFF",
    }

    def sync_angles_from_stm32():
        st_now = link.get_status()
        with state_lock:
            for i in range(6):
                v = st_now.get(f"s{i + 1}", -1)
                if isinstance(v, int) and 0 <= v <= 180:
                    shared["angles"][i] = float(v)

    def emergency_stop(reason: str):
        abort_event.set()
        with state_lock:
            shared["ai_track"] = False
            shared["busy_pick"] = False
            shared["note"] = reason
        link.send("STOP")
        sync_angles_from_stm32()
        speaker.say("dung_lai", interrupt=True)

    def jog_joint(joint_idx: int, delta_deg: int):
        abort_event.set()
        with state_lock:
            shared["ai_track"] = False
        # Read live angle from STM32 first, then send EXPLICIT single target angle (never runs full range)
        st_now = link.get_status()
        raw_cur = st_now.get(f"s{joint_idx + 1}", -1)
        if isinstance(raw_cur, int) and 0 <= raw_cur <= 180:
            cur_a = raw_cur
        else:
            with state_lock:
                cur_a = int(round(shared["angles"][joint_idx]))
        lo, hi = (15, 165) if joint_idx == 0 else (5, 175)
        target_a = max(lo, min(hi, int(cur_a + delta_deg)))
        rep = link.set_servo(joint_idx + 1, target_a)
        with state_lock:
            shared["angles"][joint_idx] = float(target_a)
            shared["note"] = f"J{joint_idx + 1}: {cur_a}->{target_a} ({delta_deg:+d} deg) | {rep}"
        print(f"  [MOVE] J{joint_idx + 1}: {cur_a} -> {target_a} (delta={delta_deg:+d}) | {rep}", flush=True)

    def execute_pick_and_place(target_shape: str, target_color: str, sort_all: bool = False):
        """Full 6-DOF Pick & Place sequence using calibrated robot_calib.json."""
        abort_event.clear()
        with state_lock:
            shared["busy_pick"] = True
            shared["ai_track"] = False
        try:
            obs = calib.get("observe", [90, 90, 90, 90, 90, args.grip_open])
            grip_open = int(calib.get("grip_open", args.grip_open))
            grip_close = int(calib.get("grip_close", args.grip_close))
            lift_j2 = int(calib.get("lift_j2_delta", -22))
            lift_j3 = int(calib.get("lift_j3_delta", 15))
            bins = calib.get("bins", {})

            while not stop_event.is_set() and not abort_event.is_set():
                # 1. Move to observation pose
                with state_lock:
                    shared["note"] = "PICK: Moving to OBSERVE pose..."
                link.send("ALL " + " ".join(str(int(x)) for x in obs))
                if not wait_until_arrived(link, abort_event):
                    break
                sleep(0.35)  # Let wrist camera settle
                if abort_event.is_set():
                    break

                # 2. Pick best matching block from latest vision frame
                with state_lock:
                    objs_snap = list(latest_objects)
                target = pick_target(objs_snap, target_shape, target_color, 640)
                if target is None:
                    with state_lock:
                        shared["note"] = "SORT DONE (Tray empty)" if sort_all else f"NOT FOUND: {target_shape}:{target_color}"
                    speaker.say("hoan_thanh" if sort_all else "khong_thay")
                    break

                gx, gy = target["grip_pixel"]
                grasp = interpolate_tray_angles(calib, gx, gy)
                bin_pose = bins.get(target["shape"])
                if grasp is None or bin_pose is None:
                    with state_lock:
                        shared["note"] = f"MISSING CALIB FOR {target['shape']}"
                    break

                pre_grasp = list(grasp)
                pre_grasp[1] = int(np.clip(grasp[1] + lift_j2, 0, 180))
                pre_grasp[2] = int(np.clip(grasp[2] + lift_j3, 0, 180))
                pre_grasp[5] = grip_open

                grasp_open = list(grasp)
                grasp_open[5] = grip_open

                grasp_closed = list(grasp)
                grasp_closed[5] = grip_close

                lift_closed = list(pre_grasp)
                lift_closed[5] = grip_close

                bin_above = list(bin_pose)
                bin_above[1] = int(np.clip(bin_pose[1] + lift_j2, 0, 180))
                bin_above[2] = int(np.clip(bin_pose[2] + lift_j3, 0, 180))
                bin_above[5] = grip_close

                bin_drop = list(bin_pose)
                bin_drop[5] = grip_close

                bin_release = list(bin_pose)
                bin_release[5] = grip_open

                steps = [
                    (f"APPROACH {target['shape']}:{target['color']}", pre_grasp, 0.15),
                    ("DESCEND TO BLOCK", grasp_open, 0.15),
                    ("CLOSE GRIPPER", grasp_closed, 0.35),
                    ("LIFT BLOCK", lift_closed, 0.15),
                    (f"MOVE TO BIN {target['shape']}", bin_above, 0.15),
                    ("LOWER TO BIN", bin_drop, 0.15),
                    ("RELEASE BLOCK", bin_release, 0.30),
                    ("RETRACT FROM BIN", bin_above[:-1] + [grip_open], 0.15),
                ]
                for label, pose, dwell in steps:
                    if abort_event.is_set() or stop_event.is_set():
                        break
                    with state_lock:
                        shared["note"] = f"PICK: {label}"
                    link.send("ALL " + " ".join(str(int(x)) for x in pose))
                    if not wait_until_arrived(link, abort_event):
                        break
                    sleep(dwell)

                sync_angles_from_stm32()
                if not sort_all:
                    with state_lock:
                        shared["note"] = f"PICKED {target['shape']}:{target['color']} ✔"
                    speaker.say("hoan_thanh")
                    link.send("ALL " + " ".join(str(int(x)) for x in obs))
                    wait_until_arrived(link, abort_event)
                    break
        finally:
            sync_angles_from_stm32()
            with state_lock:
                shared["busy_pick"] = False

    def handle_voice_command(res: dict):
        intent = res["intent"]
        shape = res["shape"]
        color = res["color"]
        ic = res["confidence"]["intent"]
        step = args.voice_step_deg
        grip_open = int(calib.get("grip_open", args.grip_open)) if calib else args.grip_open
        grip_close = int(calib.get("grip_close", args.grip_close)) if calib else args.grip_close

        banner = f"VOICE: {INTENT_DISPLAY.get(intent, intent)}"
        if intent == "gap_vat":
            banner += f" [{shape}:{color}]"
        banner += f" ({ic:.2f}, {res['model_ms']:.1f}ms)"
        print(f"  [EXEC] {banner}", flush=True)
        with state_lock:
            shared["voice_banner"] = banner
            bdir = shared["base_dir"]

        if intent == "dung_lai":
            emergency_stop("VOICE STOP -> FROZEN SAFELY")
            return
        if intent == "ve_goc":
            abort_event.set()
            with state_lock:
                shared["ai_track"] = False
                shared["note"] = "VOICE: HOME / OBSERVE"
            speaker.say("ve_goc")
            if calib and "observe" in calib:
                link.send("ALL " + " ".join(str(int(x)) for x in calib["observe"]))
            else:
                # Use ALL instead of HOME so STM32 doesn't accidentally arm PS2 stick drift
                link.send(f"ALL 90 90 90 90 90 {grip_open}")
            sync_angles_from_stm32()
            return
        if intent == "sang_trai":
            speaker.say("sang_trai")
            jog_joint(0, -step * bdir)
            return
        if intent == "sang_phai":
            speaker.say("sang_phai")
            jog_joint(0, +step * bdir)
            return
        if intent == "nang_len":
            speaker.say("nang_len")
            abort_event.set()
            with state_lock:
                shared["ai_track"] = False
            link.send(f"REL 2 {-step}")
            link.send(f"REL 3 {+step}")
            sync_angles_from_stm32()
            with state_lock:
                shared["note"] = f"VOICE: LIFT UP ({step} deg)"
            return
        if intent == "ha_xuong":
            speaker.say("ha_xuong")
            abort_event.set()
            with state_lock:
                shared["ai_track"] = False
            link.send(f"REL 2 {+step}")
            link.send(f"REL 3 {-step}")
            sync_angles_from_stm32()
            with state_lock:
                shared["note"] = f"VOICE: LOWER DOWN ({step} deg)"
            return
        if intent == "vuon_ra":
            speaker.say("vuon_ra")
            abort_event.set()
            with state_lock:
                shared["ai_track"] = False
            link.send(f"REL 2 {+step}")
            link.send(f"REL 3 {+step}")
            sync_angles_from_stm32()
            with state_lock:
                shared["note"] = f"VOICE: REACH FORWARD ({step} deg)"
            return
        if intent == "thu_lai":
            speaker.say("thu_lai")
            abort_event.set()
            with state_lock:
                shared["ai_track"] = False
            link.send(f"REL 2 {-step}")
            link.send(f"REL 3 {-step}")
            sync_angles_from_stm32()
            with state_lock:
                shared["note"] = f"VOICE: RETRACT BACK ({step} deg)"
            return
        if intent == "mo_kep":
            speaker.say("mo_kep")
            abort_event.set()
            with state_lock:
                shared["ai_track"] = False
            link.set_servo(6, grip_open)
            sync_angles_from_stm32()
            with state_lock:
                shared["note"] = f"VOICE: OPEN GRIPPER ({grip_open} deg)"
            return
        if intent == "dong_kep":
            speaker.say("dong_kep")
            abort_event.set()
            with state_lock:
                shared["ai_track"] = False
            link.set_servo(6, grip_close)
            sync_angles_from_stm32()
            with state_lock:
                shared["note"] = f"VOICE: CLOSE GRIPPER ({grip_close} deg)"
            return
        if intent == "gap_vat":
            t_shape = shape if shape != "none" else "all"
            t_color = color if color != "none" else "all"
            shape_clip = f"gap_{t_shape}" if t_shape in ("vuong", "chu_nhat", "tam_giac", "tru_tron") else "gap_vat"
            speaker.say(shape_clip)
            with state_lock:
                shared["target_shape"] = t_shape
                shared["target_color"] = t_color
            if calib is not None and not args.track_only:
                execute_pick_and_place(t_shape, t_color, sort_all=False)
            else:
                with state_lock:
                    shared["ai_track"] = True
                    shared["note"] = f"VOICE LOCK TRACK: {t_shape}:{t_color}"
            return
        if intent == "phan_loai":
            speaker.say("phan_loai")
            with state_lock:
                shared["target_shape"] = "all"
                shared["target_color"] = "all"
            if calib is not None and not args.track_only:
                execute_pick_and_place("all", "all", sort_all=True)
            else:
                with state_lock:
                    shared["ai_track"] = True
                    shared["note"] = "VOICE SORT MODE (Track all — calibrate C1..C4 for full Pick)"
            return

    def command_worker():
        while not stop_event.is_set():
            try:
                res = cmd_queue.get(timeout=0.1)
            except Empty:
                continue
            handle_voice_command(res)

    def voice_worker():
        chunk_samples = SAMPLE_RATE // 10  # 100 ms
        chunk_bytes = chunk_samples * 2
        ring_chunks = int(round(DURATION_SEC * 10))
        ring = deque(maxlen=ring_chunks)

        cmd = ["arecord", "-q", "-D", mic_dev, "-f", "S16_LE", "-r", str(SAMPLE_RATE), "-c", "1", "-t", "raw"]
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        ambient = []
        for _ in range(8):
            raw = proc.stdout.read(chunk_bytes)
            if len(raw) < chunk_bytes:
                break
            pcm = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
            ring.append(pcm)
            ambient.append(float(np.sqrt(np.mean(pcm ** 2))))
        floor_rms = float(np.median(ambient)) if ambient else 0.01
        trigger_rms = max(vad_rms, floor_rms * 2.8)
        allow_vad = args.voice_mode in ("both", "vad")
        print(f"[VOICE] Ambient rms={floor_rms:.4f} -> VAD trigger={trigger_rms:.4f} (allow_vad={allow_vad})", flush=True)

        cooldown = 0
        post_speech = 0
        triggered = False

        try:
            while not stop_event.is_set():
                # Manual Push-to-Talk via [V] key in OpenCV window OR [Enter] in terminal
                term_enter = False
                try:
                    if sys.stdin in select.select([sys.stdin], [], [], 0.0)[0]:
                        _ = sys.stdin.readline()
                        term_enter = True
                except Exception:
                    pass

                if ptt_trigger.is_set() or term_enter:
                    ptt_trigger.clear()
                    with state_lock:
                        shared["voice_banner"] = f"VOICE: >>> LISTENING ({DURATION_SEC:.1f}s) SPEAK NOW! <<<"
                    chunks = []
                    for _ in range(ring_chunks):
                        raw = proc.stdout.read(chunk_bytes)
                        if len(raw) < chunk_bytes:
                            break
                        pcm = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
                        ring.append(pcm)
                        chunks.append(pcm)
                    if chunks:
                        res = voice_predictor.predict(np.concatenate(chunks))
                        print("  [VOICE PTT]", json.dumps(res, ensure_ascii=False), flush=True)
                        if res["accepted"]:
                            if res["intent"] == "dung_lai":
                                emergency_stop("VOICE STOP -> FROZEN SAFELY")
                            else:
                                cmd_queue.put(res)
                        else:
                            with state_lock:
                                shared["voice_banner"] = f"VOICE: Ignored ({res['intent']} {res['confidence']['intent']:.2f})"
                            speaker.say("noi_lai")
                    cooldown = 8
                    triggered = False
                    continue

                raw = proc.stdout.read(chunk_bytes)
                if len(raw) < chunk_bytes:
                    sleep(0.02)
                    continue
                pcm = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
                ring.append(pcm)
                if not allow_vad or speaker.is_speaking():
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
                        res = voice_predictor.predict(np.concatenate(tuple(ring)))
                        if res["accepted"]:
                            print("  [VOICE VAD]", json.dumps(res, ensure_ascii=False), flush=True)
                            if res["intent"] == "dung_lai":
                                emergency_stop("VOICE STOP -> FROZEN SAFELY")
                            else:
                                cmd_queue.put(res)
                        triggered = False
                        cooldown = 10
        finally:
            proc.terminate()

    def vision_worker(stream: LatestFrame):
        seq = 0
        last_sent_s1 = -999
        last_uart = 0.0
        last_sync = 0.0

        while not stop_event.is_set():
            seq, frm = stream.get_next(seq)
            raw_objects, stages = detector.run(frm, color_min=0.40)
            objects = filter_valid_objects(raw_objects, calib, frm.shape[0])
            with state_lock:
                latest_objects[:] = objects
                ai_on = shared["ai_track"]
                busy_pick = shared["busy_pick"]
                bdir = shared["base_dir"]
                t_shape = shared["target_shape"]
                t_color = shared["target_color"]

            target = pick_target(objects, t_shape, t_color, frm.shape[1])
            now = perf_counter()

            if ai_on and not busy_pick and target is not None and (now - last_uart >= 0.04):
                last_uart = now
                gx = target["grip_pixel"][0]
                err_px = gx - (frm.shape[1] * 0.5)
                if abs(err_px) > args.deadband_px:
                    step_deg = float(np.clip(err_px * args.kp_deg * bdir, -args.max_step_deg, args.max_step_deg))
                    with state_lock:
                        new_a = max(15.0, min(165.0, shared["angles"][0] + step_deg))
                        shared["angles"][0] = new_a
                        int_a = int(round(new_a))
                    if int_a != last_sent_s1:
                        link.set_servo(1, int_a)
                        last_sent_s1 = int_a
                        with state_lock:
                            shared["note"] = f"TRACK {target['shape']}:{target['color']} err={err_px:+.0f}px S1={int_a}"
                else:
                    with state_lock:
                        shared["note"] = f"LOCKED {target['shape']}:{target['color']} S1={int(round(shared['angles'][0]))}"
            elif not busy_pick and (now - last_sync >= 0.6):
                last_sync = now
                sync_angles_from_stm32()

            with state_lock:
                note = shared["note"]
                vban = shared["voice_banner"]
                a_snap = [int(round(x)) for x in shared["angles"]]
            fps = 1000.0 / max(1.0, stages["total_ms"])
            caption = f"{fps:.1f} FPS ({stages['total_ms']:.0f}ms) | {note}"
            latest_ui.append((seq, frm, objects, target, caption, vban, a_snap))

    KEY_MAP = {
        ord("a"): (0, -5), ord("d"): (0, +5),
        ord("w"): (1, +5), ord("s"): (1, -5),
        ord("i"): (2, +5), ord("k"): (2, -5),
        ord("j"): (3, -5), ord("l"): (3, +5),
        ord("u"): (4, -5), ord("o"): (4, +5),
        ord("z"): (5, -8), ord("x"): (5, +8),
    }

    cmd_thread = Thread(target=command_worker, daemon=True)
    cmd_thread.start()
    voice_thread = None
    if voice_predictor is not None:
        voice_thread = Thread(target=voice_worker, daemon=True)
        voice_thread.start()

    try:
        with Picamera2() as camera:
            config = camera.create_video_configuration(
                main={"size": (640, 480), "format": "RGB888"},
                controls={"FrameRate": 30.0},
                buffer_count=4,
                queue=False,
            )
            camera.configure(config)
            camera.start()
            speaker.say("ready")

            with LatestFrame(camera, flip180=not args.no_flip) as stream:
                v_thread = Thread(target=vision_worker, args=(stream,), daemon=True)
                v_thread.start()
                win = "Robot 6-DOF Dual AI (Vision + Voice + STM32) | V:Voice  Space:STOP  T:Track  H:Home  Q:Quit"
                cv2.namedWindow(win, cv2.WINDOW_NORMAL)
                shown_seq = -1

                while not stop_event.is_set():
                    if latest_ui:
                        seq, frm, objects, target, caption, vban, a_snap = latest_ui[0]
                        if seq != shown_seq:
                            view = paint(frm, objects, caption)
                            h_v, w_v = view.shape[:2]
                            cx = w_v // 2
                            cv2.line(view, (cx, 54), (cx, h_v - 26), (255, 255, 0), 1)
                            if target is not None:
                                gx, gy = target["grip_pixel"]
                                cv2.circle(view, (gx, gy), 11, (0, 255, 255), 2, lineType=cv2.LINE_AA)
                            # Voice status bar right under top caption
                            cv2.rectangle(view, (0, 28), (w_v, 52), (18, 42, 72), -1)
                            cv2.putText(view, vban, (8, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (120, 240, 255), 1, cv2.LINE_AA)
                            # Bottom joint angle bar
                            cv2.rectangle(view, (0, h_v - 24), (w_v, h_v), (24, 24, 24), -1)
                            hud = f"S1:{a_snap[0]} S2:{a_snap[1]} S3:{a_snap[2]} S4:{a_snap[3]} S5:{a_snap[4]} S6:{a_snap[5]} | V:Voice Space:STOP T:Track F:Flip H:Home"
                            cv2.putText(view, hud, (6, h_v - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (220, 255, 220), 1, cv2.LINE_AA)
                            cv2.imshow(win, view)
                            shown_seq = seq

                    key = cv2.waitKey(10) & 0xFF
                    if key in (ord("q"), 27):
                        stop_event.set()
                        break
                    elif key == ord("v"):
                        if voice_predictor is not None:
                            ptt_trigger.set()
                    elif key == ord(" "):
                        emergency_stop("MANUAL FREEZE (STOP)")
                    elif key in KEY_MAP:
                        j_idx, d_deg = KEY_MAP[key]
                        jog_joint(j_idx, d_deg)
                    elif key == ord("t"):
                        with state_lock:
                            shared["ai_track"] = not shared["ai_track"]
                            shared["note"] = "AI TRACK ON" if shared["ai_track"] else "MANUAL / VOICE MODE"
                    elif key == ord("f"):
                        with state_lock:
                            shared["base_dir"] *= -1
                            shared["note"] = f"FLIPPED base_dir={shared['base_dir']}"
                    elif key == ord("h"):
                        abort_event.set()
                        with state_lock:
                            shared["ai_track"] = False
                            shared["note"] = "HOME / OBSERVE"
                        speaker.say("ve_goc")
                        if calib and "observe" in calib:
                            link.send("ALL " + " ".join(str(int(x)) for x in calib["observe"]))
                        else:
                            link.send(f"ALL 90 90 90 90 90 {args.grip_open}")
                        sync_angles_from_stm32()
                    elif key == ord("0"):
                        abort_event.set()
                        with state_lock:
                            shared["ai_track"] = False
                            shared["note"] = "ALL SERVOS OFF"
                        link.send("OFF")
                v_thread.join(timeout=2.0)
                cv2.destroyAllWindows()
    except KeyboardInterrupt:
        stop_event.set()
    finally:
        stop_event.set()
        abort_event.set()
        if voice_thread is not None:
            voice_thread.join(timeout=2.0)
        speaker.close()
        link.close()


def main():
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=str, default="/dev/ttyAMA0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--no-stm32", action="store_true", help="Chạy test Vision + Voice không cần nối STM32")
    parser.add_argument("--no-voice", action="store_true", help="Tắt Voice AI, chỉ chạy Vision + STM32")
    parser.add_argument("--vision-model", type=Path, default=here / "wrist_seg_v2.onnx")
    parser.add_argument("--voice-model", type=Path, default=here / "voice_cmd_v1.onnx")
    parser.add_argument("--calib", type=Path, default=here / "robot_calib.json")
    parser.add_argument("--track-only", action="store_true", help="Chỉ xoay đế bám mục tiêu (chưa gắp thả 6 khớp)")
    parser.add_argument("--vision-threads", type=int, default=2)
    parser.add_argument("--voice-threads", type=int, default=1)
    parser.add_argument("--voice-mode", choices=("both", "ptt", "vad"), default="both")
    parser.add_argument("--mic-device", type=str, default=None)
    parser.add_argument("--voice-min-conf", type=float, default=None)
    parser.add_argument("--vad-rms", type=float, default=None)
    parser.add_argument("--voice-step-deg", type=int, default=15, help="Số độ di chuyển mỗi lệnh giọng nói (trái/phải/lên/xuống)")
    parser.add_argument("--grip-open", type=int, default=120, help="Góc mở kẹp mặc định (khi chưa có robot_calib.json)")
    parser.add_argument("--grip-close", type=int, default=35, help="Góc đóng kẹp mặc định (khi chưa có robot_calib.json)")
    parser.add_argument("--voice-clips", type=Path, default=here / "voice_clips", help="Thư mục file WAV giọng nói phản hồi tiếng Việt")
    parser.add_argument("--speaker-device", type=str, default=None, help="Thiết bị ALSA loa (mặc định tự tìm MAX98357A)")
    parser.add_argument("--no-speaker", action="store_true", help="Tắt phát âm thanh phản hồi qua loa")
    parser.add_argument("--threshold", type=float, default=0.72)
    parser.add_argument("--no-flip", action="store_true")
    parser.add_argument("--kp-deg", type=float, default=0.025)
    parser.add_argument("--base-dir", type=int, default=-1, choices=(-1, 1))
    parser.add_argument("--deadband-px", type=int, default=30)
    parser.add_argument("--max-step-deg", type=float, default=3.0)
    parser.add_argument("--speed", type=int, default=3, help="Tốc độ STM32 (1..180, khuyên dùng 2..6 cho mượt)")
    args = parser.parse_args()
    run_unified_robot(args)


if __name__ == "__main__":
    main()
