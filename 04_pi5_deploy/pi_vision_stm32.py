"""Unified WristSegNet Vision + Laptop Keyboard Manual + AI Base Tracking on Raspberry Pi 5.

Works seamlessly with STM32F103C8T6 unified PS2 + UART2 (`PA2/PA3`, `115200 8N1`) firmware:
- PS2 manual sticks work directly on STM32 at any time (START to arm, SELECT to OFF).
- Laptop/VNC keyboard manual controls all 6 joints right inside the camera window:
    A / D : Joint 1 (Base)        -5 / +5 deg
    W / S : Joint 2 (Shoulder)    +5 / -5 deg
    I / K : Joint 3 (Elbow)       +5 / -5 deg
    J / L : Joint 4 (Wrist Pitch) -5 / +5 deg
    U / O : Joint 5 (Wrist Roll)  -5 / +5 deg
    Z / X : Joint 6 (Gripper)     -8 / +8 deg
    H     : Soft HOME (all 90 deg)
    0     : OFF (release all servos)
- AI Visual Tracking (Joint 1 / CH0 follows block left <-> right):
    T     : Toggle AI Track ON / OFF (ON by default)
    F     : Flip tracking direction (+1 <-> -1) live if base turns opposite way
    Q     : Quit

CLI Modes:
    python3 pi_vision_stm32.py --port /dev/ttyAMA0 --ping-only
    python3 pi_vision_stm32.py --port /dev/ttyAMA0 --manual
    python3 pi_vision_stm32.py --port /dev/ttyAMA0 --model wrist_seg_v2.onnx
"""

from __future__ import annotations

import argparse
from collections import deque
from pathlib import Path
from threading import Event, Lock, Thread
from time import perf_counter, sleep

import cv2
import numpy as np

from pi_wrist_live import LatestFrame, WristONNXDetector, paint


class SimpleSTM32Link:
    def __init__(self, port: str, baud: int = 115200, timeout: float = 0.25):
        import serial
        self.ser = serial.Serial(port=port, baudrate=baud, timeout=timeout, write_timeout=timeout)
        self.lock = Lock()
        sleep(0.05)
        self.ser.reset_input_buffer()

    def close(self):
        self.ser.close()

    def send(self, line: str) -> str:
        wire = (line.strip() + "\n").encode("ascii")
        with self.lock:
            if self.ser.in_waiting:
                self.ser.reset_input_buffer()
            self.ser.write(wire)
            self.ser.flush()
            raw = self.ser.readline()
        return raw.decode("ascii", errors="ignore").strip()

    def set_servo(self, idx: int, angle: int) -> str:
        angle = max(0, min(180, int(round(angle))))
        return self.send(f"{idx} {angle}")

    def get_status(self) -> dict:
        rep = self.send("STATUS")
        out = {}
        if "OK STATUS " in rep:
            for tok in rep.split("OK STATUS ", 1)[1].split():
                if "=" in tok:
                    k, v = tok.split("=", 1)
                    try:
                        out[k] = int(v)
                    except ValueError:
                        out[k] = v
        return out


def pick_target(objects, target_shape: str, target_color: str, frame_w: int):
    matches = []
    for obj, _ in objects:
        if target_shape != "all" and obj["shape"] != target_shape:
            continue
        if target_color != "all" and obj["color"] != target_color:
            continue
        matches.append(obj)
    if not matches:
        return None
    cx = frame_w * 0.5
    return min(matches, key=lambda o: abs(o["grip_pixel"][0] - cx))


def run_ping_test(link: SimpleSTM32Link):
    print("1) PING ->", link.send("PING"), flush=True)
    print("2) STATUS ->", link.send("STATUS"), flush=True)


def run_manual_console(link: SimpleSTM32Link):
    print("Nhập lệnh (VD: `1 90`, `2 110`, `ALL 90 90 90 90 90 90`, `SPEED 10`, `HOME`, `OFF`, `STATUS`, `q` thoát):")
    while True:
        cmd = input("> ").strip()
        if not cmd:
            continue
        if cmd.lower() in ("q", "quit", "exit"):
            break
        print("  <-", link.send(cmd), flush=True)


def run_vision_and_manual(detector: WristONNXDetector, link: SimpleSTM32Link, args):
    from picamera2 import Picamera2

    latest_ui = deque(maxlen=1)
    stop_event = Event()
    state_lock = Lock()

    # Sync initial angles from STM32 (preserves PS2 position if already armed!)
    st = link.get_status()
    angles = [90.0] * 6
    for i in range(6):
        val = st.get(f"s{i + 1}", -1)
        if isinstance(val, int) and 0 <= val <= 180:
            angles[i] = float(val)
    if args.speed:
        link.send(f"SPEED {args.speed}")

    shared = {
        "angles": angles,
        "ai_track": True,
        "base_dir": int(args.base_dir),
        "note": "AI TRACK ON",
    }

    def jog_joint(joint_idx: int, delta_deg: float):
        with state_lock:
            shared["ai_track"] = False  # Pause AI tracking when user manually jogs
            cur = shared["angles"][joint_idx]
            nxt = max(0.0, min(180.0, cur + delta_deg))
            shared["angles"][joint_idx] = nxt
            target_int = int(round(nxt))
            shared["note"] = f"MANUAL S{joint_idx + 1}={target_int} deg (T: AI ON)"
        link.set_servo(joint_idx + 1, target_int)

    def control_worker(stream: LatestFrame):
        seq = 0
        last_sent_s1 = -999
        last_uart = 0.0
        last_sync = 0.0

        while not stop_event.is_set():
            seq, frm = stream.get_next(seq)
            objects, stages = detector.run(frm, color_min=0.40)
            target = pick_target(objects, args.target_shape, args.target_color, frm.shape[1])

            now = perf_counter()
            with state_lock:
                ai_on = shared["ai_track"]
                bdir = shared["base_dir"]

            if ai_on and target is not None and (now - last_uart >= 0.03):
                last_uart = now
                gx = target["grip_pixel"][0]
                err_px = gx - (frm.shape[1] * 0.5)
                if abs(err_px) > args.deadband_px:
                    step_deg = float(np.clip(err_px * args.kp_deg * bdir, -args.max_step_deg, args.max_step_deg))
                    with state_lock:
                        new_a = max(float(args.min_angle), min(float(args.max_angle), shared["angles"][0] + step_deg))
                        shared["angles"][0] = new_a
                        int_a = int(round(new_a))
                    if int_a != last_sent_s1:
                        rep = link.set_servo(1, int_a)
                        last_sent_s1 = int_a
                        with state_lock:
                            shared["note"] = f"AI TRACK {target['shape']}:{target['color']} err={err_px:+.0f}px -> {rep} (F:flip)"
                    else:
                        with state_lock:
                            shared["note"] = f"LIMIT S1={int_a} (Bam [F] de dao chieu!)"
                else:
                    with state_lock:
                        shared["note"] = f"LOCKED {target['shape']}:{target['color']} S1={int(round(shared['angles'][0]))} deg"
            elif now - last_sync >= 0.5:
                # Periodically sync angles from STM32 so PS2 stick moves stay in sync!
                last_sync = now
                st_now = link.get_status()
                with state_lock:
                    for i in range(6):
                        v = st_now.get(f"s{i + 1}", -1)
                        if isinstance(v, int) and 0 <= v <= 180:
                            shared["angles"][i] = float(v)
                    if ai_on and target is None:
                        shared["note"] = f"AI WAIT TARGET | S1={int(round(shared['angles'][0]))} (T:Manual)"

            with state_lock:
                note = shared["note"]
                a_snap = [int(round(x)) for x in shared["angles"]]
            caption = f"{stages['total_ms']:.0f}ms | {note}"
            latest_ui.append((seq, frm, objects, target, caption, a_snap))

    KEY_MAP = {
        ord("a"): (0, -5), ord("d"): (0, +5),
        ord("w"): (1, +5), ord("s"): (1, -5),
        ord("i"): (2, +5), ord("k"): (2, -5),
        ord("j"): (3, -5), ord("l"): (3, +5),
        ord("u"): (4, -5), ord("o"): (4, +5),
        ord("z"): (5, -8), ord("x"): (5, +8),
    }

    with Picamera2() as camera:
        config = camera.create_video_configuration(
            main={"size": (640, 480), "format": "RGB888"},
            controls={"FrameRate": 30.0},
            buffer_count=4,
            queue=False,
        )
        camera.configure(config)
        camera.start()

        with LatestFrame(camera, flip180=not args.no_flip) as stream:
            worker = Thread(target=control_worker, args=(stream,), daemon=True)
            worker.start()
            win = "Robot AI Track + Laptop Manual | T:AI  F:Flip  H:Home  0:OFF  Q:Quit"
            cv2.namedWindow(win, cv2.WINDOW_NORMAL)
            shown_seq = -1
            try:
                while not stop_event.is_set():
                    if latest_ui:
                        seq, frm, objects, target, caption, a_snap = latest_ui[0]
                        if seq != shown_seq:
                            view = paint(frm, objects, caption)
                            cx = view.shape[1] // 2
                            cv2.line(view, (cx, 32), (cx, view.shape[0] - 26), (255, 255, 0), 1)
                            cv2.line(view, (cx - args.deadband_px, 32), (cx - args.deadband_px, view.shape[0] - 26), (110, 110, 110), 1)
                            cv2.line(view, (cx + args.deadband_px, 32), (cx + args.deadband_px, view.shape[0] - 26), (110, 110, 110), 1)
                            if target is not None:
                                gx, gy = target["grip_pixel"]
                                cv2.circle(view, (gx, gy), 10, (0, 255, 255), 2, lineType=cv2.LINE_AA)
                            # Bottom status bar showing all 6 joint angles + hotkeys
                            h_v, w_v = view.shape[:2]
                            cv2.rectangle(view, (0, h_v - 24), (w_v, h_v), (24, 24, 24), -1)
                            hud = f"S1:{a_snap[0]} S2:{a_snap[1]} S3:{a_snap[2]} S4:{a_snap[3]} S5:{a_snap[4]} S6:{a_snap[5]} | A/D W/S I/K J/L U/O Z/X | T:AI F:Flip"
                            cv2.putText(view, hud, (6, h_v - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (220, 255, 220), 1, cv2.LINE_AA)
                            cv2.imshow(win, view)
                            shown_seq = seq

                    key = cv2.waitKey(10) & 0xFF
                    if key in (ord("q"), 27):
                        stop_event.set()
                        break
                    elif key in KEY_MAP:
                        j_idx, d_deg = KEY_MAP[key]
                        jog_joint(j_idx, d_deg)
                    elif key == ord("t"):
                        with state_lock:
                            shared["ai_track"] = not shared["ai_track"]
                            shared["note"] = "AI TRACK ON" if shared["ai_track"] else "MANUAL MODE (Keys / PS2)"
                    elif key == ord("f"):
                        with state_lock:
                            shared["base_dir"] *= -1
                            shared["note"] = f"FLIPPED base_dir={shared['base_dir']}"
                    elif key == ord("h"):
                        with state_lock:
                            shared["ai_track"] = False
                            shared["angles"] = [90.0] * 6
                            shared["note"] = "HOME 90 deg"
                        link.send("HOME")
                    elif key == ord("0"):
                        with state_lock:
                            shared["ai_track"] = False
                            shared["note"] = "ALL SERVOS OFF"
                        link.send("OFF")
            except KeyboardInterrupt:
                stop_event.set()
            finally:
                stop_event.set()
                worker.join(timeout=2.0)
                cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=str, default="/dev/ttyAMA0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--ping-only", action="store_true")
    parser.add_argument("--manual", action="store_true", help="Gõ tay từng lệnh góc như Serial Monitor Arduino")
    parser.add_argument("--model", type=Path, default=Path(__file__).with_name("wrist_seg_v2.onnx"))
    parser.add_argument("--threads", type=int, default=2)
    parser.add_argument("--no-flip", action="store_true")
    parser.add_argument("--threshold", type=float, default=0.55)
    parser.add_argument("--target-shape", type=str, default="all", choices=("all", "chu_nhat", "tam_giac", "tru_tron", "vuong"))
    parser.add_argument("--target-color", type=str, default="all", choices=("all", "do", "vang", "xanh_la", "xanh_duong", "trang"))
    parser.add_argument("--min-angle", type=int, default=0)
    parser.add_argument("--max-angle", type=int, default=180)
    parser.add_argument("--kp-deg", type=float, default=0.07, help="Độ nhạy xoay khớp 1 (độ / pixel lệch)")
    parser.add_argument("--base-dir", type=int, default=-1, choices=(-1, 1))
    parser.add_argument("--deadband-px", type=int, default=20)
    parser.add_argument("--max-step-deg", type=float, default=12.0)
    parser.add_argument("--speed", type=int, default=180, help="Tốc độ STM32 (1..180, 180 = full tốc độ)")
    args = parser.parse_args()

    link = SimpleSTM32Link(args.port, args.baud)
    try:
        if args.ping_only:
            run_ping_test(link)
            return
        if args.manual:
            run_manual_console(link)
            return
        detector = WristONNXDetector(args.model, threads=args.threads, threshold=args.threshold)
        run_vision_and_manual(detector, link, args)
    finally:
        link.close()


if __name__ == "__main__":
    main()
