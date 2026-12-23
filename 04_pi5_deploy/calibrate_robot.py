"""Interactive 5-minute Calibration Tool for 6-DOF Pick-and-Place (`robot_calib.json`).

Run on Raspberry Pi 5 (after mounting the 60x60 cm workspace & 5V 20A PSU):
    python3 calibrate_robot.py --port /dev/ttyAMA0 --speed 4

Use keyboard (or PS2 wireless controller!) to position the gripper, then press:
    [1] Save OBSERVE pose (high view seeing whole Pick Tray)
    [2] Save C1 (Top-Left tray corner)   — also records clicked/detected pixel
    [3] Save C2 (Top-Right tray corner)
    [4] Save C3 (Bottom-Right tray corner)
    [5] Save C4 (Bottom-Left tray corner)
    [6] Save BIN_vuong    (Drop pose for square blocks)
    [7] Save BIN_tam_giac (Drop pose for triangle blocks)
    [8] Save BIN_tru_tron (Drop pose for cylinder blocks)
    [9] Save BIN_chu_nhat (Drop pose for rectangle blocks)
    [[] Save GRIP_OPEN angle (current S6)
    []] Save GRIP_CLOSE angle (current S6)
    [Enter] Save `robot_calib.json` to disk
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from time import sleep

import cv2

from pi_wrist_live import LatestFrame
from pi_vision_stm32 import SimpleSTM32Link


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=str, default="/dev/ttyAMA0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--speed", type=int, default=4)
    parser.add_argument("--no-flip", action="store_true")
    parser.add_argument("--out", type=Path, default=Path(__file__).resolve().parent / "robot_calib.json")
    args = parser.parse_args()

    from picamera2 import Picamera2

    calib = {
        "observe": [90, 90, 90, 90, 90, 120],
        "grip_open": 120,
        "grip_close": 35,
        "lift_j2_delta": 18,
        "lift_j3_delta": -10,
        "corners": {},
        "bins": {},
    }
    if args.out.is_file():
        calib.update(json.loads(args.out.read_text(encoding="utf-8")))
        print(f"Loaded existing calibration from {args.out}")

    link = SimpleSTM32Link(args.port, args.baud)
    link.send(f"SPEED {args.speed}")

    clicked_px = [320, 240]

    def on_mouse(event, x, y, _flags, _param):
        if event == cv2.EVENT_LBUTTONDOWN:
            clicked_px[0], clicked_px[1] = x, y

    def read_angles() -> list[int]:
        st = link.get_status()
        out = []
        for i in range(1, 7):
            v = st.get(f"s{i}", 90)
            out.append(int(v) if isinstance(v, int) and 0 <= v <= 180 else 90)
        return out

    KEY_JOG = {
        ord("a"): (1, -4), ord("d"): (1, +4),
        ord("w"): (2, +4), ord("s"): (2, -4),
        ord("i"): (3, +4), ord("k"): (3, -4),
        ord("j"): (4, -4), ord("l"): (4, +4),
        ord("u"): (5, -4), ord("o"): (5, +4),
        ord("z"): (6, -6), ord("x"): (6, +6),
    }
    CORNER_KEYS = {ord("2"): "C1", ord("3"): "C2", ord("4"): "C3", ord("5"): "C4"}
    BIN_KEYS = {ord("6"): "vuong", ord("7"): "tam_giac", ord("8"): "tru_tron", ord("9"): "chu_nhat"}

    status_msg = "Click C1..C4 pixel on image while at OBSERVE, then move arm & press 2..5!"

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

            with LatestFrame(camera, flip180=not args.no_flip) as stream:
                win = "Robot 6-DOF Calibration (Click pixel + Keys 1..9, [, ], Enter=Save, Q=Quit)"
                cv2.namedWindow(win, cv2.WINDOW_NORMAL)
                cv2.setMouseCallback(win, on_mouse)
                seq = 0
                while True:
                    seq, frm = stream.get_next(seq)
                    view = frm.copy()
                    angles = read_angles()

                    # Draw saved corner pixels & current clicked crosshair
                    for cname, cdata in calib["corners"].items():
                        px, py = cdata["pixel"]
                        cv2.circle(view, (int(px), int(py)), 6, (0, 255, 0), -1)
                        cv2.putText(view, cname, (int(px) + 8, int(py) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
                    cv2.drawMarker(view, (clicked_px[0], clicked_px[1]), (0, 255, 255), cv2.MARKER_CROSS, 18, 2)

                    cv2.rectangle(view, (0, 0), (640, 50), (20, 20, 20), -1)
                    cv2.putText(view, f"Angles: {angles} | ClickPx: {clicked_px}", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (220, 255, 220), 1)
                    cv2.putText(view, status_msg[:78], (8, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (100, 230, 255), 1)

                    cv2.rectangle(view, (0, 452), (640, 480), (20, 20, 20), -1)
                    saved_c = ",".join(sorted(calib["corners"].keys()))
                    saved_b = ",".join(sorted(calib["bins"].keys()))
                    cv2.putText(
                        view,
                        f"1:OBS 2-5:C1-C4[{saved_c}] 6-9:Bins[{saved_b}] [/]:Grip({calib['grip_open']}/{calib['grip_close']}) Enter:SAVE",
                        (6, 470),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.38,
                        (255, 240, 180),
                        1,
                    )
                    cv2.imshow(win, view)
                    key = cv2.waitKey(30) & 0xFF
                    if key in (ord("q"), 27):
                        break
                    elif key in KEY_JOG:
                        j, d = KEY_JOG[key]
                        link.send(f"REL {j} {d}")
                    elif key == ord("h"):
                        link.send("HOME")
                    elif key == ord(" "):
                        link.send("STOP")
                    elif key == ord("1"):
                        calib["observe"] = angles
                        status_msg = f"Saved OBSERVE = {angles}"
                    elif key in CORNER_KEYS:
                        cname = CORNER_KEYS[key]
                        calib["corners"][cname] = {"pixel": list(clicked_px), "angles": angles}
                        status_msg = f"Saved {cname}: px={clicked_px}, angles={angles}"
                    elif key in BIN_KEYS:
                        bname = BIN_KEYS[key]
                        calib["bins"][bname] = angles
                        status_msg = f"Saved BIN_{bname} = {angles}"
                    elif key == ord("["):
                        calib["grip_open"] = angles[5]
                        status_msg = f"Saved GRIP_OPEN = {angles[5]}"
                    elif key == ord("]"):
                        calib["grip_close"] = angles[5]
                        status_msg = f"Saved GRIP_CLOSE = {angles[5]}"
                    elif key in (13, 10):  # Enter
                        args.out.write_text(json.dumps(calib, indent=2), encoding="utf-8")
                        status_msg = f"SAVED TO {args.out.name}!"
                        print(status_msg, flush=True)
                cv2.destroyAllWindows()
    finally:
        link.close()


if __name__ == "__main__":
    main()
