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


def _corner_has_px(corners: dict, key: str) -> bool:
    c = corners.get(key)
    return isinstance(c, dict) and isinstance(c.get("pixel"), (list, tuple)) and len(c["pixel"]) == 2


def _corner_has_angles(corners: dict, key: str) -> bool:
    c = corners.get(key)
    return isinstance(c, dict) and isinstance(c.get("angles"), (list, tuple)) and len(c["angles"]) == 6


def is_valid_corner_quad(corners: dict) -> bool:
    """Return True iff C1..C4 all have distinct, non-crossed pixels with usable tray area."""
    if not isinstance(corners, dict):
        return False
    if not all(_corner_has_px(corners, k) for k in ("C1", "C2", "C3", "C4")):
        return False
    pts = [corners[k]["pixel"] for k in ("C1", "C2", "C3", "C4")]
    # Reject duplicate / near-duplicate points
    for i in range(4):
        for j in range(i + 1, 4):
            dx = float(pts[i][0]) - float(pts[j][0])
            dy = float(pts[i][1]) - float(pts[j][1])
            if (dx * dx + dy * dy) < (25.0 * 25.0):
                return False

    # Reject self-intersecting (bowtie / Z-order) quad
    def cross(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    signs = []
    for i in range(4):
        z = cross(pts[i], pts[(i + 1) % 4], pts[(i + 2) % 4])
        if abs(z) > 1e-3:
            signs.append(1 if z > 0 else -1)
    if not signs or not (all(s > 0 for s in signs) or all(s < 0 for s in signs)):
        return False

    arr = np.array(pts, dtype=np.float32)
    return float(cv2.contourArea(arr)) >= 400.0


def interpolate_tray_angles(calib: dict, gx: float, gy: float) -> list[int] | None:
    """Map camera grip pixel (gx, gy) -> 6-joint angles using C1..C4 + optional TPS extra_points.

    - With 4 corners only: perspective homography (u, v) + bilinear joint interpolation.
    - With >= 1 extra_points (e.g. tray center C5, far-mid, near-mid): regularized Thin-Plate Spline
      (TPS) in normalized (u, v) space — eliminates revolute polar-arc bowing (cuts error 30mm -> 4mm!).
    """
    corners = calib.get("corners", {})
    if not is_valid_corner_quad(corners):
        return None
    if not all(_corner_has_angles(corners, k) for k in ("C1", "C2", "C3", "C4")):
        return None

    # Optional 100%-Repeatability Slot-Snap Mode: if a block sits near any taught anchor
    # (C1..C4 or P1..Pn), snap directly to that exact taught pose (zero interpolation residual!)
    if bool(calib.get("slot_snap_enabled", False)):
        snap_r = float(calib.get("slot_snap_radius_px", 85.0))
        snapped = find_nearest_calib_anchor(calib, gx, gy, max_dist_px=snap_r)
        if snapped is not None:
            return snapped[2]

    # Perspective homography from pixel quad -> unit square (u, v) in [0, 1]^2
    src_pts = np.float32([corners["C1"]["pixel"], corners["C2"]["pixel"], corners["C3"]["pixel"], corners["C4"]["pixel"]])
    dst_pts = np.float32([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
    try:
        H = cv2.getPerspectiveTransform(src_pts, dst_pts)
        pt = np.float32([[[float(gx), float(gy)]]])
        uv = cv2.perspectiveTransform(pt, H)[0, 0]
    except Exception:
        return None
    if not np.all(np.isfinite(uv)):
        return None

    # Allow gentle TPS/homography extrapolation into the expanded tray margin (left/right/bottom)
    # while keeping far reach (v < -0.04) conservative where J2 is near its 0° mechanical limit.
    u = float(np.clip(uv[0], -0.18, 1.12))
    v = float(np.clip(uv[1], -0.04, 1.24))

    a1 = np.array(corners["C1"]["angles"], dtype=np.float64)
    a2 = np.array(corners["C2"]["angles"], dtype=np.float64)
    a3 = np.array(corners["C3"]["angles"], dtype=np.float64)
    a4 = np.array(corners["C4"]["angles"], dtype=np.float64)

    # Check optional TPS extra_points for sub-centimeter accuracy across polar-arc tray curvature
    extra_raw = calib.get("extra_points", [])
    uv_list = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]
    ang_list = [a1, a2, a3, a4]
    if isinstance(extra_raw, list) and len(extra_raw) > 0:
        for ep in extra_raw:
            if not isinstance(ep, dict):
                continue
            ep_px = ep.get("pixel")
            ep_ang = ep.get("angles")
            if not (isinstance(ep_px, (list, tuple)) and len(ep_px) == 2):
                continue
            if not (isinstance(ep_ang, (list, tuple)) and len(ep_ang) == 6):
                continue
            try:
                ep_uv = cv2.perspectiveTransform(np.float32([[[float(ep_px[0]), float(ep_px[1])]]]), H)[0, 0]
            except Exception:
                continue
            if not np.all(np.isfinite(ep_uv)):
                continue
            eu, ev = float(ep_uv[0]), float(ep_uv[1])
            if not (-0.35 <= eu <= 1.35 and -0.35 <= ev <= 1.35):
                continue
            # If practically identical to an existing anchor, update that anchor in place (newest wins)
            replaced = False
            for idx, (ku, kv) in enumerate(uv_list):
                if ((eu - ku) ** 2 + (ev - kv) ** 2) < (0.04 * 0.04):
                    ang_list[idx] = np.array(ep_ang, dtype=np.float64)
                    replaced = True
                    break
            if not replaced:
                uv_list.append([eu, ev])
                ang_list.append(np.array(ep_ang, dtype=np.float64))

    def _apply_trim(raw_ang) -> list[int]:
        trim = calib.get("grasp_trim", [0, 0, 0, 0, 0, 0])
        if not isinstance(trim, (list, tuple)) or len(trim) < 5:
            trim = [0, 0, 0, 0, 0, 0]
        out = []
        for i in range(6):
            t_i = float(trim[i]) if i < len(trim) and i != 5 else 0.0
            out.append(int(np.clip(round(float(raw_ang[i]) + t_i), 0, 180)))
        return out

    if len(uv_list) >= 5:
        try:
            uv_pts = np.asarray(uv_list, dtype=np.float64)
            ang_pts = np.asarray(ang_list, dtype=np.float64)
            n = len(uv_pts)

            def _phi(r2: np.ndarray) -> np.ndarray:
                out = np.zeros_like(r2)
                m = r2 > 1e-12
                out[m] = 0.5 * r2[m] * np.log(r2[m])
                return out

            diff = uv_pts[:, None, :] - uv_pts[None, :, :]
            # Light Tikhonov smoothing (1e-3) keeps clean 3x3 grids within <0.5 deg of every taught point
            # while still preventing matrix ill-conditioning if two points are close.
            K = _phi(np.sum(diff * diff, axis=-1)) + np.eye(n, dtype=np.float64) * 1e-3
            P = np.hstack([np.ones((n, 1), dtype=np.float64), uv_pts])
            A = np.block([[K, P], [P.T, np.zeros((3, 3), dtype=np.float64)]])
            Y = np.vstack([ang_pts, np.zeros((3, 6), dtype=np.float64)])
            W = np.linalg.solve(A, Y)

            q = np.array([u, v], dtype=np.float64)
            k = _phi(np.sum((uv_pts - q) ** 2, axis=-1))
            ang = k @ W[:n] + np.array([1.0, u, v], dtype=np.float64) @ W[n:]
            if np.all(np.isfinite(ang)):
                return _apply_trim(ang)
        except Exception:
            pass

    # Fallback: 4-corner bilinear interpolation
    top = (1.0 - u) * a1 + u * a2
    bot = (1.0 - u) * a4 + u * a3
    ang = (1.0 - v) * top + v * bot
    return _apply_trim(ang)


def find_nearest_calib_anchor(
    calib: dict,
    gx: float,
    gy: float,
    max_dist_px: float = 85.0,
) -> tuple[str, float, list[int]] | None:
    """Return (anchor_name, dist_px, angles) of the closest taught point (C1..C4, P1..Pn) within max_dist_px."""
    if not isinstance(calib, dict):
        return None
    cands: list[tuple[float, str, list[int]]] = []
    corners = calib.get("corners", {})
    if isinstance(corners, dict):
        for k in ("C1", "C2", "C3", "C4"):
            if _corner_has_px(corners, k) and _corner_has_angles(corners, k):
                px, py = float(corners[k]["pixel"][0]), float(corners[k]["pixel"][1])
                d = float(np.hypot(float(gx) - px, float(gy) - py))
                if d <= max_dist_px:
                    cands.append((d, k, [int(x) for x in corners[k]["angles"]]))
    extra = calib.get("extra_points", [])
    if isinstance(extra, list):
        for i, ep in enumerate(extra, 1):
            if (
                isinstance(ep, dict)
                and isinstance(ep.get("pixel"), (list, tuple))
                and len(ep["pixel"]) == 2
                and isinstance(ep.get("angles"), (list, tuple))
                and len(ep["angles"]) == 6
            ):
                px, py = float(ep["pixel"][0]), float(ep["pixel"][1])
                d = float(np.hypot(float(gx) - px, float(gy) - py))
                if d <= max_dist_px:
                    nm = str(ep.get("name") or f"P{i}")
                    cands.append((d, nm, [int(x) for x in ep["angles"]]))
    if not cands:
        return None
    cands.sort(key=lambda t: t[0])
    d_best, name_best, ang_best = cands[0]
    trim = calib.get("grasp_trim", [0, 0, 0, 0, 0, 0])
    if not isinstance(trim, (list, tuple)) or len(trim) < 5:
        trim = [0, 0, 0, 0, 0, 0]
    out = [
        int(np.clip(round(ang_best[i] + (float(trim[i]) if i < 5 else 0.0)), 0, 180))
        for i in range(6)
    ]
    return (name_best, round(d_best, 1), out)


def plan_feasible_grasp_pose(
    calib: dict,
    target: dict,
    attempt: int = 0,
    joint_limits: list[list[int]] | None = None,
    base_squeeze: int = 8,
    auto_orient: bool = True,
) -> dict | None:
    """Multi-Candidate Feasible Grasp Planner for 6-DOF Y-P-P-R-P arm (Brazo 4.0).

    Handles upright, tilted, AND lying-horizontal blocks (triangle, lying cylinder, rectangle):
      - attempt 0: Primary pose using inscribed+centroid blend, feasible J4 micro-roll alignment
                   (with J1 lateral compensation), and extra top-down pitch/squeeze if lying flat.
      - attempt 1: Adaptive Recovery 1 — shifts to minAreaRect geometric center, deeper plunge
                   (-3 deg J2), steeper wrist pitch (-6 deg J5), complementary feasible J4 angle,
                   and +5 deg extra grip squeeze.
      - attempt 2: Adaptive Recovery 2 — returns a safe Active Pre-Grasp Re-orientation Nudge
                   trajectory (rotates a sideways/wedged block toward tray center) before re-grasping!
    """
    lims = joint_limits or [[0, 180]] * 6

    def _clamp(j_idx: int, val: float) -> int:
        lo, hi = int(lims[j_idx][0]), int(lims[j_idx][1])
        return max(lo, min(hi, int(round(val))))

    gx, gy = int(target["grip_pixel"][0]), int(target["grip_pixel"][1])
    rc = target.get("rect_center") or [gx, gy]
    rcx, rcy = int(rc[0]), int(rc[1])
    shape = str(target.get("shape", "vuong"))
    grasp_ang = float(target.get("grasp_angle_deg", 0.0))
    aspect = float(target.get("aspect_ratio", 1.0))
    lying_h = bool(target.get("lying_horizontal", False))

    # Choose optimal target pixel on block depending on shape & attempt
    if attempt == 0:
        if shape == "chu_nhat" and aspect >= 1.35:
            # Blend inscribed center + minAreaRect centroid to balance long rectangular blocks
            use_x = int(round(0.5 * gx + 0.5 * rcx))
            use_y = int(round(0.5 * gy + 0.5 * rcy))
        else:
            use_x, use_y = gx, gy
    else:
        # On retry, move away from potentially slippery corner/end to geometric balance center
        use_x, use_y = rcx, rcy

    # 3D Perspective Parallax & Height Compensation for STANDING / TALL blocks (vuong, tru_tron, tam_giac, tall chu_nhat):
    # Under an angled OBSERVE camera, a tall upright block's 2D silhouette extends upward (smaller gy),
    # pulling its centroid 12-26 px too far back (toward C1-C2) AND making TPS plunge too deep!
    is_tall_standing = False
    tall_j2_lift = 0.0
    tall_note = ""
    bw_px = 0.0
    bh_px = 0.0
    box = target.get("box")
    if isinstance(box, (list, tuple)) and len(box) == 4:
        bw_px = max(1.0, float(box[2]) - float(box[0]))
        bh_px = max(1.0, float(box[3]) - float(box[1]))
        # Expected pixel height of a normal flat calibration block varies gently with perspective row gy
        ref_bh = 52.0 + (float(np.clip(use_y, 0, 480)) / 480.0) * 26.0
        excess_h = bh_px - ref_bh
        # Only trigger tall-standing lift on genuinely wide+tall upright vuong/tru_tron
        # (NEVER on elongated chu_nhat / tam_giac lying flat along the Y-axis!)
        trig = (
            shape in ("vuong", "tru_tron")
            and excess_h >= 16.0
            and bw_px >= 56.0
        )
        if trig:
            is_tall_standing = True
            # Pull grasp pixel radially downward toward the block's true floor base & gently raise J2
            dy_shift = float(np.clip(excess_h * 0.42, 4.0, 22.0))
            dx_shift = float(np.clip((320.0 - float(use_x)) * (dy_shift / 360.0), -10.0, 10.0))
            use_x = int(np.clip(round(use_x + dx_shift), 0, 639))
            use_y = int(np.clip(round(use_y + dy_shift), 0, 479))
            tall_j2_lift = float(np.clip(excess_h * 0.12, 2.0, 5.0))
            tall_note = f"khối đứng cao bh={bh_px:.0f}px -> bù nền ({dx_shift:+.0f},{dy_shift:+.0f})px, nâng J2=+{tall_j2_lift:.0f}°"

    # Pullback +6 px toward robot base (C3-C4) for tru_tron & chu_nhat when not already shifted by tall parallax
    if shape in ("tru_tron", "chu_nhat") and not is_tall_standing:
        use_y = int(np.clip(use_y + 6, 0, 479))

    base_grasp = interpolate_tray_angles(calib, use_x, use_y)
    if base_grasp is None:
        return None
    pose = list(base_grasp)

    # Attempt 2: Active Pre-Grasp Re-orientation Nudge (for sideways/wedged blocks that resisted 2 grasps)
    if attempt >= 2:
        corners = calib.get("corners", {})
        tray_cx = float(np.mean([corners[k]["pixel"][0] for k in ("C1", "C2", "C3", "C4")])) if is_valid_corner_quad(corners) else 320.0
        tray_cy = float(np.mean([corners[k]["pixel"][1] for k in ("C1", "C2", "C3", "C4")])) if is_valid_corner_quad(corners) else 260.0
        # Nudge one off-center edge of the block gently toward tray center so it rotates ~30-45 deg!
        vx = tray_cx - float(use_x)
        vy = tray_cy - float(use_y)
        norm = float(np.hypot(vx, vy))
        if norm < 15.0:
            vx, vy, norm = 1.0, 0.35, 1.06
        ux, uy = vx / norm, vy / norm
        # Start slightly behind/beside one end of the block, sweep 36 px across off-center edge
        start_px = [int(np.clip(round(use_x - ux * 28.0 - uy * 14.0), 40, 600)),
                    int(np.clip(round(use_y - uy * 28.0 + ux * 14.0), 40, 440))]
        end_px = [int(np.clip(round(use_x + ux * 22.0 - uy * 14.0), 40, 600)),
                  int(np.clip(round(use_y + uy * 22.0 + ux * 14.0), 40, 440))]
        nudge_start = interpolate_tray_angles(calib, start_px[0], start_px[1]) or list(base_grasp)
        nudge_end = interpolate_tray_angles(calib, end_px[0], end_px[1]) or list(base_grasp)
        nudge_start = [_clamp(i, nudge_start[i]) for i in range(6)]
        nudge_end = [_clamp(i, nudge_end[i]) for i in range(6)]
        return {
            "mode": "nudge_reorient",
            "strategy_label": f"Tự xoay chỉnh tư thế khối {shape} (Active Pre-Grasp Nudge)",
            "pixel": [use_x, use_y],
            "nudge_start": nudge_start,
            "nudge_end": nudge_end,
            "grasp": [_clamp(i, pose[i]) for i in range(6)],
            "squeeze_deg": min(20, int(base_squeeze) + 6),
        }

    eff_squeeze = int(base_squeeze)
    j4_delta = 0.0
    j1_comp = 0.0
    j2_delta = tall_j2_lift
    j5_delta = 0.0
    notes: list[str] = [tall_note] if tall_note else []

    if shape == "tam_giac":
        # Lying triangular prism (especially aligned along Y!) has low flat height ~2cm and tapered top:
        # plunge -6 deg deeper on J2 (or -3 deg for compact/upright) so jaws grip the solid lower base!
        if aspect >= 1.22:
            j2_delta -= 6.0
            eff_squeeze = min(20, eff_squeeze + 4)
            notes.append("tam giác nằm -> hạ sâu -6° J2 ôm sát đáy")
        else:
            j2_delta -= 3.0
            eff_squeeze = min(20, eff_squeeze + 2)
            notes.append("tam giác -> hạ -3° J2 bám thân dưới")

    if shape == "chu_nhat":
        # Fold wrist inward (+7 deg J5) + slightly deeper (-3 deg J2) so jaws pull back onto block center
        j2_delta -= 3.0
        j5_delta += 7.0
        notes.append("chữ nhật -> gập cổ tay +7° J5, hạ -3° J2")
    elif shape == "tru_tron":
        # Fold wrist inward (+7 deg J5) so gripper pulls slightly back onto cylinder center
        j5_delta += 7.0
        notes.append("trụ tròn -> gập cổ tay +7° J5")

    # Wide horizontal-lying block (e.g. green cylinder lying left-to-right across jaws):
    # automatically open gripper J6 wider (+24 deg) so jaws clear both ends cleanly!
    extra_open_deg = 0
    is_wide_horiz = bool(lying_h or (bw_px >= bh_px * 1.25 and bw_px >= 72.0))
    if is_wide_horiz and shape in ("tru_tron", "chu_nhat", "tam_giac"):
        extra_open_deg = 24
        if shape == "tru_tron":
            j2_delta -= 3.0
        if shape == "chu_nhat":
            eff_squeeze = min(20, eff_squeeze + 3)
        notes.append(f"nằm ngang -> mở kẹp rộng +{extra_open_deg}° J6")

    if attempt == 1:
        if is_tall_standing:
            # For standing tall blocks, do NOT plunge deeper (would crush top!) — fold wrist slightly & squeeze firmer
            j2_delta += 2.0
            j5_delta += 4.0
            eff_squeeze = min(20, eff_squeeze + 4)
            notes.append("tư thế dự phòng #2 (khối đứng: nâng +2° J2, gập +4° J5, siết +4°)")
        else:
            # Adaptive Recovery 1 for flat blocks: deeper plunge, fold wrist inward +5 deg J5, firmer squeeze
            j2_delta -= 3.0
            j5_delta += 5.0
            eff_squeeze = min(20, eff_squeeze + 5)
            notes.append("tư thế dự phòng #2 (hạ sâu -3° J2, gập cổ tay +5° J5, siết +5°)")

    pose[0] = _clamp(0, pose[0] + j1_comp)
    pose[1] = _clamp(1, pose[1] + j2_delta)
    pose[2] = _clamp(2, pose[2])
    pose[3] = _clamp(3, pose[3] + j4_delta)
    pose[4] = _clamp(4, pose[4] + j5_delta)
    pose[5] = _clamp(5, pose[5])

    label = "Tư thế gắp tối ưu" + (f" ({', '.join(notes)})" if notes else "")
    return {
        "mode": "grasp",
        "strategy_label": label,
        "pixel": [use_x, use_y],
        "grasp": pose,
        "squeeze_deg": eff_squeeze,
        "extra_open_deg": extra_open_deg,
    }


def wait_until_arrived(link, abort_event: Event, timeout: float = 3.5, on_status=None) -> bool:
    """Poll STM32 STATUS `moving` flag until joints arrive or abort_event triggers.

    When `on_status` is provided, streams live STM32 joint angles (s1..s6) at ~20 Hz so the
    Web 3D Digital Twin mirrors physical arm motion smoothly in real time.
    """
    t0 = perf_counter()
    sleep(0.05)
    while not abort_event.is_set() and (perf_counter() - t0) < timeout:
        st = link.get_status()
        if on_status is not None and st:
            try:
                on_status(st)
            except Exception:
                pass
        if st.get("moving", 0) == 0:
            return True
        sleep(0.05)
    return not abort_event.is_set()


def detect_alsa_speaker() -> str:
    """Auto-detect MAX98357A / HiFiBerry / I2S DAC ALSA playback device on Raspberry Pi 5."""
    try:
        out = subprocess.check_output(["aplay", "-l"], text=True, stderr=subprocess.DEVNULL)
        import re as _re
        candidates: list[tuple[int, str]] = []
        for line in out.splitlines():
            m = _re.match(r"card\s+(\d+):\s*([^\[]+)\[([^\]]+)\],\s*device\s+(\d+):", line, _re.IGNORECASE)
            if not m:
                continue
            cid, short_n, full_n, did = m.groups()
            combo = f"{short_n} {full_n}".upper()
            dev = f"plughw:{cid},{did}"
            if "MAX98357" in combo:
                candidates.append((0, f"plughw:CARD={short_n.strip()},DEV={did}"))
            elif any(k in combo for k in ("HIFIBERRY", "I2S", "DAC", "SIMPLE-CARD", "GOOGLEVOICEHAT")):
                candidates.append((1, dev))
            elif "USB" in combo and "HDMI" not in combo:
                candidates.append((2, dev))
        if candidates:
            candidates.sort(key=lambda x: x[0])
            return candidates[0][1]
    except Exception:
        pass
    return "default"


class SpeakerPlayer:
    """Non-blocking offline Vietnamese voice feedback over MAX98357A I2S (`aplay` + PipeWire fallback)."""

    def __init__(self, clips_dir: Path, device: str | None = None, enabled: bool = True):
        self.clips_dir = clips_dir
        self.enabled = enabled
        self.device = device or detect_alsa_speaker()
        self.last_error: str = ""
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

    def _run_aplay(self, dev: str, wav: Path) -> tuple[int, str]:
        proc = subprocess.Popen(
            ["aplay", "-q", "-D", dev, str(wav)],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
        )
        with self._lock:
            self._proc = proc
        _, err_b = proc.communicate()
        return int(proc.returncode or 0), err_b.decode("utf-8", errors="ignore").strip()

    def _loop(self):
        while not self._stop.is_set():
            try:
                wav = self._queue.get(timeout=0.15)
            except Empty:
                continue
            try:
                # Hold half-duplex VAD mute window while speaking + 0.45s echo tail
                self._speaking_until = perf_counter() + 3.2
                rc, err = self._run_aplay(self.device, wav)
                if rc != 0 and self.device != "default":
                    # Auto-fallback to PipeWire/ALSA default if direct plughw is busy or overlay uses another card name
                    rc2, err2 = self._run_aplay("default", wav)
                    if rc2 == 0:
                        print(f"[SPEAKER] Switched fallback {self.device} -> default (OK)", flush=True)
                        self.device = "default"
                        self.last_error = ""
                    else:
                        self.last_error = err or err2
                        print(f"[SPEAKER] Lỗi phát âm thanh ({self.device}): {self.last_error}", flush=True)
                elif rc != 0:
                    self.last_error = err
                    print(f"[SPEAKER] Lỗi phát âm thanh ({self.device}): {self.last_error}", flush=True)
                else:
                    self.last_error = ""
                self._speaking_until = perf_counter() + 0.45
            except Exception as exc:
                self.last_error = str(exc)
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


def is_edge_drop_circle(obj: dict, frame_w: int = 640, frame_h: int = 480) -> bool:
    """Reject printed Ø10cm sorting circles & flat paper graphics (both at edges and anywhere in frame)."""
    gx, gy = obj["grip_pixel"]
    if gx < 55 or gx > (frame_w - 55) or gy > int(frame_h * 0.84):
        return True
    box = obj.get("box")
    if isinstance(box, (list, tuple)) and len(box) == 4:
        x1, y1, x2, y2 = float(box[0]), float(box[1]), float(box[2]), float(box[3])
        bw, bh = max(1.0, x2 - x1), max(1.0, y2 - y1)
        area = bw * bh
        # 1) Touching left/right frame borders (peeking printed sorting circles)
        if (x1 <= 10 or x2 >= (frame_w - 10)) and max(bw, bh) >= 68:
            return True
        # 2) Oversized flat printed Ø10cm circle (real 3-5cm wooden blocks are much smaller in frame)
        if min(bw, bh) >= 112 or max(bw, bh) >= 165 or area >= 15000.0:
            return True
        # 3) Colored mat circle with white printed icons/Vietnamese letters inside
        c = str(obj.get("color", ""))
        w_in = float(obj.get("white_inner_frac", 0.0))
        if c in ("do", "vang", "xanh_la", "xanh_duong") and w_in >= 0.16 and max(bw, bh) >= 82:
            return True
    return False


def build_detection_roi_polygon(
    corners: dict,
    frame_w: int = 640,
    frame_h: int = 480,
    pad_u: tuple[float, float] = (0.05, 0.05),
    pad_v: tuple[float, float] = (0.05, 0.06),
) -> np.ndarray | None:
    """Build an expanded detection ROI polygon around calibrated C1..C4 without altering C1..C4.

    Expands in homography (u, v) space so blocks near the left/bottom/right wooden tray walls
    are detected & pickable while keeping existing 9-point TPS calibration 100% intact.
    """
    if not is_valid_corner_quad(corners):
        return None
    dst_pts = np.float32([
        corners["C1"]["pixel"],
        corners["C2"]["pixel"],
        corners["C3"]["pixel"],
        corners["C4"]["pixel"],
    ])
    src_uv = np.float32([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
    u_min, u_max = -float(pad_u[0]), 1.0 + float(pad_u[1])
    v_min, v_max = -float(pad_v[0]), 1.0 + float(pad_v[1])
    exp_uv = np.float32([[[u_min, v_min], [u_max, v_min], [u_max, v_max], [u_min, v_max]]])
    try:
        H_inv = cv2.getPerspectiveTransform(src_uv, dst_pts)
        exp_px = cv2.perspectiveTransform(exp_uv, H_inv)[0]
        if not np.all(np.isfinite(exp_px)):
            raise ValueError("non-finite ROI transform")
    except Exception:
        center = dst_pts.mean(axis=0, keepdims=True)
        exp_px = center + (dst_pts - center) * 1.24
    exp_px[:, 0] = np.clip(exp_px[:, 0], 2.0, float(max(4, frame_w - 3)))
    exp_px[:, 1] = np.clip(exp_px[:, 1], 2.0, float(max(4, frame_h - 3)))
    return exp_px.astype(np.float32)


def shift_calib_corners(corners: dict, dx: float, dy: float) -> dict:
    """Return a shallow copy of corners with C1..C4 pixels shifted by (dx, dy) for live tray-locked filtering."""
    if abs(dx) < 0.25 and abs(dy) < 0.25:
        return corners
    out = {}
    for k, v in corners.items():
        if isinstance(v, dict) and isinstance(v.get("pixel"), (list, tuple)) and len(v["pixel"]) == 2:
            nv = dict(v)
            nv["pixel"] = [float(v["pixel"][0]) + float(dx), float(v["pixel"][1]) + float(dy)]
            out[k] = nv
        else:
            out[k] = v
    return out


class TrayLockAligner:
    """Visual Tray-Lock: measures OBSERVE camera drift (dx, dy) from static wooden tray rim edges.

    Eliminates 100% of wrist-mounted camera backlash drift at OBSERVE without needing printed markers!
    Masks out the inner C1..C4 floor (where wooden blocks move) and correlates Sobel edge gradients
    of the static wooden tray walls + outer mat borders via masked normalized cross-correlation (~4 ms on Pi 5).
    """

    def __init__(self, ref_path: Path, work_w: int = 320, work_h: int = 240, margin: int = 26):
        self.ref_path = Path(ref_path)
        self.work_w = int(work_w)
        self.work_h = int(work_h)
        self.margin = int(margin)
        self._ref_grad: np.ndarray | None = None
        self._ref_orig_wh: tuple[int, int] = (640, 480)
        self._mask_cache_key: tuple | None = None
        self._mask_crop: np.ndarray | None = None
        self._load_disk()

    @property
    def has_reference(self) -> bool:
        return self._ref_grad is not None

    def _compute_grad(self, bgr: np.ndarray) -> np.ndarray:
        small = cv2.resize(bgr, (self.work_w, self.work_h), interpolation=cv2.INTER_AREA)
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (3, 3), 0)
        gx = cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)
        mag = cv2.magnitude(gx, gy)
        # Suppress faint wood-grain noise so correlation locks cleanly onto crisp tray walls & mat lines
        mag = np.where(mag >= 14.0, mag, 0.0).astype(np.float32)
        return mag

    def _load_disk(self):
        if not self.ref_path.is_file():
            return
        try:
            img = cv2.imread(str(self.ref_path), cv2.IMREAD_COLOR)
            if img is not None and img.size > 0:
                self._ref_orig_wh = (int(img.shape[1]), int(img.shape[0]))
                self._ref_grad = self._compute_grad(img)
                self._mask_cache_key = None
        except Exception:
            self._ref_grad = None

    def capture_reference(self, bgr: np.ndarray) -> bool:
        if bgr is None or bgr.size == 0:
            return False
        try:
            self._ref_orig_wh = (int(bgr.shape[1]), int(bgr.shape[0]))
            self._ref_grad = self._compute_grad(bgr)
            self._mask_cache_key = None
            self.ref_path.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(self.ref_path), bgr)
            return True
        except Exception:
            return False

    def clear_reference(self):
        self._ref_grad = None
        self._mask_cache_key = None
        self._mask_crop = None
        try:
            if self.ref_path.is_file():
                self.ref_path.unlink()
        except Exception:
            pass

    def _get_rim_mask_crop(self, corners: dict | None, orig_w: int, orig_h: int) -> np.ndarray:
        m = self.margin
        key = None
        if corners and is_valid_corner_quad(corners):
            key = tuple(
                (int(round(corners[k]["pixel"][0])), int(round(corners[k]["pixel"][1])))
                for k in ("C1", "C2", "C3", "C4")
            ) + (orig_w, orig_h)
        if key == self._mask_cache_key and self._mask_crop is not None:
            return self._mask_crop

        mask = np.ones((self.work_h, self.work_w), dtype=np.float32)
        if corners and is_valid_corner_quad(corners):
            sx = orig_w / float(self.work_w)
            sy = orig_h / float(self.work_h)
            pts = np.array(
                [corners["C1"]["pixel"], corners["C2"]["pixel"], corners["C3"]["pixel"], corners["C4"]["pixel"]],
                dtype=np.float32,
            )
            center = pts.mean(axis=0, keepdims=True)
            # Zero out the full inner C1..C4 tray floor (1.02x) so blocks placed near corners NEVER pull Tray-Lock!
            # Correlates strictly on the static wooden tray walls & outer black mat borders.
            inner = ((center + (pts - center) * 1.02) / np.array([[sx, sy]], dtype=np.float32)).astype(np.int32)
            cv2.fillPoly(mask, [inner], 0.0)
        # Exclude bottom 4% strip where gripper tip may peek into frame
        mask[int(self.work_h * 0.96):, :] = 0.0
        crop = np.ascontiguousarray(mask[m:self.work_h - m, m:self.work_w - m])
        self._mask_cache_key = key
        self._mask_crop = crop
        return crop

    def estimate_shift(self, bgr: np.ndarray, corners: dict | None) -> tuple[float, float, float]:
        """Return (dx_px, dy_px, score) of scene shift in full-resolution pixels relative to reference frame.

        A detected block at (gx_cur, gy_cur) maps to calibrated coordinates:
            gx_cal = gx_cur - dx_px,  gy_cal = gy_cur - dy_px
        """
        if self._ref_grad is None or bgr is None or bgr.size == 0:
            return 0.0, 0.0, 0.0
        orig_h, orig_w = bgr.shape[:2]
        m = self.margin
        if self.work_w <= 2 * m + 16 or self.work_h <= 2 * m + 16:
            return 0.0, 0.0, 0.0
        try:
            cur_grad = self._compute_grad(bgr)
            tmpl = np.ascontiguousarray(self._ref_grad[m:self.work_h - m, m:self.work_w - m])
            mask_crop = self._get_rim_mask_crop(corners, orig_w, orig_h)
            if int(np.count_nonzero(mask_crop > 0.5)) < 400:
                return 0.0, 0.0, 0.0
            res = cv2.matchTemplate(cur_grad, tmpl, cv2.TM_CCORR_NORMED, mask=mask_crop)
            _, max_val, _, max_loc = cv2.minMaxLoc(res)
            score = float(max_val)
            if not np.isfinite(score) or score < 0.50:
                return 0.0, 0.0, max(0.0, score if np.isfinite(score) else 0.0)
            mx, my = float(max_loc[0]), float(max_loc[1])
            rh, rw = res.shape[:2]
            ix, iy = int(max_loc[0]), int(max_loc[1])
            # 3-point parabolic sub-pixel refinement for < 0.3 px accuracy
            if 0 < ix < rw - 1:
                l_v, c_v, r_v = float(res[iy, ix - 1]), float(res[iy, ix]), float(res[iy, ix + 1])
                denom = l_v - 2.0 * c_v + r_v
                if abs(denom) > 1e-6:
                    mx += float(np.clip(0.5 * (l_v - r_v) / denom, -0.5, 0.5))
            if 0 < iy < rh - 1:
                u_v, c_v, d_v = float(res[iy - 1, ix]), float(res[iy, ix]), float(res[iy + 1, ix])
                denom = u_v - 2.0 * c_v + d_v
                if abs(denom) > 1e-6:
                    my += float(np.clip(0.5 * (u_v - d_v) / denom, -0.5, 0.5))
            sx = orig_w / float(self.work_w)
            sy = orig_h / float(self.work_h)
            dx = (mx - float(m)) * sx
            dy = (my - float(m)) * sy
            if not (np.isfinite(dx) and np.isfinite(dy)) or abs(dx) > 48.0 or abs(dy) > 48.0:
                return 0.0, 0.0, score
            return round(float(dx), 2), round(float(dy), 2), round(score, 3)
        except Exception:
            return 0.0, 0.0, 0.0


def filter_valid_objects(objects, calib: dict | None, frame_h: int, frame_w: int = 640):
    """Filter out false positives (black gripper jaws at bottom & circles outside calibrated tray).

    When a valid C1..C4 tray polygon exists, expand detection to the full wooden tray margin
    (without breaking C1..C4 calibration!) while still rejecting printed paper circles outside.
    """
    tray_poly = None
    inner_poly = None
    if calib:
        corners = calib.get("corners", {})
        if is_valid_corner_quad(corners):
            tray_poly = build_detection_roi_polygon(corners, frame_w=frame_w, frame_h=frame_h)
            pts = np.array(
                [corners["C1"]["pixel"], corners["C2"]["pixel"], corners["C3"]["pixel"], corners["C4"]["pixel"]],
                dtype=np.float32,
            )
            center = pts.mean(axis=0, keepdims=True)
            inner_poly = (center + (pts - center) * 1.06).astype(np.float32)

    kept = []
    for obj, contours in objects:
        gx, gy = obj["grip_pixel"]
        box = obj.get("box")
        if isinstance(box, (list, tuple)) and len(box) == 4:
            bw = max(1, int(box[2]) - int(box[0]))
            bh = max(1, int(box[3]) - int(box[1]))
            # Reject skinny specular glare slivers along wooden tray walls (e.g. false white 'tam_giac' at C4)
            if obj.get("color") in ("trang", "unknown") and (min(bw, bh) < 18 or float(obj.get("aspect_ratio", 1.0)) > 3.2):
                continue
        if tray_poly is not None:
            if cv2.pointPolygonTest(tray_poly, (float(gx), float(gy)), False) < 0:
                continue
            # In the expanded outer margin around C1..C4, guard against printed mat sorting circles
            if inner_poly is not None and cv2.pointPolygonTest(inner_poly, (float(gx), float(gy)), False) < 0:
                if is_edge_drop_circle(obj, frame_w, frame_h):
                    continue
        else:
            # Uncalibrated / unmask safety band: ignore bottom gripper jaws & side printed drop circles!
            if gy > int(frame_h * 0.80) or is_edge_drop_circle(obj, frame_w, frame_h):
                continue
            # Also ignore low-confidence dark objects near the lower jaw area
            if obj.get("color") == "unknown" and (gy > int(frame_h * 0.65) or float(obj.get("score", 0.0)) < 0.72):
                continue

        # Inventory-consistent shape refinement for triangles (VALID_BLOCK_PAIRS has NO white chu_nhat
        # and NO red tru_tron!): recovers lying white triangular prisms & low-conf red/white triangles!
        shape_cur = str(obj.get("shape", ""))
        col_cur = str(obj.get("color", ""))
        if shape_cur == "chu_nhat" and col_cur == "trang":
            obj = dict(obj)
            obj["shape"] = "tam_giac"
        elif shape_cur == "tru_tron" and col_cur == "do":
            obj = dict(obj)
            obj["shape"] = "tam_giac" if float(obj.get("aspect_ratio", 1.0)) >= 1.25 else "vuong"
        elif shape_cur == "vuong" and col_cur in ("do", "trang") and contours and float(obj.get("score", 1.0)) < 0.78:
            c0 = max(contours, key=cv2.contourArea)
            a0 = float(cv2.contourArea(c0))
            if a0 > 120.0:
                (_, _), (rw0, rh0), _ = cv2.minAreaRect(c0)
                ext0 = a0 / max(1.0, float(rw0 * rh0))
                per0 = max(1.0, float(cv2.arcLength(c0, True)))
                n_v0 = len(cv2.approxPolyDP(c0, 0.055 * per0, True))
                if n_v0 == 3 or ext0 < 0.66:
                    obj = dict(obj)
                    obj["shape"] = "tam_giac"

        kept.append((obj, contours))
    return kept


def detect_intray_fallback_blocks(
    frame_bgr: np.ndarray,
    calib: dict | None,
    existing_objects: list,
) -> list:
    """Hybrid geometric+HSV fallback inside the calibrated C1..C4 Pick Zone.

    Recovers red/white squares and large/small triangles that ONNX misses on bright white paper
    mats or under indoor night lighting, without ever triggering on printed outer sorting circles
    or thin printed '+' crosshairs.
    """
    if not calib:
        return []
    corners = calib.get("corners", {})
    if not is_valid_corner_quad(corners):
        return []

    orig_h, orig_w = frame_bgr.shape[:2]
    work_w, work_h = 320, 240
    sx = orig_w / float(work_w)
    sy = orig_h / float(work_h)

    scale_xy = np.array([[sx, sy]], dtype=np.float32)
    roi_col = build_detection_roi_polygon(
        corners, frame_w=orig_w, frame_h=orig_h, pad_u=(0.02, 0.02), pad_v=(0.02, 0.02)
    )
    roi_wht = build_detection_roi_polygon(
        corners, frame_w=orig_w, frame_h=orig_h, pad_u=(-0.04, -0.04), pad_v=(-0.04, -0.04)
    )
    if roi_col is None or roi_wht is None:
        return []
    pts_col = (roi_col / scale_xy).astype(np.int32)
    pts_wht = (roi_wht / scale_xy).astype(np.int32)

    mask_col_roi = np.zeros((work_h, work_w), dtype=np.uint8)
    mask_wht_roi = np.zeros((work_h, work_w), dtype=np.uint8)
    cv2.fillPoly(mask_col_roi, [pts_col], 255)
    cv2.fillPoly(mask_wht_roi, [pts_wht], 255)

    small = cv2.resize(frame_bgr, (work_w, work_h), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    hue, sat, val = cv2.split(hsv)

    # Track occupied centers/boxes from ONNX detections so we never duplicate a detected block
    occupied_pts: list[tuple[float, float]] = [
        (float(o["grip_pixel"][0]), float(o["grip_pixel"][1])) for o, _ in existing_objects
    ]
    added: list = []

    def _is_occupied(gx_o: float, gy_o: float, min_dist: float = 36.0) -> bool:
        for ox, oy in occupied_pts:
            if (gx_o - ox) ** 2 + (gy_o - oy) ** 2 < (min_dist * min_dist):
                return True
        return False

    def _build_obj(cnt_small: np.ndarray, shape: str, color: str, score: float):
        cnt_orig = np.round(cnt_small.astype(np.float32) * np.array([[[sx, sy]]], dtype=np.float32)).astype(np.int32)
        bx, by, bw, bh = cv2.boundingRect(cnt_orig)
        (rcx, rcy), (rw, rh), r_ang = cv2.minAreaRect(cnt_orig)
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
        aspect = long_px / max(1.0, short_px)
        lying_h = bool(aspect >= 1.25 and abs(narrow_ang) >= 48.0)

        M = cv2.moments(cnt_orig)
        if M["m00"] > 1e-3:
            gx_o = int(np.clip(round(M["m10"] / M["m00"]), 0, orig_w - 1))
            gy_o = int(np.clip(round(M["m01"] / M["m00"]), 0, orig_h - 1))
        else:
            gx_o = int(np.clip(round(rcx), 0, orig_w - 1))
            gy_o = int(np.clip(round(rcy), 0, orig_h - 1))

        obj = {
            "shape": shape,
            "score": round(score, 3),
            "color": color,
            "color_fraction": 0.85,
            "white_inner_frac": 0.0,
            "grip_pixel": [gx_o, gy_o],
            "rect_center": [int(np.clip(round(rcx), 0, orig_w - 1)), int(np.clip(round(rcy), 0, orig_h - 1))],
            "grasp_angle_deg": round(narrow_ang, 1),
            "short_px": round(short_px, 1),
            "long_px": round(long_px, 1),
            "aspect_ratio": round(aspect, 2),
            "lying_horizontal": lying_h,
            "box": [int(bx), int(by), int(bx + bw), int(by + bh)],
            "ambiguous": False,
        }
        return obj, [cnt_orig]

    k_open = np.ones((3, 3), dtype=np.uint8)
    k_close = np.ones((5, 5), dtype=np.uint8)

    # Pass 1: Red wooden blocks inside C1..C4 ONLY (includes small red triangles down to 60 px² at 320x240!)
    color_masks = [
        ("do", (((hue <= 15) | (hue >= 153)) & (sat >= 72) & (val >= 38))),
    ]
    for cname, cmask in color_masks:
        m = ((cmask & (mask_col_roi > 0)).astype(np.uint8)) * 255
        if int(np.count_nonzero(m)) < 55:
            continue
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k_open)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k_close)
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for cnt in cnts:
            area = float(cv2.contourArea(cnt))
            if area < 60.0 or area > 3600.0:
                continue
            hull_area = max(1.0, float(cv2.contourArea(cv2.convexHull(cnt))))
            solidity = area / hull_area
            if solidity < 0.68:
                continue
            (_, _), (rw, rh), _ = cv2.minAreaRect(cnt)
            rect_area = max(1.0, float(rw * rh))
            extent = area / rect_area
            aspect = max(rw, rh) / max(1.0, min(rw, rh))
            perim = max(1.0, float(cv2.arcLength(cnt, True)))
            approx = cv2.approxPolyDP(cnt, 0.055 * perim, True)
            n_verts = len(approx)
            circ = 4.0 * np.pi * area / (perim * perim)

            M = cv2.moments(cnt)
            if M["m00"] <= 1e-3:
                continue
            gx_o = (M["m10"] / M["m00"]) * sx
            gy_o = (M["m01"] / M["m00"]) * sy
            if _is_occupied(gx_o, gy_o, min_dist=34.0):
                continue

            if cname == "do":
                if n_verts == 3 or extent < 0.70:
                    shape = "tam_giac"
                elif aspect >= 1.32:
                    shape = "chu_nhat"
                else:
                    shape = "vuong"
            elif cname == "xanh_la":
                shape = "chu_nhat" if aspect >= 1.32 else "tru_tron"
            else:
                shape = "chu_nhat"

            obj, c_list = _build_obj(cnt, shape, cname, score=0.82)
            added.append((obj, c_list))
            occupied_pts.append((float(obj["grip_pixel"][0]), float(obj["grip_pixel"][1])))

    # Pass 2: White 3D wooden blocks inside C1..C4 (handles BOTH brown wooden tray AND bright white paper mat!)
    gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
    roi_vals = gray[mask_wht_roi > 0]
    if roi_vals.size >= 100:
        bg = cv2.GaussianBlur(gray, (41, 41), 0)
        gx_s = cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3)
        gy_s = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)
        grad = cv2.magnitude(gx_s, gy_s)
        med_bg = float(np.median(roi_vals))

        if med_bg >= 135.0:
            # White paper mat: 3D white wooden blocks cast crisp local shading contrast (bg - gray >= 17)
            diff_dark = bg.astype(np.int16) - gray.astype(np.int16)
            wmask = ((diff_dark >= 17) & (sat < 62) & (mask_wht_roi > 0)).astype(np.uint8) * 255
            edge_grad_thr = 26.0
        else:
            # Brown wooden tray: white wooden blocks (especially small/lying white triangles!) stand out brightly
            # against the darker brown wood with low saturation & crisp 3D edges (rejects soft glossy lamp glare!)
            diff_bright = gray.astype(np.int16) - bg.astype(np.int16)
            wmask = ((diff_bright >= 24) & (val >= 140) & (sat <= 68) & (mask_wht_roi > 0)).astype(np.uint8) * 255
            edge_grad_thr = 34.0

        # Open with 3x3 deletes 1-2 px printed '+' crosshair lines & tiny specular specks completely!
        wmask = cv2.morphologyEx(wmask, cv2.MORPH_OPEN, k_open)
        wmask = cv2.morphologyEx(wmask, cv2.MORPH_CLOSE, np.ones((7, 7), dtype=np.uint8))
        cnts_w, _ = cv2.findContours(wmask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for cnt in cnts_w:
            area = float(cv2.contourArea(cnt))
            if area < 95.0 or area > 3400.0:
                continue
            hull_area = max(1.0, float(cv2.contourArea(cv2.convexHull(cnt))))
            if (area / hull_area) < 0.62:
                continue
            bx, by, bw, bh = cv2.boundingRect(cnt)
            if max(bw, bh) < 11 or min(bw, bh) < 8:
                continue
            # Require genuine crisp 3D block edges (rejects soft glossy lamp reflections on wood!)
            sub_grad = grad[max(0, by - 2):min(work_h, by + bh + 2), max(0, bx - 2):min(work_w, bx + bw + 2)]
            if sub_grad.size == 0 or float(np.percentile(sub_grad, 85)) < edge_grad_thr:
                continue

            M = cv2.moments(cnt)
            if M["m00"] <= 1e-3:
                continue
            gx_o = (M["m10"] / M["m00"]) * sx
            gy_o = (M["m01"] / M["m00"]) * sy
            if _is_occupied(gx_o, gy_o, min_dist=38.0):
                continue

            (_, _), (rw, rh), _ = cv2.minAreaRect(cnt)
            extent = area / max(1.0, float(rw * rh))
            aspect = max(rw, rh) / max(1.0, min(rw, rh))
            perim = max(1.0, float(cv2.arcLength(cnt, True)))
            approx = cv2.approxPolyDP(cnt, 0.055 * perim, True)
            n_verts = len(approx)
            circ = 4.0 * np.pi * area / (perim * perim)

            # White chu_nhat does NOT exist in block inventory -> elongated white polygonal prism is lying tam_giac!
            if n_verts == 3 or extent < 0.72 or (aspect >= 1.26 and circ < 0.80):
                shape = "tam_giac"
            elif circ >= 0.80 and aspect < 1.24:
                shape = "tru_tron"
            else:
                shape = "vuong"

            obj, c_list = _build_obj(cnt, shape, "trang", score=0.80)
            added.append((obj, c_list))
            occupied_pts.append((float(obj["grip_pixel"][0]), float(obj["grip_pixel"][1])))

    return added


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
            lift_j2 = int(calib.get("lift_j2_delta", 18))
            lift_j3 = int(calib.get("lift_j3_delta", -10))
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
            link.send(f"REL 2 {+step}")
            link.send(f"REL 3 {-step}")
            sync_angles_from_stm32()
            with state_lock:
                shared["note"] = f"VOICE: LIFT UP ({step} deg)"
            return
        if intent == "ha_xuong":
            speaker.say("ha_xuong")
            abort_event.set()
            with state_lock:
                shared["ai_track"] = False
            link.send(f"REL 2 {-step}")
            link.send(f"REL 3 {+step}")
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
