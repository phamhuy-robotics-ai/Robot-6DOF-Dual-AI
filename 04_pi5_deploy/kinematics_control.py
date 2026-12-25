"""Academic Kinematics & Closed-Loop Control Suite for 6-DOF Robot Arm (Fabri Creator Brazo 4.0).

Implements four core robotics & control-theory modules running in real time on Raspberry Pi 5:
1. Standard Denavit-Hartenberg (DH) Forward Kinematics (FK) + Numerical Position Jacobian &
   Yoshikawa Manipulability Index w(q) = sqrt(det(J_v * J_v^T)).
2. Closed-Form Geometric Inverse Kinematics (IK) with Levenberg-Marquardt Damped Least-Squares
   (DLS) Jacobian refinement, workspace validation, and singularity detection.
3. Discrete-Time PID Controller for Image-Based Visual Servoing (IBVS) with Deadband,
   Integral Anti-Windup Clamping, 1st-Order Low-Pass Derivative Filtering, and telemetry history.
4. Time-Synchronized Minimum-Jerk Quintic Polynomial Trajectory Planner:
   s(tau) = 10*tau^3 - 15*tau^4 + 6*tau^5, guaranteeing zero start/end velocity and acceleration.
"""

from __future__ import annotations

from collections import deque
from math import acos, atan2, cos, degrees, hypot, pi, radians, sin, sqrt
from threading import Event
from time import perf_counter, sleep
import numpy as np


# Physical link lengths of Fabri Creator Brazo 4.0 (in millimetres), matching Unity RobotConfig.cs:
#   L1 = 150 mm : Base mounting plane -> Shoulder pitch axis (J2)
#   L2 = 160 mm : Upper arm length (Shoulder J2 -> Elbow J3)
#   L3 = 110 mm : Forearm length (Elbow J3 -> Wrist pitch J5; forearm roll J4 sits coaxially along forearm/wrist)
#   L45 = 120 mm: Wrist pitch J5 -> Gripper Tool Center Point (TCP = L4 32mm + L5 88mm)
L1_MM = 150.0
L2_MM = 160.0
L3_MM = 110.0
L45_MM = 120.0

R_MIN_MM = 75.0
R_MAX_MM = L2_MM + L3_MM + L45_MM - 6.0  # ~384 mm max physical envelope
Z_MIN_MM = -45.0
Z_MAX_MM = L1_MM + L2_MM + L3_MM + L45_MM


# Calibration mapping between physical RC servo commands s_i in [0..180] deg and kinematic joint coordinates:
# Confirmed on user's real Rev P2.1 hardware:
#   - S1 (Base Yaw, CH0):    90 deg = straight forward (+Y_world); increasing S1 rotates counter-clockwise (+X left -> -X? Left tray C1 has S1~120 > Right C2 S1~75 => +S1 = +Yaw left!)
#   - S2 (Shoulder, CH1):    90 deg = vertical upright (+Z); increasing S2 lifts UP/back, decreasing S2 pitches forward/DOWN toward table!
#                            Specifically elevation from horizontal forward (+r) is alpha_2 = S2 (when S2=90 -> vertical 90 deg; S2=15 -> 15 deg low forward).
#   - S3 (Elbow, CH2):       Increasing S3 lowers forearm (+downward bend); at OBSERVE (S2=91, S3=39), forearm leans forward ~40 deg below upper-arm straight line.
#                            Relative elbow bend downward from upper arm: beta_3 = -(S3 + 15) deg (so S3=35 -> -50 deg bend; S3=75 -> -90 deg bend).
#   - S4 (Wrist Roll, CH5):  139 deg = gripper jaws level with table; roll_offset = 139 deg.
#   - S5 (Wrist Pitch, CH10):90 deg = aligned with forearm; decreasing S5 pitches gripper further downward.
DEFAULT_SERVO_NEUTRAL = {
    "s1_zero": 90.0,     # q1 = +(S1 - 90) deg: 0 = +X forward, + = +Y left
    "s2_offset": 10.0,   # q2 = S2 + 10 deg elevation above forward horizontal axis
    "s3_zero": -55.0,    # q3 = -(S3 + 55) deg relative downward elbow bend
    "s4_zero": 139.0,    # q4 = S4 - 139 deg wrist roll (139 = jaws level with table)
    "s5_zero": 120.0,    # q5 = S5 - 120 deg relative wrist pitch
}


def dh_matrix(theta_rad: float, d_mm: float, a_mm: float, alpha_rad: float) -> np.ndarray:
    """Standard Denavit-Hartenberg 4x4 homogeneous transformation matrix A_i(theta, d, a, alpha)."""
    ct, st = cos(theta_rad), sin(theta_rad)
    ca, sa = cos(alpha_rad), sin(alpha_rad)
    return np.array(
        [
            [ct, -st * ca, st * sa, a_mm * ct],
            [st, ct * ca, -ct * sa, a_mm * st],
            [0.0, sa, ca, d_mm],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


def servo_to_kinematic_deg(servo_angles: list[float] | tuple[float, ...], cfg: dict | None = None) -> tuple[float, float, float, float, float]:
    """Convert 6 servo angles [S1..S6] (0..180 deg) to 5 kinematic angles (q1..q5) in degrees.

    World Frame {0} convention (Right-Handed Robotics Standard):
      - Origin (0, 0, 0) at center of base on wooden board
      - +X : Forward (from robot base toward center of Pick Tray)
      - +Y : Left    (toward C1 / C4, matching +S1 rotation!)
      - +Z : Upward  (perpendicular to wooden table)
    """
    c = cfg or DEFAULT_SERVO_NEUTRAL
    s1, s2, s3, s4, s5 = (float(servo_angles[0]), float(servo_angles[1]), float(servo_angles[2]), float(servo_angles[3]), float(servo_angles[4]))
    q1 = s1 - float(c["s1_zero"])            # Yaw around +Z0 (0 = +X forward, + = +Y left)
    q2 = s2 + float(c["s2_offset"])          # Shoulder elevation from +X horizontal (90 = +Z vertical)
    q3 = -(s3 - float(c["s3_zero"]))         # Elbow relative pitch (negative = bends downward toward table)
    q4 = s4 - float(c["s4_zero"])            # Wrist roll around tool axis
    q5 = s5 - float(c["s5_zero"])            # Wrist pitch relative to forearm
    return q1, q2, q3, q4, q5


def kinematic_to_servo_deg(q1: float, q2: float, q3: float, q4: float, q5: float, grip: float = 170.0, cfg: dict | None = None) -> list[float]:
    """Inverse of `servo_to_kinematic_deg`, returning continuous [S1..S6] in servo degrees."""
    c = cfg or DEFAULT_SERVO_NEUTRAL
    s1 = q1 + float(c["s1_zero"])
    s2 = q2 - float(c["s2_offset"])
    s3 = -q3 + float(c["s3_zero"])
    s4 = q4 + float(c["s4_zero"])
    s5 = q5 + float(c["s5_zero"])
    return [s1, s2, s3, s4, s5, float(grip)]


def build_dh_table(servo_angles: list[float] | tuple[float, ...], cfg: dict | None = None) -> list[dict]:
    """Return the 5-link Standard Denavit-Hartenberg (DH) table for the current joint state.

    Chain architecture:
      Link 1 (Base Yaw J1):      theta1 = q1,  d1 = L1,  a1 = 0,   alpha1 = +90 deg
      Link 2 (Shoulder Pitch J2):theta2 = q2,  d2 = 0,   a2 = L2,  alpha2 = 0 deg
      Link 3 (Elbow Pitch J3):   theta3 = q3,  d3 = 0,   a3 = L3,  alpha3 = 0 deg
      Link 4 (Wrist Pitch J5*):  theta4 = q5,  d4 = 0,   a4 = 0,   alpha4 = +90 deg
      Link 5 (Tool Roll + TCP):  theta5 = q4,  d5 = L45, a5 = 0,   alpha5 = 0 deg
      (*When q4_roll = 0 at calibrated level jaw posture S4=139, wrist pitch acts purely in the radial vertical plane;
        for arbitrary 3D roll q4 != 0, full 3D rotation R_x(q4) * R_y(-q5) is applied in `forward_kinematics_dh`.)
    """
    q1, q2, q3, q4, q5 = servo_to_kinematic_deg(servo_angles, cfg)
    return [
        {"joint": "J1 (Base Yaw)", "theta_deg": round(q1, 2), "d_mm": L1_MM, "a_mm": 0.0, "alpha_deg": 90.0},
        {"joint": "J2 (Shoulder)", "theta_deg": round(q2, 2), "d_mm": 0.0, "a_mm": L2_MM, "alpha_deg": 0.0},
        {"joint": "J3 (Elbow)", "theta_deg": round(q3, 2), "d_mm": 0.0, "a_mm": L3_MM, "alpha_deg": 0.0},
        {"joint": "J4 (Wrist Roll)", "theta_deg": round(q4, 2), "d_mm": 0.0, "a_mm": 0.0, "alpha_deg": -90.0},
        {"joint": "J5 (Wrist+TCP)", "theta_deg": round(q5, 2), "d_mm": 0.0, "a_mm": L45_MM, "alpha_deg": 0.0},
    ]


def compute_dh_joint_points(servo_angles: list[float] | tuple[float, ...], cfg: dict | None = None) -> dict:
    """Compute exact 3D coordinates (mm) of every link joint and TCP orientation axes for 3D Digital Twin."""
    q1, q2, q3, q4, q5 = servo_to_kinematic_deg(servo_angles, cfg)
    A1 = dh_matrix(radians(q1), L1_MM, 0.0, pi / 2.0)
    A2 = dh_matrix(radians(q2), 0.0, L2_MM, 0.0)
    A3 = dh_matrix(radians(q3), 0.0, L3_MM, 0.0)

    cr, sr = cos(radians(q4)), sin(radians(q4))
    R_roll_x = np.array(
        [[1.0, 0.0, 0.0, 0.0], [0.0, cr, -sr, 0.0], [0.0, sr, cr, 0.0], [0.0, 0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    A5_tcp = dh_matrix(radians(q5), 0.0, L45_MM, 0.0)

    T1 = A1
    T2 = T1 @ A2
    T3 = T2 @ A3
    T5 = T3 @ R_roll_x @ A5_tcp

    def _r3(v: np.ndarray) -> list[float]:
        return [round(float(v[0]), 1), round(float(v[1]), 1), round(float(v[2]), 1)]

    def _u3(v: np.ndarray) -> list[float]:
        return [round(float(v[0]), 4), round(float(v[1]), 4), round(float(v[2]), 4)]

    return {
        "T_tcp": T5,
        "joint_points_mm": [
            [0.0, 0.0, 0.0],
            _r3(T1[:3, 3]),
            _r3(T2[:3, 3]),
            _r3(T3[:3, 3]),
            _r3(T5[:3, 3]),
        ],
        "tcp_axes": {
            "x": _u3(T5[:3, 0]),
            "y": _u3(T5[:3, 1]),
            "z": _u3(T5[:3, 2]),
        },
    }


def _fk_matrix_only(servo_angles: list[float] | tuple[float, ...], cfg: dict | None = None) -> np.ndarray:
    """Compute exact 4x4 homogeneous end-effector pose T_0^TCP via Standard DH chain multiplication."""
    q1, q2, q3, q4, q5 = servo_to_kinematic_deg(servo_angles, cfg)
    A1 = dh_matrix(radians(q1), L1_MM, 0.0, pi / 2.0)
    A2 = dh_matrix(radians(q2), 0.0, L2_MM, 0.0)
    A3 = dh_matrix(radians(q3), 0.0, L3_MM, 0.0)

    cr, sr = cos(radians(q4)), sin(radians(q4))
    R_roll_x = np.array(
        [[1.0, 0.0, 0.0, 0.0], [0.0, cr, -sr, 0.0], [0.0, sr, cr, 0.0], [0.0, 0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    A5_tcp = dh_matrix(radians(q5), 0.0, L45_MM, 0.0)
    return A1 @ A2 @ A3 @ R_roll_x @ A5_tcp


def compute_position_jacobian(servo_angles: list[float] | tuple[float, ...], cfg: dict | None = None, eps_deg: float = 0.25) -> np.ndarray:
    """Compute 3x5 linear position Jacobian J_v = dP / dq (mm / rad) via central finite differences."""
    base_s = list(float(x) for x in servo_angles[:6])
    J = np.zeros((3, 5), dtype=np.float64)
    eps_rad = radians(eps_deg)
    for j in range(5):
        s_plus = list(base_s)
        s_minus = list(base_s)
        # Account for sign of q_j vs s_j (q3 = -(s3 - s3_zero) has derivative -1)
        sign = -1.0 if j == 2 else 1.0
        s_plus[j] += sign * eps_deg
        s_minus[j] -= sign * eps_deg
        p_plus = _fk_matrix_only(s_plus, cfg)[:3, 3]
        p_minus = _fk_matrix_only(s_minus, cfg)[:3, 3]
        J[:, j] = (p_plus - p_minus) / (2.0 * eps_rad)
    return J


def forward_kinematics_dh(servo_angles: list[float] | tuple[float, ...], cfg: dict | None = None) -> dict:
    """Full academic Forward Kinematics report: TCP (X, Y, Z) mm, Orientation, DH table, 3D chain & Manipulability."""
    chain = compute_dh_joint_points(servo_angles, cfg)
    T = chain["T_tcp"]
    pos = T[:3, 3]
    x_mm, y_mm, z_mm = float(pos[0]), float(pos[1]), float(pos[2])
    r_mm = hypot(x_mm, y_mm)

    # Tool approach vector is local +X_tcp = T[:3, 0]
    ax, ay, az = float(T[0, 0]), float(T[1, 0]), float(T[2, 0])
    pitch_deg = degrees(atan2(az, hypot(ax, ay)))  # negative = pointing downward toward table
    yaw_deg = degrees(atan2(y_mm, x_mm)) if r_mm > 1e-3 else float(servo_angles[0]) - 90.0
    q1, q2, q3, q4, q5 = servo_to_kinematic_deg(servo_angles, cfg)

    # Yoshikawa translational manipulability w(q) = sqrt(det(J_v * J_v^T)) normalized to (m^3 * 1000)
    Jv_m = compute_position_jacobian(servo_angles, cfg) * 1e-3  # m / rad
    jjt = Jv_m @ Jv_m.T
    det_val = max(0.0, float(np.linalg.det(jjt)))
    manipulability = sqrt(det_val) * 1000.0  # scaled for crisp UI display (0 = singular, >1.5 = well-conditioned)

    return {
        "tcp_mm": [round(x_mm, 1), round(y_mm, 1), round(z_mm, 1)],
        "x_mm": round(x_mm, 1),
        "y_mm": round(y_mm, 1),
        "z_mm": round(z_mm, 1),
        "radius_mm": round(r_mm, 1),
        "pitch_deg": round(pitch_deg, 1),
        "roll_deg": round(q4, 1),
        "yaw_deg": round(yaw_deg, 1),
        "manipulability": round(manipulability, 3),
        "near_singularity": manipulability < 0.18,
        "joint_points_mm": chain["joint_points_mm"],
        "tcp_axes": chain["tcp_axes"],
        "dh_table": build_dh_table(servo_angles, cfg),
    }


def inverse_kinematics_6dof(
    x_mm: float,
    y_mm: float,
    z_mm: float,
    pitch_deg: float = -45.0,
    roll_deg: float = 0.0,
    grip_deg: float = 170.0,
    joint_limits: list[list[int]] | None = None,
    cfg: dict | None = None,
) -> dict:
    """Analytical Geometric Decoupling IK + Damped Least-Squares (DLS) Jacobian Polish.

    Solves for [S1..S6] given desired Cartesian TCP (x_mm, y_mm, z_mm) in base frame {0}
    (+X forward, +Y left, +Z up) and tool elevation pitch_deg (e.g. -55 deg downward).
    """
    if not all(np.isfinite([x_mm, y_mm, z_mm, pitch_deg, roll_deg, grip_deg])):
        return {"ok": False, "error": "Tọa độ đầu vào không hợp lệ (NaN/Inf)."}

    lims = joint_limits or [[0, 180]] * 6
    r = hypot(x_mm, y_mm)
    if r < 1e-3:
        return {"ok": False, "error": "Điểm kỳ dị trục đế (SingularYaw: r = 0 mm)."}
    if r < R_MIN_MM or r > R_MAX_MM or z_mm < Z_MIN_MM or z_mm > Z_MAX_MM:
        return {
            "ok": False,
            "error": f"Ngoài miền làm việc cho phép (r={r:.0f}mm phải trong [{R_MIN_MM:.0f}..{R_MAX_MM:.0f}]mm, Z={z_mm:.0f}mm).",
        }

    q1 = degrees(atan2(y_mm, x_mm))
    phi = radians(pitch_deg)

    # Step 1: Kinematic decoupling — back-compute Wrist Pitch Center (J5) in radial (r, z) plane
    r_w = r - L45_MM * cos(phi)
    z_w = (z_mm - L1_MM) - L45_MM * sin(phi)
    d2 = r_w * r_w + z_w * z_w
    cos_q3 = (d2 - L2_MM * L2_MM - L3_MM * L3_MM) / (2.0 * L2_MM * L3_MM)
    if cos_q3 < -1.0001 or cos_q3 > 1.0001:
        return {
            "ok": False,
            "error": f"Cổ tay không vươn tới được điểm ({x_mm:.0f}, {y_mm:.0f}, {z_mm:.0f}) mm với góc nghiêng {pitch_deg:.0f}°.",
        }
    cos_q3 = max(-1.0, min(1.0, cos_q3))
    if abs(cos_q3) > 0.9998:
        return {"ok": False, "error": "Điểm kỳ dị duỗi thẳng khuỷu tay (SingularElbow: det(J)=0)."}

    abs_q3 = acos(cos_q3)
    # Keep J4 roll planar (0) when wrist is pitched, unless near straight forearm
    eff_q4 = roll_deg if abs(pitch_deg) < 2.0 else 0.0

    best_sol = None
    # Prefer elbow-up branch (q3 < 0 -> forearm bends downward from elevated upper arm, keeping links clear of tray!)
    for q3_rad in (-abs_q3, +abs_q3):
        q2_rad = atan2(z_w, r_w) - atan2(L3_MM * sin(q3_rad), L2_MM + L3_MM * cos(q3_rad))
        q2_d = degrees(q2_rad)
        q3_d = degrees(q3_rad)
        q5_d = pitch_deg - q2_d - q3_d
        cand = kinematic_to_servo_deg(q1, q2_d, q3_d, eff_q4, q5_d, grip_deg, cfg)
        in_bounds = all((lims[i][0] - 0.5) <= cand[i] <= (lims[i][1] + 0.5) for i in range(6))
        if in_bounds:
            best_sol = [float(np.clip(cand[i], lims[i][0], lims[i][1])) for i in range(6)]
            break

    if best_sol is None:
        return {
            "ok": False,
            "error": "Nghiệm IK vượt quá giới hạn góc an toàn [Min..Max] của các khớp servo!",
        }

    # Step 2: Levenberg-Marquardt Damped Least-Squares (DLS) Jacobian polish (accounts for any 3D roll coupling)
    target_p = np.array([x_mm, y_mm, z_mm], dtype=np.float64)
    lam2 = 25.0  # damping factor (mm^2 / rad^2)
    s_cur = list(best_sol)
    for _ in range(5):
        p_cur = _fk_matrix_only(s_cur, cfg)[:3, 3]
        err = target_p - p_cur
        if float(np.linalg.norm(err)) < 0.05:
            break
        J = compute_position_jacobian(s_cur, cfg)  # 3x5 (mm / rad)
        # dq_rad = J^T (J J^T + lam^2 I)^-1 err
        dq_rad = J.T @ np.linalg.solve(J @ J.T + lam2 * np.eye(3), err)
        for j in range(5):
            sign = -1.0 if j == 2 else 1.0
            s_cur[j] = float(np.clip(s_cur[j] + sign * degrees(float(dq_rad[j])), lims[j][0], lims[j][1]))

    int_angles = [int(np.clip(round(s_cur[i]), lims[i][0], lims[i][1])) for i in range(6)]
    fk_check = forward_kinematics_dh(int_angles, cfg)
    err_mm = float(np.linalg.norm(np.array(fk_check["tcp_mm"]) - target_p))
    return {
        "ok": True,
        "servo_angles": int_angles,
        "continuous_angles": [round(x, 2) for x in s_cur],
        "fk_verify": fk_check,
        "pos_err_mm": round(err_mm, 2),
    }


# ==============================================================================
# 2D Constant-Velocity Kalman Filter for Visual Target State Estimation
# ==============================================================================

class KalmanTargetTracker2D:
    """2D Constant-Velocity Kalman Filter estimating [gx, gy, vx, vy]^T at 30-45 FPS.

    Suppresses single-frame segmentation jitter, estimates target velocity (px/s),
    compensates ~25 ms camera-to-UART latency, and bridges brief 1-2 frame dropouts.
    """

    def __init__(self, process_var: float = 6500.0, meas_var: float = 24.0, latency_comp_s: float = 0.022):
        self.process_var = float(process_var)
        self.meas_var = float(meas_var)
        self.latency_comp_s = float(latency_comp_s)
        self.enabled: bool = True
        self._x: np.ndarray | None = None  # [x, y, vx, vy]
        self._P: np.ndarray | None = None  # 4x4 covariance
        self._last_t: float | None = None
        self._missed: int = 0

    def reset(self):
        self._x = None
        self._P = None
        self._last_t = None
        self._missed = 0

    def update(self, meas_xy: tuple[float, float] | list[float] | None, now: float) -> tuple[list[int] | None, dict]:
        if not self.enabled:
            if meas_xy is None:
                return None, {"active": False, "vx": 0.0, "vy": 0.0}
            return [int(round(meas_xy[0])), int(round(meas_xy[1]))], {"active": False, "vx": 0.0, "vy": 0.0}

        if meas_xy is None:
            if self._x is not None and self._last_t is not None and self._missed < 2:
                dt = float(np.clip(now - self._last_t, 0.01, 0.12))
                if dt <= 0.12:
                    self._missed += 1
                    px = float(np.clip(self._x[0] + self._x[2] * dt, 0.0, 639.0))
                    py = float(np.clip(self._x[1] + self._x[3] * dt, 0.0, 479.0))
                    return [int(round(px)), int(round(py))], {
                        "active": True,
                        "predicted": True,
                        "vx": round(float(self._x[2]), 1),
                        "vy": round(float(self._x[3]), 1),
                    }
            self.reset()
            return None, {"active": True, "vx": 0.0, "vy": 0.0}

        zx, zy = float(meas_xy[0]), float(meas_xy[1])
        # Reset filter if target jumped suddenly (> 110 px -> different block selected)
        if self._x is None or self._last_t is None or hypot(zx - float(self._x[0]), zy - float(self._x[1])) > 110.0:
            self._x = np.array([zx, zy, 0.0, 0.0], dtype=np.float64)
            self._P = np.diag([self.meas_var, self.meas_var, 400.0, 400.0]).astype(np.float64)
            self._last_t = now
            self._missed = 0
            return [int(round(zx)), int(round(zy))], {"active": True, "vx": 0.0, "vy": 0.0}

        dt = float(np.clip(now - self._last_t, 0.012, 0.20))
        self._last_t = now
        self._missed = 0

        F = np.array(
            [[1.0, 0.0, dt, 0.0], [0.0, 1.0, 0.0, dt], [0.0, 0.0, 0.985, 0.0], [0.0, 0.0, 0.0, 0.985]],
            dtype=np.float64,
        )
        q = self.process_var
        dt2 = dt * dt
        dt3 = dt2 * dt * 0.5
        dt4 = dt2 * dt2 * 0.25
        Q = q * np.array(
            [[dt4, 0.0, dt3, 0.0], [0.0, dt4, 0.0, dt3], [dt3, 0.0, dt2, 0.0], [0.0, dt3, 0.0, dt2]],
            dtype=np.float64,
        )
        H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]], dtype=np.float64)
        R = np.eye(2, dtype=np.float64) * self.meas_var

        # Predict
        x_pred = F @ self._x
        P_pred = F @ self._P @ F.T + Q

        # Update
        z = np.array([zx, zy], dtype=np.float64)
        y_res = z - (H @ x_pred)
        S = H @ P_pred @ H.T + R
        K = P_pred @ H.T @ np.linalg.inv(S)
        self._x = x_pred + K @ y_res
        self._P = (np.eye(4, dtype=np.float64) - K @ H) @ P_pred

        # Latency-compensated output
        cx = float(np.clip(self._x[0] + self._x[2] * self.latency_comp_s, 0.0, 639.0))
        cy = float(np.clip(self._x[1] + self._x[3] * self.latency_comp_s, 0.0, 479.0))
        return [int(round(cx)), int(round(cy))], {
            "active": True,
            "vx": round(float(self._x[2]), 1),
            "vy": round(float(self._x[3]), 1),
        }


# ==============================================================================
# Mamdani 49-Rule Self-Tuning Fuzzy-PID + Lyapunov KSMC + Classical PID Suite
# ==============================================================================

# 7 Linguistic Sets: NB(-3), NM(-2), NS(-1), ZE(0), PS(+1), PM(+2), PB(+3)
# Rows = Error E in [-3..+3], Cols = Error-Rate EC in [-3..+3]
_FUZZY_DKP_RULES = np.array(
    [
        [+3, +3, +2, +2, +1,  0,  0],  # E = NB
        [+3, +2, +2, +1, +1,  0, -1],  # E = NM
        [+2, +2, +1, +1,  0, -1, -1],  # E = NS
        [+1, +1,  0, -1,  0, +1, +1],  # E = ZE (gentle gain at zero to eliminate hunting)
        [-1, -1,  0, +1, +1, +2, +2],  # E = PS
        [-1,  0, +1, +1, +2, +2, +3],  # E = PM
        [ 0,  0, +1, +2, +2, +3, +3],  # E = PB
    ],
    dtype=np.float64,
)

_FUZZY_DKI_RULES = np.array(
    [
        [-3, -3, -2, -2, -1,  0,  0],  # Suppress integral windup when far from center
        [-3, -2, -1, -1,  0,  0,  0],
        [-2, -1, +1, +2, +1, +1,  0],
        [-1, +1, +2, +3, +2, +1, -1],  # Boost integral near center to overcome static friction
        [ 0, +1, +1, +2, +1, -1, -2],
        [ 0,  0,  0, -1, -1, -2, -3],
        [ 0,  0, -1, -2, -2, -3, -3],
    ],
    dtype=np.float64,
)

_FUZZY_DKD_RULES = np.array(
    [
        [+1, -1, -3, -3, -2, -1, +1],
        [+1, -1, -2, -2, -1,  0, +1],
        [ 0, +1, +1, +1, +2, +2, +1],
        [ 0, +1, +2, +2, +2, +1,  0],  # Strong damping near center to prevent overshoot
        [+1, +2, +2, +1, +1, +1,  0],
        [+1,  0, -1, -2, -2, -1, +1],
        [+1, -1, -2, -3, -3, -1, +1],
    ],
    dtype=np.float64,
)


def fuzzy_mamdani_tune(err_px: float, derr_px_s: float) -> tuple[float, float, float]:
    """Evaluate 49-rule Mamdani Fuzzy Inference on (err_px, derr_px_s) -> normalized (dKp, dKi, dKd) in [-1, +1]."""
    # Map e in [-220..+220] px and de/dt in [-750..+750] px/s onto [-3..+3] grid indices [0..6]
    e_u = float(np.clip(err_px / 220.0, -1.0, 1.0)) * 3.0 + 3.0
    ec_u = float(np.clip(derr_px_s / 750.0, -1.0, 1.0)) * 3.0 + 3.0

    i0 = min(5, max(0, int(np.floor(e_u))))
    j0 = min(5, max(0, int(np.floor(ec_u))))
    fe = e_u - i0
    fec = ec_u - j0
    mu_e = ((i0, 1.0 - fe), (i0 + 1, fe))
    mu_ec = ((j0, 1.0 - fec), (j0 + 1, fec))

    w_sum = 0.0
    num_kp = num_ki = num_kd = 0.0
    for ii, we in mu_e:
        for jj, wec in mu_ec:
            # Mamdani min T-norm + Centroid defuzzification
            w = min(we, wec)
            if w > 0.0:
                w_sum += w
                num_kp += w * float(_FUZZY_DKP_RULES[ii, jj])
                num_ki += w * float(_FUZZY_DKI_RULES[ii, jj])
                num_kd += w * float(_FUZZY_DKD_RULES[ii, jj])
    if w_sum <= 1e-9:
        return 0.0, 0.0, 0.0
    return (num_kp / (3.0 * w_sum)), (num_ki / (3.0 * w_sum)), (num_kd / (3.0 * w_sum))


class DiscretePIDController:
    """Multi-Mode Closed-Loop IBVS Controller supporting 3 comparative academic algorithms:

    1. `mode="pid"`       : Classical Discrete-Time PID (Deadband + Anti-Windup + LPF Derivative)
    2. `mode="fuzzy_pid"` : 49-Rule Mamdani Self-Tuning Fuzzy-PID (online adaptive Kp(k), Ki(k), Kd(k))
    3. `mode="smc"`       : Lyapunov Kinematic Sliding Mode Control (s = e + lambda*I, boundary layer Phi)
    """

    VALID_MODES = ("pid", "fuzzy_pid", "smc")

    def __init__(
        self,
        kp: float = 0.026,
        ki: float = 0.004,
        kd: float = 0.005,
        deadband_px: int = 24,
        max_step_deg: float = 3.5,
        integral_limit_deg: float = 2.0,
        d_filter_alpha: float = 0.45,
        mode: str = "fuzzy_pid",
        smc_lambda: float = 0.85,
        smc_phi_px: float = 105.0,
    ):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.deadband_px = int(deadband_px)
        self.max_step_deg = float(max_step_deg)
        self.integral_limit_deg = float(integral_limit_deg)
        self.d_filter_alpha = float(d_filter_alpha)
        self.mode = mode if mode in self.VALID_MODES else "fuzzy_pid"
        self.smc_lambda = float(smc_lambda)
        self.smc_phi_px = float(smc_phi_px)

        self._integral = 0.0
        self._prev_err: float | None = None
        self._prev_t: float | None = None
        self._d_filt = 0.0
        self._t0 = perf_counter()
        self._episode_start_t: float | None = None
        self._episode_e0: float = 0.0
        self.last_terms = {
            "err_px": 0.0,
            "p": 0.0,
            "i": 0.0,
            "d": 0.0,
            "u_deg": 0.0,
            "eff_kp": round(self.kp, 4),
            "eff_ki": round(self.ki, 4),
            "eff_kd": round(self.kd, 4),
        }
        self.history: deque[dict] = deque(maxlen=90)

    def reset(self):
        self._integral = 0.0
        self._prev_err = None
        self._prev_t = None
        self._d_filt = 0.0
        self._episode_start_t = None
        self._episode_e0 = 0.0
        self.last_terms = {
            "err_px": 0.0,
            "p": 0.0,
            "i": 0.0,
            "d": 0.0,
            "u_deg": 0.0,
            "eff_kp": round(self.kp, 4),
            "eff_ki": round(self.ki, 4),
            "eff_kd": round(self.kd, 4),
        }

    def clear_history(self):
        self.reset()
        self.history.clear()
        self._t0 = perf_counter()

    def update(self, err_px: float, now: float, direction: int = -1, current_s1: float = 90.0) -> float:
        """Compute control increment u_deg for Joint 1 under active control mode (PID / Fuzzy-PID / KSMC)."""
        dt = 0.04 if self._prev_t is None else float(np.clip(now - self._prev_t, 0.015, 0.25))
        self._prev_t = now

        signed_err = float(err_px) * float(direction)
        raw_d = 0.0 if self._prev_err is None else (signed_err - self._prev_err) / dt
        self._d_filt = self.d_filter_alpha * self._d_filt + (1.0 - self.d_filter_alpha) * raw_d
        self._prev_err = signed_err

        # Detect new step disturbance for automatic settling-time & overshoot measurement
        if self._episode_start_t is None and abs(err_px) > self.deadband_px * 1.4:
            self._episode_start_t = now - self._t0
            self._episode_e0 = float(err_px)

        eff_kp, eff_ki, eff_kd = self.kp, self.ki, self.kd

        if abs(err_px) <= self.deadband_px:
            self._integral *= 0.85
            self._d_filt *= 0.5
            u = 0.0
            p_term = i_term = d_term = 0.0
        elif self.mode == "smc":
            # Lyapunov Kinematic Sliding Mode Control: s = e + lambda * integral(e), u = u_max * sat(s / Phi) + k_d * de
            self._integral = float(np.clip(self._integral + signed_err * dt, -80.0, 80.0))
            s_surf = signed_err + self.smc_lambda * self._integral
            sat_s = float(np.clip(s_surf / max(15.0, self.smc_phi_px), -1.0, 1.0))
            p_term = self.max_step_deg * 0.88 * sat_s
            i_term = self.smc_lambda * self._integral * 0.008
            d_term = self.kd * 0.5 * self._d_filt
            u = float(np.clip(p_term + d_term, -self.max_step_deg, self.max_step_deg))
        else:
            if self.mode == "fuzzy_pid":
                n_kp, n_ki, n_kd = fuzzy_mamdani_tune(signed_err, self._d_filt)
                eff_kp = max(0.004, self.kp * (1.0 + 0.48 * n_kp))
                eff_ki = max(0.0, self.ki * (1.0 + 0.65 * n_ki))
                eff_kd = max(0.0, self.kd * (1.0 + 0.55 * n_kd))

            p_term = eff_kp * signed_err
            if eff_ki > 0.0:
                self._integral = float(
                    np.clip(
                        self._integral + signed_err * dt,
                        -self.integral_limit_deg / max(1e-6, eff_ki),
                        self.integral_limit_deg / max(1e-6, eff_ki),
                    )
                )
                i_term = eff_ki * self._integral
            else:
                self._integral = 0.0
                i_term = 0.0
            d_term = eff_kd * self._d_filt
            u = float(np.clip(p_term + i_term + d_term, -self.max_step_deg, self.max_step_deg))

        self.last_terms = {
            "err_px": round(float(err_px), 1),
            "p": round(float(p_term), 3),
            "i": round(float(i_term), 3),
            "d": round(float(d_term), 3),
            "u_deg": round(float(u), 3),
            "eff_kp": round(float(eff_kp), 4),
            "eff_ki": round(float(eff_ki), 4),
            "eff_kd": round(float(eff_kd), 4),
        }
        self.history.append(
            {
                "t": round(now - self._t0, 2),
                "e": round(float(err_px), 1),
                "u": round(float(u), 2),
                "s1": round(float(current_s1), 1),
                "m": self.mode,
            }
        )
        return u

    def compute_metrics(self) -> dict:
        """Compute quantitative control quality metrics (RMSE, Steady-State Error, % Overshoot, Settling Time)."""
        hist = list(self.history)
        if not hist:
            return {"rmse_px": 0.0, "ess_px": 0.0, "overshoot_pct": 0.0, "settling_s": 0.0}
        errs = np.array([h["e"] for h in hist], dtype=np.float64)
        rmse = float(np.sqrt(np.mean(errs * errs)))
        tail = errs[-min(8, len(errs)):]
        ess = float(np.mean(np.abs(tail)))

        # Find peak disturbance in current window to measure overshoot & settling time
        idx_peak = int(np.argmax(np.abs(errs)))
        e_peak = float(errs[idx_peak])
        overshoot_pct = 0.0
        settling_s = 0.0
        if abs(e_peak) >= max(30.0, self.deadband_px * 1.25) and idx_peak < len(errs) - 2:
            after = errs[idx_peak:]
            ts_after = [hist[idx_peak + k]["t"] for k in range(len(after))]
            # Opposite-sign excursion beyond 0
            opp = -after * np.sign(e_peak)
            max_opp = float(np.max(opp))
            if max_opp > 0.0:
                overshoot_pct = min(100.0, (max_opp / abs(e_peak)) * 100.0)
            # Settling time: first index after peak from which all remaining |e| <= deadband_px * 1.15
            tol = self.deadband_px * 1.15
            settled_idx = None
            for k in range(len(after)):
                if np.all(np.abs(after[k:]) <= tol):
                    settled_idx = k
                    break
            if settled_idx is not None:
                settling_s = max(0.0, float(ts_after[settled_idx] - ts_after[0]))

        return {
            "rmse_px": round(rmse, 1),
            "ess_px": round(ess, 1),
            "overshoot_pct": round(overshoot_pct, 1),
            "settling_s": round(settling_s, 2),
        }

    def snapshot(self) -> dict:
        return {
            "mode": self.mode,
            "kp": round(self.kp, 4),
            "ki": round(self.ki, 4),
            "kd": round(self.kd, 4),
            "deadband_px": self.deadband_px,
            "max_step_deg": round(self.max_step_deg, 2),
            "smc_lambda": round(self.smc_lambda, 3),
            "smc_phi_px": round(self.smc_phi_px, 1),
            "terms": dict(self.last_terms),
            "metrics": self.compute_metrics(),
            "history": list(self.history)[-60:],
        }


def quintic_profile(tau: float) -> tuple[float, float, float]:
    """Minimum-jerk 5th-order polynomial profile on tau in [0, 1]: returns (s, ds/dtau, d2s/dtau2)."""
    t = max(0.0, min(1.0, float(tau)))
    t2 = t * t
    t3 = t2 * t
    t4 = t3 * t
    t5 = t4 * t
    s = 10.0 * t3 - 15.0 * t4 + 6.0 * t5
    ds = 30.0 * t2 - 60.0 * t3 + 30.0 * t4
    dds = 60.0 * t - 180.0 * t2 + 120.0 * t3
    return s, ds, dds


def plan_quintic_waypoints(
    q_start: list[int] | list[float],
    q_goal: list[int] | list[float],
    max_vel_deg_s: float = 110.0,
    dt_sec: float = 0.05,
    min_duration_s: float = 0.25,
) -> tuple[list[list[int]], float]:
    """Generate time-synchronized 6-DOF minimum-jerk waypoints from q_start to q_goal."""
    q0 = np.asarray(q_start[:6], dtype=np.float64)
    qf = np.asarray(q_goal[:6], dtype=np.float64)
    max_delta = float(np.max(np.abs(qf - q0)))
    if max_delta <= 3.0:
        return [[int(round(x)) for x in qf]], 0.05

    # Peak normalized velocity of quintic profile is s'(0.5) = 1.875
    duration = max(min_duration_s, (1.875 * max_delta) / max(15.0, float(max_vel_deg_s)))
    steps = max(2, int(round(duration / max(0.025, dt_sec))))
    final_wp = [int(np.clip(round(x), 0, 180)) for x in qf]
    waypoints: list[list[int]] = []
    for k in range(1, steps + 1):
        s, _, _ = quintic_profile(k / float(steps))
        q_k = q0 + s * (qf - q0)
        wp = [int(np.clip(round(x), 0, 180)) for x in q_k]
        # Avoid < 4 deg micro-creep tail steps that stall analog MG996R servos inside static-friction deadband
        if k < steps and max(abs(wp[i] - final_wp[i]) for i in range(6)) < 4:
            continue
        if not waypoints or wp != waypoints[-1]:
            waypoints.append(wp)
    if not waypoints or waypoints[-1] != final_wp:
        waypoints.append(final_wp)
    return waypoints, round(duration, 3)


def execute_quintic_move(
    link,
    q_start: list[int] | list[float],
    q_goal: list[int] | list[float],
    abort_event: Event,
    speed_setting: int = 3,
    dt_sec: float = 0.045,
    on_step=None,
) -> bool:
    """Stream synchronized minimum-jerk quintic waypoints to STM32 at ~22 Hz with instant abort & live telemetry."""
    # Map STM32 speed setting (deg / 20ms -> 50 * speed deg/s) to smooth trajectory peak velocity
    stm_max_vel = max(35.0, min(220.0, float(speed_setting) * 42.0))
    waypoints, duration = plan_quintic_waypoints(q_start, q_goal, max_vel_deg_s=stm_max_vel, dt_sec=dt_sec)
    if len(waypoints) <= 1:
        link.send("ALL " + " ".join(str(x) for x in waypoints[0]))
        if on_step is not None:
            try:
                on_step(waypoints[0])
            except Exception:
                pass
        return not abort_event.is_set()

    step_sleep = duration / float(len(waypoints))
    for wp in waypoints:
        if abort_event.is_set():
            return False
        t0 = perf_counter()
        link.send("ALL " + " ".join(str(x) for x in wp))
        if on_step is not None:
            try:
                on_step(wp)
            except Exception:
                pass
        rem = step_sleep - (perf_counter() - t0)
        if rem > 0.002:
            sleep(rem)
    return not abort_event.is_set()


def plan_trajectory_studio(
    mode: str,
    params: dict | None = None,
    start_angles: list[int] | list[float] | None = None,
    joint_limits: list[list[int]] | None = None,
    calib: dict | None = None,
    cfg: dict | None = None,
) -> dict:
    """Generate a smooth 6-DOF trajectory (presets or custom waypoints) with 3D preview curve & velocity profile.

    Supported modes:
      - `circle`       : Cartesian XY circle centered at (cx, cy, z) with radius R and tool pitch
      - `square`       : Cartesian XY square centered at (cx, cy, z) with half-side R
      - `figure8`      : Cartesian XY Lissajous Figure-8 (infinity loop)
      - `tray_corners` : Calibrated C1 -> C2 -> C3 -> C4 -> C1 hover tour (uses robot_calib.json!)
      - `wave`         : Smooth 6-DOF demonstration wave in joint space (works even before calibration!)
      - `waypoints`    : Custom user-taught waypoint sequence [{name, angles, dwell_s}, ...]
    """
    p = params or {}
    lims = joint_limits or [[0, 180]] * 6
    speed = max(1, min(12, int(p.get("speed", 3))))
    max_vel = max(35.0, min(220.0, float(speed) * 40.0))
    grip = float(p.get("grip_deg", (calib or {}).get("grip_open", 135)))

    def _clamp_pose(ang: list[float] | list[int]) -> list[int]:
        return [int(np.clip(round(float(ang[i])), lims[i][0], lims[i][1])) for i in range(6)]

    key_waypoints: list[dict] = []
    traj_name = str(p.get("name") or mode)

    if mode in ("circle", "square", "figure8"):
        cx = float(p.get("cx_mm", 215.0))
        cy = float(p.get("cy_mm", 0.0))
        cz = float(p.get("z_mm", 135.0))
        rad = max(15.0, min(110.0, float(p.get("radius_mm", 45.0))))
        pitch = float(p.get("pitch_deg", -35.0))

        cart_pts: list[tuple[str, float, float, float]] = []
        if mode == "circle":
            traj_name = f"Quỹ đạo Tròn R={int(rad)}mm"
            n_seg = max(8, min(24, int(p.get("segments", 12))))
            for k in range(n_seg + 1):
                th = 2.0 * pi * (k / float(n_seg))
                cart_pts.append((f"P{k + 1}", cx + rad * cos(th), cy + rad * sin(th), cz))
        elif mode == "square":
            traj_name = f"Quỹ đạo Vuông {int(rad * 2)}×{int(rad * 2)}mm"
            corners_xy = [
                ("Góc 1", cx + rad, cy + rad, cz),
                ("Góc 2", cx + rad, cy - rad, cz),
                ("Góc 3", cx - rad, cy - rad, cz),
                ("Góc 4", cx - rad, cy + rad, cz),
                ("Về Góc 1", cx + rad, cy + rad, cz),
            ]
            # Subdivide each edge so Cartesian path stays crisp and straight!
            for idx in range(len(corners_xy) - 1):
                n0, x0, y0, z0 = corners_xy[idx]
                _, x1, y1, z1 = corners_xy[idx + 1]
                for sub in range(3):
                    t = sub / 3.0
                    lbl = n0 if sub == 0 else f"Cạnh {idx + 1}.{sub}"
                    cart_pts.append((lbl, x0 + t * (x1 - x0), y0 + t * (y1 - y0), z0 + t * (z1 - z0)))
            cart_pts.append(corners_xy[-1])
        else:  # figure8
            traj_name = f"Quỹ đạo Số 8 (R={int(rad)}mm)"
            n_seg = max(12, min(28, int(p.get("segments", 16))))
            for k in range(n_seg + 1):
                th = 2.0 * pi * (k / float(n_seg))
                x = cx + (rad * 0.75) * sin(2.0 * th)
                y = cy + rad * sin(th)
                cart_pts.append((f"L{k + 1}", x, y, cz))

        for lbl, x, y, z in cart_pts:
            sol = inverse_kinematics_6dof(x, y, z, pitch_deg=pitch, grip_deg=grip, joint_limits=lims, cfg=cfg)
            if not sol.get("ok"):
                return {
                    "ok": False,
                    "error": f"Điểm {lbl} ({x:.0f}, {y:.0f}, {z:.0f}) mm không đạt IK: {sol.get('error', 'ngoài tầm')}. Hãy giảm bán kính R hoặc chỉnh X/Z/Pitch!",
                }
            key_waypoints.append({
                "name": lbl,
                "angles": list(sol["servo_angles"]),
                "dwell_s": 0.0,
                "tcp_mm": sol["fk_verify"]["tcp_mm"],
            })

    elif mode == "tray_corners":
        traj_name = "Quét 4 góc khay (C1→C2→C3→C4)"
        corners = (calib or {}).get("corners", {})
        if not all(isinstance(corners.get(k), dict) and len(corners[k].get("angles", [])) == 6 for k in ("C1", "C2", "C3", "C4")):
            return {"ok": False, "error": "Chưa lưu đủ góc tay 4 góc C1–C4 trong tab Calib!"}
        lift_j2 = max(16, int((calib or {}).get("lift_j2_delta", 18)))
        lift_j3 = int((calib or {}).get("lift_j3_delta", -10))
        obs = (calib or {}).get("observe")
        seq = []
        if isinstance(obs, (list, tuple)) and len(obs) == 6:
            seq.append(("OBSERVE", _clamp_pose(obs), 0.15))
        for k in ("C1", "C2", "C3", "C4", "C1"):
            base_a = list(corners[k]["angles"])
            hover_a = list(base_a)
            hover_a[1] = hover_a[1] + lift_j2
            hover_a[2] = hover_a[2] + lift_j3
            hover_a[5] = grip
            seq.append((f"Trên {k}", _clamp_pose(hover_a), 0.12))
        if isinstance(obs, (list, tuple)) and len(obs) == 6:
            seq.append(("Về OBSERVE", _clamp_pose(obs), 0.10))
        for nm, ang, dw in seq:
            fk = forward_kinematics_dh(ang, cfg)
            key_waypoints.append({"name": nm, "angles": ang, "dwell_s": dw, "tcp_mm": fk["tcp_mm"]})

    elif mode == "wave":
        traj_name = "Quỹ đạo Biểu diễn 6-DOF (Wave)"
        obs = (calib or {}).get("observe")
        base_pose = _clamp_pose(obs) if (isinstance(obs, (list, tuple)) and len(obs) == 6) else [90, 96, 65, 139, 95, int(grip)]
        j1_0, j2_0, j3_0, j4_0, j5_0, j6_0 = base_pose
        raw_seq = [
            ("Khởi điểm", [j1_0, j2_0, j3_0, j4_0, j5_0, j6_0], 0.10),
            ("Quay trái", [j1_0 + 28, j2_0 - 10, j3_0 - 8, j4_0 - 20, j5_0 - 12, j6_0], 0.12),
            ("Vươn giữa", [j1_0, j2_0 - 24, j3_0 - 16, j4_0, j5_0 + 10, max(lims[5][0], int(grip) - 35)], 0.15),
            ("Quay phải", [j1_0 - 28, j2_0 - 10, j3_0 - 8, j4_0 + 20, j5_0 - 12, j6_0], 0.12),
            ("Kết thúc", [j1_0, j2_0, j3_0, j4_0, j5_0, j6_0], 0.10),
        ]
        for nm, ang, dw in raw_seq:
            ca = _clamp_pose(ang)
            fk = forward_kinematics_dh(ca, cfg)
            key_waypoints.append({"name": nm, "angles": ca, "dwell_s": dw, "tcp_mm": fk["tcp_mm"]})

    elif mode == "waypoints":
        raw_wps = p.get("waypoints", [])
        if not isinstance(raw_wps, list) or len(raw_wps) < 2:
            return {"ok": False, "error": "Cần ít nhất 2 điểm (waypoints) để lập quỹ đạo!"}
        for idx, item in enumerate(raw_wps, 1):
            if not isinstance(item, dict) or not isinstance(item.get("angles"), (list, tuple)) or len(item["angles"]) < 6:
                continue
            ang = _clamp_pose(item["angles"])
            dw = max(0.0, min(5.0, float(item.get("dwell_s", 0.15))))
            fk = forward_kinematics_dh(ang, cfg)
            key_waypoints.append({
                "name": str(item.get("name") or f"Điểm {idx}"),
                "angles": ang,
                "dwell_s": round(dw, 2),
                "tcp_mm": fk["tcp_mm"],
            })
        if len(key_waypoints) < 2:
            return {"ok": False, "error": "Danh sách điểm quỹ đạo không hợp lệ!"}
    else:
        return {"ok": False, "error": f"Chế độ quỹ đạo không hợp lệ: {mode}"}

    # Sample full continuous Quintic curve for 3D preview animation, 3D dashed path, and q(t)/v(t) chart
    sampled_angles: list[list[float]] = []
    sampled_xyz: list[list[float]] = []
    sampled_vel: list[float] = []
    sampled_t: list[float] = []

    chain_poses: list[tuple[list[int], float]] = []
    if start_angles is not None and len(start_angles) >= 6:
        s0 = _clamp_pose(start_angles)
        if max(abs(s0[i] - key_waypoints[0]["angles"][i]) for i in range(6)) > 2:
            chain_poses.append((s0, 0.0))
    for wp in key_waypoints:
        chain_poses.append((wp["angles"], float(wp.get("dwell_s", 0.0))))

    t_acc = 0.0
    for seg_i in range(len(chain_poses) - 1):
        q0 = np.asarray(chain_poses[seg_i][0], dtype=np.float64)
        qf = np.asarray(chain_poses[seg_i + 1][0], dtype=np.float64)
        dwell_after = float(chain_poses[seg_i + 1][1])
        max_d = float(np.max(np.abs(qf - q0)))
        seg_dur = max(0.22, (1.875 * max_d) / max(15.0, max_vel)) if max_d > 1.0 else 0.12
        n_sub = max(4, min(14, int(round(seg_dur / 0.075))))
        start_k = 0 if seg_i == 0 else 1
        for k in range(start_k, n_sub + 1):
            tau = k / float(n_sub)
            s_val, ds_val, _ = quintic_profile(tau)
            qk = q0 + s_val * (qf - q0)
            vk = (ds_val * max_d) / max(0.05, seg_dur)
            fk_k = forward_kinematics_dh(qk, cfg)
            sampled_angles.append([round(float(x), 1) for x in qk])
            sampled_xyz.append(fk_k["tcp_mm"])
            sampled_vel.append(round(float(vk), 1))
            sampled_t.append(round(t_acc + tau * seg_dur, 2))
        t_acc += seg_dur + dwell_after

    return {
        "ok": True,
        "mode": mode,
        "name": traj_name,
        "speed": speed,
        "waypoints": key_waypoints,
        "sampled_angles": sampled_angles,
        "sampled_xyz": sampled_xyz,
        "sampled_vel": sampled_vel,
        "sampled_t": sampled_t,
        "duration_s": round(t_acc, 2),
        "point_count": len(key_waypoints),
    }
