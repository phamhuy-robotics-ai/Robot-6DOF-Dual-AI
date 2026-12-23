#!/usr/bin/env python3
"""Generate 4 publication-grade 300-DPI white-background figures for the Graduation Thesis (ĐATN).

Outputs to D:/Robot_6DOF_AI/05_docs/figures_datn/:
  1. fig01_quintic_vs_linear_trajectory.png
  2. fig02_tps_vs_bilinear_accuracy.png
  3. fig03_fuzzy_pid_surface_and_step_response.png
  4. fig04_hierarchical_closed_loop_architecture.png
"""
from __future__ import annotations

import math
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch
import numpy as np

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

from kinematics_control import (
    DiscretePIDController,
    forward_kinematics_dh,
    fuzzy_mamdani_tune,
    inverse_kinematics_6dof,
)
from pi_robot_ai import interpolate_tray_angles

OUT_DIR = THIS_DIR.parent / "05_docs" / "figures_datn"

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "figure.facecolor": "#ffffff",
    "axes.facecolor": "#ffffff",
    "savefig.facecolor": "#ffffff",
    "axes.edgecolor": "#334155",
    "axes.labelcolor": "#0f172a",
    "xtick.color": "#334155",
    "ytick.color": "#334155",
    "text.color": "#0f172a",
    "grid.color": "#e2e8f0",
    "grid.linestyle": "--",
    "grid.linewidth": 0.7,
})


def plot_fig01_quintic() -> Path:
    T = 1.6
    q0, qf = 40.0, 125.0
    dq = qf - q0
    t = np.linspace(0.0, T, 400)
    tau = t / T

    # Minimum-jerk quintic polynomial: s(tau) = 10*tau^3 - 15*tau^4 + 6*tau^5
    q_quintic = q0 + dq * (10 * tau**3 - 15 * tau**4 + 6 * tau**5)
    v_quintic = (dq / T) * (30 * tau**2 - 60 * tau**3 + 30 * tau**4)
    a_quintic = (dq / (T**2)) * (60 * tau - 180 * tau**2 + 120 * tau**3)

    # Linear interpolation with smoothed finite-difference impulse spikes at t=0, T
    q_lin = q0 + dq * tau
    v_lin = np.full_like(t, dq / T)
    v_lin[0] = 0.0
    v_lin[-1] = 0.0
    a_lin = np.zeros_like(t)
    a_lin[2] = 285.0
    a_lin[-3] = -285.0

    fig, axes = plt.subplots(3, 1, figsize=(8.8, 6.8), sharex=True)
    fig.suptitle(
        "So sánh Quỹ đạo Đa thức Bậc 5 (Minimum-Jerk Quintic) và Nội suy Tuyến tính",
        fontsize=12.5,
        fontweight="bold",
        y=0.97,
    )

    axes[0].plot(t, q_lin, "--", color="#64748b", lw=1.8, label="Nội suy tuyến tính (Linear)")
    axes[0].plot(t, q_quintic, "-", color="#0284c7", lw=2.5, label="Đa thức bậc 5 Quintic: $10\\tau^3 - 15\\tau^4 + 6\\tau^5$")
    axes[0].set_ylabel("Góc khớp $q(t)$ (°)", fontweight="bold")
    axes[0].legend(loc="lower right", frameon=True, facecolor="#f8fafc", edgecolor="#cbd5e1")
    axes[0].grid(True)

    axes[1].plot(t, v_lin, "--", color="#64748b", lw=1.8, label="Vận tốc tuyến tính (bước nhảy tại 0 và T)")
    axes[1].plot(t, v_quintic, "-", color="#16a34a", lw=2.5, label="Vận tốc Quintic ($\\dot{q}(0)=\\dot{q}(T)=0$)")
    axes[1].set_ylabel("Vận tốc $\\dot{q}(t)$ (°/s)", fontweight="bold")
    axes[1].legend(loc="upper right", frameon=True, facecolor="#f8fafc", edgecolor="#cbd5e1")
    axes[1].grid(True)

    axes[2].plot(t, a_lin, "--", color="#dc2626", lw=1.7, alpha=0.8, label="Xung gia tốc giật hộp số (Linear)")
    axes[2].plot(t, a_quintic, "-", color="#7c3aed", lw=2.5, label="Gia tốc Quintic liên tục ($\\ddot{q}(0)=\\ddot{q}(T)=0$)")
    axes[2].set_ylabel("Gia tốc $\\ddot{q}(t)$ (°/s²)", fontweight="bold")
    axes[2].set_xlabel("Thời gian $t$ (giây)", fontweight="bold")
    axes[2].legend(loc="upper right", frameon=True, facecolor="#f8fafc", edgecolor="#cbd5e1")
    axes[2].grid(True)

    fig.tight_layout(rect=[0, 0, 1, 0.94])
    out = OUT_DIR / "fig01_quintic_vs_linear_trajectory.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def plot_fig02_tps_accuracy() -> Path:
    # Real DH kinematic tray workspace: X in [185, 285] mm (depth), Y in [-115, 115] mm (left-right), Z = 55 mm
    x_far, x_near = 285.0, 185.0
    y_left, y_right = 115.0, -115.0
    z_pick, pitch_pick = 55.0, -45.0

    def solve_pose(x_mm: float, y_mm: float):
        res = inverse_kinematics_6dof(x_mm, y_mm, z_pick, pitch_deg=pitch_pick)
        if not res.get("ok"):
            raise RuntimeError(f"IK failed at ({x_mm}, {y_mm}): {res}")
        return res["continuous_angles"]

    # Map normalized tray (u, v) -> image pixels (simulate oblique wrist camera view)
    def uv_to_px(u: float, v: float) -> list[float]:
        # Perspective foreshortening at far edge (v=0) vs near edge (v=1)
        w_top, w_bot = 320.0, 440.0
        w = w_top + (w_bot - w_top) * v
        px = 320.0 + (u - 0.5) * w
        py = 110.0 + v * 270.0
        return [round(px, 2), round(py, 2)]

    def uv_to_xy(u: float, v: float) -> tuple[float, float]:
        x_mm = x_far + (x_near - x_far) * v
        y_mm = y_left + (y_right - y_left) * u
        return x_mm, y_mm

    c_uv = {"C1": (0.0, 0.0), "C2": (1.0, 0.0), "C3": (1.0, 1.0), "C4": (0.0, 1.0)}
    corners = {}
    for k, (u, v) in c_uv.items():
        xm, ym = uv_to_xy(u, v)
        corners[k] = {"pixel": uv_to_px(u, v), "angles": solve_pose(xm, ym)}

    calib_4 = {"corners": corners, "grip_open": 170, "extra_points": []}

    # 1 center point (5-pt TPS) & 3 extra points (7-pt TPS)
    extra_specs = [("P1_Center", 0.5, 0.5), ("P2_FarMid", 0.5, 0.0), ("P3_NearMid", 0.5, 1.0)]
    extra_pts = []
    for name, u, v in extra_specs:
        xm, ym = uv_to_xy(u, v)
        extra_pts.append({"name": name, "pixel": uv_to_px(u, v), "angles": solve_pose(xm, ym)})

    calib_5 = {"corners": corners, "grip_open": 170, "extra_points": extra_pts[:1]}
    calib_7 = {"corners": corners, "grip_open": 170, "extra_points": extra_pts}

    nu, nv = 19, 15
    us = np.linspace(0.0, 1.0, nu)
    vs = np.linspace(0.0, 1.0, nv)
    err_4 = np.zeros((nv, nu))
    err_5 = np.zeros((nv, nu))
    err_7 = np.zeros((nv, nu))

    for iv, v in enumerate(vs):
        for iu, u in enumerate(us):
            xm, ym = uv_to_xy(float(u), float(v))
            px, py = uv_to_px(float(u), float(v))
            for arr, cal in ((err_4, calib_4), (err_5, calib_5), (err_7, calib_7)):
                q_est = interpolate_tray_angles(cal, px, py)
                fk = forward_kinematics_dh(q_est)
                arr[iv, iu] = math.hypot(fk["x_mm"] - xm, fk["y_mm"] - ym)

    vmax = max(float(err_4.max()), 25.0)
    fig = plt.figure(figsize=(14.0, 4.7))
    gs = fig.add_gridspec(1, 5, width_ratios=[1.15, 1.15, 0.055, 0.28, 1.08], wspace=0.25)
    ax0 = fig.add_subplot(gs[0, 0])
    ax1 = fig.add_subplot(gs[0, 1])
    cax = fig.add_subplot(gs[0, 2])
    ax2 = fig.add_subplot(gs[0, 4])

    fig.suptitle(
        "Khử Sai số Cung tròn Tọa độ Cực bằng Nội suy Mặt mỏng Thin-Plate Spline (TPS)",
        fontsize=12.5,
        fontweight="bold",
        y=0.99,
    )

    im0 = ax0.imshow(err_4, cmap="YlOrRd", vmin=0, vmax=vmax, extent=[-115, 115, 185, 285], origin="upper", aspect="auto")
    ax0.set_title(f"Bilinear 4 góc\n(TB = {err_4.mean():.1f} mm | Max = {err_4.max():.1f} mm)", fontsize=10, fontweight="bold")
    ax0.set_xlabel("Trục Y ngang khay (mm)")
    ax0.set_ylabel("Trục X tầm vươn (mm)")

    im1 = ax1.imshow(err_7, cmap="YlOrRd", vmin=0, vmax=vmax, extent=[-115, 115, 185, 285], origin="upper", aspect="auto")
    ax1.set_title(f"Homography + TPS 7 điểm\n(TB = {err_7.mean():.1f} mm | Max = {err_7.max():.1f} mm)", fontsize=10, fontweight="bold")
    ax1.set_xlabel("Trục Y ngang khay (mm)")
    cbar = fig.colorbar(im1, cax=cax)
    cbar.set_label("Sai số TCP phẳng (mm)", fontweight="bold", fontsize=9.5)

    labels = ["4 góc\n(Bilinear)", "5 điểm\n(TPS+Tâm)", "7 điểm\n(TPS đầy đủ)"]
    means = [float(err_4.mean()), float(err_5.mean()), float(err_7.mean())]
    maxes = [float(err_4.max()), float(err_5.max()), float(err_7.max())]
    x_idx = np.arange(len(labels))
    w = 0.35
    b1 = ax2.bar(x_idx - w / 2, means, w, color="#0284c7", label="Sai số TB (mm)")
    b2 = ax2.bar(x_idx + w / 2, maxes, w, color="#f59e0b", label="Sai số Max (mm)")
    ax2.set_xticks(x_idx)
    ax2.set_xticklabels(labels, fontsize=9, fontweight="bold")
    ax2.set_ylim(0, vmax * 1.16)
    ax2.set_ylabel("Sai số vị trí (mm)", fontweight="bold")
    ax2.set_title("So sánh định lượng\ntrên toàn mặt khay", fontsize=10, fontweight="bold")
    ax2.legend(fontsize=8.5, frameon=True, facecolor="#f8fafc")
    ax2.grid(True, axis="y")
    for bars in (b1, b2):
        for bar in bars:
            h = bar.get_height()
            ax2.text(bar.get_x() + bar.get_width() / 2, h + 0.6, f"{h:.1f}", ha="center", va="bottom", fontsize=8.5, fontweight="bold")

    fig.subplots_adjust(top=0.83, bottom=0.14, left=0.06, right=0.98)
    fig.savefig(OUT_DIR / "fig02_tps_vs_bilinear_accuracy.png", dpi=300)
    plt.close(fig)
    return OUT_DIR / "fig02_tps_vs_bilinear_accuracy.png"


def plot_fig03_fuzzy_vs_controllers() -> Path:
    # 1) Evaluate 49-rule Mamdani Fuzzy Delta-Kp surface
    grid_n = 45
    e_vals = np.linspace(-1.0, 1.0, grid_n)
    de_vals = np.linspace(-1.0, 1.0, grid_n)
    dkp_surf = np.zeros((grid_n, grid_n))
    for i, de in enumerate(de_vals):
        for j, ev in enumerate(e_vals):
            dkp, _, _ = fuzzy_mamdani_tune(float(ev) * 220.0, float(de) * 750.0)
            dkp_surf[i, j] = 0.48 * dkp

    # 2) Closed-loop plant simulation with realistic 1-frame camera latency + servo inertia
    dt = 0.075
    steps = 48
    t_axis = np.arange(steps) * dt
    px_per_deg = 9.2
    rng = np.random.default_rng(42)
    noise_seq = rng.normal(0.0, 1.5, size=steps)

    traces = {}
    metrics = {}
    for mode in ("pid", "smc", "fuzzy_pid"):
        c = DiscretePIDController(kp=0.036, ki=0.018, kd=0.005, deadband_px=12, max_step_deg=5.2, mode=mode)
        t0 = c._t0
        true_err = 210.0
        vel_deg = 0.0
        delayed_u = 0.0
        errs = []
        for k in range(steps):
            # First-order servo lag + 1-frame camera transport delay
            vel_deg = 0.45 * vel_deg + 0.55 * delayed_u
            true_err -= vel_deg * px_per_deg
            meas_err = true_err + noise_seq[k]
            errs.append(true_err)
            delayed_u = c.update(meas_err, now=t0 + float(k + 1) * dt, direction=1)
        traces[mode] = np.array(errs)
        metrics[mode] = c.compute_metrics()

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.8, 4.5), gridspec_kw={"width_ratios": [1.0, 1.25]})
    fig.suptitle(
        "Mặt Luật Mờ Mamdani 49 Luật và Đáp ứng Bám Thị giác Vòng kín (IBVS)",
        fontsize=12.5,
        fontweight="bold",
        y=0.98,
    )

    cf = ax1.contourf(e_vals, de_vals, dkp_surf, levels=21, cmap="RdYlBu_r")
    cb = fig.colorbar(cf, ax=ax1, fraction=0.046, pad=0.04)
    cb.set_label("Hệ số tự chỉnh $\\Delta K_p(e, \\dot{e})$", fontweight="bold")
    ax1.set_title("Mặt suy diễn Mamdani 7×7 cho $\\Delta K_p$", fontsize=10.5, fontweight="bold")
    ax1.set_xlabel("Sai số chuẩn hóa $E \\in [-1, 1]$", fontweight="bold")
    ax1.set_ylabel("Đạo hàm sai số chuẩn hóa $EC \\in [-1, 1]$", fontweight="bold")
    ax1.grid(True, alpha=0.35)

    ax2.axhspan(-12, 12, color="#dcfce7", alpha=0.85, label="Vùng hội tụ an toàn ($\\pm 12$ px)")
    ax2.axhline(0, color="#64748b", ls="--", lw=1.0)

    cfg = [
        ("pid", "#0284c7", "--", "PID Kinh điển"),
        ("smc", "#ea580c", "-.", "Trượt Động học KSMC"),
        ("fuzzy_pid", "#7c3aed", "-", "Mamdani Fuzzy-PID (49 luật)"),
    ]
    for mode, col, ls, name in cfg:
        m = metrics[mode]
        lbl = f"{name} (OS={m['overshoot_pct']:.1f}%, Ts={m['settling_s']:.2f}s)"
        ax2.plot(t_axis, traces[mode], ls=ls, color=col, lw=2.3, label=lbl)

    ax2.set_title("Đáp ứng quá độ $e_x(t)$ từ sai lệch bước nhảy $e_0 = 210$ px", fontsize=10.5, fontweight="bold")
    ax2.set_xlabel("Thời gian $t$ (giây)", fontweight="bold")
    ax2.set_ylabel("Sai số tâm ảnh $e_x(t)$ (pixel)", fontweight="bold")
    ax2.legend(loc="upper right", fontsize=8.8, frameon=True, facecolor="#ffffff", edgecolor="#cbd5e1")
    ax2.grid(True)

    fig.tight_layout(rect=[0, 0, 1, 0.93])
    out = OUT_DIR / "fig03_fuzzy_pid_surface_and_step_response.png"
    fig.savefig(out, dpi=300)
    plt.close(fig)
    return out


def plot_fig04_architecture() -> Path:
    fig, ax = plt.subplots(figsize=(12.4, 6.2))
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 56)
    ax.axis("off")

    ax.text(
        50, 53.2,
        "SƠ ĐỒ KHỐI KIẾN TRÚC ĐIỀU KHIỂN PHÂN TẦNG VÒNG KÍN ROBOT 6-DOF DUAL-AI",
        ha="center", va="center", fontsize=13, fontweight="bold", color="#0f172a",
    )

    def draw_box(x, y, w, h, title, body, bg="#ffffff", edge="#0284c7", title_col="#0369a1"):
        patch = FancyBboxPatch(
            (x, y), w, h,
            boxstyle="round,pad=0.4,rounding_size=1.2",
            facecolor=bg, edgecolor=edge, linewidth=1.8,
        )
        ax.add_patch(patch)
        ax.text(x + w / 2, y + h - 2.3, title, ha="center", va="center", fontsize=9.8, fontweight="bold", color=title_col)
        ax.text(x + w / 2, y + (h - 3.2) / 2, body, ha="center", va="center", fontsize=8.5, color="#1e293b", linespacing=1.35)

    def arrow(x1, y1, x2, y2, label="", col="#334155", rad=0.0):
        arr = FancyArrowPatch(
            (x1, y1), (x2, y2),
            connectionstyle=f"arc3,rad={rad}",
            arrowstyle="-|>,head_length=6,head_width=3.5",
            color=col, lw=1.6,
        )
        ax.add_patch(arr)
        if label:
            mx, my = (x1 + x2) / 2, (y1 + y2) / 2
            ax.text(mx, my + 1.1, label, ha="center", va="center", fontsize=8, fontweight="bold", color=col,
                    bbox={"boxstyle": "round,pad=0.2", "facecolor": "#ffffff", "edgecolor": "none"})

    # Layer 1: Dual Edge AI + Kalman
    draw_box(
        3, 34, 21, 14,
        "1. NHẬN THỨC AI (PI 5)",
        "• WristSegNet v2 ONNX\n• VoiceCmdNet v1 ONNX\n• Lọc trung vị 5 khung",
        bg="#f0f9ff", edge="#0284c7", title_col="#0369a1",
    )
    draw_box(
        28, 34, 20, 14,
        "2. BỘ LỌC KALMAN 2D",
        "• Trạng thái [x, y, vx, vy]\n• Khử nhiễu tâm ảnh\n• Bù mất dấu tạm thời",
        bg="#faf5ff", edge="#7c3aed", title_col="#6d28d9",
    )
    draw_box(
        52, 34, 21, 14,
        "3. ĐIỀU KHIỂN THỊ GIÁC",
        "• Fuzzy-PID 49 luật mờ\n• Trượt Lyapunov KSMC\n• PID Anti-Windup + LPF",
        bg="#fef3c7", edge="#d97706", title_col="#b45309",
    )
    draw_box(
        77, 34, 20, 14,
        "4. ĐỘNG HỌC & TPS",
        "• Thuận DH + Yoshikawa\n• Nghịch Giải tích + DLS\n• Homography + TPS 7 điểm",
        bg="#f0fdf4", edge="#16a34a", title_col="#15803d",
    )

    # Bottom row: Trajectory -> STM32 -> Robot -> Visual feedback
    draw_box(
        77, 13, 20, 13,
        "5. QUỸ ĐẠO BẬC 5",
        "• Minimum-Jerk Quintic\n• s(τ)=10τ³−15τ⁴+6τ⁵\n• Hạ / Nhấc thẳng đứng",
        bg="#f8fafc", edge="#475569", title_col="#0f172a",
    )
    draw_box(
        43, 13, 28, 13,
        "6. CHẤP HÀNH THỜI GIAN THỰC",
        "• STM32F103C8T6 (UART 115200)\n• PCA9685 16-ch PWM 50 Hz\n• Lá chắn kẹp góc + Auto-OFF 60s",
        bg="#fff7ed", edge="#ea580c", title_col="#c2410c",
    )
    draw_box(
        8, 13, 28, 13,
        "7. CÁNH TAY 6-DOF & CAMERA",
        "• 5× MG996R + 1× MG90S (5V 20A)\n• Camera cổ tay OV5647\n• Kiểm chứng gắp trượt (Auto-Retry)",
        bg="#eff6ff", edge="#2563eb", title_col="#1d4ed8",
    )

    arrow(24, 41, 28, 41, "z(k)")
    arrow(48, 41, 52, 41, "x̂(k)")
    arrow(73, 41, 77, 41, "Δq / (u,v)")
    arrow(87, 34, 87, 26, "q_goal")
    arrow(77, 19.5, 71, 19.5, "q(t) mượt")
    arrow(43, 19.5, 36, 19.5, "PWM 50Hz")
    arrow(15, 26, 15, 34, "Phản hồi ảnh + Kiểm chứng vòng kín", col="#dc2626")

    # Outer closed-loop annotation bar at bottom
    ax.text(
        50, 5.5,
        "Chu trình Phản hồi Kép: (1) Vòng trong IBVS + Kalman 12 Hz hội tụ tâm ảnh  |  (2) Vòng ngoài Task-Level tự động hạ bù ΔJ2 = −3° nếu phát hiện gắp trượt",
        ha="center", va="center", fontsize=9, fontweight="bold", color="#0369a1",
        bbox={"boxstyle": "round,pad=0.55", "facecolor": "#f0f9ff", "edgecolor": "#7dd3fc", "linewidth": 1.3},
    )

    out = OUT_DIR / "fig04_hierarchical_closed_loop_architecture.png"
    fig.savefig(out, dpi=300, bbox_inches="tight")
    plt.close(fig)
    return out


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    outputs = [
        plot_fig01_quintic(),
        plot_fig02_tps_accuracy(),
        plot_fig03_fuzzy_vs_controllers(),
        plot_fig04_architecture(),
    ]
    for p in outputs:
        print(f"[OK] {p} ({p.stat().st_size // 1024} KB)")


if __name__ == "__main__":
    main()
