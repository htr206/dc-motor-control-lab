"""把实验结果画成可以放进 README 的图。"""

from __future__ import annotations

from pathlib import Path
from typing import Mapping

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np

from .closed_loop import ClosedLoopResult
from .experiments import OpenLoopResult
from .metrics import StepMetrics


def plot_open_loop_step(result: OpenLoopResult, path: str | Path) -> Path:
    """画一阶开环阶跃响应，并标出稳态值和 t=τ 的 63.2% 点。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)

    motor = result.motor
    omega_ss = result.steady_state_speed
    omega_tau = result.speed_at_tau

    fig, ax = plt.subplots(figsize=(9.0, 5.2))
    fig.patch.set_facecolor("white")
    ax.set_facecolor("white")

    ax.plot(
        result.t,
        result.omega,
        color="#1d4ed8",
        linewidth=2.4,
        label=f"Open loop, u = {result.voltage:g} V",
    )
    ax.axhline(
        omega_ss,
        color="#dc2626",
        linewidth=1.3,
        linestyle="--",
        label=f"K·u = {omega_ss:.1f} rad/s",
    )
    ax.axvline(
        motor.tau,
        color="#6b7280",
        linewidth=1.0,
        linestyle=":",
    )
    ax.plot(
        [motor.tau],
        [omega_tau],
        marker="o",
        markersize=7,
        color="#dc2626",
        label=f"t = τ: {omega_tau:.2f} rad/s (63.2%)",
        zorder=5,
    )
    ax.annotate(
        f"t = τ = {motor.tau:g} s\nω = {omega_tau:.2f} rad/s",
        xy=(motor.tau, omega_tau),
        xytext=(motor.tau + 0.12, omega_tau - 25.0),
        fontsize=9,
        color="#374151",
        arrowprops={"arrowstyle": "->", "color": "#6b7280", "lw": 0.9},
    )

    ax.set_title(
        "First-order DC motor: open-loop step response",
        loc="left",
        fontsize=13,
        fontweight="bold",
        pad=26,
    )
    ax.text(
        0.0,
        1.02,
        f"Teaching nominal: K = {motor.K:g} (rad/s)/V, τ = {motor.tau:g} s, "
        f"u_max = ±{motor.u_max:g} V",
        transform=ax.transAxes,
        fontsize=9,
        color="#4b5563",
    )
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Speed ω (rad/s)")
    ax.set_xlim(0.0, float(result.t[-1]))
    ax.set_ylim(0.0, omega_ss * 1.12)
    ax.grid(True, color="#d1d5db", linewidth=0.6, alpha=0.7)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.legend(loc="lower right", frameon=True, framealpha=0.95, fontsize=9)

    fig.tight_layout()
    fig.savefig(path, dpi=160, facecolor="white", metadata={"Software": "dc-motor-control-lab"})
    plt.close(fig)
    return path


def _optional_seconds(value: float | None) -> str:
    return "n/a" if value is None else f"{value:.3f}"


def plot_closed_loop_step(
    result: ClosedLoopResult,
    metrics: StepMetrics,
    path: str | Path,
) -> Path:
    """画默认 PID 闭环阶跃的转速与电压，并标出指标与饱和情况。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)

    controller = result.controller
    target = float(result.setpoint)
    t = result.t
    limit = controller.output_limit
    speed = result.speed
    band_low = target * (1.0 - 0.02)
    band_high = target * (1.0 + 0.02)

    fig, (ax_speed, ax_voltage) = plt.subplots(
        2,
        1,
        figsize=(9.2, 7.4),
        sharex=True,
        gridspec_kw={"height_ratios": [1.35, 1.0]},
    )
    fig.patch.set_facecolor("white")
    for ax in (ax_speed, ax_voltage):
        ax.set_facecolor("white")
        ax.grid(True, color="#d1d5db", linewidth=0.6, alpha=0.7)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)

    # ---- 转速 ----
    ax_speed.axhspan(
        band_low,
        band_high,
        color="#fef3c7",
        alpha=0.75,
        zorder=0,
        label="±2% band",
    )
    ax_speed.axhline(
        target,
        color="#dc2626",
        linewidth=1.3,
        linestyle="--",
        label=f"Setpoint r = {target:g} rad/s",
        zorder=1,
    )
    ax_speed.plot(
        t,
        speed,
        color="#1d4ed8",
        linewidth=2.4,
        label="Speed ω",
        zorder=3,
    )
    if metrics.settling_time_s is not None:
        ax_speed.axvline(
            metrics.settling_time_s,
            color="#374151",
            linewidth=1.1,
            linestyle=":",
            label=f"Settling time = {metrics.settling_time_s:.3f} s",
            zorder=2,
        )

    upper = max(target * 1.12, float(np.max(speed)) * 1.08, 1.0)
    lower = min(0.0, float(np.min(speed)) - 0.05 * upper)
    ax_speed.set_ylim(lower, upper)
    ax_speed.set_ylabel("Speed ω (rad/s)")
    ax_speed.set_title(
        "Closed-loop PID step response",
        loc="left",
        fontsize=13,
        fontweight="bold",
        pad=27,
    )
    limit_text = "none" if limit is None else f"±{limit:g} V"
    ax_speed.text(
        0.0,
        1.02,
        (
            f"Kp = {controller.kp:g} V/(rad/s), Ki = {controller.ki:g} V/rad, "
            f"Kd = {controller.kd:g} V·s²/rad, Ts = {controller.dt:g} s\n"
            f"r = {target:g} rad/s | u_limit = {limit_text} | "
            f"anti-windup = {'on' if controller.anti_windup else 'off'}"
        ),
        transform=ax_speed.transAxes,
        fontsize=8.5,
        color="#4b5563",
        va="bottom",
    )
    summary = (
        f"rise (10–90%): {_optional_seconds(metrics.rise_time_s)} s\n"
        f"overshoot: {metrics.overshoot_percent:.2f}%\n"
        f"settling (±2%): {_optional_seconds(metrics.settling_time_s)} s\n"
        f"steady-state error: {metrics.steady_state_error_rad_s:.3f} rad/s "
        f"({metrics.steady_state_error_percent:.2f}%)"
    )
    ax_speed.text(
        0.985,
        0.04,
        summary,
        transform=ax_speed.transAxes,
        ha="right",
        va="bottom",
        fontsize=8.5,
        color="#1f2937",
        bbox={"boxstyle": "round,pad=0.45", "facecolor": "white", "edgecolor": "#d1d5db", "alpha": 0.94},
        zorder=10,
    )
    ax_speed.legend(
        loc="center right",
        bbox_to_anchor=(0.995, 0.57),
        frameon=True,
        framealpha=0.95,
        fontsize=8.5,
    )

    # ---- 控制电压 ----
    ax_voltage.plot(
        t,
        result.voltage_unsaturated,
        color="#9ca3af",
        linewidth=1.6,
        linestyle="--",
        label="Controller demand (before limit)",
        zorder=2,
    )
    ax_voltage.plot(
        t,
        result.voltage,
        color="#1d4ed8",
        linewidth=2.2,
        label="Applied voltage",
        zorder=3,
    )
    if limit is not None:
        ax_voltage.axhline(limit, color="#dc2626", linewidth=1.1, linestyle="--", label=f"Limit ±{limit:g} V")
        ax_voltage.axhline(-limit, color="#dc2626", linewidth=1.1, linestyle="--")
    ax_voltage.set_xlim(0.0, float(t[-1]))
    ax_voltage.set_xlabel("Time (s)")
    ax_voltage.set_ylabel("Control voltage u (V)")
    ax_voltage.legend(loc="upper right", frameon=True, framealpha=0.95, fontsize=8.5)

    fig.tight_layout()
    fig.savefig(path, dpi=160, facecolor="white", metadata={"Software": "dc-motor-control-lab"})
    plt.close(fig)
    return path


def plot_controller_comparison(
    results: Mapping[str, ClosedLoopResult],
    metrics: Mapping[str, StepMetrics],
    path: str | Path,
) -> Path:
    """画 P/PI/PID 阶跃对比：左边全程、右边前 0.8 s 放大，并注明指标。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not results:
        raise ValueError("results 不能为空")

    first = next(iter(results.values()))
    target = float(first.setpoint)
    styles = {
        "P": {"color": "#d97706", "linestyle": "--", "linewidth": 2.0, "zorder": 2},
        # PI 与 PID 的轨迹几乎重合：让 PI 的青色点划线画在上面，仍能看见两种响应。
        "PI": {"color": "#0ea5e9", "linestyle": "-.", "linewidth": 2.1, "zorder": 4},
        "PID": {"color": "#1d4ed8", "linestyle": "-", "linewidth": 2.4, "zorder": 3},
    }
    fallback_colors = ["#7c3aed", "#059669", "#be123c"]

    fig, (ax_full, ax_zoom) = plt.subplots(
        1,
        2,
        figsize=(11.2, 5.9),
        gridspec_kw={"width_ratios": [1.28, 1.0]},
    )
    fig.patch.set_facecolor("white")
    for ax in (ax_full, ax_zoom):
        ax.set_facecolor("white")
        ax.grid(True, color="#d1d5db", linewidth=0.6, alpha=0.7)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
        ax.axhspan(
            target * 0.98,
            target * 1.02,
            color="#fef3c7",
            alpha=0.75,
            zorder=0,
            label="±2% band",
        )
        ax.axhline(
            target,
            color="#dc2626",
            linewidth=1.2,
            linestyle="--",
            label=f"Setpoint r = {target:g} rad/s",
            zorder=1,
        )

    for index, (name, result) in enumerate(results.items()):
        style = dict(
            styles.get(
                name,
                {"color": fallback_colors[index % len(fallback_colors)], "linewidth": 2.0, "zorder": 3},
            )
        )
        zorder = style.pop("zorder", 3)
        controller = result.controller
        label = f"{name} (Kp={controller.kp:g}, Ki={controller.ki:g}, Kd={controller.kd:g})"
        for ax in (ax_full, ax_zoom):
            ax.plot(result.t, result.speed, label=label, zorder=zorder, **style)

    peak = max(float(np.max(result.speed)) for result in results.values())
    lower = min(0.0, min(float(np.min(result.speed)) for result in results.values()) - 2.0)
    upper = max(target * 1.12, peak * 1.08, 1.0)
    ax_full.set_xlim(0.0, float(first.t[-1]))
    ax_full.set_ylim(lower, upper)
    ax_zoom.set_xlim(0.0, min(0.8, float(first.t[-1])))
    ax_zoom.set_ylim(lower, upper)
    ax_full.set_title("Full step response (0–4 s)", loc="left", fontsize=11.5, fontweight="bold")
    ax_zoom.set_title("Zoom: first 0.8 s", loc="left", fontsize=11.5, fontweight="bold")
    ax_full.set_xlabel("Time (s)")
    ax_zoom.set_xlabel("Time (s)")
    ax_full.set_ylabel("Speed ω (rad/s)")

    metric_lines = []
    for name in results:
        metric = metrics[name]
        settle = _optional_seconds(metric.settling_time_s)
        metric_lines.append(
            f"{name:<3} rise {_optional_seconds(metric.rise_time_s)} s | "
            f"OS {metric.overshoot_percent:5.2f}% | settle {settle} s | "
            f"SSE {metric.steady_state_error_percent:4.2f}%"
        )
    ax_full.text(
        0.98,
        0.04,
        "\n".join(metric_lines),
        transform=ax_full.transAxes,
        ha="right",
        va="bottom",
        fontsize=7.8,
        family="monospace",
        color="#1f2937",
        bbox={"boxstyle": "round,pad=0.45", "facecolor": "white", "edgecolor": "#d1d5db", "alpha": 0.94},
        zorder=10,
    )

    handles, labels = ax_full.get_legend_handles_labels()
    preferred_order = ("P (", "PI (", "PID (", "Setpoint", "±2%")
    ranked = sorted(
        zip(handles, labels),
        key=lambda pair: next(
            (rank for rank, prefix in enumerate(preferred_order) if pair[1].startswith(prefix)),
            len(preferred_order),
        ),
    )
    handles = [pair[0] for pair in ranked]
    labels = [pair[1] for pair in ranked]
    fig.legend(
        handles,
        labels,
        loc="lower center",
        bbox_to_anchor=(0.5, 0.005),
        ncol=3,
        frameon=False,
        fontsize=8.3,
        handlelength=2.6,
        columnspacing=1.3,
    )

    controller = first.controller
    limit_text = "none" if controller.output_limit is None else f"±{controller.output_limit:g} V"
    fig.suptitle(
        "Closed-loop step response: P vs PI vs PID",
        x=0.035,
        y=0.985,
        ha="left",
        fontsize=14,
        fontweight="bold",
    )
    fig.text(
        0.035,
        0.925,
        (
            f"r = {target:g} rad/s | Ts = {controller.dt:g} s | u_limit = {limit_text} | "
            f"anti-windup = {'on' if controller.anti_windup else 'off'} | "
            "same Kp, Ki; Kd only in PID"
        ),
        fontsize=8.8,
        color="#4b5563",
    )
    fig.subplots_adjust(left=0.075, right=0.985, top=0.81, bottom=0.23, wspace=0.16)
    fig.savefig(path, dpi=160, facecolor="white", metadata={"Software": "dc-motor-control-lab"})
    plt.close(fig)
    return path
