"""把实验结果画成可以放进 README 的图。"""

from __future__ import annotations

from pathlib import Path
from typing import Mapping

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import Normalize
from matplotlib.patches import Rectangle

from .closed_loop import ClosedLoopResult
from .experiments import (
    ANTI_WINDUP_LABELS,
    OpenLoopResult,
    PARAMETER_SWEEP_TRACE_CASES,
    SensorCaseResult,
    SensorExperimentResult,
    load_step_info,
    saturated_time_s,
    sensor_quantization_step,
)
from .metrics import (
    DisturbanceMetrics,
    StepMetrics,
    compute_step_metrics,
    tail_peak_to_peak,
)
from .model import NOMINAL_MOTOR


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


def plot_anti_windup_comparison(
    results: Mapping[str, ClosedLoopResult],
    metrics: Mapping[str, StepMetrics],
    path: str | Path,
) -> Path:
    """画限幅/anti-windup 对照：转速、限幅前需求与限幅后实际电压。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not results:
        raise ValueError("results 不能为空")

    first = next(iter(results.values()))
    target = float(first.setpoint)
    duration = float(first.t[-1])
    x_end = min(1.5, duration)
    styles = {
        "unlimited": {"color": "#6b7280", "linestyle": "--", "linewidth": 1.8, "zorder": 2},
        "limited_no_aw": {"color": "#d97706", "linestyle": "-.", "linewidth": 2.2, "zorder": 3},
        "limited_aw": {"color": "#1d4ed8", "linestyle": "-", "linewidth": 2.4, "zorder": 4},
    }
    fallback_colors = ["#7c3aed", "#059669", "#be123c"]

    fig, (ax_speed, ax_demand, ax_applied) = plt.subplots(
        3,
        1,
        figsize=(10.2, 9.9),
        sharex=True,
        gridspec_kw={"height_ratios": [1.35, 1.0, 1.0]},
    )
    fig.patch.set_facecolor("white")
    for ax in (ax_speed, ax_demand, ax_applied):
        ax.set_facecolor("white")
        ax.grid(True, color="#d1d5db", linewidth=0.6, alpha=0.7)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)

    # ---- 转速：三种条件 ----
    band = ax_speed.axhspan(
        target * 0.98,
        target * 1.02,
        color="#fef3c7",
        alpha=0.75,
        zorder=0,
        label="±2% band",
    )
    setpoint_line = ax_speed.axhline(
        target,
        color="#dc2626",
        linewidth=1.2,
        linestyle="--",
        label=f"Setpoint r = {target:g} rad/s",
        zorder=1,
    )
    speed_lines = {}
    for index, (name, result) in enumerate(results.items()):
        style = dict(
            styles.get(
                name,
                {
                    "color": fallback_colors[index % len(fallback_colors)],
                    "linewidth": 2.0,
                    "zorder": 3,
                },
            )
        )
        zorder = style.pop("zorder", 3)
        (line,) = ax_speed.plot(
            result.t,
            result.speed,
            label=ANTI_WINDUP_LABELS.get(name, name),
            zorder=zorder,
            **style,
        )
        speed_lines[name] = line

    peak = max(float(np.max(result.speed)) for result in results.values())
    upper = max(target * 1.25, peak * 1.06, 1.0)
    ax_speed.set_ylim(0.0, upper)
    ax_speed.set_xlim(0.0, x_end)
    ax_speed.set_ylabel("Speed ω (rad/s)")
    ax_speed.set_title("Speed response", loc="left", fontsize=11.5, fontweight="bold", pad=7)

    metric_lines = []
    for name in results:
        metric = metrics[name]
        metric_lines.append(
            f"{name:<13} rise {_optional_seconds(metric.rise_time_s)} s | "
            f"OS {metric.overshoot_percent:5.2f}% | "
            f"settle {_optional_seconds(metric.settling_time_s)} s | "
            f"peak {float(np.max(results[name].speed)):.1f} rad/s"
        )
    ax_speed.text(
        0.985,
        0.04,
        "\n".join(metric_lines),
        transform=ax_speed.transAxes,
        ha="right",
        va="bottom",
        fontsize=7.6,
        family="monospace",
        color="#1f2937",
        bbox={"boxstyle": "round,pad=0.45", "facecolor": "white", "edgecolor": "#d1d5db", "alpha": 0.94},
        zorder=10,
    )

    # ---- 控制器限幅前需求：windup 的机制 ----
    for index, (name, result) in enumerate(results.items()):
        style = dict(
            styles.get(
                name,
                {
                    "color": fallback_colors[index % len(fallback_colors)],
                    "linewidth": 2.0,
                    "zorder": 3,
                },
            )
        )
        zorder = style.pop("zorder", 3)
        ax_demand.plot(
            result.t,
            result.voltage_unsaturated,
            zorder=zorder,
            **style,
        )
    # 第一个案例是无限幅参考，限幅值要从任一有限幅的案例取。
    limit = next(
        (
            result.controller.output_limit
            for result in results.values()
            if result.controller.output_limit is not None
        ),
        None,
    )
    if limit is not None:
        limit_line = ax_demand.axhline(
            limit,
            color="#dc2626",
            linewidth=1.1,
            linestyle="--",
            label=f"Voltage limit ±{limit:g} V",
            zorder=1,
        )
        ax_demand.axhline(-limit, color="#dc2626", linewidth=1.1, linestyle="--", zorder=1)
    else:
        limit_line = None

    max_demand = max(
        float(np.max(np.abs(result.voltage_unsaturated))) for result in results.values()
    )
    min_demand = min(float(np.min(result.voltage_unsaturated)) for result in results.values())
    ax_demand.set_ylim(min(-5.0, min_demand - 2.0), max(132.0, max_demand * 1.08))
    ax_demand.set_ylabel("Demand (V)")
    ax_demand.set_title(
        "Controller demand before limit", loc="left", fontsize=11.5, fontweight="bold", pad=7
    )
    ax_demand.tick_params(labelbottom=False)

    # 在 t=0.20 s 用具体数字指出 windup：转速已超调，AW-off 仍在要求大正电压。
    if "limited_no_aw" in results and "limited_aw" in results:
        no_aw = results["limited_no_aw"]
        aw = results["limited_aw"]
        i20 = int(np.argmin(np.abs(first.t - 0.20)))
        ax_demand.annotate(
            f"t = {first.t[i20]:.2f} s: AW off still demands "
            f"{no_aw.voltage_unsaturated[i20]:.1f} V\n"
            f"while ω = {no_aw.speed[i20]:.1f} rad/s (> r); "
            f"AW on demands {aw.voltage_unsaturated[i20]:.1f} V",
            xy=(first.t[i20], no_aw.voltage_unsaturated[i20]),
            xytext=(first.t[i20] + 0.24, max_demand * 0.60),
            fontsize=8.0,
            color="#374151",
            arrowprops={"arrowstyle": "->", "color": "#6b7280", "lw": 0.9},
            bbox={"boxstyle": "round,pad=0.35", "facecolor": "white", "edgecolor": "#e5e7eb", "alpha": 0.94},
            zorder=9,
        )

    sat_lines = []
    if "limited_no_aw" in results and "limited_aw" in results:
        sat_lines = [
            f"AW off: {saturated_time_s(results['limited_no_aw']):.3f} s",
            f"AW on:  {saturated_time_s(results['limited_aw']):.3f} s",
        ]
    if sat_lines:
        ax_demand.text(
            0.985,
            0.95,
            "Saturated time (demand beyond limit):\n" + "\n".join(sat_lines),
            transform=ax_demand.transAxes,
            ha="right",
            va="top",
            fontsize=8.0,
            family="monospace",
            color="#1f2937",
            bbox={"boxstyle": "round,pad=0.4", "facecolor": "white", "edgecolor": "#d1d5db", "alpha": 0.94},
            zorder=10,
        )

    # ---- 实际施加电压：只看有限幅的案例 ----
    for index, (name, result) in enumerate(results.items()):
        if name == "unlimited":
            continue
        style = dict(
            styles.get(
                name,
                {
                    "color": fallback_colors[index % len(fallback_colors)],
                    "linewidth": 2.0,
                    "zorder": 3,
                },
            )
        )
        zorder = style.pop("zorder", 3)
        ax_applied.plot(result.t, result.voltage, zorder=zorder, **style)
    if limit is not None:
        ax_applied.axhline(limit, color="#dc2626", linewidth=1.1, linestyle="--", zorder=1)
        ax_applied.set_ylim(0.0, limit * 1.13)
    ax_applied.set_xlim(0.0, x_end)
    ax_applied.set_xlabel("Time (s)")
    ax_applied.set_ylabel("Applied u (V)")
    ax_applied.set_title(
        "Applied voltage (limited cases)", loc="left", fontsize=11.5, fontweight="bold", pad=7
    )

    series_entries = [
        (speed_lines[name], ANTI_WINDUP_LABELS.get(name, name)) for name in results
    ]
    extra_entries = [
        (setpoint_line, setpoint_line.get_label()),
        (band, "±2% band"),
    ]
    if limit_line is not None:
        extra_entries.append((limit_line, limit_line.get_label()))
    # 按列填充规则交错排列，使图例第一行是三种案例，第二行是给定/误差带/限幅。
    legend_handles = []
    legend_labels = []
    for index, (handle, label) in enumerate(series_entries):
        legend_handles.append(handle)
        legend_labels.append(label)
        if index < len(extra_entries):
            legend_handles.append(extra_entries[index][0])
            legend_labels.append(extra_entries[index][1])
    fig.legend(
        legend_handles,
        legend_labels,
        loc="lower center",
        bbox_to_anchor=(0.5, 0.005),
        ncol=3,
        frameon=False,
        fontsize=8.2,
        handlelength=2.7,
        columnspacing=1.4,
    )

    controller = first.controller
    unlimited_peaks = [
        float(np.max(np.abs(result.voltage_unsaturated)))
        for result in results.values()
        if result.controller.output_limit is None
    ]
    reference_text = (
        f"no-limit reference peaks at {unlimited_peaks[0]:.0f} V; not a real motor condition"
        if unlimited_peaks
        else "unlimited is an ideal reference only"
    )
    fig.suptitle(
        "Voltage saturation and anti-windup: PID step response",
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
            f"Kp = {controller.kp:g}, Ki = {controller.ki:g}, Kd = {controller.kd:g} | "
            f"r = {target:g} rad/s | Ts = {controller.dt:g} s | "
            f"0–{x_end:g} s shown; metrics over {duration:g} s | "
            f"{reference_text}"
        ),
        fontsize=8.3,
        color="#4b5563",
    )
    fig.subplots_adjust(left=0.08, right=0.985, top=0.885, bottom=0.115, hspace=0.24)
    fig.savefig(path, dpi=160, facecolor="white", metadata={"Software": "dc-motor-control-lab"})
    plt.close(fig)
    return path


def plot_load_disturbance_comparison(
    results: Mapping[str, ClosedLoopResult],
    metrics: Mapping[str, DisturbanceMetrics],
    path: str | Path,
) -> Path:
    """画负载阶跃附近 P/PI/PID 的转速恢复与控制电压（1.8–2.6 s 窗口）。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not results:
        raise ValueError("results 不能为空")

    first = next(iter(results.values()))
    target = float(first.setpoint)
    t_step, step_torque = load_step_info(first)
    x_start = max(0.0, t_step - 0.25)
    x_end = min(float(first.t[-1]), t_step + 0.65)
    window = (first.t >= x_start - 1e-12) & (first.t <= x_end + 1e-12)
    styles = {
        "P": {"color": "#d97706", "linestyle": "--", "linewidth": 2.0, "zorder": 2},
        "PI": {"color": "#0ea5e9", "linestyle": "-.", "linewidth": 2.1, "zorder": 4},
        "PID": {"color": "#1d4ed8", "linestyle": "-", "linewidth": 2.4, "zorder": 3},
    }
    fallback_colors = ["#7c3aed", "#059669", "#be123c"]

    fig, (ax_speed, ax_voltage) = plt.subplots(
        2,
        1,
        figsize=(10.2, 7.9),
        sharex=True,
        gridspec_kw={"height_ratios": [1.35, 1.0]},
    )
    fig.patch.set_facecolor("white")
    for ax in (ax_speed, ax_voltage):
        ax.set_facecolor("white")
        ax.grid(True, color="#d1d5db", linewidth=0.6, alpha=0.7)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)

    band = ax_speed.axhspan(
        target * 0.98,
        target * 1.02,
        color="#fef3c7",
        alpha=0.75,
        zorder=0,
        label="±2% band",
    )
    setpoint_line = ax_speed.axhline(
        target,
        color="#dc2626",
        linewidth=1.2,
        linestyle="--",
        label=f"Setpoint r = {target:g} rad/s",
        zorder=1,
    )
    step_line = ax_speed.axvline(
        t_step,
        color="#6b7280",
        linewidth=1.1,
        linestyle=":",
        label=f"Load step +{step_torque:g} N·m at t = {t_step:g} s",
        zorder=2,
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
        ax_speed.plot(result.t, result.speed, label=label, zorder=zorder, **style)
        ax_voltage.plot(result.t, result.voltage, zorder=zorder, **style)

    min_speed = min(float(np.min(result.speed[window])) for result in results.values())
    max_speed = max(float(np.max(result.speed[window])) for result in results.values())
    lower = float(np.floor(min_speed - 3.0))
    upper = float(np.ceil(max(target * 1.02, max_speed + 1.0)))
    ax_speed.set_xlim(x_start, x_end)
    ax_speed.set_ylim(lower, upper)
    ax_speed.set_ylabel("Speed ω (rad/s)")

    metric_lines = []
    for name in results:
        metric = metrics[name]
        metric_lines.append(
            f"{name:<3} max drop {metric.max_drop_rad_s:5.3f} rad/s | "
            f"recovery {_optional_seconds(metric.recovery_time_s)} s | "
            f"tail SSE {metric.steady_state_error_percent:4.2f}%"
        )
    ax_speed.text(
        0.985,
        0.035,
        "\n".join(metric_lines),
        transform=ax_speed.transAxes,
        ha="right",
        va="bottom",
        fontsize=7.6,
        family="monospace",
        color="#1f2937",
        bbox={"boxstyle": "round,pad=0.45", "facecolor": "white", "edgecolor": "#d1d5db", "alpha": 0.94},
        zorder=10,
    )
    ax_speed.text(
        t_step + 0.015,
        0.965,
        f"Load step\n+{step_torque:g} N·m",
        transform=ax_speed.get_xaxis_transform(),
        ha="left",
        va="top",
        fontsize=8.3,
        color="#374151",
        bbox={"boxstyle": "round,pad=0.3", "facecolor": "white", "edgecolor": "#e5e7eb", "alpha": 0.9},
        zorder=9,
    )

    limit = first.controller.output_limit
    if limit is not None:
        limit_line = ax_voltage.axhline(
            limit,
            color="#dc2626",
            linewidth=1.1,
            linestyle="--",
            label=f"Voltage limit ±{limit:g} V",
            zorder=1,
        )
        ax_voltage.axhline(-limit, color="#dc2626", linewidth=1.1, linestyle="--", zorder=1)
        ax_voltage.set_ylim(0.0, limit * 1.15)
    else:
        limit_line = None
        max_voltage = max(float(np.max(np.abs(r.voltage[window]))) for r in results.values())
        ax_voltage.set_ylim(0.0, max_voltage * 1.15)
    peak_applied = max(float(np.max(result.voltage[window])) for result in results.values())
    ax_voltage.text(
        0.985,
        0.05,
        f"Peak applied voltage during window: {peak_applied:.2f} V"
        + ("" if limit is None else f" (limit {limit:g} V)"),
        transform=ax_voltage.transAxes,
        ha="right",
        va="bottom",
        fontsize=8.0,
        color="#374151",
        bbox={"boxstyle": "round,pad=0.35", "facecolor": "white", "edgecolor": "#e5e7eb", "alpha": 0.92},
        zorder=9,
    )
    ax_voltage.set_xlabel("Time (s)")
    ax_voltage.set_ylabel("Control voltage u (V)")

    handles, labels = ax_speed.get_legend_handles_labels()
    by_prefix = {}
    for prefix in ("P (", "PI (", "PID (", "Setpoint", "±2%", "Load step"):
        for handle, label in zip(handles, labels):
            if label.startswith(prefix):
                by_prefix[prefix] = (handle, label)
                break
    # 按列填充规则交错排列：第一行是 P/PI/PID（以及给定），第二行是误差带/负载/限幅。
    ordered_entries = [
        by_prefix[prefix]
        for prefix in ("P (", "±2%", "PI (", "Load step", "PID (")
        if prefix in by_prefix
    ]
    if limit_line is not None:
        ordered_entries.append((limit_line, limit_line.get_label()))
    if "Setpoint" in by_prefix:
        ordered_entries.append(by_prefix["Setpoint"])
    legend_handles = [pair[0] for pair in ordered_entries]
    legend_labels = [pair[1] for pair in ordered_entries]
    fig.legend(
        legend_handles,
        legend_labels,
        loc="lower center",
        bbox_to_anchor=(0.5, 0.005),
        ncol=4 if limit_line is not None else 3,
        frameon=False,
        fontsize=8.2,
        handlelength=2.6,
        columnspacing=1.3,
    )

    controller = first.controller
    limit_text = "none" if controller.output_limit is None else f"±{controller.output_limit:g} V"
    window_text = (
        f"steady-state window {x_start:g}–{x_end:g} s (start-up omitted)"
        if t_step >= 0.5
        else f"zoom window {x_start:g}–{x_end:g} s around load step"
    )
    fig.suptitle(
        "Load disturbance response: P vs PI vs PID",
        x=0.035,
        y=0.985,
        ha="left",
        fontsize=14,
        fontweight="bold",
    )
    fig.text(
        0.035,
        0.93,
        (
            f"r = {target:g} rad/s | Ts = {controller.dt:g} s | load step +{step_torque:g} N·m at "
            f"t = {t_step:g} s | u_limit = {limit_text} | "
            f"anti-windup = {'on' if controller.anti_windup else 'off'} | "
            f"{window_text}"
        ),
        fontsize=8.5,
        color="#4b5563",
    )
    fig.subplots_adjust(left=0.08, right=0.985, top=0.875, bottom=0.215, hspace=0.24)
    fig.savefig(path, dpi=160, facecolor="white", metadata={"Software": "dc-motor-control-lab"})
    plt.close(fig)
    return path


def plot_sampling_delay_comparison(
    results: Mapping[str, ClosedLoopResult],
    metrics: Mapping[str, StepMetrics],
    path: str | Path,
) -> Path:
    """画采样周期 × 测量延迟对照：各延迟组的转速、超调与尾窗峰峰值。

    上方每个延迟拍数一个转速面板（不同 Ts 用不同颜色），展示 0–2 s 的
    瞬态与振荡 onset；下方两个柱状图汇总整个 8 s 记录上的超调量与末尾
    10% 的峰峰值。柱状图的颜色表示延迟拍数，与上方按 Ts 着色的线图区分。
    """
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not results:
        raise ValueError("results 不能为空")

    first = next(iter(results.values()))
    target = float(first.setpoint)
    duration = float(first.t[-1])
    x_end = min(2.0, duration)

    delay_values = sorted({int(result.measurement_delay_steps) for result in results.values()})
    ts_values = sorted({float(result.dt) for result in results.values()})
    ts_colors = {
        dt: ["#1d4ed8", "#059669", "#d97706", "#dc2626", "#7c3aed", "#0891b2", "#be123c", "#4b5563"][
            index % 8
        ]
        for index, dt in enumerate(ts_values)
    }
    delay_colors = {
        delay: ["#1d4ed8", "#d97706", "#7c3aed", "#059669", "#dc2626", "#0891b2"][
            index % 6
        ]
        for index, delay in enumerate(delay_values)
    }
    by_pair: dict[tuple[float, int], tuple[str, ClosedLoopResult]] = {}
    for key, result in results.items():
        pair = (round(float(result.dt), 12), int(result.measurement_delay_steps))
        if pair in by_pair:
            raise ValueError(f"同一 (Ts, delay) 只能有一个案例，重复：{key}")
        if key not in metrics:
            raise ValueError(f"缺少案例 {key!r} 的指标")
        by_pair[pair] = (key, result)

    # 所有速度面板共用一个 y 范围，便于比较不同延迟拍数下的幅度。
    window_series = [
        result.speed[result.t <= x_end + 1e-9] for result in results.values()
    ]
    window_min = min(float(np.min(series)) for series in window_series)
    window_max = max(float(np.max(series)) for series in window_series)
    y_low = min(0.0, window_min) * 1.08
    y_high = max(target * 1.25, window_max * 1.06)

    delay_count = len(delay_values)
    fig = plt.figure(figsize=(11.4, 3.05 * delay_count + 4.3))
    fig.patch.set_facecolor("white")
    grid = fig.add_gridspec(
        delay_count + 1,
        2,
        height_ratios=[1.3] * delay_count + [1.0],
        hspace=0.56,
        wspace=0.20,
        left=0.075,
        right=0.975,
        top=0.86,
        bottom=0.095,
    )

    def _delay_title(delay: int) -> str:
        if delay == 0:
            return "No measurement delay"
        if delay == 1:
            return "One-step measurement delay"
        return f"Measurement delay: {delay} steps"

    for group_index, delay in enumerate(delay_values):
        ax = fig.add_subplot(grid[group_index, :])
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
        )
        ax.axhline(
            target,
            color="#374151",
            linewidth=1.15,
            linestyle="--",
            zorder=1,
        )

        handles = []
        for dt in ts_values:
            found = by_pair.get((round(dt, 12), delay))
            if found is None:
                continue
            _, result = found
            line, = ax.plot(
                result.t,
                result.speed,
                color=ts_colors[dt],
                linewidth=2.45 if dt == ts_values[0] else 2.0,
                label=f"Ts = {dt:g} s",
                zorder=3,
            )
            handles.append(line)

        rows = (len(handles) + 4) // 5
        ax.set_xlim(0.0, x_end)
        ax.set_ylim(y_low, y_high)
        ax.set_ylabel("Speed ω (rad/s)")
        ax.set_title(
            _delay_title(delay),
            loc="left",
            fontsize=11.5,
            fontweight="bold",
            pad=26 + 14 * max(0, rows - 1),
        )
        if handles:
            ax.legend(
                handles,
                [handle.get_label() for handle in handles],
                loc="lower right",
                bbox_to_anchor=(1.0, 1.012),
                ncol=min(len(handles), 5),
                frameon=False,
                fontsize=8.0,
                handlelength=2.1,
                columnspacing=0.9,
                borderaxespad=0.0,
            )
        if group_index == delay_count - 1:
            ax.set_xlabel("Time (s)")
        else:
            ax.tick_params(labelbottom=False)

    ax_over = fig.add_subplot(grid[delay_count, 0])
    ax_tail = fig.add_subplot(grid[delay_count, 1])
    for ax in (ax_over, ax_tail):
        ax.set_facecolor("white")
        ax.grid(True, axis="y", color="#d1d5db", linewidth=0.6, alpha=0.7)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
        ax.set_axisbelow(True)

    x = np.arange(len(ts_values), dtype=float)
    width = 0.8 / delay_count
    all_overshoot = []
    all_tail = []
    for delay_index, delay in enumerate(delay_values):
        offset = (delay_index - (delay_count - 1) / 2.0) * width
        overshoot = np.full(len(ts_values), np.nan)
        tail_pp = np.full(len(ts_values), np.nan)
        for ts_index, dt in enumerate(ts_values):
            found = by_pair.get((round(dt, 12), delay))
            if found is None:
                continue
            key, result = found
            overshoot[ts_index] = metrics[key].overshoot_percent
            tail_pp[ts_index] = tail_peak_to_peak(result.speed)
        label = (
            "delay = 0 (no delay)"
            if delay == 0
            else f"delay = {delay} step" + ("" if delay == 1 else "s")
        )
        over_bars = ax_over.bar(
            x + offset,
            overshoot,
            width * 0.92,
            color=delay_colors[delay],
            label=label,
            zorder=3,
        )
        tail_bars = ax_tail.bar(
            x + offset,
            tail_pp,
            width * 0.92,
            color=delay_colors[delay],
            label=label,
            zorder=3,
        )
        ax_over.bar_label(
            over_bars,
            labels=["" if not np.isfinite(v) else f"{v:.2f}" for v in overshoot],
            padding=2,
            fontsize=7.2,
            color="#374151",
        )
        ax_tail.bar_label(
            tail_bars,
            labels=["" if not np.isfinite(v) else f"{v:.1f}" for v in tail_pp],
            padding=2,
            fontsize=7.2,
            color="#374151",
        )
        all_overshoot.extend(v for v in overshoot if np.isfinite(v))
        all_tail.extend(v for v in tail_pp if np.isfinite(v))

    for ax in (ax_over, ax_tail):
        ax.set_xticks(x, [f"{dt:g}" for dt in ts_values])
        ax.set_xlabel("Sampling period Ts (s)")
    ax_over.set_ylabel("Overshoot (%)")
    ax_over.set_title(
        "Peak overshoot over the full record",
        loc="left",
        fontsize=10.8,
        fontweight="bold",
        pad=7,
    )
    ax_over.set_ylim(0.0, max(1.0, max(all_overshoot, default=0.0) * 1.22))
    ax_tail.set_ylabel("Tail peak-to-peak (rad/s)")
    ax_tail.set_title(
        "Sustained oscillation: last 10% peak-to-peak",
        loc="left",
        fontsize=10.8,
        fontweight="bold",
        pad=7,
    )
    ax_tail.set_ylim(0.0, max(1.0, max(all_tail, default=0.0) * 1.16))
    ax_over.legend(
        loc="upper left",
        frameon=False,
        fontsize=7.8,
        handlelength=1.6,
        borderaxespad=0.4,
    )

    controller = first.controller
    limit_text = (
        "no limit" if controller.output_limit is None else f"±{controller.output_limit:g} V"
    )
    fig.suptitle(
        "Digital implementation: sampling period and one-step measurement delay",
        x=0.035,
        y=0.985,
        ha="left",
        fontsize=14,
        fontweight="bold",
    )
    fig.text(
        0.035,
        0.935,
        (
            f"Kp = {controller.kp:g}, Ki = {controller.ki:g}, Kd = {controller.kd:g} | "
            f"r = {target:g} rad/s | {limit_text} | "
            f"anti-windup = {'on' if controller.anti_windup else 'off'} | "
            f"metrics over {duration:g} s; speed panels show 0–{x_end:g} s "
            f"(shaded ±2% band, dashed setpoint)"
        ),
        fontsize=8.3,
        color="#4b5563",
    )
    fig.text(
        0.035,
        0.012,
        (
            "Tail = last 10% of each full record. In the metrics CSV, blank settling time = "
            "not inside the ±2% band at the end of the record.\n"
            "Bars are colored by delay; speed lines are colored by Ts. "
            "The ±2% band is shaded; the dashed line is the setpoint."
        ),
        fontsize=7.9,
        color="#4b5563",
    )
    fig.savefig(path, dpi=160, facecolor="white", metadata={"Software": "dc-motor-control-lab"})
    plt.close(fig)
    return path


# ---------------------------------------------------------------------------
# W6：参数摄动热图与典型轨迹
# ---------------------------------------------------------------------------


def _sweep_metric(
    metrics: Mapping[str, StepMetrics],
    key: str,
    result: ClosedLoopResult,
) -> StepMetrics:
    """取预先计算好的指标；调用方没提供时按同一口径补算。"""
    metric = metrics.get(key)
    if metric is None:
        metric = compute_step_metrics(result.t, result.speed, result.setpoint)
    return metric


def _sweep_pair_key(plant_k: float, plant_tau: float) -> tuple[float, float]:
    return (round(float(plant_k), 12), round(float(plant_tau), 12))


def plot_parameter_sweep_heatmaps(
    results: Mapping[str, ClosedLoopResult],
    metrics: Mapping[str, StepMetrics],
    path: str | Path,
) -> Path:
    """画 2×2 参数摄动热图：调节时间、超调、尾窗 p-p 与稳态误差。

    每个格子的数值就是该 ``(K, τ)`` 案例的指标；灰格表示 ``settling_time``
    为 ``None``（8 s 的 ±2% 双样本口径下未稳定，不是发散证明）。
    黑框标出标称点 ``K=20, τ=0.25 s``；非有限值不会被悄悄跳过。
    """
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not results:
        raise ValueError("results 不能为空，无法绘制参数摄动热图")

    by_pair: dict[tuple[float, float], tuple[str, ClosedLoopResult]] = {}
    for key, result in results.items():
        pair = _sweep_pair_key(result.motor.K, result.motor.tau)
        if pair in by_pair:
            raise ValueError(f"参数摄动结果包含重复的 (K, τ) 组合：{pair}")
        by_pair[pair] = (key, result)

    ks = sorted({pair[0] for pair in by_pair})
    taus = sorted({pair[1] for pair in by_pair})
    shape = (len(taus), len(ks))
    values: dict[str, np.ndarray] = {
        "settle": np.full(shape, np.nan),
        "os": np.full(shape, np.nan),
        "tail": np.full(shape, np.nan),
        "sse": np.full(shape, np.nan),
    }
    present: set[tuple[int, int]] = set()
    for i, tau in enumerate(taus):
        for j, plant_k in enumerate(ks):
            found = by_pair.get(_sweep_pair_key(plant_k, tau))
            if found is None:
                continue
            key, result = found
            metric = _sweep_metric(metrics, key, result)
            present.add((i, j))
            if metric.settling_time_s is not None:
                values["settle"][i, j] = float(metric.settling_time_s)
            values["os"][i, j] = float(metric.overshoot_percent)
            values["tail"][i, j] = float(tail_peak_to_peak(result.speed))
            values["sse"][i, j] = float(metric.steady_state_error_rad_s)

    panels = [
        {
            "key": "settle",
            "title": "Settling time (s)",
            "cmap": "Greens",
            "fmt": "{:.3f}",
            "na": "n/a",
            "cbar": "s",
        },
        {
            "key": "os",
            "title": "Peak overshoot (%)",
            "cmap": "Oranges",
            "fmt": "{:.2f}",
            "na": "n/a",
            "cbar": "%",
        },
        {
            "key": "tail",
            "title": "Tail peak-to-peak (rad/s)",
            "cmap": "Purples",
            "fmt": "{:.1f}",
            "na": "n/a",
            "cbar": "rad/s",
        },
        {
            "key": "sse",
            "title": "Steady-state error (rad/s)",
            "cmap": "Blues",
            "fmt": "{:.2f}",
            "na": "n/a",
            "cbar": "rad/s",
        },
    ]

    fig, axes = plt.subplots(2, 2, figsize=(12.6, 9.4))
    fig.patch.set_facecolor("white")
    fig.subplots_adjust(
        left=0.072, right=0.968, top=0.855, bottom=0.135, hspace=0.38, wspace=0.22
    )
    nominal_pair = _sweep_pair_key(NOMINAL_MOTOR.K, NOMINAL_MOTOR.tau)

    for ax, panel in zip(axes.flat, panels):
        ax.set_facecolor("white")
        array = values[panel["key"]]
        finite = array[np.isfinite(array)]
        vmax = float(np.max(finite)) if finite.size else 1.0
        if vmax <= 0.0:
            vmax = 1.0
        cmap = matplotlib.colormaps[panel["cmap"]].with_extremes(bad="#e5e7eb")
        norm = Normalize(vmin=0.0, vmax=vmax)
        masked = np.ma.masked_invalid(array)
        image = ax.imshow(
            masked,
            origin="lower",
            aspect="auto",
            cmap=cmap,
            norm=norm,
            interpolation="nearest",
        )

        ax.set_xticks(range(len(ks)), [f"{plant_k:g}" for plant_k in ks])
        ax.set_yticks(range(len(taus)), [f"{tau:g}" for tau in taus])
        ax.set_xticks(np.arange(-0.5, len(ks), 1.0), minor=True)
        ax.set_yticks(np.arange(-0.5, len(taus), 1.0), minor=True)
        ax.grid(which="minor", color="white", linewidth=1.2)
        ax.tick_params(which="minor", length=0)
        ax.tick_params(axis="both", which="major", labelsize=8.8)
        ax.set_xlabel("Plant gain K ((rad/s)/V)", fontsize=9.2)
        ax.set_ylabel("Plant time constant τ (s)", fontsize=9.2)
        ax.set_title(
            panel["title"],
            loc="left",
            fontsize=11.2,
            fontweight="bold",
            pad=8,
        )

        for i in range(len(taus)):
            for j in range(len(ks)):
                value = array[i, j]
                if np.isfinite(value):
                    label = panel["fmt"].format(value)
                    red, green, blue = cmap(norm(value))[:3]
                    luminance = 0.2126 * red + 0.7152 * green + 0.0722 * blue
                    text_color = "#ffffff" if luminance < 0.55 else "#111827"
                else:
                    label = panel["na"] if (i, j) in present else "–"
                    text_color = "#374151"
                ax.text(
                    j,
                    i,
                    label,
                    ha="center",
                    va="center",
                    fontsize=7.05,
                    fontweight="bold",
                    color=text_color,
                    zorder=4,
                )

        if nominal_pair in by_pair:
            ni = taus.index(nominal_pair[1])
            nj = ks.index(nominal_pair[0])
            for color, width in (("white", 4.4), ("#111827", 2.0)):
                ax.add_patch(
                    Rectangle(
                        (nj - 0.5, ni - 0.5),
                        1.0,
                        1.0,
                        fill=False,
                        edgecolor=color,
                        linewidth=width,
                        zorder=7,
                        clip_on=False,
                    )
                )

        cbar = fig.colorbar(image, ax=ax, fraction=0.047, pad=0.028)
        cbar.ax.tick_params(labelsize=7.8)
        cbar.set_label(panel["cbar"], fontsize=8.4)

    fig.suptitle(
        "Parameter robustness: fixed PID gains under K and τ deviations",
        x=0.032,
        y=0.982,
        ha="left",
        fontsize=14,
        fontweight="bold",
    )
    fig.text(
        0.032,
        0.936,
        (
            "Kp = 1, Ki = 5, Kd = 0.002 | Ts = 0.01 s, delay = 0 | "
            "r = 120 rad/s | ±12 V, anti-windup = on | 8 s | "
            "45 cases (full K × τ grid) | no retuning"
        ),
        fontsize=8.5,
        color="#4b5563",
    )
    fig.text(
        0.032,
        0.024,
        (
            "Black outline = nominal cell (K = 20 (rad/s)/V, τ = 0.25 s). "
            "Grey = settling time n/a (not inside the ±2% band with ≥ 2 consecutive end samples); "
            "n/a is not proof of divergence.\n"
            "Required steady-state voltage r/K: K = 8 needs 15 V > 12 V (cannot reach r); "
            "K = 10 needs exactly 12 V (no headroom). Tail = last 10% (0.8 s). "
            "Cells are annotated with the value shown; color scale starts at zero."
        ),
        fontsize=7.8,
        color="#4b5563",
    )
    fig.savefig(path, dpi=160, facecolor="white", metadata={"Software": "dc-motor-control-lab"})
    plt.close(fig)
    return path


def _parameter_trace_cases(
    results: Mapping[str, ClosedLoopResult],
) -> list[tuple[str, ClosedLoopResult]]:
    """从结果中选 5 个代表案例；自定义小网格缺案例时退回已有案例。"""
    by_pair: dict[tuple[float, float], tuple[str, ClosedLoopResult]] = {}
    for key, result in results.items():
        by_pair[_sweep_pair_key(result.motor.K, result.motor.tau)] = (key, result)
    chosen: list[tuple[float, float]] = []
    for plant_k, plant_tau in PARAMETER_SWEEP_TRACE_CASES:
        pair = _sweep_pair_key(plant_k, plant_tau)
        if pair in by_pair and pair not in chosen:
            chosen.append(pair)
    if not chosen:
        chosen = list(by_pair)[:5]
    else:
        for pair in by_pair:
            if len(chosen) >= len(PARAMETER_SWEEP_TRACE_CASES):
                break
            if pair not in chosen:
                chosen.append(pair)
    return [by_pair[pair] for pair in chosen]


def _trace_case_label(plant_k: float, plant_tau: float) -> str:
    labels = {
        (20.0, 0.25): "Nominal",
        (8.0, 0.25): "Low K (voltage-limited)",
        (20.0, 0.125): "Fast plant",
        (40.0, 0.25): "High K",
        (40.0, 0.125): "Fast + high K",
    }
    prefix = labels.get((round(plant_k, 12), round(plant_tau, 12)))
    base = f"K={plant_k:g}, τ={plant_tau:g} s"
    return f"{prefix}: {base}" if prefix else base


def plot_parameter_sweep_traces(
    results: Mapping[str, ClosedLoopResult],
    metrics: Mapping[str, StepMetrics],
    path: str | Path,
) -> Path:
    """画五类代表案例的 0–2 s 速度轨迹与 7.8–8.0 s 尾部逐拍放大图。

    左列让读者看清启动瞬态；右列用 0.01 s 的原始样本（带点标记）并逐案例
    自动缩放 y 轴，2 拍（0.02 s）周期振荡的交替会在右列显现。右列不是新的
    指标窗口：SSE、尾窗 p-p 与调节时间仍用完整 8 s 记录计算。
    """
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    selected = _parameter_trace_cases(results)
    if not selected:
        raise ValueError("results 不能为空，无法绘制参数摄动轨迹")

    row_count = len(selected)
    fig, axes = plt.subplots(
        row_count,
        2,
        figsize=(12.2, 2.0 + 2.28 * row_count),
        gridspec_kw={"width_ratios": [1.62, 1.0]},
        squeeze=False,
    )
    fig.patch.set_facecolor("white")
    fig.subplots_adjust(
        left=0.072,
        right=0.985,
        top=0.865 if row_count >= 3 else 0.80,
        bottom=0.075,
        hspace=0.62,
        wspace=0.15,
    )

    first = selected[0][1]
    target = float(first.setpoint)
    band_low = target * 0.98
    band_high = target * 1.02

    for row, (key, result) in enumerate(selected):
        left, right = axes[row]
        metric = _sweep_metric(metrics, key, result)
        plant_k = float(result.motor.K)
        plant_tau = float(result.motor.tau)
        color = "#1d4ed8" if row == 0 else "#7c3aed"
        if (plant_k, plant_tau) == (8.0, 0.25):
            color = "#b45309"
        elif (plant_k, plant_tau) == (20.0, 0.25):
            color = "#1d4ed8"

        settle_text = (
            "n/a"
            if metric.settling_time_s is None
            else f"{_optional_seconds(metric.settling_time_s)} s"
        )
        label = _trace_case_label(plant_k, plant_tau)
        for ax in (left, right):
            ax.set_facecolor("white")
            ax.set_axisbelow(True)
            ax.axhspan(band_low, band_high, color="#fde68a", alpha=0.55, linewidth=0, zorder=0)
            ax.axhline(
                target,
                color="#374151",
                linewidth=1.0,
                linestyle=(0, (5, 4)),
                zorder=1,
            )
            ax.grid(True, color="#d1d5db", linewidth=0.6, alpha=0.55, zorder=0)
            ax.spines["top"].set_visible(False)
            ax.spines["right"].set_visible(False)
            ax.tick_params(axis="both", labelsize=8.2)

        # 左列：0–2 s 的全部样本（不抽样）
        left_mask = result.t <= 2.0 + 1e-9
        left.plot(
            result.t[left_mask],
            result.speed[left_mask],
            color=color,
            linewidth=1.55,
            zorder=3,
        )
        left.set_xlim(0.0, 2.0)
        left.set_ylim(0.0, max(128.0, float(np.max(result.speed)) * 1.07))
        left.set_xticks([0.0, 0.5, 1.0, 1.5, 2.0])
        left.set_ylabel("Speed ω (rad/s)", fontsize=8.5)
        left.set_title(
            f"{label} — settle {settle_text}, overshoot {metric.overshoot_percent:.2f}%",
            loc="left",
            fontsize=9.3,
            fontweight="bold",
            pad=6,
        )
        required_voltage = target / plant_k
        if required_voltage > 12.0 + 1e-9:
            left.text(
                0.55,
                0.44,
                f"needs {required_voltage:.1f} V > 12 V\npeak {float(np.max(result.speed)):.1f} rad/s",
                transform=left.transAxes,
                fontsize=8.0,
                color="#92400e",
                ha="center",
                va="center",
                bbox={"boxstyle": "round,pad=0.32", "facecolor": "white", "edgecolor": "#f59e0b", "alpha": 0.9},
                zorder=5,
            )

        # 右列：末 0.2 s，逐拍打点，按案例自动缩放
        tail_mask = result.t >= 7.8 - 1e-9
        tail_t = result.t[tail_mask]
        tail_speed = result.speed[tail_mask]
        tail_count = max(1, int(np.ceil(result.speed.size * 0.1)))
        tail_mean = float(np.mean(result.speed[-tail_count:]))
        tail_pp = tail_peak_to_peak(result.speed)
        right.plot(
            tail_t,
            tail_speed,
            color=color,
            linewidth=1.35,
            marker="o",
            markersize=2.7,
            markerfacecolor="white",
            markeredgewidth=1.0,
            zorder=3,
        )
        span = float(np.max(tail_speed) - np.min(tail_speed))
        pad = max(1.5, 0.35 * span)
        right.set_ylim(float(np.min(tail_speed)) - pad, float(np.max(tail_speed)) + pad)
        right.set_xlim(7.8, 8.0)
        right.set_xticks([7.8, 7.85, 7.9, 7.95, 8.0])
        outside = abs(tail_mean - target) > target * 0.02
        right.set_title(
            f"Tail 7.8–8.0 s: mean {tail_mean:.2f}, p-p {tail_pp:.2f} rad/s",
            loc="left",
            fontsize=8.6,
            fontweight="bold",
            pad=6,
        )
        if outside:
            right.text(
                0.015,
                0.965,
                "outside ±2% band",
                transform=right.transAxes,
                ha="left",
                va="top",
                fontsize=7.3,
                color="#92400e",
                bbox={
                    "boxstyle": "round,pad=0.25",
                    "facecolor": "white",
                    "edgecolor": "#f59e0b",
                    "alpha": 0.9,
                },
                zorder=6,
            )

    for ax in axes[-1]:
        ax.set_xlabel("Time (s)", fontsize=8.8)

    fig.suptitle(
        "Fixed-gain robustness: same PID, different K and τ",
        x=0.032,
        y=0.985,
        ha="left",
        fontsize=14,
        fontweight="bold",
    )
    fig.text(
        0.032,
        0.945,
        (
            "Kp = 1, Ki = 5, Kd = 0.002 | Ts = 0.01 s, delay = 0 | "
            "r = 120 rad/s | ±12 V, anti-windup = on | 8 s | no retuning"
        ),
        fontsize=8.5,
        color="#4b5563",
    )
    fig.text(
        0.032,
        0.018,
        (
            "Left: 0–2 s of each 8 s record (all samples). Right: last 0.2 s, y-axis auto-scaled per case; "
            "markers show every 0.01 s sample — alternating levels reveal a 2-sample (0.02 s) cycle.\n"
            "Shaded band = ±2% around 120 rad/s; dashed = setpoint. K=20, τ=0.125: sampling the last 0.8 s every "
            "0.1 s gives only 120.000 rad/s, yet the full 0.01 s record has SSE 4.94 and tail p-p 9.99. "
            "Metrics use the full 8 s."
        ),
        fontsize=7.7,
        color="#4b5563",
    )
    fig.savefig(path, dpi=160, facecolor="white", metadata={"Software": "dc-motor-control-lab"})
    plt.close(fig)
    return path


_SENSOR_COLORS: dict[str, str] = {"PI": "#2563eb", "PID": "#d97706"}


def _sensor_controller_order(experiment: SensorExperimentResult) -> list[str]:
    order: list[str] = []
    for case in experiment.cases:
        if case.controller not in order:
            order.append(case.controller)
    return order


def _sensor_color(controller: str, index: int) -> str:
    return _SENSOR_COLORS.get(controller, ["#2563eb", "#d97706", "#059669", "#dc2626"][index % 4])


def _sensor_case_by(
    experiment: SensorExperimentResult,
    *,
    family: str,
    controller: str,
    noise_std: float | None = None,
    encoder_counts: int | None = None,
) -> SensorCaseResult | None:
    for case in experiment.cases:
        if case.family != family or case.controller != controller:
            continue
        if family == "noise":
            if noise_std is not None and abs(case.noise_std_rad_s - noise_std) < 1e-12:
                return case
        elif encoder_counts is not None and case.encoder_counts_per_rev == encoder_counts:
            return case
    return None


def _sensor_trace_selection(experiment: SensorExperimentResult) -> tuple[float, int]:
    """选临近 σ=1 rad/s 与 128 counts 的案例；自定义网格没有目标时取最近值。"""
    noise_levels = sorted(
        {case.noise_std_rad_s for case in experiment.cases if case.family == "noise"}
    )
    count_levels = sorted(
        {
            case.encoder_counts_per_rev
            for case in experiment.cases
            if case.family == "quantization" and case.encoder_counts_per_rev is not None
        }
    )
    if not noise_levels:
        raise ValueError("实验中没有 noise 案例，无法绘制噪声轨迹")
    if not count_levels:
        raise ValueError("实验中没有 quantization 案例，无法绘制量化轨迹")
    positive_noise = [value for value in noise_levels if value > 0.0]
    noise = (
        min(positive_noise, key=lambda value: abs(value - 1.0))
        if positive_noise
        else noise_levels[0]
    )
    counts = min(count_levels, key=lambda value: abs(value - 128))
    return float(noise), int(counts)


def plot_noise_quantization_summary(
    experiment: SensorExperimentResult,
    path: str | Path,
) -> Path:
    """画噪声与量化对 PI/PID 尾窗性能的影响：均值、1 SD 与电压抖动。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not experiment.cases:
        raise ValueError("experiment.cases 不能为空")
    controllers = _sensor_controller_order(experiment)
    kd_by_controller = {
        case.controller: case.kd for case in experiment.cases
    }

    fig, axes = plt.subplots(2, 2, figsize=(12.4, 8.8))
    fig.patch.set_facecolor("white")
    fig.subplots_adjust(
        left=0.075, right=0.975, top=0.845, bottom=0.165, hspace=0.46, wspace=0.24
    )
    for ax in axes.flat:
        ax.set_facecolor("white")
        ax.grid(True, color="#d1d5db", linewidth=0.6, alpha=0.7)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)

    def _plot_noise(ax: plt.Axes, metric: str, ylabel: str, title: str) -> None:
        noise_cases = [case for case in experiment.cases if case.family == "noise"]
        for index, controller in enumerate(controllers):
            series = sorted(
                [case for case in noise_cases if case.controller == controller],
                key=lambda case: case.noise_std_rad_s,
            )
            x = [case.noise_std_rad_s for case in series]
            y = [case.mean[metric] if case.mean[metric] is not None else np.nan for case in series]
            err = [case.sd[metric] if case.sd[metric] is not None else 0.0 for case in series]
            ax.errorbar(
                x,
                y,
                yerr=err,
                marker="o",
                markersize=5.0,
                linewidth=1.9,
                capsize=3.0,
                color=_sensor_color(controller, index),
                label=f"{controller} (Kd={kd_by_controller[controller]:g})",
            )
        ax.set_xlabel("Measurement noise σ (rad/s)", fontsize=9.2)
        ax.set_ylabel(ylabel, fontsize=9.2)
        ax.set_title(title, loc="left", fontsize=11.0, fontweight="bold", pad=8)
        ax.set_ylim(bottom=0.0)
        ax.legend(loc="upper left", frameon=False, fontsize=8.2)

    def _plot_quant(ax: plt.Axes, metric: str, ylabel: str, title: str) -> None:
        quant_cases = [
            case
            for case in experiment.cases
            if case.family == "quantization" and case.encoder_counts_per_rev is not None
        ]
        counts = sorted({int(case.encoder_counts_per_rev) for case in quant_cases})
        for index, controller in enumerate(controllers):
            series = sorted(
                [case for case in quant_cases if case.controller == controller],
                key=lambda case: -int(case.encoder_counts_per_rev),
            )
            x = [int(case.encoder_counts_per_rev) for case in series]
            y = [case.mean[metric] if case.mean[metric] is not None else np.nan for case in series]
            ax.plot(
                x,
                y,
                marker="o",
                markersize=5.2,
                linewidth=1.9,
                color=_sensor_color(controller, index),
                label=f"{controller} (Kd={kd_by_controller[controller]:g})",
            )
        ax.set_xscale("log")
        ax.set_xlim(max(counts) * 1.22, min(counts) / 1.22)
        ax.set_xticks(counts)
        ax.set_xticklabels([str(value) for value in counts])
        ax.minorticks_off()
        ax.set_xlabel("Encoder counts per revolution (log scale; coarser →)", fontsize=9.2)
        ax.set_ylabel(ylabel, fontsize=9.2)
        ax.set_title(title, loc="left", fontsize=11.0, fontweight="bold", pad=8)
        ax.set_ylim(bottom=0.0)
        ax.legend(loc="upper left", frameon=False, fontsize=8.2)

    _plot_noise(
        axes[0, 0],
        "tail_speed_std_rad_s",
        "Tail speed std (rad/s)",
        "Noise: true-speed tail ripple",
    )
    _plot_noise(
        axes[0, 1],
        "tail_voltage_step_rms_V",
        "Tail Δu RMS (V per control step)",
        "Noise: applied-voltage chatter",
    )
    _plot_quant(
        axes[1, 0],
        "tail_peak_to_peak_rad_s",
        "Tail speed peak-to-peak (rad/s)",
        "Quantization: tail speed peak-to-peak",
    )
    _plot_quant(
        axes[1, 1],
        "tail_voltage_step_rms_V",
        "Tail Δu RMS (V per control step)",
        "Quantization: applied-voltage chatter",
    )

    noise_reps = next(
        (case.n_replicates for case in experiment.cases if case.family == "noise"), 0
    )
    seed_first = next(
        (case.seed_first for case in experiment.cases if case.family == "noise"), None
    )
    seed_last = next(
        (case.seed_last for case in experiment.cases if case.family == "noise"), None
    )
    fig.suptitle(
        "Sensor non-idealities: measurement noise and encoder quantization (PI vs PID)",
        x=0.032,
        y=0.982,
        ha="left",
        fontsize=14,
        fontweight="bold",
    )
    fig.text(
        0.032,
        0.936,
        (
            "Kp = 1, Ki = 5 | Ts = 0.01 s, delay = 0 | r = 120 rad/s | ±12 V, anti-windup = on | "
            "8 s, no load | no retuning. True speed is noise-free; sensor effects enter only "
            "the controller measurement."
        ),
        fontsize=8.4,
        color="#4b5563",
    )
    fig.text(
        0.032,
        0.053,
        (
            f"Noise panels: mean ± 1 SD over {noise_reps} paired seeds "
            f"({seed_first}–{seed_last}); quantization panels: one deterministic run per point. "
            "Tail = last 10% (0.8 s)."
        ),
        fontsize=7.9,
        color="#4b5563",
    )
    fig.text(
        0.032,
        0.031,
        (
            "Applied-voltage tail excludes the duplicated final sample; Δu RMS = sqrt(mean(diff(u_tail)^2)). "
            "Quantization step Δω = 2π/(counts·Ts) rad/s."
        ),
        fontsize=7.9,
        color="#4b5563",
    )
    fig.text(
        0.032,
        0.010,
        (
            "Coarse-grid speed p-p can be dominated by a few late samples; "
            "read n_settled / settling success alongside mean settling time."
        ),
        fontsize=7.9,
        color="#4b5563",
    )
    fig.savefig(path, dpi=160, facecolor="white", metadata={"Software": "dc-motor-control-lab"})
    plt.close(fig)
    return path


def plot_noise_quantization_traces(
    experiment: SensorExperimentResult,
    path: str | Path,
) -> Path:
    """画 σ=1 rad/s 与 128 counts 的尾窗轨迹，直观看到 D 放大的测量抖动。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not experiment.cases:
        raise ValueError("experiment.cases 不能为空")
    noise_level, counts = _sensor_trace_selection(experiment)
    controllers = _sensor_controller_order(experiment)
    noise_cases = {
        controller: case
        for controller in controllers
        if (case := _sensor_case_by(
            experiment, family="noise", controller=controller, noise_std=noise_level
        ))
        is not None
    }
    quant_cases = {
        controller: case
        for controller in controllers
        if (case := _sensor_case_by(
            experiment, family="quantization", controller=controller, encoder_counts=counts
        ))
        is not None
    }
    if not noise_cases or not quant_cases:
        raise ValueError("缺少用于轨迹图的噪声或量化案例")

    fig, axes = plt.subplots(2, 2, figsize=(12.4, 7.7))
    fig.patch.set_facecolor("white")
    fig.subplots_adjust(
        left=0.072, right=0.975, top=0.845, bottom=0.155, hspace=0.44, wspace=0.20
    )
    for ax in axes.flat:
        ax.set_facecolor("white")
        ax.grid(True, color="#d1d5db", linewidth=0.6, alpha=0.7)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)

    rows = [
        (
            "noise",
            noise_cases,
            min(0.2, float(next(iter(noise_cases.values())).trace.t[-1])),
            f"Noise σ = {noise_level:g} rad/s — last 0.2 s (seed {next(iter(noise_cases.values())).trace_seed})",
        ),
        (
            "quantization",
            quant_cases,
            min(0.8, float(next(iter(quant_cases.values())).trace.t[-1])),
            f"Encoder {counts} counts/rev (Δω = "
            f"{sensor_quantization_step(counts, next(iter(quant_cases.values())).trace.dt):.3f} rad/s) — last 0.8 s",
        ),
    ]
    for row_index, (family, by_controller, window, row_title) in enumerate(rows):
        ax_speed = axes[row_index, 0]
        ax_voltage = axes[row_index, 1]
        some = next(iter(by_controller.values()))
        t_end = float(some.trace.t[-1])
        start = max(0.0, t_end - window)
        for index, controller in enumerate(controllers):
            case = by_controller.get(controller)
            if case is None:
                continue
            trace = case.trace
            mask = trace.t >= start - 1e-12
            color = _sensor_color(controller, index)
            label = f"{controller} (Kd={case.kd:g})"
            ax_speed.plot(
                trace.t[mask],
                trace.speed[mask],
                color=color,
                linewidth=1.6,
                marker="." if family == "noise" else None,
                markersize=3.0 if family == "noise" else None,
                label=label,
            )
            ax_voltage.step(
                trace.t[mask],
                trace.voltage[mask],
                where="post",
                color=color,
                linewidth=1.35,
                label=label,
            )
        ax_speed.axhline(
            some.trace.setpoint,
            color="#374151",
            linestyle="--",
            linewidth=1.0,
            zorder=1,
        )
        ax_voltage.axhline(0.0, color="#9ca3af", linewidth=0.8, zorder=1)
        ax_speed.set_xlim(start, t_end)
        ax_voltage.set_xlim(start, t_end)
        ax_speed.margins(y=0.10)
        ax_voltage.margins(y=0.10)
        for ax in (ax_speed, ax_voltage):
            low, high = ax.get_ylim()
            ax.set_ylim(low, high + 0.27 * (high - low))
        ax_speed.set_ylabel("True speed ω (rad/s)", fontsize=9.0)
        ax_voltage.set_ylabel("Applied voltage u (V)", fontsize=9.0)
        ax_speed.set_xlabel("Time (s)", fontsize=8.8)
        ax_voltage.set_xlabel("Time (s)", fontsize=8.8)
        ax_speed.set_title(
            f"{row_title}\ntrue speed",
            loc="left",
            fontsize=10.8,
            fontweight="bold",
            pad=7,
        )
        ax_voltage.set_title(
            f"{row_title}\napplied voltage",
            loc="left",
            fontsize=10.8,
            fontweight="bold",
            pad=7,
        )
        ax_speed.legend(
            loc="upper left",
            frameon=True,
            facecolor="white",
            edgecolor="#e5e7eb",
            framealpha=0.94,
            fontsize=7.8,
        )
        ax_voltage.legend(
            loc="upper left",
            frameon=True,
            facecolor="white",
            edgecolor="#e5e7eb",
            framealpha=0.94,
            fontsize=7.8,
        )

    fig.suptitle(
        "What derivative action does to noisy measurements: tail traces",
        x=0.032,
        y=0.982,
        ha="left",
        fontsize=14,
        fontweight="bold",
    )
    fig.text(
        0.032,
        0.948,
        (
            "Kp = 1, Ki = 5, Kd = 0.002 only in PID | Ts = 0.01 s | r = 120 rad/s | "
            "±12 V, anti-windup = on | 8 s, no load."
        ),
        fontsize=8.2,
        color="#4b5563",
    )
    fig.text(
        0.032,
        0.917,
        (
            "Noise/quantization enters only the controller measurement; "
            "the plotted speed is the true, noise-free plant speed."
        ),
        fontsize=8.2,
        color="#4b5563",
    )
    fig.text(
        0.032,
        0.040,
        (
            "Top: last 0.2 s under Gaussian measurement noise σ = 1 rad/s (first seed 20261229; "
            "summary averages 30 paired seeds). Bottom: last 0.8 s at 128 counts/rev."
        ),
        fontsize=7.7,
        color="#4b5563",
    )
    fig.text(
        0.032,
        0.014,
        (
            "Applied voltage is limited to ±12 V and held over each 0.01 s interval. "
            "D amplifies sample-to-sample measurement changes into extra voltage steps; "
            "coarse quantization can also delay/fragment settling (see metrics CSV)."
        ),
        fontsize=7.7,
        color="#4b5563",
    )
    fig.savefig(path, dpi=160, facecolor="white", metadata={"Software": "dc-motor-control-lab"})
    plt.close(fig)
    return path
