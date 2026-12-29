"""把实验结果画成可以放进 README 的图。"""

from __future__ import annotations

from pathlib import Path
from typing import Mapping

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np

from .closed_loop import ClosedLoopResult
from .experiments import (
    ANTI_WINDUP_LABELS,
    OpenLoopResult,
    load_step_info,
    saturated_time_s,
)
from .metrics import DisturbanceMetrics, StepMetrics, tail_peak_to_peak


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
