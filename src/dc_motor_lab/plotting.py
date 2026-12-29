"""把实验结果画成可以放进 README 的图。"""

from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np

from .experiments import OpenLoopResult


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
