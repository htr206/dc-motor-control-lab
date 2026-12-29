"""可复现的开环阶跃实验：数据生成与 CSV 输出。"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

from .model import (
    NOMINAL_MOTOR,
    FirstOrderMotor,
    rad_per_s_to_rpm,
)


@dataclass(frozen=True)
class OpenLoopResult:
    """一次开环阶跃仿真的结果。"""

    motor: FirstOrderMotor
    voltage: float
    t: NDArray[np.float64]
    omega: NDArray[np.float64]

    @property
    def speed_rpm(self) -> NDArray[np.float64]:
        return np.asarray(rad_per_s_to_rpm(self.omega), dtype=float)

    @property
    def steady_state_speed(self) -> float:
        """无负载时的理论稳态转速 K·u（rad/s）。"""
        return float(self.motor.steady_state_speed(self.voltage))

    @property
    def speed_at_tau(self) -> float:
        """t = τ 时的理论转速（rad/s）。"""
        t_tau = np.array([self.motor.tau])
        return float(self.motor.step_response(t_tau, voltage=self.voltage)[0])


def time_grid(duration: float, dt: float) -> NDArray[np.float64]:
    """生成包含 0 和 duration 的等间隔时间网格。

    步数用四舍五入后的整数确定，因此实际步长与 dt 的差异只来自
    浮点舍入；对于需要精确 ZOH 离散递推的实验，应直接使用
    ``motor.discrete_step`` 的同一 dt，而不是依赖本网格的浮点间隔。
    """
    duration = float(duration)
    dt = float(dt)
    if not math.isfinite(duration) or duration <= 0.0:
        raise ValueError(f"duration 必须是有限的正数，收到 {duration!r}")
    if not math.isfinite(dt) or dt <= 0.0:
        raise ValueError(f"dt 必须是有限的正数，收到 {dt!r}")
    steps = int(round(duration / dt))
    if steps < 1:
        raise ValueError("duration 至少要有一个 dt 那么长")
    return np.linspace(0.0, duration, steps + 1, dtype=float)


def simulate_open_loop_step(
    *,
    motor: FirstOrderMotor = NOMINAL_MOTOR,
    voltage: float = 6.0,
    duration: float | None = None,
    dt: float = 0.001,
) -> OpenLoopResult:
    """用解析解计算零初始转速下的一阶开环电压阶跃响应。

    默认用 u=6 V、时长 6τ=1.5 s、步长 1 ms。电压必须位于 ±u_max 内；
    本实验不经过控制器，所以由调用者先保证限幅条件。
    """
    if duration is None:
        duration = 6.0 * motor.tau
    voltage = float(voltage)
    if not math.isfinite(voltage):
        raise ValueError(f"voltage 必须是有限数，收到 {voltage!r}")
    if abs(voltage) > motor.u_max + 1e-12:
        raise ValueError(
            f"voltage={voltage:g} V 超出 ±{motor.u_max:g} V 的电压限幅；"
            "开环实验也要求输入在允许范围内"
        )

    t = time_grid(duration, dt)
    omega = motor.step_response(t, voltage=voltage)
    return OpenLoopResult(motor=motor, voltage=voltage, t=t, omega=omega)


def write_open_loop_csv(result: OpenLoopResult, path: str | Path) -> Path:
    """把开环阶跃结果写成带单位的 CSV（step 为固定电压）。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    data = np.column_stack(
        [
            result.t,
            np.full_like(result.t, result.voltage),
            result.omega,
            result.speed_rpm,
        ]
    )
    np.savetxt(
        path,
        data,
        delimiter=",",
        header="time_s,voltage_V,speed_rad_s,speed_rpm",
        comments="",
        fmt=["%.6f", "%.6f", "%.10f", "%.6f"],
    )
    return path
