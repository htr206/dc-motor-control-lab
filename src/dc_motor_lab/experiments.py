"""可复现的实验：开环阶跃，以及闭环 P/PI/PID 对比的数据生成与 CSV 输出。"""

from __future__ import annotations

import csv
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping

import numpy as np
from numpy.typing import NDArray

from .closed_loop import ClosedLoopResult, simulate_closed_loop
from .control import PIDController
from .metrics import StepMetrics, compute_step_metrics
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


@dataclass(frozen=True)
class ControllerSpec:
    """P/PI/PID 对比中的一个控制器配置。"""

    name: str
    kp: float
    ki: float
    kd: float


# 对比时固定 Kp、Ki，只改变是否有积分和微分作用；Ts 与限幅条件由实验参数给出。
CONTROLLER_SPECS: tuple[ControllerSpec, ...] = (
    ControllerSpec(name="P", kp=1.0, ki=0.0, kd=0.0),
    ControllerSpec(name="PI", kp=1.0, ki=5.0, kd=0.0),
    ControllerSpec(name="PID", kp=1.0, ki=5.0, kd=0.002),
)


def simulate_controller_comparison(
    *,
    setpoint: float = 120.0,
    duration: float = 4.0,
    dt: float = 0.01,
    output_limit: float | None = 12.0,
    anti_windup: bool = True,
) -> dict[str, ClosedLoopResult]:
    """在相同给定、采样周期和限幅条件下运行 P/PI/PID 三组阶跃。

    返回按 P、PI、PID 顺序排列的字典。默认条件为：给定 120 rad/s、
    Ts = 0.01 s、限幅 ±12 V、anti-windup 开启。``output_limit=None`` 可做
    无限幅对照，但不应被当作真实电机条件。
    """
    results: dict[str, ClosedLoopResult] = {}
    for spec in CONTROLLER_SPECS:
        controller = PIDController(
            kp=spec.kp,
            ki=spec.ki,
            kd=spec.kd,
            dt=dt,
            output_limit=output_limit,
            anti_windup=anti_windup,
        )
        results[spec.name] = simulate_closed_loop(
            controller,
            setpoint=setpoint,
            duration=duration,
        )
    return results


def write_closed_loop_csv(result: ClosedLoopResult, path: str | Path) -> Path:
    """把闭环轨迹写成带单位的 CSV。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    data = np.column_stack(
        [
            result.t,
            np.full_like(result.t, result.setpoint),
            result.speed,
            result.speed_rpm,
            result.voltage,
            result.voltage_unsaturated,
            result.load_torque,
        ]
    )
    np.savetxt(
        path,
        data,
        delimiter=",",
        header=(
            "time_s,setpoint_rad_s,speed_rad_s,speed_rpm,"
            "voltage_V,voltage_unsaturated_V,load_torque_Nm"
        ),
        comments="",
        fmt=["%.6f", "%.6f", "%.10f", "%.6f", "%.6f", "%.6f", "%.6f"],
    )
    return path


def _format_metric(value: float | None, digits: int = 6) -> str:
    if value is None:
        return ""
    return f"{value:.{digits}f}"


def write_controller_metrics_csv(
    results: Mapping[str, ClosedLoopResult],
    path: str | Path,
) -> Path:
    """写出 P/PI/PID 指标表；无法定义的值（如 P 的调节时间）留空。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "controller",
        "kp",
        "ki",
        "kd",
        "ts_s",
        "voltage_limit_V",
        "anti_windup",
        "rise_time_s",
        "overshoot_percent",
        "settling_time_s",
        "steady_state_error_rad_s",
        "steady_state_error_percent",
    ]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for name, result in results.items():
            metrics: StepMetrics = compute_step_metrics(
                result.t, result.speed, result.setpoint
            )
            controller = result.controller
            writer.writerow(
                {
                    "controller": name,
                    "kp": f"{controller.kp:g}",
                    "ki": f"{controller.ki:g}",
                    "kd": f"{controller.kd:g}",
                    "ts_s": f"{result.dt:g}",
                    "voltage_limit_V": (
                        "" if controller.output_limit is None else f"{controller.output_limit:g}"
                    ),
                    "anti_windup": str(controller.anti_windup),
                    "rise_time_s": _format_metric(metrics.rise_time_s),
                    "overshoot_percent": f"{metrics.overshoot_percent:.6f}",
                    "settling_time_s": _format_metric(metrics.settling_time_s),
                    "steady_state_error_rad_s": f"{metrics.steady_state_error_rad_s:.6f}",
                    "steady_state_error_percent": f"{metrics.steady_state_error_percent:.6f}",
                }
            )
    return path
