"""可复现的实验：开环阶跃、P/PI/PID 对比、限幅/anti-windup、负载扰动、数字实现与参数摄动。

所有实验都输出带单位的 CSV，并在 :mod:`dc_motor_lab.plotting` 中生成对应图。
"""

from __future__ import annotations

import csv
import math
import numbers
from dataclasses import dataclass
from pathlib import Path
from typing import Mapping

import numpy as np
from numpy.typing import NDArray

from .closed_loop import ClosedLoopResult, simulate_closed_loop
from .control import PIDController
from .metrics import (
    DEFAULT_TAIL_FRACTION,
    DisturbanceMetrics,
    StepMetrics,
    compute_disturbance_metrics,
    compute_step_metrics,
    tail_peak_to_peak,
)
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


@dataclass(frozen=True)
class AntiWindupCase:
    """限幅/anti-windup 对照中的一个案例。"""

    key: str
    label: str
    output_limit: float | None
    anti_windup: bool | None


# 无限幅参考是理想对照，并非真实电机条件；限幅案例才施加 ±12 V。
ANTI_WINDUP_CASES: tuple[AntiWindupCase, ...] = (
    AntiWindupCase("unlimited", "No voltage limit (ideal reference)", None, None),
    AntiWindupCase("limited_no_aw", "Limit ±12 V, anti-windup off", 12.0, False),
    AntiWindupCase("limited_aw", "Limit ±12 V, anti-windup on", 12.0, True),
)
ANTI_WINDUP_LABELS: dict[str, str] = {case.key: case.label for case in ANTI_WINDUP_CASES}


def simulate_anti_windup_comparison(
    *,
    setpoint: float = 120.0,
    duration: float = 4.0,
    dt: float = 0.01,
    kp: float = 1.0,
    ki: float = 5.0,
    kd: float = 0.002,
) -> dict[str, ClosedLoopResult]:
    """用同一组 PID 增益对比无限幅参考、限幅关 AW、限幅开 AW。

    - ``unlimited``：不给电压限幅（anti-windup 不参与），作为理想参考；
    - ``limited_no_aw``：施加 ±12 V 限幅并关闭 anti-windup；
    - ``limited_aw``：施加 ±12 V 限幅并开启条件积分 anti-windup。

    默认增益与 P/PI/PID 对比中的 PID 相同（Kp=1、Ki=5、Kd=0.002），
    给定 120 rad/s、Ts=0.01 s，便于把差异归因于限幅与 anti-windup。
    """
    results: dict[str, ClosedLoopResult] = {}
    for case in ANTI_WINDUP_CASES:
        # 无限幅时 AW 永远不会触发；用 True 仅表示该参考不关闭任何保护。
        anti_windup = True if case.output_limit is None else bool(case.anti_windup)
        controller = PIDController(
            kp=kp,
            ki=ki,
            kd=kd,
            dt=dt,
            output_limit=case.output_limit,
            anti_windup=anti_windup,
        )
        results[case.key] = simulate_closed_loop(
            controller,
            setpoint=setpoint,
            duration=duration,
        )
    return results


def saturated_time_s(result: ClosedLoopResult) -> float:
    """控制器限幅前需求超出输出限幅的累计时长（按实际施加区间计），单位 s。"""
    limit = result.controller.output_limit
    if limit is None:
        return 0.0
    # 最后一个样本只是复制前一区间，不重复计时。
    over = np.abs(result.voltage_unsaturated[:-1]) > limit + 1e-12
    return float(np.count_nonzero(over) * result.dt)


def write_anti_windup_metrics_csv(
    results: Mapping[str, ClosedLoopResult],
    path: str | Path,
) -> Path:
    """写出限幅/anti-windup 对照指标；无压限案例的限幅与 AW 栏留空。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    cases = {case.key: case for case in ANTI_WINDUP_CASES}
    fieldnames = [
        "case",
        "kp",
        "ki",
        "kd",
        "ts_s",
        "setpoint_rad_s",
        "voltage_limit_V",
        "anti_windup",
        "rise_time_s",
        "overshoot_percent",
        "settling_time_s",
        "steady_state_error_rad_s",
        "steady_state_error_percent",
        "peak_speed_rad_s",
        "peak_voltage_demand_V",
        "peak_applied_voltage_V",
        "saturated_time_s",
    ]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for key, result in results.items():
            metrics: StepMetrics = compute_step_metrics(
                result.t, result.speed, result.setpoint
            )
            controller = result.controller
            case = cases.get(key)
            anti_windup = (
                case.anti_windup
                if case is not None
                else bool(controller.anti_windup)
            )
            writer.writerow(
                {
                    "case": key,
                    "kp": f"{controller.kp:g}",
                    "ki": f"{controller.ki:g}",
                    "kd": f"{controller.kd:g}",
                    "ts_s": f"{result.dt:g}",
                    "setpoint_rad_s": f"{result.setpoint:g}",
                    "voltage_limit_V": (
                        ""
                        if controller.output_limit is None
                        else f"{controller.output_limit:g}"
                    ),
                    "anti_windup": "" if anti_windup is None else str(anti_windup),
                    "rise_time_s": _format_metric(metrics.rise_time_s),
                    "overshoot_percent": f"{metrics.overshoot_percent:.6f}",
                    "settling_time_s": _format_metric(metrics.settling_time_s),
                    "steady_state_error_rad_s": f"{metrics.steady_state_error_rad_s:.6f}",
                    "steady_state_error_percent": f"{metrics.steady_state_error_percent:.6f}",
                    "peak_speed_rad_s": f"{float(np.max(result.speed)):.6f}",
                    "peak_voltage_demand_V": (
                        f"{float(np.max(np.abs(result.voltage_unsaturated))):.6f}"
                    ),
                    "peak_applied_voltage_V": (
                        f"{float(np.max(np.abs(result.voltage))):.6f}"
                    ),
                    "saturated_time_s": f"{saturated_time_s(result):.6f}",
                }
            )
    return path


LOAD_STEP_TIME_S = 2.0
LOAD_STEP_TORQUE_NM = 0.4
LOAD_DURATION_S = 5.0


def simulate_load_disturbance_comparison(
    *,
    setpoint: float = 120.0,
    duration: float = LOAD_DURATION_S,
    dt: float = 0.01,
    load_step_time: float = LOAD_STEP_TIME_S,
    load_step_torque: float = LOAD_STEP_TORQUE_NM,
    output_limit: float | None = 12.0,
    anti_windup: bool = True,
) -> dict[str, ClosedLoopResult]:
    """在稳态附近施加负载转矩阶跃，对比 P、PI、PID 的扰动恢复。

    默认：r=120 rad/s、Ts=0.01 s、5 s 仿真，t=2.0 s 起额外施加 0.4 N·m
    负载；限幅 ±12 V、anti-windup 开启。负载阶跃必须发生在仿真结束之前。
    """
    duration = float(duration)
    load_step_time = float(load_step_time)
    if not math.isfinite(load_step_time) or not 0.0 <= load_step_time < duration:
        raise ValueError(
            f"load_step_time 必须位于 [0, {duration:g}) s 内，收到 {load_step_time!r}"
        )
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
            load_step_time=load_step_time,
            load_step_torque=load_step_torque,
        )
    return results


def load_step_info(result: ClosedLoopResult) -> tuple[float, float]:
    """从轨迹中找出第一个负载阶跃的 (发生时刻 s, 阶跃幅值 N·m)。"""
    load = result.load_torque
    changed = np.flatnonzero(np.abs(np.diff(load)) > 1e-12)
    if changed.size == 0:
        raise ValueError("轨迹中没有负载阶跃")
    index = int(changed[0]) + 1
    return float(result.t[index]), float(load[index] - load[0])


def write_load_disturbance_metrics_csv(
    results: Mapping[str, ClosedLoopResult],
    path: str | Path,
) -> Path:
    """写出负载扰动指标；无法恢复（如 P）的恢复时间留空，不填 0。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "controller",
        "kp",
        "ki",
        "kd",
        "ts_s",
        "setpoint_rad_s",
        "voltage_limit_V",
        "anti_windup",
        "load_step_time_s",
        "load_step_torque_Nm",
        "max_drop_rad_s",
        "max_drop_percent",
        "recovery_time_s",
        "steady_state_error_rad_s",
        "steady_state_error_percent",
    ]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for name, result in results.items():
            step_time, step_torque = load_step_info(result)
            metrics: DisturbanceMetrics = compute_disturbance_metrics(
                result.t,
                result.speed,
                result.setpoint,
                t_disturbance=step_time,
            )
            controller = result.controller
            writer.writerow(
                {
                    "controller": name,
                    "kp": f"{controller.kp:g}",
                    "ki": f"{controller.ki:g}",
                    "kd": f"{controller.kd:g}",
                    "ts_s": f"{result.dt:g}",
                    "setpoint_rad_s": f"{result.setpoint:g}",
                    "voltage_limit_V": (
                        ""
                        if controller.output_limit is None
                        else f"{controller.output_limit:g}"
                    ),
                    "anti_windup": str(controller.anti_windup),
                    "load_step_time_s": f"{step_time:g}",
                    "load_step_torque_Nm": f"{step_torque:g}",
                    "max_drop_rad_s": f"{metrics.max_drop_rad_s:.6f}",
                    "max_drop_percent": (
                        f"{100.0 * metrics.max_drop_rad_s / result.setpoint:.6f}"
                    ),
                    "recovery_time_s": _format_metric(metrics.recovery_time_s),
                    "steady_state_error_rad_s": f"{metrics.steady_state_error_rad_s:.9f}",
                    "steady_state_error_percent": f"{metrics.steady_state_error_percent:.9f}",
                }
            )
    return path


def write_load_disturbance_traces_csv(
    results: Mapping[str, ClosedLoopResult],
    path: str | Path,
) -> Path:
    """把所有控制器在负载阶跃实验中的完整轨迹写成一张长表。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    header = [
        "controller",
        "time_s",
        "setpoint_rad_s",
        "speed_rad_s",
        "speed_rpm",
        "voltage_V",
        "voltage_unsaturated_V",
        "load_torque_Nm",
    ]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(header)
        for name, result in results.items():
            for k in range(result.t.size):
                writer.writerow(
                    [
                        name,
                        f"{result.t[k]:.6f}",
                        f"{result.setpoint:.6f}",
                        f"{result.speed[k]:.10f}",
                        f"{result.speed_rpm[k]:.6f}",
                        f"{result.voltage[k]:.6f}",
                        f"{result.voltage_unsaturated[k]:.6f}",
                        f"{result.load_torque[k]:.6f}",
                    ]
                )
    return path


# ---------------------------------------------------------------------------
# W5：数字实现——采样周期与一拍测量延迟
# ---------------------------------------------------------------------------

# 同一组数值整定增益（Kp=1、Ki=5、Kd=0.002）下比较不同采样周期。
# 每个案例的 PIDController 使用该案例的 dt；没有按 Ts 重新整定。
# 8 s 是下面所有 Ts 的整数倍，指标统一在完整 8 s 记录上计算。
SAMPLING_DELAY_PERIODS: tuple[float, ...] = (0.01, 0.02, 0.025, 0.05, 0.1)
SAMPLING_DELAY_STEPS: tuple[int, ...] = (0, 1)
SAMPLING_DELAY_DURATION: float = 8.0


def sampling_delay_case_key(
    sampling_period_s: float,
    measurement_delay_steps: int,
) -> str:
    """采样/延迟案例的稳定标识，例如 ``ts_0.01_delay_1``。"""
    return f"ts_{sampling_period_s:g}_delay_{measurement_delay_steps}"


def simulate_sampling_delay_comparison(
    *,
    setpoint: float = 120.0,
    duration: float = SAMPLING_DELAY_DURATION,
    sampling_periods: tuple[float, ...] = SAMPLING_DELAY_PERIODS,
    delay_steps: tuple[int, ...] = SAMPLING_DELAY_STEPS,
    kp: float = 1.0,
    ki: float = 5.0,
    kd: float = 0.002,
) -> dict[str, ClosedLoopResult]:
    """在相同 PID 增益、±12 V 限幅和 anti-windup 开启下比较采样周期与测量延迟。

    默认网格为 ``Ts ∈ {0.01, 0.02, 0.025, 0.05, 0.1} s``、
    ``delay ∈ {0, 1}`` 拍，共 10 个案例，全部运行 8 s，初始转速为 0。
    ``delay_steps=d`` 表示第 k 拍控制器读取 ``speed[max(0, k-d)]``，因此
    “一拍延迟”的实际时长等于该案例的 Ts；默认 ``d=0`` 时即 W2–W4 的
    逐拍闭环模型。

    返回顺序为先 ``d=0`` 的全部 Ts，再 ``d=1`` 的全部 Ts（按传入顺序）。
    所有案例共用同一组 ``kp/ki/kd``；``duration`` 必须是每个 Ts 的整数倍。
    """
    periods = tuple(float(dt) for dt in sampling_periods)
    if not periods:
        raise ValueError("sampling_periods 不能为空")
    if len(set(periods)) != len(periods):
        raise ValueError("sampling_periods 不能包含重复值")

    duration = float(duration)
    if not math.isfinite(duration) or duration <= 0.0:
        raise ValueError(f"duration 必须是有限的正数，收到 {duration!r}")
    for dt in periods:
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError(f"sampling_periods 必须由有限正数组成，收到 {dt!r}")
        steps = int(round(duration / dt))
        if steps < 1 or abs(steps * dt - duration) > 1e-9 * max(1.0, duration):
            raise ValueError(
                f"duration={duration:g} s 必须是每个采样周期的整数倍；"
                f"Ts={dt:g} s 不满足（请选公共的整倍数时长）"
            )

    delays: list[int] = []
    for value in delay_steps:
        if (
            isinstance(value, bool)
            or not isinstance(value, numbers.Integral)
            or int(value) < 0
        ):
            raise ValueError(
                f"delay_steps 必须由非负整数组成，收到 {value!r}"
            )
        delays.append(int(value))
    if not delays:
        raise ValueError("delay_steps 不能为空")
    if len(set(delays)) != len(delays):
        raise ValueError("delay_steps 不能包含重复值")

    results: dict[str, ClosedLoopResult] = {}
    for delay in delays:
        for dt in periods:
            controller = PIDController(
                kp=kp,
                ki=ki,
                kd=kd,
                dt=dt,
                output_limit=12.0,
                anti_windup=True,
            )
            key = sampling_delay_case_key(dt, delay)
            results[key] = simulate_closed_loop(
                controller,
                setpoint=setpoint,
                duration=duration,
                measurement_delay_steps=delay,
            )
    return results


def write_sampling_delay_metrics_csv(
    results: Mapping[str, ClosedLoopResult],
    path: str | Path,
) -> Path:
    """写出采样/延迟案例的指标；未在 ±2% 带内稳定的调节时间留空。

    ``tail_peak_to_peak_rad_s`` 是完整记录最后 10% 的峰峰值：持续振荡的
    案例即使均值偶然接近给定值，这个值也会很大；应与稳态误差、
    ``settling_time_s`` 一起判读。
    """
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "case",
        "kp",
        "ki",
        "kd",
        "ts_s",
        "measurement_delay_steps",
        "measurement_delay_s",
        "setpoint_rad_s",
        "duration_s",
        "voltage_limit_V",
        "anti_windup",
        "rise_time_s",
        "overshoot_percent",
        "settling_time_s",
        "steady_state_error_rad_s",
        "steady_state_error_percent",
        "tail_peak_to_peak_rad_s",
        "peak_speed_rad_s",
        "min_speed_rad_s",
        "peak_applied_voltage_V",
        "saturated_time_s",
    ]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for key, result in results.items():
            metrics: StepMetrics = compute_step_metrics(
                result.t, result.speed, result.setpoint
            )
            controller = result.controller
            writer.writerow(
                {
                    "case": key,
                    "kp": f"{controller.kp:g}",
                    "ki": f"{controller.ki:g}",
                    "kd": f"{controller.kd:g}",
                    "ts_s": f"{result.dt:g}",
                    "measurement_delay_steps": str(result.measurement_delay_steps),
                    "measurement_delay_s": f"{result.dt * result.measurement_delay_steps:g}",
                    "setpoint_rad_s": f"{result.setpoint:g}",
                    "duration_s": f"{result.t[-1]:g}",
                    "voltage_limit_V": (
                        "" if controller.output_limit is None else f"{controller.output_limit:g}"
                    ),
                    "anti_windup": str(bool(controller.anti_windup)),
                    "rise_time_s": _format_metric(metrics.rise_time_s),
                    "overshoot_percent": f"{metrics.overshoot_percent:.6f}",
                    "settling_time_s": _format_metric(metrics.settling_time_s),
                    "steady_state_error_rad_s": f"{metrics.steady_state_error_rad_s:.6f}",
                    "steady_state_error_percent": f"{metrics.steady_state_error_percent:.6f}",
                    "tail_peak_to_peak_rad_s": f"{tail_peak_to_peak(result.speed):.6f}",
                    "peak_speed_rad_s": f"{float(np.max(result.speed)):.6f}",
                    "min_speed_rad_s": f"{float(np.min(result.speed)):.6f}",
                    "peak_applied_voltage_V": f"{float(np.max(np.abs(result.voltage))):.6f}",
                    "saturated_time_s": f"{saturated_time_s(result):.6f}",
                }
            )
    return path


def write_sampling_delay_traces_csv(
    results: Mapping[str, ClosedLoopResult],
    path: str | Path,
) -> Path:
    """把采样/延迟实验的长轨迹写成 CSV，并记录控制器实际读取的测量值。

    ``measurement_rad_s`` 是产生该拍 ``voltage_V`` 时控制器读取的转速；
    延迟案例中它落后于 ``speed_rad_s``，可直接核对延迟语义；末尾样本与
    电压一样复制前一控制区间。
    """
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    header = [
        "case",
        "ts_s",
        "measurement_delay_steps",
        "time_s",
        "setpoint_rad_s",
        "speed_rad_s",
        "speed_rpm",
        "measurement_rad_s",
        "voltage_V",
        "voltage_unsaturated_V",
    ]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(header)
        for key, result in results.items():
            measurement = result.measurement
            speed_rpm = result.speed_rpm
            for k in range(result.t.size):
                writer.writerow(
                    [
                        key,
                        f"{result.dt:g}",
                        str(result.measurement_delay_steps),
                        f"{result.t[k]:.6f}",
                        f"{result.setpoint:.6f}",
                        f"{result.speed[k]:.10f}",
                        f"{speed_rpm[k]:.6f}",
                        f"{measurement[k]:.10f}",
                        f"{result.voltage[k]:.6f}",
                        f"{result.voltage_unsaturated[k]:.6f}",
                    ]
                )
    return path


# ---------------------------------------------------------------------------
# W6：参数摄动——固定 PID 增益下的 K/τ 鲁棒性边界
# ---------------------------------------------------------------------------

# 全因子敏感性扫描：K 从 0.4 倍到 2.0 倍标称值，τ 从 0.5 倍到 2.0 倍标称值。
# 所有案例共用 W2–W5 的同一组数值增益、Ts、±12 V 限幅和 anti-windup 设置；
# 没有针对每个 (K, τ) 重新整定。K=8 时 r/K=15 V > 12 V，给定不可达；
# K=10 时 r/K=12 V，正好顶在限幅上、没有稳态电压裕量。
PARAMETER_SWEEP_K_VALUES: tuple[float, ...] = (
    8.0,
    10.0,
    12.0,
    16.0,
    20.0,
    24.0,
    28.0,
    32.0,
    40.0,
)
PARAMETER_SWEEP_TAU_VALUES: tuple[float, ...] = (0.125, 0.2, 0.25, 0.375, 0.5)
PARAMETER_SWEEP_TS: float = 0.01
PARAMETER_SWEEP_DURATION: float = 8.0

# 轨迹图默认展示的五种典型情形（均须存在于结果中才会绘制）：
# 标称、低 K 电压不足、快速对象 2 拍振荡、高 K 2 拍振荡、快速 + 高 K 严重振荡。
PARAMETER_SWEEP_TRACE_CASES: tuple[tuple[float, float], ...] = (
    (20.0, 0.25),
    (8.0, 0.25),
    (20.0, 0.125),
    (40.0, 0.25),
    (40.0, 0.125),
)


def parameter_sweep_case_key(plant_k: float, plant_tau: float) -> str:
    """参数摄动案例的稳定标识，例如 ``k_20_tau_0.25``。"""
    return f"k_{plant_k:g}_tau_{plant_tau:g}"


def _validate_plant_values(
    values: tuple[float, ...],
    name: str,
) -> tuple[float, ...]:
    """校验 K/τ 网格：非空、有限正数、无重复，并保留传入顺序。"""
    if not values:
        raise ValueError(f"{name} 不能为空")
    if len(set(values)) != len(values):
        raise ValueError(f"{name} 不能包含重复值")
    for value in values:
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f"{name} 必须由有限正数组成，收到 {value!r}")
    return values


def simulate_parameter_sweep(
    *,
    setpoint: float = 120.0,
    duration: float = PARAMETER_SWEEP_DURATION,
    plant_k_values: tuple[float, ...] = PARAMETER_SWEEP_K_VALUES,
    plant_tau_values: tuple[float, ...] = PARAMETER_SWEEP_TAU_VALUES,
    sampling_period: float = PARAMETER_SWEEP_TS,
    kp: float = 1.0,
    ki: float = 5.0,
    kd: float = 0.002,
) -> dict[str, ClosedLoopResult]:
    """固定 PID 增益，对 ``(K, τ)`` 做全因子参数摄动。

    默认 9 个 K × 5 个 τ = 45 个案例，全部运行 8 s；每拍 0.01 s，
    无测量延迟、空载、初始转速为 0，输出限幅 ±12 V，anti-windup 开启。
    每次仿真都用对应的 ``FirstOrderMotor(K=K, tau=τ)``，控制器增益数值
    始终不变（没有按案例重新整定）。

    返回顺序为 τ 在外层、K 在内层（按传入顺序），键为
    ``parameter_sweep_case_key(K, τ)``。``duration`` 必须是
    ``sampling_period`` 的整数倍；非法/空/重复网格会抛出 ``ValueError``。
    """
    ks = tuple(float(value) for value in plant_k_values)
    taus = tuple(float(value) for value in plant_tau_values)
    ks = _validate_plant_values(ks, "plant_k_values")
    taus = _validate_plant_values(taus, "plant_tau_values")

    duration = float(duration)
    if not math.isfinite(duration) or duration <= 0.0:
        raise ValueError(f"duration 必须是有限的正数，收到 {duration!r}")
    if not math.isfinite(setpoint) or setpoint <= 0.0:
        raise ValueError(f"setpoint 必须是有限的正数，收到 {setpoint!r}")
    sampling_period = float(sampling_period)
    if not math.isfinite(sampling_period) or sampling_period <= 0.0:
        raise ValueError(f"sampling_period 必须是有限的正数，收到 {sampling_period!r}")
    steps = int(round(duration / sampling_period))
    if steps < 1 or abs(steps * sampling_period - duration) > 1e-9 * max(1.0, duration):
        raise ValueError(
            f"duration={duration:g} s 必须是采样周期的整数倍；"
            f"Ts={sampling_period:g} s 不满足（请选公共的整倍数时长）"
        )

    results: dict[str, ClosedLoopResult] = {}
    for tau in taus:
        for plant_k in ks:
            motor = FirstOrderMotor(K=plant_k, tau=tau)
            controller = PIDController(
                kp=kp,
                ki=ki,
                kd=kd,
                dt=sampling_period,
                output_limit=12.0,
                anti_windup=True,
            )
            key = parameter_sweep_case_key(plant_k, tau)
            results[key] = simulate_closed_loop(
                controller,
                setpoint=setpoint,
                duration=duration,
                motor=motor,
                measurement_delay_steps=0,
            )
    return results


def write_parameter_sweep_metrics_csv(
    results: Mapping[str, ClosedLoopResult],
    path: str | Path,
) -> Path:
    """写出参数摄动案例的指标与固定条件。

    ``required_voltage_V = r/K`` 是空载稳态所需的电枢电压。它超过 12 V 时，
    给定在该电压限制下不可达（例如 K=8 需要 15 V，只能到 96 rad/s）。
    ``settling_time_s`` 的空白表示 8 s 记录结束时未满足 v0.5.0 的双样本
    ±2% 口径，不等同于发散；``tail_peak_to_peak_rad_s`` 是完整记录最后
    10%（0.8 s）的峰峰值，用来识别均值型 SSE 掩盖的持续振荡。
    """
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "case",
        "plant_K_rad_s_per_V",
        "plant_tau_s",
        "K_scale_vs_nominal",
        "tau_scale_vs_nominal",
        "kp",
        "ki",
        "kd",
        "ts_s",
        "measurement_delay_steps",
        "setpoint_rad_s",
        "duration_s",
        "voltage_limit_V",
        "anti_windup",
        "required_voltage_V",
        "rise_time_s",
        "overshoot_percent",
        "settling_time_s",
        "steady_state_error_rad_s",
        "steady_state_error_percent",
        "tail_peak_to_peak_rad_s",
        "peak_speed_rad_s",
        "min_speed_rad_s",
        "peak_applied_voltage_V",
        "saturated_time_s",
    ]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for key, result in results.items():
            metrics: StepMetrics = compute_step_metrics(
                result.t, result.speed, result.setpoint
            )
            controller = result.controller
            motor = result.motor
            writer.writerow(
                {
                    "case": key,
                    "plant_K_rad_s_per_V": f"{motor.K:g}",
                    "plant_tau_s": f"{motor.tau:g}",
                    "K_scale_vs_nominal": f"{motor.K / NOMINAL_MOTOR.K:g}",
                    "tau_scale_vs_nominal": f"{motor.tau / NOMINAL_MOTOR.tau:g}",
                    "kp": f"{controller.kp:g}",
                    "ki": f"{controller.ki:g}",
                    "kd": f"{controller.kd:g}",
                    "ts_s": f"{result.dt:g}",
                    "measurement_delay_steps": str(result.measurement_delay_steps),
                    "setpoint_rad_s": f"{result.setpoint:g}",
                    "duration_s": f"{result.t[-1]:g}",
                    "voltage_limit_V": (
                        "" if controller.output_limit is None else f"{controller.output_limit:g}"
                    ),
                    "anti_windup": str(bool(controller.anti_windup)),
                    "required_voltage_V": f"{result.setpoint / motor.K:.6f}",
                    "rise_time_s": _format_metric(metrics.rise_time_s),
                    "overshoot_percent": f"{metrics.overshoot_percent:.6f}",
                    "settling_time_s": _format_metric(metrics.settling_time_s),
                    "steady_state_error_rad_s": f"{metrics.steady_state_error_rad_s:.6f}",
                    "steady_state_error_percent": f"{metrics.steady_state_error_percent:.6f}",
                    "tail_peak_to_peak_rad_s": f"{tail_peak_to_peak(result.speed):.6f}",
                    "peak_speed_rad_s": f"{float(np.max(result.speed)):.6f}",
                    "min_speed_rad_s": f"{float(np.min(result.speed)):.6f}",
                    "peak_applied_voltage_V": f"{float(np.max(np.abs(result.voltage))):.6f}",
                    "saturated_time_s": f"{saturated_time_s(result):.6f}",
                }
            )
    return path


def write_parameter_sweep_traces_csv(
    results: Mapping[str, ClosedLoopResult],
    path: str | Path,
) -> Path:
    """逐拍写出参数摄动实验的转速与电压轨迹。

    每个案例保留全部 0.01 s 样本（不是抽样后的 0.1 s 视图），这样 2 拍
    （0.02 s）周期的交替才能被直接看到。末尾没有新的控制更新：与 W5 一样，
    ``voltage_V`` 与 ``voltage_unsaturated_V`` 复制前一区间；``speed_rad_s``
    是最后一个区间积分得到的真实转速。
    """
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    header = [
        "case",
        "plant_K_rad_s_per_V",
        "plant_tau_s",
        "time_s",
        "setpoint_rad_s",
        "speed_rad_s",
        "speed_rpm",
        "voltage_V",
        "voltage_unsaturated_V",
    ]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(header)
        for key, result in results.items():
            speed_rpm = result.speed_rpm
            for k in range(result.t.size):
                writer.writerow(
                    [
                        key,
                        f"{result.motor.K:g}",
                        f"{result.motor.tau:g}",
                        f"{result.t[k]:.6f}",
                        f"{result.setpoint:.6f}",
                        f"{result.speed[k]:.10f}",
                        f"{speed_rpm[k]:.6f}",
                        f"{result.voltage[k]:.6f}",
                        f"{result.voltage_unsaturated[k]:.6f}",
                    ]
                )
    return path


# ---------------------------------------------------------------------------
# W7: 测量噪声与编码器量化（PI 与 PID 的 D 噪声敏感性）
# ---------------------------------------------------------------------------

SENSOR_TS: float = 0.01
SENSOR_DURATION: float = 8.0
SENSOR_NOISE_STD_VALUES: tuple[float, ...] = (0.0, 0.25, 0.5, 1.0, 2.0, 4.0)
SENSOR_ENCODER_COUNTS: tuple[int, ...] = (4096, 1024, 512, 256, 128, 64)
SENSOR_NOISE_REPLICATES: int = 30
SENSOR_NOISE_SEED_BASE: int = 20261229
SENSOR_CONTROLLER_SPECS: tuple[tuple[str, float], ...] = (("PI", 0.0), ("PID", 0.002))
SENSOR_METRIC_FIELDS: tuple[str, ...] = (
    "rise_time_s",
    "overshoot_percent",
    "settling_time_s",
    "steady_state_error_rad_s",
    "tail_peak_to_peak_rad_s",
    "tail_speed_std_rad_s",
    "tail_voltage_std_V",
    "tail_voltage_peak_to_peak_V",
    "tail_voltage_step_rms_V",
    "saturated_time_s",
)


@dataclass(frozen=True)
class SensorMetrics:
    """单个噪声/量化案例的指标；尾窗为完整记录最后 10%。"""

    rise_time_s: float | None
    overshoot_percent: float
    settling_time_s: float | None
    steady_state_error_rad_s: float
    tail_peak_to_peak_rad_s: float
    tail_speed_std_rad_s: float
    tail_voltage_std_V: float
    tail_voltage_peak_to_peak_V: float
    tail_voltage_step_rms_V: float
    saturated_time_s: float


@dataclass(frozen=True)
class SensorReplicate:
    """一次重复运行的指标；量化案例为确定性单次运行（``seed is None``）。"""

    case: str
    seed: int | None
    metrics: SensorMetrics


@dataclass(frozen=True)
class SensorCaseResult:
    """一个 (family, controller, 噪声/计数) 案例的汇总与代表轨迹。"""

    case: str
    family: str
    controller: str
    kd: float
    noise_std_rad_s: float
    encoder_counts_per_rev: int | None
    n_replicates: int
    seed_first: int | None
    seed_last: int | None
    trace_seed: int | None
    trace: ClosedLoopResult
    replicates: tuple[SensorReplicate, ...]
    n_settled: int
    mean: dict[str, float | None]
    sd: dict[str, float | None]


@dataclass(frozen=True)
class SensorExperimentResult:
    """噪声/量化实验的 24 个案例、逐重复指标与代表轨迹。"""

    cases: tuple[SensorCaseResult, ...]
    replicates: tuple[SensorReplicate, ...]


def sensor_quantization_step(counts_per_rev: int, ts: float) -> float:
    """编码器每转计数对应的转速量化步长 ``2π/(counts·Ts)``，单位 rad/s。

    速度由每拍的位置增量估计：一个采样周期内位置分辨率 ``2π/counts`` rad
    对应速度分辨率 ``2π/(counts·Ts)`` rad/s。计数越多，量化越细。
    """
    if isinstance(counts_per_rev, bool) or not isinstance(counts_per_rev, numbers.Integral):
        raise ValueError(f"counts_per_rev 必须是至少 2 的整数，收到 {counts_per_rev!r}")
    counts = int(counts_per_rev)
    if counts < 2:
        raise ValueError(f"counts_per_rev 必须是至少 2 的整数，收到 {counts_per_rev!r}")
    ts = float(ts)
    if not math.isfinite(ts) or ts <= 0.0:
        raise ValueError(f"ts 必须是有限的正数，收到 {ts!r}")
    return float(2.0 * math.pi / (counts * ts))


def noise_quantization_case_key(
    family: str,
    controller: str,
    noise_std_rad_s: float = 0.0,
    encoder_counts_per_rev: int | None = None,
) -> str:
    """噪声/量化案例的稳定标识，例如 ``noise_pid_sigma_1``、``quant_pi_counts_1024``。"""
    if family == "noise":
        return f"noise_{controller.lower()}_sigma_{noise_std_rad_s:g}"
    if family == "quantization" and encoder_counts_per_rev is not None:
        return f"quant_{controller.lower()}_counts_{encoder_counts_per_rev}"
    raise ValueError(f"无法生成噪声/量化案例标识：family={family!r}")


def _sensor_tail_values(result: ClosedLoopResult) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """返回尾窗真实转速样本与控制更新电压（不含末尾复制的样本）。"""
    count = max(1, int(math.ceil(result.speed.size * DEFAULT_TAIL_FRACTION)))
    start = max(0, result.speed.size - count)
    speed_tail = np.asarray(result.speed[start:], dtype=float)
    voltage_tail = np.asarray(result.voltage[start : result.speed.size - 1], dtype=float)
    if voltage_tail.size == 0:
        voltage_tail = np.asarray(result.voltage[:1], dtype=float)
    return speed_tail, voltage_tail


def _sensor_metrics(result: ClosedLoopResult) -> SensorMetrics:
    standard = compute_step_metrics(result.t, result.speed, result.setpoint)
    speed_tail, voltage_tail = _sensor_tail_values(result)
    voltage_steps = np.diff(voltage_tail)
    step_rms = float(np.sqrt(np.mean(voltage_steps * voltage_steps))) if voltage_steps.size else 0.0
    return SensorMetrics(
        rise_time_s=standard.rise_time_s,
        overshoot_percent=standard.overshoot_percent,
        settling_time_s=standard.settling_time_s,
        steady_state_error_rad_s=standard.steady_state_error_rad_s,
        tail_peak_to_peak_rad_s=tail_peak_to_peak(result.speed),
        tail_speed_std_rad_s=float(np.std(speed_tail)),
        tail_voltage_std_V=float(np.std(voltage_tail)),
        tail_voltage_peak_to_peak_V=float(np.max(voltage_tail) - np.min(voltage_tail)),
        tail_voltage_step_rms_V=step_rms,
        saturated_time_s=saturated_time_s(result),
    )


def _validate_sensor_noise_values(values: tuple[float, ...]) -> tuple[float, ...]:
    if not values:
        raise ValueError("noise_stds 不能为空")
    parsed_list: list[float] = []
    for value in values:
        if isinstance(value, bool) or not isinstance(value, numbers.Real):
            raise ValueError(f"noise_stds 必须由有限的非负数组成，收到 {value!r}")
        parsed_list.append(float(value))
    parsed = tuple(parsed_list)
    if len(set(parsed)) != len(parsed):
        raise ValueError("noise_stds 不能包含重复值")
    for value in parsed:
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(f"noise_stds 必须由有限的非负数组成，收到 {value!r}")
    return parsed


def _validate_sensor_counts(values: tuple[int, ...]) -> tuple[int, ...]:
    if not values:
        raise ValueError("encoder_counts 不能为空")
    parsed: list[int] = []
    for value in values:
        if isinstance(value, bool) or not isinstance(value, numbers.Integral):
            raise ValueError(f"encoder_counts 必须是至少 2 的整数，收到 {value!r}")
        count = int(value)
        if count < 2:
            raise ValueError(f"encoder_counts 必须是至少 2 的整数，收到 {value!r}")
        parsed.append(count)
    if len(set(parsed)) != len(parsed):
        raise ValueError("encoder_counts 不能包含重复值")
    return tuple(parsed)


def _aggregate_sensor_metrics(
    metrics_list: tuple[SensorMetrics, ...],
) -> tuple[dict[str, float | None], dict[str, float | None]]:
    mean: dict[str, float | None] = {}
    sd: dict[str, float | None] = {}
    for name in SENSOR_METRIC_FIELDS:
        values = [
            float(value)
            for value in (getattr(item, name) for item in metrics_list)
            if value is not None
        ]
        if not values:
            mean[name] = None
            sd[name] = None
        else:
            mean[name] = float(np.mean(values))
            sd[name] = float(np.std(values, ddof=0))
    return mean, sd


def simulate_noise_quantization(
    *,
    setpoint: float = 120.0,
    duration: float = SENSOR_DURATION,
    ts: float = SENSOR_TS,
    kp: float = 1.0,
    ki: float = 5.0,
    pid_kd: float = 0.002,
    noise_stds: tuple[float, ...] = SENSOR_NOISE_STD_VALUES,
    encoder_counts: tuple[int, ...] = SENSOR_ENCODER_COUNTS,
    replicates: int = SENSOR_NOISE_REPLICATES,
    seed_base: int = SENSOR_NOISE_SEED_BASE,
) -> SensorExperimentResult:
    """测量噪声与编码器量化对 PI/PID 的影响。

    噪声家族：``noise_stds`` 中每个 σ 对 PI/PID 各跑 ``replicates`` 次，
    相同 σ 的两个控制器使用同一组种子做配对比较（``seed_base + i``）；
    全部重复的统计量用总体标准差（``ddof=0``）。量化家族：每个每转计数
    deterministic 单次运行，噪声为 0。两族都保持 ``Kp/ Ki/ Ts/ r/ 8 s/
    ±12 V/ anti-windup on/ 无延迟/ 空载`` 固定，不针对传感器条件重新整定。
    """
    setpoint = float(setpoint)
    duration = float(duration)
    ts = float(ts)
    if not math.isfinite(setpoint) or setpoint <= 0.0:
        raise ValueError(f"setpoint 必须是有限的正数，收到 {setpoint!r}")
    if not math.isfinite(duration) or duration <= 0.0:
        raise ValueError(f"duration 必须是有限的正数，收到 {duration!r}")
    if not math.isfinite(ts) or ts <= 0.0:
        raise ValueError(f"ts 必须是有限的正数，收到 {ts!r}")
    steps = int(round(duration / ts))
    if steps < 1 or abs(steps * ts - duration) > 1e-9 * max(1.0, duration):
        raise ValueError(
            f"duration={duration:g} s 必须是采样周期 ts={ts:g} s 的整数倍"
        )
    for name, value in (("kp", kp), ("ki", ki), ("pid_kd", pid_kd)):
        numeric = float(value)
        if not math.isfinite(numeric) or numeric < 0.0:
            raise ValueError(f"{name} 必须是有限的非负数，收到 {value!r}")
    kp, ki, pid_kd = float(kp), float(ki), float(pid_kd)
    if isinstance(replicates, bool) or not isinstance(replicates, numbers.Integral):
        raise ValueError(f"replicates 必须是正整数，收到 {replicates!r}")
    replicates = int(replicates)
    if replicates < 1:
        raise ValueError(f"replicates 必须是正整数，收到 {replicates!r}")
    if isinstance(seed_base, bool) or not isinstance(seed_base, numbers.Integral):
        raise ValueError(f"seed_base 必须是非负整数，收到 {seed_base!r}")
    seed_base = int(seed_base)
    if seed_base < 0:
        raise ValueError(f"seed_base 必须是非负整数，收到 {seed_base!r}")
    noise_values = _validate_sensor_noise_values(tuple(noise_stds))
    count_values = _validate_sensor_counts(tuple(encoder_counts))

    cases: list[SensorCaseResult] = []
    all_replicates: list[SensorReplicate] = []
    for family in ("noise", "quantization"):
        levels: tuple[float, ...] | tuple[int, ...]
        levels = noise_values if family == "noise" else count_values
        for level in levels:
            for controller_name, kd in SENSOR_CONTROLLER_SPECS:
                if family == "noise":
                    sigma = float(level)
                    counts = None
                    n_reps = replicates
                    seeds: tuple[int | None, ...] = tuple(
                        seed_base + index for index in range(replicates)
                    )
                else:
                    sigma = 0.0
                    counts = int(level)
                    n_reps = 1
                    seeds = (None,)
                case_key = noise_quantization_case_key(
                    family, controller_name, sigma, counts
                )
                case_replicates: list[SensorReplicate] = []
                trace: ClosedLoopResult | None = None
                trace_seed: int | None = None
                for rep_index in range(n_reps):
                    seed = seeds[rep_index]
                    controller = PIDController(
                        kp=kp,
                        ki=ki,
                        kd=kd,
                        dt=ts,
                        output_limit=12.0,
                        anti_windup=True,
                    )
                    result = simulate_closed_loop(
                        controller,
                        setpoint=setpoint,
                        duration=duration,
                        measurement_noise_std=sigma,
                        measurement_noise_seed=0 if seed is None else seed,
                        encoder_counts_per_rev=counts,
                    )
                    metric = _sensor_metrics(result)
                    replicate = SensorReplicate(case=case_key, seed=seed, metrics=metric)
                    case_replicates.append(replicate)
                    all_replicates.append(replicate)
                    if trace is None:
                        trace = result
                        trace_seed = seed
                assert trace is not None
                reps_tuple = tuple(case_replicates)
                mean, sd = _aggregate_sensor_metrics(
                    tuple(item.metrics for item in reps_tuple)
                )
                n_settled = sum(
                    1 for item in reps_tuple if item.metrics.settling_time_s is not None
                )
                cases.append(
                    SensorCaseResult(
                        case=case_key,
                        family=family,
                        controller=controller_name,
                        kd=kd,
                        noise_std_rad_s=sigma,
                        encoder_counts_per_rev=counts,
                        n_replicates=n_reps,
                        seed_first=seed_base if family == "noise" else None,
                        seed_last=(
                            seed_base + replicates - 1 if family == "noise" else None
                        ),
                        trace_seed=trace_seed,
                        trace=trace,
                        replicates=reps_tuple,
                        n_settled=n_settled,
                        mean=mean,
                        sd=sd,
                    )
                )
    return SensorExperimentResult(cases=tuple(cases), replicates=tuple(all_replicates))


def _sensor_meta_fields() -> list[str]:
    return [
        "case",
        "family",
        "controller",
        "kp",
        "ki",
        "kd",
        "plant_K_rad_s_per_V",
        "plant_tau_s",
        "ts_s",
        "setpoint_rad_s",
        "duration_s",
        "voltage_limit_V",
        "anti_windup",
        "noise_std_rad_s",
        "encoder_counts_per_rev",
        "quantization_step_rad_s",
        "n_replicates",
        "n_settled",
        "settling_success_rate",
        "seed_first",
        "seed_last",
        "trace_seed",
    ]


def write_noise_quantization_metrics_csv(
    experiment: SensorExperimentResult,
    path: str | Path,
) -> Path:
    """写出噪声/量化案例汇总：每项指标为重复运行的均值与总体标准差。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = _sensor_meta_fields()
    for name in SENSOR_METRIC_FIELDS:
        fieldnames.extend([f"{name}_mean", f"{name}_sd"])
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for case in experiment.cases:
            trace = case.trace
            controller = trace.controller
            count_text = (
                "" if case.encoder_counts_per_rev is None else str(case.encoder_counts_per_rev)
            )
            step_text = (
                ""
                if case.encoder_counts_per_rev is None
                else f"{sensor_quantization_step(case.encoder_counts_per_rev, trace.dt):.10f}"
            )
            row: dict[str, str] = {
                "case": case.case,
                "family": case.family,
                "controller": case.controller,
                "kp": f"{controller.kp:g}",
                "ki": f"{controller.ki:g}",
                "kd": f"{case.kd:g}",
                "plant_K_rad_s_per_V": f"{trace.motor.K:g}",
                "plant_tau_s": f"{trace.motor.tau:g}",
                "ts_s": f"{trace.dt:g}",
                "setpoint_rad_s": f"{trace.setpoint:g}",
                "duration_s": f"{trace.t[-1]:g}",
                "voltage_limit_V": (
                    "" if controller.output_limit is None else f"{controller.output_limit:g}"
                ),
                "anti_windup": str(bool(controller.anti_windup)),
                "noise_std_rad_s": f"{case.noise_std_rad_s:g}",
                "encoder_counts_per_rev": count_text,
                "quantization_step_rad_s": step_text,
                "n_replicates": str(case.n_replicates),
                "n_settled": str(case.n_settled),
                "settling_success_rate": f"{case.n_settled / case.n_replicates:.6f}",
                "seed_first": "" if case.seed_first is None else str(case.seed_first),
                "seed_last": "" if case.seed_last is None else str(case.seed_last),
                "trace_seed": "" if case.trace_seed is None else str(case.trace_seed),
            }
            for name in SENSOR_METRIC_FIELDS:
                row[f"{name}_mean"] = _format_metric(case.mean[name])
                row[f"{name}_sd"] = _format_metric(case.sd[name])
            writer.writerow(row)
    return path


def write_noise_quantization_replicates_csv(
    experiment: SensorExperimentResult,
    path: str | Path,
) -> Path:
    """写出每次重复运行的原始指标（噪声 30 个种子 + 量化单次运行）。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    by_case = {case.case: case for case in experiment.cases}
    fieldnames = [
        "case",
        "family",
        "controller",
        "noise_std_rad_s",
        "encoder_counts_per_rev",
        "seed",
        *SENSOR_METRIC_FIELDS,
    ]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for replicate in experiment.replicates:
            case = by_case[replicate.case]
            row: dict[str, str] = {
                "case": replicate.case,
                "family": case.family,
                "controller": case.controller,
                "noise_std_rad_s": f"{case.noise_std_rad_s:g}",
                "encoder_counts_per_rev": (
                    ""
                    if case.encoder_counts_per_rev is None
                    else str(case.encoder_counts_per_rev)
                ),
                "seed": "" if replicate.seed is None else str(replicate.seed),
            }
            for name in SENSOR_METRIC_FIELDS:
                row[name] = _format_metric(getattr(replicate.metrics, name))
            writer.writerow(row)
    return path


def write_noise_quantization_traces_csv(
    experiment: SensorExperimentResult,
    path: str | Path,
) -> Path:
    """写出每个案例代表轨迹的全部逐拍样本（噪声用首个种子，量化用单次运行）。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    header = [
        "case",
        "family",
        "controller",
        "kd",
        "noise_std_rad_s",
        "encoder_counts_per_rev",
        "quantization_step_rad_s",
        "trace_seed",
        "time_s",
        "setpoint_rad_s",
        "speed_rad_s",
        "speed_rpm",
        "measurement_rad_s",
        "voltage_V",
        "voltage_unsaturated_V",
    ]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(header)
        for case in experiment.cases:
            trace = case.trace
            speed_rpm = trace.speed_rpm
            count_text = (
                "" if case.encoder_counts_per_rev is None else str(case.encoder_counts_per_rev)
            )
            step_text = (
                ""
                if case.encoder_counts_per_rev is None
                else f"{sensor_quantization_step(case.encoder_counts_per_rev, trace.dt):.10f}"
            )
            seed_text = "" if case.trace_seed is None else str(case.trace_seed)
            for k in range(trace.t.size):
                writer.writerow(
                    [
                        case.case,
                        case.family,
                        case.controller,
                        f"{case.kd:g}",
                        f"{case.noise_std_rad_s:g}",
                        count_text,
                        step_text,
                        seed_text,
                        f"{trace.t[k]:.6f}",
                        f"{trace.setpoint:.6f}",
                        f"{trace.speed[k]:.10f}",
                        f"{speed_rpm[k]:.6f}",
                        f"{trace.measurement[k]:.10f}",
                        f"{trace.voltage[k]:.10f}",
                        f"{trace.voltage_unsaturated[k]:.10f}",
                    ]
                )
    return path
