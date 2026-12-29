"""转速闭环仿真：离散 PID → 电压限幅 → 一阶电机（精确 ZOH）。

控制器在采样时刻读取转速、计算控制电压；该电压在整个采样周期内保持不变
（零阶保持），再由 :meth:`FirstOrderMotor.discrete_step` 精确更新转速。
仿真步长就是控制器的采样周期 ``controller.dt``。

默认读取当前拍的转速。可选的 ``measurement_delay_steps`` 模拟数字实现中的
测量延迟：第 k 拍控制器看到的是 ``speed[max(0, k - d)]``，延迟期间沿用初始
测量值（没有“负时间”的历史数据）。延迟一拍的实际时长等于一个采样周期。

可选的传感器模型（默认关闭，不影响 W2–W6 的任何结果）：

- ``measurement_noise_std > 0`` 时，每次控制更新读取的测量值加上独立同分布的
  零均值高斯噪声（rad/s），由 ``measurement_noise_seed`` 固定随机序列；
- ``encoder_counts_per_rev`` 非 ``None`` 时，再把测量值量化到最近的整数编码器
  计数所对应的转速分辨率 ``2π / (counts · Ts)``（rad/s）。

噪声在延迟之后、量化之前加到当拍控制器读到的值上。真实对象转速 ``speed``
不叠加噪声；只有测量通道和控制器看到噪声。延迟与噪声/量化可以同时给出，
但本项目的正式实验分别单独扫描它们。
"""

from __future__ import annotations

import math
import numbers
from dataclasses import dataclass, replace

import numpy as np
from numpy.typing import NDArray

from .control import PIDController
from .model import NOMINAL_MOTOR, FirstOrderMotor, rad_per_s_to_rpm


@dataclass(frozen=True)
class ClosedLoopResult:
    """一次闭环仿真的完整轨迹。

    ``voltage`` 是实际施加的电压（已限幅）；``voltage_unsaturated`` 是控制器
    限幅前想给出的电压，用来观察饱和与积分饱和。``load_torque[k]`` 是
    区间 ``[t[k], t[k+1])`` 内施加的负载转矩；最后一个样本复制前一区间的值。
    ``measurement_delay_steps`` 记录本次仿真使用的测量延迟拍数（0 表示
    控制器读取当前拍转速）。``measurement`` 是控制器每一拍真正读到的值
    （已含延迟、噪声与量化；最后一行复制前一区间）。``measurement_noise_std``、
    ``measurement_noise_seed`` 与 ``encoder_counts_per_rev`` 记录本次传感器模型。
    """

    motor: FirstOrderMotor
    controller: PIDController
    setpoint: float
    t: NDArray[np.float64]
    speed: NDArray[np.float64]
    voltage: NDArray[np.float64]
    voltage_unsaturated: NDArray[np.float64]
    load_torque: NDArray[np.float64]
    measurement: NDArray[np.float64]
    measurement_delay_steps: int = 0
    measurement_noise_std: float = 0.0
    measurement_noise_seed: int = 0
    encoder_counts_per_rev: int | None = None

    @property
    def dt(self) -> float:
        return float(self.t[1] - self.t[0])

    @property
    def speed_rpm(self) -> NDArray[np.float64]:
        return np.asarray(rad_per_s_to_rpm(self.speed), dtype=float)

    @property
    def tracking_error(self) -> NDArray[np.float64]:
        return self.setpoint - self.speed

def simulate_closed_loop(
    controller: PIDController | None = None,
    *,
    setpoint: float = 120.0,
    duration: float = 4.0,
    motor: FirstOrderMotor = NOMINAL_MOTOR,
    initial_speed: float = 0.0,
    load_torque: float = 0.0,
    load_step_time: float | None = None,
    load_step_torque: float = 0.0,
    measurement_delay_steps: int = 0,
    measurement_noise_std: float = 0.0,
    measurement_noise_seed: int = 0,
    encoder_counts_per_rev: int | None = None,
) -> ClosedLoopResult:
    """用精确 ZOH 模型仿真恒给定转速下的离散闭环响应。

    参数
    ----
    controller:
        控制器配置。仿真前会复制一份并清空其状态，传入对象不被修改。
        传 ``None`` 时使用 :class:`PIDController` 的默认整定值。
    setpoint:
        恒定转速给定，rad/s。
    duration:
        仿真时长，s；必须是 ``controller.dt`` 的整数倍（默认 4 s）。
    motor:
        对象模型，默认 ``NOMINAL_MOTOR``。
    initial_speed:
        初始转速，rad/s（默认 0）。
    load_torque:
        整个仿真期间恒定施加的负载转矩，N·m（默认 0）。
    load_step_time, load_step_torque:
        可选负载阶跃：从 ``load_step_time``（s）开始额外施加
        ``load_step_torque``（N·m）。两者要么一起给出，要么都不给。
    measurement_delay_steps:
        测量延迟的拍数，非负整数（默认 0）。设为 ``d > 0`` 时，第 k 拍
        控制器读取 ``speed[max(0, k - d)]``；k < d 时用 ``initial_speed``，
        k = d 时用 ``speed[0]``（初始样本）。在本项目常见的 ``initial_speed=0``
        启动中，前 d+1 次更新的测量值都是 0。一拍延迟的时长就是一个采样
        周期 ``controller.dt``，因此不同 Ts 下相同拍数的实际延迟时间不同。
    measurement_noise_std:
        测量噪声标准差，rad/s；有限非负数，默认 0（关闭）。大于 0 时，每个
        控制更新给控制器读到的值加独立同分布的高斯噪声。真实转速不加噪声。
    measurement_noise_seed:
        噪声随机种子，非负整数（默认 0）。相同种子、相同噪声标准差会得到
        同一串标准正态样本，便于 PI 与 PID、不同案例之间做配对比较。
    encoder_counts_per_rev:
        编码器每转计数，正整数或 ``None``（默认关闭量化）。给定时，每拍测得
        的转速增量最小为 1 计数，对应转速分辨率 ``2π / (counts · dt)``；
        控制器读到的是该分辨率的最近整数倍。计数越大，量化越细。

    注意：本函数故意不把控制器输出电压强制截到 ``motor.u_max``。当
    ``controller.output_limit`` 为 ``None`` 或大于 ``motor.u_max`` 时，
    记录的是“无限幅对照实验”的电压，不代表真实电机条件；做真实条件实验
    时请保持 ``controller.output_limit == motor.u_max``。
    """
    if controller is None:
        controller = PIDController()
    if not isinstance(controller, PIDController):
        raise TypeError("controller 必须是 PIDController 或 None")
    if not isinstance(motor, FirstOrderMotor):
        raise TypeError("motor 必须是 FirstOrderMotor")

    setpoint = float(setpoint)
    duration = float(duration)
    initial_speed = float(initial_speed)
    base_load = float(load_torque)
    step_torque = float(load_step_torque)
    if not math.isfinite(setpoint):
        raise ValueError(f"setpoint 必须是有限数，收到 {setpoint!r}")
    if not math.isfinite(duration) or duration <= 0.0:
        raise ValueError(f"duration 必须是有限的正数，收到 {duration!r}")
    if not math.isfinite(initial_speed):
        raise ValueError(f"initial_speed 必须是有限数，收到 {initial_speed!r}")
    if not math.isfinite(base_load):
        raise ValueError(f"load_torque 必须是有限数，收到 {load_torque!r}")
    if not math.isfinite(step_torque):
        raise ValueError(f"load_step_torque 必须是有限数，收到 {load_step_torque!r}")
    if isinstance(measurement_delay_steps, bool) or not isinstance(
        measurement_delay_steps, numbers.Integral
    ):
        raise ValueError(
            "measurement_delay_steps 必须是非负整数，收到 "
            f"{measurement_delay_steps!r}"
        )
    delay_steps = int(measurement_delay_steps)
    if delay_steps < 0:
        raise ValueError(
            f"measurement_delay_steps 必须是非负整数，收到 {measurement_delay_steps!r}"
        )
    if isinstance(measurement_noise_std, bool) or not isinstance(measurement_noise_std, numbers.Real):
        raise ValueError(
            f"measurement_noise_std 必须是有限的非负数，收到 {measurement_noise_std!r}"
        )
    noise_std = float(measurement_noise_std)
    if not math.isfinite(noise_std) or noise_std < 0.0:
        raise ValueError(
            f"measurement_noise_std 必须是有限的非负数，收到 {measurement_noise_std!r}"
        )
    if isinstance(measurement_noise_seed, bool) or not isinstance(measurement_noise_seed, numbers.Integral):
        raise ValueError(
            f"measurement_noise_seed 必须是非负整数，收到 {measurement_noise_seed!r}"
        )
    noise_seed = int(measurement_noise_seed)
    if noise_seed < 0:
        raise ValueError(
            f"measurement_noise_seed 必须是非负整数，收到 {measurement_noise_seed!r}"
        )
    if encoder_counts_per_rev is not None:
        if isinstance(encoder_counts_per_rev, bool) or not isinstance(
            encoder_counts_per_rev, numbers.Integral
        ):
            raise ValueError(
                "encoder_counts_per_rev 必须是正整数或 None，收到 "
                f"{encoder_counts_per_rev!r}"
            )
        counts = int(encoder_counts_per_rev)
        if counts < 2:
            raise ValueError(
                f"encoder_counts_per_rev 必须是至少 2 的整数，收到 {encoder_counts_per_rev!r}"
            )
    else:
        counts = None

    dt = controller.dt
    steps = int(round(duration / dt))
    if steps < 1:
        raise ValueError("duration 至少要包含一个采样周期")
    if abs(steps * dt - duration) > 1e-9 * max(1.0, duration):
        raise ValueError(
            f"duration={duration:g} s 不是 dt={dt:g} s 的整数倍；"
            "请选择匹配的时长，避免最后一拍被静默截断"
        )

    if load_step_time is None:
        if load_step_torque != 0.0:
            raise ValueError("指定 load_step_torque 时必须同时给出 load_step_time")
        step_time: float | None = None
    else:
        step_time = float(load_step_time)
        if not math.isfinite(step_time):
            raise ValueError(f"load_step_time 必须是有限数，收到 {load_step_time!r}")
        if step_time < 0.0 or step_time > duration + 1e-12:
            raise ValueError(f"load_step_time 必须在 [0, {duration:g}] s 内，收到 {step_time!r}")

    # 复制控制器配置并清空内部状态，保证同一配置可反复仿真。
    sim_controller = replace(controller)
    sim_controller.reset()

    t = np.arange(steps + 1, dtype=float) * dt
    # 让最后一个时间点精确等于请求的 duration，消除浮点尾差。
    t[-1] = duration
    speed = np.zeros(steps + 1, dtype=float)
    voltage = np.zeros(steps + 1, dtype=float)
    voltage_unsaturated = np.zeros(steps + 1, dtype=float)
    load = np.zeros(steps + 1, dtype=float)
    measurement = np.zeros(steps + 1, dtype=float)
    speed[0] = initial_speed
    rng = np.random.default_rng(noise_seed) if noise_std > 0.0 else None
    quantization_step = 2.0 * math.pi / (counts * dt) if counts is not None else None

    for k in range(steps):
        measured = float(speed[k - delay_steps] if k >= delay_steps else initial_speed)
        if rng is not None:
            measured += float(rng.normal(0.0, noise_std))
        if quantization_step is not None:
            # 编码器计数只能取整数：把测量值四舍五入到最近的分辨率整数倍。
            measured = float(np.round(measured / quantization_step) * quantization_step)
        measurement[k] = measured
        applied = sim_controller.update(setpoint, measured)
        voltage[k] = applied
        # update() 之后 last_unsaturated 一定已被赋值。
        voltage_unsaturated[k] = float(sim_controller.last_unsaturated)  # type: ignore[arg-type]

        torque = base_load
        if step_time is not None and float(t[k]) >= step_time - 1e-12:
            torque += step_torque
        load[k] = torque
        speed[k + 1] = motor.discrete_step(
            float(speed[k]),
            applied,
            dt,
            load_torque=torque,
        )

    # 末尾样本表示最后一个采样区间之后的瞬时状态，没有新的控制更新。
    voltage[-1] = voltage[-2]
    voltage_unsaturated[-1] = voltage_unsaturated[-2]
    load[-1] = load[-2]
    measurement[-1] = measurement[-2]

    return ClosedLoopResult(
        motor=motor,
        controller=sim_controller,
        setpoint=setpoint,
        t=t,
        speed=speed,
        voltage=voltage,
        voltage_unsaturated=voltage_unsaturated,
        load_torque=load,
        measurement=measurement,
        measurement_delay_steps=delay_steps,
        measurement_noise_std=noise_std,
        measurement_noise_seed=noise_seed,
        encoder_counts_per_rev=counts,
    )
