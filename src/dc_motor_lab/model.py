"""一阶直流电机模型与开环阶跃响应。

教学用简化模型（忽略电枢电感）：

    G(s) = Ω(s) / U(s) = K / (τs + 1)

带负载转矩时，连续时间方程写为：

    τ · dω/dt = K·u - ω - load_gain·T_L

因此：ω 的单位是 rad/s，u 的单位是 V，τ 的单位是 s，
T_L 的单位是 N·m。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike, NDArray


def rpm_to_rad_per_s(rpm: ArrayLike) -> NDArray[np.float64] | np.float64:
    """把转速从 rpm 换算成 rad/s。"""
    return np.asarray(rpm, dtype=float) * (2.0 * math.pi / 60.0)


def rad_per_s_to_rpm(rad_per_s: ArrayLike) -> NDArray[np.float64] | np.float64:
    """把转速从 rad/s 换算成 rpm。"""
    return np.asarray(rad_per_s, dtype=float) * (60.0 / (2.0 * math.pi))


@dataclass(frozen=True)
class FirstOrderMotor:
    """一阶直流电机的教学用标称参数。

    默认值是教学用标称参数，不是实测数据：

    - K = 20 (rad/s)/V：稳态增益，表示每 1 V 电压最终能换来多少 rad/s。
    - tau = 0.25 s：机械时间常数，决定响应快慢。
    - u_max = 12 V：电枢电压的对称限幅。
    - load_gain = 200 (rad/s)/(N·m)：单位负载转矩造成的稳态转速下降。

    这些参数由 docs/model.md 中列出的等效物理参数推导而来。
    """

    K: float = 20.0
    tau: float = 0.25
    u_max: float = 12.0
    load_gain: float = 200.0

    def __post_init__(self) -> None:
        for name in ("K", "tau", "u_max", "load_gain"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} 必须是有限的正数，收到 {value!r}")

    def clip_voltage(self, voltage: float) -> float:
        """把控制电压限幅到 ±u_max，模拟执行器饱和。"""
        return float(np.clip(float(voltage), -self.u_max, self.u_max))

    def steady_state_speed(
        self,
        voltage: float,
        *,
        load_torque: float = 0.0,
    ) -> float:
        """返回恒定电压和恒定负载下的稳态转速（rad/s）。"""
        voltage = float(voltage)
        load_torque = float(load_torque)
        if not math.isfinite(voltage):
            raise ValueError(f"voltage 必须是有限数，收到 {voltage!r}")
        if not math.isfinite(load_torque):
            raise ValueError(f"load_torque 必须是有限数，收到 {load_torque!r}")
        return self.K * voltage - self.load_gain * load_torque

    def step_response(
        self,
        t: ArrayLike,
        *,
        voltage: float,
        omega0: float = 0.0,
        load_torque: float = 0.0,
    ) -> NDArray[np.float64]:
        """在 t>=0 的恒定电压阶跃下，返回连续时间解析解 ω(t)。

        初始转速 omega0 允许非零；默认从静止 0 rad/s 开始。
        本函数描述的是理想连续时间响应，不包含采样和电压限幅之外的
        其它非线性。仿真时请把电压控制在 ±u_max 内。
        """
        t_array = np.asarray(t, dtype=float)
        if t_array.ndim != 1:
            raise ValueError("t 必须是一维数组")
        if np.any(~np.isfinite(t_array)):
            raise ValueError("t 必须全部是有限数")
        if np.any(t_array < 0.0):
            raise ValueError("t 不能为负数")
        if not math.isfinite(float(omega0)):
            raise ValueError(f"omega0 必须是有限数，收到 {omega0!r}")

        omega_ss = self.steady_state_speed(voltage, load_torque=load_torque)
        return omega_ss + (float(omega0) - omega_ss) * np.exp(-t_array / self.tau)

    def discrete_step(
        self,
        omega: float,
        voltage: float,
        dt: float,
        *,
        load_torque: float = 0.0,
    ) -> float:
        """按零阶保持（ZOH）假设计算一个采样周期后的精确转速。

        u 在 [t, t+dt) 内保持不变。与欧拉积分不同，本式对一阶线性模型
        是解析精确的，因此可以安全地用于较长的采样周期和后续闭环仿真。
        """
        omega = float(omega)
        voltage = float(voltage)
        dt = float(dt)
        load_torque = float(load_torque)
        if not math.isfinite(omega):
            raise ValueError(f"omega 必须是有限数，收到 {omega!r}")
        if not math.isfinite(voltage):
            raise ValueError(f"voltage 必须是有限数，收到 {voltage!r}")
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError(f"dt 必须是有限的正数，收到 {dt!r}")
        if not math.isfinite(load_torque):
            raise ValueError(f"load_torque 必须是有限数，收到 {load_torque!r}")

        omega_ss = self.steady_state_speed(voltage, load_torque=load_torque)
        decay = math.exp(-dt / self.tau)
        return omega_ss + (omega - omega_ss) * decay


# 项目默认使用的教学用标称电机。
NOMINAL_MOTOR = FirstOrderMotor()
