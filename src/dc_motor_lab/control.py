"""离散 PID 控制器（位置式，微分作用在测量值上）。

采样时刻 ``k`` 的误差、控制量和状态更新为：

    e[k]     = r[k] - y[k]
    P[k]     = Kp · e[k]
    I[k]     = I[k-1] + Ki · Ts · e[k]
    D[k]     = -Kd · (y[k] - y[k-1]) / Ts
    u_unsat  = P[k] + I[k] + D[k]
    u[k]     = clip(u_unsat, -u_max, +u_max)

要点：

- **微分作用在测量值上**：给定值 ``r`` 突变时不会产生“微分冲击”，
  第一次调用时没有历史测量值，因此 ``D[0] = 0``。
- **积分单位**：``Ki`` 乘以误差对时间的积分（rad），所以单位是 V/rad；
  ``Kd`` 乘以转速变化率（rad/s²），所以单位是 V·s²/rad。
- **条件积分抗积分饱和**：当输出已经饱和、而误差仍把它往同一方向推时，
  本步不累加积分；未饱和或误差开始把输出拉回线性区时继续累加。
- ``output_limit=None`` 表示关闭输出限幅（只用于对照实验，不是真实电机条件）。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass
class PIDController:
    """位置式离散 PID，带对称输出限幅和可关闭的条件积分 anti-windup。

    默认增益是一组面向标称对象的教学用整定值（见 docs/controller.md）：
    ``Kp = 1.0 V/(rad/s)``、``Ki = 5.0 V/rad``、``Kd = 0.002 V·s²/rad``，
    采样周期 ``Ts = 0.01 s``，输出限幅 ``±12 V``。

    实例持有积分和上一拍测量值。把同一个实例交给
    :func:`dc_motor_lab.closed_loop.simulate_closed_loop` 时，仿真会复制并
    清空内部状态，不会修改这个实例；如需手动复位，调用 :meth:`reset`。
    """

    kp: float = 1.0
    ki: float = 5.0
    kd: float = 0.002
    dt: float = 0.01
    output_limit: float | None = 12.0
    anti_windup: bool = True

    integral: float = field(default=0.0, init=False, repr=False)
    last_error: float | None = field(default=None, init=False, repr=False)
    last_proportional: float | None = field(default=None, init=False, repr=False)
    last_integral: float | None = field(default=None, init=False, repr=False)
    last_derivative: float | None = field(default=None, init=False, repr=False)
    last_unsaturated: float | None = field(default=None, init=False, repr=False)
    last_output: float | None = field(default=None, init=False, repr=False)
    last_clipped: bool = field(default=False, init=False, repr=False)
    _previous_measurement: float | None = field(default=None, init=False, repr=False)

    def __post_init__(self) -> None:
        for name in ("kp", "ki", "kd"):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} 必须是有限的非负数，收到 {value!r}")
            setattr(self, name, value)

        dt = float(self.dt)
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError(f"dt 必须是有限的正数，收到 {dt!r}")
        self.dt = dt

        if self.output_limit is not None:
            limit = float(self.output_limit)
            if not math.isfinite(limit) or limit <= 0.0:
                raise ValueError(f"output_limit 必须是有限的正数或 None，收到 {self.output_limit!r}")
            self.output_limit = limit

    def reset(self) -> None:
        """清空积分、上一拍测量值和诊断字段（增益与限幅配置不变）。"""
        self.integral = 0.0
        self.last_error = None
        self.last_proportional = None
        self.last_integral = None
        self.last_derivative = None
        self.last_unsaturated = None
        self.last_output = None
        self.last_clipped = False
        self._previous_measurement = None

    def update(self, setpoint: float, measurement: float) -> float:
        """执行一次控制更新，返回最终施加的（限幅后）控制电压。

        参数
        ----
        setpoint:
            给定转速，rad/s。
        measurement:
            当前实测转速，rad/s。

        返回值单位是 V。最近的中间量保存在 ``last_*`` 属性中，便于记录
        未限幅电压、饱和标志或调试 anti-windup。
        """
        setpoint = float(setpoint)
        measurement = float(measurement)
        if not math.isfinite(setpoint):
            raise ValueError(f"setpoint 必须是有限数，收到 {setpoint!r}")
        if not math.isfinite(measurement):
            raise ValueError(f"measurement 必须是有限数，收到 {measurement!r}")

        error = setpoint - measurement
        if self._previous_measurement is None:
            # 没有上一拍测量值：不制造微分冲击。
            derivative = 0.0
        else:
            derivative = -self.kd * (measurement - self._previous_measurement) / self.dt
        self._previous_measurement = measurement

        proportional = self.kp * error
        candidate_integral = self.integral + self.ki * self.dt * error
        unsaturated = proportional + candidate_integral + derivative

        if self.output_limit is None:
            applied = unsaturated
            clipped = False
        else:
            limit = self.output_limit
            applied = min(max(unsaturated, -limit), limit)
            clipped = applied != unsaturated
            # 条件积分：输出饱和，且误差方向与越界方向一致时，拒绝本步积分。
            # error * (unsaturated - applied) > 0 正好表示“误差还在往饱和方向推”。
            if self.anti_windup and clipped and error * (unsaturated - applied) > 0.0:
                candidate_integral = self.integral
                unsaturated = proportional + candidate_integral + derivative
                applied = min(max(unsaturated, -limit), limit)
                clipped = applied != unsaturated

        self.integral = candidate_integral
        self.last_error = error
        self.last_proportional = proportional
        self.last_integral = candidate_integral
        self.last_derivative = derivative
        self.last_unsaturated = unsaturated
        self.last_output = applied
        self.last_clipped = clipped
        return float(applied)
