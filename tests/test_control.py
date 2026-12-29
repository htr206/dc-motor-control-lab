"""离散 PID 控制器的单元测试。"""

import math

import pytest

from dc_motor_lab.control import PIDController


def test_defaults_match_documented_tuning():
    controller = PIDController()
    assert controller.kp == 1.0
    assert controller.ki == 5.0
    assert controller.kd == 0.002
    assert controller.dt == 0.01
    assert controller.output_limit == 12.0
    assert controller.anti_windup is True


def test_proportional_action_alone():
    controller = PIDController(kp=2.0, ki=0.0, kd=0.0, dt=0.1, output_limit=None)
    output = controller.update(setpoint=10.0, measurement=4.0)
    assert output == pytest.approx(12.0)
    assert controller.last_proportional == pytest.approx(12.0)
    assert controller.last_integral == 0.0
    assert controller.last_derivative == 0.0
    assert controller.last_error == 6.0
    assert controller.last_clipped is False


def test_integral_accumulates_once_per_sample():
    controller = PIDController(kp=0.0, ki=2.0, kd=0.0, dt=0.5, output_limit=None)
    assert controller.update(10.0, 4.0) == pytest.approx(6.0)
    assert controller.update(10.0, 4.0) == pytest.approx(12.0)
    assert controller.integral == pytest.approx(12.0)
    assert controller.last_integral == pytest.approx(12.0)


def test_derivative_uses_measurement_not_setpoint_step():
    controller = PIDController(kp=0.0, ki=0.0, kd=0.5, dt=0.1, output_limit=None)
    # 第一次更新没有历史测量值：D = 0。
    assert controller.update(10.0, 10.0) == pytest.approx(0.0)
    # 给定值突变，但测量值没变：不应出现微分冲击。
    assert controller.update(50.0, 10.0) == pytest.approx(0.0)
    assert controller.last_derivative == pytest.approx(0.0)
    # 测量值从 10 升到 11 rad/s：D = -Kd * Δy / Ts。
    assert controller.update(50.0, 11.0) == pytest.approx(-5.0)
    assert controller.last_derivative == pytest.approx(-5.0)


def test_symmetric_output_limit_and_unsaturated_value():
    controller = PIDController(kp=2.0, ki=0.0, kd=0.0, dt=0.1, output_limit=5.0)
    assert controller.update(10.0, 4.0) == pytest.approx(5.0)
    assert controller.last_unsaturated == pytest.approx(12.0)
    assert controller.last_output == pytest.approx(5.0)
    assert controller.last_clipped is True

    assert controller.update(-10.0, 4.0) == pytest.approx(-5.0)
    assert controller.last_unsaturated == pytest.approx(-28.0)
    assert controller.last_clipped is True


def test_anti_windup_blocks_integration_while_saturated():
    controller = PIDController(
        kp=1.0, ki=20.0, kd=0.0, dt=0.1, output_limit=5.0, anti_windup=True
    )
    # P=100，候选 I=200，未限幅 300 V > 5 V，且误差仍为正。
    assert controller.update(100.0, 0.0) == pytest.approx(5.0)
    assert controller.integral == 0.0
    assert controller.last_integral == 0.0
    assert controller.last_unsaturated == pytest.approx(100.0)
    assert controller.last_clipped is True

    # 持续饱和也不累积积分。
    controller.update(100.0, 0.0)
    assert controller.integral == 0.0

    # 测量进入线性区后恢复积分。
    output = controller.update(100.0, 99.9)
    assert output == pytest.approx(0.3)
    assert controller.integral == pytest.approx(0.2)
    assert controller.last_clipped is False


def test_anti_windup_can_be_disabled_for_comparison():
    controller = PIDController(
        kp=1.0, ki=20.0, kd=0.0, dt=0.1, output_limit=5.0, anti_windup=False
    )
    assert controller.update(100.0, 0.0) == pytest.approx(5.0)
    assert controller.integral == pytest.approx(200.0)
    assert controller.last_clipped is True
    # 继续饱和时积分仍然增长。
    controller.update(100.0, 1.0)
    assert controller.integral == pytest.approx(398.0)


def test_anti_windup_allows_integral_to_unwind():
    controller = PIDController(
        kp=1.0, ki=1.0, kd=0.0, dt=0.1, output_limit=5.0, anti_windup=True
    )
    # 人为放入一个较大的积分状态，模拟需要退饱和的情形。
    controller.integral = 100.0
    output = controller.update(100.0, 101.0)  # e=-1，未限幅 98.9 V 仍为正饱和
    assert output == pytest.approx(5.0)
    assert controller.last_clipped is True
    # 误差方向与饱和方向相反，允许积分减小。
    assert controller.integral == pytest.approx(99.9)


def test_no_limit_is_an_explicit_comparison_mode():
    controller = PIDController(
        kp=1.0, ki=0.0, kd=0.0, dt=0.1, output_limit=None, anti_windup=True
    )
    assert controller.update(100.0, 0.0) == pytest.approx(100.0)
    assert controller.last_clipped is False
    assert controller.last_unsaturated == pytest.approx(100.0)


def test_reset_clears_state_and_previous_measurement():
    controller = PIDController(kp=1.0, ki=1.0, kd=0.5, dt=0.1, output_limit=None)
    controller.update(10.0, 2.0)
    controller.update(10.0, 5.0)
    controller.reset()
    assert controller.integral == 0.0
    assert controller.last_error is None
    assert controller.last_output is None
    assert controller.last_clipped is False

    # 复位后第一次更新的 D 必须为 0，且积分从 0 开始。
    output = controller.update(10.0, 5.0)
    assert controller.last_derivative == 0.0
    assert controller.integral == pytest.approx(0.5)
    assert output == pytest.approx(5.5)


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("kp", -0.1),
        ("ki", -1.0),
        ("kd", -0.001),
        ("kp", math.nan),
        ("ki", math.inf),
        ("dt", 0.0),
        ("dt", -0.01),
        ("dt", math.nan),
        ("output_limit", 0.0),
        ("output_limit", -12.0),
        ("output_limit", math.inf),
    ],
)
def test_invalid_parameters_are_rejected(field, value):
    with pytest.raises(ValueError):
        PIDController(**{field: value})


@pytest.mark.parametrize(
    ("setpoint", "measurement"),
    [(math.nan, 0.0), (100.0, math.nan), (math.inf, 0.0), (100.0, math.inf)],
)
def test_invalid_inputs_are_rejected(setpoint, measurement):
    controller = PIDController()
    with pytest.raises(ValueError):
        controller.update(setpoint, measurement)
