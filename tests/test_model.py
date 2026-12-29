"""一阶电机模型与开环阶跃的验收测试。"""

from __future__ import annotations

import math

import numpy as np
import pytest

from dc_motor_lab.model import (
    NOMINAL_MOTOR,
    FirstOrderMotor,
    rad_per_s_to_rpm,
    rpm_to_rad_per_s,
)


def test_nominal_parameters_are_the_documented_teaching_values() -> None:
    assert NOMINAL_MOTOR == FirstOrderMotor(K=20.0, tau=0.25, u_max=12.0, load_gain=200.0)


@pytest.mark.parametrize(
    "name, bad_value",
    [
        ("K", 0.0),
        ("K", -20.0),
        ("K", math.nan),
        ("tau", 0.0),
        ("tau", -0.25),
        ("tau", math.inf),
        ("u_max", 0.0),
        ("u_max", -12.0),
        ("load_gain", 0.0),
        ("load_gain", -200.0),
    ],
)
def test_parameters_must_be_positive_and_finite(name: str, bad_value: float) -> None:
    with pytest.raises(ValueError, match=name):
        FirstOrderMotor(**{name: bad_value})


def test_steady_state_speed_is_K_times_voltage() -> None:
    motor = NOMINAL_MOTOR

    assert motor.steady_state_speed(6.0) == pytest.approx(120.0)
    assert motor.steady_state_speed(-3.0) == pytest.approx(-60.0)
    assert motor.steady_state_speed(0.0) == pytest.approx(0.0)


def test_load_torque_reduces_steady_state_speed_by_load_gain() -> None:
    motor = NOMINAL_MOTOR

    # 0.02 N·m 的负载让稳态转速下降 200 * 0.02 = 4 rad/s。
    assert motor.steady_state_speed(6.0, load_torque=0.02) == pytest.approx(116.0)


def test_step_response_starts_at_zero_and_reaches_final_value() -> None:
    motor = NOMINAL_MOTOR
    t = np.linspace(0.0, 20.0 * motor.tau, 401)
    y = motor.step_response(t, voltage=6.0)

    assert y[0] == pytest.approx(0.0, abs=1e-15)
    # 20 个时间常数后，还剩 e^-20 的误差，远小于 0.1%。
    assert y[-1] == pytest.approx(120.0, rel=1e-6)
    assert np.all(np.diff(y) > 0.0), "正阶跃响应应该单调上升"


def test_step_response_at_one_time_constant_is_63_2_percent() -> None:
    motor = NOMINAL_MOTOR
    t = np.array([0.0, motor.tau, 2.0 * motor.tau, 20.0 * motor.tau])
    y = motor.step_response(t, voltage=6.0)

    assert y[1] == pytest.approx(120.0 * (1.0 - math.exp(-1.0)), rel=1e-12)
    assert y[1] / 120.0 == pytest.approx(0.6321205588285577, abs=1e-12)
    assert y[2] / 120.0 == pytest.approx(1.0 - math.exp(-2.0), rel=1e-12)
    assert y[1] < y[2] < y[-1]


def test_negative_step_is_symmetric() -> None:
    motor = NOMINAL_MOTOR
    t = np.linspace(0.0, 2.0, 101)

    positive = motor.step_response(t, voltage=5.0)
    negative = motor.step_response(t, voltage=-5.0)

    np.testing.assert_allclose(negative, -positive, rtol=0.0, atol=1e-15)
    assert np.all(np.diff(negative) < 0.0), "负阶跃响应应该单调下降"


def test_step_response_supports_nonzero_initial_speed() -> None:
    motor = NOMINAL_MOTOR
    t = np.array([0.0, motor.tau])
    y = motor.step_response(t, voltage=0.0, omega0=100.0)

    assert y[0] == pytest.approx(100.0)
    assert y[1] == pytest.approx(100.0 * math.exp(-1.0))


def test_step_response_includes_constant_load_torque() -> None:
    motor = NOMINAL_MOTOR
    t = np.array([0.0, motor.tau, 20.0 * motor.tau])
    y = motor.step_response(t, voltage=6.0, load_torque=0.02)

    assert y[-1] == pytest.approx(116.0, rel=1e-6)
    assert y[1] == pytest.approx(116.0 * (1.0 - math.exp(-1.0)), rel=1e-12)


def test_discrete_zoh_steps_match_the_analytic_step_response() -> None:
    motor = NOMINAL_MOTOR
    dt = 0.01
    steps = 100
    t = np.arange(steps + 1) * dt

    omega = 0.0
    discrete_values = [omega]
    for _ in range(steps):
        omega = motor.discrete_step(omega, 6.0, dt)
        discrete_values.append(omega)

    analytic_values = motor.step_response(t, voltage=6.0)
    np.testing.assert_allclose(discrete_values, analytic_values, rtol=0.0, atol=1e-12)


def test_discrete_step_with_load_torque_matches_analytic_value() -> None:
    motor = NOMINAL_MOTOR
    dt = 0.02
    omega_ss = 116.0
    expected = omega_ss + (50.0 - omega_ss) * math.exp(-dt / motor.tau)

    actual = motor.discrete_step(50.0, 6.0, dt, load_torque=0.02)

    assert actual == pytest.approx(expected, rel=1e-15)


def test_zero_voltage_lets_initial_speed_decay_by_one_time_constant() -> None:
    motor = NOMINAL_MOTOR
    actual = motor.discrete_step(100.0, 0.0, motor.tau)
    assert actual == pytest.approx(100.0 * math.exp(-1.0), rel=1e-15)


def test_voltage_clipping_is_symmetric() -> None:
    motor = NOMINAL_MOTOR

    assert motor.clip_voltage(20.0) == pytest.approx(12.0)
    assert motor.clip_voltage(-20.0) == pytest.approx(-12.0)
    assert motor.clip_voltage(5.0) == pytest.approx(5.0)
    assert isinstance(motor.clip_voltage(5), float)


def test_rpm_round_trip() -> None:
    rpm = np.array([0.0, 100.0, 1145.9156])
    assert rad_per_s_to_rpm(120.0) == pytest.approx(1145.9155902616465)
    np.testing.assert_allclose(rpm_to_rad_per_s(rad_per_s_to_rpm(rpm)), rpm, rtol=1e-12)


@pytest.mark.parametrize(
    "call",
    [
        lambda: NOMINAL_MOTOR.step_response([-0.01, 0.0], voltage=6.0),
        lambda: NOMINAL_MOTOR.step_response([[0.0, 0.1]], voltage=6.0),
        lambda: NOMINAL_MOTOR.step_response([0.0, math.nan], voltage=6.0),
        lambda: NOMINAL_MOTOR.step_response([0.0, 0.1], voltage=math.nan),
        lambda: NOMINAL_MOTOR.steady_state_speed(math.inf),
        lambda: NOMINAL_MOTOR.discrete_step(0.0, 6.0, 0.0),
        lambda: NOMINAL_MOTOR.discrete_step(0.0, 6.0, -0.01),
        lambda: NOMINAL_MOTOR.discrete_step(math.nan, 6.0, 0.01),
    ],
)
def test_invalid_inputs_are_rejected(call) -> None:
    with pytest.raises(ValueError):
        call()
