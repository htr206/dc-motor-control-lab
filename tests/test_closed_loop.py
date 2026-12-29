"""闭环仿真：精确 ZOH 积分、限幅、抗饱和、负载扰动与输入校验。"""

import math

import numpy as np
import pytest

from dc_motor_lab.closed_loop import ClosedLoopResult, simulate_closed_loop
from dc_motor_lab.control import PIDController
from dc_motor_lab.metrics import (
    compute_disturbance_metrics,
    compute_step_metrics,
)


def test_default_pid_step_tracks_setpoint_and_records_saturation():
    result = simulate_closed_loop()
    assert isinstance(result, ClosedLoopResult)
    assert result.t[0] == 0.0
    assert result.t[-1] == pytest.approx(4.0)
    assert result.t.size == 401
    assert result.dt == pytest.approx(0.01)
    assert result.setpoint == 120.0
    assert result.speed[0] == 0.0
    assert result.load_torque.shape == result.t.shape
    assert np.allclose(result.load_torque, 0.0)
    assert result.measurement_delay_steps == 0

    assert np.max(np.abs(result.voltage)) <= 12.0 + 1e-12
    # 第一拍误差 120 rad/s，未限幅电压为 120 V，但实际只施加 12 V。
    assert result.voltage[0] == pytest.approx(12.0)
    assert result.voltage_unsaturated[0] == pytest.approx(120.0)
    assert np.max(result.voltage_unsaturated) > 12.0
    assert np.all(result.voltage >= -12.0 - 1e-12)

    metrics = compute_step_metrics(result.t, result.speed, result.setpoint)
    assert metrics.rise_time_s == pytest.approx(0.137, abs=0.01)
    assert metrics.overshoot_percent < 0.1
    assert metrics.settling_time_s is not None
    assert metrics.settling_time_s < 0.5
    assert metrics.steady_state_error_rad_s < 1e-2
    assert metrics.steady_state_error_percent < 0.01
    assert result.speed[-1] == pytest.approx(120.0, abs=0.01)


def test_proportional_only_leaves_steady_state_error_that_integral_removes():
    p_controller = PIDController(kp=1.0, ki=0.0, kd=0.0)
    p_result = simulate_closed_loop(p_controller)
    p_metrics = compute_step_metrics(p_result.t, p_result.speed, p_result.setpoint)
    # 无积分、无负载：u = Kp(120 - y)，且 20u = y -> y = 120*20/21。
    expected_speed = 120.0 * 20.0 / 21.0
    assert p_result.speed[-1] == pytest.approx(expected_speed, abs=0.01)
    assert p_metrics.steady_state_error_rad_s == pytest.approx(120.0 - expected_speed, abs=0.01)
    assert p_metrics.steady_state_error_percent == pytest.approx(4.7619, abs=0.02)
    assert p_metrics.settling_time_s is None
    assert p_metrics.overshoot_percent == pytest.approx(0.0)

    pi_controller = PIDController(kp=1.0, ki=5.0, kd=0.0)
    pi_result = simulate_closed_loop(pi_controller)
    pi_metrics = compute_step_metrics(pi_result.t, pi_result.speed, pi_result.setpoint)
    assert pi_result.speed[-1] == pytest.approx(120.0, abs=1e-2)
    assert pi_metrics.steady_state_error_rad_s < 1e-2
    assert pi_metrics.settling_time_s is not None
    assert pi_metrics.overshoot_percent < 0.5


def test_anti_windup_prevents_limit_induced_overshoot():
    no_limit = simulate_closed_loop(
        PIDController(kp=1.0, ki=5.0, kd=0.002, output_limit=None)
    )
    no_limit_metrics = compute_step_metrics(no_limit.t, no_limit.speed, no_limit.setpoint)
    assert np.max(no_limit.voltage) == pytest.approx(126.0)
    assert np.allclose(no_limit.voltage, no_limit.voltage_unsaturated)
    assert no_limit_metrics.overshoot_percent == pytest.approx(1.51, abs=0.05)
    assert no_limit_metrics.settling_time_s is not None
    assert no_limit_metrics.settling_time_s < 0.1

    aw_off = simulate_closed_loop(
        PIDController(kp=1.0, ki=5.0, kd=0.002, output_limit=12.0, anti_windup=False)
    )
    aw_off_metrics = compute_step_metrics(aw_off.t, aw_off.speed, aw_off.setpoint)
    assert np.max(np.abs(aw_off.voltage)) <= 12.0 + 1e-12
    assert np.max(aw_off.speed) > 150.0
    assert aw_off_metrics.overshoot_percent > 20.0
    assert aw_off_metrics.settling_time_s is not None
    assert aw_off_metrics.settling_time_s > 0.5

    aw_on = simulate_closed_loop(
        PIDController(kp=1.0, ki=5.0, kd=0.002, output_limit=12.0, anti_windup=True)
    )
    aw_on_metrics = compute_step_metrics(aw_on.t, aw_on.speed, aw_on.setpoint)
    assert np.max(aw_on.speed) == pytest.approx(120.0, abs=0.01)
    assert aw_on_metrics.overshoot_percent < 0.05
    assert aw_on_metrics.settling_time_s is not None
    assert aw_on_metrics.settling_time_s < 0.5
    # 有/无 anti-windup 的实际施加电压上限相同，改善不是把限幅放松了。
    assert np.max(aw_off.voltage) == pytest.approx(12.0)
    assert np.max(aw_on.voltage) == pytest.approx(12.0)


def test_load_step_drop_and_recovery_are_measured():
    result = simulate_closed_loop(
        duration=4.0,
        load_step_time=2.0,
        load_step_torque=0.4,
    )
    assert np.allclose(result.load_torque[:200], 0.0)
    assert np.allclose(result.load_torque[200:], 0.4)
    assert result.speed[200] == pytest.approx(120.0, abs=0.01)
    metrics = compute_disturbance_metrics(
        result.t, result.speed, result.setpoint, t_disturbance=2.0
    )
    assert metrics.max_drop_rad_s == pytest.approx(3.45, abs=0.05)
    assert metrics.recovery_time_s is not None
    assert 0.05 < metrics.recovery_time_s < 0.2
    assert metrics.steady_state_error_rad_s < 1e-2
    assert metrics.steady_state_error_percent < 0.01
    assert result.speed[-1] == pytest.approx(120.0, abs=0.01)


def test_zero_controller_reproduces_exact_zoh_open_loop_decay():
    controller = PIDController(kp=0.0, ki=0.0, kd=0.0, dt=0.01, output_limit=None)
    result = simulate_closed_loop(
        controller,
        setpoint=0.0,
        duration=0.5,
        initial_speed=100.0,
    )
    assert np.allclose(result.voltage, 0.0)
    expected_final = 100.0 * math.exp(-0.5 / 0.25)
    assert result.speed[-1] == pytest.approx(expected_final, abs=1e-9)
    # 与一阶解析解在全部采样点一致。
    assert np.allclose(result.speed, 100.0 * np.exp(-result.t / 0.25), atol=1e-9)


def test_default_measurement_delay_equals_explicit_zero_delay():
    controller = PIDController()
    default = simulate_closed_loop(controller, duration=0.5)
    explicit = simulate_closed_loop(controller, duration=0.5, measurement_delay_steps=0)
    assert np.array_equal(default.speed, explicit.speed)
    assert np.array_equal(default.voltage, explicit.voltage)
    assert np.array_equal(default.voltage_unsaturated, explicit.voltage_unsaturated)
    assert np.array_equal(default.measurement[:-1], default.speed[:-1])
    assert default.measurement[-1] == default.measurement[-2]
    assert default.measurement_delay_steps == 0
    assert explicit.measurement_delay_steps == 0


def test_one_step_measurement_delay_reads_previous_sample():
    # 纯比例控制器没有内部状态，便于把延迟的影响对应到具体采样值。
    controller = PIDController(kp=1.0, ki=0.0, kd=0.0, dt=0.01, output_limit=None)
    no_delay = simulate_closed_loop(controller, setpoint=5.0, duration=0.05)
    delayed = simulate_closed_loop(
        controller, setpoint=5.0, duration=0.05, measurement_delay_steps=1
    )
    assert delayed.measurement_delay_steps == 1
    # k=0：都用初始测量值 0；k=1：延迟一拍仍用 y[0]=0，因此与 u[0] 相同。
    assert delayed.voltage[0] == pytest.approx(no_delay.voltage[0])
    assert delayed.voltage[1] == pytest.approx(5.0)
    assert delayed.voltage[1] == pytest.approx(delayed.voltage[0])
    # 无延迟在 k=1 已经使用 y[1]；延迟在 k=2 才使用同一个 y[1]。
    assert no_delay.voltage[1] < 5.0
    assert delayed.voltage[2] == pytest.approx(no_delay.voltage[1])
    assert delayed.speed[1] == pytest.approx(no_delay.speed[1])
    assert delayed.measurement[0] == delayed.speed[0]
    assert delayed.measurement[1] == delayed.speed[0]
    assert delayed.measurement[2] == pytest.approx(delayed.speed[1])
    # 末尾样本复制前一控制区间使用的测量值。
    assert delayed.measurement[-1] == delayed.measurement[-2]


def test_two_step_delay_uses_initial_value_until_update_two():
    controller = PIDController(kp=1.0, ki=0.0, kd=0.0, dt=0.01, output_limit=None)
    no_delay = simulate_closed_loop(
        controller, setpoint=10.0, duration=0.05, initial_speed=5.0
    )
    delayed = simulate_closed_loop(
        controller,
        setpoint=10.0,
        duration=0.05,
        initial_speed=5.0,
        measurement_delay_steps=2,
    )
    assert delayed.measurement_delay_steps == 2
    # k=0,1 没有历史测量值，直接取 initial_speed=5；k=2 取 y[0]=5。
    # 因此 u[0] = u[1] = u[2] = 1·(10−5) = 5；k=3 才首次读到运动后的 y[1]。
    assert delayed.voltage[0] == pytest.approx(5.0)
    assert delayed.voltage[1] == pytest.approx(5.0)
    assert delayed.voltage[2] == pytest.approx(5.0)
    assert no_delay.voltage[1] < 5.0
    assert delayed.voltage[3] == pytest.approx(no_delay.voltage[1])


def test_one_step_delay_with_default_pid_remains_stable_but_settles_later():
    controller = PIDController()
    no_delay = simulate_closed_loop(controller, duration=8.0)
    delayed = simulate_closed_loop(controller, duration=8.0, measurement_delay_steps=1)
    base_metrics = compute_step_metrics(no_delay.t, no_delay.speed, no_delay.setpoint)
    delayed_metrics = compute_step_metrics(delayed.t, delayed.speed, delayed.setpoint)
    assert np.max(np.abs(no_delay.speed - delayed.speed)) > 0.1
    assert delayed_metrics.overshoot_percent < 0.1
    assert delayed_metrics.settling_time_s is not None
    assert base_metrics.settling_time_s is not None
    assert delayed_metrics.settling_time_s > base_metrics.settling_time_s
    assert delayed_metrics.steady_state_error_rad_s < 1e-3


def test_simulation_does_not_mutate_input_controller():
    controller = PIDController()
    result = simulate_closed_loop(controller, duration=0.5)
    assert result.controller is not controller
    assert controller.integral == 0.0
    assert controller.last_output is None
    # 结果里的控制器带着最终状态，便于诊断。
    assert result.controller.integral != 0.0
    assert result.controller.last_output is not None


def test_speed_rpm_property_and_tracking_error():
    result = simulate_closed_loop(duration=2.0)
    assert result.speed_rpm[0] == 0.0
    assert result.speed_rpm[-1] == pytest.approx(120.0 * 60.0 / (2.0 * math.pi), rel=1e-3)
    assert result.tracking_error[0] == pytest.approx(120.0)
    assert abs(result.tracking_error[-1]) < 1e-2


def test_duration_must_be_integer_multiple_of_dt():
    with pytest.raises(ValueError, match="整数倍"):
        simulate_closed_loop(PIDController(dt=0.03), duration=1.0)
    with pytest.raises(ValueError, match="至少"):
        simulate_closed_loop(PIDController(dt=0.01), duration=0.005)
    with pytest.raises(ValueError):
        simulate_closed_loop(duration=0.0)
    with pytest.raises(ValueError):
        simulate_closed_loop(duration=-1.0)


def test_load_step_arguments_are_validated():
    with pytest.raises(ValueError, match="load_step_time"):
        simulate_closed_loop(duration=1.0, load_step_torque=0.4)
    with pytest.raises(ValueError):
        simulate_closed_loop(duration=1.0, load_step_time=2.0, load_step_torque=0.4)
    with pytest.raises(ValueError):
        simulate_closed_loop(duration=1.0, load_step_time=-0.1, load_step_torque=0.4)
    with pytest.raises(ValueError):
        simulate_closed_loop(duration=1.0, load_step_time=math.nan, load_step_torque=0.4)
    with pytest.raises(ValueError):
        simulate_closed_loop(duration=1.0, load_step_time=0.5, load_step_torque=math.nan)


@pytest.mark.parametrize(
    ("kwargs", "error_type"),
    [
        ({"setpoint": math.nan}, ValueError),
        ({"initial_speed": math.inf}, ValueError),
        ({"load_torque": math.nan}, ValueError),
        ({"measurement_delay_steps": -1}, ValueError),
        ({"measurement_delay_steps": 1.5}, ValueError),
        ({"measurement_delay_steps": True}, ValueError),
        ({"measurement_delay_steps": "1"}, ValueError),
        ({"controller": "not a controller"}, TypeError),
    ],
)
def test_invalid_simulation_inputs(kwargs, error_type):
    with pytest.raises(error_type):
        simulate_closed_loop(**kwargs)
