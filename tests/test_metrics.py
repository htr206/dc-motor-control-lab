"""时域指标的构造曲线测试：先用解析解和手算序列核对定义。"""

import math

import numpy as np
import pytest

from dc_motor_lab.metrics import (
    compute_disturbance_metrics,
    compute_step_metrics,
    overshoot_percent,
    rise_time,
    settling_time,
    steady_state_error,
    tail_peak_to_peak,
)


def test_metrics_on_hand_calculated_sequence():
    t = np.array([0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0])
    y = np.array([0.0, 10.0, 60.0, 110.0, 105.0, 98.0, 100.0])
    assert rise_time(t, y, 100.0) == pytest.approx(1.6)  # 10% at t=1, 90% at t=2.6
    assert overshoot_percent(y, 100.0) == pytest.approx(10.0)
    assert settling_time(t, y, 100.0) == pytest.approx(5.0)
    metrics = compute_step_metrics(t, y, 100.0)
    assert metrics.rise_time_s == pytest.approx(1.6)
    assert metrics.overshoot_percent == pytest.approx(10.0)
    assert metrics.settling_time_s == pytest.approx(5.0)
    # 最后 10% 只取最后一个样本 y[-1]=100。
    assert metrics.steady_state_error_rad_s == pytest.approx(0.0)
    assert metrics.steady_state_error_percent == pytest.approx(0.0)


def test_first_order_analytic_rise_and_settling_times():
    tau = 0.25
    target = 120.0
    t = np.arange(0.0, 4.0 + 0.0005, 0.001)
    y = target * (1.0 - np.exp(-t / tau))
    metrics = compute_step_metrics(t, y, target)

    # t10 = -tau*ln(0.9)，t90 = -tau*ln(0.1)，所以 t90 - t10 = tau*ln(9)。
    expected_rise = tau * math.log(9.0)
    expected_settle = tau * math.log(50.0)       # 98% of final value
    assert metrics.rise_time_s == pytest.approx(expected_rise, abs=5e-4)
    assert metrics.settling_time_s == pytest.approx(expected_settle, abs=5e-4)
    assert metrics.overshoot_percent == pytest.approx(0.0)
    assert metrics.steady_state_error_rad_s < 1e-3


def test_rise_time_is_none_if_high_threshold_never_reached():
    t = np.arange(4.0)
    y = np.array([0.0, 40.0, 70.0, 80.0])
    assert rise_time(t, y, 100.0) is None


def test_rise_time_zero_when_starting_at_target():
    assert rise_time([0.0, 1.0], [100.0, 100.0], 100.0) == 0.0


def test_overshoot_is_zero_without_peak_above_target():
    assert overshoot_percent([0.0, 50.0, 99.0, 98.0], 100.0) == 0.0
    assert overshoot_percent([0.0, 115.0, 100.0], 100.0) == pytest.approx(15.0)


def test_settling_time_returns_none_when_never_inside_band():
    t = np.arange(6.0)
    y = np.array([0.0, 50.0, 80.0, 90.0, 92.0, 93.0])
    assert settling_time(t, y, 100.0) is None


def test_settling_time_zero_when_always_inside_band():
    t = np.array([0.0, 1.0, 2.0])
    y = np.array([100.0, 99.0, 101.0])
    assert settling_time(t, y, 100.0) == 0.0


def test_settling_time_uses_interpolation_at_band_boundary():
    t = np.arange(6.0)
    y = np.array([0.0, 80.0, 97.0, 105.0, 100.0, 100.0])
    # 带为 [98, 102]；最后一次带外是 t=3 的 105，t=4 的 100。
    # 误差从 5 降到 0，穿过容差 2 的时刻为 3 + (5-2)/(5-0) = 3.6 s。
    assert settling_time(t, y, 100.0) == pytest.approx(3.6)


def test_settling_time_rejects_a_single_in_band_sample_at_the_end():
    t = np.arange(5.0)
    y = np.array([0.0, 80.0, 97.0, 105.0, 100.0])
    # t=4 是唯一的带内样本：持续振荡也可能恰好这样结束，不能算“已调节”。
    assert settling_time(t, y, 100.0) is None
    # 显式退回旧的单样本口径时仍可得到插值结果（仅用于兼容对照）。
    assert settling_time(t, y, 100.0, min_inside_samples=1) == pytest.approx(3.6)


def test_settling_time_rejects_oscillation_that_only_ends_inside_band():
    t = np.arange(8.0)
    y = np.array([0.0, 120.0, 90.0, 110.0, 90.0, 110.0, 90.0, 100.0])
    # 最后两个样本是 90（带外）和 100（带内）：振荡仍在继续，只是截断点运气好。
    assert settling_time(t, y, 100.0) is None


def test_settling_time_can_start_after_disturbance():
    t = np.arange(8.0)
    y = np.array([0.0, 0.0, 0.0, 0.0, 90.0, 95.0, 100.0, 100.0])
    # 从 t=4 开始：90 -> 95 -> 100 -> 100；穿过 98 的时刻 5.6 s，即 1.6 s 后。
    # 末两个样本都在带内，满足“重新进入并保持”的最小连续性要求。
    assert settling_time(t, y, 100.0, t_start=4.0) == pytest.approx(1.6)


def test_steady_state_error_uses_tail_mean():
    assert steady_state_error([0.0, 100.0], 100.0, tail_fraction=0.5) == 0.0
    # 尾窗样本数 = ceil(长度 * tail_fraction)：2*0.5 -> 1 个点，即 100。
    assert steady_state_error([98.0, 100.0], 100.0, tail_fraction=0.5) == 0.0
    # 4*0.5 -> 最后 2 个点 [99, 100]，均值 99.5。
    assert steady_state_error([90.0, 98.0, 99.0, 100.0], 100.0, tail_fraction=0.5) == pytest.approx(0.5)
    assert steady_state_error([80.0, 90.0, 95.0, 96.0], 100.0, tail_fraction=0.5) == pytest.approx(4.5)
    assert steady_state_error([80.0, 90.0, 95.0, 96.0], 100.0, tail_fraction=1.0) == pytest.approx(9.75)


def test_tail_peak_to_peak_reveals_sustained_oscillation():
    # 对称振荡的均值可以等于 100（稳态误差为 0），但峰峰值并不为 0。
    y = np.array([0.0, 80.0, 90.0, 100.0, 90.0, 110.0, 90.0, 110.0])
    assert steady_state_error(y, 100.0, tail_fraction=0.5) == pytest.approx(0.0)
    assert tail_peak_to_peak(y, tail_fraction=0.5) == pytest.approx(20.0)
    assert tail_peak_to_peak(y, tail_fraction=1.0) == pytest.approx(110.0)
    # 4*0.5 -> 末尾 2 个点 [100, 110]。
    assert tail_peak_to_peak([90.0, 99.0, 100.0, 110.0], tail_fraction=0.5) == pytest.approx(10.0)
    assert tail_peak_to_peak([100.0, 100.0, 100.0]) == 0.0


def test_disturbance_metrics_on_hand_calculated_sequence():
    t = np.arange(11.0)
    y = np.array([100.0, 100.0, 100.0, 100.0, 100.0, 90.0, 95.0, 97.0, 99.0, 100.0, 100.0])
    metrics = compute_disturbance_metrics(
        t, y, 100.0, t_disturbance=4.0, tail_fraction=0.2
    )
    assert metrics.max_drop_rad_s == pytest.approx(10.0)
    # 带外最后一点是 t=7 的 97；到 t=8 的 99 穿过 98，时刻 7.5，即扰动后 3.5 s。
    assert metrics.recovery_time_s == pytest.approx(3.5)
    assert metrics.steady_state_error_rad_s == pytest.approx(0.0)
    assert metrics.steady_state_error_percent == pytest.approx(0.0)


def test_disturbance_never_leaving_band_has_zero_recovery_time():
    t = np.arange(6.0)
    y = np.array([100.0, 100.0, 100.0, 100.0, 99.0, 100.0])
    metrics = compute_disturbance_metrics(t, y, 100.0, t_disturbance=2.0)
    assert metrics.max_drop_rad_s == pytest.approx(1.0)
    assert metrics.recovery_time_s == 0.0


@pytest.mark.parametrize("target", [0.0, -10.0, math.nan, math.inf])
def test_invalid_target_is_rejected(target):
    with pytest.raises(ValueError):
        compute_step_metrics([0.0, 1.0], [0.0, 1.0], target)


def test_invalid_series_is_rejected():
    with pytest.raises(ValueError):
        rise_time([0.0, 0.5, 0.4], [0.0, 1.0, 2.0], 1.0)
    with pytest.raises(ValueError):
        settling_time([0.0, 1.0], [0.0, math.nan], 1.0)
    with pytest.raises(ValueError):
        compute_step_metrics([0.0, 1.0], [0.0], 1.0)


def test_invalid_metric_options_are_rejected():
    with pytest.raises(ValueError):
        settling_time([0.0, 1.0], [0.0, 1.0], 1.0, band=0.0)
    with pytest.raises(ValueError):
        settling_time([0.0, 1.0, 2.0], [100.0, 100.0, 100.0], 100.0, min_inside_samples=0)
    with pytest.raises(ValueError):
        settling_time([0.0, 1.0, 2.0], [100.0, 100.0, 100.0], 100.0, min_inside_samples=True)
    with pytest.raises(ValueError):
        settling_time([0.0, 1.0, 2.0], [100.0, 100.0, 100.0], 100.0, min_inside_samples=1.5)
    with pytest.raises(ValueError):
        steady_state_error([1.0], 1.0, tail_fraction=0.0)
    with pytest.raises(ValueError):
        settling_time([0.0, 1.0], [0.0, 1.0], 1.0, t_start=2.0)
    with pytest.raises(ValueError):
        compute_disturbance_metrics([0.0, 1.0], [0.0, 1.0], 1.0, t_disturbance=2.0)
    with pytest.raises(ValueError):
        rise_time([0.0, 1.0], [0.0, 1.0], 1.0, low_fraction=0.9, high_fraction=0.1)
