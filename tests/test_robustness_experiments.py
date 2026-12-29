"""W6 参数摄动：固定 PID 增益下 K/τ 全因子扫描、失败边界与 2 拍周期振荡。"""

from __future__ import annotations

import csv
import math
from pathlib import Path

import numpy as np
import pytest

from dc_motor_lab.experiments import (
    PARAMETER_SWEEP_DURATION,
    PARAMETER_SWEEP_K_VALUES,
    PARAMETER_SWEEP_TAU_VALUES,
    PARAMETER_SWEEP_TRACE_CASES,
    PARAMETER_SWEEP_TS,
    parameter_sweep_case_key,
    simulate_parameter_sweep,
    write_parameter_sweep_metrics_csv,
    write_parameter_sweep_traces_csv,
)
from dc_motor_lab.metrics import (
    StepMetrics,
    compute_step_metrics,
    tail_peak_to_peak,
)


@pytest.fixture(scope="module")
def default_sweep():
    results = simulate_parameter_sweep()
    metrics = {
        key: compute_step_metrics(result.t, result.speed, result.setpoint)
        for key, result in results.items()
    }
    return results, metrics


def test_w6_default_grid_is_the_documented_design():
    assert PARAMETER_SWEEP_K_VALUES == (8.0, 10.0, 12.0, 16.0, 20.0, 24.0, 28.0, 32.0, 40.0)
    assert PARAMETER_SWEEP_TAU_VALUES == (0.125, 0.2, 0.25, 0.375, 0.5)
    assert PARAMETER_SWEEP_TS == 0.01
    assert PARAMETER_SWEEP_DURATION == 8.0
    assert parameter_sweep_case_key(20.0, 0.25) == "k_20_tau_0.25"
    assert parameter_sweep_case_key(8.0, 0.125) == "k_8_tau_0.125"
    # 五类轨迹图案例都必须在默认全因子网格内。
    assert PARAMETER_SWEEP_TRACE_CASES == (
        (20.0, 0.25),
        (8.0, 0.25),
        (20.0, 0.125),
        (40.0, 0.25),
        (40.0, 0.125),
    )
    for plant_k, plant_tau in PARAMETER_SWEEP_TRACE_CASES:
        assert plant_k in PARAMETER_SWEEP_K_VALUES
        assert plant_tau in PARAMETER_SWEEP_TAU_VALUES


def test_parameter_sweep_cases_share_conditions_and_tau_major_order(default_sweep):
    results, _ = default_sweep
    expected_keys = [
        parameter_sweep_case_key(plant_k, plant_tau)
        for plant_tau in PARAMETER_SWEEP_TAU_VALUES
        for plant_k in PARAMETER_SWEEP_K_VALUES
    ]
    assert list(results) == expected_keys
    assert len(results) == 45

    for plant_tau in PARAMETER_SWEEP_TAU_VALUES:
        for plant_k in PARAMETER_SWEEP_K_VALUES:
            result = results[parameter_sweep_case_key(plant_k, plant_tau)]
            controller = result.controller
            assert result.motor.K == pytest.approx(plant_k)
            assert result.motor.tau == pytest.approx(plant_tau)
            assert result.motor.u_max == 12.0
            assert result.motor.load_gain == 200.0
            assert result.dt == pytest.approx(0.01)
            assert result.measurement_delay_steps == 0
            assert result.t[-1] == pytest.approx(8.0)
            assert result.t.size == 801
            assert result.setpoint == 120.0
            assert result.speed[0] == 0.0
            assert np.allclose(result.load_torque, 0.0)
            assert controller.kp == 1.0
            assert controller.ki == 5.0
            assert controller.kd == 0.002
            assert controller.dt == pytest.approx(0.01)
            assert controller.output_limit == 12.0
            assert controller.anti_windup is True
            # 实际施加电压受限；无限幅需求确实超过限幅，说明限幅在起作用。
            assert np.max(np.abs(result.voltage)) <= 12.0 + 1e-12
            assert np.max(np.abs(result.voltage_unsaturated)) > 12.0


def test_parameter_sweep_settled_boundary_and_selected_metrics(default_sweep):
    results, metrics = default_sweep

    # 固定 τ 时，网格里能进入并保持 ±2% 带的 K；失败点一个都没删。
    expected_settled = {
        0.125: [10.0, 12.0, 16.0],
        0.2: [10.0, 12.0, 16.0, 20.0, 24.0, 28.0],
        0.25: [10.0, 12.0, 16.0, 20.0, 24.0, 28.0, 32.0],
        0.375: [10.0, 12.0, 16.0, 20.0, 24.0, 28.0, 32.0, 40.0],
        0.5: [10.0, 12.0, 16.0, 20.0, 24.0, 28.0, 32.0, 40.0],
    }
    for plant_tau, expected_ks in expected_settled.items():
        settled = [
            plant_k
            for plant_k in PARAMETER_SWEEP_K_VALUES
            if metrics[parameter_sweep_case_key(plant_k, plant_tau)].settling_time_s
            is not None
        ]
        assert settled == expected_ks

    settled_keys = [key for key, metric in metrics.items() if metric.settling_time_s is not None]
    failed_keys = [key for key, metric in metrics.items() if metric.settling_time_s is None]
    assert len(settled_keys) == 32
    assert len(failed_keys) == 13
    # 13 个失败 = 5 个低 K 电压不可达 + 8 个振荡未稳。
    assert failed_keys == [
        "k_8_tau_0.125", "k_20_tau_0.125", "k_24_tau_0.125", "k_28_tau_0.125",
        "k_32_tau_0.125", "k_40_tau_0.125",
        "k_8_tau_0.2", "k_32_tau_0.2", "k_40_tau_0.2",
        "k_8_tau_0.25", "k_40_tau_0.25",
        "k_8_tau_0.375",
        "k_8_tau_0.5",
    ]

    # 标称：与 W5 的 Ts=0.01、d=0 基线完全一致。
    nominal = metrics["k_20_tau_0.25"]
    assert nominal.rise_time_s == pytest.approx(0.136605, abs=1e-6)
    assert nominal.overshoot_percent == 0.0
    assert nominal.settling_time_s == pytest.approx(0.310326, abs=1e-6)
    assert nominal.steady_state_error_rad_s < 1e-9
    assert tail_peak_to_peak(results["k_20_tau_0.25"].speed) == 0.0
    assert float(np.max(results["k_20_tau_0.25"].speed)) == pytest.approx(120.0, abs=1e-9)

    # 低 K：给定不可达。所需 15 V > 12 V；8 s 内被限幅在 96 rad/s 附近，
    # SSE 约 24 rad/s，但尾窗 p-p 为 0——只看 p-p 会误以为“没有振荡”。
    for plant_tau in PARAMETER_SWEEP_TAU_VALUES:
        key = parameter_sweep_case_key(8.0, plant_tau)
        result = results[key]
        metric = metrics[key]
        assert metric.rise_time_s is None
        assert metric.settling_time_s is None
        assert metric.overshoot_percent == 0.0
        assert metric.steady_state_error_rad_s == pytest.approx(24.0, abs=1e-3)
        assert metric.steady_state_error_percent == pytest.approx(20.0, abs=1e-3)
        assert tail_peak_to_peak(result.speed) == pytest.approx(0.0, abs=1e-3)
        assert float(np.max(result.speed)) == pytest.approx(96.0, abs=1e-3)
        assert float(np.min(result.speed)) == 0.0
        assert np.max(np.abs(result.voltage)) == pytest.approx(12.0, abs=1e-9)
        assert saturated_time_s_local(result) == pytest.approx(8.0, abs=0.011)

    # K=10：r/K 正好 12 V，能稳定但无稳态电压裕量；τ 越大调节越慢。
    k10_tau025 = metrics["k_10_tau_0.25"]
    assert k10_tau025.settling_time_s == pytest.approx(1.071797, abs=1e-6)
    assert k10_tau025.overshoot_percent == 0.0
    assert k10_tau025.steady_state_error_rad_s < 1e-6
    assert tail_peak_to_peak(results["k_10_tau_0.25"].speed) == pytest.approx(0.0, abs=1e-6)
    assert saturated_time_s_local(results["k_10_tau_0.25"]) == pytest.approx(0.58, abs=1e-9)
    assert metrics["k_10_tau_0.5"].settling_time_s == pytest.approx(2.224845, abs=1e-6)
    assert metrics["k_10_tau_0.5"].steady_state_error_rad_s == pytest.approx(0.000809, abs=1e-6)

    # 快速对象 K=20、τ=0.125：超调不到 1%，但已是 2 拍周期振荡。
    # 尾窗 0.8 s 在 120.000000 与 110.005552 之间交替；SSE=4.935530。
    fast = results["k_20_tau_0.125"]
    fast_metric = metrics["k_20_tau_0.125"]
    assert fast_metric.overshoot_percent == pytest.approx(0.935892, abs=1e-6)
    assert fast_metric.overshoot_percent < 1.0
    assert fast_metric.settling_time_s is None
    assert fast_metric.steady_state_error_rad_s == pytest.approx(4.935530, abs=1e-6)
    assert fast_metric.steady_state_error_percent == pytest.approx(4.112942, abs=1e-6)
    assert tail_peak_to_peak(fast.speed) == pytest.approx(9.994448, abs=1e-6)
    assert float(np.max(fast.speed)) == pytest.approx(121.123071, abs=1e-6)
    tail = fast.speed[-81:]
    assert np.allclose(tail[::2], 120.0, atol=1e-6)
    assert np.allclose(tail[1::2], 110.005552, atol=1e-6)
    # 别名陷阱：每 0.1 s 抽样只看到 120.000，但完整 0.01 s 记录并不稳定。
    assert np.allclose(fast.speed[-81::10], 120.0, atol=1e-6)
    assert saturated_time_s_local(fast) == pytest.approx(4.01, abs=1e-9)

    # 高 K、标称 τ：K=40 也出现 2 拍周期，尾窗在 105.308121 与 120 之间交替。
    high = results["k_40_tau_0.25"]
    high_metric = metrics["k_40_tau_0.25"]
    assert high_metric.settling_time_s is None
    assert high_metric.overshoot_percent == pytest.approx(4.089536, abs=1e-6)
    assert high_metric.steady_state_error_rad_s == pytest.approx(7.436630, abs=1e-6)
    assert tail_peak_to_peak(high.speed) == pytest.approx(14.691879, abs=1e-6)
    assert float(np.max(high.speed)) == pytest.approx(124.907444, abs=1e-6)
    high_tail = high.speed[-81:]
    assert np.allclose(high_tail[::2], 105.308121, atol=1e-6)
    assert np.allclose(high_tail[1::2], 120.0, atol=1e-6)
    assert saturated_time_s_local(high) == pytest.approx(4.01, abs=1e-9)

    # 最严重的网格点：OS 最大、尾窗 p-p 最大；不是简单 2 拍，而是多拍摆动。
    worst = results["k_40_tau_0.125"]
    worst_metric = metrics["k_40_tau_0.125"]
    assert worst_metric.settling_time_s is None
    assert worst_metric.overshoot_percent == pytest.approx(18.159425, abs=1e-6)
    assert worst_metric.steady_state_error_rad_s == pytest.approx(6.439516, abs=1e-6)
    assert tail_peak_to_peak(worst.speed) == pytest.approx(55.809526, abs=1e-6)
    assert float(np.max(worst.speed)) == pytest.approx(141.791310, abs=1e-6)
    assert len(set(np.round(worst.speed[-10:], 3))) > 2
    assert saturated_time_s_local(worst) == pytest.approx(4.99, abs=1e-9)

    # 高 K 并非一定失败：τ 拉长到 0.5 s 后 K=40 能稳、且无超调。
    assert metrics["k_40_tau_0.5"].settling_time_s == pytest.approx(0.163820, abs=1e-6)
    assert metrics["k_40_tau_0.5"].overshoot_percent == 0.0
    assert tail_peak_to_peak(results["k_40_tau_0.5"].speed) == 0.0

    # 边界内侧但已接近边界的点：K=28、τ=0.2 有小超调和小残差，但在 8 s 内稳定。
    near = metrics["k_28_tau_0.2"]
    assert near.settling_time_s == pytest.approx(0.201396, abs=1e-6)
    assert near.overshoot_percent == pytest.approx(0.236738, abs=1e-6)
    assert near.steady_state_error_rad_s == pytest.approx(0.000250, abs=1e-6)
    assert tail_peak_to_peak(results["k_28_tau_0.2"].speed) == pytest.approx(0.047223, abs=1e-5)


def saturated_time_s_local(result) -> float:
    """饱和时长（与 experiments.saturated_time_s 同口径：不含重复的末样本）。"""
    demands = np.abs(result.voltage_unsaturated[:-1])
    limit = result.controller.output_limit
    assert limit is not None
    return float(np.count_nonzero(demands > limit + 1e-12) * result.dt)


@pytest.mark.parametrize(
    ("kwargs", "match"),
    [
        ({"plant_k_values": ()}, "不能为空"),
        ({"plant_k_values": (20.0, 20.0)}, "重复"),
        ({"plant_k_values": (20.0, 0.0)}, "有限正数"),
        ({"plant_k_values": (20.0, math.nan)}, "有限正数"),
        ({"plant_tau_values": ()}, "不能为空"),
        ({"plant_tau_values": (0.25, 0.25)}, "重复"),
        ({"plant_tau_values": (-0.25,)}, "有限正数"),
        ({"plant_tau_values": (math.inf,)}, "有限正数"),
        ({"duration": 0.0}, "有限的正数"),
        ({"duration": math.nan}, "有限的正数"),
        ({"sampling_period": 0.0}, "有限的正数"),
        ({"sampling_period": math.nan}, "有限的正数"),
        ({"sampling_period": 0.03, "duration": 8.0}, "整数倍"),
        ({"setpoint": 0.0}, "有限的正数"),
        ({"setpoint": math.nan}, "有限的正数"),
    ],
)
def test_parameter_sweep_grid_and_condition_validation(kwargs, match):
    with pytest.raises(ValueError, match=match):
        simulate_parameter_sweep(**kwargs)


def test_parameter_sweep_custom_grid_order_gains_and_sampling_period():
    results = simulate_parameter_sweep(
        setpoint=60.0,
        duration=0.4,
        plant_k_values=(20.0, 8.0),
        plant_tau_values=(0.25,),
        sampling_period=0.02,
        kp=2.0,
        ki=0.0,
        kd=0.0,
    )
    assert list(results) == ["k_20_tau_0.25", "k_8_tau_0.25"]
    for key, result in results.items():
        controller = result.controller
        assert result.setpoint == 60.0
        assert result.t[-1] == pytest.approx(0.4)
        assert result.t.size == 21
        assert result.dt == pytest.approx(0.02)
        assert result.measurement_delay_steps == 0
        assert controller.kp == 2.0
        assert controller.ki == 0.0
        assert controller.kd == 0.0
        assert controller.dt == pytest.approx(0.02)
        assert controller.output_limit == 12.0
        assert controller.anti_windup is True
        assert result.motor.K == pytest.approx(20.0 if key.startswith("k_20_") else 8.0)


def test_kd_zero_exploratory_diagnostic_stabilizes_two_cases_but_not_all():
    """关闭 D 的探索性对照（不进入正式 45 案例与正式结论边界）。

    K=20, τ=0.125 与 K=40, τ=0.25 的 2 拍周期在 Kd=0 后消失；
    K=40, τ=0.125 仍然振荡。说明这些失败不能被笼统归因于“只是增益太高”，
    也不能反过来把“关 D”当作修复建议：它只针对其中两类案例，且改变整定。
    """
    results = simulate_parameter_sweep(
        plant_k_values=(20.0, 40.0),
        plant_tau_values=(0.125, 0.25),
        kd=0.0,
    )
    metrics = {
        key: compute_step_metrics(result.t, result.speed, result.setpoint)
        for key, result in results.items()
    }
    assert len(results) == 4
    for result in results.values():
        assert result.controller.kd == 0.0

    fast = metrics["k_20_tau_0.125"]
    assert fast.settling_time_s == pytest.approx(0.256371, abs=1e-6)
    assert fast.overshoot_percent == 0.0
    assert fast.steady_state_error_rad_s < 1e-9
    assert tail_peak_to_peak(results["k_20_tau_0.125"].speed) == pytest.approx(0.0, abs=1e-9)

    high = metrics["k_40_tau_0.25"]
    assert high.settling_time_s == pytest.approx(0.106674, abs=1e-6)
    assert high.overshoot_percent == 0.0
    assert high.steady_state_error_rad_s < 1e-9
    assert tail_peak_to_peak(results["k_40_tau_0.25"].speed) == pytest.approx(0.0, abs=1e-9)

    worst = metrics["k_40_tau_0.125"]
    assert worst.settling_time_s is None
    assert worst.overshoot_percent == pytest.approx(14.313227, abs=1e-6)
    assert worst.steady_state_error_rad_s == pytest.approx(6.981967, abs=1e-6)
    assert tail_peak_to_peak(results["k_40_tau_0.125"].speed) == pytest.approx(
        53.902518, abs=1e-6
    )


def test_aw_off_exploratory_diagnostic_keeps_oscillation_but_moves_the_centre():
    """关 AW 的探索性对照（D 仍开；不进入正式 45 案例）。

    AW 开启时，两个 2 拍案例的尾窗在 120 与较低值之间交替，均值被拉低，
    因此均值型 SSE 看起来很大；关 AW 后均值回到接近 120、SSE 很小，但
    振荡仍在（p-p 与 n/a 不变），且超调更大。SSE 小不能单独当作“已稳定”。
    最严重的 K=40, τ=0.125 关 AW 后也仍然 n/a。
    """
    from dc_motor_lab.closed_loop import simulate_closed_loop
    from dc_motor_lab.control import PIDController
    from dc_motor_lab.model import FirstOrderMotor

    expected = {
        (20.0, 0.125): {
            "overshoot": 16.880688,
            "sse": 0.059228,
            "tail_pp": 9.594883,
            "tail_mean": 119.940772,
            "peak": 140.256825,
        },
        (40.0, 0.25): {
            "overshoot": 18.589158,
            "sse": 0.088877,
            "tail_pp": 14.398080,
            "tail_mean": 119.911123,
            "peak": 142.306990,
        },
        (40.0, 0.125): {
            "overshoot": 24.222171,
            "sse": 0.117136,
            "tail_pp": 57.693150,
            "tail_mean": 120.117136,
            "peak": 149.066605,
        },
    }
    for (plant_k, plant_tau), values in expected.items():
        controller = PIDController(
            kp=1.0,
            ki=5.0,
            kd=0.002,
            dt=0.01,
            output_limit=12.0,
            anti_windup=False,
        )
        result = simulate_closed_loop(
            controller=controller,
            motor=FirstOrderMotor(K=plant_k, tau=plant_tau),
            setpoint=120.0,
            duration=8.0,
            measurement_delay_steps=0,
        )
        metric = compute_step_metrics(result.t, result.speed, result.setpoint)
        assert metric.settling_time_s is None
        assert metric.overshoot_percent == pytest.approx(values["overshoot"], abs=1e-6)
        assert metric.steady_state_error_rad_s == pytest.approx(values["sse"], abs=1e-6)
        assert tail_peak_to_peak(result.speed) == pytest.approx(values["tail_pp"], abs=1e-6)
        assert float(np.mean(result.speed[-81:])) == pytest.approx(
            values["tail_mean"], abs=1e-6
        )
        assert float(np.max(result.speed)) == pytest.approx(values["peak"], abs=1e-6)
        # 均值虽然接近给定（SSE < 0.1 rad/s），尾窗 p-p 仍接近 10–14 rad/s。
        assert tail_peak_to_peak(result.speed) > 9.0


def test_parameter_sweep_metrics_csv_has_conditions_scales_and_blank_failures(
    default_sweep, tmp_path: Path
):
    results, _ = default_sweep
    path = write_parameter_sweep_metrics_csv(
        results, tmp_path / "parameter_sweep_metrics.csv"
    )
    with path.open(encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        rows = list(reader)
        assert reader.fieldnames == [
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
    assert len(rows) == 45
    assert [row["case"] for row in rows] == list(results)
    by_case = {row["case"]: row for row in rows}

    nominal = by_case["k_20_tau_0.25"]
    assert nominal["plant_K_rad_s_per_V"] == "20"
    assert nominal["plant_tau_s"] == "0.25"
    assert nominal["K_scale_vs_nominal"] == "1"
    assert nominal["tau_scale_vs_nominal"] == "1"
    assert nominal["kp"] == "1"
    assert nominal["ki"] == "5"
    assert nominal["kd"] == "0.002"
    assert nominal["ts_s"] == "0.01"
    assert nominal["measurement_delay_steps"] == "0"
    assert nominal["setpoint_rad_s"] == "120"
    assert nominal["duration_s"] == "8"
    assert nominal["voltage_limit_V"] == "12"
    assert nominal["anti_windup"] == "True"
    assert nominal["required_voltage_V"] == "6.000000"
    assert nominal["rise_time_s"] == "0.136605"
    assert nominal["overshoot_percent"] == "0.000000"
    assert nominal["settling_time_s"] == "0.310326"
    assert nominal["tail_peak_to_peak_rad_s"] == "0.000000"
    assert nominal["saturated_time_s"] == "0.150000"

    low_k = by_case["k_8_tau_0.25"]
    assert low_k["K_scale_vs_nominal"] == "0.4"
    assert low_k["required_voltage_V"] == "15.000000"
    assert low_k["rise_time_s"] == ""
    assert low_k["settling_time_s"] == ""
    assert low_k["overshoot_percent"] == "0.000000"
    assert low_k["steady_state_error_rad_s"] == "24.000000"
    assert low_k["steady_state_error_percent"] == "20.000000"
    assert low_k["tail_peak_to_peak_rad_s"] == "0.000000"
    assert low_k["peak_speed_rad_s"] == "96.000000"
    assert low_k["min_speed_rad_s"] == "0.000000"
    assert low_k["peak_applied_voltage_V"] == "12.000000"
    assert low_k["saturated_time_s"] == "8.000000"

    at_limit = by_case["k_10_tau_0.25"]
    assert at_limit["required_voltage_V"] == "12.000000"
    assert at_limit["settling_time_s"] == "1.071797"
    assert at_limit["saturated_time_s"] == "0.580000"

    fast = by_case["k_20_tau_0.125"]
    assert fast["tau_scale_vs_nominal"] == "0.5"
    assert fast["rise_time_s"] == "0.068326"
    assert fast["overshoot_percent"] == "0.935892"
    assert fast["settling_time_s"] == ""
    assert fast["steady_state_error_rad_s"] == "4.935530"
    assert fast["steady_state_error_percent"] == "4.112942"
    assert fast["tail_peak_to_peak_rad_s"] == "9.994448"
    assert fast["peak_speed_rad_s"] == "121.123071"
    assert fast["saturated_time_s"] == "4.010000"

    worst = by_case["k_40_tau_0.125"]
    assert worst["K_scale_vs_nominal"] == "2"
    assert worst["rise_time_s"] == "0.028827"
    assert worst["overshoot_percent"] == "18.159425"
    assert worst["settling_time_s"] == ""
    assert worst["tail_peak_to_peak_rad_s"] == "55.809526"
    assert worst["saturated_time_s"] == "4.990000"


def test_parameter_sweep_traces_csv_preserves_every_sample_and_two_sample_cycle(
    default_sweep, tmp_path: Path
):
    results, _ = default_sweep
    path = write_parameter_sweep_traces_csv(
        results, tmp_path / "parameter_sweep_traces.csv"
    )
    with path.open(encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        rows = list(reader)
        assert reader.fieldnames == [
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
    # 45 个案例 × 801 个 0.01 s 样本；不是抽样后的 0.1 s 视图。
    assert len(rows) == 45 * 801 == 36_045
    counts: dict[str, int] = {}
    for row in rows:
        counts[row["case"]] = counts.get(row["case"], 0) + 1
    assert counts == {key: 801 for key in results}
    assert list(counts)[:3] == ["k_8_tau_0.125", "k_10_tau_0.125", "k_12_tau_0.125"]

    fast_rows = [row for row in rows if row["case"] == "k_20_tau_0.125"]
    assert fast_rows[0]["plant_K_rad_s_per_V"] == "20"
    assert fast_rows[0]["plant_tau_s"] == "0.125"
    assert fast_rows[0]["setpoint_rad_s"] == "120.000000"
    # 7.90–8.00 s：每 0.01 s 的相邻拍在 120.000000 与 110.005552 间交替
    # （数值上有缓慢漂移，故用浮点近似而不是字符串精确相等）。
    cycle_rows = [
        row
        for row in fast_rows
        if 7.9 - 1e-9 <= float(row["time_s"]) <= 8.0 + 1e-9
    ]
    assert [round(float(row["time_s"]), 6) for row in cycle_rows] == [
        round(7.9 + 0.01 * step, 6) for step in range(11)
    ]
    for step, row in enumerate(cycle_rows):
        expected_speed = 120.0 if step % 2 == 0 else 110.005552
        assert float(row["speed_rad_s"]) == pytest.approx(expected_speed, abs=1e-5)
    # 每 0.1 s 抽样（7.2–8.0 s）恰好只落在高拍：全部约 120，全部“看起来稳”。
    every_100ms = [
        row
        for row in fast_rows
        if 7.2 - 1e-9 <= float(row["time_s"]) <= 8.0 + 1e-9
        and abs((float(row["time_s"]) * 10.0) - round(float(row["time_s"]) * 10.0)) < 1e-6
    ]
    assert [round(float(row["time_s"]), 1) for row in every_100ms] == [
        7.2, 7.3, 7.4, 7.5, 7.6, 7.7, 7.8, 7.9, 8.0,
    ]
    for row in every_100ms:
        assert float(row["speed_rad_s"]) == pytest.approx(120.0, abs=1e-6)

    high_rows = [row for row in rows if row["case"] == "k_40_tau_0.25"]
    high_tail = [row for row in high_rows if float(row["time_s"]) >= 7.9 - 1e-9]
    assert float(high_tail[0]["speed_rad_s"]) == pytest.approx(105.308121, abs=1e-5)
    assert float(high_tail[1]["speed_rad_s"]) == pytest.approx(120.0, abs=1e-5)
    # 末样本没有新的控制更新：电压与无限幅需求都复制前一拍；转速是最后区间积分结果。
    assert fast_rows[-1]["voltage_V"] == fast_rows[-2]["voltage_V"]
    assert (
        fast_rows[-1]["voltage_unsaturated_V"]
        == fast_rows[-2]["voltage_unsaturated_V"]
    )
    last = fast_rows[-1]
    assert float(last["speed_rpm"]) == pytest.approx(
        float(last["speed_rad_s"]) * 60.0 / (2.0 * math.pi), rel=1e-5
    )
    assert float(last["voltage_V"]) == pytest.approx(12.0)
