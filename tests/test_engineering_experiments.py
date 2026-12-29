"""W4 工程约束实验的测试：限幅/anti-windup 对照与负载扰动恢复。"""

from __future__ import annotations

import csv
from pathlib import Path

import numpy as np
import pytest

from dc_motor_lab.closed_loop import simulate_closed_loop
from dc_motor_lab.control import PIDController
from dc_motor_lab.experiments import (
    ANTI_WINDUP_CASES,
    load_step_info,
    saturated_time_s,
    simulate_anti_windup_comparison,
    simulate_load_disturbance_comparison,
    write_anti_windup_metrics_csv,
    write_load_disturbance_metrics_csv,
    write_load_disturbance_traces_csv,
)
from dc_motor_lab.metrics import compute_disturbance_metrics, compute_step_metrics


def _step_metrics(results):
    return {
        name: compute_step_metrics(result.t, result.speed, result.setpoint)
        for name, result in results.items()
    }


def _disturbance_metrics(results):
    metrics = {}
    for name, result in results.items():
        t_step, _ = load_step_info(result)
        metrics[name] = compute_disturbance_metrics(
            result.t, result.speed, result.setpoint, t_disturbance=t_step
        )
    return metrics


def test_anti_windup_cases_share_gains_and_conditions():
    results = simulate_anti_windup_comparison()
    assert list(results) == ["unlimited", "limited_no_aw", "limited_aw"]
    assert [case.key for case in ANTI_WINDUP_CASES] == list(results)
    assert [result.controller.output_limit for result in results.values()] == [None, 12.0, 12.0]
    assert [result.controller.anti_windup for result in results.values()] == [True, False, True]
    for name, result in results.items():
        assert result.setpoint == 120.0
        assert result.t[-1] == pytest.approx(4.0)
        assert result.dt == pytest.approx(0.01)
        assert result.controller.kp == 1.0
        assert result.controller.ki == 5.0
        assert result.controller.kd == 0.002

    unlimited = results["unlimited"]
    assert np.max(np.abs(unlimited.voltage)) == pytest.approx(126.0)
    for name in ("limited_no_aw", "limited_aw"):
        result = results[name]
        assert np.max(np.abs(result.voltage)) <= 12.0 + 1e-12
        assert np.max(np.abs(result.voltage_unsaturated)) > 12.0


def test_anti_windup_metrics_show_the_engineering_effect():
    results = simulate_anti_windup_comparison()
    metrics = _step_metrics(results)
    unlimited, no_aw, aw = (metrics["unlimited"], metrics["limited_no_aw"], metrics["limited_aw"])

    # 无限幅参考需要 126 V；它只是理想对照。
    assert unlimited.rise_time_s == pytest.approx(0.022723, abs=1e-6)
    assert unlimited.overshoot_percent == pytest.approx(1.512251, abs=1e-5)
    assert unlimited.settling_time_s == pytest.approx(0.029837, abs=1e-6)

    # 限幅把上升时间拖慢到约 0.137 s；关闭 AW 时出现 27.6% 的积分离谱超调。
    assert no_aw.rise_time_s == pytest.approx(0.136605, abs=1e-6)
    assert no_aw.overshoot_percent == pytest.approx(27.635524, abs=1e-5)
    assert no_aw.settling_time_s == pytest.approx(0.797757, abs=1e-6)
    assert np.max(results["limited_no_aw"].speed) == pytest.approx(153.162628, abs=1e-5)

    # 开启 anti-windup 后同一增益、同一限幅下无超调，调节时间缩短。
    assert aw.rise_time_s == pytest.approx(0.136605, abs=1e-6)
    assert aw.overshoot_percent == pytest.approx(0.0, abs=1e-9)
    assert aw.settling_time_s == pytest.approx(0.310326, abs=1e-6)
    assert aw.settling_time_s < no_aw.settling_time_s
    assert aw.steady_state_error_rad_s < 1e-3

    # 饱和时长由限幅前需求轨迹直接数出，不把最后复制的样本重复计时。
    assert saturated_time_s(results["unlimited"]) == 0.0
    assert saturated_time_s(results["limited_no_aw"]) == pytest.approx(0.25)
    assert saturated_time_s(results["limited_aw"]) == pytest.approx(0.15)


def test_write_anti_windup_metrics_csv_has_expected_rows_and_blanks(tmp_path: Path):
    results = simulate_anti_windup_comparison()
    path = write_anti_windup_metrics_csv(results, tmp_path / "aw.csv")
    with path.open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))

    assert [row["case"] for row in rows] == ["unlimited", "limited_no_aw", "limited_aw"]
    assert [row["voltage_limit_V"] for row in rows] == ["", "12", "12"]
    assert [row["anti_windup"] for row in rows] == ["", "False", "True"]
    assert [row["saturated_time_s"] for row in rows] == ["0.000000", "0.250000", "0.150000"]
    assert float(rows[0]["rise_time_s"]) == pytest.approx(0.022723)
    assert float(rows[0]["overshoot_percent"]) == pytest.approx(1.512251)
    assert rows[0]["peak_applied_voltage_V"] == "126.000000"
    assert float(rows[1]["overshoot_percent"]) == pytest.approx(27.635524)
    assert float(rows[1]["settling_time_s"]) == pytest.approx(0.797757)
    assert float(rows[1]["peak_speed_rad_s"]) == pytest.approx(153.162628)
    assert float(rows[1]["peak_voltage_demand_V"]) == pytest.approx(126.0)
    assert float(rows[1]["peak_applied_voltage_V"]) == pytest.approx(12.0)
    assert float(rows[2]["overshoot_percent"]) == pytest.approx(0.0)
    assert float(rows[2]["settling_time_s"]) == pytest.approx(0.310326)
    assert float(rows[2]["peak_voltage_demand_V"]) == pytest.approx(120.0)


def test_anti_windup_experiment_validates_conditions():
    with pytest.raises(ValueError):
        simulate_anti_windup_comparison(duration=0.005, dt=0.01)
    with pytest.raises(ValueError):
        simulate_anti_windup_comparison(kp=-1.0)


def test_load_disturbance_comparison_matches_expected_recovery():
    results = simulate_load_disturbance_comparison()
    assert list(results) == ["P", "PI", "PID"]
    for name, result in results.items():
        assert result.setpoint == 120.0
        assert result.t[-1] == pytest.approx(5.0)
        assert result.dt == pytest.approx(0.01)
        controller = result.controller
        assert controller.output_limit == 12.0
        assert controller.anti_windup is True
        # 阶跃前 0，t=2.0 s 起为 0.4 N·m（最后一拍区间也被施加）。
        assert result.load_torque[0] == 0.0
        assert result.load_torque[199] == 0.0
        assert result.load_torque[200] == pytest.approx(0.4)
        assert result.load_torque[-1] == pytest.approx(0.4)
        t_step, torque = load_step_info(result)
        assert t_step == pytest.approx(2.0)
        assert torque == pytest.approx(0.4)

    metrics = _disturbance_metrics(results)
    p, pi, pid = metrics["P"], metrics["PI"], metrics["PID"]
    assert p.max_drop_rad_s == pytest.approx(9.523810, abs=1e-6)
    assert p.recovery_time_s is None
    assert p.steady_state_error_rad_s == pytest.approx(9.523810, abs=1e-6)
    assert p.steady_state_error_percent == pytest.approx(7.936508, abs=1e-5)

    assert pi.max_drop_rad_s == pytest.approx(3.568337, abs=1e-6)
    assert pi.recovery_time_s == pytest.approx(0.108272, abs=1e-6)
    assert pi.steady_state_error_rad_s < 1e-4
    assert pid.max_drop_rad_s == pytest.approx(3.446390, abs=1e-6)
    assert pid.recovery_time_s == pytest.approx(0.111712, abs=1e-6)
    assert pid.steady_state_error_rad_s < 1e-4

    # D 让最大跌落略小，但这里恢复反而略慢；不夸大小为“明显更好”。
    assert pid.max_drop_rad_s < pi.max_drop_rad_s
    assert pi.max_drop_rad_s - pid.max_drop_rad_s < 0.2
    assert pid.recovery_time_s > pi.recovery_time_s
    assert pid.recovery_time_s - pi.recovery_time_s < 0.01


def test_write_load_disturbance_metrics_and_traces(tmp_path: Path):
    results = simulate_load_disturbance_comparison()
    metrics_path = write_load_disturbance_metrics_csv(results, tmp_path / "load_metrics.csv")
    with metrics_path.open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))

    assert [row["controller"] for row in rows] == ["P", "PI", "PID"]
    assert [row["voltage_limit_V"] for row in rows] == ["12", "12", "12"]
    assert [row["anti_windup"] for row in rows] == ["True", "True", "True"]
    assert [row["load_step_time_s"] for row in rows] == ["2", "2", "2"]
    assert [row["load_step_torque_Nm"] for row in rows] == ["0.4", "0.4", "0.4"]
    assert rows[0]["recovery_time_s"] == ""
    assert float(rows[0]["max_drop_rad_s"]) == pytest.approx(9.523810)
    assert float(rows[0]["max_drop_percent"]) == pytest.approx(7.936508)
    assert float(rows[0]["steady_state_error_rad_s"]) == pytest.approx(9.523809524)
    assert float(rows[1]["recovery_time_s"]) == pytest.approx(0.108272)
    assert float(rows[2]["recovery_time_s"]) == pytest.approx(0.111712)
    assert float(rows[2]["max_drop_rad_s"]) == pytest.approx(3.446390)

    traces_path = write_load_disturbance_traces_csv(results, tmp_path / "load_traces.csv")
    with traces_path.open(encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        assert reader.fieldnames == [
            "controller",
            "time_s",
            "setpoint_rad_s",
            "speed_rad_s",
            "speed_rpm",
            "voltage_V",
            "voltage_unsaturated_V",
            "load_torque_Nm",
        ]
        trace_rows = list(reader)
    assert len(trace_rows) == sum(result.t.size for result in results.values())
    p_rows = [row for row in trace_rows if row["controller"] == "P"]
    assert len(p_rows) == 501
    assert p_rows[0]["time_s"] == "0.000000"
    assert p_rows[-1]["time_s"] == "5.000000"
    at_step = next(row for row in p_rows if row["time_s"] == "2.000000")
    before_step = next(row for row in p_rows if row["time_s"] == "1.990000")
    assert float(at_step["load_torque_Nm"]) == pytest.approx(0.4)
    assert float(before_step["load_torque_Nm"]) == 0.0
    assert float(p_rows[-1]["speed_rad_s"]) == pytest.approx(110.476190, abs=1e-5)
    assert float(p_rows[-1]["voltage_V"]) == pytest.approx(9.523810, abs=1e-5)


def test_load_step_info_requires_a_step_and_experiment_validates_window():
    no_load = simulate_closed_loop(PIDController(), duration=0.2)
    with pytest.raises(ValueError):
        load_step_info(no_load)
    with pytest.raises(ValueError):
        simulate_load_disturbance_comparison(load_step_time=5.0)
    with pytest.raises(ValueError):
        simulate_load_disturbance_comparison(load_step_time=-0.1)
    with pytest.raises(ValueError):
        simulate_load_disturbance_comparison(duration=0.005, dt=0.01)
