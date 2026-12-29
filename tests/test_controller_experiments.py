"""P/PI/PID 对比实验与 CSV 输出的测试。"""

from __future__ import annotations

import csv
from pathlib import Path

import numpy as np
import pytest

from dc_motor_lab.closed_loop import simulate_closed_loop
from dc_motor_lab.experiments import (
    CONTROLLER_SPECS,
    simulate_controller_comparison,
    write_closed_loop_csv,
    write_controller_metrics_csv,
)
from dc_motor_lab.metrics import compute_step_metrics


def test_controller_specs_share_gains_except_the_term_under_test():
    assert [spec.name for spec in CONTROLLER_SPECS] == ["P", "PI", "PID"]
    assert CONTROLLER_SPECS[0].kp == CONTROLLER_SPECS[1].kp == CONTROLLER_SPECS[2].kp == 1.0
    assert CONTROLLER_SPECS[0].ki == 0.0
    assert CONTROLLER_SPECS[1].ki == CONTROLLER_SPECS[2].ki == 5.0
    assert CONTROLLER_SPECS[0].kd == CONTROLLER_SPECS[1].kd == 0.0
    assert CONTROLLER_SPECS[2].kd == 0.002


def test_comparison_runs_under_identical_conditions():
    results = simulate_controller_comparison()
    assert list(results) == ["P", "PI", "PID"]
    for name, result in results.items():
        controller = result.controller
        assert result.setpoint == 120.0
        assert result.t[-1] == pytest.approx(4.0)
        assert controller.dt == 0.01
        assert controller.output_limit == 12.0
        assert controller.anti_windup is True
        assert np.max(np.abs(result.voltage)) <= 12.0 + 1e-12

    p_metrics = compute_step_metrics(
        results["P"].t, results["P"].speed, results["P"].setpoint
    )
    pi_metrics = compute_step_metrics(
        results["PI"].t, results["PI"].speed, results["PI"].setpoint
    )
    pid_metrics = compute_step_metrics(
        results["PID"].t, results["PID"].speed, results["PID"].setpoint
    )
    assert p_metrics.steady_state_error_percent == pytest.approx(4.7619, abs=0.01)
    assert p_metrics.settling_time_s is None
    assert pi_metrics.steady_state_error_rad_s < 1e-2
    assert pid_metrics.steady_state_error_rad_s < 1e-2
    # 这组参数下 D 只带来很小的调节时间改善；测试不夸大为数量级提升。
    assert pi_metrics.settling_time_s is not None
    assert pid_metrics.settling_time_s is not None
    assert pid_metrics.settling_time_s < pi_metrics.settling_time_s
    assert pi_metrics.settling_time_s - pid_metrics.settling_time_s < 0.1


def test_comparison_can_explicitly_disable_limit_and_anti_windup():
    results = simulate_controller_comparison(
        duration=1.0, output_limit=None, anti_windup=False
    )
    for result in results.values():
        assert result.controller.output_limit is None
        assert result.controller.anti_windup is False
    assert np.max(results["PID"].voltage) > 12.0
    assert np.max(results["PID"].voltage) == pytest.approx(126.0)


def test_write_closed_loop_csv_round_trips_columns(tmp_path: Path):
    controller = simulate_controller_comparison(duration=0.2)["PID"].controller
    result = simulate_closed_loop(controller, duration=0.2, setpoint=60.0)
    path = write_closed_loop_csv(result, tmp_path / "trace.csv")
    assert path.is_file()

    data = np.genfromtxt(path, delimiter=",", names=True)
    assert data.size == result.t.size
    assert data.dtype.names == (
        "time_s",
        "setpoint_rad_s",
        "speed_rad_s",
        "speed_rpm",
        "voltage_V",
        "voltage_unsaturated_V",
        "load_torque_Nm",
    )
    assert np.allclose(data["time_s"], result.t)
    assert np.allclose(data["setpoint_rad_s"], 60.0)
    assert np.allclose(data["speed_rad_s"], result.speed)
    assert np.allclose(data["speed_rpm"], result.speed_rpm)
    assert np.allclose(data["voltage_V"], result.voltage)
    assert np.allclose(data["voltage_unsaturated_V"], result.voltage_unsaturated)
    assert np.allclose(data["load_torque_Nm"], 0.0)


def test_write_controller_metrics_csv_has_expected_rows_and_blanks(tmp_path: Path):
    results = simulate_controller_comparison()
    path = write_controller_metrics_csv(results, tmp_path / "metrics.csv")
    with path.open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))

    assert [row["controller"] for row in rows] == ["P", "PI", "PID"]
    assert [row["kp"] for row in rows] == ["1", "1", "1"]
    assert [row["ki"] for row in rows] == ["0", "5", "5"]
    assert [row["kd"] for row in rows] == ["0", "0", "0.002"]
    assert [row["ts_s"] for row in rows] == ["0.01", "0.01", "0.01"]
    assert [row["voltage_limit_V"] for row in rows] == ["12", "12", "12"]
    assert [row["anti_windup"] for row in rows] == ["True", "True", "True"]
    p_row, pi_row, pid_row = rows
    assert p_row["settling_time_s"] == ""
    assert float(p_row["rise_time_s"]) == pytest.approx(0.136605)
    assert float(p_row["overshoot_percent"]) == pytest.approx(0.0)
    assert float(p_row["steady_state_error_rad_s"]) == pytest.approx(5.714286)
    assert float(p_row["steady_state_error_percent"]) == pytest.approx(4.761905)
    assert float(pi_row["settling_time_s"]) == pytest.approx(0.335887)
    assert float(pid_row["settling_time_s"]) == pytest.approx(0.310326)
    assert float(pid_row["overshoot_percent"]) == pytest.approx(0.0)


def test_comparison_validates_shared_conditions():
    with pytest.raises(ValueError):
        simulate_controller_comparison(duration=0.005, dt=0.01)
    with pytest.raises(ValueError):
        simulate_controller_comparison(output_limit=-1.0)
