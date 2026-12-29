"""开环实验数据、CSV 输出与可复现性的测试。"""

from __future__ import annotations

import csv
import math
from pathlib import Path

import numpy as np
import pytest

from dc_motor_lab.experiments import (
    OpenLoopResult,
    simulate_open_loop_step,
    time_grid,
    write_open_loop_csv,
)
from dc_motor_lab.model import NOMINAL_MOTOR, FirstOrderMotor, rad_per_s_to_rpm


def test_time_grid_has_endpoints_and_uniform_steps() -> None:
    t = time_grid(1.5, 0.001)

    assert len(t) == 1501
    assert t[0] == 0.0
    assert t[-1] == pytest.approx(1.5)
    assert np.allclose(np.diff(t), 0.001, rtol=0.0, atol=1e-12)
    assert t.dtype == np.float64


@pytest.mark.parametrize(
    "duration, dt",
    [
        (0.0, 0.001),
        (-1.0, 0.001),
        (1.0, 0.0),
        (1.0, -0.001),
        (math.nan, 0.001),
        (1.0, math.inf),
        (0.0001, 0.001),
    ],
)
def test_time_grid_rejects_invalid_values(duration: float, dt: float) -> None:
    with pytest.raises(ValueError):
        time_grid(duration, dt)


def test_default_open_loop_step_matches_the_analytic_expectations() -> None:
    result = simulate_open_loop_step()

    assert isinstance(result, OpenLoopResult)
    assert result.motor is NOMINAL_MOTOR
    assert result.voltage == 6.0
    assert len(result.t) == 1501
    assert result.omega[0] == pytest.approx(0.0, abs=1e-15)
    assert result.omega[-1] == pytest.approx(120.0, rel=2.5e-3)  # 6τ 时还剩 e^-6
    assert result.steady_state_speed == pytest.approx(120.0)
    assert result.speed_at_tau == pytest.approx(120.0 * (1.0 - math.exp(-1.0)), rel=1e-12)
    assert result.speed_rpm[-1] == pytest.approx(rad_per_s_to_rpm(result.omega[-1]), rel=1e-12)
    assert result.omega[-1] <= 120.0


def test_open_loop_step_accepts_custom_duration_and_dt() -> None:
    result = simulate_open_loop_step(voltage=3.0, duration=0.5, dt=0.01)

    assert len(result.t) == 51
    assert result.t[-1] == pytest.approx(0.5)
    assert result.steady_state_speed == pytest.approx(60.0)
    assert result.omega[-1] == pytest.approx(60.0 * (1.0 - math.exp(-2.0)), rel=1e-12)


def test_open_loop_step_rejects_voltage_outside_the_limit() -> None:
    with pytest.raises(ValueError, match="电压限幅"):
        simulate_open_loop_step(voltage=12.5)

    # 边界值本身允许使用，但必须由调用者保证不越界。
    assert simulate_open_loop_step(voltage=12.0).steady_state_speed == pytest.approx(240.0)


def test_load_gain_is_used_when_steady_state_is_queried() -> None:
    heavy_motor = FirstOrderMotor(K=20.0, tau=0.25, u_max=12.0, load_gain=100.0)
    result = simulate_open_loop_step(motor=heavy_motor, voltage=6.0)

    assert result.steady_state_speed == pytest.approx(120.0)  # 开环阶跃本身不加载
    assert heavy_motor.steady_state_speed(6.0, load_torque=0.02) == pytest.approx(118.0)


def test_write_open_loop_csv_has_units_header_and_matching_rows(tmp_path: Path) -> None:
    result = simulate_open_loop_step(voltage=6.0, duration=0.5, dt=0.01)
    path = write_open_loop_csv(result, tmp_path / "nested" / "open_loop.csv")

    assert path.exists()
    with path.open(newline="", encoding="utf-8") as handle:
        rows = list(csv.reader(handle))
    header, data = rows[0], rows[1:]

    assert header == ["time_s", "voltage_V", "speed_rad_s", "speed_rpm"]
    assert len(data) == len(result.t)
    assert float(data[0][0]) == pytest.approx(0.0)
    assert float(data[0][1]) == pytest.approx(6.0)
    assert float(data[0][2]) == pytest.approx(0.0)
    assert float(data[-1][0]) == pytest.approx(0.5)
    assert float(data[-1][2]) == pytest.approx(result.omega[-1], rel=1e-9)
    assert float(data[-1][3]) == pytest.approx(result.speed_rpm[-1], rel=1e-5)
