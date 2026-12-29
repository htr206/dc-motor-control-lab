"""W5 数字实现实验：采样周期、一拍测量延迟、调节时间新口径与尾窗诊断。"""

from __future__ import annotations

import csv
import math
from pathlib import Path

import numpy as np
import pytest

from dc_motor_lab.experiments import (
    SAMPLING_DELAY_DURATION,
    SAMPLING_DELAY_PERIODS,
    SAMPLING_DELAY_STEPS,
    sampling_delay_case_key,
    saturated_time_s,
    simulate_sampling_delay_comparison,
    write_sampling_delay_metrics_csv,
    write_sampling_delay_traces_csv,
)
from dc_motor_lab.metrics import (
    compute_step_metrics,
    settling_time,
    tail_peak_to_peak,
)


def _step_metrics(results):
    return {
        name: compute_step_metrics(result.t, result.speed, result.setpoint)
        for name, result in results.items()
    }


def test_w5_default_grid_is_the_documented_design():
    assert SAMPLING_DELAY_PERIODS == (0.01, 0.02, 0.025, 0.05, 0.1)
    assert SAMPLING_DELAY_STEPS == (0, 1)
    assert SAMPLING_DELAY_DURATION == 8.0
    assert sampling_delay_case_key(0.025, 1) == "ts_0.025_delay_1"


def test_sampling_delay_cases_share_gains_conditions_and_duration():
    results = simulate_sampling_delay_comparison()
    expected_keys = [
        sampling_delay_case_key(ts, delay)
        for delay in SAMPLING_DELAY_STEPS
        for ts in SAMPLING_DELAY_PERIODS
    ]
    assert list(results) == expected_keys
    assert len(results) == 10

    for delay in SAMPLING_DELAY_STEPS:
        for ts in SAMPLING_DELAY_PERIODS:
            result = results[sampling_delay_case_key(ts, delay)]
            controller = result.controller
            assert result.dt == pytest.approx(ts)
            assert result.measurement_delay_steps == delay
            assert result.t[-1] == pytest.approx(8.0)
            assert result.t.size == int(round(8.0 / ts)) + 1
            assert result.setpoint == 120.0
            assert result.speed[0] == 0.0
            assert np.allclose(result.load_torque, 0.0)
            assert controller.dt == pytest.approx(ts)
            assert controller.kp == 1.0
            assert controller.ki == 5.0
            assert controller.kd == 0.002
            assert controller.output_limit == 12.0
            assert controller.anti_windup is True
            assert np.max(np.abs(result.voltage)) <= 12.0 + 1e-12
            assert np.max(np.abs(result.voltage_unsaturated)) > 12.0

    # 一拍延迟是“一个采样周期”：Ts=0.02 时是 20 ms，Ts=0.1 时是 100 ms。
    for ts in SAMPLING_DELAY_PERIODS:
        delayed = results[sampling_delay_case_key(ts, 1)]
        assert delayed.dt * delayed.measurement_delay_steps == pytest.approx(ts)


def test_sampling_delay_metrics_separate_settled_from_oscillatory_cases():
    results = simulate_sampling_delay_comparison()
    metrics = _step_metrics(results)

    # 新口径下，只有这三个案例在 8 s 记录内进入并保持在 ±2% 带。
    settled = [name for name, metric in metrics.items() if metric.settling_time_s is not None]
    assert settled == [
        "ts_0.01_delay_0",
        "ts_0.02_delay_0",
        "ts_0.01_delay_1",
    ]

    base = metrics["ts_0.01_delay_0"]
    assert base.rise_time_s == pytest.approx(0.136605, abs=1e-6)
    assert base.overshoot_percent == 0.0
    assert base.settling_time_s == pytest.approx(0.310326, abs=1e-6)
    assert base.steady_state_error_rad_s < 1e-6
    assert tail_peak_to_peak(results["ts_0.01_delay_0"].speed) == 0.0
    assert saturated_time_s(results["ts_0.01_delay_0"]) == pytest.approx(0.15)

    # 同一 Ts 下加一拍 10 ms 延迟：仍然稳定，但调节时间约增加 6.6%。
    one_step = metrics["ts_0.01_delay_1"]
    assert one_step.overshoot_percent == 0.0
    assert one_step.settling_time_s == pytest.approx(0.330906, abs=1e-6)
    assert one_step.settling_time_s > base.settling_time_s
    assert tail_peak_to_peak(results["ts_0.01_delay_1"].speed) == 0.0
    assert saturated_time_s(results["ts_0.01_delay_1"]) == pytest.approx(0.16)

    # Ts=0.02、无延迟：小超调但能稳定；尾窗峰峰值远小于 1 rad/s。
    ts02 = metrics["ts_0.02_delay_0"]
    assert ts02.overshoot_percent == pytest.approx(0.482029, abs=1e-5)
    assert ts02.settling_time_s == pytest.approx(0.380944, abs=1e-6)
    assert ts02.steady_state_error_rad_s == pytest.approx(0.010800, abs=1e-5)
    assert tail_peak_to_peak(results["ts_0.02_delay_0"].speed) == pytest.approx(
        0.901476, abs=1e-5
    )
    # 末尾仍在 ±2% 带内缓慢衰减（SSE 约 0.011 rad/s 来自尾窗均值）。
    assert abs(float(results["ts_0.02_delay_0"].speed[-1]) - 120.0) < 2.4

    # Ts=0.02、一拍 20 ms 延迟：持续振荡。修复前末尾单个带内样本会误报
    # 7.992227 s；现在默认 min_inside_samples=2，必须返回 None。
    ts02d1 = metrics["ts_0.02_delay_1"]
    assert ts02d1.overshoot_percent == pytest.approx(4.754586, abs=1e-5)
    assert ts02d1.settling_time_s is None
    assert ts02d1.steady_state_error_rad_s == pytest.approx(9.820554, abs=1e-5)
    assert tail_peak_to_peak(results["ts_0.02_delay_1"].speed) == pytest.approx(
        31.412723, abs=1e-5
    )
    assert float(np.max(results["ts_0.02_delay_1"].speed)) == pytest.approx(
        125.705503, abs=1e-5
    )
    assert saturated_time_s(results["ts_0.02_delay_1"]) == pytest.approx(4.08)
    # 旧的“末尾只要有一个带内样本”口径能复现误报，证明回归测试确实覆盖了 bug。
    assert settling_time(
        results["ts_0.02_delay_1"].t,
        results["ts_0.02_delay_1"].speed,
        results["ts_0.02_delay_1"].setpoint,
        min_inside_samples=1,
    ) == pytest.approx(7.992227, abs=1e-6)

    # Ts=0.025、无延迟：超调不到 1%，却已持续振荡；仅看 peak overshoot 会漏判。
    ts025 = metrics["ts_0.025_delay_0"]
    assert ts025.overshoot_percent == pytest.approx(0.835058, abs=1e-5)
    assert ts025.overshoot_percent < 1.0
    assert ts025.settling_time_s is None
    assert ts025.steady_state_error_rad_s == pytest.approx(6.480040, abs=1e-5)
    assert tail_peak_to_peak(results["ts_0.025_delay_0"].speed) == pytest.approx(
        13.968844, abs=1e-5
    )

    # Ts=0.1 的一拍延迟比无延迟的 SSE 更小，但尾窗峰峰值更大：
    # 均值型稳态误差不能单独用来判断“已经稳定”。
    ts01_d0 = metrics["ts_0.1_delay_0"]
    ts01_d1 = metrics["ts_0.1_delay_1"]
    assert ts01_d0.settling_time_s is None
    assert ts01_d1.settling_time_s is None
    assert ts01_d1.steady_state_error_rad_s < ts01_d0.steady_state_error_rad_s
    assert (
        tail_peak_to_peak(results["ts_0.1_delay_1"].speed)
        > tail_peak_to_peak(results["ts_0.1_delay_0"].speed)
    )
    assert tail_peak_to_peak(results["ts_0.1_delay_1"].speed) == pytest.approx(
        223.286769, abs=1e-5
    )
    assert float(np.min(results["ts_0.1_delay_1"].speed)) == pytest.approx(
        -57.917221, abs=1e-5
    )
    assert float(np.max(results["ts_0.1_delay_1"].speed)) == pytest.approx(
        180.076596, abs=1e-5
    )


def test_sampling_delay_custom_grid_is_configurable_and_delay_major():
    results = simulate_sampling_delay_comparison(
        setpoint=60.0,
        duration=0.2,
        sampling_periods=(0.02, 0.01),
        delay_steps=(1, 0),
        kp=2.0,
        ki=0.0,
        kd=0.0,
    )
    assert list(results) == [
        "ts_0.02_delay_1",
        "ts_0.01_delay_1",
        "ts_0.02_delay_0",
        "ts_0.01_delay_0",
    ]
    for result in results.values():
        assert result.t[-1] == pytest.approx(0.2)
        assert result.setpoint == 60.0
        assert result.controller.kp == 2.0
        assert result.controller.ki == 0.0
        assert result.controller.kd == 0.0
        assert result.controller.output_limit == 12.0
        assert result.controller.anti_windup is True


@pytest.mark.parametrize(
    ("kwargs", "match"),
    [
        ({"sampling_periods": ()}, "不能为空"),
        ({"sampling_periods": (0.01, 0.01)}, "重复"),
        ({"sampling_periods": (0.03,)}, "整数倍"),
        ({"sampling_periods": (0.0,)}, "有限正数"),
        ({"sampling_periods": (math.nan,)}, "有限正数"),
        ({"delay_steps": ()}, "不能为空"),
        ({"delay_steps": (0, 0)}, "重复"),
        ({"delay_steps": (-1,)}, "非负整数"),
        ({"delay_steps": (True,)}, "非负整数"),
        ({"delay_steps": (1.5,)}, "非负整数"),
        ({"duration": 0.0}, "有限的正数"),
        ({"duration": math.nan}, "有限的正数"),
    ],
)
def test_sampling_delay_grid_validation(kwargs, match):
    with pytest.raises(ValueError, match=match):
        simulate_sampling_delay_comparison(**kwargs)


def test_sampling_delay_metrics_csv_has_blank_settling_and_tail_diagnostics(tmp_path):
    results = simulate_sampling_delay_comparison()
    path = write_sampling_delay_metrics_csv(
        results, tmp_path / "sampling_delay_metrics.csv"
    )
    with path.open(encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        rows = list(reader)
        assert reader.fieldnames == [
            "case",
            "kp",
            "ki",
            "kd",
            "ts_s",
            "measurement_delay_steps",
            "measurement_delay_s",
            "setpoint_rad_s",
            "duration_s",
            "voltage_limit_V",
            "anti_windup",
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
    assert len(rows) == 10
    assert [row["case"] for row in rows] == list(results)
    by_case = {row["case"]: row for row in rows}

    base = by_case["ts_0.01_delay_0"]
    assert base["ts_s"] == "0.01"
    assert base["measurement_delay_steps"] == "0"
    assert base["measurement_delay_s"] == "0"
    assert base["duration_s"] == "8"
    assert base["kp"] == "1"
    assert base["ki"] == "5"
    assert base["kd"] == "0.002"
    assert base["voltage_limit_V"] == "12"
    assert base["anti_windup"] == "True"
    assert base["rise_time_s"] == "0.136605"
    assert base["overshoot_percent"] == "0.000000"
    assert base["settling_time_s"] == "0.310326"
    assert base["tail_peak_to_peak_rad_s"] == "0.000000"
    assert base["peak_applied_voltage_V"] == "12.000000"
    assert base["saturated_time_s"] == "0.150000"

    delayed = by_case["ts_0.02_delay_1"]
    assert delayed["measurement_delay_s"] == "0.02"
    assert delayed["settling_time_s"] == ""
    assert delayed["steady_state_error_rad_s"] == "9.820554"
    assert delayed["tail_peak_to_peak_rad_s"] == "31.412723"
    assert delayed["peak_speed_rad_s"] == "125.705503"
    assert delayed["saturated_time_s"] == "4.080000"

    big_delay = by_case["ts_0.1_delay_1"]
    assert big_delay["tail_peak_to_peak_rad_s"] == "223.286769"
    assert big_delay["min_speed_rad_s"] == "-57.917221"
    assert big_delay["settling_time_s"] == ""


def test_sampling_delay_traces_csv_records_the_measurement_used(tmp_path):
    results = simulate_sampling_delay_comparison()
    path = write_sampling_delay_traces_csv(
        results, tmp_path / "sampling_delay_traces.csv"
    )
    with path.open(encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        rows = list(reader)
        assert reader.fieldnames == [
            "case",
            "ts_s",
            "measurement_delay_steps",
            "time_s",
            "setpoint_rad_s",
            "speed_rad_s",
            "speed_rpm",
            "measurement_rad_s",
            "voltage_V",
            "voltage_unsaturated_V",
        ]
    assert len(rows) == 3530
    assert {row["case"] for row in rows} == set(results)

    delayed = [row for row in rows if row["case"] == "ts_0.02_delay_1"]
    base = [row for row in rows if row["case"] == "ts_0.02_delay_0"]
    assert len(delayed) == 401
    assert len(base) == 401
    assert delayed[0]["measurement_delay_steps"] == "1"
    assert delayed[0]["ts_s"] == "0.02"
    by_time = {row["time_s"]: row for row in delayed}
    base_by_time = {row["time_s"]: row for row in base}

    # t=0.02（第 2 拍）：延迟控制器读到的仍是 t=0 的 0 rad/s；
    # 无延迟控制器读到的已是 t=0.02 的转速（正数）。
    assert float(by_time["0.020000"]["speed_rad_s"]) > 1.0
    assert float(by_time["0.020000"]["measurement_rad_s"]) == pytest.approx(0.0)
    assert float(by_time["0.020000"]["measurement_rad_s"]) == pytest.approx(
        float(by_time["0.000000"]["speed_rad_s"])
    )
    # t=0.04（第 3 拍）：延迟控制器读到 t=0.02 的转速。
    assert float(by_time["0.040000"]["measurement_rad_s"]) == pytest.approx(
        float(by_time["0.020000"]["speed_rad_s"])
    )
    # 无延迟对照：t=0.02 与 t=0.04 的测量值与同拍转速一致。
    assert float(base_by_time["0.020000"]["measurement_rad_s"]) == pytest.approx(
        float(base_by_time["0.020000"]["speed_rad_s"])
    )
    assert float(base_by_time["0.040000"]["measurement_rad_s"]) == pytest.approx(
        float(base_by_time["0.040000"]["speed_rad_s"])
    )
    # 末尾没有新控制更新，measurement 与 voltage 一样复制前一区间。
    assert delayed[-1]["measurement_rad_s"] == delayed[-2]["measurement_rad_s"]
    assert float(delayed[1]["speed_rpm"]) == pytest.approx(
        float(delayed[1]["speed_rad_s"]) * 60.0 / (2.0 * math.pi), rel=1e-5
    )
