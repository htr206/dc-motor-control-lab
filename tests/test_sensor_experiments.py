"""W7 传感器模型、噪声/量化 Monte Carlo 与结果 CSV 的测试。"""

from __future__ import annotations

import csv
import math
from collections import Counter
from pathlib import Path

import numpy as np
import pytest

from dc_motor_lab.closed_loop import simulate_closed_loop
from dc_motor_lab.control import PIDController
from dc_motor_lab.experiments import (
    SENSOR_ENCODER_COUNTS,
    SENSOR_METRIC_FIELDS,
    SENSOR_NOISE_REPLICATES,
    SENSOR_NOISE_SEED_BASE,
    SENSOR_NOISE_STD_VALUES,
    simulate_noise_quantization,
    sensor_quantization_step,
    noise_quantization_case_key,
    write_noise_quantization_metrics_csv,
    write_noise_quantization_replicates_csv,
    write_noise_quantization_traces_csv,
)

DEFAULT_CASE_KEYS = [
    "noise_pi_sigma_0",
    "noise_pid_sigma_0",
    "noise_pi_sigma_0.25",
    "noise_pid_sigma_0.25",
    "noise_pi_sigma_0.5",
    "noise_pid_sigma_0.5",
    "noise_pi_sigma_1",
    "noise_pid_sigma_1",
    "noise_pi_sigma_2",
    "noise_pid_sigma_2",
    "noise_pi_sigma_4",
    "noise_pid_sigma_4",
    "quant_pi_counts_4096",
    "quant_pid_counts_4096",
    "quant_pi_counts_1024",
    "quant_pid_counts_1024",
    "quant_pi_counts_512",
    "quant_pid_counts_512",
    "quant_pi_counts_256",
    "quant_pid_counts_256",
    "quant_pi_counts_128",
    "quant_pid_counts_128",
    "quant_pi_counts_64",
    "quant_pid_counts_64",
]
DEFAULT_SEEDS = tuple(range(SENSOR_NOISE_SEED_BASE, SENSOR_NOISE_SEED_BASE + 30))


@pytest.fixture(scope="module")
def sensor_experiment():
    return simulate_noise_quantization()


def _read_csv(path: Path) -> tuple[list[str], list[dict[str, str]]]:
    with path.open(encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        header = list(reader.fieldnames or [])
        rows = list(reader)
    return header, rows


# ---------------------------------------------------------------------------
# 传感器模型（closed_loop）
# ---------------------------------------------------------------------------


def test_sensor_quantization_step_and_case_keys() -> None:
    assert sensor_quantization_step(4096, 0.01) == pytest.approx(
        2.0 * math.pi / (4096 * 0.01), abs=1e-12
    )
    assert sensor_quantization_step(128, 0.01) == pytest.approx(4.908738521, abs=1e-9)
    assert sensor_quantization_step(64, 0.01) == pytest.approx(9.817477043, abs=1e-9)
    assert sensor_quantization_step(2, 0.5) == pytest.approx(2.0 * math.pi)

    assert noise_quantization_case_key("noise", "PI", 0.0) == "noise_pi_sigma_0"
    assert noise_quantization_case_key("noise", "PID", 0.25) == "noise_pid_sigma_0.25"
    assert (
        noise_quantization_case_key("quantization", "PID", 0.0, 1024)
        == "quant_pid_counts_1024"
    )
    with pytest.raises(ValueError):
        noise_quantization_case_key("unknown", "PI", 1.0)
    with pytest.raises(ValueError):
        noise_quantization_case_key("quantization", "PI", 0.0)


@pytest.mark.parametrize(
    ("counts", "ts"),
    [
        (1, 0.01),
        (0, 0.01),
        (-2, 0.01),
        (2.5, 0.01),
        (True, 0.01),
        ("128", 0.01),
        (128, 0.0),
        (128, -0.01),
        (128, math.nan),
        (128, math.inf),
    ],
)
def test_sensor_quantization_step_rejects_invalid_inputs(counts, ts) -> None:
    with pytest.raises(ValueError):
        sensor_quantization_step(counts, ts)


def test_measurement_field_defaults_to_delayed_true_speed_without_sensor_effects() -> None:
    result = simulate_closed_loop(duration=1.0)
    assert result.measurement_noise_std == 0.0
    assert result.measurement_noise_seed == 0
    assert result.encoder_counts_per_rev is None
    assert result.measurement.shape == result.speed.shape
    np.testing.assert_array_equal(result.measurement[:-1], result.speed[:-1])
    assert result.measurement[-1] == result.measurement[-2]

    delayed = simulate_closed_loop(
        duration=1.0, initial_speed=5.0, measurement_delay_steps=2
    )
    for k in range(100):
        expected = 5.0 if k < 2 else float(delayed.speed[k - 2])
        assert delayed.measurement[k] == pytest.approx(expected, abs=1e-12)
    assert delayed.measurement[-1] == delayed.measurement[-2]


def test_zero_gain_controller_has_noise_only_in_the_measurement() -> None:
    controller = PIDController(kp=0.0, ki=0.0, kd=0.0, output_limit=None, anti_windup=True)
    result = simulate_closed_loop(
        controller,
        duration=4.0,
        measurement_noise_std=2.0,
        measurement_noise_seed=123,
    )
    assert np.allclose(result.speed, 0.0)
    assert np.allclose(result.voltage, 0.0)
    rng = np.random.default_rng(123)
    expected_noise = np.array([rng.normal(0.0, 2.0) for _ in range(400)])
    np.testing.assert_allclose(result.measurement[:-1], expected_noise, atol=1e-12)
    assert result.measurement[-1] == result.measurement[-2]
    assert float(np.std(result.measurement[:-1])) == pytest.approx(2.0, rel=0.12)
    assert result.measurement_noise_std == 2.0
    assert result.measurement_noise_seed == 123


def test_noise_is_reproducible_and_seed_dependent() -> None:
    kwargs = {
        "duration": 1.0,
        "measurement_noise_std": 1.0,
    }
    first = simulate_closed_loop(**kwargs, measurement_noise_seed=11)
    second = simulate_closed_loop(**kwargs, measurement_noise_seed=11)
    other = simulate_closed_loop(**kwargs, measurement_noise_seed=12)
    np.testing.assert_array_equal(first.measurement, second.measurement)
    np.testing.assert_array_equal(first.speed, second.speed)
    np.testing.assert_array_equal(first.voltage, second.voltage)
    assert not np.array_equal(first.measurement[:-1], other.measurement[:-1])
    assert first.measurement_noise_seed == 11
    assert other.measurement_noise_seed == 12


def test_pi_and_pid_with_same_seed_receive_the_same_noise_realisations() -> None:
    pi = simulate_closed_loop(
        PIDController(kp=1.0, ki=5.0, kd=0.0),
        duration=1.0,
        measurement_noise_std=1.0,
        measurement_noise_seed=SENSOR_NOISE_SEED_BASE,
    )
    pid = simulate_closed_loop(
        PIDController(kp=1.0, ki=5.0, kd=0.002),
        duration=1.0,
        measurement_noise_std=1.0,
        measurement_noise_seed=SENSOR_NOISE_SEED_BASE,
    )
    pi_draws = pi.measurement[:-1] - pi.speed[:-1]
    pid_draws = pid.measurement[:-1] - pid.speed[:-1]
    np.testing.assert_allclose(pi_draws, pid_draws, atol=1e-11, rtol=0.0)
    assert not np.allclose(pi.speed, pid.speed)


def test_quantization_rounds_measurements_and_composes_with_delay() -> None:
    counts = 128
    step = sensor_quantization_step(counts, 0.01)
    result = simulate_closed_loop(
        PIDController(),
        duration=1.0,
        encoder_counts_per_rev=counts,
    )
    measurement = result.measurement[:-1]
    ratio = measurement / step
    np.testing.assert_allclose(ratio, np.round(ratio), atol=1e-9)
    assert np.max(np.abs(measurement - result.speed[:-1])) <= step / 2.0 + 1e-9
    assert result.encoder_counts_per_rev == counts
    assert result.measurement_noise_std == 0.0

    delayed = simulate_closed_loop(
        PIDController(),
        duration=1.0,
        initial_speed=5.0,
        measurement_delay_steps=2,
        encoder_counts_per_rev=counts,
    )
    raw = np.array(
        [5.0 if k < 2 else float(delayed.speed[k - 2]) for k in range(100)]
    )
    expected = np.round(raw / step) * step
    np.testing.assert_allclose(delayed.measurement[:-1], expected, atol=1e-9)
    assert delayed.measurement[-1] == delayed.measurement[-2]


def test_noise_is_applied_before_quantization() -> None:
    counts = 128
    step = sensor_quantization_step(counts, 0.01)
    controller = PIDController(kp=0.0, ki=0.0, kd=0.0, output_limit=None, anti_windup=True)
    result = simulate_closed_loop(
        controller,
        duration=0.5,
        measurement_noise_std=0.8,
        measurement_noise_seed=9,
        encoder_counts_per_rev=counts,
    )
    rng = np.random.default_rng(9)
    raw = np.array([rng.normal(0.0, 0.8) for _ in range(50)])
    expected = np.round(raw / step) * step
    np.testing.assert_allclose(result.measurement[:-1], expected, atol=1e-12)
    assert np.allclose(result.speed, 0.0)
    assert result.measurement[-1] == result.measurement[-2]
    assert result.measurement_noise_std == 0.8
    assert result.encoder_counts_per_rev == counts


@pytest.mark.parametrize(
    "kwargs",
    [
        {"measurement_noise_std": -0.1},
        {"measurement_noise_std": math.nan},
        {"measurement_noise_std": math.inf},
        {"measurement_noise_std": -math.inf},
        {"measurement_noise_std": True},
        {"measurement_noise_std": "1"},
        {"measurement_noise_seed": -1},
        {"measurement_noise_seed": 1.5},
        {"measurement_noise_seed": True},
        {"measurement_noise_seed": "0"},
        {"encoder_counts_per_rev": 1},
        {"encoder_counts_per_rev": 0},
        {"encoder_counts_per_rev": -8},
        {"encoder_counts_per_rev": 2.5},
        {"encoder_counts_per_rev": True},
        {"encoder_counts_per_rev": "128"},
    ],
)
def test_sensor_model_options_are_validated(kwargs) -> None:
    with pytest.raises(ValueError):
        simulate_closed_loop(duration=0.5, **kwargs)


# ---------------------------------------------------------------------------
# 默认网格、配对 Monte Carlo 与聚合
# ---------------------------------------------------------------------------


def test_default_grid_has_24_cases_in_stable_order(sensor_experiment) -> None:
    cases = sensor_experiment.cases
    assert [case.case for case in cases] == DEFAULT_CASE_KEYS
    assert len(set(case.case for case in cases)) == 24
    assert [case.family for case in cases[:12]] == ["noise"] * 12
    assert [case.family for case in cases[12:]] == ["quantization"] * 12
    for family, noise_levels, count_levels in (
        ("noise", SENSOR_NOISE_STD_VALUES, []),
        ("quantization", [], SENSOR_ENCODER_COUNTS),
    ):
        family_cases = [case for case in cases if case.family == family]
        assert [case.controller for case in family_cases] == ["PI", "PID"] * 6
        if family == "noise":
            assert [case.noise_std_rad_s for case in family_cases[::2]] == list(noise_levels)
            assert all(case.encoder_counts_per_rev is None for case in family_cases)
        else:
            assert [case.encoder_counts_per_rev for case in family_cases[::2]] == list(count_levels)
            assert all(case.noise_std_rad_s == 0.0 for case in family_cases)
    assert len(sensor_experiment.replicates) == 12 * SENSOR_NOISE_REPLICATES + 12


def test_noise_cases_use_paired_seeds_and_monte_carlo_statistics(sensor_experiment) -> None:
    by_case = {case.case: case for case in sensor_experiment.cases}
    for sigma in SENSOR_NOISE_STD_VALUES:
        pi = by_case[f"noise_pi_sigma_{sigma:g}"]
        pid = by_case[f"noise_pid_sigma_{sigma:g}"]
        seeds_pi = tuple(rep.seed for rep in pi.replicates)
        seeds_pid = tuple(rep.seed for rep in pid.replicates)
        assert seeds_pi == seeds_pid == DEFAULT_SEEDS
        assert pi.n_replicates == pid.n_replicates == SENSOR_NOISE_REPLICATES
        assert pi.seed_first == SENSOR_NOISE_SEED_BASE
        assert pi.seed_last == SENSOR_NOISE_SEED_BASE + 29
        assert pi.trace_seed == pi.seed_first
        assert pid.trace_seed == pid.seed_first
        assert pi.replicates[0].metrics != pid.replicates[0].metrics

    for count in SENSOR_ENCODER_COUNTS:
        for controller in ("pi", "pid"):
            case = by_case[f"quant_{controller}_counts_{count}"]
            assert case.n_replicates == 1
            assert case.seed_first is None and case.seed_last is None
            assert case.trace_seed is None
            assert len(case.replicates) == 1
            assert case.replicates[0].seed is None

    for key in ("noise_pi_sigma_2", "quant_pid_counts_128"):
        case = by_case[key]
        for name in SENSOR_METRIC_FIELDS:
            values = [getattr(rep.metrics, name) for rep in case.replicates]
            present = [float(value) for value in values if value is not None]
            if not present:
                assert case.mean[name] is None
                assert case.sd[name] is None
                continue
            assert case.mean[name] == pytest.approx(float(np.mean(present)), abs=1e-12)
            assert case.sd[name] == pytest.approx(float(np.std(present)), abs=1e-12)
        expected_settled = sum(
            1 for rep in case.replicates if rep.metrics.settling_time_s is not None
        )
        assert case.n_settled == expected_settled
        successes = [
            rep.metrics.settling_time_s
            for rep in case.replicates
            if rep.metrics.settling_time_s is not None
        ]
        if successes:
            assert case.mean["settling_time_s"] == pytest.approx(
                float(np.mean(successes)), abs=1e-12
            )
            assert case.sd["settling_time_s"] == pytest.approx(
                float(np.std(successes)), abs=1e-12
            )


def test_headline_noise_quantization_findings(sensor_experiment) -> None:
    by_case = {case.case: case for case in sensor_experiment.cases}

    ideal_pi = by_case["noise_pi_sigma_0"]
    ideal_pid = by_case["noise_pid_sigma_0"]
    assert ideal_pi.mean["settling_time_s"] == pytest.approx(0.335887, abs=1e-5)
    assert ideal_pid.mean["settling_time_s"] == pytest.approx(0.310326, abs=1e-5)
    assert ideal_pi.n_settled == ideal_pid.n_settled == 30
    for case in (ideal_pi, ideal_pid):
        assert case.mean["tail_speed_std_rad_s"] == pytest.approx(0.0, abs=1e-12)
        assert case.mean["tail_voltage_step_rms_V"] == pytest.approx(0.0, abs=1e-12)

    pi1 = by_case["noise_pi_sigma_1"]
    pid1 = by_case["noise_pid_sigma_1"]
    assert pi1.mean["tail_speed_std_rad_s"] == pytest.approx(0.797521, abs=2e-5)
    assert pid1.mean["tail_speed_std_rad_s"] == pytest.approx(0.953544, abs=2e-5)
    assert pi1.mean["tail_voltage_step_rms_V"] == pytest.approx(2.136652, abs=2e-5)
    assert pid1.mean["tail_voltage_step_rms_V"] == pytest.approx(3.262899, abs=2e-5)
    assert pi1.mean["settling_time_s"] == pytest.approx(5.620529, abs=2e-5)
    assert pid1.mean["settling_time_s"] == pytest.approx(7.009072, abs=2e-5)
    assert pi1.n_settled == pid1.n_settled == 30
    assert pid1.mean["tail_voltage_step_rms_V"] > 1.5 * pi1.mean["tail_voltage_step_rms_V"]
    assert pid1.mean["tail_speed_std_rad_s"] > 1.15 * pi1.mean["tail_speed_std_rad_s"]

    assert by_case["noise_pi_sigma_2"].n_settled == 24
    assert by_case["noise_pid_sigma_2"].n_settled == 20
    assert by_case["noise_pi_sigma_4"].n_settled == 10
    assert by_case["noise_pid_sigma_4"].n_settled == 6
    assert by_case["noise_pi_sigma_4"].mean["tail_peak_to_peak_rad_s"] == pytest.approx(
        14.116, abs=2e-3
    )

    pi128 = by_case["quant_pi_counts_128"]
    pid128 = by_case["quant_pid_counts_128"]
    assert pi128.n_settled == pid128.n_settled == 1
    assert pi128.mean["settling_time_s"] == pytest.approx(0.474407, abs=2e-5)
    assert pid128.mean["settling_time_s"] == pytest.approx(7.970709, abs=2e-5)
    assert pid128.mean["tail_peak_to_peak_rad_s"] > pi128.mean["tail_peak_to_peak_rad_s"]
    assert pid128.mean["tail_voltage_step_rms_V"] > pi128.mean["tail_voltage_step_rms_V"]

    for controller in ("pi", "pid"):
        coarse = by_case[f"quant_{controller}_counts_64"]
        assert coarse.n_settled == 0
        assert coarse.mean["settling_time_s"] is None
        assert coarse.sd["settling_time_s"] is None
    assert by_case["quant_pi_counts_64"].mean["tail_peak_to_peak_rad_s"] == pytest.approx(
        8.006962, abs=2e-5
    )
    assert by_case["quant_pid_counts_64"].mean["tail_peak_to_peak_rad_s"] == pytest.approx(
        9.546601, abs=2e-5
    )
    assert by_case["quant_pi_counts_4096"].mean["settling_time_s"] == pytest.approx(
        0.335921, abs=2e-5
    )

    for controller in ("pi", "pid"):
        noise_cases = sorted(
            (
                case
                for case in sensor_experiment.cases
                if case.family == "noise" and case.controller.lower() == controller
            ),
            key=lambda case: case.noise_std_rad_s,
        )
        for coarse, fine in zip(noise_cases, noise_cases[1:]):
            assert (
                fine.mean["tail_speed_std_rad_s"] > coarse.mean["tail_speed_std_rad_s"]
            )
            assert (
                fine.mean["tail_voltage_step_rms_V"]
                > coarse.mean["tail_voltage_step_rms_V"]
            )
        quant_cases = sorted(
            (
                case
                for case in sensor_experiment.cases
                if case.family == "quantization" and case.controller.lower() == controller
            ),
            key=lambda case: int(case.encoder_counts_per_rev or 0),
            reverse=True,
        )
        for coarse, fine in zip(quant_cases, quant_cases[1:]):
            assert (
                fine.mean["tail_peak_to_peak_rad_s"]
                > coarse.mean["tail_peak_to_peak_rad_s"]
            )
            assert (
                fine.mean["tail_voltage_step_rms_V"]
                > coarse.mean["tail_voltage_step_rms_V"]
            )
    for sigma in (0.25, 0.5, 1.0, 2.0, 4.0):
        pi = by_case[f"noise_pi_sigma_{sigma:g}"]
        pid = by_case[f"noise_pid_sigma_{sigma:g}"]
        assert pid.mean["tail_speed_std_rad_s"] > pi.mean["tail_speed_std_rad_s"]
        assert pid.mean["tail_voltage_step_rms_V"] > pi.mean["tail_voltage_step_rms_V"]
    for count in SENSOR_ENCODER_COUNTS:
        pi = by_case[f"quant_pi_counts_{count}"]
        pid = by_case[f"quant_pid_counts_{count}"]
        assert pid.mean["tail_peak_to_peak_rad_s"] > pi.mean["tail_peak_to_peak_rad_s"]
        assert pid.mean["tail_voltage_step_rms_V"] > pi.mean["tail_voltage_step_rms_V"]


def test_representative_trace_matches_first_replicate_and_tail_definitions(
    sensor_experiment,
) -> None:
    by_case = {case.case: case for case in sensor_experiment.cases}
    for key in ("noise_pi_sigma_1", "quant_pid_counts_128"):
        case = by_case[key]
        trace = case.trace
        first = case.replicates[0]
        assert first.seed == case.trace_seed
        assert trace.t.size == 801
        assert trace.t[-1] == pytest.approx(8.0)
        speed_tail = trace.speed[-81:]
        voltage_tail = trace.voltage[-81:-1]
        assert speed_tail.size == 81
        assert voltage_tail.size == 80
        assert first.metrics.tail_speed_std_rad_s == pytest.approx(
            float(np.std(speed_tail)), abs=1e-12
        )
        assert first.metrics.tail_peak_to_peak_rad_s == pytest.approx(
            float(np.max(speed_tail) - np.min(speed_tail)), abs=1e-12
        )
        assert first.metrics.tail_voltage_std_V == pytest.approx(
            float(np.std(voltage_tail)), abs=1e-12
        )
        assert first.metrics.tail_voltage_peak_to_peak_V == pytest.approx(
            float(np.max(voltage_tail) - np.min(voltage_tail)), abs=1e-12
        )
        assert first.metrics.tail_voltage_step_rms_V == pytest.approx(
            float(np.sqrt(np.mean(np.diff(voltage_tail) ** 2))), abs=1e-12
        )
        assert trace.measurement[-1] == trace.measurement[-2]
    noise_case = by_case["noise_pi_sigma_1"]
    assert noise_case.trace.measurement_noise_std == 1.0
    assert noise_case.trace.measurement_noise_seed == SENSOR_NOISE_SEED_BASE
    assert noise_case.trace.encoder_counts_per_rev is None
    assert not np.array_equal(
        noise_case.trace.measurement[:-1], noise_case.trace.speed[:-1]
    )
    quant_case = by_case["quant_pid_counts_128"]
    assert quant_case.trace.measurement_noise_std == 0.0
    assert quant_case.trace.encoder_counts_per_rev == 128
    step = sensor_quantization_step(128, quant_case.trace.dt)
    ratio = quant_case.trace.measurement[:-1] / step
    np.testing.assert_allclose(ratio, np.round(ratio), atol=1e-9)


def test_custom_sensor_grid_is_configurable_and_deterministic() -> None:
    kwargs = {
        "noise_stds": (0.0, 0.5),
        "encoder_counts": (1024,),
        "replicates": 3,
        "seed_base": 7,
        "duration": 1.0,
        "setpoint": 100.0,
    }
    first = simulate_noise_quantization(**kwargs)
    second = simulate_noise_quantization(**kwargs)
    assert [case.case for case in first.cases] == [
        "noise_pi_sigma_0",
        "noise_pid_sigma_0",
        "noise_pi_sigma_0.5",
        "noise_pid_sigma_0.5",
        "quant_pi_counts_1024",
        "quant_pid_counts_1024",
    ]
    assert len(first.replicates) == 4 * 3 + 2
    assert first.cases[0].trace.t[-1] == pytest.approx(1.0)
    assert first.cases[0].trace.setpoint == 100.0
    for case in first.cases[:4]:
        assert tuple(rep.seed for rep in case.replicates) == (7, 8, 9)
        assert case.seed_first == 7 and case.seed_last == 9
        assert case.trace_seed == 7
        assert case.n_replicates == 3
    for case in first.cases[4:]:
        assert case.replicates[0].seed is None
        assert case.trace_seed is None
        assert case.n_replicates == 1
    for left, right in zip(first.cases, second.cases):
        assert left.case == right.case
        for name in SENSOR_METRIC_FIELDS:
            if left.mean[name] is None:
                assert right.mean[name] is None
            else:
                assert left.mean[name] == pytest.approx(right.mean[name], abs=1e-12)
                assert left.sd[name] == pytest.approx(right.sd[name], abs=1e-12)
        np.testing.assert_array_equal(left.trace.speed, right.trace.speed)
        np.testing.assert_array_equal(left.trace.measurement, right.trace.measurement)
        for rep_left, rep_right in zip(left.replicates, right.replicates):
            assert rep_left.seed == rep_right.seed
            assert rep_left.metrics == rep_right.metrics


@pytest.mark.parametrize(
    "kwargs",
    [
        {"noise_stds": ()},
        {"noise_stds": (-0.1,)},
        {"noise_stds": (math.nan,)},
        {"noise_stds": (math.inf,)},
        {"noise_stds": (0, 0)},
        {"noise_stds": (True,)},
        {"noise_stds": ("1",)},
        {"encoder_counts": ()},
        {"encoder_counts": (1,)},
        {"encoder_counts": (0,)},
        {"encoder_counts": (-2,)},
        {"encoder_counts": (1024, 1024)},
        {"encoder_counts": (1024.5,)},
        {"encoder_counts": (True,)},
        {"replicates": 0},
        {"replicates": -1},
        {"replicates": 1.5},
        {"replicates": True},
        {"seed_base": -1},
        {"seed_base": 1.5},
        {"seed_base": True},
        {"duration": 0.155},
        {"duration": 0.0},
        {"ts": 0.0},
        {"setpoint": 0.0},
        {"setpoint": math.nan},
        {"kp": -1.0},
        {"ki": -1.0},
        {"pid_kd": -0.001},
        {"kp": math.nan},
    ],
)
def test_sensor_experiment_options_are_validated(kwargs) -> None:
    with pytest.raises(ValueError):
        simulate_noise_quantization(**kwargs)


# ---------------------------------------------------------------------------
# 三个 CSV 写出
# ---------------------------------------------------------------------------


def test_sensor_csv_writers_headers_row_counts_and_values(
    sensor_experiment, tmp_path: Path
) -> None:
    metrics_path = tmp_path / "nested" / "noise_quantization_metrics.csv"
    replicates_path = tmp_path / "noise_quantization_replicates.csv"
    traces_path = tmp_path / "noise_quantization_traces.csv"
    write_noise_quantization_metrics_csv(sensor_experiment, metrics_path)
    write_noise_quantization_replicates_csv(sensor_experiment, replicates_path)
    write_noise_quantization_traces_csv(sensor_experiment, traces_path)
    assert metrics_path.is_file()
    assert replicates_path.is_file()
    assert traces_path.is_file()

    metric_header, metric_rows = _read_csv(metrics_path)
    replicate_header, replicate_rows = _read_csv(replicates_path)
    trace_header, trace_rows = _read_csv(traces_path)
    assert len(metric_header) == 22 + len(SENSOR_METRIC_FIELDS) * 2
    assert metric_header[:3] == ["case", "family", "controller"]
    assert "tail_voltage_step_rms_V_mean" in metric_header
    assert "tail_voltage_step_rms_V_sd" in metric_header
    assert len(replicate_header) == 6 + len(SENSOR_METRIC_FIELDS)
    assert replicate_header[:6] == [
        "case",
        "family",
        "controller",
        "noise_std_rad_s",
        "encoder_counts_per_rev",
        "seed",
    ]
    assert len(trace_header) == 15
    assert trace_header == [
        "case",
        "family",
        "controller",
        "kd",
        "noise_std_rad_s",
        "encoder_counts_per_rev",
        "quantization_step_rad_s",
        "trace_seed",
        "time_s",
        "setpoint_rad_s",
        "speed_rad_s",
        "speed_rpm",
        "measurement_rad_s",
        "voltage_V",
        "voltage_unsaturated_V",
    ]

    assert len(metric_rows) == 24
    assert len(replicate_rows) == 12 * SENSOR_NOISE_REPLICATES + 12
    assert len(trace_rows) == 24 * 801
    assert [row["case"] for row in metric_rows] == DEFAULT_CASE_KEYS
    metric_by_case = {row["case"]: row for row in metric_rows}
    noise_pi = metric_by_case["noise_pi_sigma_1"]
    assert noise_pi["family"] == "noise"
    assert noise_pi["controller"] == "PI"
    assert noise_pi["kd"] == "0"
    assert noise_pi["noise_std_rad_s"] == "1"
    assert noise_pi["encoder_counts_per_rev"] == ""
    assert noise_pi["quantization_step_rad_s"] == ""
    assert noise_pi["n_replicates"] == "30"
    assert noise_pi["n_settled"] == "30"
    assert noise_pi["settling_success_rate"] == "1.000000"
    assert noise_pi["seed_first"] == "20261229"
    assert noise_pi["seed_last"] == "20261258"
    assert noise_pi["trace_seed"] == "20261229"
    assert float(noise_pi["tail_speed_std_rad_s_mean"]) == pytest.approx(
        0.797521, abs=2e-6
    )
    assert float(noise_pi["tail_speed_std_rad_s_sd"]) == pytest.approx(
        0.062547, abs=2e-6
    )
    assert float(noise_pi["settling_time_s_mean"]) == pytest.approx(5.620529, abs=2e-6)
    assert float(noise_pi["tail_voltage_step_rms_V_mean"]) == pytest.approx(
        2.136652, abs=2e-6
    )
    noise_ideal = metric_by_case["noise_pid_sigma_0"]
    assert noise_ideal["tail_speed_std_rad_s_sd"] == "0.000000"
    assert float(noise_ideal["settling_time_s_mean"]) == pytest.approx(0.310326, abs=2e-6)

    quant_pid = metric_by_case["quant_pid_counts_128"]
    assert quant_pid["family"] == "quantization"
    assert quant_pid["kd"] == "0.002"
    assert quant_pid["encoder_counts_per_rev"] == "128"
    assert float(quant_pid["quantization_step_rad_s"]) == pytest.approx(
        4.908738521, abs=1e-8
    )
    assert quant_pid["seed_first"] == ""
    assert quant_pid["seed_last"] == ""
    assert quant_pid["trace_seed"] == ""
    assert quant_pid["n_replicates"] == "1"
    assert quant_pid["n_settled"] == "1"
    assert float(quant_pid["settling_time_s_mean"]) == pytest.approx(
        7.970709, abs=2e-6
    )
    assert float(quant_pid["tail_voltage_step_rms_V_mean"]) == pytest.approx(
        6.479515, abs=2e-6
    )
    quant_coarse = metric_by_case["quant_pi_counts_64"]
    assert quant_coarse["settling_time_s_mean"] == ""
    assert quant_coarse["settling_time_s_sd"] == ""
    assert quant_coarse["n_settled"] == "0"
    assert quant_coarse["settling_success_rate"] == "0.000000"
    assert float(quant_coarse["tail_peak_to_peak_rad_s_mean"]) == pytest.approx(
        8.006962, abs=2e-6
    )
    for row in metric_rows:
        assert float(row["settling_success_rate"]) == pytest.approx(
            int(row["n_settled"]) / int(row["n_replicates"]), abs=1e-6
        )

    counts = Counter(row["case"] for row in replicate_rows)
    for case in sensor_experiment.cases:
        assert counts[case.case] == case.n_replicates
    reps_pi = [
        row
        for row in replicate_rows
        if row["case"] == "noise_pi_sigma_1"
    ]
    reps_pid = [
        row
        for row in replicate_rows
        if row["case"] == "noise_pid_sigma_1"
    ]
    assert [row["seed"] for row in reps_pi] == [str(seed) for seed in DEFAULT_SEEDS]
    assert [row["seed"] for row in reps_pid] == [str(seed) for seed in DEFAULT_SEEDS]
    assert reps_pi[0]["family"] == "noise"
    assert reps_pi[0]["controller"] == "PI"
    assert reps_pi[0]["noise_std_rad_s"] == "1"
    assert reps_pi[0]["encoder_counts_per_rev"] == ""
    assert float(reps_pi[0]["tail_speed_std_rad_s"]) == pytest.approx(
        0.851120, abs=2e-6
    )
    assert float(reps_pi[0]["settling_time_s"]) == pytest.approx(5.571723, abs=2e-6)
    quant_rep = next(
        row for row in replicate_rows if row["case"] == "quant_pid_counts_128"
    )
    assert quant_rep["seed"] == ""
    assert quant_rep["encoder_counts_per_rev"] == "128"
    assert float(quant_rep["tail_peak_to_peak_rad_s"]) == pytest.approx(
        4.737275, abs=2e-6
    )

    trace_counts = Counter(row["case"] for row in trace_rows)
    for case in sensor_experiment.cases:
        assert trace_counts[case.case] == 801
    noise_trace = [row for row in trace_rows if row["case"] == "noise_pi_sigma_1"]
    assert noise_trace[0]["trace_seed"] == "20261229"
    assert noise_trace[0]["time_s"] == "0.000000"
    assert noise_trace[-1]["time_s"] == "8.000000"
    assert noise_trace[0]["measurement_rad_s"] == f"{sensor_experiment.cases[6].trace.measurement[0]:.10f}"
    assert noise_trace[0]["encoder_counts_per_rev"] == ""
    assert abs(
        float(noise_trace[0]["measurement_rad_s"])
        - float(noise_trace[0]["speed_rad_s"])
    ) > 0.01
    quant_trace = [row for row in trace_rows if row["case"] == "quant_pid_counts_128"]
    assert quant_trace[0]["trace_seed"] == ""
    assert quant_trace[0]["encoder_counts_per_rev"] == "128"
    assert float(quant_trace[0]["quantization_step_rad_s"]) == pytest.approx(
        4.908738521, abs=1e-8
    )
    for row in quant_trace[-81:]:
        ratio = float(row["measurement_rad_s"]) / 4.908738521
        assert abs(ratio - round(ratio)) < 1e-6
    # 最后一个样本按传感器模型约定复制上一拍的测量值，不对应当前真实转速。
    assert quant_trace[-1]["measurement_rad_s"] == quant_trace[-2]["measurement_rad_s"]
    for row in quant_trace[-81:-1]:
        assert abs(float(row["measurement_rad_s"]) - float(row["speed_rad_s"])) <= 4.908738521 / 2 + 1e-6
