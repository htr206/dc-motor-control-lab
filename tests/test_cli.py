"""命令行入口与结果文件生成的测试。"""

from __future__ import annotations

import csv
import re
import shutil
from collections import Counter
from pathlib import Path

import pytest

from dc_motor_lab import __version__
from dc_motor_lab import cli as cli_module
from dc_motor_lab.cli import main
from dc_motor_lab.reproducibility import (
    EXPECTED_RESULT_FILES,
    MANIFEST_NAME,
    read_manifest,
    sha256_file,
)


def test_no_arguments_still_prints_version(capsys: pytest.CaptureFixture[str]) -> None:
    assert main([]) == 0
    assert capsys.readouterr().out.strip() == f"dc-motor-control-lab {__version__}"


def test_version_flag(capsys: pytest.CaptureFixture[str]) -> None:
    with pytest.raises(SystemExit) as exc_info:
        main(["--version"])

    assert exc_info.value.code == 0
    assert f"dc-motor-control-lab {__version__}" in capsys.readouterr().out


def test_open_loop_command_writes_csv_and_png(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    output_dir = tmp_path / "out"

    assert main(["open-loop", "--output-dir", str(output_dir)]) == 0

    csv_path = output_dir / "open_loop_step.csv"
    png_path = output_dir / "open_loop_step.png"
    assert csv_path.is_file()
    assert png_path.is_file()
    assert png_path.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
    assert csv_path.stat().st_size > 1_000
    assert png_path.stat().st_size > 10_000

    out = capsys.readouterr().out
    assert "Steady-state speed (K * u) = 120.000 rad/s" in out
    assert "63.212% of steady state" in out
    assert "At t = 1.500 s (6.0 tau): 119.703 rad/s (99.752% of steady state)" in out
    assert "Saved:" in out


def test_open_loop_command_reports_voltage_limit_errors(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    with pytest.raises(SystemExit) as exc_info:
        main(["open-loop", "--voltage", "13", "--output-dir", str(tmp_path)])

    assert exc_info.value.code == 2
    assert "电压限幅" in capsys.readouterr().err
    assert not (tmp_path / "open_loop_step.png").exists()


def test_closed_loop_command_writes_trace_and_metrics(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    output_dir = tmp_path / "out"

    assert main(["closed-loop", "--output-dir", str(output_dir)]) == 0

    csv_path = output_dir / "closed_loop_step.csv"
    png_path = output_dir / "closed_loop_step.png"
    assert csv_path.is_file()
    assert png_path.is_file()
    assert png_path.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
    assert png_path.stat().st_size > 10_000

    with csv_path.open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert len(rows) == 401
    assert rows[0]["time_s"] == "0.000000"
    assert rows[-1]["time_s"] == "4.000000"
    assert float(rows[0]["voltage_V"]) == pytest.approx(12.0)
    assert float(rows[0]["voltage_unsaturated_V"]) == pytest.approx(120.0)
    assert float(rows[-1]["speed_rad_s"]) == pytest.approx(120.0, abs=0.01)

    out = capsys.readouterr().out
    assert "Closed-loop PID step: Kp=1 V/(rad/s), Ki=5 V/rad, Kd=0.002 V·s²/rad" in out
    assert "Rise time (10-90%): 0.137 s" in out
    assert "Overshoot: 0.00%" in out
    assert "Settling time (2% band): 0.310 s" in out
    assert "Steady-state error: 0.000 rad/s (0.00%)" in out
    assert "Peak applied voltage: 12.000 V" in out
    assert "Peak controller demand (before limit): 120.000 V" in out
    assert "Saved:" in out


def test_compare_controllers_command_writes_table_and_figure(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    output_dir = tmp_path / "out"

    assert main(["compare-controllers", "--output-dir", str(output_dir)]) == 0

    csv_path = output_dir / "controller_step_metrics.csv"
    png_path = output_dir / "controller_step_comparison.png"
    assert csv_path.is_file()
    assert png_path.is_file()
    assert png_path.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
    assert png_path.stat().st_size > 10_000

    with csv_path.open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert [row["controller"] for row in rows] == ["P", "PI", "PID"]
    assert [row["voltage_limit_V"] for row in rows] == ["12", "12", "12"]
    assert rows[0]["settling_time_s"] == ""
    assert float(rows[1]["settling_time_s"]) == pytest.approx(0.335887)
    assert float(rows[2]["settling_time_s"]) == pytest.approx(0.310326)

    out = capsys.readouterr().out
    assert "Controller comparison: r = 120 rad/s, Ts = 0.01 s, u_limit = ±12 V, anti-windup = on" in out
    assert re.search(r"^P\s+0\.137\s+0\.00\s+n/a\s+5\.714\s+4\.76$", out, re.MULTILINE)
    assert re.search(r"^PI\s+0\.137\s+0\.00\s+0\.336\s+0\.000\s+0\.00$", out, re.MULTILINE)
    assert re.search(r"^PID\s+0\.137\s+0\.00\s+0\.310\s+0\.000\s+0\.00$", out, re.MULTILINE)
    assert "Saved:" in out


def test_closed_loop_command_reports_invalid_gain(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    with pytest.raises(SystemExit) as exc_info:
        main(["closed-loop", "--kp", "-1", "--output-dir", str(tmp_path)])
    assert exc_info.value.code == 2
    assert "kp" in capsys.readouterr().err
    assert not (tmp_path / "closed_loop_step.png").exists()


def test_anti_windup_command_writes_metrics_and_figure(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    output_dir = tmp_path / "out"

    assert main(["anti-windup", "--output-dir", str(output_dir)]) == 0

    csv_path = output_dir / "saturation_antiwindup_metrics.csv"
    png_path = output_dir / "saturation_antiwindup.png"
    assert csv_path.is_file()
    assert png_path.is_file()
    assert png_path.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
    assert png_path.stat().st_size > 10_000

    with csv_path.open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert [row["case"] for row in rows] == ["unlimited", "limited_no_aw", "limited_aw"]
    assert rows[0]["voltage_limit_V"] == ""
    assert rows[0]["anti_windup"] == ""
    assert rows[1]["anti_windup"] == "False"
    assert rows[2]["anti_windup"] == "True"
    assert rows[1]["saturated_time_s"] == "0.250000"
    assert rows[2]["saturated_time_s"] == "0.150000"
    assert float(rows[1]["overshoot_percent"]) == pytest.approx(27.635524)
    assert float(rows[2]["settling_time_s"]) == pytest.approx(0.310326)

    out = capsys.readouterr().out
    assert (
        "Saturation / anti-windup: r = 120 rad/s, Ts = 0.01 s, Kp=1, Ki=5, Kd=0.002"
        in out
    )
    assert re.search(
        r"^unlimited\s+none\s+n/a\s+0\.023\s+1\.51\s+0\.030\s+0\.000\s+121\.8\s+126\.000\s+126\.000\s+0\.000$",
        out,
        re.MULTILINE,
    )
    assert re.search(
        r"^limited_no_aw\s+12\s+off\s+0\.137\s+27\.64\s+0\.798\s+0\.000\s+153\.2\s+126\.000\s+12\.000\s+0\.250$",
        out,
        re.MULTILINE,
    )
    assert re.search(
        r"^limited_aw\s+12\s+on\s+0\.137\s+0\.00\s+0\.310\s+0\.000\s+120\.0\s+120\.000\s+12\.000\s+0\.150$",
        out,
        re.MULTILINE,
    )
    assert "Saved:" in out


def test_load_disturbance_command_writes_metrics_traces_and_figure(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    output_dir = tmp_path / "out"

    assert main(["load-disturbance", "--output-dir", str(output_dir)]) == 0

    metrics_path = output_dir / "load_disturbance_metrics.csv"
    traces_path = output_dir / "load_disturbance_traces.csv"
    png_path = output_dir / "load_disturbance.png"
    assert metrics_path.is_file()
    assert traces_path.is_file()
    assert png_path.is_file()
    assert png_path.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
    assert png_path.stat().st_size > 10_000

    with metrics_path.open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert [row["controller"] for row in rows] == ["P", "PI", "PID"]
    assert rows[0]["recovery_time_s"] == ""
    assert rows[1]["recovery_time_s"] == "0.108272"
    assert rows[2]["recovery_time_s"] == "0.111712"

    with traces_path.open(encoding="utf-8", newline="") as handle:
        traces = list(csv.DictReader(handle))
    assert len(traces) == 1503
    assert {row["controller"] for row in traces} == {"P", "PI", "PID"}
    step_row = next(
        row
        for row in traces
        if row["controller"] == "PID" and row["time_s"] == "2.000000"
    )
    assert float(step_row["load_torque_Nm"]) == pytest.approx(0.4)

    out = capsys.readouterr().out
    assert (
        "Load disturbance: r = 120 rad/s, Ts = 0.01 s, load step = 0.4 N·m at t = 2 s, "
        "u_limit = ±12 V, anti-windup = on"
    ) in out
    assert re.search(
        r"^P\s+9\.524\s+7\.94\s+n/a\s+9\.524\s+7\.94$", out, re.MULTILINE
    )
    assert re.search(
        r"^PI\s+3\.568\s+2\.97\s+0\.108\s+0\.000\s+0\.00$", out, re.MULTILINE
    )
    assert re.search(
        r"^PID\s+3\.446\s+2\.87\s+0\.112\s+0\.000\s+0\.00$", out, re.MULTILINE
    )
    assert "Saved:" in out


def test_load_disturbance_command_reports_invalid_step_time(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    with pytest.raises(SystemExit) as exc_info:
        main(["load-disturbance", "--load-step-time", "5", "--output-dir", str(tmp_path)])

    assert exc_info.value.code == 2
    assert "load_step_time" in capsys.readouterr().err
    assert not (tmp_path / "load_disturbance.png").exists()


def test_sampling_delay_command_writes_metrics_traces_and_figure(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    output_dir = tmp_path / "out"

    assert main(["sampling-delay", "--output-dir", str(output_dir)]) == 0

    metrics_path = output_dir / "sampling_delay_metrics.csv"
    traces_path = output_dir / "sampling_delay_traces.csv"
    png_path = output_dir / "sampling_delay.png"
    assert metrics_path.is_file()
    assert traces_path.is_file()
    assert png_path.is_file()
    assert png_path.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
    assert png_path.stat().st_size > 10_000

    with metrics_path.open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert len(rows) == 10
    assert [row["case"] for row in rows] == [
        "ts_0.01_delay_0",
        "ts_0.02_delay_0",
        "ts_0.025_delay_0",
        "ts_0.05_delay_0",
        "ts_0.1_delay_0",
        "ts_0.01_delay_1",
        "ts_0.02_delay_1",
        "ts_0.025_delay_1",
        "ts_0.05_delay_1",
        "ts_0.1_delay_1",
    ]
    by_case = {row["case"]: row for row in rows}
    assert by_case["ts_0.01_delay_0"]["settling_time_s"] == "0.310326"
    assert by_case["ts_0.01_delay_1"]["settling_time_s"] == "0.330906"
    assert by_case["ts_0.02_delay_0"]["settling_time_s"] == "0.380944"
    # 修复后持续振荡的 Ts=0.02、一拍延迟案例不再误报 7.992 s。
    assert by_case["ts_0.02_delay_1"]["settling_time_s"] == ""
    assert by_case["ts_0.02_delay_1"]["tail_peak_to_peak_rad_s"] == "31.412723"
    assert by_case["ts_0.1_delay_1"]["tail_peak_to_peak_rad_s"] == "223.286769"

    with traces_path.open(encoding="utf-8", newline="") as handle:
        traces = list(csv.DictReader(handle))
    assert len(traces) == 3530
    delayed_row = next(
        row
        for row in traces
        if row["case"] == "ts_0.02_delay_1" and row["time_s"] == "0.020000"
    )
    assert float(delayed_row["speed_rad_s"]) > 1.0
    assert float(delayed_row["measurement_rad_s"]) == 0.0

    out = capsys.readouterr().out
    assert (
        "Sampling period / measurement delay: r = 120 rad/s, Kp=1, Ki=5, Kd=0.002, "
        "u_limit = ±12 V, anti-windup = on, duration = 8 s"
    ) in out
    assert re.search(
        r"^\s*0\.01\s+0\s+0\.0\s+0\.137\s+0\.00\s+0\.310\s+0\.000\s+0\.00\s+0\.0\s+0\.15$",
        out,
        re.MULTILINE,
    )
    assert re.search(
        r"^\s*0\.02\s+1\s+20\.0\s+0\.137\s+4\.75\s+n/a\s+9\.821\s+8\.18\s+31\.4\s+4\.08$",
        out,
        re.MULTILINE,
    )
    assert re.search(
        r"^\s*0\.1\s+1\s+100\.0\s+0\.139\s+50\.06\s+n/a\s+37\.511\s+31\.26\s+223\.3\s+7\.40$",
        out,
        re.MULTILINE,
    )
    assert "Note: n/a = not inside and staying in the ±2% band" in out
    assert "delay_steps = 1 means the controller reads the previous sample" in out
    assert "Saved:" in out


def test_sampling_delay_command_supports_custom_grid_and_rejects_bad_grid(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    output_dir = tmp_path / "custom"
    assert (
        main(
            [
                "sampling-delay",
                "--periods",
                "0.01,0.02",
                "--delay-steps",
                "0",
                "--duration",
                "0.2",
                "--output-dir",
                str(output_dir),
            ]
        )
        == 0
    )
    with (output_dir / "sampling_delay_metrics.csv").open(
        encoding="utf-8", newline=""
    ) as handle:
        rows = list(csv.DictReader(handle))
    assert [row["case"] for row in rows] == ["ts_0.01_delay_0", "ts_0.02_delay_0"]
    assert {row["duration_s"] for row in rows} == {"0.2"}
    assert (output_dir / "sampling_delay.png").stat().st_size > 10_000
    out = capsys.readouterr().out
    assert "duration = 0.2 s" in out
    assert "delay_ms" in out

    bad_cases = [
        (["--periods", "0.01,abc"], "periods"),
        (["--delay-steps", "0,-1"], "delay_steps"),
        (["--periods", "0.03"], "整数倍"),
    ]
    for index, (flags, needle) in enumerate(bad_cases):
        bad_dir = tmp_path / f"bad-{index}"
        with pytest.raises(SystemExit) as exc_info:
            main(["sampling-delay", *flags, "--output-dir", str(bad_dir)])
        assert exc_info.value.code == 2
        assert needle in capsys.readouterr().err
        assert not bad_dir.exists()


def test_noise_quantization_command_writes_canonical_grid(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    output_dir = tmp_path / "out"

    assert main(["noise-quantization", "--output-dir", str(output_dir)]) == 0

    metrics_path = output_dir / "noise_quantization_metrics.csv"
    replicates_path = output_dir / "noise_quantization_replicates.csv"
    traces_path = output_dir / "noise_quantization_traces.csv"
    summary_path = output_dir / "noise_quantization.png"
    traces_png_path = output_dir / "noise_quantization_traces.png"
    for path in (metrics_path, replicates_path, traces_path, summary_path, traces_png_path):
        assert path.is_file()
    for path in (summary_path, traces_png_path):
        assert path.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
        assert path.stat().st_size > 10_000

    with metrics_path.open(encoding="utf-8", newline="") as handle:
        metric_rows = list(csv.DictReader(handle))
    assert len(metric_rows) == 24
    by_case = {row["case"]: row for row in metric_rows}
    assert by_case["noise_pi_sigma_1"]["n_settled"] == "30"
    assert by_case["noise_pi_sigma_1"]["tail_speed_std_rad_s_mean"] == "0.797521"
    assert by_case["noise_pid_sigma_1"]["settling_time_s_mean"] == "7.009072"
    assert by_case["noise_pi_sigma_2"]["n_settled"] == "24"
    assert by_case["noise_pid_sigma_4"]["n_settled"] == "6"
    assert by_case["quant_pid_counts_128"]["settling_time_s_mean"] == "7.970709"
    assert by_case["quant_pi_counts_64"]["settling_time_s_mean"] == ""
    assert by_case["quant_pi_counts_64"]["n_settled"] == "0"

    with replicates_path.open(encoding="utf-8", newline="") as handle:
        replicate_rows = list(csv.DictReader(handle))
    assert len(replicate_rows) == 372
    assert sum(row["case"] == "noise_pid_sigma_1" for row in replicate_rows) == 30
    assert sum(row["case"] == "quant_pid_counts_128" for row in replicate_rows) == 1

    with traces_path.open(encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        trace_header = list(reader.fieldnames or [])
        trace_case_counts = Counter(row["case"] for row in reader)
    assert "measurement_rad_s" in trace_header
    assert len(trace_header) == 15
    assert len(trace_case_counts) == 24
    assert set(trace_case_counts.values()) == {801}
    assert sum(trace_case_counts.values()) == 24 * 801

    out = capsys.readouterr().out
    assert (
        "Noise / quantization: Kp=1, Ki=5, Kd(PI)=0, Kd(PID)=0.002, Ts=0.01 s, "
        "r=120 rad/s, u_limit=±12 V, anti-windup=on, delay=0, duration=8 s, no load"
    ) in out
    assert (
        "Noise: 6 sigma levels × 2 controllers × 30 paired seeds (20261229–20261258); "
        "same seed stream for PI and PID at each σ."
    ) in out
    assert (
        "Quantization: 6 encoder resolutions × 2 controllers × 1 deterministic run; "
        "no added noise."
    ) in out
    assert re.search(
        r"^noise_pi_sigma_1\s+30\s+30\s+3\.90\s+0\.798\s+2\.137\s+5\.621\s+1\.00\s+2\.12$",
        out,
        re.MULTILINE,
    )
    assert re.search(
        r"^noise_pid_sigma_1\s+30\s+30\s+4\.57\s+0\.954\s+3\.263\s+7\.009\s+1\.00\s+2\.47$",
        out,
        re.MULTILINE,
    )
    assert re.search(
        r"^quant_pid_counts_128\s+1\s+1\s+4\.74\s+1\.508\s+6\.480\s+7\.971\s+1\.00\s+1\.71$",
        out,
        re.MULTILINE,
    )
    assert re.search(
        r"^quant_pi_counts_64\s+1\s+0\s+8\.01\s+2\.330\s+6\.702\s+n/a\s+0\.00\s+3\.78$",
        out,
        re.MULTILINE,
    )
    assert (
        "Headline σ=1: tail speed std PI=0.798, PID=0.954 rad/s; "
        "u-step RMS PI=2.137, PID=3.263 V; settled PI=30/30, PID=30/30"
    ) in out
    assert (
        "Headline σ=2: tail speed std PI=1.591, PID=1.847 rad/s; "
        "u-step RMS PI=4.245, PID=6.171 V; settled PI=24/30, PID=20/30"
    ) in out
    assert (
        "Headline σ=4: tail speed std PI=2.938, PID=3.217 rad/s; "
        "u-step RMS PI=7.426, PID=9.377 V; settled PI=10/30, PID=6/30"
    ) in out
    assert (
        "Headline 128 counts/rev: settle PI=0.474 s, PID=7.971 s; "
        "tail p-p PI=3.969, PID=4.737 rad/s; u-step RMS PI=4.736, PID=6.480 V"
    ) in out
    assert (
        "Headline 64 counts/rev: settle PI=n/a s, PID=n/a s; "
        "tail p-p PI=8.007, PID=9.547 rad/s; u-step RMS PI=6.702, PID=8.842 V"
    ) in out
    assert "Note: tail = last 10% of the 8 s record." in out
    assert "Gains are not retuned." in out
    for path in (metrics_path, replicates_path, traces_path, summary_path, traces_png_path):
        assert f"Saved: {path}" in out


def test_noise_quantization_command_supports_custom_grid_and_rejects_bad_inputs(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    output_dir = tmp_path / "custom"
    assert (
        main(
            [
                "noise-quantization",
                "--noise-stds",
                "0,1",
                "--encoder-counts",
                "1024",
                "--replicates",
                "2",
                "--seed",
                "7",
                "--output-dir",
                str(output_dir),
            ]
        )
        == 0
    )
    with (output_dir / "noise_quantization_metrics.csv").open(
        encoding="utf-8", newline=""
    ) as handle:
        rows = list(csv.DictReader(handle))
    assert [row["case"] for row in rows] == [
        "noise_pi_sigma_0",
        "noise_pid_sigma_0",
        "noise_pi_sigma_1",
        "noise_pid_sigma_1",
        "quant_pi_counts_1024",
        "quant_pid_counts_1024",
    ]
    assert {row["n_replicates"] for row in rows if row["family"] == "noise"} == {"2"}
    assert {
        (row["seed_first"], row["seed_last"]) for row in rows if row["family"] == "noise"
    } == {("7", "8")}
    assert (output_dir / "noise_quantization.png").stat().st_size > 10_000
    assert (output_dir / "noise_quantization_traces.png").stat().st_size > 10_000
    with (output_dir / "noise_quantization_replicates.csv").open(
        encoding="utf-8", newline=""
    ) as handle:
        replicate_rows = list(csv.DictReader(handle))
    assert len(replicate_rows) == 8 + 2
    with (output_dir / "noise_quantization_traces.csv").open(
        encoding="utf-8", newline=""
    ) as handle:
        trace_rows = list(csv.DictReader(handle))
    assert len(trace_rows) == 6 * 801
    out = capsys.readouterr().out
    assert "Noise: 2 sigma levels × 2 controllers × 2 paired seeds (7–8)" in out
    assert "Headline σ=1:" in out
    assert "Headline 128 counts/rev:" not in out
    assert "Headline 64 counts/rev:" not in out

    bad_cases = [
        (["--noise-stds", ""], "noise-stds"),
        (["--noise-stds", "0,abc"], "noise-stds"),
        (["--noise-stds", "0,-1"], "noise_stds"),
        (["--noise-stds", "0,nan"], "noise_stds"),
        (["--noise-stds", "0,0"], "重复"),
        (["--encoder-counts", "1024,abc"], "encoder-counts"),
        (["--encoder-counts", "1024,1"], "encoder_counts"),
        (["--encoder-counts", "1024,1024"], "重复"),
        (["--replicates", "0"], "replicates"),
        (["--replicates", "-1"], "replicates"),
        (["--seed", "-1"], "seed_base"),
    ]
    for index, (flags, needle) in enumerate(bad_cases):
        bad_dir = tmp_path / f"bad-{index}"
        with pytest.raises(SystemExit) as exc_info:
            main(["noise-quantization", *flags, "--output-dir", str(bad_dir)])
        assert exc_info.value.code == 2
        assert needle in capsys.readouterr().err
        assert not bad_dir.exists()


@pytest.fixture(scope="module")
def reproduced_output(tmp_path_factory: pytest.TempPathFactory) -> Path:
    output_dir = tmp_path_factory.mktemp("reproduced") / "results"
    assert main(["reproduce", "--output-dir", str(output_dir)]) == 0
    return output_dir


def test_reproduce_command_writes_manifest_and_verify_passes(
    reproduced_output: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    output_dir = reproduced_output
    files = sorted(path.name for path in output_dir.iterdir() if path.is_file())
    assert files == sorted([*EXPECTED_RESULT_FILES, MANIFEST_NAME])
    manifest_path = output_dir / MANIFEST_NAME
    entries = read_manifest(manifest_path)
    assert len(entries) == 23
    assert set(entries) == set(EXPECTED_RESULT_FILES)
    for name, digest in entries.items():
        assert sha256_file(output_dir / name) == digest
    manifest_bytes = manifest_path.read_bytes()
    assert len(manifest_bytes.splitlines()) == 23
    assert b"\r" not in manifest_bytes
    assert manifest_bytes.endswith(b"\n")
    capsys.readouterr()

    assert main(["reproduce", "--verify", "--output-dir", str(output_dir)]) == 0
    captured = capsys.readouterr()
    assert (
        "Checksum verification PASSED: all 23 result files "
        f"match {manifest_path} both before and after a fresh rerun (SHA-256)."
    ) in captured.out
    assert "Re-running all experiments in a temporary directory" in captured.out
    assert manifest_path.read_bytes() == manifest_bytes
    assert sorted(path.name for path in output_dir.iterdir() if path.is_file()) == files


def test_verify_detects_tampered_results_manifest_and_missing_or_extra_files(
    reproduced_output: Path,
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    work = tmp_path / "tampered"
    shutil.copytree(reproduced_output, work)
    manifest_path = work / MANIFEST_NAME
    original_manifest = manifest_path.read_bytes()

    csv_path = work / "open_loop_step.csv"
    original_csv = csv_path.read_bytes()
    csv_path.write_bytes(original_csv + b"tamper")
    assert main(["reproduce", "--verify", "--output-dir", str(work)]) == 1
    captured = capsys.readouterr()
    assert "Checksum verification FAILED" in captured.err
    assert "changed: open_loop_step.csv" in captured.err
    assert "Nothing was rerun, overwritten or added" in captured.err
    assert csv_path.read_bytes() == original_csv + b"tamper"
    assert manifest_path.read_bytes() == original_manifest
    csv_path.write_bytes(original_csv)

    lines = manifest_path.read_text(encoding="utf-8").splitlines()
    digest, name = lines[0].split(None, 1)
    replacement = ("0" if digest[0] != "0" else "1") + digest[1:]
    lines[0] = f"{replacement}  {name}"
    manifest_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    tampered_manifest = manifest_path.read_bytes()
    assert main(["reproduce", "--verify", "--output-dir", str(work)]) == 1
    captured = capsys.readouterr()
    assert f"changed: {name}" in captured.err
    assert "Nothing was rerun, overwritten or added" in captured.err
    assert manifest_path.read_bytes() == tampered_manifest
    assert csv_path.read_bytes() == original_csv

    manifest_path.write_bytes(original_manifest)
    missing_path = work / "closed_loop_step.png"
    missing_bytes = missing_path.read_bytes()
    missing_path.unlink()
    assert main(["reproduce", "--verify", "--output-dir", str(work)]) == 1
    captured = capsys.readouterr()
    assert "missing: closed_loop_step.png" in captured.err
    assert not missing_path.exists()
    assert manifest_path.read_bytes() == original_manifest
    missing_path.write_bytes(missing_bytes)

    extra_path = work / "extra.csv"
    extra_path.write_text("extra", encoding="utf-8")
    assert main(["reproduce", "--verify", "--output-dir", str(work)]) == 1
    captured = capsys.readouterr()
    assert "unexpected: extra.csv" in captured.err
    assert extra_path.read_text(encoding="utf-8") == "extra"
    assert manifest_path.read_bytes() == original_manifest
    extra_path.unlink()
    assert main(["reproduce", "--verify", "--output-dir", str(work)]) == 0
    assert "Checksum verification PASSED" in capsys.readouterr().out


def test_verify_requires_manifest_with_exact_expected_inventory(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    empty_dir = tmp_path / "empty"
    assert main(["reproduce", "--verify", "--output-dir", str(empty_dir)]) == 2
    assert "requires an existing checksum manifest" in capsys.readouterr().err
    assert not empty_dir.exists()

    bad_dir = tmp_path / "bad-manifest"
    bad_dir.mkdir()
    (bad_dir / "foo.csv").write_text("x", encoding="utf-8")
    (bad_dir / MANIFEST_NAME).write_text(
        f"{sha256_file(bad_dir / 'foo.csv')}  foo.csv\n", encoding="utf-8"
    )
    assert main(["reproduce", "--verify", "--output-dir", str(bad_dir)]) == 2
    captured = capsys.readouterr()
    assert "does not list exactly the expected 23 result files" in captured.err
    assert "missing from manifest: closed_loop_step.csv" in captured.err
    assert "unexpected in manifest: foo.csv" in captured.err
    assert (bad_dir / "foo.csv").read_text(encoding="utf-8") == "x"


def test_verify_detects_fresh_rerun_mismatch_without_overwriting(
    reproduced_output: Path,
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    work = tmp_path / "work"
    shutil.copytree(reproduced_output, work)
    manifest_bytes = (work / MANIFEST_NAME).read_bytes()
    csv_path = work / "open_loop_step.csv"
    csv_bytes = csv_path.read_bytes()

    def fake_run(output_dir: Path) -> int:
        target = Path(output_dir)
        for name in EXPECTED_RESULT_FILES:
            (target / name).write_bytes(b"not the recorded output")
        return 0

    monkeypatch.setattr(cli_module, "_run_reproduction_commands", fake_run)
    assert main(["reproduce", "--verify", "--output-dir", str(work)]) == 1
    captured = capsys.readouterr()
    assert "Checksum verification FAILED: 23 of 23 files differ" in captured.err
    assert "Freshly regenerated outputs differ from the manifest" in captured.err
    assert "Existing outputs and the manifest were left untouched" in captured.err
    assert csv_path.read_bytes() == csv_bytes
    assert (work / MANIFEST_NAME).read_bytes() == manifest_bytes


def test_reproduce_refuses_incomplete_or_extra_output_set(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    output_dir = tmp_path / "out"
    output_dir.mkdir()

    def fake_run(target: Path) -> int:
        directory = Path(target)
        for name in EXPECTED_RESULT_FILES[:-1]:
            (directory / name).write_bytes(b"stub")
        (directory / "extra.csv").write_bytes(b"extra")
        return 0

    monkeypatch.setattr(cli_module, "_run_reproduction_commands", fake_run)
    assert main(["reproduce", "--output-dir", str(output_dir)]) == 1
    captured = capsys.readouterr()
    assert "does not contain exactly the expected 23 result files" in captured.err
    assert "missing: saturation_antiwindup_metrics.csv" in captured.err
    assert "unexpected: extra.csv" in captured.err
    assert not (output_dir / MANIFEST_NAME).exists()


def test_parameter_sweep_command_writes_metrics_traces_and_two_figures(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    output_dir = tmp_path / "out"

    assert main(["parameter-sweep", "--output-dir", str(output_dir)]) == 0

    metrics_path = output_dir / "parameter_sweep_metrics.csv"
    traces_path = output_dir / "parameter_sweep_traces.csv"
    heatmap_path = output_dir / "parameter_sweep.png"
    traces_png_path = output_dir / "parameter_sweep_traces.png"
    for path in (metrics_path, traces_path, heatmap_path, traces_png_path):
        assert path.is_file()
    for path in (heatmap_path, traces_png_path):
        assert path.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
        assert path.stat().st_size > 10_000

    with metrics_path.open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert len(rows) == 45
    assert [row["case"] for row in rows[:3]] == [
        "k_8_tau_0.125",
        "k_10_tau_0.125",
        "k_12_tau_0.125",
    ]
    by_case = {row["case"]: row for row in rows}
    assert by_case["k_20_tau_0.25"]["settling_time_s"] == "0.310326"
    assert by_case["k_8_tau_0.25"]["settling_time_s"] == ""
    assert by_case["k_8_tau_0.25"]["steady_state_error_rad_s"] == "24.000000"
    assert by_case["k_8_tau_0.25"]["required_voltage_V"] == "15.000000"
    assert by_case["k_20_tau_0.125"]["settling_time_s"] == ""
    assert by_case["k_20_tau_0.125"]["tail_peak_to_peak_rad_s"] == "9.994448"
    assert by_case["k_40_tau_0.125"]["overshoot_percent"] == "18.159425"

    with traces_path.open(encoding="utf-8", newline="") as handle:
        traces = list(csv.DictReader(handle))
    assert len(traces) == 36_045
    fast_tail = [
        row
        for row in traces
        if row["case"] == "k_20_tau_0.125" and row["time_s"] in {"7.900000", "7.910000"}
    ]
    assert [float(row["speed_rad_s"]) for row in fast_tail] == pytest.approx(
        [120.0, 110.005552], abs=1e-5
    )

    out = capsys.readouterr().out
    assert (
        "Parameter sweep: r = 120 rad/s, Kp=1, Ki=5, Kd=0.002, Ts = 0.01 s, "
        "delay = 0 steps, u_limit = ±12 V, anti-windup = on, duration = 8 s"
    ) in out
    assert re.search(
        r"^\s*20\s+0\.25\s+1\s+1\s+0\.137\s+0\.00\s+0\.310\s+0\.000\s+0\.00\s+0\.0\s+0\.15$",
        out,
        re.MULTILINE,
    )
    assert re.search(
        r"^\s*8\s+0\.25\s+0\.4\s+1\s+n/a\s+0\.00\s+n/a\s+24\.000\s+20\.00\s+0\.0\s+8\.00$",
        out,
        re.MULTILINE,
    )
    assert re.search(
        r"^\s*20\s+0\.125\s+1\s+0\.5\s+0\.068\s+0\.94\s+n/a\s+4\.936\s+4\.11\s+10\.0\s+4\.01$",
        out,
        re.MULTILINE,
    )
    assert re.search(
        r"^\s*40\s+0\.125\s+2\s+0\.5\s+0\.029\s+18\.16\s+n/a\s+6\.440\s+5\.37\s+55\.8\s+4\.99$",
        out,
        re.MULTILINE,
    )
    assert "Note: n/a = not inside and staying in the ±2% band" in out
    assert "no delay, no load, no noise, and no retuning" in out
    assert "K = 8 (15 V) requires more than the ±12 V limit" in out
    assert "K = 10 (12 V) requires exactly the ±12 V limit" in out
    assert f"Saved: {metrics_path}" in out
    assert f"Saved: {traces_path}" in out
    assert f"Saved: {heatmap_path}" in out
    assert f"Saved: {traces_png_path}" in out


def test_parameter_sweep_command_supports_custom_kd_zero_grid_and_rejects_bad_inputs(
    tmp_path: Path,
    capsys: pytest.CaptureFixture[str],
) -> None:
    output_dir = tmp_path / "custom"
    assert (
        main(
            [
                "parameter-sweep",
                "--k-values",
                "20,40",
                "--tau-values",
                "0.125,0.25",
                "--kd",
                "0",
                "--output-dir",
                str(output_dir),
            ]
        )
        == 0
    )
    with (output_dir / "parameter_sweep_metrics.csv").open(
        encoding="utf-8", newline=""
    ) as handle:
        rows = list(csv.DictReader(handle))
    assert [row["case"] for row in rows] == [
        "k_20_tau_0.125",
        "k_40_tau_0.125",
        "k_20_tau_0.25",
        "k_40_tau_0.25",
    ]
    by_case = {row["case"]: row for row in rows}
    assert {row["kd"] for row in rows} == {"0"}
    assert by_case["k_20_tau_0.125"]["settling_time_s"] == "0.256371"
    assert by_case["k_40_tau_0.25"]["settling_time_s"] == "0.106674"
    assert by_case["k_40_tau_0.125"]["settling_time_s"] == ""
    assert by_case["k_40_tau_0.125"]["tail_peak_to_peak_rad_s"] == "53.902518"
    assert (output_dir / "parameter_sweep.png").stat().st_size > 10_000
    assert (output_dir / "parameter_sweep_traces.png").stat().st_size > 10_000
    with (output_dir / "parameter_sweep_traces.csv").open(
        encoding="utf-8", newline=""
    ) as handle:
        trace_rows = list(csv.DictReader(handle))
    assert len(trace_rows) == 4 * 801
    out = capsys.readouterr().out
    assert "Kd=0" in out
    assert "K = 8" not in out
    assert "K = 10" not in out

    bad_cases = [
        (["--k-values", "20,abc"], "k-values"),
        (["--tau-values", "0.25,0.25"], "重复"),
        (["--k-values", "20,0"], "有限正数"),
        (["--ts", "0.03"], "整数倍"),
        (["--duration", "0.2", "--ts", "0.03"], "整数倍"),
        (["--setpoint", "0"], "有限的正数"),
    ]
    for index, (flags, needle) in enumerate(bad_cases):
        bad_dir = tmp_path / f"bad-{index}"
        with pytest.raises(SystemExit) as exc_info:
            main(["parameter-sweep", *flags, "--output-dir", str(bad_dir)])
        assert exc_info.value.code == 2
        assert needle in capsys.readouterr().err
        assert not bad_dir.exists()
