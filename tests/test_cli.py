"""命令行入口与结果文件生成的测试。"""

from __future__ import annotations

import csv
import re
from pathlib import Path

import pytest

from dc_motor_lab import __version__
from dc_motor_lab.cli import main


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
