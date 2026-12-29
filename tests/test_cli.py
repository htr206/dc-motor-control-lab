"""命令行入口与结果文件生成的测试。"""

from __future__ import annotations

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
