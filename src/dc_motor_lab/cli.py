"""命令行入口：目前提供 open-loop 实验，后续会扩展为全量实验。"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Sequence

from . import __version__
from .experiments import simulate_open_loop_step, write_open_loop_csv
from .model import NOMINAL_MOTOR, rad_per_s_to_rpm
from .plotting import plot_open_loop_step


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m dc_motor_lab",
        description="直流电机闭环调速实验台：一阶模型、开环阶跃与后续闭环实验。",
    )
    parser.add_argument(
        "--version",
        action="version",
        version=f"dc-motor-control-lab {__version__}",
    )
    subparsers = parser.add_subparsers(dest="command", metavar="COMMAND")

    open_loop = subparsers.add_parser(
        "open-loop",
        help="运行一阶模型的开环阶跃，保存 CSV 与 PNG。",
    )
    open_loop.add_argument("--voltage", type=float, default=6.0, help="阶跃电压，单位 V（默认 6）")
    open_loop.add_argument(
        "--duration",
        type=float,
        default=6.0 * NOMINAL_MOTOR.tau,
        help="仿真时长，单位 s（默认 6τ = 1.5）",
    )
    open_loop.add_argument("--dt", type=float, default=0.001, help="数据时间间隔，单位 s（默认 0.001）")
    open_loop.add_argument(
        "--output-dir",
        type=Path,
        default=Path("results"),
        help="输出目录（默认 results）",
    )
    return parser


def _run_open_loop(args: argparse.Namespace) -> int:
    result = simulate_open_loop_step(
        voltage=args.voltage,
        duration=args.duration,
        dt=args.dt,
    )
    output_dir: Path = args.output_dir
    csv_path = write_open_loop_csv(result, output_dir / "open_loop_step.csv")
    png_path = plot_open_loop_step(result, output_dir / "open_loop_step.png")

    motor = result.motor
    print(f"K = {motor.K:g} (rad/s)/V, tau = {motor.tau:g} s, u = {result.voltage:g} V")
    print(
        f"Steady-state speed (K * u) = {result.steady_state_speed:.3f} rad/s "
        f"({float(rad_per_s_to_rpm(result.steady_state_speed)):.1f} rpm)"
    )
    print(
        f"At t = tau: {result.speed_at_tau:.3f} rad/s "
        f"({100.0 * result.speed_at_tau / result.steady_state_speed:.3f}% of steady state)"
    )
    print(
        f"At t = {result.t[-1]:.3f} s ({result.t[-1] / motor.tau:.1f} tau): "
        f"{result.omega[-1]:.3f} rad/s "
        f"({100.0 * result.omega[-1] / result.steady_state_speed:.3f}% of steady state)"
    )
    print(f"Saved: {csv_path}")
    print(f"Saved: {png_path}")
    return 0


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.command == "open-loop":
        try:
            return _run_open_loop(args)
        except ValueError as exc:
            parser.error(str(exc))

    # 保持与项目第 1 天相同的默认行为：不带参数时打印版本号。
    print(f"dc-motor-control-lab {__version__}")
    return 0
