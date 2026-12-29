"""命令行入口：开环阶跃、闭环 PID 阶跃与 P/PI/PID 对比。"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Sequence

from . import __version__
from .closed_loop import simulate_closed_loop
from .control import PIDController
from .experiments import (
    simulate_controller_comparison,
    simulate_open_loop_step,
    write_closed_loop_csv,
    write_controller_metrics_csv,
    write_open_loop_csv,
)
from .metrics import compute_step_metrics
from .model import NOMINAL_MOTOR, rad_per_s_to_rpm
from .plotting import (
    plot_closed_loop_step,
    plot_controller_comparison,
    plot_open_loop_step,
)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m dc_motor_lab",
        description="直流电机闭环调速实验台：一阶模型、开环阶跃、闭环 PID 与 P/PI/PID 对比。",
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

    closed_loop = subparsers.add_parser(
        "closed-loop",
        help="运行一次 PID 闭环阶跃，保存轨迹 CSV 与指标图。",
    )
    closed_loop.add_argument("--kp", type=float, default=1.0, help="比例增益 Kp，单位 V/(rad/s)（默认 1.0）")
    closed_loop.add_argument("--ki", type=float, default=5.0, help="积分增益 Ki，单位 V/rad（默认 5.0；0 即关闭积分）")
    closed_loop.add_argument("--kd", type=float, default=0.002, help="微分增益 Kd，单位 V·s²/rad（默认 0.002；0 即关闭微分）")
    closed_loop.add_argument("--dt", type=float, default=0.01, help="采样周期 Ts，单位 s（默认 0.01）")
    closed_loop.add_argument("--duration", type=float, default=4.0, help="仿真时长，单位 s（默认 4.0；必须是 Ts 的整数倍）")
    closed_loop.add_argument("--setpoint", type=float, default=120.0, help="转速给定，单位 rad/s（默认 120）")
    closed_loop.add_argument(
        "--output-dir",
        type=Path,
        default=Path("results"),
        help="输出目录（默认 results）",
    )

    compare = subparsers.add_parser(
        "compare-controllers",
        help="在同一限幅/采样条件下运行 P、PI、PID 阶跃对比，保存图与指标表。",
    )
    compare.add_argument("--dt", type=float, default=0.01, help="采样周期 Ts，单位 s（默认 0.01）")
    compare.add_argument("--duration", type=float, default=4.0, help="仿真时长，单位 s（默认 4.0；必须是 Ts 的整数倍）")
    compare.add_argument("--setpoint", type=float, default=120.0, help="转速给定，单位 rad/s（默认 120）")
    compare.add_argument(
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


def _format_seconds(value: float | None) -> str:
    return "n/a" if value is None else f"{value:.3f}"


def _run_closed_loop(args: argparse.Namespace) -> int:
    controller = PIDController(
        kp=args.kp,
        ki=args.ki,
        kd=args.kd,
        dt=args.dt,
    )
    result = simulate_closed_loop(
        controller,
        setpoint=args.setpoint,
        duration=args.duration,
    )
    metrics = compute_step_metrics(result.t, result.speed, result.setpoint)
    output_dir: Path = args.output_dir
    csv_path = write_closed_loop_csv(result, output_dir / "closed_loop_step.csv")
    png_path = plot_closed_loop_step(metrics=metrics, result=result, path=output_dir / "closed_loop_step.png")

    limit_text = "none" if controller.output_limit is None else f"±{controller.output_limit:g} V"
    print(
        f"Closed-loop PID step: Kp={controller.kp:g} V/(rad/s), Ki={controller.ki:g} V/rad, "
        f"Kd={controller.kd:g} V·s²/rad, Ts={controller.dt:g} s, r={result.setpoint:g} rad/s, "
        f"u_limit={limit_text}, anti-windup={'on' if controller.anti_windup else 'off'}"
    )
    print(f"Rise time (10-90%): {_format_seconds(metrics.rise_time_s)} s")
    print(f"Overshoot: {metrics.overshoot_percent:.2f}%")
    print(f"Settling time (2% band): {_format_seconds(metrics.settling_time_s)} s")
    print(
        f"Steady-state error: {metrics.steady_state_error_rad_s:.3f} rad/s "
        f"({metrics.steady_state_error_percent:.2f}%)"
    )
    print(f"Peak applied voltage: {max(abs(float(v)) for v in result.voltage):.3f} V")
    print(f"Peak controller demand (before limit): {max(abs(float(v)) for v in result.voltage_unsaturated):.3f} V")
    print(f"Saved: {csv_path}")
    print(f"Saved: {png_path}")
    return 0


def _run_compare_controllers(args: argparse.Namespace) -> int:
    results = simulate_controller_comparison(
        setpoint=args.setpoint,
        duration=args.duration,
        dt=args.dt,
    )
    metrics = {
        name: compute_step_metrics(result.t, result.speed, result.setpoint)
        for name, result in results.items()
    }
    output_dir: Path = args.output_dir
    csv_path = write_controller_metrics_csv(results, output_dir / "controller_step_metrics.csv")
    png_path = plot_controller_comparison(
        results,
        metrics,
        output_dir / "controller_step_comparison.png",
    )
    first = next(iter(results.values()))
    print(
        f"Controller comparison: r = {first.setpoint:g} rad/s, Ts = {first.dt:g} s, "
        f"u_limit = ±{first.controller.output_limit:g} V, "
        f"anti-windup = {'on' if first.controller.anti_windup else 'off'}"
    )
    print(f"{'controller':<10} {'rise_s':>8} {'overshoot_%':>12} {'settle_s':>9} {'sse_rad_s':>10} {'sse_%':>7}")
    for name, metric in metrics.items():
        print(
            f"{name:<10} {_format_seconds(metric.rise_time_s):>8} "
            f"{metric.overshoot_percent:>12.2f} {_format_seconds(metric.settling_time_s):>9} "
            f"{metric.steady_state_error_rad_s:>10.3f} {metric.steady_state_error_percent:>7.2f}"
        )
    print("Note: n/a means the response never enters/stays in the ±2% band by the end.")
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

    if args.command == "closed-loop":
        try:
            return _run_closed_loop(args)
        except ValueError as exc:
            parser.error(str(exc))

    if args.command == "compare-controllers":
        try:
            return _run_compare_controllers(args)
        except ValueError as exc:
            parser.error(str(exc))

    # 保持与项目第 1 天相同的默认行为：不带参数时打印版本号。
    print(f"dc-motor-control-lab {__version__}")
    return 0
