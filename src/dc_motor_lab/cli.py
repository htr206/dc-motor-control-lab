"""命令行入口：开环阶跃、闭环 PID、P/PI/PID 对比、限幅/anti-windup 与负载扰动。"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Sequence

from . import __version__
from .closed_loop import simulate_closed_loop
from .control import PIDController
from .experiments import (
    ANTI_WINDUP_CASES,
    load_step_info,
    saturated_time_s,
    simulate_anti_windup_comparison,
    simulate_controller_comparison,
    simulate_load_disturbance_comparison,
    simulate_open_loop_step,
    write_anti_windup_metrics_csv,
    write_closed_loop_csv,
    write_controller_metrics_csv,
    write_load_disturbance_metrics_csv,
    write_load_disturbance_traces_csv,
    write_open_loop_csv,
)
from .metrics import compute_disturbance_metrics, compute_step_metrics
from .model import NOMINAL_MOTOR, rad_per_s_to_rpm
from .plotting import (
    plot_anti_windup_comparison,
    plot_closed_loop_step,
    plot_controller_comparison,
    plot_load_disturbance_comparison,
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

    anti_windup = subparsers.add_parser(
        "anti-windup",
        help="对比无限幅参考、限幅关 AW、限幅开 AW，保存图与指标表。",
    )
    anti_windup.add_argument("--kp", type=float, default=1.0, help="比例增益 Kp（默认 1.0）")
    anti_windup.add_argument("--ki", type=float, default=5.0, help="积分增益 Ki（默认 5.0）")
    anti_windup.add_argument("--kd", type=float, default=0.002, help="微分增益 Kd（默认 0.002）")
    anti_windup.add_argument("--dt", type=float, default=0.01, help="采样周期 Ts，单位 s（默认 0.01）")
    anti_windup.add_argument("--duration", type=float, default=4.0, help="仿真时长，单位 s（默认 4.0；须为 Ts 的整数倍）")
    anti_windup.add_argument("--setpoint", type=float, default=120.0, help="转速给定，单位 rad/s（默认 120）")
    anti_windup.add_argument(
        "--output-dir",
        type=Path,
        default=Path("results"),
        help="输出目录（默认 results）",
    )

    load = subparsers.add_parser(
        "load-disturbance",
        help="在稳态附近施加负载转矩阶跃，对比 P/PI/PID 的跌落、恢复与稳态误差。",
    )
    load.add_argument("--dt", type=float, default=0.01, help="采样周期 Ts，单位 s（默认 0.01）")
    load.add_argument("--duration", type=float, default=5.0, help="仿真时长，单位 s（默认 5.0；须为 Ts 的整数倍）")
    load.add_argument("--setpoint", type=float, default=120.0, help="转速给定，单位 rad/s（默认 120）")
    load.add_argument("--load-torque", type=float, default=0.4, help="负载阶跃幅值，单位 N·m（默认 0.4）")
    load.add_argument("--load-step-time", type=float, default=2.0, help="负载阶跃时刻，单位 s（默认 2.0）")
    load.add_argument(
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


def _run_anti_windup(args: argparse.Namespace) -> int:
    results = simulate_anti_windup_comparison(
        setpoint=args.setpoint,
        duration=args.duration,
        dt=args.dt,
        kp=args.kp,
        ki=args.ki,
        kd=args.kd,
    )
    metrics = {
        name: compute_step_metrics(result.t, result.speed, result.setpoint)
        for name, result in results.items()
    }
    output_dir: Path = args.output_dir
    csv_path = write_anti_windup_metrics_csv(
        results, output_dir / "saturation_antiwindup_metrics.csv"
    )
    png_path = plot_anti_windup_comparison(
        results,
        metrics,
        output_dir / "saturation_antiwindup.png",
    )
    first = next(iter(results.values()))
    cases = {case.key: case for case in ANTI_WINDUP_CASES}
    print(
        f"Saturation / anti-windup: r = {first.setpoint:g} rad/s, Ts = {first.dt:g} s, "
        f"Kp={first.controller.kp:g}, Ki={first.controller.ki:g}, Kd={first.controller.kd:g}"
    )
    print(
        f"{'case':<13} {'u_limit':>7} {'AW':>3} {'rise_s':>7} {'OS_%':>6} "
        f"{'settle_s':>8} {'sse_rad_s':>9} {'peak_speed':>10} "
        f"{'peak_demand_V':>13} {'peak_u_V':>8} {'sat_s':>6}"
    )
    for name, metric in metrics.items():
        controller = results[name].controller
        case = cases.get(name)
        limit_text = "none" if controller.output_limit is None else f"{controller.output_limit:g}"
        aw_text = (
            "n/a"
            if case is not None and case.anti_windup is None
            else ("on" if controller.anti_windup else "off")
        )
        print(
            f"{name:<13} {limit_text:>7} {aw_text:>3} "
            f"{_format_seconds(metric.rise_time_s):>7} "
            f"{metric.overshoot_percent:>6.2f} "
            f"{_format_seconds(metric.settling_time_s):>8} "
            f"{metric.steady_state_error_rad_s:>9.3f} "
            f"{float(max(results[name].speed)):>10.1f} "
            f"{float(max(abs(v) for v in results[name].voltage_unsaturated)):>13.3f} "
            f"{float(max(abs(v) for v in results[name].voltage)):>8.3f} "
            f"{saturated_time_s(results[name]):>6.3f}"
        )
    print("Note: unlimited is an ideal reference; it is not a real voltage condition.")
    print("Note: n/a = not applicable/undefined; sat_s = time controller demand exceeds the limit.")
    print(f"Saved: {csv_path}")
    print(f"Saved: {png_path}")
    return 0


def _run_load_disturbance(args: argparse.Namespace) -> int:
    results = simulate_load_disturbance_comparison(
        setpoint=args.setpoint,
        duration=args.duration,
        dt=args.dt,
        load_step_time=args.load_step_time,
        load_step_torque=args.load_torque,
    )
    metrics = {}
    for name, result in results.items():
        t_step, _ = load_step_info(result)
        metrics[name] = compute_disturbance_metrics(
            result.t,
            result.speed,
            result.setpoint,
            t_disturbance=t_step,
        )
    output_dir: Path = args.output_dir
    metrics_path = write_load_disturbance_metrics_csv(
        results, output_dir / "load_disturbance_metrics.csv"
    )
    traces_path = write_load_disturbance_traces_csv(
        results, output_dir / "load_disturbance_traces.csv"
    )
    png_path = plot_load_disturbance_comparison(
        results,
        metrics,
        output_dir / "load_disturbance.png",
    )
    first = next(iter(results.values()))
    t_step, step_torque = load_step_info(first)
    limit_text = "none" if first.controller.output_limit is None else f"±{first.controller.output_limit:g} V"
    print(
        f"Load disturbance: r = {first.setpoint:g} rad/s, Ts = {first.dt:g} s, "
        f"load step = {step_torque:g} N·m at t = {t_step:g} s, "
        f"u_limit = {limit_text}, anti-windup = {'on' if first.controller.anti_windup else 'off'}"
    )
    print(
        f"{'controller':<11} {'max_drop_rad_s':>15} {'max_drop_%':>10} "
        f"{'recovery_s':>10} {'sse_rad_s':>9} {'sse_%':>7}"
    )
    for name, metric in metrics.items():
        drop_percent = 100.0 * metric.max_drop_rad_s / first.setpoint
        print(
            f"{name:<11} {metric.max_drop_rad_s:>15.3f} {drop_percent:>10.2f} "
            f"{_format_seconds(metric.recovery_time_s):>10} "
            f"{metric.steady_state_error_rad_s:>9.3f} "
            f"{metric.steady_state_error_percent:>7.2f}"
        )
    print("Note: max drop and recovery are measured from r; recovery uses the ±2% band.")
    print("Note: n/a = no recovery to the band within the simulation (P cannot remove steady error).")
    print(f"Saved: {metrics_path}")
    print(f"Saved: {traces_path}")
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

    if args.command == "anti-windup":
        try:
            return _run_anti_windup(args)
        except ValueError as exc:
            parser.error(str(exc))

    if args.command == "load-disturbance":
        try:
            return _run_load_disturbance(args)
        except ValueError as exc:
            parser.error(str(exc))

    # 保持与项目第 1 天相同的默认行为：不带参数时打印版本号。
    print(f"dc-motor-control-lab {__version__}")
    return 0
