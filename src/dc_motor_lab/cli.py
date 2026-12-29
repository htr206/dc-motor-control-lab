"""命令行入口：开环阶跃、闭环 PID、P/PI/PID 对比、anti-windup、负载扰动、数字实现与参数摄动。"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Sequence

from . import __version__
from .closed_loop import simulate_closed_loop
from .control import PIDController
from .experiments import (
    ANTI_WINDUP_CASES,
    PARAMETER_SWEEP_DURATION,
    PARAMETER_SWEEP_K_VALUES,
    PARAMETER_SWEEP_TAU_VALUES,
    PARAMETER_SWEEP_TS,
    SAMPLING_DELAY_DURATION,
    SAMPLING_DELAY_PERIODS,
    SAMPLING_DELAY_STEPS,
    load_step_info,
    saturated_time_s,
    simulate_anti_windup_comparison,
    simulate_controller_comparison,
    simulate_load_disturbance_comparison,
    simulate_open_loop_step,
    simulate_parameter_sweep,
    simulate_sampling_delay_comparison,
    write_anti_windup_metrics_csv,
    write_closed_loop_csv,
    write_controller_metrics_csv,
    write_load_disturbance_metrics_csv,
    write_load_disturbance_traces_csv,
    write_open_loop_csv,
    write_parameter_sweep_metrics_csv,
    write_parameter_sweep_traces_csv,
    write_sampling_delay_metrics_csv,
    write_sampling_delay_traces_csv,
)
from .metrics import compute_disturbance_metrics, compute_step_metrics, tail_peak_to_peak
from .model import NOMINAL_MOTOR, rad_per_s_to_rpm
from .plotting import (
    plot_anti_windup_comparison,
    plot_closed_loop_step,
    plot_controller_comparison,
    plot_load_disturbance_comparison,
    plot_open_loop_step,
    plot_parameter_sweep_heatmaps,
    plot_parameter_sweep_traces,
    plot_sampling_delay_comparison,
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

    default_periods = ",".join(f"{value:g}" for value in SAMPLING_DELAY_PERIODS)
    default_delay_steps = ",".join(str(value) for value in SAMPLING_DELAY_STEPS)
    sampling_delay = subparsers.add_parser(
        "sampling-delay",
        help="对比采样周期与一拍测量延迟：同一组 PID 增益下的转速、超调、调节时间与尾窗峰峰值。",
    )
    sampling_delay.add_argument("--kp", type=float, default=1.0, help="比例增益 Kp（默认 1.0）")
    sampling_delay.add_argument("--ki", type=float, default=5.0, help="积分增益 Ki（默认 5.0）")
    sampling_delay.add_argument("--kd", type=float, default=0.002, help="微分增益 Kd（默认 0.002）")
    sampling_delay.add_argument(
        "--periods",
        default=default_periods,
        metavar="LIST",
        help=f"逗号分隔的采样周期 Ts，单位 s（默认 {default_periods}）",
    )
    sampling_delay.add_argument(
        "--delay-steps",
        default=default_delay_steps,
        metavar="LIST",
        help=(
            "逗号分隔的测量延迟拍数（默认 "
            f"{default_delay_steps}；1 表示控制器晚一拍读取转速，实际延迟为 Ts）"
        ),
    )
    sampling_delay.add_argument(
        "--duration",
        type=float,
        default=SAMPLING_DELAY_DURATION,
        help=(
            f"每个案例的仿真时长，单位 s（默认 {SAMPLING_DELAY_DURATION:g}；"
            "必须是所有 Ts 的公共整数倍）"
        ),
    )
    sampling_delay.add_argument("--setpoint", type=float, default=120.0, help="转速给定，单位 rad/s（默认 120）")
    sampling_delay.add_argument(
        "--output-dir",
        type=Path,
        default=Path("results"),
        help="输出目录（默认 results）",
    )

    default_k_values = ",".join(f"{value:g}" for value in PARAMETER_SWEEP_K_VALUES)
    default_tau_values = ",".join(f"{value:g}" for value in PARAMETER_SWEEP_TAU_VALUES)
    parameter_sweep = subparsers.add_parser(
        "parameter-sweep",
        help=(
            "扫描对象增益 K 与时间常数 τ：固定 PID 增益下比较调节时间、超调、"
            "稳态误差与尾窗峰峰值，保留全部失败案例。"
        ),
    )
    parameter_sweep.add_argument("--kp", type=float, default=1.0, help="比例增益 Kp（默认 1.0）")
    parameter_sweep.add_argument("--ki", type=float, default=5.0, help="积分增益 Ki（默认 5.0）")
    parameter_sweep.add_argument("--kd", type=float, default=0.002, help="微分增益 Kd（默认 0.002；0 即关闭微分）")
    parameter_sweep.add_argument(
        "--k-values",
        default=default_k_values,
        metavar="LIST",
        help=(
            "逗号分隔的对象稳态增益 K，单位 (rad/s)/V（默认 "
            f"{default_k_values}；顺序保留）"
        ),
    )
    parameter_sweep.add_argument(
        "--tau-values",
        default=default_tau_values,
        metavar="LIST",
        help=(
            "逗号分隔的对象时间常数 τ，单位 s（默认 "
            f"{default_tau_values}；顺序保留）"
        ),
    )
    parameter_sweep.add_argument(
        "--ts",
        type=float,
        default=PARAMETER_SWEEP_TS,
        help=(
            f"采样周期 Ts，单位 s（默认 {PARAMETER_SWEEP_TS:g}；"
            "duration 必须是它的整数倍）"
        ),
    )
    parameter_sweep.add_argument(
        "--duration",
        type=float,
        default=PARAMETER_SWEEP_DURATION,
        help=(
            f"每个案例的仿真时长，单位 s（默认 {PARAMETER_SWEEP_DURATION:g}；"
            "必须是 Ts 的整数倍）"
        ),
    )
    parameter_sweep.add_argument("--setpoint", type=float, default=120.0, help="转速给定，单位 rad/s（默认 120）")
    parameter_sweep.add_argument(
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


def _parse_float_list(text: str, option: str) -> tuple[float, ...]:
    items = [item.strip() for item in text.split(",")]
    if not items or any(not item for item in items):
        raise ValueError(f"{option} 必须是非空的逗号分隔数字列表，收到 {text!r}")
    try:
        return tuple(float(item) for item in items)
    except ValueError as exc:
        raise ValueError(f"{option} 必须是逗号分隔的数字，收到 {text!r}") from exc


def _parse_int_list(text: str, option: str) -> tuple[int, ...]:
    items = [item.strip() for item in text.split(",")]
    if not items or any(not item for item in items):
        raise ValueError(f"{option} 必须是非空的逗号分隔整数列表，收到 {text!r}")
    try:
        return tuple(int(item) for item in items)
    except ValueError as exc:
        raise ValueError(f"{option} 必须是逗号分隔的整数，收到 {text!r}") from exc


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


def _run_sampling_delay(args: argparse.Namespace) -> int:
    periods = _parse_float_list(args.periods, "periods")
    delay_steps = _parse_int_list(args.delay_steps, "delay-steps")
    results = simulate_sampling_delay_comparison(
        setpoint=args.setpoint,
        duration=args.duration,
        sampling_periods=periods,
        delay_steps=delay_steps,
        kp=args.kp,
        ki=args.ki,
        kd=args.kd,
    )
    metrics = {
        name: compute_step_metrics(result.t, result.speed, result.setpoint)
        for name, result in results.items()
    }
    output_dir: Path = args.output_dir
    metrics_path = write_sampling_delay_metrics_csv(
        results, output_dir / "sampling_delay_metrics.csv"
    )
    traces_path = write_sampling_delay_traces_csv(
        results, output_dir / "sampling_delay_traces.csv"
    )
    png_path = plot_sampling_delay_comparison(
        results,
        metrics,
        output_dir / "sampling_delay.png",
    )
    first = next(iter(results.values()))
    print(
        f"Sampling period / measurement delay: r = {first.setpoint:g} rad/s, "
        f"Kp={first.controller.kp:g}, Ki={first.controller.ki:g}, Kd={first.controller.kd:g}, "
        f"u_limit = ±{first.controller.output_limit:g} V, "
        f"anti-windup = {'on' if first.controller.anti_windup else 'off'}, "
        f"duration = {first.t[-1]:g} s"
    )
    print(
        f"{'Ts_s':>6} {'delay_steps':>11} {'delay_ms':>8} {'rise_s':>7} {'OS_%':>7} "
        f"{'settle_s':>8} {'sse_rad_s':>9} {'sse_%':>7} {'tail_pp':>8} {'sat_s':>6}"
    )
    for name, result in results.items():
        metric = metrics[name]
        delay_ms = 1000.0 * result.dt * result.measurement_delay_steps
        print(
            f"{result.dt:>6g} {result.measurement_delay_steps:>11d} {delay_ms:>8.1f} "
            f"{_format_seconds(metric.rise_time_s):>7} {metric.overshoot_percent:>7.2f} "
            f"{_format_seconds(metric.settling_time_s):>8} "
            f"{metric.steady_state_error_rad_s:>9.3f} "
            f"{metric.steady_state_error_percent:>7.2f} "
            f"{tail_peak_to_peak(result.speed):>8.1f} "
            f"{saturated_time_s(result):>6.2f}"
        )
    print("Note: n/a = not inside and staying in the ±2% band by the end of the record.")
    print(
        "Note: delay_steps = 1 means the controller reads the previous sample; "
        "its actual delay is Ts (delay_ms column)."
    )
    print("Note: tail_pp = peak-to-peak of the last 10% of the record; sat_s = time demand exceeds ±12 V.")
    print(f"Saved: {metrics_path}")
    print(f"Saved: {traces_path}")
    print(f"Saved: {png_path}")
    return 0


def _run_parameter_sweep(args: argparse.Namespace) -> int:
    k_values = _parse_float_list(args.k_values, "k-values")
    tau_values = _parse_float_list(args.tau_values, "tau-values")
    results = simulate_parameter_sweep(
        setpoint=args.setpoint,
        duration=args.duration,
        plant_k_values=k_values,
        plant_tau_values=tau_values,
        sampling_period=args.ts,
        kp=args.kp,
        ki=args.ki,
        kd=args.kd,
    )
    metrics = {
        name: compute_step_metrics(result.t, result.speed, result.setpoint)
        for name, result in results.items()
    }
    output_dir: Path = args.output_dir
    metrics_path = write_parameter_sweep_metrics_csv(
        results, output_dir / "parameter_sweep_metrics.csv"
    )
    traces_path = write_parameter_sweep_traces_csv(
        results, output_dir / "parameter_sweep_traces.csv"
    )
    heatmap_path = plot_parameter_sweep_heatmaps(
        results,
        metrics,
        output_dir / "parameter_sweep.png",
    )
    traces_png_path = plot_parameter_sweep_traces(
        results,
        metrics,
        output_dir / "parameter_sweep_traces.png",
    )
    first = next(iter(results.values()))
    print(
        f"Parameter sweep: r = {first.setpoint:g} rad/s, "
        f"Kp={first.controller.kp:g}, Ki={first.controller.ki:g}, Kd={first.controller.kd:g}, "
        f"Ts = {first.dt:g} s, delay = 0 steps, "
        f"u_limit = ±{first.controller.output_limit:g} V, "
        f"anti-windup = {'on' if first.controller.anti_windup else 'off'}, "
        f"duration = {first.t[-1]:g} s"
    )
    print(
        f"{'K':>4} {'tau':>6} {'K/K0':>5} {'tau/tau0':>8} {'rise_s':>7} {'OS_%':>6} "
        f"{'settle_s':>8} {'sse_rad_s':>9} {'sse_%':>7} {'tail_pp':>8} {'sat_s':>6}"
    )
    for name, result in results.items():
        metric = metrics[name]
        plant_k = float(result.motor.K)
        plant_tau = float(result.motor.tau)
        print(
            f"{plant_k:>4g} {plant_tau:>6g} "
            f"{plant_k / NOMINAL_MOTOR.K:>5g} {plant_tau / NOMINAL_MOTOR.tau:>8g} "
            f"{_format_seconds(metric.rise_time_s):>7} {metric.overshoot_percent:>6.2f} "
            f"{_format_seconds(metric.settling_time_s):>8} "
            f"{metric.steady_state_error_rad_s:>9.3f} "
            f"{metric.steady_state_error_percent:>7.2f} "
            f"{tail_peak_to_peak(result.speed):>8.1f} "
            f"{saturated_time_s(result):>6.2f}"
        )
    print("Note: n/a = not inside and staying in the ±2% band by the end of the record; n/a does not prove divergence.")
    print(
        "Note: same fixed gains for every case; no delay, no load, no noise, and no retuning. "
        "tail_pp = peak-to-peak of the last 10% of the record; sat_s = time demand exceeds ±12 V."
    )
    limit = first.controller.output_limit if first.controller.output_limit is not None else 12.0
    required_by_k: dict[float, float] = {}
    for result in results.values():
        required_by_k[float(result.motor.K)] = float(result.setpoint) / float(result.motor.K)
    infeasible = sorted(value for value, voltage in required_by_k.items() if voltage > limit + 1e-9)
    at_limit = sorted(
        value for value, voltage in required_by_k.items() if abs(voltage - limit) <= 1e-9
    )
    if infeasible:
        values = ", ".join(
            f"{value:g} ({required_by_k[value]:g} V)" for value in infeasible
        )
        print(
            f"Note: K = {values} requires more than the ±{limit:g} V limit at steady state; "
            "those cases cannot reach the setpoint under the voltage limit (they saturate)."
        )
    if at_limit:
        values = ", ".join(
            f"{value:g} ({required_by_k[value]:g} V)" for value in at_limit
        )
        print(
            f"Note: K = {values} requires exactly the ±{limit:g} V limit at steady state, "
            "leaving no steady-state voltage headroom."
        )
    print(f"Saved: {metrics_path}")
    print(f"Saved: {traces_path}")
    print(f"Saved: {heatmap_path}")
    print(f"Saved: {traces_png_path}")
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

    if args.command == "sampling-delay":
        try:
            return _run_sampling_delay(args)
        except ValueError as exc:
            parser.error(str(exc))

    if args.command == "parameter-sweep":
        try:
            return _run_parameter_sweep(args)
        except ValueError as exc:
            parser.error(str(exc))

    # 保持与项目第 1 天相同的默认行为：不带参数时打印版本号。
    print(f"dc-motor-control-lab {__version__}")
    return 0
