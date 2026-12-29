"""时域性能指标：上升时间、超调量、调节时间与稳态误差。

所有函数都只接受一维、有限、等长且时间严格递增的数值序列。阶跃给定
``target`` 要求是正转速（rad/s）；本实验台的给定均为正值。

定义（与报告、README 保持一致）：

- **上升时间**：响应首次达到 ``0.1·target`` 到首次达到 ``0.9·target`` 的时间
  （默认 10–90%）；用相邻采样点线性插值，减小采样间隔带来的量化。
- **超调量**：``max(0, (max(y) - target) / target) × 100%``。
- **调节时间（2% 误差带）**：从给定/扰动发生时刻起，响应最后一次离开
  ``target ± 0.02·target`` 的边界后，重新进入并保持在该带内所需的时间。
  为避免把持续振荡末尾恰好落入带内的单个样本误报为“已调节”，要求最后
  一个带外样本之后至少有 ``min_inside_samples``（默认 2）个连续带内样本；
  带内样本不足或到仿真结束仍在带外时返回 ``None``。
- **稳态误差**：用末尾 ``tail_fraction``（默认最后 10%）的样本均值估计
  稳态转速，``|target - mean(y_tail)|``，单位 rad/s，并同时给出相对值。
- **尾窗峰峰值**：末尾 ``tail_fraction`` 窗口内的最大值与最小值之差，单位
  rad/s。持续振荡的响应即使均值接近给定值，尾窗峰峰值仍会很大；将它
  与稳态误差、调节时间一起看，避免只用均值误判“已经稳定”。
- **扰动恢复时间**：从负载扰动时刻起，用同一个 2% 误差带计算的调节时间。
- **最大跌落**：扰动之后相对于 ``target`` 的最大下降量（rad/s）。

对无法达到或无法进入误差带的情况返回 ``None`` 而不是编造数字；报告中的
表格会明确写成“未进入/—”。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.typing import ArrayLike, NDArray


DEFAULT_BAND = 0.02
DEFAULT_TAIL_FRACTION = 0.10


@dataclass(frozen=True)
class StepMetrics:
    """阶跃跟踪指标（正值给定）。"""

    rise_time_s: float | None
    overshoot_percent: float
    settling_time_s: float | None
    steady_state_error_rad_s: float
    steady_state_error_percent: float


@dataclass(frozen=True)
class DisturbanceMetrics:
    """负载扰动指标。恢复时间使用与阶跃相同的 2% 误差带或调用者指定误差带。"""

    max_drop_rad_s: float
    recovery_time_s: float | None
    steady_state_error_rad_s: float
    steady_state_error_percent: float


def _as_series(t: ArrayLike, y: ArrayLike) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    t_arr = np.asarray(t, dtype=float)
    y_arr = np.asarray(y, dtype=float)
    if t_arr.ndim != 1 or y_arr.ndim != 1:
        raise ValueError("t 和 y 必须是一维数组")
    if t_arr.size != y_arr.size:
        raise ValueError(f"t 和 y 的长度必须一致，收到 {t_arr.size} 和 {y_arr.size}")
    if t_arr.size < 2:
        raise ValueError("时域序列至少需要 2 个采样点")
    if not np.all(np.isfinite(t_arr)):
        raise ValueError("t 必须全部是有限数")
    if not np.all(np.isfinite(y_arr)):
        raise ValueError("y 必须全部是有限数")
    if np.any(np.diff(t_arr) <= 0.0):
        raise ValueError("t 必须严格递增")
    return t_arr, y_arr


def _as_signal(y: ArrayLike) -> NDArray[np.float64]:
    y_arr = np.asarray(y, dtype=float)
    if y_arr.ndim != 1:
        raise ValueError("y 必须是一维数组")
    if y_arr.size < 1:
        raise ValueError("y 至少需要 1 个采样点")
    if not np.all(np.isfinite(y_arr)):
        raise ValueError("y 必须全部是有限数")
    return y_arr


def _positive_target(target: float) -> float:
    value = float(target)
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"target 必须是有限的正数，收到 {target!r}")
    return value


def _validate_band(band: float) -> float:
    value = float(band)
    if not math.isfinite(value) or value <= 0.0 or value > 1.0:
        raise ValueError(f"band 必须在 (0, 1] 内，收到 {band!r}")
    return value


def _validate_tail_fraction(tail_fraction: float) -> float:
    value = float(tail_fraction)
    if not math.isfinite(value) or value <= 0.0 or value > 1.0:
        raise ValueError(f"tail_fraction 必须在 (0, 1] 内，收到 {tail_fraction!r}")
    return value


def _first_crossing_time(
    t: NDArray[np.float64],
    y: NDArray[np.float64],
    level: float,
) -> float | None:
    """首次达到（>=）level 的时间，用相邻两点线性插值。"""
    hits = np.flatnonzero(y >= level)
    if hits.size == 0:
        return None
    index = int(hits[0])
    if index == 0:
        return float(t[0])
    y_before = float(y[index - 1])
    y_after = float(y[index])
    t_before = float(t[index - 1])
    t_after = float(t[index])
    if y_after == y_before:
        return t_after
    fraction = (level - y_before) / (y_after - y_before)
    fraction = min(max(fraction, 0.0), 1.0)
    return float(t_before + fraction * (t_after - t_before))


def rise_time(
    t: ArrayLike,
    y: ArrayLike,
    target: float,
    *,
    low_fraction: float = 0.1,
    high_fraction: float = 0.9,
) -> float | None:
    """从低阈值首次上升到高阈值所需时间；到结束仍未达到高阈值则返回 None。"""
    t_arr, y_arr = _as_series(t, y)
    target = _positive_target(target)
    low = float(low_fraction)
    high = float(high_fraction)
    if not (math.isfinite(low) and math.isfinite(high) and 0.0 <= low < high <= 1.0):
        raise ValueError("要求 0 <= low_fraction < high_fraction <= 1")

    high_time = _first_crossing_time(t_arr, y_arr, high * target)
    if high_time is None:
        return None
    if y_arr[0] >= high * target:
        return 0.0
    low_time = _first_crossing_time(t_arr, y_arr, low * target)
    if low_time is None:
        # 初始值已经高于低阈值：从序列起点开始计。
        low_time = float(t_arr[0])
    return float(max(0.0, high_time - low_time))


def overshoot_percent(y: ArrayLike, target: float) -> float:
    """以给定值 target 为基准的最大超调百分比（无超调为 0）。"""
    y_arr = _as_signal(y)
    target = _positive_target(target)
    peak = float(np.max(y_arr))
    return max(0.0, (peak - target) / target * 100.0)


def settling_time(
    t: ArrayLike,
    y: ArrayLike,
    target: float,
    *,
    band: float = DEFAULT_BAND,
    t_start: float | None = None,
    min_inside_samples: int = 2,
) -> float | None:
    """从 t_start 起，响应最后一次离开并重新进入误差带后的时间（秒）。

    若从 t_start 起响应就一直在误差带内，返回 0.0。只有当最后一个带外
    样本之后至少有 ``min_inside_samples``（默认 2）个连续带内样本时，才
    认为响应重新进入并保持在带内；若到序列结束仍在带外，或只剩一个
    孤立带内样本，返回 None。边界由线性插值估计。
    """
    t_arr, y_arr = _as_series(t, y)
    target = _positive_target(target)
    band = _validate_band(band)
    if isinstance(min_inside_samples, bool) or not isinstance(min_inside_samples, int):
        raise ValueError(
            f"min_inside_samples 必须是正整数，收到 {min_inside_samples!r}"
        )
    if min_inside_samples < 1:
        raise ValueError(
            f"min_inside_samples 必须是正整数，收到 {min_inside_samples!r}"
        )
    start = float(t_arr[0]) if t_start is None else float(t_start)
    if not math.isfinite(start):
        raise ValueError(f"t_start 必须是有限数，收到 {t_start!r}")
    if start < float(t_arr[0]) - 1e-12 or start > float(t_arr[-1]) + 1e-12:
        raise ValueError("t_start 必须位于时间序列范围内")

    mask = t_arr >= start - 1e-12
    tt = t_arr[mask]
    yy = y_arr[mask]
    if tt.size < 2:
        raise ValueError("t_start 之后至少需要 2 个采样点")

    tolerance = band * target
    outside = np.flatnonzero(np.abs(yy - target) > tolerance)
    if outside.size == 0:
        return 0.0
    last = int(outside[-1])
    # 持续振荡的响应可能恰好在最后一个样本落入带内；这不足以证明
    # “重新进入并保持”。至少要求跨过一个采样区间的连续带内样本。
    if tt.size - 1 - last < min_inside_samples:
        return None

    error_before = abs(float(yy[last]) - target)
    error_after = abs(float(yy[last + 1]) - target)
    if error_before == error_after:
        return float(tt[last + 1] - start)
    fraction = (error_before - tolerance) / (error_before - error_after)
    fraction = min(max(fraction, 0.0), 1.0)
    crossing = float(tt[last] + fraction * (tt[last + 1] - tt[last]))
    return float(max(0.0, crossing - start))


def steady_state_error(
    y: ArrayLike,
    target: float,
    *,
    tail_fraction: float = DEFAULT_TAIL_FRACTION,
) -> float:
    """用末尾均值估计的稳态误差绝对值（rad/s）。"""
    y_arr = _as_signal(y)
    target = _positive_target(target)
    tail_fraction = _validate_tail_fraction(tail_fraction)
    tail_count = max(1, int(math.ceil(y_arr.size * tail_fraction)))
    tail_mean = float(np.mean(y_arr[-tail_count:]))
    return abs(target - tail_mean)


def tail_peak_to_peak(
    y: ArrayLike,
    *,
    tail_fraction: float = DEFAULT_TAIL_FRACTION,
) -> float:
    """末尾 ``tail_fraction`` 窗口内的峰峰值（最大值减小值），用于识别持续振荡。"""
    y_arr = _as_signal(y)
    tail_fraction = _validate_tail_fraction(tail_fraction)
    tail_count = max(1, int(math.ceil(y_arr.size * tail_fraction)))
    tail = y_arr[-tail_count:]
    return float(np.max(tail) - np.min(tail))


def compute_step_metrics(
    t: ArrayLike,
    y: ArrayLike,
    target: float,
    *,
    band: float = DEFAULT_BAND,
    tail_fraction: float = DEFAULT_TAIL_FRACTION,
) -> StepMetrics:
    """一次计算阶跃响应的全部指标。"""
    t_arr, y_arr = _as_series(t, y)
    target = _positive_target(target)
    band = _validate_band(band)
    tail_fraction = _validate_tail_fraction(tail_fraction)
    error = steady_state_error(y_arr, target, tail_fraction=tail_fraction)
    return StepMetrics(
        rise_time_s=rise_time(t_arr, y_arr, target),
        overshoot_percent=overshoot_percent(y_arr, target),
        settling_time_s=settling_time(t_arr, y_arr, target, band=band),
        steady_state_error_rad_s=error,
        steady_state_error_percent=error / target * 100.0,
    )


def compute_disturbance_metrics(
    t: ArrayLike,
    y: ArrayLike,
    target: float,
    *,
    t_disturbance: float,
    band: float = DEFAULT_BAND,
    tail_fraction: float = DEFAULT_TAIL_FRACTION,
) -> DisturbanceMetrics:
    """计算负载扰动后的最大跌落、恢复时间与尾部稳态误差。"""
    t_arr, y_arr = _as_series(t, y)
    target = _positive_target(target)
    band = _validate_band(band)
    tail_fraction = _validate_tail_fraction(tail_fraction)
    disturbance_time = float(t_disturbance)
    if not math.isfinite(disturbance_time):
        raise ValueError(f"t_disturbance 必须是有限数，收到 {t_disturbance!r}")
    if disturbance_time < float(t_arr[0]) - 1e-12 or disturbance_time > float(t_arr[-1]) + 1e-12:
        raise ValueError("t_disturbance 必须位于时间序列范围内")

    mask = t_arr >= disturbance_time - 1e-12
    after = y_arr[mask]
    if after.size == 0:
        raise ValueError("t_disturbance 之后没有采样点")

    error = steady_state_error(after, target, tail_fraction=tail_fraction)
    return DisturbanceMetrics(
        max_drop_rad_s=max(0.0, target - float(np.min(after))),
        recovery_time_s=settling_time(t_arr, y_arr, target, band=band, t_start=disturbance_time),
        steady_state_error_rad_s=error,
        steady_state_error_percent=error / target * 100.0,
    )
