"""响应特征计算与阶跃响应段检测"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class ResponseMetrics:
    """响应特征"""
    overshoot: float          # 超调量 (%)
    rise_time: float          # 上升时间 (s)
    settling_time: float      # 稳定时间 (s)
    steady_error: float       # 稳态误差
    oscillation_count: int    # 震荡次数
    decay_ratio: float        # 衰减比


def compute_metrics(
    time_data: list[float],
    target: list[float],
    actual: list[float],
) -> ResponseMetrics:
    """计算响应特征"""
    if len(time_data) < 10 or len(target) != len(actual):
        return ResponseMetrics(0, 0, 0, 0, 0, 0)

    target_final = target[-1]
    target_initial = target[0]

    if abs(target_final - target_initial) < 0.001:
        return ResponseMetrics(0, 0, 0, 0, 0, 0)

    # 上升时间 (10% → 90%)
    threshold_10 = target_initial + 0.1 * (target_final - target_initial)
    threshold_90 = target_initial + 0.9 * (target_final - target_initial)

    rise_start = None
    rise_end = None
    for i, val in enumerate(actual):
        if rise_start is None and val >= threshold_10:
            rise_start = time_data[i]
        if rise_start is not None and val >= threshold_90:
            rise_end = time_data[i]
            break

    rise_time = (rise_end - rise_start) if rise_start and rise_end else 0.0

    # 超调量
    max_val = max(actual)
    if target_final > target_initial:
        overshoot = max(0, (max_val - target_final) / (target_final - target_initial) * 100)
    else:
        overshoot = max(0, (target_final - min(actual)) / (target_initial - target_final) * 100)

    # 稳态误差
    last_n = max(1, len(actual) // 10)
    steady_error = sum(abs(target_final - a) for a in actual[-last_n:]) / last_n

    # 震荡次数
    oscillation_count = 0
    for i in range(1, len(actual)):
        if (actual[i-1] < target_final and actual[i] > target_final) or \
           (actual[i-1] > target_final and actual[i] < target_final):
            oscillation_count += 1

    # 衰减比
    decay_ratio = 0.0
    if oscillation_count >= 2:
        peaks = []
        for i in range(1, len(actual) - 1):
            if actual[i] > actual[i-1] and actual[i] > actual[i+1]:
                peaks.append(actual[i] - target_final)
        if len(peaks) >= 2:
            decay_ratio = peaks[-1] / peaks[0] if peaks[0] != 0 else 0

    return ResponseMetrics(
        overshoot=overshoot,
        rise_time=rise_time,
        settling_time=time_data[-1] - time_data[0],
        steady_error=steady_error,
        oscillation_count=oscillation_count,
        decay_ratio=decay_ratio,
    )


def detect_step_segments(
    time_data: list[float],
    target: list[float],
    actual: list[float],
    threshold: float = 0.01,
    pre_points: int = 20,
    post_points: int = 80,
) -> list[dict[str, list[float]]]:
    """
    检测 target 切换点，提取有效阶跃响应段

    Args:
        time_data, target, actual: 完整时间序列
        threshold: target 变化阈值，超过此值认为是阶跃
        pre_points: 阶跃前保留点数
        post_points: 阶跃后保留点数

    Returns:
        每个阶跃响应段的列表，每个段包含 time/target/actual
    """
    segments = []
    if len(target) < pre_points + post_points + 10:
        return segments

    # 找 target 变化点
    changes = []
    for i in range(1, len(target)):
        if abs(target[i] - target[i-1]) > threshold:
            # 去重：如果和上一个变化点太近，跳过
            if changes and i - changes[-1] < 10:
                continue
            changes.append(i)

    for idx in changes:
        start = max(0, idx - pre_points)
        end = min(len(target), idx + post_points)

        segment = {
            "time": time_data[start:end],
            "target": target[start:end],
            "actual": actual[start:end],
        }
        segments.append(segment)

    return segments
