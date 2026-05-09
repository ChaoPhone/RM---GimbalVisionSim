"""PID 参数安全限幅与满意度判断"""

from __future__ import annotations

from dataclasses import dataclass

from agent.metrics import ResponseMetrics


@dataclass
class PIDParams:
    """PID 参数"""
    kp: float
    ki: float
    kd: float
    max_output: float = 0.0
    max_integral: float = 0.0


def apply_safe_limits(
    recommendations: dict[str, PIDParams],
    safe_limits: dict,
) -> dict[str, PIDParams]:
    """对推荐参数应用安全限幅"""
    safe_params: dict[str, PIDParams] = {}

    for name, params in recommendations.items():
        limits = safe_limits.get(name, {})

        kp = max(limits.get("kp_min", 0), min(params.kp, limits.get("kp_max", 1000)))
        ki = max(limits.get("ki_min", 0), min(params.ki, limits.get("ki_max", 100)))
        kd = max(limits.get("kd_min", 0), min(params.kd, limits.get("kd_max", 100)))

        safe_params[name] = PIDParams(kp, ki, kd, params.max_output, params.max_integral)

    return safe_params


def is_satisfactory(
    metrics: dict[str, ResponseMetrics],
    threshold: dict,
) -> bool:
    """判断响应是否满足要求"""
    for axis, m in metrics.items():
        if m.overshoot > threshold.get("overshoot", 5.0):
            return False
        if m.rise_time > threshold.get("rise_time", 0.5):
            return False
        if m.steady_error > threshold.get("steady_error", 0.01):
            return False
    return True


def is_better(
    current: dict[str, ResponseMetrics],
    best: dict[str, ResponseMetrics],
) -> bool:
    """判断当前参数是否优于历史最佳"""
    current_overshoot = sum(m.overshoot for m in current.values())
    best_overshoot = sum(m.overshoot for m in best.values())
    return current_overshoot < best_overshoot
