"""方波生成器"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class AxisSquareWaveConfig:
    """单轴方波参数"""
    minimum: float
    maximum: float
    period: float


def square_wave_value(t: float, axis: AxisSquareWaveConfig) -> tuple[float, float]:
    """根据时间 t 生成方波值和速度"""
    if axis.period <= 0 or axis.minimum == axis.maximum:
        return axis.minimum, 0.0

    phase = (t % axis.period) / axis.period
    value = axis.minimum if phase < 0.5 else axis.maximum
    return value, 0.0
