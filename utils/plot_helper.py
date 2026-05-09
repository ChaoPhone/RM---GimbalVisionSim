"""
matplotlib 可视化工具

提供实时曲线绘制和 Y 轴范围计算，供 sim_main 和 pid_agent 共用。
"""

from __future__ import annotations

import math

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

from sim_main.runtime import VisionSimConfig, VisionSimRuntime


def axis_limits(
    config_min: float,
    config_max: float,
    targets: list[float],
    actuals: list[float],
) -> tuple[float, float]:
    """根据配置范围和实际数据计算 Y 轴上下限（含 15% 余量）"""
    values = [config_min, config_max]
    values.extend(v for v in targets if not math.isnan(v))
    values.extend(v for v in actuals if not math.isnan(v))

    low = min(values)
    high = max(values)
    span = high - low
    margin = 0.1 if span <= 1e-6 else max(0.05, span * 0.15)
    return low - margin, high + margin


def run_plot(runtime: VisionSimRuntime, config: VisionSimConfig) -> None:
    """
    启动 matplotlib 实时曲线（阻塞）

    适用于：
    - sim_main/main.py 独立运行
    - pid_agent/agent_main.py CLI 模式（主线程）
    """
    plt.style.use("seaborn-v0_8-darkgrid")
    fig, (yaw_ax, pitch_ax) = plt.subplots(2, 1, sharex=True)
    yaw_target_line, = yaw_ax.plot([], [], label="Yaw Target")
    yaw_actual_line, = yaw_ax.plot([], [], label="Yaw Actual")
    pitch_target_line, = pitch_ax.plot([], [], label="Pitch Target")
    pitch_actual_line, = pitch_ax.plot([], [], label="Pitch Actual")

    yaw_ax.legend()
    pitch_ax.legend()
    yaw_ax.set_ylabel("Yaw (rad)")
    pitch_ax.set_ylabel("Pitch (rad)")
    pitch_ax.set_xlabel("Time (s)")
    yaw_ax.set_title("Yaw - Last 10 Seconds")
    pitch_ax.set_title("Pitch - Last 10 Seconds")

    def init() -> tuple[object, ...]:
        yaw_ax.set_xlim(0, config.history_seconds)
        pitch_ax.set_xlim(0, config.history_seconds)
        yaw_ax.set_ylim(*axis_limits(config.yaw.minimum, config.yaw.maximum, [], []))
        pitch_ax.set_ylim(*axis_limits(config.pitch.minimum, config.pitch.maximum, [], []))
        return (
            yaw_target_line,
            yaw_actual_line,
            pitch_target_line,
            pitch_actual_line,
        )

    def update(_frame: int) -> tuple[object, ...]:
        snapshot = runtime.snapshot_history()
        xs = snapshot["time"]
        if not xs:
            return (
                yaw_target_line,
                yaw_actual_line,
                pitch_target_line,
                pitch_actual_line,
            )

        yaw_target = snapshot["yaw_target"]
        yaw_actual = snapshot["yaw_actual"]
        pitch_target = snapshot["pitch_target"]
        pitch_actual = snapshot["pitch_actual"]

        x_end = xs[-1]
        x_start = max(0.0, x_end - config.history_seconds)
        yaw_ax.set_xlim(x_start, x_start + config.history_seconds)
        pitch_ax.set_xlim(x_start, x_start + config.history_seconds)

        yaw_ax.set_ylim(*axis_limits(config.yaw.minimum, config.yaw.maximum, yaw_target, yaw_actual))
        pitch_ax.set_ylim(
            *axis_limits(config.pitch.minimum, config.pitch.maximum, pitch_target, pitch_actual)
        )

        yaw_target_line.set_data(xs, yaw_target)
        yaw_actual_line.set_data(xs, yaw_actual)
        pitch_target_line.set_data(xs, pitch_target)
        pitch_actual_line.set_data(xs, pitch_actual)
        return (
            yaw_target_line,
            yaw_actual_line,
            pitch_target_line,
            pitch_actual_line,
        )

    interval_ms = max(20, int(1000.0 / config.rate))
    animation = FuncAnimation(fig, update, init_func=init, interval=interval_ms, blit=False)
    fig._vision_sim_animation = animation
    plt.tight_layout()
    plt.show()
