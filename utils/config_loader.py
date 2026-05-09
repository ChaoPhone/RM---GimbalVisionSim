"""
配置加载工具

提供 VisionSimConfig 的 JSON 配置加载和摘要打印。
"""

from __future__ import annotations

import json
from pathlib import Path

from sim_main.runtime import AxisSquareWaveConfig, VisionSimConfig


def load_sim_config(path: Path) -> VisionSimConfig:
    """从 JSON 文件加载 VisionSimConfig"""
    data = json.loads(path.read_text(encoding="utf-8"))
    return VisionSimConfig(
        baud=int(data["baud"]),
        mode=int(data["mode"]),
        rate=float(data["rate"]),
        print_every=int(data["print_every"]),
        history_seconds=float(data.get("history_seconds", 10.0)),
        read_timeout=float(data.get("read_timeout", 0.1)),
        yaw=_load_axis(data["yaw"]),
        pitch=_load_axis(data["pitch"]),
    )


def _load_axis(data: dict[str, object]) -> AxisSquareWaveConfig:
    return AxisSquareWaveConfig(
        minimum=float(data["minimum"]),
        maximum=float(data["maximum"]),
        period=float(data["period"]),
    )


def print_config_summary(path: Path, config: VisionSimConfig) -> None:
    """打印配置摘要"""
    print(f"[INFO] config={path}")
    print(
        "[INFO] "
        f"baud={config.baud} mode={config.mode} rate={config.rate:.1f}Hz "
        f"print_every={config.print_every}"
    )
    print(
        "[INFO] "
        f"yaw[min={config.yaw.minimum:.4f}, max={config.yaw.maximum:.4f}, period={config.yaw.period:.2f}s]"
    )
    print(
        "[INFO] "
        f"pitch[min={config.pitch.minimum:.4f}, max={config.pitch.maximum:.4f}, period={config.pitch.period:.2f}s]"
    )
