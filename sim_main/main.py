"""
sim_main - 云台视觉模拟主程序

功能：方波目标值生成 + matplotlib 实时曲线 + 串口双向通信
这是整个系统的基础进程，必须优先启动。

启动方式：
    python -m sim_main
    或
    python sim_main/main.py
"""

from __future__ import annotations

import signal
from pathlib import Path

from sim_main.runtime import VisionSimConfig, VisionSimRuntime
from utils.config_loader import load_sim_config, print_config_summary
from utils.serial_helper import choose_port_from_cli
from utils.plot_helper import run_plot


CONFIG_PATH = Path(__file__).with_name("config.json")


# ── 主入口 ──────────────────────────────────────────────────

def main() -> int:
    config = load_sim_config(CONFIG_PATH)
    print_config_summary(CONFIG_PATH, config)
    port = choose_port_from_cli()

    runtime = VisionSimRuntime(config, port)

    def shutdown(*_args: object) -> None:
        print("[INFO] stopping vision simulator")
        runtime.stop()
        raise SystemExit(0)

    signal.signal(signal.SIGINT, shutdown)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, shutdown)

    print(f"[INFO] opening {port} @ {config.baud}")
    try:
        runtime.start()
    except Exception as exc:
        print(f"[ERROR] failed to open serial port {port}: {exc}")
        return 1

    try:
        run_plot(runtime, config)
    finally:
        runtime.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
