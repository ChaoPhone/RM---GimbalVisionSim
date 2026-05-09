"""
RM-GimbalVisionSim — 单一启动入口

启动方式：
    python main.py                  # 默认：AI 自动调参 + matplotlib 实时曲线
    python main.py --visualize      # 仅实时曲线（不调参）
    python main.py --manual         # 人工 CLI 调参
    python main.py --gui            # GUI 模式
"""

from __future__ import annotations

import argparse
import signal
import sys
import threading
import time
from pathlib import Path

import matplotlib.pyplot as plt

from core.config_loader import load_config, print_config_summary
from core.runtime import VisionSimConfig, VisionSimRuntime
from core.serial_helper import choose_port_from_cli
from ui.plot import run_plot

CONFIG_PATH = Path(__file__).with_name("config.json")
AGENT_CONFIG_PATH = Path(__file__).parent / "agent" / "config.json"


def _shutdown(runtime: VisionSimRuntime) -> None:
    """信号处理：优雅退出"""
    def handler(*_args: object) -> None:
        print("\n[INFO] shutting down...")
        runtime.stop()
        plt.close("all")
        raise SystemExit(0)
    return handler


def _start_runtime() -> VisionSimRuntime:
    """启动 VisionSimRuntime（公共步骤）"""
    config = load_config(CONFIG_PATH)
    print_config_summary(CONFIG_PATH, config)
    port = choose_port_from_cli()

    csv_path = "data/realtime_data.csv"
    runtime = VisionSimRuntime(config, port, csv_path=csv_path)

    print(f"[INFO] opening {port} @ {config.baud}")
    runtime.start()
    return runtime, config


def mode_visualize() -> int:
    """仅实时曲线模式"""
    runtime, config = _start_runtime()

    signal.signal(signal.SIGINT, _shutdown(runtime))
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _shutdown(runtime))

    try:
        run_plot(runtime, config)
    finally:
        runtime.stop()
    return 0


def mode_ai_tuning() -> int:
    """AI 自动调参模式（默认）"""
    from agent.core import create_agent_from_config
    from agent.pid_runtime import PIDTuningRuntime

    runtime, config = _start_runtime()

    # 挂载 PID 运行时
    pid_runtime = PIDTuningRuntime()
    pid_runtime.attach(runtime)

    # 同步初始参数
    print("\n[INFO] 同步初始参数到STM32...")
    initial_params = pid_runtime.get_current_params()
    pid_runtime.send_pid_config(initial_params)
    print("[INFO] 等待系统稳定（3秒）...")
    time.sleep(3.0)

    # 创建 Agent
    agent = create_agent_from_config(str(AGENT_CONFIG_PATH))

    # 信号处理
    signal.signal(signal.SIGINT, _shutdown(runtime))
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _shutdown(runtime))

    # ━━━━━━━━━━ 主线程：matplotlib（非阻塞） ━━━━━━━━━━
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

    plt.tight_layout()
    plt.show(block=False)
    print("[INFO] matplotlib 实时曲线已启动（主线程）")

    # ━━━━━━━━━━ 子线程：AI 调参循环 ━━━━━━━━━━
    tuning_result: dict | None = None
    tuning_done = threading.Event()

    def tuning_thread() -> None:
        nonlocal tuning_result
        try:
            tuning_result = agent.tuning_loop(pid_runtime)
        except Exception as e:
            print(f"[ERROR] 调参循环异常: {e}")
        finally:
            tuning_done.set()

    thread = threading.Thread(target=tuning_thread, name="ai-tuning", daemon=True)
    thread.start()
    print("[INFO] AI 调参子线程已启动")

    # ━━━━━━━━━━ 主线程：刷新曲线 + 等待调参完成 ━━━━━━━━━━
    try:
        while not tuning_done.is_set():
            snapshot = runtime.snapshot_history()
            xs = snapshot["time"]
            if xs:
                yaw_target_line.set_data(xs, snapshot["yaw_target"])
                yaw_actual_line.set_data(xs, snapshot["yaw_actual"])
                pitch_target_line.set_data(xs, snapshot["pitch_target"])
                pitch_actual_line.set_data(xs, snapshot["pitch_actual"])

                x_end = xs[-1]
                x_start = max(0.0, x_end - config.history_seconds)
                yaw_ax.set_xlim(x_start, x_start + config.history_seconds)
                pitch_ax.set_xlim(x_start, x_start + config.history_seconds)

                # 动态调整 Y 轴范围
                all_yaw = snapshot["yaw_target"] + snapshot["yaw_actual"]
                all_pitch = snapshot["pitch_target"] + snapshot["pitch_actual"]
                if all_yaw:
                    yaw_ax.set_ylim(min(all_yaw) - 0.05, max(all_yaw) + 0.05)
                if all_pitch:
                    pitch_ax.set_ylim(min(all_pitch) - 0.05, max(all_pitch) + 0.05)

                fig.canvas.draw_idle()

            plt.pause(0.05)

        thread.join(timeout=1.0)

        if tuning_result:
            print("\n[RESULT] 调参完成，最佳参数已保存到 data/params.csv")
        else:
            print("\n[WARN] 未能找到满意的参数")

        # 调参完成后继续显示曲线
        print("[INFO] 继续显示实时曲线（Ctrl+C 退出）")
        plt.show(block=True)

    except KeyboardInterrupt:
        print("\n[INFO] 用户中断")
    finally:
        pid_runtime.detach()
        runtime.stop()
        plt.close("all")

    return 0


def mode_manual() -> int:
    """人工 CLI 调参模式"""
    print("[INFO] 人工 CLI 调参模式（待实现）")
    return 0


def mode_gui() -> int:
    """GUI 模式"""
    print("[INFO] GUI 模式（待实现）")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="RM-GimbalVisionSim PID 调参系统")
    parser.add_argument(
        "--visualize", action="store_true",
        help="仅显示实时曲线（不调参）"
    )
    parser.add_argument(
        "--manual", action="store_true",
        help="人工 CLI 调参"
    )
    parser.add_argument(
        "--gui", action="store_true",
        help="GUI 模式"
    )
    args = parser.parse_args()

    if args.visualize:
        return mode_visualize()
    elif args.manual:
        return mode_manual()
    elif args.gui:
        return mode_gui()
    else:
        return mode_ai_tuning()


if __name__ == "__main__":
    raise SystemExit(main())
