"""
pid_agent/agent_main.py — AI 自动调参入口

功能：
1. 先启动 sim_main（视觉模拟 + 串口通信）
2. 启用 CSV 同步写入（100Hz）
3. 再挂载 PID 调参运行时
4. 提供两种交互界面：
   - GUI 模式（默认）：图形界面 + 实时曲线 + Agent决策展示
   - CLI 模式：命令行交互 + matplotlib 主线程实时曲线

使用方式：
    python -m pid_agent.agent_main          # GUI 模式
    python -m pid_agent.agent_main --cli    # CLI 模式

前置条件：
    - STM32 开发板已连接 USB CDC
    - pid_agent/config.json 中已配置 DeepSeek API Key
"""

from __future__ import annotations

import os
import signal
import sys
import threading
import time
from pathlib import Path

# ── 项目根目录加入 sys.path ─────────────────────────────────
_PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(_PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(_PROJECT_ROOT))

import matplotlib.pyplot as plt

from utils.serial_helper import choose_port_from_cli
from utils.config_loader import load_sim_config, print_config_summary
from sim_main.runtime import VisionSimConfig, VisionSimRuntime
from pid_agent.agent import create_agent_from_config, PIDAgent
from pid_agent.runtime import PIDTuningRuntime, PIDTuningConfig, create_runtime_from_config

# 检查 tkinter 可用性
try:
    import tkinter as tk
    from tkinter import ttk, messagebox
    _TKINTER_OK = True
except ImportError:
    _TKINTER_OK = False

# GUI界面模块（如果tkinter可用）
if _TKINTER_OK:
    from pid_agent.agent_main_ui import AITuningGUI

# 配置文件路径
SIM_CONFIG_PATH = Path(__file__).resolve().parent.parent / "sim_main" / "config.json"
PID_CONFIG_PATH = Path(__file__).resolve().parent / "config.json"


def main() -> int:
    # 检查 CLI 模式
    use_cli = "--cli" in sys.argv

    # 检查 tkinter
    if not _TKINTER_OK and not use_cli:
        print("[ERROR] tkinter not available. Use --cli for text interface.")
        return 1

    # ── 1. 启动视觉模拟（持有串口） ─────────────────────────
    print("=" * 60)
    print("  AI-PID 智能调参系统")
    print("  步骤 1/3: 启动视觉模拟（串口通信基础）")
    print("=" * 60)

    sim_config = load_sim_config(SIM_CONFIG_PATH)
    print_config_summary(SIM_CONFIG_PATH, sim_config)
    port = choose_port_from_cli()

    sim_runtime = VisionSimRuntime(sim_config, port)

    print(f"[INFO] opening {port} @ {sim_config.baud}")
    try:
        sim_runtime.start()
    except Exception as exc:
        print(f"[ERROR] failed to open serial port {port}: {exc}")
        return 1

    # ── 2. 启用 CSV 同步写入（100Hz） ───────────────────────
    os.makedirs("pid_tuning_data", exist_ok=True)
    realtime_csv = "pid_tuning_data/realtime_data.csv"
    sim_runtime.start_csv(realtime_csv)
    print("[INFO] CSV 同步写入已启用，等待数据...")
    time.sleep(0.5)

    # ── 3. 挂载 PID 调参运行时 ──────────────────────────────
    print("\n" + "=" * 60)
    print("  步骤 2/3: 挂载 PID 调参运行时")
    print("=" * 60)

    pid_runtime = create_runtime_from_config(str(PID_CONFIG_PATH))
    pid_runtime.attach(sim_runtime)

    # ── 4. 创建 Agent ───────────────────────────────────────
    print("\n" + "=" * 60)
    print("  步骤 3/3: 创建 AI Agent")
    print("=" * 60)

    agent = create_agent_from_config(str(PID_CONFIG_PATH))

    # 信号处理
    def shutdown(*_args: object) -> None:
        print("\n[INFO] shutting down...")
        pid_runtime.stop()
        sim_runtime.stop()
        plt.close("all")
        raise SystemExit(0)

    signal.signal(signal.SIGINT, shutdown)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, shutdown)

    try:
        if use_cli:
            # ━━━━━━━━━━ CLI 模式 ━━━━━━━━━━
            # 同步初始参数到STM32
            print("\n[INFO] 同步初始参数到STM32...")
            initial_params = pid_runtime.get_current_params()
            pid_runtime.send_pid_config(initial_params)
            print("[INFO] 等待系统稳定（参数生效）...")
            time.sleep(3.0)

            # 启动 matplotlib（非阻塞）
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
            plt.tight_layout()
            plt.show(block=False)

            # 启动调参子线程
            tuning_done = threading.Event()
            tuning_thread = threading.Thread(
                target=_run_tuning_loop,
                args=(agent, pid_runtime, tuning_done),
                name="tuning-thread",
                daemon=True,
            )
            tuning_thread.start()

            # 主线程：matplotlib pause 循环
            while not tuning_done.is_set():
                # 更新曲线数据
                snapshot = sim_runtime.snapshot_history()
                xs = snapshot["time"]
                if xs:
                    x_end = xs[-1]
                    x_start = max(0.0, x_end - sim_config.history_seconds)
                    yaw_ax.set_xlim(x_start, x_start + sim_config.history_seconds)
                    pitch_ax.set_xlim(x_start, x_start + sim_config.history_seconds)

                    yaw_target_line.set_data(xs, snapshot["yaw_target"])
                    yaw_actual_line.set_data(xs, snapshot["yaw_actual"])
                    pitch_target_line.set_data(xs, snapshot["pitch_target"])
                    pitch_actual_line.set_data(xs, snapshot["pitch_actual"])

                plt.pause(0.05)

            # 调参完成，继续显示曲线
            print("\n[INFO] 调参完成，继续显示实时曲线（Ctrl+C 退出）")
            while True:
                snapshot = sim_runtime.snapshot_history()
                xs = snapshot["time"]
                if xs:
                    x_end = xs[-1]
                    x_start = max(0.0, x_end - sim_config.history_seconds)
                    yaw_ax.set_xlim(x_start, x_start + sim_config.history_seconds)
                    pitch_ax.set_xlim(x_start, x_start + sim_config.history_seconds)

                    yaw_target_line.set_data(xs, snapshot["yaw_target"])
                    yaw_actual_line.set_data(xs, snapshot["yaw_actual"])
                    pitch_target_line.set_data(xs, snapshot["pitch_target"])
                    pitch_actual_line.set_data(xs, snapshot["pitch_actual"])

                plt.pause(0.05)

        else:
            # ━━━━━━━━━━ GUI 模式 ━━━━━━━━━━
            print("\n[INFO] 启动GUI界面...")
            gui = AITuningGUI(sim_runtime, pid_runtime, agent)
            gui.run()
    finally:
        pid_runtime.detach()
        sim_runtime.stop()

    return 0


def _run_tuning_loop(
    agent: PIDAgent,
    pid_runtime: PIDTuningRuntime,
    done_event: threading.Event,
) -> None:
    """调参循环（在子线程运行）"""
    try:
        best_params = agent.tuning_loop(pid_runtime)
        if best_params:
            print("\n[RESULT] 调参完成，最佳参数已保存到 params.csv")
        else:
            print("\n[WARN] 未能找到满意的参数")
    except Exception as exc:
        print(f"\n[ERROR] 调参出错: {exc}")
    finally:
        done_event.set()


if __name__ == "__main__":
    raise SystemExit(main())