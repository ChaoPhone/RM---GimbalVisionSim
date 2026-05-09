"""
pid_agent/agent_main_ui.py — AI智能调参GUI界面

功能：
1. 实时大图显示状态（matplotlib曲线）
2. Agent决策展示面板（当前PID + 推荐参数对比）
3. 控制按钮（开启/停止AI调参）
4. 整体UI尺寸放大（2800x1800）

布局：
- 左侧：实时曲线大图（占据70%宽度）
- 右侧上：Agent决策面板（当前参数 vs 推荐参数）
- 右侧下：控制按钮区域

注意：遥测数据已移除，Agent 直接从 realtime_data.csv 读取响应数据。
"""

from __future__ import annotations

import csv
import os
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox
import math
from pathlib import Path

try:
    import matplotlib
    matplotlib.use("TkAgg")
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    import matplotlib.pyplot as plt
    _MATPLOTLIB_OK = True
except ImportError:
    _MATPLOTLIB_OK = False

try:
    import tkinter as tk
    from tkinter import ttk
    _TKINTER_OK = True
except ImportError:
    _TKINTER_OK = False

from sim_main.runtime import VisionSimRuntime
from pid_agent.runtime import PIDTuningRuntime
from pid_agent.agent import PIDAgent, PIDParams, detect_step_segments


# ══════════════════════════════════════════════════════════════════════════════
# Agent决策面板
# ══════════════════════════════════════════════════════════════════════════════

class AgentDecisionPanel(ttk.LabelFrame):
    """Agent决策展示面板（当前参数 vs 推荐参数）"""

    def __init__(self, parent: ttk.Widget):
        super().__init__(parent, text="Agent决策面板")
        self._current_labels: dict[str, dict[str, ttk.Label]] = {}
        self._recommend_labels: dict[str, dict[str, ttk.Label]] = {}
        self._build_ui()

    def _build_ui(self) -> None:
        # PID名称列表
        pid_names = ["yaw_angle", "yaw_speed", "pitch_angle", "pitch_speed"]
        # ━━━━━━━━━━ 核心参数：Kp/Ki/Kd/MaxOut/MaxInt（共5个）━━━━━━━━━━
        param_names = ["Kp", "Ki", "Kd", "MaxOut", "MaxInt"]

        # 表头（使用grid）
        ttk.Label(self, text="PID", font=("Arial", 20, "bold")).grid(row=0, column=0, padx=5, pady=3)
        ttk.Label(self, text="当前参数", font=("Arial", 20, "bold"), foreground="blue").grid(row=0, column=1, columnspan=5, padx=5, pady=3)
        ttk.Label(self, text="推荐参数", font=("Arial", 20, "bold"), foreground="green").grid(row=0, column=6, columnspan=5, padx=5, pady=3)

        # 参数行（使用grid）
        for row_idx, pid_name in enumerate(pid_names, start=1):
            # PID名称
            ttk.Label(self, text=pid_name.replace("_", " ").title(),
                      font=("Arial", 20)).grid(row=row_idx, column=0, sticky="w", padx=5, pady=2)

            # 当前参数列（5个参数）
            self._current_labels[pid_name] = {}
            for col_idx, param in enumerate(param_names):
                lbl = ttk.Label(self, text="--", font=("Arial", 20), foreground="blue")
                lbl.grid(row=row_idx, column=1 + col_idx, padx=3, pady=2)
                self._current_labels[pid_name][param] = lbl

            # 推荐参数列（5个参数）
            self._recommend_labels[pid_name] = {}
            for col_idx, param in enumerate(param_names):
                lbl = ttk.Label(self, text="--", font=("Arial", 20), foreground="green")
                lbl.grid(row=row_idx, column=6 + col_idx, padx=3, pady=2)
                self._recommend_labels[pid_name][param] = lbl

    def update_current_params(self, params: dict[str, PIDParams]) -> None:
        """更新当前参数显示（包含所有核心参数）"""
        for pid_name, p in params.items():
            if pid_name in self._current_labels:
                self._current_labels[pid_name]["Kp"].config(text=f"{p.kp:.2f}")
                self._current_labels[pid_name]["Ki"].config(text=f"{p.ki:.3f}")
                self._current_labels[pid_name]["Kd"].config(text=f"{p.kd:.4f}")
                self._current_labels[pid_name]["MaxOut"].config(text=f"{p.max_output:.0f}")
                self._current_labels[pid_name]["MaxInt"].config(text=f"{p.max_integral:.0f}")

    def update_recommend_params(self, params: dict[str, PIDParams]) -> None:
        """更新推荐参数显示（包含所有核心参数）"""
        for pid_name, p in params.items():
            if pid_name in self._recommend_labels:
                self._recommend_labels[pid_name]["Kp"].config(text=f"{p.kp:.2f}")
                self._recommend_labels[pid_name]["Ki"].config(text=f"{p.ki:.3f}")
                self._recommend_labels[pid_name]["Kd"].config(text=f"{p.kd:.4f}")
                self._recommend_labels[pid_name]["MaxOut"].config(text=f"{p.max_output:.0f}")
                self._recommend_labels[pid_name]["MaxInt"].config(text=f"{p.max_integral:.0f}")

    def clear_recommend_params(self) -> None:
        """清空推荐参数显示"""
        for pid_name in self._recommend_labels:
            for param in ["Kp", "Ki", "Kd", "MaxOut", "MaxInt"]:
                if param in self._recommend_labels[pid_name]:
                    self._recommend_labels[pid_name][param].config(text="--")


# ══════════════════════════════════════════════════════════════════════════════
# 实时曲线大图
# ══════════════════════════════════════════════════════════════════════════════

class RealtimeCurveCanvas:
    """matplotlib实时曲线大图"""

    def __init__(self, parent: ttk.Widget, history_seconds: float = 10.0):
        self._history_seconds = history_seconds
        self._lock = threading.Lock()

        # ━━━━━━━━━━ 配置matplotlib中文字体 ━━━━━━━━━━
        plt.rcParams['font.sans-serif'] = ['SimHei', 'Microsoft YaHei', 'Arial Unicode MS']
        plt.rcParams['axes.unicode_minus'] = False

        # matplotlib尺寸放大
        self._fig, (self._yaw_ax, self._pitch_ax) = plt.subplots(2, 1, sharex=True, figsize=(16, 12))
        self._fig.patch.set_facecolor("#f0f0f0")

        # Yaw曲线
        self._yaw_target_line, = self._yaw_ax.plot([], [], label="Target", color="#1f77b4", linewidth=3)
        self._yaw_actual_line, = self._yaw_ax.plot([], [], label="Actual", color="#ff7f0e", linewidth=3)
        self._yaw_ax.set_ylabel("Yaw (rad)", fontsize=24)
        self._yaw_ax.set_title("Yaw - 实时响应", fontsize=24)
        self._yaw_ax.legend(loc="upper right", fontsize=24)
        self._yaw_ax.grid(True, alpha=0.3)

        # Pitch曲线
        self._pitch_target_line, = self._pitch_ax.plot([], [], label="Target", color="#2ca02c", linewidth=3)
        self._pitch_actual_line, = self._pitch_ax.plot([], [], label="Actual", color="#d62728", linewidth=3)
        self._pitch_ax.set_ylabel("Pitch (rad)", fontsize=24)
        self._pitch_ax.set_xlabel("Time (s)", fontsize=24)
        self._pitch_ax.set_title("Pitch - 实时响应", fontsize=24)
        self._pitch_ax.legend(loc="upper right", fontsize=24)
        self._pitch_ax.grid(True, alpha=0.3)

        plt.tight_layout()

        self._canvas = FigureCanvasTkAgg(self._fig, master=parent)
        self._canvas.get_tk_widget().pack(fill="both", expand=True)

    def update_from_runtime(self, runtime: VisionSimRuntime) -> None:
        """从runtime更新曲线数据"""
        snapshot = runtime.snapshot_history()
        with self._lock:
            time_data = list(snapshot.get("time", []))
            yaw_target = list(snapshot.get("yaw_target", []))
            yaw_actual = list(snapshot.get("yaw_actual", []))
            pitch_target = list(snapshot.get("pitch_target", []))
            pitch_actual = list(snapshot.get("pitch_actual", []))

        if not time_data:
            return

        x_end = time_data[-1]
        x_start = max(0.0, x_end - self._history_seconds)

        for ax, t_line, a_line, t_data, a_data in [
            (self._yaw_ax, self._yaw_target_line, self._yaw_actual_line, yaw_target, yaw_actual),
            (self._pitch_ax, self._pitch_target_line, self._pitch_actual_line, pitch_target, pitch_actual),
        ]:
            ax.set_xlim(x_start, x_start + self._history_seconds)
            all_vals = [v for v in t_data + a_data if not math.isnan(v)]
            if all_vals:
                y_min, y_max = min(all_vals), max(all_vals)
                margin = (y_max - y_min) * 0.15 if y_max > y_min else 0.5
                ax.set_ylim(y_min - margin, y_max + margin)
            t_line.set_data(time_data, t_data)
            a_line.set_data(time_data, a_data)

        self._canvas.draw_idle()


# ══════════════════════════════════════════════════════════════════════════════
# AI调参GUI主窗口
# ══════════════════════════════════════════════════════════════════════════════

class AITuningGUI:
    """AI智能调参GUI主窗口"""

    def __init__(
        self,
        sim_runtime: VisionSimRuntime,
        pid_runtime: PIDTuningRuntime,
        agent: PIDAgent,
    ):
        self._sim_runtime = sim_runtime
        self._pid_runtime = pid_runtime
        self._agent = agent
        self._history_seconds = 10.0
        self._ai_tuning_active = False
        self._ai_thread: threading.Thread | None = None
        self._stop_event = threading.Event()

        # 窗口设置
        self._root = tk.Tk()
        self._root.title("RM 云台 AI智能调参系统")
        self._root.geometry("2800x1800")

        # 设置全局字体放大
        self._root.option_add("*Font", "Arial 32")
        self._root.protocol("WM_DELETE_WINDOW", self._on_close)

        self._build_ui()
        self._refresh_curves()
        self._refresh_status()

    def _build_ui(self) -> None:
        # ━━━━━━━━━━ 顶部工具栏 ━━━━━━━━━━
        toolbar = ttk.Frame(self._root)
        toolbar.pack(side="top", fill="x", padx=10, pady=5)

        ttk.Label(toolbar, text="串口:", font=("Arial", 24)).pack(side="left")
        ttk.Label(toolbar, text=f"{self._sim_runtime.port} @ {self._sim_runtime.config.baud}",
                  foreground="green", font=("Arial", 24)).pack(side="left", padx=(0, 30))

        ttk.Label(toolbar, text="TX:", font=("Arial", 24)).pack(side="left")
        self._tx_label = ttk.Label(toolbar, text="0", foreground="blue", font=("Arial", 24))
        self._tx_label.pack(side="left", padx=(0, 10))

        ttk.Label(toolbar, text="RX:", font=("Arial", 24)).pack(side="left")
        self._rx_label = ttk.Label(toolbar, text="0", foreground="blue", font=("Arial", 24))
        self._rx_label.pack(side="left", padx=(0, 30))

        ttk.Label(toolbar, text="迭代:", font=("Arial", 24)).pack(side="left")
        self._iteration_label = ttk.Label(toolbar, text="0/10", foreground="purple", font=("Arial", 24))
        self._iteration_label.pack(side="left", padx=(0, 30))

        self._status_label = ttk.Label(toolbar, text="就绪 - 点击按钮开启AI调参",
                                        foreground="gray", font=("Arial", 24))
        self._status_label.pack(side="right")

        # ━━━━━━━━━━ 主区域布局 ━━━━━━━━━━
        main = ttk.Frame(self._root)
        main.pack(side="top", fill="both", expand=True, padx=10, pady=5)

        # 左侧：实时曲线大图
        left_frame = ttk.Frame(main)
        left_frame.pack(side="left", fill="both", expand=True)

        self._curve_canvas = RealtimeCurveCanvas(left_frame, self._history_seconds)

        # 右侧：参数和日志面板
        right_frame = ttk.Frame(main, width=1400)
        right_frame.pack(side="right", fill="both", padx=(10, 0))
        right_frame.pack_propagate(False)

        # ━━━━━━━━━━ Agent决策面板 ━━━━━━━━━━
        decision_frame = ttk.LabelFrame(right_frame, text="PID参数对比")
        decision_frame.pack(side="top", fill="x", pady=5)

        self._decision_panel = AgentDecisionPanel(decision_frame)
        self._decision_panel.pack(side="top", fill="x", padx=5, pady=5)

        # ━━━━━━━━━━ 控制按钮区域 ━━━━━━━━━━
        control_frame = ttk.Frame(right_frame)
        control_frame.pack(side="top", fill="x", pady=5)

        self._start_btn = ttk.Button(
            control_frame,
            text="开启AI调参",
            command=self._start_ai_tuning,
            width=20,
        )
        self._start_btn.pack(side="left", padx=5, pady=5)

        self._stop_btn = ttk.Button(
            control_frame,
            text="停止AI调参",
            command=self._stop_ai_tuning,
            width=20,
            state="disabled",
        )
        self._stop_btn.pack(side="left", padx=5, pady=5)

        self._apply_btn = ttk.Button(
            control_frame,
            text="应用推荐参数",
            command=self._apply_recommend_params,
            width=20,
            state="disabled",
        )
        self._apply_btn.pack(side="left", padx=5, pady=5)

        # ━━━━━━━━━━ AI调参日志显示 ━━━━━━━━━━
        log_frame = ttk.LabelFrame(right_frame, text="AI调参日志")
        log_frame.pack(side="bottom", fill="both", expand=True, pady=5)

        self._log_text = tk.Text(log_frame, font=("Arial", 20), wrap="word")
        self._log_text.pack(side="left", fill="both", expand=True, padx=5, pady=5)

        scrollbar = ttk.Scrollbar(log_frame, orient="vertical", command=self._log_text.yview)
        scrollbar.pack(side="right", fill="y")
        self._log_text.config(yscrollcommand=scrollbar.set)

        # 设置日志颜色标签
        self._log_text.tag_config("info", foreground="blue")
        self._log_text.tag_config("success", foreground="green")
        self._log_text.tag_config("warning", foreground="orange")
        self._log_text.tag_config("error", foreground="red")
        self._log_text.tag_config("iteration", foreground="purple")

    def _start_ai_tuning(self) -> None:
        """开启AI调参"""
        if self._ai_tuning_active:
            return

        self._ai_tuning_active = True
        self._stop_event.clear()

        self._log_text.delete(1.0, tk.END)
        self._add_log("━━━━━ AI调参启动 ━━━━━━", "info")
        self._add_log("系统信息: STM32云台控制系统", "info")
        self._add_log("数据源: realtime_data.csv (100Hz)", "info")

        self._start_btn.config(state="disabled")
        self._stop_btn.config(state="normal")
        self._apply_btn.config(state="disabled")

        self._status_label.config(text="AI调参运行中...", foreground="green")

        self._ai_thread = threading.Thread(
            target=self._ai_tuning_loop,
            name="ai-tuning-thread",
            daemon=True,
        )
        self._ai_thread.start()

    def _add_log(self, message: str, tag: str = "info") -> None:
        """添加日志消息"""
        timestamp = time.strftime("%H:%M:%S")
        self._log_text.insert(tk.END, f"[{timestamp}] {message}\n", tag)
        self._log_text.see(tk.END)
        self._log_text.update_idletasks()

    def _stop_ai_tuning(self) -> None:
        """停止AI调参"""
        if not self._ai_tuning_active:
            return

        self._ai_tuning_active = False
        self._stop_event.set()

        self._start_btn.config(state="normal")
        self._stop_btn.config(state="disabled")

        self._status_label.config(text="AI调参已停止", foreground="gray")

        if self._ai_thread and self._ai_thread.is_alive():
            self._ai_thread.join(timeout=2.0)

    def _ai_tuning_loop(self) -> None:
        """AI调参主循环（在后台线程运行）"""
        try:
            # 同步初始参数到STM32
            self._root.after(0, lambda: self._status_label.config(
                text="同步初始参数...", foreground="blue"))
            self._add_log("开始同步初始参数到STM32...", "info")

            initial_params = self._pid_runtime.get_current_params()
            self._pid_runtime.send_pid_config(initial_params)

            self._root.after(0, lambda: self._decision_panel.update_current_params(initial_params))
            self._add_log("初始参数已下发:", "success")
            for name, p in initial_params.items():
                self._add_log(f"  {name}: Kp={p.kp:.2f} Ki={p.ki:.3f} Kd={p.kd:.4f}", "info")

            self._add_log("等待系统稳定（3秒）...", "info")
            time.sleep(3.0)
            self._add_log("系统已稳定，开始调参循环", "success")

            # 调参循环
            iteration = 0
            prev_params: dict[str, PIDParams] | None = None
            max_iterations = self._agent.max_iterations

            realtime_csv = Path("pid_tuning_data/realtime_data.csv")
            params_csv = Path("pid_tuning_data/params.csv")

            def load_history_from_csv(duration: float = 10.0) -> dict[str, list[float]]:
                """从 realtime_data.csv 读取数据"""
                history = {
                    "time": [], "yaw_target": [], "yaw_actual": [],
                    "pitch_target": [], "pitch_actual": [],
                }
                if not realtime_csv.exists():
                    return history

                try:
                    with open(realtime_csv, 'r', encoding='utf-8') as f:
                        reader = csv.DictReader(f)
                        rows = list(reader)

                    if not rows:
                        return history

                    num_rows = max(1, int(duration * 100))
                    rows = rows[-num_rows:]

                    for row in rows:
                        history["time"].append(float(row["timestamp_s"]))
                        history["yaw_target"].append(float(row["yaw_target"]))
                        history["yaw_actual"].append(float(row["yaw_actual"]))
                        history["pitch_target"].append(float(row["pitch_target"]))
                        history["pitch_actual"].append(float(row["pitch_actual"]))
                except Exception as e:
                    self._add_log(f"读取CSV失败: {e}", "error")

                return history

            while iteration < max_iterations and not self._stop_event.is_set():
                self._root.after(0, lambda it=iteration:
                    self._iteration_label.config(text=f"{it+1}/{max_iterations}"))
                self._root.after(0, lambda it=iteration:
                    self._status_label.config(text=f"调参迭代 {it+1}/{max_iterations}", foreground="blue"))

                self._add_log(f"\n━━━━━ 迭代 {iteration+1}/{max_iterations} ━━━━━━", "iteration")

                # 从 CSV 读取数据
                self._add_log("读取实时响应数据（10秒，约1000行）...", "info")
                history = load_history_from_csv(duration=10.0)

                if len(history["time"]) < 50:
                    self._add_log(f"警告：数据不足（{len(history['time'])}行），等待更多数据...", "warning")
                    time.sleep(2)
                    continue

                self._add_log(f"读取到 {len(history['time'])} 行数据", "success")

                # 检测 target 切换点
                segments = detect_step_segments(history, threshold=0.01, min_points=30)
                self._add_log(f"检测到 {len(segments)} 个有效阶跃响应段", "info")

                # 计算响应特征
                if prev_params is not None:
                    metrics = {}
                    for seg in segments:
                        if seg.get("yaw_target") and seg.get("yaw_actual"):
                            m = self._agent.strategy.compute_metrics(
                                seg["time"], seg["yaw_target"], seg["yaw_actual"])
                            if "yaw" not in metrics or m.overshoot > metrics["yaw"].overshoot:
                                metrics["yaw"] = m
                        if seg.get("pitch_target") and seg.get("pitch_actual"):
                            m = self._agent.strategy.compute_metrics(
                                seg["time"], seg["pitch_target"], seg["pitch_actual"])
                            if "pitch" not in metrics or m.overshoot > metrics["pitch"].overshoot:
                                metrics["pitch"] = m

                    if metrics:
                        for axis, m in metrics.items():
                            self._add_log(f"  {axis}: 超调={m.overshoot:.1f}% 上升时间={m.rise_time:.2f}s", "info")

                        if self._agent._is_satisfactory(metrics):
                            self._add_log("✓ 响应满足要求，调参完成！", "success")
                            self._root.after(0, lambda: self._status_label.config(
                                text="调参完成！响应满足要求", foreground="green"))
                            self._root.after(0, lambda: self._decision_panel.update_recommend_params(prev_params))
                            self._root.after(0, lambda: self._apply_btn.config(state="normal"))
                            break

                # AI分析并推荐
                self._add_log("AI分析响应特征...", "info")
                current_params = self._pid_runtime.get_current_params()
                recommendations = self._agent.strategy.analyze_and_recommend(history, current_params)
                safe_params = self._agent._apply_safe_limits(recommendations)

                self._add_log("AI推荐新参数:", "success")
                for name, p in safe_params.items():
                    self._add_log(f"  {name}: Kp={p.kp:.2f} Ki={p.ki:.3f} Kd={p.kd:.4f}", "info")

                self._root.after(0, lambda: self._decision_panel.update_recommend_params(safe_params))

                self._add_log("下发新参数到STM32...", "info")
                self._pid_runtime.send_pid_config(safe_params)
                self._add_log("参数已下发", "success")

                self._root.after(0, lambda: self._decision_panel.update_current_params(safe_params))

                prev_params = safe_params

                self._add_log("等待系统稳定（3秒）...", "info")
                time.sleep(3.0)

                iteration += 1

            self._add_log("\n━━━━━ 调参结束 ━━━━━━", "info")
            self._root.after(0, lambda: self._status_label.config(
                text="调参结束 - 可手动应用推荐参数", foreground="gray"))
            self._root.after(0, lambda: self._apply_btn.config(state="normal"))

        except Exception as exc:
            self._add_log(f"调参出错: {exc}", "error")
            self._root.after(0, lambda: self._status_label.config(
                text=f"调参出错: {exc}", foreground="red"))
        finally:
            self._ai_tuning_active = False
            self._root.after(0, lambda: self._start_btn.config(state="normal"))
            self._root.after(0, lambda: self._stop_btn.config(state="disabled"))

    def _apply_recommend_params(self) -> None:
        """手动应用推荐参数"""
        current_params = self._pid_runtime.get_current_params()
        self._pid_runtime.send_pid_config(current_params)
        self._status_label.config(text="已应用推荐参数", foreground="green")
        self._apply_btn.config(state="disabled")

    def _refresh_curves(self) -> None:
        """定时刷新曲线"""
        try:
            self._curve_canvas.update_from_runtime(self._sim_runtime)
        except Exception:
            pass
        self._root.after(50, self._refresh_curves)

    def _refresh_status(self) -> None:
        """定时刷新状态"""
        try:
            self._tx_label.config(text=str(self._sim_runtime.tx_count))
            self._rx_label.config(text=str(self._sim_runtime.rx_count))

            if not self._ai_tuning_active:
                current = self._pid_runtime.get_current_params()
                self._decision_panel.update_current_params(current)

        except Exception:
            pass

        self._root.after(200, self._refresh_status)

    def _on_close(self) -> None:
        """关闭窗口"""
        if self._ai_tuning_active:
            self._stop_ai_tuning()

        if messagebox.askyesno("退出", "确定退出AI调参系统？"):
            self._pid_runtime.stop()
            self._sim_runtime.stop()
            self._root.destroy()

    def run(self) -> None:
        """运行GUI"""
        self._root.mainloop()