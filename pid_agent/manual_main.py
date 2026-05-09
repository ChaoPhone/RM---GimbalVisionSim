"""
pid_agent/manual_main.py — 人工交互式调参入口

功能：
1. 先启动 sim_main（视觉模拟 + 串口通信 + 实时曲线）
2. 挂载 PID 调参运行时（遥测接收 + 配置下发）
3. 提供两种交互界面：
   - GUI 模式（默认）：图形界面 + 实时曲线
   - CLI 模式：命令行交互

使用方式：
    python -m pid_agent.manual_main      # GUI 模式
    python -m pid_agent.manual_main --cli  # CLI 模式
"""

from __future__ import annotations

import json
import math
import signal
import sys
import threading
from pathlib import Path

# ── 项目根目录加入 sys.path ─────────────────────────────────
_PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(_PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(_PROJECT_ROOT))

from utils.config_loader import load_sim_config, print_config_summary
from utils.serial_helper import choose_port_from_cli
from utils.plot_helper import run_plot
from sim_main.runtime import VisionSimRuntime
from pid_agent.agent import PIDParams
from pid_agent.runtime import PIDTuningRuntime, create_runtime_from_config

# 配置文件路径
SIM_CONFIG_PATH = Path(__file__).resolve().parent.parent / "sim_main" / "config.json"
PID_CONFIG_PATH = Path(__file__).resolve().parent / "config.json"

# PID 名称
PID_NAMES = ["yaw_angle", "yaw_speed", "pitch_angle", "pitch_speed"]

# PID 参数默认值
DEFAULT_PARAMS: dict[str, dict] = {
    "yaw_angle":   {"kp": 2.415, "ki": 0.1,   "kd": 0.000001, "max_out": 16000,  "max_int": 1000},
    "yaw_speed":   {"kp": 120.0, "ki": 0.01,  "kd": 0.0,      "max_out": 16000,  "max_int": 200000},
    "pitch_angle": {"kp": 0.68,  "ki": 5.0,   "kd": 0.0,      "max_out": 10000,  "max_int": 50000},
    "pitch_speed": {"kp": 40.0,  "ki": 5.0,   "kd": 0.0,      "max_out": 16000,  "max_int": 50000},
}


# ══════════════════════════════════════════════════════════════════════════════
# CLI 模式命令
# ══════════════════════════════════════════════════════════════════════════════

def cmd_set(pid_runtime: PIDTuningRuntime, args: list[str]) -> None:
    """set <name> <kp> <ki> [kd] [max_out] [max_int]"""
    if len(args) < 3:
        print("  用法: set <name> <kp> <ki> [kd] [max_out] [max_int]")
        return

    name = args[0]
    if name not in PID_NAMES:
        print(f"  [ERROR] 未知参数名: {name}，可用: {', '.join(PID_NAMES)}")
        return

    try:
        kp = float(args[1])
        ki = float(args[2])
        kd = float(args[3]) if len(args) > 3 else 0.0
        max_out = float(args[4]) if len(args) > 4 else 0.0
        max_int = float(args[5]) if len(args) > 5 else 0.0
    except ValueError:
        print("  [ERROR] 参数格式错误，请输入数字")
        return

    params = PIDParams(kp=kp, ki=ki, kd=kd, max_output=max_out, max_integral=max_int)
    pid_runtime.send_pid_config({name: params})
    print(f"  [OK] 已下发 {name}: Kp={kp:.4f} Ki={ki:.4f} Kd={kd:.4f}")


def cmd_show(pid_runtime: PIDTuningRuntime) -> None:
    """显示当前 PID 参数"""
    current = pid_runtime.get_current_params()
    if not current:
        print("  [INFO] 暂无参数（使用默认值）")
        return

    for name, p in current.items():
        print(f"  {name}: Kp={p.kp:.4f} Ki={p.ki:.4f} Kd={p.kd:.6f} "
              f"maxOut={p.max_output:.0f} maxInt={p.max_integral:.0f}")


def cmd_names() -> None:
    """列出可用的 PID 参数名称"""
    print("  可用的 PID 参数名称：")
    for name in PID_NAMES:
        print(f"    - {name}")


def cmd_help() -> None:
    """显示帮助"""
    print("""
  命令列表：
    set <name> <kp> <ki> [kd] [max_out] [max_int]  — 设置 PID 参数
    show                                              — 显示当前参数
    names                                             — 列出可用的 PID 名称
    help                                              — 显示帮助
    quit                                              — 退出

  示例：
    set yaw_angle 2.5 0.1 0.0001
    set pitch_speed 40 5.0 0 16000 50000
""")


def interactive_loop(pid_runtime: PIDTuningRuntime) -> None:
    """CLI 命令行交互循环"""
    print("\n" + "=" * 60)
    print("  人工调参模式（CLI）— 输入命令调参，输入 help 查看帮助")
    print("=" * 60)

    while not pid_runtime.should_stop():
        try:
            line = input("pid> ").strip()
        except (EOFError, KeyboardInterrupt):
            break

        if not line:
            continue

        parts = line.split()
        cmd = parts[0].lower()
        args = parts[1:]

        if cmd in ("quit", "exit", "q"):
            break
        elif cmd == "set":
            cmd_set(pid_runtime, args)
        elif cmd == "show":
            cmd_show(pid_runtime)
        elif cmd == "names":
            cmd_names()
        elif cmd in ("help", "h", "?"):
            cmd_help()
        else:
            print(f"  [WARN] 未知命令: {cmd}，输入 help 查看帮助")

    pid_runtime.stop()


# ══════════════════════════════════════════════════════════════════════════════
# GUI 模式
# ══════════════════════════════════════════════════════════════════════════════

try:
    import tkinter as tk
    from tkinter import ttk, messagebox
    _TKINTER_OK = True
except ImportError:
    _TKINTER_OK = False


class PIDInputPanel(ttk.LabelFrame):
    """单个 PID 通道的输入面板"""

    def __init__(self, parent: ttk.Widget, name: str, defaults: dict):
        super().__init__(parent, text=name.replace("_", " ").title())
        self.name = name
        self._defaults = defaults
        self._entries: dict[str, ttk.Entry] = {}
        self._build_ui()

    def _build_ui(self) -> None:
        headers = ["Kp", "Ki", "Kd", "MaxOut", "MaxInt"]
        fields = ["kp", "ki", "kd", "max_out", "max_int"]

        # 表头（字体放大）
        for col, h in enumerate(headers):
            ttk.Label(self, text=h, font=("Arial", 16, "bold")).grid(row=0, column=col, padx=8, pady=6)

        # 输入框（宽度放大）
        for col, field in enumerate(fields):
            ent = ttk.Entry(self, width=20, font=("Arial", 16))
            ent.grid(row=1, column=col, padx=8, pady=8)
            # 直接 insert 设置初始值
            val = self._defaults.get(field, 0.0)
            ent.insert(0, str(val))
            self._entries[field] = ent

        # 预设按钮（宽度放大）
        preset_frame = ttk.Frame(self)
        preset_frame.grid(row=2, column=0, columnspan=5, pady=8)

        ttk.Button(preset_frame, text="默认", width=12,
                   command=lambda: self._apply_preset(self._defaults)).pack(side="left", padx=6)
        ttk.Button(preset_frame, text="保守", width=12,
                   command=lambda: self._apply_preset({
                       "kp": self._defaults["kp"] * 0.5,
                       "ki": self._defaults["ki"] * 0.5,
                       "kd": self._defaults["kd"] * 0.5,
                       "max_out": self._defaults["max_out"],
                       "max_int": self._defaults["max_int"],
                   })).pack(side="left", padx=6)
        ttk.Button(preset_frame, text="激进", width=12,
                   command=lambda: self._apply_preset({
                       "kp": self._defaults["kp"] * 1.5,
                       "ki": self._defaults["ki"] * 1.5,
                       "kd": self._defaults["kd"] * 1.5,
                       "max_out": self._defaults["max_out"],
                       "max_int": self._defaults["max_int"],
                   })).pack(side="left", padx=6)

    def _apply_preset(self, values: dict) -> None:
        fields = ["kp", "ki", "kd", "max_out", "max_int"]
        for field in fields:
            if field in values:
                self._entries[field].delete(0, tk.END)
                self._entries[field].insert(0, str(values[field]))

    def get_values(self) -> dict[str, float] | None:
        fields = ["kp", "ki", "kd", "max_out", "max_int"]
        result: dict[str, float] = {}
        try:
            for field in fields:
                val_str = self._entries[field].get()
                if not val_str:
                    return None
                result[field] = float(val_str)
            return result
        except ValueError:
            return None


class RealtimeCurveCanvas:
    """matplotlib 实时曲线"""

    def __init__(self, parent: ttk.Widget, history_seconds: float = 10.0):
        self._history_seconds = history_seconds
        self._lock = threading.Lock()

        import matplotlib
        matplotlib.use("TkAgg")
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        import matplotlib.pyplot as plt

        # matplotlib 曲线尺寸放大（原figsize=(8, 6) → figsize=(16, 12)，面积增大4倍）
        self._fig, (self._yaw_ax, self._pitch_ax) = plt.subplots(2, 1, sharex=True, figsize=(16, 12))
        self._fig.patch.set_facecolor("#f0f0f0")

        self._yaw_target_line, = self._yaw_ax.plot([], [], label="Target", color="#1f77b4", linewidth=3)
        self._yaw_actual_line, = self._yaw_ax.plot([], [], label="Actual", color="#ff7f0e", linewidth=3)
        self._yaw_ax.set_ylabel("Yaw (rad)", fontsize=18)
        self._yaw_ax.set_title("Yaw", fontsize=20)
        self._yaw_ax.legend(loc="upper right", fontsize=16)
        self._yaw_ax.grid(True, alpha=0.3)

        self._pitch_target_line, = self._pitch_ax.plot([], [], label="Target", color="#2ca02c", linewidth=3)
        self._pitch_actual_line, = self._pitch_ax.plot([], [], label="Actual", color="#d62728", linewidth=3)
        self._pitch_ax.set_ylabel("Pitch (rad)", fontsize=18)
        self._pitch_ax.set_xlabel("Time (s)", fontsize=18)
        self._pitch_ax.set_title("Pitch", fontsize=20)
        self._pitch_ax.legend(loc="upper right", fontsize=16)
        self._pitch_ax.grid(True, alpha=0.3)

        plt.tight_layout()

        self._canvas = FigureCanvasTkAgg(self._fig, master=parent)
        self._canvas.get_tk_widget().pack(fill="both", expand=True)

    def update_from_runtime(self, runtime: VisionSimRuntime) -> None:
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


class ManualTuningGUI:
    """人工调参 GUI 主窗口"""

    def __init__(self, sim_runtime: VisionSimRuntime, pid_runtime: PIDTuningRuntime):
        self._sim_runtime = sim_runtime
        self._pid_runtime = pid_runtime
        self._history_seconds = 10.0

        self._root = tk.Tk()
        self._root.title("RM 云台 PID 人工调参")
        # 增大窗口尺寸（原1400x900 → 2800x1800，面积增大4倍）
        self._root.geometry("2800x1800")
        
        # 设置全局字体放大（原Arial 12 → Arial 18）
        self._root.option_add("*Font", "Arial 18")
        self._root.protocol("WM_DELETE_WINDOW", self._on_close)

        self._build_ui()
        self._refresh_curves()
        self._refresh_telemetry()

    def _build_ui(self) -> None:
        # 顶部工具栏
        toolbar = ttk.Frame(self._root)
        toolbar.pack(side="top", fill="x", padx=10, pady=6)

        ttk.Label(toolbar, text="串口:", font=("Arial", 18)).pack(side="left")
        ttk.Label(toolbar, text=f"{self._sim_runtime.port} @ {self._sim_runtime.config.baud}",
                  foreground="green", font=("Arial", 18)).pack(side="left", padx=(0, 30))

        ttk.Label(toolbar, text="TX:", font=("Arial", 18)).pack(side="left")
        self._tx_label = ttk.Label(toolbar, text="0", foreground="blue", font=("Arial", 18))
        self._tx_label.pack(side="left", padx=(0, 15))

        ttk.Label(toolbar, text="RX:", font=("Arial", 18)).pack(side="left")
        self._rx_label = ttk.Label(toolbar, text="0", foreground="blue", font=("Arial", 18))
        self._rx_label.pack(side="left", padx=(0, 30))

        self._status_label = ttk.Label(toolbar, text="就绪", foreground="gray", font=("Arial", 18))
        self._status_label.pack(side="right")

        # 主区域
        main = ttk.Frame(self._root)
        main.pack(side="top", fill="both", expand=True, padx=8, pady=4)

        # 左侧参数面板
        left_frame = ttk.Frame(main)
        left_frame.pack(side="left", fill="both", padx=(0, 8))

        # PID 输入面板
        self._panels: dict[str, PIDInputPanel] = {}
        for name in PID_NAMES:
            defaults = DEFAULT_PARAMS.get(name, {})
            panel = PIDInputPanel(left_frame, name, defaults)
            panel.pack(side="top", fill="x", pady=4)
            self._panels[name] = panel

        # 下发按钮（宽度放大）
        btn_frame = ttk.Frame(left_frame)
        btn_frame.pack(side="top", fill="x", pady=15)

        ttk.Button(btn_frame, text="下发全部参数", command=self._send_all_params,
                   width=25).pack(side="left", padx=10)
        ttk.Button(btn_frame, text="刷新", command=self._refresh_params,
                   width=15).pack(side="left", padx=10)

        # 遥测显示（字体放大）
        telemetry_frame = ttk.LabelFrame(left_frame, text="实时遥测")
        telemetry_frame.pack(side="bottom", fill="x", pady=15)

        self._telemetry_labels: dict[str, ttk.Label] = {}
        for row, (key, label_text) in enumerate([
            ("yaw_angle_err", "Yaw角度误差:"),
            ("yaw_vel", "Yaw速度:"),
            ("pitch_angle_err", "Pitch角度误差:"),
            ("pitch_vel", "Pitch速度:"),
        ]):
            ttk.Label(telemetry_frame, text=label_text, font=("Arial", 16)).grid(row=row, column=0, sticky="w", padx=10, pady=6)
            lbl = ttk.Label(telemetry_frame, text="--", foreground="blue", font=("Arial", 16))
            lbl.grid(row=row, column=1, sticky="w", padx=10, pady=6)
            self._telemetry_labels[key] = lbl

        # 右侧曲线
        right_frame = ttk.Frame(main)
        right_frame.pack(side="right", fill="both", expand=True)

        self._curve_canvas = RealtimeCurveCanvas(right_frame, self._history_seconds)

    def _send_all_params(self) -> None:
        """下发所有 PID 参数"""
        params_to_send: dict[str, PIDParams] = {}
        errors: list[str] = []

        for name, panel in self._panels.items():
            values = panel.get_values()
            if values is None:
                errors.append(name)
                continue
            params_to_send[name] = PIDParams(
                kp=values["kp"],
                ki=values["ki"],
                kd=values["kd"],
                max_output=values["max_out"],
                max_integral=values["max_int"],
            )

        if errors:
            messagebox.showerror("参数错误", f"以下参数格式错误:\n{', '.join(errors)}")
            return

        try:
            self._pid_runtime.send_pid_config(params_to_send)
            self._status_label.config(text="已下发 ✓", foreground="green")
            self._root.after(3000, lambda: self._status_label.config(text="就绪", foreground="gray"))
        except Exception as exc:
            messagebox.showerror("下发失败", str(exc))
            self._status_label.config(text=f"失败: {exc}", foreground="red")

    def _refresh_params(self) -> None:
        """刷新参数显示"""
        current = self._pid_runtime.get_current_params()
        if not current:
            return

        for name, params in current.items():
            if name in self._panels:
                self._panels[name]._apply_preset({
                    "kp": params.kp,
                    "ki": params.ki,
                    "kd": params.kd,
                    "max_out": params.max_output,
                    "max_int": params.max_integral,
                })

    def _refresh_curves(self) -> None:
        """定时刷新曲线"""
        try:
            self._curve_canvas.update_from_runtime(self._sim_runtime)
        except Exception:
            pass
        self._root.after(50, self._refresh_curves)

    def _refresh_telemetry(self) -> None:
        """定时刷新遥测"""
        try:
            with self._pid_runtime._buffer_lock:
                if self._pid_runtime.telemetry_buffer:
                    latest = self._pid_runtime.telemetry_buffer[-1]
                    self._telemetry_labels["yaw_angle_err"].config(
                        text=f"{latest.get('yaw_angle_error', 0):.4f}")
                    self._telemetry_labels["yaw_vel"].config(
                        text=f"{latest.get('yaw_vel', 0):.2f}")
                    self._telemetry_labels["pitch_angle_err"].config(
                        text=f"{latest.get('pitch_angle_error', 0):.4f}")
                    self._telemetry_labels["pitch_vel"].config(
                        text=f"{latest.get('pitch_vel', 0):.2f}")
        except Exception:
            pass

        self._tx_label.config(text=str(self._pid_runtime.pid_tx_count))
        self._rx_label.config(text=str(self._pid_runtime.pid_rx_count))

        self._root.after(200, self._refresh_telemetry)

    def _on_close(self) -> None:
        """关闭窗口"""
        if messagebox.askyesno("退出", "确定退出人工调参？"):
            self._pid_runtime.stop()
            self._sim_runtime.stop()
            self._root.destroy()

    def run(self) -> None:
        """运行 GUI"""
        self._root.mainloop()


# ══════════════════════════════════════════════════════════════════════════════
# 主入口
# ══════════════════════════════════════════════════════════════════════════════

def main() -> int:
    # 检查 CLI 模式
    use_cli = "--cli" in sys.argv

    # 检查 tkinter
    if not _TKINTER_OK and not use_cli:
        print("[ERROR] tkinter not available. Use --cli for text interface.")
        return 1

    # 加载配置
    sim_config = load_sim_config(SIM_CONFIG_PATH)
    print_config_summary(SIM_CONFIG_PATH, sim_config)

    # 合并默认参数
    pid_config_raw = json.loads(PID_CONFIG_PATH.read_text(encoding="utf-8"))
    for name, vals in pid_config_raw.get("default_params", {}).items():
        if name in DEFAULT_PARAMS:
            DEFAULT_PARAMS[name].update(vals)

    # 串口选择
    port = choose_port_from_cli()

    # 启动视觉模拟
    sim_runtime = VisionSimRuntime(sim_config, port)
    print(f"[INFO] opening {port} @ {sim_config.baud}")
    try:
        sim_runtime.start()
    except Exception as exc:
        print(f"[ERROR] failed to open serial port {port}: {exc}")
        return 1

    # 挂载 PID 调参运行时
    pid_runtime = create_runtime_from_config(str(PID_CONFIG_PATH))
    pid_runtime.attach(sim_runtime)

    # 信号处理
    def shutdown(*_args: object) -> None:
        print("\n[INFO] shutting down...")
        pid_runtime.stop()
        sim_runtime.stop()
        raise SystemExit(0)

    signal.signal(signal.SIGINT, shutdown)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, shutdown)

    try:
        if use_cli:
            # CLI 模式
            plot_thread = threading.Thread(
                target=run_plot,
                args=(sim_runtime, sim_config),
                name="plot-thread",
                daemon=True,
            )
            plot_thread.start()
            interactive_loop(pid_runtime)
        else:
            # GUI 模式
            gui = ManualTuningGUI(sim_runtime, pid_runtime)
            gui.run()
    finally:
        sim_runtime.stop()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())