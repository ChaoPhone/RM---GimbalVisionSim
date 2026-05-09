"""PID Agent 主类 — 调参循环"""

from __future__ import annotations

import csv
import json
import os
import time
from pathlib import Path
from typing import TYPE_CHECKING

from agent.metrics import compute_metrics, detect_step_segments
from agent.safety import PIDParams, apply_safe_limits, is_satisfactory, is_better
from agent.strategy import DeepSeekAPIStrategy, NeuralNetworkStrategy

if TYPE_CHECKING:
    from agent.pid_runtime import PIDTuningRuntime
    from agent.metrics import ResponseMetrics


class PIDAgent:
    """PID 调参 Agent 主类"""

    def __init__(self, strategy, config: dict):
        self.strategy = strategy
        self.config = config
        self.safe_limits = config.get("safe_limits", {})
        self.max_iterations = config.get("max_iterations", 10)
        self.satisfaction_threshold = config.get("satisfaction_threshold", {
            "overshoot": 5.0,
            "rise_time": 0.5,
            "steady_error": 0.01,
        })

    def tuning_loop(self, runtime: PIDTuningRuntime) -> dict[str, PIDParams]:
        """
        调参主循环

        从 data/realtime_data.csv 读取实时数据，
        从 data/params.csv 读写 PID 参数，
        通过 runtime.send_pid_config() 同步到 STM32。
        """
        iteration = 0
        prev_params: dict[str, PIDParams] | None = None
        best_params: dict[str, PIDParams] = {}
        best_metrics: dict[str, ResponseMetrics] = {}

        # 初始化 CSV 文件
        os.makedirs("data", exist_ok=True)
        params_csv = Path("data/params.csv")
        realtime_csv = Path("data/realtime_data.csv")

        if not params_csv.exists():
            with open(params_csv, 'w', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow(["pid_name", "kp", "ki", "kd", "max_output", "max_integral"])
                writer.writerow(["yaw_angle", 2.415, 0.1, 0.000001, 16000, 1000])
                writer.writerow(["yaw_speed", 120.0, 0.01, 0.0, 16000, 200000])
                writer.writerow(["pitch_angle", 0.68, 5.0, 0.0, 10000, 50000])
                writer.writerow(["pitch_speed", 40.0, 5.0, 0.0, 16000, 50000])
            print(f"[INFO] 初始化参数CSV: {params_csv.absolute()}")

        def load_params_from_csv() -> dict[str, PIDParams]:
            params = {}
            try:
                with open(params_csv, 'r', encoding='utf-8') as f:
                    reader = csv.DictReader(f)
                    for row in reader:
                        params[row['pid_name']] = PIDParams(
                            kp=float(row['kp']),
                            ki=float(row['ki']),
                            kd=float(row['kd']),
                            max_output=float(row['max_output']),
                            max_integral=float(row['max_integral']),
                        )
            except Exception as e:
                print(f"[WARN] 读取参数CSV失败: {e}，使用默认值")
                params = runtime.get_current_params()
            return params

        def save_params_to_csv(params: dict[str, PIDParams]) -> None:
            with open(params_csv, 'w', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow(["pid_name", "kp", "ki", "kd", "max_output", "max_integral"])
                for name, p in params.items():
                    writer.writerow([name, p.kp, p.ki, p.kd, p.max_output, p.max_integral])
            print(f"[INFO] 参数已保存到CSV: {params_csv.absolute()}")

        def load_history_from_csv(duration: float = 5.0) -> dict[str, list[float]]:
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

                # 取最后 N 行（100Hz = 每0.01秒一行）
                num_rows = max(1, int(duration * 100))
                rows = rows[-num_rows:]

                for row in rows:
                    history["time"].append(float(row["timestamp_s"]))
                    history["yaw_target"].append(float(row["yaw_target"]))
                    history["yaw_actual"].append(float(row["yaw_actual"]))
                    history["pitch_target"].append(float(row["pitch_target"]))
                    history["pitch_actual"].append(float(row["pitch_actual"]))

            except Exception as e:
                print(f"[WARN] 读取实时数据CSV失败: {e}")

            return history

        # ━━━━━━━━━━ 主循环 ━━━━━━━━━━
        while iteration < self.max_iterations:
            print(f"\n=== 调参迭代 {iteration + 1}/{self.max_iterations} ===")

            # 1. 读取实时数据
            print("读取实时响应数据...")
            history = load_history_from_csv(duration=5.0)

            if len(history["time"]) < 50:
                print(f"[WARN] 数据不足（{len(history['time'])}行），等待更多数据...")
                time.sleep(2)
                continue

            print(f"[INFO] 读取到 {len(history['time'])} 行实时数据")

            # 2. 检测阶跃响应段并计算特征
            if prev_params is not None:
                metrics: dict[str, ResponseMetrics] = {}

                # Yaw 阶跃检测
                yaw_segments = detect_step_segments(
                    history["time"], history["yaw_target"], history["yaw_actual"]
                )
                if yaw_segments:
                    seg = yaw_segments[-1]  # 取最近的一个阶跃
                    metrics["yaw"] = compute_metrics(seg["time"], seg["target"], seg["actual"])

                # Pitch 阶跃检测
                pitch_segments = detect_step_segments(
                    history["time"], history["pitch_target"], history["pitch_actual"]
                )
                if pitch_segments:
                    seg = pitch_segments[-1]
                    metrics["pitch"] = compute_metrics(seg["time"], seg["target"], seg["actual"])

                for axis, m in metrics.items():
                    print(f"  {axis}: 超调={m.overshoot:.1f}%, 上升时间={m.rise_time:.2f}s, 稳态误差={m.steady_error:.3f}")

                # 3. 判断满意度
                if is_satisfactory(metrics, self.satisfaction_threshold):
                    print("✓ 响应满足要求，调参完成")
                    return prev_params

                # 4. 更新最佳参数
                if not best_params or is_better(metrics, best_metrics):
                    best_params = prev_params
                    best_metrics = metrics

            # 5. 加载当前参数
            current_params = load_params_from_csv()

            # 6. AI 分析
            print("AI分析响应特征...")
            recommendations = self.strategy.analyze_and_recommend(history, current_params)

            # 7. 安全校验
            safe_params = apply_safe_limits(recommendations, self.safe_limits)

            # 8. 保存并同步
            save_params_to_csv(safe_params)
            print("同步参数到STM32...")
            runtime.send_pid_config(safe_params)
            prev_params = safe_params

            # 9. 等待响应
            print("等待系统响应（3秒）...")
            time.sleep(3.0)

            iteration += 1

        print("\n=== 调参结束 ===")
        if best_params:
            print("最佳参数：")
            for name, params in best_params.items():
                print(f"  {name}: Kp={params.kp:.2f}, Ki={params.ki:.3f}, Kd={params.kd:.4f}")
            save_params_to_csv(best_params)

        return best_params


def create_agent_from_config(config_path: str) -> PIDAgent:
    """从配置文件创建 Agent"""
    with open(config_path, "r", encoding="utf-8") as f:
        config = json.load(f)

    strategy_type = config.get("tuning_strategy", "deepseek")

    if strategy_type == "deepseek":
        api_key = config.get("deepseek_api_key", "")
        if not api_key:
            raise ValueError("DeepSeek API key not configured")
        strategy = DeepSeekAPIStrategy(api_key)
    elif strategy_type == "neural_network":
        model_path = config.get("neural_network_model_path")
        strategy = NeuralNetworkStrategy(model_path)
    else:
        raise ValueError(f"Unknown strategy type: {strategy_type}")

    return PIDAgent(strategy, config)
