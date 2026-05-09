"""
PID 调参 Agent 模块

提供 DeepSeek API 驱动的 PID 参数智能调节功能。
预留神经网络调参接口（TuningStrategy 抽象层）。

关键优化：
- target 切换检测：从 CSV 数据中自动识别阶跃响应段
- 有效响应提取：只分析包含 target 变化的数据段

类层次：
    TuningStrategy (ABC)
    ├── DeepSeekAPIStrategy   — 当前使用
    └── NeuralNetworkStrategy — 后期预留

    PIDAgent
    ├── strategy: TuningStrategy
    ├── safe_limits: 安全限幅
    └── tuning_loop(): 调参主循环
"""

from __future__ import annotations

import csv
import json
import os
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from pid_agent.runtime import PIDTuningRuntime

try:
    import requests
except ImportError:
    requests = None


# ── 数据类 ──────────────────────────────────────────────────

@dataclass
class PIDParams:
    """PID 参数"""
    kp: float
    ki: float
    kd: float
    max_output: float = 0.0
    max_integral: float = 0.0


@dataclass
class ResponseMetrics:
    """响应特征"""
    overshoot: float          # 超调量 (%)
    rise_time: float          # 上升时间 (s)
    settling_time: float      # 稳定时间 (s)
    steady_error: float       # 稳态误差
    oscillation_count: int    # 震荡次数
    decay_ratio: float        # 衰减比


# ── 调参策略抽象层 ──────────────────────────────────────────

class TuningStrategy(ABC):
    """调参策略抽象基类（预留神经网络接口）"""

    @abstractmethod
    def analyze_and_recommend(
        self,
        history: dict[str, list[float]],
        current_params: dict[str, PIDParams],
        metrics: ResponseMetrics | None = None,
    ) -> dict[str, PIDParams]:
        """
        分析响应特征，推荐新参数

        Args:
            history: 时间序列数据
            current_params: 当前 PID 参数
            metrics: 计算好的响应特征（可选）

        Returns:
            推荐的新 PID 参数
        """
        pass

    @staticmethod
    def compute_metrics(
        time_data: list[float],
        target: list[float],
        actual: list[float],
    ) -> ResponseMetrics:
        """计算响应特征（公共方法，各策略共用）"""
        if len(time_data) < 10 or len(target) != len(actual):
            return ResponseMetrics(0, 0, 0, 0, 0, 0)

        target_final = target[-1]
        target_initial = target[0]

        if abs(target_final - target_initial) < 0.001:
            return ResponseMetrics(0, 0, 0, 0, 0, 0)

        # 上升时间
        threshold_10 = target_initial + 0.1 * (target_final - target_initial)
        threshold_90 = target_initial + 0.9 * (target_final - target_initial)

        rise_start = None
        rise_end = None
        for i, val in enumerate(actual):
            if rise_start is None and val >= threshold_10:
                rise_start = time_data[i]
            if rise_start is not None and val >= threshold_90:
                rise_end = time_data[i]
                break

        rise_time = (rise_end - rise_start) if rise_start and rise_end else 0.0

        # 超调量
        max_val = max(actual)
        overshoot = 0.0
        if target_final > target_initial:
            overshoot = max(0, (max_val - target_final) / (target_final - target_initial) * 100)
        else:
            overshoot = max(0, (target_final - min(actual)) / (target_initial - target_final) * 100)

        # 稳态误差
        last_n = max(1, len(actual) // 10)
        steady_error = sum(abs(target_final - a) for a in actual[-last_n:]) / last_n

        # 震荡次数
        oscillation_count = 0
        for i in range(1, len(actual)):
            if (actual[i-1] < target_final and actual[i] > target_final) or \
               (actual[i-1] > target_final and actual[i] < target_final):
                oscillation_count += 1

        # 衰减比
        decay_ratio = 0.0
        if oscillation_count >= 2:
            peaks = []
            for i in range(1, len(actual) - 1):
                if actual[i] > actual[i-1] and actual[i] > actual[i+1]:
                    peaks.append(actual[i] - target_final)
            if len(peaks) >= 2:
                decay_ratio = peaks[-1] / peaks[0] if peaks[0] != 0 else 0

        return ResponseMetrics(
            overshoot=overshoot,
            rise_time=rise_time,
            settling_time=time_data[-1] - time_data[0],
            steady_error=steady_error,
            oscillation_count=oscillation_count,
            decay_ratio=decay_ratio,
        )


# ── DeepSeek API 策略 ──────────────────────────────────────

class DeepSeekAPIStrategy(TuningStrategy):
    """DeepSeek API 调参策略"""

    def __init__(self, api_key: str, model: str = "deepseek-chat"):
        self.api_key = api_key
        self.model = model
        self.api_url = "https://api.deepseek.com/v1/chat/completions"

    def _build_analysis_prompt(
        self,
        metrics: dict[str, ResponseMetrics],
        current_params: dict[str, PIDParams],
    ) -> str:
        prompt = """你是一个PID控制器调参专家。请分析以下云台控制系统的响应特征，并推荐改进的PID参数。

━━━━━ 系统信息 ━━━━━
系统类型：RoboMaster云台控制系统
控制对象：双轴云台（Yaw + Pitch）
控制结构：双环PID（角度环 + 速度环）
执行器：电机（响应频率100Hz）
传感器：IMU（陀螺仪 + 加速度计）

━━━━━ 初始参数 ━━━━━
默认参数（已同步到STM32）：
- yaw_angle: Kp=2.415, Ki=0.1, Kd=0.000001
- yaw_speed: Kp=120.0, Ki=0.01, Kd=0.0
- pitch_angle: Kp=0.68, Ki=5.0, Kd=0.0
- pitch_speed: Kp=40.0, Ki=5.0, Kd=0.0

━━━━━ 当前PID参数 ━━━━━
"""
        for name, params in current_params.items():
            prompt += f"- {name}: Kp={params.kp:.2f}, Ki={params.ki:.3f}, Kd={params.kd:.4f}, MaxOut={params.max_output:.0f}, MaxInt={params.max_integral:.0f}\n"

        prompt += "\n━━━━━ 响应特征分析 ━━━━━\n"
        for axis, m in metrics.items():
            prompt += f"- {axis}: 超调={m.overshoot:.1f}%, 上升时间={m.rise_time:.2f}s, 稳态误差={m.steady_error:.3f}, 震荡次数={m.oscillation_count}, 衰减比={m.decay_ratio:.2f}\n"

        prompt += """
━━━━━ 调参原则 ━━━━━
1. 超调过大（>5%）→ 减小Kp或增加Kd
2. 上升时间太长（>0.5s）→ 增加Kp
3. 稳态误差大（>0.01）→ 增加Ki
4. 震荡过多（>3次）→ 减小Kp，增加Kd
5. 响应迟缓 → 增加Kp
6. 积分饱和 → 减小Ki或增加MaxInt

━━━━━ 安全限幅 ━━━━━
- yaw_angle: Kp∈[0.1,10.0], Ki≤1.0, Kd≤0.1
- yaw_speed: Kp∈[10.0,200.0], Ki≤10.0, Kd≤10.0
- pitch_angle: Kp∈[0.1,5.0], Ki≤10.0, Kd≤1.0
- pitch_speed: Kp∈[10.0,100.0], Ki≤10.0, Kd≤5.0
- MaxOut≤50000, MaxInt≤500000

请以JSON格式返回推荐的参数（包含所有核心参数），格式如下：
{
  "yaw_angle": {"kp": 值, "ki": 值, "kd": 值, "max_output": 值, "max_integral": 值},
  "yaw_speed": {"kp": 值, "ki": 值, "kd": 值, "max_output": 值, "max_integral": 值},
  "pitch_angle": {"kp": 值, "ki": 值, "kd": 值, "max_output": 值, "max_integral": 值},
  "pitch_speed": {"kp": 值, "ki": 值, "kd": 值, "max_output": 值, "max_integral": 值}
}

只返回JSON，不要其他解释。
"""
        return prompt

    def _call_api(self, prompt: str) -> dict:
        if requests is None:
            raise RuntimeError("requests library is required for DeepSeek API")

        headers = {
            "Authorization": f"Bearer {self.api_key}",
            "Content-Type": "application/json",
        }

        payload = {
            "model": self.model,
            "messages": [
                {"role": "user", "content": prompt}
            ],
            "temperature": 0.1,
        }

        response = requests.post(self.api_url, headers=headers, json=payload, timeout=30)
        response.raise_for_status()

        result = response.json()
        content = result["choices"][0]["message"]["content"]

        content = content.strip()
        if content.startswith("```json"):
            content = content[7:]
        if content.startswith("```"):
            content = content[3:]
        if content.endswith("```"):
            content = content[:-3]

        return json.loads(content.strip())

    def analyze_and_recommend(
        self,
        history: dict[str, list[float]],
        current_params: dict[str, PIDParams],
        metrics: ResponseMetrics | None = None,
    ) -> dict[str, PIDParams]:
        computed_metrics: dict[str, ResponseMetrics] = {}

        if "time" in history and "yaw_target" in history and "yaw_actual" in history:
            computed_metrics["yaw"] = self.compute_metrics(
                history["time"],
                history["yaw_target"],
                history["yaw_actual"],
            )

        if "time" in history and "pitch_target" in history and "pitch_actual" in history:
            computed_metrics["pitch"] = self.compute_metrics(
                history["time"],
                history["pitch_target"],
                history["pitch_actual"],
            )

        prompt = self._build_analysis_prompt(computed_metrics, current_params)
        recommendations_raw = self._call_api(prompt)

        recommendations: dict[str, PIDParams] = {}
        for name, values in recommendations_raw.items():
            # ━━━━━━━━━━ 解析所有核心参数 ━━━━━━━━━━
            current = current_params.get(name, PIDParams(0, 0, 0))
            recommendations[name] = PIDParams(
                kp=float(values.get("kp", current.kp)),
                ki=float(values.get("ki", current.ki)),
                kd=float(values.get("kd", current.kd)),
                max_output=float(values.get("max_output", current.max_output)),
                max_integral=float(values.get("max_integral", current.max_integral)),
            )

        return recommendations


# ── 神经网络策略（预留） ────────────────────────────────────

class NeuralNetworkStrategy(TuningStrategy):
    """神经网络调参策略（后期预留）"""

    def __init__(self, model_path: str | None = None):
        self.model_path = model_path

    def analyze_and_recommend(
        self,
        history: dict[str, list[float]],
        current_params: dict[str, PIDParams],
        metrics: ResponseMetrics | None = None,
    ) -> dict[str, PIDParams]:
        raise NotImplementedError("Neural network tuning strategy not implemented yet")


# ── target 切换检测 ────────────────────────────────────────────

def detect_step_segments(
    history: dict[str, list[float]],
    threshold: float = 0.01,
    min_points: int = 20,
) -> list[dict[str, list[float]]]:
    """
    从历史数据中检测 target 切换点，提取有效的阶跃响应段

    Args:
        history: 时间序列数据（time, yaw_target, yaw_actual, pitch_target, pitch_actual）
        threshold: target 变化阈值（超过此值视为阶跃）
        min_points: 最小有效点数

    Returns:
        有效阶跃响应段列表（每个元素是完整的 history dict）
    """
    if not history.get("time") or len(history["time"]) < min_points:
        return []

    time_data = history["time"]
    yaw_target = history.get("yaw_target", [])
    pitch_target = history.get("pitch_target", [])

    # 检测 yaw_target 切换点
    yaw_steps = _find_step_indices(yaw_target, threshold)
    pitch_steps = _find_step_indices(pitch_target, threshold)

    segments = []

    # 提取 yaw 阶跃段
    for step_idx in yaw_steps:
        # 取阶跃点前后各 N 点（确保索引有效）
        start_idx = max(0, step_idx - 10)
        end_idx = min(len(time_data), step_idx + min_points)

        if end_idx - start_idx < min_points:
            continue

        segment = {
            "time": time_data[start_idx:end_idx],
            "yaw_target": yaw_target[start_idx:end_idx] if yaw_target else [],
            "yaw_actual": history.get("yaw_actual", [])[start_idx:end_idx] if history.get("yaw_actual") else [],
            "pitch_target": [],
            "pitch_actual": [],
        }
        segments.append(segment)

    # 提取 pitch 阶跃段
    for step_idx in pitch_steps:
        start_idx = max(0, step_idx - 10)
        end_idx = min(len(time_data), step_idx + min_points)

        if end_idx - start_idx < min_points:
            continue

        segment = {
            "time": time_data[start_idx:end_idx],
            "yaw_target": [],
            "yaw_actual": [],
            "pitch_target": pitch_target[start_idx:end_idx] if pitch_target else [],
            "pitch_actual": history.get("pitch_actual", [])[start_idx:end_idx] if history.get("pitch_actual") else [],
        }
        segments.append(segment)

    return segments


def _find_step_indices(target_data: list[float], threshold: float) -> list[int]:
    """找出 target 发生显著变化的索引位置"""
    if not target_data or len(target_data) < 2:
        return []

    steps = []
    prev_val = target_data[0]

    for i in range(1, len(target_data)):
        curr_val = target_data[i]
        if abs(curr_val - prev_val) > threshold:
            steps.append(i)
        prev_val = curr_val

    return steps


# ── PID Agent 主类 ──────────────────────────────────────────

class PIDAgent:
    """PID 调参 Agent 主类"""

    def __init__(
        self,
        strategy: TuningStrategy,
        config: dict,
    ):
        self.strategy = strategy
        self.config = config
        self.safe_limits = config.get("safe_limits", {})
        self.max_iterations = config.get("max_iterations", 10)
        self.satisfaction_threshold = config.get("satisfaction_threshold", {
            "overshoot": 5.0,
            "rise_time": 0.5,
            "steady_error": 0.01,
        })

    def _apply_safe_limits(
        self,
        recommendations: dict[str, PIDParams],
    ) -> dict[str, PIDParams]:
        safe_params: dict[str, PIDParams] = {}

        for name, params in recommendations.items():
            limits = self.safe_limits.get(name, {})

            kp = max(limits.get("kp_min", 0), min(params.kp, limits.get("kp_max", 1000)))
            ki = max(limits.get("ki_min", 0), min(params.ki, limits.get("ki_max", 100)))
            kd = max(limits.get("kd_min", 0), min(params.kd, limits.get("kd_max", 100)))

            safe_params[name] = PIDParams(kp, ki, kd, params.max_output, params.max_integral)

        return safe_params

    def _is_satisfactory(self, metrics: dict[str, ResponseMetrics]) -> bool:
        for axis, m in metrics.items():
            if m.overshoot > self.satisfaction_threshold.get("overshoot", 5.0):
                return False
            if m.rise_time > self.satisfaction_threshold.get("rise_time", 0.5):
                return False
            if m.steady_error > self.satisfaction_threshold.get("steady_error", 0.01):
                return False
        return True

    def tuning_loop(self, runtime: PIDTuningRuntime) -> dict[str, PIDParams]:
        """
        调参主循环（不依赖STM32遥测）

        策略：
        1. 从 realtime_data.csv 读取最近的实时响应数据（100Hz，约1000行）
        2. 检测 yaw/pitch target 切换点，提取有效阶跃响应段
        3. 计算响应特征（超调/上升时间/稳态误差）
        4. AI 分析并推荐新参数
        5. 写入 params.csv 并通过 send_pid_config 同步到 STM32
        """
        iteration = 0
        prev_params: dict[str, PIDParams] | None = None
        best_params: dict[str, PIDParams] = {}
        best_metrics: dict[str, ResponseMetrics] = {}

        # ━━━━━━━━━━ 初始化 CSV 文件 ━━━━━━━━━━
        os.makedirs("pid_tuning_data", exist_ok=True)
        params_csv = Path("pid_tuning_data/params.csv")
        realtime_csv = Path("pid_tuning_data/realtime_data.csv")

        # 初始化 params.csv（如果不存在）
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
            """从 CSV 文件加载当前 PID 参数"""
            params = {}
            try:
                with open(params_csv, 'r', encoding='utf-8') as f:
                    reader = csv.DictReader(f)
                    for row in reader:
                        name = row['pid_name']
                        params[name] = PIDParams(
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
            """保存 PID 参数到 CSV 文件"""
            with open(params_csv, 'w', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow(["pid_name", "kp", "ki", "kd", "max_output", "max_integral"])
                for name, p in params.items():
                    writer.writerow([name, p.kp, p.ki, p.kd, p.max_output, p.max_integral])
            print(f"[INFO] 参数已保存到CSV: {params_csv.absolute()}")

        def load_history_from_csv(duration: float = 10.0) -> dict[str, list[float]]:
            """从 realtime_data.csv 读取最近的实时数据（100Hz 采样）"""
            history = {
                "time": [], "yaw_target": [], "yaw_actual": [],
                "pitch_target": [], "pitch_actual": [],
            }
            if not realtime_csv.exists():
                print(f"[WARN] 实时数据CSV不存在: {realtime_csv}")
                return history

            try:
                with open(realtime_csv, 'r', encoding='utf-8') as f:
                    reader = csv.DictReader(f)
                    rows = list(reader)

                if not rows:
                    return history

                # 取最后 N 行（100Hz 采样，duration 秒）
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
        while iteration < self.max_iterations and not runtime.should_stop():
            print(f"\n=== 调参迭代 {iteration + 1}/{self.max_iterations} ===")

            # 1. 从 realtime_data.csv 读取实时数据（10秒，约1000行）
            print("读取实时响应数据...")
            history = load_history_from_csv(duration=10.0)

            if len(history["time"]) < 50:
                print(f"[WARN] 数据不足（{len(history['time'])}行），等待更多数据...")
                time.sleep(2)
                continue

            print(f"[INFO] 读取到 {len(history['time'])} 行实时数据")

            # 2. 检测 target 切换点，提取有效阶跃响应段
            segments = detect_step_segments(history, threshold=0.01, min_points=30)
            print(f"[INFO] 检测到 {len(segments)} 个有效阶跃响应段")

            # 3. 计算上一轮参数的响应特征（如果有）
            if prev_params is not None:
                metrics: dict[str, ResponseMetrics] = {}

                # 从有效段中计算响应特征
                for seg in segments:
                    if seg.get("yaw_target") and seg.get("yaw_actual"):
                        m = self.strategy.compute_metrics(
                            seg["time"],
                            seg["yaw_target"],
                            seg["yaw_actual"],
                        )
                        # 取最差的特征（保守策略）
                        if "yaw" not in metrics or m.overshoot > metrics["yaw"].overshoot:
                            metrics["yaw"] = m

                    if seg.get("pitch_target") and seg.get("pitch_actual"):
                        m = self.strategy.compute_metrics(
                            seg["time"],
                            seg["pitch_target"],
                            seg["pitch_actual"],
                        )
                        if "pitch" not in metrics or m.overshoot > metrics["pitch"].overshoot:
                            metrics["pitch"] = m

                # 如果没有检测到有效段，使用完整数据
                if not metrics:
                    if history.get("yaw_target") and history.get("yaw_actual"):
                        metrics["yaw"] = self.strategy.compute_metrics(
                            history["time"],
                            history["yaw_target"],
                            history["yaw_actual"],
                        )
                    if history.get("pitch_target") and history.get("pitch_actual"):
                        metrics["pitch"] = self.strategy.compute_metrics(
                            history["time"],
                            history["pitch_target"],
                            history["pitch_actual"],
                        )

                for axis, m in metrics.items():
                    print(f"  {axis}: 超调={m.overshoot:.1f}%, 上升时间={m.rise_time:.2f}s, 稳态误差={m.steady_error:.3f}")

                # 4. 判断上一轮参数是否满意
                if metrics and self._is_satisfactory(metrics):
                    print("✓ 响应满足要求，调参完成")
                    return prev_params

                # 5. 更新最佳参数
                if metrics and (not best_params or self._is_better(metrics, best_metrics)):
                    best_params = prev_params
                    best_metrics = metrics

            # 6. 从 CSV 加载当前参数
            current_params = load_params_from_csv()

            # 7. AI 分析并推荐
            print("AI分析响应特征...")
            recommendations = self.strategy.analyze_and_recommend(history, current_params)

            # 8. 安全校验
            safe_params = self._apply_safe_limits(recommendations)

            # 9. 保存到 CSV 并同步到 STM32
            save_params_to_csv(safe_params)
            print("同步参数到STM32...")
            runtime.send_pid_config(safe_params)
            prev_params = safe_params

            # 10. 等待响应稳定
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

    def _is_better(
        self,
        current: dict[str, ResponseMetrics],
        best: dict[str, ResponseMetrics],
    ) -> bool:
        current_overshoot = sum(m.overshoot for m in current.values())
        best_overshoot = sum(m.overshoot for m in best.values())
        return current_overshoot < best_overshoot


# ── 工厂函数 ────────────────────────────────────────────────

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