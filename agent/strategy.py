"""调参策略：DeepSeek API 与神经网络预留"""

from __future__ import annotations

import json
from abc import ABC, abstractmethod
from typing import TYPE_CHECKING

from agent.metrics import ResponseMetrics

if TYPE_CHECKING:
    from agent.safety import PIDParams

try:
    import requests
except ImportError:
    requests = None


class TuningStrategy(ABC):
    """调参策略抽象基类"""

    @abstractmethod
    def analyze_and_recommend(
        self,
        history: dict[str, list[float]],
        current_params: dict[str, PIDParams],
        metrics: ResponseMetrics | None = None,
    ) -> dict[str, PIDParams]:
        pass


class DeepSeekAPIStrategy(TuningStrategy):
    """DeepSeek API 调参策略"""

    def __init__(self, api_key: str, model: str = "deepseek-chat"):
        self.api_key = api_key
        self.model = model
        self.api_url = "https://api.deepseek.com/v1/chat/completions"

    def _build_prompt(
        self,
        metrics: dict[str, ResponseMetrics],
        current_params: dict[str, PIDParams],
    ) -> str:
        from agent.safety import PIDParams

        prompt = """你是一个PID控制器调参专家。请分析以下云台控制系统的响应特征，并推荐改进的PID参数。

━━━━━ 系统信息 ━━━━━
系统类型：RoboMaster云台控制系统
控制对象：双轴云台（Yaw + Pitch）
控制结构：双环PID（角度环 + 速度环）
执行器：电机（响应频率100Hz）
传感器：IMU（陀螺仪 + 加速度计）

━━━━━ 当前PID参数 ━━━━━
"""
        for name, params in current_params.items():
            prompt += f"- {name}: Kp={params.kp:.2f}, Ki={params.ki:.3f}, Kd={params.kd:.4f}\n"

        prompt += "\n━━━━━ 响应特征分析 ━━━━━\n"
        for axis, m in metrics.items():
            prompt += f"- {axis}: 超调={m.overshoot:.1f}%, 上升时间={m.rise_time:.2f}s, 稳态误差={m.steady_error:.3f}\n"

        prompt += """
━━━━━ 调参原则 ━━━━━
1. 超调过大（>5%）→ 减小Kp或增加Kd
2. 上升时间太长（>0.5s）→ 增加Kp
3. 稳态误差大（>0.01）→ 增加Ki
4. 震荡过多（>3次）→ 减小Kp，增加Kd
5. 响应迟缓 → 增加Kp

━━━━━ 安全限幅 ━━━━━
- yaw_angle: Kp∈[0.1,10.0], Ki≤1.0, Kd≤0.1
- yaw_speed: Kp∈[10.0,200.0], Ki≤10.0, Kd≤10.0
- pitch_angle: Kp∈[0.1,5.0], Ki≤10.0, Kd≤1.0
- pitch_speed: Kp∈[10.0,100.0], Ki≤10.0, Kd≤5.0

请以JSON格式返回推荐的参数，格式如下：
{"yaw_angle": {"kp": 值, "ki": 值, "kd": 值}, ...}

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
            "messages": [{"role": "user", "content": prompt}],
            "temperature": 0.1,
        }

        response = requests.post(self.api_url, headers=headers, json=payload, timeout=30)
        response.raise_for_status()

        result = response.json()
        content = result["choices"][0]["message"]["content"].strip()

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
        from agent.metrics import compute_metrics
        from agent.safety import PIDParams

        computed_metrics: dict[str, ResponseMetrics] = {}

        if "time" in history and "yaw_target" in history and "yaw_actual" in history:
            computed_metrics["yaw"] = compute_metrics(
                history["time"], history["yaw_target"], history["yaw_actual"],
            )

        if "time" in history and "pitch_target" in history and "pitch_actual" in history:
            computed_metrics["pitch"] = compute_metrics(
                history["time"], history["pitch_target"], history["pitch_actual"],
            )

        prompt = self._build_prompt(computed_metrics, current_params)
        recommendations_raw = self._call_api(prompt)

        recommendations: dict[str, PIDParams] = {}
        for name, values in recommendations_raw.items():
            current = current_params.get(name, PIDParams(0, 0, 0))
            recommendations[name] = PIDParams(
                kp=float(values.get("kp", current.kp)),
                ki=float(values.get("ki", current.ki)),
                kd=float(values.get("kd", current.kd)),
                max_output=float(values.get("max_output", current.max_output)),
                max_integral=float(values.get("max_integral", current.max_integral)),
            )

        return recommendations


class NeuralNetworkStrategy(TuningStrategy):
    """神经网络调参策略（预留）"""

    def __init__(self, model_path: str | None = None):
        self.model_path = model_path

    def analyze_and_recommend(
        self,
        history: dict[str, list[float]],
        current_params: dict[str, PIDParams],
        metrics: ResponseMetrics | None = None,
    ) -> dict[str, PIDParams]:
        raise NotImplementedError("Neural network tuning strategy not implemented yet")
