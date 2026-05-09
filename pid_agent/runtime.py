"""
PID 调参运行时模块

管理 PID 参数下发。依赖 sim_main.VisionSimRuntime 提供串口通信（包路由 + write），
无需自行打开串口。

注意：遥测数据采集已移除，Agent 直接从 realtime_data.csv 读取响应数据。

使用方式：
    # sim_main 已启动，持有串口
    sim_runtime = VisionSimRuntime(config, port)
    sim_runtime.start()

    # PID 调参运行时挂载到 sim_runtime
    pid_runtime = PIDTuningRuntime(PIDTuningConfig(...))
    pid_runtime.attach(sim_runtime)   # 注册 PID 遥测包处理器（可选）
    ...
    pid_runtime.detach()              # 取消注册
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from pid_agent.agent import PIDParams
    from sim_main.runtime import VisionSimRuntime

from pid_agent.protocol import (
    CMD_PID_CONFIG,
    MOTOR_YAW,
    MOTOR_PITCH,
    LOOP_SPEED,
    LOOP_ANGLE,
    build_pid_config_packet,
)


# ── 配置 ────────────────────────────────────────────────────

@dataclass
class PIDTuningConfig:
    """调参运行时配置"""
    # 默认 PID 参数（用于初始化）
    default_params: dict = field(default_factory=lambda: {
        "yaw_angle": {"kp": 2.415, "ki": 0.1, "kd": 0.000001},
        "yaw_speed": {"kp": 120.0, "ki": 0.01, "kd": 0.0},
        "pitch_angle": {"kp": 0.68, "ki": 5.0, "kd": 0.0},
        "pitch_speed": {"kp": 40.0, "ki": 5.0, "kd": 0.0},
    })


# ── PIDTuningRuntime ────────────────────────────────────────

class PIDTuningRuntime:
    """
    PID 调参运行时 — 挂载到 VisionSimRuntime 上

    不直接持有串口，通过 attach/detach 机制共享串口。
    """

    def __init__(self, config: PIDTuningConfig | None = None):
        self.config = config or PIDTuningConfig()
        self._stop_event = threading.Event()
        self._sim_runtime: VisionSimRuntime | None = None
        self._attached = False

        # 当前 PID 参数缓存
        self._current_params: dict[str, PIDParams] = {}

        # 统计
        self.pid_tx_count = 0

    # ── 附加 / 分离 ──────────────────────────────────────

    def attach(self, sim_runtime: VisionSimRuntime) -> None:
        """
        附加到 VisionSimRuntime（目前仅用于共享串口）

        注意：PID 遥测包处理器已移除，Agent 直接从 realtime_data.csv 读取数据。
        """
        if self._attached:
            print("[PID Runtime] Already attached")
            return

        self._sim_runtime = sim_runtime
        self._attached = True
        print("[PID Runtime] Attached to VisionSimRuntime (串口共享已启用)")

    def detach(self) -> None:
        """分离"""
        self._attached = False
        self._sim_runtime = None
        print("[PID Runtime] Detached from VisionSimRuntime")

    # ── 参数下发 ──────────────────────────────────────────

    def get_current_params(self) -> dict[str, PIDParams]:
        """获取当前 PID 参数"""
        from pid_agent.agent import PIDParams

        if not self._current_params:
            defaults = self.config.default_params or {}
            self._current_params = {
                name: PIDParams(**values)
                for name, values in defaults.items()
            }

        return self._current_params

    def send_pid_config(self, params: dict[str, PIDParams]) -> None:
        """
        发送 PID 配置到 STM32

        通过 VisionSimRuntime.write() 发送，共享串口。
        """
        if self._sim_runtime is None:
            raise RuntimeError("Not attached to VisionSimRuntime")

        name_to_ids = {
            "yaw_angle": (MOTOR_YAW, LOOP_ANGLE),
            "yaw_speed": (MOTOR_YAW, LOOP_SPEED),
            "pitch_angle": (MOTOR_PITCH, LOOP_ANGLE),
            "pitch_speed": (MOTOR_PITCH, LOOP_SPEED),
        }

        for name, p in params.items():
            if name not in name_to_ids:
                print(f"[WARN] Unknown PID name: {name}")
                continue

            motor_id, loop_type = name_to_ids[name]
            packet = build_pid_config_packet(
                motor_id=motor_id,
                loop_type=loop_type,
                kp=p.kp,
                ki=p.ki,
                kd=p.kd,
                max_output=p.max_output,
                max_integral=p.max_integral,
            )

            self._sim_runtime.write(packet)
            self.pid_tx_count += 1

            print(f"[TX] {name}: Kp={p.kp:.2f} Ki={p.ki:.3f} Kd={p.kd:.4f}")

            self._current_params[name] = p
            time.sleep(0.1)

    # ── 控制 ──────────────────────────────────────────────

    def should_stop(self) -> bool:
        return self._stop_event.is_set()

    def stop(self) -> None:
        """停止调参运行时"""
        self._stop_event.set()
        self.detach()
        print("[PID Runtime] Stopped")


# ── 工厂函数 ────────────────────────────────────────────────

def create_runtime_from_config(config_path: str) -> PIDTuningRuntime:
    """从配置文件创建运行时（不包含串口配置，串口由 VisionSimRuntime 管理）"""
    import json

    with open(config_path, "r", encoding="utf-8") as f:
        config_raw = json.load(f)

    tuning_config = PIDTuningConfig(
        default_params=config_raw.get("default_params", None),
    )
    return PIDTuningRuntime(tuning_config)