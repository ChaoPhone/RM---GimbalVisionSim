"""
PID 参数下发运行时

挂载到 core.VisionSimRuntime 上，通过共享串口发送 PID 配置。
不持有串口，不管理遥测数据采集。
"""

from __future__ import annotations

import time
from typing import TYPE_CHECKING

from core.pid_protocol import (
    MOTOR_YAW,
    MOTOR_PITCH,
    LOOP_SPEED,
    LOOP_ANGLE,
    build_pid_config_packet,
)
from core.runtime import register_frame_length

if TYPE_CHECKING:
    from core.runtime import VisionSimRuntime
    from agent.safety import PIDParams


class PIDTuningRuntime:
    """PID 调参运行时 — 挂载到 VisionSimRuntime 上"""

    def __init__(self):
        self._sim_runtime: VisionSimRuntime | None = None
        self._attached = False
        self._current_params: dict[str, PIDParams] = {}
        self.pid_tx_count = 0

    def attach(self, sim_runtime: VisionSimRuntime) -> None:
        """附加到 VisionSimRuntime"""
        if self._attached:
            print("[PID Runtime] Already attached")
            return

        self._sim_runtime = sim_runtime
        self._attached = True
        print("[PID Runtime] Attached to VisionSimRuntime")

    def detach(self) -> None:
        """分离"""
        self._attached = False
        self._sim_runtime = None
        print("[PID Runtime] Detached from VisionSimRuntime")

    def get_current_params(self) -> dict[str, PIDParams]:
        """获取当前 PID 参数（如果不存在返回默认值）"""
        from agent.safety import PIDParams

        if not self._current_params:
            self._current_params = {
                "yaw_angle": PIDParams(kp=2.415, ki=0.1, kd=0.000001, max_output=16000, max_integral=1000),
                "yaw_speed": PIDParams(kp=120.0, ki=0.01, kd=0.0, max_output=16000, max_integral=200000),
                "pitch_angle": PIDParams(kp=0.68, ki=5.0, kd=0.0, max_output=10000, max_integral=50000),
                "pitch_speed": PIDParams(kp=40.0, ki=5.0, kd=0.0, max_output=16000, max_integral=50000),
            }
        return self._current_params

    def send_pid_config(self, params: dict[str, PIDParams]) -> None:
        """发送 PID 配置到 STM32"""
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
