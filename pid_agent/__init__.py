"""
pid_agent - AI-PID 智能调参模块

提供 DeepSeek API 驱动的 PID 参数智能调节功能。
预留神经网络调参接口。

本模块依赖 sim_main 提供串口通信（包路由 + write），
无需自行打开串口，可独立启停。

入口脚本：
- agent_main.py  — AI 自动调参
- manual_main.py — 人工调参（默认 GUI，--cli 切换 CLI 模式）
"""

from pid_agent.protocol import (
    PID_CONFIG_LEN,
    PID_TELEMETRY_LEN,
    CMD_PID_CONFIG,
    CMD_PID_TELEMETRY,
    MOTOR_YAW,
    MOTOR_PITCH,
    LOOP_SPEED,
    LOOP_ANGLE,
    build_pid_config_packet,
    parse_pid_telemetry_packet,
    format_pid_config,
    format_pid_telemetry,
)
from pid_agent.agent import PIDParams, ResponseMetrics, TuningStrategy, DeepSeekAPIStrategy, NeuralNetworkStrategy, PIDAgent
from pid_agent.runtime import PIDTuningConfig, PIDTuningRuntime
