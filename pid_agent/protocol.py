"""
PID 调参协议编解码模块

定义 PID 配置包 (27B) 和遥测包 (41B) 的编解码。
复用 sim_main.protocol 中的帧头和 CRC16。

帧头 0x53 0x50 + cmd_type 区分不同包类型：
- cmd_type=0x01 (MODE_AIM): 视觉模拟反馈帧 43B
- cmd_type=0x03 (PID_CONFIG): PID 配置帧 27B
- cmd_type=0x04 (PID_TELEMETRY): PID 遥测帧 41B
"""

from __future__ import annotations

import struct

# 复用全局帧头和 CRC16
from sim_main.protocol import FRAME_HEAD_0, FRAME_HEAD_1, crc16_calc

# ── PID 协议常量 ────────────────────────────────────────────

PID_CONFIG_LEN = 27
PID_TELEMETRY_LEN = 41  # 2+1+4+8*4+2 = 41

CMD_PID_CONFIG = 0x03
CMD_PID_TELEMETRY = 0x04

MOTOR_YAW = 0x01
MOTOR_PITCH = 0x02

LOOP_SPEED = 0x01
LOOP_ANGLE = 0x02


# ── 帧构建 / 解析 ───────────────────────────────────────────

def build_pid_config_packet(
    motor_id: int,
    loop_type: int,
    kp: float,
    ki: float,
    kd: float,
    max_output: float = 0.0,
    max_integral: float = 0.0,
) -> bytes:
    """
    构建 PID 配置数据包（27字节，上位机→云台）

    Args:
        motor_id: 电机ID (MOTOR_YAW=0x01, MOTOR_PITCH=0x02)
        loop_type: 环路类型 (LOOP_SPEED=0x01, LOOP_ANGLE=0x02)
        kp: 比例系数
        ki: 积分系数
        kd: 微分系数
        max_output: 最大输出限幅（0表示不修改）
        max_integral: 最大积分限幅（0表示不修改）
    """
    payload = struct.pack(
        "<2sBBBfffff",
        bytes((FRAME_HEAD_0, FRAME_HEAD_1)),
        CMD_PID_CONFIG,
        motor_id,
        loop_type,
        kp,
        ki,
        kd,
        max_output,
        max_integral,
    )
    crc = crc16_calc(payload, 0xFFFF)
    return payload + struct.pack("<H", crc)


def parse_pid_telemetry_packet(raw: bytes) -> dict[str, object]:
    """
    解析 PID 遥测数据包（41字节，云台→上位机）
    """
    if len(raw) != PID_TELEMETRY_LEN:
        raise ValueError(
            f"PID telemetry packet len mismatch: {len(raw)} != {PID_TELEMETRY_LEN}"
        )

    calc_crc = crc16_calc(raw[:-2], 0xFFFF)
    packet_crc = struct.unpack_from("<H", raw, PID_TELEMETRY_LEN - 2)[0]
    if calc_crc != packet_crc:
        raise ValueError(f"CRC mismatch: calc={calc_crc:04X} packet={packet_crc:04X}")

    unpacked = struct.unpack("<2sBI8fH", raw)

    return {
        "head": unpacked[0],
        "cmd_type": unpacked[1],
        "timestamp_ms": unpacked[2],
        "yaw_angle": unpacked[3],
        "yaw_vel": unpacked[4],
        "pitch_angle": unpacked[5],
        "pitch_vel": unpacked[6],
        "yaw_angle_error": unpacked[7],
        "yaw_speed_error": unpacked[8],
        "pitch_angle_error": unpacked[9],
        "pitch_speed_error": unpacked[10],
        "crc": unpacked[11],
    }


# ── 辅助格式化 ──────────────────────────────────────────────

def motor_id_to_name(motor_id: int) -> str:
    return "Yaw" if motor_id == MOTOR_YAW else "Pitch"


def loop_type_to_name(loop_type: int) -> str:
    return "Speed" if loop_type == LOOP_SPEED else "Angle"


def format_pid_config(packet: bytes) -> str:
    if len(packet) != PID_CONFIG_LEN:
        return f"Invalid packet length: {len(packet)}"

    unpacked = struct.unpack("<2sBBBfffffH", packet)
    motor_name = motor_id_to_name(unpacked[2])
    loop_name = loop_type_to_name(unpacked[3])

    return (
        f"PID Config: {motor_name} {loop_name} "
        f"Kp={unpacked[4]:.2f} Ki={unpacked[5]:.3f} Kd={unpacked[6]:.4f} "
        f"maxOut={unpacked[7]:.0f} maxInt={unpacked[8]:.0f}"
    )


def format_pid_telemetry(data: dict) -> str:
    return (
        f"PID Telemetry: t={data['timestamp_ms']}ms "
        f"yaw={data['yaw_angle']:.2f}° vel={data['yaw_vel']:.1f}°/s "
        f"pitch={data['pitch_angle']:.2f}° vel={data['pitch_vel']:.1f}°/s "
        f"err_yaw_angle={data['yaw_angle_error']:.3f} "
        f"err_pitch_angle={data['pitch_angle_error']:.3f}"
    )
