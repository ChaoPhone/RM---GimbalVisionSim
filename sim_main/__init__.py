"""
sim_main - 云台视觉模拟模块

提供方波目标值生成、串口通信、实时曲线可视化。
是整个系统的基础模块，必须优先启动，持有串口所有权。
"""

from sim_main.protocol import (
    FRAME_HEAD_0,
    FRAME_HEAD_1,
    MODE_AIM,
    VISION_TO_GIMBAL_LEN,
    GIMBAL_TO_VISION_LEN,
    crc16_calc,
    build_vision_to_gimbal_frame,
    parse_gimbal_to_vision_frame,
)
from sim_main.runtime import (
    AxisSquareWaveConfig,
    VisionSimConfig,
    VisionSimRuntime,
)
