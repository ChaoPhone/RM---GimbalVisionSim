# VisionSim - RoboMaster 云台 PID 调试助手

[![Python](https://img.shields.io/badge/Python-3.8%2B-blue.svg)](https://www.python.org/)
[![License](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)
[![RoboMaster](https://img.shields.io/badge/RoboMaster-2026-purple)](https://www.robomaster.com/)

> 🎯 **电控宝宝的成长利器** - 在没有小电脑的情况下，快速调试云台 PID 参数

[![Download VisionSim.exe](https://img.shields.io/badge/Download-VisionSim.exe-brightgreen?style=for-the-badge)](https://github.com/ChaoPhone/RM---GimbalVisionSim/releases/download/v0.5.0/VisionSim.exe)

## 📸 效果展示

![Yaw & Pitch 曲线图](image/yaw_pitch_view.jpg)

## ✨ 功能特性

- 📊 **实时可视化** - 方波目标值与实际值曲线对比，直观观察 PID 效果
- 🔄 **双向通信** - 发送 yaw/pitch 目标值，接收云台姿态反馈（含四元数）
- ⚙️ **灵活配置** - JSON 配置文件，轻松调整方波参数、波特率、发送频率
- 🛡️ **协议可靠** - CRC16 校验，帧头识别，确保数据完整性

## 🚀 快速开始

### 方式一：直接运行 exe（推荐）

1. 点击上方 **Download VisionSim.exe** 按钮下载
2. 连接串口设备
3. 双击运行 `VisionSim.exe`
4. 选择串口端口，实时观察 PID 效果

### 方式二：源码运行

```bash
pip install -r requirements.txt
python vision_sim_main.py
```

## ⚙️ 配置说明

编辑 `vision_sim_config.json`：

```json
{
  "baud": 115200,
  "mode": 1,
  "rate": 100.0,
  "yaw": {
    "minimum": 0.0,
    "maximum": 0.3,
    "period": 4.0
  },
  "pitch": {
    "minimum": -0.3,
    "maximum": 0.0,
    "period": 4.0
  }
}
```

| 参数 | 说明 |
|------|------|
| `baud` | 串口波特率 |
| `mode` | 控制模式 |
| `rate` | 发送频率 (Hz) |
| `yaw/pitch.minimum` | 方波最小值 (rad) |
| `yaw/pitch.maximum` | 方波最大值 (rad) |
| `yaw/pitch.period` | 方波周期 (s) |

## 📡 通信协议

### 视觉 → 云台 (29 字节)

| 字段 | 类型 | 说明 |
|------|------|------|
| 帧头 | 2B | `0x53 0x50` |
| 模式 | 1B | 控制模式 |
| yaw | 4B float | 偏航角 (rad) |
| yaw_vel | 4B float | 偏航角速度 |
| yaw_acc | 4B float | 偏航角加速度 |
| pitch | 4B float | 俯仰角 (rad) |
| pitch_vel | 4B float | 俯仰角速度 |
| pitch_acc | 4B float | 俯仰角加速度 |
| CRC16 | 2B | 校验码 |

### 云台 → 视觉 (43 字节)

| 字段 | 类型 | 说明 |
|------|------|------|
| 帧头 | 2B | `0x53 0x50` |
| 模式 | 1B | 控制模式 |
| q[4] | 16B float[4] | 四元数姿态 |
| yaw | 4B float | 实际偏航角 |
| yaw_vel | 4B float | 实际偏航角速度 |
| pitch | 4B float | 实际俯仰角 |
| pitch_vel | 4B float | 实际俯仰角速度 |
| bullet_speed | 4B float | 弹速 |
| bullet_count | 2B uint16 | 弹数 |
| CRC16 | 2B | 校验码 |

## 📁 项目结构

```
.
├── vision_sim_main.py      # 主程序入口
├── vision_sim_runtime.py   # 运行时核心逻辑
├── vision_sim_protocol.py  # 通信协议定义
├── vision_sim_config.json  # 配置文件
├── requirements.txt        # 依赖列表
└── README.md               # 说明文档
```

---

<div align="center">

**Made with ❤️ for RoboMaster**

</div>