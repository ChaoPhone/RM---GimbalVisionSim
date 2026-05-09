# RoboMaster 云台 AI-PID 智能调参系统

[![Python](https://img.shields.io/badge/Python-3.8%2B-blue.svg)](https://www.python.org/)
[![License](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

> 🎯 **AI 驱动的 PID 参数自动调节** — 基于 DeepSeek API 分析响应特征，智能推荐最优 PID 参数

---

## 📸 系统架构

```
┌─────────────────────────────────────────────────────────────────┐
│                         Python 上位机                             │
├─────────────────────────────────────────────────────────────────┤
│                                                                  │
│  sim_main/                     ← 视觉模拟模块（必须优先启动）       │
│  ├── main.py                   ← 主入口（方波+曲线）              │
│  ├── protocol.py               ← 通信协议 VisionToGimbal(29B)    │
│  │                                + GimbalToVision(43B)          │
│  ├── runtime.py                ← 串口运行时（持有串口所有权）       │
│  │                                + 通用包路由机制                │
│  └── config.json               ← 模拟参数配置                    │
│                                                                  │
│  pid_agent/                    ← AI-PID 调参模块（可独立启停）     │
│  ├── agent_main.py             ← AI 自动调参入口                  │
│  ├── manual_main.py            ← 人工交互式调参入口               │
│  ├── agent.py                  ← DeepSeek API Agent               │
│  ├── protocol.py               ← PID 配置/遥测协议编解码          │
│  ├── runtime.py                ← PID 调参运行时（挂载到 sim）      │
│  └── config.json               ← 调参配置（API Key、限幅等）       │
│                                                                  │
│  docs/                         ← 文档                            │
│  ref_repo/                     ← STM32 参考代码                   │
│  image/                        ← 图片资源                        │
└─────────────────────────────────────────────────────────────────┘
                              ↕ USB CDC
┌─────────────────────────────────────────────────────────────────┐
│                         STM32 开发板                              │
├─────────────────────────────────────────────────────────────────┤
│  PIDUpdate/                    ← PID调参独立库                    │
│  ├── PIDRegistry.cpp/h         ← PID注册表                       │
│  ├── PIDUpdateTask.cpp/h       ← PID参数更新任务                  │
│  └── PIDTelemetry.cpp/h        ← 遥测数据采集                    │
│                                                                  │
│  Task/Src/GimbalTask.cpp       ← PID改为static并注册             │
│  Task/Src/UsbConnectTask.cpp   ← mode=3分发PID配置               │
│  Communication/Inc/usb_protocol.h ← PID协议定义                  │
└─────────────────────────────────────────────────────────────────┘
```

---

## 🔗 串口共用机制

**核心设计：sim_main 持有串口所有权，pid_agent 通过包路由机制共享串口。**

```
VisionSimRuntime (sim_main)
├── sender 线程: 100Hz 发送方波目标帧
├── reader 线程: 接收数据，按 cmd_type 路由
│   ├── cmd_type=0x01 (MODE_AIM)   → 内部处理（GimbalToVision 43B）
│   ├── cmd_type=0x04 (PID_TELEMETRY) → PIDTuningRuntime 处理 (41B)
│   └── 其他 cmd_type → 可扩展注册
├── register_packet_handler()  → 注册新协议处理器
└── write()                    → 供子系统发送数据（如 PID 配置下发）

PIDTuningRuntime (pid_agent)
├── attach(sim_runtime)  → 注册遥测包处理器
├── detach()             → 取消注册
├── collect_data()       → 从缓冲区获取遥测数据
└── send_pid_config()    → 通过 sim_runtime.write() 下发配置
```

---

## ✨ 功能特性

### sim_main — 视觉模拟（基础模块）
- 📊 **实时可视化** — 方波目标值与实际值曲线对比
- 🔄 **双向通信** — 发送 yaw/pitch 目标值，接收云台姿态反馈
- 🔌 **包路由机制** — 支持多协议共用串口

### pid_agent — AI 调参模块
- 🤖 **智能分析** — DeepSeek API 分析响应特征（超调量、上升时间、稳态误差）
- 🎯 **自动推荐** — 根据分析结果推荐最优 PID 参数
- 🛡️ **安全限幅** — Python 端软限 + STM32 端硬限双重保护
- 🔧 **人工调参** — 命令行交互式调参，实时下发参数
- 🔌 **可拔插设计** — 可独立启停，不影响 sim_main 运行

---

## 🚀 快速开始

### 1. Python 环境配置

```bash
pip install pyserial requests numpy matplotlib
```

### 2. 启动方式

#### 仅视觉模拟（基础模式）
```bash
python -m sim_main
```

#### AI 自动调参
```bash
python -m pid_agent.agent_main
```

#### 人工交互式调参
```bash
python -m pid_agent.manual_main
```

### 3. 配置

- **sim_main/config.json** — 视觉模拟参数（波特率、方波参数等）
- **pid_agent/config.json** — 调参配置（API Key、安全限幅、满意度阈值等）

---

## 📁 文件结构

```
.
├── sim_main/                    # 视觉模拟模块
│   ├── __init__.py
│   ├── __main__.py              # python -m sim_main 入口
│   ├── main.py                  # 主入口（方波+曲线）
│   ├── protocol.py              # 通信协议编解码 + CRC16
│   ├── runtime.py               # 串口运行时（包路由）
│   └── config.json              # 模拟参数配置
│
├── pid_agent/                   # AI-PID 调参模块
│   ├── __init__.py
│   ├── agent_main.py            # AI 自动调参入口
│   ├── manual_main.py           # 人工交互式调参入口
│   ├── agent.py                 # DeepSeek API Agent
│   ├── protocol.py              # PID 协议编解码
│   ├── runtime.py               # PID 调参运行时
│   └── config.json              # 调参配置
│
├── docs/                        # 文档
│   └── Test_Guide.md
│
├── ref_repo/                    # STM32 参考代码
│   └── 2026OmniInfantryGimbal/
│
├── image/                       # 图片资源
│   └── yaw_pitch_view.jpg
│
├── requirements.txt
└── README.md
```

---

## 🔧 核心模块说明

### sim_main/protocol.py — 通信协议

| 函数 | 说明 |
|------|------|
| `build_vision_to_gimbal_frame()` | 构建 VisionToGimbal 帧（29字节） |
| `parse_gimbal_to_vision_frame()` | 解析 GimbalToVision 帧（43字节） |
| `crc16_calc()` | CRC16 校验计算 |

### sim_main/runtime.py — 串口运行时

| 方法 | 说明 |
|------|------|
| `start()` | 启动运行时（打开串口、启动收发线程） |
| `stop()` | 停止运行时 |
| `register_packet_handler(cmd_type, handler)` | 注册包处理器 |
| `write(data)` | 向串口写入数据 |
| `snapshot_history()` | 获取历史数据快照 |

### pid_agent/protocol.py — PID 协议

| 函数 | 说明 |
|------|------|
| `build_pid_config_packet()` | 构建 PID 配置包（27字节） |
| `parse_pid_telemetry_packet()` | 解析 PID 遥测包（41字节） |

### pid_agent/agent.py — AI Agent

**类层次结构：**

```
TuningStrategy (抽象基类)
├── DeepSeekAPIStrategy   ← 初期使用
└── NeuralNetworkStrategy ← 后期预留

PIDAgent
├── strategy: TuningStrategy
├── safe_limits: 安全限幅参数
└── tuning_loop(): 调参主循环
```

### pid_agent/runtime.py — PID 调参运行时

| 方法 | 说明 |
|------|------|
| `attach(sim_runtime)` | 挂载到 VisionSimRuntime |
| `detach()` | 分离 |
| `collect_data(duration)` | 采集指定时长的遥测数据 |
| `send_pid_config(params)` | 发送 PID 配置到 STM32 |
| `get_current_params()` | 获取当前 PID 参数缓存 |

---

## 🎯 调参示例

### AI 自动调参

```bash
python -m pid_agent.agent_main
```

### 人工交互式调参

```bash
python -m pid_agent.manual_main

pid> set yaw_angle 2.5 0.1 0.0001
pid> set pitch_speed 40 5.0 0 16000 50000
pid> show
pid> quit
```

### 编程方式调参

```python
from sim_main.runtime import VisionSimRuntime, VisionSimConfig
from pid_agent.runtime import PIDTuningRuntime, PIDTuningConfig
from pid_agent.agent import PIDParams

# 启动 sim_main
sim_runtime = VisionSimRuntime(config, port)
sim_runtime.start()

# 挂载 PID 调参
pid_runtime = PIDTuningRuntime(PIDTuningConfig())
pid_runtime.attach(sim_runtime)

# 手动下发参数
pid_runtime.send_pid_config({
    "yaw_angle": PIDParams(kp=2.5, ki=0.1, kd=0.0001),
})

pid_runtime.detach()
sim_runtime.stop()
```

---

## ⚙️ 配置说明

### pid_agent/config.json

```json
{
    "deepseek_api_key": "sk-xxx",
    "tuning_strategy": "deepseek",
    "max_iterations": 10,
    "collect_duration": 5.0,
    "safe_limits": { ... },
    "satisfaction_threshold": {
        "overshoot": 5.0,
        "rise_time": 0.5,
        "steady_error": 0.01
    },
    "default_params": { ... }
}
```

---

## 🔒 安全机制

### STM32 端硬限

| 参数 | Yaw角度环 | Yaw速度环 | Pitch角度环 | Pitch速度环 |
|------|-----------|-----------|-------------|-------------|
| Kp Max | 10.0 | 200.0 | 5.0 | 100.0 |
| Kp Min | 0.1 | 10.0 | 0.1 | 10.0 |
| Ki Max | 1.0 | 10.0 | 10.0 | 10.0 |
| Kd Max | 0.1 | 10.0 | 1.0 | 5.0 |

### Python 端软限

与 STM32 端硬限保持一致，作为第一道防线。

---

## 📚 相关文档

- [PID_Parameter_Update_Plan.md](./ref_repo/2026OmniInfantryGimbal/docs/PID_Parameter_Update_Plan.md) — 详细设计文档
- [Test_Guide.md](./docs/Test_Guide.md) — 测试指南

---

<div align="center">

**Made with ❤️ for RoboMaster**

</div>
