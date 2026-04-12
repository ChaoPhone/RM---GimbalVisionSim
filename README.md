# VisionSim - RoboMaster 云台 PID 调试助手

[![Python](https://img.shields.io/badge/Python-3.8%2B-blue.svg)](https://www.python.org/)
[![License](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)
[![RoboMaster](https://img.shields.io/badge/RoboMaster-2026-purple)](https://www.robomaster.com/)
> 🎯 **电控宝宝的成长利器** - 在没有小电脑的情况下，快速调试云台 PID 参数

## ✨ 功能特性

- 📊 **实时可视化** - 方波目标值与实际值曲线对比，直观观察 PID 效果
- 🔄 **双向通信** - 发送 yaw/pitch 目标值，接收云台姿态反馈（含四元数）
- ⚙️ **灵活配置** - JSON 配置文件，轻松调整方波参数、波特率、发送频率
- 🛡️ **协议可靠** - CRC16 校验，帧头识别，确保数据完整性
- 📈 **历史记录** - 保存近 10 秒数据，便于分析

## 🚀 快速开始

### 环境要求

- Python 3.8+
- Windows / Linux / macOS

### 安装依赖

```bash
# 创建虚拟环境（可选）
python -m venv .venv

# 激活虚拟环境
# Windows:
.\.venv\Scripts\activate
# Linux/macOS:
source .venv/bin/activate

# 安装依赖
pip install -r requirements.txt
```

### 运行

```bash
python vision_sim_main.py
```

启动后：
1. 选择串口（如 `COM6`）
2. 自动开始收发数据
3. 实时查看曲线图

**退出方式**：`Ctrl+C` 或关闭图形窗口

## ⚙️ 配置说明

编辑 `vision_sim_config.json`：

```json
{
  "baud": 115200,           // 波特率
  "mode": 1,                // 通信模式
  "rate": 100.0,            // 发送频率 (Hz)
  "print_every": 20,        // 每 N 帧打印一次
  "yaw": {
    "minimum": 0.0,         // 方波最小值 (rad)
    "maximum": 0.3,         // 方波最大值 (rad)
    "period": 4.0           // 方波周期 (s)
  },
  "pitch": {
    "minimum": -0.3,
    "maximum": 0.0,
    "period": 4.0
  }
}
```

## 📡 通信协议

### 视觉 → 云台 (29 字节)

| 字段 | 类型 | 说明 |
|------|------|------|
| 帧头 | 2B | `0x53 0x50` ('S' 'P') |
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

## 🎮 使用场景

### 1. PID 参数调试

```
1. 设置方波参数（如 ±0.3 rad，周期 4s）
2. 观察实际值曲线的响应特性
3. 调整 PID 参数，观察超调、震荡、响应速度
4. 重复直到达到理想的控制效果
```

### 2. 电控前期开发

- ✅ 无需等待视觉小电脑到位
- ✅ 无需真实目标检测
- ✅ 快速验证云台控制逻辑
- ✅ 验证通信协议正确性

### 3. 协议联调

- 验证帧格式
- 测试 CRC 校验
- 检查数据解析

## 🔧 常见问题

<details>
<summary><b>串口打开失败</b></summary>

- 检查端口号是否正确
- 确认设备已连接
- 检查端口是否被其他程序占用
- 尝试重新插拔 USB
</details>

<details>
<summary><b>无串口可选</b></summary>

- 检查 USB 线缆连接
- 确认驱动已安装
- 按回车键刷新串口列表
</details>

<details>
<summary><b>曲线无更新</b></summary>

- 确认下位机已进入视觉控制模式
- 检查下位机是否在回传协议数据
- 验证波特率配置是否一致
</details>

## 📁 项目结构

```
.
├── vision_sim_main.py      # 主程序入口
├── vision_sim_runtime.py   # 运行时核心逻辑
├── vision_sim_protocol.py  # 通信协议定义
├── vision_sim_config.json  # 配置文件
├── requirements.txt        # 依赖列表
└── README.md              # 说明文档
```

## 🤝 贡献

欢迎提交 Issue 和 Pull Request！

## 📄 许可证

[MIT License](LICENSE)

---

<div align="center">

**Made with ❤️ for RoboMaster**

</div>