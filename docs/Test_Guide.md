# AI-PID调参系统测试指南

## 一、STM32端编译测试

### 1.1 编译步骤

```bash
cd ref_repo/2026OmniInfantryGimbal
cmake -B build -G Ninja
cmake --build build
```

### 1.2 预期结果

- 编译成功，无错误
- 生成 `sentriomeni2026.elf` 或类似文件

### 1.3 可能的编译问题

| 问题 | 解决方案 |
|------|----------|
| `PIDRegistry.h`找不到 | 检查CMakeLists.txt中头文件路径 |
| `PidBase.h`路径错误 | 实际路径是 `PID/PidBase.h`，已在代码中修正 |
| `usb_protocol.h`编译错误 | 检查static_assert是否触发（包长度不匹配） |

---

## 二、烧录测试

### 2.1 烧录步骤

使用ST-Link或OpenOCD烧录到STM32F407开发板。

### 2.2 验证原有功能

**测试项**: 确认烧录后原有视觉控制功能正常

1. 连接USB CDC虚拟串口
2. 运行Python端 `vision_sim_main.py`
3. 观察云台是否正常响应视觉数据
4. 确认无PID配置包时，系统完全按原有逻辑运行

---

## 三、Python端测试

### 3.1 配置API Key

编辑 `pid_agent_config.json`:

```json
{
    "deepseek_api_key": "sk-xxxxxxxxxxxxxxxx",  // 替换为真实API Key
    "serial_port": "COM3",  // 根据实际端口修改
    ...
}
```

### 3.2 安装依赖

```bash
pip install pyserial requests
```

### 3.3 基础通信测试

创建测试脚本 `test_pid_comm.py`:

```python
"""PID通信基础测试"""
import serial
import time
from pid_tuning_protocol import build_pid_config_packet, MOTOR_YAW, LOOP_SPEED

def test_send_pid_config():
    ser = serial.Serial('COM3', 115200, timeout=1)
    
    # 发送Yaw速度环PID配置
    packet = build_pid_config_packet(
        motor_id=MOTOR_YAW,
        loop_type=LOOP_SPEED,
        kp=120.0,
        ki=0.01,
        kd=0.0,
    )
    
    ser.write(packet)
    print(f"Sent: {packet.hex().upper()}")
    
    time.sleep(0.5)
    ser.close()

if __name__ == "__main__":
    test_send_pid_config()
```

### 3.4 Agent调参测试

```python
"""Agent调参测试"""
from pid_agent import create_agent_from_config
from pid_tuning_runtime import create_runtime_from_config

def test_agent_tuning():
    # 创建Agent和运行时
    agent = create_agent_from_config("pid_agent_config.json")
    runtime = create_runtime_from_config("pid_agent_config.json")
    
    # 启动运行时
    runtime.start()
    
    # 运行调参
    best_params = agent.tuning_loop(runtime)
    
    # 停止运行时
    runtime.stop()
    
    print("Best params:", best_params)

if __name__ == "__main__":
    test_agent_tuning()
```

---

## 四、功能验证清单

| 测试项 | 验证方法 | 预期结果 |
|--------|----------|----------|
| STM32编译 | cmake --build | 无错误 |
| 原有功能兼容 | 运行vision_sim_main.py | 云台正常响应 |
| PID配置接收 | 发送mode=3包 | STM32日志显示参数更新 |
| 参数安全限幅 | 发送超限参数 | STM32拒绝并打印错误 |
| 遥测数据上报 | 请求遥测 | Python收到45字节遥测包 |
| Agent调参 | 运行调参脚本 | 参数逐步优化 |

---

## 五、调试建议

### 5.1 STM32端调试

- 使用DEBUG_PRINT宏输出日志（需连接调试器或串口）
- 检查PIDRegistry是否正确注册（`isRegistered()`）
- 验证CRC校验是否正确

### 5.2 Python端调试

- 使用 `format_pid_config()` 打印发送的包
- 使用 `format_pid_telemetry()` 打印收到的遥测
- 检查DeepSeek API返回是否为有效JSON

---

## 六、安全注意事项

1. **参数限幅**: STM32端有硬限制幅，超限参数会被拒绝
2. **积分清零**: 参数更新时不会清零积分项（保持控制连续性）
3. **临界区保护**: 参数修改使用FreeRTOS临界区，避免并发问题
4. **API Key安全**: 不要将真实API Key提交到Git

---

**文档版本**: v1.0  
**创建日期**: 2026-04-23