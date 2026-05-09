"""
冒烟测试脚本

验证 2026-04-24 重构后的各模块基本功能：
1. utils/ 模块导入和函数调用
2. sim_main/runtime.py CSV 同步写入
3. pid_agent/runtime.py 参数下发（无遥测）
4. pid_agent/agent.py target 切换检测
5. 模块间导入依赖

运行方式：
    python tests/smoke_test.py
"""

import sys
import os
import csv
import json
import math
import tempfile
import threading
import time
from pathlib import Path
from unittest.mock import MagicMock, patch

# 确保项目根目录在 sys.path
PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))


# ══════════════════════════════════════════════════════════════════════════════
# 测试结果统计
# ══════════════════════════════════════════════════════════════════════════════

passed = 0
failed = 0
errors = []


def test_pass(name: str) -> None:
    global passed
    passed += 1
    print(f"  [PASS] {name}")


def test_fail(name: str, reason: str) -> None:
    global failed, errors
    failed += 1
    errors.append((name, reason))
    print(f"  [FAIL] {name}: {reason}")


# ══════════════════════════════════════════════════════════════════════════════
# 测试 1: utils/ 模块导入
# ══════════════════════════════════════════════════════════════════════════════

print("\n[TEST 1] utils/ 模块导入")

try:
    from utils import list_port_names, choose_port_from_cli, load_sim_config, print_config_summary, run_plot, axis_limits
    test_pass("utils/__init__.py 导出函数")
except ImportError as e:
    test_fail("utils/__init__.py 导出函数", str(e))

try:
    from utils.serial_helper import list_port_names, choose_port_from_cli
    test_pass("utils/serial_helper.py 导入")
except ImportError as e:
    test_fail("utils/serial_helper.py 导入", str(e))

try:
    from utils.config_loader import load_sim_config, print_config_summary
    test_pass("utils/config_loader.py 导入")
except ImportError as e:
    test_fail("utils/config_loader.py 导入", str(e))

try:
    from utils.plot_helper import run_plot, axis_limits
    test_pass("utils/plot_helper.py 导入")
except ImportError as e:
    test_fail("utils/plot_helper.py 导入", str(e))

# 测试 axis_limits 函数
try:
    low, high = axis_limits(0.0, 0.5, [0.2, 0.3], [0.25, 0.35])
    assert low < 0.0 and high > 0.5, "axis_limits 计算错误"
    test_pass("axis_limits 函数计算")
except Exception as e:
    test_fail("axis_limits 函数计算", str(e))


# ══════════════════════════════════════════════════════════════════════════════
# 测试 2: sim_main/runtime.py CSV 同步写入
# ══════════════════════════════════════════════════════════════════════════════

print("\n[TEST 2] sim_main/runtime.py CSV 同步写入")

try:
    from sim_main.runtime import VisionSimConfig, VisionSimRuntime, AxisSquareWaveConfig
    test_pass("sim_main/runtime.py 导入")
except ImportError as e:
    test_fail("sim_main/runtime.py 导入", str(e))

# 测试 VisionSimRuntime._append_csv_row 方法存在
try:
    config = VisionSimConfig(
        baud=115200,
        mode=1,
        rate=100.0,
        yaw=AxisSquareWaveConfig(0.0, 0.5, 4.0),
        pitch=AxisSquareWaveConfig(0.0, 0.3, 4.0),
    )
    runtime = VisionSimRuntime(config, "COM_TEST")
    
    # 检查方法存在
    assert hasattr(runtime, '_append_csv_row'), "_append_csv_row 方法不存在"
    assert hasattr(runtime, 'start_csv'), "start_csv 方法不存在"
    assert hasattr(runtime, 'stop_csv'), "stop_csv 方法不存在"
    
    # 检查 CSV 独立线程相关属性已移除
    assert not hasattr(runtime, '_csv_thread'), "_csv_thread 属性应已移除"
    assert not hasattr(runtime, '_csv_stop'), "_csv_stop 属性应已移除"
    assert not hasattr(runtime, '_csv_writer_loop'), "_csv_writer_loop 方法应已移除"
    
    test_pass("VisionSimRuntime CSV 方法检查")
except Exception as e:
    test_fail("VisionSimRuntime CSV 方法检查", str(e))

# 测试 CSV 同步写入功能（模拟）
try:
    with tempfile.TemporaryDirectory() as tmpdir:
        csv_path = os.path.join(tmpdir, "test_csv.csv")
        
        # 手动调用 _append_csv_row
        runtime._csv_path = csv_path
        runtime._csv_enabled = True
        
        # 写入 CSV 头
        with open(csv_path, 'w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(["timestamp_s", "yaw_target", "yaw_actual", "pitch_target", "pitch_actual"])
        
        # 调用 _append_csv_row
        runtime._append_csv_row(1.0, 0.25, 0.24, 0.15, 0.14)
        runtime._append_csv_row(2.0, 0.50, 0.48, 0.30, 0.28)
        
        # 验证 CSV 内容
        with open(csv_path, 'r', encoding='utf-8') as f:
            rows = list(csv.reader(f))
        
        assert len(rows) == 3, f"CSV 应有 3 行（头 + 2 数据），实际 {len(rows)} 行"
        assert rows[1][0] == "1.0000", "CSV 第一行时间戳错误"
        assert rows[2][0] == "2.0000", "CSV 第二行时间戳错误"
        
        test_pass("_append_csv_row 同步写入功能")
except Exception as e:
    test_fail("_append_csv_row 同步写入功能", str(e))


# ══════════════════════════════════════════════════════════════════════════════
# 测试 3: pid_agent/runtime.py 遥测移除
# ══════════════════════════════════════════════════════════════════════════════

print("\n[TEST 3] pid_agent/runtime.py 遥测移除")

try:
    from pid_agent.runtime import PIDTuningRuntime, PIDTuningConfig, create_runtime_from_config
    test_pass("pid_agent/runtime.py 导入")
except ImportError as e:
    test_fail("pid_agent/runtime.py 导入", str(e))

# 测试遥测相关属性已移除
try:
    pid_runtime = PIDTuningRuntime()
    
    # 检查遥测相关属性已移除
    assert not hasattr(pid_runtime, 'telemetry_buffer'), "telemetry_buffer 属性应已移除"
    assert not hasattr(pid_runtime, '_buffer_lock'), "_buffer_lock 属性应已移除"
    assert not hasattr(pid_runtime, 'collect_data'), "collect_data 方法应已移除"
    assert not hasattr(pid_runtime, '_on_telemetry_packet'), "_on_telemetry_packet 方法应已移除"
    assert not hasattr(pid_runtime, 'pid_rx_count'), "pid_rx_count 属性应已移除"
    
    # 检查保留的方法存在
    assert hasattr(pid_runtime, 'attach'), "attach 方法应保留"
    assert hasattr(pid_runtime, 'detach'), "detach 方法应保留"
    assert hasattr(pid_runtime, 'get_current_params'), "get_current_params 方法应保留"
    assert hasattr(pid_runtime, 'send_pid_config'), "send_pid_config 方法应保留"
    
    test_pass("PIDTuningRuntime 遥测移除检查")
except Exception as e:
    test_fail("PIDTuningRuntime 遥测移除检查", str(e))


# ══════════════════════════════════════════════════════════════════════════════
# 测试 4: pid_agent/agent.py target 切换检测
# ══════════════════════════════════════════════════════════════════════════════

print("\n[TEST 4] pid_agent/agent.py target 切换检测")

try:
    from pid_agent.agent import PIDAgent, PIDParams, ResponseMetrics, detect_step_segments, TuningStrategy, DeepSeekAPIStrategy
    test_pass("pid_agent/agent.py 导入")
except ImportError as e:
    test_fail("pid_agent/agent.py 导入", str(e))

# 测试 detect_step_segments 函数
try:
    # 构造测试数据：包含一个 yaw target 阶跃
    history = {
        "time": [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0],
        "yaw_target": [0.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5],  # 0.5s 处阶跃
        "yaw_actual": [0.0, 0.01, 0.02, 0.03, 0.04, 0.1, 0.2, 0.3, 0.4, 0.48, 0.5],
        "pitch_target": [0.0] * 11,
        "pitch_actual": [0.0] * 11,
    }
    
    segments = detect_step_segments(history, threshold=0.01, min_points=5)
    
    assert len(segments) >= 1, f"应检测到至少 1 个阶跃段，实际 {len(segments)}"
    
    # 验证检测到的段包含 yaw_target 数据
    yaw_segments = [s for s in segments if s.get("yaw_target")]
    assert len(yaw_segments) >= 1, "应检测到 yaw 阶跃段"
    
    test_pass("detect_step_segments 函数检测 yaw 阶跃")
except Exception as e:
    test_fail("detect_step_segments 函数检测 yaw 阶跃", str(e))

# 测试 pitch 阶跃检测
try:
    history = {
        "time": [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0],
        "yaw_target": [0.0] * 11,
        "yaw_actual": [0.0] * 11,
        "pitch_target": [0.0, 0.0, 0.0, 0.0, 0.0, 0.3, 0.3, 0.3, 0.3, 0.3, 0.3],  # 0.5s 处阶跃
        "pitch_actual": [0.0, 0.01, 0.02, 0.03, 0.04, 0.1, 0.15, 0.2, 0.25, 0.28, 0.3],
    }
    
    segments = detect_step_segments(history, threshold=0.01, min_points=5)
    
    pitch_segments = [s for s in segments if s.get("pitch_target")]
    assert len(pitch_segments) >= 1, "应检测到 pitch 阶跃段"
    
    test_pass("detect_step_segments 函数检测 pitch 阶跃")
except Exception as e:
    test_fail("detect_step_segments 函数检测 pitch 阶跃", str(e))

# 测试无阶跃数据
try:
    history = {
        "time": [0.0, 0.1, 0.2, 0.3, 0.4],
        "yaw_target": [0.0] * 5,  # 无变化
        "yaw_actual": [0.0] * 5,
        "pitch_target": [0.0] * 5,
        "pitch_actual": [0.0] * 5,
    }
    
    segments = detect_step_segments(history, threshold=0.01, min_points=5)
    
    # 无阶跃时应返回空列表或极少段
    assert len(segments) == 0, f"无阶跃数据应返回 0 个段，实际 {len(segments)}"
    
    test_pass("detect_step_segments 无阶跃数据返回空")
except Exception as e:
    test_fail("detect_step_segments 无阶跃数据返回空", str(e))


# ══════════════════════════════════════════════════════════════════════════════
# 测试 5: sim_main/main.py 解耦导入
# ══════════════════════════════════════════════════════════════════════════════

print("\n[TEST 5] sim_main/main.py 解耦导入")

try:
    from sim_main.main import main, CONFIG_PATH
    test_pass("sim_main/main.py 导入")
except ImportError as e:
    test_fail("sim_main/main.py 导入", str(e))

# 检查 sim_main/main.py 不包含旧的内部函数定义
try:
    import sim_main.main as main_module
    
    # 检查旧函数已移除（现在从 utils 导入）
    source = Path(main_module.__file__).read_text(encoding='utf-8')
    
    # 应包含从 utils 导入的语句
    assert "from utils" in source, "应包含 'from utils' 导入语句"
    
    # 不应包含旧的函数定义（已移到 utils）
    # 注意：这些函数可能在文件中定义过，但现在应从 utils 导入
    # 检查导入语句存在即可
    
    test_pass("sim_main/main.py 从 utils 导入")
except Exception as e:
    test_fail("sim_main/main.py 从 utils 导入", str(e))


# ══════════════════════════════════════════════════════════════════════════════
# 测试 6: pid_agent/agent_main.py 解耦导入
# ══════════════════════════════════════════════════════════════════════════════

print("\n[TEST 6] pid_agent/agent_main.py 解耦导入")

try:
    from pid_agent.agent_main import main, _run_tuning_loop
    test_pass("pid_agent/agent_main.py 导入")
except ImportError as e:
    test_fail("pid_agent/agent_main.py 导入", str(e))

# 检查 agent_main.py 从 utils 导入
try:
    import pid_agent.agent_main as agent_main_module
    
    source = Path(agent_main_module.__file__).read_text(encoding='utf-8')
    
    # 应包含从 utils 导入
    assert "from utils" in source, "应包含 'from utils' 导入语句"
    
    # 不应包含从 sim_main.main 导入内部函数
    assert "from sim_main.main import choose_port_from_cli" not in source, \
        "不应从 sim_main.main 导入 choose_port_from_cli"
    
    test_pass("pid_agent/agent_main.py 从 utils 导入")
except Exception as e:
    test_fail("pid_agent/agent_main.py 从 utils 导入", str(e))


# ══════════════════════════════════════════════════════════════════════════════
# 测试 7: agent_main_ui.py 适配
# ══════════════════════════════════════════════════════════════════════════════

print("\n[TEST 7] agent_main_ui.py 适配")

try:
    from pid_agent.agent_main_ui import AITuningGUI, AgentDecisionPanel, RealtimeCurveCanvas
    test_pass("pid_agent/agent_main_ui.py 导入")
except ImportError as e:
    test_fail("pid_agent/agent_main_ui.py 导入", str(e))

# 检查 agent_main_ui.py 不引用已移除的遥测代码
try:
    import pid_agent.agent_main_ui as ui_module
    
    source = Path(ui_module.__file__).read_text(encoding='utf-8')
    
    # 不应包含 telemetry_buffer 引用
    assert "telemetry_buffer" not in source, "不应引用 telemetry_buffer"
    
    # 不应包含 collect_data 引用
    assert "collect_data" not in source, "不应引用 collect_data"
    
    # 应包含从 CSV 读取数据
    assert "realtime_data.csv" in source or "load_history_from_csv" in source, \
        "应包含从 CSV 读取数据的逻辑"
    
    test_pass("agent_main_ui.py 不引用遥测代码")
except Exception as e:
    test_fail("agent_main_ui.py 不引用遥测代码", str(e))


# ══════════════════════════════════════════════════════════════════════════════
# 测试 8: PIDParams 数据类
# ══════════════════════════════════════════════════════════════════════════════

print("\n[TEST 8] PIDParams 数据类")

try:
    params = PIDParams(kp=1.0, ki=0.5, kd=0.1, max_output=10000, max_integral=5000)
    
    assert params.kp == 1.0, "kp 值错误"
    assert params.ki == 0.5, "ki 值错误"
    assert params.kd == 0.1, "kd 值错误"
    assert params.max_output == 10000, "max_output 值错误"
    assert params.max_integral == 5000, "max_integral 值错误"
    
    test_pass("PIDParams 数据类创建")
except Exception as e:
    test_fail("PIDParams 数据类创建", str(e))


# ══════════════════════════════════════════════════════════════════════════════
# 测试 9: ResponseMetrics 计算
# ══════════════════════════════════════════════════════════════════════════════

print("\n[TEST 9] ResponseMetrics 计算")

try:
    from pid_agent.agent import TuningStrategy
    
    # 构造理想阶跃响应数据
    time_data = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0]
    target = [0.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5]  # 0.5s 阶跃
    actual = [0.0, 0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.45, 0.48, 0.49, 0.5]  # 无超调
    
    metrics = TuningStrategy.compute_metrics(time_data, target, actual)
    
    assert metrics.overshoot == 0.0, f"无超调响应的 overshoot 应为 0，实际 {metrics.overshoot}"
    assert metrics.rise_time > 0, "rise_time 应大于 0"
    assert metrics.steady_error >= 0, "steady_error 应 >= 0"
    
    test_pass("TuningStrategy.compute_metrics 无超调响应")
except Exception as e:
    test_fail("TuningStrategy.compute_metrics 无超调响应", str(e))

# 测试有超调的响应
try:
    time_data = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0]
    target = [0.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5]
    actual = [0.0, 0.05, 0.1, 0.15, 0.2, 0.3, 0.6, 0.55, 0.52, 0.51, 0.5]  # 有超调
    
    metrics = TuningStrategy.compute_metrics(time_data, target, actual)
    
    assert metrics.overshoot > 0, f"有超调响应的 overshoot 应 > 0，实际 {metrics.overshoot}"
    
    test_pass("TuningStrategy.compute_metrics 有超调响应")
except Exception as e:
    test_fail("TuningStrategy.compute_metrics 有超调响应", str(e))


# ══════════════════════════════════════════════════════════════════════════════
# 测试 10: 配置文件加载
# ══════════════════════════════════════════════════════════════════════════════

print("\n[TEST 10] 配置文件加载")

try:
    sim_config_path = PROJECT_ROOT / "sim_main" / "config.json"
    
    if sim_config_path.exists():
        config = load_sim_config(sim_config_path)
        
        assert config.rate > 0, "rate 应 > 0"
        assert config.baud > 0, "baud 应 > 0"
        assert config.yaw.period > 0, "yaw.period 应 > 0"
        
        test_pass("load_sim_config 加载 sim_main/config.json")
    else:
        test_fail("load_sim_config 加载 sim_main/config.json", "配置文件不存在")
except Exception as e:
    test_fail("load_sim_config 加载 sim_main/config.json", str(e))

try:
    pid_config_path = PROJECT_ROOT / "pid_agent" / "config.json"
    
    if pid_config_path.exists():
        with open(pid_config_path, 'r', encoding='utf-8') as f:
            config = json.load(f)
        
        assert "default_params" in config, "应包含 default_params"
        assert "safe_limits" in config, "应包含 safe_limits"
        
        test_pass("pid_agent/config.json 结构检查")
    else:
        test_fail("pid_agent/config.json 结构检查", "配置文件不存在")
except Exception as e:
    test_fail("pid_agent/config.json 结构检查", str(e))


# ══════════════════════════════════════════════════════════════════════════════
# 测试总结
# ══════════════════════════════════════════════════════════════════════════════

print("\n" + "=" * 60)
print(f"冒烟测试完成: {passed} 通过, {failed} 失败")
print("=" * 60)

if errors:
    print("\n失败的测试:")
    for name, reason in errors:
        print(f"  - {name}: {reason}")
    sys.exit(1)
else:
    print("\n[OK] 所有冒烟测试通过！")
    sys.exit(0)