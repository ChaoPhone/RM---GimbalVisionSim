"""
视觉模拟运行时模块

管理串口通信的双线程（sender 100Hz + reader），实现方波目标值发送
和云台反馈接收。同时提供通用包路由机制，支持 PID 遥测包等
自定义协议的分发。

核心设计：
- VisionSimRuntime 持有串口所有权，必须优先启动
- sender_loop 中同步 100Hz 写入 CSV（data/realtime_data.csv）
- 通过 register_packet_handler() 注册不同 cmd_type 的处理器
- PID 等子系统通过此机制共享串口，无需自行打开
"""

from __future__ import annotations

import csv
import math
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

try:
    import serial
except Exception:  # pragma: no cover
    serial = None

from core.protocol import (
    FRAME_HEAD_0,
    FRAME_HEAD_1,
    GIMBAL_TO_VISION_LEN,
    MODE_AIM,
    build_vision_to_gimbal_frame,
    parse_gimbal_to_vision_frame,
)
from core.wave_generator import AxisSquareWaveConfig, square_wave_value


# ── 数据类 ──────────────────────────────────────────────────


@dataclass(frozen=True)
class VisionSimConfig:
    """视觉模拟运行时配置"""
    baud: int = 115200
    mode: int = 1
    rate: float = 100.0
    print_every: int = 20
    history_seconds: float = 10.0
    read_timeout: float = 0.1
    yaw: AxisSquareWaveConfig = field(
        default_factory=lambda: AxisSquareWaveConfig(minimum=0.0, maximum=0.0, period=4.0)
    )
    pitch: AxisSquareWaveConfig = field(
        default_factory=lambda: AxisSquareWaveConfig(minimum=0.0, maximum=0.3, period=4.0)
    )


# ── 包路由类型 ──────────────────────────────────────────────

PacketHandler = Callable[[bytes], None]


# ── 帧长度表 ────────────────────────────────────────────────

KNOWN_FRAME_LENGTHS: dict[int, int] = {}


def register_frame_length(cmd_type: int, length: int) -> None:
    """注册已知 cmd_type 的帧长度，供 reader 路由使用"""
    KNOWN_FRAME_LENGTHS[cmd_type] = length


# ── VisionSimRuntime ────────────────────────────────────────

class VisionSimRuntime:
    """
    视觉模拟运行时 — 串口所有者

    职责：
    1. sender 线程：以 rate Hz 发送方波目标帧，同步写入 CSV
    2. reader 线程：接收云台反馈，自动按 cmd_type 路由到对应处理器
    3. 对外暴露 write() 供子系统（如 PID Agent）发送数据
    4. 对外暴露 register_packet_handler() 注册新协议处理器
    """

    def __init__(self, config: VisionSimConfig, port: str, csv_path: str | None = None):
        self.config = config
        self.port = port
        self._csv_path = csv_path
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._ser = None
        self._threads: list[threading.Thread] = []
        self._start_time: float | None = None

        # 历史数据
        maxlen = max(16, int(self.config.rate * self.config.history_seconds) + 10)
        self.time_history = deque(maxlen=maxlen)
        self.yaw_target_history = deque(maxlen=maxlen)
        self.yaw_actual_history = deque(maxlen=maxlen)
        self.pitch_target_history = deque(maxlen=maxlen)
        self.pitch_actual_history = deque(maxlen=maxlen)

        self._latest_yaw_actual = float("nan")
        self._latest_pitch_actual = float("nan")
        self.tx_count = 0
        self.rx_count = 0
        self.bad_frame_count = 0

        # 包路由
        self._packet_handlers: dict[int, PacketHandler] = {}

    # ── 公开 API ──────────────────────────────────────────

    def register_packet_handler(self, cmd_type: int, handler: PacketHandler) -> None:
        """注册包处理器"""
        self._packet_handlers[cmd_type] = handler

    def write(self, data: bytes) -> None:
        """向串口写入数据（供子系统使用，如 PID 配置下发）"""
        if self._ser is None:
            raise RuntimeError("Serial port not open")
        with self._lock:
            self._ser.write(data)

    # ── 串口生命周期 ──────────────────────────────────────

    def open(self) -> None:
        if serial is None:
            raise RuntimeError("pyserial is required")
        self._ser = serial.Serial(
            self.port,
            int(self.config.baud),
            timeout=float(self.config.read_timeout),
        )

    def close(self) -> None:
        if self._ser and self._ser.is_open:
            self._ser.close()

    def start(self) -> None:
        self.open()
        self._stop.clear()
        self._start_time = time.perf_counter()

        # 初始化 CSV 文件
        if self._csv_path:
            Path(self._csv_path).parent.mkdir(parents=True, exist_ok=True)
            with open(self._csv_path, 'w', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow([
                    "timestamp_s", "yaw_target", "yaw_actual",
                    "pitch_target", "pitch_actual"
                ])
            print(f"[INFO] CSV writing initialized: {self._csv_path}")

        self._threads = [
            threading.Thread(target=self._sender_loop, name="vision-sim-sender", daemon=True),
            threading.Thread(target=self._reader_loop, name="vision-sim-reader", daemon=True),
        ]
        for thread in self._threads:
            thread.start()

    def stop(self) -> None:
        self._stop.set()
        for thread in self._threads:
            if thread.is_alive():
                thread.join(timeout=0.5)
        self.close()

    # ── 历史数据快照 ──────────────────────────────────────

    def snapshot_history(self) -> dict[str, list[float]]:
        with self._lock:
            return {
                "time": list(self.time_history),
                "yaw_target": list(self.yaw_target_history),
                "yaw_actual": list(self.yaw_actual_history),
                "pitch_target": list(self.pitch_target_history),
                "pitch_actual": list(self.pitch_actual_history),
            }

    # ── sender 线程（100Hz，同步写入 CSV） ────────────────

    def _sender_loop(self) -> None:
        interval = 1.0 / self.config.rate
        next_time = time.perf_counter()

        while not self._stop.is_set():
            now = time.perf_counter()
            t = now - (self._start_time or now)
            yaw_target, yaw_vel = square_wave_value(t, self.config.yaw)
            pitch_target, pitch_vel = square_wave_value(t, self.config.pitch)

            frame = build_vision_to_gimbal_frame(
                mode=int(self.config.mode),
                yaw=float(yaw_target),
                yaw_vel=float(yaw_vel),
                yaw_acc=0.0,
                pitch=float(pitch_target),
                pitch_vel=float(pitch_vel),
                pitch_acc=0.0,
            )

            if self._ser is None:
                break

            # 串口写入加锁保护（避免与PID下发冲突）
            with self._lock:
                self._ser.write(frame)
            self.tx_count += 1

            with self._lock:
                self.time_history.append(t)
                self.yaw_target_history.append(yaw_target)
                self.yaw_actual_history.append(self._latest_yaw_actual)
                self.pitch_target_history.append(pitch_target)
                self.pitch_actual_history.append(self._latest_pitch_actual)

                yaw_actual = self._latest_yaw_actual
                pitch_actual = self._latest_pitch_actual

            # ━━━━━━━━━━ 100Hz 同步写入 CSV ━━━━━━━━━━
            if self._csv_path:
                try:
                    with open(self._csv_path, 'a', newline='', encoding='utf-8') as f:
                        writer = csv.writer(f)
                        writer.writerow([
                            f"{t:.4f}",
                            f"{yaw_target:.6f}",
                            f"{yaw_actual:.6f}",
                            f"{pitch_target:.6f}",
                            f"{pitch_actual:.6f}"
                        ])
                except Exception as e:
                    print(f"[ERROR] CSV write error: {e}")

            if self.config.print_every > 0 and self.tx_count % self.config.print_every == 0:
                print(
                    "[TX] "
                    f"count={self.tx_count:06d} rx={self.rx_count:06d} "
                    f"t={t:7.3f}s "
                    f"yaw_target={yaw_target:8.4f} yaw_actual={self._fmt_float(yaw_actual)} "
                    f"pitch_target={pitch_target:8.4f} pitch_actual={self._fmt_float(pitch_actual)}"
                )

            next_time += interval
            sleep_s = next_time - time.perf_counter()
            if sleep_s > 0:
                time.sleep(sleep_s)
            else:
                next_time = time.perf_counter()

    # ── reader 线程（通用包路由） ─────────────────────────

    def _reader_loop(self) -> None:
        if self._ser is None:
            return

        buffer = bytearray()
        while not self._stop.is_set():
            try:
                data = self._ser.read(128)
            except Exception as exc:
                print(f"[WARN] serial read failed: {exc}")
                break

            if not data:
                continue

            buffer.extend(data)

            while len(buffer) >= 3:
                # 1. 寻找帧头 0x53 0x50
                if buffer[0] != FRAME_HEAD_0 or buffer[1] != FRAME_HEAD_1:
                    buffer.pop(0)
                    continue

                # 2. 读取 cmd_type（第3字节）
                cmd_type = buffer[2]

                # 3. 根据类型确定帧长度
                if cmd_type in KNOWN_FRAME_LENGTHS:
                    frame_len = KNOWN_FRAME_LENGTHS[cmd_type]
                elif cmd_type in self._packet_handlers:
                    frame_len = GIMBAL_TO_VISION_LEN
                else:
                    frame_len = GIMBAL_TO_VISION_LEN

                # 4. 检查是否有足够数据
                if len(buffer) < frame_len:
                    break

                candidate = bytes(buffer[:frame_len])

                # 5. 优先检查外部处理器
                if cmd_type in self._packet_handlers:
                    handler = self._packet_handlers[cmd_type]
                    try:
                        handler(candidate)
                    except Exception as exc:
                        print(f"[WARN] packet handler error (cmd=0x{cmd_type:02X}): {exc}")
                    del buffer[:frame_len]
                    self.rx_count += 1
                    continue

                # 6. 其他情况：统一尝试解析 GimbalToVision
                try:
                    parsed = parse_gimbal_to_vision_frame(candidate)
                except ValueError:
                    self.bad_frame_count += 1
                    buffer.pop(0)
                    continue

                del buffer[:frame_len]
                self.rx_count += 1
                with self._lock:
                    self._latest_yaw_actual = float(parsed["yaw"])
                    self._latest_pitch_actual = float(parsed["pitch"])

                if self.config.print_every > 0 and self.rx_count == 1:
                    print(
                        "[INFO] receive active "
                        f"yaw_actual={self._latest_yaw_actual:.4f} "
                        f"pitch_actual={self._latest_pitch_actual:.4f}"
                    )

    @staticmethod
    def _fmt_float(value: float) -> str:
        if math.isnan(value):
            return "     nan"
        return f"{value:8.4f}"
