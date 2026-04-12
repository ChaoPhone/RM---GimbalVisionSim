from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import dataclass, field

try:
    import serial
except Exception:  # pragma: no cover
    serial = None

from vision_sim_protocol import (
    FRAME_HEAD_0,
    FRAME_HEAD_1,
    GIMBAL_TO_VISION_LEN,
    build_vision_to_gimbal_frame,
    parse_gimbal_to_vision_frame,
)


@dataclass(frozen=True)
class AxisSquareWaveConfig:
    minimum: float
    maximum: float
    period: float


@dataclass(frozen=True)
class VisionSimConfig:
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


def square_wave_value(t: float, axis: AxisSquareWaveConfig) -> tuple[float, float]:
    if axis.period <= 0 or axis.minimum == axis.maximum:
        return axis.minimum, 0.0

    phase = (t % axis.period) / axis.period
    value = axis.minimum if phase < 0.5 else axis.maximum
    return value, 0.0


class VisionSimRuntime:
    def __init__(self, config: VisionSimConfig, port: str):
        self.config = config
        self.port = port
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._ser = None
        self._threads: list[threading.Thread] = []
        self._start_time: float | None = None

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

    def snapshot_history(self) -> dict[str, list[float]]:
        with self._lock:
            return {
                "time": list(self.time_history),
                "yaw_target": list(self.yaw_target_history),
                "yaw_actual": list(self.yaw_actual_history),
                "pitch_target": list(self.pitch_target_history),
                "pitch_actual": list(self.pitch_actual_history),
            }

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

    def _reader_loop(self) -> None:
        if self._ser is None:
            return

        buffer = bytearray()
        while not self._stop.is_set():
            try:
                data = self._ser.read(64)
            except Exception as exc:
                print(f"[WARN] serial read failed: {exc}")
                break

            if not data:
                continue

            buffer.extend(data)
            while len(buffer) >= GIMBAL_TO_VISION_LEN:
                if buffer[0] != FRAME_HEAD_0 or buffer[1] != FRAME_HEAD_1:
                    buffer.pop(0)
                    continue

                candidate = bytes(buffer[:GIMBAL_TO_VISION_LEN])
                try:
                    parsed = parse_gimbal_to_vision_frame(candidate)
                except ValueError:
                    self.bad_frame_count += 1
                    buffer.pop(0)
                    continue

                del buffer[:GIMBAL_TO_VISION_LEN]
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
