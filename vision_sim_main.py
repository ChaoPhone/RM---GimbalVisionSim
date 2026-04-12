from __future__ import annotations

import json
import math
import signal
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

try:
    from serial.tools import list_ports
except Exception:  # pragma: no cover
    list_ports = None

from vision_sim_runtime import AxisSquareWaveConfig, VisionSimConfig, VisionSimRuntime


CONFIG_PATH = Path(__file__).with_name("vision_sim_config.json")


def load_config(path: Path) -> VisionSimConfig:
    data = json.loads(path.read_text(encoding="utf-8"))
    return VisionSimConfig(
        baud=int(data["baud"]),
        mode=int(data["mode"]),
        rate=float(data["rate"]),
        print_every=int(data["print_every"]),
        history_seconds=float(data.get("history_seconds", 10.0)),
        read_timeout=float(data.get("read_timeout", 0.1)),
        yaw=_load_axis(data["yaw"]),
        pitch=_load_axis(data["pitch"]),
    )


def _load_axis(data: dict[str, object]) -> AxisSquareWaveConfig:
    return AxisSquareWaveConfig(
        minimum=float(data["minimum"]),
        maximum=float(data["maximum"]),
        period=float(data["period"]),
    )


def print_config_summary(path: Path, config: VisionSimConfig) -> None:
    print(f"[INFO] config={path}")
    print(
        "[INFO] "
        f"baud={config.baud} mode={config.mode} rate={config.rate:.1f}Hz "
        f"print_every={config.print_every}"
    )
    print(
        "[INFO] "
        f"yaw[min={config.yaw.minimum:.4f}, max={config.yaw.maximum:.4f}, period={config.yaw.period:.2f}s]"
    )
    print(
        "[INFO] "
        f"pitch[min={config.pitch.minimum:.4f}, max={config.pitch.maximum:.4f}, period={config.pitch.period:.2f}s]"
    )


def list_port_names() -> list[str]:
    if list_ports is None:
        raise RuntimeError("pyserial is required")
    return sorted(port.device for port in list_ports.comports())


def choose_port_from_cli() -> str:
    while True:
        ports = list_port_names()
        if ports:
            print("[INFO] available serial ports:")
            for item in ports:
                print(f"  - {item}")
        else:
            print("[WARN] no serial ports detected currently")

        choice = input("Enter serial port (e.g. COM6), or press Enter to refresh: ").strip()
        if not choice:
            continue

        if ports and choice not in ports:
            print(f"[WARN] {choice} is not in current list, attempting to open anyway")
        return choice


def axis_limits(config_min: float, config_max: float, targets: list[float], actuals: list[float]) -> tuple[float, float]:
    values = [config_min, config_max]
    values.extend(v for v in targets if not math.isnan(v))
    values.extend(v for v in actuals if not math.isnan(v))

    low = min(values)
    high = max(values)
    span = high - low
    margin = 0.1 if span <= 1e-6 else max(0.05, span * 0.15)
    return low - margin, high + margin


def run_plot(runtime: VisionSimRuntime, config: VisionSimConfig) -> None:
    plt.style.use("seaborn-v0_8-darkgrid")
    fig, (yaw_ax, pitch_ax) = plt.subplots(2, 1, sharex=True)
    yaw_target_line, = yaw_ax.plot([], [], label="Yaw Target")
    yaw_actual_line, = yaw_ax.plot([], [], label="Yaw Actual")
    pitch_target_line, = pitch_ax.plot([], [], label="Pitch Target")
    pitch_actual_line, = pitch_ax.plot([], [], label="Pitch Actual")

    yaw_ax.legend()
    pitch_ax.legend()
    yaw_ax.set_ylabel("Yaw (rad)")
    pitch_ax.set_ylabel("Pitch (rad)")
    pitch_ax.set_xlabel("Time (s)")
    yaw_ax.set_title("Yaw - Last 10 Seconds")
    pitch_ax.set_title("Pitch - Last 10 Seconds")

    def init() -> tuple[object, ...]:
        yaw_ax.set_xlim(0, config.history_seconds)
        pitch_ax.set_xlim(0, config.history_seconds)
        yaw_ax.set_ylim(*axis_limits(config.yaw.minimum, config.yaw.maximum, [], []))
        pitch_ax.set_ylim(*axis_limits(config.pitch.minimum, config.pitch.maximum, [], []))
        return (
            yaw_target_line,
            yaw_actual_line,
            pitch_target_line,
            pitch_actual_line,
        )

    def update(_frame: int) -> tuple[object, ...]:
        snapshot = runtime.snapshot_history()
        xs = snapshot["time"]
        if not xs:
            return (
                yaw_target_line,
                yaw_actual_line,
                pitch_target_line,
                pitch_actual_line,
            )

        yaw_target = snapshot["yaw_target"]
        yaw_actual = snapshot["yaw_actual"]
        pitch_target = snapshot["pitch_target"]
        pitch_actual = snapshot["pitch_actual"]

        x_end = xs[-1]
        x_start = max(0.0, x_end - config.history_seconds)
        yaw_ax.set_xlim(x_start, x_start + config.history_seconds)
        pitch_ax.set_xlim(x_start, x_start + config.history_seconds)

        yaw_ax.set_ylim(*axis_limits(config.yaw.minimum, config.yaw.maximum, yaw_target, yaw_actual))
        pitch_ax.set_ylim(
            *axis_limits(config.pitch.minimum, config.pitch.maximum, pitch_target, pitch_actual)
        )

        yaw_target_line.set_data(xs, yaw_target)
        yaw_actual_line.set_data(xs, yaw_actual)
        pitch_target_line.set_data(xs, pitch_target)
        pitch_actual_line.set_data(xs, pitch_actual)
        return (
            yaw_target_line,
            yaw_actual_line,
            pitch_target_line,
            pitch_actual_line,
        )

    interval_ms = max(20, int(1000.0 / config.rate))
    animation = FuncAnimation(fig, update, init_func=init, interval=interval_ms, blit=False)
    fig._vision_sim_animation = animation
    plt.tight_layout()
    plt.show()


def main() -> int:
    config = load_config(CONFIG_PATH)
    print_config_summary(CONFIG_PATH, config)
    port = choose_port_from_cli()

    runtime = VisionSimRuntime(config, port)

    def shutdown(*_args: object) -> None:
        print("[INFO] stopping vision simulator")
        runtime.stop()
        plt.close("all")
        raise SystemExit(0)

    signal.signal(signal.SIGINT, shutdown)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, shutdown)

    print(f"[INFO] opening {port} @ {config.baud}")
    try:
        runtime.start()
    except Exception as exc:
        print(f"[ERROR] failed to open serial port {port}: {exc}")
        return 1

    try:
        run_plot(runtime, config)
    finally:
        runtime.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
