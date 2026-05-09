"""
串口选择工具

提供可用串口列表和 CLI 交互选择功能。
"""

from __future__ import annotations

try:
    from serial.tools import list_ports
except Exception:  # pragma: no cover
    list_ports = None


def list_port_names() -> list[str]:
    """返回当前系统可用的串口设备名列表（排序后）"""
    if list_ports is None:
        raise RuntimeError("pyserial is required")
    return sorted(port.device for port in list_ports.comports())


def choose_port_from_cli() -> str:
    """在命令行交互式选择串口，返回选中的端口名"""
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
