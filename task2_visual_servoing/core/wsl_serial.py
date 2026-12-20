"""WSL2 启动时恢复已共享的从臂 CH343。禁止按 COM 号或 USB 类别猜测目标。"""

from __future__ import annotations

import json
from pathlib import Path
import platform
import re
import subprocess
import time


_USBIPD = "/mnt/c/Program Files/usbipd-win/usbipd.exe"
_FOLLOWER = re.compile(r"/dev/serial/by-id/usb-1a86_USB_Single_Serial_([A-Za-z0-9]+)-if00")


def _usbipd(*args: str) -> str:
    try:
        result = subprocess.run([_USBIPD, *args], capture_output=True, timeout=10,
                                encoding="utf-8", errors="replace")
    except (OSError, subprocess.TimeoutExpired) as error:
        raise RuntimeError("无法执行 usbipd，请检查 Windows 互操作和 usbipd-win 服务") from error
    if result.returncode:
        raise RuntimeError(f"usbipd {args[0]} 失败，{(result.stderr or result.stdout).strip()}")
    return result.stdout


def _shared_busid(serial: str) -> str | None:
    identity = rf"USB\VID_1A86&PID_55D3\{serial}".upper()
    devices = json.loads(_usbipd("state"))["Devices"]
    matches = [d for d in devices if (d.get("InstanceId") or "").upper() == identity and d.get("BusId")]
    if len(matches) != 1:
        raise RuntimeError(f"Windows 未找到唯一在线的从臂 CH343（{serial}），请检查 USB 连接")
    device = matches[0]
    if device.get("ClientIPAddress"):
        # 可能正在枚举，或已由其他客户端使用。只等本机节点，不主动断开任何设备。
        return None
    busid = device["BusId"]
    if not device.get("PersistedGuid"):
        raise RuntimeError(f"从臂 CH343（{serial}）尚未共享，需在 Windows 管理员终端运行 usbipd bind --busid {busid}")
    return busid


def restore_wsl_port(port: str) -> bool:
    """仅当 WSL 丢失指定 by-id 节点时，尝试一次挂载。返回是否等待了重新枚举。"""
    match = _FOLLOWER.fullmatch(port)
    if not match or Path(port).exists() or "microsoft" not in platform.release().lower():
        return False
    serial = match[1]
    busid = _shared_busid(serial)
    if busid is not None:
        print(f"从臂串口未挂载，正在恢复 CH343 {serial}（USB {busid}）", flush=True)
        _usbipd("attach", "--wsl", "--busid", busid)
    deadline = time.monotonic() + 4.
    while time.monotonic() < deadline:
        if Path(port).is_char_device():
            return True
        time.sleep(.1)
    raise RuntimeError(f"未等到从臂串口 {port}，请用 usbipd list 检查挂载和其他客户端占用")
