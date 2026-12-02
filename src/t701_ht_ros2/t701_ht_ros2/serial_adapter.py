"""Stable CAN-to-USB mapping adapted from T701-HT SDK 2.0.

Resolution never opens a device. Native SDK indices are assigned only in a
temporary YAML file; source configuration and OS serial permissions are untouched.
"""
from __future__ import annotations

from contextlib import contextmanager
import copy
import os
from pathlib import Path
import tempfile

import yaml


def read_yaml(path):
    with Path(path).open(encoding="utf-8") as stream:
        result = yaml.safe_load(stream)
    if not isinstance(result, dict) or not isinstance(result.get("robot"), dict):
        raise ValueError(f"机器人 YAML 配置无效 / Invalid robot YAML: {path}")
    return result


def native_order(prefix, special=False, *, scandir=os.scandir,
                 sys_root=Path("/sys/class/tty")):
    """Match SDK readdir/reverse order and supported USB VID/PID filtering.

    按 SDK 的目录读取和倒序规则枚举，并筛选支持的 USB VID/PID。
    """
    prefix = Path(prefix)
    with scandir(prefix.parent) as entries:
        names = [entry.name for entry in entries if entry.name.startswith(prefix.name)]
    accepted_vids = {0xfae1} if special else {0xcaf1, 0xcae1}
    result = []
    for name in reversed(names):
        node = (sys_root / name / "device").resolve()
        for ancestor in (node, *node.parents):
            vid_path, pid_path = ancestor / "idVendor", ancestor / "idProduct"
            if vid_path.is_file() and pid_path.is_file():
                vid = int(vid_path.read_text().strip(), 16)
                pid = int(pid_path.read_text().strip(), 16)
                if vid in accepted_vids and pid == 0xffff:
                    result.append(str(prefix.parent / name))
                break
    return result


def resolve_ports(config, bindings, order, *, by_id=Path("/dev/serial/by-id"),
                  access=os.access):
    """Map logical CAN1..7 through board identity, not changing ACM ordering.

    根据通信板的固定标识映射 CAN1 到 CAN7，避免依赖会变化的 ACM 枚举顺序。
    """
    result = copy.deepcopy(config)
    serial = bindings.get("board_serial")
    if not isinstance(serial, str) or not serial or any(c in serial for c in "*?[]/"):
        raise ValueError("serial_binding.yaml 必须填写明确的 board_serial。 / serial_binding.yaml must contain a specific board_serial.")
    seen, rows = set(), []
    for board in result["robot"]["CANboard"].values():
        for label, port in board["CANport"].items():
            can = port.get("can_port")
            if type(can) is not int or not 1 <= can <= 7:
                raise ValueError(f"{label}: can_port 必须为 CAN1 至 CAN7。 / can_port must be CAN1..7.")
            pattern = f"*_{serial}-if{2 * (can - 1):02x}"
            links = list(by_id.glob(pattern))
            if len(links) != 1:
                raise RuntimeError(f"CAN{can}: USB 接口缺失或不唯一 / Stable USB interface missing or ambiguous ({pattern})")
            device = str(links[0].resolve(strict=True))
            if device not in order:
                raise RuntimeError(f"CAN{can}: {device} 不在 SDK 串口列表中。 / Device is absent from the SDK serial list.")
            if device in seen:
                raise ValueError(f"串口设备重复分配 / A serial device is assigned twice: {device}")
            if not access(device, os.R_OK | os.W_OK):
                raise PermissionError(f"{device}: 无读写权限，请启用 dialout 用户组。 / Read/write access denied. Activate the dialout group.")
            seen.add(device)
            port["serial_id"] = order.index(device) + 1
            rows.append({"can_port": can, "device": device,
                         "serial_id": port["serial_id"], "stable_path": str(links[0])})
    if not rows:
        raise ValueError("未配置 CAN 通道。 / No CAN channels configured.")
    return result, rows


@contextmanager
def prepared_config(config, bindings_path):
    """Yield resolved temporary configuration; never import or create a Robot.

    输出解析后的临时配置，不导入或创建 Robot。
    """
    with Path(bindings_path).open(encoding="utf-8") as stream:
        bindings = yaml.safe_load(stream)
    if not isinstance(bindings, dict):
        raise ValueError("串口绑定 YAML 无效。 / Invalid serial binding YAML.")
    prefix = config["robot"]["Serial_Type"]
    special = config["robot"].get("board_special_flag", False)
    order = native_order(prefix, special)
    resolved, rows = resolve_ports(config, bindings, order)
    if native_order(prefix, special) != order:
        raise RuntimeError("解析期间串口接口发生变化，请在设备稳定后重试。 / Serial interfaces changed during resolution. Retry when stable.")
    with tempfile.TemporaryDirectory(prefix="t701_ht_ros2_serial_") as directory:
        path = Path(directory) / "motor_runtime.yaml"
        path.write_text(yaml.safe_dump(resolved, allow_unicode=True, sort_keys=False), encoding="utf-8")
        yield path, rows
