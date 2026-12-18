"""Stable CAN-to-USB mapping for hightorque_robot 6.1.1.

Resolution never opens a device. Native SDK indices are assigned only in a
temporary YAML file; source configuration and OS serial permissions are untouched.
"""
from __future__ import annotations

from contextlib import contextmanager
import copy
import locale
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


def native_order(prefix=Path("/dev/ttyACM"), *, sys_root=Path("/sys/class/tty")):
    """6.1.1 lists ttyACM* in Linux glob order and accepts CAF1:FFFF boards."""
    prefix = Path(prefix)
    result = []
    for device in sorted(prefix.parent.glob(prefix.name + "*"), key=lambda p: locale.strxfrm(p.name)):
        node = (sys_root / device.name / "device").resolve()
        for ancestor in (node, *node.parents):
            vid_path, pid_path = ancestor / "idVendor", ancestor / "idProduct"
            if vid_path.is_file() and pid_path.is_file():
                if int(vid_path.read_text(), 16) == 0xcaf1 and int(pid_path.read_text(), 16) == 0xffff:
                    result.append(str(device))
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
    for label, port in result["robot"]["canport"].items():
        can = port.get("canport_id")
        if type(can) is not int or not 1 <= can <= 7:
            raise ValueError(f"{label}: canport_id 必须为 CAN1 至 CAN7。 / canport_id must be CAN1..7.")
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
        port["canport_id"] = order.index(device) + 1
        rows.append({"can_port": can, "device": device,
                     "serial_id": port["canport_id"], "stable_path": str(links[0])})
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
    order = native_order()
    resolved, rows = resolve_ports(config, bindings, order)
    with tempfile.TemporaryDirectory(prefix="t701_ht_ros2_serial_") as directory:
        motors = Path(directory) / "motors.yaml"
        motors.write_text(yaml.safe_dump(resolved, sort_keys=False), encoding="utf-8")
        path = Path(directory) / "robot.yaml"
        path.write_text(yaml.safe_dump({"param_file": str(motors)}), encoding="utf-8")
        if native_order() != order:
            raise RuntimeError("解析期间串口接口发生变化，请重试。 / Serial interfaces changed during resolution.")
        yield path, rows
