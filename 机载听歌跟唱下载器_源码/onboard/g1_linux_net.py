# -*- coding: utf-8 -*-
"""G1 Orin Linux 网络探测与 CycloneDDS 初始化工具（纯标准库，无 numpy 依赖）。"""
from __future__ import annotations

import os
import re
import socket
import subprocess
import sys

DEFAULT_ROBOT_IP = "192.168.123.161"
DEFAULT_SUBNET_PREFIX = "192.168.123."
_IP_LINE_RE = re.compile(r"^\d+:\s+([^\s:]+)\s+inet\s+(\d+\.\d+\.\d+\.\d+)/")


def _route_ip(robot_ip: str = DEFAULT_ROBOT_IP) -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.5)
        s.connect((robot_ip, 9))
        ip = s.getsockname()[0]
        s.close()
        if ip and not ip.startswith(("127.", "0.")):
            return ip
    except Exception:
        pass
    return ""


def _linux_ipv4_ifaces():
    """解析 `ip -4 -o addr show`，返回 [(iface_name, ip), ...]。"""
    items = []
    try:
        r = subprocess.run(
            ["ip", "-4", "-o", "addr", "show"],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=3.0,
        )
        for line in (r.stdout or "").splitlines():
            m = _IP_LINE_RE.match(line.strip())
            if m:
                name, ip = m.group(1), m.group(2)
                if not ip.startswith("127."):
                    items.append((name, ip))
    except Exception:
        pass
    return items


def detect_g1_iface(robot_ip: str = DEFAULT_ROBOT_IP):
    """返回 (iface_name, local_ip)。"""
    override = (os.environ.get("G1_NET_IFACE") or "").strip()
    ifaces = _linux_ipv4_ifaces() if sys.platform.startswith("linux") else []

    if override:
        if re.match(r"^\d+\.\d+\.\d+\.\d+$", override):
            for name, ip in ifaces:
                if ip == override:
                    return name, ip
            return "eth0", override
        for name, ip in ifaces:
            if name == override:
                return name, ip
        return override, _route_ip(robot_ip) or "192.168.123.164"

    for name, ip in ifaces:
        if ip.startswith(DEFAULT_SUBNET_PREFIX):
            return name, ip

    rip = _route_ip(robot_ip)
    if rip:
        for name, ip in ifaces:
            if ip == rip:
                return name, ip
        if rip.startswith(DEFAULT_SUBNET_PREFIX):
            return "eth0", rip

    if ifaces:
        return ifaces[0]
    return "eth0", "192.168.123.164"


def _strip_tracing(cfg: str) -> str:
    return re.sub(r"<Tracing>.*?</Tracing>", "", cfg or "", flags=re.S)


def init_dds_linux(iface_name: str | None = None, local_ip: str | None = None, domain: int = 0):
    """初始化 unitree_sdk2py DDS 通道，剥离 <Tracing> 并安全绑定网卡或 IP。"""
    from unitree_sdk2py.core import channel

    if not iface_name or not local_ip:
        det_iface, det_ip = detect_g1_iface()
        iface_name = iface_name or det_iface
        local_ip = local_ip or det_ip

    base = _strip_tracing(getattr(channel, "ChannelConfigHasInterface", "") or "")
    if local_ip and re.match(r"^\d+\.\d+\.\d+\.\d+$", local_ip) and base:
        cfg = base.replace('name="$__IF_NAME__$"', f'address="{local_ip}"')
        channel.ChannelConfigHasInterface = cfg
        channel.ChannelFactoryInitialize(domain, iface_name or "eth0")
    else:
        if base:
            channel.ChannelConfigHasInterface = base
        channel.ChannelFactoryInitialize(domain, iface_name or "eth0")
    return iface_name, local_ip
