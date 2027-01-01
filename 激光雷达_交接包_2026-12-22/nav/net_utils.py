# -*- coding: utf-8 -*-
"""Phase 5：有线/无线 192.168.123.* 活动网卡自动探测与 CycloneDDS 单播配置工具

原则
----
- 不再写死有线网卡名（如“以太网”），统一按 `192.168.123.*` 自动识别当前活跃的有线或 Wi-Fi 网卡；
- 支持通过环境变量 `G1_NET_IFACE` 显式覆盖网卡名或 IP；
- 提供 `ensure_cyclonedds_env()` 自动指向 `config/cyclonedds_wifi.xml` 单播配置（Peers: .161, .164）。
"""
from __future__ import annotations

import os
import re
import socket
import subprocess
from typing import Dict, Optional, Tuple

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_CYCLONEDDS_XML = os.path.join(ROOT_DIR, "config", "cyclonedds_wifi.xml")
_DDS_INIT_STATE = {"done": False, "ok": False, "msg": "", "addr": "", "kind": "unknown"}


def _kind_from_alias(alias: str) -> str:
    low = (alias or "").lower()
    if any(k in low for k in ("wi-fi", "wifi", "wlan", "wireless", "无线")):
        return "wifi"
    if any(k in low for k in ("ethernet", "以太网", "eth", "lan")):
        return "wired"
    return "unknown"


def detect_g1_interface(
    subnet_prefix: str = "192.168.123.",
    target_ip: str = "192.168.123.161",
    fallback_ip: str = "192.168.123.222",
) -> Dict[str, str]:
    """自动探测 192.168.123.* 活动网卡与 IP，支持 G1_NET_IFACE 覆盖。"""
    override = os.environ.get("G1_NET_IFACE", "").strip()
    ip_found = ""
    iface_name = override

    # 0) 若覆盖本身是 192.168.123.* IP，直接使用
    if override.startswith(subnet_prefix):
        ip_found = override
        iface_name = ""

    # 1) 通过路由表 UDP connect 零发包探测出口本机 IP
    if not ip_found:
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect((target_ip, 7400))
            cand = s.getsockname()[0]
            s.close()
            if cand and cand.startswith(subnet_prefix):
                ip_found = cand
        except Exception:  # noqa: BLE001
            pass

    # 2) 备选：遍历本机所有 IPv4 地址
    if not ip_found:
        try:
            for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
                cand = info[4][0]
                if cand.startswith(subnet_prefix):
                    ip_found = cand
                    break
        except Exception:  # noqa: BLE001
            pass

    # 3) Windows 下解析对应适配器名称（兼容有线/WLAN）
    if not iface_name and os.name == "nt" and ip_found:
        try:
            ps = (
                f"Get-NetIPAddress -AddressFamily IPv4 -IPAddress '{ip_found}' "
                f"-ErrorAction SilentlyContinue | Select-Object -First 1 -ExpandProperty InterfaceAlias"
            )
            r = subprocess.run(
                ["powershell", "-NoProfile", "-Command", ps],
                capture_output=True,
                timeout=4,
                creationflags=0x08000000,
            )
            out = (r.stdout or b"").decode("gbk", errors="replace").strip()
            if out:
                iface_name = out
        except Exception:  # noqa: BLE001
            pass

    kind = _kind_from_alias(iface_name)
    return {
        "iface": iface_name or "auto",
        "ip": ip_found or fallback_ip,
        "kind": kind,
        "detected": "true" if bool(ip_found) else "false",
        "override": override,
    }


def ensure_cyclonedds_env(xml_path: Optional[str] = None) -> str:
    """兼容旧调用：返回推荐的 CycloneDDS XML 路径（不再盲设 autodetermine 环境变量以免选错网卡）。"""
    existing = os.environ.get("CYCLONEDDS_URI", "").strip()
    if existing:
        return existing
    target = os.path.abspath(xml_path or DEFAULT_CYCLONEDDS_XML)
    return "file:///" + target.replace("\\", "/")


def init_g1_dds(domain: int = 0) -> Tuple[bool, str]:
    """精准绑定 192.168.123.* 真实本机 IP 并初始化 CycloneDDS（同进程仅执行一次）。

    修复关键：此前 CYCLONEDDS_URI 指向 autodetermine="true" 的 XML，导致 Windows 多网卡下
    5020 绑错网卡，LocoClient 所有 RPC 10 秒超时报 [ClientStub] send request error。
    现在与 sensor_bridge/motion_bridge 保持完全一致：显式填入 address="<实测本机IP>"。
    """
    if _DDS_INIT_STATE["done"]:
        return bool(_DDS_INIT_STATE["ok"]), str(_DDS_INIT_STATE["msg"])

    try:
        from unitree_sdk2py.core import channel  # noqa: PLC0415
    except Exception as e:  # noqa: BLE001
        msg = f"导入 unitree_sdk2py 失败: {e}"
        _DDS_INIT_STATE.update({"done": True, "ok": False, "msg": msg})
        return False, msg

    info = detect_g1_interface()
    addr = info.get("ip") or ""
    kind = info.get("kind") or "unknown"
    req_mode = (os.environ.get("G1_DDS_LINK_MODE") or "auto").strip().lower()
    use_wifi = (req_mode == "wifi") or (req_mode in ("", "auto") and kind == "wifi")

    # 清除可能误导 CycloneDDS 选错网卡的旧环境变量（用户显式指定 G1_DDS_CFG 除外）
    if not os.environ.get("G1_DDS_CFG", "").strip():
        os.environ.pop("CYCLONEDDS_URI", None)

    base_xml = re.sub(
        r"<Tracing>.*?</Tracing>",
        "",
        getattr(channel, "ChannelConfigHasInterface", "") or "",
        flags=re.S,
    )
    xml = ""
    mode_tag = "wired"
    if use_wifi and os.path.isfile(DEFAULT_CYCLONEDDS_XML):
        try:
            with open(DEFAULT_CYCLONEDDS_XML, "r", encoding="utf-8") as f:
                xml = f.read()
            mode_tag = "wifi"
        except Exception:  # noqa: BLE001
            xml = ""
    if not xml:
        xml = base_xml

    if addr:
        xml = xml.replace("{{IFACE_ADDR}}", addr)
        xml = xml.replace('autodetermine="true"', f'address="{addr}"')
        xml = xml.replace('name="$__IF_NAME__$"', f'address="{addr}"')
        if mode_tag == "wifi" and addr not in xml and "</Peers>" in xml:
            xml = xml.replace("</Peers>", f'        <Peer address="{addr}" />\n      </Peers>')

    try:
        channel.ChannelConfigHasInterface = xml
        if addr:
            channel.ChannelFactoryInitialize(int(domain), "eth0")
        else:
            channel.ChannelFactoryInitialize(int(domain))
        msg = f"address={addr or 'default'}（{info.get('iface', 'auto')}·{mode_tag}）"
        _DDS_INIT_STATE.update({
            "done": True, "ok": True, "msg": msg, "addr": addr, "kind": mode_tag,
        })
        print(f"[nav] DDS 已精准绑定 {msg}")
        return True, msg
    except Exception as e:  # noqa: BLE001
        msg = f"DDS 初始化失败（addr={addr}）: {type(e).__name__}: {e}"
        _DDS_INIT_STATE.update({"done": True, "ok": False, "msg": msg, "addr": addr, "kind": mode_tag})
        print(f"[nav] ✗ {msg}")
        return False, msg
