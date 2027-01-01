# -*- coding: utf-8 -*-
"""G1 网络接口自动发现与 CycloneDDS 绑定（有线 / Wi-Fi 双模）。

不修改 unitree_sdk2py 源码：只通过替换 channel.ChannelConfigHasInterface 与
传 address= 的方式绑定到 192.168.123.* 所在的活动网卡（兼容中文网卡名）。

环境变量（优先级从高到低）：
    G1_NET_IFACE        强制指定网卡：IP（192.168.123.222）或网卡别名（Wi-Fi / Ethernet）
    SHIQIAN_DDS_IFACE_ADDR / SHIQIAN_DDS_IFACE_NAME   旧变量，仍兼容
    G1_DDS_LINK_MODE    auto（默认）| wifi | wired
    G1_DDS_CFG          指定自定义 CycloneDDS XML 路径（占位符 {{IFACE_ADDR}} 会被替换）
"""
from __future__ import annotations

import json
import os
import re
import socket
import subprocess
import sys
import time

ROBOT_SUBNET_PREFIX = "192.168.123."
DEFAULT_ROBOT_IP = "192.168.123.161"
DEFAULT_WIFI_ADDR = "192.168.123.222"
WIFI_XML_NAME = "cyclonedds_wifi.xml"

_IPV4_RE = re.compile(r"^\d{1,3}(?:\.\d{1,3}){3}$")
_IF_CACHE = {"ts": 0.0, "items": [], "src": ""}
_IF_TTL = 2.0


def _is_ipv4(s):
    return bool(s) and bool(_IPV4_RE.match(s.strip()))


def _is_g1_ip(ip):
    return bool(ip) and ip.strip().startswith(ROBOT_SUBNET_PREFIX)


def _kind_of(name, desc, medium):
    s = f"{name or ''} {desc or ''}".lower()
    m = str(medium or "").strip().lower()
    if m in ("1", "8", "native 802.11", "wirelesslan") or any(
        k in s for k in ("wi-fi", "wifi", "wlan", "wireless", "无线", "802.11")
    ):
        return "wifi"
    if any(k in s for k in ("ethernet", "以太网", "以太", "本地连接", "gbe", "802.3")):
        return "wired"
    return "unknown"


def link_label(kind):
    """给界面/日志用的连接模式名。"""
    return {"wifi": "无线", "wired": "有线"}.get(kind or "", "未知")


def _ps_json(cmd, timeout=5.0):
    try:
        r = subprocess.run(
            ["powershell", "-NoProfile", "-NonInteractive", "-Command",
             "[Console]::OutputEncoding=[System.Text.Encoding]::UTF8; " + cmd],
            capture_output=True, text=True, encoding="utf-8", errors="replace",
            timeout=timeout,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        out = (r.stdout or "").strip()
        if not out:
            return None
        return json.loads(out)
    except Exception:
        return None


def _ipconfig_interfaces():
    """PowerShell 不可用时的兜底：解析 ipconfig。"""
    try:
        r = subprocess.run(
            ["ipconfig"], capture_output=True, timeout=5,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        raw = r.stdout or b""
        try:
            out = raw.decode("gbk")
        except Exception:
            out = raw.decode("utf-8", "replace")
    except Exception:
        return []
    items = []
    alias = ""
    for line in out.splitlines():
        s = line.strip()
        if line and not line.startswith((" ", "\t")) and s.endswith(":"):
            alias = s.rstrip(":")
            continue
        if alias and ("IPv4" in s or "IP Address" in s):
            m = re.search(r"(\d{1,3}(?:\.\d{1,3}){3})", s)
            if m and not m.group(1).startswith(("127.", "169.254.")):
                items.append({
                    "name": alias, "desc": alias, "status": "Up",
                    "medium": 0, "addr": m.group(1),
                })
    return items


def list_interfaces(force=False):
    """枚举本机 IPv4 网卡，带 Wi-Fi / 有线分类。"""
    now = time.time()
    if not force and _IF_CACHE["items"] and (now - _IF_CACHE["ts"]) < _IF_TTL:
        return [dict(x) for x in _IF_CACHE["items"]]

    cmd = (
        "$rows = @(); "
        "Get-NetIPAddress -AddressFamily IPv4 -ErrorAction SilentlyContinue | "
        "ForEach-Object { "
        "  $ad = Get-NetAdapter -InterfaceIndex $_.InterfaceIndex -ErrorAction SilentlyContinue; "
        "  if ($ad) { "
        "    $rows += [pscustomobject]@{ "
        "      name=[string]$ad.Name; desc=[string]$ad.InterfaceDescription; "
        "      status=[string]$ad.Status; medium=[int]$ad.NdisPhysicalMedium; "
        "      addr=[string]$_.IPAddress } "
        "  } "
        "}; "
        "ConvertTo-Json -InputObject $rows -Compress"
    )
    data = _ps_json(cmd)
    raw = []
    if isinstance(data, list):
        raw = data
    elif isinstance(data, dict):
        raw = [data]
    src = "powershell" if raw else ""
    if not raw:
        raw = _ipconfig_interfaces()
        src = "ipconfig" if raw else "none"

    items = []
    for it in raw:
        try:
            addr = str(it.get("addr") or "").strip()
            if not addr or addr.startswith(("127.", "169.254.", "0.")):
                continue
            name = str(it.get("name") or "").strip()
            desc = str(it.get("desc") or "").strip()
            medium = it.get("medium", 0)
            items.append({
                "name": name,
                "desc": desc,
                "status": str(it.get("status") or "").strip(),
                "medium": medium,
                "addr": addr,
                "kind": _kind_of(name, desc, medium),
                "up": str(it.get("status") or "").strip().lower() in ("up", "已启用", "已连接", ""),
            })
        except Exception:
            continue

    _IF_CACHE.update({"ts": now, "items": items, "src": src})
    return [dict(x) for x in items]


def route_ip_for(host=DEFAULT_ROBOT_IP):
    """让内核选路（不发包），返回访问 host 时使用的本机源地址。"""
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.5)
        s.connect((host, 9))
        ip = s.getsockname()[0]
        s.close()
        if ip and not ip.startswith(("127.", "0.")):
            return ip
    except Exception:
        pass
    return ""


def _is_local_ip(addr):
    if not addr:
        return False
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind((addr, 0))
        return True
    except OSError:
        return False
    finally:
        s.close()


def _match_iface(ifs, token):
    """按 IP 或网卡别名（精确 → 包含，忽略大小写）查找。"""
    t = (token or "").strip().lower()
    if not t:
        return None
    for it in ifs:
        if it.get("addr", "").lower() == t:
            return it
    for it in ifs:
        if it.get("name", "").lower() == t:
            return it
    for it in ifs:
        if t in it.get("name", "").lower() or t in it.get("desc", "").lower():
            return it
    return None


def resolve_g1_net(force=False):
    """解析当前应绑定到机器人的本机网卡。

    返回 dict：
        ok       bool            是否找到可用绑定
        addr     str             本机 192.168.123.* 地址
        name     str             网卡别名（可能为空）
        desc     str             网卡描述
        kind     str             wifi / wired / unknown
        link     str             无线 / 有线 / 未知
        source   str             env / legacy / route / scan / none
        reason   str             失败原因
        all      list            全部候选网卡（诊断用）
    """
    ifs = list_interfaces(force=force)
    all_copy = [dict(x) for x in ifs]
    env_token = (os.environ.get("G1_NET_IFACE") or "").strip()
    legacy_addr = (os.environ.get("SHIQIAN_DDS_IFACE_ADDR") or "").strip()
    legacy_name = (os.environ.get("SHIQIAN_DDS_IFACE_NAME") or "").strip()

    def _pack(it, source):
        kind = it.get("kind") or _kind_of(it.get("name"), it.get("desc"), it.get("medium"))
        return {
            "ok": True, "addr": it.get("addr", ""), "name": it.get("name", ""),
            "desc": it.get("desc", ""), "kind": kind, "link": link_label(kind),
            "source": source, "reason": "", "all": all_copy,
        }

    def _fail(reason, source="none"):
        return {
            "ok": False, "addr": "", "name": "", "desc": "", "kind": "unknown",
            "link": "未知", "source": source, "reason": reason, "all": all_copy,
        }

    # 1) G1_NET_IFACE 手动覆盖（IP 或网卡名）
    if env_token:
        if _is_ipv4(env_token):
            it = _match_iface(ifs, env_token)
            if it:
                return _pack(it, "env")
            if _is_local_ip(env_token):
                kind = "wifi" if _is_g1_ip(env_token) and env_token.endswith("222") else "unknown"
                return {
                    "ok": True, "addr": env_token, "name": "", "desc": "",
                    "kind": kind, "link": link_label(kind), "source": "env",
                    "reason": "", "all": all_copy,
                }
            return _fail(f"G1_NET_IFACE={env_token} 不是本机已配置的 IPv4 地址", "env")
        it = _match_iface(ifs, env_token)
        if it:
            return _pack(it, "env")
        return _fail(f"G1_NET_IFACE={env_token} 找不到对应活动网卡", "env")

    # 2) 旧变量兼容
    if legacy_name:
        it = _match_iface(ifs, legacy_name)
        if it:
            return _pack(it, "legacy")
        if _is_ipv4(legacy_name):
            it = _match_iface(ifs, legacy_name)
            if it:
                return _pack(it, "legacy")
    if legacy_addr:
        it = _match_iface(ifs, legacy_addr)
        if it:
            return _pack(it, "legacy")
        if _is_local_ip(legacy_addr):
            kind = _kind_of("", "", 0)
            return {
                "ok": True, "addr": legacy_addr, "name": "", "desc": "",
                "kind": kind, "link": link_label(kind), "source": "legacy",
                "reason": "", "all": all_copy,
            }

    # 3) 自动：优先内核选路（连 .161 走哪张网卡就用哪张）
    rip = route_ip_for(DEFAULT_ROBOT_IP)
    if _is_g1_ip(rip):
        it = _match_iface(ifs, rip)
        if it:
            return _pack(it, "route")
        return {
            "ok": True, "addr": rip, "name": "", "desc": "", "kind": "unknown",
            "link": "未知", "source": "route", "reason": "", "all": all_copy,
        }

    # 4) 退而求其次：扫描所有在线网卡里 192.168.123.* 的地址
    g1_ifs = [x for x in ifs if _is_g1_ip(x.get("addr"))]
    if g1_ifs:
        g1_ifs.sort(key=lambda x: 0 if x.get("up") else 1)
        return _pack(g1_ifs[0], "scan")

    hint = ""
    if rip:
        hint = f"（当前默认路由走 {rip}，不在 192.168.123.0/24）"
    return _fail("找不到 192.168.123.x 网段的网卡" + hint, "none")


def _strip_tracing(cfg):
    return re.sub(r"<Tracing>.*?</Tracing>", "", cfg or "", flags=re.S)


def _find_wifi_xml(base_dir=None):
    env_cfg = (os.environ.get("G1_DDS_CFG") or "").strip()
    if env_cfg:
        if os.path.isfile(env_cfg):
            return os.path.abspath(env_cfg), "custom"
        return "", "missing_env"
    starts = []
    if base_dir:
        starts.append(os.path.abspath(base_dir))
    starts.append(os.path.dirname(os.path.abspath(__file__)))
    starts.append(os.getcwd())
    seen = set()
    for d in starts:
        cur = d
        for _ in range(5):
            if cur in seen:
                break
            seen.add(cur)
            for rel in (
                os.path.join("config", WIFI_XML_NAME),
                os.path.join("G1_交接包_2026-12-21", "config", WIFI_XML_NAME),
            ):
                p = os.path.join(cur, rel)
                if os.path.isfile(p):
                    return os.path.abspath(p), "wifi"
            parent = os.path.dirname(cur)
            if parent == cur:
                break
            cur = parent
    return "", "not_found"


def _fill_xml(xml, addr):
    cfg = _strip_tracing(xml)
    if not addr:
        return cfg
    for token in ("{{IFACE_ADDR}}", "@IFACE_ADDR@", "$__IF_ADDR__$", "__IFACE_ADDR__"):
        cfg = cfg.replace(token, addr)
    cfg = cfg.replace('name="$__IF_NAME__$"', f'address="{addr}"')
    # 如果给了显式 XML 却既没占位符也没 address=，再兜底一句都不改（交给用户）
    return cfg


def configure_dds(channel, addr, kind="unknown", base_dir=None, mode=None):
    """按当前链路改写 channel.ChannelConfigHasInterface。

    返回 dict：cfg / xml_mode(wifi|custom|wired) / cfg_path / iface_arg / ...
    调用方随后执行 channel.ChannelFactoryInitialize(0, iface_arg)。
    """
    base = _strip_tracing(getattr(channel, "ChannelConfigHasInterface", "") or "")
    req_mode = (mode or os.environ.get("G1_DDS_LINK_MODE") or "auto").strip().lower()
    use_wifi = (req_mode == "wifi") or (req_mode in ("", "auto") and kind == "wifi")

    xml = ""
    xml_mode = "wired"
    cfg_path = ""
    if use_wifi:
        path, tag = _find_wifi_xml(base_dir)
        if path:
            try:
                with open(path, encoding="utf-8") as f:
                    xml = f.read()
                if xml.strip():
                    xml_mode = "wifi" if tag == "wifi" else "custom"
                    cfg_path = path
            except Exception:
                xml = ""
        if not xml and req_mode == "wifi":
            # 用户显式要求 Wi-Fi 配置但文件缺失：仍退回 address= 绑定，并标记出来
            xml_mode = "wired_fallback"

    if not xml:
        xml = base

    cfg = _fill_xml(xml, addr)
    return {
        "ok": bool(cfg),
        "cfg": cfg,
        "xml_mode": xml_mode,
        "cfg_path": cfg_path,
        "iface_arg": "eth0",   # 非 None 即可；地址已在 XML 的 address= 中
        "addr": addr,
        "kind": kind,
        "link": link_label(kind),
        "requested_mode": req_mode,
        "wifi_xml_missing": bool(use_wifi and not cfg_path),
    }


def bind_channel_dds(channel, addr, kind="unknown", domain=0, base_dir=None, mode=None):
    """设置配置并调用 ChannelFactoryInitialize。返回 (ok, msg, info)。"""
    conf = configure_dds(channel, addr, kind=kind, base_dir=base_dir, mode=mode)
    channel.ChannelConfigHasInterface = conf["cfg"]
    try:
        channel.ChannelFactoryInitialize(domain, conf["iface_arg"])
    except Exception as e:  # noqa: BLE001
        return False, f"DDS 初始化失败：{e}", conf
    tag = conf["xml_mode"]
    msg = f"address={addr}（{conf['link']}·{tag}）"
    if conf.get("wifi_xml_missing") and conf["requested_mode"] == "wifi":
        msg += " [警告：未找到 cyclonedds_wifi.xml，已退回有线配置]"
    conf["msg"] = msg
    return True, msg, conf


if __name__ == "__main__":
    # 纯只读诊断：python g1_netcfg.py
    info = resolve_g1_net(force=True)
    print(json.dumps({
        "ok": info["ok"], "addr": info["addr"], "name": info["name"],
        "kind": info["kind"], "link": info["link"], "source": info["source"],
        "reason": info["reason"],
        "interfaces": [{k: i[k] for k in ("name", "addr", "kind", "status", "desc")}
                       for i in info["all"]],
    }, ensure_ascii=False, indent=2))
    if not info["ok"]:
        sys.exit(1)
