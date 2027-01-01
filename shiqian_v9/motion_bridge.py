# -*- coding: utf-8 -*-
r"""
动作模组桥（motion bridge）
============================

为什么单独一个进程：
    主控台便携版的 runtime 是 Python 3.14，没有 numpy / cyclonedds / unitree_sdk2py。
    回放动作模组必须走 DDS，所以这里用 conda g1（Python 3.10）的解释器单跑一个服务，
    主控台只负责拉起它、转发请求、展示状态。

对外接口（默认 127.0.0.1:5012）：
    GET  /health                 存活
    GET  /state                  状态快照：机器人链路 / 当前播放进度 / 动作库列表 / 日志
    GET  /library                动作库列表
    POST /upload?name=xx.g1motion   请求体 = 文件原始字节，落盘到动作库
    POST /play                   {"name": "...", "speed": 0.2, "mode": "arm_sdk"|"lowlevel"}
    POST /stop                   立即停止（并把机器人交还内置控制器）
    POST /delete                 {"name": "..."}
    GET  /curve?name=...         关节曲线（给网页画图用，最多 300 点）

动作文件：.g1motion（zip：meta.json + joints.npy），也支持 .npy / .csv。

安全设计：
    * 只有 ping 通 192.168.123.161 才允许播放
    * 默认 arm_sdk 模式：内部平衡控制器继续跑，只接管 腰+双臂（12~28 关节）
    * lowlevel 模式会释放内置控制器、接管全部 29 关节，必须吊架
    * 任何异常 / 停止：先把增益降 0 再释放模式，不会把机器人留在"僵住"状态

环境变量：
    SHIQIAN_MOTION_HOST / SHIQIAN_MOTION_PORT
    SHIQIAN_MOTION_DIR          动作库目录（默认 ./motions）
    SHIQIAN_DDS_IFACE_ADDR      本机 192.168.123.x 地址（留空自动探测）
    SHIQIAN_DDS_IFACE_NAME      网卡名（留空自动探测）
    SHIQIAN_ROBOT_IP            默认 192.168.123.161
"""

import argparse
import json
import math
import os
import re
import socket
import struct
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
import zipfile
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

# 共享网卡发现 / DDS 绑定（同目录 g1_netcfg.py；有线/Wi-Fi 自动切换，G1_NET_IFACE 可覆盖）
try:
    from g1_netcfg import resolve_g1_net, bind_channel_dds
except ImportError:  # pragma: no cover
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from g1_netcfg import resolve_g1_net, bind_channel_dds

ROBOT_IP = os.environ.get("SHIQIAN_ROBOT_IP", "192.168.123.161")
SENSOR_URL = os.environ.get("SHIQIAN_SENSOR_URL", "http://127.0.0.1:5011").rstrip("/")
POLICY_ROOT = os.environ.get("SHIQIAN_POLICY_ROOT") or os.path.normpath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
POLICY_DIR = os.environ.get("SHIQIAN_POLICY_DIR", "")
ALLOW_POLICY = os.environ.get("SHIQIAN_ALLOW_POLICY", "0") == "1"
HOST = os.environ.get("SHIQIAN_MOTION_HOST", "127.0.0.1")
PORT = int(os.environ.get("SHIQIAN_MOTION_PORT", "5012") or 5012)
MOTION_DIR = os.environ.get(
    "SHIQIAN_MOTION_DIR",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "motions"))

NUM_JOINTS = 29
UPPER_JOINTS = list(range(12, 29))     # WaistYaw .. RightWristYaw
WEIGHT_JOINT = 29                      # arm_sdk 使能权重
CONTROL_DT = 0.002                     # lowlevel 控制周期
ARM_DT = 0.01                          # arm_sdk 控制周期

JOINT_NAMES = [
    "LeftHipPitch", "LeftHipRoll", "LeftHipYaw", "LeftKnee", "LeftAnklePitch", "LeftAnkleRoll",
    "RightHipPitch", "RightHipRoll", "RightHipYaw", "RightKnee", "RightAnklePitch", "RightAnkleRoll",
    "WaistYaw", "WaistRoll", "WaistPitch",
    "LeftShoulderPitch", "LeftShoulderRoll", "LeftShoulderYaw", "LeftElbow",
    "LeftWristRoll", "LeftWristPitch", "LeftWristYaw",
    "RightShoulderPitch", "RightShoulderRoll", "RightShoulderYaw", "RightElbow",
    "RightWristRoll", "RightWristPitch", "RightWristYaw",
]

# 限位（来自官方 g1_29dof.urdf），导入时裁剪，防止下发超限
Q_MIN = np.array([
    -2.53, -0.52, -2.27, -0.09, -0.87, -0.26,
    -2.53, -2.97, -2.27, -0.09, -0.87, -0.26,
    -2.62, -0.52, -1.92,
    -3.09, -1.59, -2.62, -1.05, -1.92, -1.92, -1.92,
    -3.09, -2.25, -2.62, -1.05, -1.92, -1.92, -1.92,
])
Q_MAX = np.array([
    2.88, 2.97, 2.27, 2.36, 0.52, 0.26,
    2.88, 0.52, 2.27, 2.36, 0.52, 0.26,
    2.62, 0.52, 1.92,
    2.67, 1.90, 2.62, 2.09, 1.92, 1.92, 1.92,
    2.67, 1.90, 2.62, 2.09, 1.92, 1.92, 1.92,
])

# 增益（官方低层示例的温和档）
KP_LEG = [60, 60, 60, 100, 40, 40]
KD_LEG = [1, 1, 1, 2, 1, 1]
KP_ARM = 40.0
KD_ARM = 1.0

_logs = deque(maxlen=200)
_lock = threading.RLock()
_session = None          # 当前回放会话（dict）
_dds_ready = {"ok": False, "msg": "未初始化", "iface": ""}
_lowstate = {"msg": None, "ts": 0.0}
_lowstate_thread = None
_ORIG_CHANNEL_CFG = None
# MotionSwitcher 查询在机器人没响应时会卡满 timeout；/state 每 2 秒轮询一次，
# 不能每次都等 2 秒，否则主控台会误判成“动作桥未响应”。这里做短缓存。
_mode_cache = {"ts": 0.0, "name": None}
_arm_list_cache = {"ts": 0.0, "raw": None}
# DDS RPC 客户端进程内单例：每次 new ClientStub 都会新建 DDS Reader/Writer 与监听线程，
# 反复创建会把线程/句柄耗尽，导致 RPC 响应超时（表现为 GetFsmId 读不到 FSM）
_loco_client_cache = None
_msc_client_cache = None
_rpc_client_lock = threading.Lock()
_arm_sdk_pub = None
_arm_sdk_pub_lock = threading.Lock()


def _channel_cfg_without_tracing(cfg):
    """
    unitree_sdk2py 默认配置里的 <Tracing><OutputFile>/tmp/cdds.LOG</OutputFile>
    在 Windows 上打不开，会导致 CycloneDDS Domain 初始化失败。
    动作桥不需要 DDS 调试日志，直接移除 Tracing 段。
    """
    return re.sub(r"<Tracing>.*?</Tracing>", "", cfg or "", flags=re.S)


def log(msg):
    line = f"[{time.strftime('%H:%M:%S')}] {msg}"
    with _lock:
        _logs.append(line)
    print(line, flush=True)


# ======================================================================
# DDS 初始化（中文网卡名 / 任意电脑都能用）
# ======================================================================
def _local_ip_for(robot_ip=ROBOT_IP):
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.5)
        s.connect((robot_ip, 9))
        ip = s.getsockname()[0]
        s.close()
        return ip if ip and not ip.startswith("0.") else ""
    except Exception:  # noqa: BLE001
        return ""


def _iface_alias_for(ip):
    """用 ipconfig 反查这张网卡的别名（中文名也能拿到）。"""
    try:
        out = subprocess.run(["ipconfig"], capture_output=True, text=True,
                             encoding="gbk", errors="replace").stdout
    except Exception:  # noqa: BLE001
        return ""
    alias = None
    for line in out.splitlines():
        s = line.strip()
        if ("adapter" in s.lower() or "适配器" in s) and s.endswith(":"):
            alias = s.rstrip(":").split()[-1]
        elif alias and ip in s and "IPv4" in s:
            return alias
    return ""


def _robot_reachable(timeout_ms=800):
    try:
        r = subprocess.run(["ping", "-n", "1", "-w", str(timeout_ms), ROBOT_IP],
                           capture_output=True, timeout=timeout_ms / 1000 + 2)
        return r.returncode == 0 and b"TTL=" in r.stdout.upper()
    except Exception:  # noqa: BLE001
        return False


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


def init_dds(force=False):
    """绑定到机器人所在网卡（有线/Wi-Fi 自动发现，G1_NET_IFACE 可覆盖）。返回 (ok, msg)。"""
    global _ORIG_CHANNEL_CFG
    with _lock:
        if _dds_ready["ok"] and not force:
            return True, _dds_ready["msg"]
    try:
        from unitree_sdk2py.core import channel
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    except Exception as e:  # noqa: BLE001
        with _lock:
            _dds_ready.update({"ok": False, "msg": f"{type(e).__name__}: {e}", "iface": ""})
        log(f"DDS 导入失败: {e}")
        return False, str(e)

    if _ORIG_CHANNEL_CFG is None:
        _ORIG_CHANNEL_CFG = channel.ChannelConfigHasInterface

    info = resolve_g1_net()
    cfg_addr = os.environ.get("SHIQIAN_DDS_IFACE_ADDR", "").strip()
    if cfg_addr and cfg_addr != info.get("addr") and _is_local_ip(cfg_addr):
        info = dict(info, ok=True, addr=cfg_addr)
    if not info.get("ok") or not info.get("addr"):
        reason = info.get("reason") or "未发现 192.168.123.x 网卡"
        msg = f"找不到 192.168.123.x 网段的网卡（{reason}）"
        with _lock:
            _dds_ready.update({"ok": False, "msg": msg, "iface": ""})
        log(msg)
        return False, msg

    addr = info["addr"]
    ok, msg, conf = bind_channel_dds(
        channel, addr, kind=info.get("kind", "unknown"),
        domain=0, base_dir=os.path.dirname(os.path.abspath(__file__)),
    )
    if ok:
        with _lock:
            _dds_ready.update({
                "ok": True, "msg": msg, "iface": f"address={addr}",
                "addr": addr, "name": info.get("name", ""),
                "kind": info.get("kind", "unknown"), "link": info.get("link", ""),
                "mode": conf.get("xml_mode", ""), "cfg_path": conf.get("cfg_path", ""),
            })
        log(f"DDS 绑定 {msg}")
        return True, msg

    # 绑定失败回退：清掉 Tracing 后按默认网卡再试一次
    try:
        channel.ChannelConfigHasInterface = _channel_cfg_without_tracing(_ORIG_CHANNEL_CFG)
        ChannelFactoryInitialize(0)
        with _lock:
            _dds_ready.update({
                "ok": True, "msg": f"{msg}；已回退默认网卡", "iface": "default",
                "addr": addr, "name": info.get("name", ""),
                "kind": info.get("kind", "unknown"), "link": info.get("link", ""),
                "mode": "fallback", "cfg_path": "",
            })
        log(f"警告：{msg}，已回退默认网卡")
        return True, f"{msg}；已回退默认网卡"
    except Exception as e:  # noqa: BLE001
        with _lock:
            _dds_ready.update({"ok": False, "msg": f"{msg}；回退失败: {e}", "iface": ""})
        log(f"DDS 初始化失败: {msg}；{e}")
        return False, msg


class _ImuSnap:
    __slots__ = ("rpy", "quaternion", "gyroscope")

    def __init__(self, rpy, quaternion, gyroscope):
        self.rpy = rpy
        self.quaternion = quaternion
        self.gyroscope = gyroscope


class _MotorSnap:
    __slots__ = ("q", "dq", "tau")

    def __init__(self, q, dq, tau=0.0):
        self.q = q
        self.dq = dq
        self.tau = tau


class _LowSnap:
    __slots__ = ("imu_state", "motor_state", "mode_machine", "mode_pr", "soc", "lidar_online")

    def __init__(self, imu_state, motor_state, mode_machine=5, mode_pr=0, soc=None, lidar_online=False):
        self.imu_state = imu_state
        self.motor_state = motor_state
        self.mode_machine = mode_machine
        self.mode_pr = mode_pr
        self.soc = soc
        self.lidar_online = lidar_online


def _lowstate_poll_loop():
    """从 sensor_bridge 的 HTTP /state 拉取 lowstate 快照（20 Hz）。

    ★ 不在本进程直接订阅 rt/lowstate：实测同进程存在 1000 Hz 的 DDS lowstate
      订阅时，LocoClient 的 RPC 响应会被挤到超时（GetFsmId 返回 3104），
      且每次 new 订阅者都会残留监听回调。sensor_bridge 已单独订阅并暴露
      /state，这里只做低频 HTTP 轮询，保证 RPC 通道始终畅通。
    """
    url = SENSOR_URL + "/state"
    while True:
        try:
            with urllib.request.urlopen(url, timeout=1.5) as r:
                d = json.load(r)
            imu = d.get("imu") or {}
            link = d.get("link") or {}
            bat = d.get("battery") or {}
            lid = d.get("lidar") or {}
            snap = _LowSnap(
                _ImuSnap(
                    tuple(float(x) for x in (imu.get("rpy") or [0.0, 0.0, 0.0])),
                    tuple(float(x) for x in (imu.get("quat") or [1.0, 0.0, 0.0, 0.0])),
                    tuple(float(x) for x in (imu.get("gyro") or [0.0, 0.0, 0.0])),
                ),
                [_MotorSnap(float(m.get("q", 0.0)), float(m.get("dq", 0.0)), float(m.get("tau", 0.0)))
                 for m in (d.get("motors") or [])],
                int(link.get("mode_machine") or 5),
                int(link.get("mode_pr") or 0),
                bat.get("soc") if bat.get("ok") else None,
                bool(lid.get("online")),
            )
            age_ms = link.get("lowstate_age_ms")
            ts = time.time() - (float(age_ms) / 1000.0 if age_ms is not None else 0.0)
            with _lock:
                _lowstate["msg"] = snap
                _lowstate["ts"] = ts
        except Exception:  # noqa: BLE001
            pass
        time.sleep(0.15)


def ensure_lowstate_sub():
    """启动 lowstate HTTP 快照线程（幂等）。"""
    global _lowstate_thread
    with _lock:
        if _lowstate_thread is not None and _lowstate_thread.is_alive():
            return True
        t = threading.Thread(target=_lowstate_poll_loop, daemon=True, name="lowstate-http")
        _lowstate_thread = t
    t.start()
    log(f"已接入 lowstate 快照（{SENSOR_URL}/state 低频轮询）")
    return True


def _lowstate_age_s():
    with _lock:
        ts = _lowstate["ts"]
    if not ts:
        return None
    return round(max(0.0, time.time() - ts), 3)


def _latest_lowstate(max_age=0.6):
    """读取最新 lowstate 快照；断流超时返回 None。"""
    with _lock:
        ls, ts = _lowstate["msg"], _lowstate["ts"]
    if ls is None or not ts or (time.time() - ts) > float(max_age):
        return None
    return ls


def _get_arm_sdk_pub():
    """进程内复用的 rt/arm_sdk 发布者（避免每次动作/回放泄漏 DDS Writer）。"""
    global _arm_sdk_pub
    with _arm_sdk_pub_lock:
        if _arm_sdk_pub is not None:
            return _arm_sdk_pub
        from unitree_sdk2py.core.channel import ChannelPublisher
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
        pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
        pub.Init()
        _arm_sdk_pub = pub
        return pub


def _get_loco_client(timeout=2.5):
    """进程内复用的 LocoClient（同 nav/safety.py：DDS RPC 客户端不能每次 new）。"""
    global _loco_client_cache
    with _rpc_client_lock:
        if _loco_client_cache is not None:
            try:
                _loco_client_cache.SetTimeout(float(timeout))
            except Exception:  # noqa: BLE001
                pass
            return _loco_client_cache
        from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
        c = LocoClient()
        c.SetTimeout(float(timeout))
        c.Init()
        try:
            c._RegistApi(7007, 0)  # GET_ARM_SDK_STATUS
        except Exception:  # noqa: BLE001
            pass
        _loco_client_cache = c
        return c


def _get_msc_client(timeout=2.0):
    """进程内复用的 MotionSwitcherClient（/state 每 2 秒轮询一次，绝不能每次 new）。"""
    global _msc_client_cache
    with _rpc_client_lock:
        if _msc_client_cache is not None:
            try:
                _msc_client_cache.SetTimeout(float(timeout))
            except Exception:  # noqa: BLE001
                pass
            return _msc_client_cache
        from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import (
            MotionSwitcherClient)
        c = MotionSwitcherClient()
        c.SetTimeout(float(timeout))
        c.Init()
        _msc_client_cache = c
        return c


def _read_fsm_id(timeout=2.5, attempts=2):
    """读取固件 FSM，返回 (fsm_or_None, 诊断信息)。复用 LocoClient，失败自动重试。"""
    diag = ""
    n = max(1, int(attempts))
    for i in range(n):
        try:
            lc = _get_loco_client(timeout=timeout)
            with _rpc_client_lock:
                rc, f_val = lc.GetFsmId()
            if rc == 0 and f_val is not None:
                return int(f_val), ""
            diag = f"rc={rc}, val={f_val!r}"
        except Exception as e:  # noqa: BLE001
            diag = f"{type(e).__name__}: {e}"
        if i + 1 < n:
            time.sleep(0.15)
    return None, diag


def _check_robot_mode(timeout=2.0, cache_seconds=0.0):
    """查询 MotionSwitcherClient 当前模式名，失败返回 None。

    cache_seconds>0 时复用最近一次结果。状态页只关心“大致模式”，
    没必要每 2 秒都去等一次超时。
    """
    if cache_seconds > 0 and (time.time() - _mode_cache["ts"]) < cache_seconds:
        return _mode_cache["name"]
    try:
        msc = _get_msc_client(timeout=timeout)
        _, result = msc.CheckMode()
        if isinstance(result, dict):
            name = result.get("name")
            name = str(name) if name is not None else None
        else:
            name = str(result) if result else None
        _mode_cache.update({"ts": time.time(), "name": name})
        return name
    except Exception:  # noqa: BLE001
        # 失败也缓存，避免页面轮询时反复卡 timeout
        _mode_cache.update({"ts": time.time(), "name": None})
        return None


# ======================================================================
# 动作库
# ======================================================================
def _ensure_dir():
    os.makedirs(MOTION_DIR, exist_ok=True)
    return MOTION_DIR


def _meta_of(path):
    """只读 zip 里的 meta.json，不加载数组，列表刷新很快。"""
    try:
        with zipfile.ZipFile(path) as z:
            meta = json.loads(z.read("meta.json").decode("utf-8"))
        return meta
    except Exception:  # noqa: BLE001
        return {}


def list_library():
    _ensure_dir()
    out = []
    for fn in sorted(os.listdir(MOTION_DIR)):
        if not fn.lower().endswith((".g1motion", ".npy", ".csv")):
            continue
        p = os.path.join(MOTION_DIR, fn)
        meta = _meta_of(p) if fn.lower().endswith(".g1motion") else {}
        try:
            st = os.stat(p)
        except OSError:
            continue
        out.append({
            "name": fn,
            "frames": meta.get("frames"),
            "fps": meta.get("fps"),
            "duration": meta.get("duration"),
            "joints_ok": meta.get("joints") == JOINT_NAMES,
            "note": meta.get("note", ""),
            "source": meta.get("source_bvh", ""),
            "created": meta.get("created", ""),
            "size_kb": round(st.st_size / 1024, 1),
            "mtime": time.strftime("%Y-%m-%d %H:%M", time.localtime(st.st_mtime)),
        })
    return out


def _load_q(name):
    path = os.path.join(MOTION_DIR, os.path.basename(name))
    if not os.path.exists(path):
        raise FileNotFoundError(name)
    low = path.lower()
    if low.endswith(".g1motion"):
        with zipfile.ZipFile(path) as z:
            meta = json.loads(z.read("meta.json").decode("utf-8"))
            with z.open("joints.npy") as f:
                q = np.load(f)
        fps = float(meta.get("fps", 100))
    elif low.endswith(".npy"):
        q, fps = np.load(path), 100.0
    else:  # csv
        data = np.loadtxt(path, delimiter=",", skiprows=1)
        if data.ndim == 1:
            data = data[None, :]
        if data.shape[1] == NUM_JOINTS + 7:
            # rl_sar 策略 CSV：3 列 root 位置 + 4 列 root 四元数 + 29 关节角（60Hz）
            data = data[:, 7:]
            fps = 60.0
        elif data.shape[1] == NUM_JOINTS + 1:
            dt = float(np.median(np.diff(data[:, 0]))) if len(data) > 2 else 0.01
            fps = round(1.0 / dt, 3) if dt > 0 else 100.0
            data = data[:, 1:]
        else:
            fps = 100.0
        q = data
    q = np.asarray(q, dtype=float)
    if q.ndim != 2 or q.shape[1] != NUM_JOINTS:
        raise ValueError(f"关节数不对: {q.shape}")
    q = np.clip(np.nan_to_num(q), Q_MIN, Q_MAX)
    return q, fps


# ======================================================================
# 回放
# ======================================================================
def _speed_adjust(q, factor):
    if abs(factor - 1.0) < 1e-6:
        return q
    n = len(q)
    n_out = max(2, int(round(n / factor)))
    src = np.linspace(0.0, n - 1.0, n_out)
    idx = np.arange(n, dtype=float)
    return np.stack([np.interp(src, idx, q[:, j]) for j in range(q.shape[1])], axis=1)


class Session:
    """一次回放。mode=arm_sdk（默认，安全）或 lowlevel（需吊架）。"""

    def __init__(self, name, q, fps, mode, speed, motion_path=None, policy_dir=None):
        self.name = name
        self.motion_path = motion_path
        self.policy_dir = policy_dir
        self.q = _speed_adjust(q, speed)
        self.fps = fps
        self.mode = mode
        self.speed = speed
        self.stop_flag = threading.Event()
        self.state = "pending"
        self.msg = ""
        self.progress = 0.0
        self.index = 0
        self.frames = len(self.q)
        self.started_at = time.strftime("%Y-%m-%d %H:%M:%S")
        self.error = ""
        self._lock = threading.Lock()

    def snapshot(self):
        return {
            "state": self.state, "msg": self.msg, "progress": round(self.progress, 3),
            "index": self.index, "frames": self.frames, "name": self.name,
            "mode": self.mode, "speed": self.speed, "started": self.started_at,
            "error": self.error,
        }

    # ---- DDS helpers ----
    def _current_q(self, timeout=5.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            ls = _latest_lowstate(0.6)
            if ls is not None:
                return np.array([ls.motor_state[i].q for i in range(NUM_JOINTS)])
            time.sleep(0.05)
        raise TimeoutError("收不到 rt/lowstate（机器人没上电 / 网卡不对）")

    def run(self):
        try:
            if self.mode == "arm_sdk":
                self._run_arm_sdk()
            elif self.mode == "policy":
                self._run_policy()
            else:
                self._run_lowlevel()
            if not self.stop_flag.is_set():
                self.state = "done"
                self.msg = "播放完成，机器人已交还内置控制器"
                log(f"[{self.name}] 播放完成")
        except InterruptedError:
            self.state = "stopped"
            self.msg = "已停止，机器人已交还内置控制器"
            log(f"[{self.name}] 用户停止")
        except Exception as e:  # noqa: BLE001
            self.state = "error"
            self.error = f"{type(e).__name__}: {e}"
            self.msg = self.error
            log(f"[{self.name}] 失败: {self.error}")

    # ---- arm_sdk：内部平衡保持运行，只接管腰+双臂 ----
    def _run_arm_sdk(self):
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.utils.crc import CRC

        self.state = "running"
        self.msg = "接管上半身（内部平衡继续运行）"
        pub = _get_arm_sdk_pub()
        crc = CRC()
        cmd = unitree_hg_msg_dds__LowCmd_()

        q_cur = self._current_q()

        def send(q_target, weight, blend):
            ls = _latest_lowstate(0.6)
            for j in UPPER_JOINTS:
                cur = ls.motor_state[j].q if ls else 0.0
                cmd.motor_cmd[j].tau = 0.0
                cmd.motor_cmd[j].q = (1.0 - blend) * cur + blend * float(q_target[j])
                cmd.motor_cmd[j].dq = 0.0
                cmd.motor_cmd[j].kp = KP_ARM
                cmd.motor_cmd[j].kd = KD_ARM
            cmd.motor_cmd[WEIGHT_JOINT].q = float(np.clip(weight, 0.0, 1.0))
            cmd.crc = crc.Crc(cmd)
            pub.Write(cmd)

        def phase(duration, fn, tag=""):
            steps = max(1, int(duration / ARM_DT))
            for k in range(steps):
                if self.stop_flag.is_set():
                    raise InterruptedError("stopped by user")
                fn((k + 1) / steps)
                time.sleep(ARM_DT)
            if tag:
                self.msg = tag

        q_start = self.q[0]

        def release_arm():
            """异常时把 arm_sdk 权重迅速降到 0，上半身交还机器人。"""
            try:
                self.msg = "正在安全退出：释放上半身 ..."
                steps = max(1, int(1.0 / ARM_DT))
                for k in range(steps):
                    send(q_cur, weight=1.0 - (k + 1) / steps, blend=0.0)
                    time.sleep(ARM_DT)
                log(f"[{self.name}] 上半身已安全释放")
            except Exception as e:  # noqa: BLE001
                log(f"[{self.name}] 释放上半身失败: {e}")

        try:
            phase(2.0, lambda a: send(q_start, weight=a, blend=a), "接管上半身 ...")

            n = len(self.q)
            interp = max(1, int((1.0 / self.fps) / ARM_DT))
            for f in range(n - 1):
                if self.stop_flag.is_set():
                    raise InterruptedError("stopped by user")
                qa, qb = self.q[f], self.q[f + 1]
                for k in range(interp):
                    a = (k + 1) / interp
                    send(qa * (1 - a) + qb * a, weight=1.0, blend=1.0)
                    time.sleep(ARM_DT)
                self.index = f
                self.progress = f / max(1, n - 1)
                if f % max(1, int(self.fps)) == 0:
                    self.msg = f"回放中 {f}/{n}"

            self.msg = "回到原位并释放"
            phase(2.0, lambda a: send(q_start, weight=1.0, blend=1.0 - a))
            phase(1.0, lambda a: send(q_start, weight=1.0 - a, blend=0.0))
            self.msg = "上半身已交还机器人"
        except BaseException:
            release_arm()
            raise


    # ---- policy：RL 策略闭环跟踪（唯一"自己会站"的模式）----
    def _run_policy(self):
        if not ALLOW_POLICY:
            raise RuntimeError("策略模式未启用：在 config.yaml 里把 motion.allow_policy 设为 true")
        if not self.motion_path or not self.motion_path.lower().endswith(".csv"):
            raise RuntimeError("策略模式只支持 36 列 60Hz 的 rl_sar CSV（.g1motion 没有 root 轨迹）")

        if POLICY_ROOT not in sys.path:
            sys.path.insert(0, POLICY_ROOT)
        from pipeline import policy_runner as PR

        from unitree_sdk2py.core.channel import ChannelPublisher
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
        from unitree_sdk2py.utils.crc import CRC

        pdir = self.policy_dir or POLICY_DIR or PR.POLICY_DIR
        cfg = PR.PolicyConfig(pdir)
        motion = PR.MotionRef(self.motion_path, fps=50.0)
        pol = PR.Policy(cfg)
        log(f"[policy] {os.path.basename(pdir)} 跟踪 {os.path.basename(self.motion_path)} "
            f"({motion.n} 帧 / {motion.duration:.1f}s)")

        self.state = "releasing"
        self.msg = "释放内置运动模式 ..."
        msc = _get_msc_client(timeout=5.0)
        _, result = msc.CheckMode()
        guard = 0
        while result.get("name"):
            msc.ReleaseMode()
            time.sleep(0.5)
            _, result = msc.CheckMode()
            guard += 1
            if guard > 10:
                raise RuntimeError("无法释放内置运动模式（先在遥控器里退出运控）")

        pub = ChannelPublisher("rt/lowcmd", LowCmd_)
        pub.Init()
        crc = CRC()
        q0 = self._current_q()

        kp_sdk = cfg.to_sdk(cfg.kp)
        kd_sdk = cfg.to_sdk(cfg.kd)
        d0 = cfg.to_sdk(cfg.default)

        def send(q_target):
            cmd = unitree_hg_msg_dds__LowCmd_()
            cmd.mode_pr = 0
            ls = _latest_lowstate(0.6)
            cmd.mode_machine = ls.mode_machine if ls else 5
            for j in range(NUM_JOINTS):
                cmd.motor_cmd[j].mode = 1
                cmd.motor_cmd[j].q = float(q_target[j])
                cmd.motor_cmd[j].dq = 0.0
                cmd.motor_cmd[j].tau = 0.0
                cmd.motor_cmd[j].kp = float(kp_sdk[j])
                cmd.motor_cmd[j].kd = float(kd_sdk[j])
            cmd.crc = crc.Crc(cmd)
            pub.Write(cmd)

        # 1) 先缓慢站到 default 姿态（2s），再进策略
        self.msg = "站到初始姿态 (2s) ..."
        steps = int(2.0 / CONTROL_DT)
        for k in range(steps):
            if self.stop_flag.is_set():
                raise InterruptedError("stopped by user")
            a = (k + 1) / steps
            send(q0 * (1 - a) + d0 * a)
            time.sleep(CONTROL_DT)

        ls = _latest_lowstate(0.6)
        base_quat = (list(ls.imu_state.quaternion) if ls else [1, 0, 0, 0])
        builder = PR.ObsBuilder(cfg, motion)
        builder.reset(base_quat, d0)

        self.state = "running"
        self.msg = "策略闭环运行中"
        every = max(1, int(round(1.0 / 50.0 / CONTROL_DT)))
        target = d0.copy()
        n_policy = 0
        while n_policy < int(motion.duration * 50) and not self.stop_flag.is_set():
            for _ in range(every):
                if self.stop_flag.is_set():
                    break
                send(target)
                time.sleep(CONTROL_DT)
            ls = _latest_lowstate(0.6)
            if ls is None:
                continue
            q_sdk = np.array([ls.motor_state[j].q for j in range(NUM_JOINTS)])
            dq_sdk = np.array([ls.motor_state[j].dq for j in range(NUM_JOINTS)])
            quat = list(ls.imu_state.quaternion)
            gyro = list(ls.imu_state.gyroscope)
            obs = builder.build(quat, gyro, q_sdk, dq_sdk)
            act = pol.act(obs)
            builder.prev_action = act
            builder.advance(every * CONTROL_DT)
            target = cfg.to_sdk(cfg.default + cfg.scale * act)
            n_policy += 1
            self.progress = min(1.0, n_policy / max(1, int(motion.duration * 50)))
            if n_policy % 50 == 0:
                self.msg = f"策略运行 {n_policy/50:.1f}s"

        # 收尾：降增益 + 交还
        self.msg = "交还控制器 ..."
        for _ in range(int(0.5 / CONTROL_DT)):
            send(target)
            time.sleep(CONTROL_DT)
        cmd = unitree_hg_msg_dds__LowCmd_()
        ls = _latest_lowstate(0.6)
        cmd.mode_machine = ls.mode_machine if ls else 5
        for j in range(NUM_JOINTS):
            cmd.motor_cmd[j].mode = 1
            cmd.motor_cmd[j].q = float(target[j])
            cmd.motor_cmd[j].kp = 0.0
            cmd.motor_cmd[j].kd = 3.0
        cmd.crc = crc.Crc(cmd)
        pub.Write(cmd)
        time.sleep(0.1)
        msc.ReleaseMode()
        self.msg = "已释放，机器人回到普通模式"

    # ---- lowlevel：释放内置平衡，接管 29 关节（必须吊架）----
    def _run_lowlevel(self):
        from unitree_sdk2py.core.channel import ChannelPublisher
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
        from unitree_sdk2py.utils.crc import CRC

        self.state = "releasing"
        self.msg = "释放内置运动模式 ..."
        msc = _get_msc_client(timeout=5.0)
        status, result = msc.CheckMode()
        guard = 0
        while result.get("name"):
            msc.ReleaseMode()
            time.sleep(0.5)
            status, result = msc.CheckMode()
            guard += 1
            if guard > 10:
                raise RuntimeError("无法释放内置运动模式（遥控器里退出运控后再试）")

        pub = ChannelPublisher("rt/lowcmd", LowCmd_)
        pub.Init()
        crc = CRC()
        kp = np.array(KP_LEG + KP_LEG + [KP_ARM] * 3 + [KP_ARM] * 14, dtype=float)
        kd = np.array(KD_LEG + KD_LEG + [KD_ARM] * 3 + [KD_ARM] * 14, dtype=float)

        q0 = self._current_q()
        self.state = "running"

        def send(q_target, scale=1.0):
            cmd = unitree_hg_msg_dds__LowCmd_()
            cmd.mode_pr = 0
            ls = _latest_lowstate(0.6)
            cmd.mode_machine = ls.mode_machine if ls else 5
            for i in range(NUM_JOINTS):
                cmd.motor_cmd[i].mode = 1
                cmd.motor_cmd[i].q = float(q_target[i])
                cmd.motor_cmd[i].dq = 0.0
                cmd.motor_cmd[i].tau = 0.0
                cmd.motor_cmd[i].kp = float(kp[i]) * scale
                cmd.motor_cmd[i].kd = float(kd[i]) * scale
            cmd.crc = crc.Crc(cmd)
            pub.Write(cmd)

        def safe_release(q_hold):
            """异常/中断时先把增益降到 0 再把模式交还，绝不把机器人留在僵住状态。"""
            try:
                self.msg = "正在安全退出：降增益并交还控制器 ..."
                for _ in range(max(1, int(0.4 / CONTROL_DT))):
                    send(q_hold, scale=0.0)
                    time.sleep(CONTROL_DT)
                time.sleep(0.1)
                msc.ReleaseMode()
                log(f"[{self.name}] 已安全释放（低层模式退出）")
            except Exception as e:  # noqa: BLE001
                log(f"[{self.name}] 安全释放失败: {e}")

        q_hold = q0
        try:
            self.msg = "缓慢贴近动作首帧 (3s)"
            steps = int(3.0 / CONTROL_DT)
            for k in range(steps):
                if self.stop_flag.is_set():
                    raise InterruptedError("stopped by user")
                a = (k + 1) / steps
                q_hold = q0 * (1 - a) + self.q[0] * a
                send(q_hold)
                time.sleep(CONTROL_DT)

            n = len(self.q)
            interp = max(1, int((1.0 / self.fps) / CONTROL_DT))
            for f in range(n - 1):
                if self.stop_flag.is_set():
                    raise InterruptedError("stopped by user")
                qa, qb = self.q[f], self.q[f + 1]
                for k in range(interp):
                    a = (k + 1) / interp
                    q_hold = qa * (1 - a) + qb * a
                    send(q_hold)
                    time.sleep(CONTROL_DT)
                self.index = f
                self.progress = f / max(1, n - 1)
                if f % max(1, int(self.fps)) == 0:
                    self.msg = f"回放中 {f}/{n}"

            self.msg = "保持末帧 0.5s ..."
            for _ in range(int(0.5 / CONTROL_DT)):
                q_hold = self.q[-1]
                send(q_hold)
                time.sleep(CONTROL_DT)
            send(self.q[-1], scale=0.0)
            time.sleep(0.1)
            msc.ReleaseMode()
            self.msg = "已释放，机器人回到普通模式"
        except BaseException:
            safe_release(q_hold)
            raise


def start_play(name, speed=0.2, mode="arm_sdk"):
    if mode not in ("arm_sdk", "lowlevel", "policy"):
        return False, f"未知回放模式: {mode}"
    global _session
    with _lock:
        if _session is not None and _session.state in ("pending", "releasing", "running"):
            return False, "已经在播放中，先停止"
    if not _robot_reachable():
        return False, f"未就绪：ping 不通 {ROBOT_IP}（机器人没上电 / 网线 / IP 不对）"
    if not _dds_ready["ok"]:
        ok, msg = init_dds(force=True)
    else:
        ok, msg = True, _dds_ready["msg"]
    if not ok:
        return False, f"未就绪：DDS 初始化失败（{msg}）"
    ensure_lowstate_sub()
    age = _lowstate_age_s()
    if age is None or age >= 2.0:
        return False, "未就绪：未收到机器人 lowstate（请确认机器人已上电、网线插好且传感器桥在运行）"
    if mode == "arm_sdk":
        reported_mode = _check_robot_mode(timeout=2.0)
        log(f"arm_sdk 预检：当前机器人模式={reported_mode!r}（仅记录不拦截）")
    try:
        q, fps = _load_q(name)
    except Exception as e:  # noqa: BLE001
        return False, f"读取动作失败: {e}"
    sess = Session(name, q, fps, mode, float(speed),
                   motion_path=os.path.join(MOTION_DIR, os.path.basename(name)),
                   policy_dir=POLICY_DIR or None)
    with _lock:
        _session = sess
    threading.Thread(target=sess.run, daemon=True, name="motion-play").start()
    log(f"开始播放 {name} | {len(q)} 帧 @ {fps:g}Hz | 速度 {speed}x | 模式 {mode}")
    if mode == "arm_sdk":
        return True, "已开始（仅驱动上半身：腰与双臂，腿部不驱动 / upper body only: waist and arms; legs are not driven）"
    return True, "已开始"


def stop_play():
    with _lock:
        sess = _session
    if sess is None:
        return False, "当前没有在播放"
    sess.stop_flag.set()
    return True, "已发送停止"


# ======================================================================
# 2026-12-21 新增：FSM=200 轻柔上肢动作（rt/arm_sdk）+ 固件内置动作（7106/7108）
# ======================================================================
GENTLE_ACTIONS = {
    "A": {"name": "右臂温柔挥手", "fsm": "200/802 等平衡站立态均可用", "max_deg": 26.4},
    "B": {"name": "双臂温和展开欢迎", "fsm": "200/802 等平衡站立态均可用", "max_deg": 23.0},
    "C": {"name": "右手温和抚胸致谢", "fsm": "200/802 等平衡站立态均可用", "max_deg": 26.4},
}
GENTLE_KP = 35.0
GENTLE_KD = 1.5
GENTLE_MAX_TILT_DEG = 15.0
PRESET_VALID_FSMS = (500, 501, 801)
# 2026-12-21 实机 G1ArmActionClient.GetActionList() 全量采集的宇树官方动作库（23 标准 + 4 长表演）
UNITREE_PRESET_CATALOG = [
    {"id": 25, "name": "wave_under_head", "label": "挥手打招呼", "group": "常用接待"},
    {"id": 26, "name": "wave_above_head", "label": "高举挥手", "group": "常用接待"},
    {"id": 27, "name": "shake_hand", "label": "握手", "group": "常用接待"},
    {"id": 18, "name": "high_five", "label": "击掌", "group": "常用接待"},
    {"id": 19, "name": "hug", "label": "拥抱", "group": "常用接待"},
    {"id": 20, "name": "make_heart_with_both_hands", "label": "双手比心", "group": "常用接待"},
    {"id": 21, "name": "make_heart_with_right_hand", "label": "右手比心", "group": "常用接待"},
    {"id": 33, "name": "right_hand_on_heart", "label": "右手抚胸致谢", "group": "常用接待"},
    {"id": 11, "name": "blow_kiss_with_both_hands", "label": "双手飞吻", "group": "互动趣味"},
    {"id": 12, "name": "blow_kiss_with_left_hand", "label": "左手飞吻", "group": "互动趣味"},
    {"id": 13, "name": "blow_kiss_with_right_hand", "label": "右手飞吻", "group": "互动趣味"},
    {"id": 24, "name": "ultraman_ray", "label": "奥特曼光线", "group": "互动趣味"},
    {"id": 15, "name": "both_hands_up", "label": "双手举高", "group": "互动趣味"},
    {"id": 23, "name": "right_hand_up", "label": "举右手", "group": "互动趣味"},
    {"id": 34, "name": "both_hands_up_deviate_right", "label": "双手向右上举", "group": "互动趣味"},
    {"id": 1, "name": "turn_back_wave", "label": "回头挥手", "group": "互动趣味"},
    {"id": 17, "name": "clamp", "label": "双手夹持", "group": "互动趣味"},
    {"id": 22, "name": "refuse", "label": "摆手拒绝", "group": "互动趣味"},
    {"id": 36, "name": "forward_push", "label": "双手前推", "group": "互动趣味"},
    {"id": 28, "name": "box_left_hand_win", "label": "拳击左手胜", "group": "互动趣味"},
    {"id": 29, "name": "box_right_hand_win", "label": "拳击右手胜", "group": "互动趣味"},
    {"id": 30, "name": "box_both_hand_win", "label": "拳击双手胜", "group": "互动趣味"},
    {"id": 99, "name": "release_arm", "label": "释放双臂归位", "group": "复位"},
]
UNITREE_CUSTOM_CATALOG = [
    {"name": "Throw_money", "label": "撒钱舞", "time": 8.1},
    {"name": "Spin_discs", "label": "打碟舞", "time": 6.9},
    {"name": "Scratch_head", "label": "挠头卖萌", "time": 8.1},
    {"name": "Waist_Drum_Dance", "label": "腰鼓舞", "time": 9.5},
]
_gentle_lock = threading.Lock()
_gentle_busy = False
_gentle_stop = threading.Event()
_dance_stop = threading.Event()
_dance_state = {"active": False, "id": "", "label": "", "dry": False, "started_at": 0.0,
                "loop": False, "sequence": [], "cycle": 0, "max_seconds": 0.0}
_arm_client_cache = None

# ======================================================================
# 2026-12-22 新增：FSM=200/802 全身手脚联动舞蹈（LocoClient 腿部步法 + rt/arm_sdk 上肢）
#   说明：宇树官方 G1 固件 DDS 没有内置「全身腿部跳舞」RPC（7106/7108 仅上半身）；
#   在走跑平衡态（FSM ∉ {0,1,2,3,4}）下，将下肢步法交由原厂 RL 平衡控制器
#   （LocoClient.SetVelocity，绝不碰 rt/lowcmd 腿部力矩，绝不发 Damp），
#   同步通过 rt/arm_sdk 叠加腰+双臂编舞，实现安全可控的全身手脚联动舞蹈。
# ======================================================================
DANCE_NO_SPEED_FSMS = (0, 1, 2, 3, 4)
DANCE_MAX_VX = 0.12
DANCE_MAX_VY = 0.12
DANCE_MAX_OMEGA = 0.35
DANCE_RAMP_V = 0.14      # 线速度软启停斜坡 m/s^2（消除阶跃跺脚声）
DANCE_RAMP_W = 0.38      # 角速度软启停斜坡 rad/s^2
DANCE_SWING_HEIGHT = 0.06  # 宇树官方默认抬脚高度 0.06m（与固件出厂标准完全同步）
DANCE_MAX_TILT_DEG = 14.0
DANCE_INIT_MAX_TILT_DEG = 12.0
# 全身舞蹈整体幅度倍率：腿部位移/转速与上肢各关节摆幅统一按此比例缩小，动作更小更稳
DANCE_AMP_SCALE = 0.5
# 纯双臂大幅度配乐手势开关（2026-12-28 用户要求：音乐只做大幅度手势，不动腿、不扭腰）
DANCE_ARM_ONLY = True
ARM_ONLY_ALLOWED_FSMS = (200, 500, 501, 801, 802)
DANCE_ARM_AMP_SCALE = 1.0
DANCE_LOCK_WAIST = True
WAIST_JOINTS = (12, 13, 14)
# 分关节刚度/阻尼：腰部高刚度稳住上身不前倾，大臂/肘清晰到位，手腕适中防抖
DANCE_WAIST_KP = 220.0
DANCE_WAIST_KD = 6.0
DANCE_ARM_KP = 55.0
DANCE_ARM_KD = 1.8
DANCE_WRIST_KP = 35.0
DANCE_WRIST_KD = 1.2

WHOLEBODY_DANCES = [
    {
        "id": "step_calib",
        "label": "轻步法校准（原地慢转）",
        "icon": "🦶",
        "duration": 4.6,
        "radius_m": 0.12,
        "desc": "软斜坡轻柔左转→右转回正（±0.20 rad/s）+ 挥手，先确认轻落脚与网线余量",
        "arm_key": "fw:25",
        "leg_segments": [
            (0.6, 0.0, 0.0, 0.0),
            (1.5, 0.0, 0.0, 0.20),
            (1.5, 0.0, 0.0, -0.20),
            (1.0, 0.0, 0.0, 0.0),
        ],
    },
    {
        "id": "sway_groove",
        "label": "阳光展翅·双挥手比心",
        "icon": "🙌",
        "duration": 10.5,
        "radius_m": 0.0,
        "desc": "聚胸→展翅→双高挥手(3拍)→双手比心脉动(2拍)，不动腿、高刚度锁腰稳重心",
        "arm_key": "fwc:Music_Sunburst",
        "leg_segments": [
            (0.8, 0.0, 0.0, 0.0),
            (1.5, 0.0, 0.09, 0.18),
            (1.5, 0.0, -0.09, -0.18),
            (1.5, 0.0, 0.09, -0.18),
            (1.5, 0.0, -0.09, 0.18),
            (1.6, 0.0, 0.0, 0.0),
        ],
    },
    {
        "id": "spin_welcome",
        "label": "交响指挥·左右画波浪",
        "icon": "💃",
        "duration": 11.7,
        "radius_m": 0.0,
        "desc": "右高左低→左高右低交替指挥→双臂波浪弧→高举渐强，不动腿、高刚度锁腰稳重心",
        "arm_key": "fwc:Music_Conductor",
        "leg_segments": [
            (0.8, 0.0, 0.0, 0.0),
            (2.0, 0.0, 0.0, 0.28),
            (3.6, 0.0, 0.0, -0.28),
            (1.6, 0.0, 0.0, 0.28),
            (0.8, 0.0, 0.0, 0.0),
        ],
    },
    {
        "id": "tango_step",
        "label": "节奏拍手·加油欢呼",
        "icon": "🎵",
        "duration": 11.2,
        "radius_m": 0.0,
        "desc": "胸前拍手(4拍)→左右交替加油→V字欢呼波浪，不动腿、高刚度锁腰稳重心",
        "arm_key": "fwc:Music_Clap_Cheer",
        "leg_segments": [
            (0.8, 0.0, 0.0, 0.0),
            (1.5, 0.09, 0.0, 0.0),
            (1.5, 0.0, 0.08, 0.15),
            (1.5, -0.09, 0.0, 0.0),
            (1.5, 0.0, -0.08, -0.15),
            (1.8, 0.0, 0.0, 0.0),
        ],
    },
    {
        "id": "waist_drum_full",
        "label": "温暖拥抱·飞吻致谢",
        "icon": "✨",
        "duration": 12.3,
        "radius_m": 0.0,
        "desc": "大张开→温暖环抱→双飞吻挥散→抚胸致谢，不动腿、高刚度锁腰稳重心",
        "arm_key": "fwc:Music_Embrace_Salute",
        "leg_segments": [
            (0.8, 0.0, 0.0, 0.0),
            (1.7, 0.0, 0.08, 0.26),
            (1.7, 0.0, -0.08, -0.26),
            (1.7, 0.0, -0.08, -0.26),
            (1.7, 0.0, 0.08, 0.26),
            (1.8, 0.0, 0.0, 0.0),
        ],
    },
]
_WHOLEBODY_MAP = {d["id"]: d for d in WHOLEBODY_DANCES}


def _smooth_cos(a: float) -> float:
    a = max(0.0, min(1.0, float(a)))
    return 0.5 - 0.5 * math.cos(math.pi * a)


def _dance_leg_profile_at(segments, t, scale=1.0):
    """按时间 t（秒，纯函数注入）求腿部速度目标 (vx, vy, omega)。

    斜坡以段边界为中心对称展开（边界两侧各占 Δv/(2·rate)）：
    每段过渡的积分与无斜坡分段常量严格相等，净积分为 0 的舞步
    （如 ±ω 等时回转）不会残留单向 yaw 偏差。
    """
    segs = []
    for d, vx, vy, om in segments:
        segs.append((
            max(0.0, float(d)),
            max(-DANCE_MAX_VX, min(DANCE_MAX_VX, float(vx) * scale)),
            max(-DANCE_MAX_VY, min(DANCE_MAX_VY, float(vy) * scale)),
            max(-DANCE_MAX_OMEGA, min(DANCE_MAX_OMEGA, float(om) * scale)),
        ))
    if not segs:
        return 0.0, 0.0, 0.0
    bounds = [0.0]
    for d, _, _, _ in segs:
        bounds.append(bounds[-1] + d)
    t = max(0.0, min(float(t), bounds[-1]))
    i = 0
    for k in range(1, len(segs)):
        if t >= bounds[k]:
            i = k
    vals = [(s[1], s[2], s[3]) for s in segs]
    rates = (DANCE_RAMP_V, DANCE_RAMP_V, DANCE_RAMP_W)
    out = list(vals[i])
    for k in range(1, len(segs)):
        for ci in range(3):
            a, b = vals[k - 1][ci], vals[k][ci]
            delta = b - a
            if abs(delta) < 1e-9:
                continue
            h = abs(delta) / (2.0 * rates[ci])
            if h <= 1e-9:
                continue
            dtb = t - bounds[k]
            if -h <= dtb <= h:
                out[ci] = (a + b) / 2.0 + delta * dtb / (2.0 * h)
    return out[0], out[1], out[2]


def _build_gentle_pose(q0: np.ndarray, action_id: str):
    """基于实时初始角度 q0 构建轻柔目标姿态与微摆函数（最大单关节变化 <= 27.5°）。"""
    qt = q0.copy()
    aid = str(action_id or "A").strip().upper()
    if aid == "A":
        qt[22] = q0[22] - 0.46
        qt[23] = q0[23] - 0.14
        qt[25] = q0[25] - 0.42
        def osc(a):
            q = qt.copy()
            s = math.sin(2.0 * math.pi * 2.0 * a) * math.sin(math.pi * a)
            q[24] = qt[24] + 0.16 * s
            q[26] = qt[26] + 0.22 * s
            return q
        return np.clip(qt, Q_MIN, Q_MAX), osc
    if aid == "B":
        qt[15] = q0[15] - 0.40
        qt[16] = q0[16] + 0.22
        qt[18] = q0[18] - 0.28
        qt[22] = q0[22] - 0.40
        qt[23] = q0[23] - 0.22
        qt[25] = q0[25] - 0.28
        def osc(a):
            q = qt.copy()
            s = math.sin(math.pi * a)
            q[16] = qt[16] + 0.06 * s
            q[23] = qt[23] - 0.06 * s
            return q
        return np.clip(qt, Q_MIN, Q_MAX), osc
    # C: 右手温和抚胸致谢
    qt[22] = q0[22] - 0.44
    qt[23] = q0[23] - 0.05
    qt[24] = q0[24] + 0.26
    qt[25] = q0[25] - 0.46
    def osc(a):
        q = qt.copy()
        s = math.sin(math.pi * a)
        q[22] = qt[22] - 0.04 * s
        return q
    return np.clip(qt, Q_MIN, Q_MAX), osc


# ----------------------------------------------------------------------
# FSM=200 本地等效上肢动作（rt/arm_sdk）
#   宇树固件内置动作 7106/7108 硬性要求 FSM∈(500, 501, 801)，本机实测只能到 FSM=200；
#   在走跑态下点击内置动作按钮时自动改用这里定义的等效上肢轨迹（只动 12~28 关节，
#   腿脚零指令、绝不 Damp，沿用倾角 >15° 自动中止 + 平滑交还的保护）。
#   增量语义（相对实时站立 q0）：
#     up     肩 pitch 抬起量（正=向前抬高）            左15 / 右22
#     out    肩 roll 外展量（正=向外张开）              左16 / 右23（镜像）
#     inward 肩 yaw 内收量（正=向胸前收）               左17 / 右24（镜像）
#     elbow  肘增量（正=弯曲，负=伸直；站立 q0≈0.98）   左18 / 右25
#     wr/wp/wy 腕 roll / pitch / yaw 增量               左19-21 / 右26-28
#   每个 step = (move_sec, 增量字典, hold_sec, 微摆 {关节: (幅值rad, 周期数, 初相°)}|None)
# ----------------------------------------------------------------------
LOCAL_JOINT_LIMITS = {
    12: 0.22, 13: 0.10, 14: 0.10,
    15: 2.35, 16: 1.20, 17: 0.62, 18: 0.95, 19: 1.20, 20: 0.90, 21: 0.90,
    22: 2.35, 23: 1.20, 24: 0.62, 25: 0.95, 26: 1.20, 27: 0.90, 28: 0.90,
}


def _arm_delta(side, up=0.0, out=0.0, inward=0.0, elbow=0.0, wr=0.0, wp=0.0, wy=0.0):
    up = -abs(float(up))
    out = abs(float(out))
    inward = abs(float(inward))
    if side == "L":
        return {15: up, 16: out, 17: -inward, 18: elbow, 19: wr, 20: wp, 21: wy}
    return {22: up, 23: -out, 24: inward, 25: elbow, 26: wr, 27: wp, 28: wy}


def _build_local_gestures():
    L = lambda **kw: _arm_delta("L", **kw)

    def R(**kw):
        return _arm_delta("R", **kw)

    def both(**kw):
        d = L(**kw)
        d.update(R(**kw))
        return d

    g = {}
    # ---------------- 22 个标准动作（99 释放归位仍走固件 release） ----------------
    g["fw:25"] = {"label": "挥手打招呼", "steps": [
        (1.4, R(up=0.95, out=0.12, elbow=-0.42, wy=0.10), 2.4,
         {24: (0.26, 2.5, 0), 26: (0.18, 3.0, 0)}),
    ]}
    g["fw:26"] = {"label": "高举挥手", "steps": [
        (2.0, R(up=2.05, out=0.22, elbow=-0.72, wr=-0.25), 2.6,
         {24: (0.28, 2.5, 0), 26: (0.22, 3.0, 0)}),
    ]}
    g["fw:27"] = {"label": "握手", "steps": [
        (1.3, R(up=1.00, out=0.05, inward=0.05, elbow=-0.60, wr=-0.35, wp=-0.15), 2.2,
         {22: (0.10, 2.0, 0), 25: (0.08, 2.0, 0)}),
    ]}
    g["fw:18"] = {"label": "击掌", "steps": [
        (1.4, both(up=1.05, out=0.10, inward=0.14, elbow=-0.68, wp=-0.15), 2.0,
         {17: (0.12, 3.0, 0), 24: (-0.12, 3.0, 0)}),
    ]}
    g["fw:19"] = {"label": "拥抱", "steps": [
        (1.5, both(up=0.90, out=0.68, elbow=-0.42), 0.8, None),
        (1.3, both(up=0.85, out=0.22, inward=0.22, elbow=-0.18), 1.4,
         {18: (0.08, 2.0, 0), 25: (0.08, 2.0, 0)}),
    ]}
    g["fw:20"] = {"label": "双手比心", "steps": [
        (1.4, both(up=0.95, out=0.18, inward=0.46, elbow=-0.42, wr=-0.12, wp=-0.32), 2.0,
         {19: (0.10, 1.5, 0), 26: (0.10, 1.5, 180)}),
    ]}
    g["fw:21"] = {"label": "右手比心", "steps": [
        (1.4, R(up=1.05, out=0.10, inward=0.44, elbow=-0.50, wr=-0.35, wp=-0.30), 2.2,
         {28: (0.20, 2.0, 0)}),
    ]}
    g["fw:33"] = {"label": "右手抚胸致谢", "steps": [
        (1.3, R(up=0.62, out=0.05, inward=0.30, elbow=-0.42, wr=-0.20), 2.4,
         {22: (0.05, 1.0, 0)}),
    ]}
    g["fw:11"] = {"label": "双手飞吻", "steps": [
        (1.4, both(up=1.10, out=0.05, inward=0.50, elbow=-0.50, wr=-0.10, wp=-0.30), 0.7, None),
        (1.0, both(up=1.15, out=0.42, inward=0.05, elbow=-0.85, wr=0.10, wp=0.15), 1.0,
         {21: (0.22, 2.0, 0), 28: (0.22, 2.0, 0)}),
    ]}
    g["fw:12"] = {"label": "左手飞吻", "steps": [
        (1.3, L(up=1.10, out=0.05, inward=0.48, elbow=-0.50, wr=-0.10, wp=-0.30), 0.7, None),
        (0.9, L(up=1.15, out=0.42, inward=0.05, elbow=-0.85, wr=0.10, wp=0.15), 1.0,
         {21: (0.24, 2.0, 0)}),
    ]}
    g["fw:13"] = {"label": "右手飞吻", "steps": [
        (1.3, R(up=1.10, out=0.05, inward=0.48, elbow=-0.50, wr=-0.10, wp=-0.30), 0.7, None),
        (0.9, R(up=1.15, out=0.42, inward=0.05, elbow=-0.85, wr=0.10, wp=0.15), 1.0,
         {28: (0.24, 2.0, 0)}),
    ]}
    _cross = both(up=0.85, inward=0.50, elbow=-0.20, wp=-0.20)
    _shoot = L(up=0.72, inward=0.48, elbow=-0.25)
    _shoot.update(R(up=1.42, out=0.15, inward=0.12, elbow=-0.88, wp=-0.20))
    g["fw:24"] = {"label": "奥特曼光线", "steps": [
        (1.4, _cross, 0.9, None),
        (1.0, _shoot, 1.6, {22: (0.06, 2.0, 0), 25: (0.05, 2.0, 0)}),
    ]}
    g["fw:15"] = {"label": "双手举高", "steps": [
        (1.8, both(up=2.05, out=0.25, elbow=-0.72), 2.0,
         {16: (0.10, 1.5, 0), 23: (-0.10, 1.5, 0)}),
    ]}
    g["fw:23"] = {"label": "举右手", "steps": [
        (1.8, R(up=2.05, out=0.24, elbow=-0.72), 2.0, {23: (0.08, 1.5, 0)}),
    ]}
    _up_right = L(up=1.65, out=0.15, inward=0.45, elbow=-0.60)
    _up_right.update(R(up=2.00, out=0.30, elbow=-0.60))
    g["fw:34"] = {"label": "双手向右上举", "steps": [
        (1.8, _up_right, 2.0, {16: (0.08, 1.5, 0), 23: (0.08, 1.5, 0)}),
    ]}
    _turn = R(up=0.95, out=0.12, elbow=-0.42, wy=0.10)
    _turn[12] = 0.20
    g["fw:1"] = {"label": "回头挥手", "steps": [
        (1.5, _turn, 2.4, {24: (0.26, 2.5, 0), 26: (0.18, 3.0, 0)}),
    ]}
    g["fw:17"] = {"label": "双手夹持", "steps": [
        (1.4, both(up=0.95, out=0.15, inward=0.25, elbow=-0.50), 2.0,
         {17: (0.08, 2.0, 180), 24: (0.08, 2.0, 0)}),
    ]}
    g["fw:22"] = {"label": "摆手拒绝", "steps": [
        (1.4, both(up=1.00, out=0.28, elbow=-0.55, wp=-0.35), 2.2,
         {17: (0.18, 2.5, 0), 24: (0.18, 2.5, 0)}),
    ]}
    g["fw:36"] = {"label": "双手前推", "steps": [
        (1.2, both(up=0.72, inward=0.12, elbow=-0.36, wp=-0.25), 0.5, None),
        (0.8, both(up=1.32, out=0.12, elbow=-0.85, wp=-0.35), 1.0,
         {18: (0.08, 2.0, 0), 25: (0.08, 2.0, 0)}),
    ]}
    _guard = both(up=0.85, inward=0.35, elbow=-0.15, wp=-0.30)
    _guard_r = R(up=0.50, inward=0.30, elbow=-0.20, wp=-0.20)
    _guard_l = L(up=0.50, inward=0.30, elbow=-0.20, wp=-0.20)
    _punch_l = L(up=1.45, inward=0.08, elbow=-0.88)
    _punch_l.update(_guard_r)
    _punch_r = R(up=1.45, inward=0.08, elbow=-0.88)
    _punch_r.update(_guard_l)
    _win_l = L(up=1.90, out=0.20, elbow=-0.50)
    _win_l.update(_guard_r)
    _win_r = R(up=1.90, out=0.20, elbow=-0.50)
    _win_r.update(_guard_l)
    g["fw:28"] = {"label": "拳击左手胜", "steps": [
        (1.4, _guard, 0.5, None),
        (0.45, _punch_l, 0.45, None),
        (0.9, _win_l, 1.2, {16: (0.08, 1.5, 0)}),
    ]}
    g["fw:29"] = {"label": "拳击右手胜", "steps": [
        (1.4, _guard, 0.5, None),
        (0.45, _punch_r, 0.45, None),
        (0.9, _win_r, 1.2, {23: (-0.08, 1.5, 0)}),
    ]}
    g["fw:30"] = {"label": "拳击双手胜", "steps": [
        (1.4, _guard, 0.5, None),
        (0.45, _punch_l, 0.4, None),
        (0.5, _guard, 0.3, None),
        (0.45, _punch_r, 0.4, None),
        (0.9, both(up=1.85, out=0.20, elbow=-0.55), 1.2,
         {16: (0.08, 1.5, 0), 23: (-0.08, 1.5, 0)}),
    ]}
    # ---------------- 4 个内置长表演（API 7108）的本地等效版 ----------------
    g["fwc:Throw_money"] = {"label": "撒钱舞", "steps": [
        (1.4, both(up=1.25, out=0.38, elbow=-0.55, wp=0.15), 6.6,
         {15: (0.22, 4.0, 0), 22: (0.22, 4.0, 180), 19: (0.30, 4.0, 0), 26: (0.30, 4.0, 0), 12: (0.12, 2.0, 0)}),
    ]}
    g["fwc:Spin_discs"] = {"label": "打碟舞", "steps": [
        (1.3, both(up=1.05, out=0.15, inward=0.12, elbow=-0.55, wp=-0.25), 5.4,
         {18: (0.22, 4.0, 0), 25: (0.22, 4.0, 180), 21: (0.30, 4.0, 0), 28: (0.30, 4.0, 180), 12: (0.10, 2.0, 0)}),
    ]}
    _scratch = L(up=0.18, out=0.18, elbow=-0.15)
    _scratch.update(R(up=1.95, out=0.12, inward=0.38, elbow=-0.62, wr=-0.40, wp=-0.35))
    g["fwc:Scratch_head"] = {"label": "挠头卖萌", "steps": [
        (1.6, _scratch, 5.0, {26: (0.22, 5.0, 0), 28: (0.18, 5.0, 0)}),
    ]}
    g["fwc:Waist_Drum_Dance"] = {"label": "腰鼓舞", "steps": [
        (1.4, both(up=0.55, inward=0.30, elbow=-0.40, wp=0.10), 6.8,
         {18: (0.28, 6.0, 0), 25: (0.28, 6.0, 180), 12: (0.14, 3.0, 0), 14: (0.05, 3.0, 0)}),
    ]}
    # 纯双臂侧平面均衡配乐编舞（4段独立编排：大外展侧举/贴胸动作大幅降低前倾力矩，up<=0.95，高刚度直立锁腰 12/13/14）
    g["fwc:Music_Sunburst"] = {"label": "阳光展翅·双挥手比心", "steps": [
        (0.95, both(up=0.48, out=0.0, inward=0.42, elbow=-0.38, wp=-0.20), 0.60, None),
        (1.15, both(up=0.42, out=1.12, elbow=-0.42, wr=0.14), 1.50,
         {16: (0.08, 2.0, 0), 23: (-0.08, 2.0, 180), 19: (0.24, 2.0, 0), 26: (-0.24, 2.0, 0)}),
        (1.05, both(up=0.88, out=0.95, elbow=-0.65, wr=0.16), 2.20,
         {17: (-0.26, 3.0, 0), 24: (0.26, 3.0, 0), 19: (0.26, 3.0, 0), 26: (0.26, 3.0, 180)}),
        (1.05, both(up=0.82, out=0.35, inward=0.48, elbow=-0.55, wr=-0.12, wp=-0.32), 2.00,
         {18: (0.14, 2.0, 0), 25: (0.14, 2.0, 0), 19: (0.18, 2.0, 0), 26: (-0.18, 2.0, 0)}),
    ]}
    _cond_rl = L(up=0.30, out=0.85, elbow=-0.38, wp=-0.15)
    _cond_rl.update(R(up=0.92, out=0.95, elbow=-0.62, wr=-0.20))
    _cond_lr = L(up=0.92, out=0.95, elbow=-0.62, wr=0.20)
    _cond_lr.update(R(up=0.30, out=0.85, elbow=-0.38, wp=-0.15))
    g["fwc:Music_Conductor"] = {"label": "交响指挥·左右画波浪", "steps": [
        (0.95, _cond_rl, 1.80, {24: (0.24, 2.0, 0), 18: (0.16, 2.0, 180), 26: (0.26, 2.0, 0)}),
        (1.10, _cond_lr, 1.80, {17: (-0.24, 2.0, 0), 25: (0.16, 2.0, 180), 19: (0.26, 2.0, 0)}),
        (0.95, both(up=0.58, out=1.02, elbow=-0.48), 2.40,
         {15: (0.18, 2.0, 0), 22: (0.18, 2.0, 180), 16: (0.12, 2.0, 0), 23: (-0.12, 2.0, 180),
          19: (0.24, 3.0, 0), 26: (0.24, 3.0, 180)}),
        (1.05, both(up=0.90, out=1.06, elbow=-0.60, wp=0.18), 1.60,
         {16: (0.10, 2.0, 0), 23: (-0.10, 2.0, 0), 20: (0.20, 2.0, 0), 27: (0.20, 2.0, 0)}),
    ]}
    _cheer_l = L(up=0.92, out=0.88, elbow=-0.72, wr=0.14)
    _cheer_l.update(R(up=0.38, out=0.25, inward=0.28, elbow=-0.36))
    _cheer_r = L(up=0.38, out=0.25, inward=0.28, elbow=-0.36)
    _cheer_r.update(R(up=0.92, out=0.88, elbow=-0.72, wr=-0.14))
    g["fwc:Music_Clap_Cheer"] = {"label": "节奏拍手·加油欢呼", "steps": [
        (0.90, both(up=0.68, out=0.12, inward=0.26, elbow=-0.52, wp=-0.22), 2.40,
         {17: (0.22, 4.0, 0), 24: (-0.22, 4.0, 0), 18: (0.12, 4.0, 0), 25: (0.12, 4.0, 0)}),
        (0.85, _cheer_l, 1.50, {15: (0.14, 2.0, 0), 18: (0.18, 2.0, 0), 19: (0.20, 2.0, 0)}),
        (0.90, _cheer_r, 1.50, {22: (0.14, 2.0, 0), 25: (0.18, 2.0, 0), 26: (0.20, 2.0, 0)}),
        (1.00, both(up=0.92, out=1.08, elbow=-0.68, wr=0.16), 2.10,
         {16: (0.10, 3.0, 0), 23: (-0.10, 3.0, 0), 17: (-0.22, 3.0, 0), 24: (0.22, 3.0, 0)}),
    ]}
    _salute_r = L(up=0.22, out=0.22, elbow=-0.35)
    _salute_r.update(R(up=0.56, out=0.08, inward=0.38, elbow=-0.52, wr=-0.18, wp=-0.20))
    g["fwc:Music_Embrace_Salute"] = {"label": "温暖拥抱·飞吻致谢", "steps": [
        (1.10, both(up=0.45, out=1.10, elbow=-0.42), 1.40,
         {16: (0.08, 1.5, 0), 23: (-0.08, 1.5, 0), 19: (0.20, 2.0, 0), 26: (-0.20, 2.0, 0)}),
        (1.10, both(up=0.58, out=0.12, inward=0.46, elbow=-0.40, wp=-0.16), 1.80,
         {18: (0.12, 2.0, 0), 25: (0.12, 2.0, 0)}),
        (0.90, both(up=0.78, out=0.08, inward=0.50, elbow=-0.58, wr=-0.10, wp=-0.28), 0.70, None),
        (0.95, both(up=0.72, out=1.02, elbow=-0.48, wr=0.16, wp=0.18), 1.50,
         {21: (0.26, 2.0, 0), 28: (0.26, 2.0, 180)}),
        (1.05, _salute_r, 1.80, {22: (0.06, 1.5, 0), 25: (0.08, 1.5, 0)}),
    ]}
    return g


_LOCAL_GESTURES = _build_local_gestures()


def _resolve_local_gesture(action_id=None, custom_name=None):
    if custom_name:
        k = f"fwc:{custom_name}"
        return k if k in _LOCAL_GESTURES else None
    if action_id is not None:
        k = f"fw:{int(action_id)}"
        return k if k in _LOCAL_GESTURES else None
    return None


def _local_gesture_steps(steps_def, q0: np.ndarray):
    """把增量字典换算成绝对目标（逐关节限幅 + URDF 限位裁剪），并生成微摆函数。"""
    out = []
    for move_dur, delta, hold_dur, osc in steps_def:
        qt = q0.copy()
        for j, dv in delta.items():
            lim = float(LOCAL_JOINT_LIMITS.get(int(j), 0.0))
            dv = max(-lim, min(lim, float(dv)))
            qt[int(j)] = q0[int(j)] + dv
        qt = np.clip(qt, Q_MIN, Q_MAX)
        osc_fn = None
        if osc:
            items = [(int(j), float(v[0]), float(v[1]), float(v[2]) if len(v) > 2 else 0.0)
                     for j, v in osc.items()]

            def make(base, items_):
                def f(a):
                    q = base.copy()
                    env = math.sin(math.pi * a)
                    for j, amp, cyc, ph in items_:
                        q[j] = base[j] + amp * env * math.sin(2.0 * math.pi * cyc * a + math.radians(ph))
                    return q
                return f
            osc_fn = make(qt, items)
        out.append((float(move_dur), qt, float(hold_dur), osc_fn))
    return out


def _shrink_local_steps(steps, q0: np.ndarray, k: float):
    """把上肢编舞各步相对初始姿态 q0 的偏移与微摆统一按 k 缩小（0<k<=1）。"""
    k = max(0.1, min(1.0, float(k)))
    out = []
    for move_dur, qt, hold_dur, osc_fn in steps:
        qt2 = q0 + k * (qt - q0)
        if osc_fn is not None:
            def shrink_osc(a, _f=osc_fn, _q0=q0, _k=k):
                return _q0 + _k * (_f(a) - _q0)
            osc2 = shrink_osc
        else:
            osc2 = None
        out.append((move_dur, qt2, hold_dur, osc2))
    return out


def _run_gentle_arm_worker(action_id: str, hold_sec: float):
    """在 FSM=200/802 等平衡站立态下通过 rt/arm_sdk 执行轻柔上肢动作（腿脚零指令、绝不 Damp）。"""
    global _gentle_busy
    try:
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.utils.crc import CRC

        ls0 = _latest_lowstate(0.6)
        if ls0 is None:
            log("轻柔动作中止：收不到 rt/lowstate")
            return

        q0 = np.array([float(ls0.motor_state[i].q) for i in range(NUM_JOINTS)], dtype=float)
        if action_id in GENTLE_ACTIONS:
            qt, osc_fn = _build_gentle_pose(q0, action_id)
            steps = [(1.5, qt, max(1.0, min(6.0, float(hold_sec))), osc_fn)]
            kind_log = f"轻柔动作 {action_id}({GENTLE_ACTIONS[action_id]['name']})"
        else:
            g = _LOCAL_GESTURES[action_id]
            steps = _local_gesture_steps(g["steps"], q0)
            kind_log = f"本地等效动作「{g['label']}」({action_id})"
        pub = _get_arm_sdk_pub()
        crc = CRC()
        cmd = unitree_hg_msg_dds__LowCmd_()
        cur_q = q0.copy()

        def check_ok():
            if _gentle_stop.is_set():
                return False, "收到停止"
            ls = _latest_lowstate(0.5)
            if ls is None:
                return False, "lowstate 断流"
            tilt = max(abs(math.degrees(float(ls.imu_state.rpy[0]))),
                       abs(math.degrees(float(ls.imu_state.rpy[1]))))
            if tilt > GENTLE_MAX_TILT_DEG:
                return False, f"倾角超限 {tilt:.1f}°"
            return True, ""

        def send(q_tgt, weight):
            qs = np.clip(q_tgt, Q_MIN, Q_MAX)
            for j in UPPER_JOINTS:
                cmd.motor_cmd[j].tau = 0.0
                cmd.motor_cmd[j].q = float(qs[j])
                cmd.motor_cmd[j].dq = 0.0
                cmd.motor_cmd[j].kp = GENTLE_KP
                cmd.motor_cmd[j].kd = GENTLE_KD
            cmd.motor_cmd[WEIGHT_JOINT].q = float(np.clip(weight, 0.0, 1.0))
            cmd.crc = crc.Crc(cmd)
            pub.Write(cmd)

        def run_phase(dur_s, fn):
            steps = max(1, int(round(dur_s / ARM_DT)))
            period = float(dur_s) / steps
            t0 = time.perf_counter()
            for k in range(steps):
                ok, why = check_ok()
                if not ok:
                    raise RuntimeError(why)
                q_t, w_t = fn((k + 1) / steps)
                send(q_t, w_t)
                next_t = t0 + (k + 1) * period
                while True:
                    remain = next_t - time.perf_counter()
                    if remain <= 0.0005:
                        break
                    if remain > 0.002:
                        time.sleep(remain - 0.0015)

        try:
            run_phase(1.2, lambda a: (q0, _smooth_cos(a)))
            for move_dur, qt, hold_dur, osc_fn in steps:
                if move_dur > 0:
                    src_q = cur_q.copy()

                    def move_to(a, src_q=src_q, qt=qt):
                        s = _smooth_cos(a)
                        cur_q[:] = src_q * (1.0 - s) + qt * s
                        return cur_q, 1.0
                    run_phase(move_dur, move_to)
                if hold_dur > 0:
                    if osc_fn is not None:
                        def hold_osc(a, osc_fn=osc_fn):
                            cur_q[:] = osc_fn(a)
                            return cur_q, 1.0
                        run_phase(hold_dur, hold_osc)
                    else:
                        def hold_still(a, qt=qt):
                            cur_q[:] = qt
                            return qt, 1.0
                        run_phase(hold_dur, hold_still)
            end_q = cur_q.copy()

            def to_home(a, end_q=end_q):
                s = _smooth_cos(a)
                cur_q[:] = end_q * (1.0 - s) + q0 * s
                return cur_q, 1.0
            run_phase(1.5, to_home)
            run_phase(1.2, lambda a: (q0, 1.0 - _smooth_cos(a)))
            log(f"{kind_log} 完成")
        except Exception as e:
            log(f"{kind_log} 中止({e})，平滑交还上半身")
            steps = int(1.2 / ARM_DT)
            for k in range(steps):
                send(cur_q, 1.0 - (k + 1) / steps)
                time.sleep(ARM_DT)
    finally:
        with _gentle_lock:
            _gentle_busy = False


def _start_upper_body_worker(action_key: str, hold_sec: float = 2.4):
    """启动上肢动作线程（轻柔 A/B/C 与本地等效内置动作共用，同一时刻只允许一个）。"""
    global _gentle_busy
    ok, msg = init_dds()
    if not ok:
        return False, f"DDS 未就绪：{msg}"
    if not _robot_reachable():
        return False, f"未就绪：ping 不通 {ROBOT_IP}（机器人没上电 / 网线 / IP 不对）"
    ensure_lowstate_sub()
    age = _lowstate_age_s()
    if age is None or age >= 2.0:
        return False, "未就绪：未收到机器人 lowstate（请确认机器人已上电、网线插好且传感器桥在运行）"
    with _gentle_lock:
        if _gentle_busy:
            return False, ("已有轻柔动作在执行" if action_key in GENTLE_ACTIONS
                           else "已有上肢动作在执行，请等它完成")
        _gentle_busy = True
        _gentle_stop.clear()
    threading.Thread(
        target=_run_gentle_arm_worker,
        args=(action_key, hold_sec),
        daemon=True,
        name=f"gentle-arm-{action_key}",
    ).start()
    return True, ""


def _apply_gentle_gait(loco=None, swing_height=DANCE_SWING_HEIGHT, speed_mode=1, balance_mode=0):
    """按宇树官方 LocoClient API 套用轻柔步态（降低抬脚高度 + 低速档 + 正常平衡站立）。"""
    out = {"ok": False, "swing_req": float(swing_height), "speed_mode": int(speed_mode),
           "balance_mode": int(balance_mode)}
    try:
        if loco is None:
            loco = _get_loco_client(timeout=2.5)
        try:
            out["rc_speed"] = int(loco.SetSpeedMode(int(speed_mode)))
        except Exception as e:
            out["rc_speed"] = str(e)
        try:
            rc_sh, _ = loco._Call(7103, json.dumps({"data": float(swing_height)}))
            out["rc_swing"] = int(rc_sh)
        except Exception as e:
            out["rc_swing"] = str(e)
        try:
            out["rc_balance"] = int(loco.SetBalanceMode(int(balance_mode)))
        except Exception as e:
            out["rc_balance"] = str(e)
        for api_id, key in ((7004, "swing_actual"), (7005, "stand_actual")):
            try:
                rc, raw_d = loco._Call(api_id, "{}")
                if rc == 0 and raw_d:
                    out[key] = json.loads(raw_d).get("data")
            except Exception:
                pass
        out["ok"] = True
        log(f"已套用轻柔步态：speed_mode={speed_mode} swing_req={swing_height} actual={out.get('swing_actual')} stand={out.get('stand_actual')}")
    except Exception as e:
        out["msg"] = str(e)
    return out


def _stop_loco_safely(loco=None):
    """安全停步并保持原走跑/站立平衡模式稳站（仅归零速度 + BalanceMode=0，绝不发 Damp、绝不切换 FSM）。"""
    try:
        if loco is None:
            loco = _get_loco_client(timeout=2.0)
        with _rpc_client_lock:
            try:
                loco.StopMove()
            except Exception:
                pass
            for _ in range(2):
                try:
                    loco.SetVelocity(0.0, 0.0, 0.0, 0.5)
                except Exception:
                    pass
                time.sleep(0.05)
            # 确保静态平衡站稳（关闭原地踏步），且不碰 SetFsmId，保持当前走跑模式不突变
            try:
                loco.SetBalanceMode(0)
            except Exception:
                pass
    except Exception:
        pass


def _run_wholebody_dance_worker(dance_def: dict, dry: bool = False, speed_scale: float = 1.0):
    """全身手脚联动舞蹈后台线程：
      - 腿部线程：通过 LocoClient.SetVelocity 下发温和步法（原厂 RL 平衡器护航）
      - 上肢主循环：通过 rt/arm_sdk 同步执行腰+双臂编舞（100 Hz）
      - 任一线程检测到停止信号 / 倾角 > 14° / lowstate 断流 → 立即 StopMove + 平滑卸力手臂
    """
    global _gentle_busy
    did = dance_def["id"]
    label = dance_def["label"]
    scale = max(0.4, min(1.0, float(speed_scale)))
    vscale = scale * DANCE_AMP_SCALE
    loco = None
    try:
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.utils.crc import CRC

        ls0 = _latest_lowstate(1.8)
        if ls0 is None:
            log(f"全身舞蹈「{label}」中止：收不到 rt/lowstate")
            return

        if not dry and not DANCE_ARM_ONLY:
            loco = _get_loco_client(timeout=2.0)
            _apply_gentle_gait(loco, swing_height=DANCE_SWING_HEIGHT, speed_mode=0, balance_mode=0)

        def check_ok():
            if _gentle_stop.is_set() or _dance_stop.is_set():
                return False, "收到停止"
            ls = _latest_lowstate(1.8)
            if ls is None:
                return False, "lowstate 断流"
            tilt = max(abs(math.degrees(float(ls.imu_state.rpy[0]))),
                       abs(math.degrees(float(ls.imu_state.rpy[1]))))
            if tilt > DANCE_MAX_TILT_DEG:
                return False, f"倾角超限 {tilt:.1f}°"
            return True, ""

        leg_err = {"msg": ""}
        leg_stat = {"n": 0, "fail": 0, "rcs": [], "integ": 0.0, "max_om": 0.0,
                    "prev_t": 0.0, "prev_om": 0.0}

        def leg_worker():
            segs = dance_def["leg_segments"]
            total_t = sum(max(0.0, float(s[0])) for s in segs)
            t_start = time.perf_counter()
            tick = 0
            try:
                while True:
                    elapsed = time.perf_counter() - t_start
                    if elapsed >= total_t:
                        break
                    ok, why = check_ok()
                    if not ok:
                        leg_err["msg"] = why
                        _dance_stop.set()
                        return
                    vx, vy, om = _dance_leg_profile_at(segs, elapsed, vscale)
                    if leg_stat["n"] > 0:
                        leg_stat["integ"] += leg_stat["prev_om"] * max(0.0, elapsed - leg_stat["prev_t"])
                    leg_stat["prev_t"] = elapsed
                    leg_stat["prev_om"] = om
                    leg_stat["max_om"] = max(leg_stat["max_om"], abs(om))
                    leg_stat["n"] += 1
                    if not dry and loco is not None:
                        try:
                            rc = loco.SetVelocity(vx, vy, om, 0.55)
                            if rc not in (0, None):
                                leg_stat["fail"] += 1
                                if len(leg_stat["rcs"]) < 3:
                                    leg_stat["rcs"].append(int(rc))
                        except Exception as e:
                            leg_err["msg"] = f"SetVelocity异常:{e}"
                            _dance_stop.set()
                            return
                    tick += 1
                    remain = (t_start + tick * 0.10) - time.perf_counter()
                    if remain > 0:
                        time.sleep(remain)
            finally:
                if leg_stat["n"] > 0:
                    leg_stat["integ"] += leg_stat["prev_om"] * max(
                        0.0, time.perf_counter() - t_start - leg_stat["prev_t"])
                log(f"全身舞蹈「{label}」腿部指令：n={leg_stat['n']} 失败={leg_stat['fail']} "
                    f"积分ω={leg_stat['integ']:+.3f}rad 最大|ω|={leg_stat['max_om']:.2f} "
                    f"耗时={time.perf_counter()-t_start:.2f}s rc={leg_stat['rcs']}")
                if not dry and loco is not None:
                    _stop_loco_safely(loco)

        if dry:
            log(f"全身舞蹈「{label}」(干跑预览) 启动，共 {len(dance_def['leg_segments'])} 段步法")
            t_dry = time.perf_counter()
            while (time.perf_counter() - t_dry) < 1.0:
                ok, why = check_ok()
                if not ok:
                    log(f"全身舞蹈「{label}」(干跑) 中止：{why}")
                    return
                time.sleep(0.1)
            log(f"全身舞蹈「{label}」(干跑预览) 通过：FSM/姿态/步法校验正常")
            return

        q0 = np.array([float(ls0.motor_state[i].q) for i in range(NUM_JOINTS)], dtype=float)
        arm_key = dance_def.get("arm_key") or "fw:25"
        g = _LOCAL_GESTURES.get(arm_key) or _LOCAL_GESTURES["fw:25"]
        amp_k = DANCE_ARM_AMP_SCALE if DANCE_ARM_ONLY else DANCE_AMP_SCALE
        steps = _shrink_local_steps(_local_gesture_steps(g["steps"], q0), q0, amp_k)
        pub = _get_arm_sdk_pub()
        crc = CRC()
        cmd = unitree_hg_msg_dds__LowCmd_()
        cur_q = q0.copy()

        def send_arm(q_tgt, weight):
            qs = np.clip(q_tgt, Q_MIN, Q_MAX).copy()
            if DANCE_LOCK_WAIST:
                qs[12] = float(np.clip(q0[12], Q_MIN[12], Q_MAX[12]))
                qs[13] = 0.0
                qs[14] = float(np.clip(min(float(q0[14]), -0.04), -0.12, -0.04))
            for j in UPPER_JOINTS:
                if j in WAIST_JOINTS:
                    kp_j, kd_j = DANCE_WAIST_KP, DANCE_WAIST_KD
                elif j in (19, 20, 21, 26, 27, 28):
                    kp_j, kd_j = DANCE_WRIST_KP, DANCE_WRIST_KD
                else:
                    kp_j, kd_j = DANCE_ARM_KP, DANCE_ARM_KD
                cmd.motor_cmd[j].tau = 0.0
                cmd.motor_cmd[j].q = float(qs[j])
                cmd.motor_cmd[j].dq = 0.0
                cmd.motor_cmd[j].kp = kp_j
                cmd.motor_cmd[j].kd = kd_j
            cmd.motor_cmd[WEIGHT_JOINT].q = float(np.clip(weight, 0.0, 1.0))
            cmd.crc = crc.Crc(cmd)
            pub.Write(cmd)

        def run_phase(dur_s, fn):
            n_st = max(1, int(round(dur_s / ARM_DT)))
            period = float(dur_s) / n_st
            t0 = time.perf_counter()
            for k in range(n_st):
                ok, why = check_ok()
                if not ok:
                    raise RuntimeError(why)
                q_t, w_t = fn((k + 1) / n_st)
                send_arm(q_t, w_t)
                next_t = t0 + (k + 1) * period
                while True:
                    remain = next_t - time.perf_counter()
                    if remain <= 0.0005:
                        break
                    if remain > 0.002:
                        time.sleep(remain - 0.0015)

        leg_th = None
        if DANCE_ARM_ONLY:
            log(f"纯双臂配乐手势「{label}」启动（腿部零指令，腰部12/13/14锁定不动，手臂幅度倍率 {amp_k:.2f}）")
        else:
            leg_th = threading.Thread(target=leg_worker, daemon=True, name=f"dance-leg-{did}")
            log(f"全身舞蹈「{label}」启动（腿部 LocoClient + 上肢 arm_sdk，速度倍率 {scale:.2f}，幅度倍率 {amp_k:.2f}）")
        try:
            if leg_th is not None:
                leg_th.start()
            run_phase(0.9, lambda a: (q0, _smooth_cos(a)))
            for move_dur, qt, hold_dur, osc_fn in steps:
                if move_dur > 0:
                    src_q = cur_q.copy()

                    def move_to(a, src_q=src_q, qt=qt):
                        s = _smooth_cos(a)
                        cur_q[:] = src_q * (1.0 - s) + qt * s
                        return cur_q, 1.0
                    run_phase(move_dur, move_to)
                if hold_dur > 0:
                    if osc_fn is not None:
                        def hold_osc(a, osc_fn=osc_fn):
                            cur_q[:] = osc_fn(a)
                            return cur_q, 1.0
                        run_phase(hold_dur, hold_osc)
                    else:
                        def hold_still(a, qt=qt):
                            cur_q[:] = qt
                            return qt, 1.0
                        run_phase(hold_dur, hold_still)
            while leg_th is not None and leg_th.is_alive():
                ok, why = check_ok()
                if not ok:
                    raise RuntimeError(why)
                send_arm(cur_q, 1.0)
                time.sleep(ARM_DT)
            end_q = cur_q.copy()

            def to_home(a, end_q=end_q):
                s = _smooth_cos(a)
                cur_q[:] = end_q * (1.0 - s) + q0 * s
                return cur_q, 1.0
            run_phase(1.2, to_home)
            run_phase(0.9, lambda a: (q0, 1.0 - _smooth_cos(a)))
            log(f"{'纯双臂手势' if DANCE_ARM_ONLY else '全身舞蹈'}「{label}」完成")
        except Exception as e:
            _dance_stop.set()
            if loco is not None:
                _stop_loco_safely(loco)
            log(f"{'纯双臂手势' if DANCE_ARM_ONLY else '全身舞蹈'}「{label}」中止({leg_err['msg'] or e})，已平滑交还上半身")
            n_st = int(1.0 / ARM_DT)
            for k in range(n_st):
                send_arm(cur_q, 1.0 - (k + 1) / n_st)
                time.sleep(ARM_DT)
        finally:
            _dance_stop.set()
            if leg_th is not None:
                leg_th.join(timeout=2.0)
            if loco is not None:
                _stop_loco_safely(loco)
    finally:
        with _gentle_lock:
            _gentle_busy = False
            _dance_state.update({"active": False, "id": "", "label": "", "dry": False, "started_at": 0.0,
                                 "loop": False, "sequence": [], "cycle": 0, "max_seconds": 0.0})


def _run_wholebody_dance_loop_worker(dance_defs: list, speed_scale: float = 1.0,
                                     max_seconds: float = 120.0):
    """循环配舞后台线程（边唱边跳 / 单独跳舞）：
      - 腿部线程：按 sequence 依次循环执行每支全身舞的温和步法，首尾无缝衔接
      - 上肢主循环：同步循环执行各支舞的手臂编舞，中间平滑过渡，结束时归位卸力
      - 任一线程检测到停止信号 / 倾角 > 14° / lowstate 断流 / 到时 → 立即停步并平滑交还上半身
    """
    global _gentle_busy
    scale = max(0.4, min(1.0, float(speed_scale)))
    vscale = scale * DANCE_AMP_SCALE
    seq = list(dance_defs)
    labels = " → ".join(d["label"] for d in seq)
    totals = [sum(max(0.0, float(s[0])) for s in d["leg_segments"]) for d in seq]
    cycle_t = max(0.1, float(sum(totals)))
    max_s = max(4.0, min(600.0, float(max_seconds or 120.0)))
    loco = None
    arm_ready = False
    cur_q = None
    send_arm = None
    q0 = None
    leg_th = None
    try:
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.utils.crc import CRC

        ls0 = _latest_lowstate(1.8)
        if ls0 is None:
            log(f"循环配舞「{labels}」中止：收不到 rt/lowstate")
            return

        if not DANCE_ARM_ONLY:
            loco = _get_loco_client(timeout=2.0)
            _apply_gentle_gait(loco, swing_height=DANCE_SWING_HEIGHT, speed_mode=0, balance_mode=0)

        def check_ok():
            if _gentle_stop.is_set() or _dance_stop.is_set():
                return False, "收到停止"
            ls = _latest_lowstate(1.8)
            if ls is None:
                return False, "lowstate 断流"
            tilt = max(abs(math.degrees(float(ls.imu_state.rpy[0]))),
                       abs(math.degrees(float(ls.imu_state.rpy[1]))))
            if tilt > DANCE_MAX_TILT_DEG:
                return False, f"倾角超限 {tilt:.1f}°"
            return True, ""

        leg_err = {"msg": ""}
        leg_stat = {"n": 0, "fail": 0, "rcs": [], "integ": 0.0, "max_om": 0.0,
                    "prev_t": 0.0, "prev_om": 0.0}
        t_leg0 = time.perf_counter()
        last_mark = {"k": None}

        def leg_worker():
            tick = 0
            try:
                while True:
                    elapsed = time.perf_counter() - t_leg0
                    if elapsed >= max_s:
                        break
                    ok, why = check_ok()
                    if not ok:
                        leg_err["msg"] = why
                        _dance_stop.set()
                        return
                    cyc = int(elapsed // cycle_t)
                    rem = elapsed - cyc * cycle_t
                    acc = 0.0
                    idx = len(seq) - 1
                    for i, tt in enumerate(totals):
                        if rem < acc + tt:
                            idx = i
                            break
                        acc += tt
                    dd = seq[idx]
                    vx, vy, om = _dance_leg_profile_at(dd["leg_segments"], rem - acc, vscale)
                    if last_mark["k"] != (cyc, idx):
                        last_mark["k"] = (cyc, idx)
                        with _gentle_lock:
                            _dance_state.update({"id": dd["id"], "label": dd["label"], "cycle": cyc + 1})
                    if leg_stat["n"] > 0:
                        leg_stat["integ"] += leg_stat["prev_om"] * max(0.0, elapsed - leg_stat["prev_t"])
                    leg_stat["prev_t"] = elapsed
                    leg_stat["prev_om"] = om
                    leg_stat["max_om"] = max(leg_stat["max_om"], abs(om))
                    leg_stat["n"] += 1
                    try:
                        rc = loco.SetVelocity(vx, vy, om, 0.55)
                        if rc not in (0, None):
                            leg_stat["fail"] += 1
                            if len(leg_stat["rcs"]) < 3:
                                leg_stat["rcs"].append(int(rc))
                    except Exception as e:
                        leg_err["msg"] = f"SetVelocity异常:{e}"
                        _dance_stop.set()
                        return
                    tick += 1
                    remain = (t_leg0 + tick * 0.10) - time.perf_counter()
                    if remain > 0:
                        time.sleep(remain)
            finally:
                if leg_stat["n"] > 0:
                    leg_stat["integ"] += leg_stat["prev_om"] * max(
                        0.0, time.perf_counter() - t_leg0 - leg_stat["prev_t"])
                log(f"循环配舞「{labels}」腿部指令：n={leg_stat['n']} 失败={leg_stat['fail']} "
                    f"积分ω={leg_stat['integ']:+.3f}rad 最大|ω|={leg_stat['max_om']:.2f} "
                    f"耗时={time.perf_counter()-t_leg0:.2f}s rc={leg_stat['rcs']}")
                if loco is not None:
                    _stop_loco_safely(loco)

        q0 = np.array([float(ls0.motor_state[i].q) for i in range(NUM_JOINTS)], dtype=float)
        pub = _get_arm_sdk_pub()
        crc = CRC()
        cmd = unitree_hg_msg_dds__LowCmd_()
        cur_q = q0.copy()

        def send_arm(q_tgt, weight):
            qs = np.clip(q_tgt, Q_MIN, Q_MAX).copy()
            if DANCE_LOCK_WAIST:
                qs[12] = float(np.clip(q0[12], Q_MIN[12], Q_MAX[12]))
                qs[13] = 0.0
                qs[14] = float(np.clip(min(float(q0[14]), -0.04), -0.12, -0.04))
            for j in UPPER_JOINTS:
                if j in WAIST_JOINTS:
                    kp_j, kd_j = DANCE_WAIST_KP, DANCE_WAIST_KD
                elif j in (19, 20, 21, 26, 27, 28):
                    kp_j, kd_j = DANCE_WRIST_KP, DANCE_WRIST_KD
                else:
                    kp_j, kd_j = DANCE_ARM_KP, DANCE_ARM_KD
                cmd.motor_cmd[j].tau = 0.0
                cmd.motor_cmd[j].q = float(qs[j])
                cmd.motor_cmd[j].dq = 0.0
                cmd.motor_cmd[j].kp = kp_j
                cmd.motor_cmd[j].kd = kd_j
            cmd.motor_cmd[WEIGHT_JOINT].q = float(np.clip(weight, 0.0, 1.0))
            cmd.crc = crc.Crc(cmd)
            pub.Write(cmd)

        arm_ready = True

        def run_phase(dur_s, fn):
            n_st = max(1, int(round(dur_s / ARM_DT)))
            period = float(dur_s) / n_st
            t0 = time.perf_counter()
            for k in range(n_st):
                ok, why = check_ok()
                if not ok:
                    raise RuntimeError(why)
                q_t, w_t = fn((k + 1) / n_st)
                send_arm(q_t, w_t)
                next_t = t0 + (k + 1) * period
                while True:
                    remain = next_t - time.perf_counter()
                    if remain <= 0.0005:
                        break
                    if remain > 0.002:
                        time.sleep(remain - 0.0015)

        amp_k = DANCE_ARM_AMP_SCALE if DANCE_ARM_ONLY else DANCE_AMP_SCALE
        if DANCE_ARM_ONLY:
            log(f"循环纯双臂配乐手势「{labels}」启动（腿部零指令，腰部12/13/14锁定不动，预计 {max_s:.1f}s，手臂幅度倍率 {amp_k:.2f}）")
        else:
            leg_th = threading.Thread(target=leg_worker, daemon=True, name="dance-loop-leg")
            log(f"循环配舞「{labels}」启动（{len(seq)} 支循环，预计 {max_s:.1f}s，速度倍率 {scale:.2f}，幅度倍率 {amp_k:.2f}）")
        try:
            if leg_th is not None:
                leg_th.start()
            run_phase(0.9, lambda a: (q0, _smooth_cos(a)))
            t_start = time.perf_counter()
            finished = False
            while not finished:
                if (time.perf_counter() - t_start) >= max_s:
                    break
                for dd, tot in zip(seq, totals):
                    if (time.perf_counter() - t_start) >= max_s:
                        finished = True
                        break
                    with _gentle_lock:
                        _dance_state.update({"id": dd["id"], "label": dd["label"]})
                    arm_key = dd.get("arm_key") or "fw:25"
                    g = _LOCAL_GESTURES.get(arm_key) or _LOCAL_GESTURES["fw:25"]
                    steps = _shrink_local_steps(_local_gesture_steps(g["steps"], q0), q0, amp_k)
                    t_dance = time.perf_counter()
                    for move_dur, qt, hold_dur, osc_fn in steps:
                        if (time.perf_counter() - t_start) >= max_s:
                            finished = True
                            break
                        if move_dur > 0:
                            src_q = cur_q.copy()

                            def move_to(a, src_q=src_q, qt=qt):
                                s = _smooth_cos(a)
                                cur_q[:] = src_q * (1.0 - s) + qt * s
                                return cur_q, 1.0
                            run_phase(move_dur, move_to)
                        if hold_dur > 0:
                            if osc_fn is not None:
                                def hold_osc(a, osc_fn=osc_fn):
                                    cur_q[:] = osc_fn(a)
                                    return cur_q, 1.0
                                run_phase(hold_dur, hold_osc)
                            else:
                                def hold_still(a, qt=qt):
                                    cur_q[:] = qt
                                    return qt, 1.0
                                run_phase(hold_dur, hold_still)
                    if finished:
                        break
                    # 仅在腿部联动模式下等腿部步法走完；纯双臂模式直接流畅衔接下一段手势
                    if not DANCE_ARM_ONLY:
                        while True:
                            if (time.perf_counter() - t_start) >= max_s:
                                finished = True
                                break
                            remain = (t_dance + tot) - time.perf_counter()
                            if remain <= 0:
                                break
                            ok, why = check_ok()
                            if not ok:
                                raise RuntimeError(why)
                            send_arm(cur_q, 1.0)
                            time.sleep(min(0.02, max(0.001, remain)))
            end_q = cur_q.copy()

            def to_home(a, end_q=end_q):
                s = _smooth_cos(a)
                cur_q[:] = end_q * (1.0 - s) + q0 * s
                return cur_q, 1.0
            run_phase(1.2, to_home)
            run_phase(0.9, lambda a: (q0, 1.0 - _smooth_cos(a)))
            log(f"循环配舞「{labels}」完成（持续 {time.perf_counter()-t_start:.1f}s）")
        except Exception as e:
            _dance_stop.set()
            if loco is not None:
                _stop_loco_safely(loco)
            log(f"循环配舞「{labels}」中止({leg_err['msg'] or e})，已停步并平滑交还上半身")
            if arm_ready and cur_q is not None:
                n_st = int(1.0 / ARM_DT)
                for k in range(n_st):
                    send_arm(cur_q, 1.0 - (k + 1) / n_st)
                    time.sleep(ARM_DT)
        finally:
            _dance_stop.set()
            if leg_th is not None:
                leg_th.join(timeout=2.0)
            if loco is not None:
                _stop_loco_safely(loco)
    finally:
        with _gentle_lock:
            _gentle_busy = False
            _dance_state.update({
                "active": False, "id": "", "label": "", "dry": False, "started_at": 0.0,
                "loop": False, "sequence": [], "cycle": 0, "max_seconds": 0.0,
            })


def list_wholebody_dances():
    with _gentle_lock:
        st = dict(_dance_state)
        busy = _gentle_busy
    return {
        "ok": True,
        "busy": busy,
        "active": st["active"],
        "current": st,
        "dances": [
            {k: d[k] for k in ("id", "label", "icon", "duration", "radius_m", "desc")}
            for d in WHOLEBODY_DANCES
        ],
        "arm_only": DANCE_ARM_ONLY,
        "lock_waist": DANCE_LOCK_WAIST,
        "note": (
            "纯双臂大幅度手势配乐（腿部零指令、腰部12/13/14锁定不动），幅度倍率 1.0，倾角>14° 自动停手平滑归位"
            if DANCE_ARM_ONLY else
            "基于原厂 RL 平衡器（LocoClient.SetVelocity 温和步法）+ rt/arm_sdk 上肢同步编舞，需站立可走态（FSM=200/802），活动半径 ≤0.3m，倾角>14° 自动停步"
        ),
    }


# ----------------------------------------------------------------------
# 激光雷达「隔空空气琴」实时双臂指挥模式（纯上肢 arm_sdk，零下肢指令，高刚度直立锁腰）
# ----------------------------------------------------------------------
_airharp_lock = threading.RLock()
_airharp_stop = threading.Event()
_airharp_state = {
    "active": False,
    "dry": False,
    "present": False,
    "angle_deg": 0.0,
    "dist_m": 1.4,
    "energy": 0.0,
    "started_at": 0.0,
    "last_target_ts": 0.0,
    "last_msg": "就绪",
}


def _compute_airharp_target_q(q0, angle_deg=0.0, dist_m=1.4, energy=0.5, present=False, t_now=0.0):
    """纯函数：把观众方位角/距离/能量映射为均衡防前倾的双臂指挥目标（腰部 12/13/14 强制直立锁定）。"""
    q0_arr = np.asarray(q0, dtype=float)
    qt = q0_arr.copy()
    ang = max(-180.0, min(180.0, float(angle_deg or 0.0)))
    dist = max(0.5, min(2.2, float(dist_m if dist_m is not None else 1.4)))
    en = max(0.0, min(1.0, float(energy or 0.0)))
    prox = max(0.0, min(1.0, (2.2 - dist) / 1.7))  # 越近张力越大 [0..1]
    wave = math.sin(2.0 * math.pi * 1.15 * float(t_now or 0.0))
    breath = math.sin(2.0 * math.pi * 0.35 * float(t_now or 0.0))

    if not present:
        # 无人待机：轻微侧展呼吸感，重心稳落双脚正中
        dl = _arm_delta("L", up=0.18 + 0.06 * breath, out=0.28 + 0.05 * breath, elbow=-0.26, wr=0.08 * breath)
        dr = _arm_delta("R", up=0.18 - 0.06 * breath, out=0.28 + 0.05 * breath, elbow=-0.26, wr=-0.08 * breath)
    elif ang > 15.0:
        # 观众在左侧：左臂高举侧展挥动指挥，右臂低位平衡呼应
        w = max(0.0, min(1.0, (ang - 15.0) / 55.0))
        l_up = min(0.88, 0.56 + 0.24 * prox + 0.08 * wave * (0.4 + 0.6 * en))
        l_out = min(1.12, 0.72 + 0.30 * w + 0.08 * prox)
        l_elb = -0.45 - 0.22 * prox + 0.08 * wave
        r_up = 0.24 + 0.14 * prox - 0.05 * wave
        r_out = 0.30 + 0.18 * prox
        r_elb = -0.32
        dl = _arm_delta("L", up=l_up, out=l_out, elbow=l_elb, wr=0.22 * wave, wp=-0.12 * en)
        dr = _arm_delta("R", up=r_up, out=r_out, elbow=r_elb, wr=-0.10 * wave)
    elif ang < -15.0:
        # 观众在右侧：镜像对称（右臂高举侧展指挥，左臂低位平衡）
        w = max(0.0, min(1.0, (-ang - 15.0) / 55.0))
        r_up = min(0.88, 0.56 + 0.24 * prox + 0.08 * wave * (0.4 + 0.6 * en))
        r_out = min(1.12, 0.72 + 0.30 * w + 0.08 * prox)
        r_elb = -0.45 - 0.22 * prox + 0.08 * wave
        l_up = 0.24 + 0.14 * prox - 0.05 * wave
        l_out = 0.30 + 0.18 * prox
        l_elb = -0.32
        dl = _arm_delta("L", up=l_up, out=l_out, elbow=l_elb, wr=0.10 * wave)
        dr = _arm_delta("R", up=r_up, out=r_out, elbow=r_elb, wr=-0.22 * wave, wp=-0.12 * en)
    else:
        # 观众在正前：对称双臂指挥渐强（纯侧平面大外展，低前倾力矩）
        up = min(0.88, 0.44 + 0.36 * prox + 0.08 * wave * (0.4 + 0.6 * en))
        out = min(1.12, 0.58 + 0.48 * prox)
        elb = -0.38 - 0.28 * prox
        dl = _arm_delta("L", up=up, out=out, elbow=elb, wr=0.20 * wave, wp=-0.10 * en)
        dr = _arm_delta("R", up=up, out=out, elbow=elb, wr=-0.20 * wave, wp=-0.10 * en)

    for j, dv in {**dl, **dr}.items():
        lim = float(LOCAL_JOINT_LIMITS.get(int(j), 0.0))
        dv_c = max(-lim, min(lim, float(dv)))
        qt[int(j)] = q0_arr[int(j)] + dv_c

    qt = np.clip(qt, Q_MIN, Q_MAX)
    # 强制直立锁腰（F4 安全边界）
    qt[12] = float(np.clip(q0_arr[12], Q_MIN[12], Q_MAX[12]))
    qt[13] = 0.0
    qt[14] = float(np.clip(min(float(q0_arr[14]), -0.04), -0.12, -0.04))
    return qt


def get_airharp_state():
    with _airharp_lock:
        st = dict(_airharp_state)
    return {"ok": True, "busy": _gentle_busy, **st}


def update_airharp_target(angle_deg=0.0, dist_m=1.4, energy=0.5, present=True):
    ang = max(-180.0, min(180.0, float(angle_deg or 0.0)))
    dist = max(0.5, min(2.2, float(dist_m if dist_m is not None else 1.4)))
    en = max(0.0, min(1.0, float(energy or 0.0)))
    pres = bool(present)
    now = time.time()
    with _airharp_lock:
        _airharp_state.update({
            "angle_deg": round(ang, 1),
            "dist_m": round(dist, 3),
            "energy": round(en, 3),
            "present": pres,
            "last_target_ts": now,
        })
        active = bool(_airharp_state["active"])
    return True, {"active": active, "angle_deg": round(ang, 1), "dist_m": round(dist, 3), "present": pres}


def stop_airharp():
    _airharp_stop.set()
    with _airharp_lock:
        was = bool(_airharp_state["active"])
        _airharp_state["last_msg"] = "正在停止并平滑归位" if was else "已停止"
    return True, "隔空空气琴指挥已停止" if was else "隔空空气琴未在运行"


def _run_airharp_worker(dry: bool):
    global _gentle_busy
    t_start = time.perf_counter()
    try:
        if dry:
            while not (_airharp_stop.is_set() or _gentle_stop.is_set() or _dance_stop.is_set()):
                time.sleep(0.05)
            with _airharp_lock:
                _airharp_state["last_msg"] = "干跑模式已结束"
            return

        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.utils.crc import CRC

        ls0 = _latest_lowstate(1.8)
        if ls0 is None:
            raise RuntimeError("收不到 rt/lowstate")
        q0 = np.array([float(ls0.motor_state[i].q) for i in range(NUM_JOINTS)], dtype=float)
        cur_q = q0.copy()
        pub = _get_arm_sdk_pub()
        crc = CRC()
        cmd = unitree_hg_msg_dds__LowCmd_()

        def send_arm(q_tgt, weight):
            qs = np.clip(q_tgt, Q_MIN, Q_MAX).copy()
            qs[12] = float(np.clip(q0[12], Q_MIN[12], Q_MAX[12]))
            qs[13] = 0.0
            qs[14] = float(np.clip(min(float(q0[14]), -0.04), -0.12, -0.04))
            for j in UPPER_JOINTS:
                if j in WAIST_JOINTS:
                    kp_j, kd_j = DANCE_WAIST_KP, DANCE_WAIST_KD
                elif j in (19, 20, 21, 26, 27, 28):
                    kp_j, kd_j = DANCE_WRIST_KP, DANCE_WRIST_KD
                else:
                    kp_j, kd_j = DANCE_ARM_KP, DANCE_ARM_KD
                cmd.motor_cmd[j].tau = 0.0
                cmd.motor_cmd[j].q = float(qs[j])
                cmd.motor_cmd[j].dq = 0.0
                cmd.motor_cmd[j].kp = kp_j
                cmd.motor_cmd[j].kd = kd_j
            cmd.motor_cmd[WEIGHT_JOINT].q = float(np.clip(weight, 0.0, 1.0))
            cmd.crc = crc.Crc(cmd)
            pub.Write(cmd)

        def check_ok():
            if _airharp_stop.is_set() or _gentle_stop.is_set() or _dance_stop.is_set():
                return False, "收到停止"
            ls = _latest_lowstate(1.8)
            if ls is None:
                return False, "lowstate 断流"
            tilt = max(abs(math.degrees(float(ls.imu_state.rpy[0]))),
                       abs(math.degrees(float(ls.imu_state.rpy[1]))))
            if tilt > DANCE_MAX_TILT_DEG:
                return False, f"倾角超限 {tilt:.1f}° > {DANCE_MAX_TILT_DEG}°"
            return True, ""

        log("隔空空气琴指挥模式启动（纯上肢 arm_sdk，腿部零指令，腰部高刚度直立锁定）")
        # 0.8s 平滑接管
        n_in = max(1, int(round(0.8 / ARM_DT)))
        for k in range(n_in):
            ok, why = check_ok()
            if not ok:
                raise RuntimeError(why)
            send_arm(q0, _smooth_cos((k + 1) / n_in))
            time.sleep(ARM_DT)

        max_step = 1.4 * ARM_DT  # 每周期最大关节步长（1.4 rad/s 限速防抖）
        alpha = 0.14             # 低通滤波系数
        while True:
            t_loop = time.perf_counter()
            ok, why = check_ok()
            if not ok:
                log(f"隔空空气琴指挥结束：{why}")
                break
            now_wall = time.time()
            with _airharp_lock:
                fresh = (now_wall - float(_airharp_state["last_target_ts"] or 0.0)) <= 1.2
                ang = float(_airharp_state["angle_deg"])
                dist = float(_airharp_state["dist_m"])
                en = float(_airharp_state["energy"])
                pres = bool(_airharp_state["present"]) and fresh
            tgt = _compute_airharp_target_q(q0, ang, dist, en, pres, time.perf_counter() - t_start)
            delta = (tgt - cur_q) * alpha
            delta = np.clip(delta, -max_step, max_step)
            cur_q = cur_q + delta
            send_arm(cur_q, 1.0)
            remain = ARM_DT - (time.perf_counter() - t_loop)
            if remain > 0.0005:
                time.sleep(remain)

        # 平滑归位并交还 arm_sdk（绝不 Damp）
        src = cur_q.copy()
        n_home = max(1, int(round(0.8 / ARM_DT)))
        for k in range(n_home):
            s = _smooth_cos((k + 1) / n_home)
            send_arm(src * (1.0 - s) + q0 * s, 1.0)
            time.sleep(ARM_DT)
        n_rel = max(1, int(round(0.7 / ARM_DT)))
        for k in range(n_rel):
            send_arm(q0, 1.0 - _smooth_cos((k + 1) / n_rel))
            time.sleep(ARM_DT)
        with _airharp_lock:
            _airharp_state["last_msg"] = "已平滑归位"
    except Exception as e:
        log(f"隔空空气琴指挥异常/中止：{e}")
        with _airharp_lock:
            _airharp_state["last_msg"] = f"中止：{e}"
    finally:
        with _airharp_lock:
            _airharp_state["active"] = False
            _airharp_state["present"] = False
        with _gentle_lock:
            _gentle_busy = False


def start_airharp(dry=False):
    global _gentle_busy
    if not dry:
        ok, msg = init_dds()
        if not ok:
            return False, 503, f"DDS 未就绪：{msg}"
        if not _robot_reachable():
            return False, 503, f"未就绪：ping 不通 {ROBOT_IP}"
        ensure_lowstate_sub()
        age = _lowstate_age_s()
        if age is None or age >= 2.0:
            return False, 503, "未就绪：未收到机器人 lowstate"
    cur_fsm, fsm_diag = _read_fsm_id(timeout=2.5, attempts=2)
    if cur_fsm is None:
        return False, 409, f"无法读取当前 FSM（{fsm_diag or '运控 RPC 无响应'}），拒绝启动隔空空气琴"
    if cur_fsm not in ARM_ONLY_ALLOWED_FSMS:
        return False, 409, (
            f"当前 FSM={cur_fsm} 不在允许站立态 {ARM_ONLY_ALLOWED_FSMS} 内，"
            "拒绝启动隔空空气琴指挥（请先起立站稳）"
        )
    if not dry:
        with _lock:
            ls = _lowstate["msg"]
        if ls is not None:
            tilt = max(abs(math.degrees(float(ls.imu_state.rpy[0]))),
                       abs(math.degrees(float(ls.imu_state.rpy[1]))))
            if tilt > DANCE_INIT_MAX_TILT_DEG:
                return False, 409, f"当前机身倾角 {tilt:.1f}° > {DANCE_INIT_MAX_TILT_DEG}°，拒绝启动隔空空气琴"

    with _lock:
        sess = _session
    if sess and sess.state in ("pending", "releasing", "running"):
        return False, 409, "当前有动作模组正在播放，请先停止"

    with _gentle_lock:
        if _gentle_busy:
            return False, 409, "已有动作/舞蹈正在执行，请先停止"
        _gentle_busy = True
        _gentle_stop.clear()
        _dance_stop.clear()
        _airharp_stop.clear()
        with _airharp_lock:
            _airharp_state.update({
                "active": True,
                "dry": bool(dry),
                "present": False,
                "energy": 0.0,
                "started_at": time.time(),
                "last_target_ts": 0.0,
                "last_msg": "运行中（干跑）" if dry else f"运行中（FSM={cur_fsm}，纯双臂指挥）",
            })

    threading.Thread(
        target=_run_airharp_worker,
        args=(bool(dry),),
        daemon=True,
        name="airharp-conductor",
    ).start()
    return True, 200, (
        "已启动隔空空气琴指挥（干跑）"
        if dry else f"已启动隔空空气琴双臂指挥（FSM={cur_fsm}，腿部零指令，腰部高刚度直立锁定）"
    )


def start_wholebody_dance(dance_id: str, dry: bool = False, speed_scale: float = 1.0,
                          loop: bool = False, sequence=None, max_seconds: float = 0.0):
    global _gentle_busy
    did = str(dance_id or "sway_groove").strip()
    seq_ids = []
    if sequence:
        raw_seq = sequence if isinstance(sequence, (list, tuple)) else [sequence]
        for x in raw_seq:
            sid = str(x or "").strip()
            if sid not in _WHOLEBODY_MAP:
                return False, 400, f"未知全身舞蹈 {sid}，可选：{list(_WHOLEBODY_MAP)}"
            if sid not in seq_ids:
                seq_ids.append(sid)
        if not seq_ids:
            seq_ids = ["sway_groove"]
        did = seq_ids[0]
    else:
        if did not in _WHOLEBODY_MAP:
            return False, 400, f"未知全身舞蹈 {did}，可选：{list(_WHOLEBODY_MAP)}"
        seq_ids = [did]
    dance_def = _WHOLEBODY_MAP[did]
    seq_defs = [_WHOLEBODY_MAP[x] for x in seq_ids]
    use_loop = bool(loop) and not bool(dry)
    try:
        max_s = float(max_seconds or 0.0)
    except (TypeError, ValueError):
        max_s = 0.0
    if max_s <= 0:
        max_s = 120.0
    max_s = max(4.0, min(600.0, max_s))

    ok, msg = init_dds()
    if not ok:
        return False, 503, f"DDS 未就绪：{msg}"
    if not _robot_reachable():
        return False, 503, f"未就绪：ping 不通 {ROBOT_IP}"
    ensure_lowstate_sub()
    age = _lowstate_age_s()
    if age is None or age >= 2.0:
        return False, 503, "未就绪：未收到机器人 lowstate（请确认机器人已上电、网线插好且传感器桥在运行）"

    cur_fsm, fsm_diag = _read_fsm_id(timeout=2.5, attempts=2)
    if cur_fsm is None:
        log(f"读取 FSM 失败（{fsm_diag or '无响应'}），拒绝启动腿部舞蹈")
        return False, 409, (
            f"无法读取当前 FSM（{fsm_diag or '运控 RPC 无响应'}），"
            "拒绝启动腿部舞蹈（请先确认运控链路正常）"
        )
    if DANCE_ARM_ONLY:
        if cur_fsm not in ARM_ONLY_ALLOWED_FSMS:
            return False, 409, (
                f"当前 FSM={cur_fsm} 不在允许站立态 {ARM_ONLY_ALLOWED_FSMS} 内，"
                "拒绝启动双臂配乐手势（请先起立进入 FSM=200/500/501/801/802）"
            )
    elif cur_fsm in DANCE_NO_SPEED_FSMS:
        return False, 409, (
            f"当前 FSM={cur_fsm} 为非行走态（需先起立进入 FSM=200/802 站立平衡态），禁止启动腿部舞蹈"
        )

    with _lock:
        ls = _lowstate["msg"]
    if ls is not None:
        tilt = max(abs(math.degrees(float(ls.imu_state.rpy[0]))),
                   abs(math.degrees(float(ls.imu_state.rpy[1]))))
        if tilt > DANCE_INIT_MAX_TILT_DEG:
            return False, 409, f"当前机身倾角 {tilt:.1f}° > {DANCE_INIT_MAX_TILT_DEG}°，拒绝启动腿部舞蹈"

    with _lock:
        sess = _session
    if sess and sess.state in ("pending", "releasing", "running"):
        return False, 409, "当前有动作模组正在播放，请先停止"

    with _gentle_lock:
        if _gentle_busy:
            return False, 409, "已有动作/舞蹈正在执行，请等它完成或先点停止"
        _gentle_busy = True
        _gentle_stop.clear()
        _dance_stop.clear()
        _dance_state.update({
            "active": True,
            "id": did,
            "label": dance_def["label"],
            "dry": bool(dry),
            "started_at": time.time(),
            "loop": use_loop,
            "sequence": seq_ids if use_loop else [],
            "cycle": 0,
            "max_seconds": max_s if use_loop else 0.0,
        })

    if use_loop:
        threading.Thread(
            target=_run_wholebody_dance_loop_worker,
            args=(seq_defs, float(speed_scale), max_s),
            daemon=True,
            name="wholebody-dance-loop",
        ).start()
        if DANCE_ARM_ONLY:
            tag = f"（FSM={cur_fsm}，纯双臂大幅度配乐手势，腿部零指令、腰部锁定不动，预计 {max_s:.1f}s，曲终自动归位）"
            return True, 200, f"已启动纯双臂配乐手势「{dance_def['label']}」{tag}"
        tag = f"（FSM={cur_fsm}，腿+双臂循环配舞，预计 {max_s:.1f}s，曲终/到时自动收尾）"
        return True, 200, f"已启动循环全身配舞「{dance_def['label']}」{tag}"

    threading.Thread(
        target=_run_wholebody_dance_worker,
        args=(dance_def, bool(dry), float(speed_scale)),
        daemon=True,
        name=f"wholebody-dance-{did}",
    ).start()
    if DANCE_ARM_ONLY:
        tag = "（干跑校验）" if dry else f"（FSM={cur_fsm}，纯双臂大幅度手势，腿部零指令、腰部锁定不动，约 {dance_def['duration']}s）"
        return True, 200, f"已启动纯双臂配乐手势「{dance_def['label']}」{tag}"
    tag = "（干跑校验）" if dry else f"（FSM={cur_fsm}，腿+双臂同步，约 {dance_def['duration']}s）"
    return True, 200, f"已启动全身舞蹈「{dance_def['label']}」{tag}"


def start_gentle_arm(action_id: str, hold_sec: float = 2.4):
    aid = str(action_id or "A").strip().upper()
    if aid not in GENTLE_ACTIONS:
        return False, f"未知轻柔动作 {action_id}，可选：{list(GENTLE_ACTIONS)}"
    ok, msg = _start_upper_body_worker(aid, hold_sec)
    if not ok:
        return False, msg
    return True, f"已触发轻柔动作 {aid}（{GENTLE_ACTIONS[aid]['name']}）"


def _get_arm_action_client():
    global _arm_client_cache
    if _arm_client_cache is not None:
        return _arm_client_cache
    from unitree_sdk2py.g1.arm.g1_arm_action_client import G1ArmActionClient
    c = G1ArmActionClient()
    # 动作查询/下发 ACK 正常都在 1 秒内；超时压到 4 秒，
    # 避免偶发丢包时占满主控台代理超时、页面拿到 503 ReadTimeout
    c.SetTimeout(4.0)
    c.Init()
    # 注册自定义长动作 API 7108（Throw_money / Spin_discs / Scratch_head / Waist_Drum_Dance）
    c._RegistApi(7108, 0)
    _arm_client_cache = c
    return c


def list_firmware_arm_actions():
    """返回完整宇树官方内置动作库（23 标准 + 4 长表演）；连机时顺带从实机刷新，离线返回已采集目录。"""
    live = False
    live_raw = None
    now = time.time()
    if _arm_list_cache["raw"] is not None and (now - _arm_list_cache["ts"]) < 10.0:
        live = True
        live_raw = _arm_list_cache["raw"]
    else:
        try:
            if _robot_reachable(350) and init_dds()[0]:
                c = _get_arm_action_client()
                code, data = c.GetActionList()
                if code == 0 and data:
                    live_raw = json.loads(data) if isinstance(data, str) else data
                    live = True
                    _arm_list_cache.update({"ts": now, "raw": live_raw})
        except Exception:
            live = False
    return True, {
        "live": live,
        "requires_fsm": list(PRESET_VALID_FSMS),
        "note": "FSM∈500/501/801 时由宇树固件自主完成动作；FSM=200 走跑态下自动改用本地等效上肢动作执行（仅腰+双臂，无腿脚指令，倾角>15° 自动中止）；99 释放归位随时可用",
        "presets": list(UNITREE_PRESET_CATALOG),
        "customs": list(UNITREE_CUSTOM_CATALOG),
        "fsm200_local_fallback": sorted(int(k.split(":")[1]) for k in _LOCAL_GESTURES if k.startswith("fw:")),
        "local_customs": [k.split(":", 1)[1] for k in _LOCAL_GESTURES if k.startswith("fwc:")],
        "actions": live_raw,
    }


def trigger_firmware_arm_action(action_id=None, custom_name=None, force=False):
    ok, msg = init_dds()
    if not ok:
        return False, 503, f"DDS 未就绪（请确认插好网线连上机器人）：{msg}"
    is_release = (action_id is not None and int(action_id) == 99)
    cur_fsm, _fsm_diag = _read_fsm_id(timeout=3.0, attempts=2)

    key = None if (force or is_release) else _resolve_local_gesture(action_id, custom_name)
    fsm_ok = (cur_fsm is not None and cur_fsm in PRESET_VALID_FSMS)
    if (not force) and (not is_release) and (not fsm_ok):
        if key:
            return _local_fallback_response(cur_fsm, key)
        return False, 409, (
            f"当前 FSM={cur_fsm} 不支持宇树固件内置动作（需 FSM∈{PRESET_VALID_FSMS}，否则固件报 7404）；"
            f"该动作暂无本地等效轨迹，99 释放归位与轻柔动作 A/B/C 仍可用"
        )

    c = _get_arm_action_client()
    if custom_name:
        rc, _ = c._Call(7108, json.dumps({"action_name": str(custom_name)}))
        if rc == 0:
            log(f"已下发宇树自定义长动作：{custom_name}")
        elif rc != 0 and key:
            return _local_fallback_response(cur_fsm, key, why=f"固件返回 rc={rc}（当前模式不支持内置动作）")
        return (rc == 0), (200 if rc == 0 else 502), f"宇树长表演 {custom_name} -> rc={rc}"
    if action_id is None:
        return False, 400, "缺少 action_id 或 custom_name"
    aid = int(action_id)
    rc = c.ExecuteAction(aid)
    if rc == 0:
        log(f"已下发宇树标准动作：id={aid}")
    elif rc != 0 and key:
        return _local_fallback_response(cur_fsm, key, why=f"固件返回 rc={rc}（当前模式不支持内置动作）")
    return (rc == 0), (200 if rc == 0 else 502), f"宇树标准动作 #{aid} -> rc={rc}"


def _local_fallback_response(cur_fsm, key, why="宇树固件动作需 FSM∈(500,501,801)"):
    """FSM 不在 500/501/801（或固件直接报 7404）时自动降级为本地等效上肢动作。"""
    label = _LOCAL_GESTURES[key]["label"]
    fsm_txt = (f"当前 FSM={cur_fsm}" if cur_fsm is not None else "当前 FSM 未知")
    ok_l, msg_l = _start_upper_body_worker(key, 0.0)
    if ok_l:
        log(f"{fsm_txt} 不支持固件动作（{why}），已自动改用本地等效上肢动作「{label}」")
        return True, 200, (
            f"{fsm_txt}：{why}，已自动改用本地等效上肢动作「{label}」执行"
            f"（仅腰+双臂，无腿脚指令，倾角>15° 自动中止）"
        )
    return False, 409, f"{fsm_txt}：本地等效动作「{label}」未执行：{msg_l}"


# ======================================================================
# 2026-12-22 新增：全流程机身 FSM 管理（冷起立 / 奔跑模式 801 / 轻步态）
#                 + 户外轻步单步点动与多步运动+动作组合规划器
# ======================================================================
FSM_NAMES = {
    0: "零力矩(ZeroTorque)",
    1: "阻尼(Damp)",
    2: "深蹲(Squat)",
    3: "坐姿(Sit)",
    4: "蹲姿锁定(StandUp)",
    200: "站立平衡(Start)",
    500: "准备态(Start500)",
    501: "常规走跑(Walk)",
    702: "仰躺起身(Lie2StandUp)",
    706: "蹲起站(Squat2StandUp)",
    801: "奔跑模式(RunMode)",
    802: "走跑平衡(本机实测)",
}
WALKABLE_FSMS = (200, 501, 801, 802)
KNEE_FREE_NM = 1.0          # 仅 FSM∈(0,1) 且膝力矩 <1.0 N·m 才允许经 1(Damp) 冷起立
MIN_STANDUP_SOC = 20.0      # 电量低于 20% 拒绝起立
MIN_WALK_SOC = 12.0         # 电量低于 12% 拒绝行走

# 官方标准 1.2x 稳步默认速度与硬上限（缓步稳行、无原地踏步、不急冲）
PLAN_DEFAULT_VX = 0.34      # 默认前进/后退官方稳步速度 m/s
PLAN_DEFAULT_VY = 0.18      # 默认侧移稳步速度 m/s
PLAN_DEFAULT_W = 0.55       # 默认干脆转向角速 rad/s（无原地踏步）
PLAN_HARD_VX = 0.46         # 单步/规划器硬线速上限 m/s
PLAN_HARD_VY = 0.26         # 硬侧移上限 m/s
PLAN_HARD_W = 0.78          # 硬角速上限 rad/s
PLAN_RAMP_V = 0.28          # 软启停线加速度 m/s^2（平滑起步不跺脚）
PLAN_RAMP_W = 0.62          # 软启停角加速度 rad/s^2
PLAN_MIN_FRONT_M = 0.45     # 前进时激光雷达前向最小安全距离 m（净宽 ±0.24m，≥5点去噪）

_fsm_diag_cache = {"ts": 0.0, "data": None}
_bringup_lock = threading.Lock()
_bringup_busy = False
_plan_lock = threading.Lock()
_plan_stop = threading.Event()
_plan_state = {
    "active": False,
    "name": "",
    "dry": False,
    "step_idx": 0,
    "total": 0,
    "current_label": "",
    "last_msg": "就绪",
    "started_at": 0.0,
    "finished_at": 0.0,
    "steps_summary": [],
}
_front_obs_cache = {"ts": 0.0, "dist": None, "reason": ""}

OUTDOOR_PLAN_PRESETS = [
    {
        "id": "outdoor_light_check",
        "name": "预设1：官方稳步首测（前行1.0m→挥手→退回）",
        "desc": "官方标准步态（速档1+抬脚0.06m），稳步缓行前进 1.0m，停稳挥手致意，再稳步退回归位",
        "steps": [
            {"type": "gait", "label": "官方标准步态（速档1+抬脚0.06m）", "swing_height": 0.06, "speed_mode": 1, "balance_mode": 0},
            {"type": "tts", "label": "播报出发提示", "text": "开始官方标准稳步测试，请保持安全距离。"},
            {"type": "move", "label": "官方稳步前进 1.0m", "direction": "forward", "dist_m": 1.0, "speed": 0.34},
            {"type": "wait", "label": "停稳 1.2s", "sec": 1.2},
            {"type": "arm_action", "label": "挥手打招呼(#25)", "action_id": 25},
            {"type": "wait", "label": "停稳 1.2s", "sec": 1.2},
            {"type": "move", "label": "稳步后退 0.8m 归位", "direction": "backward", "dist_m": 0.8, "speed": 0.26},
        ],
    },
    {
        "id": "outdoor_turn_welcome",
        "name": "预设2：干脆转向迎宾（左转45°→欢迎→右转回正→比心）",
        "desc": "标准转向 0.55 rad/s + 迎宾动作 + 比心，停稳再做动作、彻底无原地踏步",
        "steps": [
            {"type": "gait", "label": "官方标准步态（速档1+抬脚0.06m）", "swing_height": 0.06, "speed_mode": 1, "balance_mode": 0},
            {"type": "turn", "label": "标准左转 45°", "direction": "left", "deg": 45, "omega": 0.55},
            {"type": "wait", "label": "停稳 1.0s", "sec": 1.0},
            {"type": "gentle_arm", "label": "双臂展开欢迎(B)", "action_id": "B", "hold_sec": 2.0},
            {"type": "turn", "label": "标准右转 45° 回正", "direction": "right", "deg": 45, "omega": 0.55},
            {"type": "wait", "label": "停稳 1.0s", "sec": 1.0},
            {"type": "arm_action", "label": "双手比心(#20)", "action_id": 20},
        ],
    },
    {
        "id": "outdoor_mini_patrol_show",
        "name": "预设3：稳步巡游表演（前1.2m→摇摆舞→致谢）",
        "desc": "官方稳步前行 1.2m → 停稳再舞 → 致谢稳站",
        "steps": [
            {"type": "gait", "label": "官方标准步态（速档1+抬脚0.06m）", "swing_height": 0.06, "speed_mode": 1, "balance_mode": 0},
            {"type": "move", "label": "稳步前进 1.2m", "direction": "forward", "dist_m": 1.2, "speed": 0.36},
            {"type": "wait", "label": "停稳 1.5s", "sec": 1.5},
            {"type": "dance", "label": "轻柔左右摇摆舞(0.5x)", "dance_id": "sway_groove", "speed_scale": 0.9},
            {"type": "wait", "label": "停稳 1.0s", "sec": 1.0},
            {"type": "gentle_arm", "label": "右手抚胸致谢(C)", "action_id": "C", "hold_sec": 2.0},
        ],
    },
    {
        "id": "corridor_roundtrip_loop",
        "name": "预设4：走廊 2.5m 往返循环（直行2.5m→掉头180°→返回2.5m→回正）",
        "desc": "官方1.2x稳步+IMU航向闭环+里程计位移闭环：走廊直行2.5m → 停稳掉头180° → 返回2.5m → 掉头回正稳站",
        "steps": [
            {"type": "move", "label": "走廊稳步去程 2.5m", "direction": "forward", "dist_m": 2.5, "speed": 0.34},
            {"type": "wait", "label": "停稳 1.2s", "sec": 1.2},
            {"type": "turn", "label": "走廊原地左掉头 180°", "direction": "left", "deg": 180, "omega": 0.65},
            {"type": "wait", "label": "停稳 1.2s", "sec": 1.2},
            {"type": "move", "label": "走廊稳步返程 2.5m", "direction": "forward", "dist_m": 2.5, "speed": 0.34},
            {"type": "wait", "label": "停稳 1.2s", "sec": 1.2},
            {"type": "turn", "label": "原地左转 180° 归位待命", "direction": "left", "deg": 180, "omega": 0.65},
        ],
    },
    {
        "id": "demo_walk_and_introduce",
        "name": "预设5：展演闭环·走一圈+挥手自我介绍（~45秒）",
        "desc": "官方1.2x稳步前行1.5m → 停稳挥手+离线语音自我介绍 → 180°掉头返程1.5m → 回正致谢（全流程约45秒，遇障0.45m自动停）",
        "steps": [
            {"type": "move", "label": "稳步走近观众 1.5m", "direction": "forward", "dist_m": 1.5, "speed": 0.34},
            {"type": "wait", "label": "双脚停稳 1.0s", "sec": 1.0},
            {"type": "tts", "label": "语音：自我介绍打招呼", "text": "大家好，我是时迁，很高兴见到大家！我搭载了激光雷达自主避障、视觉画线寻路和本地人工智能大脑，欢迎大家体验互动！"},
            {"type": "gentle_arm", "label": "右臂温柔挥手(A)", "action_id": "A", "hold_sec": 3.0},
            {"type": "wait", "label": "稳站播完介绍 3.5s", "sec": 3.5},
            {"type": "turn", "label": "原地左掉头 180°", "direction": "left", "deg": 180, "omega": 0.65},
            {"type": "wait", "label": "掉头停稳 1.0s", "sec": 1.0},
            {"type": "move", "label": "稳步返回起点 1.5m", "direction": "forward", "dist_m": 1.5, "speed": 0.34},
            {"type": "wait", "label": "归位停稳 1.0s", "sec": 1.0},
            {"type": "turn", "label": "原地左转 180° 面向观众", "direction": "left", "deg": 180, "omega": 0.65},
            {"type": "wait", "label": "停稳致谢 0.8s", "sec": 0.8},
            {"type": "tts", "label": "语音：演示完成致谢", "text": "巡场演示完成，谢谢大家！随时可以和我说话互动哦！"},
            {"type": "gentle_arm", "label": "右手抚胸致谢(C)", "action_id": "C", "hold_sec": 2.5},
        ],
    },
]


def _body_metrics():
    """从最近 lowstate 快照提取膝力矩、倾角、电量、雷达在线与数据年龄。"""
    age = _lowstate_age_s()
    with _lock:
        ls = _lowstate["msg"]
    if ls is None or age is None:
        return {"age_s": age, "body_ok": False, "knee_tau": None, "tilt_deg": None,
                "soc": None, "lidar_online": False}
    tilt = max(abs(math.degrees(float(ls.imu_state.rpy[0]))),
               abs(math.degrees(float(ls.imu_state.rpy[1]))))
    knee = None
    if len(ls.motor_state) >= 10:
        knee = round(abs(float(ls.motor_state[3].tau)) + abs(float(ls.motor_state[9].tau)), 2)
    return {
        "age_s": age,
        "body_ok": age < 2.0,
        "knee_tau": knee,
        "tilt_deg": round(tilt, 2),
        "soc": ls.soc,
        "lidar_online": bool(ls.lidar_online),
    }


def _pose_diag(fsm_id, knee_tau, tilt_deg, soc, arm_sdk):
    """返回统一姿态诊断，明确告知当前能不能走/能不能冷起立/需不需要释放 arm_sdk。"""
    if fsm_id is None:
        return {
            "code": "fsm_unknown",
            "can_walk": False,
            "can_standup": False,
            "allow_damp": False,
            "msg": "暂未读到固件 FSM（请确认机器人上电、网线/Wi-Fi 连通且传感器桥在线）",
        }
    if soc is not None and soc < MIN_WALK_SOC:
        return {
            "code": "low_battery",
            "can_walk": False,
            "can_standup": False,
            "allow_damp": False,
            "msg": f"电量仅 {soc}%（低于 {MIN_WALK_SOC:.0f}% 红线），禁止运动",
        }
    if fsm_id in WALKABLE_FSMS:
        mode_hint = "（奔跑模式·全套动作原生可用）" if fsm_id == 801 else "（可走态·可切奔跑模式 801）"
        return {
            "code": "ok",
            "can_walk": True,
            "can_standup": False,
            "allow_damp": False,
            "msg": f"已在可走态 FSM={fsm_id} {FSM_NAMES.get(fsm_id, '')}{mode_hint}",
        }
    if fsm_id in (0, 1):
        if soc is not None and soc < MIN_STANDUP_SOC:
            return {
                "code": "low_battery_standup",
                "can_walk": False,
                "can_standup": False,
                "allow_damp": False,
                "msg": f"FSM={fsm_id}，但电量 {soc}% < {MIN_STANDUP_SOC:.0f}%，不建议冷起立",
            }
        if knee_tau is not None and knee_tau < KNEE_FREE_NM:
            extra = "（检测到 arm_sdk=true，起立前将自动释放）" if arm_sdk is True else ""
            return {
                "code": "need_standup",
                "can_walk": False,
                "can_standup": True,
                "allow_damp": True,
                "msg": f"FSM={fsm_id}（{FSM_NAMES.get(fsm_id, '?')}），膝力矩 {knee_tau:.2f} N·m 未承重，可安全一键冷起立{extra}",
            }
        return {
            "code": "loaded_idle",
            "can_walk": False,
            "can_standup": False,
            "allow_damp": False,
            "msg": f"FSM={fsm_id} 但膝力矩 {knee_tau} N·m 在承重，严禁自动 Damp 卸力，请确认姿态或用手柄处理",
        }
    if fsm_id in (4, 500, 706):
        return {
            "code": "need_standup",
            "can_walk": False,
            "can_standup": True,
            "allow_damp": False,
            "msg": f"FSM={fsm_id}（{FSM_NAMES.get(fsm_id, '?')}），可直接起立进入站立平衡/奔跑模式（无需 Damp）",
        }
    if fsm_id == 702:
        return {
            "code": "stuck_702",
            "can_walk": False,
            "can_standup": False,
            "allow_damp": False,
            "msg": "FSM=702（仰躺起身终态锁），固件可能拒绝切换，建议确认姿态或重启机器人",
        }
    return {
        "code": "static_other",
        "can_walk": False,
        "can_standup": False,
        "allow_damp": False,
        "msg": f"当前 FSM={fsm_id}（{FSM_NAMES.get(fsm_id, '静态模式')}），不可发速度；绝不自动卸力，请先切换姿态",
    }


def read_robot_fsm_status(cache_seconds=0.0):
    """只读查询固件 FSM、步态参数、arm_sdk 状态与姿态诊断。绝不发送任何运动/切换命令。"""
    now = time.time()
    if cache_seconds > 0 and _fsm_diag_cache["data"] is not None and (now - _fsm_diag_cache["ts"]) < cache_seconds:
        d = dict(_fsm_diag_cache["data"])
        d["body"] = _body_metrics()
        return d

    ensure_lowstate_sub()
    body = _body_metrics()
    reachable = _robot_reachable(400)
    dds_ok = _dds_ready["ok"] or init_dds()[0]
    out = {
        "ok": True,
        "reachable": reachable,
        "dds_ok": bool(dds_ok),
        "fsm": None,
        "fsm_name": "未知",
        "fsm_mode": None,
        "balance_mode": None,
        "swing_height": None,
        "stand_height": None,
        "arm_sdk_active": None,
        "mode_name": None,
        "body": body,
        "bringup_busy": _bringup_busy,
        "gait_defaults": {
            "speed_mode": 1,
            "swing_height": DANCE_SWING_HEIGHT,
            "balance_mode": 0,
            "dance_amp_scale": DANCE_AMP_SCALE,
            "plan_vx": PLAN_DEFAULT_VX,
            "plan_w": PLAN_DEFAULT_W,
        },
        "ts": now,
    }
    if reachable and dds_ok:
        try:
            lc = _get_loco_client(timeout=2.0)
            with _rpc_client_lock:
                for api_id, key in (
                    (7001, "fsm"),
                    (7002, "fsm_mode"),
                    (7003, "balance_mode"),
                    (7004, "swing_height"),
                    (7005, "stand_height"),
                    (7007, "arm_sdk_active"),
                ):
                    try:
                        rc, raw = lc._Call(api_id, "{}")
                        if rc == 0 and raw:
                            val = json.loads(raw).get("data")
                            if key == "fsm" and val is not None:
                                out["fsm"] = int(val)
                                out["fsm_name"] = FSM_NAMES.get(int(val), f"FSM {val}")
                            else:
                                out[key] = val
                    except Exception:  # noqa: BLE001
                        pass
        except Exception as e:  # noqa: BLE001
            out["rpc_err"] = str(e)
        out["mode_name"] = _check_robot_mode(timeout=1.2, cache_seconds=3.0)

    out["diag"] = _pose_diag(
        out["fsm"], body.get("knee_tau"), body.get("tilt_deg"),
        body.get("soc"), out.get("arm_sdk_active"),
    )
    _fsm_diag_cache.update({"ts": time.time(), "data": dict(out)})
    return out


def release_arm_sdk_control():
    """向 rt/arm_sdk 发送 weight=0 释放上肢 SDK 占权（绝不发 Damp，不移动腿部）。"""
    ok_d, msg_d = init_dds()
    if not ok_d:
        return False, f"DDS 未就绪：{msg_d}"
    ensure_lowstate_sub()
    ls = _latest_lowstate(1.0)
    try:
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.utils.crc import CRC
        pub = _get_arm_sdk_pub()
        crc = CRC()
        cmd = unitree_hg_msg_dds__LowCmd_()
        for j in UPPER_JOINTS:
            q_now = float(ls.motor_state[j].q) if (ls is not None and j < len(ls.motor_state)) else 0.0
            cmd.motor_cmd[j].tau = 0.0
            cmd.motor_cmd[j].q = q_now
            cmd.motor_cmd[j].dq = 0.0
            cmd.motor_cmd[j].kp = 0.0
            cmd.motor_cmd[j].kd = 0.0
        cmd.motor_cmd[WEIGHT_JOINT].q = 0.0
        cmd.crc = crc.Crc(cmd)
        for _ in range(10):
            pub.Write(cmd)
            time.sleep(0.02)
        _fsm_diag_cache["ts"] = 0.0
        log("已发送 rt/arm_sdk weight=0 释放上肢 SDK 占权")
        return True, "已释放 arm_sdk 占权（weight=0）"
    except Exception as e:  # noqa: BLE001
        return False, f"释放 arm_sdk 失败：{type(e).__name__}: {e}"


def _set_fsm_and_wait(loco, target: int, wait_s: float, label: str, steps_log: list):
    """下发 SetFsmId 并轮询 GetFsmId 确认真实切换（code=0 不代表已生效）。"""
    try:
        with _rpc_client_lock:
            rc = int(loco.SetFsmId(int(target)))
    except Exception as e:  # noqa: BLE001
        steps_log.append({"target": target, "name": FSM_NAMES.get(target, "?"), "rc": str(e), "ok": False})
        return False, f"{label}：SetFsmId({target}) 异常 {e}"

    t0 = time.time()
    poll_s = 2.5 if rc != 0 else float(wait_s)
    last_f = None
    while time.time() - t0 < poll_s:
        time.sleep(0.25)
        f, _ = _read_fsm_id(timeout=2.0, attempts=1)
        last_f = f
        if f == int(target):
            steps_log.append({"target": target, "name": FSM_NAMES.get(target, "?"), "rc": rc, "ok": True})
            log(f"FSM 切换成功：{label} -> FSM={target} ({FSM_NAMES.get(target, '?')})")
            return True, f"已进入 FSM={target}（{FSM_NAMES.get(target, '?')}）"
    steps_log.append({"target": target, "name": FSM_NAMES.get(target, "?"), "rc": rc, "actual": last_f, "ok": False})
    return False, f"{label} 未生效（rc={rc}，读回 FSM={last_f}）"


def bringup_robot(target_mode="run", apply_gentle=True):
    """安全冷起立并进入奔跑/走跑模式：
      · 铁律 2：仅 FSM∈(0,1) 且实测膝力矩 < 1.0 N·m（确认未承重）才允许 0→1→4→200；站立态绝不 Damp
      · 起立前自动检查并释放占权的 arm_sdk（API 7007）
      · target_mode='run'：站稳 200 后优先切奔跑模式 FSM=801（固件若拒绝则安全保留在 200/802）
      · 站稳后立即套用轻步态（speed_mode=0 最小档 + swing_height=0.03 + balance_mode=0）
    """
    global _bringup_busy
    tmode = str(target_mode or "run").strip().lower()
    if tmode not in ("run", "walk"):
        return False, 400, {"msg": f"未知目标模式 {target_mode}，可选 run(奔跑801) / walk(站立200)"}

    ok_d, msg_d = init_dds()
    if not ok_d:
        return False, 503, {"msg": f"DDS 未就绪：{msg_d}"}
    if not _robot_reachable():
        return False, 503, {"msg": f"ping 不通 {ROBOT_IP}"}
    ensure_lowstate_sub()

    with _bringup_lock:
        if _bringup_busy:
            return False, 409, {"msg": "已有起立/模式切换正在执行，请稍候"}
        _bringup_busy = True

    steps_log = []
    try:
        st = read_robot_fsm_status(cache_seconds=0.0)
        cur = st.get("fsm")
        body = st.get("body") or {}
        knee = body.get("knee_tau")
        soc = body.get("soc")
        arm_sdk = st.get("arm_sdk_active")

        if not body.get("body_ok"):
            return False, 503, {"msg": "未收到新鲜 lowstate（请先确认传感器桥 5011 在线）", "steps": steps_log}
        if cur is None:
            return False, 502, {"msg": "无法读取当前 FSM（运控 RPC 无响应）", "steps": steps_log}
        if soc is not None and soc < MIN_STANDUP_SOC and cur not in WALKABLE_FSMS:
            return False, 409, {"msg": f"当前电量 {soc}% < {MIN_STANDUP_SOC:.0f}%，禁止冷起立", "steps": steps_log}

        loco = _get_loco_client(timeout=2.5)
        if arm_sdk is True and cur not in (702,):
            ok_r, msg_r = release_arm_sdk_control()
            steps_log.append({"target": "arm_sdk=0", "name": "释放arm_sdk", "ok": ok_r, "msg": msg_r})

        if cur in WALKABLE_FSMS:
            steps_log.append({"target": cur, "name": FSM_NAMES.get(cur, "?"), "ok": True, "msg": "已在可走态"})
        elif cur in (4, 500, 706):
            ok_s, msg_s = _set_fsm_and_wait(loco, 200, 6.0, "蹲姿/准备→站立平衡(200)", steps_log)
            if not ok_s:
                return False, 409, {"msg": msg_s, "fsm": cur, "steps": steps_log}
        elif cur in (0, 1):
            # ★ 铁律 2 硬闸：必须确认未承重才允许经 1(Damp) 起立
            if knee is None or knee >= KNEE_FREE_NM:
                return False, 409, {
                    "msg": f"FSM={cur} 但膝力矩 {knee} N·m ≥ {KNEE_FREE_NM}，严禁自动发 Damp 卸力！请确认未承重或用手柄处理",
                    "fsm": cur, "knee_tau": knee, "steps": steps_log,
                }
            if cur == 0:
                ok_s, msg_s = _set_fsm_and_wait(loco, 1, 3.0, "零力矩→阻尼中转(1)", steps_log)
                if not ok_s:
                    return False, 409, {"msg": msg_s, "fsm": cur, "steps": steps_log}
            ok_s, msg_s = _set_fsm_and_wait(loco, 4, 10.0, "阻尼→起立锁定(4)", steps_log)
            if not ok_s:
                return False, 409, {"msg": msg_s, "fsm": 1, "steps": steps_log}
            ok_s, msg_s = _set_fsm_and_wait(loco, 200, 6.0, "起立锁定→站立平衡(200)", steps_log)
            if not ok_s:
                return False, 409, {"msg": msg_s, "fsm": 4, "steps": steps_log}
        else:
            return False, 409, {
                "msg": f"当前 FSM={cur}（{FSM_NAMES.get(cur, '?')}），绝不自动发 Damp 卸力；请先确认姿态或用手柄切到站立/走跑态",
                "fsm": cur, "steps": steps_log,
            }

        f_now, _ = _read_fsm_id(timeout=2.0, attempts=2)
        run_note = ""
        if tmode == "run" and f_now != 801:
            ok_run, msg_run = _set_fsm_and_wait(loco, 801, 3.0, "进入奔跑模式(801)", steps_log)
            f_now, _ = _read_fsm_id(timeout=2.0, attempts=2)
            if ok_run:
                run_note = "，已进入奔跑模式 FSM=801"
            else:
                run_note = f"（尝试切 801 未变更：{msg_run}；已安全保持在可走态 FSM={f_now}）"

        gait_res = None
        if apply_gentle and f_now not in DANCE_NO_SPEED_FSMS:
            gait_res = _apply_gentle_gait(loco, swing_height=DANCE_SWING_HEIGHT, speed_mode=1, balance_mode=0)
            steps_log.append({"target": "gentle_gait", "name": "官方标准步态(speed_mode=1, swing=0.06)", "ok": bool(gait_res.get("ok"))})

        _fsm_diag_cache["ts"] = 0.0
        ok_final = (f_now is not None and f_now in WALKABLE_FSMS)
        msg_final = (
            f"起立就绪：FSM={f_now}（{FSM_NAMES.get(f_now, '?')}）{run_note}"
            + (" · 已套用轻步态（最小速档0 + 低抬脚）" if (gait_res and gait_res.get("ok")) else "")
        )
        return ok_final, (200 if ok_final else 409), {
            "msg": msg_final, "fsm": f_now, "fsm_name": FSM_NAMES.get(f_now, "?"),
            "steps": steps_log, "gait": gait_res,
        }
    finally:
        with _bringup_lock:
            _bringup_busy = False


def switch_robot_fsm(mode: str):
    """安全模式切换（支持 run/801、walk/200、stop、release_arm；绝不允许对承重机发 Damp/ZeroTorque/702）。"""
    m = str(mode or "").strip().lower()
    if m in ("damp", "1", "0", "zerotorque", "zero_torque", "702", "lie2standup"):
        return False, 403, {"msg": "铁律 2 保护：控制台严禁主动下发 Damp(1)/ZeroTorque(0)/702，防止站立拍倒！"}
    if m == "stop":
        _gentle_stop.set()
        _dance_stop.set()
        _plan_stop.set()
        stop_play()
        _stop_loco_safely()
        return True, 200, {"msg": "已执行安全停步（StopMove）并中止当前动作/规划（未卸力）"}
    if m == "release_arm":
        ok_r, msg_r = release_arm_sdk_control()
        try:
            c = _get_arm_action_client()
            c.ExecuteAction(99)
        except Exception:  # noqa: BLE001
            pass
        return ok_r, (200 if ok_r else 502), {"msg": msg_r + " + 已尝试 99 归位"}

    target = 801 if m in ("run", "801", "running") else (200 if m in ("walk", "200", "stand") else None)
    if target is None:
        return False, 400, {"msg": f"不支持的切换目标 {mode}，可选 run(801) / walk(200) / stop / release_arm"}

    ok_d, msg_d = init_dds()
    if not ok_d:
        return False, 503, {"msg": f"DDS 未就绪：{msg_d}"}
    if not _robot_reachable():
        return False, 503, {"msg": f"ping 不通 {ROBOT_IP}"}

    st = read_robot_fsm_status(cache_seconds=0.0)
    cur = st.get("fsm")
    if cur is None:
        return False, 502, {"msg": "无法读取当前 FSM，拒绝盲切"}
    if cur in (0, 1, 2, 3, 702):
        return False, 409, {"msg": f"当前 FSM={cur}（{FSM_NAMES.get(cur, '?')}），请先使用「一键冷起立」进入站立平衡态后再切换"}
    if cur == target:
        gait = _apply_gentle_gait(None, swing_height=DANCE_SWING_HEIGHT, speed_mode=1, balance_mode=0)
        return True, 200, {
            "msg": f"当前已在 FSM={target}（{FSM_NAMES.get(target, '?')}），已刷新官方标准步态（速档1·抬脚0.06m）",
            "fsm": cur, "gait": gait,
        }

    steps_log = []
    if st.get("arm_sdk_active") is True:
        release_arm_sdk_control()
    loco = _get_loco_client(timeout=2.5)
    _stop_loco_safely(loco)
    ok_s, msg_s = _set_fsm_and_wait(loco, target, 3.5, f"切换到 {FSM_NAMES.get(target, target)}", steps_log)
    f_now, _ = _read_fsm_id(timeout=2.0, attempts=2)
    gait = None
    if f_now is not None and f_now not in DANCE_NO_SPEED_FSMS:
        gait = _apply_gentle_gait(loco, swing_height=DANCE_SWING_HEIGHT, speed_mode=1, balance_mode=0)
    _fsm_diag_cache["ts"] = 0.0
    if ok_s:
        return True, 200, {
            "msg": f"已切换到 FSM={f_now}（{FSM_NAMES.get(f_now, '?')}）并套用轻柔步态（最小速档0）",
            "fsm": f_now, "steps": steps_log, "gait": gait,
        }
    return False, 409, {
        "msg": f"切换 FSM={target} 未生效（{msg_s}），当前保持 FSM={f_now}（{FSM_NAMES.get(f_now, '?')}）",
        "fsm": f_now, "steps": steps_log, "gait": gait,
    }


def _front_obstacle_dist_m():
    """优先读传感器桥 /lidar/obstacles（防盲区假安全 + 过期停步）；仅 404 旧版桥接时回退 /lidar/cloud 并校验新鲜度。"""
    now = time.time()
    if (now - _front_obs_cache["ts"]) < 0.35:
        return _front_obs_cache["dist"]
    dist = None
    reason = ""
    need_fallback = False
    try:
        with urllib.request.urlopen(SENSOR_URL + "/lidar/obstacles", timeout=0.35) as r:
            o = json.load(r)
        if o.get("ok"):
            age = o.get("frame_age_ms")
            if age is None or float(age) >= 2500.0:
                dist = 0.0
                reason = "雷达避障数据过期(>2.5s)"
            else:
                fc = o.get("front_corridor_m")
                if fc is not None:
                    dist = round(float(fc), 3)
                elif o.get("front_blind") and o.get("front_memory_m") is not None:
                    dist = round(float(o["front_memory_m"]), 3)
                elif o.get("danger_level") == "unknown" or float(o.get("coverage") or 0.0) < 0.50:
                    dist = 0.0
                    reason = "雷达覆盖率不足/未知盲区(防假安全)"
                else:
                    dist = 9.9
            _front_obs_cache.update({"ts": now, "dist": dist, "reason": reason})
            return dist
    except urllib.error.HTTPError as e:
        if e.code == 404:
            need_fallback = True
    except Exception:  # noqa: BLE001
        pass

    if not need_fallback:
        _front_obs_cache.update({"ts": now, "dist": None, "reason": ""})
        return None

    try:
        with urllib.request.urlopen(SENSOR_URL + "/lidar/cloud?max=3000&range=3.5", timeout=0.5) as r:
            d = json.load(r)
        ts_c = float(d.get("ts") or 0.0)
        if ts_c > 0 and (now - ts_c) > 2.5:
            dist = 0.0
            reason = "雷达点云过期(>2.5s)"
            _front_obs_cache.update({"ts": now, "dist": dist, "reason": reason})
            return dist
        pts = d.get("points") or []
        xs = []
        for p in pts:
            if len(p) < 3:
                continue
            x, y, z = float(p[0]), float(p[1]), float(p[2])
            if z < 0.15 or z > 1.00:
                continue
            if x <= 0.24 or abs(y) > 0.24:
                continue
            if (x * x + y * y) < 0.0784:  # r < 0.28m 自反射剔除
                continue
            xs.append(x)
        if len(xs) >= 5:
            xs.sort()
            dist = round(xs[4], 3)  # 第 5 近点，彻底剔除 1~4 个散乱噪点
        else:
            dist = 9.9
    except Exception:  # noqa: BLE001
        dist = None
    _front_obs_cache.update({"ts": now, "dist": dist, "reason": reason})
    return dist


def _wrap_angle_rad(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _read_imu_yaw_rad():
    ls = _latest_lowstate(1.5)
    if ls is None:
        return None
    try:
        return float(ls.imu_state.rpy[2])
    except Exception:  # noqa: BLE001
        return None


def _read_nav_odom_xy():
    """可选读取 5020 的实时里程计 (x, y)，失败返回 None（绝不阻塞控制环）。"""
    try:
        with urllib.request.urlopen("http://127.0.0.1:5020/api/state", timeout=0.18) as r:
            d = json.load(r)
        nav = d.get("nav") or {}
        pose = nav.get("pose")
        if isinstance(pose, (list, tuple)) and len(pose) >= 2:
            return float(pose[0]), float(pose[1])
    except Exception:  # noqa: BLE001
        pass
    return None


def _send_soft_velocity_segment(loco, vx, vy, om, dur_s, check_ok_fn, dry=False,
                                target_dist_m=None, target_rad=None):
    """按对称软斜坡发送一段官方稳步速度（含 FSM=802 1.3s 起步换重补偿 + 实测闭环）：
      - 直线行走自动启用 200Hz IMU 航向闭环纠偏（防右偏、稳穿门框）
      - 转向自动启用 IMU 航向角闭环（转到目标角度即停，不欠转也不过转）
      - 前进支持 5020 里程计实测位移闭环（达标立即优雅收尾）+ 标定时长兜底
      - 所有 LocoClient RPC 加锁执行，避免与 /state 轮询抢通道卡顿
    """
    vx = max(-PLAN_HARD_VX, min(PLAN_HARD_VX, float(vx)))
    vy = max(-PLAN_HARD_VY, min(PLAN_HARD_VY, float(vy)))
    om = max(-PLAN_HARD_W, min(PLAN_HARD_W, float(om)))
    dur_s = max(0.4, min(28.0, float(dur_s)))

    ramp = min(0.35, dur_s * 0.20)
    t0 = time.perf_counter()
    tick = 0
    yaw0 = _read_imu_yaw_rad()
    prev_yaw = yaw0
    acc_yaw = 0.0
    odom0 = _read_nav_odom_xy() if (target_dist_m is not None and not dry) else None
    odom_poll_t = 0.0
    odom_dist = 0.0
    odom_moved = False
    straight_hold = (abs(vx) > 0.02 and abs(om) < 1e-4 and abs(vy) < 1e-4 and yaw0 is not None)
    end_reason = "time"

    # 若里程计始终静止/不可用，退回含 1.35s 换重起步延迟的标定时长，避免既不超跑也不欠跑
    spd_abs = max(abs(vx), abs(vy))
    fallback_dur = dur_s
    if target_dist_m is not None and spd_abs > 0.02:
        fallback_dur = min(dur_s, max(1.6, float(target_dist_m) / (spd_abs * 0.82) + 1.55))

    try:
        # BalanceMode=1(ContinuousGait) 才会迈步；BalanceMode=0 是静态平衡稳站，收到速度也原地不动
        if not dry and loco is not None:
            try:
                with _rpc_client_lock:
                    loco.SetBalanceMode(1)
            except Exception:  # noqa: BLE001
                pass
        while True:
            elapsed = time.perf_counter() - t0
            if elapsed >= dur_s:
                end_reason = "time"
                break
            ok, why = check_ok_fn(vx > 0.01)
            if not ok:
                return False, why

            cur_yaw = _read_imu_yaw_rad()
            if cur_yaw is not None and prev_yaw is not None:
                acc_yaw += _wrap_angle_rad(cur_yaw - prev_yaw)
                prev_yaw = cur_yaw

            # 转向角度闭环：实测 IMU 转角达到目标角度（留 0.10 rad 惯性收尾）即平滑停步
            if target_rad is not None and target_rad > 0.05 and cur_yaw is not None:
                if abs(acc_yaw) >= (float(target_rad) - 0.10):
                    end_reason = f"imu_yaw({math.degrees(abs(acc_yaw)):.1f}°)"
                    break

            # 直线位移闭环（每 0.12s 读一次 5020 里程计；达标留 0.08m 惯性收尾即停）
            if target_dist_m is not None and not dry and odom0 is not None and (elapsed - odom_poll_t) >= 0.12:
                odom_poll_t = elapsed
                oxy = _read_nav_odom_xy()
                if oxy is not None:
                    odom_dist = math.hypot(oxy[0] - odom0[0], oxy[1] - odom0[1])
                    if odom_dist >= 0.04:
                        odom_moved = True
                    if odom_dist >= max(0.08, float(target_dist_m) - 0.08) and elapsed >= 0.9:
                        end_reason = f"odom({odom_dist:.2f}m)"
                        break

            # 里程计不可用/冻结时启用含 1.35s 换重起步补偿的标定时长
            if target_dist_m is not None and (not odom_moved) and elapsed >= fallback_dur:
                end_reason = f"calib_time({elapsed:.2f}s)"
                break

            if elapsed < ramp:
                k = _smooth_cos(elapsed / ramp)
            elif (target_dist_m is None and target_rad is None) and elapsed > (dur_s - ramp):
                k = _smooth_cos((dur_s - elapsed) / ramp)
            elif target_dist_m is not None and odom_moved and (float(target_dist_m) - odom_dist) < 0.22:
                # 近目标最后 22cm 温和减速，不急刹不跺脚
                k = max(0.65, (float(target_dist_m) - odom_dist) / 0.22)
            elif target_rad is not None and cur_yaw is not None and (float(target_rad) - abs(acc_yaw)) < 0.25:
                k = max(0.70, (float(target_rad) - abs(acc_yaw)) / 0.25)
            else:
                k = 1.0
            cvx, cvy, com = vx * k, vy * k, om * k

            # 官方走跑模式有效迈步保护：巡航阶段跨过低速踏步死区，确保稳健迈步与清晰转向
            if k >= 0.65 and 0.005 < abs(cvx) < 0.22:
                cvx = math.copysign(0.22, cvx)
            if k >= 0.65 and abs(cvx) < 0.01 and 0.01 < abs(com) < 0.45:
                com = math.copysign(0.45, com)

            # 直线行走 200Hz IMU 航向保持：微幅纠偏防止跑偏撞门框
            if straight_hold and cur_yaw is not None and k >= 0.40:
                yaw_err = _wrap_angle_rad(cur_yaw - yaw0)
                com = max(-0.22, min(0.22, -0.95 * yaw_err))

            if not dry and loco is not None:
                try:
                    with _rpc_client_lock:
                        rc = loco.SetVelocity(cvx, cvy, com, 0.70)
                        if rc in (3104, 3105):
                            time.sleep(0.02)
                            loco.SetVelocity(cvx, cvy, com, 0.70)
                except Exception:  # noqa: BLE001
                    pass
            tick += 1
            remain = (t0 + tick * 0.08) - time.perf_counter()
            if remain > 0:
                time.sleep(min(0.08, remain))
    finally:
        if not dry and loco is not None:
            _stop_loco_safely(loco)
    elapsed_tot = time.perf_counter() - t0
    if not dry:
        if odom0 is not None:
            oxy = _read_nav_odom_xy()
            if oxy is not None:
                odom_dist = math.hypot(oxy[0] - odom0[0], oxy[1] - odom0[1])
        log(f"单段执行完成：{end_reason} | 耗时 {elapsed_tot:.2f}s | odom位移 {odom_dist:.2f}m | Δyaw {math.degrees(acc_yaw):+.1f}°")
    return True, "ok"


def _normalize_plan_steps(raw_steps):
    """校验并标准化规划步骤列表，返回 (ok, err_or_steps)。"""
    if not isinstance(raw_steps, list) or not raw_steps:
        return False, "规划步骤列表不能为空"
    if len(raw_steps) > 40:
        return False, "单次规划最多支持 40 步"
    out = []
    for i, s in enumerate(raw_steps):
        if not isinstance(s, dict):
            return False, f"第 {i + 1} 步格式错误"
        st = str(s.get("type") or "").strip().lower()
        if st == "move":
            direction = str(s.get("direction") or "forward").strip().lower()
            if direction not in ("forward", "backward", "left", "right"):
                return False, f"第 {i + 1} 步未知移动方向 {direction}"
            spd_def = PLAN_DEFAULT_VX if direction in ("forward", "backward") else PLAN_DEFAULT_VY
            spd_cap = PLAN_HARD_VX if direction in ("forward", "backward") else PLAN_HARD_VY
            spd = max(0.06, min(spd_cap, float(s.get("speed") or spd_def)))
            dist_m = s.get("dist_m")
            sec = s.get("sec")
            target_dist = None
            if dist_m is not None:
                dm = max(0.05, min(4.0, float(dist_m)))
                target_dist = dm
                # 充裕闭环上限（含 FSM=802 1.35s 换重起步延迟，实测达标会提前优雅停步）
                dur = max(3.2, min(28.0, dm / (spd * 0.55) + 2.4))
            else:
                dur = max(0.4, min(20.0, float(sec or 2.0)))
                dm = round(dur * spd, 2)
            vx = spd if direction == "forward" else (-spd if direction == "backward" else 0.0)
            vy = spd if direction == "left" else (-spd if direction == "right" else 0.0)
            out.append({
                "type": "move",
                "label": str(s.get("label") or f"{direction} {dm:.2f}m"),
                "vx": vx, "vy": vy, "omega": 0.0, "sec": round(dur, 2),
                "target_dist_m": target_dist,
            })
        elif st == "turn":
            direction = str(s.get("direction") or "left").strip().lower()
            if direction not in ("left", "right"):
                return False, f"第 {i + 1} 步未知转向 {direction}"
            om = max(0.20, min(PLAN_HARD_W, float(s.get("omega") or PLAN_DEFAULT_W)))
            deg = s.get("deg")
            sec = s.get("sec")
            target_rad = None
            if deg is not None:
                dg = max(5.0, min(180.0, float(deg)))
                target_rad = math.radians(dg)
                # 充裕 IMU 闭环上限（含 1.35s 换重起步延迟，达标即停）
                dur = max(3.0, min(18.0, target_rad / (om * 0.45) + 2.4))
            else:
                dur = max(0.4, min(12.0, float(sec or 2.0)))
                dg = round(math.degrees(dur * om), 1)
            out.append({
                "type": "turn",
                "label": str(s.get("label") or f"{'左转' if direction == 'left' else '右转'} {dg:.0f}°"),
                "vx": 0.0, "vy": 0.0,
                "omega": om if direction == "left" else -om,
                "sec": round(dur, 2),
                "target_rad": target_rad,
            })
        elif st == "wait":
            dur = max(0.2, min(30.0, float(s.get("sec") or 1.0)))
            out.append({"type": "wait", "label": str(s.get("label") or f"停稳 {dur:.1f}s"), "sec": dur})
        elif st == "gait":
            out.append({
                "type": "gait",
                "label": str(s.get("label") or "官方标准步态（速档1+抬脚0.06m）"),
                "swing_height": float(s.get("swing_height", DANCE_SWING_HEIGHT)),
                "speed_mode": int(s.get("speed_mode", 1)),
                "balance_mode": int(s.get("balance_mode", 0)),
            })
        elif st == "fsm":
            mode = str(s.get("mode") or "run").strip().lower()
            if mode not in ("run", "walk", "801", "200"):
                return False, f"第 {i + 1} 步仅允许安全切换 run(801)/walk(200)"
            out.append({"type": "fsm", "label": str(s.get("label") or f"切换模式 {mode}"), "mode": mode})
        elif st == "gentle_arm":
            aid = str(s.get("action_id") or "A").strip().upper()
            if aid not in GENTLE_ACTIONS:
                return False, f"第 {i + 1} 步未知轻柔动作 {aid}"
            out.append({
                "type": "gentle_arm",
                "label": str(s.get("label") or f"轻柔动作 {aid}({GENTLE_ACTIONS[aid]['name']})"),
                "action_id": aid,
                "hold_sec": max(1.0, min(6.0, float(s.get("hold_sec") or 2.0))),
            })
        elif st == "arm_action":
            aid = s.get("action_id")
            cname = s.get("custom_name")
            if aid is None and not cname:
                return False, f"第 {i + 1} 步缺少 action_id 或 custom_name"
            out.append({
                "type": "arm_action",
                "label": str(s.get("label") or (f"长表演 {cname}" if cname else f"宇树动作 #{aid}")),
                "action_id": int(aid) if aid is not None else None,
                "custom_name": str(cname) if cname else None,
            })
        elif st == "dance":
            did = str(s.get("dance_id") or "sway_groove").strip()
            if did not in _WHOLEBODY_MAP:
                return False, f"第 {i + 1} 步未知全身舞 {did}"
            out.append({
                "type": "dance",
                "label": str(s.get("label") or _WHOLEBODY_MAP[did]["label"]),
                "dance_id": did,
                "speed_scale": max(0.4, min(1.0, float(s.get("speed_scale") or 1.0))),
            })
        elif st == "tts":
            txt = str(s.get("text") or "").strip()[:180]
            if not txt:
                return False, f"第 {i + 1} 步 tts 文本为空"
            out.append({"type": "tts", "label": str(s.get("label") or f"播报：{txt[:14]}"), "text": txt})
        else:
            return False, f"第 {i + 1} 步不支持的类型：{st}"
    return True, out


def _wait_idle_upper(timeout_s=18.0):
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        if _plan_stop.is_set() or _gentle_stop.is_set():
            return False
        with _gentle_lock:
            busy = _gentle_busy
        if not busy:
            return True
        time.sleep(0.12)
    return False


def _run_motion_plan_worker(steps: list, name: str, dry: bool, ensure_gait: bool):
    loco = None
    try:
        if not dry:
            loco = _get_loco_client(timeout=2.5)
            if ensure_gait:
                _has_move = any(s.get("type") in ("move", "turn") for s in steps)
                _apply_gentle_gait(loco, swing_height=DANCE_SWING_HEIGHT, speed_mode=1,
                                   balance_mode=1 if _has_move else 0)

        def check_ok(check_front=False):
            if _plan_stop.is_set() or _gentle_stop.is_set() or _dance_stop.is_set():
                return False, "收到停止指令"
            if dry:
                return True, ""
            ls = _latest_lowstate(2.5)
            if ls is None:
                return False, "lowstate 断流"
            tilt = max(abs(math.degrees(float(ls.imu_state.rpy[0]))),
                       abs(math.degrees(float(ls.imu_state.rpy[1]))))
            if tilt > DANCE_MAX_TILT_DEG:
                return False, f"机身倾角超限 {tilt:.1f}° > {DANCE_MAX_TILT_DEG}°"
            if ls.soc is not None and ls.soc < MIN_WALK_SOC:
                return False, f"电量过低 {ls.soc}%"
            if check_front:
                fd = _front_obstacle_dist_m()
                if fd is not None and fd < PLAN_MIN_FRONT_M:
                    why = _front_obs_cache.get("reason") or f"前方障碍 {fd:.2f}m < {PLAN_MIN_FRONT_M:.2f}m"
                    return False, f"{why}，自动停步"
            return True, ""

        log(f"运动规划「{name}」启动（共 {len(steps)} 步，dry={dry}）")
        for idx, step in enumerate(steps):
            if _plan_stop.is_set():
                raise RuntimeError("收到停止指令")
            st = step["type"]
            lbl = step["label"]
            with _plan_lock:
                _plan_state.update({
                    "step_idx": idx + 1,
                    "current_label": lbl,
                    "last_msg": f"[{idx + 1}/{len(steps)}] {lbl}",
                })
            if st in ("move", "turn"):
                if dry:
                    time.sleep(min(0.35, step["sec"] * 0.15))
                else:
                    ok, why = _send_soft_velocity_segment(
                        loco, step["vx"], step["vy"], step["omega"], step["sec"], check_ok, dry=False,
                        target_dist_m=step.get("target_dist_m"),
                        target_rad=step.get("target_rad"),
                    )
                    if not ok:
                        raise RuntimeError(why)
            elif st == "wait":
                t_w = time.perf_counter()
                dur = 0.2 if dry else float(step["sec"])
                while (time.perf_counter() - t_w) < dur:
                    if _plan_stop.is_set():
                        raise RuntimeError("收到停止指令")
                    time.sleep(0.08)
            elif st == "gait":
                if not dry:
                    _apply_gentle_gait(
                        loco,
                        swing_height=step["swing_height"],
                        speed_mode=step["speed_mode"],
                        balance_mode=step["balance_mode"],
                    )
            elif st == "fsm":
                if not dry:
                    ok_f, _, info_f = switch_robot_fsm(step["mode"])
                    if not ok_f:
                        log(f"规划步骤「{lbl}」提示：{info_f.get('msg', '')}")
            elif st == "tts":
                if not dry:
                    try:
                        req = urllib.request.Request(
                            SENSOR_URL + "/tts",
                            data=json.dumps({"text": step["text"], "async": True}).encode("utf-8"),
                            headers={"Content-Type": "application/json"},
                            method="POST",
                        )
                        with urllib.request.urlopen(req, timeout=4.0):
                            pass
                    except Exception as e:  # noqa: BLE001
                        log(f"规划语音播报跳过：{e}")
                time.sleep(0.25 if dry else 0.6)
            elif st == "gentle_arm":
                if dry:
                    time.sleep(0.25)
                else:
                    ok_a, msg_a = start_gentle_arm(step["action_id"], hold_sec=step["hold_sec"])
                    if not ok_a:
                        raise RuntimeError(f"轻柔动作失败：{msg_a}")
                    _wait_idle_upper(timeout_s=15.0)
            elif st == "arm_action":
                if dry:
                    time.sleep(0.25)
                else:
                    ok_a, _, msg_a = trigger_firmware_arm_action(
                        action_id=step.get("action_id"), custom_name=step.get("custom_name")
                    )
                    if not ok_a:
                        raise RuntimeError(f"宇树动作失败：{msg_a}")
                    if "本地等效" in msg_a:
                        _wait_idle_upper(timeout_s=20.0)
                    else:
                        wait_t = 8.5 if step.get("custom_name") else 3.2
                        t_w = time.perf_counter()
                        while (time.perf_counter() - t_w) < wait_t:
                            if _plan_stop.is_set():
                                raise RuntimeError("收到停止指令")
                            time.sleep(0.1)
            elif st == "dance":
                if dry:
                    time.sleep(0.3)
                else:
                    ok_d, _, msg_d = start_wholebody_dance(
                        step["dance_id"], dry=False, speed_scale=step["speed_scale"]
                    )
                    if not ok_d:
                        raise RuntimeError(f"全身舞启动失败：{msg_d}")
                    _wait_idle_upper(timeout_s=25.0)

        msg_done = f"运动规划「{name}」已完成（{len(steps)} 步{' · 干跑校验通过' if dry else ''}）"
        log(msg_done)
        with _plan_lock:
            _plan_state["last_msg"] = msg_done
    except Exception as e:  # noqa: BLE001
        if not dry and loco is not None:
            _stop_loco_safely(loco)
        msg_err = f"运动规划「{name}」已中止：{e}"
        log(msg_err)
        with _plan_lock:
            _plan_state["last_msg"] = msg_err
    finally:
        if not dry and loco is not None:
            _stop_loco_safely(loco)
        with _plan_lock:
            _plan_state.update({
                "active": False,
                "current_label": "",
                "finished_at": time.time(),
            })


def start_motion_plan(raw_steps, name="自定义户外规划", dry=False, ensure_gait=True):
    ok_n, norm = _normalize_plan_steps(raw_steps)
    if not ok_n:
        return False, 400, str(norm)
    has_leg = any(s["type"] in ("move", "turn", "dance") for s in norm)
    if not dry:
        ok_d, msg_d = init_dds()
        if not ok_d:
            return False, 503, f"DDS 未就绪：{msg_d}"
        if not _robot_reachable():
            return False, 503, f"未就绪：ping 不通 {ROBOT_IP}"
        ensure_lowstate_sub()
        body = _body_metrics()
        if not body.get("body_ok"):
            return False, 503, "未收到新鲜 lowstate，请先确认传感器桥 5011 已启动"
        if has_leg:
            cur_fsm, diag = _read_fsm_id(timeout=2.5, attempts=2)
            if cur_fsm is None:
                return False, 409, f"无法读取当前 FSM（{diag}），拒绝执行腿部运动规划"
            if cur_fsm in DANCE_NO_SPEED_FSMS:
                return False, 409, f"当前 FSM={cur_fsm}（{FSM_NAMES.get(cur_fsm, '?')}）为非行走态，请先点击「一键冷起立」进入站立平衡/奔跑模式"
            if body.get("tilt_deg") is not None and body["tilt_deg"] > DANCE_INIT_MAX_TILT_DEG:
                return False, 409, f"当前机身倾角 {body['tilt_deg']}° > {DANCE_INIT_MAX_TILT_DEG}°，拒绝起步"
            if body.get("soc") is not None and body["soc"] < MIN_WALK_SOC:
                return False, 409, f"电量仅 {body['soc']}% < {MIN_WALK_SOC:.0f}%，拒绝起步"

    with _plan_lock:
        if _plan_state["active"]:
            return False, 409, "已有运动规划正在执行，请先停止或等待完成"
        _plan_stop.clear()
        _gentle_stop.clear()
        _dance_stop.clear()
        _plan_state.update({
            "active": True,
            "name": str(name or "自定义户外规划"),
            "dry": bool(dry),
            "step_idx": 0,
            "total": len(norm),
            "current_label": norm[0]["label"],
            "last_msg": f"启动中（共 {len(norm)} 步）",
            "started_at": time.time(),
            "finished_at": 0.0,
            "steps_summary": [s["label"] for s in norm],
        })

    threading.Thread(
        target=_run_motion_plan_worker,
        args=(norm, str(name or "自定义户外规划"), bool(dry), bool(ensure_gait)),
        daemon=True,
        name="motion-plan",
    ).start()
    return True, 200, f"已启动运动规划「{name}」（共 {len(norm)} 步{' · 干跑校验' if dry else ' · 轻步执行'}）"


def start_move_step(direction="forward", dist_m=None, deg=None, speed=None, omega=None, sec=None, dry=False):
    """户外轻步单步点动（走一小步/转一小角，带软斜坡与避障）。"""
    d = str(direction or "forward").strip().lower()
    if d in ("turn_left", "left_turn"):
        step = {"type": "turn", "direction": "left", "deg": deg if deg is not None else 30.0,
                "omega": omega or PLAN_DEFAULT_W, "sec": sec}
        title = f"单步轻转·左 {step['deg']}°"
    elif d in ("turn_right", "right_turn"):
        step = {"type": "turn", "direction": "right", "deg": deg if deg is not None else 30.0,
                "omega": omega or PLAN_DEFAULT_W, "sec": sec}
        title = f"单步轻转·右 {step['deg']}°"
    elif d in ("forward", "backward", "left", "right"):
        step = {"type": "move", "direction": d, "dist_m": dist_m if dist_m is not None else 0.4,
                "speed": speed, "sec": sec}
        title = f"单步轻走·{d} {step['dist_m']}m"
    else:
        return False, 400, f"未知方向 {direction}"
    return start_motion_plan([step], name=title, dry=dry, ensure_gait=True)


def get_plan_state():
    with _plan_lock:
        st = dict(_plan_state)
    return {
        "ok": True,
        "state": st,
        "presets": OUTDOOR_PLAN_PRESETS,
        "limits": {
            "default_vx": PLAN_DEFAULT_VX,
            "default_vy": PLAN_DEFAULT_VY,
            "default_w": PLAN_DEFAULT_W,
            "hard_vx": PLAN_HARD_VX,
            "hard_vy": PLAN_HARD_VY,
            "hard_w": PLAN_HARD_W,
            "min_front_m": PLAN_MIN_FRONT_M,
            "swing_height": DANCE_SWING_HEIGHT,
            "speed_mode": 1,
        },
    }


# ======================================================================
# HTTP
# ======================================================================
class Handler(BaseHTTPRequestHandler):
    server_version = "ShiqianMotion/1.0"

    def log_message(self, fmt, *args):     # 静音默认访问日志
        return

    # ---- helpers ----
    def _json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _body_json(self):
        try:
            n = int(self.headers.get("Content-Length") or 0)
            raw = self.rfile.read(n) if n else b"{}"
            return json.loads(raw.decode("utf-8") or "{}")
        except Exception:  # noqa: BLE001
            return {}

    def _query(self):
        from urllib.parse import urlparse, parse_qs
        return parse_qs(urlparse(self.path).query)

    # ---- routes ----
    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/health":
            return self._json({"ok": True, "service": "motion", "dir": MOTION_DIR})
        if path == "/library":
            return self._json({"ok": True, "data": list_library()})
        if path == "/gentle_arm":
            return self._json({"ok": True, "busy": _gentle_busy, "actions": GENTLE_ACTIONS})
        if path == "/wholebody_dance":
            return self._json(list_wholebody_dances())
        if path == "/airharp/state":
            return self._json(get_airharp_state())
        if path == "/arm_actions":
            ok, data = list_firmware_arm_actions()
            return self._json({"ok": ok, **data}, 200 if ok else 502)
        if path == "/fsm":
            q = self._query()
            fresh = (q.get("fresh") or ["1"])[0] != "0"
            return self._json(read_robot_fsm_status(cache_seconds=0.0 if fresh else 1.5))
        if path == "/plan/state":
            return self._json(get_plan_state())
        if path == "/state":
            if not _dds_ready["ok"]:
                init_dds(force=True)
            ensure_lowstate_sub()
            reachable = _robot_reachable(400)
            age_s = _lowstate_age_s()
            dds_snap = dict(_dds_ready)
            mode_name = (_check_robot_mode(timeout=0.8, cache_seconds=5.0)
                         if (reachable and dds_snap["ok"]) else None)
            ready = bool(reachable and dds_snap["ok"] and age_s is not None and age_s < 2.0)
            body = _body_metrics()
            fsm_snap = _fsm_diag_cache.get("data") or {}
            with _lock:
                sess = _session
            with _plan_lock:
                p_active = bool(_plan_state["active"])
            return self._json({
                "ok": True,
                "dds": dds_snap,
                "robot_ip": ROBOT_IP,
                "reachable": reachable,
                "lowstate_age_s": age_s,
                "mode": mode_name,
                "fsm": fsm_snap.get("fsm"),
                "fsm_name": fsm_snap.get("fsm_name"),
                "knee_tau": body.get("knee_tau"),
                "tilt_deg": body.get("tilt_deg"),
                "soc": body.get("soc"),
                "plan_active": p_active,
                "ready": ready,
                "playing": bool(sess and sess.state in ("pending", "releasing", "running")),
                "session": sess.snapshot() if sess else None,
                "library": list_library(),
                "log": list(_logs)[-40:],
            })
        if path == "/curve":
            q = self._query()
            name = (q.get("name") or [""])[0]
            if not name:
                return self._json({"ok": False, "msg": "缺少 name"}, 400)
            try:
                arr, fps = _load_q(name)
            except Exception as e:  # noqa: BLE001
                return self._json({"ok": False, "msg": str(e)}, 404)
            step = max(1, len(arr) // 300)
            sub = arr[::step]
            curves = {}
            for label, idx in (("左髋", 0), ("左膝", 3), ("右髋", 6), ("右膝", 9), ("腰转", 12)):
                curves[label] = [round(float(v), 3) for v in sub[:, idx]]
            return self._json({"ok": True, "fps": fps, "frames": len(arr),
                               "step": step, "curves": curves,
                               "joints": list(curves.keys())})
        return self._json({"ok": False, "msg": "not found"}, 404)

    def do_POST(self):
        from urllib.parse import urlparse
        path = urlparse(self.path).path
        if path == "/upload":
            q = self._query()
            name = os.path.basename((q.get("name") or ["motion.g1motion"])[0])
            if not name.lower().endswith((".g1motion", ".npy", ".csv")):
                return self._json({"ok": False, "msg": "只接受 .g1motion / .npy / .csv"}, 400)
            n = int(self.headers.get("Content-Length") or 0)
            if n <= 0:
                return self._json({"ok": False, "msg": "文件是空的"}, 400)
            if n > 200 * 1024 * 1024:
                return self._json({"ok": False, "msg": "文件太大 (>200MB)"}, 400)
            data = self.rfile.read(n)
            _ensure_dir()
            dst = os.path.join(MOTION_DIR, name)
            with open(dst, "wb") as f:
                f.write(data)
            try:
                arr, fps = _load_q(name)
                info = f"{len(arr)} 帧 @ {fps:g}Hz"
            except Exception as e:  # noqa: BLE001
                os.remove(dst)
                return self._json({"ok": False, "msg": f"文件解析失败: {e}"}, 400)
            log(f"导入动作模组 {name} ({info}, {round(len(data)/1024,1)} KB)")
            return self._json({"ok": True, "name": name, "msg": f"已导入 {info}"})

        if path == "/play":
            body = self._body_json()
            name = body.get("name")
            if not name:
                return self._json({"ok": False, "msg": "缺少 name"}, 400)
            ok, msg = start_play(name,
                                 speed=float(body.get("speed", 0.2)),
                                 mode=str(body.get("mode", "arm_sdk")))
            return self._json({"ok": ok, "msg": msg}, 200 if ok else 409)

        if path == "/stop":
            was_dance = bool(_dance_state.get("active"))
            with _plan_lock:
                was_plan = bool(_plan_state.get("active"))
            _gentle_stop.set()
            _dance_stop.set()
            _airharp_stop.set()
            _plan_stop.set()
            if was_dance or was_plan:
                threading.Thread(target=_stop_loco_safely, daemon=True).start()
            ok, msg = stop_play()
            return self._json({
                "ok": True if (_gentle_busy or was_dance or was_plan) else ok,
                "msg": "已急停规划/全身舞蹈并归零底盘速度（未卸力）" if (was_dance or was_plan) else msg,
            })

        if path == "/bringup":
            body = self._body_json()
            ok, code, info = bringup_robot(
                target_mode=body.get("target_mode", "run"),
                apply_gentle=bool(body.get("apply_gentle", True)),
            )
            return self._json({"ok": ok, **info}, code)

        if path == "/fsm/switch":
            body = self._body_json()
            ok, code, info = switch_robot_fsm(body.get("mode", ""))
            return self._json({"ok": ok, **info}, code)

        if path == "/arm_sdk/release":
            ok, msg = release_arm_sdk_control()
            return self._json({"ok": ok, "msg": msg}, 200 if ok else 502)

        if path == "/move_step":
            body = self._body_json()
            ok, code, msg = start_move_step(
                direction=body.get("direction", "forward"),
                dist_m=body.get("dist_m"),
                deg=body.get("deg"),
                speed=body.get("speed"),
                omega=body.get("omega"),
                sec=body.get("sec"),
                dry=bool(body.get("dry", False)),
            )
            return self._json({"ok": ok, "msg": msg, "state": get_plan_state()["state"]}, code)

        if path == "/plan/run":
            body = self._body_json()
            preset_id = str(body.get("preset_id") or "").strip()
            steps = body.get("steps")
            name = body.get("name") or "自定义户外规划"
            if preset_id and not steps:
                hit = next((p for p in OUTDOOR_PLAN_PRESETS if p["id"] == preset_id), None)
                if not hit:
                    return self._json({"ok": False, "msg": f"未知预设方案 {preset_id}"}, 400)
                steps = hit["steps"]
                name = hit["name"]
            ok, code, msg = start_motion_plan(
                steps, name=name,
                dry=bool(body.get("dry", False)),
                ensure_gait=bool(body.get("ensure_gait", True)),
            )
            return self._json({"ok": ok, "msg": msg, "state": get_plan_state()["state"]}, code)

        if path == "/plan/stop":
            _plan_stop.set()
            _dance_stop.set()
            _gentle_stop.set()
            threading.Thread(target=_stop_loco_safely, daemon=True).start()
            return self._json({"ok": True, "msg": "已停止运动规划并归零底盘速度（StopMove，未卸力）"})

        if path == "/gait_profile":
            body = self._body_json()
            ok_d, msg_d = init_dds()
            if not ok_d:
                return self._json({"ok": False, "msg": f"DDS 未就绪：{msg_d}"}, 503)
            if not _robot_reachable():
                return self._json({"ok": False, "msg": f"ping 不通 {ROBOT_IP}"}, 503)
            sh = float(body.get("swing_height", DANCE_SWING_HEIGHT))
            sm = int(body.get("speed_mode", 0))
            bm = int(body.get("balance_mode", 0))
            res = _apply_gentle_gait(None, swing_height=sh, speed_mode=sm, balance_mode=bm)
            sa = res.get("swing_actual")
            st = res.get("stand_actual")
            res["msg"] = (
                f"已下发轻柔步态（低速档 {sm}，抬脚高度请求 {sh:.3f}m"
                + (f" / 实测 {float(sa):.3f}m" if isinstance(sa, (int, float)) else "")
                + (f"，站高 {float(st):.2f}m" if isinstance(st, (int, float)) else "")
                + "）"
            )
            return self._json(res, 200 if res.get("ok") else 502)

        if path == "/wholebody_dance":
            body = self._body_json()
            ok, status_code, msg = start_wholebody_dance(
                body.get("dance_id") or body.get("id") or "sway_groove",
                dry=bool(body.get("dry", False)),
                speed_scale=float(body.get("speed_scale", 1.0)),
                loop=bool(body.get("loop", False)),
                sequence=body.get("sequence"),
                max_seconds=float(body.get("max_seconds", 0.0) or 0.0),
            )
            with _gentle_lock:
                st = dict(_dance_state)
            return self._json({"ok": ok, "msg": msg, "state": st}, status_code)

        if path == "/airharp/start":
            body = self._body_json()
            ok, status_code, msg = start_airharp(dry=bool(body.get("dry", False)))
            return self._json({"ok": ok, "msg": msg, **get_airharp_state()}, status_code)

        if path == "/airharp/target":
            body = self._body_json()
            ok, info = update_airharp_target(
                angle_deg=body.get("angle_deg", 0.0),
                dist_m=body.get("dist_m", 1.4),
                energy=body.get("energy", 0.5),
                present=body.get("present", True),
            )
            return self._json({"ok": ok, **info}, 200)

        if path == "/airharp/stop":
            ok, msg = stop_airharp()
            return self._json({"ok": ok, "msg": msg, **get_airharp_state()}, 200)

        if path == "/gentle_arm":
            body = self._body_json()
            ok, msg = start_gentle_arm(
                body.get("action_id", "A"),
                hold_sec=float(body.get("hold_sec", 2.4)),
            )
            return self._json({"ok": ok, "msg": msg}, 200 if ok else 409)

        if path == "/arm_action":
            body = self._body_json()
            ok, status_code, msg = trigger_firmware_arm_action(
                action_id=body.get("action_id"),
                custom_name=body.get("custom_name"),
                force=bool(body.get("force", False)),
            )
            return self._json({"ok": ok, "msg": msg}, status_code)

        if path == "/delete":
            body = self._body_json()
            name = os.path.basename(str(body.get("name") or ""))
            p = os.path.join(MOTION_DIR, name)
            if not name or not os.path.exists(p):
                return self._json({"ok": False, "msg": "文件不存在"}, 404)
            try:
                os.remove(p)
            except OSError as e:
                return self._json({"ok": False, "msg": str(e)}, 500)
            log(f"删除动作模组 {name}")
            return self._json({"ok": True, "msg": "已删除"})

        return self._json({"ok": False, "msg": "not found"}, 404)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=HOST)
    ap.add_argument("--port", type=int, default=PORT)
    args = ap.parse_args()
    _ensure_dir()
    log(f"动作模组桥启动 http://{args.host}:{args.port} | 动作库 {MOTION_DIR}")
    log(f"机器人 {ROBOT_IP} | 可达 {_robot_reachable()}")
    init_dds()
    ensure_lowstate_sub()
    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()


if __name__ == "__main__":
    main()
