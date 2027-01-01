# -*- coding: utf-8 -*-
r"""
G1 传感器桥接进程（sensor bridge）
==================================

为什么要有它：
    主控台便携版内置的是 Python 3.14，没有 numpy / cyclonedds；
    G1 的 DDS（unitree_sdk2py）只能在 Python 3.10 的 conda 环境 g1 里跑。
    所以这里单独起一个"数据桥"：由主控台用 g1 解释器拉起来，
    在 127.0.0.1:5011 上吐 JSON / MJPEG，主控台只做代理和展示。

对外接口（除了麦克风/播报，其余都是只读）：
    GET  /health              存活与自检
    GET  /state               一份完整快照：链路 / IMU / 关节 / 遥控器 / 麦克风 / 视频
    POST /mic/start           打开麦克风（voice API 1008 mode=1）+ 开始收 UDP 组播
                              body {"auto": true} 时开启自动切句（默认 true）
    POST /mic/stop            关闭麦克风，并把 mode 还原成打开前的值
    GET  /mic.wav             下载最近一次手动录音
    GET  /segments            自动切出来的句子列表
    GET  /segments/<id>.wav   下载/回放某一句
    POST /segments/clear      清空句子列表
    POST /tts                 {"text": "..."} 用机器人自己的喇叭播报
    GET  /video.mjpg          MJPEG 流（浏览器 <img> 直接能放）
    GET  /video/frame.jpg     单帧快照
    GET  /lidar/state         雷达状态：型号/SN/工作状态/帧率/12 扇区最近距离
    GET  /lidar/obstacles     v2 融合避障快照（schema=1：邻域去噪、高度带自适应、盲区/前向记忆）
    GET  /lidar/cloud         最近一帧点云（米，抽样后 JSON，供前端 3D 散点）
    GET  /lidar/cloud.pcd     下载最近一帧点云为 PCD（MeshLab / CloudCompare 可开）

数据来源：
    rt/lowstate        unitree_hg::LowState_   ~1000Hz  IMU + 35 路电机 + 遥控器
    rt/audio_msg       std_msgs::String_                语音服务的状态/识别结果
    rt/frontvideostream unitree_go::Go2FrontVideoData_  机载视频（有相机时才有）
    239.168.123.161:5555  UDP 组播 16k/mono/s16le 160ms 一包
    Livox MID-360      192.168.123.120:56300 -> 本机 56301  点云（走 lidar_mid360.py 直连）
                       注意：G1 固件默认不启雷达驱动，DDS 上没有 rt/utlidar/cloud，
                       所以这里绕过 DDS，直接按 Livox 协议收点云。

自动切句（VAD）：
    每包 160ms 切成 8 个 20ms 帧，按帧算 RMS；底噪自适应，
    连续 3 帧超过阈值算"开口"，连续 25 帧低于阈值（500ms）算"说完"，
    切出来的句子直接落成 wav，前端列表里可以逐条回放/下载。
    阈值、最短句长这些都在文件头的 VAD_* 常量里，现场吵就调 VAD_THRESHOLD_RATIO。

用法：
    python sensor_bridge.py                # 用默认 127.0.0.1:5011
    python sensor_bridge.py --port 5011
环境变量：
    SHIQIAN_BRIDGE_HOST / SHIQIAN_BRIDGE_PORT
    SHIQIAN_DDS_IFACE_ADDR     本机在 192.168.123.x 上的地址（留空自动探测）
    SHIQIAN_DDS_IFACE_NAME     网卡名（中文名也行；留空则只用地址绑定）
    SHIQIAN_SDK_PATH           unitree_sdk2py 所在目录（没装进环境时用）
    SHIQIAN_MOTOR_COUNT        上报多少路电机，默认 29（G1 标准版）
    SHIQIAN_VIDEO_URL          外部视频源（MJPEG 或 JPEG 快照地址），留空则用 DDS
    SHIQIAN_MIC_SECONDS        录音缓冲上限，默认 60 秒
    SHIQIAN_LIDAR_IP           雷达地址，默认 192.168.123.120
    SHIQIAN_LIDAR_ENABLE       1/0 是否启用雷达，默认 1
"""

import argparse
import glob
import hashlib
import json
import os
import queue
import re
import shutil
import socket
import struct
import subprocess
import sys
import threading
import tempfile
import time
import wave
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# 共享网卡发现 / DDS 绑定（同目录 g1_netcfg.py；支持有线/Wi-Fi 自动切换与 G1_NET_IFACE 覆盖）
try:
    from g1_netcfg import resolve_g1_net, bind_channel_dds
except ImportError:  # pragma: no cover
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from g1_netcfg import resolve_g1_net, bind_channel_dds

# ---------------------------------------------------------------- 参数 ----
BRIDGE_HOST = os.environ.get("SHIQIAN_BRIDGE_HOST", "127.0.0.1")
BRIDGE_PORT = int(os.environ.get("SHIQIAN_BRIDGE_PORT", "5011"))
ROBOT_IP = os.environ.get("SHIQIAN_ROBOT_IP", "192.168.123.161")
IFACE_ADDR = os.environ.get("SHIQIAN_DDS_IFACE_ADDR", "").strip()
IFACE_NAME = os.environ.get("SHIQIAN_DDS_IFACE_NAME", "").strip()
SDK_PATH = os.environ.get("SHIQIAN_SDK_PATH", "").strip()
MOTOR_COUNT = int(os.environ.get("SHIQIAN_MOTOR_COUNT", "29"))
VIDEO_URL = os.environ.get("SHIQIAN_VIDEO_URL", "").strip()
MIC_SECONDS = int(os.environ.get("SHIQIAN_MIC_SECONDS", "60"))
def _lidar_cfg_from_yaml():
    """从主控台的 config.yaml 读 lidar 段；读不到就用默认值。"""
    cfg_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            "..", "时迁主控台_1.1.0", "config.yaml")
    try:
        import yaml

        with open(cfg_path, encoding="utf-8") as f:
            cfg = (yaml.safe_load(f) or {}).get("lidar") or {}
        return cfg
    except Exception:
        return {}


_LIDAR_CFG = _lidar_cfg_from_yaml()
LIDAR_IP = (os.environ.get("SHIQIAN_LIDAR_IP")
            or _LIDAR_CFG.get("ip") or "192.168.123.120").strip()
_enable_env = os.environ.get("SHIQIAN_LIDAR_ENABLE")
if _enable_env is None:
    LIDAR_ENABLE = bool(_LIDAR_CFG.get("enabled", True))
else:
    LIDAR_ENABLE = _enable_env not in ("0", "false", "False")

MCAST_GROUP = "239.168.123.161"
MCAST_PORT = 5555
SAMPLE_RATE = 16000
SAMPLE_WIDTH = 2
CHANNELS = 1
MAX_WAV_BYTES = SAMPLE_RATE * SAMPLE_WIDTH * MIC_SECONDS

def _shiqian_tts_cfg_from_yaml():
    """从同目录 shiqian_v9/config.yaml 读 tts 段（不依赖 PyYAML，纯文本解析兜底）。"""
    cfg_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "config.yaml")
    out = {}
    try:
        import yaml
        with open(cfg_path, encoding="utf-8") as f:
            raw = (yaml.safe_load(f) or {}).get("tts") or {}
        if isinstance(raw, dict):
            return raw
    except Exception:
        pass
    try:
        in_tts = False
        with open(cfg_path, encoding="utf-8") as f:
            for line in f:
                s = line.rstrip("\r\n")
                if not s.strip() or s.lstrip().startswith("#"):
                    continue
                if not s.startswith((" ", "\t")):
                    in_tts = s.strip().startswith("tts:")
                    continue
                if in_tts and s.startswith("  ") and not s.startswith("    "):
                    k, sep, v = s.strip().partition(":")
                    if sep:
                        val = v.split("#", 1)[0].strip().strip('"').strip("'")
                        out[k.strip()] = val
    except Exception:
        pass
    return out


_TTS_CFG = _shiqian_tts_cfg_from_yaml()
TTS_VOICE_DEFAULT = (
    os.environ.get("SHIQIAN_TTS_VOICE")
    or str(_TTS_CFG.get("voice") or "").strip()
    or "zh-CN-XiaoxiaoNeural"
)
TTS_RATE_DEFAULT = (
    os.environ.get("SHIQIAN_TTS_RATE")
    or str(_TTS_CFG.get("rate") or "").strip()
    or "+5%"
)
try:
    TTS_SYNTH_TIMEOUT = float(
        os.environ.get("SHIQIAN_TTS_TIMEOUT")
        or _TTS_CFG.get("synth_timeout")
        or 6.0
    )
except Exception:
    TTS_SYNTH_TIMEOUT = 6.0


def _find_edge_tts_exe():
    """定位本机 edge-tts 可执行文件（优先 PATH，其次用户 Python Scripts 目录）。"""
    p = shutil.which("edge-tts")
    if p:
        return p
    cands = []
    local_app = os.environ.get("LOCALAPPDATA") or ""
    if local_app:
        cands.extend(sorted(
            glob.glob(os.path.join(local_app, "Programs", "Python", "Python*", "Scripts", "edge-tts.exe")),
            reverse=True,
        ))
    py_dir = os.path.dirname(os.path.abspath(sys.executable))
    cands.extend([
        os.path.join(py_dir, "Scripts", "edge-tts.exe"),
        os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "runtime", "Scripts", "edge-tts.exe"),
    ])
    for c in cands:
        if c and os.path.isfile(c):
            return c
    return ""


def _find_ffmpeg_exe():
    """定位本机 ffmpeg 可执行文件（优先 PATH，其次 WinGet Gyan.FFmpeg 目录）。"""
    p = shutil.which("ffmpeg")
    if p:
        return p
    local_app = os.environ.get("LOCALAPPDATA") or ""
    if local_app:
        cands = sorted(
            glob.glob(os.path.join(
                local_app, "Microsoft", "WinGet", "Packages",
                "Gyan.FFmpeg*", "**", "ffmpeg.exe",
            ), recursive=True),
            reverse=True,
        )
        for c in cands:
            if os.path.isfile(c):
                return c
    return ""


BASE_DIR = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(BASE_DIR, "data")
TTS_CACHE_DIR = os.path.join(DATA_DIR, "tts_cache")
WAV_PATH = os.path.join(DATA_DIR, "mic_last.wav")
SEG_DIR = os.path.join(DATA_DIR, "segments")
SEG_MAX = int(os.environ.get("SHIQIAN_SEG_MAX", "40"))

# ---- 自动切句（VAD）参数 ----
VAD_FRAME = 320                 # 20ms @16k
VAD_START_FRAMES = 3            # 连续 3 帧超过阈值 = 开口（60ms）
VAD_END_FRAMES = 25             # 连续 25 帧低于阈值 = 说完（500ms）
VAD_PREROLL = 10                # 开口前保留 200ms，避免吃掉第一个字
VAD_MIN_SEC = 0.80              # 短于这个当咳嗽/碰麦/桌椅响，丢掉
VAD_MAX_SEC = 12.0              # 超过就强制断开
# ★ 2026-12-11 实测标定（30 段历史切片批量转写）：
#     真语音（近场访客）   rms ≈ 0.070  → 识别完美「你好我今天心情还可以」
#     环境噪声/远场碎片    rms ≈ 0.020 ~ 0.060 → 出「甚至之一而叫唤」这种乱码
#   原来 ABS_FLOOR=0.006 太低了，等于把空调声、远处杂音都切成"句子"交给
#   vosk，结果就是一堆垃圾段 + 空 text，看起来像"识别不出来"。
#   抬到 0.012 后，安静房间的底噪（实测 0.005~0.008）被挡在外面。
VAD_ABS_FLOOR = 0.015           # 绝对最低阈值（2026-12-21 实测标定，压住空调/远场底噪）
VAD_THRESHOLD_RATIO = 3.2       # 阈值 = 底噪 * 这个倍数
VAD_MIN_PEAK = 0.030            # 整段峰值低于此值视作背景噪声，直接丢弃不送 Vosk
TTS_MODE_DEFAULT = os.environ.get("SHIQIAN_TTS_MODE", "playstream").strip().lower()
TTS_ECHO_TAIL_SEC = 1.0         # 播报结束后继续静音 VAD 的防尾音回声窗口（秒）

# ------------------------------------------------------------ 歌曲点唱 ----
MUSIC_APP_NAME = "shiqian_song"
MUSIC_CHUNK_BYTES = 32000       # 1.0s @ 16kHz s16le mono：按实时节奏推送，避免板端缓冲溢出
MUSIC_DIR = os.environ.get("SHIQIAN_MUSIC_DIR", "").strip() or os.path.abspath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "时迁主控台_1.1.0", "music")
)

# --------------------------------------------------------------- 状态 ----
lock = threading.RLock()
state = {
    "started_at": time.time(),
    "dds_ready": False,
    "dds_error": "",
    "iface": "",
    "lowstate": {
        "count": 0,
        "hz": 0.0,
        "last_ts": 0.0,
        "tick": 0,
        "mode_pr": 0,
        "mode_machine": 0,
    },
    "imu": None,
    "motors": [],
    "remote": [],
    "audio_msgs": deque(maxlen=20),
    "bms": {
        "soc": None,
        "soh": None,
        "current": None,
        "voltage": None,
        "cell_min": None,
        "cell_max": None,
        "temp_max": None,
        "cycle": None,
        "last_ts": 0.0,
        "count": 0,
        "error": "",
    },
    "video": {
        "source": "none",
        "frames": 0,
        "hz": 0.0,
        "last_ts": 0.0,
        "jpeg": b"",
        "codec": "",
        "note": "",
    },
    "mic": {
        "active": False,
        "auto": False,
        "mode": None,
        "packets": 0,
        "bytes": 0,
        "last_ts": 0.0,
        "rms": 0.0,
        "peak": 0.0,
        "envelope": deque(maxlen=120),
        "recording": False,
        "record_seconds": 0.0,
        "segments": 0,
        "prior_mode": None,
        "error": "",
    },
    "music": {
        "playing": False,
        "ready": False,
        "name": "",
        "file": "",
        "dur": 0.0,
        "pos": 0.0,
        "started_at": 0.0,
        "error": "",
    },
    "segments": [],
    "video_url": VIDEO_URL,
    "lidar": {
        "enabled": LIDAR_ENABLE,
        "ip": LIDAR_IP,
        "online": False,
        "state": {},
        "error": "",
        "note": "等待启动",
    },
}


def log(msg):
    print(f"[sensor-bridge] {msg}", flush=True)


# ------------------------------------------------------------ DDS 层 ----
def local_ip_for(host=ROBOT_IP):
    """不发包，只让内核选路，拿到本机在该网段的地址。"""
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.5)
        s.connect((host, 9))
        ip = s.getsockname()[0]
        s.close()
        if ip and not ip.startswith("127."):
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


_ORIG_CHANNEL_CFG = None
_DDS_INFO = {}


def _channel_cfg_without_tracing(cfg):
    """
    unitree_sdk2py 自带的 ChannelConfigHasInterface 里写死了
    <Tracing><OutputFile>/tmp/cdds.LOG</OutputFile></Tracing>。
    Windows 上没有 /tmp，CycloneDDS 会因为日志文件打不开而让
    Domain 初始化直接失败（表现为 channel factory init error）。
    这里把 Tracing 整段去掉：桥接不需要 DDS 调试日志。
    """
    return re.sub(r"<Tracing>.*?</Tracing>", "", cfg or "", flags=re.S)


def init_dds():
    """
    自动发现连接 G1 的本机网卡（有线 / Wi-Fi 均支持；G1_NET_IFACE 可覆盖），
    Wi-Fi 链路自动启用 config/cyclonedds_wifi.xml（关组播 + 单播 Peers）。
    不修改 unitree_sdk2py 源码；中文网卡名走 address= 绑定。
    """
    global IFACE_ADDR, _ORIG_CHANNEL_CFG, _DDS_INFO
    if SDK_PATH and SDK_PATH not in sys.path:
        sys.path.insert(0, SDK_PATH)
    try:
        import unitree_sdk2py  # noqa: F401
    except Exception as e:
        return False, f"import unitree_sdk2py 失败：{e}"

    from unitree_sdk2py.core import channel
    if _ORIG_CHANNEL_CFG is None:
        _ORIG_CHANNEL_CFG = channel.ChannelConfigHasInterface

    info = resolve_g1_net()
    # 兼容旧变量：显式 SHIQIAN_DDS_IFACE_ADDR 若属于本机则优先
    cfg_addr = (IFACE_ADDR or "").strip()
    if cfg_addr and cfg_addr != info.get("addr") and _is_local_ip(cfg_addr):
        info = dict(info, ok=True, addr=cfg_addr)
    if not info.get("ok") or not info.get("addr"):
        reason = info.get("reason") or "未发现 192.168.123.x 网卡"
        return False, f"找不到 192.168.123.x 网段的网卡（{reason}）"

    ok, msg, conf = bind_channel_dds(
        channel, info["addr"], kind=info.get("kind", "unknown"),
        domain=0, base_dir=BASE_DIR,
    )
    if ok:
        with lock:
            state["iface"] = f"address={info['addr']}"
        _DDS_INFO.clear()
        _DDS_INFO.update({
            "addr": info.get("addr", ""),
            "name": info.get("name", ""),
            "kind": info.get("kind", "unknown"),
            "link": info.get("link", ""),
            "source": info.get("source", ""),
            "xml_mode": conf.get("xml_mode", ""),
            "cfg_path": conf.get("cfg_path", ""),
        })
        log(f"DDS 绑定 {msg}")
        return True, msg

    # 绑定失败回退：清掉 Tracing 后按默认网卡再试一次（不沿用旧配置）
    try:
        channel.ChannelConfigHasInterface = _channel_cfg_without_tracing(_ORIG_CHANNEL_CFG)
        channel.ChannelFactoryInitialize(0)
        with lock:
            state["iface"] = "default"
        _DDS_INFO.clear()
        _DDS_INFO.update({
            "addr": info.get("addr", ""),
            "name": info.get("name", ""),
            "kind": info.get("kind", "unknown"),
            "link": info.get("link", ""),
            "source": info.get("source", ""),
            "xml_mode": "fallback",
            "cfg_path": "",
        })
        log(f"警告：{msg}，已回退默认网卡")
        return True, f"address={info['addr']} 绑定失败，已回退默认网卡"
    except Exception as e:  # noqa: BLE001
        return False, f"{msg}；回退亦失败：{e}"


def on_lowstate(msg):
    now = time.time()
    with lock:
        ls = state["lowstate"]
        ls["count"] += 1
        ls["last_ts"] = now
        ls["tick"] = msg.tick
        ls["mode_pr"] = msg.mode_pr
        ls["mode_machine"] = msg.mode_machine
        imu = msg.imu_state
        state["imu"] = {
            "quat": [round(float(v), 5) for v in imu.quaternion],
            "rpy": [round(float(v), 5) for v in imu.rpy],
            "gyro": [round(float(v), 5) for v in imu.gyroscope],
            "acc": [round(float(v), 5) for v in imu.accelerometer],
            "temp": int(imu.temperature),
        }
        motors = []
        for i in range(MOTOR_COUNT):
            m = msg.motor_state[i]
            motors.append(
                {
                    "i": i,
                    "q": round(float(m.q), 4),
                    "dq": round(float(m.dq), 3),
                    "tau": round(float(m.tau_est), 2),
                    "t": int(m.temperature[0]),
                }
            )
        state["motors"] = motors
        state["remote"] = list(msg.wireless_remote)


def on_bms(msg):
    """rt/lf/bmsstate：整机电池（40 串电芯 / soc / 电流 / 温度）。"""
    now = time.time()
    with lock:
        b = state["bms"]
        b["count"] += 1
        b["last_ts"] = now
        b["soc"] = int(msg.soc)
        b["soh"] = int(msg.soh)
        # current 单位 mA，负数=放电；对外统一成 A
        try:
            b["current"] = round(float(msg.current) / 1000.0, 2)
        except Exception:
            b["current"] = None
        # bmsvoltage[0] 单位 mV
        try:
            b["voltage"] = round(float(msg.bmsvoltage[0]) / 1000.0, 2)
        except Exception:
            b["voltage"] = None
        cells = [int(v) for v in msg.cell_vol if int(v) > 0]
        if cells:
            b["cell_min"] = min(cells)
            b["cell_max"] = max(cells)
        temps = [int(t) for t in msg.temperature if -40 < int(t) < 120]
        if temps:
            b["temp_max"] = max(temps)
        b["cycle"] = int(msg.cycle)
        b["error"] = ""


def update_rates():
    """每 0.5 秒算一次实际频率，顺便把麦克风最近包龄算出来。"""
    last_count = {"low": 0, "video": 0, "t": time.time()}
    while True:
        time.sleep(0.5)
        now = time.time()
        dt = now - last_count["t"]
        with lock:
            ls = state["lowstate"]
            hz = (ls["count"] - last_count["low"]) / dt if dt > 0 else 0
            ls["hz"] = round(hz, 1)
            last_count["low"] = ls["count"]

            v = state["video"]
            vhz = (v["frames"] - last_count["video"]) / dt if dt > 0 else 0
            v["hz"] = round(vhz, 1)
            last_count["video"] = v["frames"]
        last_count["t"] = now
        try:
            refresh_lidar()
        except Exception:
            pass


# ------------------------------------------------------------ 视频层 ----
def start_video_dds():
    """订阅机载视频话题。没有相机时这里不会有任何帧，属于正常。"""
    try:
        from unitree_sdk2py.core.channel import ChannelSubscriber
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import Go2FrontVideoData_

        def cb(msg):
            blob = bytes(msg.video720p) or bytes(msg.video360p)
            if not blob:
                return
            now = time.time()
            with lock:
                v = state["video"]
                v["frames"] += 1
                v["last_ts"] = now
                if blob[:2] == b"\xff\xd8":
                    v["jpeg"] = blob
                    v["codec"] = "jpeg"
                elif blob[:4] == b"\x00\x00\x00\x01" or blob[:3] == b"\x00\x00\x01":
                    v["codec"] = "h264"
                    v["note"] = "机载视频是 H.264，浏览器不能直接放；需要机载推 MJPEG"
                else:
                    v["codec"] = "unknown"

        ChannelSubscriber("rt/frontvideostream", Go2FrontVideoData_).Init(cb, 5)
        with lock:
            state["video"]["source"] = "dds"
            state["video"]["note"] = "已订阅 rt/frontvideostream，等待相机出图"
        log("已订阅 rt/frontvideostream")
    except Exception as e:
        log(f"订阅视频话题失败：{e}")


def start_video_url(url):
    """外部视频源：MJPEG 流或 JPEG 快照。给以后接 RTSP 转 MJPEG 留的口子。"""
    import urllib.request

    # 必须绕开系统代理：本机挂着 Clash 时，urllib 会把发往 192.168.123.x 的
    # 请求也塞进代理，结果就是"流明明在推，桥这边一直 Timeout"。
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    with lock:
        state["video"]["source"] = "url"
        state["video"]["note"] = f"外部源 {url}"

    def loop():
        while True:
            try:
                req = urllib.request.Request(url, headers={"User-Agent": "shiqian/1.2"})
                with opener.open(req, timeout=5) as resp:
                    ctype = (resp.headers.get("Content-Type") or "").lower()
                    if "multipart" in ctype:
                        buf = b""
                        while True:
                            chunk = resp.read(8192)
                            if not chunk:
                                break
                            buf += chunk
                            while True:
                                start = buf.find(b"\xff\xd8")
                                end = buf.find(b"\xff\xd9", start + 2) if start >= 0 else -1
                                if start < 0 or end < 0:
                                    buf = buf[-1 << 20:] if len(buf) > (1 << 20) else buf
                                    break
                                jpg = buf[start:end + 2]
                                buf = buf[end + 2:]
                                with lock:
                                    v = state["video"]
                                    v["jpeg"] = jpg
                                    v["codec"] = "jpeg"
                                    v["frames"] += 1
                                    v["last_ts"] = time.time()
                        time.sleep(0.5)
                    else:
                        data = resp.read()
                        if data[:2] == b"\xff\xd8":
                            with lock:
                                v = state["video"]
                                v["jpeg"] = data
                                v["codec"] = "jpeg"
                                v["frames"] += 1
                                v["last_ts"] = time.time()
                        time.sleep(0.25)
            except Exception as e:
                with lock:
                    state["video"]["note"] = f"外部视频源连不上：{type(e).__name__}"
                time.sleep(2.0)

    threading.Thread(target=loop, name="video-url", daemon=True).start()


# ------------------------------------------------------------ 离线识别 ----
# 用 vosk 的小型中文模型，把切出来的每句话转成文字，供「自动接待」直接用。
# 模型不在 / vosk 没装 都不影响麦克风和切片，只是 text 一直为空。
VOSK_MODEL = (os.environ.get("SHIQIAN_VOSK_MODEL")
              or os.path.join(BASE_DIR, "models", "vosk-model-small-cn-0.22"))
_asr = {"model": None, "ready": False, "loading": False,
        "error": "", "path": VOSK_MODEL}
_asr_lock = threading.Lock()


def _ascii_model_dir(src):
    r"""
    vosk 的 C++ 层在 Windows 上打不开带中文的绝对路径（报 "does not contain model files"），
    所以模型在中文目录里时，先复制一份到 %LOCALAPPDATA%\G1\ 下再用。
    """
    try:
        src.encode("ascii")
        return src
    except UnicodeEncodeError:
        pass
    base = os.path.join(os.environ.get("LOCALAPPDATA") or tempfile.gettempdir(),
                        "G1", os.path.basename(src.rstrip("\\/")))
    if not os.path.isdir(base):
        try:
            import shutil
            os.makedirs(os.path.dirname(base), exist_ok=True)
            shutil.copytree(src, base)
        except Exception as e:  # noqa: BLE001
            log(f"模型复制到 ASCII 路径失败：{e}")
            return src
    return base


def asr_load():
    with _asr_lock:
        if _asr["ready"] or _asr["loading"]:
            return
        _asr["loading"] = True
    try:
        from vosk import Model, SetLogLevel

        SetLogLevel(-1)
        if not os.path.isdir(VOSK_MODEL):
            raise RuntimeError(f"没找到模型目录 {VOSK_MODEL}")
        _asr["model"] = Model(_ascii_model_dir(VOSK_MODEL))
        _asr["ready"] = True
        log(f"离线识别就绪：{os.path.basename(VOSK_MODEL)}")
    except Exception as e:  # noqa: BLE001
        _asr["error"] = f"{type(e).__name__}: {e}"
        log(f"离线识别不可用：{_asr['error']}")
    finally:
        _asr["loading"] = False


def asr_transcribe(path):
    """wav 文件 -> 文本（中文不带空格）。失败返回空串。"""
    if not _asr["ready"]:
        asr_load()
    if not _asr["ready"]:
        return ""
    try:
        from vosk import KaldiRecognizer

        with wave.open(path, "rb") as w:
            frames = w.readframes(w.getnframes())
        rec = KaldiRecognizer(_asr["model"], SAMPLE_RATE)
        rec.AcceptWaveform(frames)
        text = json.loads(rec.FinalResult()).get("text") or ""
        return text.replace(" ", "").strip()
    except Exception as e:  # noqa: BLE001
        _asr["error"] = f"{type(e).__name__}: {e}"
        log(f"识别失败：{_asr['error']}")
        return ""


_VOICE_WORKER = {"proc": None, "q": None, "lock": threading.Lock()}


def _voice_worker_spawn():
    cmd = [sys.executable, "-u", os.path.join(BASE_DIR, "voice_tool.py"), "serve"]
    net_addr = str(_DDS_INFO.get("addr") or "").strip()
    net_kind = str(_DDS_INFO.get("kind") or "wired").strip() or "wired"
    if net_addr:
        cmd.extend(["--net-addr", net_addr, "--net-kind", net_kind])
    flags = 0x08000000 if os.name == "nt" else 0
    env = dict(os.environ)
    env["PYTHONUTF8"] = "1"
    env["PYTHONIOENCODING"] = "utf-8"
    proc = subprocess.Popen(
        cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, bufsize=1, creationflags=flags, env=env,
    )
    q = queue.Queue()

    def _reader(p, qq):
        try:
            for line in p.stdout:
                qq.put(line)
        except Exception:
            pass
        qq.put(None)

    threading.Thread(target=_reader, args=(proc, q), name="voice-worker-reader", daemon=True).start()
    _VOICE_WORKER["proc"] = proc
    _VOICE_WORKER["q"] = q


def _voice_worker_stop():
    p = _VOICE_WORKER.get("proc")
    if p is not None and p.poll() is None:
        try:
            p.kill()
        except Exception:
            pass
    _VOICE_WORKER["proc"] = None
    _VOICE_WORKER["q"] = None


def _voice_rpc_subprocess(mode, volume=None, timeout=12.0):
    """通过常驻独立子进程 voice_tool.py 调 voice 服务（避开桥进程 DDS RPC 超时）。

    首次调用需等子进程初始化 DDS（约 3s），之后单次请求约 0.02s。
    """
    req = {"mode": mode}
    if volume is not None:
        req["volume"] = int(volume)
    with _VOICE_WORKER["lock"]:
        for _attempt in range(2):
            if _VOICE_WORKER.get("proc") is None or _VOICE_WORKER["proc"].poll() is not None:
                _voice_worker_spawn()
            proc = _VOICE_WORKER["proc"]
            q = _VOICE_WORKER["q"]
            try:
                proc.stdin.write(json.dumps(req, ensure_ascii=False) + "\n")
                proc.stdin.flush()
                deadline = time.time() + timeout
                while time.time() < deadline:
                    try:
                        line = q.get(timeout=max(0.05, deadline - time.time()))
                    except queue.Empty:
                        break
                    if line is None:
                        break
                    s = line.strip()
                    if s.startswith("{") and s.endswith("}"):
                        try:
                            data = json.loads(s)
                        except Exception:
                            continue
                        if data.get("ready") and data.get("code") is None:
                            continue
                        return data
            except Exception:
                pass
            _voice_worker_stop()
    raise RuntimeError("voice_worker 无响应")


# ------------------------------------------------------------ 麦克风 ----
class MicWorker:
    """
    一条线程干三件事：
      1) 打开 voice 服务的麦克风推流（mode=1）并加入 UDP 组播；
      2) 实时算电平/波形给页面；
      3) auto=True 时用 VAD 自动切句，每句落一个 wav。

    注意：mode 本来就是 1 的时候不再重复 set_mode —— 那会让机器人
    把"唤醒模式"再播一遍，现场听着像故障。
    """

    def __init__(self):
        self.thread = None
        self.stop_evt = threading.Event()
        self.sock = None
        self.frames = bytearray()
        self.voice = None
        self.audio_client = None
        self.auto = True
        self._reset_vad()
        self._seg_seq = 0
        self._tts_lock = threading.Lock()
        self._tts_until = 0.0          # 防回声截止时间戳（now < _tts_until 时 VAD 暂停切句）
        self._tts_last = {"mode": "", "engine": "", "voice": TTS_VOICE_DEFAULT,
                          "rate": TTS_RATE_DEFAULT, "dur": 0.0, "ts": 0.0, "text": ""}
        self._music_thread = None
        self._airharp_proc = None
        self._airharp_ready = False
        self._airharp_lock = threading.Lock()
        self._music_stop_evt = threading.Event()
        self._music_proc = None
        self._music_stop_file = ""

    def _reset_vad(self):
        self._pre = deque(maxlen=VAD_PREROLL)
        self._in_speech = False
        self._silence_run = 0
        self._speech_run = 0
        self._seg = []
        self._seg_start = 0.0
        self._noise = 0.006

    def _voice_client(self):
        """voice 服务的裸 RPC 客户端：1001=TTS 1007=GET_MODE 1008=SET_MODE"""
        if self.voice is not None:
            return self.voice
        from unitree_sdk2py.rpc.client import Client

        c = Client("voice", False)
        c.SetTimeout(5.0)
        c._SetApiVerson("1.0.0.0")
        for api_id in range(1001, 1020):
            c._RegistApi(api_id, 0)
        self.voice = c
        return c

    def _audio_client(self):
        """AudioClient 包装子类：在不改动 site-packages 原文件的前提下修正 SDK
        `self.tts_index += self.tts_index` 恒 0 的 bug，并提供 PlayStream (1003)。
        """
        if self.audio_client is not None:
            return self.audio_client
        from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient

        class _FixedAudioClient(AudioClient):
            def TtsMaker(self, text: str, speaker_id: int):
                self.tts_index = (self.tts_index + 1) % 1000000
                p = {"index": self.tts_index, "text": text, "speaker_id": speaker_id}
                code, _ = self._Call(1001, json.dumps(p))
                return code

        c = _FixedAudioClient()
        c.SetTimeout(6.0)
        c.Init()
        self.audio_client = c
        return c

    @staticmethod
    def _clean_tts_text(text: str) -> str:
        t = re.sub(r"\|\||[*#`_~<>^]", "", str(text or ""))
        t = re.sub(r"\s*[\r\n]+\s*", " ", t).strip()
        return t[:200]

    @staticmethod
    def _tts_cache_key(text: str, voice: str, rate: str) -> str:
        """与 shiqian_v9/modules/voice/cache.py 一致的 16 位 sha256 缓存键。"""
        raw = f"{voice}|{rate}|{text}".encode("utf-8")
        return hashlib.sha256(raw).hexdigest()[:16]

    @staticmethod
    def _read_wav_pcm_16k(wav_path: str):
        with wave.open(wav_path, "rb") as w:
            sr, ch, sw, nframes = w.getframerate(), w.getnchannels(), w.getsampwidth(), w.getnframes()
            pcm = w.readframes(nframes)
        if sr != 16000 or ch != 1 or sw != 2 or not pcm:
            raise RuntimeError(f"WAV 格式不符: {sr}Hz ch={ch} sw={sw} bytes={len(pcm)}")
        return pcm, nframes / float(sr)

    @staticmethod
    def _decode_mp3_to_wav_16k(mp3_path: str, wav_path: str):
        ffmpeg = _find_ffmpeg_exe()
        if not ffmpeg:
            raise RuntimeError("未找到 ffmpeg，无法将 MP3 解码为 16kHz PCM")
        r = subprocess.run(
            [ffmpeg, "-y", "-v", "error", "-i", mp3_path,
             "-ar", "16000", "-ac", "1", "-f", "wav", "-acodec", "pcm_s16le", wav_path],
            capture_output=True, text=True, timeout=15,
        )
        if r.returncode != 0 or not os.path.isfile(wav_path) or os.path.getsize(wav_path) < 128:
            raise RuntimeError(f"ffmpeg 解码失败 rc={r.returncode}: {r.stderr.strip()}")

    @classmethod
    def _synth_edge_pcm_16k(cls, text: str, voice: str = None, rate: str = None):
        """使用原配 Edge-TTS 神经语音包（默认 zh-CN-XiaoxiaoNeural, +5%）合成 16kHz PCM，
        并自动读写 shiqian_v9/data/tts_cache 缓存（命中缓存零延迟且断网可用）。
        返回 (pcm_bytes, duration_s, engine_tag)。
        """
        v = (voice or TTS_VOICE_DEFAULT).strip()
        rt = (rate or TTS_RATE_DEFAULT).strip()
        os.makedirs(TTS_CACHE_DIR, exist_ok=True)
        key = cls._tts_cache_key(text, v, rt)
        mp3_cache = os.path.join(TTS_CACHE_DIR, f"{key}.mp3")
        wav_cache = os.path.join(TTS_CACHE_DIR, f"{key}_16k.wav")

        # 1) 优先直读 16kHz WAV 缓存（零延迟、纯离线）
        if os.path.isfile(wav_cache) and os.path.getsize(wav_cache) >= 512:
            try:
                pcm, dur = cls._read_wav_pcm_16k(wav_cache)
                os.utime(wav_cache, None)
                return pcm, dur, "edge_cache"
            except Exception:
                pass

        # 2) 若已有 .mp3 缓存（例如 VoiceEngine 预热生成），本地解码一次并落盘 _16k.wav
        if os.path.isfile(mp3_cache) and os.path.getsize(mp3_cache) >= 512:
            tmp_wav = wav_cache + ".part"
            try:
                cls._decode_mp3_to_wav_16k(mp3_cache, tmp_wav)
                os.replace(tmp_wav, wav_cache)
                pcm, dur = cls._read_wav_pcm_16k(wav_cache)
                return pcm, dur, "edge_cache"
            except Exception:
                try:
                    if os.path.exists(tmp_wav):
                        os.remove(tmp_wav)
                except OSError:
                    pass

        # 3) 在线调用 Edge-TTS（优先内置库，其次系统 edge-tts.exe）
        tmp_mp3 = mp3_cache + ".part"
        tmp_wav = wav_cache + ".part"
        try:
            synth_ok = False
            try:
                import asyncio
                import edge_tts

                async def _edge_save():
                    c = edge_tts.Communicate(text, v, rate=rt)
                    await asyncio.wait_for(c.save(tmp_mp3), timeout=max(20.0, TTS_SYNTH_TIMEOUT + 4.0))

                asyncio.run(_edge_save())
                synth_ok = os.path.isfile(tmp_mp3) and os.path.getsize(tmp_mp3) >= 512
            except ImportError:
                pass

            if not synth_ok:
                exe = _find_edge_tts_exe()
                if not exe:
                    raise RuntimeError("未找到 edge-tts（库或命令行）")
                cmd = [exe, "--voice", v, f"--rate={rt}", "--text", text, "--write-media", tmp_mp3]
                r = subprocess.run(
                    cmd, capture_output=True, text=True,
                    timeout=max(20.0, TTS_SYNTH_TIMEOUT + 4.0),
                )
                if r.returncode != 0 or not os.path.isfile(tmp_mp3) or os.path.getsize(tmp_mp3) < 512:
                    raise RuntimeError(f"edge-tts 合成失败 rc={r.returncode}: {(r.stderr or r.stdout).strip()[:160]}")

            cls._decode_mp3_to_wav_16k(tmp_mp3, tmp_wav)
            os.replace(tmp_mp3, mp3_cache)
            os.replace(tmp_wav, wav_cache)
            pcm, dur = cls._read_wav_pcm_16k(wav_cache)
            return pcm, dur, "edge"
        finally:
            for p in (tmp_mp3, tmp_wav):
                if os.path.exists(p):
                    try:
                        os.remove(p)
                    except OSError:
                        pass

    @staticmethod
    def _synth_sapi_pcm_16k(text: str):
        """用 Windows 内置 SAPI5 (zh-CN) 离线合成 16kHz 16-bit mono PCM（断网兜底）。
        通过环境变量传递路径和文本，避免路径含单引号/中文引号导致 PowerShell 语法错误。
        返回 (pcm_bytes, duration_s)。
        """
        fd, wav_path = tempfile.mkstemp(prefix="sq_tts_", suffix=".wav")
        os.close(fd)
        try:
            ps_script = (
                "Add-Type -AssemblyName System.Speech; "
                "$s = New-Object System.Speech.Synthesis.SpeechSynthesizer; "
                "$v = $s.GetInstalledVoices() | Where-Object { $_.Enabled }; "
                "$zh = $v | Where-Object { $_.VoiceInfo.Culture.Name -like 'zh*' } | Select-Object -First 1; "
                "if ($zh) { $s.SelectVoice($zh.VoiceInfo.Name) }; "
                "$fmt = New-Object System.Speech.AudioFormat.SpeechAudioFormatInfo("
                "16000, [System.Speech.AudioFormat.AudioBitsPerSample]::Sixteen, "
                "[System.Speech.AudioFormat.AudioChannel]::Mono); "
                "$s.SetOutputToWaveFile($env:TTS_WAV_PATH, $fmt); "
                "$s.Rate = 0; $s.Volume = 100; "
                "$s.Speak($env:TTS_TEXT); "
                "$s.Dispose();"
            )
            env = os.environ.copy()
            env["TTS_WAV_PATH"] = wav_path
            env["TTS_TEXT"] = text
            r = subprocess.run(
                ["powershell", "-NoProfile", "-Command", ps_script],
                capture_output=True, text=True, env=env, timeout=20,
            )
            if r.returncode != 0:
                raise RuntimeError(f"SAPI5 合成失败 rc={r.returncode}: {r.stderr.strip()}")
            with wave.open(wav_path, "rb") as w:
                sr, ch, sw, nframes = w.getframerate(), w.getnchannels(), w.getsampwidth(), w.getnframes()
                pcm = w.readframes(nframes)
            if sr != 16000 or ch != 1 or sw != 2 or not pcm:
                raise RuntimeError(f"WAV 格式不符: {sr}Hz ch={ch} sw={sw} bytes={len(pcm)}")
            return pcm, nframes / float(sr)
        finally:
            try:
                os.remove(wav_path)
            except OSError:
                pass

    def mute_vad_for(self, seconds: float):
        """延长防回声静音窗口，并丢弃未完成的半句，避免把机器人自己的播报当访客。"""
        until = time.time() + max(0.0, float(seconds))
        if until > self._tts_until:
            self._tts_until = until
        self._in_speech = False
        self._seg = []
        self._speech_run = 0
        self._silence_run = 0
        self._pre.clear()

    def _stream_pcm_worker(self, pcm: bytes, dur: float, text: str,
                           engine: str = "edge", voice: str = "", rate: str = ""):
        app_name = "shiqian_tts"
        stream_id = str(int(time.time() * 1000))
        chunk_size = 96000  # 3.0s @ 16kHz s16le mono（与官方 wav.py 一致）
        with self._tts_lock:
            aud = self._audio_client()
            t0 = time.time()
            self.mute_vad_for(dur + TTS_ECHO_TAIL_SEC)
            for off in range(0, len(pcm), chunk_size):
                chunk = pcm[off: off + chunk_size]
                res = aud.PlayStream(app_name, stream_id, chunk)
                rc = res[0] if isinstance(res, tuple) else res
                if rc != 0:
                    log(f"PlayStream 分片失败 off={off} rc={rc}")
                    break
                if off + chunk_size < len(pcm):
                    time.sleep(1.0)
            rem = (t0 + dur + 0.35) - time.time()
            if rem > 0:
                time.sleep(min(rem, 15.0))
            try:
                aud.PlayStop(app_name)
            except Exception:
                pass
            self._tts_last = {
                "mode": "playstream",
                "engine": engine,
                "voice": voice or TTS_VOICE_DEFAULT,
                "rate": rate or TTS_RATE_DEFAULT,
                "dur": round(dur, 2),
                "ts": time.time(),
                "text": text[:40],
            }

    def tts(self, text, speaker_id=0, mode=None, async_play=False, voice=None, rate=None):
        """用机器人喇叭播报一句话。
        ★★ 语音合成优先级（通过 AudioClient.PlayStream API 1003 推 16kHz PCM 到 G1 喇叭）：
          1) 本地缓存命中（data/tts_cache，原配 zh-CN-XiaoxiaoNeural，零延迟且断网可用）
          2) Edge-TTS 神经语音包（zh-CN-XiaoxiaoNeural，+5%，自动写缓存）
          3) 断网兜底：Windows SAPI5（仅当无缓存且断网/超时时降级）
          4) 显式 mode="voice1001" 或 PlayStream 失败时回退官方 API 1001
        """
        clean = self._clean_tts_text(text)
        if not clean:
            return 0
        use_mode = (mode or TTS_MODE_DEFAULT or "playstream").strip().lower()
        use_voice = (voice or TTS_VOICE_DEFAULT).strip()
        use_rate = (rate or TTS_RATE_DEFAULT).strip()

        if use_mode != "voice1001":
            pcm = None
            dur = 0.0
            engine = ""
            if use_mode not in ("sapi", "sapi5"):
                try:
                    pcm, dur, engine = self._synth_edge_pcm_16k(clean, voice=use_voice, rate=use_rate)
                except Exception as e:
                    log(f"Edge-TTS({use_voice}) 合成失败，降级离线 SAPI5：{e}")
            if pcm is None:
                try:
                    pcm, dur = self._synth_sapi_pcm_16k(clean)
                    engine = "sapi5"
                except Exception as e:
                    log(f"SAPI5 离线合成失败，回退 API 1001：{e}")
            if pcm is not None:
                self.mute_vad_for(dur + TTS_ECHO_TAIL_SEC)
                self._tts_last = {
                    "mode": "playstream",
                    "engine": engine,
                    "voice": use_voice if engine.startswith("edge") else "SAPI5-Huihui",
                    "rate": use_rate,
                    "dur": round(dur, 2),
                    "ts": time.time(),
                    "text": clean[:40],
                }
                if async_play:
                    threading.Thread(
                        target=self._stream_pcm_worker,
                        args=(pcm, dur, clean, engine, use_voice, use_rate),
                        name="tts-playstream",
                        daemon=True,
                    ).start()
                else:
                    self._stream_pcm_worker(pcm, dur, clean, engine, use_voice, use_rate)
                log(f"TTS(PlayStream/{engine} {use_voice} {dur:.2f}s) 已下发：{clean[:30]}{'…' if len(clean) > 30 else ''}")
                return 0

        # 备选：官方 API 1001（走子类修正后的递增 tts_index）
        est_dur = max(1.5, len(clean) * 0.24)
        self.mute_vad_for(est_dur + TTS_ECHO_TAIL_SEC)
        aud = self._audio_client()
        code = aud.TtsMaker(clean, int(speaker_id))
        if code == 0:
            self._tts_last = {
                "mode": "voice1001",
                "engine": "voice1001",
                "voice": f"unitree_spk_{speaker_id}",
                "rate": "",
                "dur": round(est_dur, 2),
                "ts": time.time(),
                "text": clean[:40],
            }
            log(f"TTS(1001) 已下发：{clean[:30]}{'…' if len(clean) > 30 else ''}")
        return code

    # ---- 独立子进程 TTS 播放（2026-12-22 修复桥内 PlayStream 3104）----
    def tts_via_subprocess(self, text, speaker_id=0, mode=None, async_play=False,
                           voice=None, rate=None, result_info=None):
        """合成语音后交给独立子进程 music_player.py 推送到机器人喇叭。

        桥进程同时挂着视频 / 低状态等 DDS 订阅，实测桥内 AudioClient.PlayStream
        会持续返回 3104（RPC 超时）；独立子进程只跑音频 RPC 稳定。
        本方法为新增独立实现，不改动既有 tts()/_vad()/_audio_client()；
        mode=voice1001 或两条合成链路都失败时仍回退原 tts()。
        """
        clean = self._clean_tts_text(text)
        if not clean:
            return 0
        use_mode = (mode or TTS_MODE_DEFAULT or "playstream").strip().lower()
        use_voice = (voice or TTS_VOICE_DEFAULT).strip()
        use_rate = (rate or TTS_RATE_DEFAULT).strip()
        if use_mode == "voice1001":
            return self.tts(clean, speaker_id, mode=mode, async_play=async_play,
                            voice=voice, rate=rate)

        pcm = None
        dur = 0.0
        engine = ""
        if use_mode not in ("sapi", "sapi5"):
            try:
                pcm, dur, engine = self._synth_edge_pcm_16k(
                    clean, voice=use_voice, rate=use_rate)
            except Exception as e:
                log(f"Edge-TTS({use_voice}) 合成失败，降级离线 SAPI5：{e}")
        if pcm is None:
            try:
                pcm, dur = self._synth_sapi_pcm_16k(clean)
                engine = "sapi5"
            except Exception as e:
                log(f"SAPI5 离线合成失败，回退 API 1001：{e}")
                return self.tts(clean, speaker_id, mode="voice1001",
                                async_play=async_play, voice=use_voice, rate=use_rate)

        # 写临时 WAV：music_player.py 只接受 16kHz / 16bit / mono
        fd, wav_path = tempfile.mkstemp(prefix="sq_tts_play_", suffix=".wav")
        os.close(fd)
        try:
            with wave.open(wav_path, "wb") as w:
                w.setnchannels(1)
                w.setsampwidth(2)
                w.setframerate(16000)
                w.writeframes(pcm)
        except Exception as e:
            try:
                os.remove(wav_path)
            except OSError:
                pass
            raise RuntimeError(f"写临时音频失败：{e}")

        self.mute_vad_for(dur + TTS_ECHO_TAIL_SEC)
        self._tts_last = {
            "mode": "playstream",
            "engine": engine,
            "voice": use_voice if engine.startswith("edge") else "SAPI5-Huihui",
            "rate": use_rate,
            "dur": round(dur, 2),
            "ts": time.time(),
            "text": clean[:40],
        }
        if isinstance(result_info, dict):
            result_info.update(self._tts_last)
        cmd = [
            sys.executable, "-u", os.path.join(BASE_DIR, "music_player.py"),
            wav_path, "--app", "shiqian_tts",
        ]
        net_addr = str(_DDS_INFO.get("addr") or "").strip()
        net_kind = str(_DDS_INFO.get("kind") or "wired").strip() or "wired"
        if net_addr:
            cmd.extend(["--net-addr", net_addr, "--net-kind", net_kind])

        def _run_player():
            with self._tts_lock:
                try:
                    r = subprocess.run(
                        cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                        text=True, timeout=max(20.0, dur + 20.0),
                    )
                    if r.returncode != 0:
                        tail = " | ".join((r.stdout or "").strip().splitlines()[-3:])
                        log(f"TTS 子进程播放失败 rc={r.returncode}: {tail}")
                except Exception as e:
                    log(f"TTS 子进程播放异常：{type(e).__name__}: {e}")
                finally:
                    try:
                        os.remove(wav_path)
                    except OSError:
                        pass

        if async_play:
            threading.Thread(target=_run_player, name="tts-player", daemon=True).start()
        else:
            _run_player()
        log(f"TTS(PlayStream/{engine} {use_voice} {dur:.2f}s) 已下发："
            f"{clean[:30]}{'…' if len(clean) > 30 else ''}")
        return 0

    # ---- 歌曲点唱（本地 16kHz WAV → 机器人喇叭，只读音频，不发任何运动指令）----
    def music_play(self, wav_path: str, name: str = ""):
        """把一首 16kHz/16bit/mono WAV 推到机器人喇叭。

        实际推流放在独立子进程 music_player.py 里跑：桥进程同时挂着视频/低状态等
        DDS 订阅，实测桥内直接 PlayStream 会间歇性 3104 超时；独立进程只跑音频 RPC 稳定。
        与 TTS 共用 _tts_lock 串行，播放期间静音 VAD 防回声；不修改麦克风开关状态。
        """
        pcm, dur = self._read_wav_pcm_16k(wav_path)
        if dur <= 0 or not pcm:
            raise RuntimeError("音频为空")
        self.music_stop()
        evt = threading.Event()
        stop_file = os.path.join(
            tempfile.gettempdir(), f"shiqian_music_stop_{os.getpid()}_{int(time.time() * 1000)}.flag"
        )
        try:
            os.remove(stop_file)
        except OSError:
            pass
        self._music_stop_evt = evt
        self._music_stop_file = stop_file
        label = name or os.path.splitext(os.path.basename(wav_path))[0]
        script = os.path.join(BASE_DIR, "music_player.py")
        if not os.path.isfile(script):
            raise RuntimeError(f"缺少播放脚本：{script}")
        env = os.environ.copy()
        env["PYTHONIOENCODING"] = "utf-8"
        env["PYTHONUNBUFFERED"] = "1"
        with lock:
            state["music"].update({
                "playing": True, "ready": False, "name": label,
                "file": os.path.basename(wav_path),
                "dur": round(dur, 2), "pos": 0.0,
                "started_at": time.time(), "error": "",
            })
        cmd = [sys.executable, "-u", script, wav_path,
               "--stop-file", stop_file, "--app", MUSIC_APP_NAME]
        net_addr = str(_DDS_INFO.get("addr") or "").strip()
        if net_addr:
            cmd += ["--net-addr", net_addr,
                    "--net-kind", str(_DDS_INFO.get("kind") or "wired")]
        try:
            proc = subprocess.Popen(
                cmd,
                cwd=BASE_DIR, stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, encoding="utf-8", errors="replace", bufsize=1, env=env,
            )
        except Exception as e:
            with lock:
                state["music"]["playing"] = False
                state["music"]["error"] = f"{type(e).__name__}: {e}"
            raise RuntimeError(f"拉起播放进程失败：{e}")
        self._music_proc = proc
        t = threading.Thread(target=self._music_monitor, args=(proc, dur, label, evt, stop_file),
                             name="music-monitor", daemon=True)
        self._music_thread = t
        t.start()
        self.mute_vad_for(dur + TTS_ECHO_TAIL_SEC)
        log(f"歌曲点唱开始：{label} {dur:.2f}s（{len(pcm)} 字节 16kHz PCM，独立播放进程 PID {proc.pid}）")
        return dur

    def music_stop(self):
        self._music_stop_evt.set()
        stop_file = self._music_stop_file
        if stop_file:
            try:
                with open(stop_file, "w", encoding="utf-8") as f:
                    f.write("stop")
            except OSError:
                pass
        t = self._music_thread
        if t is not None and t.is_alive() and t is not threading.current_thread():
            t.join(timeout=4.5)
        proc = self._music_proc
        if proc is not None and proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=2.0)
            except Exception:
                pass
        with lock:
            state["music"]["playing"] = False
        self.airharp_stop()
        return True

    # ---- 隔空空气琴 · 机器人喇叭常驻发声守护进程 ----
    def _ensure_airharp_speaker(self):
        with self._airharp_lock:
            proc = self._airharp_proc
            if proc is not None and proc.poll() is None:
                return proc, bool(self._airharp_ready)
            script = os.path.join(BASE_DIR, "airharp_speaker.py")
            if not os.path.isfile(script):
                raise RuntimeError(f"缺少发声脚本：{script}")
            env = os.environ.copy()
            env["PYTHONIOENCODING"] = "utf-8"
            env["PYTHONUNBUFFERED"] = "1"
            cmd = [sys.executable, "-u", script, "--app", "shiqian_airharp"]
            net_addr = str(_DDS_INFO.get("addr") or "").strip()
            if net_addr:
                cmd += ["--net-addr", net_addr,
                        "--net-kind", str(_DDS_INFO.get("kind") or "wired")]
            proc = subprocess.Popen(
                cmd,
                cwd=BASE_DIR,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                encoding="utf-8",
                errors="replace",
                bufsize=1,
                env=env,
            )
            self._airharp_proc = proc
            self._airharp_ready = False

            def _watch(p):
                try:
                    for raw in p.stdout:
                        line = raw.strip()
                        if not line:
                            continue
                        if line == "READY":
                            with self._airharp_lock:
                                if self._airharp_proc is p:
                                    self._airharp_ready = True
                            log(f"空气琴喇叭守护进程已就绪（PID {p.pid}）")
                        elif line.startswith("ERROR"):
                            log(f"空气琴喇叭：{line}")
                except Exception:
                    pass
                finally:
                    with self._airharp_lock:
                        if self._airharp_proc is p:
                            self._airharp_ready = False

            threading.Thread(target=_watch, args=(proc,), name="airharp-spk-mon", daemon=True).start()
            return proc, False

    def airharp_note(self, freq: float = 392.0, timbre: str = "guzheng", dur: float = 0.80, gain: float = 0.78):
        proc, ready = self._ensure_airharp_speaker()
        f = max(110.0, min(2093.0, float(freq or 392.0)))
        tb = str(timbre or "guzheng").strip().lower()
        if tb not in ("guzheng", "harp", "chime"):
            tb = "guzheng"
        d = max(0.25, min(0.90, float(dur or 0.80)))
        g = max(0.0, min(1.0, float(gain if gain is not None else 0.78)))
        payload = json.dumps({"freq": f, "timbre": tb, "dur": d, "gain": g}) + "\n"
        try:
            proc.stdin.write(payload)
            proc.stdin.flush()
        except Exception as e:
            with self._airharp_lock:
                self._airharp_ready = False
                self._airharp_proc = None
            raise RuntimeError(f"写入空气琴发声进程失败：{e}")
        self.mute_vad_for(d + 0.6)
        return {"ready": ready, "freq": round(f, 2), "timbre": tb, "dur": round(d, 2)}

    def airharp_stop(self):
        with self._airharp_lock:
            proc = self._airharp_proc
        if proc is None or proc.poll() is not None:
            return True
        try:
            proc.stdin.write('{"cmd":"stop"}\n')
            proc.stdin.flush()
        except Exception:
            pass
        return True

    def _music_monitor(self, proc, dur: float, label: str, evt: threading.Event, stop_file: str):
        final_bad = 0
        done_line = ""
        try:
            with self._tts_lock:
                for raw in proc.stdout:
                    line = (raw or "").strip()
                    if not line:
                        continue
                    if line.startswith("PROGRESS pos="):
                        try:
                            pos = float(line.split("=", 1)[1])
                        except ValueError:
                            pos = 0.0
                        with lock:
                            state["music"]["pos"] = round(min(dur, pos), 2)
                    elif line.startswith("READY"):
                        with lock:
                            state["music"]["ready"] = True
                        log(f"歌曲播放进程：{line}")
                    elif line.startswith("WARN "):
                        # 重试中的单次失败：有预缓冲吸收，不计入最终失败数
                        log(f"歌曲播放：{line}")
                    elif line.startswith("ERROR "):
                        with lock:
                            state["music"]["error"] = line[6:].strip()
                        log(f"歌曲播放：{line}")
                    elif line.startswith("DONE ") or line.startswith("STOPPED "):
                        done_line = line
                        for part in line.split():
                            if part.startswith("rc_bad="):
                                try:
                                    final_bad = int(part.split("=", 1)[1])
                                except ValueError:
                                    pass
                        log(f"歌曲播放进程：{line}")
                    else:
                        log(f"歌曲播放：{line}")
                code = proc.wait()
                with lock:
                    state["music"]["playing"] = False
                    state["music"]["ready"] = False
                    if not evt.is_set() and not state["music"]["error"]:
                        if code == 0 and final_bad == 0:
                            state["music"]["pos"] = round(dur, 2)
                        else:
                            state["music"]["error"] = f"播放进程退出码 {code}（失败分片 {final_bad}）"
        except Exception as e:
            with lock:
                state["music"]["playing"] = False
                state["music"]["ready"] = False
                state["music"]["error"] = f"{type(e).__name__}: {e}"
            log(f"歌曲监控异常：{type(e).__name__}: {e}")
        finally:
            try:
                os.remove(stop_file)
            except OSError:
                pass
            self._music_proc = None
            self._music_stop_file = ""
        tail = f" {done_line}" if done_line else ""
        log(f"歌曲点唱结束：{label}{'（手动停止）' if evt.is_set() else ''}{tail}")

    # ---- 音量（voice API 1005 读 / 1006 写）----
    def get_volume(self):
        """读喇叭音量。返回 (code, volume 或 None)。

        ★ 一定要**先读**再改。机器人音量上限就是 100，用户说"再大 30%"
          时如果当前已经 100，那就是硬件到顶了 —— 只能如实告诉他，
          不能假装调过然后说"已经加大了"。
        走独立子进程 voice_tool.py，避免桥内常驻 RPC 超时。
        """
        try:
            d = _voice_rpc_subprocess("get")
            code = int(d.get("code", -1))
            if code != 0:
                return code, None
            vol = d.get("volume")
            return 0, (int(vol) if vol is not None else None)
        except Exception as e:
            log(f"读取音量失败：{type(e).__name__}: {e}")
            return -1, None

    def set_volume(self, volume):
        """设喇叭音量（0~100）。返回 voice 的返回码。"""
        try:
            v = int(max(0, min(100, int(volume))))
        except (TypeError, ValueError):
            return -2
        try:
            d = _voice_rpc_subprocess("set", v)
            code = int(d.get("code", -1))
        except Exception as e:
            log(f"设置音量失败：{type(e).__name__}: {e}")
            return -1
        if code == 0:
            log(f"音量已设为 {v}")
        return code

    def start(self, auto=True):
        with lock:
            if state["mic"]["active"]:
                self.auto = bool(auto)
                state["mic"]["auto"] = self.auto
                return True, "麦克风已在采集"
            state["mic"].update({
                "error": "", "packets": 0, "bytes": 0, "auto": bool(auto),
                "active": True, "segments": 0,
            })
            state["mic"]["envelope"].clear()
        self.auto = bool(auto)
        self._reset_vad()
        self.stop_evt.clear()
        self.frames = bytearray()
        self.thread = threading.Thread(target=self._run, name="mic", daemon=True)
        self.thread.start()
        return True, "麦克风已打开" + ("（自动切句）" if self.auto else "（整段录音）")

    def stop(self):
        self.stop_evt.set()
        t = self.thread
        if t is not None:
            t.join(timeout=2.5)
        self.thread = None
        return True, "麦克风已关闭"

    def _run(self):
        prev_mode = None
        changed = False
        try:
            voice = self._voice_client()
            code, data = voice._Call(1007, "{}")
            if code == 0 and data:
                try:
                    prev_mode = json.loads(data).get("mode")
                except Exception:
                    prev_mode = None

            if prev_mode == 1:
                # 已经是"麦克风+ASR 打开"的状态：直接收，不要再触发一次唤醒播报
                with lock:
                    state["mic"]["mode"] = 1
                    state["mic"]["prior_mode"] = 1
                log("voice 已是 mode=1，跳过 set_mode（避免重复播报唤醒提示）")
            else:
                voice._Call(1008, json.dumps({"mode": 1}))
                changed = True
                with lock:
                    state["mic"]["mode"] = 1
                    state["mic"]["prior_mode"] = prev_mode
                log(f"voice mode -> 1（原值 {prev_mode}）")
                time.sleep(0.8)

            addr = IFACE_ADDR or local_ip_for()
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
            sock.bind((addr, MCAST_PORT))
            mreq = struct.pack(
                "4s4s", socket.inet_aton(MCAST_GROUP), socket.inet_aton(addr)
            )
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
            sock.settimeout(0.5)
            self.sock = sock
            log(f"已加入组播 {MCAST_GROUP}:{MCAST_PORT} @ {addr}")

            while not self.stop_evt.is_set():
                try:
                    data, _ = sock.recvfrom(8192)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if data:
                    self._handle(data)
        except Exception as e:
            with lock:
                state["mic"]["error"] = f"{type(e).__name__}: {e}"
            log(f"麦克风线程异常：{e}")
        finally:
            try:
                if self.sock:
                    self.sock.close()
            except Exception:
                pass
            self.sock = None
            if self._in_speech and self._seg:
                self._emit_segment()          # 收工时把没说完的半句也留下
            if changed:
                try:
                    restore = prev_mode if prev_mode in (1, 2) else 1
                    self._voice_client()._Call(1008, json.dumps({"mode": restore}))
                    log(f"voice mode 还原为 {restore}")
                except Exception as e:
                    log(f"还原 voice mode 失败：{e}")
            with lock:
                m = state["mic"]
                m["active"] = False
                m["mode"] = None
                m["rms"] = 0.0
                m["peak"] = 0.0
            if self.frames:
                save_wav(bytes(self.frames))

    # ---------------- 每个 160ms 包 ----------------
    def _handle(self, data):
        now = time.time()
        n = len(data) // SAMPLE_WIDTH
        if not n:
            return
        samples = struct.unpack("<%dh" % n, data[: n * SAMPLE_WIDTH])
        peak = 0
        total = 0.0
        step = max(1, n // 400)
        cnt = 0
        for v in samples[::step]:
            total += v * v
            if abs(v) > peak:
                peak = abs(v)
            cnt += 1
        rms = (total / cnt) ** 0.5 / 32768.0 if cnt else 0.0

        with lock:
            m = state["mic"]
            m["packets"] += 1
            m["bytes"] += len(data)
            m["last_ts"] = now
            m["rms"] = round(rms, 4)
            m["peak"] = round(peak / 32768.0, 4)
            m["envelope"].append(round(rms, 4))
            if len(self.frames) < MAX_WAV_BYTES:
                self.frames.extend(data)
                m["record_seconds"] = round(
                    len(self.frames) / (SAMPLE_RATE * SAMPLE_WIDTH), 1
                )
            m["recording"] = len(self.frames) < MAX_WAV_BYTES

        if self.auto:
            self._vad(samples, now)

    # ---------------- 自动切句 ----------------
    def _vad(self, samples, now):
        # ★★ 2026-12-21 防回声闸：机器人自己播报期间（含尾音窗口）完全暂停 VAD 切句
        if now < self._tts_until:
            if self._in_speech or self._speech_run or self._seg:
                self._in_speech = False
                self._seg = []
                self._speech_run = 0
                self._silence_run = 0
                self._pre.clear()
            return
        thr_floor = VAD_ABS_FLOOR
        for i in range(0, len(samples) - VAD_FRAME + 1, VAD_FRAME):
            frame = samples[i: i + VAD_FRAME]
            energy = sum(v * v for v in frame) / len(frame)
            rms = (energy ** 0.5) / 32768.0

            if not self._in_speech:
                # 底噪慢速跟随：只在"非人声"时更新，避免把人声算进噪声
                self._noise = 0.97 * self._noise + 0.03 * rms
                thr = max(self._noise * VAD_THRESHOLD_RATIO, thr_floor)
                self._pre.append(frame)
                if rms > thr:
                    self._speech_run += 1
                    if self._speech_run >= VAD_START_FRAMES:
                        self._in_speech = True
                        self._silence_run = 0
                        self._seg = [f for pf in self._pre for f in pf]
                        self._seg_start = now - (len(self._seg) / SAMPLE_RATE)
                else:
                    self._speech_run = 0
            else:
                self._seg.extend(frame)
                thr = max(self._noise * VAD_THRESHOLD_RATIO, thr_floor)
                if rms < thr:
                    self._silence_run += 1
                else:
                    self._silence_run = 0
                too_long = (len(self._seg) / SAMPLE_RATE) >= VAD_MAX_SEC
                if self._silence_run >= VAD_END_FRAMES or too_long:
                    self._emit_segment()

    def _emit_segment(self):
        frames = self._seg
        self._seg = []
        self._in_speech = False
        self._silence_run = 0
        self._speech_run = 0
        self._pre.clear()
        dur = len(frames) / SAMPLE_RATE
        if dur < VAD_MIN_SEC:
            return
        peak = max((abs(v) for v in frames[::7]), default=0) / 32768.0
        if peak < VAD_MIN_PEAK:
            return
        try:
            os.makedirs(SEG_DIR, exist_ok=True)
            self._seg_seq += 1
            stamp = time.strftime("%H%M%S")
            seg_id = f"{stamp}_{int(time.time() * 1000) % 1000:03d}_{self._seg_seq % 1000:03d}"
            path = os.path.join(SEG_DIR, seg_id + ".wav")
            pcm = struct.pack("<%dh" % len(frames), *frames)
            with wave.open(path, "wb") as w:
                w.setnchannels(CHANNELS)
                w.setsampwidth(SAMPLE_WIDTH)
                w.setframerate(SAMPLE_RATE)
                w.writeframes(pcm)
            meta = {
                "id": seg_id,
                "ts": time.time(),
                "time": time.strftime("%H:%M:%S", time.localtime(self._seg_start or time.time())),
                "dur": round(dur, 2),
                "peak": round(peak, 3),
                "bytes": len(pcm),
                "text": "",
            }
            with lock:
                segs = state["segments"]
                segs.append(meta)
                state["mic"]["segments"] = len(segs)
                while len(segs) > SEG_MAX:
                    old = segs.pop(0)
                    try:
                        os.remove(os.path.join(SEG_DIR, old["id"] + ".wav"))
                    except OSError:
                        pass
            log(f"切出一句：{dur:.2f}s  peak={peak:.2f}")
            # 识别放到后台线程：模型首次加载 ~1 秒，别卡住收音
            threading.Thread(target=self._fill_text, args=(meta, path),
                             name="asr", daemon=True).start()
        except Exception as e:
            log(f"切句保存失败：{e}")

    def _fill_text(self, meta, path):
        try:
            text = asr_transcribe(path)
            if text:
                meta["text"] = text
                log(f"识别：{text}")
        except Exception as e:  # noqa: BLE001
            log(f"识别线程异常：{e}")


# ------------------------------------------------------- 激光雷达 ----
# G1 固件默认不启雷达驱动，DDS 上没有点云话题，所以绕过 DDS 直连 MID-360。
# 独立成 lidar_mid360.py，这里只做生命周期管理和状态汇总。
LIDAR = {"worker": None, "thread": None, "last_error": ""}


def _load_lidar_worker():
    """同目录导入 lidar_mid360（便携版可能被整个搬走，用文件路径导）。"""
    path = os.path.join(BASE_DIR, "lidar_mid360.py")
    if not os.path.exists(path):
        return None
    import importlib.util

    spec = importlib.util.spec_from_file_location("lidar_mid360", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def start_lidar():
    if not LIDAR_ENABLE:
        with lock:
            state["lidar"].update({"note": "配置里已关闭雷达", "error": ""})
        log("雷达：配置里已关闭")
        return False
    if LIDAR["worker"] is not None:
        return True

    mod = _load_lidar_worker()
    if mod is None:
        with lock:
            state["lidar"].update({"note": "", "error": "缺少 lidar_mid360.py"})
        log("雷达：缺少 lidar_mid360.py")
        return False

    # 点云接收绑定本机在 G1 网段的地址（有线/Wi-Fi 自动发现，G1_NET_IFACE 可覆盖）
    _net = resolve_g1_net()
    host = (_net.get("addr") if _net.get("ok") else "") or IFACE_ADDR or local_ip_for() or "0.0.0.0"
    worker = mod.LidarWorker(LIDAR_IP, host)

    def _run():
        ok = False
        for attempt in range(3):
            try:
                ok = worker.startup()
            except Exception as e:  # noqa: BLE001
                LIDAR["last_error"] = f"{type(e).__name__}: {e}"
                log(f"雷达启动异常（第 {attempt + 1} 次）：{LIDAR['last_error']}")
                ok = False
            if ok:
                break
            time.sleep(2.0)
            worker._stop.clear() if hasattr(worker, "_stop") else None
        with lock:
            snap = worker.snapshot()
            state["lidar"].update({
                "online": bool(snap.get("online")),
                "state": snap,
                "error": snap.get("error") or LIDAR["last_error"],
                "note": snap.get("note") or ("已接入" if ok else "未接入"),
            })
        log(f"雷达：{'已接入 ' + LIDAR_IP if ok else '未接入 ' + LIDAR_IP}")

    LIDAR["worker"] = worker
    LIDAR["thread"] = threading.Thread(target=_run, name="lidar-boot", daemon=True)
    LIDAR["thread"].start()
    return True


def refresh_lidar():
    """把 worker 的最新快照同步进 state（1Hz，由 rates 线程调用）。"""
    w = LIDAR["worker"]
    if w is None:
        return
    snap = w.snapshot()
    with lock:
        state["lidar"].update({
            "online": bool(snap.get("online")),
            "state": snap,
            "error": snap.get("error") or "",
            "note": snap.get("note") or "",
        })


def save_wav(pcm):
    try:
        os.makedirs(DATA_DIR, exist_ok=True)
        tmp = WAV_PATH + ".tmp"
        with wave.open(tmp, "wb") as w:
            w.setnchannels(CHANNELS)
            w.setsampwidth(SAMPLE_WIDTH)
            w.setframerate(SAMPLE_RATE)
            w.writeframes(pcm)
        os.replace(tmp, WAV_PATH)
        log(f"录音已保存：{WAV_PATH}（{len(pcm) / 32000:.1f}s）")
    except Exception as e:
        log(f"保存 wav 失败：{e}")


mic = MicWorker()


# ------------------------------------------------------------ HTTP 层 ----
def snapshot():
    now = time.time()
    with lock:
        ls = dict(state["lowstate"])
        m = state["mic"]
        v = state["video"]
        audio = list(state["audio_msgs"])
        snap = {
            "ok": True,
            "ts": now,
            "started_at": state["started_at"],
            "dds": {
                "ready": state["dds_ready"],
                "error": state["dds_error"],
                "iface": state["iface"],
                "addr": _DDS_INFO.get("addr", ""),
                "name": _DDS_INFO.get("name", ""),
                "kind": _DDS_INFO.get("kind", ""),
                "link": _DDS_INFO.get("link", ""),
                "source": _DDS_INFO.get("source", ""),
                "mode": _DDS_INFO.get("xml_mode", ""),
                "cfg_path": _DDS_INFO.get("cfg_path", ""),
            },
            "link": {
                "lowstate_hz": ls["hz"],
                "lowstate_age_ms": round((now - ls["last_ts"]) * 1000) if ls["last_ts"] else None,
                "tick": ls["tick"],
                "mode_pr": ls["mode_pr"],
                "mode_machine": ls["mode_machine"],
            },
            "imu": state["imu"],
            "motors": state["motors"],
            "remote_hex": " ".join(f"{b:02x}" for b in state["remote"][:20]),
            "audio": audio[-3:],
            "mic": {
                "active": m["active"],
                "auto": m.get("auto", False),
                "mode": m["mode"],
                "packets": m["packets"],
                "rms": m["rms"],
                "peak": m["peak"],
                "envelope": list(m["envelope"]),
                "recording": m["recording"],
                "record_seconds": m["record_seconds"],
                "segments": len(state["segments"]),
                "age_ms": round((now - m["last_ts"]) * 1000) if m["last_ts"] else None,
                "error": m["error"],
                "asr": {"ready": _asr["ready"], "error": _asr["error"],
                        "model": os.path.basename(VOSK_MODEL)},
            },
            "segments": list(state["segments"])[-20:],
            "video": {
                "source": v["source"],
                "frames": v["frames"],
                "hz": v["hz"],
                "codec": v["codec"],
                "age_ms": round((now - v["last_ts"]) * 1000) if v["last_ts"] else None,
                "has_frame": bool(v["jpeg"]),
                "note": v["note"],
            },
            "sensors": sensor_inventory(now),
            "battery": {
                "soc": state["bms"]["soc"],
                "soh": state["bms"]["soh"],
                "current_a": state["bms"]["current"],
                "voltage_v": state["bms"]["voltage"],
                "cell_min_mv": state["bms"]["cell_min"],
                "cell_max_mv": state["bms"]["cell_max"],
                "temp_max_c": state["bms"]["temp_max"],
                "cycle": state["bms"]["cycle"],
                "age_ms": (round((now - state["bms"]["last_ts"]) * 1000)
                           if state["bms"]["last_ts"] else None),
                "ok": bool(state["bms"]["last_ts"])
                and (now - state["bms"]["last_ts"]) < 3.0,
                "error": state["bms"]["error"],
            },
            "lidar": {
                "enabled": state["lidar"]["enabled"],
                "ip": state["lidar"]["ip"],
                "online": state["lidar"]["online"],
                "error": state["lidar"]["error"],
                "note": state["lidar"]["note"],
                **(state["lidar"].get("state") or {}),
            },
        }
    return snap


def sensor_inventory(now):
    with lock:
        ls = state["lowstate"]
        imu = state["imu"]
        m = state["mic"]
        v = state["video"]
        audio = list(state["audio_msgs"])
        bms = dict(state["bms"])
    items = [
        {
            "name": "本体 IMU",
            "ok": bool(imu) and (now - (ls["last_ts"] or 0)) < 1.0,
            "detail": "四元数 / rpy / 陀螺 / 加速度 / 温度 · 躯干",
        },
        {
            "name": "关节编码器",
            "ok": len(state["motors"]) > 0 and (now - (ls["last_ts"] or 0)) < 1.0,
            "detail": f"{MOTOR_COUNT} 路 q/dq/tau_est/温度",
        },
        {
            "name": "遥控器",
            "ok": any(state["remote"]),
            "detail": "wireless_remote 原始字节",
        },
        {
            "name": "麦克风阵列",
            "ok": m["active"] and (now - (m["last_ts"] or 0)) < 1.5,
            "detail": "4 麦 · 16k 单声道 · UDP 组播",
        },
        {
            "name": "语音服务",
            "ok": bool(audio),
            "detail": "rt/audio_msg（播放状态/识别结果）",
        },
        {
            "name": "头部相机",
            "ok": v["frames"] > 0 and (now - (v["last_ts"] or 0)) < 3.0,
            "detail": "rt/frontvideostream",
        },
        {
            "name": "运动状态",
            "ok": False,
            "detail": "rt/sportmodestate 未发布（当前为 mocap/sim2real 模式）",
        },
        {
            "name": "3D 激光雷达",
            "ok": bool(state["lidar"]["online"]),
            "detail": ("Livox MID-360 · 直连 UDP · "
                       + (f"{state['lidar']['state'].get('points_per_sec', 0):.0f} 点/秒"
                          if state["lidar"]["online"]
                          else (state["lidar"]["note"] or state["lidar"]["error"] or "等待启动"))),
        },
        {
            "name": "电池 BMS",
            "ok": bool(bms["last_ts"]) and (now - bms["last_ts"]) < 3.0,
            "detail": (f"{bms['soc']}% · {bms['current']}A · 最高 {bms['temp_max']}℃"
                       if bms["last_ts"] else "rt/lf/bmsstate 无数据"),
        },
        {
            "name": "灵巧手触觉",
            "ok": False,
            "detail": "rt/dex3/*/state 无数据（未装 Dex3）",
        },
    ]
    return items


class Handler(BaseHTTPRequestHandler):
    server_version = "ShiqianSensorBridge/1.0"

    def log_message(self, fmt, *args):  # 静音，避免刷屏
        return

    def _json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET,POST,OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()

    def do_POST(self):
        path = self.path.split("?")[0]
        if path == "/mic/start":
            auto = True
            if self.headers.get("Content-Length"):
                try:
                    body = json.loads(self.rfile.read(int(self.headers["Content-Length"])) or b"{}")
                    auto = bool(body.get("auto", True))
                except Exception:
                    auto = True
            ok, msg = mic.start(auto=auto)
            return self._json({"ok": ok, "msg": msg, "auto": auto})
        if path == "/mic/stop":
            ok, msg = mic.stop()
            return self._json({"ok": ok, "msg": msg})
        if path == "/segments/clear":
            with lock:
                for s in state["segments"]:
                    try:
                        os.remove(os.path.join(SEG_DIR, s["id"] + ".wav"))
                    except OSError:
                        pass
                state["segments"].clear()
                state["mic"]["segments"] = 0
            return self._json({"ok": True, "msg": "片段已清空"})
        if path == "/tts":
            try:
                n = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(n).decode("utf-8") or "{}") if n else {}
            except Exception:
                return self._json({"ok": False, "msg": "请求体不是合法 JSON"}, 400)
            text = str(body.get("text") or "").strip()
            if not text:
                return self._json({"ok": False, "msg": "内容不能为空"}, 400)
            if len(text) > 200:
                return self._json({"ok": False, "msg": "太长，控制在 200 字内"}, 400)
            try:
                mode = body.get("mode")
                voice = body.get("voice")
                rate = body.get("rate")
                raw_async = body.get("async", True)
                if isinstance(raw_async, str):
                    async_play = raw_async.strip().lower() in ("1", "true", "yes", "on")
                else:
                    async_play = bool(raw_async)
                tts_info = {}
                try:
                    speaker_id = int(body.get("speaker_id") or 0)
                except (TypeError, ValueError):
                    return self._json({"ok": False, "msg": "speaker_id 必须是整数"}, 400)
                code = mic.tts_via_subprocess(
                    text,
                    speaker_id,
                    mode=mode,
                    async_play=async_play,
                    voice=voice,
                    rate=rate,
                    result_info=tts_info,
                )
            except Exception as e:
                return self._json({"ok": False, "msg": f"播报失败：{e}"}, 500)
            if code == 0:
                last = dict(tts_info or mic._tts_last)
                return self._json({
                    "ok": True,
                    "mode": last.get("mode") or mode or TTS_MODE_DEFAULT,
                    "engine": last.get("engine") or "",
                    "voice": last.get("voice") or voice or TTS_VOICE_DEFAULT,
                    "rate": last.get("rate") or rate or TTS_RATE_DEFAULT,
                    "dur": last.get("dur") or 0.0,
                    "async": async_play,
                    "msg": "已交给机器人喇叭播报",
                })
            return self._json({"ok": False, "msg": f"voice 返回错误码 {code}"}, 502)
        if path == "/volume":
            # ★ 音量接口。先读后写，方便"到底调到多少了"可核实。
            try:
                n = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(n).decode("utf-8") or "{}") if n else {}
            except Exception:
                return self._json({"ok": False, "msg": "请求体不是合法 JSON"}, 400)
            try:
                before, cur = mic.get_volume()
            except Exception as e:
                return self._json({"ok": False, "msg": f"读音量失败：{e}"}, 500)
            if before != 0:
                return self._json({"ok": False, "msg": f"voice 读音量返回 {before}"}, 502)
            if "volume" not in body:
                return self._json({"ok": True, "volume": cur, "msg": f"当前音量 {cur}"})
            raw_vol = body.get("volume")
            if isinstance(raw_vol, bool):
                return self._json({"ok": False, "msg": "volume 必须是 0~100 的整数"}, 400)
            if isinstance(raw_vol, float):
                if not raw_vol.is_integer():
                    return self._json({"ok": False, "msg": "volume 必须是 0~100 的整数"}, 400)
                want_vol = int(raw_vol)
            else:
                try:
                    want_vol = int(raw_vol)
                except (TypeError, ValueError):
                    return self._json({"ok": False, "msg": "volume 必须是 0~100 的整数"}, 400)
            if want_vol < 0 or want_vol > 100:
                return self._json({"ok": False, "msg": "volume 超出范围 0~100"}, 400)
            try:
                code = mic.set_volume(want_vol)
            except Exception as e:
                return self._json({"ok": False, "msg": f"设音量失败：{e}"}, 500)
            if code != 0:
                return self._json({"ok": False, "msg": f"voice 设音量返回 {code}"}, 502)
            _, after = mic.get_volume()
            return self._json({"ok": True, "before": cur, "volume": after,
                               "msg": f"音量 {cur} → {after}"})
        if path == "/music/play":
            try:
                n = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(n).decode("utf-8") or "{}") if n else {}
            except Exception:
                return self._json({"ok": False, "msg": "请求体不是合法 JSON"}, 400)
            fname = str(body.get("file") or "").strip()
            if not fname:
                return self._json({"ok": False, "msg": "缺少歌曲文件名"}, 400)
            base = os.path.realpath(MUSIC_DIR)
            raw = fname if os.path.isabs(fname) else os.path.join(base, os.path.basename(fname))
            fpath = os.path.realpath(raw)
            if not (fpath == base or fpath.startswith(base + os.sep)):
                return self._json({"ok": False, "msg": "歌曲不在曲库目录内"}, 400)
            if not fpath.lower().endswith(".wav") or not os.path.isfile(fpath):
                return self._json({"ok": False, "msg": "歌曲文件不存在"}, 404)
            try:
                dur = mic.music_play(fpath)
            except Exception as e:
                return self._json({"ok": False, "msg": f"播放失败：{e}"}, 500)
            stem = os.path.splitext(os.path.basename(fpath))[0]
            return self._json({"ok": True, "file": os.path.basename(fpath), "name": stem,
                               "dur": round(dur, 2), "async": True,
                               "msg": f"已交给机器人喇叭播放（{dur:.1f}s）"})
        if path == "/music/stop":
            if self.headers.get("Content-Length"):
                try:
                    self.rfile.read(int(self.headers["Content-Length"]))
                except Exception:
                    pass
            mic.music_stop()
            return self._json({"ok": True, "msg": "已停止播放"})
        if path == "/airharp/note":
            try:
                n = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(n).decode("utf-8") or "{}") if n else {}
            except Exception:
                return self._json({"ok": False, "msg": "请求体不是合法 JSON"}, 400)
            try:
                info = mic.airharp_note(
                    freq=body.get("freq", 392.0),
                    timbre=body.get("timbre", "guzheng"),
                    dur=body.get("dur", 0.80),
                    gain=body.get("gain", 0.78),
                )
            except Exception as e:
                return self._json({"ok": False, "msg": f"机器人发声失败：{e}"}, 500)
            return self._json({"ok": True, **info})
        if path == "/airharp/stop":
            if self.headers.get("Content-Length"):
                try:
                    self.rfile.read(int(self.headers["Content-Length"]))
                except Exception:
                    pass
            mic.airharp_stop()
            return self._json({"ok": True, "msg": "已停止空气琴发声"})
        if path == "/video/reconnect":
            return self._json({"ok": True, "msg": "重连已触发"})
        return self._json({"ok": False, "msg": "not found"}, 404)

    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/health" or path == "/state":
            now_s = time.time()
            cache = getattr(Handler, "_state_cache", None)
            if cache is None or (now_s - cache[0]) > 0.05:
                raw = json.dumps(snapshot(), ensure_ascii=False).encode("utf-8")
                Handler._state_cache = (now_s, raw)
            else:
                raw = cache[1]
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)
            return
        if path == "/volume":
            try:
                code, v = mic.get_volume()
            except Exception as e:
                return self._json({"ok": False, "msg": f"读音量失败：{e}"}, 500)
            if code != 0:
                return self._json({"ok": False, "msg": f"voice 读音量返回 {code}"}, 502)
            return self._json({"ok": True, "volume": v, "msg": f"当前音量 {v}"})
        if path == "/music/state":
            with lock:
                st = dict(state["music"])
            st["ok"] = True
            return self._json(st)
        if path == "/segments":
            with lock:
                segs = list(state["segments"])
            return self._json({"ok": True, "data": segs})
        if path.startswith("/segments/") and path.endswith(".wav"):
            seg_id = os.path.basename(path[len("/segments/"): -4])
            fpath = os.path.join(SEG_DIR, seg_id + ".wav")
            if not os.path.exists(fpath):
                return self._json({"ok": False, "msg": "片段不存在"}, 404)
            data = open(fpath, "rb").read()
            self.send_response(200)
            self.send_header("Content-Type", "audio/wav")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)
            return
        if path == "/mic.wav":
            if not os.path.exists(WAV_PATH):
                return self._json({"ok": False, "msg": "还没有录音"}, 404)
            data = open(WAV_PATH, "rb").read()
            self.send_response(200)
            self.send_header("Content-Type", "audio/wav")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Content-Disposition", 'attachment; filename="g1_mic.wav"')
            self.end_headers()
            self.wfile.write(data)
            return
        if path == "/video/frame.jpg":
            with lock:
                jpg = state["video"]["jpeg"]
            if not jpg:
                return self._json({"ok": False, "msg": "暂无画面"}, 404)
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(jpg)))
            self.end_headers()
            self.wfile.write(jpg)
            return
        if path == "/video.mjpg":
            return self._mjpeg()
        if path == "/lidar/state":
            w = LIDAR["worker"]
            if w is None:
                return self._json({"ok": False, "msg": "雷达未启动"})
            return self._json({"ok": True, "data": w.snapshot()})
        if path == "/lidar/obstacles":
            w = LIDAR["worker"]
            if w is None:
                return self._json({"ok": False, "msg": "雷达未启动"}, 503)
            now_o = time.time()
            oc = getattr(Handler, "_obs_cache", None)
            if oc is None or (now_o - oc[0]) > 0.10:
                payload = w.obstacles() if hasattr(w, "obstacles") else w.snapshot()
                payload["ok"] = True
                raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
                Handler._obs_cache = (now_o, raw)
            else:
                raw = oc[1]
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)
            return
        if path == "/lidar/cloud":
            qs = self.path.split("?", 1)[1] if "?" in self.path else ""
            max_n, max_r = 20000, 8.0
            for part in qs.split("&"):
                if part.startswith("max="):
                    try:
                        max_n = max(1000, min(80000, int(part[4:])))
                    except ValueError:
                        pass
                elif part.startswith("range="):
                    try:
                        max_r = max(0.5, min(40.0, float(part[6:])))
                    except ValueError:
                        pass
            w = LIDAR["worker"]
            if w is None:
                return self._json({"ok": False, "msg": "雷达未启动"}, 503)
            now_c = time.time()
            cc = getattr(Handler, "_cloud_cache", {})
            key = (max_n, round(max_r, 1))
            hit = cc.get(key)
            if hit is None or (now_c - hit[0]) > 0.12:
                raw = json.dumps(w.cloud_points(max_n=max_n, max_range=max_r), ensure_ascii=False).encode("utf-8")
                cc[key] = (now_c, raw)
                Handler._cloud_cache = cc
            else:
                raw = hit[1]
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)
            return
        if path == "/lidar/cloud.pcd":
            w = LIDAR["worker"]
            if w is None:
                return self._json({"ok": False, "msg": "雷达未启动"}, 503)
            out = os.path.join(DATA_DIR, "lidar_last.pcd")
            ok, msg = w.save_pcd(out)
            if not ok:
                return self._json({"ok": False, "msg": msg}, 404)
            return self._file(out, "application/octet-stream", "lidar_last.pcd")
        return self._json({"ok": False, "msg": "not found"}, 404)

    def _file(self, path, ctype, filename):
        data = open(path, "rb").read()
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
        self.end_headers()
        self.wfile.write(data)

    def _mjpeg(self):
        boundary = "shiqianframe"
        self.send_response(200)
        self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={boundary}")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        last_sent = 0.0
        try:
            while True:
                with lock:
                    jpg = state["video"]["jpeg"]
                    ts = state["video"]["last_ts"]
                if jpg and ts != last_sent:
                    last_sent = ts
                    self.wfile.write(
                        f"--{boundary}\r\nContent-Type: image/jpeg\r\n"
                        f"Content-Length: {len(jpg)}\r\n\r\n".encode()
                    )
                    self.wfile.write(jpg)
                    self.wfile.write(b"\r\n")
                time.sleep(0.08)
        except (BrokenPipeError, ConnectionResetError, OSError):
            return


def main():
    parser = argparse.ArgumentParser(description="G1 传感器桥接")
    parser.add_argument("--port", type=int, default=BRIDGE_PORT)
    parser.add_argument("--host", default=BRIDGE_HOST)
    args = parser.parse_args()

    log(f"启动：http://{args.host}:{args.port}")
    # 识别模型预热：切第一句时才加载会慢 0.3~1s，页面还会误显示"未就绪"
    threading.Thread(target=asr_load, name="asr-preload", daemon=True).start()
    ok, info = init_dds()
    with lock:
        state["dds_ready"] = ok
        state["dds_error"] = "" if ok else str(info)
    if ok:
        log(f"DDS 就绪（{info}）")
        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
            from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_

            ChannelSubscriber("rt/lowstate", LowState_).Init(on_lowstate, 10)
            log("已订阅 rt/lowstate")

            def on_audio(msg):
                text = msg.data
                with lock:
                    state["audio_msgs"].append(text[:200])

            ChannelSubscriber("rt/audio_msg", String_).Init(on_audio, 10)
            log("已订阅 rt/lowstate 与 rt/audio_msg")

            # 电池 BMS：G1 走 rt/lf/bmsstate（unitree_hg::BmsState_）
            try:
                from unitree_sdk2py.idl.unitree_hg.msg.dds_ import BmsState_

                ChannelSubscriber("rt/lf/bmsstate", BmsState_).Init(on_bms, 5)
                log("已订阅 rt/lf/bmsstate（电量 / 电流 / 电芯电压）")
            except Exception as e:  # noqa: BLE001
                log(f"电池订阅失败：{e}")
                with lock:
                    state["bms"]["error"] = f"订阅失败：{e}"
            start_video_dds()
        except Exception as e:
            log(f"订阅失败：{e}")
            with lock:
                state["dds_error"] = f"订阅失败：{e}"
    else:
        log(f"DDS 不可用：{info}")

    if VIDEO_URL:
        start_video_url(VIDEO_URL)

    threading.Thread(target=update_rates, name="rates", daemon=True).start()

    # 雷达独立于 DDS：即使 DDS 起不来，只要网线在也能收点云
    try:
        start_lidar()
    except Exception as e:  # noqa: BLE001
        log(f"雷达启动失败：{type(e).__name__}: {e}")
        with lock:
            state["lidar"].update({"note": "", "error": f"{type(e).__name__}: {e}"})

    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    srv.daemon_threads = True
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        log("收到 Ctrl+C，退出")
    finally:
        try:
            mic.stop()
        except Exception:
            pass


if __name__ == "__main__":
    main()
