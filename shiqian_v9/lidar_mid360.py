# -*- coding: utf-8 -*-
r"""
Livox MID-360 直连模块（不依赖 Livox-SDK2 / ROS）
=================================================

背景：
    G1 新固件默认不启雷达驱动，机载 Jetson 上也没有 livox 进程，
    所以 DDS 上永远看不到 rt/utlidar/cloud。
    但 MID-360 本身是纯 UDP 设备：上电后只发心跳，主机必须先下发
    「点云推送目标 + 工作模式」它才开始推点云。

    本模块用原生 socket 说 Livox 协议（MID-360 协议 v1.4.12），
    把点云变成：近距分扇区距离（给避障/接待用）+ PCD 文件 + 实时点云 JSON。

协议要点：
    控制帧   0xAA 0x00 len[2] seq[4] cmd_id[2] cmd_type sender resv[6] crc16[2] crc32[4] data
    广播发现 192.168.123.120:56000  cmd_id 0x0000
    参数配置 cmd_id 0x0100 (key/value list)
    点云    雷达 56300 -> 主机 56301，36 字节包头，每点 14 字节 (x,y,z int32 mm + 反射率 + tag)
    IMU     雷达 56400 -> 主机 56401

对外（被 sensor_bridge 调用）：
    LidarWorker(ip, host_ip)   后台线程，start()/stop()
    worker.snapshot()          状态快照（连接/点云/扇区距离/帧率）
    worker.cloud_points(max_n) 最近一帧点云（归一化到米，供前端画图）
    worker.save_pcd(path)      存最近缓存为 PCD
环境变量：
    SHIQIAN_LIDAR_IP       雷达地址，默认 192.168.123.120
    SHIQIAN_LIDAR_ENABLE   1/0，默认 1
    SHIQIAN_LIDAR_MAX_PTS  缓存点数上限，默认 60000
"""

import math
import os
import copy
import socket
import struct
import threading
import time
import zlib
from collections import deque

try:
    import numpy as np
except ImportError:  # pragma: no cover
    np = None

# ---------------------------------------------------------------- 常数 ----
LIDAR_IP = os.environ.get("SHIQIAN_LIDAR_IP", "192.168.123.120")
LIDAR_ENABLE = os.environ.get("SHIQIAN_LIDAR_ENABLE", "1") not in ("0", "false", "False")
MAX_CACHE_PTS = int(os.environ.get("SHIQIAN_LIDAR_MAX_PTS", "60000"))

ALGO_VERSION = "v2_fused"
SCHEMA_VERSION = 1
POINT_STRUCT = struct.Struct("<iiiBB")

# v2 融合感知参数（吸收 lidar_studio 盲区感知 + 邻域去噪 + 高度带自适应）
MIN_RANGE_M = float(os.environ.get("SHIQIAN_LIDAR_MIN_RANGE_M", "0.30"))
MAX_RANGE_M = float(os.environ.get("SHIQIAN_LIDAR_MAX_RANGE_M", "6.0"))
MIN_CONFIRM_PTS = int(os.environ.get("SHIQIAN_LIDAR_MIN_CONFIRM_PTS", "3"))
CLUSTER_HALF_M = float(os.environ.get("SHIQIAN_LIDAR_CLUSTER_HALF_M", "0.15"))
MIN_SECTOR_PTS = int(os.environ.get("SHIQIAN_LIDAR_MIN_SECTOR_PTS", "8"))
MIN_COVERAGE = float(os.environ.get("SHIQIAN_LIDAR_MIN_COVERAGE", "0.50"))
DANGER_NEAR_M = float(os.environ.get("SHIQIAN_LIDAR_DANGER_NEAR_M", "0.60"))
DANGER_MID_M = float(os.environ.get("SHIQIAN_LIDAR_DANGER_MID_M", "1.20"))
DANGER_FAR_M = float(os.environ.get("SHIQIAN_LIDAR_DANGER_FAR_M", "2.50"))
FRONT_HALF_WIDTH_M = float(os.environ.get("SHIQIAN_LIDAR_FRONT_HALF_WIDTH_M", "0.24"))
FRONT_MIN_R_M = float(os.environ.get("SHIQIAN_LIDAR_FRONT_MIN_R_M", "0.28"))
FRONT_MIN_PTS = int(os.environ.get("SHIQIAN_LIDAR_FRONT_MIN_PTS", "5"))
FRONT_MEMORY_SEC = float(os.environ.get("SHIQIAN_LIDAR_FRONT_MEMORY_SEC", "1.5"))
INSTALL_YAW_DEG = float(os.environ.get("SHIQIAN_LIDAR_YAW_DEG", "0.0"))
LIDAR_FRAME_MODE = os.environ.get("SHIQIAN_LIDAR_FRAME", "auto").strip().lower()

DISCOVERY_PORT = 56000
CMD_PORT = 56100
PUSH_PORT = 56201
POINT_PORT = 56301
IMU_PORT = 56401
# 无线链路突发抖动大：点云 UDP 接收缓冲调大（默认 8MB，可用 SHIQIAN_LIDAR_RCVBUF 覆盖）
UDP_RCVBUF_BYTES = max(1024 * 1024, int(os.environ.get("SHIQIAN_LIDAR_RCVBUF", str(8 * 1024 * 1024))))

# key 编号（协议 0x0100 参数配置）
K_PCL_DATA_TYPE = 0x0000
K_STATE_HOST = 0x0005
K_POINTCLOUD_HOST = 0x0006
K_IMU_HOST = 0x0007
K_WORK_TGT_MODE = 0x001A
K_IMU_DATA_EN = 0x001C

# key 编号（0x0101 查询返回）
K_SN = 0x8000
K_PRODUCT_INFO = 0x8001
K_VERSION_APP = 0x8002
K_MAC = 0x8005
K_CUR_WORK_STATE = 0x8006
K_CORE_TEMP = 0x8007

STATE_NAMES = {0x01: "采样中", 0x02: "待机", 0x04: "错误", 0x05: "自检",
               0x06: "电机启动", 0x08: "升级中", 0x09: "就绪"}


# ----------------------------------------------------------------- CRC ----
def crc16_ccitt_false(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def crc32(data):
    return zlib.crc32(data) & 0xFFFFFFFF


# ---------------------------------------------------------------- 帧 ----
def build_cmd(cmd_id, data=b"", seq=1):
    length = 24 + len(data)
    head = struct.pack("<BBHIHBB6s", 0xAA, 0x00, length, seq, cmd_id, 0x00, 0x00, b"\x00" * 6)
    c16 = crc16_ccitt_false(head)
    c32 = crc32(data) if data else 0
    return head + struct.pack("<HI", c16, c32) + data


def parse_cmd(pkt):
    if len(pkt) < 24 or pkt[0] != 0xAA:
        return None
    length, seq, cmd_id, cmd_type, sender = struct.unpack("<HIHBB", pkt[2:12])
    if length > len(pkt):
        length = len(pkt)
    return {"length": length, "seq": seq, "cmd_id": cmd_id,
            "cmd_type": cmd_type, "sender": sender, "data": pkt[24:length]}


def kv(key, value):
    return struct.pack("<HH", key, len(value)) + value


def ip_port_cfg(ip, port):
    return socket.inet_aton(ip) + struct.pack("<HH", port, 0)


# ------------------------------------------------------------- 扇区统计 ----
SECTORS = 12           # 12 个 30° 扇区，覆盖整圈（0 = 正前 +x，逆时针递增）
SECTOR_ANGLE = 360.0 / SECTORS


def _sector_of(angle_deg):
    idx = int((angle_deg % 360.0) / SECTOR_ANGLE)
    return min(max(idx, 0), SECTORS - 1)


def _select_confirmed_idx_np(pts_s, r_s, min_confirm_pts, cluster_half_m):
    """在单个扇区内挑选距离最近且通过 0.15m 邻域确认的障碍点索引（相对 pts_s）。"""
    n = len(pts_s)
    if n < min_confirm_pts:
        return None
    order = np.argsort(r_s)
    probe = order[:min(300, n)]
    cand = pts_s[probe]
    for k in range(len(probe)):
        p0 = cand[k]
        near = np.abs(cand - p0).max(axis=1) <= cluster_half_m
        if int(near.sum()) >= min_confirm_pts:
            return int(probe[k])
    return int(order[min_confirm_pts - 1])


def _select_confirmed_idx_py(pts_s, r_s, min_confirm_pts, cluster_half_m):
    n = len(pts_s)
    if n < min_confirm_pts:
        return None
    order = sorted(range(n), key=lambda i: r_s[i])
    probe = order[:min(300, n)]
    cand = [pts_s[i] for i in probe]
    for k, p0 in enumerate(cand):
        cnt = 0
        for p1 in cand:
            if (abs(p1[0] - p0[0]) <= cluster_half_m
                    and abs(p1[1] - p0[1]) <= cluster_half_m
                    and abs(p1[2] - p0[2]) <= cluster_half_m):
                cnt += 1
                if cnt >= min_confirm_pts:
                    return probe[k]
    return order[min_confirm_pts - 1]


def evaluate_obstacles(
    pts,
    ts=None,
    sectors=SECTORS,
    min_range=MIN_RANGE_M,
    max_range=MAX_RANGE_M,
    min_confirm_pts=MIN_CONFIRM_PTS,
    cluster_half_m=CLUSTER_HALF_M,
    min_sector_pts=MIN_SECTOR_PTS,
    min_coverage=MIN_COVERAGE,
    danger_near=DANGER_NEAR_M,
    danger_mid=DANGER_MID_M,
    danger_far=DANGER_FAR_M,
    front_half_width=FRONT_HALF_WIDTH_M,
    front_min_r=FRONT_MIN_R_M,
    front_min_pts=FRONT_MIN_PTS,
    install_yaw_deg=INSTALL_YAW_DEG,
    frame_mode=LIDAR_FRAME_MODE,
):
    """纯函数：把一帧点云评估为 schema=1 盲区感知 + 邻域去噪避障快照。"""
    ts = float(ts if ts is not None else time.time())
    fm = str(frame_mode or "auto").strip().lower()
    if fm not in ("auto", "radar", "base"):
        fm = "auto"
    sector_angle = 360.0 / float(sectors)
    out = {
        "schema": SCHEMA_VERSION,
        "algo_version": ALGO_VERSION,
        "ts": round(ts, 3),
        "frame_age_ms": None,
        "sectors": [None] * sectors,
        "sector_points": [0] * sectors,
        "blind_sectors": list(range(sectors)),
        "coverage": 0.0,
        "front_blind": True,
        "nearest": None,
        "nearest_angle_deg": None,
        "danger_level": "unknown",
        "danger_sector": None,
        "front_live_m": None,
        "front_memory_m": None,
        "front_corridor_m": None,
        "points_used": 0,
        "z_band": None,
        "params": {
            "sectors": int(sectors),
            "min_range": float(min_range),
            "max_range": float(max_range),
            "min_confirm_pts": int(min_confirm_pts),
            "cluster_half_m": float(cluster_half_m),
            "min_sector_pts": int(min_sector_pts),
            "min_coverage": float(min_coverage),
            "install_yaw_deg": float(install_yaw_deg),
            "frame_mode": fm,
            "front_half_width": float(front_half_width),
            "front_min_pts": int(front_min_pts),
            "thresholds": {
                "near": float(danger_near),
                "mid": float(danger_mid),
                "far": float(danger_far),
            },
        },
    }
    if pts is None or len(pts) == 0:
        return out

    yaw_rad = math.radians(float(install_yaw_deg or 0.0))
    use_rot = abs(yaw_rad) > 1e-6

    sector_dists = [None] * sectors
    sector_counts = [0] * sectors
    best_r = None
    best_ang = None
    best_sec = None
    front_live_m = None

    if np is not None:
        arr = None
        try:
            cand = np.asarray(pts, dtype=np.float32)
            if cand.ndim == 2 and cand.shape[1] >= 3:
                arr = cand[:, :3]
        except (TypeError, ValueError):
            arr = None
        if arr is None:
            valid = []
            for p in pts:
                try:
                    if len(p) >= 3:
                        valid.append((float(p[0]), float(p[1]), float(p[2])))
                except (TypeError, ValueError):
                    continue
            if not valid:
                return out
            arr = np.asarray(valid, dtype=np.float32)
        if len(arr) == 0:
            return out
        xyz = arr
        if use_rot:
            c, s = math.cos(-yaw_rad), math.sin(-yaw_rad)
            rot = np.empty_like(xyz)
            rot[:, 0] = xyz[:, 0] * c - xyz[:, 1] * s
            rot[:, 1] = xyz[:, 0] * s + xyz[:, 1] * c
            rot[:, 2] = xyz[:, 2]
            xyz = rot

        z_all = xyz[:, 2]
        if fm == "radar":
            z_lo, z_hi = -0.65, 0.75
        elif fm == "base":
            z_lo, z_hi = 0.12, 1.45
        else:
            # 用下尾 10 分位替代中位数，避免天花板/墙体点占多数时误切基座带导致低矮障碍漏检
            z_p10 = float(np.percentile(z_all, 10))
            z_lo, z_hi = (-0.65, 0.75) if z_p10 < -0.25 else (0.12, 1.45)
        out["z_band"] = [z_lo, z_hi]

        z_mask = (z_all >= z_lo) & (z_all <= z_hi)
        hz = xyz[z_mask]
        out["points_used"] = int(len(hz))
        if len(hz) > 0:
            r_h = np.hypot(hz[:, 0], hz[:, 1])
            # 前方走廊测距（与旧版净宽 ±0.24m、第 5 近点去噪一致，基于去地面/天花板后的点）
            fm = (
                (hz[:, 0] > front_half_width)
                & (np.abs(hz[:, 1]) <= front_half_width)
                & (r_h >= front_min_r)
                & (r_h <= max_range)
            )
            fxs = hz[fm, 0]
            if len(fxs) >= front_min_pts:
                fxs_sorted = np.sort(fxs)
                front_live_m = round(float(fxs_sorted[front_min_pts - 1]), 3)

            # 扇区避障过滤：剔除自身近距反射与超距点
            km = (r_h >= min_range) & (r_h <= max_range)
            fpts = hz[km]
            fr = r_h[km]
            if len(fpts) > 0:
                ang = np.degrees(np.arctan2(fpts[:, 1], fpts[:, 0]))
                idx = np.floor((ang % 360.0) / sector_angle).astype(np.int32)
                idx = np.clip(idx, 0, sectors - 1)
                for si in range(sectors):
                    sm = idx == si
                    cnt = int(sm.sum())
                    sector_counts[si] = cnt
                    if cnt >= min_confirm_pts:
                        sp = fpts[sm]
                        sr = fr[sm]
                        sa = ang[sm]
                        pick = _select_confirmed_idx_np(sp, sr, min_confirm_pts, cluster_half_m)
                        if pick is not None:
                            dv = float(sr[pick])
                            sector_dists[si] = round(dv, 3)
                            if best_r is None or dv < best_r:
                                best_r = dv
                                best_ang = float(sa[pick])
                                best_sec = si
    else:
        c, s = math.cos(-yaw_rad), math.sin(-yaw_rad)
        rot_pts = []
        for p in pts:
            try:
                if len(p) < 3:
                    continue
                x, y, z = float(p[0]), float(p[1]), float(p[2])
            except (TypeError, ValueError):
                continue
            if use_rot:
                x, y = x * c - y * s, x * s + y * c
            rot_pts.append((x, y, z))
        if not rot_pts:
            return out
        if fm == "radar":
            z_lo, z_hi = -0.65, 0.75
        elif fm == "base":
            z_lo, z_hi = 0.12, 1.45
        else:
            zs_sorted = sorted(p[2] for p in rot_pts)
            pos_f = 0.10 * (len(zs_sorted) - 1)
            lo_i = int(math.floor(pos_f))
            hi_i = min(lo_i + 1, len(zs_sorted) - 1)
            frac = pos_f - lo_i
            z_p10 = zs_sorted[lo_i] * (1.0 - frac) + zs_sorted[hi_i] * frac
            z_lo, z_hi = (-0.65, 0.75) if z_p10 < -0.25 else (0.12, 1.45)
        out["z_band"] = [z_lo, z_hi]

        hz = [p for p in rot_pts if z_lo <= p[2] <= z_hi]
        out["points_used"] = len(hz)
        fxs = []
        sec_pts = [[] for _ in range(sectors)]
        sec_rs = [[] for _ in range(sectors)]
        sec_angs = [[] for _ in range(sectors)]
        for p in hz:
            x, y, z = p
            r = math.hypot(x, y)
            if x > front_half_width and abs(y) <= front_half_width and front_min_r <= r <= max_range:
                fxs.append(x)
            if min_range <= r <= max_range:
                a = math.degrees(math.atan2(y, x))
                si = min(max(int((a % 360.0) / sector_angle), 0), sectors - 1)
                sec_pts[si].append(p)
                sec_rs[si].append(r)
                sec_angs[si].append(a)
        if len(fxs) >= front_min_pts:
            fxs.sort()
            front_live_m = round(fxs[front_min_pts - 1], 3)
        for si in range(sectors):
            cnt = len(sec_pts[si])
            sector_counts[si] = cnt
            if cnt >= min_confirm_pts:
                pick = _select_confirmed_idx_py(sec_pts[si], sec_rs[si], min_confirm_pts, cluster_half_m)
                if pick is not None:
                    dv = sec_rs[si][pick]
                    sector_dists[si] = round(dv, 3)
                    if best_r is None or dv < best_r:
                        best_r = dv
                        best_ang = sec_angs[si][pick]
                        best_sec = si

    blind = [i for i in range(sectors) if sector_counts[i] < min_sector_pts]
    coverage = round(1.0 - len(blind) / float(sectors), 3)
    front_blind = (0 in blind) and ((sectors - 1) in blind)

    out["sectors"] = sector_dists
    out["sector_points"] = sector_counts
    out["blind_sectors"] = blind
    out["coverage"] = coverage
    out["front_blind"] = front_blind
    out["front_live_m"] = front_live_m
    out["front_corridor_m"] = front_live_m

    if best_r is None:
        out["danger_level"] = "clear" if coverage >= min_coverage else "unknown"
        return out

    out["nearest"] = round(best_r, 3)
    out["nearest_angle_deg"] = round(best_ang, 1)
    out["danger_sector"] = int(best_sec)
    if best_r <= danger_near:
        out["danger_level"] = "near"
    elif best_r <= danger_mid:
        out["danger_level"] = "mid"
    elif best_r <= danger_far:
        out["danger_level"] = "far"
    else:
        out["danger_level"] = "clear" if coverage >= min_coverage else "unknown"
    return out


class LidarWorker:
    """后台线程：配置雷达 -> 收点云 -> 分扇区统计。"""

    def __init__(self, ip=LIDAR_IP, host_ip="192.168.123.222", enable=LIDAR_ENABLE):
        self.ip = ip
        self.host_ip = host_ip
        self.enable = enable
        self._stop = threading.Event()
        self._thread = None
        self._lock = threading.RLock()
        self._seq = 0

        self.st = {
            "enabled": enable,
            "ip": ip,
            "online": False,
            "discovered": False,
            "sn": "",
            "model": "",
            "firmware": "",
            "work_state": None,
            "work_state_name": "",
            "core_temp_c": None,
            "mac": "",
            "packets": 0,
            "frames": 0,
            "points": 0,
            "points_per_sec": 0.0,
            "packets_per_sec": 0.0,
            "frames_per_sec": 0.0,
            "max_gap_ms": 0.0,
            "pkt_gaps_200ms": 0,
            "rcvbuf_bytes": 0,
            "last_ts": 0.0,
            "config_ok": False,
            "error": "",
            "note": "",
        }
        self._cloud = []          # 最近一帧（去零后）(x,y,z,refl) 单位 m
        self._cloud_ts = 0.0
        self._sectors = [None] * SECTORS
        self._obstacles = evaluate_obstacles(None, ts=0.0)
        self._front_mem_m = None
        self._front_mem_ts = 0.0
        self._recent = deque(maxlen=240)   # (ts, packets, points)

    # ---------------------------------------------------------- 基础 ----
    def _next_seq(self):
        self._seq = (self._seq + 1) & 0xFFFFFFFF
        return self._seq

    def _sock(self, bind_port=0, timeout=1.5):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if bind_port == POINT_PORT:
            # 点云 56301 独占绑定：不与 lidar_studio(8770) 等进程抢包；
            # 同时把接收缓冲调大，吸收 Wi-Fi 突发抖动造成的丢包。
            try:
                s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, UDP_RCVBUF_BYTES)
            except OSError:
                pass
        else:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind((self.host_ip, bind_port))
        except OSError as e:
            if bind_port == POINT_PORT:
                s.close()
                raise OSError(
                    f"UDP {POINT_PORT} 绑定失败（可能被 lidar_studio(8770) 或其他进程占用）：{e}"
                ) from e
            s.bind(("0.0.0.0", bind_port))
        s.settimeout(timeout)
        return s

    def _request(self, cmd_id, data, port, timeout=1.5):
        s = self._sock()
        try:
            s.sendto(build_cmd(cmd_id, data, self._next_seq()), (self.ip, port))
            t_end = time.time() + timeout
            while time.time() < t_end:
                try:
                    pkt, _ = s.recvfrom(4096)
                except socket.timeout:
                    break
                f = parse_cmd(pkt)
                if f and f["cmd_id"] == cmd_id and f["cmd_type"] == 0x01:
                    return f
            return None
        finally:
            s.close()

    # ---------------------------------------------------------- 发现 ----
    def discover(self, timeout=2.0):
        s = self._sock()
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        try:
            s.sendto(build_cmd(0x0000, b"", self._next_seq()), (self.ip, DISCOVERY_PORT))
            t_end = time.time() + timeout
            while time.time() < t_end:
                try:
                    pkt, _ = s.recvfrom(2048)
                except socket.timeout:
                    break
                f = parse_cmd(pkt)
                if f and f["cmd_id"] == 0x0000:
                    d = f["data"]
                    if len(d) >= 24:
                        self.st["sn"] = d[2:18].split(b"\x00")[0].decode("ascii", "replace")
                        self.st["discovered"] = True
                        return True
            return False
        finally:
            s.close()

    # ---------------------------------------------------------- 查询 ----
    def query_status(self):
        keys = [K_SN, K_PRODUCT_INFO, K_VERSION_APP, K_MAC, K_CUR_WORK_STATE, K_CORE_TEMP]
        data = struct.pack("<HH", len(keys), 0) + b"".join(struct.pack("<H", k) for k in keys)
        f = self._request(0x0101, data, CMD_PORT)
        if not f:
            return False
        d = f["data"]
        if not d or d[0] != 0:
            return False
        n = struct.unpack("<H", d[1:3])[0]
        off, got = 3, {}
        for _ in range(n):
            if off + 4 > len(d):
                break
            k, ln = struct.unpack("<HH", d[off:off + 4])
            got[k] = d[off + 4:off + 4 + ln]
            off += 4 + ln
        with self._lock:
            if K_SN in got:
                self.st["sn"] = got[K_SN].split(b"\x00")[0].decode("ascii", "replace")
            if K_PRODUCT_INFO in got:
                self.st["model"] = got[K_PRODUCT_INFO].split(b"\x00")[0].decode("ascii", "replace")
            if K_VERSION_APP in got and len(got[K_VERSION_APP]) >= 4:
                v = got[K_VERSION_APP]
                self.st["firmware"] = ".".join(str(x) for x in v[:3])
            if K_MAC in got and len(got[K_MAC]) >= 6:
                self.st["mac"] = ":".join(f"{b:02x}" for b in got[K_MAC][:6])
            if K_CUR_WORK_STATE in got:
                ws = got[K_CUR_WORK_STATE][0]
                self.st["work_state"] = ws
                self.st["work_state_name"] = STATE_NAMES.get(ws, f"0x{ws:02x}")
            if K_CORE_TEMP in got and len(got[K_CORE_TEMP]) >= 4:
                self.st["core_temp_c"] = struct.unpack("<i", got[K_CORE_TEMP][:4])[0] / 100.0
        return True

    # ---------------------------------------------------------- 配置 ----
    def configure(self):
        payload = [
            kv(K_STATE_HOST, ip_port_cfg(self.host_ip, PUSH_PORT)),
            kv(K_POINTCLOUD_HOST, ip_port_cfg(self.host_ip, POINT_PORT)),
            kv(K_IMU_HOST, ip_port_cfg(self.host_ip, IMU_PORT)),
            kv(K_PCL_DATA_TYPE, b"\x01"),
            kv(K_IMU_DATA_EN, b"\x01"),
        ]
        data = struct.pack("<HH", len(payload), 0) + b"".join(payload)
        f = self._request(0x0100, data, CMD_PORT, timeout=2.0)
        # MID-360 有时不回这条 ACK（端口刚切换），下一条命令能回就说明已经生效
        ok = bool(f and f["data"] and f["data"][0] == 0)
        return ok

    def set_work_mode(self, mode=0x01):
        payload = [kv(K_WORK_TGT_MODE, bytes([mode]))]
        data = struct.pack("<HH", len(payload), 0) + b"".join(payload)
        f = self._request(0x0100, data, CMD_PORT, timeout=2.0)
        return bool(f and f["data"] and f["data"][0] == 0)

    # ------------------------------------------------------ 点云接收 ----
    def _receive_loop(self):
        try:
            s = self._sock(POINT_PORT, timeout=1.0)
        except OSError as e:
            with self._lock:
                self.st["error"] = str(e)
                self.st["online"] = False
            return
        try:
            rcvbuf = s.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF)
        except OSError:
            rcvbuf = 0
        with self._lock:
            self.st["rcvbuf_bytes"] = int(rcvbuf)
        frame_buf = []
        frame_ts = time.time()
        pkt_win = 0
        pts_win = 0
        win_ts = time.time()
        last_pkt_ts = 0.0
        gap_max_ms = 0.0
        gap_big = 0
        frames_win = 0
        # MID-360 非重复扫描模式下 frame_cnt 无效（协议原文），
        # 所以按时间切帧：每 FRAME_SEC 把缓冲出一次，给扇区统计和前端。
        FRAME_SEC = 0.12

        err_count = 0
        while not self._stop.is_set():
            try:
                pkt, _ = s.recvfrom(65535)
            except socket.timeout:
                with self._lock:
                    self.st["online"] = (time.time() - self.st["last_ts"]) < 3.0
                continue
            except OSError as e:
                # Windows 下 UDP 可能因对端暂不可达抛 WSAECONNRESET 等瞬时错误，
                # 不能直接退出接收线程；连续失败时重建套接字继续收包。
                err_count += 1
                with self._lock:
                    self.st["error"] = f"UDP 接收异常: {e}"
                if err_count >= 10:
                    try:
                        s.close()
                    except OSError:
                        pass
                    try:
                        s = self._sock(POINT_PORT, timeout=1.0)
                    except OSError as ee:
                        with self._lock:
                            self.st["error"] = str(ee)
                        time.sleep(0.5)
                        continue
                    err_count = 0
                else:
                    time.sleep(0.05)
                continue
            err_count = 0
            if self.st.get("error", "").startswith("UDP 接收异常"):
                with self._lock:
                    self.st["error"] = ""

            if len(pkt) < 36:
                continue
            try:
                dot_num = struct.unpack("<H", pkt[5:7])[0]
                data_type = pkt[10]
            except struct.error:
                continue
            if data_type != 1:
                continue

            now = time.time()
            if last_pkt_ts > 0:
                gap_ms = (now - last_pkt_ts) * 1000.0
                if gap_ms > gap_max_ms:
                    gap_max_ms = gap_ms
                if gap_ms > 200.0:
                    gap_big += 1
            last_pkt_ts = now
            pts = []
            limit = min(dot_num, (len(pkt) - 36) // 14)
            unpack_pt = POINT_STRUCT.unpack_from
            for i in range(limit):
                x, y, z, refl, _tag = unpack_pt(pkt, 36 + i * 14)
                if x == 0 and y == 0 and z == 0:
                    continue
                pts.append((x / 1000.0, y / 1000.0, z / 1000.0, refl))
            frame_buf.extend(pts)
            if len(frame_buf) > MAX_CACHE_PTS:
                frame_buf = frame_buf[-MAX_CACHE_PTS:]

            if now - frame_ts >= FRAME_SEC and frame_buf:
                self._publish_frame(frame_buf)
                frame_buf = []
                frame_ts = now

            pkt_win += 1
            pts_win += len(pts)
            with self._lock:
                self.st["packets"] += 1
                self.st["points"] += len(pts)
                self.st["last_ts"] = now
                self.st["online"] = True

            if now - win_ts >= 1.0:
                dt_win = max(1e-3, now - win_ts)
                with self._lock:
                    self.st["packets_per_sec"] = pkt_win / dt_win
                    self.st["points_per_sec"] = pts_win / dt_win
                    self.st["frames_per_sec"] = round(
                        (self.st["frames"] - frames_win) / dt_win, 2)
                    self.st["max_gap_ms"] = round(gap_max_ms, 1)
                    self.st["pkt_gaps_200ms"] = int(gap_big)
                    frames_win = self.st["frames"]
                pkt_win = pts_win = 0
                gap_max_ms = 0.0
                gap_big = 0
                win_ts = now

        if frame_buf:
            self._publish_frame(frame_buf)
        s.close()

    def _publish_frame(self, pts, ts=None):
        """一帧收完：更新缓存 + 算盲区感知避障快照 + 前向短时记忆补偿。"""
        now = float(ts if ts is not None else time.time())
        obs = evaluate_obstacles(pts, ts=now)
        front_live = obs["front_live_m"]
        front_blind = bool(obs["front_blind"])
        with self._lock:
            if front_live is not None:
                self._front_mem_m = front_live
                self._front_mem_ts = now
                front_mem = front_live
            elif front_blind and self._front_mem_m is not None and (now - self._front_mem_ts) <= FRONT_MEMORY_SEC:
                front_mem = self._front_mem_m
            else:
                self._front_mem_m = None
                self._front_mem_ts = 0.0
                front_mem = None
            obs["front_memory_m"] = front_mem
            obs["front_corridor_m"] = front_live if front_live is not None else front_mem
            self._cloud = pts
            self._cloud_ts = now
            self._sectors = list(obs["sectors"])
            self._obstacles = obs
            self.st["frames"] += 1

    # ---------------------------------------------------------- 对外 ----
    def startup(self):
        """发现 -> 配置推送目标 -> 开始采样 -> 起收包线程。

        MID-360 若停在待机(0x02)，要经过「电机启动(0x06)」才到采样(0x01)，
        这条链路没有 ACK 时也不能当失败，所以这里按超时轮询工作状态。
        """
        with self._lock:
            self.st["error"] = ""
            self.st["note"] = ""
        if not self.enable:
            with self._lock:
                self.st["note"] = "配置里已关闭雷达"
            return False
        if not self.discover():
            with self._lock:
                self.st["error"] = "广播发现失败（雷达未上电 / IP 不符 / 防火墙）"
                self.st["online"] = False
            return False

        self.query_status()
        cfg_ok = False
        for _ in range(3):
            if self.configure():
                cfg_ok = True
                break
            time.sleep(0.4)

        # 先把收包线程拉起来：雷达一开始推包我们就不会漏
        self._thread = threading.Thread(target=self._receive_loop, name="lidar-rx", daemon=True)
        self._thread.start()

        mode_ok = False
        for _ in range(6):
            if self.set_work_mode(0x01):
                mode_ok = True
                break
            time.sleep(0.5)

        # 给电机一个启动窗口，再确认真的在采样
        time.sleep(1.5)
        self.query_status()
        with self._lock:
            self.st["config_ok"] = bool(cfg_ok)
            st = self.st["work_state"]
            if not mode_ok:
                self.st["note"] = "采样命令未收到 ACK，已按状态自愈"
            if st not in (0x01, 0x06):
                self.st["error"] = f"雷达未进入采样状态（当前 {self.st['work_state_name']}）"
        return mode_ok or self.st["online"]

    def stop(self):
        self._stop.set()
        try:
            self.set_work_mode(0x02)   # 待机，别让雷达一直满功率空转
        except Exception:
            pass

    def obstacles(self):
        """返回 schema=1 盲区感知 + 邻域去噪避障评估（深拷贝隔离嵌套字段 + 新鲜 frame_age_ms）。"""
        with self._lock:
            obs = copy.deepcopy(self._obstacles)
            obs["frame_age_ms"] = round((time.time() - self._cloud_ts) * 1000) if self._cloud_ts else None
        return obs

    def snapshot(self):
        with self._lock:
            st = dict(self.st)
            obs = self._obstacles
            st["algo_version"] = ALGO_VERSION
            st["sectors"] = [round(v, 2) if v is not None else None for v in self._sectors]
            st["sector_points"] = list(obs.get("sector_points") or [0] * SECTORS)
            st["blind_sectors"] = list(obs.get("blind_sectors") or [])
            st["coverage"] = obs.get("coverage", 0.0)
            st["nearest"] = obs.get("nearest")
            st["nearest_angle_deg"] = obs.get("nearest_angle_deg")
            st["danger_level"] = obs.get("danger_level", "unknown")
            st["danger_sector"] = obs.get("danger_sector")
            st["front_corridor_m"] = obs.get("front_corridor_m")
            st["front_blind"] = bool(obs.get("front_blind", True))
            st["cloud_age_ms"] = round((time.time() - self._cloud_ts) * 1000) if self._cloud_ts else None
            st["cloud_points"] = len(self._cloud)
            st["sector_count"] = SECTORS
            st["sector_angle"] = SECTOR_ANGLE
            st["stale"] = not (time.time() - (st["last_ts"] or 0) < 3.0)
        return st

    def cloud_points(self, max_n=20000, max_range=8.0):
        """最近一帧点云（米），按距离抽样到 max_n，供前端 3D 散点。"""
        with self._lock:
            pts = list(self._cloud)
            ts = self._cloud_ts
        if not pts:
            return {"ok": False, "msg": "还没有点云", "points": []}
        lim = max_range * max_range
        keep = [p for p in pts if (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]) <= lim]
        step = max(1, len(keep) // max_n) if max_n and len(keep) > max_n else 1
        out = [[round(p[0], 3), round(p[1], 3), round(p[2], 3), int(p[3])] for p in keep[::step]]
        cloud_age_ms = round((time.time() - ts) * 1000) if ts else None
        return {"ok": True, "ts": ts, "cloud_age_ms": cloud_age_ms, "total": len(pts),
                "returned": len(out), "max_range": max_range, "points": out}

    def save_pcd(self, path):
        with self._lock:
            pts = list(self._cloud)
        if not pts:
            return False, "还没有点云"
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        with open(path, "w", encoding="ascii") as f:
            f.write("VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 1\n"
                    "TYPE F F F U\nCOUNT 1 1 1 1\n"
                    f"WIDTH {len(pts)}\nHEIGHT 1\nPOINTS {len(pts)}\nDATA ascii\n")
            for x, y, z, r in pts:
                f.write(f"{x:.4f} {y:.4f} {z:.4f} {r}\n")
        return True, f"已保存 {len(pts)} 点到 {path}"


if __name__ == "__main__":
    # 单独跑：python lidar_mid360.py [--seconds 5] [--save xx.pcd]
    import argparse

    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", default=LIDAR_IP)
    ap.add_argument("--host", default="")
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--save", default="")
    a = ap.parse_args()

    host = a.host
    if not host:
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.connect((a.ip, 9))
        host = probe.getsockname()[0]
        probe.close()

    w = LidarWorker(a.ip, host)
    print(f"lidar={a.ip} host={host}")
    if not w.startup():
        print("启动失败：", w.snapshot())
        raise SystemExit(1)
    time.sleep(a.seconds)
    snap = w.snapshot()
    print({k: snap[k] for k in ("sn", "model", "firmware", "work_state_name",
                                "core_temp_c", "packets", "frames", "points",
                                "points_per_sec", "sectors")})
    if a.save:
        print(w.save_pcd(a.save))
    w.stop()