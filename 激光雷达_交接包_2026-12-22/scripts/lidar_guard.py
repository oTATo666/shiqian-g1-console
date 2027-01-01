# -*- coding: utf-8 -*-
"""MID360 避障守卫（独立可用模块）。

⚠️ 首要坑（2026-12-10 实战踩到，必读）
------------------------------------
**MID360 的点云只推给一个目标**。时迁主控台的 `sensor_bridge.py` 已经占了
56301 端口，所以本进程再 bind 56301 会**一个包都收不到**。
那时的现象是"前方 99.00 m 一路绿灯"，看起来像雷达坏了，其实雷达好好的 ——
只是数据被 bridge 拿走了。**这就是"完全没有避障"的真因之一。**

所以本模块优先走 bridge 的 HTTP 缓存（不抢端口、不干扰时迁）：
    GET http://127.0.0.1:5011/lidar/cloud  → {"points":[[x,y,z,refl],...]}
    GET http://127.0.0.1:5011/lidar/state  → 12 扇区最近距离
只有 bridge 不可用时，才回落到直连 UDP 56301（会与时迁互斥）。

解析协议（直连时用，严格照实测通过的写法）
--------------------------------------------------
  包头 36 字节：
    pkt[0]     ver
    pkt[1:3]   length   <H
    pkt[5:7]   dot_num  <H     ← 注意是偏移 5
    pkt[9]     frame_cnt
    pkt[10]    data_type（1 = cartesian 32-bit）
  每点 14 字节（不是 13）：
    base = 36 + i*14
    x,y,z = struct.unpack("<iii", pkt[base:base+12])   # mm
    refl  = pkt[base+12]

安全判据
--------
· `front_m`  ：机身前方走廊内（|y| < corridor, x_min < x）最近点
· `points`   ：累计解析点数。**若为 0，绝不能走**
· `healthy()`：点数够 + 数据新鲜，两个条件都满足才算可用

自检方法
--------
`python scripts/lidar_guard.py --selftest`
`python scripts/lidar_guard.py --profile`   ← 量前方障碍形状
"""
import argparse
import collections
import json
import os
import socket
import struct
import threading
import time
import urllib.request

import numpy as np

BRIDGE = "http://127.0.0.1:5011"

LIDAR_IP = "192.168.123.120"
HOST_IP = "192.168.123.222"
CMD_PORT = 56100
DISCOVERY_PORT = 56000
POINT_PORT = 56301
IMU_PORT = 56401
STATE_PORT = 56201


# ------------------------------------------------------------------ CRC
def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def crc32_std(data: bytes) -> int:
    import zlib
    return zlib.crc32(data) & 0xFFFFFFFF


def build_frame(cmd_id: int, cmd_type: int, payload: bytes) -> bytes:
    """组一个 Livox 控制帧。"""
    length = 18 + len(payload)
    head = struct.pack("<BBHIHBB", 0xAA, 0x00, length, 1, cmd_id, cmd_type, 0)
    head += b"\x00" * 6
    body = head + payload
    c16 = crc16_ccitt_false(body)
    frame = body + struct.pack("<H", c16)
    c32 = crc32_std(frame)
    return frame + struct.pack("<I", c32)


def kv(key: int, val: bytes) -> bytes:
    return struct.pack("<H", key) + val


def ip_port_cfg(ip: str, port: int) -> bytes:
    return socket.inet_aton(ip) + struct.pack("<H", port)


def configure(items, timeout=2.0):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("", 0))
    s.settimeout(timeout)
    payload = b"".join(items)
    frame = build_frame(0x0100, 0x00, payload)
    ok = False
    try:
        s.sendto(frame, (LIDAR_IP, CMD_PORT))
        while True:
            resp, _ = s.recvfrom(2048)
            if len(resp) < 18:
                continue
            ret = resp[8]
            if ret == 0:
                ok = True
                break
    except socket.timeout:
        pass
    finally:
        s.close()
    return ok


def push_to_us(host_ip: str = HOST_IP, point_port: int = POINT_PORT):
    """让雷达把点云推给我们，并进入 sampling 模式。"""
    ok1 = configure([
        kv(0x0005, ip_port_cfg(host_ip, STATE_PORT)),
        kv(0x0006, ip_port_cfg(host_ip, point_port)),
        kv(0x0007, ip_port_cfg(host_ip, IMU_PORT)),
        kv(0x001C, b"\x01"),
        kv(0x0000, b"\x01"),
    ])
    ok2 = configure([kv(0x001A, b"\x01")])
    return ok1 and ok2


class LidarGuard:
    """后台线程持续取点云，算前方走廊最近障碍距离。

    两种数据源
    ----------
    1. **bridge（默认，推荐）**：GET /lidar/cloud，不抢 UDP 端口，
       与时迁主控台共存。响应约 300 KB，轮询 0.15 s 完全够用。
    2. **直连 UDP 56301**：仅当 bridge 不可用。**会与时迁互斥**，
       两边同时开必然有一边收不到数据。

    坐标系（2026-12-10 实测校准）
    ---------------------------
    雷达 z 轴朝上，与机身一致：**地面在 z ≈ -0.35 平面**。
    · 「前方」= x 正方向
    · 地面必须排除：z 下限取 -0.10（取 -0.45 会把地面当障碍，误报）
    · **绝不用抬高 x_min 的办法排自身反射** ——
      x_min=0.55 那次直接把 0.31 m 的桌子滤掉了，机器人撞了上去。
      x_min 固定 0.20，自身反射靠"距原点 <0.25 m"剔除。
    """

    def __init__(self, host_ip: str = HOST_IP, port: int = POINT_PORT,
                 corridor: float = 0.42,
                 x_min: float = 0.20, x_max: float = 2.50,
                 z_lo: float = -0.10, z_hi: float = 1.10,
                 use_bridge: bool = True, poll_hz: float = 6.0):
        self.host_ip = host_ip
        self.port = port
        self.corridor = corridor
        self.x_min = x_min
        self.x_max = x_max
        self.z_lo = z_lo
        self.z_hi = z_hi
        self.use_bridge = use_bridge
        self.poll_dt = 1.0 / max(1.0, poll_hz)

        self.front_m = 99.0
        self.wide_m = 99.0
        self.n_front = 0
        self.n_wide = 0
        self.points = 0
        self.packets = 0
        self.ready = False
        self.source = "none"
        self.sectors = []
        self._lock = threading.Lock()
        self._sock = None
        self._stop = False
        self._th = None
        self._last_pkt_t = 0.0
        self._win = collections.deque(maxlen=400)
        self._last_err = ""
        self._min_radius_all = 99.0

    # ---------------- bridge ----------------
    def _bridge_loop(self):
        consec_err = 0
        while not self._stop:
            t0 = time.time()
            try:
                with urllib.request.urlopen(BRIDGE + "/lidar/cloud", timeout=3.0) as r:
                    d = json.loads(r.read())
                pts = d.get("points") or []
                if pts:
                    P = np.asarray(pts, dtype=np.float32)[:, :3]
                    self._ingest(P)
                    consec_err = 0
                else:
                    consec_err += 1
                    self._last_err = "bridge 点云为空"
            except Exception as e:  # noqa: BLE001
                consec_err += 1
                self._last_err = f"bridge 不可用: {type(e).__name__}"
                if consec_err >= 8:
                    print(f"  [lidar] {self._last_err} → 回落到直连 UDP")
                    self._stop = True
                    break
            # 顺便更新扇区
            try:
                with urllib.request.urlopen(BRIDGE + "/lidar/state", timeout=1.5) as r:
                    st = json.loads(r.read())["data"]
                with self._lock:
                    self.sectors = st.get("sectors") or []
            except Exception:  # noqa: BLE001
                pass
            dt = time.time() - t0
            if dt < self.poll_dt:
                time.sleep(self.poll_dt - dt)

    def _ingest(self, P):
        """P: (N,3) float32，单位米，雷达系。"""
        r = np.linalg.norm(P, axis=1)
        keep = r > 0.25                       # 剔自身反射（头/肩/手臂）
        Q = P[keep]
        if len(Q) == 0:
            return
        base = (Q[:, 2] > self.z_lo) & (Q[:, 2] < self.z_hi)
        cor = base & (Q[:, 0] > self.x_min) & (Q[:, 0] < self.x_max) & \
            (np.abs(Q[:, 1]) < self.corridor)
        wid = base & (Q[:, 0] > self.x_min) & (Q[:, 0] < self.x_max) & \
            (np.abs(Q[:, 1]) < 1.20)
        with self._lock:
            now = time.time()
            self._last_pkt_t = now
            self.points += len(P)
            self.packets += 1
            self.n_front = int(cor.sum())
            self.n_wide = int(wid.sum())
            # 全向最小水平半径（转身判停用）
            rk = (r > 0.25) & (P[:, 2] > self.z_lo) & (P[:, 2] < self.z_hi)
            if rk.any():
                self._min_radius_all = float(
                    np.linalg.norm(P[rk][:, :2], axis=1).min())
            if cor.any():
                self._win.append((now, float(Q[cor][:, 0].min())))
            wb = 99.0
            for ts, dv in self._win:
                if now - ts <= 0.6 and dv < wb:
                    wb = dv
            self.front_m = wb
            wf = 99.0
            if wid.any():
                wf = float(Q[wid][:, 0].min())
            self.wide_m = min(wf, wb) if wb < 99 else wf
            self.ready = True

    # ---------------- 直连 UDP（回落） ----------------
    def _udp_loop(self):
        while not self._stop:
            try:
                pkt, _ = self._sock.recvfrom(65535)
            except socket.timeout:
                continue
            except Exception:  # noqa: BLE001
                break
            if len(pkt) < 36:
                continue
            try:
                dot_num = struct.unpack("<H", pkt[5:7])[0]
                if pkt[10] != 1 or dot_num == 0:
                    continue
                if len(pkt) < 36 + dot_num * 14:
                    continue
                buf = np.frombuffer(pkt, dtype=np.uint8, count=dot_num * 14, offset=36)
                buf = buf.reshape(dot_num, 14)
                xyz = buf[:, :12].copy().view(np.int32).reshape(dot_num, 3).astype(np.float32)
                self._ingest(xyz / 1000.0)
            except Exception:  # noqa: BLE001
                continue

    # ---------------- 生命周期 ----------------
    def push(self):
        return push_to_us(self.host_ip, self.port)

    def start(self, push=None) -> bool:
        """启动。默认优先走 bridge（不抢端口，与时迁共存）。"""
        if push is None:
            push = not self.use_bridge

        if self.use_bridge:
            try:
                with urllib.request.urlopen(BRIDGE + "/lidar/state", timeout=2.0) as r:
                    st = json.loads(r.read())["data"]
                if not st.get("online"):
                    print("  [lidar] bridge 说雷达 online=False，仍尝试")
            except Exception:  # noqa: BLE001
                print(f"  [lidar] bridge 不可用 → 改用直连 UDP {self.port}")
                self.use_bridge = False
                push = True

        if self.use_bridge:
            self.source = "bridge"
            self._stop = False
            self._th = threading.Thread(target=self._bridge_loop, daemon=True)
            self._th.start()
            return True

        # 直连
        if push:
            self.push()
        try:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self._sock.bind(("0.0.0.0", self.port))
            self._sock.settimeout(0.3)
        except Exception as e:  # noqa: BLE001
            print(f"  [lidar] bind {self.port} 失败: {e}")
            return False
        self.source = "udp"
        self._stop = False
        self._th = threading.Thread(target=self._udp_loop, daemon=True)
        self._th.start()
        return True

    def front(self) -> float:
        with self._lock:
            return self.front_m

    def front_points(self) -> int:
        with self._lock:
            return self.n_front

    def stale_ms(self) -> float:
        """距上次拿到点云多久（毫秒）。>500 ms 说明数据断了。"""
        with self._lock:
            if self._last_pkt_t <= 0:
                return 99999.0
            return (time.time() - self._last_pkt_t) * 1000.0

    def wide(self) -> float:
        with self._lock:
            return self.wide_m

    def total_points(self) -> int:
        with self._lock:
            return self.points

    def get_sectors(self):
        with self._lock:
            return list(self.sectors)

    def front_profile(self):
        """返回最近一次点云的极简统计：(360° 最小半径, 0±35° 最小距离)。

        转身时不能用 `front()` 判停：原地转不位移，正前方的桌子一直贴着脸，
        会把正常的转身误拦掉。转身应看"**全向最小半径**"——只要机器人外形
        （半径约 0.30 m）没碰到东西就安全。腿摆动会让半径涨到 ~0.45 m，
        所以给 0.42 m 的余量。
        """
        with self._lock:
            return self._min_radius_all, self.front_m

    def min_radius(self) -> float:
        """全向最小水平半径（排除地面与自身）。转身用这个判停。"""
        with self._lock:
            return self._min_radius_all

    def refresh_radius(self, timeout=3.0):
        """主动拉一次点云，重算全向最小半径。返回半径。"""
        try:
            with urllib.request.urlopen(BRIDGE + "/lidar/cloud", timeout=timeout) as r:
                d = json.loads(r.read())
            P = np.asarray(d.get("points") or [], dtype=np.float32)[:, :3]
        except Exception:  # noqa: BLE001
            return self.min_radius()
        if len(P) == 0:
            return self.min_radius()
        rr = np.linalg.norm(P, axis=1)
        keep = (rr > 0.25) & (P[:, 2] > self.z_lo) & (P[:, 2] < self.z_hi)
        if not keep.any():
            return self.min_radius()
        rad = float(np.linalg.norm(P[keep][:, :2], axis=1).min())
        with self._lock:
            self._min_radius_all = rad
        return rad

    def healthy(self, min_pts: int = 3000, max_stale_ms: float = 700.0) -> bool:
        """点数够多 **且** 数据新鲜才算可用。

        只有点数没新鲜度的判据是危险的：卡住的旧数据会让"前方 99 m"一直亮着。
        """
        with self._lock:
            return (self.ready and self.points >= min_pts
                    and self._last_pkt_t > 0
                    and (time.time() - self._last_pkt_t) * 1000.0 < max_stale_ms)

    def stop(self):
        self._stop = True
        try:
            if self._sock:
                self._sock.close()
        except Exception:  # noqa: BLE001
            pass


def dump_distribution(seconds=2.0):
    """打印点云在雷达自身坐标系里的分布，用来校准过滤区。

    注意：MID360 装在头部，其坐标系与机身坐标系不一定同向，
    必须先看清真实分布，不能凭猜设定 x/y/z 阈值。
    """
    print("=" * 72)
    print("MID360 点云分布（用于校准避障过滤区）")
    print("=" * 72)
    push_to_us()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("0.0.0.0", POINT_PORT))
    s.settimeout(0.4)
    chunks = []
    npts = 0
    t0 = time.time()
    while time.time() - t0 < seconds and npts < 900000:
        try:
            pkt, _ = s.recvfrom(65535)
        except socket.timeout:
            continue
        if len(pkt) < 36:
            continue
        dn = struct.unpack("<H", pkt[5:7])[0]
        if pkt[10] != 1 or dn == 0 or len(pkt) < 36 + dn * 14:
            continue
        b = np.frombuffer(pkt, dtype=np.uint8, count=dn * 14, offset=36).reshape(dn, 14)
        xyz = b[:, :12].copy().view(np.int32).reshape(dn, 3).astype(np.float32) / 1000.0
        chunks.append(xyz)
        npts += dn
    s.close()
    if not chunks:
        print("✗ 没收到点云")
        return
    P = np.vstack(chunks)
    print(f"累计 {len(P)} 点 / {seconds:.1f}s")
    print()
    for ax, nm in enumerate("xyz"):
        v = P[:, ax]
        print(f"  {nm}: min {v.min():8.2f}  max {v.max():8.2f}  "
              f"中位 {np.median(v):8.2f}  p5 {np.percentile(v,5):8.2f}  "
              f"p95 {np.percentile(v,95):8.2f}")
    d = np.linalg.norm(P, axis=1)
    print()
    print(f"距离分布：<0.3m {int((d<0.3).sum())}  <0.6m {int((d<0.6).sum())}  "
          f"<1.0m {int((d<1.0).sum())}  <1.5m {int((d<1.5).sum())}")
    print()
    near = P[(d > 0.15) & (d < 1.5)]
    if len(near):
        print("0.15~1.5 m 点云按 y 分带（看左右）:")
        for lo, hi in [(-3, -1), (-1, -0.5), (-0.5, 0.5), (0.5, 1), (1, 3)]:
            m = (near[:, 1] >= lo) & (near[:, 1] < hi)
            print(f"   y[{lo:+.1f},{hi:+.1f}) : {int(m.sum()):>7} 点")
        print()
        print("0.15~1.5 m 点云按 z 分带（看高低）:")
        for lo, hi in [(-2, -0.7), (-0.7, -0.2), (-0.2, 0.3), (0.3, 0.8), (0.8, 2)]:
            m = (near[:, 2] >= lo) & (near[:, 2] < hi)
            print(f"   z[{lo:+.1f},{hi:+.1f}) : {int(m.sum()):>7} 点")
    print("=" * 72)


def profile_front(seconds=2.5):
    """测量前方障碍物的**完整剖面**，用来区分桌子 / 吊架立柱 / 人。

    2026-12-10 教训：我只看「y 散布很窄 + z 中位 0.46」就断定前方 0.41 m 是
    吊架立柱，实际是桌子前沿。窄的是**前沿的一条横棱**，不是柱子。
    判据要看齐四个量：x 深度范围、y 宽度、z 高度范围、点密度。
    """
    print("=" * 78)
    print("前方障碍物剖面（只读，不发任何运动指令）")
    print("=" * 78)
    push_to_us()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("0.0.0.0", POINT_PORT))
    s.settimeout(0.4)
    chunks = []
    t0 = time.time()
    while time.time() - t0 < seconds:
        try:
            pkt, _ = s.recvfrom(65535)
        except socket.timeout:
            continue
        if len(pkt) < 36:
            continue
        dn = struct.unpack("<H", pkt[5:7])[0]
        if pkt[10] != 1 or dn == 0 or len(pkt) < 36 + dn * 14:
            continue
        b = np.frombuffer(pkt, dtype=np.uint8, count=dn * 14, offset=36).reshape(dn, 14)
        chunks.append(b[:, :12].copy().view(np.int32).reshape(dn, 3).astype(np.float32) / 1000.0)
    s.close()
    if not chunks:
        print("✗ 没收到点云 —— 雷达没推流，绝对不能走")
        return None

    P = np.vstack(chunks)
    print(f"窗口 {seconds:.1f}s，共 {len(P)} 点")

    # 只留"障碍物高度"内的点（排除地面）
    m = (P[:, 2] > -0.10) & (P[:, 2] < 1.60)
    Q = P[m]
    print(f"排除地面后 {len(Q)} 点")

    # 前方 |y|<1.2 的所有点，按 x 分带看哪里突然出现东西
    front = Q[(Q[:, 0] > 0.0) & (Q[:, 0] < 3.0) & (np.abs(Q[:, 1]) < 1.2)]
    if len(front) == 0:
        print("✓ 前方 3 m 内没有任何点（空的）")
        return None

    print()
    print("按 x 深度分带（看前方哪里有空隙）:")
    for lo in [0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.5, 2.0, 2.5]:
        hi = lo + 0.2 if lo < 2.0 else 3.0
        mm = (front[:, 0] >= lo) & (front[:, 0] < hi)
        n = int(mm.sum())
        if n == 0:
            print(f"   x[{lo:.1f},{hi:.1f}) : {n:>7}")
            continue
        sel = front[mm]
        print(f"   x[{lo:.1f},{hi:.1f}) : {n:>7} 点   "
              f"y[{sel[:,1].min():+.2f},{sel[:,1].max():+.2f}]  "
              f"z[{sel[:,2].min():+.2f},{sel[:,2].max():+.2f}]")

    # 最近的那批点，当成"障碍物"来看它的形状
    xmin = float(front[:, 0].min())
    near = front[front[:, 0] < xmin + 0.30]
    print()
    print(f"最近障碍：x = {xmin:.2f} m 起，取 {len(near)} 点做形状判定")
    if len(near):
        yw = float(near[:, 1].max() - near[:, 1].min())
        xd = float(near[:, 0].max() - near[:, 0].min())
        zh = float(near[:, 2].max() - near[:, 2].min())
        print(f"   x 深度 {xd:.2f} m    y 宽度 {yw:.2f} m    z 高度 {zh:.2f} m")
        print(f"   y 中位 {np.median(near[:,1]):+.2f}   z 中位 {np.median(near[:,2]):+.2f}")
        print(f"   z 范围 [{near[:,2].min():+.2f}, {near[:,2].max():+.2f}]")
        print()
        if yw > 0.70 and zh > 0.25:
            print("   → 判读：**宽且高，像桌子/台面/柜子**")
        elif yw < 0.35 and zh > 0.90:
            print("   → 判读：**窄而高，像立柱/支架腿/人腿**")
        else:
            print("   → 判读：形状不明确，按障碍物对待")
        print()
        print(f"   ★ 建议最小停止距离：x_min = {max(0.20, round(xmin - 0.30, 2)):.2f} m"
              f"（障碍在 {xmin:.2f} m，留 30 cm 余量）")
    print("=" * 78)
    return xmin


def selftest(seconds=3.0):
    print("=" * 74)
    print("MID360 避障自检")
    print("=" * 74)
    g = LidarGuard()
    print("启动（优先用时迁 bridge，不抢 56301 端口）…")
    if not g.start():
        print("✗ 无法启动")
        return False
    t0 = time.time()
    while time.time() - t0 < seconds:
        time.sleep(0.4)
        print(f"  {time.time()-t0:4.1f}s  源 {g.source:<6} 点 {g.total_points():>8}  "
              f"前方 {g.front():>6.2f} m  走廊点 {g.front_points():>5}  "
              f"新鲜 {g.stale_ms():>6.0f} ms")
    ok = g.healthy()
    print()
    print(f"扇区最近距离（每 30°）: {[round(s,2) for s in g.get_sectors()]}")
    print()
    if ok:
        print(f"✓ 雷达可用：{g.total_points()} 点，前方 {g.front():.2f} m，源={g.source}")
    else:
        print(f"✗ 雷达不可用（点数 {g.total_points()}，新鲜度 {g.stale_ms():.0f} ms）")
        print("  **绝不能用这个状态走路**")
        print("  排查：curl http://127.0.0.1:5011/lidar/state")
    g.stop()
    return ok


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--dump", action="store_true", help="打印点云坐标分布，用于校准过滤区")
    ap.add_argument("--profile", action="store_true",
                    help="测量前方障碍物形状（深度/宽度/高度），区分桌子与立柱")
    ap.add_argument("--seconds", type=float, default=2.0)
    ap.add_argument("--standby", action="store_true", help="雷达回 standby")
    args = ap.parse_args()
    if args.standby:
        configure([kv(0x001A, b"\x02")])
        print("雷达已回 standby")
    elif args.profile:
        profile_front(args.seconds)
    elif args.dump:
        dump_distribution(args.seconds)
    elif args.selftest:
        selftest(args.seconds)
    else:
        print("用法: --selftest / --dump / --standby")