# -*- coding: utf-8 -*-
r"""
Livox MID-360 驱动核心
======================

纯 socket 直连 Livox 协议（v1.4.12），不依赖 Livox-SDK2 / ROS / DDS。
已验证：G1 新固件不启雷达驱动，DDS 上没有点云话题，必须走这条路。

协议速查
    控制帧   0xAA 0x00 len[2] seq[4] cmd_id[2] cmd_type sender resv[6] crc16[2] crc32[4] data
    crc16    CRC-16/CCITT-FALSE，覆盖 sof..resv 共 18 字节
    crc32    覆盖 data 段（无 data 时填 0）
    发现     192.168.123.120:56000  cmd_id 0x0000
    配置     cmd_id 0x0100  key/value list
    点云     雷达 56300 -> 主机 56301, 36B 包头 + 每点 14B (x,y,z int32 mm + refl + tag)

坑（踩过）
    1. 非重复扫描模式 frame_cnt 无效 -> 按时间切帧
    2. 0x0100 有时不回 ACK（端口刚切换）-> 轮询 0x8006 状态自愈
    3. 待机(0x02) 到采样(0x01) 要过电机启动(0x06)，需要给启动窗口
"""

import math
import socket
import struct
import threading
import time
import zlib

# ---------------------------------------------------------------- 协议常量 ----
DISCOVERY_PORT = 56000
CMD_PORT = 56100
PUSH_PORT = 56201
POINT_PORT = 56301
IMU_PORT = 56401

K_PCL_DATA_TYPE = 0x0000
K_STATE_HOST = 0x0005
K_POINTCLOUD_HOST = 0x0006
K_IMU_HOST = 0x0007
K_WORK_TGT_MODE = 0x001A
K_IMU_DATA_EN = 0x001C

K_SN = 0x8000
K_PRODUCT_INFO = 0x8001
K_VERSION_APP = 0x8002
K_MAC = 0x8005
K_CUR_WORK_STATE = 0x8006
K_CORE_TEMP = 0x8007

STATE_NAMES = {0x01: "采样中", 0x02: "待机", 0x04: "错误", 0x05: "自检",
               0x06: "电机启动", 0x08: "升级中", 0x09: "就绪"}

POINT_STRUCT = struct.Struct("<iiiBB")   # x,y,z(mm) + reflectivity + tag


# ----------------------------------------------------------------- CRC ----
def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def crc32(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def build_cmd(cmd_id: int, data: bytes = b"", seq: int = 1) -> bytes:
    length = 24 + len(data)
    head = struct.pack("<BBHIHBB6s", 0xAA, 0x00, length, seq, cmd_id, 0x00, 0x00, b"\x00" * 6)
    return head + struct.pack("<HI", crc16_ccitt_false(head),
                              crc32(data) if data else 0) + data


def parse_cmd(pkt: bytes):
    if len(pkt) < 24 or pkt[0] != 0xAA:
        return None
    length, seq, cmd_id, cmd_type, sender = struct.unpack("<HIHBB", pkt[2:12])
    if length > len(pkt):
        length = len(pkt)
    return {"length": length, "seq": seq, "cmd_id": cmd_id,
            "cmd_type": cmd_type, "sender": sender, "data": pkt[24:length]}


def kv(key: int, value: bytes) -> bytes:
    return struct.pack("<HH", key, len(value)) + value


def ip_port_cfg(ip: str, port: int) -> bytes:
    return socket.inet_aton(ip) + struct.pack("<HH", port, 0)


# --------------------------------------------------------------- 驱动本体 ----
class LidarDriver:
    """MID-360 驱动：发现 / 配置 / 收点云 / 扇区统计。

    线程模型（三条，互不阻塞）：
        rx     收 UDP 包，解析点，按时间切帧
        回调   帧完成时交给上层（测绘累积、避障计算）
        mon    1Hz 刷新设备状态（型号/SN/温度/工作态）

    点云坐标系：雷达自身（x 前, y 左, z 上），单位米。
    """

    def __init__(self, ip: str, host_ip: str, frame_sec: float = 0.10):
        self.ip = ip
        self.host_ip = host_ip
        self.frame_sec = frame_sec
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._threads = []
        self._seq = 0
        self._frame_cb = None
        self._raw_cb = None

        self.dev = {
            "online": False, "discovered": False, "sn": "", "model": "",
            "firmware": "", "mac": "", "work_state": None, "work_state_name": "",
            "core_temp_c": None, "config_ok": False, "error": "", "note": "",
        }
        self.metrics = {
            "packets": 0, "frames": 0, "points": 0,
            "pkt_rate": 0.0, "pt_rate": 0.0, "frame_rate": 0.0,
            "last_packet_ts": 0.0, "last_frame_ts": 0,      # 秒级时间戳
            "frame_seq": 0,
        }
        # 最近一帧（不改动，供避障算法用原始毫米值）
        self.last_frame = []        # [(x_mm,y_mm,z_mm,refl,tag), ...]
        self.last_frame_ts = 0.0
        self.uptime_start = time.time()

    # ------------------------------------------------------ 底层收发 ----
    def _next_seq(self) -> int:
        self._seq = (self._seq + 1) & 0xFFFFFFFF
        return self._seq

    def _sock(self, bind_port: int = 0, timeout: float = 1.5):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind((self.host_ip, bind_port))
        except OSError:
            s.bind(("0.0.0.0", bind_port))
        s.settimeout(timeout)
        return s

    def _request(self, cmd_id: int, data: bytes, port: int, timeout: float = 1.5):
        s = self._sock()
        try:
            s.sendto(build_cmd(cmd_id, data, self._next_seq()), (self.ip, port))
            deadline = time.time() + timeout
            while time.time() < deadline:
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
    def discover(self, timeout: float = 2.0) -> bool:
        s = self._sock()
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        try:
            s.sendto(build_cmd(0x0000, b"", self._next_seq()), (self.ip, DISCOVERY_PORT))
            deadline = time.time() + timeout
            while time.time() < deadline:
                try:
                    pkt, _ = s.recvfrom(2048)
                except socket.timeout:
                    break
                f = parse_cmd(pkt)
                if f and f["cmd_id"] == 0x0000 and len(f["data"]) >= 24:
                    d = f["data"]
                    with self._lock:
                        self.dev["sn"] = d[2:18].split(b"\x00")[0].decode("ascii", "replace")
                        self.dev["discovered"] = True
                    return True
            return False
        finally:
            s.close()

    # ---------------------------------------------------------- 查询 ----
    def query_status(self) -> bool:
        keys = [K_SN, K_PRODUCT_INFO, K_VERSION_APP, K_MAC, K_CUR_WORK_STATE, K_CORE_TEMP]
        data = struct.pack("<HH", len(keys), 0) + b"".join(struct.pack("<H", k) for k in keys)
        f = self._request(0x0101, data, CMD_PORT)
        if not f or not f["data"] or f["data"][0] != 0:
            return False
        d = f["data"]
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
                self.dev["sn"] = got[K_SN].split(b"\x00")[0].decode("ascii", "replace")
            if K_PRODUCT_INFO in got:
                self.dev["model"] = got[K_PRODUCT_INFO].split(b"\x00")[0].decode("ascii", "replace")
            if K_VERSION_APP in got and len(got[K_VERSION_APP]) >= 4:
                v = got[K_VERSION_APP]
                self.dev["firmware"] = ".".join(str(x) for x in v[:3])
            if K_MAC in got and len(got[K_MAC]) >= 6:
                self.dev["mac"] = ":".join(f"{b:02x}" for b in got[K_MAC][:6])
            if K_CUR_WORK_STATE in got:
                ws = got[K_CUR_WORK_STATE][0]
                self.dev["work_state"] = ws
                self.dev["work_state_name"] = STATE_NAMES.get(ws, f"0x{ws:02x}")
            if K_CORE_TEMP in got and len(got[K_CORE_TEMP]) >= 4:
                self.dev["core_temp_c"] = struct.unpack("<i", got[K_CORE_TEMP][:4])[0] / 100.0
        return True

    # ---------------------------------------------------------- 配置 ----
    def configure(self) -> bool:
        payload = [
            kv(K_STATE_HOST, ip_port_cfg(self.host_ip, PUSH_PORT)),
            kv(K_POINTCLOUD_HOST, ip_port_cfg(self.host_ip, POINT_PORT)),
            kv(K_IMU_HOST, ip_port_cfg(self.host_ip, IMU_PORT)),
            kv(K_PCL_DATA_TYPE, b"\x01"),
            kv(K_IMU_DATA_EN, b"\x01"),
        ]
        data = struct.pack("<HH", len(payload), 0) + b"".join(payload)
        f = self._request(0x0100, data, CMD_PORT, timeout=2.0)
        return bool(f and f["data"] and f["data"][0] == 0)

    def set_work_mode(self, mode: int = 0x01) -> bool:
        payload = [kv(K_WORK_TGT_MODE, bytes([mode]))]
        data = struct.pack("<HH", len(payload), 0) + b"".join(payload)
        f = self._request(0x0100, data, CMD_PORT, timeout=2.0)
        return bool(f and f["data"] and f["data"][0] == 0)

    # ------------------------------------------------------ 收点云线程 ----
    def on_frame(self, cb):
        """注册帧回调：cb(frame_index, points_mm, ts)，在收包线程里调用。"""
        self._frame_cb = cb

    def on_raw_packet(self, cb):
        self._raw_cb = cb

    def _rx_loop(self):
        s = self._sock(POINT_PORT, timeout=0.5)
        buf = []
        buf_ts = time.time()
        pkt_win = pt_win = frag_win = 0
        win_ts = time.time()
        frame_idx = 0
        # 放大 UDP 接收缓冲至 8MB，吸收无线 5GHz 桥接突发抖动，降低 56301 丢包
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)

        while not self._stop.is_set():
            try:
                pkt, _ = s.recvfrom(65535)
            except socket.timeout:
                with self._lock:
                    self.dev["online"] = (time.time() - self.metrics["last_packet_ts"]) < 3.0
                continue
            except OSError:
                break

            if len(pkt) < 36 or pkt[0] != 0x00:
                continue
            dot_num = struct.unpack("<H", pkt[5:7])[0]
            data_type = pkt[10]
            if data_type != 1:
                continue

            now = time.time()
            # 每点 14 字节；一次 unpack_from 批量解析比逐点快一倍
            pts = []
            base = 36
            limit = min(dot_num, (len(pkt) - 36) // 14)
            for i in range(limit):
                x, y, z, refl, tag = POINT_STRUCT.unpack_from(pkt, base + i * 14)
                if x == 0 and y == 0 and z == 0:
                    continue      # 无效点（无回波），直接丢
                pts.append((x, y, z, refl, tag))
            if pts:
                buf.extend(pts)

            pkt_win += 1
            pt_win += len(pts)
            frag_win += 1

            # 按时间切帧（MID-360 非重复扫描 frame_cnt 不可靠）
            if now - buf_ts >= self.frame_sec and buf:
                frame_idx += 1
                frame = buf
                buf = []
                buf_ts = now
                with self._lock:
                    self.last_frame = frame
                    self.last_frame_ts = now
                    self.metrics["frames"] += 1
                    self.metrics["frame_seq"] = frame_idx
                    self.metrics["last_frame_ts"] = int(now)
                cb = self._frame_cb
                if cb:
                    try:
                        cb(frame_idx, frame, now)
                    except Exception:
                        pass

            with self._lock:
                self.metrics["packets"] += 1
                self.metrics["points"] += len(pts)
                self.metrics["last_packet_ts"] = now
                self.dev["online"] = True

            if now - win_ts >= 1.0:
                dt = now - win_ts
                with self._lock:
                    self.metrics["pkt_rate"] = pkt_win / dt
                    self.metrics["pt_rate"] = pt_win / dt
                pkt_win = pt_win = frag_win = 0
                win_ts = now

        if buf and self._frame_cb:
            try:
                self._frame_cb(frame_idx + 1, buf, time.time())
            except Exception:
                pass
        s.close()

    def _mon_loop(self):
        while not self._stop.is_set():
            try:
                self.query_status()
            except Exception:
                pass
            self._stop.wait(5.0)

    # ------------------------------------------------------------ 生命周期 ----
    def start(self) -> tuple:
        """发现 -> 配置推送目标 -> 起采样 -> 起收包。返回 (ok, message)。"""
        with self._lock:
            self.dev["error"] = ""
            self.dev["note"] = ""
        if not self.discover():
            msg = "广播发现失败（雷达未上电 / IP 不符 / 防火墙拦截 UDP）"
            with self._lock:
                self.dev["error"] = msg
                self.dev["online"] = False
            return False, msg

        self.query_status()

        cfg_ok = False
        for _ in range(3):
            if self.configure():
                cfg_ok = True
                break
            time.sleep(0.4)

        t_rx = threading.Thread(target=self._rx_loop, name="lidar-rx", daemon=True)
        t_rx.start()
        self._threads.append(t_rx)

        mode_ok = False
        for _ in range(6):
            if self.set_work_mode(0x01):
                mode_ok = True
                break
            time.sleep(0.5)

        time.sleep(1.2)          # 电机启动窗口
        self.query_status()

        t_mon = threading.Thread(target=self._mon_loop, name="lidar-mon", daemon=True)
        t_mon.start()
        self._threads.append(t_mon)

        with self._lock:
            self.dev["config_ok"] = cfg_ok
            ws = self.dev["work_state"]
            if not mode_ok:
                self.dev["note"] = "采样命令未收到 ACK，已按状态自愈"
            if ws not in (0x01, 0x06):
                self.dev["error"] = f"未进入采样状态（当前 {self.dev['work_state_name']}）"
        return True, "已接入"

    def stop(self, standby: bool = True):
        self._stop.set()
        for t in self._threads:
            t.join(timeout=2.0)
        self._threads.clear()
        if standby:
            try:
                self.set_work_mode(0x02)     # 待机，别满功率空转
            except Exception:
                pass

    # ------------------------------------------------------------ 状态 ----
    def status(self) -> dict:
        now = time.time()
        with self._lock:
            dev = dict(self.dev)
            m = dict(self.metrics)
            frame_pts = len(self.last_frame)
            age_ms = round((now - self.last_frame_ts) * 1000) if self.last_frame_ts else None
        dev.update({
            "ip": self.ip,
            "host_ip": self.host_ip,
            "point_port": POINT_PORT,
            "frame_sec": self.frame_sec,
            "packets": m["packets"],
            "frames": m["frames"],
            "points": m["points"],
            "pkt_rate": round(m["pkt_rate"], 1),
            "pt_rate": round(m["pt_rate"], 0),
            "frame_seq": m["frame_seq"],
            "frame_points": frame_pts,
            "frame_age_ms": age_ms,
            "stale": bool(age_ms is None or age_ms > 800),
            "uptime_s": round(now - self.uptime_start, 1),
        })
        return dev

    def snapshot_mm(self):
        with self._lock:
            return list(self.last_frame), self.last_frame_ts


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description="MID-360 驱动自测")
    ap.add_argument("--ip", default="192.168.123.120")
    ap.add_argument("--host", default="192.168.123.222")
    ap.add_argument("--seconds", type=float, default=5.0)
    a = ap.parse_args()

    drv = LidarDriver(a.ip, a.host)
    ok, msg = drv.start()
    print("start:", ok, msg)
    time.sleep(a.seconds)
    st = drv.status()
    for k in ("sn", "model", "firmware", "work_state_name", "core_temp_c",
              "pt_rate", "frames", "frame_points", "frame_age_ms"):
        print(f"  {k:<18} {st.get(k)}")
    drv.stop()