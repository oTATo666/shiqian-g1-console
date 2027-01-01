# -*- coding: utf-8 -*-
"""單一 Mid-360 雷達源統一分發層（解決 56301 埠衝突 + 正前盲區記憶補償）

設計目標
--------
1. 全系統只允許**單一進程**獨佔綁定 Mid-360 UDP `56301`（`SO_EXCLUSIVEADDRUSE`
   防雙開搶包），對內零拷貝分發給：
   - 2D/3D 點雲累積與測繪（複用 `lidar_studio/core/mapping.py`）
   - 12 扇區盲區感知避障（複用 `lidar_studio/core/obstacle.py`，`schema=1`）
   - `nav/gridmap.py` 佔據柵格與 `nav/localizer.py` 掃描配準定位
2. 支援三種運行模式：
   - `direct` : 本進程直連 Mid-360 UDP 56301（自動放大 `SO_RCVBUF` 至 8 MB）
   - `http`   : 消費外部單一雷達源（預設 `http://127.0.0.1:8770` 或降級 `5011`，繞過系統代理）
   - `sim`    : 純電腦仿真注入模式（供 `sim_patrol_test.py` 零硬體閉環測試）
3. 正前方約 90° 物理遮擋空洞補償（見 `lidar_studio/诊断_正前方空洞.md`）：
   - 嚴格保留 `sector_points` / `blind_sectors` / `coverage`（覆蓋率不足禁報 `clear`）
   - 結合世界系 `GridMap` 記憶障礙反投影至機體正前走廊，計算
     `front_eff_m = min(front_live_m, front_memory_m)`，避免「空洞 = 假安全」。
"""
from __future__ import annotations

import json
import math
import os
import socket
import sys
import threading
import time
import urllib.request
from typing import Callable, Optional, Tuple

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LIDAR_STUDIO_DIR = os.path.join(ROOT, "lidar_studio")
if os.path.isdir(LIDAR_STUDIO_DIR) and LIDAR_STUDIO_DIR not in sys.path:
    sys.path.insert(0, LIDAR_STUDIO_DIR)

from core.detector import ObjectDetector               # noqa: E402
from core.driver import POINT_PORT, LidarDriver          # noqa: E402
from core.mapping import OccupancyGrid, PointAccumulator, range_filter, to_numpy  # noqa: E402
from core.obstacle import ObstacleField, PoseSource      # noqa: E402

_NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))

DEFAULT_LIDAR_IP = os.environ.get("G1_LIDAR_IP", "192.168.123.120")
DEFAULT_STUDIO_URL = os.environ.get("G1_LIDAR_STUDIO_URL", "http://127.0.0.1:8770")
DEFAULT_SENSOR_URL = os.environ.get("G1_SENSOR_BASE", "http://127.0.0.1:5011")


def detect_host_ip(prefix: str = "192.168.123.", fallback: str = "192.168.123.222") -> str:
    """自動偵測 192.168.123.* 網段本機 IP（支援有線/Wi-Fi 及 G1_NET_IFACE 覆蓋）。"""
    env_ip = os.environ.get("G1_HOST_IP", "").strip()
    if env_ip:
        return env_ip
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect((DEFAULT_LIDAR_IP, 56000))
        ip = s.getsockname()[0]
        s.close()
        if ip and ip.startswith(prefix):
            return ip
    except Exception:  # noqa: BLE001
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip.startswith(prefix):
                return ip
    except Exception:  # noqa: BLE001
        pass
    return fallback


def is_udp_port_free(port: int = POINT_PORT, host: str = "0.0.0.0") -> bool:
    """用獨佔試綁檢查 UDP 56301 是否真的空閒（Windows 上避開 SO_REUSEADDR 假象）。"""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            s.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        s.bind((host, int(port)))
        return True
    except OSError:
        return False
    finally:
        s.close()


def _http_get_json(url: str, timeout: float = 2.0) -> dict:
    with _NO_PROXY_OPENER.open(url, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


class UnifiedLidarSource:
    """單一雷達資料源：統一管理 Mid-360 點雲、2D/3D 測繪、位姿與盲區補償避障。"""

    def __init__(
        self,
        mode: str = "auto",
        lidar_ip: str = DEFAULT_LIDAR_IP,
        host_ip: Optional[str] = None,
        studio_url: str = DEFAULT_STUDIO_URL,
        sensor_url: str = DEFAULT_SENSOR_URL,
        frame_sec: float = 0.10,
        grid_res: float = 0.05,
        grid_size: float = 24.0,
        install_yaw_deg: float = 0.0,
    ):
        self.requested_mode = str(mode or "auto").lower()
        self.active_mode = "idle"
        self.lidar_ip = lidar_ip
        self.host_ip = host_ip or detect_host_ip()
        self.studio_url = studio_url.rstrip("/")
        self.sensor_url = sensor_url.rstrip("/")
        self.frame_sec = float(frame_sec)

        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._poll_th: Optional[threading.Thread] = None
        self._callbacks = []

        self.drv: Optional[LidarDriver] = None
        self.acc = PointAccumulator(max_points=1_200_000, voxel=0.05)
        self.grid = OccupancyGrid(resolution=grid_res, size_m=grid_size)
        self.pose = PoseSource()
        self.field = ObstacleField(
            sectors=12,
            max_range=6.0,
            heights=(-1.0, 1.5),
            danger_near=0.60,
            danger_mid=1.20,
            danger_far=2.50,
            install_yaw=math.radians(float(install_yaw_deg)),
            min_range=0.35,
        )
        self.detector = ObjectDetector(stop_dist=0.55, caution_dist=1.20, max_r=6.0)

        self._xyz = np.zeros((0, 3), dtype=np.float32)
        self._refl = np.zeros(0, dtype=np.uint8)
        self._frame_ts = 0.0
        self._frame_seq = 0
        self._last_obst: Optional[dict] = None
        self._last_det: dict = self.detector.detect(None)
        self._err = ""

        # 正前方盲區記憶補償狀態
        self.front_memory_m: Optional[float] = None
        self.front_live_m: Optional[float] = None
        self.front_blind: bool = False

    # ---------------- 訂閱 ----------------
    def add_frame_listener(self, cb: Callable[[np.ndarray, np.ndarray, float], None]) -> None:
        with self._lock:
            if cb not in self._callbacks:
                self._callbacks.append(cb)

    def set_pose(self, x: float, y: float, yaw: float, source: str = "localizer") -> None:
        self.pose.set(x, y, yaw, source=source)

    # ---------------- 生命週期 ----------------
    def start(self) -> Tuple[bool, str]:
        """啟動單一雷達源。
        auto 策略：
          1. 若外部 `lidar_studio (8770)` 已在線 → 以 http 模式複用，不搶 56301
          2. 若 UDP 56301 空閒 → direct 獨佔驅動 Mid-360
          3. 若 56301 已被 5011 佔用 → 以 http 模式從 5011 讀取（降級相容）
        """
        self._stop.clear()
        mode = self.requested_mode

        if mode == "sim":
            self.active_mode = "sim"
            return True, "仿真雷達源已就緒（零硬體模式）"

        if mode in ("auto", "http"):
            if self._probe_url(self.studio_url + "/api/v1/health"):
                self.active_mode = "http_studio"
                self._start_http_poller(source="studio")
                return True, f"已接入單一雷達源 LiDAR Studio ({self.studio_url})"
            if mode == "http":
                if self._probe_url(self.sensor_url + "/lidar/state"):
                    self.active_mode = "http_sensor"
                    self._start_http_poller(source="sensor")
                    return True, f"已接入雷達 HTTP 來源 ({self.sensor_url})"
                return False, f"HTTP 雷達源不可用（{self.studio_url} / {self.sensor_url}）"

        if mode in ("auto", "direct"):
            if is_udp_port_free(POINT_PORT, "0.0.0.0"):
                self.drv = LidarDriver(self.lidar_ip, self.host_ip, frame_sec=self.frame_sec)
                self.drv.on_frame(self._on_driver_frame)
                ok, msg = self.drv.start()
                if ok:
                    self.active_mode = "direct"
                    return True, f"已獨佔 56301 直連 MID-360 ({self.lidar_ip} -> {self.host_ip}:{POINT_PORT})"
                self._err = msg
                if mode == "direct":
                    return False, f"MID-360 直連失敗：{msg}"
            elif mode == "direct":
                return False, f"UDP {POINT_PORT} 已被其他進程佔用（請確保單一雷達源）"

        # auto 最後降級：5011 sensor_bridge
        if self._probe_url(self.sensor_url + "/lidar/state"):
            self.active_mode = "http_sensor"
            self._start_http_poller(source="sensor")
            return True, f"56301 已由 5011 持有，已自動複用 ({self.sensor_url})"

        self._err = "未偵測到可用雷達源（56301/8770/5011 皆不可用）"
        return False, self._err

    def stop(self) -> None:
        self._stop.set()
        if self.drv is not None:
            try:
                self.drv.stop()
            except Exception:  # noqa: BLE001
                pass
            self.drv = None
        if self._poll_th is not None and self._poll_th.is_alive():
            self._poll_th.join(timeout=1.5)
        self.active_mode = "idle"

    def _probe_url(self, url: str) -> bool:
        try:
            d = _http_get_json(url, timeout=1.0)
            return bool(d)
        except Exception:  # noqa: BLE001
            return False

    def _start_http_poller(self, source: str) -> None:
        self._poll_th = threading.Thread(
            target=self._http_poll_loop, args=(source,), daemon=True, name="unified-lidar-http"
        )
        self._poll_th.start()

    def _http_poll_loop(self, source: str) -> None:
        while not self._stop.is_set():
            t0 = time.time()
            try:
                if source == "studio":
                    d = _http_get_json(self.studio_url + "/api/v1/cloud?mode=live&max=16000", timeout=1.5)
                    pts = d.get("points") or []
                else:
                    d = _http_get_json(self.sensor_url + "/lidar/cloud", timeout=1.5)
                    pts = d.get("points") or []
                if pts:
                    arr = np.asarray(pts, dtype=np.float32)
                    xyz = arr[:, :3]
                    refl = arr[:, 3].astype(np.uint8) if arr.shape[1] >= 4 else np.zeros(len(xyz), dtype=np.uint8)
                    self.inject_frame(xyz, refl, ts=time.time())
            except Exception as e:  # noqa: BLE001
                self._err = f"{type(e).__name__}: {e}"
            dt = time.time() - t0
            if dt < self.frame_sec:
                self._stop.wait(self.frame_sec - dt)

    # ---------------- 幀入口（直連 / HTTP / 仿真共用） ----------------
    def _on_driver_frame(self, idx: int, pts_mm, ts: float) -> None:
        xyz, refl = to_numpy(pts_mm)
        self.inject_frame(xyz, refl, ts=ts)

    def inject_frame(self, xyz: np.ndarray, refl: Optional[np.ndarray] = None, ts: Optional[float] = None) -> None:
        """注入一幀米制機體點雲 (N,3)，統一更新累積圖、2D 柵格與 12 扇區避障。"""
        now = float(ts if ts is not None else time.time())
        if xyz is None or len(xyz) == 0:
            return
        xyz_f = np.asarray(xyz, dtype=np.float32)
        if xyz_f.ndim != 2 or xyz_f.shape[1] < 3:
            return
        xyz_f = xyz_f[:, :3]
        refl_u = (np.asarray(refl, dtype=np.uint8) if refl is not None and len(refl) == len(xyz_f)
                  else np.full(len(xyz_f), 120, dtype=np.uint8))

        p = self.pose.get()
        pose3 = (p["x"], p["y"], p["yaw"])
        pose4 = (p["x"], p["y"], 0.0, p["yaw"])
        obst = self.field.compute(xyz_f, ts=now)
        det = self.detector.detect(xyz_f, ts=now, obstacle_eval=obst)
        filtered = range_filter(xyz_f, min_r=0.15, max_r=30.0)

        with self._lock:
            self._xyz = xyz_f
            self._refl = refl_u
            self._frame_ts = now
            self._frame_seq += 1
            self._last_obst = obst
            self._last_det = det
            if len(filtered):
                self.acc.add(filtered, None, pose=pose4)
                self.grid.insert(filtered, max_range=20.0, pose=pose3)
            cbs = list(self._callbacks)

        for cb in cbs:
            try:
                cb(xyz_f, refl_u, now)
            except Exception:  # noqa: BLE001
                pass

    # ---------------- 讀取與盲區補償 ----------------
    def latest_frame(self) -> Tuple[np.ndarray, np.ndarray, float, int]:
        with self._lock:
            return self._xyz.copy(), self._refl.copy(), self._frame_ts, self._frame_seq

    def age_ms(self) -> float:
        with self._lock:
            ts = self._frame_ts
        if ts <= 0:
            return 99999.0
        return (time.time() - ts) * 1000.0

    def healthy(self, max_age_ms: float = 800.0, min_points: int = 100) -> bool:
        with self._lock:
            n = len(self._xyz)
            ts = self._frame_ts
        if ts <= 0 or (time.time() - ts) * 1000.0 > max_age_ms:
            return False
        return n >= min_points

    def evaluate_obstacles(self, gridmap=None, pose: Optional[Tuple[float, float, float]] = None) -> dict:
        """回傳 schema=1 避障評估，並附加正前盲區記憶補償欄位（front_live_m / front_memory_m / front_eff_m / front_blind）。"""
        with self._lock:
            obst = dict(self._last_obst) if self._last_obst is not None else self.field.compute(None)
            xyz = self._xyz
            ts = self._frame_ts

        obst["frame_age_ms"] = round((time.time() - ts) * 1000.0, 1) if ts > 0 else None

        # 1) 即時點雲正前走廊（x∈[0.15, 3.0], |y|≤0.42, 軀幹障礙帶）
        front_live = None
        if len(xyz):
            m = (xyz[:, 0] > 0.15) & (xyz[:, 0] < 3.0) & (np.abs(xyz[:, 1]) <= 0.42) & (xyz[:, 2] >= 0.15) & (xyz[:, 2] <= 1.00)
            if m.any():
                front_live = round(float(xyz[m, 0].min()), 3)

        # 2) 正前扇區（0 與 11，覆蓋 -30°..+30°）是否處於物理遮擋盲區
        blind_set = set(obst.get("blind_sectors") or [])
        front_blind = (0 in blind_set) and ((self.field.sectors - 1) in blind_set)

        # 3) 地圖記憶反投影：利用先前轉向/側視掃到的障礙補償正前空洞
        front_mem = None
        front_unknown_ratio = 0.0
        if gridmap is not None and pose is not None and hasattr(gridmap, "query_corridor_min_dist"):
            mem_d, unk_ratio = gridmap.query_corridor_min_dist(pose, max_range=2.5, half_width=0.42)
            front_mem = mem_d
            front_unknown_ratio = unk_ratio

        cands = [v for v in (front_live, front_mem) if v is not None]
        front_eff = min(cands) if cands else None

        obst["front_live_m"] = front_live
        obst["front_memory_m"] = front_mem
        obst["front_eff_m"] = front_eff
        obst["front_blind"] = bool(front_blind)
        obst["front_unknown_ratio"] = round(float(front_unknown_ratio), 3)

        # 若正前盲區且記憶障礙近距，升級危險等級；若正前全盲且地圖從未掃過，絕不報 clear
        if front_eff is not None and front_eff <= self.field.danger_near:
            obst["danger_level"] = "near"
        elif front_blind and front_mem is None and front_unknown_ratio > 0.65 and obst.get("danger_level") == "clear":
            obst["danger_level"] = "unknown"

        with self._lock:
            self.front_live_m = front_live
            self.front_memory_m = front_mem
            self.front_blind = bool(front_blind)
        return obst

    def cloud_binary(self, mode: str = "live", max_points: int = 25000, voxel: float = 0.02):
        """輸出給統一前端 Three.js 渲染的 Float32 (x,y,z,refl) 二進制緩衝與標頭資訊。"""
        with self._lock:
            if mode == "accum":
                xyz, refl = self.acc.get(voxel=voxel)
            else:
                xyz, refl = self._xyz, self._refl
            seq = self._frame_seq
            ts = self._frame_ts
        total = int(len(xyz))
        if total > max_points and max_points > 0:
            step = max(1, total // max_points)
            xyz = xyz[::step][:max_points]
            refl = refl[::step][:max_points] if len(refl) == total else np.full(len(xyz), 120, dtype=np.uint8)
        n = len(xyz)
        buf = np.empty((n, 4), dtype=np.float32)
        if n:
            buf[:, :3] = xyz
            buf[:, 3] = refl[:n] if len(refl) >= n else 120.0
        return buf.tobytes(), {"n": n, "total": total, "frame": seq, "ts": round(ts, 3), "mode": mode}

    def latest_detections(self) -> dict:
        with self._lock:
            return dict(self._last_det)

    def bw_map_png(self) -> bytes:
        with self._lock:
            return self.grid.to_bw_png_bytes()

    def status(self) -> dict:
        with self._lock:
            return {
                "mode": self.active_mode,
                "lidar_ip": self.lidar_ip,
                "host_ip": self.host_ip,
                "online": self.healthy(),
                "frames": self._frame_seq,
                "frame_age_ms": round(self.age_ms(), 1),
                "points": int(len(self._xyz)),
                "front_blind": self.front_blind,
                "front_live_m": self.front_live_m,
                "front_memory_m": self.front_memory_m,
                "pose": self.pose.get(),
                "accum": self.acc.stats(),
                "grid": self.grid.stats(),
                "error": self._err,
            }
