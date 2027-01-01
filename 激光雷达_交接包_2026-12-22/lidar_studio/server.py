# -*- coding: utf-8 -*-
r"""
LiDAR Studio — 服务层
=====================

只依赖标准库 + numpy，不需要 flask/fastapi。

    python server.py                 默认读 config.json，自动连雷达，开 HTTP
    python server.py --port 8770     换端口
    python server.py --no-auto       只开服务，雷达由界面上的按钮启动

路由分两组
    /api/v1/*   对外契约（给另一位专家的避障接入用），字段见 core/obstacle.py
    /api/*      界面前端自用（二进制点云、栅格图、导出），可随时改

设计取向
    1. 帧回调里只做 numpy 向量化，不做 IO、不做 JSON —— 保住 10 Hz 不断流
    2. 大块数据（点云/栅格）走二进制，JSON 只给契约和小状态
    3. 所有可能阻塞的操作（导出）放到请求线程里，不占帧回调
"""

import argparse
import json
import math
import os
import socket
import sys
import threading
import time
import traceback
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np

BASE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BASE)

from core.detector import ObjectDetector                                # noqa: E402
from core.driver import POINT_PORT, LidarDriver                         # noqa: E402
from core.mapping import (OccupancyGrid, PointAccumulator, range_filter,  # noqa: E402
                          to_numpy, voxel_downsample, write_pcd, write_pgm,
                          write_ply)
from core.obstacle import SCHEMA_VERSION, ObstacleField, PoseSource     # noqa: E402

_NO_PROXY = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def _udp_port_free(port=POINT_PORT, host="0.0.0.0"):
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


def _http_get_json(url, timeout=1.5):
    with _NO_PROXY.open(url, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))

OUT_DIR = os.path.join(BASE, "output")
STATIC_DIR = os.path.join(BASE, "static")

DEFAULT_CFG = {
    "lidar_ip": "192.168.123.120",
    "host_ip": "192.168.123.222",
    "http_port": 8770,
    "frame_sec": 0.10,
    "auto_start": True,
    # 点云处理
    "min_range": 0.15,
    "max_range": 30.0,
    "voxel": 0.05,
    "max_points": 1_200_000,
    # 建图
    "mapping": True,
    "grid_res": 0.05,
    "grid_size": 24.0,
    # 地图自动存档（PGM + YAML 成对落盘，只保留最近 keep 对）
    "auto_save": True,
    "auto_save_interval_s": 60,
    "auto_save_keep": 20,
    # 避障
    "sectors": 12,
    "obst_max_range": 6.0,
    "obst_min_range": 0.35,
    "heights": [-1.0, 1.5],
    "danger_near": 0.6,
    "danger_mid": 1.2,
    "danger_far": 2.5,
    "install_yaw_deg": 0.0,
}


def load_cfg():
    cfg = dict(DEFAULT_CFG)
    path = os.path.join(BASE, "config.json")
    if os.path.exists(path):
        try:
            with open(path, "r", encoding="utf-8") as f:
                cfg.update(json.load(f) or {})
        except Exception as e:
            print("[cfg] 读取 config.json 失败，用默认值:", e)
    return cfg


# ============================================================ 核心状态机 ====
class Studio:
    """把驱动、测绘、避障串成一条流水线，并对外暴露一份稳定的状态快照。"""

    def __init__(self, cfg):
        self.cfg = cfg
        self.lock = threading.RLock()

        self.drv = LidarDriver(cfg["lidar_ip"], cfg["host_ip"],
                               frame_sec=float(cfg["frame_sec"]))
        self.acc = PointAccumulator(max_points=int(cfg["max_points"]),
                                    voxel=float(cfg["voxel"]))
        self.grid = OccupancyGrid(resolution=float(cfg["grid_res"]),
                                  size_m=float(cfg["grid_size"]))
        self.field = ObstacleField(
            sectors=int(cfg["sectors"]),
            max_range=float(cfg["obst_max_range"]),
            heights=tuple(cfg["heights"]),
            danger_near=float(cfg["danger_near"]),
            danger_mid=float(cfg["danger_mid"]),
            danger_far=float(cfg["danger_far"]),
            install_yaw=math.radians(float(cfg["install_yaw_deg"])),
            min_range=float(cfg.get("obst_min_range", 0.35)),
        )
        self.pose = PoseSource()
        self.detector = ObjectDetector(
            stop_dist=float(cfg.get("danger_near", 0.55)),
            caution_dist=float(cfg.get("danger_mid", 1.20)),
            max_r=float(cfg.get("obst_max_range", 6.0)),
        )

        # 最新一帧 + 最近 0.45s 滑动窗口（吸收 Mid-360 非重复扫描与 5011 残帧抖动）
        self.xyz = np.zeros((0, 3), np.float32)
        self.refl = np.zeros(0, np.uint8)
        self._win_frames = []          # [(ts, xyz, refl), ...]
        self._win_sec = 0.45
        self.frame_ts = 0.0
        self.frame_seq = 0
        self.obstacle = self.field.compute(None)
        self.detections = self.detector.detect(None)

        # 运行标志与双源模式（auto 自动检测 5011 共享或独占 56301）
        self.running = False
        self.source_mode = "idle"
        self.bridge_url = os.environ.get("G1_SENSOR_BASE", "http://127.0.0.1:5011").rstrip("/")
        self._bridge_stop = threading.Event()
        self._bridge_th = None
        self._bridge_meta = {}
        self.last_error = ""
        self.t0 = time.time()
        self._frame_guard = threading.Lock()   # 防止帧回调重入重叠

        # 自动存档状态
        self._save_lock = threading.Lock()
        self._last_auto_time = time.time()
        self._last_auto_sig = None             # (hits, frames) 判断地图是否有新内容
        self._save_meta = {"last_ts": 0.0, "last_files": [], "saves": 0,
                           "last_error": "", "last_reason": ""}

        self.drv.on_frame(self._on_frame)
        threading.Thread(target=self._tick_loop, name="studio-tick", daemon=True).start()

    # ------------------------------------------------------ 帧回调 ----
    def _on_frame(self, idx, pts_mm, ts):
        """直连 UDP 56301 帧入口。"""
        xyz, refl = to_numpy(pts_mm)
        self._process_xyz_frame(idx, xyz, refl, ts)

    def _process_xyz_frame(self, idx, xyz, refl, ts):
        """直连 56301 与 5011 共享桥共用的机器感知流水线（避障 + 目标识别 + 实时黑白占据图）。"""
        if not self._frame_guard.acquire(blocking=False):
            return
        try:
            if xyz is None or len(xyz) == 0:
                return
            r = np.linalg.norm(xyz[:, :2], axis=1)
            keep = (r >= float(self.cfg["min_range"])) & (r <= float(self.cfg["max_range"]))
            xyz, refl = xyz[keep], refl[keep]
            if len(xyz) == 0:
                return

            with self.lock:
                self._win_frames.append((ts, xyz, refl))
                cutoff = ts - self._win_sec
                self._win_frames = [f for f in self._win_frames if f[0] >= cutoff][-6:]
                if len(self._win_frames) > 1:
                    xyz_win = np.vstack([f[1] for f in self._win_frames])
                    refl_win = np.concatenate([f[2] for f in self._win_frames])
                else:
                    xyz_win, refl_win = xyz, refl
                self.xyz = xyz_win
                self.refl = refl_win
                self.frame_ts = ts
                self.frame_seq = idx

            # 1) 12 扇区几何避障（用 0.45s 稳态滑动窗口，消除残帧抖动）
            obs = self.field.compute(xyz_win, ts)
            obs["frame_age_ms"] = 0

            # 2) 机器视角目标聚类与实时识别结论
            det = self.detector.detect(xyz_win, ts=ts, obstacle_eval=obs)

            with self.lock:
                self.obstacle = obs
                self.detections = det

            # 3) 实时动态黑白占据栅格 + 3D 累积
            if self.cfg.get("mapping", True):
                p = self.pose.get()
                use_pose = p["source"] == "external"
                pose3 = (p["x"], p["y"], 0.0, p["yaw"]) if use_pose else None
                pose2 = (p["x"], p["y"], p["yaw"]) if use_pose else None
                try:
                    self.acc.add(xyz, refl, pose=pose3)
                    self.grid.insert(xyz_win, max_range=float(self.cfg["max_range"]),
                                     pose=pose2)
                except Exception:
                    pass
        except Exception as e:
            self.last_error = f"frame: {e}"
        finally:
            self._frame_guard.release()

    def _bridge_loop(self):
        """无冲突消费 5011 sensor_bridge 点云，零抢占 UDP 56301。"""
        seq = 0
        last_meta_t = 0.0
        while not self._bridge_stop.is_set():
            t0 = time.time()
            try:
                if t0 - last_meta_t >= 1.0:
                    st = (_http_get_json(self.bridge_url + "/lidar/state", timeout=1.2) or {}).get("data") or {}
                    with self.lock:
                        self._bridge_meta = st
                    last_meta_t = t0
                d = _http_get_json(self.bridge_url + "/lidar/cloud?max_n=18000&max_r=12.0", timeout=1.8)
                pts = d.get("points") or []
                if pts:
                    arr = np.asarray(pts, dtype=np.float32)
                    xyz = arr[:, :3]
                    refl = arr[:, 3].astype(np.uint8) if arr.shape[1] >= 4 else np.full(len(xyz), 120, dtype=np.uint8)
                    seq += 1
                    self._process_xyz_frame(seq, xyz, refl, time.time())
                    self.last_error = ""
            except Exception as e:
                self.last_error = f"bridge_5011: {type(e).__name__}: {e}"
            dt = time.time() - t0
            wait = max(0.02, float(self.cfg.get("frame_sec", 0.12)) - dt)
            self._bridge_stop.wait(wait)

    # ------------------------------------------------------ 后台节拍 ----
    def _tick_loop(self):
        n = 0
        while True:
            time.sleep(1.0)
            n += 1
            try:
                # 空闲射线填充，1 Hz 就够，避免占帧回调的 GIL
                if self.cfg.get("mapping", True) and len(self.xyz):
                    p = self.pose.get()
                    self.grid.raycast_free((p["x"], p["y"], p["yaw"]),
                                          max_range=float(self.cfg["max_range"]))
            except Exception:
                pass
            try:
                self._maybe_auto_save()
            except Exception as e:
                self._save_meta["last_error"] = f"{type(e).__name__}: {e}"

    # ------------------------------------------------------ 地图存档 ----
    def _grid_sig(self):
        return (int(self.grid.hits), int(self.grid.frames))

    def _prune_maps(self, keep):
        """只保留最近 keep 对 map_*.pgm/.yaml，旧的成对删除。"""
        keep = max(1, int(keep))
        try:
            names = sorted(fn for fn in os.listdir(OUT_DIR)
                           if fn.startswith("map_") and fn.endswith(".pgm"))
        except OSError:
            return
        for fn in names[:-keep]:
            for ext in (".pgm", ".yaml"):
                fp = os.path.join(OUT_DIR, fn[:-4] + ext)
                if os.path.isfile(fp):
                    try:
                        os.remove(fp)
                    except OSError:
                        pass

    def save_map_pair(self, reason="manual", reuse_within=0.0):
        """把当前二维地图写成同一时间戳的 PGM + YAML 成对文件。"""
        with self._save_lock:
            os.makedirs(OUT_DIR, exist_ok=True)
            now = time.time()
            last = self._save_meta.get("last_ts") or 0.0
            last_files = self._save_meta.get("last_files") or []
            if (reuse_within > 0 and last_files and (now - last) <= reuse_within):
                pgm_name, yaml_name = last_files[0], last_files[1]
                pgm_fp = os.path.join(OUT_DIR, pgm_name)
                yaml_fp = os.path.join(OUT_DIR, yaml_name)
                if os.path.isfile(pgm_fp) and os.path.isfile(yaml_fp):
                    return {"ok": True, "pgm": pgm_name, "yaml": yaml_name,
                            "stamp": pgm_name[4:-4], "reused": True,
                            "bytes": {"pgm": os.path.getsize(pgm_fp),
                                      "yaml": os.path.getsize(yaml_fp)}}

            stamp = time.strftime("%Y%m%d_%H%M%S")
            base = f"map_{stamp}"
            k = 2
            while os.path.exists(os.path.join(OUT_DIR, base + ".pgm")):
                base = f"map_{stamp}_{k}"
                k += 1
            pgm_name = base + ".pgm"
            yaml_name = base + ".yaml"
            gray = self.grid.to_png_gray()
            write_pgm(os.path.join(OUT_DIR, pgm_name), gray)
            with open(os.path.join(OUT_DIR, yaml_name), "w", encoding="utf-8") as f:
                f.write(self.grid.to_yaml(pgm_name))

            self._save_meta.update({
                "last_ts": now,
                "last_files": [pgm_name, yaml_name],
                "saves": int(self._save_meta.get("saves", 0)) + 1,
                "last_error": "",
                "last_reason": reason,
            })
            self._prune_maps(int(self.cfg.get("auto_save_keep", 20)))
            return {"ok": True, "pgm": pgm_name, "yaml": yaml_name,
                    "stamp": base[4:], "reused": False,
                    "bytes": {"pgm": int(gray.size), "yaml": os.path.getsize(
                        os.path.join(OUT_DIR, yaml_name))},
                    "occupied": int((self.grid.grid == 100).sum()),
                    "free": int((self.grid.grid == 0).sum())}

    def _maybe_auto_save(self, reason="auto"):
        if not self.cfg.get("auto_save", True):
            return None
        if not self.cfg.get("mapping", True):
            return None
        sig = self._grid_sig()
        if sig[1] <= 0 or sig == self._last_auto_sig:
            return None
        interval = max(5.0, float(self.cfg.get("auto_save_interval_s", 60)))
        if time.time() - self._last_auto_time < interval:
            return None
        res = self.save_map_pair(reason=reason)
        self._last_auto_time = time.time()
        self._last_auto_sig = sig
        return res

    # ------------------------------------------------------ 生命周期 ----
    def start(self):
        if self.running:
            return True, f"已在运行（{self.source_mode}）"
        pref = str(self.cfg.get("source", "auto")).lower()
        use_bridge = (pref == "bridge")
        if pref == "auto":
            # 优先检测 5011 是否已在线拥有 56301，避免任何端口抢占
            try:
                st = (_http_get_json(self.bridge_url + "/lidar/state", timeout=1.0) or {}).get("data") or {}
                if st.get("online"):
                    use_bridge = True
                    self._bridge_meta = st
            except Exception:
                pass
            if not use_bridge and not _udp_port_free(POINT_PORT):
                use_bridge = True

        if use_bridge:
            self._bridge_stop.clear()
            self.source_mode = "bridge_5011"
            self.running = True
            self._bridge_th = threading.Thread(target=self._bridge_loop, name="studio-bridge", daemon=True)
            self._bridge_th.start()
            return True, f"已通过 5011 共享雷达流实时探测（零 56301 端口冲突）"

        ok, msg = self.drv.start()
        self.running = bool(ok)
        self.source_mode = "direct_56301" if ok else "idle"
        if not ok:
            self.last_error = msg
        return ok, msg

    def stop(self):
        saved = ""
        try:
            if self.cfg.get("auto_save", True) and self._grid_sig()[1] > 0 \
                    and self._grid_sig() != self._last_auto_sig:
                res = self.save_map_pair(reason="stop")
                self._last_auto_sig = self._grid_sig()
                saved = f"，地图已存 {res['pgm']}"
        except Exception as e:
            self._save_meta["last_error"] = f"{type(e).__name__}: {e}"
        if self.source_mode == "bridge_5011":
            self._bridge_stop.set()
            self.running = False
            self.source_mode = "idle"
            return True, "已停止共享探测" + saved
        try:
            self.drv.stop(standby=True)
        except Exception:
            pass
        self.running = False
        self.source_mode = "idle"
        return True, "已停止（雷达转待机）" + saved

    def reset_map(self):
        saved = ""
        try:
            if self.cfg.get("auto_save", True) and self._grid_sig()[1] > 0:
                res = self.save_map_pair(reason="before_reset")
                saved = f"，原地图已存 {res['pgm']}"
        except Exception:
            pass
        with self.lock:
            self.acc.reset()
            self.grid.reset()
            self.pose.reset()
        self._last_auto_sig = None
        self._last_auto_time = time.time()
        return True, "测绘数据已清空" + saved

    # ------------------------------------------------------ 状态快照 ----
    def status(self):
        if self.source_mode == "bridge_5011":
            with self.lock:
                bm = dict(self._bridge_meta)
                age_ms = round((time.time() - self.frame_ts) * 1000.0, 1) if self.frame_ts else None
                f_pts = int(len(self.xyz))
                f_seq = int(self.frame_seq)
            online = bool(self.frame_ts and age_ms is not None and age_ms < 2500.0)
            st = {
                "online": online,
                "device": {
                    "model": bm.get("model") or "Mid-360 (via 5011)",
                    "sn": bm.get("sn") or "—",
                    "firmware": bm.get("firmware") or "—",
                    "mac": bm.get("mac") or "—",
                    "ip": bm.get("ip") or self.cfg["lidar_ip"],
                    "work_state_name": bm.get("work_state_name") or ("共享探测中" if online else "等待 5011"),
                    "core_temp_c": bm.get("core_temp_c"),
                },
                "metrics": {
                    "points_per_sec": bm.get("points_per_sec") or 0,
                    "fps": bm.get("frames_per_sec") or 0,
                    "frame_points": f_pts,
                    "frames": f_seq,
                    "frame_age_ms": age_ms,
                },
                "frames": f_seq,
                "frame_age_ms": age_ms,
            }
        else:
            st = self.drv.status()
        st["source_mode"] = self.source_mode
        st["running"] = bool(self.running and st.get("online"))
        st["schema"] = SCHEMA_VERSION
        st["server_uptime_s"] = round(time.time() - self.t0, 1)
        st["last_error"] = self.last_error
        st["pose"] = self.pose.get()
        st["mapping"] = bool(self.cfg.get("mapping", True))
        st["obstacle"] = {
            "nearest": self.obstacle.get("nearest"),
            "danger_level": self.obstacle.get("danger_level"),
            "danger_sector": self.obstacle.get("danger_sector"),
            "points_used": self.obstacle.get("points_used"),
        }
        with self.lock:
            det = dict(self.detections)
        st["detections_summary"] = {
            "robot_can_see": det.get("robot_can_see"),
            "detected_count": det.get("detected_count"),
            "stop_count": det.get("stop_count"),
            "front_status": det.get("front_status"),
            "verdict": det.get("verdict"),
        }
        st["accum"] = self.acc.stats()
        st["grid"] = self.grid.stats()
        st["autosave"] = {
            "enabled": bool(self.cfg.get("auto_save", True)),
            "interval_s": float(self.cfg.get("auto_save_interval_s", 60)),
            "keep": int(self.cfg.get("auto_save_keep", 20)),
            **dict(self._save_meta),
        }
        st["cfg"] = {k: self.cfg[k] for k in
                     ("lidar_ip", "host_ip", "min_range", "max_range", "voxel",
                      "grid_res", "grid_size", "sectors", "mapping", "frame_sec",
                      "auto_save", "auto_save_interval_s", "auto_save_keep")}
        return st

    def detections_now(self):
        with self.lock:
            det = dict(self.detections)
            det["frame_age_ms"] = (round((time.time() - self.frame_ts) * 1000)
                                   if self.frame_ts else None)
            det["source_mode"] = self.source_mode
        return det

    def obstacle_now(self):
        with self.lock:
            obs = dict(self.obstacle)
            obs["frame_age_ms"] = (round((time.time() - self.frame_ts) * 1000)
                                   if self.frame_ts else None)
        return obs

    def cloud(self, mode="live", max_points=30000, voxel=0.0, max_range=None):
        """返回 (xyz, refl, total)。mode=live 取当前帧，accum 取累积。"""
        if mode == "accum":
            xyz, refl = self.acc.get(voxel=voxel or None, max_range=max_range)
        else:
            with self.lock:
                xyz, refl = self.xyz, self.refl
            if max_range:
                r = np.linalg.norm(xyz, axis=1)
                m = r <= max_range
                xyz, refl = xyz[m], refl[m]
            if voxel:
                xyz, refl = voxel_downsample(xyz, refl, voxel)
        total = int(len(xyz))
        if max_points and total > max_points:
            step = int(math.ceil(total / max_points))
            xyz, refl = xyz[::step], refl[::step]
        return xyz, refl, total

    def apply_config(self, patch):
        """外部改参数。只接受白名单键，避免被塞进奇怪的东西。"""
        changed = {}
        with self.lock:
            for k, v in (patch or {}).items():
                if k in ("obst_max_range", "danger_near", "danger_mid", "danger_far"):
                    setattr(self.field, {
                        "obst_max_range": "max_range", "danger_near": "danger_near",
                        "danger_mid": "danger_mid", "danger_far": "danger_far"}[k], float(v))
                    self.cfg[k] = float(v)
                    changed[k] = float(v)
                elif k == "sectors":
                    n = max(4, min(72, int(v)))
                    self.field.sectors = n
                    self.field.sector_angle = 360.0 / n
                    self.cfg["sectors"] = n
                    changed[k] = n
                elif k == "heights" and isinstance(v, (list, tuple)) and len(v) == 2:
                    self.field.heights = (float(v[0]), float(v[1]))
                    self.cfg["heights"] = [float(v[0]), float(v[1])]
                    changed[k] = self.cfg["heights"]
                elif k == "install_yaw_deg":
                    self.field.install_yaw = math.radians(float(v))
                    self.cfg[k] = float(v)
                    changed[k] = float(v)
                elif k == "mapping":
                    self.cfg["mapping"] = bool(v)
                    changed[k] = bool(v)
                elif k in ("max_range", "min_range", "voxel"):
                    self.cfg[k] = float(v)
                    changed[k] = float(v)
                elif k == "grid_res":
                    self.cfg[k] = float(v)
                    self.grid.__init__(resolution=float(v),
                                       size_m=float(self.cfg["grid_size"]))
                    changed[k] = float(v)
                elif k == "grid_size":
                    self.cfg[k] = float(v)
                    self.grid.__init__(resolution=float(self.cfg["grid_res"]),
                                       size_m=float(v))
                    changed[k] = float(v)
                elif k == "auto_save":
                    self.cfg[k] = bool(v)
                    changed[k] = bool(v)
                elif k == "auto_save_interval_s":
                    n = max(5.0, min(3600.0, float(v)))
                    self.cfg[k] = n
                    changed[k] = n
                elif k == "auto_save_keep":
                    n = max(1, min(200, int(v)))
                    self.cfg[k] = n
                    changed[k] = n
        return changed


# ================================================================ HTTP ====
MIME = {
    ".html": "text/html; charset=utf-8",
    ".js": "application/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".json": "application/json; charset=utf-8",
    ".svg": "image/svg+xml",
    ".png": "image/png",
    ".ico": "image/x-icon",
    ".woff2": "font/woff2",
}


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    studio: Studio = None
    server_version = "LidarStudio/1.0"

    # ---------------------------------------------------------- 工具 ----
    def log_message(self, fmt, *args):
        if args and str(args[0]).startswith(("4", "5")):
            sys.stderr.write("[http] %s\n" % (fmt % args))

    def _cors(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Cache-Control", "no-store")

    def _json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False, allow_nan=False,
                          separators=(",", ":")).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self._cors()
        self.end_headers()
        self.wfile.write(body)

    def _bin(self, body, ctype="application/octet-stream", extra=None, code=200):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        for k, v in (extra or {}).items():
            self.send_header(k, str(v))
        self._cors()
        self.end_headers()
        self.wfile.write(body)

    def _file(self, path):
        if not os.path.isfile(path):
            return self._json({"ok": False, "error": "not found"}, 404)
        ext = os.path.splitext(path)[1].lower()
        with open(path, "rb") as f:
            body = f.read()
        self.send_response(200)
        self.send_header("Content-Type", MIME.get(ext, "application/octet-stream"))
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _body(self):
        try:
            n = int(self.headers.get("Content-Length") or 0)
            if not n:
                return {}
            return json.loads(self.rfile.read(n).decode("utf-8") or "{}")
        except Exception:
            return {}

    # -------------------------------------------------------- 分发 ----
    def do_OPTIONS(self):
        self.send_response(204)
        self._cors()
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_GET(self):
        u = urlparse(self.path)
        p = u.path
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        try:
            return self._route_get(p, q)
        except Exception as e:
            traceback.print_exc()
            return self._json({"ok": False, "error": f"{type(e).__name__}: {e}"}, 500)

    def do_POST(self):
        u = urlparse(self.path)
        try:
            return self._route_post(u.path, self._body())
        except Exception as e:
            traceback.print_exc()
            return self._json({"ok": False, "error": f"{type(e).__name__}: {e}"}, 500)

    # ------------------------------------------------------ GET 路由 ----
    def _route_get(self, p, q):
        s = self.studio

        # ---------- 静态资源 ----------
        if p in ("/", "/index.html"):
            return self._file(os.path.join(STATIC_DIR, "index.html"))
        if p.startswith("/static/"):
            rel = os.path.normpath(p[len("/static/"):]).replace("\\", "/")
            if rel.startswith(".."):
                return self._json({"ok": False, "error": "bad path"}, 400)
            return self._file(os.path.join(STATIC_DIR, rel))

        # ---------- 契约（对外） ----------
        if p == "/api/v1/health":
            st = s.status()
            return self._json({"ok": True, "schema": SCHEMA_VERSION,
                               "online": bool(st.get("online")),
                               "source_mode": st.get("source_mode"),
                               "frames": st.get("frames"),
                               "frame_age_ms": st.get("frame_age_ms"),
                               "ts": round(time.time(), 3)})

        if p == "/api/v1/status":
            return self._json(dict(s.status(), ok=True))

        if p == "/api/v1/obstacles":
            return self._json(dict(s.obstacle_now(), ok=True))

        if p == "/api/v1/detections":
            return self._json(dict(s.detections_now(), ok=True))

        if p == "/api/map_bw.png":
            return self._bin(s.grid.to_bw_png_bytes(), ctype="image/png",
                             extra={"Cache-Control": "no-store"})

        if p == "/api/v1/pose":
            return self._json(dict(s.pose.get(), ok=True, schema=SCHEMA_VERSION))

        if p == "/api/v1/config":
            f = s.field
            return self._json({"ok": True, "schema": SCHEMA_VERSION,
                               "sectors": f.sectors, "max_range": f.max_range,
                               "heights": list(f.heights),
                               "thresholds": {"near": f.danger_near,
                                              "mid": f.danger_mid,
                                              "far": f.danger_far},
                               "install_yaw_deg": round(math.degrees(f.install_yaw), 2),
                               "mapping": bool(s.cfg.get("mapping", True))})

        if p == "/api/v1/cloud":
            mode = q.get("mode", "live")
            mx = int(float(q.get("max", 20000)))
            xyz, refl, total = s.cloud(mode=mode, max_points=mx,
                                       voxel=float(q.get("voxel", 0.02) or 0),
                                       max_range=float(q["range"]) if "range" in q else None)
            pts = [[round(float(x), 3), round(float(y), 3), round(float(z), 3), int(r)]
                   for (x, y, z), r in zip(xyz, refl)]
            return self._json({"ok": True, "schema": SCHEMA_VERSION,
                               "ts": round(s.frame_ts, 3), "frame": s.frame_seq,
                               "mode": mode, "total": total, "points": pts})

        # ---------- 前端自用 ----------
        if p == "/api/cloud.bin":
            mode = q.get("mode", "live")
            mx = int(float(q.get("max", 30000)))
            xyz, refl, total = s.cloud(mode=mode, max_points=mx,
                                       voxel=float(q.get("voxel", 0.02) or 0),
                                       max_range=float(q["range"]) if "range" in q else None)
            n = len(xyz)
            buf = np.empty((n, 4), np.float32)
            buf[:, :3] = xyz
            buf[:, 3] = refl
            return self._bin(buf.tobytes(), extra={
                "X-Points": n, "X-Total": total, "X-Frame": s.frame_seq,
                "X-Ts": round(s.frame_ts, 3), "X-Mode": mode})

        if p == "/api/map.bin":
            g = s.grid
            gray = g.to_png_gray()
            return self._bin(gray.tobytes(), extra={
                "X-Res": g.res, "X-Origin": g.origin, "X-N": g.n})

        if p == "/api/map.json":
            return self._json({"ok": True, **s.grid.to_json_cells()})

        if p in ("/api/export.pgm", "/api/export.yaml"):
            # 单点其一也顺带写好配对的另一份，保证文件名时间戳一致
            res = s.save_map_pair(reason="api", reuse_within=5.0)
            fname = res["pgm"] if p.endswith(".pgm") else res["yaml"]
            return self._file(os.path.join(OUT_DIR, fname))

        if p == "/api/export.map":
            # 一次导出成对 PGM + YAML，返回文件名供前端下载
            res = s.save_map_pair(reason="api")
            return self._json(res)

        if p == "/api/file":
            name = os.path.basename(q.get("name", ""))
            full = os.path.join(OUT_DIR, name)
            if not name or name != q.get("name", "") or not os.path.isfile(full):
                return self._json({"ok": False, "error": "not found"}, 404)
            return self._file(full)

        if p in ("/api/export.pcd", "/api/export.ply"):
            os.makedirs(OUT_DIR, exist_ok=True)
            xyz, refl = s.acc.get(voxel=0.02)
            if len(xyz) == 0:
                return self._json({"ok": False, "error": "还没有累积点云"}, 409)
            name = f"cloud_{time.strftime('%Y%m%d_%H%M%S')}" + os.path.splitext(p)[1]
            full = os.path.join(OUT_DIR, name)
            if p.endswith(".pcd"):
                write_pcd(full, xyz, refl)
            else:
                write_ply(full, xyz, refl)
            return self._file(full)

        if p == "/api/files":
            os.makedirs(OUT_DIR, exist_ok=True)
            items = []
            for fn in sorted(os.listdir(OUT_DIR), reverse=True)[:40]:
                fp = os.path.join(OUT_DIR, fn)
                items.append({"name": fn, "size": os.path.getsize(fp),
                              "mtime": int(os.path.getmtime(fp))})
            return self._json({"ok": True, "dir": OUT_DIR, "files": items})

        return self._json({"ok": False, "error": "no route", "path": p}, 404)

    # ----------------------------------------------------- POST 路由 ----
    def _route_post(self, p, body):
        s = self.studio

        if p == "/api/v1/pose":
            s.pose.set(float(body.get("x", 0.0)), float(body.get("y", 0.0)),
                       float(body.get("yaw", 0.0)), source="external")
            return self._json({"ok": True, "pose": s.pose.get()})

        if p == "/api/v1/config":
            return self._json({"ok": True, "changed": s.apply_config(body)})

        if p == "/api/save":
            return self._json(s.save_map_pair(reason="api"))

        if p == "/api/reset":
            ok, msg = s.reset_map()
            return self._json({"ok": ok, "message": msg})

        if p == "/api/device":
            act = (body.get("action") or "").lower()
            if act == "start":
                ok, msg = s.start()
            elif act == "stop":
                ok, msg = s.stop()
            else:
                return self._json({"ok": False, "error": "action 只认 start / stop"}, 400)
            return self._json({"ok": ok, "message": msg})

        if p == "/api/v1/pose/reset":
            s.pose.reset()
            return self._json({"ok": True, "pose": s.pose.get()})

        return self._json({"ok": False, "error": "no route", "path": p}, 404)


# ================================================================ main ====
def _port_busy(port, udp=False):
    """检测端口是否已被占用。

    UDP 的坑：SO_REUSEADDR 在 Windows 上让两个进程都能 bind 同一个 UDP 端口成功，
    然后内核把包随机分给其中一个 —— 表现就是"数据时有时无"，极难排查。
    所以这里用 SO_EXCLUSIVEADDRUSE 独占试绑，能绑上才算真的空闲。
    """
    if udp:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
                s.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            s.bind(("0.0.0.0", port))
            return False
        except OSError:
            return True
        finally:
            s.close()
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        s.bind(("0.0.0.0", port))
        return False
    except OSError:
        return True
    finally:
        s.close()


def main():
    ap = argparse.ArgumentParser(description="LiDAR Studio 服务")
    ap.add_argument("--port", type=int, default=None)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--no-auto", action="store_true", help="不自动连雷达")
    ap.add_argument("--lidar-ip", default=None)
    ap.add_argument("--host-ip", default=None)
    a = ap.parse_args()

    cfg = load_cfg()
    if a.port:
        cfg["http_port"] = a.port
    if a.lidar_ip:
        cfg["lidar_ip"] = a.lidar_ip
    if a.host_ip:
        cfg["host_ip"] = a.host_ip

    # --- 启动前体检：两个端口都不能被别人占 ---
    hport = int(cfg["http_port"])
    if _port_busy(hport):
        print(f"\n  [错误] HTTP 端口 {hport} 已被占用。")
        print(f"         可能已经有一个 LiDAR Studio 在跑了。")
        print(f"         换端口：python server.py --port {hport + 1}\n")
        sys.exit(1)

    if not a.no_auto and _port_busy(POINT_PORT, udp=True):
        print(f"  [信息] UDP {POINT_PORT} 已被 sensor_bridge(5011) 占用，自动切换为无冲突共享探测模式 (bridge_5011)。")
        cfg["source"] = "bridge"

    studio = Studio(cfg)
    Handler.studio = studio

    httpd = ThreadingHTTPServer((a.host, hport), Handler)
    httpd.daemon_threads = True

    print("=" * 62)
    print("  LiDAR Studio  ·  MID-360 实时黑白机器探测工作站")
    print("=" * 62)
    print(f"  黑白探测界面  http://{a.host}:{hport}/")
    print(f"  机器识别契约  http://{a.host}:{hport}/api/v1/detections")
    print(f"  黑白实时栅格  http://{a.host}:{hport}/api/map_bw.png")
    print(f"  避障契约      http://{a.host}:{hport}/api/v1/obstacles")
    print(f"  雷达          {cfg['lidar_ip']}   源模式={cfg.get('source', 'auto')}")
    print("=" * 62)

    if cfg.get("auto_start") and not a.no_auto:
        print("  [..] 正在接入雷达流 ...")
        ok, msg = studio.start()
        print(f"  [{'OK' if ok else '!!'}] {msg}")
        if ok:
            time.sleep(1.2)
            st = studio.status()
            dev = st.get("device") or st
            met = st.get("metrics") or st
            print(f"       模式={st.get('source_mode')}  状态={dev.get('work_state_name')}  "
                  f"帧点数={met.get('frame_points')}")
    else:
        print("  [--] 未自动连接，请在界面点『启动雷达』")

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n  正在收尾，雷达转待机 ...")
    finally:
        studio.stop()
        httpd.server_close()
        print("  已退出")


if __name__ == "__main__":
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass
    main()