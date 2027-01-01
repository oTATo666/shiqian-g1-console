# -*- coding: utf-8 -*-
"""离线仿真后端：用历史点云当房间，造一个会动的虚拟机器人

用途
    没有机器人/没有雷达时，也能把「点云 -> 建图 -> 画线/点目标 -> 规划 -> 避障 -> 走」
    整条链路跑起来、看清效果。
    仿真里的“雷达扫描”是从虚拟机器人位置对房间点云做 2D 射线求交得到的
    （带遮挡），不是直接把整片点云当障碍 —— 这样避障才和真雷达一样“只看到面前”。
"""
from __future__ import annotations

import math
import threading
import time

import numpy as np

from .cloud import load_cloud_json
from .gridmap import GridMap


class SimBackend:
    """仿真后端。接口与 RealBackend 一致：
        pose() -> (x,y,yaw)
        cloud_body() -> (N,3) float32 机体系
        send_vel(v, w)
        stop()
    """

    def __init__(self, cloud_path, z_lo=-0.55, z_hi=0.95, scan_range=6.0,
                 n_rays=360):
        xyz, refl = load_cloud_json(cloud_path)
        self.world_xyz = xyz
        self.world_refl = refl
        # 用于射线求交的 2D 占据图（静态房间）
        self._occ = GridMap(res=0.05, size_m=24.0, inflate=0.28)
        self._occ.integrate(xyz, z_lo=z_lo, z_hi=z_hi, max_range=15.0,
                            robot_xy=None)
        # 去掉过于稀疏的孤立点（噪声），要求 3x3 邻域内至少 2 个占据
        occ = self._occ.occ.copy()
        occ2 = occ.copy()
        nb = np.zeros_like(occ, dtype=np.int16)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nb += np.roll(np.roll(occ, dy, 1), dx, 0)
        self._occ.occ = ((occ == 1) & (nb >= 2)).astype(np.uint8)

        self.scan_range = float(scan_range)
        self.n_rays = int(n_rays)
        self.angles = np.linspace(-math.pi, math.pi, self.n_rays, endpoint=False)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.w = 0.0
        self.vy = 0.0
        self._lock = threading.Lock()
        self._t_vel = 0.0
        self._stop_flag = False
        # 记录走过的轨迹
        self.track = [(0.0, 0.0)]

    # ---------------- 机器人接口 ----------------
    def pose(self):
        with self._lock:
            return self.x, self.y, self.yaw

    def send_vel(self, v, w, vy=0.0):
        # vy：机体系横向（左正）；自动导航恒 0，只有手动平移（#14）才用
        with self._lock:
            self.v = float(v)
            self.w = float(w)
            self.vy = float(vy)
            self._t_vel = time.time()

    def stop(self):
        with self._lock:
            self.v = 0.0
            self.w = 0.0
            self.vy = 0.0

    def reset(self, x=0.0, y=0.0, yaw=0.0):
        with self._lock:
            self.x, self.y, self.yaw = float(x), float(y), float(yaw)
            self.v = self.w = 0.0
            self.vy = 0.0
            self.track = [(float(x), float(y))]

    def step(self, dt):
        """积分一步。速度 0.5 s 没刷新就自动衰减到 0（模拟真机 0.5 s 超时停）。"""
        with self._lock:
            if time.time() - self._t_vel > 0.5:
                self.v = 0.0
                self.w = 0.0
                self.vy = 0.0
            self.yaw = math.atan2(math.sin(self.yaw + self.w * dt),
                                  math.cos(self.yaw + self.w * dt))
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            # 机体系 (v 前, vy 左) → 世界系
            self.x += (self.v * c - self.vy * s) * dt
            self.y += (self.v * s + self.vy * c) * dt
            if not self.track or math.hypot(self.x - self.track[-1][0],
                                            self.y - self.track[-1][1]) > 0.03:
                self.track.append((self.x, self.y))
                if len(self.track) > 4000:
                    self.track = self.track[::2]

    # ---------------- 模拟雷达 ----------------
    def cloud_body(self, rng=None):
        """从当前位姿向房间做 360° 射线求交，返回机体系点云 (N,3)。

        向量化：所有射线一起按格步进（旧版是 360 条 × 最多 120 步的 Python 循环，
        实测 ~13 ms/帧，且占 GIL 拖慢界面）。
        """
        rng = rng or np.random.default_rng(7)
        x, y, yaw = self.pose()
        occ = self._occ.occ
        n = self._occ.n
        res = self._occ.res
        org = self._occ.origin
        a = self.angles
        wang = yaw + a
        ux, uy = np.cos(wang), np.sin(wang)
        max_steps = int(self.scan_range / res)
        ks = np.arange(3, max_steps + 1, dtype=np.float64)
        d = ks[:, None] * res                                   # (K,1)
        ix = ((x + ux[None, :] * d - org) / res).astype(np.int32)
        iy = ((y + uy[None, :] * d - org) / res).astype(np.int32)
        inb = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
        occ_v = np.zeros_like(inb)
        occ_v[inb] = occ[iy[inb], ix[inb]] > 0
        # 每条射线第一个被占据的步；没有命中的 -1（越界后的步已不在 occ_v 里）
        first = np.where(occ_v.any(axis=0), occ_v.argmax(axis=0), -1)
        hit_idx = np.nonzero(first >= 0)[0]
        if len(hit_idx) == 0:
            return np.zeros((0, 3), np.float32)
        hit_k = first[hit_idx]
        hit = ks[hit_k] * res + rng.uniform(-0.02, 0.02, len(hit_idx))
        z = rng.uniform(-0.35, 0.75, len(hit_idx)).astype(np.float32)
        bx = hit * np.cos(a[hit_idx])
        by = hit * np.sin(a[hit_idx])
        return np.stack([bx, by, z], axis=1).astype(np.float32)
