# -*- coding: utf-8 -*-
"""L3 导航底层 · 占据栅格地图

为什么用它
----------
自动接待需要"从 A 走到 B"，就必须有地图。里程计会漂，但**局部几米的相对
位置是准的**，所以用"里程计+点云"建图在单间/走廊场景足够。

栅格
----
· 分辨率 0.05 m（20 格/米），一间 10×10 m 的房子 = 200×200 = 4 万格，很轻
· 值域：0 = 未知，100 = 占据，中间为通行代价（越小越好走）
· 用 **log-odds 累加**，避免单帧噪声把某格永久标死
· 膨胀：把障碍向外扩 `inflation` 米，让规划自动远离墙（机器人半径 + 余量）

关键参数（按 G1 实测）
---------------------
· 机器人半径约 0.25 m（肩宽），加上摆动余量取 0.30 m
· 所以 inflation 默认 0.30 m，即 6 格
"""
from __future__ import annotations

import math
import threading

import numpy as np

OCC = 100          # 确定占据
FREE = 0           # 空闲
UNKNOWN = -1       # 未知


class GridMap:
    """以 (0,0) 为中心的滑动栅格地图。"""

    def __init__(self, res: float = 0.05, size_x: float = 12.0, size_y: float = 12.0,
                 inflation: float = 0.30):
        self.res = float(res)
        self.nx = int(size_x / res) | 1      # 奇数，保证有中心格
        self.ny = int(size_y / res) | 1
        self.inflation = float(inflation)

        self._lock = threading.RLock()
        # log-odds：0 = 完全未知
        self.logodds = np.zeros((self.ny, self.nx), dtype=np.float32)
        self._dirty = True
        self._cost = None                    # 缓存膨胀后的代价图
        self._cost_version = 0
        self._version = 0

        # 统计
        self.n_updates = 0

    # ---------------- 坐标换算 ----------------
    def world_to_idx(self, x, y):
        ix = int(math.floor(x / self.res)) + self.nx // 2
        iy = int(math.floor(y / self.res)) + self.ny // 2
        return ix, iy

    def idx_to_world(self, ix, iy):
        x = (ix - self.nx // 2 + 0.5) * self.res
        y = (iy - self.ny // 2 + 0.5) * self.res
        return x, y

    def in_bounds(self, ix, iy):
        return 0 <= ix < self.nx and 0 <= iy < self.ny

    # ---------------- 写入 ----------------
    def integrate(self, cloud_world, hit_gain: float = 0.85, clamp: float = 4.0):
        """把世界系点云累加进地图。

        hit_gain 是每次"看到障碍"的 log-odds 增量。太小地图标不上，
        太大一帧噪声就把格子标死。0.85 配合 clamp ±4 大约要 5 次才到确定占据。
        """
        if cloud_world is None or len(cloud_world) == 0:
            return 0
        P = cloud_world
        ix = np.floor(P[:, 0] / self.res).astype(np.int32) + self.nx // 2
        iy = np.floor(P[:, 1] / self.res).astype(np.int32) + self.ny // 2
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        if not ok.any():
            return 0
        ix, iy = ix[ok], iy[ok]
        with self._lock:
            np.add.at(self.logodds, (iy, ix), hit_gain)
            np.clip(self.logodds, -clamp, clamp, out=self.logodds)
            self.n_updates += 1
            self._dirty = True
            self._version += 1
            return len(ix)

    def carve_free(self, origin_xy, cloud_world, max_range: float = 4.5,
                   min_range: float = 0.40, every_n: int = 2,
                   clear_margin: float = 0.20):
        """沿射线的"打空"操作 —— 让地图能区分「墙」和「没看过」。

        ★ 这一步是必须的。只做 integrate 的话，地图里 100% 是"占据"，
          A* 会认为到处都是墙，根本规划不出路径。

        ★ 但打空方式很讲究。旧实现用 `t = k/n` 把射线均分成 n 段，
          导致近处射线稀疏、远处射线密集，图上出现放射状楔形条纹。
          现在改成**按固定步长沿射线前进**（DDA 近似），
          每条射线打出的格子密度一致，图就干净了。

        origin_xy     : 机器人当前世界坐标 (x, y)
        cloud_world   : 世界系点云（本轮观测，已去地面/吊架）
        max_range     : 超过这个距离不用于打空（噪声大）
        min_range     : 太近的不打空（自身反射）
        every_n       : 每 N 条射线打空一条，控制计算量
        clear_margin  : 障碍点前留多少米不打空（障碍本身由 integrate 负责）
        """
        if cloud_world is None or len(cloud_world) == 0:
            return 0

        P = cloud_world
        dx = P[:, 0] - origin_xy[0]
        dy = P[:, 1] - origin_xy[1]
        rr = np.hypot(dx, dy)
        sel = (rr > min_range) & (rr < max_range)
        if not sel.any():
            return 0
        P = P[sel][::max(1, every_n)]
        rr = rr[sel][::max(1, every_n)]

        step = self.res               # 一格一步，密度均匀
        ox, oy = float(origin_xy[0]), float(origin_xy[1])
        carved = 0

        with self._lock:
            los = self.logodds
            nx, ny = self.nx, self.ny
            hx, hy = nx // 2, ny // 2
            res = self.res

            for p, r in zip(P, rr):
                n_steps = int((r - clear_margin) / step)
                if n_steps < 1:
                    continue
                ux = (p[0] - ox) / max(1e-6, r)
                uy = (p[1] - oy) / max(1e-6, r)
                for k in range(1, n_steps + 1):
                    d = k * step
                    ix = int(math.floor((ox + ux * d) / res)) + hx
                    iy = int(math.floor((oy + uy * d) / res)) + hy
                    if not (0 <= ix < nx and 0 <= iy < ny):
                        break
                    # 只把"非强占据"的格子标空，避免把已确认的墙擦掉
                    if los[iy, ix] < 0.5:
                        los[iy, ix] -= 0.30
                        carved += 1
            np.clip(los, -4.0, 4.0, out=los)
            self._dirty = True
            self._version += 1
        return carved

    def clear_rays_free(self, origin_xy, cloud_world, max_range: float = 4.5,
                        min_range: float = 0.35, n_rays: int = None,
                        clear_margin: float = 0.15):
        """★ 全向打空：补上 `carve_free` 覆盖不到的空旷方向。

        为什么必须单独有这一步
        ----------------------
        `carve_free` 的射线是**由障碍点生成**的 —— 每根射线指向一个障碍点，
        打到的空地只到那个障碍前面。所以在**没有障碍的方向**（比如远处只有
        空气），一根射线都不会生成，那块扇形永远是"未知"（灰）。
        而 AStar(allow_unknown=False) 把未知当墙，结果机器人只能在那几块
        "恰好有障碍"的白色扇形里活动 —— 放射状楔形条纹就是这么来的。

        为什么"每方向取最远命中距离"是错的（我先踩了这个坑）
        --------------------------------------------------
        本机是**吊架状态**，头顶 2 m 处有横梁，点云里 63% 的点来自吊架，
        而且每个角度都有、但都只有 ~2 m 远。于是"该方向最远命中 = 2 m"，
        打空只打到 2 m，远处 2~4.5 m 全是灰 —— 反而是加了一层更细的条纹。

        正确做法：**撒固定长度的射线**，长度取 `max_range`，
        但只对"该方向确实没被高密度障碍挡住"的扇区打。判据用
        **障碍带点云**的角覆盖率，而不是全高度点云 —— 障碍带里
        只有真正的墙/家具，吊架不在里面。

        n_rays : 默认 None = 按 max_range 自动算，保证远端相邻射线的弧长
                 < 1 格。手动指定也行，但不建议 —— 这个数不是"越多越好"，
                 而是"必须够密"，漏了就出灰缝条纹：
                 实测 4 m 处，120 根 → 93% 是灰缝；720 根 → 18%；
                 1440 根（0.25°）→ 6%。弧长 = 2π·R/N，要 < res。
        """
        if cloud_world is None or len(cloud_world) == 0:
            return 0
        P = cloud_world
        ox, oy = float(origin_xy[0]), float(origin_xy[1])
        dx = P[:, 0] - ox
        dy = P[:, 1] - oy
        rr = np.hypot(dx, dy)
        sel = (rr > min_range) & (rr < max_range)
        if not sel.any():
            return 0
        rr = rr[sel]
        ang = np.arctan2(dy[sel], dx[sel])

        # ★ 自适应射线数：远端弧长必须小于一格，否则射线之间就是灰缝。
        #   N·res ≥ 2π·max_range  →  N ≥ 2π·max_range/res
        if n_rays is None:
            n_rays = int(math.ceil(2.0 * math.pi * max_range / max(1e-6, self.res)))
        nb = max(8, int(n_rays))
        edges = np.linspace(-math.pi, math.pi, nb + 1)
        idx = np.clip(np.digitize(ang, edges) - 1, 0, nb - 1)
        # 每个扇区里最近的那个障碍有多远 —— 射线最多只能打到它前面
        near = np.full(nb, float(max_range), dtype=np.float64)
        np.minimum.at(near, idx, rr)

        step = self.res
        carved = 0
        with self._lock:
            los = self.logodds
            nx, ny = self.nx, self.ny
            hx, hy = nx // 2, ny // 2
            res = self.res
            for b in range(nb):
                rmax = near[b]
                if rmax <= min_range:
                    continue
                a = 0.5 * (edges[b] + edges[b + 1])
                ux, uy = math.cos(a), math.sin(a)
                n_steps = int((rmax - clear_margin) / step)
                if n_steps < 1:
                    continue
                for k in range(1, n_steps + 1):
                    d = k * step
                    ix = int(math.floor((ox + ux * d) / res)) + hx
                    iy = int(math.floor((oy + uy * d) / res)) + hy
                    if not (0 <= ix < nx and 0 <= iy < ny):
                        break
                    if los[iy, ix] < 0.5:      # 不擦掉已确认的墙
                        los[iy, ix] -= 0.22
                        carved += 1
            np.clip(los, -4.0, 4.0, out=los)
            self._dirty = True
            self._version += 1
        return carved

    # ---------------- 读取 ----------------
    def occupancy(self):
        """返回 (ny, nx) uint8：100=占据, 0=空闲, 128=未知。"""
        with self._lock:
            out = np.full_like(self.logodds, 128, dtype=np.uint8)
            out[self.logodds > 0.8] = OCC
            out[self.logodds < -0.4] = FREE
            return out

    def cost_grid(self):
        """膨胀后的通行代价图：0=不可走，越大越远离障碍。"""
        with self._lock:
            if not self._dirty and self._cost is not None:
                return self._cost
            occ = (self.logodds > 0.8)
            var = self.logodds < -0.4
            cost = np.full(self.logodds.shape, 255, dtype=np.uint8)
            cost[var] = 1
            cost[occ] = 0
            # 简单欧氏膨胀（用距离变换近似）
            from scipy import ndimage  # noqa: PLC0415
            valid = np.ones_like(occ)
            # 到最近障碍的距离（以格为单位）
            dist = ndimage.distance_transform_edt(cost > 0)
            inflate_cells = self.inflation / self.res
            cost = np.clip((dist / max(1e-6, inflate_cells)) * 200, 1, 200).astype(np.uint8)
            cost[dist <= inflate_cells] = 0
            cost[occ] = 0
            self._cost = cost
            self._dirty = False
            return cost

    def version(self):
        with self._lock:
            return self._version

    def stats(self):
        occ = self.occupancy()
        return dict(known=int((occ != 128).sum()),
                    occ=int((occ == OCC).sum()),
                    free=int((occ == FREE).sum()),
                    updates=self.n_updates)

    # ---------------- 存档 ----------------
    def to_png_bytes(self):
        """导出地图为 PNG（便于前端显示）。"""
        import cv2  # noqa: PLC0415
        occ = self.occupancy()
        img = np.full(occ.shape, 128, dtype=np.uint8)
        img[occ == FREE] = 254
        img[occ == OCC] = 0
        ok, buf = cv2.imencode(".png", img)
        return buf.tobytes() if ok else b""

    def to_array(self):
        return self.occupancy()