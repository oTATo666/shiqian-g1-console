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
import time

import numpy as np

OCC = 100          # 确定占据
FREE = 0           # 空闲
UNKNOWN = -1       # 未知


def _edt_pure_numpy(mask_free: np.ndarray, max_cells: int = 24) -> np.ndarray:
    """无 OpenCV/SciPy 时的纯 numpy 近似欧氏距离变换（用于极端精简环境兜底）。"""
    h, w = mask_free.shape
    inf = float(max_cells + 2)
    dist = np.where(mask_free, inf, 0.0).astype(np.float32)
    # 两遍 8 邻域倒角近似（Chamfer 1 / sqrt(2)）
    d1, d2 = 1.0, 1.4142135
    for y in range(h):
        row = dist[y]
        if y > 0:
            prev = dist[y - 1]
            row[:] = np.minimum(row, prev + d1)
            row[1:] = np.minimum(row[1:], prev[:-1] + d2)
            row[:-1] = np.minimum(row[:-1], prev[1:] + d2)
        for x in range(1, w):
            v = row[x - 1] + d1
            if v < row[x]:
                row[x] = v
    for y in range(h - 1, -1, -1):
        row = dist[y]
        if y + 1 < h:
            nxt = dist[y + 1]
            row[:] = np.minimum(row, nxt + d1)
            row[1:] = np.minimum(row[1:], nxt[:-1] + d2)
            row[:-1] = np.minimum(row[:-1], nxt[1:] + d2)
        for x in range(w - 2, -1, -1):
            v = row[x + 1] + d1
            if v < row[x]:
                row[x] = v
    return dist


def _distance_transform(mask_free: np.ndarray) -> np.ndarray:
    """优先 OpenCV distanceTransform（零 SciPy 依赖），降级 SciPy，再降级纯 numpy。"""
    try:
        import cv2  # noqa: PLC0415
        src = np.where(mask_free, 255, 0).astype(np.uint8)
        return cv2.distanceTransform(src, cv2.DIST_L2, 5)
    except Exception:  # noqa: BLE001
        pass
    try:
        from scipy import ndimage  # noqa: PLC0415
        return ndimage.distance_transform_edt(mask_free).astype(np.float32)
    except Exception:  # noqa: BLE001
        return _edt_pure_numpy(mask_free)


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
        # 动态障碍时间衰减：记录最近命中时间戳与累积命中次数（区分长期静墙 vs 短暂行人）
        self.last_hit_ts = np.zeros((self.ny, self.nx), dtype=np.float64)
        self.hit_count = np.zeros((self.ny, self.nx), dtype=np.uint16)
        # 静态禁行区（Keep-out Zone：玻璃墙/展台/人工禁区）
        self._keepout_zones = []
        self._keepout_mask = np.zeros((self.ny, self.nx), dtype=bool)

        self._dirty = True
        self._cost = None                    # 缓存膨胀后的代价图
        self._cost_version = 0
        self._version = 0

        # 统计
        self.n_updates = 0
        self.n_decays = 0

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
    def integrate(self, cloud_world, hit_gain: float = 0.85, clamp: float = 4.0, now: float = None):
        """把世界系点云累加进地图，同时记录命中时间戳与命中计数以支持动态障碍衰减。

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
        ts = float(now if now is not None else time.time())
        with self._lock:
            np.add.at(self.logodds, (iy, ix), hit_gain)
            np.clip(self.logodds, -clamp, clamp, out=self.logodds)
            self.last_hit_ts[iy, ix] = ts
            # 同一帧内一个格子只计 1 次命中，防止单帧密点把行人误标成静态墙
            uniq_iy, uniq_ix = np.unique(np.stack([iy, ix], axis=1), axis=0).T
            self.hit_count[uniq_iy, uniq_ix] = np.minimum(
                65000, self.hit_count[uniq_iy, uniq_ix].astype(np.int32) + 1
            ).astype(np.uint16)
            self.n_updates += 1
            self._dirty = True
            self._version += 1
            return len(ix)

    def decay_dynamic(self, now: float = None, ttl: float = 4.0,
                      rate: float = 0.65, static_hits_thresh: int = 12) -> int:
        """衰减超时的动态障碍（清幽灵墙/行人残影），保留已确认的静态墙与禁行区。

        - 只有 `hit_count < static_hits_thresh` 且超过 `ttl` 秒未再被命中的占据格会衰减；
        - 衰减到 <= 0 后清回轻微空闲（-0.5）并重置 hit_count，让 A* 能立即恢复通行。
        """
        ts = float(now if now is not None else time.time())
        with self._lock:
            stale = (
                (self.logodds > 0.2)
                & (self.last_hit_ts > 0.0)
                & ((ts - self.last_hit_ts) >= float(ttl))
                & (self.hit_count < int(static_hits_thresh))
                & (~self._keepout_mask)
            )
            n = int(stale.sum())
            if n == 0:
                return 0
            self.logodds[stale] -= float(rate)
            cleared = stale & (self.logodds <= 0.1)
            if cleared.any():
                self.logodds[cleared] = -0.5
                self.hit_count[cleared] = 0
            self.n_decays += 1
            self._dirty = True
            self._version += 1
            return n

    # ---------------- 禁行区（Keep-out Zone）与膨胀参数 ----------------
    def set_inflation(self, inflation: float) -> None:
        val = max(0.05, float(inflation))
        with self._lock:
            if abs(val - self.inflation) > 1e-6:
                self.inflation = val
                self._dirty = True
                self._version += 1

    def set_keepouts(self, zones: list) -> int:
        """批量设置禁行区列表。每项支持：
        - rect: {"type": "rect", "x0": float, "y0": float, "x1": float, "y1": float, "name": "..."}
        - poly: {"type": "poly", "points": [[x, y], ...], "name": "..."}
        """
        with self._lock:
            self._keepout_zones = [dict(z) for z in (zones or [])]
            self._rebuild_keepout_mask()
            return int(self._keepout_mask.sum())

    def add_keepout(self, zone: dict) -> int:
        with self._lock:
            self._keepout_zones.append(dict(zone))
            self._rebuild_keepout_mask()
            return int(self._keepout_mask.sum())

    def clear_keepouts(self) -> None:
        with self._lock:
            self._keepout_zones = []
            self._keepout_mask.fill(False)
            self._dirty = True
            self._version += 1

    def get_keepouts(self) -> list:
        with self._lock:
            return [dict(z) for z in self._keepout_zones]

    def _rebuild_keepout_mask(self) -> None:
        mask = np.zeros((self.ny, self.nx), dtype=bool)
        hx, hy = self.nx // 2, self.ny // 2
        xs_world = (np.arange(self.nx, dtype=np.float32) - hx + 0.5) * self.res
        ys_world = (np.arange(self.ny, dtype=np.float32) - hy + 0.5) * self.res
        for z in self._keepout_zones:
            ztype = str(z.get("type", "rect")).lower()
            if ztype == "rect":
                x0 = min(float(z.get("x0", 0.0)), float(z.get("x1", 0.0)))
                x1 = max(float(z.get("x0", 0.0)), float(z.get("x1", 0.0)))
                y0 = min(float(z.get("y0", 0.0)), float(z.get("y1", 0.0)))
                y1 = max(float(z.get("y0", 0.0)), float(z.get("y1", 0.0)))
                mx = (xs_world >= x0) & (xs_world <= x1)
                my = (ys_world >= y0) & (ys_world <= y1)
                mask[np.ix_(my, mx)] = True
            elif ztype == "poly":
                pts = z.get("points") or []
                if len(pts) >= 3:
                    poly = np.asarray(pts, dtype=np.float32)
                    px0, py0 = float(poly[:, 0].min()), float(poly[:, 1].min())
                    px1, py1 = float(poly[:, 0].max()), float(poly[:, 1].max())
                    ixs = np.where((xs_world >= px0) & (xs_world <= px1))[0]
                    iys = np.where((ys_world >= py0) & (ys_world <= py1))[0]
                    if len(ixs) and len(iys):
                        gx, gy = np.meshgrid(xs_world[ixs], ys_world[iys])
                        inside = np.zeros(gx.shape, dtype=bool)
                        n_v = len(poly)
                        j = n_v - 1
                        for i in range(n_v):
                            xi, yi = float(poly[i, 0]), float(poly[i, 1])
                            xj, yj = float(poly[j, 0]), float(poly[j, 1])
                            cond = ((yi > gy) != (yj > gy)) & (
                                gx < (xj - xi) * (gy - yi) / ((yj - yi) + 1e-12) + xi
                            )
                            inside ^= cond
                            j = i
                        mask[np.ix_(iys, ixs)] |= inside
        self._keepout_mask = mask
        self._dirty = True
        self._version += 1

    def in_keepout(self, x: float, y: float) -> bool:
        ix, iy = self.world_to_idx(x, y)
        if not self.in_bounds(ix, iy):
            return False
        with self._lock:
            return bool(self._keepout_mask[iy, ix])

    def carve_free(self, origin_xy, cloud_world, max_range: float = 4.5,
                   min_range: float = 0.40, every_n: int = 2,
                   clear_margin: float = 0.20):
        """向量化沿射线打空（< 3ms/帧，彻底消除纯 Python 双层循环 900ms 卡死看门狗的问题）。"""
        if cloud_world is None or len(cloud_world) == 0:
            return 0

        P = np.asarray(cloud_world, dtype=np.float32)
        ox, oy = float(origin_xy[0]), float(origin_xy[1])
        dx = P[:, 0] - ox
        dy = P[:, 1] - oy
        rr = np.hypot(dx, dy)
        sel = (rr > min_range) & (rr < max_range)
        if not sel.any():
            return 0
        P_sel = P[sel]
        rr_sel = rr[sel]
        # 最多均匀抽样 360 根射线（360° 每度 1 根，配合 clear_rays_free 已全覆盖）
        stride = max(int(every_n), len(P_sel) // 360, 1)
        P_sel = P_sel[::stride]
        rr_sel = rr_sel[::stride]

        step = float(self.res)
        rmax_arr = rr_sel - float(clear_margin)
        ok_r = rmax_arr >= step
        if not ok_r.any():
            return 0
        P_sel = P_sel[ok_r]
        rr_sel = rr_sel[ok_r]
        rmax_arr = rmax_arr[ok_r]

        ux = (P_sel[:, 0] - ox) / np.maximum(1e-6, rr_sel)
        uy = (P_sel[:, 1] - oy) / np.maximum(1e-6, rr_sel)
        max_steps = max(1, int(float(rmax_arr.max()) / step))
        ds = np.arange(1, max_steps + 1, dtype=np.float32) * step  # (S,)

        valid = ds[None, :] <= rmax_arr[:, None]
        xs = ox + ux[:, None] * ds[None, :]
        ys = oy + uy[:, None] * ds[None, :]

        with self._lock:
            los = self.logodds
            nx, ny = self.nx, self.ny
            hx, hy = nx // 2, ny // 2
            res = float(self.res)
            ix = np.floor(xs / res).astype(np.int32) + hx
            iy = np.floor(ys / res).astype(np.int32) + hy
            m = valid & (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
            if not m.any():
                return 0
            ix_v = ix[m]
            iy_v = iy[m]
            free_mask = los[iy_v, ix_v] < 0.5
            if not free_mask.any():
                return 0
            ix_u = ix_v[free_mask]
            iy_u = iy_v[free_mask]
            # 去重单帧打空，避免同一格子被重复减去多次
            flat = np.unique(iy_u * nx + ix_u)
            los.ravel()[flat] -= 0.30
            np.clip(los, -4.0, 4.0, out=los)
            self._dirty = True
            self._version += 1
            return int(len(flat))

    def clear_rays_free(self, origin_xy, cloud_world, max_range: float = 4.5,
                        min_range: float = 0.35, n_rays: int = None,
                        clear_margin: float = 0.15):
        """向量化全向打空（< 3ms/帧，保证无灰缝且绝不拖慢 20Hz 控制环）。"""
        if cloud_world is None or len(cloud_world) == 0:
            return 0
        P = np.asarray(cloud_world, dtype=np.float32)
        ox, oy = float(origin_xy[0]), float(origin_xy[1])
        dx = P[:, 0] - ox
        dy = P[:, 1] - oy
        rr = np.hypot(dx, dy)
        sel = (rr > min_range) & (rr < max_range)
        if not sel.any():
            return 0
        rr = rr[sel]
        ang = np.arctan2(dy[sel], dx[sel])

        if n_rays is None:
            n_rays = min(576, int(math.ceil(2.0 * math.pi * max_range / max(1e-6, self.res))))
        nb = max(8, int(n_rays))
        edges = np.linspace(-math.pi, math.pi, nb + 1, dtype=np.float32)
        idx = np.clip(np.digitize(ang, edges) - 1, 0, nb - 1)
        near = np.full(nb, float(max_range), dtype=np.float32)
        np.minimum.at(near, idx, rr)

        step = float(self.res)
        rmax_arr = near - float(clear_margin)
        ok_b = (near > min_range) & (rmax_arr >= step)
        if not ok_b.any():
            return 0
        mid_a = 0.5 * (edges[:-1] + edges[1:])
        mid_a = mid_a[ok_b]
        rmax_arr = rmax_arr[ok_b]

        ux = np.cos(mid_a)
        uy = np.sin(mid_a)
        max_steps = max(1, int(float(rmax_arr.max()) / step))
        ds = np.arange(1, max_steps + 1, dtype=np.float32) * step

        valid = ds[None, :] <= rmax_arr[:, None]
        xs = ox + ux[:, None] * ds[None, :]
        ys = oy + uy[:, None] * ds[None, :]

        with self._lock:
            los = self.logodds
            nx, ny = self.nx, self.ny
            hx, hy = nx // 2, ny // 2
            res = float(self.res)
            ix = np.floor(xs / res).astype(np.int32) + hx
            iy = np.floor(ys / res).astype(np.int32) + hy
            m = valid & (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
            if not m.any():
                return 0
            ix_v = ix[m]
            iy_v = iy[m]
            free_mask = los[iy_v, ix_v] < 0.5
            if not free_mask.any():
                return 0
            flat = np.unique(iy_v[free_mask] * nx + ix_v[free_mask])
            los.ravel()[flat] -= 0.22
            np.clip(los, -4.0, 4.0, out=los)
            self._dirty = True
            self._version += 1
            return int(len(flat))

    # ---------------- 读取 ----------------
    def occupancy(self):
        """返回 (ny, nx) uint8：100=占据（含禁行区）, 0=空闲, 128=未知。"""
        with self._lock:
            out = np.full_like(self.logodds, 128, dtype=np.uint8)
            out[self.logodds > 0.8] = OCC
            out[self.logodds < -0.4] = FREE
            if self._keepout_mask.any():
                out[self._keepout_mask] = OCC
            return out

    def cost_grid(self):
        """膨胀后的通行代价图：0=不可走（障碍/禁行区/膨胀带），越大越远离障碍。"""
        with self._lock:
            if not self._dirty and self._cost is not None:
                return self._cost
            occ = (self.logodds > 0.8) | self._keepout_mask
            if not occ.any():
                cost = np.full(self.logodds.shape, 200, dtype=np.uint8)
            else:
                dist = np.minimum(_distance_transform(~occ), 1000.0)
                inflate_cells = self.inflation / max(1e-6, self.res)
                cost = np.clip((dist / max(1e-6, inflate_cells)) * 200.0, 1, 200).astype(np.uint8)
                cost[dist <= inflate_cells] = 0
                cost[occ] = 0
            self._cost = cost
            self._dirty = False
            return cost

    def is_passable_world(self, x: float, y: float, allow_unknown: bool = False) -> bool:
        """检查世界坐标 (x, y) 是否可安全通行（未落入障碍、膨胀带、禁行区）。"""
        ix, iy = self.world_to_idx(x, y)
        if not self.in_bounds(ix, iy):
            return False
        with self._lock:
            if self._keepout_mask[iy, ix]:
                return False
            cost = self.cost_grid()
            if cost[iy, ix] == 0:
                return False
            if not allow_unknown and (-0.4 <= self.logodds[iy, ix] <= 0.8):
                return False
            return True

    def query_corridor_min_dist(self, pose, max_range: float = 2.5, half_width: float = 0.42):
        """正前盲區記憶補償：查詢機器人正前方矩形走廊內的已知障礙/禁行區最近距離與未知比例。

        返回 (min_dist_m_or_None, unknown_ratio)
        """
        x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
        c, s = math.cos(yaw), math.sin(yaw)
        step = max(self.res, 0.05)
        xs_body = np.arange(0.25, float(max_range) + 1e-6, step, dtype=np.float32)
        ys_body = np.arange(-float(half_width), float(half_width) + 1e-6, step, dtype=np.float32)
        if len(xs_body) == 0 or len(ys_body) == 0:
            return None, 0.0
        bx, by = np.meshgrid(xs_body, ys_body)
        wx = x + bx * c - by * s
        wy = y + bx * s + by * c
        ix = np.floor(wx / self.res).astype(np.int32) + self.nx // 2
        iy = np.floor(wy / self.res).astype(np.int32) + self.ny // 2
        valid = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        total = int(bx.size)
        if not valid.any():
            return None, 1.0
        with self._lock:
            lo = self.logodds[iy[valid], ix[valid]]
            ko = self._keepout_mask[iy[valid], ix[valid]]
        occ = (lo > 0.8) | ko
        unk = (~occ) & (lo >= -0.4)
        min_d = round(float(bx[valid][occ].min()), 3) if occ.any() else None
        unk_ratio = float(unk.sum() + (total - int(valid.sum()))) / max(1, total)
        return min_d, round(unk_ratio, 3)

    def version(self):
        with self._lock:
            return self._version

    def stats(self):
        occ = self.occupancy()
        with self._lock:
            n_ko_zones = len(self._keepout_zones)
            n_ko_cells = int(self._keepout_mask.sum())
            infl = self.inflation
            decays = self.n_decays
        return dict(known=int((occ != 128).sum()),
                    occ=int((occ == OCC).sum()),
                    free=int((occ == FREE).sum()),
                    updates=self.n_updates,
                    decays=decays,
                    inflation=round(infl, 3),
                    keepout_zones=n_ko_zones,
                    keepout_cells=n_ko_cells)

    # ---------------- 存档 ----------------
    def to_png_bytes(self):
        """导出地图为 PNG（含禁行区红色标记，便于前端显示）。"""
        import cv2  # noqa: PLC0415
        with self._lock:
            occ = self.occupancy()
            ko = self._keepout_mask.copy()
        img = np.full((occ.shape[0], occ.shape[1], 3), 128, dtype=np.uint8)
        img[occ == FREE] = (254, 254, 254)
        img[occ == OCC] = (0, 0, 0)
        if ko.any():
            img[ko] = (40, 40, 210)  # BGR 红色禁行区
        ok, buf = cv2.imencode(".png", img)
        return buf.tobytes() if ok else b""

    def to_array(self):
        return self.occupancy()