# -*- coding: utf-8 -*-
"""占据栅格 + 路径规划（完全自包含，不依赖 scipy/nav 包）

栅格约定
    · 以机器人开机位置为原点 (0,0)，res=0.05 m
    · 值：0 未知 / 1 空闲 / 2 占据
    · 建图：点云高度带 [z_lo, z_hi] 落在格子里 -> 占据；从原点沿射线打空 -> 空闲
    · 膨胀：对占据格做距离变换，< inflate 的格子不可走
    · 规划：A* 8 邻域（不切角），视线拉直 + 轻度平滑
"""
from __future__ import annotations

import heapq
import math
import threading

import numpy as np

UNKNOWN = 0
FREE = 1
OCC = 2


def _bresenham(x0, y0, x1, y1, max_pts=4000):
    pts = []
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    x, y = x0, y0
    while True:
        pts.append((x, y))
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy
        if len(pts) > max_pts:
            break
    return pts


class GridMap:
    def __init__(self, res=0.05, size_m=24.0, inflate=0.32):
        self.res = float(res)
        self.size_m = float(size_m)
        self.n = int(round(size_m / res))
        self.half = self.n // 2
        self.origin = -self.half * res          # 世界坐标 -> 格子
        self.inflate = float(inflate)
        self.occ = np.zeros((self.n, self.n), np.uint8)     # 1=占据
        self.free = np.zeros((self.n, self.n), np.uint8)    # 1=空闲
        # ★ 2026-12-28 占据置信计数（治「人走过留下的点永不清掉、障碍越扫越多」）：
        #   · 本帧命中某格 → conf += OCC_GAIN（上限 OCC_CAP，静态墙会饱和）
        #   · 本帧射线穿过某格（= 看到那里现在是空的）→ conf -= OCC_FREE
        #     conf 归零 → 该格从占据解除、变空闲（人走开后原地自动清掉）
        #   · 本帧同时被命中的格**不减**（斜墙格既被点云打中、又被相邻方向射线穿过，
        #     若同帧先加后减会被自己清零 → 墙被误清；用 _cur_hit 排除）
        self.conf = np.zeros((self.n, self.n), np.int16)
        self._cur_hit = np.zeros((self.n, self.n), bool)   # 本帧命中的格
        self.last_carved = np.zeros((self.n, self.n), bool)  # 本帧射线穿过的格
        self._cost = None
        self._cost_inflate = None
        self._version = 0

        # ★ 2026-12-28 固定障碍 vs 移动障碍（用户强调「一定注意」）：
        #   · static_occ/static_free = 保存好的「固定场景地图」（加载后一直有效、
        #     **永远不会被实时射线打空**）；static_occ=None 表示没加载场景（旧行为）。
        #   · moving = 移动障碍热度 [0,1]：实时点云命中「不在固定场景里」的格子
        #     （人 / 临时摆放物）→ 热度置 1，随后逐帧衰减；人走开 + 射线打空后
        #     占据格自己清掉、热度也归零。
        #   · 规划/代价图仍只看 occ（= 固定 ∪ 实时），所以人和固定墙都避。
        self.static_occ = None      # bool (n,n) 或 None
        self.static_free = None     # bool (n,n) 或 None
        self.moving = np.zeros((self.n, self.n), np.float32)
        self.moving_ver = 0
        self.scene_name = ""
        self._lk = threading.RLock()   # 场景层/移动层的并发保护（建图线程 vs 界面载入场景）

    # ---------------- 坐标 ----------------
    def w2c(self, x, y):
        ix = int(math.floor((x - self.origin) / self.res))
        iy = int(math.floor((y - self.origin) / self.res))
        return ix, iy

    def c2w(self, ix, iy):
        return (ix + 0.5) * self.res + self.origin, (iy + 0.5) * self.res + self.origin

    def in_bounds(self, ix, iy):
        return 0 <= ix < self.n and 0 <= iy < self.n

    # ---------------- 建图 ----------------
    OCC_GAIN = 3          # 本帧命中：占据置信 +3（2 帧即可成占据，人/薄物也抓得住）
    OCC_FREE = 3          # 本帧射线穿过：置信 -3（人走开后原地被反复打空 → 约 1 s 自动清掉）
    OCC_CAP = 9           # 置信上限（静态墙饱和在 9；约 9 帧连续命中才再次达到上限）
    OCC_GAIN_ONCE = 6     # robot_xy=None（离线一次性点云）：一次给到 6，无衰减

    def clear(self):
        with self._lk:
            if self.static_occ is not None:
                self.occ = np.where(self.static_occ, 1, 0).astype(np.uint8)
                self.free = np.where(self.static_free, 1, 0).astype(np.uint8)
                self.conf.fill(0)
                self.conf[self.static_occ] = self.OCC_CAP
            else:
                self.occ.fill(0)
                self.free.fill(0)
                self.conf.fill(0)
            self.moving.fill(0.0)
            self._cur_hit.fill(False)
            self.last_carved.fill(False)
            self._cost = None
            self._cost_inflate = None
            self._version += 1
            self.moving_ver += 1

    def clear_scene(self):
        """卸掉固定场景地图，回到「实时点云自己长地图」的旧行为。"""
        with self._lk:
            self.static_occ = None
            self.static_free = None
            self.scene_name = ""
            self.moving.fill(0.0)
            self.occ.fill(0)
            self.free.fill(0)
            self.conf.fill(0)
            self._cur_hit.fill(False)
            self.last_carved.fill(False)
            self._cost = None
            self._version += 1
            self.moving_ver += 1

    # ---------------- 固定场景层 / 移动障碍层 ----------------
    def load_static(self, occ, free, name=""):
        """装入固定场景（固定障碍）。occ/free 为 (n,n) bool/uint8。

        加载后：固定占据立刻写入 occ（conf=OCC_CAP，不衰减），固定空闲写入 free；
        实时点云后续只增补「场景外的移动障碍」，绝不会把固定障碍打空。
        """
        occ = np.asarray(occ).astype(bool)
        free = np.asarray(free).astype(bool)
        if occ.shape != (self.n, self.n) or free.shape != (self.n, self.n):
            raise ValueError(f"场景尺寸 {occ.shape} 与当前地图 {self.n}x{self.n} 不一致")
        with self._lk:
            self.static_occ = occ.copy()
            self.static_free = free.copy()
            self.scene_name = str(name or "")
            self.occ = np.where(self.static_occ, 1, 0).astype(np.uint8)
            self.free = np.where(self.static_free, 1, 0).astype(np.uint8)
            self.conf.fill(0)
            self.conf[self.static_occ] = self.OCC_CAP
            self.moving.fill(0.0)
            self._cur_hit.fill(False)
            self.last_carved.fill(False)
            self._cost = None
            self._version += 1
            self.moving_ver += 1

    def static_layers(self):
        """建图模式「保存场景」用：返回 (occ_bool, free_bool) 的固定层。

        已加载场景时返回 static_occ / static_free；没加载场景（纯实时建图）→
        当前 occ/free 就是场景。
        """
        with self._lk:
            if self.static_occ is not None:
                return self.static_occ.copy(), self.static_free.copy()
            return (self.occ == 1).copy(), (self.free == 1).copy()

    def reset_moving(self):
        """清空移动障碍层（移动障碍只用于当前避障，不写入场景/路线）。"""
        with self._lk:
            self.moving.fill(0.0)
            self.moving_ver += 1

    def clear_moving(self, mask=None):
        """清掉移动障碍格；mask 为 None 时清全部（只清非固定占据的移动格）。"""
        with self._lk:
            sel = self.moving > 0
            if mask is not None:
                sel &= mask
            if not sel.any():
                return 0
            n_clear = int(sel.sum())
            self.moving[sel] = 0.0
            rem = (sel & (~self.static_occ)) if self.static_occ is not None else sel
            if rem.any():
                self.occ[rem] = 0
                self.free[rem] = 1
                self.conf[rem] = 0
                self._cost = None
                self._version += 1
            self.moving_ver += 1
            return n_clear

    def integrate(self, xyz_world, z_lo=-0.6, z_hi=1.1, max_range=12.0,
                  robot_xy=None):
        """把世界系点云插入地图（带占据置信衰减）。

        robot_xy=None 时只标占据（离线一次性点云，不衰减、不打空）。
        给了 robot_xy 时：
          1) 本帧命中的格 → conf = min(CAP, conf+GAIN)，occ=1
          2) 从机器人向每个方位最近障碍「之前」的格子打射线：
             这些格等于「本帧明确看到它是空的」→ conf = max(0, conf-FREE)
             conf 归零 → occ=0（被移走的障碍/走过的人自动清掉）
        """
        with self._lk:
            return self._integrate_locked(xyz_world, z_lo, z_hi, max_range, robot_xy)

    def _integrate_locked(self, xyz_world, z_lo=-0.6, z_hi=1.1, max_range=12.0,
                          robot_xy=None):
        P = xyz_world
        if len(P) == 0:
            return 0
        z = P[:, 2]
        m = (z >= z_lo) & (z <= z_hi)
        P = P[m]
        if len(P) == 0:
            return 0
        # 距离从「机器人位置」量（旧代码用世界原点，机器人一离开原点 near 剖面
        # 就全错、打空范围跟着偏掉；2026-12-26 修）
        ox, oy = (float(robot_xy[0]), float(robot_xy[1])) if robot_xy is not None else (0.0, 0.0)
        r = np.hypot(P[:, 0] - ox, P[:, 1] - oy)
        keep = (r > 0.25) & (r < max_range)
        P, r = P[keep], r[keep]
        if len(P) == 0:
            return 0
        ix = np.floor((P[:, 0] - self.origin) / self.res).astype(np.int32)
        iy = np.floor((P[:, 1] - self.origin) / self.res).astype(np.int32)
        ok = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        ix, iy, P, r = ix[ok], iy[ok], P[ok], r[ok]
        if len(ix) == 0:
            return 0

        if robot_xy is None:
            # 离线一次性点云：直接标占据，不衰减
            self.occ[iy, ix] = 1
            self.conf[iy, ix] = np.maximum(self.conf[iy, ix], self.OCC_GAIN_ONCE)
            self._cost = None
            self._version += 1
            return int(len(ix))

        # 1) 本帧命中：位置去重后加置信（同一格这帧打中很多点只算一次）
        flat_hit = np.unique(iy.astype(np.int64) * self.n + ix.astype(np.int64))
        hy, hx = np.divmod(flat_hit, self.n)
        self._cur_hit.fill(False)
        self._cur_hit[hy, hx] = True
        add = self.conf[hy, hx] + self.OCC_GAIN
        self.conf[hy, hx] = np.minimum(add, self.OCC_CAP).astype(np.int16)
        self.occ[hy, hx] = 1

        # ★ 移动障碍判定：本帧命中的格「不在固定场景的占据里」→ 移动障碍热度置 1
        #   （固定场景里本来就是墙的格不变，永远算固定障碍）
        if self.static_occ is not None:
            mv_hit = ~self.static_occ[hy, hx]
            if mv_hit.any():
                self.moving[hy[mv_hit], hx[mv_hit]] = 1.0
        else:
            mv_hit = None

        # 2) 打空（用本帧命中之前的旧占据算 near 剖面，避免新命中把自己挡掉）
        ang = np.arctan2(P[:, 1] - oy, P[:, 0] - ox)
        nb = 720
        bins = np.floor((ang + math.pi) / (2 * math.pi) * nb).astype(np.int32)
        bins = np.clip(bins, 0, nb - 1)
        near = np.full(nb, float(max_range), np.float32)
        np.minimum.at(near, bins, r.astype(np.float32))
        self._carve_fast(ox, oy, near)

        # 3) 被穿过的格：置信衰减，归零 → 取消占据
        #    ★ 固定场景的占据格**不衰减**（它是地图，不是这一帧的观测）
        carved = self.last_carved & (~self._cur_hit)
        if carved.any():
            dec = self.conf[carved] - self.OCC_FREE
            dec = np.maximum(dec, 0).astype(np.int16)
            self.conf[carved] = dec
            gone = carved & (self.conf <= 0)
            if self.static_occ is not None:
                gone &= ~self.static_occ
            if gone.any():
                self.occ[gone] = 0
                self.free[gone] = 1
                self.moving[gone] = 0.0

        # 4) 移动障碍热度衰减：每帧 ×0.90，低于 0.05 归零；被射线打空、且不是本帧
        #    命中的格也直接归零（人走开了）。只影响 moving 层，不影响 occ。
        if self.static_occ is not None:
            mv = self.moving
            mv *= 0.90
            if carved.any():
                # 被打空的格（= 看到那里是空的）移动热度也归零
                mv[carved & (~self._cur_hit)] = 0.0
            mv[mv < 0.05] = 0.0
            self.moving_ver += 1

        self._cost = None
        self._version += 1
        return int(len(flat_hit))

    def _carve_fast(self, ox, oy, near):
        """向量化打空：按「方向 × 步长」批量算格子并统一置空闲。

        （旧版 720×2 条射线 × 最多 200 步的 Python 双层循环，实测每帧 ~116 ms，
         且一直占着 GIL，把界面主线程卡到 60~170 ms；这里全 numpy，~5 ms。）
        同一方向的 cos/sin 只算一次；格索引去重后再写入（~20 万步里重复格很多）。
        同时记录 last_carved（本帧射线穿过的格）供置信衰减用。
        """
        step = self.res
        n = self.n
        o = self.origin
        nb = len(near)
        rmax = near.astype(np.float64) - 0.15
        valid = np.where(rmax > 0.35)[0]
        self.last_carved.fill(False)
        if len(valid) == 0:
            return
        far = valid[rmax[valid] > 2.0]
        base = -math.pi + (valid + 0.5) / nb * 2 * math.pi
        A = base
        R = rmax[valid]
        if len(far):
            A = np.concatenate([A, -math.pi + (far + 0.5 + 0.5) / nb * 2 * math.pi])
            R = np.concatenate([R, rmax[far]])
        ca = np.cos(A)[:, None]
        sa = np.sin(A)[:, None]
        kmax = int(max(1, math.ceil(float(R.max()) / step)))
        k = np.arange(1, kmax + 1, dtype=np.float64)[None, :]   # (1,K)
        d = k * step
        mask = d <= R[:, None]
        ii, kk = np.nonzero(mask)
        if len(ii) == 0:
            return
        dd = d[0, kk]
        ix = ((ox + ca[ii, 0] * dd - o) / step).astype(np.int32)
        iy = ((oy + sa[ii, 0] * dd - o) / step).astype(np.int32)
        ok = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
        if not ok.any():
            return
        flat = np.unique(iy[ok].astype(np.int64) * n + ix[ok].astype(np.int64))
        uy, ux = np.divmod(flat, n)
        self.last_carved[uy, ux] = True
        fr = self.occ[uy, ux] == 0
        if fr.any():
            self.free[uy[fr], ux[fr]] = 1

    # ---------------- 代价图 ----------------
    def cost_grid(self):
        """返回 (n,n) uint8：0=不可走，1..200 为通行代价（越近障碍越大）。
        膨胀用 cv2.distanceTransform（存在则用，没有就纯 numpy 迭代）。"""
        with self._lk:
            if self._cost is not None and self._cost_inflate == self.inflate:
                return self._cost
            occ = self.occ.astype(bool)
            free = self.free.astype(bool)
            dist = self._dist_to_occ(occ)
            infl = self.inflate / self.res
            cost = np.zeros((self.n, self.n), np.uint8)
            # 可走：空闲且距障碍 > inflate；未知不当作可走（但可在参数里放开）
            walkable = free & (dist > infl)
            c = np.clip((dist / max(1e-6, infl)) * 200.0, 1, 200).astype(np.uint8)
            cost[walkable] = c[walkable]
            cost[occ] = 0
            self._cost = cost
            self._cost_inflate = self.inflate
            return cost

    def _dist_to_occ(self, occ):
        n = self.n
        if not occ.any():
            return np.full((n, n), 1e6, np.float32)
        try:
            import cv2
            src = np.where(occ, 0, 255).astype(np.uint8)
            d = cv2.distanceTransform(src, cv2.DIST_L2, 5).astype(np.float32)
            return d
        except Exception:
            pass
        # 纯 numpy 两遍近似（3-4 距离，够用）
        INF = 1e6
        d = np.where(occ, 0.0, INF).astype(np.float32)
        a = math.sqrt(2)
        for y in range(n):
            for x in range(n):
                v = d[y, x]
                if x > 0:
                    v = min(v, d[y, x - 1] + 1)
                if y > 0:
                    v = min(v, d[y - 1, x] + 1)
                    if x > 0:
                        v = min(v, d[y - 1, x - 1] + a)
                    if x < n - 1:
                        v = min(v, d[y - 1, x + 1] + a)
                d[y, x] = v
        for y in range(n - 1, -1, -1):
            for x in range(n - 1, -1, -1):
                v = d[y, x]
                if x < n - 1:
                    v = min(v, d[y, x + 1] + 1)
                if y < n - 1:
                    v = min(v, d[y + 1, x] + 1)
                    if x > 0:
                        v = min(v, d[y + 1, x - 1] + a)
                    if x < n - 1:
                        v = min(v, d[y + 1, x + 1] + a)
                d[y, x] = v
        return d

    def nearest_walkable(self, ix, iy, radius=30):
        c = self.cost_grid()
        if self.in_bounds(ix, iy) and c[iy, ix] > 0:
            return ix, iy
        best = None
        for r in range(1, radius + 1):
            for dx in range(-r, r + 1):
                for dy in (-r, r):
                    ax, ay = ix + dx, iy + dy
                    if self.in_bounds(ax, ay) and c[ay, ax] > 0:
                        d2 = dx * dx + dy * dy
                        if best is None or d2 < best[0]:
                            best = (d2, ax, ay)
            for dy in range(-r + 1, r):
                for dx in (-r, r):
                    ax, ay = ix + dx, iy + dy
                    if self.in_bounds(ax, ay) and c[ay, ax] > 0:
                        d2 = dx * dx + dy * dy
                        if best is None or d2 < best[0]:
                            best = (d2, ax, ay)
            if best:
                return best[1], best[2]
        return None, None

    # ---------------- 规划 ----------------
    #: 规划器可调参数（单一来源；runner 不动它们，测试/调参从这里改）
    PLAN_HUG_R = 0.22        # 进度走廊基础半径（米）——失败时自动按 1.6× 放大重试
    PLAN_CHUNK_M = 0.80      # 每段进度走廊的长度（米）
    PLAN_HUG_W = 4.0         # 带内「离引导线距离」的代价权重（二次）
    PLAN_COMFORT_W = 1.2     # 贴膨胀区边缘的舒适度代价权重
    PLAN_SAFE_CLR = 0.12     # 引导线修复：可接受的最小余量（离膨胀边界，米）
    PLAN_WANT_CLR = 0.16     # 代价场里「贴边惩罚」目标余量（米）
    PLAN_RING_W = 8.0        # 余量不足的惩罚权重（二次，clr<WANT_CLR 时生效）
    PLAN_HARD_CLR = 0.12     # 走廊带内强制余量（米）；失败逐级放宽（×0.5/×0.25/0）

    @staticmethod
    def _rdp(pts, eps):
        """Ramer-Douglas-Peucker 折线抽稀（保留形状，去冗余点）。"""
        if len(pts) <= 2 or eps <= 0:
            return list(pts)
        x0, y0 = pts[0]
        x1, y1 = pts[-1]
        dx, dy = x1 - x0, y1 - y0
        L = math.hypot(dx, dy)
        imax, dmax = 0, 0.0
        for i in range(1, len(pts) - 1):
            px, py = pts[i]
            d = (math.hypot(px - x0, py - y0) if L < 1e-9
                 else abs(dy * (px - x0) - dx * (py - y0)) / L)
            if d > dmax:
                dmax, imax = d, i
        if dmax > eps:
            return GridMap._rdp(pts[:imax + 1], eps)[:-1] + GridMap._rdp(pts[imax:], eps)
        return [pts[0], pts[-1]]

    @staticmethod
    def _sample_poly(pts, step=0.05):
        """折线按弧长等距采样 → [(x, y, s)]，s 为累计弧长。"""
        out = [(float(pts[0][0]), float(pts[0][1]), 0.0)]
        s = 0.0
        for i in range(len(pts) - 1):
            x0, y0 = float(pts[i][0]), float(pts[i][1])
            x1, y1 = float(pts[i + 1][0]), float(pts[i + 1][1])
            seg = math.hypot(x1 - x0, y1 - y0)
            if seg < 1e-9:
                continue
            k = max(1, int(math.ceil(seg / step)))
            for j in range(1, k + 1):
                t = j / k
                out.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, s + seg * t))
            s += seg
        return out

    def _dist_field(self, pts_xy):
        """到折线（或单点）的距离场（米，float32 (n,n)）；无 cv2 返回 None。"""
        n, res, org = self.n, self.res, self.origin
        mask = np.ones((n, n), np.uint8)
        for (x0, y0), (x1, y1) in zip(pts_xy[:-1], pts_xy[1:]):
            L = math.hypot(x1 - x0, y1 - y0)
            k = max(1, int(math.ceil(L / (res * 0.5))))
            t = np.linspace(0.0, 1.0, k + 1)
            xs = ((x0 + (x1 - x0) * t - org) / res).astype(np.int32)
            ys = ((y0 + (y1 - y0) * t - org) / res).astype(np.int32)
            ok = (xs >= 0) & (xs < n) & (ys >= 0) & (ys < n)
            mask[ys[ok], xs[ok]] = 0
        if len(pts_xy) == 1:
            xs = int((pts_xy[0][0] - org) / res)
            ys = int((pts_xy[0][1] - org) / res)
            if 0 <= xs < n and 0 <= ys < n:
                mask[ys, xs] = 0
        try:
            import cv2
            return cv2.distanceTransform(mask, cv2.DIST_L2, 5).astype(np.float32) * res
        except Exception:
            return None

    def _astar_cells(self, base, allowed, T, sx, sy, gx, gy, max_expand=200000):
        """A* 8 邻域（不切角/不斜穿角）。allowed(y,x) 为可走掩码，T(y,x) 为通行倍率。
        返回世界坐标点列（格中心，首尾为格中心）或 None。"""
        n = self.n
        if not (allowed[sy, sx] and allowed[gy, gx]):
            return None
        si = sy * n + sx
        gi = gy * n + gx

        def h(ix, iy):
            dx = abs(ix - gx)
            dy = abs(iy - gy)
            return (dx + dy) + (1.4142 - 2.0) * min(dx, dy)

        gc = {si: 0.0}
        came = {}
        closed = bytearray(n * n)
        pq = [(h(sx, sy) * 1.15, 0.0, si)]
        exp = 0
        while pq:
            f, g, cur = heapq.heappop(pq)
            if closed[cur]:
                continue
            closed[cur] = 1
            exp += 1
            if exp > max_expand:
                return None
            if cur == gi:
                path = []
                while cur != si:
                    path.append(cur)
                    cur = came[cur]
                path.append(si)
                path.reverse()
                return [self.c2w(i % n, i // n) for i in path]
            cy, cx = divmod(cur, n)
            for dx, dy, st in ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                               (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142),
                               (-1, -1, 1.4142)):
                ax, ay = cx + dx, cy + dy
                if ax < 0 or ay < 0 or ax >= n or ay >= n or not allowed[ay, ax]:
                    continue
                if dx and dy and (not allowed[cy, ax] or not allowed[ay, cx]):
                    continue
                ni = ay * n + ax
                if closed[ni]:
                    continue
                ng = g + st * float(T[ay, ax])
                if ng < gc.get(ni, 1e18):
                    gc[ni] = ng
                    came[ni] = cur
                    heapq.heappush(pq, (ng + h(ax, ay) * 1.15, ng, ni))
        return None

    def _base_layers(self, allow_unknown):
        """(base 可通行代价 float32, cvis 可见性 bool) —— unknown 可放行(40)，但不穿透膨胀带。"""
        with self._lk:
            cost = self.cost_grid()
            base = cost.astype(np.float32)
            if allow_unknown:
                occ = self.occ.astype(bool)
                free = self.free.astype(bool)
                dist = self._dist_to_occ(occ)
                infl = self.inflate / self.res
                unk = (~free) & (~occ) & (dist > infl)
                base[unk & (cost == 0)] = 40.0
            return base, base > 0

    def _comfort_layer(self, base, comfort_w):
        """通行倍率 T0：未知区惩罚 + 贴膨胀区舒适度。"""
        dist = self._dist_to_occ(self.occ.astype(bool))
        infl = self.inflate / self.res
        comfort = np.clip((dist - infl) / max(1.0, 0.45 / self.res), 0.0, 1.0)
        T0 = (1.0 + np.clip((200.0 - base) / 200.0, 0.0, 1.0) * 3.0
              + (1.0 - comfort) * float(comfort_w))
        return T0.astype(np.float32)

    def _line_ok(self, p0, p1, mask):
        """线段是否全程在 mask 内（按 res/2 稠密采样，避免 bresenham 漏掉角格）。"""
        ix0, iy0 = self.w2c(*p0)
        ix1, iy1 = self.w2c(*p1)
        if not (self.in_bounds(ix0, iy0) and self.in_bounds(ix1, iy1)):
            return False
        m = mask.astype(bool) if mask is not None else None
        if m is not None and (not m[iy0, ix0] or not m[iy1, ix1]):
            return False
        L = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        k = max(1, int(math.ceil(L / (self.res * 0.5))))
        for i in range(1, k):
            t = i / k
            x = p0[0] + (p1[0] - p0[0]) * t
            y = p0[1] + (p1[1] - p0[1]) * t
            ix, iy = self.w2c(x, y)
            if not self.in_bounds(ix, iy) or (m is not None and not m[iy, ix]):
                return False
        return True

    def _simplify_in(self, pts, mask):
        """带内贪心视线拉直（只在 mask 内可见才连，不退化成全局最短路）。"""
        if len(pts) <= 2:
            return list(pts)
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self._line_ok(pts[i], pts[j], mask):
                j -= 1
            out.append(pts[j])
            i = j
        return out

    def plan(self, start_xy, goal_xy, allow_unknown=False, max_expand=600000,
             route_xy=None):
        """规划：返回 (pts_world, err)。

        · route_xy 为空/单点 → 普通 A*（8 邻域不切角）+ refine_path（拉直/重采样/弹性带）。
        · route_xy 有 ≥2 点（用户画的引导线）→ plan_along：**贴合画线的通用算法**。
        """
        if start_xy is None or goal_xy is None:
            return None, "起点或终点为空"
        if route_xy is not None and len(route_xy) >= 2:
            return self.plan_along(start_xy, goal_xy, route_xy,
                                   allow_unknown=allow_unknown, max_expand=max_expand)
        base, cvis = self._base_layers(allow_unknown)
        sx, sy = self.w2c(*start_xy)
        gx, gy = self.w2c(*goal_xy)
        if not (self.in_bounds(sx, sy) and self.in_bounds(gx, gy)):
            return None, "起点或终点超出地图范围"
        sx, sy = self.nearest_walkable(sx, sy)
        gx, gy = self.nearest_walkable(gx, gy)
        if sx is None:
            return None, "起点周围没有可通行格"
        if gx is None:
            return None, "终点周围没有可通行格（可能点在障碍里）"
        if (sx, sy) == (gx, gy):
            return [tuple(start_xy), tuple(goal_xy)], None
        T = self._comfort_layer(base, 1.8)
        raw = self._astar_cells(base, cvis, T, sx, sy, gx, gy, max_expand)
        if raw is None:
            return None, "无可行路径（起点和终点可能被障碍隔开）"
        pts = [tuple(p) for p in raw]
        pts[0] = tuple(start_xy)
        pts = self.refine_path(pts, cvis)
        end_xy = pts[-1]
        if math.hypot(end_xy[0] - goal_xy[0], end_xy[1] - goal_xy[1]) <= 0.05:
            pts[-1] = tuple(goal_xy)
        return pts, None

    def _clr_field(self):
        """余量场（米）：格中心到「膨胀边界」的距离，>0 为膨胀区外可通行空间。"""
        dist = self._dist_to_occ(self.occ.astype(bool))
        return ((dist - self.inflate / self.res) * self.res).astype(np.float32)

    def _ring_cost(self, base, clr, comfort_w, want_clr=None, ring_w=None):
        """通行倍率 T0 = 未知区惩罚 + 舒适度 + 贴边(余量不足)惩罚。"""
        want = float(self.PLAN_WANT_CLR if want_clr is None else want_clr)
        rw = float(self.PLAN_RING_W if ring_w is None else ring_w)
        comfort = np.clip((clr + self.inflate) / 0.45 - self.inflate / 0.45, 0.0, 1.0)
        comfort = np.clip(clr / 0.45, 0.0, 1.0)
        ring = np.clip(1.0 - clr / max(0.05, want), 0.0, 1.0)
        T0 = (1.0 + np.clip((200.0 - base) / 200.0, 0.0, 1.0) * 3.0
              + (1.0 - comfort) * float(comfort_w) + ring ** 2 * rw)
        return T0.astype(np.float32)

    def _repair_guide(self, guide, base, cvis, clr, safe_clr=None, want_clr=None):
        """把画线修成「可行性引导线」：保留画线形状与进度顺序，只把穿障/贴障的
        连续段用 A*（余量代价 T）在留余量可行域内绕过去（安全域绕不通退回可走域）。

        返回 (new_guide, nrep)；nrep = 修复的坏段数（0 表示画线本身全程有余量，原样返回）。
        """
        safe_clr = float(self.PLAN_SAFE_CLR if safe_clr is None else safe_clr)
        want_clr = float(self.PLAN_WANT_CLR if want_clr is None else want_clr)
        n, res, org = self.n, self.res, self.origin
        safe = cvis & (clr >= safe_clr)
        T = self._ring_cost(base, clr, self.PLAN_COMFORT_W, want_clr, self.PLAN_RING_W)

        S = self._sample_poly(guide, 0.05)
        P = [(float(x), float(y)) for x, y, _s in S]
        if len(P) < 2:
            return P, 0

        def in_mask(p, mask):
            ix, iy = self.w2c(*p)
            return 0 <= ix < n and 0 <= iy < n and bool(mask[iy, ix])

        ok = [in_mask(p, safe) for p in P]
        if all(ok):
            # 不抽稀！保留原画线折线（RDP 会把画线的折角改成更短的弦，破坏贴合）
            return P, 0

        def snap(pt, mask, r=0.35):
            if in_mask(pt, mask):
                return pt
            q = self._nearest_in(mask, pt, max_r=r)
            return q if q is not None else None

        out = []
        nrep = 0
        i = 0
        while i < len(P):
            if ok[i]:
                out.append(P[i])
                i += 1
                continue
            j = i
            while j < len(P) and not ok[j]:
                j += 1
            if not out:
                out.append(P[0])
                i = j
                continue
            a = out[-1]
            b = P[j] if j < len(P) else P[-1]
            fixed = False
            for mask in (safe, cvis):
                sa = snap(a, mask)
                sb = snap(b, mask)
                if sa is None or sb is None:
                    continue
                ax, ay = self.w2c(*sa)
                bx, by = self.w2c(*sb)
                raw = self._astar_cells(base, mask, T, ax, ay, bx, by, 500000)
                if raw is None:
                    continue
                seg = [(float(q[0]), float(q[1])) for q in raw]
                if not in_mask(a, mask) and len(seg) > 2:
                    seg = seg[1:]
                if not in_mask(b, mask) and len(seg) > 2:
                    seg = seg[:-1]
                for q in seg:
                    if math.hypot(q[0] - out[-1][0], q[1] - out[-1][1]) > 0.04:
                        out.append(q)
                nrep += 1
                fixed = True
                break
            if not fixed:
                if math.hypot(b[0] - out[-1][0], b[1] - out[-1][1]) > 0.04:
                    out.append(b)
            i = j
        return out, nrep

    def plan_along(self, start_xy, goal_xy, route_xy, allow_unknown=True,
                   max_expand=200000, R=None, chunk_m=None, hw=None, comfort_w=None,
                   safe_clr=None, hard_clr=None):
        """★ 贴合用户画线的通用规划：先贴合，再在贴合前提下取最短 + 平滑。

        为什么不是「全局 A* + 走廊惩罚」：用户画线常回折/绕圈，全局 A* 只求总代价最小，
        画线中间走过的路会被直接跨过去（拉成全局最短路），贴合度崩坏。

        算法（修引导线 + 分段进度走廊 + 带内拉直 + 进度约束弹性带）：
          0. 余量场 clr = 格到膨胀边界的距离（米）；代价倍率 T0 含「贴边惩罚」
             ring = clip(1 - clr / want_clr, 0, 1)，余量越不足走它越贵。
          1. 引导折线 = 起点 → 画线各点 → 终点（只去重复点，**不抽稀**）。
          2. 修引导线：画线按 0.05 m 采样，标出「可走且余量 >= safe_clr(0.12 m)」的点；
             连续的坏段（穿障/贴障）两端之间用 A*（代价 T0）在留余量域内绕行修好；
             留余量域绕不通 → 退回可走域（allow_unknown 时未知格可用）再绕。
             全程有余量的画线原样保留（贴合度不受影响）。
          3. 按弧长每 chunk_m(0.8 m) 切「进度段」，逐段 A*，只允许走「本段引导线 ±R」带内：
               · 带内代价 T = T0 + hw * (dch / R)^2  → 离线越远越贵，贴着画线走
               · 带内还要求余量 >= hard_clr(0.12 m)；找不到就逐级放宽（×0.5、×0.25、0）
                 并 R ×1.6 放大重试 → 尽量不贴着障碍走
               · 到段尾的连线仍回到画线，因此不会跳过任何一段进度（不抄近道、不丢回折）
               · 全部重试失败 → 兜底：全图 A*（仍带 dch 惩罚）
          4. 每段带内做视线拉直（只在带内可见才连）+ 各段拼接。
          5. 进度约束弹性带：0.10 m 重采样后，每个内点向两邻点中点靠拢，但只允许在
             「该点对应画线进度处的走廊半径（按段自适应放大）×1.2」内移动、两侧可见，
             且**余量不得变差**（新格余量 >= min(原点余量, hard_clr*0.8)）→ 平滑不会把线
             重新拉回障碍边上。
          6. 兜底修复：末端若落在不可走格，吸附最近可走格；保证 0 个不可走点。

        「通用」体现在：不依赖具体场景/画线形状；R 与地图 res/inflate 同量纲并自适应放大；
        chunk 按弧长均分（回折、窄通道、S 弯、圆弧、起点终点不在画线上都成立）。
        """
        if start_xy is None or goal_xy is None:
            return None, "起点或终点为空"
        route = [(float(q[0]), float(q[1])) for q in route_xy]
        R0 = float(self.PLAN_HUG_R if R is None else R)
        cm = float(self.PLAN_CHUNK_M if chunk_m is None else chunk_m)
        hw = float(self.PLAN_HUG_W if hw is None else hw)
        cw = float(self.PLAN_COMFORT_W if comfort_w is None else comfort_w)
        hatch = float(self.PLAN_HARD_CLR if hard_clr is None else hard_clr)
        base, cvis = self._base_layers(allow_unknown)
        clr = self._clr_field()
        T0 = self._ring_cost(base, clr, cw)
        n, res, org = self.n, self.res, self.origin

        sx, sy = self.w2c(*start_xy)
        gx, gy = self.w2c(*goal_xy)
        if not (self.in_bounds(sx, sy) and self.in_bounds(gx, gy)):
            return None, "起点或终点超出地图范围"
        sx2, sy2 = self.nearest_walkable(sx, sy)
        gx2, gy2 = self.nearest_walkable(gx, gy)
        if sx2 is None:
            return None, "起点周围没有可通行格"
        if gx2 is None:
            return None, "终点周围没有可通行格（可能点在障碍里）"

        # 1) 引导折线（起点 → 画线 → 终点；只去重复点，不抽稀）
        guide = [(float(start_xy[0]), float(start_xy[1]))]
        for q in route:
            if math.hypot(q[0] - guide[-1][0], q[1] - guide[-1][1]) > 0.08:
                guide.append(q)
        gq = (float(goal_xy[0]), float(goal_xy[1]))
        if math.hypot(gq[0] - guide[-1][0], gq[1] - guide[-1][1]) > 0.08:
            guide.append(gq)

        # 2) 修引导线（穿障/贴障段绕行，保留画线进度顺序）
        raw_guide = list(guide)
        guide, _nrep = self._repair_guide(guide, base, cvis, clr, safe_clr, self.PLAN_WANT_CLR)
        safe_c = float(self.PLAN_SAFE_CLR if safe_clr is None else safe_clr)
        if _nrep == 0 and len(raw_guide) >= 2:
            safe_mask = cvis & (clr >= safe_c)
            cand = resample_path(raw_guide, 0.10)
            if len(cand) >= 2 and all(
                self._line_ok(cand[i], cand[i + 1], safe_mask)
                for i in range(len(cand) - 1)
            ):
                return cand, None
        G = self._sample_poly(guide, 0.05)
        L = G[-1][2]
        if L < 1e-6:
            return [tuple(start_xy), tuple(goal_xy)], None
        gs = np.array([[g[0], g[1], g[2]] for g in G], dtype=np.float64)
        nb = max(1, int(math.ceil(L / max(0.2, cm))))
        bounds = [L * i / nb for i in range(nb + 1)]
        margin = max(0.30, 0.8 * R0)
        Rprof = np.full(len(G), R0, np.float32)

        full = []
        cur = (float(start_xy[0]), float(start_xy[1]))
        for j in range(nb):
            s0, s1 = bounds[j], bounds[j + 1]
            sub = [(x, y) for (x, y, s) in G if (s0 - margin) <= s <= (s1 + margin)]
            if len(sub) < 2:
                sub = [(x, y) for (x, y, s) in G if abs(s - 0.5 * (s0 + s1)) <= max(0.2, R0)]
            dch = self._dist_field(sub)
            if dch is None:
                # 没有 cv2：不做带约束，退化为全图 A*
                return self.plan_simple(start_xy, goal_xy, allow_unknown, max_expand)
            if j == nb - 1:
                tgt = gq
            else:
                k = int(np.argmin(np.abs(gs[:, 2] - s1)))
                tgt = (float(gs[k, 0]), float(gs[k, 1]))
            Rj = R0
            seg_raw = None
            seg = None
            for _try in range(8):
                hc = hatch * (1.0 if _try < 3 else (0.5 if _try < 5 else (0.25 if _try < 6 else 0.0)))
                allowed = cvis & (dch <= Rj) & (clr >= hc)
                t2 = tgt
                tx, ty = self.w2c(*t2)
                if not (self.in_bounds(tx, ty) and allowed[ty, tx]):
                    nt = self._nearest_in(allowed, t2, max_r=Rj + 0.3)
                    if nt is None:
                        Rj *= 1.6
                        continue
                    t2 = nt
                c2 = cur
                cx_, cy_ = self.w2c(*c2)
                if not (self.in_bounds(cx_, cy_) and allowed[cy_, cx_]):
                    nc = self._nearest_in(allowed, c2, max_r=Rj + 0.3)
                    if nc is not None:
                        c2 = nc
                allowed2 = allowed.copy()
                cx_, cy_ = self.w2c(*c2)
                if self.in_bounds(cx_, cy_):
                    allowed2[cy_, cx_] = True
                gx_, gy_ = self.w2c(*t2)
                if not allowed2[gy_, gx_]:
                    allowed2[gy_, gx_] = True
                T = T0 + hw * np.clip(dch / max(1e-3, Rj), 0.0, 1.0) ** 2
                seg_raw = self._astar_cells(base, allowed2, T, cx_, cy_, gx_, gy_, max_expand)
                if seg_raw is not None:
                    seg = self._simplify_in(seg_raw, allowed2)
                    break
                Rj *= 1.6
            if seg is None:
                # 兜底：本段不限带（全图 A*，仍按 dch 惩罚 → 尽量贴着画线绕）
                cc = self.w2c(*cur)
                tt = self.w2c(*tgt)
                if not (self.in_bounds(*cc) and self.in_bounds(*tt)):
                    return None, "本段起点或终点超出地图范围"
                T = T0 + hw * np.clip(dch / max(1e-3, Rj), 0.0, 1.0) ** 2
                seg_raw = self._astar_cells(base, cvis, T, cc[0], cc[1], tt[0], tt[1], max_expand)
                if seg_raw is None:
                    sc = self.nearest_walkable(cc[0], cc[1])
                    tc = self.nearest_walkable(tt[0], tt[1])
                    if sc[0] is not None and tc[0] is not None:
                        seg_raw = self._astar_cells(base, cvis, T, sc[0], sc[1], tc[0], tc[1], max_expand)
                if seg_raw is None:
                    return None, "无可行路径（起点和终点可能被障碍隔开）"
                seg = self._simplify_in(seg_raw, cvis)
                Rj = 99.0
            cur = (float(seg_raw[-1][0]), float(seg_raw[-1][1]))
            lo_s, hi_s = max(0.0, s0 - margin), min(L, s1 + margin)
            sel = (gs[:, 2] >= lo_s) & (gs[:, 2] <= hi_s)
            Rprof[sel] = np.maximum(Rprof[sel], min(Rj, 5.0))
            if full and len(seg) > 1:
                full.extend(seg[1:])
            else:
                full = list(seg)
        if not full:
            return None, "无可行路径"
        full[0] = (float(start_xy[0]), float(start_xy[1]))
        full[-1] = (float(full[-1][0]), float(full[-1][1]))

        # 4) 进度约束弹性带（+0.10 m 重采样）；余量不得变差
        Q = np.array(resample_path(full, 0.10), dtype=float)
        if len(Q) > 2:
            d2 = (Q[:, 0:1] - gs[None, :, 0]) ** 2 + (Q[:, 1:2] - gs[None, :, 1]) ** 2
            idx = np.argmin(d2, axis=1)
            idx = np.maximum.accumulate(idx)
            for _ in range(25):
                moved = False
                for i in range(1, len(Q) - 1):
                    mx = 0.5 * (Q[i - 1, 0] + Q[i + 1, 0])
                    my = 0.5 * (Q[i - 1, 1] + Q[i + 1, 1])
                    nx = Q[i, 0] + 0.5 * (mx - Q[i, 0])
                    ny = Q[i, 1] + 0.5 * (my - Q[i, 1])
                    if abs(nx - Q[i, 0]) + abs(ny - Q[i, 1]) < 1e-4:
                        continue
                    ix = int((nx - org) / res)
                    iy = int((ny - org) / res)
                    if not (0 <= ix < n and 0 <= iy < n) or not cvis[iy, ix]:
                        continue
                    iox = int((Q[i, 0] - org) / res)
                    ioy = int((Q[i, 1] - org) / res)
                    if float(clr[iy, ix]) < min(float(clr[ioy, iox]), hatch * 0.8):
                        continue
                    gi = int(idx[i])
                    ral = 0.12 if float(Rprof[gi]) <= R0 + 1e-6 else (float(Rprof[gi]) * 1.1 + 0.05)
                    gx_, gy_ = float(gs[gi, 0]), float(gs[gi, 1])
                    if (nx - gx_) ** 2 + (ny - gy_) ** 2 > ral * ral:
                        continue
                    q = (float(nx), float(ny))
                    if not (self._line_ok((float(Q[i - 1, 0]), float(Q[i - 1, 1])), q, cvis)
                            and self._line_ok(q, (float(Q[i + 1, 0]), float(Q[i + 1, 1])), cvis)):
                        continue
                    Q[i] = q
                    moved = True
                if not moved:
                    break
        out = resample_path([tuple(p) for p in Q], 0.10)
        out[0] = (float(start_xy[0]), float(start_xy[1]))
        # 5) 兜底修复：确保所有点可走
        out = self._fix_bad(out, cvis)
        igx, igy = self.w2c(*gq)
        if math.hypot(out[-1][0] - goal_xy[0], out[-1][1] - goal_xy[1]) <= 0.05:
            out[-1] = (float(goal_xy[0]), float(goal_xy[1]))
        elif (self.in_bounds(igx, igy) and cvis[igy, igx]
              and float(clr[igy, igx]) >= min(hatch, 0.02)):
            out[-1] = (float(gq[0]), float(gq[1]))
        elif math.hypot(out[-1][0] - gq[0], out[-1][1] - gq[1]) > 0.06:
            ib = self.w2c(*out[-1])
            if not cvis[ib[1], ib[0]]:
                nb2 = self.nearest_walkable(ib[0], ib[1])
                if nb2[0] is not None:
                    out[-1] = self.c2w(nb2[0], nb2[1])
        return out, None

    def _nearest_in(self, mask, pt, max_r=3.0):
        """在 mask 内找离 pt 最近的格中心（超 max_r 返回 None）。"""
        n, res, org = self.n, self.res, self.origin
        ix = int((pt[0] - org) / res)
        iy = int((pt[1] - org) / res)
        if 0 <= ix < n and 0 <= iy < n and mask[iy, ix]:
            return (float(pt[0]), float(pt[1]))
        ys, xs = np.nonzero(mask)
        if len(xs) == 0:
            return None
        wx = (xs + 0.5) * res + org
        wy = (ys + 0.5) * res + org
        d2 = (wx - pt[0]) ** 2 + (wy - pt[1]) ** 2
        i = int(np.argmin(d2))
        if math.sqrt(float(d2[i])) > max_r:
            return None
        return float(wx[i]), float(wy[i])

    def _fix_bad(self, pts, cvis):
        """保证点列全部落在 cvis 内：落界外的点吸附到最近可走格，仍不可行则删掉。"""
        out = []
        for q in pts:
            ix, iy = self.w2c(*q)
            if self.in_bounds(ix, iy) and cvis[iy, ix]:
                out.append((float(q[0]), float(q[1])))
                continue
            nb = self.nearest_walkable(ix, iy)
            if nb[0] is not None:
                out.append(self.c2w(nb[0], nb[1]))
        if len(out) >= 2:
            return out
        return list(pts)

    def plan_simple(self, start_xy, goal_xy, allow_unknown=True, max_expand=600000):
        """不带画线的普通 A*（无 cv2 时的兜底）。"""
        base, cvis = self._base_layers(allow_unknown)
        T = self._comfort_layer(base, 1.8)
        sx, sy = self.w2c(*start_xy)
        gx, gy = self.w2c(*goal_xy)
        sx, sy = self.nearest_walkable(sx, sy)
        gx, gy = self.nearest_walkable(gx, gy)
        if sx is None or gx is None:
            return None, "起点或终点周围没有可通行格"
        raw = self._astar_cells(base, cvis, T, sx, sy, gx, gy, max_expand)
        if raw is None:
            return None, "无可行路径（起点和终点可能被障碍隔开）"
        pts = [tuple(p) for p in raw]
        pts[0] = tuple(start_xy)
        pts = self.refine_path(pts, cvis)
        return pts, None

    def _route_dist_field(self, route_xy):
        """到折线的距离场（兼容旧接口）。"""
        return self._dist_field([(float(p[0]), float(p[1])) for p in route_xy])

    def refine_path(self, pts, cost=None, step=0.10, iters=30):
        """把栅格折线修成可跟随的光滑曲线（不穿障碍 / 不切进膨胀区）。

        1) 视线拉直（_simplify）：去掉栅格台阶
        2) 按 step 重采样：纯追踪前视点 / DWA 贴线需要均匀点列
        3) 弹性带平滑：每个内点向两邻点中点靠拢一半（Jacobi），仅当新点可走
           且左右两段视线可见才接受 —— 越拉越顺，遇到障碍自动「绷住」不穿过
        """
        if cost is None:
            cost = self.cost_grid()
        pts = list(pts or [])
        if len(pts) < 2:
            return pts
        if len(pts) > 2:
            pts = self._simplify(pts, cost)
        Q = np.array(resample_path(pts, step), dtype=float)
        if len(Q) <= 2:
            return [tuple(p) for p in Q]
        n, res, org = self.n, self.res, self.origin
        for _ in range(int(iters)):
            P = Q.copy()
            moved = False
            for i in range(1, len(P) - 1):
                mx = 0.5 * (P[i - 1, 0] + P[i + 1, 0])
                my = 0.5 * (P[i - 1, 1] + P[i + 1, 1])
                nx = P[i, 0] + 0.5 * (mx - P[i, 0])
                ny = P[i, 1] + 0.5 * (my - P[i, 1])
                if abs(nx - P[i, 0]) + abs(ny - P[i, 1]) < 1e-4:
                    continue
                ix = int((nx - org) / res)
                iy = int((ny - org) / res)
                if not (0 <= ix < n and 0 <= iy < n) or cost[iy, ix] == 0:
                    continue
                q = (float(nx), float(ny))
                if not (self._visible((float(P[i - 1, 0]), float(P[i - 1, 1])), q, cost)
                        and self._visible(q, (float(P[i + 1, 0]), float(P[i + 1, 1])), cost)):
                    continue
                Q[i] = q
                moved = True
            if not moved:
                break
        return [tuple(p) for p in Q]

    def _visible(self, p0, p1, cost):
        ix0, iy0 = self.w2c(*p0)
        ix1, iy1 = self.w2c(*p1)
        for ix, iy in _bresenham(ix0, iy0, ix1, iy1):
            if not self.in_bounds(ix, iy):
                return False
            if cost[iy, ix] == 0:
                return False
        return True

    def _simplify(self, pts, cost):
        if len(pts) <= 2:
            return pts
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self._visible(pts[i], pts[j], cost):
                j -= 1
            out.append(pts[j])
            i = j
        return out

    def _smooth(self, pts, cost, iters=2):
        if len(pts) <= 2:
            return pts
        P = np.array(pts, dtype=float)
        for _ in range(iters):
            Q = P.copy()
            Q[1:-1] = (P[:-2] + 2 * P[1:-1] + P[2:]) / 4.0
            for k in range(1, len(Q) - 1):
                if (not self._visible(tuple(Q[k - 1]), tuple(Q[k]), cost)
                        or not self._visible(tuple(Q[k]), tuple(Q[k + 1]), cost)):
                    Q[k] = P[k]
            P = Q
        return [tuple(p) for p in P]


def path_length(pts):
    if not pts or len(pts) < 2:
        return 0.0
    return float(sum(math.hypot(pts[i + 1][0] - pts[i][0],
                                pts[i + 1][1] - pts[i][1])
                     for i in range(len(pts) - 1)))


def resample_path(pts, step=0.10):
    """把折线按 step 等距重采样（拐角仍保留，便于纯追踪沿拐角走、DWA 贴线）。

    保留首尾点；每段按 ceil(len/step) 等分。A* 简化后常只剩 2~3 个拐点，
    重采样后 path_i 才能连续前进、前视点才能落在真实路径上。
    """
    if not pts or len(pts) < 2:
        return list(pts or [])
    out = [tuple(pts[0])]
    step = max(0.02, float(step))
    for i in range(len(pts) - 1):
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        seg = math.hypot(x1 - x0, y1 - y0)
        if seg < 1e-9:
            continue
        n = max(1, int(math.ceil(seg / step)))
        for k in range(1, n + 1):
            t = k / n
            out.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
    return out
