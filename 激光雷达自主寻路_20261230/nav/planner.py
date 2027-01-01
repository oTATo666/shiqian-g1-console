# -*- coding: utf-8 -*-
"""L3 导航底层 · A* 全局规划

为什么 A* 而不是 Dijkstra / RRT
-------------------------------
单间/走廊、地图只有几万格，A* 毫秒级返回，路径可复现，现场好调试。
RRT 有随机性，现场出问题没法复现。

路径后处理（这三步是必须的，否则机器人会走出"锯齿"）
----------------------------------------------------
1. **对角线不切角**：A* 允许 8 方向，但两个相邻障碍之间不能斜穿
2. **视线拉直**：用 Bresenham 检查两点可见就把中间点删掉 → 得到稀疏路点
3. **平滑**：对路点做一次 Chaikin 或简单移动平均，但不能穿墙
"""
from __future__ import annotations

import heapq
import math

import numpy as np

SQRT2 = math.sqrt(2.0)

# 8 邻域：(dx, dy, cost)
NEIGH = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
         (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2)]


def _line(ix0, iy0, ix1, iy1):
    """Bresenham 直线上的格点。"""
    pts = []
    dx = abs(ix1 - ix0)
    dy = abs(iy1 - iy0)
    sx = 1 if ix0 < ix1 else -1
    sy = 1 if iy0 < iy1 else -1
    err = dx - dy
    x, y = ix0, iy0
    while True:
        pts.append((x, y))
        if x == ix1 and y == iy1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy
        if len(pts) > 5000:
            break
    return pts


class AStar:
    """在 GridMap 的膨胀代价图上跑 A*。"""

    def __init__(self, gridmap, allow_unknown: bool = False,
                 heuristic_weight: float = 1.15):
        self.gm = gridmap
        self.allow_unknown = allow_unknown
        self.hw = heuristic_weight    # >1 更快但略不最优，1.15 是可接受折中

    # ---------------- 可通行判断 ----------------
    def _passable(self, ix, iy):
        if not self.gm.in_bounds(ix, iy):
            return False
        cost = self._cost
        return cost[iy, ix] > 0

    def _prep(self):
        self._cost = self.gm.cost_grid()
        self._occ = self.gm.occupancy()
        if self.allow_unknown:
            # 未知格当作可通行但代价高
            unk = (self._occ == 128)
            c = self._cost.copy()
            c[unk] = 30
            self._cost = c

    def plan(self, start_world, goal_world, max_expand: int = 220000):
        """返回世界系路点列表 [(x,y), ...]；失败返回 None。"""
        # ★ 入参判空。2026-12-11 事故：`_replan` 在"目标刚被 cancel 掉"的那一帧
        #   把 goal=None 传进来，`world_to_idx(*None)` 直接 TypeError，
        #   而主循环的 except 是"停机"语义 —— **一个空目标就把整台机器人废掉**。
        #   现场表现：机器人完全不动，导演每个点都"走不动"，但没有任何报错弹出来。
        if start_world is None or goal_world is None:
            return None, "起点或终点为空（目标可能已被取消）"
        self._prep()
        sx, sy = self.gm.world_to_idx(*start_world)
        gx, gy = self.gm.world_to_idx(*goal_world)

        if not self.gm.in_bounds(sx, sy):
            return None, "起点不在地图内"
        if not self.gm.in_bounds(gx, gy):
            return None, "终点不在地图内"

        # 起点/终点若被膨胀成不可走，就地找最近可走格
        sx, sy = self._nearest_free(sx, sy)
        gx, gy = self._nearest_free(gx, gy)
        if sx is None or gx is None:
            return None, "起点或终点周围没有可通行格"

        if (sx, sy) == (gx, gy):
            return [(start_world[0], start_world[1])], None

        nx, ny = self.gm.nx, self.gm.ny
        n = nx * ny
        start_i = sy * nx + sx
        goal_i = gy * nx + gx

        g_cost = {start_i: 0.0}
        came = {}
        closed = np.zeros(n, dtype=bool)

        def h(ix, iy):
            dx = abs(ix - gx)
            dy = abs(iy - gy)
            # octile 距离，和 8 邻域一致
            return (dx + dy) + (SQRT2 - 2) * min(dx, dy)

        pq = [(h(sx, sy) * self.hw, 0.0, start_i)]
        cost = self._cost
        found = False
        expand = 0

        while pq:
            f, g, cur = heapq.heappop(pq)
            if closed[cur]:
                continue
            closed[cur] = True
            expand += 1
            if expand > max_expand:
                return None, f"超过 {max_expand} 次扩展，放弃"
            if cur == goal_i:
                found = True
                break
            cy, cx = divmod(cur, nx)
            for dx, dy, step in NEIGH:
                ax, ay = cx + dx, cy + dy
                if not (0 <= ax < nx and 0 <= ay < ny):
                    continue
                c = cost[ay, ax]
                if c == 0:
                    continue
                # 对角要检查两个直邻，防止切角
                if dx != 0 and dy != 0:
                    if cost[cy, ax] == 0 or cost[ay, cx] == 0:
                        continue
                ni = ay * nx + ax
                if closed[ni]:
                    continue
                # 地形代价：越靠近障碍越贵
                terr = 1.0 + (200.0 - float(c)) / 200.0 * 3.0
                ng = g + step * terr
                if ng < g_cost.get(ni, 1e18):
                    g_cost[ni] = ng
                    came[ni] = cur
                    heapq.heappush(pq, (ng + h(ax, ay) * self.hw, ng, ni))

        if not found:
            return None, "无可行路径"

        # 回溯
        path_i = []
        cur = goal_i
        while cur != start_i:
            path_i.append(cur)
            cur = came.get(cur)
            if cur is None:
                return None, "回溯失败"
            if len(path_i) > n:
                return None, "回溯过长"
        path_i.append(start_i)
        path_i.reverse()

        pts = [self.gm.idx_to_world(i % nx, i // nx) for i in path_i]
        pts = self._simplify(pts)
        pts = self._smooth(pts)
        # 保证终点就是用户点的那个点
        pts[-1] = (float(goal_world[0]), float(goal_world[1]))
        return pts, None

    def _nearest_free(self, ix, iy, radius: int = 12):
        """找 (ix,iy) 附近最近的可通行格。"""
        if self.gm.in_bounds(ix, iy) and self._cost[iy, ix] > 0:
            return ix, iy
        best = None
        for r in range(1, radius + 1):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    if max(abs(dx), abs(dy)) != r:
                        continue
                    ax, ay = ix + dx, iy + dy
                    if self.gm.in_bounds(ax, ay) and self._cost[ay, ax] > 0:
                        d = dx * dx + dy * dy
                        if best is None or d < best[0]:
                            best = (d, ax, ay)
            if best:
                return best[1], best[2]
        return None, None

    def _visible(self, p0, p1):
        """两世界点之间是否全程可通行。"""
        ix0, iy0 = self.gm.world_to_idx(*p0)
        ix1, iy1 = self.gm.world_to_idx(*p1)
        for ix, iy in _line(ix0, iy0, ix1, iy1):
            if not self.gm.in_bounds(ix, iy):
                return False
            if self._cost[iy, ix] == 0:
                return False
        return True

    def _simplify(self, pts):
        """视线拉直：能直达就不要中间点。"""
        if len(pts) <= 2:
            return pts
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            # 从最远往回找第一个可见的
            while j > i + 1 and not self._visible(pts[i], pts[j]):
                j -= 1
            out.append(pts[j])
            i = j
        return out

    def _smooth(self, pts, iters: int = 2):
        """移动平均平滑，平滑后仍要检查不穿墙。"""
        if len(pts) <= 2:
            return pts
        P = np.array(pts, dtype=float)
        for _ in range(iters):
            Q = P.copy()
            Q[1:-1] = (P[:-2] + 2 * P[1:-1] + P[2:]) / 4.0
            # 逐点校验，坏的就退回原值
            for k in range(1, len(Q) - 1):
                if not self._visible(tuple(Q[k - 1]), tuple(Q[k])) or \
                        not self._visible(tuple(Q[k]), tuple(Q[k + 1])):
                    Q[k] = P[k]
            P = Q
        return [tuple(p) for p in P]


def path_length(pts):
    if not pts or len(pts) < 2:
        return 0.0
    return float(sum(math.hypot(pts[i + 1][0] - pts[i][0],
                                pts[i + 1][1] - pts[i][1])
                     for i in range(len(pts) - 1)))