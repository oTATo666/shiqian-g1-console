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

    def plan(self, start_world, goal_world, max_expand: int = 6000, max_time_s: float = 0.08):
        """返回世界系路点列表 [(x,y), ...]；失败返回 None（严格限时 <=80ms，绝不卡死 20Hz 控制环）。"""
        import time as _time
        t_deadline = _time.perf_counter() + float(max_time_s)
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

        # 快速直线直通校验（0.1ms）：若起终点连线无障碍，直接返回精准直线航点，免去堆搜索且完全不偏航
        if self._visible(self.gm.idx_to_world(sx, sy), self.gm.idx_to_world(gx, gy)):
            return [(float(start_world[0]), float(start_world[1])),
                    (float(goal_world[0]), float(goal_world[1]))], None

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
            if (expand & 255) == 0 and _time.perf_counter() > t_deadline:
                return None, f"规划超时({max_time_s*1000:.0f}ms)"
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

    def is_path_clear(self, pts, max_lookahead_m: float = 2.5):
        """检查当前路径前方 `max_lookahead_m` 内是否出现新障碍或禁行区。

        返回 `(clear: bool, blocked_idx: int)`；若出现新障，供控制器立刻触发动态绕行重规划。
        """
        if not pts or len(pts) < 2:
            return True, -1
        self._prep()
        acc = 0.0
        for i in range(len(pts) - 1):
            p0, p1 = pts[i], pts[i + 1]
            seg = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            if not self._visible(p0, p1):
                return False, i + 1
            acc += seg
            if acc >= max_lookahead_m:
                break
        return True, -1

    def plan_detour_rejoin(self, pose_xy, ref_path, start_idx: int = 0, lookahead_m: float = 1.0):
        """环境变化动态绕行 + 平滑切回原路线：
        从当前位姿出发，在原路线前方寻找第一个安全可通行的前瞻切回点，用 A* 规划绕障段并拼回剩余原路线。
        返回 `(new_path, rejoin_idx, err)`。
        """
        if not ref_path:
            return None, -1, "原路线为空"
        self._prep()
        idx0 = max(0, min(int(start_idx), len(ref_path) - 1))
        # 找原路线上当前点之后，距离 >= lookahead_m 且落在可通行区的第一个安全切回点
        rejoin_idx = None
        for i in range(idx0, len(ref_path)):
            px, py = ref_path[i]
            d = math.hypot(px - pose_xy[0], py - pose_xy[1])
            if d < lookahead_m and i < len(ref_path) - 1:
                continue
            ix, iy = self.gm.world_to_idx(px, py)
            if self.gm.in_bounds(ix, iy) and self._cost[iy, ix] > 0:
                rejoin_idx = i
                break
        if rejoin_idx is None:
            rejoin_idx = len(ref_path) - 1

        detour, err = self.plan(pose_xy, ref_path[rejoin_idx])
        if detour is None:
            return None, -1, err or "绕行规划失败"
        tail = list(ref_path[rejoin_idx + 1:])
        merged = list(detour) + tail
        return merged, rejoin_idx, None


def path_length(pts):
    if not pts or len(pts) < 2:
        return 0.0
    return float(sum(math.hypot(pts[i + 1][0] - pts[i][0],
                                pts[i + 1][1] - pts[i][1])
                     for i in range(len(pts) - 1)))