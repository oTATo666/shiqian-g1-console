# -*- coding: utf-8 -*-
"""机器视角实时目标与障碍识别器（以机器人可通行/避障决策为核心）

设计目标
--------
不是为了做炫酷渲染，而是把 Mid-360 点云实时转成**机器人能直接看懂的结构化感知事实**：
1. 过滤地面（z < z_min）、头顶吊架/天花板（z > z_max）与机身自身反射（r < self_r）；
2. 高速 2D 占据网格连通域聚类（< 5 ms/帧），把周围所有实测障碍物切分成独立目标对象；
3. 为每个目标计算机器人决策所需的几何属性与语义类别：
   - 位置 `(cx, cy)`、距离 `dist_m`、相对朝向 `angle_deg`、方位中文（正前/左前/左/后/右/右前）
   - 外包框 `bbox [x0, y0, x1, y1]`、宽度 `width_m`、厚度 `depth_m`、高度跨度 `vspan_m`
   - 类别 `category`：`person_or_pillar`（人/立柱）/ `box_or_furniture`（箱体/家具）/ `wall_or_large`（墙体/大障）/ `small_object`（小型障碍）
   - 威胁等级 `threat`：`STOP`（< stop_dist）/ `CAUTION`（< caution_dist）/ `TRACK`（< 3.0m）/ `FAR`
   - 识别置信度 `confidence`（结合点数密度与多帧连续命中）
4. 输出 `summary` 供机器人控制器与自检界面一眼判定：**“机器人此刻能不能看见目标、哪些方向可通行、正前是否处于物理盲区”**。
"""
from __future__ import annotations

import math
import time
from typing import Dict, List, Optional, Tuple

import numpy as np


def _dir_label(ang_deg: float) -> str:
    a = ((ang_deg + 180.0) % 360.0) - 180.0
    if -22.5 <= a <= 22.5:
        return "正前"
    if 22.5 < a <= 67.5:
        return "左前"
    if 67.5 < a <= 112.5:
        return "左侧"
    if 112.5 < a <= 157.5:
        return "左后"
    if -67.5 <= a < -22.5:
        return "右前"
    if -112.5 <= a < -67.5:
        return "右侧"
    if -157.5 <= a < -112.5:
        return "右后"
    return "正后"


def _classify(width: float, depth: float, vspan: float, n_pts: int) -> Tuple[str, str]:
    span = max(width, depth)
    if span > 0.90:
        return "wall_or_large", "墙体/边界"
    if 0.14 <= span <= 0.78 and vspan >= 0.35 and n_pts >= 8:
        return "person_or_pillar", "人/立柱"
    if span >= 0.14:
        return "box_or_furniture", "障碍物"
    return "small_object", "小障碍"


class ObjectDetector:
    """实时点云目标聚类与机器可读感知评估器（纯 numpy + Python，零外部重依赖）。"""

    def __init__(
        self,
        z_min: float = 0.12,
        z_max: float = 1.45,
        self_r: float = 0.30,
        max_r: float = 6.0,
        cell_m: float = 0.09,
        min_pts: int = 6,
        stop_dist: float = 0.55,
        caution_dist: float = 1.20,
    ):
        self.z_min = float(z_min)
        self.z_max = float(z_max)
        self.self_r = float(self_r)
        self.max_r = float(max_r)
        self.cell_m = float(cell_m)
        self.min_pts = int(min_pts)
        self.stop_dist = float(stop_dist)
        self.caution_dist = float(caution_dist)
        # 简单上一帧中心追踪，用于给连续识别到的物体提升置信度
        self._prev_centers: List[Tuple[float, float, int]] = []
        self._frame_seq = 0

    def detect(self, xyz: Optional[np.ndarray], ts: Optional[float] = None, obstacle_eval: Optional[dict] = None) -> dict:
        now = float(ts if ts is not None else time.time())
        self._frame_seq += 1
        if xyz is None or len(xyz) == 0:
            return self._empty(now, obstacle_eval)

        P = np.asarray(xyz, dtype=np.float32)
        if P.ndim != 2 or P.shape[1] < 3:
            return self._empty(now, obstacle_eval)
        P = P[:, :3]
        total_raw = int(len(P))

        # 判断坐标系：若点云 z 大部分在负数（如传感器直出雷达系），自动适配高度带
        z_med = float(np.median(P[:, 2])) if total_raw else 0.0
        if z_med < -0.15:
            # 雷达光心系（地面约 -0.7~-0.9m，机身约 -0.5~+0.6m）
            z0, z1 = -0.65, 0.75
        else:
            # 脚底基座系（地面 0.0m，障碍 0.12~1.45m）
            z0, z1 = self.z_min, self.z_max

        r = np.hypot(P[:, 0], P[:, 1])
        mask = (r >= self.self_r) & (r <= self.max_r) & (P[:, 2] >= z0) & (P[:, 2] <= z1)
        F = P[mask]
        obs_pts = int(len(F))

        if obs_pts == 0:
            self._prev_centers = []
            return self._build_output(now, total_raw, 0, [], obstacle_eval)

        # 向量化落格，再做轻量 8 邻域连通域合并
        cell = self.cell_m
        ix = np.floor(F[:, 0] / cell).astype(np.int32)
        iy = np.floor(F[:, 1] / cell).astype(np.int32)

        buckets: Dict[Tuple[int, int], list] = {}
        # 用 zip 遍历过滤后的障碍点（通常 1k~5k 点，耗时 ~2-4ms）
        for x, y, z, gx, gy in zip(F[:, 0].tolist(), F[:, 1].tolist(), F[:, 2].tolist(), ix.tolist(), iy.tolist()):
            k = (gx, gy)
            b = buckets.get(k)
            if b is None:
                buckets[k] = [x, y, 1, x, x, y, y, z, z]
            else:
                b[0] += x
                b[1] += y
                b[2] += 1
                if x < b[3]:
                    b[3] = x
                if x > b[4]:
                    b[4] = x
                if y < b[5]:
                    b[5] = y
                if y > b[6]:
                    b[6] = y
                if z < b[7]:
                    b[7] = z
                if z > b[8]:
                    b[8] = z

        seen = set()
        raw_objs = []
        for k in buckets:
            if k in seen:
                continue
            stack = [k]
            seen.add(k)
            sx = sy = 0.0
            n = 0
            x0 = y0 = z0_b = 1e9
            x1 = y1 = z1_b = -1e9
            near_d = 1e9
            near_x = near_y = 0.0
            cell_pts: List[Tuple[float, float]] = []
            while stack:
                ck = stack.pop()
                b = buckets[ck]
                bn = b[2]
                bx = b[0] / bn
                by = b[1] / bn
                cell_pts.append((bx, by))
                bd = math.hypot(bx, by)
                if bd < near_d:
                    near_d = bd
                    near_x = bx
                    near_y = by
                sx += b[0]
                sy += b[1]
                n += bn
                if b[3] < x0:
                    x0 = b[3]
                if b[4] > x1:
                    x1 = b[4]
                if b[5] < y0:
                    y0 = b[5]
                if b[6] > y1:
                    y1 = b[6]
                if b[7] < z0_b:
                    z0_b = b[7]
                if b[8] > z1_b:
                    z1_b = b[8]
                cx_k, cy_k = ck
                # 4 邻域连通（避免斜对角误把独立小障碍和远墙黏成一片）
                for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                    nk = (cx_k + dx, cy_k + dy)
                    if nk in buckets and nk not in seen:
                        seen.add(nk)
                        stack.append(nk)

            if n < self.min_pts:
                continue

            cx = sx / n
            cy = sy / n
            # 真实最近障碍点距离（基于实际点云格心，绝不用 L 形墙外接大框误算）
            dist_m = max(0.05, near_d - 0.5 * cell)
            ang_deg = math.degrees(math.atan2(near_y, near_x))
            width = max(cell * 0.5, x1 - x0)
            depth = max(cell * 0.5, y1 - y0)
            vspan = max(0.0, z1_b - z0_b)
            cat, cat_cn = _classify(width, depth, vspan, n)
            is_wall = (cat == "wall_or_large") or (max(width, depth) > 0.90)

            # 精准局部外框：独立小障碍用真实紧框；大墙/边界只框出最近实测点局部小区域（≤0.36m），绝不盖住白色通道
            if is_wall:
                lx0 = ly0 = 1e9
                lx1 = ly1 = -1e9
                for px, py in cell_pts:
                    if math.hypot(px - near_x, py - near_y) <= 0.24:
                        if px < lx0:
                            lx0 = px
                        if px > lx1:
                            lx1 = px
                        if py < ly0:
                            ly0 = py
                        if py > ly1:
                            ly1 = py
                if lx0 > lx1:
                    lx0, lx1 = near_x - 0.10, near_x + 0.10
                    ly0, ly1 = near_y - 0.10, near_y + 0.10
                else:
                    lx0 -= 0.05
                    lx1 += 0.05
                    ly0 -= 0.05
                    ly1 += 0.05
                spot_bbox = [round(lx0, 3), round(ly0, 3), round(lx1, 3), round(ly1, 3)]
            else:
                spot_bbox = [round(x0, 3), round(y0, 3), round(x1, 3), round(y1, 3)]

            # 连续帧追踪计数（按最近特征点匹配，大墙也稳定）
            track_x = near_x if is_wall else cx
            track_y = near_y if is_wall else cy
            streak = 1
            for px, py, ps in self._prev_centers:
                if math.hypot(track_x - px, track_y - py) < 0.32:
                    streak = max(streak, min(10, ps + 1))
            conf = min(0.99, round(0.45 + 0.12 * min(3, streak) + 0.18 * min(1.0, math.log10(max(1, n)) / 2.2), 2))

            if dist_m <= self.stop_dist:
                threat = "STOP"
            elif dist_m <= self.caution_dist:
                threat = "CAUTION"
            elif dist_m <= 3.0:
                threat = "TRACK"
            else:
                threat = "FAR"

            raw_objs.append({
                "cx": round(track_x, 3),
                "cy": round(track_y, 3),
                "near_xy": [round(near_x, 3), round(near_y, 3)],
                "dist_m": round(dist_m, 2),
                "angle_deg": round(ang_deg, 1),
                "dir": _dir_label(ang_deg),
                "bbox": spot_bbox,
                "full_bbox": [round(x0, 3), round(y0, 3), round(x1, 3), round(y1, 3)],
                "is_wall": is_wall,
                "width_m": round(max(width, depth), 2),
                "depth_m": round(min(width, depth), 2),
                "vspan_m": round(vspan, 2),
                "z_range": [round(z0_b, 2), round(z1_b, 2)],
                "points": int(n),
                "streak": int(streak),
                "confidence": conf,
                "category": cat,
                "category_cn": cat_cn,
                "threat": threat,
            })

        # 按最近距离排序并编号（最多保留 32 个最近目标供机器人与前端使用）
        raw_objs.sort(key=lambda o: (o["dist_m"], -o["points"]))
        objs = raw_objs[:32]
        for idx, o in enumerate(objs, 1):
            o["id"] = idx
        self._prev_centers = [(o["cx"], o["cy"], o["streak"]) for o in objs]
        return self._build_output(now, total_raw, obs_pts, objs, obstacle_eval)

    def _empty(self, now: float, obstacle_eval: Optional[dict]) -> dict:
        self._prev_centers = []
        return self._build_output(now, 0, 0, [], obstacle_eval)

    def _build_output(
        self,
        now: float,
        total_raw: int,
        obs_pts: int,
        objs: List[dict],
        obstacle_eval: Optional[dict],
    ) -> dict:
        ob = obstacle_eval or {}
        blind_sectors = list(ob.get("blind_sectors") or [])
        n_sec = int((ob.get("params") or {}).get("sectors") or 12)
        sectors = ob.get("sectors") or []

        # 计算机器人判定的“可通行安全方向”
        passable_dirs = []
        for i, d in enumerate(sectors):
            if i in blind_sectors or d is None:
                continue
            if float(d) >= self.caution_dist:
                ang = (i * (360.0 / max(1, n_sec)))
                if ang > 180.0:
                    ang -= 360.0
                passable_dirs.append(round(ang, 0))

        front_objs = [o for o in objs if abs(o["angle_deg"]) <= 35.0]
        stop_objs = [o for o in objs if o["threat"] == "STOP"]
        nearest = objs[0] if objs else None
        front_blind = (0 in blind_sectors) and ((n_sec - 1) in blind_sectors)

        if total_raw < 50:
            front_status = "NO_LIDAR"
            verdict = "未收到有效点云，机器人目前“看不见”周围环境"
            can_see = False
        elif any(o["dist_m"] <= self.stop_dist for o in front_objs):
            fo = front_objs[0]
            front_status = "BLOCKED"
            verdict = f"机器人已识别正前近障：{fo['category_cn']}（{fo['dist_m']:.2f}m，{fo['dir']}）→ 触发停障"
            can_see = True
        elif front_blind:
            front_status = "BLIND_MEMORY"
            verdict = f"已识别周围 {len(objs)} 个目标（正前扇区物理遮挡，启用记忆地图保护）"
            can_see = True
        elif objs:
            verdict = f"机器人正常识别中：共 {len(objs)} 个目标，最近 {nearest['category_cn']} {nearest['dist_m']:.2f}m（{nearest['dir']}）"
            front_status = "CLEAR"
            can_see = True
        else:
            front_status = "CLEAR"
            verdict = f"机器人视野正常（{total_raw} 原始点），周围 {self.max_r:.0f}m 内无明显障碍"
            can_see = True

        return {
            "ts": round(now, 3),
            "frame_seq": self._frame_seq,
            "robot_can_see": can_see,
            "raw_points": total_raw,
            "obstacle_points": obs_pts,
            "detected_count": len(objs),
            "stop_count": len(stop_objs),
            "front_status": front_status,
            "front_blind": front_blind,
            "blind_sectors": blind_sectors,
            "passable_angles_deg": passable_dirs,
            "nearest": nearest,
            "verdict": verdict,
            "objects": objs,
        }
