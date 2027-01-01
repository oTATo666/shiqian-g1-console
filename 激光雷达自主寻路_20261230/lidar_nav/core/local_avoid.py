# -*- coding: utf-8 -*-
"""局部避障与速度生成（自包含）

- SpeedLimit : 加速度限幅（防止指令突变）
- PurePursuit: 沿全局路径的纯追踪（按曲率/转向角限速）
- DWA        : 在 (v, w) 采样 + 前向模拟，避开点云障碍、贴路径
- VFH        : 反应式，应急/无路径时用

坐标全部是**机体系**：x 前、y 左、z 上，单位米。
没有全局“安全门”拦截；速度上限由调用方传入（默认 0.25 m/s，可在界面调）。
"""
from __future__ import annotations

import math

import numpy as np

from .speed import (SPEED_V_START, SPEED_W_START, SPEED_V_MAX, SPEED_W_MAX,
                    SPEED_V_BACK)


def wrap_angle(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def curv_limit_w(w_max, v, a_lat, w_min=0.12):
    """允许的角速度：横向加速度 a_lat = v*|w| 不超限，同时留一个最小转向能力。"""
    return max(float(w_min), min(float(w_max), float(a_lat) / max(0.05, float(v))))


class SpeedLimit:
    """加速度限幅：起步缓坡 (a_v)，刹车/减速更快 (a_v_dec)，避免冲出去。"""

    def __init__(self, v_max=SPEED_V_START, w_max=SPEED_W_START,
                 a_v=0.60, a_w=1.2, a_v_dec=1.5):
        self.v_max = float(v_max)
        self.w_max = float(w_max)
        self.a_v = float(a_v)
        self.a_v_dec = float(a_v_dec)
        self.a_w = float(a_w)
        self.v = 0.0
        self.w = 0.0
        self.vy = 0.0
        self.vy_max = 0.12

    def apply(self, v, w, dt):
        v_back = min(SPEED_V_BACK, self.v_max * 0.5)
        v = float(np.clip(v, -v_back, self.v_max))
        w = float(np.clip(w, -self.w_max, self.w_max))
        if dt <= 0:
            return self.v, self.w
        # 减速比加速利索：目标速度低于当前速度（或方向反转）时用 a_v_dec
        if v < self.v:
            dv = np.clip(v - self.v, -self.a_v_dec * dt, 0.0)
        elif v > 0 and self.v < 0:
            dv = np.clip(v - self.v, 0.0, self.a_v_dec * dt)
        else:
            dv = np.clip(v - self.v, 0.0, self.a_v * dt)
        dw = np.clip(w - self.w, -self.a_w * dt, self.a_w * dt)
        self.v += float(dv)
        self.w += float(dw)
        return self.v, self.w

    def apply_vy(self, vy, dt):
        """#14 横移限幅（独立一维，和 v/w 一样缓加速；直接返回当前 vy）。"""
        vy = float(np.clip(vy, -self.vy_max, self.vy_max))
        if dt <= 0:
            return self.vy
        if abs(vy) < abs(self.vy):
            r = self.a_v_dec
        else:
            r = self.a_v
        dv = float(np.clip(vy - self.vy, -r * dt, r * dt))
        self.vy += dv
        return self.vy

    def reset(self):
        self.v = 0.0
        self.w = 0.0
        self.vy = 0.0


class PurePursuit:
    """纯追踪（参考层）：算期望 (v_ref, w_ref) 与「本拍允许的最高线速度」v_cap。

    转向自主降速（前瞻看曲率，提前减速，不是等转起来才刹）：
      · 前瞻曲率 κ_look：沿路径向前 0.3~1.0 m 累加偏航，取最大瞬时曲率
      · 横向加速度  v * |w| <= a_lat            →  v <= a_lat / κ
      · 角速度上限  w = v * κ * gain <= w_max    →  v <= w_max / (gain * κ)
      · 航向误差大 → 先限速再转向（|α|>30° 限 0.22、>55° 限 0.10、>80° 原地转）
    终点前按刹车距离减速：v <= sqrt(2 * a_brake * (remain - 0.06))。
    滑条拉满 0.6 m/s 时：直道全速、入弯前提前降速、到点平滑刹停。
    """

    def __init__(self, lookahead=0.60, a_lat=0.45, a_brake=0.45, gain=1.15,
                 look_preview=1.0, v_turn_ratio=0.85):
        self.L = float(lookahead)
        self.a_lat = float(a_lat)          # 允许横向加速度 m/s^2
        self.a_brake = float(a_brake)      # 计划减速度 m/s^2
        self.gain = float(gain)
        self.look_preview = float(look_preview)   # 前瞻距离 m
        self.v_turn_ratio = float(v_turn_ratio)   # 急弯时线速度最多到 v_max 的这个比例

    @staticmethod
    def _curvature(P, i):
        """路径在点 i 处的有符号曲率（用前后各 ~0.3 m 的三点算），左正。"""
        n = len(P)
        if n < 3:
            return 0.0
        # 向前/向后沿弧长各走 0.30 m 找到三点
        a = i
        acc = 0.0
        while a > 0 and acc < 0.30:
            acc += float(np.hypot(P[a][0] - P[a - 1][0], P[a][1] - P[a - 1][1]))
            a -= 1
        b = i
        acc = 0.0
        while b < n - 1 and acc < 0.30:
            acc += float(np.hypot(P[b + 1][0] - P[b][0], P[b + 1][1] - P[b][1]))
            b += 1
        if a == b:
            return 0.0
        p0, p1, p2 = P[a], P[i], P[b]
        ax, ay = p1[0] - p0[0], p1[1] - p0[1]
        bx, by = p2[0] - p1[0], p2[1] - p1[1]
        cx, cy = p2[0] - p0[0], p2[1] - p0[1]
        la = math.hypot(ax, ay)
        lb = math.hypot(bx, by)
        lc = math.hypot(cx, cy)
        if la < 1e-6 or lb < 1e-6 or lc < 1e-6:
            return 0.0
        cross = ax * by - ay * bx
        sin_t = max(-1.0, min(1.0, cross / (la * lb)))
        return 2.0 * sin_t / lc

    def compute(self, path_world, x, y, yaw, v_max=SPEED_V_START, w_max=SPEED_W_START):
        v_max = float(v_max)
        w_max = float(w_max)
        if not path_world or len(path_world) < 2:
            return 0.0, 0.0, dict(v_cap=v_max, w_ref=0.0, reason="路径太短")
        P = np.asarray(path_world, dtype=float)
        d = np.hypot(P[:, 0] - x, P[:, 1] - y)
        # ★ 2026-12-30：先在局部前向窗口内找最近点，防止 U 型/回折路径跨段抄近路
        win = min(len(P), 15)
        i0 = int(np.argmin(d[:win]))
        if float(d[i0]) > 0.60 and win < len(P):
            i0 = int(np.argmin(d))
        # ★ 2026-12-30：先在 max(L_eff, look_preview) 内定位第一个急弯(>40°)及弧长
        L_eff = max(0.25, min(self.L, 0.22 + 0.55 * v_max))
        scan_lim = max(L_eff, self.look_preview)
        ref_dir = None
        corner_i = None
        corner_dist = None
        acc_scan = 0.0
        for i in range(i0, len(P) - 1):
            sdx = float(P[i + 1, 0] - P[i, 0])
            sdy = float(P[i + 1, 1] - P[i, 1])
            seg = math.hypot(sdx, sdy)
            if seg > 0.02:
                seg_dir = math.atan2(sdy, sdx)
                if ref_dir is None:
                    ref_dir = seg_dir
                elif abs(wrap_angle(seg_dir - ref_dir)) > math.radians(40.0):
                    corner_i = i
                    corner_dist = acc_scan
                    break
            acc_scan += seg
            if acc_scan >= scan_lim:
                break

        # 从最近点向前累计速度自适应 L_eff 选前视点；距急弯 >=0.16m 时钳在拐点上，
        # 进到 <0.16m 内时越过拐点瞄准下一段，触发干脆原地转向
        acc = 0.0
        idx = i0
        for i in range(i0, len(P) - 1):
            if corner_i is not None and corner_dist >= 0.16 and i >= corner_i:
                idx = corner_i
                break
            acc += float(math.hypot(P[i + 1, 0] - P[i, 0], P[i + 1, 1] - P[i, 1]))
            idx = i + 1
            if acc >= L_eff:
                break
        remain = float(np.sum(np.hypot(np.diff(P[i0:, 0]), np.diff(P[i0:, 1]))))

        tx, ty = P[idx]
        dx, dy = tx - x, ty - y
        c, s = math.cos(-yaw), math.sin(-yaw)
        bx = dx * c - dy * s
        by = dx * s + dy * c
        ld = max(0.20, math.hypot(bx, by))
        alpha = math.atan2(by, bx)              # 前视点方向（机体系）
        alpha_c = max(-math.radians(80), min(math.radians(80), alpha))
        curvature = 2.0 * math.sin(alpha_c) / ld  # 当前有符号曲率（左正）
        look_body = (float(bx), float(by))

        # 前瞻曲率：沿路径向前 look_preview 米内取最大 |κ|，但在急弯前 0.32m 停止
        # （否则 _curvature 的 ±0.30m 窗口会在直角拐点前 1m 就报 4.71 m^-1，整条直道龟速爬行）
        acc = 0.0
        kmax = abs(curvature)
        for i in range(i0, len(P) - 1):
            if corner_dist is not None and acc >= corner_dist - 0.32:
                break
            acc += float(np.hypot(P[i + 1, 0] - P[i, 0], P[i + 1, 1] - P[i, 1]))
            k_i = abs(self._curvature(P, i))
            if k_i > kmax:
                kmax = k_i
            if acc >= self.look_preview:
                break

        # 1) 航向误差降速 + 原地转（α = 前视点方向 − 车头）
        a_deg = abs(math.degrees(alpha))
        if a_deg > 45.0:
            w_turn = float(np.clip(alpha * 1.2, -w_max, w_max))
            w_floor = min(0.18, w_max)
            if abs(w_turn) < w_floor:
                w_turn = math.copysign(w_floor, alpha)
            return 0.0, w_turn, \
                dict(v_cap=0.0, w_ref=w_turn, curvature=curvature,
                     remain=remain, alpha=a_deg, look_body=look_body, reason="原地转向")
        # 航向误差降速（随 v_max 成比例：0.30 上限时 ≈0.10/0.18/0.26，
        # 0.80 上限时 ≈0.24/0.40/0.60；旧版写死 0.08/0.16/0.30 在高上限下过慢）
        v_cap = v_max
        if a_deg > 35.0:
            v_cap = min(v_cap, max(0.08, 0.30 * v_max))
        elif a_deg > 25.0:
            v_cap = min(v_cap, max(0.14, 0.50 * v_max))
        elif a_deg > 12.0:
            v_cap = min(v_cap, max(0.22, 0.75 * v_max))

        # 2) 转向降速：按「前瞻曲率」限速（提前减速），横向加速度 / 角速度上限
        #    注意：急弯对「任意 v_max」都按 v_turn_ratio*v_max 封顶；不用绝对阈值
        #    （否则 0.25 档也会被误判成急弯、把 0.25 压到 0.21）
        if kmax > 1e-6:
            v_cap = min(v_cap, self.a_lat / kmax)
            v_cap = min(v_cap, w_max / (self.gain * kmax))
            if kmax > 0.35:
                v_cap = min(v_cap, self.v_turn_ratio * v_max)
        # 急弯接近平滑减速（留进弯下限，避免直道爬死）
        if corner_dist is not None and corner_dist >= 0.16:
            v_corner = max(min(0.10, v_max),
                           math.sqrt(max(0.0, 2.0 * self.a_brake * corner_dist)))
            v_cap = min(v_cap, v_corner)
        # 正常前进（非原地转且距终点 >0.25m）留轻微前速下限，避免坍缩到 0.02 m/s
        if remain > 0.25:
            v_cap = max(v_cap, min(0.08, v_max))
        # 3) 终点前刹车距离降速
        v_brake = math.sqrt(max(0.0, 2.0 * self.a_brake * (remain - 0.06)))
        v_cap = min(v_cap, max(0.0, v_brake))
        v_cap = max(0.0, min(v_max, v_cap))

        v_ref = v_cap
        # 角速度按「实际能转的」给：始终不超过 w_max，且 v_ref*κ 不超
        w_ref = float(np.clip(v_ref * curvature * self.gain, -w_max, w_max))
        return v_ref, w_ref, dict(v_cap=v_cap, w_ref=w_ref, curvature=curvature,
                                  kmax=kmax, remain=remain, alpha=a_deg,
                                  look_body=look_body,
                                  reason=f"pp 剩余{remain:.2f}m α={a_deg:.0f}°")


class DWA:
    """以参考 (v_ref, w_ref) 为中心做局部避障（不是自由选速度）。

    · 候选 (v,w) 限制在 v_cap 内，且 |v*w| <= a_lat_max（转弯不给拉满）
    · 碰撞检测：前向模拟 1.2 s 内离障碍 < rr+safety 的候选丢掉
    · 到终点附近时安全余量降一档（不然停在膨胀区边缘 0.2 m 外算不了「到达」）
    · 评分：贴参考速度/角速度 + 贴路径（末端横向偏差）+ 终点朝向前视点 + 避障余量
    · 全撞/无解 → fail=True，由调用方退 VFH
    """

    def __init__(self, robot_radius=0.28, safety=0.18, predict_t=1.0, dt=0.10,
                 a_lat_max=0.55, w_span=0.6):
        self.rr = float(robot_radius)
        self.safety = float(safety)
        self.need = self.rr + self.safety
        self.predict_t = float(predict_t)
        self.dt = float(dt)
        self.a_lat_max = float(a_lat_max)
        self.w_span = float(w_span)

    def compute(self, cloud_body, path_body, prev_v, prev_w, v_max=SPEED_V_START,
                v_cap=None, v_ref=None, w_ref=None, w_max=SPEED_W_START, near_goal=False,
                look_body=None):
        P = np.zeros((0, 3), dtype=np.float32) if cloud_body is None else cloud_body
        if len(P) > 0:
            r = np.hypot(P[:, 0], P[:, 1])
            P = P[(r > self.rr * 0.85) & (r < 3.0)]
        if not path_body:
            return 0.0, 0.0, dict(reason="无路径", fail=True)
        v_cap = float(v_max if v_cap is None else min(v_max, v_cap))
        v_ref = float(v_cap if v_ref is None else min(v_ref, v_cap))
        w_ref = float(0.0 if w_ref is None else w_ref)
        # ★ 2026-12-30：纯追踪请求原地转向（v_cap==0）时直接执行，绝不掉入 VFH 偏离画线
        if v_cap <= 1e-4 and abs(w_ref) > 1e-4:
            w_turn = float(np.clip(w_ref, -w_max, w_max))
            return 0.0, w_turn, dict(
                reason=f"原地转向 w={w_turn:+.2f}",
                clear=9.9, dev=0.0, score=0.0, fail=False)
        # 到终点附近（最后 0.6 m）放宽安全余量：终点可能就在障碍/膨胀区边缘
        need_soft = self.need                 # rr+safety=0.46：进这条带要扣分
        if near_goal:
            need_soft = min(need_soft, self.rr * 0.75)
        # 硬碰撞界：与全局规划器的膨胀半径对齐（inflate=0.30），
        # 否则「规划器认为可走（离障碍 0.30~0.46 m）的路径」会被 DWA 全判撞 →
        # 只剩 v=0 候选 → 原地卡死（2026-12-26 修的 bug）
        need = min(need_soft, self.rr + 0.02)

        # 前视点：优先直接复用 PurePursuit 给的 look_body，确保两者绝不跨拐角互拉
        path_arr = np.asarray(path_body, dtype=float)
        path_win = path_arr[:min(len(path_arr), 25)]
        if look_body is not None:
            look = (float(look_body[0]), float(look_body[1]))
        else:
            L_dwa = min(0.45, max(0.28, 0.22 + 0.55 * v_cap))
            win0 = min(len(path_arr), 15)
            i_near = int(np.argmin(np.hypot(path_arr[:win0, 0], path_arr[:win0, 1])))
            look = (float(path_body[i_near][0]), float(path_body[i_near][1]))
            acc = 0.0
            ref_dir = None
            for i in range(i_near, len(path_body) - 1):
                sdx = float(path_body[i + 1][0] - path_body[i][0])
                sdy = float(path_body[i + 1][1] - path_body[i][1])
                seg = math.hypot(sdx, sdy)
                if seg > 0.02:
                    seg_dir = math.atan2(sdy, sdx)
                    if ref_dir is None:
                        ref_dir = seg_dir
                    elif acc >= 0.16 and abs(wrap_angle(seg_dir - ref_dir)) > math.radians(40.0):
                        look = (float(path_body[i][0]), float(path_body[i][1]))
                        break
                acc += seg
                look = (float(path_body[i + 1][0]), float(path_body[i + 1][1]))
                if acc >= L_dwa:
                    break

        # 速度候选：0 ~ v_cap 离散 6 档（含 v_ref 精确值）
        n_v = 6
        v_cands = sorted(set(
            [round(v_cap * i / (n_v - 1), 3) for i in range(n_v)]
            + [round(v_ref, 3), round(max(0.0, v_ref - 0.08), 3)]))
        # 角速度候选：以 w_ref 为中心 ±w_span（受 w_max 限制）
        w_cands = sorted(set(
            [round(float(np.clip(w_ref + k * self.w_span / 3.0, -w_max, w_max)), 3)
             for k in (-3, -2, -1, 0, 1, 2, 3)]
            + [round(w_ref, 3)]))
        # 当前速度附近（允许减速：最多比现在慢/快一点）
        steps = max(1, int(self.predict_t / self.dt))

        best = None
        for v in v_cands:
            if v > v_cap + 1e-9:
                continue
            for w in w_cands:
                if v * abs(w) > self.a_lat_max + 1e-9:
                    continue
                x = y = th = 0.0
                min_d = 9.9
                collided = False
                for _ in range(steps):
                    x += v * math.cos(th) * self.dt
                    y += v * math.sin(th) * self.dt
                    th += w * self.dt
                    if len(P):
                        d = float(np.min(np.hypot(P[:, 0] - x, P[:, 1] - y)))
                        if d < min_d:
                            min_d = d
                        if d < need:
                            collided = True
                            break
                if collided:
                    continue
                # 末端到路径的横向偏差（贴线：只与前向局部窗口比，防回折跨腿抄近路）
                if len(path_win) > 1:
                    dev = float(np.min(np.hypot(path_win[:, 0] - x, path_win[:, 1] - y)))
                else:
                    dev = 0.0
                d_look = math.hypot(look[0] - x, look[1] - y)
                end_ang = math.atan2(look[1] - y, look[0] - x)
                head_err = abs(wrap_angle(end_ang - th))
                s_goal = d_look * 1.2
                s_head = head_err * 1.2
                s_dev = dev * 4.5                       # 偏离路径重罚
                s_clear = 0.0 if min_d > 9 else -min(min_d, 1.2) * 1.6
                # 进「软余量带」（need ~ rr+safety=0.46）额外扣分，但不当成撞
                # —— 这是修「贴着障碍走时 DWA 全判撞、原地卡死」的关键
                s_soft = 0.0
                if min_d < need_soft:
                    s_soft = (need_soft - min_d) * 6.0 + 0.6
                s_v = abs(v - v_ref) * 2.5
                s_w = abs(w - w_ref) * 1.2
                s_smooth = abs(v - prev_v) * 0.5 + abs(w - prev_w) * 0.35
                # 该走不走（v_ref 明显>0 却选原地停）罚
                s_stop = 0.4 if (v < 0.02 and v_ref > 0.03) else 0.0
                score = (s_goal + s_head + s_dev + s_clear + s_soft + s_v + s_w
                         + s_smooth + s_stop)
                if best is None or score < best[0]:
                    best = (score, v, w, min_d, dev)

        if best is None:
            # 候选全撞：只原地转（找不撞方向）
            best_w = None
            for w in [round(w_ref + k * self.w_span / 3.0, 3) for k in (-3, 3, -2, 2, -1, 1, 0)]:
                w = float(np.clip(w, -w_max, w_max))
                x = y = th = 0.0
                ok = True
                for _ in range(int(0.6 / self.dt)):
                    x += 0.05 * math.cos(th) * self.dt
                    y += 0.05 * math.sin(th) * self.dt
                    th += w * self.dt
                    if len(P) and float(np.min(np.hypot(P[:, 0] - x, P[:, 1] - y))) < need:
                        ok = False
                        break
                if ok:
                    best_w = w
                    break
            if best_w is None:
                return 0.0, 0.0, dict(reason="完全堵死（转也转不动）", fail=True)
            return 0.0, best_w, dict(reason=f"原地转 w={best_w:+.2f}", fail=True)

        score, v, w, min_d, dev = best
        # 停滞即交回 VFH：想走（v_ref>0.03）却选出原地停，交 VFH/重规划处理，
        # 不能当成「正常 DWA 结果」让调用方以为在走（旧代码 fail=False → 原地卡死）
        stalled = (v < 0.02 and v_ref > 0.03 and abs(w) < 0.05)
        return v, w, dict(reason=f"dwa v={v:.2f} w={w:+.2f} 偏{dev:.2f}m 余量{min_d:.2f}m",
                          clear=min_d, dev=dev, score=score, fail=bool(stalled))


class VFH:
    """反应式：360° 扇区取最近 -> 找最宽空扇区 -> 朝最接近目标的方向走。"""

    def __init__(self, robot_radius=0.28, safety=0.20, sector_deg=5.0,
                 max_range=3.0, min_pass_width=0.70, a_lat_max=0.55):
        self.rr = float(robot_radius)
        self.safety = float(safety)
        self.sector = math.radians(sector_deg)
        self.nbin = int(round(2 * math.pi / self.sector))
        self.max_range = float(max_range)
        self.min_pass_width = float(min_pass_width)
        self.a_lat_max = float(a_lat_max)

    def compute(self, cloud_body, goal_dir_body, v_max=SPEED_V_START, w_max=SPEED_W_START):
        if cloud_body is None or len(cloud_body) < 20:
            v = min(0.35 * v_max, v_max)
            w = float(np.clip(goal_dir_body * 0.8,
                              -curv_limit_w(w_max, v, self.a_lat_max), 
                              curv_limit_w(w_max, v, self.a_lat_max)))
            return v, w, dict(reason="点太少")
        P = cloud_body
        r = np.hypot(P[:, 0], P[:, 1])
        keep = (r > self.rr * 0.85) & (r < self.max_range)
        P, r = P[keep], r[keep]
        if len(P) < 15:
            v = min(0.45 * v_max, v_max)
            w = float(np.clip(goal_dir_body * 1.0,
                              -curv_limit_w(w_max, v, self.a_lat_max),
                              curv_limit_w(w_max, v, self.a_lat_max)))
            return v, w, dict(reason="视野空旷")
        th = np.arctan2(P[:, 1], P[:, 0])
        bins = ((th + math.pi) / self.sector).astype(np.int32) % self.nbin
        near = np.full(self.nbin, self.max_range, dtype=np.float32)
        np.minimum.at(near, bins, r.astype(np.float32))
        need = self.rr + self.safety
        strength = np.where(near < need, 1.0,
                            np.clip((self.max_range - near) / (self.max_range - need), 0.0, 1.0))
        ok = strength < 0.45
        if not ok.any():
            return 0.0, 0.0, dict(reason="全向被堵")
        pad = np.concatenate([ok, ok])
        best_len = best_start = cur = 0
        for i in range(2 * self.nbin):
            if pad[i]:
                cur += 1
                if cur > best_len:
                    best_len = cur
                    best_start = i - cur + 1
            else:
                cur = 0
        best_len = min(best_len, self.nbin)
        angles = [(((best_start + k) % self.nbin + 0.5) * self.sector) - math.pi
                  for k in range(best_len)]
        if not angles:
            return 0.0, 0.0, dict(reason="没有可走扇区")
        goal = float(np.clip(goal_dir_body, -math.pi, math.pi))
        center = angles[len(angles) // 2]
        pick = min(angles, key=lambda a: abs(wrap_angle(a - goal)) + 0.35 * abs(wrap_angle(a - center)))
        i_pick = int(((pick + math.pi) / self.sector)) % self.nbin
        clear = float(near[i_pick]) - self.rr
        if best_len * self.sector * max(0.5, clear) < self.min_pass_width:
            v = 0.0
        else:
            v = float(np.clip((clear - 0.15) / 0.9, 0.0, 1.0)) * v_max
        w = float(np.clip(pick * 1.6,
                          -curv_limit_w(w_max, v, self.a_lat_max),
                          curv_limit_w(w_max, v, self.a_lat_max)))
        if abs(pick) > math.radians(45):
            v = min(v, 0.35 * v_max)
        return v, w, dict(reason=f"vfh 通道 {math.degrees(best_len * self.sector):.0f}° 余量 {clear:.2f}m",
                          clear=clear)
