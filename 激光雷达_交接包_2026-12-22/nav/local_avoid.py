# -*- coding: utf-8 -*-
"""L3 导航底层 · 精准平衡步态整形与局部避障（VFH 反应式 + DWA 局部规划）

核心改造（Phase 2）
-------------------
1. **温和速度甜蜜区**：
   - 默认最大线速 `V_MAX = 0.20 m/s`（由场景配置档细分：首测 0.16 / 室内 0.18 / 室外 0.20）；
   - 最小有效起步死区提升 `V_MIN_EFF = 0.08 m/s`（根治 12-14 B 组 `0.05 m/s` STUCK 卡死）；
   - 最大角速 `W_MAX = 0.30 rad/s`，常态巡航横移 `vy = 0.0`。
2. **软斜坡防跺脚**：
   - 线加速度默认 `a_v = 0.15 m/s²`（范围 0.12~0.18），角加速度 `a_w = 0.35 rad/s²`，
     并加入近零 S 型缓起（ease-in），禁止速度阶跃急刹重踏。
3. **先原地慢转对齐 → 再直线缓走**：
   - 当目标方位偏差超过 `turn_align_deg`（默认 28°）时，零线速原地慢转对准后再迈步。
4. **DWA / VFH / PurePursuit 全面响应场景档位动态限速**：
   - 切档时同步重建 `DWA.v_samples` / `w_samples`，不再把旧档位写死在构造函数里。
"""
from __future__ import annotations

import math

import numpy as np

V_MAX = 0.38         # 默认官方标准 1.2x 稳步巡航上限 m/s（无原地踏步）
V_MIN = -0.20        # 允许稳步后退
V_MIN_EFF = 0.20     # 最小有效迈步速度 m/s（稳稳跨过原地踏步死区）
W_MAX = 0.58         # rad/s（约 33°/s，清晰转向不甩头）
W_MIN_EFF = 0.26     # 最小有效转向死区 rad/s
A_V_DEFAULT = 0.28   # 软斜坡线加速度 m/s²（柔和起步不跺脚）
A_W_DEFAULT = 0.65   # 软斜坡角加速度 rad/s²
TURN_ALIGN_DEG = 24.0
V_STEP = 0.06
W_STEP = 0.12
PREDICT_T = 1.4      # 轨迹预测时长 s
DT = 0.10            # 轨迹离散步长 s


def _build_v_samples(v_max: float, v_min_eff: float = V_MIN_EFF):
    vm = max(0.10, float(v_max))
    ve = min(vm, max(0.08, float(v_min_eff)))
    step = max(0.04, round((vm - ve) / 4.0, 3)) if vm > ve + 0.02 else 0.04
    pts = [0.0, round(ve, 3)]
    cur = ve + step
    while cur < vm - 0.015:
        pts.append(round(cur, 3))
        cur += step
    if abs(pts[-1] - vm) > 0.005:
        pts.append(round(vm, 3))
    return pts


def _build_w_samples(w_max: float):
    wm = max(0.15, float(w_max))
    vals = sorted(set([
        -round(wm, 3),
        -round(wm * 0.60, 3),
        -round(wm * 0.25, 3),
        -round(wm * 0.12, 3),
        0.0,
        round(wm * 0.12, 3),
        round(wm * 0.25, 3),
        round(wm * 0.60, 3),
        round(wm, 3),
    ]))
    return vals


class SpeedLimit:
    """速度整形：软 S 型斜坡加速度限幅 + 最小有效起步死区保护。"""

    def __init__(
        self,
        v_max: float = V_MAX,
        w_max: float = W_MAX,
        a_v: float = A_V_DEFAULT,
        a_w: float = A_W_DEFAULT,
        v_min_eff: float = V_MIN_EFF,
        w_min_eff: float = W_MIN_EFF,
    ):
        self.v_max = float(v_max)
        self.w_max = float(w_max)
        self.a_v = float(a_v)
        self.a_w = float(a_w)
        self.v_min_eff = float(v_min_eff)
        self.w_min_eff = float(w_min_eff)
        self.v = 0.0
        self.w = 0.0

    def set_limits(
        self,
        v_max=None,
        w_max=None,
        a_v=None,
        a_w=None,
        v_min_eff=None,
        w_min_eff=None,
    ):
        if v_max is not None:
            self.v_max = float(v_max)
        if w_max is not None:
            self.w_max = float(w_max)
        if a_v is not None:
            self.a_v = max(0.05, float(a_v))
        if a_w is not None:
            self.a_w = max(0.10, float(a_w))
        if v_min_eff is not None:
            self.v_min_eff = max(0.0, float(v_min_eff))
        if w_min_eff is not None:
            self.w_min_eff = max(0.0, float(w_min_eff))

    def apply_deadzone(self, v: float, w: float):
        """最小有效起步死区提升：防止低速指令落入固件迈步死区（如 0.05 m/s STUCK）。"""
        v_out = float(v)
        w_out = float(w)
        if 0.005 < abs(v_out) < self.v_min_eff and self.v_max >= self.v_min_eff:
            v_out = math.copysign(self.v_min_eff, v_out)
        if abs(v_out) < 0.01 and 0.01 < abs(w_out) < self.w_min_eff and self.w_max >= self.w_min_eff:
            w_out = math.copysign(self.w_min_eff, w_out)
        return v_out, w_out

    def apply(self, v: float, w: float, dt: float, deadzone: bool = True):
        dt = max(1e-3, min(0.5, float(dt)))
        target_v = float(np.clip(float(v), V_MIN, self.v_max))
        target_w = float(np.clip(float(w), -self.w_max, self.w_max))
        if deadzone:
            target_v, target_w = self.apply_deadzone(target_v, target_w)
            target_v = float(np.clip(target_v, V_MIN, self.v_max))
            target_w = float(np.clip(target_w, -self.w_max, self.w_max))

        # S 型近零缓起权重（起步/换向更柔和，避免跺脚）
        s_scale_v = 0.80 + 0.20 * min(1.0, abs(self.v) / max(0.08, self.v_max))
        s_scale_w = 0.80 + 0.20 * min(1.0, abs(self.w) / max(0.12, self.w_max))
        max_dv = self.a_v * s_scale_v * dt
        max_dw = self.a_w * s_scale_w * dt

        dv = float(np.clip(target_v - self.v, -max_dv, max_dv))
        dw = float(np.clip(target_w - self.w, -max_dw, max_dw))
        self.v += dv
        self.w += dw
        # 归零吸附
        if abs(target_v) < 1e-4 and abs(self.v) < 0.008:
            self.v = 0.0
        if abs(target_w) < 1e-4 and abs(self.w) < 0.010:
            self.w = 0.0
        return self.v, self.w

    def reset(self):
        self.v = 0.0
        self.w = 0.0


class VFH:
    """向量场直方图反应式避障（支持先原地慢转对齐再直行）。"""

    def __init__(
        self,
        robot_radius: float = 0.30,
        safety: float = 0.25,
        sector_deg: float = 5.0,
        max_range: float = 3.0,
        min_pass_width: float = 0.75,
        v_max: float = V_MAX,
        w_max: float = W_MAX,
        turn_align_deg: float = TURN_ALIGN_DEG,
    ):
        self.rr = float(robot_radius)
        self.safety = float(safety)
        self.sector = math.radians(sector_deg)
        self.nbin = int(round(2 * math.pi / self.sector))
        self.max_range = float(max_range)
        self.min_pass_width = float(min_pass_width)
        self.v_max = float(v_max)
        self.w_max = float(w_max)
        self.turn_align_rad = math.radians(float(turn_align_deg))

    def set_limits(self, v_max=None, w_max=None, turn_align_deg=None):
        if v_max is not None:
            self.v_max = float(v_max)
        if w_max is not None:
            self.w_max = float(w_max)
        if turn_align_deg is not None:
            self.turn_align_rad = math.radians(float(turn_align_deg))

    def compute(self, cloud_body, goal_dir_body):
        """返回 (v, w, info)。"""
        if cloud_body is None:
            return 0.0, 0.0, dict(reason="无点云", mode="vfh")

        goal = float(_wrap(float(goal_dir_body)))
        P = cloud_body
        if len(P) < 30:
            w = float(np.clip(goal * 1.1, -self.w_max, self.w_max))
            if abs(goal) > self.turn_align_rad:
                return 0.0, w, dict(reason=f"空旷先对准({math.degrees(goal):+.0f}°)", mode="vfh", clear=9.9)
            return round(self.v_max * 0.78, 3), w, dict(reason=f"视野空旷({len(P)}点)", mode="vfh", clear=9.9)

        z = P[:, 2]
        if len(z) > 10:
            zlo, zhi = np.percentile(z, 5), np.percentile(z, 60)
            m = (z >= zlo) & (z <= zhi + 0.6)
            if m.sum() >= 30:
                P = P[m]
        r = np.hypot(P[:, 0], P[:, 1])
        keep = (r > self.rr * 0.8) & (r < self.max_range)
        P = P[keep]
        r = r[keep]
        if len(P) < 20:
            w = float(np.clip(goal * 1.2, -self.w_max, self.w_max))
            if abs(goal) > self.turn_align_rad:
                return 0.0, w, dict(reason=f"空旷先对准({math.degrees(goal):+.0f}°)", mode="vfh", clear=9.9)
            return round(self.v_max * 0.85, 3), w, dict(reason="视野空旷", mode="vfh", clear=9.9)

        th = np.arctan2(P[:, 1], P[:, 0])
        bins = ((th + math.pi) / self.sector).astype(np.int32) % self.nbin
        near = np.full(self.nbin, self.max_range, dtype=np.float32)
        np.minimum.at(near, bins, r)

        need = self.rr + self.safety
        strength = np.where(near < need, 1.0, np.clip(
            (self.max_range - near) / (self.max_range - need), 0.0, 1.0))

        # 1) 优先直通检查：如果目标方向本身（±12° 扇区）净空充足，直接直奔目标，绝不因侧面/后方有更大空腔而甩头打转！
        half_corridor_bins = max(2, int(round(math.radians(12.0) / self.sector)))
        goal_bin = int(((goal + math.pi) / self.sector)) % self.nbin
        goal_bins = [(goal_bin + k) % self.nbin for k in range(-half_corridor_bins, half_corridor_bins + 1)]
        goal_clear_raw = float(np.min(near[goal_bins]))
        if goal_clear_raw >= need + 0.20:
            pick = goal
            clear = goal_clear_raw - self.rr
            best_len = len(goal_bins)
            v = float(np.clip((clear - 0.15) / 0.75, 0.0, 1.0)) * self.v_max
            reason = f"直奔目标 余量 {clear:.2f}m"
        else:
            ok = strength < 0.45
            if not ok.any():
                return 0.0, 0.0, dict(reason="全向被堵", mode="vfh", blocked=True)

            # 2) 收集全部可用空腔（不再只留最大一个，避免后方空腔盖过前方通道导致 180° 来回甩头）
            pad = np.concatenate([ok, ok])
            valleys = []
            i = 0
            while i < self.nbin:
                if not ok[i]:
                    i += 1
                    continue
                if i > 0 and ok[i - 1]:
                    i += 1
                    continue
                j = i
                while j < i + self.nbin and pad[j]:
                    j += 1
                vlen = min(j - i, self.nbin)
                if vlen >= 3:
                    valleys.append((i, vlen))
                i = j
            if not valleys:
                # 退回最长片段
                best_len = 0
                best_start = 0
                cur = 0
                for idx_p in range(2 * self.nbin):
                    if pad[idx_p]:
                        cur += 1
                        if cur > best_len:
                            best_len = cur
                            best_start = idx_p - cur + 1
                    else:
                        cur = 0
                if best_len > 0:
                    valleys.append((best_start % self.nbin, min(best_len, self.nbin)))
            if not valleys:
                return 0.0, 0.0, dict(reason="没有可走扇区", mode="vfh", blocked=True)

            # 在全部合法空腔中挑最贴近目标的方向（只加轻微 0.08 居中偏置）
            best_pick = None
            best_score = 1e9
            best_len = 0
            for v_start, v_len in valleys:
                v_idxs = [(v_start + k) % self.nbin for k in range(v_len)]
                v_angs = [(((idx_a + 0.5) * self.sector) - math.pi) for idx_a in v_idxs]
                v_center = v_angs[len(v_angs) // 2]
                for a in v_angs:
                    sc = abs(_wrap(a - goal)) + 0.08 * abs(_wrap(a - v_center))
                    if sc < best_score:
                        best_score = sc
                        best_pick = a
                        best_len = v_len

            pick = best_pick
            i_pick = int(((pick + math.pi) / self.sector)) % self.nbin
            clear = float(near[i_pick]) - self.rr

            if best_len * self.sector * max(0.5, clear) < self.min_pass_width:
                v = 0.0
                reason = f"通道太窄 {best_len * self.sector * 180 / math.pi:.0f}°"
            else:
                v = float(np.clip((clear - 0.20) / 0.9, 0.0, 1.0)) * self.v_max
                reason = f"绕障通道 {best_len * self.sector * 180 / math.pi:.0f}° 余量 {clear:.2f}m"

        err = _wrap(pick)
        w = float(np.clip(err * 1.4, -self.w_max, self.w_max))
        # 先原地慢转对齐，再直线缓走
        if abs(err) > self.turn_align_rad:
            v = 0.0
            reason = f"原地对准 {math.degrees(err):+.0f}°"
        elif abs(err) > math.radians(15):
            v = min(v, self.v_max * 0.72)
        return v, w, dict(
            reason=reason,
            mode="vfh",
            clear=clear,
            pick_deg=math.degrees(pick),
            n_ok=best_len,
        )


class DWA:
    """动态窗口法局部规划（支持场景档动态采样集 + 先原地对准策略）。"""

    def __init__(
        self,
        robot_radius: float = 0.28,
        safety: float = 0.16,
        v_samples=None,
        w_samples=None,
        v_max: float = V_MAX,
        w_max: float = W_MAX,
        v_min_eff: float = V_MIN_EFF,
        turn_align_deg: float = TURN_ALIGN_DEG,
    ):
        self.rr = float(robot_radius)
        self.safety = float(safety)
        self.v_max = float(v_max)
        self.w_max = float(w_max)
        self.v_min_eff = float(v_min_eff)
        self.turn_align_rad = math.radians(float(turn_align_deg))
        self.v_samples = list(v_samples) if v_samples is not None else _build_v_samples(self.v_max, self.v_min_eff)
        self.w_samples = list(w_samples) if w_samples is not None else _build_w_samples(self.w_max)
        self.need = self.rr + self.safety

    def set_limits(self, v_max=None, w_max=None, v_min_eff=None, turn_align_deg=None):
        if v_max is not None:
            self.v_max = float(v_max)
        if w_max is not None:
            self.w_max = float(w_max)
        if v_min_eff is not None:
            self.v_min_eff = float(v_min_eff)
        if turn_align_deg is not None:
            self.turn_align_rad = math.radians(float(turn_align_deg))
        self.v_samples = _build_v_samples(self.v_max, self.v_min_eff)
        self.w_samples = _build_w_samples(self.w_max)

    def compute(self, cloud_body, path_body, prev_v, prev_w):
        """返回 (v, w, info)。"""
        if cloud_body is None:
            return 0.0, 0.0, dict(reason="无点云", mode="dwa", fail=True)
        if not path_body:
            return 0.0, 0.0, dict(reason="无路径", mode="dwa", fail=True)

        P = cloud_body
        r_all = np.hypot(P[:, 0], P[:, 1])
        keep = (r_all > self.rr * 0.85) & (r_all < 2.5)
        P = P[keep]
        if len(P) < 10:
            P = np.zeros((0, 3), dtype=np.float32)

        tgt = np.array(path_body[min(1, len(path_body) - 1)], dtype=float)
        look = tgt
        acc = 0.0
        for i in range(1, len(path_body)):
            acc += math.hypot(path_body[i][0] - path_body[i - 1][0],
                              path_body[i][1] - path_body[i - 1][1])
            look = np.array(path_body[i], dtype=float)
            if acc >= 0.6:
                break

        # 若前瞻点航向偏差过大：先原地慢转对齐，不边大舵边迈步（防止歪步/跺脚）
        look_ang = math.atan2(look[1], look[0])
        if abs(look_ang) > self.turn_align_rad:
            w_turn = float(np.clip(look_ang * 1.2, -self.w_max, self.w_max))
            if abs(w_turn) < W_MIN_EFF:
                w_turn = math.copysign(W_MIN_EFF, look_ang)
            return 0.0, w_turn, dict(
                reason=f"先原地对准({math.degrees(look_ang):+.0f}°)",
                mode="dwa_align",
                clear=9.9 if len(P) == 0 else float(np.min(np.hypot(P[:, 0], P[:, 1]))),
                fail=False,
            )

        # 加入连续比例纠偏候选角速度，避免离散 w 采样引起直线偏航/右偏
        w_track = float(np.clip(look_ang * 1.15, -self.w_max, self.w_max))
        w_cands = list(self.w_samples)
        if all(abs(w_track - wc) > 0.015 for wc in w_cands):
            w_cands.append(round(w_track, 3))

        best = None
        for v in self.v_samples:
            if v < 0:
                continue
            for w in w_cands:
                x = y = th = 0.0
                min_d = 9.9
                collided = False
                for _ in range(int(PREDICT_T / DT)):
                    x += v * math.cos(th) * DT
                    y += v * math.sin(th) * DT
                    th += w * DT
                    if len(P):
                        d = float(np.min(np.hypot(P[:, 0] - x, P[:, 1] - y)))
                        if d < min_d:
                            min_d = d
                        if d < self.need:
                            collided = True
                            break
                if collided:
                    continue
                d_look = math.hypot(look[0] - x, look[1] - y)
                end_ang = math.atan2(look[1] - y, look[0] - x)
                head_err = abs(_wrap(end_ang - th))

                # 强推进 + 强直线航向跟踪 + 仅在近距 (<0.65m) 温和避让，根治远侧障碍推着机器人往右偏与低速踏步
                progress_bonus = -3.0 * v
                s_goal = d_look * 2.4
                s_head = head_err * 2.2
                s_clear = 0.0 if min_d > 9 else -min(min_d, 0.65) * 0.50
                s_straight = abs(w) * 0.30 if (abs(look_ang) < 0.14 and min_d > 0.65) else 0.0
                s_smooth = abs(w - prev_w) * 0.25 + abs(v - prev_v) * 0.18

                if v < 0.02:
                    progress_bonus += 1.2

                score = s_goal + s_head + s_clear + s_straight + progress_bonus + s_smooth
                if best is None or score < best[0]:
                    best = (score, v, w, min_d, d_look)

        if best is None:
            # 贴脸全部碰撞时绝不强推前进：只检查能否原地慢转朝空旷侧调整
            return 0.0, 0.0, dict(reason="前方受阻，等待重规划/绕障", mode="dwa", fail=True)

        score, v, w, min_d, d_look = best
        return v, w, dict(
            reason=f"dwa v={v:.2f} w={w:+.2f} 余量{min_d:.2f}m",
            mode="dwa",
            clear=min_d,
            score=score,
            fail=False,
        )


class PurePursuit:
    """纯追踪：给路径和当前位姿，算温和平衡期望 (v, w)。"""

    def __init__(
        self,
        lookahead: float = 0.55,
        v_near: float = 0.14,
        v_far: float = V_MAX,
        w_max: float = W_MAX,
        turn_align_deg: float = TURN_ALIGN_DEG,
    ):
        self.L = float(lookahead)
        self.v_near = float(v_near)
        self.v_far = float(v_far)
        self.w_max = float(w_max)
        self.turn_align_rad = math.radians(float(turn_align_deg))

    def set_limits(self, v_max=None, w_max=None, turn_align_deg=None):
        if v_max is not None:
            vm = float(v_max)
            self.v_far = vm
            self.v_near = min(vm, max(V_MIN_EFF, vm * 0.78))
        if w_max is not None:
            self.w_max = float(w_max)
        if turn_align_deg is not None:
            self.turn_align_rad = math.radians(float(turn_align_deg))

    def compute(self, path_world, x, y, yaw):
        """path_world: [(x,y),...] 世界系；返回 (v, w, info)。"""
        if not path_world or len(path_world) < 2:
            return 0.0, 0.0, dict(reason="路径太短")
        P = np.array(path_world, dtype=float)
        d = np.hypot(P[:, 0] - x, P[:, 1] - y)
        i0 = int(np.argmin(d))
        acc = 0.0
        idx = i0
        for i in range(i0, len(P) - 1):
            acc += float(np.hypot(P[i + 1, 0] - P[i, 0], P[i + 1, 1] - P[i, 1]))
            idx = i + 1
            if acc >= self.L:
                break
        tx, ty = P[idx]
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        if dist < 0.12:
            return 0.0, 0.0, dict(reason="到点", arrive=True)
        c, s = math.cos(-yaw), math.sin(-yaw)
        bx = dx * c - dy * s
        by = dx * s + dy * c
        ang = math.atan2(by, bx)
        remain = float(np.sum(np.hypot(np.diff(P[i0:, 0]), np.diff(P[i0:, 1]))))

        # 偏差较大时先原地慢转对齐
        if abs(ang) > self.turn_align_rad:
            w = float(np.clip(ang * 1.2, -self.w_max, self.w_max))
            return 0.0, w, dict(reason=f"pp原地对准({math.degrees(ang):+.0f}°)", remain=remain)

        ld = max(0.15, math.hypot(bx, by))
        curvature = 2.0 * by / (ld * ld)
        v = self.v_far if dist > 1.0 else self.v_near
        if remain < 0.8:
            v = min(v, max(V_MIN_EFF, self.v_far * 0.70))
        if remain < 0.35:
            v = min(v, V_MIN_EFF)
        w = float(np.clip(v * curvature * 1.35, -self.w_max, self.w_max))
        return v, w, dict(reason=f"pp 剩余{remain:.2f}m 前视{ld:.2f}m", remain=remain)


def _wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a
