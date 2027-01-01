# -*- coding: utf-8 -*-
"""L3 导航底层 · 局部避障（VFH 反应式 + DWA 局部规划）

为什么要两套
------------
· **DWA**：有地图、有全局路径时用。在速度空间 (v, ω) 里采样，
  预测 1.5 s 轨迹，挑"能走、离障碍远、贴路径"的那个。动作连贯、可预测，
  适合带访客走走廊。
· **VFH**：没地图/地图不可信/突然有人挡路时用。把 360° 点云按 5° 分箱，
  每箱取最近距离 → 极坐标直方图 → 找最宽的连续空闲扇区 → 朝它走。
  反应快、不需要位姿精度，但路线会绕，不适合长距离。

切换策略（在 controller 里实现）
------------------------------
· 有地图 + 有路径 + DWA 有解 → DWA
· DWA 连续 N 次无解 / 地图新鲜度差 / 位姿失效 → VFH
· VFH 跑一段时间后尝试回到 DWA

坐标系
------
全部用**机体系**（x 前，y 左，z 上）。点云来自 sensors.cloud_body()。
"""
from __future__ import annotations

import math

import numpy as np

# G1 实测速度上限。
# ★★★ 2026-12-14 大幅降速（用户反馈「有点使劲了吧，跺脚啊」）
#
#   原来 V_MAX=0.45 / a_v=0.9。实测现象：短距离（0.4 m）目标下，
#   机器人 0.2 s 就加到 0.45 m/s，然后又要立刻刹车 ——
#   表现就是"猛地迈一步、重重跺一脚"。
#   对接待场景来说完全没必要：访客就在旁边，走快只会吓人和跺脚。
#
#   调整原则：
#     · 上限降到 0.25 m/s（人正常步行约 1.2 m/s，这是很慢的陪走速度）
#     · 加速度降到 0.35（起步要"缓缓抬起"，不要窜）
#     · 转向也放慢（转身过快同样会跺）
#
# ★★★ 2026-12-14 第二轮降速：0.25 还是"高"
# -------------------------------------------------
#   用户第二次反馈「还是高」。实测 0.4 m 目标时：
#     t=2.7s  v=0.200  w=-0.150   ← 首帧就接近满速，而且带满舵转向
#     t=4.3s  v=0.100  w=+0.150   ← 立刻反向满舵，两秒内 yaw 从 0.2° 漂到 14.1°
#   也就是说 0.25 的上限下，DWA 采样集里 0.18~0.25 这几档**依然会被选中**，
#   机器人一迈步就是带速度带转向，看起来还是"使劲"。
#
#   这次不再靠公式收敛，直接把上限压到 0.15 m/s：
#     · 0.15 m/s ≈ 慢速陪走，重心左右摆动的幅度明显小
#     · a_v 0.35 → 0.25，达到 0.15 需要 0.6 s，起步是一段缓坡
#     · W_MAX 0.45 → 0.30（约 17°/s），转向不再一把到底
#   代价是 2 m 大概要走 15 s 左右，对接待场景完全可接受 ——
#   访客在旁边，慢比快重要。
# ★★★ 2026-12-28：速度上限单一真源 → 统一引用 nav/safety.py 的 SPEED_*
#   原来这里写了 V_MAX=0.15 / V_MIN=-0.10 / W_MAX=0.30（"待定降速"），
#   与 safety.py 的 V_HARD_MAX=0.20、lidar_nav 的 0.60、controller.py 的刹车
#   共 4 处打架，现场表现为"滑条拉到 0.25 实际只走 0.15"。现在只此一套。
from .safety import (
    SPEED_V_START as V_MAX,
    SPEED_V_BACK, SPEED_W_MAX as W_MAX,
    SPEED_V_MAX,
)
V_MIN = -SPEED_V_BACK
V_STEP = 0.04
W_STEP = 0.08
PREDICT_T = 1.4      # 轨迹预测时长 s
DT = 0.10            # 轨迹离散步长 s


class SpeedLimit:
    """速度整形：限幅 + 加速度限幅（防止指令突变导致机器人踉跄）。

    ★ 加速度是"跺脚"的直接原因，比速度上限更关键。
      a_v 保持 0.25：从 0 到 0.20 m/s 约 0.8 s，起步是平滑斜坡不是窜出去。
    """

    def __init__(self, v_max=V_MAX, w_max=W_MAX, a_v=0.35, a_w=0.8):
        self.v_max = v_max
        self.w_max = w_max
        self.a_v = a_v
        self.a_w = a_w
        self.v = 0.0
        self.w = 0.0

    def apply(self, v, w, dt):
        v = float(np.clip(v, V_MIN, self.v_max))
        w = float(np.clip(w, -self.w_max, self.w_max))
        # 斜率限制
        dv = np.clip(v - self.v, -self.a_v * dt, self.a_v * dt)
        dw = np.clip(w - self.w, -self.a_w * dt, self.a_w * dt)
        self.v += float(dv)
        self.w += float(dw)
        return self.v, self.w

    def reset(self):
        self.v = 0.0
        self.w = 0.0


class VFH:
    """向量场直方图反应式避障。

    参数说明
    --------
    robot_radius : 机身半径（含余量）。0.30 m
    safety       : 额外安全距离。0.25 m
    sector_deg   : 分箱宽度。5° → 72 箱
    """

    def __init__(self, robot_radius=0.30, safety=0.25, sector_deg=5.0,
                 max_range=3.0, min_pass_width=0.75):
        self.rr = robot_radius
        self.safety = safety
        self.sector = math.radians(sector_deg)
        self.nbin = int(round(2 * math.pi / self.sector))
        self.max_range = max_range
        self.min_pass_width = min_pass_width

    def compute(self, cloud_body, goal_dir_body):
        """返回 (v, w, info)。

        cloud_body : (N,3) 机体系点云，已去地面
        goal_dir_body : 目标在机体系下的方位角（弧度，0=正前，+左）

        返回的 v/w 是**期望值**，还要过 SpeedLimit 再下发。
        """
        # ★ 「没点云」和「看到很多点但都远」是两件事。
        #   前者不敢动；后者说明前方空旷，应该走。
        if cloud_body is None:
            return 0.0, 0.0, dict(reason="无点云", mode="vfh")

        P = cloud_body
        if len(P) < 30:
            # 点太少可能是真空旷，也可能传感器快没了。慢速试探，别完全停。
            # ★ 2026-12-28：统一由 SPEED_* 推（V_MAX 即起步值 0.20），
            #   不再写死 0.10/0.13 这类"拍脑袋值"。
            return min(0.10, V_MAX), float(np.clip(goal_dir_body * 0.8, -W_MAX, W_MAX)), \
                dict(reason=f"视野空旷({len(P)}点)", mode="vfh", clear=9.9)
        # 只用接近机身高度范围的点（去掉地面残留和很高的东西）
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
            # 视野内没东西 → 直接朝目标走，但限速（不超过起步上限）
            return min(0.13, V_MAX), float(np.clip(goal_dir_body * 1.2, -W_MAX, W_MAX)), \
                dict(reason="视野空旷", mode="vfh")

        th = np.arctan2(P[:, 1], P[:, 0])
        # 分箱取最近距离
        bins = ((th + math.pi) / self.sector).astype(np.int32) % self.nbin
        near = np.full(self.nbin, self.max_range, dtype=np.float32)
        np.minimum.at(near, bins, r)

        # 转成"障碍强度"：越近越强
        need = self.rr + self.safety
        strength = np.where(near < need, 1.0, np.clip(
            (self.max_range - near) / (self.max_range - need), 0.0, 1.0))

        # 找最宽的连续低强度扇区
        ok = strength < 0.45
        if not ok.any():
            return 0.0, 0.0, dict(reason="全向被堵", mode="vfh")

        # 循环处理，避免正后方/正前方断开
        pad = np.concatenate([ok, ok])
        best_len = 0
        best_start = 0
        cur = 0
        for i in range(2 * self.nbin):
            if pad[i]:
                cur += 1
                if cur > best_len:
                    best_len = cur
                    best_start = i - cur + 1
            else:
                cur = 0
        best_len = min(best_len, self.nbin)
        idxs = [(best_start + k) % self.nbin for k in range(best_len)]
        angles = [(((i + 0.5) * self.sector) - math.pi) for i in idxs]
        if not angles:
            return 0.0, 0.0, dict(reason="没有可走扇区", mode="vfh")

        # 在可走扇区里选最接近目标方向、且尽量居中的
        goal = float(np.clip(goal_dir_body, -math.pi, math.pi))
        center = angles[len(angles) // 2]

        def score(a):
            d_goal = abs(_wrap(a - goal))
            d_center = abs(_wrap(a - center))
            return d_goal + 0.35 * d_center

        pick = min(angles, key=score)

        # 该方向的实际余量
        i_pick = int(((pick + math.pi) / self.sector)) % self.nbin
        clear = float(near[i_pick]) - self.rr
        width = best_len * self.sector * 1.0   # 弧度转弧长近似，乘以半径更准

        # 扇区太窄就减速甚至停
        if best_len * self.sector * max(0.5, clear) < self.min_pass_width:
            v = 0.0
            reason = f"通道太窄 {best_len*self.sector*180/math.pi:.0f}°"
        else:
            # 余量越小越慢（不超过单一真源的起步速度 V_MAX）
            v = float(np.clip((clear - 0.20) / 0.9, 0.0, 1.0)) * V_MAX
            v = min(v, V_MAX)
            reason = f"通道 {best_len*self.sector*180/math.pi:.0f}° 余量 {clear:.2f}m"

        # 角速度：偏差大就转，偏差小就直走；转得越急越要减速
        err = _wrap(pick - 0.0)          # 选出来的方向就是机体系绝对朝向
        w = float(np.clip(err * 1.8, -W_MAX, W_MAX))
        if abs(err) > math.radians(50):
            v = min(v, 0.10)
        return v, w, dict(reason=reason, mode="vfh", clear=clear,
                          pick_deg=math.degrees(pick), n_ok=best_len)


class DWA:
    """动态窗口法局部规划。

    在 (v, w) 采样空间里挑轨迹，评分 = 目标对齐 + 障碍距离 + 贴路径 + 平滑。
    """

    def __init__(self, robot_radius=0.30, safety=0.22,
                 v_samples=None, w_samples=None):
        self.rr = robot_radius
        self.safety = safety
        # ★ 2026-12-28：采样集由单一真源 SPEED_* 生成，不再写死。
        #   档位细分到 0.03，让 DWA 有连续选择；最终仍受上层 v_max/w_max 截断。
        self.v_samples = v_samples or [round(k * 0.03, 2)
                                       for k in range(int(round(SPEED_V_MAX / 0.03)) + 1)]
        self.w_samples = w_samples or [round(k * 0.10, 2)
                                       for k in range(-int(round(W_MAX / 0.10)),
                                                      int(round(W_MAX / 0.10)) + 1)]
        self.need = self.rr + self.safety

    def compute(self, cloud_body, path_body, prev_v, prev_w):
        """返回 (v, w, info)。

        path_body : 全局路径在当前机体系下的点列 [(x,y), ...]，第一个是最近点
        """
        if cloud_body is None:
            return 0.0, 0.0, dict(reason="无点云", mode="dwa", fail=True)
        if not path_body:
            return 0.0, 0.0, dict(reason="无路径", mode="dwa", fail=True)

        # 路径前方最近障碍：DWA 所有轨迹都会"撞"的时候，
        # 说明障碍在预测时域之外但路径要穿过它。
        # 这时不能直接停，否则永远卡住 —— 用爬行速度继续试探。
        P = cloud_body
        r_all = np.hypot(P[:, 0], P[:, 1])
        keep = (r_all > self.rr * 0.85) & (r_all < 2.5)
        P = P[keep]
        if len(P) < 10:
            P = np.zeros((0, 3), dtype=np.float32)

        tgt = np.array(path_body[min(1, len(path_body) - 1)], dtype=float)
        # 远视点：路径上距离 0.6 m 处的点，这样不会一直盯着脚下
        look = tgt
        acc = 0.0
        for i in range(1, len(path_body)):
            acc += math.hypot(path_body[i][0] - path_body[i - 1][0],
                              path_body[i][1] - path_body[i - 1][1])
            look = np.array(path_body[i], dtype=float)
            if acc >= 0.6:
                break

        best = None
        for v in self.v_samples:
            if v < 0:
                continue
            for w in self.w_samples:
                # 前向模拟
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
                # 评分（越小越好）
                d_look = math.hypot(look[0] - x, look[1] - y)
                end_ang = math.atan2(look[1] - y, look[0] - x)
                head_err = abs(_wrap(end_ang - th))

                # ★ 关键：不能奖励"停着"。
                #   旧的 -v*0.9 让 v=0 永远占优，机器人会原地不动。
                #   改成对"走不够远"惩罚 + 给前进正奖励，让速度项只做微调。
                progress_bonus = -2.2 * v            # 走得快更好（负=更优）
                s_goal = d_look * 1.6
                s_head = head_err * 0.9
                s_clear = 0.0 if min_d > 9 else -min(min_d, 1.2) * 2.0
                s_smooth = abs(w - prev_w) * 0.25 + abs(v - prev_v) * 0.20

                # 原地不动只在"真的没路"时才该发生：加一个弱惩罚
                if v < 0.02:
                    progress_bonus += 1.0

                score = s_goal + s_head + s_clear + progress_bonus + s_smooth
                if best is None or score < best[0]:
                    best = (score, v, w, min_d, d_look)

        if best is None:
            # 所有轨迹都撞：不硬停，改用"最小可行的爬行"
            # 选一个不撞的角度 + 很小速度，让机器人有时间反应
            best_w = None
            for w in self.w_samples:
                x = y = th = 0.0
                okc = True
                for _ in range(int(0.6 / DT)):
                    x += 0.06 * math.cos(th) * DT
                    y += 0.06 * math.sin(th) * DT
                    th += w * DT
                    if len(P):
                        d = float(np.min(np.hypot(P[:, 0] - x, P[:, 1] - y)))
                        if d < self.need:
                            okc = False
                            break
                if okc:
                    best_w = w
                    break
            if best_w is None:
                return 0.0, 0.0, dict(reason="完全堵死", mode="dwa", fail=True)
            return 0.06, best_w, dict(reason=f"爬行脱困 w={best_w:+.2f}",
                                      mode="dwa", fail=False, clear=0.0)

        score, v, w, min_d, d_look = best
        return v, w, dict(reason=f"dwa v={v:.2f} w={w:+.2f} 余量{min_d:.2f}m",
                          mode="dwa", clear=min_d, score=score, fail=False)


class PurePursuit:
    """纯追踪：给路径和当前位姿，算期望 (v, w)。比 DWA 简单稳。

    ★ 2026-12-28：v_near/v_far 之前用 0.32/0.42，比 V_MAX(0.15) 还大，
      结果被 DWA 快速通道绕过把速度拉到 0.20+。现在一律以 V_MAX 为上限。
    """

    def __init__(self, lookahead=0.55, v_near=None, v_far=None):
        self.L = lookahead
        self.v_near = V_MAX if v_near is None else min(float(v_near), V_MAX)
        self.v_far = V_MAX if v_far is None else min(float(v_far), V_MAX)

    def compute(self, path_world, x, y, yaw):
        """path_world: [(x,y),...] 世界系；返回 (v, w, info)。"""
        if not path_world or len(path_world) < 2:
            return 0.0, 0.0, dict(reason="路径太短")
        P = np.array(path_world, dtype=float)
        # 找最近点索引
        d = np.hypot(P[:, 0] - x, P[:, 1] - y)
        i0 = int(np.argmin(d))
        # 往前找 lookahead 远的点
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
        # 转到机体系
        c, s = math.cos(-yaw), math.sin(-yaw)
        bx = dx * c - dy * s
        by = dx * s + dy * c
        # 曲率
        ld = max(0.15, math.hypot(bx, by))
        curvature = 2.0 * by / (ld * ld)
        v = self.v_far if dist > 1.2 else self.v_near
        # 剩余路径短就减速
        remain = float(np.sum(np.hypot(np.diff(P[i0:, 0]), np.diff(P[i0:, 1]))))
        if remain < 0.8:
            v = min(0.18, V_MAX)
        if remain < 0.35:
            v = min(0.10, V_MAX)
        w = v * curvature * 1.35
        w = float(np.clip(w, -W_MAX, W_MAX))
        return v, w, dict(reason=f"pp 剩余{remain:.2f}m 前视{ld:.2f}m", remain=remain)


def _wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a