# -*- coding: utf-8 -*-
"""速度上限单一真源（Single Source of Truth）

★ 2026-12-28 建立。此前工程里速度上限有 4 份互相打架的副本：
    · nav/local_avoid.py  V_MAX=0.15 / W_MAX=0.30（"待定降速"）
    · nav/safety.py       V_HARD_MAX=0.20 / W_HARD_MAX=0.40
    · lidar_nav/runner.py V_HW_MAX=0.60 / W_HW_MAX=0.50 / REAL_V_START=0.20
    · nav/controller.py   v_brk = sqrt(2*0.30*remain)
  现场表现：滑条拉到 0.25 实际只走 0.15。
  现在所有模块（nav / lidar_nav / 界面 / 标定脚本 / 剧本）都只引用这里。

官方 G1 高层运动服务 `LocoClient.Move(vx, vy, vyaw, continous_move)`：
    vx ∈ [-0.8, 1.0] m/s，vyaw ∈ [-0.5, 0.5] rad/s（逆时针为正）
这是不可突破的物理/接口边界，下面的 SPEED_* 只会在它里面再收紧。
"""
from __future__ import annotations

# 官方 Move 硬范围（不可越）
MOVE_VX_MIN = -0.80
MOVE_VX_MAX = 1.00
MOVE_VYAW_MAX = 0.50
# 反向：默认不倒退，需要时最多（小步脱困）
MOVE_VX_BACK = 0.30

# ---- 单一真源 ----
# ★ 2026-12-28 第二轮上调（用户：「限速有点低了吧」）：
#   原 0.20 / 0.40，仿真里直道明显偏慢。官方 Move 允许 vx∈[-0.8,1.0]，
#   这里把上限放到 0.80（留 0.2 余量）、默认起步 0.30。
#   w 的官方硬界就是 ±0.50，已到头（W_START 0.30→0.35 只是默认值）。
#   ★ 真机还没在 >0.25 标定过：上机先用 scripts/walk_calib.py 逐档确认，
#     滑条可以随时往下拉（下限 0.05），不允许超过这里的 SPEED_V_MAX。
SPEED_V_START = 0.30
SPEED_W_START = 0.35
# 允许上限（界面滑条最大 / 标定上限）
SPEED_V_MAX = 0.80
SPEED_W_MAX = 0.50
# 后退幅度上限
SPEED_V_BACK = 0.15
# 横移（左右平移）幅度上限（#14 可选后退/平移）：官方 Move 的 vy 范围 ±0.8？
# 保守取 0.12（G1 侧移很慢，且未标定，先给最小的）
SPEED_VY_MAX = 0.12

# 兼容旧名
V_HW_MAX = SPEED_V_MAX
W_HW_MAX = SPEED_W_MAX
REAL_V_START = SPEED_V_START
REAL_W_START = SPEED_W_START
V_MAX_DEFAULT = SPEED_V_START
W_MAX_DEFAULT = SPEED_W_START
V_HARD_MAX = SPEED_V_MAX
V_HARD_MIN = -SPEED_V_BACK
W_HARD_MAX = SPEED_W_MAX

# 告警阈值（只显示不拦）
WARN_TILT_DEG = 18.0
WARN_KNEE_NM = 0.3
WARN_FRONT_M = 0.45
WARN_MIN_SOC = 12.0


def clip_v(v: float) -> float:
    """把线速度夹到 [-SPEED_V_BACK, SPEED_V_MAX]（前进上限 + 小步后退上限）。"""
    return float(max(-SPEED_V_BACK, min(SPEED_V_MAX, float(v))))


def clip_w(w: float) -> float:
    """把角速度夹到 [-SPEED_W_MAX, SPEED_W_MAX]。"""
    return float(max(-SPEED_W_MAX, min(SPEED_W_MAX, float(w))))


def clip_vy(vy: float) -> float:
    """把横移速度夹到 [-SPEED_VY_MAX, SPEED_VY_MAX]（机体系，左正）。"""
    return float(max(-SPEED_VY_MAX, min(SPEED_VY_MAX, float(vy))))
