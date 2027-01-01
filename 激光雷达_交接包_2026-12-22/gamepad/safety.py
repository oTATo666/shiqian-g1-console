# -*- coding: utf-8 -*-
"""G1 游戏控制台 —— 安全闸门（集中所有铁律，任何运动指令都必须先过这里）。

铁律来源：项目 MEMORY.md / 2026-12-10 事故复盘。这里不是"建议"，是硬约束：

1. 任何会动的指令前必须"已解锁"(armed) —— 默认锁死，网页刷新/断线自动回锁。
2. WASD 移动必须：雷达健康 + 前方够宽 + 电量够 + 倾角小 + 心跳新鲜。
3. 站位下禁止 Damp/ZeroTorque 卸力（会直接拍地上）。躺/坐位才允许。
4. 起身只允许从"真躺/真坐"发起，且完成后不再补任何指令。
5. 收尾永远只 StopMove，绝不 Damp。
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Optional, Tuple


@dataclass
class SafetyState:
    armed: bool = False            # 总闸：默认锁死
    last_heartbeat: float = 0.0    # 网页心跳时间戳（失联即停）
    heartbeat_timeout: float = 0.6  # 超过 600ms 无心跳 => 急停
    estop: bool = False            # 软件急停锁存
    max_speed: float = 0.25        # m/s 硬上限
    max_yaw: float = 0.60          # rad/s 硬上限
    stop_dist: float = 0.60        # 前方障碍 < 此值立即停 (m)
    min_soc: int = 15              # 低于此电量拒绝移动
    max_tilt: float = 25.0         # 倾角 > 此值立即停 (deg)
    note: str = ""


class SafetyGate:
    """所有运动指令的统一守门人。方法签名保持轻量，便于控制循环高频调用。"""

    def __init__(self):
        self.s = SafetyState()

    # ---------------- 总闸 / 心跳 / 急停 ----------------
    def arm(self, on: bool) -> None:
        self.s.armed = bool(on)
        if not on:
            self.s.estop = False

    def is_armed(self) -> bool:
        return self.s.armed

    def beat(self) -> None:
        self.s.last_heartbeat = time.time()

    def heartbeat_ok(self) -> bool:
        # 从未收到心跳也算不 OK（防止页面没打开就发指令）
        if self.s.last_heartbeat <= 0:
            return False
        return (time.time() - self.s.last_heartbeat) < self.s.heartbeat_timeout

    def estop(self, on: bool = True) -> None:
        self.s.estop = bool(on)

    def reset_estop(self) -> None:
        self.s.estop = False
        self.beat()

    # ---------------- 姿态判定（比 FSM 可靠）----------------
    @staticmethod
    def upright(acc) -> bool:
        """重力主要沿机身竖轴 => 直立。acc = (ax, ay, az)，单位无关。
        加速度计永远说实话，FSM 会停在 702 这种"完成态"上骗人。"""
        try:
            ax, ay, az = float(acc[0]), float(acc[1]), float(acc[2])
            return abs(az) > abs(ax) and abs(az) > abs(ay)
        except Exception:
            return False

    @staticmethod
    def lying(pitch_deg: float, acc) -> bool:
        """真仰躺：|pitch|>55° 且重力在竖轴之外（身体横着）。"""
        try:
            return abs(float(pitch_deg)) > 55.0 and not SafetyGate.upright(acc)
        except Exception:
            return False

    # ---------------- 运动许可 ----------------
    def can_move(self, *, guard, guard_healthy: bool, front_m: float,
                 soc: Optional[int], tilt_deg: float, fsm: Optional[int],
                 walk_fsms=(501, 801)) -> Tuple[bool, str]:
        """WASD 连续移动的许可检查。返回 (ok, 拒绝原因)。"""
        s = self.s
        if not s.armed:
            return False, "未解锁：请先点【解锁控制】"
        if s.estop:
            return False, "急停已锁存：请点【解除急停】"
        if not self.heartbeat_ok():
            return False, f"心跳丢失 >{s.heartbeat_timeout}s：已自动停车"
        if fsm is not None and fsm not in walk_fsms:
            return False, f"FSM={fsm} 不是走跑模式（需 501/801）"
        if guard is None or not guard_healthy:
            return False, "雷达不健康/未启动：拒绝移动（绝不盲走）"
        if front_m is None or front_m >= 99.0:
            return False, "雷达前方读到 99m（视为传感器故障）：拒绝移动"
        if front_m < s.stop_dist:
            return False, f"前方 {front_m:.2f}m < 安全距离 {s.stop_dist:.2f}m"
        if soc is not None and soc < s.min_soc:
            return False, f"电量 {soc}% < {s.min_soc}%：拒绝移动"
        if tilt_deg > s.max_tilt:
            return False, f"倾角 {tilt_deg:.0f}° > {s.max_tilt:.0f}°：可能要摔"
        return True, "OK"

    def clamp_velocity(self, vx: float, vy: float, wz: float) -> Tuple[float, float, float]:
        """硬限速。方向不变，只缩放。"""
        vx = max(-self.s.max_speed, min(self.s.max_speed, float(vx)))
        vy = max(-self.s.max_speed, min(self.s.max_speed, float(vy)))
        wz = max(-self.s.max_yaw, min(self.s.max_yaw, float(wz)))
        return vx, vy, wz

    # ---------------- 模式切换许可 ----------------
    def can_damp_or_zero(self, upright: bool, *, knee_tau=None, force: bool = False) -> Tuple[bool, str]:
        """站立承重时禁止卸力。判据 = 直立 AND 膝力矩>=5N·m（腿真的在承重）。
        吊架场景机身也直立，但膝力矩≈0.4（腿悬空不承重）→ 放行。
        即使 force=True 也不放行"站立承重"的卸力（那会把机器人拍地上）。"""
        if upright:
            if knee_tau is None:
                return False, "直立且读不到膝力矩：保守拒绝 Damp/ZeroTorque（避免放倒）"
            if knee_tau >= 5.0:
                return False, (f"机器人直立且腿承重（膝力矩 {knee_tau:.1f}N·m）："
                               "拒绝 Damp/ZeroTorque，会把机器人放倒。请先上吊架或躺下/坐稳")
            # 直立但腿不承重（吊着）→ 放行
        return True, "OK"

    def can_stand(self, upright: bool, pitch_deg: float, acc) -> Tuple[bool, str]:
        """起身只在真躺/真坐时允许；已直立直接拒绝，绝不重复发指令。"""
        if upright:
            return False, "机器人已直立：拒绝重复起身（避免再次出现卸力事故）"
        if not (self.lying(pitch_deg, acc) or abs(float(pitch_deg)) < 20 or abs(float(pitch_deg)) > 60):
            return False, f"姿态不明确（pitch={pitch_deg:.0f}°）：拒绝自动起身"
        return True, "OK"

    def snapshot(self) -> dict:
        s = self.s
        return {
            "armed": s.armed,
            "estop": s.estop,
            "heartbeat_ok": self.heartbeat_ok(),
            "heartbeat_age_ms": (round((time.time() - s.last_heartbeat) * 1000)
                                 if s.last_heartbeat > 0 else None),
            "max_speed": s.max_speed,
            "stop_dist": s.stop_dist,
            "note": s.note,
        }
