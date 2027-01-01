# -*- coding: utf-8 -*-
"""L3 导航底层 · 安全壳 + L1 下发

这是**最后一道闸**。前面所有算法算出来的 (v, w) 都必须经过这里才允许
真正发给 L1（`LocoClient.Move`）。

三层结构
--------
1. **看门狗**：如果上层（你的游戏 / 导航循环）超过 `wd_timeout` 没喂狗，
   立即 StopMove。防止"上层崩了但机器人还在走"。
2. **急停**：`estop()` 立刻 StopMove 并锁死，必须 `release_estop()` 才能再动。
3. **硬保护**：每帧检查
   - 前方最近距离 < `min_front` → 停（不是转弯，是停）
   - 倾角 > `max_tilt` → 停
   - 膝力矩 < `min_knee` → 停（腿不承重）
   - 速度超硬上限 → 截断

绝不做的事
----------
· **绝不发 Damp**。收尾只 StopMove。（702 事故教训，见 memory）
· **绝不在传感器不健康时放行**。数据断了就是"看不见"，必须停。
"""
from __future__ import annotations

import math
import threading
import time

import numpy as np

# ============================================================================
# ★★★ 2026-12-28 精简（用户第 19 条拍板：安全锁只留最重要的 5 条，其余降为告警）
#
#   保留的 5 条：
#     ① 绝不 Damp / 只 StopMove（写死在 _send_stop，永远只调 StopMove）
#     ② 急停 estop() 锁死，release_estop() 才解
#     ③ 看门狗：上层超过 wd_timeout 未 feed() → StopMove
#     ④ 传感器断流：guard.healthy() 为 False → StopMove（倾角/膝力矩/电量/前方
#        距离 == 只告警，不再拦；避障交给 DWA/VFH 自己绕）
#     ⑤ 硬限速：官方 Move 范围 vx∈[-0.8,1.0]、vyaw∈[-0.5,0.5]，
#        实际值取下方单一真源 SPEED_*（界面滑条只能往下调，不能超）
#
#   降级为「只显示告警、不拦」的：倾角、膝力矩、电量、前方 0.45m 硬停、FSM 黑名单。
#   原因：这五条里任何一条在正常姿势下都曾误停（膝力矩 1.2~1.8 也站得住；电量 28%
#   还能演示；前方 0.45m 在访客靠近时就把带路打断），现场表现为"机器人抽风/不动"，
#   而真正的避障由 DWA/VFH 负责。告警仍保留在 status()["warn"] 里可见。
# ============================================================================

# 官方 G1 高层运动服务 Move(vx, vy, vyaw) 的硬范围（不可突破，参数越界固件可能拒绝
# 或行为异常）。这是"官方文档允许的物理边界"。
MOVE_VX_MIN = -0.80
MOVE_VX_MAX = 1.00
MOVE_VYAW_MAX = 0.50
# 反向：官方 Move 只支持 vx∈[-0.8,1.0]，但默认不倒退（倒退容易绊倒访客）。
MOVE_VX_BACK_MAX = 0.30

# ★ 单一真源（Single Source of Truth）：速度上限定义在这里，全工程（nav/*、
#   lidar_nav/*、界面滑条、剧本、标定脚本）一律引用这套常量，禁止再在别处写死。
#   ★ 2026-12-28 第二轮上调（与 lidar_nav/core/speed.py 必须同值！）：
#     起步 v=0.30 / w=0.35；允许上限 v=0.80 / w=0.50（w 官方硬界就是 0.50）。
#     真机尚未在 >0.25 标定过：上机先用 scripts/walk_calib.py 逐档确认。
SPEED_V_START = 0.30
SPEED_W_START = 0.35
SPEED_V_MAX = 0.80
SPEED_W_MAX = 0.50
SPEED_V_BACK = 0.15          # 后退幅度上限（默认不倒退，需要时最多 0.15）
# 兼容旧名（旧代码、文档、自检脚本还引用 V_HARD_MAX / W_HARD_MAX）
V_HARD_MAX = SPEED_V_MAX
V_HARD_MIN = -SPEED_V_BACK
W_HARD_MAX = SPEED_W_MAX

# 告警阈值（只告警不拦，status()["warn"] 里体现）
WARN_TILT_DEG = 18.0
WARN_KNEE_NM = 0.3
WARN_FRONT_M = 0.45
WARN_MIN_SOC = 12.0
# MIN_SOC 现在只是告警阈值，不再硬停（兼容旧引用）
MIN_SOC = WARN_MIN_SOC


class SafetyShell:
    """所有速度指令的唯一出口。

    ★ 2026-12-28 精简后只在以下情况拒绝下发（返回 False）：
        急停 / 看门狗超时 / 传感器不健康。
      倾角、膝力矩、电量、前方距离、FSM 只做告警（warn），不再拦。
      速度硬限幅仍然生效（官方 Move 范围 + SPEED_* 单一真源）。
    """

    def __init__(self, loco=None, min_front=WARN_FRONT_M, max_tilt=WARN_TILT_DEG,
                 min_knee=WARN_KNEE_NM, min_soc=None, wd_timeout=0.6, dry=False):
        self.loco = loco
        # 以下五个阈值现在都是「告警阈值」，不参与拦截
        self.min_front = min_front
        self.max_tilt = max_tilt
        self.min_knee = min_knee
        self.min_soc = WARN_MIN_SOC if min_soc is None else min_soc
        self.wd_timeout = wd_timeout
        self.dry = dry

        self._lock = threading.Lock()
        self._last_feed = time.time()
        self._estop = False
        self._stop_reason = ""
        self._dead = False
        self._warn = []             # 最近一次 command() 的告警列表（只显示不拦）

        self.last_v = 0.0
        self.last_w = 0.0
        self.n_cmd = 0
        self.n_blocked = 0
        self.history = []          # 最近若干次判定，便于回放

    # ---------------- 上层接口 ----------------
    def feed(self):
        """上层每次循环调用，喂看门狗。"""
        with self._lock:
            self._last_feed = time.time()

    def estop(self, reason="人工急停"):
        with self._lock:
            self._estop = True
            self._stop_reason = reason
        self._send_stop()
        print(f"  ⛔ 急停：{reason}")

    def release_estop(self):
        with self._lock:
            self._estop = False
            self._stop_reason = ""
        print("  ✓ 急停已解除")

    def is_estop(self):
        with self._lock:
            return self._estop

    def watchdog_expired(self):
        with self._lock:
            return (time.time() - self._last_feed) > self.wd_timeout

    # ---------------- 核心：发指令 ----------------
    def command(self, v, w, guard=None, tilt=None, knee=None, reason="",
                body_ok=None, soc=None):
        """唯一的速度出口。返回 True 表示真的发出去了。

        ★ 2026-12-28 精简后：只有「急停 / 看门狗超时 / 传感器不健康」会拒绝；
          tilt / knee / soc / 前方距离 / body_ok 缺失 只记告警，不拦。
        """
        now = time.time()

        # 1) 急停
        with self._lock:
            if self._estop:
                self._send_stop()
                self.n_blocked += 1
                return False
            if (now - self._last_feed) > self.wd_timeout:
                self._send_stop()
                self._stop_reason = "看门狗超时"
                self.n_blocked += 1
                return False

        # 2) 硬限幅（唯一真源 SPEED_*；官方 Move 硬范围不可越）
        #    反向收紧到 -SPEED_V_BACK（默认不倒退，最多 0.15），与 local_avoid 对齐
        v = float(np.clip(v, -SPEED_V_BACK, min(MOVE_VX_MAX, SPEED_V_MAX)))
        w = float(np.clip(w, -min(MOVE_VYAW_MAX, SPEED_W_MAX),
                          min(MOVE_VYAW_MAX, SPEED_W_MAX)))

        # 3) 只拦「传感器不健康」；其余全部降级成告警
        warn = []
        block = None
        if guard is not None:
            try:
                if not guard.healthy():
                    block = f"传感器不健康（{guard.stale_ms():.0f}ms）"
                else:
                    f = guard.front()
                    if f < self.min_front:
                        warn.append(f"前方 {f:.2f}m < {self.min_front:.2f}m（告警）")
            except Exception:  # noqa: BLE001
                block = "传感器读取异常"
        if body_ok is False:
            warn.append("本体状态缺失（倾角/膝力矩无法读）")
        if tilt is not None and tilt > self.max_tilt:
            warn.append(f"倾角 {tilt:.1f}° > {self.max_tilt:.0f}°")
        if knee is not None and knee < self.min_knee:
            warn.append(f"膝力矩 {knee:.2f} < {self.min_knee:.1f}")
        if soc is not None and soc < self.min_soc:
            warn.append(f"电量 {soc:.0f}% < {self.min_soc:.0f}%")

        with self._lock:
            self._warn = warn[:]

        if block is not None:
            self._send_stop()
            with self._lock:
                self.n_blocked += 1
                self._stop_reason = block
            self._log(0, 0, f"BLOCK {block}")
            return False

        # 4) 放行
        if not self.dry:
            try:
                self.loco.Move(v, 0.0, w, continous_move=True)
            except Exception as e:  # noqa: BLE001
                self._stop_reason = f"下发失败: {e}"
                return False
        with self._lock:
            self.last_v = v
            self.last_w = w
            self.n_cmd += 1
            self._stop_reason = reason
        self._log(v, w, reason)
        return True

    def warn_text(self):
        """最近一次 command() 的告警列表（只显示不拦）。"""
        with self._lock:
            return list(self._warn)

    def stop(self, reason="正常停止"):
        self._send_stop()
        with self._lock:
            self._stop_reason = reason
        self._log(0, 0, reason)

    def _send_stop(self):
        if self.dry:
            return
        try:
            if self.loco is not None:
                self.loco.StopMove()
        except Exception:  # noqa: BLE001
            pass

    def _log(self, v, w, reason):
        with self._lock:
            self.history.append(dict(t=time.time(), v=v, w=w, reason=reason))
            if len(self.history) > 200:
                self.history = self.history[-200:]

    def status(self):
        with self._lock:
            return dict(estop=self._estop, reason=self._stop_reason,
                        v=self.last_v, w=self.last_w,
                        n_cmd=self.n_cmd, n_blocked=self.n_blocked,
                        warn=list(self._warn),
                        wd_age=(time.time() - self._last_feed))


# ------------------------------------------------------------------ L1 适配
class LocoL1:
    """把上层的 (vx, vy, wz) 转成 L1 的 LocoClient 调用。

    L1 = 固件运控（`LocoClient.Move`）。已跑通，这里只做薄封装：
    · 懒初始化，避免没硬件时直接崩
    · GetFsmId 检查：不在 200/501/801 就拒绝发速度

    ★ LocoClient 在**进程内复用**（模块级缓存）。
      每次 new 一个会重复走 RPC 注册，反复启停后偶发超时；
      而且 CreateClient 之类的初始化也不该重复做。
    """

    # ★★★ 2026-12-11 重大修正：白名单 → 黑名单。
    #
    #   原来写的是白名单 WALK_OK = (200, 501, 801)，不在白名单就拒绝发速度。
    #   实测这台机器走跑模式的 FSM 是 **802** —— 不在白名单里，
    #   于是 `Move()` 每次都 `raise RuntimeError`，
    #   **每一条速度指令都被自己的安全检查拦下，机器人一步都走不了**。
    #   用户报的"完全无法运动"就是这个，不是硬件问题、不是 dry 问题。
    #
    #   ★ 白名单的思路本身就是错的：固件的可走模式不止一个编号
    #     （200/500/501/801/802…… 机型/固件版本不同还会变），
    #     写白名单必然漏，而且漏了的表现是"静默拒绝"，最难查。
    #
    #   改成黑名单：只拦**明确不能发速度**的静态模式。
    #   其余一律放行 —— 真正该不该走得由安全壳的
    #   倾角/膝力矩/电量/障碍四道闸决定，不该由一个编号猜。
    NO_SPEED_FSM = (
        0,    # ZeroTorque 零力矩：电机不使能，发了也没用
        1,    # Damp 卸力：躺着/卸力中，发速度危险
        2,    # Squat/FixStand：深蹲锁定态，发速度会摔
        3,    # Sit 坐：坐着不能走
        4,    # StandUp 起立过程中：还没站稳
    )
    # 兼容旧引用
    WALK_OK = (200, 501, 801, 802)
    _shared = None

    def __init__(self, dry=False):
        self.dry = dry
        self._loco = None
        self._inited = False
        self._err = ""
        # ★ 2026-12-28：FSM 缓存（只读显示用，不再在 Move() 里同步 RPC）
        self._fsm_cache = None
        self._fsm_t = 0.0

    def init(self):
        if self._inited:
            return True
        if self.dry:
            # ★ 不再标记 _inited=True（那是假成功：没建客户端却报已初始化，
            #   切真走时会被 go_live 误以为已就绪）。dry 下 Move 本来就是 no-op。
            return True
        try:
            from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
            if LocoL1._shared is None:
                c = LocoClient()
                c.SetTimeout(10.0)
                c.Init()
                LocoL1._shared = c
            self._loco = LocoL1._shared
            self._inited = True
            return True
        except Exception as e:  # noqa: BLE001
            self._err = str(e)
            print(f"  [L1] 初始化失败: {e}")
            return False

    def fsm(self):
        """读固件 FSM（会走 RPC，慢）。仅供后台线程 2 Hz 刷新缓存。"""
        if self._loco is None:
            return None
        try:
            code, v = self._loco.GetFsmId()
            return v if code == 0 else None
        except Exception:  # noqa: BLE001
            return None

    def refresh_fsm(self):
        """后台线程调用：刷新 FSM 缓存（只读显示用）。"""
        f = self.fsm()
        if f is not None:
            self._fsm_cache = f
            self._fsm_t = time.time()
        return f

    def cached_fsm(self):
        """不触发 RPC 的 FSM 读取（给 status()/显示用）。超过 3 s 视为过期返回 None。"""
        if self._fsm_cache is None or time.time() - self._fsm_t > 3.0:
            return None
        return self._fsm_cache

    def walkable(self):
        # ★ 只做显示用（"当前 FSM 是不是静态模式"），不参与发速判定。
        f = self.cached_fsm()
        if f is None:
            return True
        return f not in self.NO_SPEED_FSM

    def Move(self, vx, vy, wz, continous_move=True):
        """★ 2026-12-28：不再每次调用 GetFsmId（那次 RPC 会抢 DDS，严重拖慢控制环）。
        FSM 只由后台线程 2 Hz 缓存供显示；能不能走由安全壳 5 条锁决定。"""
        if self.dry or self._loco is None:
            return
        vx = float(min(max(vx, -SPEED_V_BACK), min(MOVE_VX_MAX, SPEED_V_MAX)))
        wz = float(min(max(wz, -min(MOVE_VYAW_MAX, SPEED_W_MAX)),
                       min(MOVE_VYAW_MAX, SPEED_W_MAX)))
        self._loco.Move(vx, float(vy), wz, continous_move=continous_move)

    def StopMove(self):
        if self.dry or self._loco is None:
            return
        self._loco.StopMove()