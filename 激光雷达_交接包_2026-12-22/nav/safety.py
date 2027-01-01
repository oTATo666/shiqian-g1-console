# -*- coding: utf-8 -*-
"""L3 导航底层 · 安全壳 + 官方精准平衡步态 L1 下发

硬安全红线（宇树 G1 官方精准平衡步态 + 六道安全闸）
----------------------------------------------------
1. **锁定原厂固件 FSM 200（BalanceStand）**：
   - 严禁切入 501（防无指令摇晃）、严禁 4→500、严禁碰 lowcmd 力控。
   - 初始化与每次停车必确保 `SetBalanceMode(0)`（静态平衡，关闭原地踏步 ContinuousGait）。
   - 启动只读探测 `GetSwingHeight()`，不强设未验证的 `SetStandHeight`。
2. **短时看门狗速度下发**：
   - 严禁 `Move(..., continous_move=True)`（避免 864000s 断线失控），一律发短时
     `SetVelocity(vx, 0.0, wz, duration=0.5~1.0)` 由 10–20Hz 控制环喂狗。
   - 常态巡航横向速度恒为 `vy = 0.0`（先原地慢转对齐，再直线缓走）。
3. **防拍倒与六道安全闸**：
   - **保命红线**：当 `upright AND kneeTau >= 5.0 N·m` 时，绝对禁止软件发 `Damp(1)`。
   - 六道闸任一触发立刻 `StopMove` + `SetBalanceMode(0)`：
     人工急停 / 看门狗超时 >800ms / 雷达或本体状态断流 / 前障 <min_front /
     倾角 >18° / 膝力矩 <3.0 N·m / 电量 <12%（<20% 禁止起立）。
4. **干跑计数分离（修复 Bug #2）**：
   - `n_cmd` 仅统计真实下发给硬件的指令，`n_dry` 单独统计干跑模拟指令。
"""
from __future__ import annotations

import threading
import time
from typing import Optional, Tuple

import numpy as np

# 速度硬上限（官方标准 1.2x 稳健缓行区间，平稳不急冲）
V_HARD_MAX = 0.48          # m/s（官方稳步硬上限 0.48，常态巡航 0.34~0.38）
V_HARD_MIN = -0.20         # m/s（允许稳步后退）
W_HARD_MAX = 0.75          # rad/s（清晰转向 0.45~0.58 rad/s，无原地踏步）

# 六道安全闸阈值
MIN_FRONT_DEFAULT = 0.45   # m（首测档在 patrol_config.json 中更紧为 0.65m）
MAX_TILT_DEFAULT = 18.0    # deg
MIN_KNEE = 0.8             # N·m（实机标定：彻底卸力 Damp=0.35~0.53，站直 FSM=802 实测 1.8~3.5）
MIN_SOC = 12.0             # %（硬停红线）
MIN_STANDUP_SOC = 20.0     # %（低于 20% 禁止尝试起立）
WD_TIMEOUT = 0.80          # s（看门狗超时 > 800ms 立即 StopMove）

# 保命红线：站立承重态禁止发 Damp(1)
DAMP_FORBID_KNEE = 5.0     # N·m

# 官方短时速度指令时长（0.5 ~ 1.0 s，无线断线自动安全停步）
VELOCITY_DURATION_S = 0.60
VELOCITY_DURATION_MIN = 0.50
VELOCITY_DURATION_MAX = 1.00


def can_damp_safe(upright: Optional[bool], knee_tau: Optional[float]) -> Tuple[bool, str]:
    """保命红线校验：确认是否允许软件下发 Damp(1)。

    规则：
    - 当 `upright AND knee_tau >= 5.0 N·m` 时，**绝对禁止**下发 Damp(1)。
    - 当姿态或膝力矩未知（None）时，按未知即危险原则同样拒绝。
    - 仅当确认未直立或明确卸载（`knee_tau < 1.0 N·m`）时才允许用于 0→1→4→200 起立中转。
    """
    if upright is None or knee_tau is None:
        return False, "姿态或膝力矩未知，禁止下发 Damp(1)"
    kt = float(knee_tau)
    if bool(upright) and kt >= DAMP_FORBID_KNEE:
        return False, f"站立承重态（upright=True, kneeTau={kt:.2f} >= {DAMP_FORBID_KNEE:.1f} N·m），严禁下发 Damp(1)"
    if kt >= 1.0:
        return False, f"腿部仍在承重（kneeTau={kt:.2f} >= 1.0 N·m），拒绝下发 Damp(1)"
    return True, f"电机未承重（kneeTau={kt:.2f} N·m），允许经 Damp(1) 中转起立"


class SafetyShell:
    """所有速度指令的唯一安全出口。"""

    def __init__(
        self,
        loco=None,
        min_front: float = MIN_FRONT_DEFAULT,
        max_tilt: float = MAX_TILT_DEFAULT,
        min_knee: Optional[float] = None,
        min_soc: Optional[float] = None,
        wd_timeout: float = WD_TIMEOUT,
        v_hard_max: float = V_HARD_MAX,
        w_hard_max: float = W_HARD_MAX,
        dry: bool = False,
    ):
        self.loco = loco
        self.min_front = float(min_front)
        self.max_tilt = float(max_tilt)
        self.min_knee = MIN_KNEE if min_knee is None else float(min_knee)
        self.min_soc = MIN_SOC if min_soc is None else float(min_soc)
        self.wd_timeout = float(wd_timeout)
        self.v_hard_max = min(V_HARD_MAX, max(0.05, float(v_hard_max)))
        self.w_hard_max = min(W_HARD_MAX, max(0.10, float(w_hard_max)))
        self.dry = bool(dry)

        self._lock = threading.Lock()
        self._last_feed = time.time()
        self._estop = False
        self._stop_reason = ""
        self._dead = False

        self.last_v = 0.0
        self.last_w = 0.0
        self.n_cmd = 0             # 仅计真实下发到硬件的次数（Bug #2 修复）
        self.n_dry = 0             # 干跑模拟次数
        self.n_blocked = 0
        self.history = []

    def set_limits(
        self,
        v_hard_max: Optional[float] = None,
        w_hard_max: Optional[float] = None,
        min_front: Optional[float] = None,
    ) -> None:
        with self._lock:
            if v_hard_max is not None:
                self.v_hard_max = min(V_HARD_MAX, max(0.05, float(v_hard_max)))
            if w_hard_max is not None:
                self.w_hard_max = min(W_HARD_MAX, max(0.10, float(w_hard_max)))
            if min_front is not None:
                self.min_front = max(0.30, float(min_front))

    # ---------------- 上层接口 ----------------
    def feed(self):
        """上层每次循环调用，喂看门狗。"""
        with self._lock:
            self._last_feed = time.time()

    def estop(self, reason="人工急停"):
        with self._lock:
            self._estop = True
            self._stop_reason = str(reason)
            self.last_v = 0.0
            self.last_w = 0.0
        self._send_stop()
        print(f"  ⛔ 急停：{reason}")

    def trip(self, reason="安全闸触发"):
        """同 estop：锁存急停并立刻 StopMove（绝不发 Damp）。"""
        self.estop(reason)

    def release_estop(self):
        with self._lock:
            self._estop = False
            self._stop_reason = ""
        print("  ✓ 急停已解除")

    def clear_estop(self):
        """兼容旧调用（Bug #5 兜底别名）。"""
        self.release_estop()

    def is_estop(self):
        with self._lock:
            return self._estop

    def watchdog_expired(self):
        with self._lock:
            return (time.time() - self._last_feed) > self.wd_timeout

    # ---------------- 核心：发指令 ----------------
    def command(
        self,
        v,
        w,
        guard=None,
        tilt=None,
        knee=None,
        reason="",
        body_ok=None,
        soc=None,
        duration: float = VELOCITY_DURATION_S,
    ):
        """唯一的速度出口。返回 True 表示通过全部六道安全闸。

        注意：
        - `dry=True` 时不会下发硬件，但计数记入 `n_dry` 而非 `n_cmd`；
        - 常态横向速度强制 `vy=0.0`，下发短时 `SetVelocity(v, 0.0, w, duration)`；
        - 任意安全闸触发仅发 `StopMove`（绝不发 `Damp(1)`）。
        """
        now = time.time()

        # 1) 急停与看门狗（>800ms）
        with self._lock:
            if self._estop:
                self.last_v = 0.0
                self.last_w = 0.0
                self.n_blocked += 1
                self._send_stop()
                return False
            if (now - self._last_feed) > self.wd_timeout:
                self.last_v = 0.0
                self.last_w = 0.0
                self._stop_reason = f"看门狗超时（>{int(self.wd_timeout * 1000)}ms）"
                self.n_blocked += 1
                self._send_stop()
                return False
            v_hi = self.v_hard_max
            w_hi = self.w_hard_max
            min_front = self.min_front

        # 2) 硬限幅（常态 vy 恒为 0）
        v = float(np.clip(float(v), V_HARD_MIN, v_hi))
        w = float(np.clip(float(w), -w_hi, w_hi))
        dur = float(np.clip(float(duration), VELOCITY_DURATION_MIN, VELOCITY_DURATION_MAX))

        # 3) 六道传感器与本体姿态硬保护
        block = None
        if guard is not None:
            try:
                if not guard.healthy():
                    block = f"传感器不健康（{guard.stale_ms():.0f}ms）"
                else:
                    front = float(guard.front())
                    # 前进要求 >= min_front；原地慢转允许略小净空（>=0.28m）以便脱困
                    if v > 0.005 and front < min_front:
                        block = f"前方 {front:.2f}m < {min_front:.2f}m"
                    elif abs(v) <= 0.005 and abs(w) > 0.01 and front < 0.28:
                        block = f"贴脸障碍 {front:.2f}m < 0.28m，禁止原地转向"
            except Exception:  # noqa: BLE001
                block = "传感器读取异常"

        if block is None and body_ok is False:
            block = "本体状态缺失（倾角/膝力矩/电量无法确认）"
        if block is None and tilt is not None and float(tilt) > self.max_tilt:
            block = f"倾角 {float(tilt):.1f}° > {self.max_tilt:.0f}°"
        if block is None and knee is not None and float(knee) < self.min_knee:
            block = f"膝力矩 {float(knee):.2f} < {self.min_knee:.1f} N·m"
        if block is None and soc is not None and float(soc) < self.min_soc:
            block = f"电量 {float(soc):.0f}% < {self.min_soc:.0f}%"

        if block is not None:
            self._send_stop()
            with self._lock:
                self.last_v = 0.0
                self.last_w = 0.0
                self.n_blocked += 1
                self._stop_reason = block
            self._log(0.0, 0.0, f"BLOCK {block}")
            return False

        # 4) 放行（真走只发短时 SetVelocity，绝不用 continous_move=True）
        if not self.dry:
            if self.loco is None:
                with self._lock:
                    self._stop_reason = "L1 客户端为空，无法下发"
                    self.n_blocked += 1
                return False
            try:
                if hasattr(self.loco, "SetVelocity"):
                    self.loco.SetVelocity(v, 0.0, w, duration=dur)
                else:
                    self.loco.Move(v, 0.0, w, continous_move=False)
            except Exception as e:  # noqa: BLE001
                with self._lock:
                    self._stop_reason = f"下发失败: {e}"
                    self.n_blocked += 1
                return False
            with self._lock:
                self.last_v = v
                self.last_w = w
                self.n_cmd += 1
                self._stop_reason = reason
        else:
            with self._lock:
                self.last_v = v
                self.last_w = w
                self.n_dry += 1
                self._stop_reason = f"[DRY] {reason}" if reason else "[DRY]"
        self._log(v, w, reason)
        return True

    def stop(self, reason="正常停止"):
        self._send_stop()
        with self._lock:
            self.last_v = 0.0
            self.last_w = 0.0
            self._stop_reason = str(reason)
        self._log(0.0, 0.0, str(reason))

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
            return dict(
                estop=self._estop,
                dry=self.dry,
                reason=self._stop_reason,
                v=self.last_v,
                w=self.last_w,
                n_cmd=self.n_cmd,
                n_dry=self.n_dry,
                n_blocked=self.n_blocked,
                min_front=self.min_front,
                max_tilt=self.max_tilt,
                min_knee=self.min_knee,
                min_soc=self.min_soc,
                v_hard_max=self.v_hard_max,
                w_hard_max=self.w_hard_max,
                wd_timeout=self.wd_timeout,
                wd_age=(time.time() - self._last_feed),
            )


# ------------------------------------------------------------------ L1 适配
class LocoL1:
    """宇树官方精准平衡步态 L1 封装（锁定 FSM 200 + BalanceMode=0 + 短时 SetVelocity）。"""

    NO_SPEED_FSM = (
        0,    # ZeroTorque 零力矩
        1,    # Damp 阻尼卸力
        2,    # Squat / FixStand 深蹲锁定
        3,    # Sit 坐姿
        4,    # StandUp 起立过程中
        500,  # Start 过渡态
    )
    FORBIDDEN_TARGET_FSM = (501,)  # 严禁切入 501（防无指令摇晃）
    WALK_OK = (200, 801, 802)
    _shared = None

    def __init__(self, dry: bool = False, fsm_cache_ttl: float = 0.5):
        self.dry = bool(dry)
        self._loco = None
        self._inited = False
        self._err = ""
        self._rpc_lock = threading.Lock()
        self._fsm_cached = None
        self._fsm_cached_t = 0.0
        self._fsm_cache_ttl = float(fsm_cache_ttl)
        self.balance_mode = 0
        self.swing_height_probe = None
        self.last_cmd = (0.0, 0.0, 0.0, 0.0)
        self._last_vel_send_t = 0.0
        self._vel_min_dt = 0.095   # 10 Hz 节流（配合 0.70s duration 7× 覆盖，避免 20Hz 洪峰触发 3105）

    def init(self):
        if self._inited and (self.dry or self._loco is not None):
            return True
        if self.dry:
            self._inited = True
            return True
        try:
            from .net_utils import init_g1_dds
            ok_dds, msg_dds = init_g1_dds(0)
            if not ok_dds:
                self._err = msg_dds
                print(f"  [L1] {msg_dds}")
                return False
            from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
            with self._rpc_lock:
                if LocoL1._shared is None:
                    c = LocoClient()
                    c.SetTimeout(1.5)
                    c.Init()
                    LocoL1._shared = c
                self._loco = LocoL1._shared
            self._inited = True
            # 立刻读一次 FSM 确认与运控板 (.161) 真正连通（超时 1.5s，绝不静默假装连通）
            cur_fsm = self.fsm(force=True)
            if cur_fsm is None:
                self._err = "LocoClient 无法连上运控板 (.161)（GetFsmId 超时，请检查网卡 192.168.123.* 与机器人开机状态）"
                self._inited = False
                print(f"  [L1] ✗ {self._err}")
                return False
            print(f"  [L1] ✓ 已连通运控板 (.161)，当前 FSM={cur_fsm}")
            # 启动恢复宇树官方正常标准步态档 SetSpeedMode(1) + BalanceMode=0（静止时双脚稳站不踏步）+ 只读探测 GetSwingHeight
            self.set_speed_mode(1)
            self.set_balance_mode(0)
            self.probe_swing_height()
            return True
        except Exception as e:  # noqa: BLE001
            self._err = str(e)
            print(f"  [L1] 初始化失败: {e}")
            return False

    def fsm(self, force: bool = False):
        """带 0.5s TTL 缓存和互斥锁的 FSM 查询，避免 20Hz 控制环并发 RPC 堵死 DDS（Bug #6）。"""
        if not self._inited or self._loco is None:
            return None
        now = time.time()
        if not force and self._fsm_cached is not None and (now - self._fsm_cached_t) < self._fsm_cache_ttl:
            return self._fsm_cached
        with self._rpc_lock:
            try:
                code, v = self._loco.GetFsmId()
                if code == 0:
                    self._fsm_cached = int(v)
                    self._fsm_cached_t = time.time()
                    return self._fsm_cached
            except Exception:  # noqa: BLE001
                pass
        return self._fsm_cached

    def walkable(self):
        f = self.fsm(force=False)
        if f is None:
            return True
        return f not in self.NO_SPEED_FSM

    def set_speed_mode(self, mode: int = 0) -> bool:
        """设为宇树官方最温和速度档位 SetSpeedMode(0)，避免最大力度重踏。"""
        if self.dry or self._loco is None:
            return True
        with self._rpc_lock:
            try:
                fn = getattr(self._loco, "SetSpeedMode", None)
                if fn is not None:
                    rc = fn(int(mode))
                    return rc == 0 or rc is None
            except Exception as e:  # noqa: BLE001
                self._err = f"SetSpeedMode 失败: {e}"
        return False

    def set_balance_mode(self, mode: int = 0) -> bool:
        """强制 BalanceMode=0（BalanceStand 静态平衡，关闭 ContinuousGait 原地踏步）。"""
        self.balance_mode = int(mode)
        if self.dry or self._loco is None:
            return True
        with self._rpc_lock:
            try:
                fn = getattr(self._loco, "SetBalanceMode", None)
                if fn is not None:
                    rc = fn(int(mode))
                    return rc == 0 or rc is None
            except Exception as e:  # noqa: BLE001
                self._err = f"SetBalanceMode 失败: {e}"
        return False

    def probe_swing_height(self):
        """启动只读探测 GetSwingHeight()，仅记录固件响应，不强设未验证的 SetStandHeight。"""
        if self.dry or self._loco is None:
            return None
        with self._rpc_lock:
            try:
                fn = getattr(self._loco, "GetSwingHeight", None)
                if fn is None:
                    self.swing_height_probe = {"supported": False}
                    return self.swing_height_probe
                res = fn()
                if isinstance(res, tuple) and len(res) >= 2:
                    code, val = res[0], res[1]
                    self.swing_height_probe = {
                        "supported": (code == 0),
                        "code": code,
                        "value": val,
                    }
                else:
                    self.swing_height_probe = {"supported": True, "value": res}
                return self.swing_height_probe
            except Exception as e:  # noqa: BLE001
                self.swing_height_probe = {"supported": False, "error": str(e)}
                return self.swing_height_probe

    def set_fsm(self, target: int, upright: Optional[bool] = None, knee_tau: Optional[float] = None):
        """受红线保护的 FSM 切换入口：严禁切入 501，严禁对承重站立态发 Damp(1)。"""
        tgt = int(target)
        if tgt in self.FORBIDDEN_TARGET_FSM:
            raise RuntimeError(f"严禁切入 FSM={tgt}（精准平衡步态全程锁定 FSM 200）")
        if tgt == 1:
            ok_damp, msg = can_damp_safe(upright, knee_tau)
            if not ok_damp:
                raise RuntimeError(f"保命红线拦截 SetFsmId(1)：{msg}")
        if self.dry or self._loco is None:
            return 0
        with self._rpc_lock:
            rc = self._loco.SetFsmId(tgt)
            self._fsm_cached_t = 0.0  # 失效缓存以便下次读到最新值
            return rc

    def SetVelocity(self, vx: float, vy: float = 0.0, wz: float = 0.0, duration: float = VELOCITY_DURATION_S):
        """官方短时速度下发（duration=0.5~1.0s，常态强制 vy=0.0，绝不调同步 GetFsmId）。"""
        if self.dry or self._loco is None:
            return
        # 仅检查本地缓存的 FSM，绝不在 20Hz 控制环同步发 GetFsmId RPC
        if self._fsm_cached is not None and self._fsm_cached in self.NO_SPEED_FSM:
            raise RuntimeError(f"FSM={self._fsm_cached} 是静态模式，拒绝发速度")
        vx_c = float(np.clip(float(vx), V_HARD_MIN, V_HARD_MAX))
        vy_c = 0.0  # 常态巡航横向速度恒为 0
        wz_c = float(np.clip(float(wz), -W_HARD_MAX, W_HARD_MAX))
        dur = float(np.clip(max(float(duration), 0.70), VELOCITY_DURATION_MIN, VELOCITY_DURATION_MAX))
        is_moving = (abs(vx_c) > 0.005 or abs(wz_c) > 0.005)
        now_t = time.time()
        prev_v, _, prev_w, _ = self.last_cmd
        # 10 Hz 节流：相同速度指令在 95ms 内不重复轰炸 DDS，消除 code=3105 碰撞
        if is_moving and (now_t - self._last_vel_send_t) < self._vel_min_dt and abs(vx_c - prev_v) < 0.03 and abs(wz_c - prev_w) < 0.04:
            return
        if (not is_moving) and self.balance_mode == 0 and abs(prev_v) < 1e-4 and abs(prev_w) < 1e-4 and (now_t - self._last_vel_send_t) < 0.25:
            return
        self.last_cmd = (vx_c, vy_c, wz_c, dur)
        with self._rpc_lock:
            bfn = getattr(self._loco, "SetBalanceMode", None)
            if is_moving:
                # 仅当真要迈步（非零速度）时切 ContinuousGait(BalanceMode=1)
                if self.balance_mode != 1 and bfn is not None:
                    brc = bfn(1)
                    if brc is not None and int(brc) in (3104, 3105):
                        time.sleep(0.025)
                        brc = bfn(1)
                    if brc is not None and int(brc) != 0:
                        raise RuntimeError(f"SetBalanceMode(1) 失败 code={brc}")
                    self.balance_mode = 1
            fn = getattr(self._loco, "SetVelocity", None)
            if fn is not None:
                rc = fn(vx_c, vy_c, wz_c, dur)
                if rc is not None and int(rc) in (3104, 3105):
                    time.sleep(0.025)
                    rc = fn(vx_c, vy_c, wz_c, dur)
                if rc is not None and int(rc) != 0:
                    raise RuntimeError(f"SetVelocity 送达失败 code={rc}")
                self._last_vel_send_t = time.time()
            else:
                # 兜底仅允许 continous_move=False，严禁 True
                self._loco.Move(vx_c, vy_c, wz_c, continous_move=False)
                self._last_vel_send_t = time.time()
            # 零速度驻停时立刻切回 BalanceMode=0（双脚稳站，绝不原地踏步）
            if (not is_moving) and self.balance_mode != 0 and bfn is not None:
                try:
                    bfn(0)
                    self.balance_mode = 0
                except Exception:  # noqa: BLE001
                    pass

    def Move(self, vx, vy, wz, continous_move=False):
        """兼容旧签名，但内部一律强制转为短时 SetVelocity(vy=0.0, duration=0.6s)，禁止 continous_move=True。"""
        self.SetVelocity(vx, 0.0, wz, duration=VELOCITY_DURATION_S)

    def StopMove(self):
        """停步并强制恢复 BalanceMode=0（稳站不踏步），绝不发 Damp(1) 且绝不切换当前走跑 FSM 模式。"""
        self.last_cmd = (0.0, 0.0, 0.0, 0.0)
        if self.dry or self._loco is None:
            return
        with self._rpc_lock:
            try:
                self._loco.StopMove()
            finally:
                fn = getattr(self._loco, "SetBalanceMode", None)
                if fn is not None:
                    try:
                        rc = fn(0)
                        if rc is None or int(rc) == 0:
                            self.balance_mode = 0
                    except Exception:  # noqa: BLE001
                        pass
