# -*- coding: utf-8 -*-
"""L3 导航底层 · 核心控制器（精准平衡步态 + 动态绕障回线 + 场景档位 + 脱困恢复）

分层链路
--------
单一雷达源/感知(sensors + localizer) → 动态衰减建图(gridmap) → 全局规划与绕障回线(planner/A*)
    → 局部避障与先转后直走(local_avoid) → 软斜坡与死区整形(SpeedLimit)
    → 六道安全闸(SafetyShell) → 官方平衡步态 L1(LocoL1: FSM 200 + BalanceMode=0 + 短时 SetVelocity)
"""
from __future__ import annotations

import json
import math
import os
import threading
import time

import numpy as np

from .gridmap import GridMap
from .local_avoid import (
    A_V_DEFAULT,
    A_W_DEFAULT,
    DWA,
    PurePursuit,
    SpeedLimit,
    TURN_ALIGN_DEG,
    V_MAX,
    V_MIN_EFF,
    VFH,
    W_MAX,
    W_MIN_EFF,
    _wrap,
)
from .planner import AStar, path_length
from .safety import LocoL1, SafetyShell
from .sensors import SensorHub, attach_dds

_PATROL_CFG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "patrol_config.json")

_BUILTIN_PROFILES = {
    "ultra_safe_test": {
        "label": "首测稳步档（官方低速护驾）",
        "geofence_m": 3.0,
        "v_max": 0.28,
        "v_min_eff": 0.18,
        "v_hard": 0.34,
        "w_max": 0.45,
        "w_min_eff": 0.25,
        "w_hard": 0.60,
        "a_v": 0.24,
        "a_w": 0.55,
        "stop_dist_m": 0.60,
        "max_segment_m": 1.00,
        "inflation_m": 0.66,
        "turn_align_deg": 24.0,
        "yield_wait_s": 3.0,
        "surrounded_hold_s": 8.0,
        "recovery_stuck_s": 3.0,
        "recovery_max_attempts": 3,
    },
    "outdoor_test": {
        "label": "官方标准稳步档（1.2x缓行·无踏步）",
        "geofence_m": 8.0,
        "v_max": 0.38,
        "v_min_eff": 0.22,
        "v_hard": 0.46,
        "w_max": 0.58,
        "w_min_eff": 0.28,
        "w_hard": 0.75,
        "a_v": 0.30,
        "a_w": 0.68,
        "stop_dist_m": 0.55,
        "max_segment_m": 2.00,
        "inflation_m": 0.62,
        "turn_align_deg": 24.0,
        "yield_wait_s": 3.0,
        "surrounded_hold_s": 8.0,
        "recovery_stuck_s": 3.0,
        "recovery_max_attempts": 3,
    },
    "indoor_demo": {
        "label": "室内展厅官方稳步档",
        "geofence_m": 5.0,
        "v_max": 0.34,
        "v_min_eff": 0.20,
        "v_hard": 0.42,
        "w_max": 0.52,
        "w_min_eff": 0.26,
        "w_hard": 0.68,
        "a_v": 0.26,
        "a_w": 0.62,
        "stop_dist_m": 0.48,
        "max_segment_m": 1.50,
        "inflation_m": 0.54,
        "turn_align_deg": 24.0,
        "yield_wait_s": 5.0,
        "surrounded_hold_s": 10.0,
        "recovery_stuck_s": 3.0,
        "recovery_max_attempts": 3,
    },
}


def load_patrol_profiles(path: str = _PATROL_CFG_PATH) -> dict:
    """加载三套场景配置档（ultra_safe_test / outdoor_test / indoor_demo）。"""
    out = {k: dict(v) for k, v in _BUILTIN_PROFILES.items()}
    default_name = "ultra_safe_test"
    try:
        if os.path.exists(path):
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
            if isinstance(data, dict):
                default_name = str(data.get("default_profile") or default_name)
                profs = data.get("profiles") or {}
                for k, v in profs.items():
                    if isinstance(v, dict):
                        base = dict(out.get(k) or _BUILTIN_PROFILES["ultra_safe_test"])
                        base.update(v)
                        out[k] = base
    except Exception:  # noqa: BLE001
        pass
    return {"default_profile": default_name, "profiles": out}


class Navigator:
    def __init__(
        self,
        dry: bool = False,
        mode: str = "auto",
        res: float = 0.05,
        map_size: float = 14.0,
        inflation: float = 0.30,
        waypoints=None,
        profile: str = None,
        lidar_source=None,
        localizer=None,
    ):
        self.dry = bool(dry)
        self.mode = mode
        self.arrive_tol = 0.45
        self.arrive_min_move = 0.10
        self._goal_start = None

        self.hub = SensorHub(lidar_source=lidar_source, localizer=localizer)
        self.gm = GridMap(res=res, size_x=map_size, size_y=map_size, inflation=inflation)
        self.astar = AStar(self.gm, allow_unknown=False)
        self.dwa = DWA()
        self.vfh = VFH()
        self.pp = PurePursuit()
        self.limiter = SpeedLimit()
        self.l1 = LocoL1(dry=self.dry)
        self.shell = SafetyShell(loco=self.l1, dry=self.dry)

        self.waypoints = dict(waypoints or {})

        self._lock = threading.RLock()
        self._stop = False
        self._th = None
        self._fsm_th = None
        self._dds_sub = None

        # 场景配置档
        cfg = load_patrol_profiles()
        self._profiles = cfg["profiles"]
        self.profile_name = profile or cfg["default_profile"]
        self.profile_cfg = {}
        self.v_max_cfg = V_MAX
        self.w_max_cfg = W_MAX
        self.geofence_m = 0.0
        self.max_segment_m = 2.0
        self.yield_wait_s = 3.0
        self.surrounded_hold_s = 8.0
        self.recovery_stuck_s = 3.0
        self.recovery_max_attempts = 3
        self.home_pose = (0.0, 0.0, 0.0)

        # 目标、原参考线与动态绕行路径
        self.goal = None              # (x,y) 世界系
        self.goal_name = ""
        self._ref_path = []           # 原始虚拟线/参考路径（供绕障后平滑回线）
        self.path = []                # 当前执行路径（可能含动态绕障段）
        self.path_i = 0
        self.route = []
        self.detour_active = False
        self._replan_t = 0.0
        self._replan_every = 2.0

        # 建图与动态障碍衰减节流
        self._map_every = 0.20
        self._map_t = 0.0
        self._decay_t = 0.0

        # 状态
        self.state = "idle"           # idle/mapping/navigating/arrived/blocked/paused/manual/error
        self.msg = ""
        self.manual_v = 0.0
        self.manual_w = 0.0
        self.mode_now = "none"
        self.on_arrive = None
        self.trace = []
        self.t0 = time.time()

        # 脱困恢复（RECOVERY）与礼让状态机
        self.recovery_state = "none"  # none / yielding / recovering / failed
        self.recovery_attempts = 0
        self._recovery_until = 0.0
        self._recovery_w = 0.0
        self._yield_since = 0.0
        self._surrounded_since = 0.0
        self._progress_xy = None
        self._progress_yaw = None
        self._progress_t = 0.0

        # 主循环健康度 + FSM 缓存
        self._beat = 0.0
        self._loop_err = ""
        self._fsm_cache = None
        self._fsm_live = False
        self._fsm_t = 0.0
        self._fsm_ttl = 0.5
        self._last_t = time.time()
        self._dwa_fail = 0
        self._vfh_until = 0.0
        self._blocked_n = 0

        # 应用默认/指定场景档
        self.apply_profile(self.profile_name)

    # ---------------- 场景配置档切换 ----------------
    def available_profiles(self) -> dict:
        return {k: dict(v) for k, v in self._profiles.items()}

    def apply_profile(self, name: str):
        """切换场景配置档（ultra_safe_test / outdoor_test / indoor_demo）。"""
        key = str(name or "").strip()
        if key not in self._profiles:
            return False, f"未知场景档 '{key}'，可选：{list(self._profiles)}"
        p = dict(self._profiles[key])
        with self._lock:
            self.profile_name = key
            self.profile_cfg = p
            self.v_max_cfg = float(p.get("v_max", V_MAX))
            self.w_max_cfg = float(p.get("w_max", W_MAX))
            v_min_eff = float(p.get("v_min_eff", V_MIN_EFF))
            w_min_eff = float(p.get("w_min_eff", W_MIN_EFF))
            a_v = float(p.get("a_v", A_V_DEFAULT))
            a_w = float(p.get("a_w", A_W_DEFAULT))
            v_hard = float(p.get("v_hard", self.v_max_cfg + 0.04))
            w_hard = float(p.get("w_hard", self.w_max_cfg + 0.10))
            stop_dist = float(p.get("stop_dist_m", 0.55))
            turn_deg = float(p.get("turn_align_deg", TURN_ALIGN_DEG))
            infl = float(p.get("inflation_m", 0.30))

            self.geofence_m = float(p.get("geofence_m", 0.0))
            self.max_segment_m = float(p.get("max_segment_m", 2.0))
            self.yield_wait_s = float(p.get("yield_wait_s", 3.0))
            self.surrounded_hold_s = float(p.get("surrounded_hold_s", 8.0))
            self.recovery_stuck_s = float(p.get("recovery_stuck_s", 3.0))
            self.recovery_max_attempts = int(p.get("recovery_max_attempts", 3))

            self.limiter.set_limits(
                v_max=self.v_max_cfg,
                w_max=self.w_max_cfg,
                a_v=a_v,
                a_w=a_w,
                v_min_eff=v_min_eff,
                w_min_eff=w_min_eff,
            )
            self.dwa.set_limits(
                v_max=self.v_max_cfg,
                w_max=self.w_max_cfg,
                v_min_eff=v_min_eff,
                turn_align_deg=turn_deg,
            )
            self.vfh.set_limits(
                v_max=self.v_max_cfg,
                w_max=self.w_max_cfg,
                turn_align_deg=turn_deg,
            )
            self.pp.set_limits(
                v_max=self.v_max_cfg,
                w_max=self.w_max_cfg,
                turn_align_deg=turn_deg,
            )
            self.shell.set_limits(
                v_hard_max=v_hard,
                w_hard_max=w_hard,
                min_front=stop_dist,
            )
            self.gm.set_inflation(infl)
        return True, f"已切换至 {key}（{p.get('label', '')}）"

    def set_home(self, x=None, y=None, yaw=None):
        """设当前位置或指定坐标为 HOME 起点（电子围栏圆心）。"""
        if x is None or y is None:
            px, py, pyaw, _ = self.hub.pose()
            x, y, yaw = px, py, pyaw
        with self._lock:
            self.home_pose = (float(x), float(y), float(yaw or 0.0))
            self.waypoints["HOME"] = [float(x), float(y)]
        return self.home_pose

    # ---------------- 生命周期 ----------------
    def start(self) -> bool:
        print("[nav] 启动传感器 …")
        if not self.hub.start():
            self.state = "error"
            self.msg = f"传感器不可用：{self.hub._err}"
            print(f"[nav] ✗ {self.msg}")
            return False

        # 先接 DDS，再初始化 L1
        try:
            self._dds_sub = attach_dds(self.hub)
            print("[nav] DDS 已接入 rt/odommodestate")
        except Exception as e:  # noqa: BLE001
            print(f"[nav] ⚠ DDS 接入失败：{e}（将使用本地 Mid-360 扫描配准 + IMU 定位）")

        if not self.dry:
            if not self.l1.init():
                self.state = "error"
                self.msg = f"L1 初始化失败：{self.l1._err}"
                print(f"[nav] ✗ {self.msg}")
                return False

        t = time.time()
        while time.time() - t < 3.0 and not self.hub.pose_ready():
            if self.hub.localizer is not None and self.hub.use_localizer:
                self.hub.update_localizer(self.gm)
                break
            time.sleep(0.1)
        if not self.hub.pose_ready():
            print("[nav] ⚠ 未拿到里程计且定位未就绪 → 强制 VFH 模式")
            self.mode = "vfh"

        self._stop = False
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()
        if not self.dry:
            self._fsm_th = threading.Thread(target=self._fsm_worker, daemon=True)
            self._fsm_th.start()
        self.state = "mapping" if self.mode != "vfh" else "navigating"
        print(f"[nav] ✓ 就绪  profile={self.profile_name}  mode={self.mode}  {self.hub.describe()}")
        return True

    def stop(self):
        self._stop = True
        try:
            self.shell.stop("程序退出")
        except Exception:  # noqa: BLE001
            pass
        try:
            if self._dds_sub is not None:
                self._dds_sub.Close()
                self._dds_sub = None
        except Exception:  # noqa: BLE001
            pass
        self.hub.stop()

    # ---------------- 目标与路径设置 ----------------
    def _reset_recovery(self):
        self.recovery_state = "none"
        self.recovery_attempts = 0
        self._recovery_until = 0.0
        self._recovery_w = 0.0
        self._yield_since = 0.0
        self._surrounded_since = 0.0
        self._progress_xy = None
        self._progress_yaw = None
        self._progress_t = time.time()

    def set_goal(self, x, y, name="", ref_path=None):
        """设置世界系目标，自动恢复 auto 模式并清除手动残余速度（Bug #3 修复）。"""
        with self._lock:
            self.goal = (float(x), float(y))
            self.goal_name = name or f"({x:.1f},{y:.1f})"
            self._ref_path = [tuple(p) for p in ref_path] if ref_path else []
            self.path = list(self._ref_path) if self._ref_path else []
            self.path_i = 0
            self.detour_active = False
            self._replan_t = 0.0
            self.manual_v = 0.0
            self.manual_w = 0.0
            if self.mode == "manual":
                self.mode = "auto"
            self.state = "navigating"
            self.msg = f"目标 {self.goal_name}"
            self._reset_recovery()
            try:
                sx, sy, syaw, _ = self.hub.pose()
                self._goal_start = (sx, sy)
                self._progress_xy = (sx, sy)
                self._progress_yaw = syaw
            except Exception:  # noqa: BLE001
                self._goal_start = None
        print(f"[nav] 目标 → {self.goal_name}  ({x:.2f}, {y:.2f})")

    def set_path_line(self, points, name="虚拟线"):
        """跟踪一条已规划/手绘的世界系折线，支持中途遇障动态绕行并平滑切回原线。"""
        pts = [(float(p[0]), float(p[1])) for p in (points or [])]
        if not pts:
            return False, "路径点列为空"
        gx, gy = pts[-1]
        self.set_goal(gx, gy, name=name, ref_path=pts)
        return True, f"已载入 {name}（{len(pts)} 点）"

    def goto(self, name):
        if name not in self.waypoints:
            return False, f"没有航点 {name}，可用：{list(self.waypoints)}"
        x, y = self.waypoints[name]
        self.set_goal(x, y, name)
        return True, None

    def set_route(self, names):
        """多站路线。到一站自动去下一站。"""
        with self._lock:
            self.route = list(names)
            self.path = []
            self._ref_path = []
            self.path_i = 0
        if not self.route:
            return False, "路线为空"
        ok, err = self.goto(self.route[0])
        if not ok:
            return ok, err
        print(f"[nav] 路线：{' → '.join(self.route)}")
        return True, None

    def cancel(self):
        with self._lock:
            self.goal = None
            self.goal_name = ""
            self.path = []
            self._ref_path = []
            self.route = []
            self.path_i = 0
            self.detour_active = False
            self.state = "idle"
            self.msg = "已取消"
            self._reset_recovery()
        self.shell.stop("取消导航")

    def pause(self, why="暂停"):
        """停走但保留地图与传感器。"""
        with self._lock:
            self.goal = None
            self.goal_name = ""
            self.path = []
            self._ref_path = []
            self.route = []
            self.path_i = 0
            self.detour_active = False
            self.manual_v = self.manual_w = 0.0
            self.state = "paused"
            self.msg = why
            self._reset_recovery()
        try:
            self.shell.stop(why)
        except Exception:  # noqa: BLE001
            pass
        print(f"[nav] ⏸ 暂停：{why}（地图与传感器保留，可随时继续）")

    def resume(self):
        with self._lock:
            if self.state != "paused":
                return False, f"当前不是暂停态（state={self.state}）"
            self.state = "mapping" if self.mode != "vfh" else "navigating"
            self.msg = ""
        print("[nav] ▶ 已恢复")
        return True, "已恢复"

    def go_live(self):
        """将三道 dry 锁（nav.dry / l1.dry / shell.dry）按安全顺序全部对齐到真走（Bug #2 根治）。"""
        changed = []
        # 1) 先准备 l1 并确保底层客户端初始化成功，再打开 shell.dry
        try:
            l1 = getattr(self, "l1", None)
            if l1 is not None and getattr(l1, "dry", False):
                l1.dry = False
                if getattr(l1, "_loco", None) is None:
                    l1._inited = False
                changed.append("l1.dry→False")
        except Exception as e:  # noqa: BLE001
            return False, f"同步 l1.dry 失败：{e}"

        try:
            if self.l1 is not None and getattr(self.l1, "_loco", None) is None:
                if not self.l1.init():
                    # 初始化失败时保持 shell.dry 为真，避免半开状态
                    return False, f"L1 初始化失败：{getattr(self.l1, '_err', '?')}"
                if getattr(self.l1, "_loco", None) is None:
                    return False, "L1 初始化返回成功但客户端仍为空"
                changed.append("L1客户端已建立")
        except Exception as e:  # noqa: BLE001
            return False, f"L1 初始化异常：{type(e).__name__}: {e}"

        # 2) L1 确认就绪后再同步 nav.dry 与 shell.dry
        if self.dry:
            self.dry = False
            changed.append("nav.dry→False")
        if self.shell is not None and getattr(self.shell, "dry", False):
            self.shell.dry = False
            changed.append("shell.dry→False")

        # 3) 启动后台 FSM 读线程
        try:
            th = getattr(self, "_fsm_th", None)
            if th is None or not th.is_alive():
                self._fsm_th = threading.Thread(target=self._fsm_worker, daemon=True)
                self._fsm_th.start()
                changed.append("FSM读线程已启动")
        except Exception as e:  # noqa: BLE001
            return False, f"FSM 线程启动失败：{e}"

        msg = "已切真走（三锁对齐）：" + ("、".join(changed) if changed else "无需变更")
        print(f"[nav] {msg}")
        return True, msg

    # ---------------- 手动（游戏/对准直连） ----------------
    def set_velocity(self, v, w, manual=None):
        """设置手动速度（仍然过安全壳）。

        Bug #3 修复：传入 (0, 0) 刹车时不再强行劫持 mode='manual'，避免后续自动导航失效。
        """
        vf, wf = float(v), float(w)
        with self._lock:
            self.manual_v = vf
            self.manual_w = wf
            want_manual = bool(manual) if manual is not None else (abs(vf) > 1e-4 or abs(wf) > 1e-4)
            if want_manual and self.mode == "auto" and self.state not in ("navigating",):
                self.mode = "manual"

    def resume_auto(self):
        with self._lock:
            self.mode = "auto"
            if self.state == "manual":
                self.state = "idle"
            self.manual_v = self.manual_w = 0.0

    # ---------------- 主循环 ----------------
    def _loop(self):
        last_t = time.time()
        dwa_fail = 0
        vfh_until = 0.0

        while not self._stop:
            self._beat = time.time()
            try:
                self._one_iter(last_t, dwa_fail, vfh_until)
            except Exception as e:  # noqa: BLE001
                import traceback  # noqa: PLC0415
                self._loop_err = f"{type(e).__name__}: {e}"
                self.state = "error"
                self.msg = f"主循环异常：{self._loop_err}"
                print(f"[nav] ✗ 主循环异常（已停机）：{self._loop_err}")
                traceback.print_exc()
                try:
                    self.shell.stop("主循环异常")
                except Exception:  # noqa: BLE001
                    pass
                return
            last_t = self._last_t
            dwa_fail = self._dwa_fail
            vfh_until = self._vfh_until
            time.sleep(0.05)

    def _one_iter(self, last_t, dwa_fail, vfh_until, now=None):
        now = float(now if now is not None else time.time())
        dt = max(1e-3, now - last_t)
        self._last_t = now

        self.shell.feed()

        if not self.hub.healthy():
            self.shell.stop("传感器断流")
            self.state = "blocked"
            self.msg = f"传感器断流 {self.hub.age_ms():.0f}ms"
            self._blocked_n += 1
            self._dwa_fail, self._vfh_until = dwa_fail, vfh_until
            time.sleep(0.1)
            return

        if self.state == "blocked" and self.recovery_state != "failed":
            self.state = "navigating" if self.goal else "mapping"
            self.msg = f"传感器已恢复（中断 {self._blocked_n} 次）"

        # 若无新鲜 DDS odom，由本地 ScanMatcherLocalizer 融合 IMU+点云更新位姿
        if self.hub.localizer is not None and self.hub.use_localizer:
            self.hub.update_localizer(
                self.gm,
                vx=self.shell.last_v,
                vy=0.0,
                wz=self.shell.last_w,
                now=now,
            )

        # --- 建图与动态障碍衰减 ---
        if self.mode in ("auto", "astar"):
            if now - self._map_t >= self._map_every:
                Wp, _ = self.hub.cloud_world()
                if len(Wp):
                    self.gm.integrate(Wp, now=now)
                    px, py, _, _ = self.hub.pose()
                    self.gm.carve_free((px, py), Wp)
                    self.gm.clear_rays_free((px, py), Wp)
                self._map_t = now
            if now - self._decay_t >= 1.0:
                self.gm.decay_dynamic(now=now)
                self._decay_t = now

        x, y, yaw, t_pose = self.hub.pose()
        if t_pose > 0:
            self.trace.append((x, y))
            if len(self.trace) > 4000:
                self.trace = self.trace[-4000:]

        # --- 电子围栏检查（只停不发 Damp） ---
        if self.geofence_m > 0.0 and self.goal is not None:
            hx, hy, _ = self.home_pose
            dist_home = math.hypot(x - hx, y - hy)
            if dist_home > self.geofence_m:
                self.shell.stop(f"超出电子围栏（{dist_home:.2f}m > {self.geofence_m:.1f}m）")
                self.limiter.reset()
                self.state = "blocked"
                self.msg = f"超出电子围栏 {dist_home:.2f}m > {self.geofence_m:.1f}m"
                self._dwa_fail, self._vfh_until = dwa_fail, vfh_until
                return

        v = w = 0.0
        rsn = ""
        info = {}
        guard = _HubGuard(self.hub, self.gm)

        if self.mode == "manual":
            v, w = self.manual_v, self.manual_w
            rsn = "manual"
            self.mode_now = "manual"

        elif self.goal is None or self.recovery_state == "failed":
            v = w = 0.0
            self.mode_now = "blocked(recovery_failed)" if self.recovery_state == "failed" else "idle(no-goal)"
            rsn = self.msg if self.recovery_state == "failed" else "无目标，保持静止"

        else:
            # 更新进展计时（供卡滞/脱困判定）
            if self._progress_xy is None:
                self._progress_xy = (x, y)
                self._progress_yaw = yaw
                self._progress_t = now
            else:
                moved_prog = math.hypot(x - self._progress_xy[0], y - self._progress_xy[1])
                turned_prog = abs(_wrap(yaw - (self._progress_yaw or 0.0)))
                if moved_prog >= 0.04 or turned_prog >= math.radians(10.0):
                    self._progress_xy = (x, y)
                    self._progress_yaw = yaw
                    self._progress_t = now
                    if self.recovery_state == "recovering" and moved_prog >= 0.06:
                        self.recovery_state = "none"
                        self.recovery_attempts = 0

            # 检查当前路径是否因环境变化被新障碍挡住 → 立即触发动态绕行 + 回线
            path_blocked = False
            if self.path and self.mode in ("auto", "astar"):
                clear_ok, _ = self.astar.is_path_clear(self.path, max_lookahead_m=2.0)
                if not clear_ok:
                    path_blocked = True

            # 正在沿绕障轨迹行驶且当前绕障线仍通畅时，不定时覆写防左右来回翻面
            need_periodic = (not self.detour_active) and (now - self._replan_t > self._replan_every)
            if (not self.path) or path_blocked or need_periodic:
                self._replan(x, y, yaw, force_detour=path_blocked)
                self._replan_t = now

            front_d = guard.front()

            # 1) 正在执行脱困慢转
            if self.recovery_state == "recovering":
                if now < self._recovery_until:
                    v = 0.0
                    w = self._recovery_w
                    self.mode_now = "recovery"
                    rsn = f"脱困慢转({self.recovery_attempts}/{self.recovery_max_attempts})"
                else:
                    # 本轮脱困窗口结束，立刻重规划并检查是否仍有路
                    self._replan(x, y, yaw, force_detour=True)
                    self._replan_t = now
                    if self.path and guard.front() >= self.shell.min_front:
                        self.recovery_state = "none"
                        self._progress_t = now
                        self.msg = "脱困成功，切回路径"
                    else:
                        if self.recovery_attempts >= self.recovery_max_attempts:
                            self._fail_recovery("连续 3 次脱困失败，已安全停稳等待人工指令")
                            v = w = 0.0
                            rsn = self.msg
                        else:
                            self._start_recovery_attempt(now, x, y, yaw)
                            v, w = 0.0, self._recovery_w
                            self.mode_now = "recovery"
                            rsn = self.msg

            # 2) 前方近障礼让 / 原地转向绕障 / 围困检测
            elif front_d < self.shell.min_front:
                # 若规划路径指向侧前方(|ang|>12°)且贴脸净空安全(>=0.30m)，允许原地慢转(v=0)对齐绕行轨
                detour_turn_w = 0.0
                if self.path and front_d >= 0.30:
                    pb = self._path_body(x, y, yaw)
                    if len(pb) >= 2:
                        look_pt = pb[1]
                        acc_l = 0.0
                        for k in range(1, len(pb)):
                            acc_l += math.hypot(pb[k][0] - pb[k - 1][0], pb[k][1] - pb[k - 1][1])
                            look_pt = pb[k]
                            if acc_l >= 0.55:
                                break
                        ang_p = math.atan2(look_pt[1], look_pt[0])
                        if abs(ang_p) > math.radians(12.0):
                            detour_turn_w = float(np.clip(ang_p * 1.2, -self.w_max_cfg, self.w_max_cfg))
                            if abs(detour_turn_w) < W_MIN_EFF:
                                detour_turn_w = math.copysign(W_MIN_EFF, ang_p)
                        elif self.detour_active and front_d >= 0.36:
                            # 已对准绕障轨但障碍边角仍在正前安全框内：朝绕障侧微转清出净空角
                            cloud_b, _, _ = self.hub.cloud_body()
                            _, w_clr, vfh_i = self.vfh.compute(cloud_b, ang_p)
                            if not vfh_i.get("blocked") and abs(w_clr) >= 0.05:
                                detour_turn_w = float(np.clip(w_clr, -self.w_max_cfg, self.w_max_cfg))
                                if abs(detour_turn_w) < W_MIN_EFF:
                                    detour_turn_w = math.copysign(W_MIN_EFF, w_clr)
                if detour_turn_w != 0.0:
                    self._yield_since = 0.0
                    v = 0.0
                    w = detour_turn_w
                    self.mode_now = "dwa_align(detour)"
                    rsn = f"近障原地慢转切入绕行轨 w={w:+.2f}"
                else:
                    if self._yield_since <= 0.0:
                        self._yield_since = now
                    if self._surrounded_since <= 0.0:
                        self._surrounded_since = now
                    wait_s = now - self._yield_since
                    surr_s = now - self._surrounded_since
                    cloud_b, _, _ = self.hub.cloud_body()
                    _, w_cand, vfh_info = self.vfh.compute(cloud_b, self._goal_bearing_body(x, y, yaw))
                    all_blocked = bool(vfh_info.get("blocked"))

                    if all_blocked and surr_s >= self.surrounded_hold_s:
                        self._fail_recovery("四周被围困超时，已原地站稳禁止硬挤")
                        v = w = 0.0
                        rsn = self.msg
                    elif wait_s < self.yield_wait_s:
                        # 遇人/突增障碍先停稳礼让
                        self.recovery_state = "yielding"
                        self.mode_now = "yield"
                        v = w = 0.0
                        rsn = f"前方障碍 {front_d:.2f}m，停稳礼让({wait_s:.1f}/{self.yield_wait_s:.0f}s)"
                        self.msg = rsn
                    else:
                        # 礼让超时，尝试安全脱困或绕行
                        if self.recovery_attempts >= self.recovery_max_attempts:
                            self._fail_recovery("前方持续受阻且连续 3 次脱困失败，已安全停稳等待人工指令")
                            v = w = 0.0
                            rsn = self.msg
                        else:
                            self._start_recovery_attempt(now, x, y, yaw)
                            v, w = 0.0, self._recovery_w
                            self.mode_now = "recovery"
                            rsn = self.msg

            # 3) 正常沿线 / 动态绕行跟踪
            else:
                self._yield_since = 0.0
                self._surrounded_since = 0.0
                if not self.path:
                    v, w, info = self._react(t_pose > 0, x, y, yaw)
                    self.mode_now = "vfh(fallback)"
                    rsn = info.get("reason", "无路径，反应式")
                else:
                    use_vfh = now < vfh_until
                    if self.mode == "astar":
                        use_vfh = False
                    if use_vfh:
                        v, w, info = self._vfh_toward_path(x, y, yaw)
                        self.mode_now = "vfh"
                        rsn = info.get("reason", "")
                    else:
                        v, w, info = self._dwa_follow(x, y, yaw)
                        self.mode_now = "dwa(detour)" if self.detour_active else "dwa"
                        rsn = info.get("reason", "")
                        if info.get("fail"):
                            dwa_fail += 1
                            if dwa_fail >= 4:
                                vfh_until = now + 2.5
                                dwa_fail = 0
                        else:
                            dwa_fail = 0

                # 卡滞超时（连续 > 3 秒无实质位移或被堵死）触发 RECOVERY
                if (now - self._progress_t) >= self.recovery_stuck_s and (info.get("fail") or info.get("blocked") or (abs(v) < 0.01 and abs(w) < 0.02)):
                    if self.recovery_attempts >= self.recovery_max_attempts:
                        self._fail_recovery("连续卡滞且 3 次脱困失败，已安全停稳等待人工指令")
                        v = w = 0.0
                        rsn = self.msg
                    else:
                        self._start_recovery_attempt(now, x, y, yaw)
                        v, w = 0.0, self._recovery_w
                        self.mode_now = "recovery"
                        rsn = self.msg

                # 到点判断
                g_now = self.goal
                if g_now is not None and self.recovery_state != "failed":
                    gd = math.hypot(g_now[0] - x, g_now[1] - y)
                    moved = True
                    tol = self.arrive_tol
                    if self._goal_start is not None:
                        gd0 = math.hypot(g_now[0] - self._goal_start[0], g_now[1] - self._goal_start[1])
                        tol = min(self.arrive_tol, max(0.08, gd0 * 0.5))
                        moved = (math.hypot(x - self._goal_start[0], y - self._goal_start[1])
                                 >= min(self.arrive_min_move, gd0 * 0.5))
                    arrived = moved and gd < tol
                    if info.get("arrive") and moved:
                        arrived = True
                    if not arrived and moved and gd < 0.30:
                        c, s = math.cos(-yaw), math.sin(-yaw)
                        dx, dy = g_now[0] - x, g_now[1] - y
                        bx = dx * c - dy * s
                        by = dx * s + dy * c
                        if bx < 0.0 and abs(by) < 0.30:
                            arrived = True
                    if arrived:
                        self._arrive()
                        v = w = 0.0

        # --- 精准平衡步态速度整形（近目标减速 + 软斜坡 + 起步死区） ---
        if self.goal is not None and self.recovery_state != "failed":
            remain = math.hypot(self.goal[0] - x, self.goal[1] - y)
            a_brk = max(0.12, self.limiter.a_v * 1.4)
            v_brk = math.sqrt(max(0.0, 2.0 * a_brk * max(0.0, remain)))
            self.limiter.v_max = max(self.limiter.v_min_eff, min(self.v_max_cfg, v_brk))
        else:
            self.limiter.v_max = self.v_max_cfg
        v, w = self.limiter.apply(v, w, dt)

        # --- 六道安全闸放行（建图/规划耗时后刷新一次看门狗，防本轮计算误触发超时） ---
        self.shell.feed()
        ok = self.shell.command(
            v,
            w,
            guard=guard,
            tilt=self._tilt(),
            knee=self._knee(),
            body_ok=self.hub.body_ok(),
            soc=self.hub.soc(),
            reason=rsn,
        )
        if not ok:
            # 偶发 3104/3105 RPC 抖动不清零速度斜坡，防止机器人猛停变成原地踏步；真实安全闸拦截则立即清零
            rsn_blk = str(self.shell._stop_reason or "")
            if ("code=3105" not in rsn_blk) and ("code=3104" not in rsn_blk):
                self.limiter.reset()
            if self.state == "navigating" and rsn_blk:
                self.msg = rsn_blk

        self._dwa_fail, self._vfh_until = dwa_fail, vfh_until

    def _start_recovery_attempt(self, now: float, x: float, y: float, yaw: float):
        """启动一次稳姿清障慢转脱困（v=0，只原地慢转向最空旷侧试探，绝不硬挤）。"""
        self.recovery_attempts += 1
        self.recovery_state = "recovering"
        self._recovery_until = now + 2.0
        cloud_b, _, _ = self.hub.cloud_body()
        _, w_cand, vfh_info = self.vfh.compute(cloud_b, self._goal_bearing_body(x, y, yaw))
        if abs(w_cand) < W_MIN_EFF:
            # 交替左右慢转寻找通路，绝不原地高速打转
            sign = 1.0 if (self.recovery_attempts % 2 == 1) else -1.0
            w_cand = sign * min(0.20, self.w_max_cfg * 0.7)
        else:
            w_cand = float(np.clip(w_cand, -self.w_max_cfg * 0.75, self.w_max_cfg * 0.75))
        self._recovery_w = w_cand
        self.msg = f"触发脱困 RECOVERY({self.recovery_attempts}/{self.recovery_max_attempts})：慢转清障"
        print(f"[nav] ↻ {self.msg}")

    def _fail_recovery(self, reason: str):
        self.recovery_state = "failed"
        self.state = "blocked"
        self.msg = reason
        self.limiter.reset()
        self.shell.stop(reason)
        print(f"[nav] ⛔ {reason}")

    def _goal_bearing_body(self, x: float, y: float, yaw: float) -> float:
        if self.goal is None:
            return 0.0
        dx = self.goal[0] - x
        dy = self.goal[1] - y
        c, s = math.cos(-yaw), math.sin(-yaw)
        return math.atan2(dx * s + dy * c, dx * c - dy * s)

    # ---------------- 子行为 ----------------
    def _replan(self, x, y, yaw, force_detour: bool = False):
        goal = self.goal
        if goal is None:
            return
        # 若存在原参考虚拟线且因新障碍触发绕行：优先做「动态绕障 + 平滑切回原线」
        if force_detour and self._ref_path:
            merged, rejoin_idx, err = self.astar.plan_detour_rejoin((x, y), self._ref_path, lookahead_m=0.8)
            if merged is None:
                prev_unk = self.astar.allow_unknown
                self.astar.allow_unknown = True
                merged, rejoin_idx, err = self.astar.plan_detour_rejoin((x, y), self._ref_path, lookahead_m=0.8)
                self.astar.allow_unknown = prev_unk
            if merged is not None:
                with self._lock:
                    self.path = merged
                    self.path_i = 0
                    self.detour_active = True
                self.msg = f"动态绕障回线（切回点 #{rejoin_idx}，总长 {path_length(merged):.2f} m）"
                return

        prev_unk = self.astar.allow_unknown
        pts, err = self.astar.plan((x, y), goal)
        if pts is None:
            self.astar.allow_unknown = True
            pts, err = self.astar.plan((x, y), goal)
            self.astar.allow_unknown = prev_unk
            if pts is None:
                self.msg = f"规划失败：{err}"
                return
        with self._lock:
            self.path = pts
            self.path_i = 0
            if force_detour:
                self.detour_active = True
            elif not self._ref_path:
                self.detour_active = False
        self.msg = f"路径 {len(pts)} 点 / {path_length(pts):.2f} m"

    def _path_body(self, x, y, yaw):
        """把世界系路径转成机体系点列（从距机器人最近点往前截取，防止回头盯身后旧点）。"""
        if not self.path:
            return []
        # 找到离机器人最近的路径点，裁掉已经走过的后方路段
        best_i = 0
        best_d = 1e9
        for i, (px, py) in enumerate(self.path):
            d = math.hypot(px - x, py - y)
            if d < best_d:
                best_d = d
                best_i = i
        c, s = math.cos(-yaw), math.sin(-yaw)
        out = [(0.0, 0.0)]
        for px, py in self.path[best_i:]:
            dx, dy = px - x, py - y
            if math.hypot(dx, dy) < 0.08 and len(self.path) - best_i > 1:
                continue
            out.append((dx * c - dy * s, dx * s + dy * c))
        if len(out) == 1:
            px, py = self.path[-1]
            dx, dy = px - x, py - y
            out.append((dx * c - dy * s, dx * s + dy * c))
        return out

    def _dwa_follow(self, x, y, yaw):
        pb = self._path_body(x, y, yaw)
        if not pb:
            return 0.0, 0.0, dict(fail=True, reason="无路径")
        cloud, _, _ = self.hub.cloud_body()
        v, w, info = self.dwa.compute(cloud, pb, self.shell.last_v, self.shell.last_w)
        if v <= 0.001 and abs(w) <= 0.001:
            info["fail"] = True
        if info.get("fail"):
            # 仅在前方净空安全时允许 PurePursuit 兜底，防止遇墙硬顶
            front_d = _HubGuard(self.hub, self.gm).front()
            if front_d >= self.shell.min_front + 0.15:
                v2, w2, _ = self.pp.compute(self.path, x, y, yaw)
                if v2 > 0 or abs(w2) > 0.02:
                    return v2, w2, dict(reason="dwa失败→pp", fail=False)
        return v, w, info

    def _vfh_toward_path(self, x, y, yaw):
        pb = self._path_body(x, y, yaw)
        if pb:
            gx, gy = pb[min(2, len(pb) - 1)]
            target = math.atan2(gy, gx)
        elif self.goal:
            target = self._goal_bearing_body(x, y, yaw)
        else:
            target = 0.0
        cloud, _, _ = self.hub.cloud_body()
        return self.vfh.compute(cloud, target)

    def _react(self, has_pose, x=0.0, y=0.0, yaw=0.0):
        """无全局路径时的反应式兜底（Bug #4 修复：指向真实目标方位，去除二次打折）。"""
        cloud, _, _ = self.hub.cloud_body()
        target = self._goal_bearing_body(x, y, yaw) if (has_pose and self.goal is not None) else 0.0
        v, w, info = self.vfh.compute(cloud, target)
        return min(v, self.v_max_cfg), float(np.clip(w, -self.w_max_cfg, self.w_max_cfg)), info

    def _arrive(self):
        name = self.goal_name
        x, y, yaw, _ = self.hub.pose()
        self.shell.stop(f"到达 {name}")
        with self._lock:
            self.path = []
            self._ref_path = []
            self.goal = None
            self._goal_start = None
            self.detour_active = False
            self.state = "arrived"
            self.msg = f"到达 {name}"
            self._reset_recovery()
            nxt = None
            if self.route:
                try:
                    self.route.remove(name)
                except ValueError:
                    pass
                if self.route:
                    nxt = self.route[0]
            if nxt:
                self.goal_name = ""
                self._pending_next = nxt
            else:
                self._pending_next = None
        print(f"[nav] ✓ 到达 {name}  ({x:.2f},{y:.2f})")

        cb = self.on_arrive
        if cb:
            try:
                cb(name, (x, y, yaw))
            except Exception as e:  # noqa: BLE001
                print(f"[nav] on_arrive 回调出错: {e}")

        nxt = getattr(self, "_pending_next", None)
        if nxt:
            time.sleep(0.8)
            ok, err = self.goto(nxt)
            if not ok:
                print(f"[nav] ✗ 下一站 {nxt} 失败：{err}")
                with self._lock:
                    self.state = "error"
                    self.msg = err

    def _tilt(self):
        return self.hub.tilt()

    def _knee(self):
        return self.hub.knee()

    # ---------------- 状态查询 ----------------
    def status(self):
        x, y, yaw, _ = self.hub.pose()
        beat_age = (time.time() - self._beat) if self._beat > 0 else -1.0
        alive = (self._th is not None and self._th.is_alive() and 0.0 <= beat_age < 1.0)
        obst = self.hub.obstacles(gridmap=self.gm)
        with self._lock:
            st = dict(
                state=self.state,
                msg=self.msg,
                mode=self.mode,
                mode_now=self.mode_now,
                profile=self.profile_name,
                geofence_m=self.geofence_m,
                home_pose=[round(self.home_pose[0], 3), round(self.home_pose[1], 3), round(math.degrees(self.home_pose[2]), 1)],
                detour_active=self.detour_active,
                recovery_state=self.recovery_state,
                recovery_attempts=self.recovery_attempts,
                dry=self.dry,
                l1_dry=bool(getattr(self.l1, "dry", False)),
                shell_dry=bool(getattr(self.shell, "dry", False)),
                n_cmd=int(getattr(self.shell, "n_cmd", 0)),
                n_dry=int(getattr(self.shell, "n_dry", 0)),
                pose=[round(x, 3), round(y, 3), round(math.degrees(yaw), 1)],
                goal=list(self.goal) if self.goal else None,
                goal_name=self.goal_name,
                route=list(self.route),
                path=[(round(px, 2), round(py, 2)) for px, py in self.path],
                v=round(self.shell.last_v, 3),
                w=round(self.shell.last_w, 3),
                estop=self.shell.is_estop(),
                blocked=self.shell.n_blocked,
                shell_reason=self.shell._stop_reason,
                sensor_age_ms=round(self.hub.age_ms(), 1),
                front_eff_m=obst.get("front_eff_m"),
                front_live_m=obst.get("front_live_m"),
                front_memory_m=obst.get("front_memory_m"),
                front_blind=bool(obst.get("front_blind", False)),
                tilt=self.hub.tilt(),
                knee=self.hub.knee(),
                soc=self.hub.soc(),
                body_ok=self.hub.body_ok(),
                upright=self.hub.upright(),
                map=self.gm.stats(),
                localizer=(self.hub.localizer.status() if self.hub.localizer is not None else None),
                uptime=round(time.time() - self.t0, 1),
                alive=alive,
                beat_age_ms=round(beat_age * 1000.0, 1) if beat_age >= 0 else None,
                loop_err=self._loop_err,
                fsm=self._read_fsm(),
                fsm_live=self._fsm_live,
                mode_machine=self._read_mode_machine(),
            )
        return st

    def _read_fsm(self):
        return self._fsm_cache

    def _read_mode_machine(self):
        try:
            d = self.hub.bridge_link()
            if isinstance(d, dict):
                v = d.get("mode_machine")
                return int(v) if v is not None else None
        except Exception:  # noqa: BLE001
            pass
        return None

    def _fsm_worker(self):
        while not self._stop:
            try:
                l1 = getattr(self, "l1", None)
                v = l1.fsm(force=True) if l1 is not None else None
                if v is not None:
                    self._fsm_cache = int(v)
                    self._fsm_live = True
            except Exception:  # noqa: BLE001
                pass
            time.sleep(1.0)

    def map_png(self):
        return self.gm.to_png_bytes()


class _HubGuard:
    """把 SensorHub + GridMap 盲区记忆包装成 SafetyShell 认识的 guard 接口。"""

    def __init__(self, hub: SensorHub, gridmap: GridMap = None):
        self.hub = hub
        self.gm = gridmap
        self._front = 99.0

    def healthy(self):
        return self.hub.healthy()

    def stale_ms(self):
        return self.hub.age_ms()

    def front(self):
        obst = self.hub.obstacles(gridmap=self.gm)
        eff = obst.get("front_eff_m")
        if eff is None:
            self._front = 99.0
        else:
            self._front = float(eff)
        return self._front
