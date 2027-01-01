# -*- coding: utf-8 -*-
"""G1 双场景自主巡逻、动态避障、接待协同与安全返航状态机（7 态闭环）。

七大状态：
    INIT_SELFCHECK  → 自检并锚定起点 HOME(0,0,0)，下发双场景限幅与禁行区
    NAV_TO_WAYPOINT → 自主巡逻航点（含电子围栏、行人礼让、四周被围保护、中途遇客触发）
    INTERACTING     → 停稳 1s → 对准(退出必归零 w) → 锁移动执行上肢/语音/Ollama/出票 → 复位 0.5s → 解锁
    RECOVERY        → 连续发速 >3s 位移 <0.05m 触发稳姿清障转向脱困；连续 3 次失败则跳点或返航
    RETURN_HOME     → 巡完一圈 / 低电 / 越界 / 人工召回自动返航 HOME 并对齐初始朝向
    IDLE            → 稳姿待命并自动导出轨迹 CSV
    EMERGENCY_STOP  → 急停锁死，必须人工 release_estop() 解除

用法：
    python -m nav.patrol --profile outdoor_test --check
    python -m nav.patrol --profile indoor_demo --check
    python -m nav.patrol --profile outdoor_test --dry
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

from .local_avoid import _wrap

# 七态常量
STATE_INIT_SELFCHECK = "INIT_SELFCHECK"
STATE_NAV_TO_WAYPOINT = "NAV_TO_WAYPOINT"
STATE_INTERACTING = "INTERACTING"
STATE_RECOVERY = "RECOVERY"
STATE_RETURN_HOME = "RETURN_HOME"
STATE_IDLE = "IDLE"
STATE_EMERGENCY_STOP = "EMERGENCY_STOP"

ALL_STATES = (
    STATE_INIT_SELFCHECK,
    STATE_NAV_TO_WAYPOINT,
    STATE_INTERACTING,
    STATE_RECOVERY,
    STATE_RETURN_HOME,
    STATE_IDLE,
    STATE_EMERGENCY_STOP,
)

DEFAULT_CONFIG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "patrol_config.json")


@dataclass
class PatrolWaypoint:
    name: str
    x: float
    y: float
    yaw_deg: Optional[float] = None
    interact: bool = False
    note: str = ""


def load_patrol_config(profile: str = None, config_path: str = DEFAULT_CONFIG_PATH) -> Tuple[str, dict]:
    """加载 patrol_config.json 并返回 (profile_name, profile_dict)。"""
    with open(config_path, "r", encoding="utf-8") as f:
        raw = json.load(f)
    profiles = raw.get("profiles") or {}
    name = (profile or raw.get("default_profile") or "indoor_demo").strip()
    if name not in profiles:
        raise ValueError(f"未知巡逻场景 profile={name!r}，可选：{list(profiles)}")
    cfg = dict(profiles[name])
    cfg["profile"] = name
    return name, cfg


def list_patrol_profiles(config_path: str = DEFAULT_CONFIG_PATH) -> dict:
    with open(config_path, "r", encoding="utf-8") as f:
        raw = json.load(f)
    out = {}
    for k, v in (raw.get("profiles") or {}).items():
        out[k] = {
            "label": v.get("label", k),
            "description": v.get("description", ""),
            "geofence_radius_m": v.get("geofence_radius_m"),
            "v_max": v.get("v_max"),
            "w_max": v.get("w_max"),
            "slow_dist_m": v.get("slow_dist_m"),
            "avoid_dist_m": v.get("avoid_dist_m"),
            "stop_dist_m": v.get("stop_dist_m"),
            "yield_wait_s": v.get("yield_wait_s"),
            "waypoints": v.get("waypoints", []),
        }
    return out


class PatrolFSM:
    """自主巡逻 + 动态避障 + 接待协同 + 自动返航 7 状态机。

    既可作为后台线程实时运行（start/stop），也可在 2D 仿真器中以确定性时钟
    逐帧调用 step(now=sim_t) 闭环验证，保证仿真代码与实机代码 100% 同源。
    """

    def __init__(
        self,
        nav,
        profile: str = "indoor_demo",
        config_path: str = DEFAULT_CONFIG_PATH,
        config_override: Optional[dict] = None,
        clock: Optional[Callable[[], float]] = None,
        log: Optional[Callable[[str], None]] = None,
        export_dir: Optional[str] = None,
    ):
        self.nav = nav
        self.config_path = config_path
        self.profile_name, self.cfg = load_patrol_config(profile, config_path)
        if config_override:
            self.cfg.update(config_override)
        self._clock = clock or time.time
        self._log_cb = log or (lambda m: print(f"[巡逻] {m}", flush=True))
        root_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        self.export_dir = export_dir or os.path.join(root_dir, "output")

        # 外部协同能力注入（可选，缺失时安全降级）
        self.speak: Optional[Callable[[str], bool]] = None
        self.play_pose: Optional[Callable[[str], bool]] = None
        self.arm_reset: Optional[Callable[[], bool]] = None
        self.face_guest: Optional[Callable[..., Tuple[bool, str]]] = None
        self.listen: Optional[Callable[[float], str]] = None
        self.on_guest_info: Optional[Callable[..., dict]] = None
        # 返回 {"present": bool, "dist": float, "rel_deg": float,
        #       "stationary": bool, "approaching": bool, "visitor_id": str, "text": str}
        self.person_detector: Optional[Callable[[], dict]] = None
        # 可选电子围栏内自主探索航点生成器：fn(home_xy, radius, gm) -> Optional[PatrolWaypoint]
        self.explore_hook: Optional[Callable] = None

        self._lock = threading.RLock()
        self.state = STATE_IDLE
        self.msg = "待命"
        self.motion_locked = False          # 移动与上肢动作互斥硬锁

        # 起点锚定与外部位姿纠偏钩子（应对纯里程计长距离漂移）
        h = self.cfg.get("home") or {}
        self.home_pose = (float(h.get("x", 0.0)), float(h.get("y", 0.0)),
                          math.radians(float(h.get("yaw_deg", 0.0))))
        self._pose_offset = (0.0, 0.0, 0.0)
        self.anchor_current_as_home = True

        # 航点表
        self.waypoints: List[PatrolWaypoint] = self._parse_waypoints(self.cfg.get("waypoints") or [])
        # 配置 HOME / 原始航点：anchor_current_as_home 时按"当前位姿为 HOME"做刚体变换，
        # 避免导航重启或被挪动后仍拿旧世界坐标判超围栏（航点全被丢弃）
        self._configured_home = self.home_pose
        self._configured_waypoints = list(self.waypoints)
        self.wp_idx = 0
        self.laps_done = 0
        self._wp_interacted = set()

        # 运行时控制/计时变量
        self._stop_ev = threading.Event()
        self._th: Optional[threading.Thread] = None
        self._paused = False
        self._return_reason = ""
        self._return_sub = "go_home"        # go_home / align_yaw
        self._align_start_t = 0.0

        # 礼让 & 四周被围保护
        self._yielding_since: Optional[float] = None
        self._yield_voiced = False
        self._yield_cooldown_until = 0.0
        self._surrounded_since: Optional[float] = None
        self._surrounded_voiced = False

        # 卡滞检测 & 脱困状态
        self._stuck_anchor_xy: Optional[Tuple[float, float]] = None
        self._stuck_anchor_yaw: float = 0.0
        self._stuck_anchor_t: float = 0.0
        self._stuck_xy_only_t: float = 0.0
        self._stuck_grace_until: float = 0.0
        self._wp_start_t: Optional[float] = None
        self.recovery_attempts = 0
        self.total_recoveries = 0
        self._recovery_origin = STATE_NAV_TO_WAYPOINT
        self._recovery_sub = "stabilize"    # stabilize / backup / turn / resume
        self._recovery_sub_t = 0.0
        self._recovery_turn_dir = 1.0

        # 接待协同状态（非阻塞子阶段，便于实时中断与离线仿真）
        self._interact_sub = "settle_stop"  # settle_stop / align / act / arm_reset / unlock
        self._interact_sub_t = 0.0
        self._interact_reason = ""
        self._interact_visitor: dict = {}
        self._interact_return_state = STATE_NAV_TO_WAYPOINT
        self._last_interact_ts = -1e9
        self.interactions_done = 0
        self.last_interaction: dict = {}

        # 轨迹记录与历史事件（用于 CSV 导出与仿真验收）
        self.trajectory: List[dict] = []
        self.events: List[Tuple[float, str, str]] = []
        self.last_csv_path = ""
        self._run_active = False
        self._last_trace_t = -1e9

    # ---------------- 工具与配置 ----------------
    def _now(self) -> float:
        return float(self._clock())

    def _log(self, text: str):
        ts = self._now()
        self.events.append((ts, self.state, text))
        if len(self.events) > 500:
            self.events = self.events[-500:]
        try:
            self._log_cb(f"[{self.state}] {text}")
        except Exception:  # noqa: BLE001
            pass

    @staticmethod
    def _parse_waypoints(items) -> List[PatrolWaypoint]:
        out = []
        for idx, it in enumerate(items or []):
            if isinstance(it, PatrolWaypoint):
                out.append(it)
            elif isinstance(it, dict):
                out.append(PatrolWaypoint(
                    name=str(it.get("name") or f"航点{idx + 1}"),
                    x=float(it["x"]),
                    y=float(it["y"]),
                    yaw_deg=it.get("yaw_deg"),
                    interact=bool(it.get("interact", False)),
                    note=str(it.get("note", "")),
                ))
            elif isinstance(it, (list, tuple)) and len(it) >= 2:
                out.append(PatrolWaypoint(name=f"航点{idx + 1}", x=float(it[0]), y=float(it[1])))
        return out

    def load_waypoints_from_stations(self, stations: dict, interact_names=None):
        """兼容 nav/reception.py 的 Station 字典直接导入为巡逻航点。"""
        inter = set(interact_names or [])
        wps = []
        for name, st in (stations or {}).items():
            if hasattr(st, "x") and hasattr(st, "y"):
                wps.append(PatrolWaypoint(
                    name=str(name), x=float(st.x), y=float(st.y),
                    yaw_deg=getattr(st, "yaw_deg", None),
                    interact=(name in inter),
                    note=str(getattr(st, "note", "")),
                ))
            elif isinstance(st, dict):
                wps.append(PatrolWaypoint(
                    name=str(name), x=float(st["x"]), y=float(st["y"]),
                    yaw_deg=st.get("yaw_deg"), interact=(name in inter or bool(st.get("interact"))),
                ))
            elif isinstance(st, (list, tuple)) and len(st) >= 2:
                wps.append(PatrolWaypoint(
                    name=str(name), x=float(st[0]), y=float(st[1]), interact=(name in inter),
                ))
        with self._lock:
            self.waypoints = wps
            self._configured_waypoints = list(wps)
            self.wp_idx = 0
        return len(wps)

    def to_reception_script(self) -> dict:
        """将当前巡逻航点导出为 nav/reception.py 兼容的剧本结构。"""
        stations = {"HOME": [round(self.home_pose[0], 3), round(self.home_pose[1], 3)]}
        script = []
        for wp in self.waypoints:
            stations[wp.name] = [round(wp.x, 3), round(wp.y, 3)]
            script.append({"do": "goto", "station": wp.name, "timeout": 90})
            if wp.interact:
                script.append({"do": "face", "deg": 0})
                script.append({"do": "say", "text": "你好呀，我是校园接待机器人时迁，欢迎参观！"})
                script.append({"do": "pose", "name": "wave"})
        script.append({"do": "goto", "station": "HOME", "timeout": 90})
        script.append({"do": "stop"})
        return {"name": f"巡逻_{self.profile_name}", "stations": stations, "script": script}

    def set_profile(self, profile: str, config_override: Optional[dict] = None) -> Tuple[bool, str]:
        with self._lock:
            if self.state not in (STATE_IDLE, STATE_EMERGENCY_STOP):
                return False, f"当前处于 {self.state}，请先停止或返航待命后再切换场景"
            name, cfg = load_patrol_config(profile, self.config_path)
            if config_override:
                cfg.update(config_override)
            self.profile_name = name
            self.cfg = cfg
            self.waypoints = self._parse_waypoints(cfg.get("waypoints") or [])
            self._configured_waypoints = list(self.waypoints)
            self.wp_idx = 0
            h = cfg.get("home") or {}
            self.home_pose = (float(h.get("x", 0.0)), float(h.get("y", 0.0)),
                              math.radians(float(h.get("yaw_deg", 0.0))))
            self._configured_home = self.home_pose
        self._apply_nav_limits()
        self._log(f"已切换场景配置：{name}（{cfg.get('label', name)}）")
        return True, f"已切换到 {name}（围栏 {cfg['geofence_radius_m']}m，上限 {cfg['v_max']} m/s）"

    def correct_pose(self, true_x: float, true_y: float, true_yaw_rad: float):
        """外部定位/地标位姿纠偏钩子：补偿纯里程计长时间巡逻漂移。"""
        rx, ry, ryaw, _ = self.nav.hub.pose()
        with self._lock:
            self._pose_offset = (
                float(true_x) - float(rx),
                float(true_y) - float(ry),
                _wrap(float(true_yaw_rad) - float(ryaw)),
            )

    def _get_pose(self) -> Tuple[float, float, float, float]:
        rx, ry, ryaw, tp = self.nav.hub.pose()
        ox, oy, oyaw = self._pose_offset
        return float(rx) + ox, float(ry) + oy, _wrap(float(ryaw) + oyaw), float(tp)

    def _apply_nav_limits(self):
        if self.nav is None:
            return
        c = self.cfg
        self.nav.arrive_tol = float(c.get("arrive_tol_m", 0.35))
        if hasattr(self.nav, "apply_profile_limits"):
            self.nav.apply_profile_limits(
                name=self.profile_name,
                v_max=float(c.get("v_max", 0.20)),
                w_max=float(c.get("w_max", 0.35)),
                v_hard=float(c.get("v_hard", 0.25)),
                w_hard=float(c.get("w_hard", 0.45)),
                min_front=float(c.get("stop_dist_m", 0.45)),
                slow_dist=float(c.get("slow_dist_m", 1.00)),
                avoid_dist=float(c.get("avoid_dist_m", 0.75)),
                v_min_eff=float(c.get("v_min_eff", 0.08)),
                min_soc=float(c.get("hard_stop_battery_pct", 12.0)),
                inflation=float(c.get("inflation_m", 0.30)),
                keepouts=c.get("keepout_zones") or [],
            )

    def _inside_geofence(self, x: float, y: float) -> Tuple[bool, float]:
        r = float(self.cfg.get("geofence_radius_m", 3.0))
        d = math.hypot(x - self.home_pose[0], y - self.home_pose[1])
        return d <= r, d

    def _sector_clearances(self) -> Dict[str, float]:
        """从机体系点云计算前/左/右/后四象限最近障碍距离（米）。"""
        out = {"front": 9.9, "left": 9.9, "right": 9.9, "back": 9.9}
        try:
            P, _, _ = self.nav.hub.cloud_body()
        except Exception:  # noqa: BLE001
            return out
        if P is None or len(P) == 0:
            return out
        import numpy as np  # noqa: PLC0415
        r = np.hypot(P[:, 0], P[:, 1])
        keep = (r > 0.18) & (r < 4.0)
        if not keep.any():
            return out
        P = P[keep]
        r = r[keep]
        ang = np.arctan2(P[:, 1], P[:, 0])
        m_f = np.abs(ang) <= math.radians(45)
        m_l = (ang > math.radians(45)) & (ang <= math.radians(135))
        m_r = (ang < -math.radians(45)) & (ang >= -math.radians(135))
        m_b = np.abs(ang) > math.radians(135)
        if m_f.any():
            out["front"] = float(r[m_f].min())
        if m_l.any():
            out["left"] = float(r[m_l].min())
        if m_r.any():
            out["right"] = float(r[m_r].min())
        if m_b.any():
            out["back"] = float(r[m_b].min())
        return out

    def _detect_person(self) -> dict:
        if self.person_detector is None:
            return {"present": False}
        try:
            d = self.person_detector() or {}
            return d if isinstance(d, dict) else {"present": bool(d)}
        except Exception:  # noqa: BLE001
            return {"present": False}

    def _transition(self, new_state: str, msg: str):
        old = self.state
        self.state = new_state
        self.msg = msg
        if old != new_state:
            self._log(f"{old} → {new_state}：{msg}")
        else:
            self._log(msg)

    # ---------------- 外部操控接口 ----------------
    def start(self, run_thread: bool = True) -> Tuple[bool, str]:
        with self._lock:
            if self.state == STATE_EMERGENCY_STOP:
                return False, "处于急停锁死态，请先人工解除急停"
            if self.nav is None:
                return False, "导航未启动"
            if bool(getattr(self.nav, "dry", False)):
                return False, "导航处于干跑模式（不会动），请先切真走再启动巡逻"
            sh = getattr(self.nav, "shell", None)
            if sh is not None and hasattr(sh, "is_estop") and sh.is_estop():
                return False, "安全壳急停锁存中，请先解除急停再启动巡逻"
            self._stop_ev.clear()
            self._paused = False
            self.motion_locked = False
            self.trajectory = []
            self.laps_done = 0
            self.wp_idx = 0
            self._wp_interacted.clear()
            self.recovery_attempts = 0
            self._yielding_since = None
            self._surrounded_since = None
            self._stuck_anchor_xy = None
            self._run_active = True
            self._transition(STATE_INIT_SELFCHECK, f"启动巡逻（{self.profile_name}）")
            if run_thread and (self._th is None or not self._th.is_alive()):
                self._th = threading.Thread(target=self._run_loop, name="patrol-fsm", daemon=True)
                self._th.start()
        return True, f"巡逻已启动（{self.profile_name}）"

    def stop(self, why: str = "人工停止") -> Tuple[bool, str]:
        self._stop_ev.set()
        with self._lock:
            self._paused = False
            self.motion_locked = False
            self._zero_motion(why)
            was_active = self._run_active
            self._run_active = False
            if self.state != STATE_EMERGENCY_STOP:
                self._transition(STATE_IDLE, why)
            if was_active and self.trajectory:
                self.export_trajectory_csv()
        return True, f"巡逻已停止：{why}"

    def pause_or_local_reception(self, visitor: Optional[dict] = None) -> Tuple[bool, str]:
        """前端【暂停/就地接待】入口：巡逻中停稳就地执行一次完整安全接待，或从暂停恢复。"""
        with self._lock:
            if self.state == STATE_EMERGENCY_STOP:
                return False, "处于急停锁死态，无法接待"
            if self.state == STATE_INTERACTING:
                return True, "当前正在就地接待中"
            if self.state in (STATE_NAV_TO_WAYPOINT, STATE_RECOVERY, STATE_RETURN_HOME, STATE_IDLE):
                self._enter_interacting(
                    now=self._now(),
                    reason="人工触发就地接待",
                    visitor=visitor or {"present": True, "text": "您好，我是来参观的访客", "visitor_id": ""},
                    return_state=(self.state if self.state != STATE_IDLE else STATE_IDLE),
                )
                return True, "已停稳进入就地接待协同"
            return False, f"当前状态 {self.state} 不支持就地接待"

    def recall_home(self, reason: str = "人工一键返航 HOME") -> Tuple[bool, str]:
        """前端【一键返航 HOME】入口。"""
        with self._lock:
            if self.state == STATE_EMERGENCY_STOP:
                return False, "急停锁死态，请先解除急停再返航"
            if self.nav is None:
                return False, "导航未启动"
            if self.state == STATE_INTERACTING and self.motion_locked:
                # 若正在做上肢动作，不强行带动作移动，先切到 arm_reset 复位后再自动返航
                self._interact_return_state = STATE_RETURN_HOME
                self._return_reason = reason
                if self._interact_sub in ("settle_stop", "align", "act"):
                    self._interact_sub = "arm_reset"
                    self._interact_sub_t = self._now()
                self._log(f"收到返航指令（{reason}），待上肢安全复位 0.5s 后返航")
                return True, "上肢复位确认后立即返航 HOME"
            self._enter_return_home(self._now(), reason)
            return True, f"已启动返航 HOME（{reason}）"

    def estop(self, reason: str = "人工急停") -> Tuple[bool, str]:
        with self._lock:
            self.motion_locked = True
            try:
                self.nav.cancel()
            except Exception:  # noqa: BLE001
                pass
            try:
                self.nav.shell.estop(reason)
            except Exception:  # noqa: BLE001
                pass
            self._transition(STATE_EMERGENCY_STOP, f"急停锁死：{reason}")
        return True, "已触发急停锁死"

    def release_estop(self) -> Tuple[bool, str]:
        with self._lock:
            try:
                self.nav.shell.release_estop()
            except Exception:  # noqa: BLE001
                pass
            self.motion_locked = False
            self._run_active = False
            self._transition(STATE_IDLE, "急停已人工解除，稳姿待命")
        return True, "急停已解除，请重新确认启动"

    def _zero_motion(self, reason: str = ""):
        if self.nav is None:
            return
        try:
            self.nav.cancel()
        except Exception:  # noqa: BLE001
            pass
        try:
            self.nav.set_velocity(0.0, 0.0, manual=False)
            self.nav.limiter.reset()
            self.nav.shell.stop(reason or "巡逻停稳")
        except Exception:  # noqa: BLE001
            pass

    def _run_loop(self):
        while not self._stop_ev.is_set():
            try:
                self.step()
            except Exception as e:  # noqa: BLE001
                self._log(f"⚠ 状态机步进异常：{type(e).__name__}: {e}")
                self._zero_motion("状态机异常保护")
                with self._lock:
                    self.state = STATE_IDLE
                    self.msg = f"异常停机：{e}"
                break
            time.sleep(0.08)

    # ---------------- 核心状态机单步（实机与仿真共用） ----------------
    def step(self, now: Optional[float] = None) -> str:
        t = self._now() if now is None else float(now)
        with self._lock:
            if self.nav is None:
                return self.state

            # 0) 急停锁死最高优先级
            if self.state == STATE_EMERGENCY_STOP or self.nav.shell.is_estop():
                if self.state != STATE_EMERGENCY_STOP:
                    self._zero_motion("检测到安全壳急停")
                    self._transition(STATE_EMERGENCY_STOP, "安全壳急停已触发，需人工解除")
                return self.state

            if self.state == STATE_IDLE:
                return self.state

            x, y, yaw, _ = self._get_pose()
            soc = self.nav.hub.soc()
            sectors = self._sector_clearances()

            # 记录轨迹点（5 Hz）
            if t - self._last_trace_t >= 0.20:
                self._last_trace_t = t
                wp_name = (self.waypoints[self.wp_idx].name
                           if 0 <= self.wp_idx < len(self.waypoints) else "HOME")
                self.trajectory.append({
                    "t": round(t, 3),
                    "x": round(x, 4),
                    "y": round(y, 4),
                    "yaw_deg": round(math.degrees(yaw), 2),
                    "v": round(float(self.nav.shell.last_v), 3),
                    "w": round(float(self.nav.shell.last_w), 3),
                    "state": self.state,
                    "target": wp_name if self.state == STATE_NAV_TO_WAYPOINT else (
                        "HOME" if self.state == STATE_RETURN_HOME else ""),
                    "front_m": round(sectors["front"], 3),
                    "soc": soc if soc is not None else "",
                })

            # 1) 全局安全监测：硬低电 / 返航低电 / 电子围栏越界
            hard_soc = float(self.cfg.get("hard_stop_battery_pct", 12.0))
            ret_soc = float(self.cfg.get("low_battery_return_pct", 18.0))
            if soc is not None and soc < hard_soc:
                self._zero_motion(f"电量 {soc:.0f}% < {hard_soc:.0f}% 硬停")
                self._finish_to_idle(t, f"电量过低（{soc:.0f}% < {hard_soc:.0f}%）已硬停保护")
                return self.state

            if soc is not None and soc < ret_soc and self.state not in (
                STATE_INIT_SELFCHECK, STATE_RETURN_HOME, STATE_IDLE, STATE_EMERGENCY_STOP
            ):
                if self.state == STATE_INTERACTING and self.motion_locked:
                    self._interact_return_state = STATE_RETURN_HOME
                    self._return_reason = f"低电量 {soc:.0f}% 自动返航"
                else:
                    self._enter_return_home(t, f"低电量 {soc:.0f}% < {ret_soc:.0f}% 自动返航")
                    return self.state

            in_fence, dist_home = self._inside_geofence(x, y)
            if not in_fence and self.state in (STATE_NAV_TO_WAYPOINT, STATE_RECOVERY):
                r_lim = float(self.cfg.get("geofence_radius_m", 3.0))
                self._enter_return_home(t, f"越界 {dist_home:.2f}m > {r_lim:.1f}m 自动返航")
                return self.state

            # 2) 按状态分发
            if self.state == STATE_INIT_SELFCHECK:
                self._step_init(t, x, y, yaw, soc)
            elif self.state == STATE_NAV_TO_WAYPOINT:
                self._step_nav_waypoint(t, x, y, yaw, sectors)
            elif self.state == STATE_INTERACTING:
                self._step_interacting(t, x, y, yaw)
            elif self.state == STATE_RECOVERY:
                self._step_recovery(t, x, y, yaw, sectors)
            elif self.state == STATE_RETURN_HOME:
                self._step_return_home(t, x, y, yaw, sectors)
            return self.state

    # ---------------- 状态 1：INIT_SELFCHECK ----------------
    def _step_init(self, t: float, x: float, y: float, yaw: float, soc):
        if not self.nav.hub.healthy():
            self._finish_to_idle(t, "自检未通过：传感器不健康或断流")
            return
        if not self.nav.hub.pose_ready():
            self._finish_to_idle(t, "自检未通过：里程计未就绪，无法锚定 HOME")
            return
        if self.nav.hub.body_ok() is False:
            self._finish_to_idle(t, "自检未通过：本体姿态/力矩状态不可读")
            return
        ret_soc = float(self.cfg.get("low_battery_return_pct", 18.0))
        if soc is not None and soc < ret_soc:
            self._finish_to_idle(t, f"自检拒绝出发：当前电量 {soc:.0f}% < {ret_soc:.0f}%")
            return

        if self.anchor_current_as_home:
            # 以当前位姿为 HOME，并把按配置 HOME 编写的航点刚体变换到导航世界系
            self.home_pose = (x, y, yaw)
            self.waypoints = self._anchor_waypoints((x, y, yaw))
        else:
            self.home_pose = self._configured_home
            self.waypoints = list(self._configured_waypoints)
        self._stuck_grace_until = t + float(self.cfg.get("startup_grace_s", 4.0))
        self._apply_nav_limits()

        # 过滤超出电子围栏或落入静态禁行区的航点
        valid_wps = []
        r_lim = float(self.cfg.get("geofence_radius_m", 3.0))
        for wp in self.waypoints:
            d = math.hypot(wp.x - self.home_pose[0], wp.y - self.home_pose[1])
            if d > r_lim:
                self._log(f"⚠ 忽略超围栏航点 {wp.name}（距 HOME {d:.2f}m > {r_lim:.1f}m）")
                continue
            if self.nav.gm.is_in_keepout(wp.x, wp.y):
                self._log(f"⚠ 忽略禁行区内航点 {wp.name}")
                continue
            valid_wps.append(wp)

        if not valid_wps and self.explore_hook is not None:
            exp_wp = self.explore_hook(self.home_pose[:2], r_lim, self.nav.gm)
            if exp_wp is not None:
                valid_wps.append(exp_wp)

        if not valid_wps:
            self._finish_to_idle(t, "无有效围栏内巡逻航点，待命")
            return

        self.waypoints = valid_wps
        self.wp_idx = 0
        self.recovery_attempts = 0
        self._stuck_anchor_xy = (x, y)
        self._stuck_anchor_yaw = yaw
        self._stuck_anchor_t = t
        self._stuck_xy_only_t = t
        self._wp_start_t = t
        self._set_waypoint_goal(self.waypoints[0])
        self._transition(
            STATE_NAV_TO_WAYPOINT,
            f"HOME 锚定 ({self.home_pose[0]:.2f},{self.home_pose[1]:.2f},{math.degrees(self.home_pose[2]):.0f}°)，"
            f"前往 {self.waypoints[0].name}",
        )

    def _anchor_waypoints(self, anchor: Tuple[float, float, float]) -> List[PatrolWaypoint]:
        """把按配置 HOME 书写的航点刚体变换到"当前位姿为 HOME"的导航世界系。"""
        ax, ay, ayaw = anchor
        chx, chy, chyaw = self._configured_home
        c, s = math.cos(ayaw - chyaw), math.sin(ayaw - chyaw)
        out = []
        for wp in self._configured_waypoints:
            dx, dy = wp.x - chx, wp.y - chy
            out.append(PatrolWaypoint(
                name=wp.name, x=ax + dx * c - dy * s, y=ay + dx * s + dy * c,
                yaw_deg=wp.yaw_deg, interact=wp.interact, note=wp.note,
            ))
        return out

    def _set_waypoint_goal(self, wp: PatrolWaypoint):
        self.nav.resume_auto()
        self.nav.set_goal(wp.x, wp.y, wp.name)
        # 起步宽限期：人形步态起步/转向需要时间，宽限期内不判卡滞
        self._stuck_grace_until = self._now() + float(self.cfg.get("startup_grace_s", 4.0))

    # ---------------- 状态 2：NAV_TO_WAYPOINT ----------------
    def _step_nav_waypoint(self, t: float, x: float, y: float, yaw: float, sectors: Dict[str, float]):
        if self.wp_idx >= len(self.waypoints):
            self._enter_return_home(t, "巡逻航点全部完成，自动返航 HOME")
            return

        wp = self.waypoints[self.wp_idx]
        dist_wp = math.hypot(wp.x - x, wp.y - y)
        arrive_tol = float(self.cfg.get("arrive_tol_m", 0.35))

        # A) 室内四周被围死保护（>10s 原地稳姿友好提示，禁止硬挤）
        surrounded_r = 0.72
        all_blocked = all(sectors[k] < surrounded_r for k in ("front", "left", "right", "back"))
        if all_blocked:
            self._zero_motion("四周被围，稳姿等待")
            self._stuck_anchor_xy = (x, y)
            self._stuck_anchor_t = t
            if self._surrounded_since is None:
                self._surrounded_since = t
                self._surrounded_voiced = False
                self._log("四周受阻，原地稳姿待命（禁止硬挤）")
            hold_s = float(self.cfg.get("surrounded_hold_s", 10.0))
            if (t - self._surrounded_since >= hold_s) and not self._surrounded_voiced:
                self._surrounded_voiced = True
                voice = self.cfg.get("surrounded_voice") or "周围人比较多，我先原地站好等一会。"
                self.msg = f"四周被围超 {hold_s:.0f}s，原地友好待命"
                self._log(f"友好提示：{voice}")
                if self.speak:
                    try:
                        self.speak(voice)
                    except Exception:  # noqa: BLE001
                        pass
            return
        elif self._surrounded_since is not None:
            if max(sectors.values()) >= 0.85:
                self._surrounded_since = None
                self._surrounded_voiced = False
                self._set_waypoint_goal(wp)
                self._stuck_anchor_xy = (x, y)
                self._stuck_anchor_yaw = yaw
                self._stuck_anchor_t = t
                self._stuck_xy_only_t = t
                self._log("通道已空出，恢复巡逻")

        # B) 行人/动态障碍礼让 + 中途驻足访客触发接待
        person = self._detect_person()
        slow_d = float(self.cfg.get("slow_dist_m", 1.00))
        avoid_d = float(self.cfg.get("avoid_dist_m", 0.75))
        yield_wait = float(self.cfg.get("yield_wait_s", 5.0))

        # 正在礼让中
        if self._yielding_since is not None:
            self._stuck_anchor_xy = (x, y)
            self._stuck_anchor_t = t
            still_near = (person.get("present") and float(person.get("dist", 9.9)) < slow_d
                          and abs(float(person.get("rel_deg", 0.0))) < 65.0) or (sectors["front"] < avoid_d)
            elapsed = t - self._yielding_since
            if (not still_near) or (elapsed >= yield_wait):
                self._yielding_since = None
                self._yield_voiced = False
                self._yield_cooldown_until = t + 4.0
                self._set_waypoint_goal(wp)
                self._log(f"礼让结束（{elapsed:.1f}s），开始安全绕行前往 {wp.name}")
            else:
                self.nav.set_velocity(0.0, 0.0, manual=True)
                self.msg = f"礼让行人中 {elapsed:.1f}/{yield_wait:.0f}s"
            return

        # 触发礼让（迎面靠近或前方近距有人）
        if (t >= self._yield_cooldown_until) and person.get("present"):
            p_dist = float(person.get("dist", 9.9))
            p_rel = abs(float(person.get("rel_deg", 0.0)))
            approaching = bool(person.get("approaching", False))
            if p_rel < 55.0 and p_dist < slow_d and (approaching or p_dist < avoid_d):
                if p_dist < avoid_d or (self.profile_name == "indoor_demo" and approaching and p_dist < slow_d):
                    self._yielding_since = t
                    self._yield_voiced = False
                    self.nav.cancel()
                    self.nav.set_velocity(0.0, 0.0, manual=True)
                    try:
                        self.nav.limiter.reset()
                        self.nav.shell.stop("礼让行人")
                    except Exception:  # noqa: BLE001
                        pass
                    self._stuck_anchor_xy = (x, y)
                    self._stuck_anchor_t = t
                    voice = self.cfg.get("yield_voice") or ""
                    if voice and not self._yield_voiced:
                        self._yield_voiced = True
                        if self.speak:
                            try:
                                self.speak(voice)
                            except Exception:  # noqa: BLE001
                                pass
                    self.msg = f"遇行人({p_dist:.2f}m)停步礼让 {yield_wait:.0f}s"
                    self._log(f"遇前方行人（{p_dist:.2f}m），停步礼让 {yield_wait:.0f}s")
                    return
                else:
                    # 处于 slow_dist ~ avoid_dist 减速带：先降速缓行
                    self.nav.limiter.v_max = min(self.nav._v_max, max(0.09, self.nav._v_max * 0.55))

        # 巡逻途中侦测到前方 1.2~2.0m 驻足访客（带 20~30s 冷却）
        imin = float(self.cfg.get("interact_dist_min_m", 1.2))
        imax = float(self.cfg.get("interact_dist_max_m", 2.0))
        icd = float(self.cfg.get("interact_cooldown_s", 25.0))
        if (person.get("present") and bool(person.get("stationary", True))
                and not bool(person.get("approaching", False))
                and imin <= float(person.get("dist", 9.9)) <= imax
                and abs(float(person.get("rel_deg", 0.0))) <= 60.0
                and (t - self._last_interact_ts) >= icd):
            self._enter_interacting(
                now=t,
                reason=f"巡逻途中发现驻足访客（{float(person['dist']):.2f}m）",
                visitor=dict(person),
                return_state=STATE_NAV_TO_WAYPOINT,
            )
            return

        # C) 到点判定
        if dist_wp <= arrive_tol or self.nav.state == "arrived":
            self.recovery_attempts = 0
            self._log(f"✓ 到达航点 {wp.name}（误差 {dist_wp:.2f}m）")
            key = (self.laps_done, self.wp_idx)
            if wp.interact and key not in self._wp_interacted:
                self._wp_interacted.add(key)
                self.wp_idx += 1
                next_state = STATE_NAV_TO_WAYPOINT
                if self.wp_idx >= len(self.waypoints):
                    self.laps_done += 1
                    if self.laps_done >= int(self.cfg.get("max_laps", 1)):
                        next_state = STATE_RETURN_HOME
                        self._return_reason = "巡逻与接待站点全部完成，自动返航 HOME"
                    else:
                        self.wp_idx = 0
                self._enter_interacting(
                    now=t,
                    reason=f"到达接待站点 {wp.name}",
                    visitor=dict(person) if person.get("present") else {},
                    return_state=next_state,
                )
                return

            self.wp_idx += 1
            if self.wp_idx >= len(self.waypoints):
                self.laps_done += 1
                if self.laps_done >= int(self.cfg.get("max_laps", 1)):
                    self._enter_return_home(t, "巡逻一圈完成，自动返航 HOME")
                    return
                self.wp_idx = 0
            nxt = self.waypoints[self.wp_idx]
            self._set_waypoint_goal(nxt)
            self._stuck_anchor_xy = (x, y)
            self._stuck_anchor_yaw = yaw
            self._stuck_anchor_t = t
            self._stuck_xy_only_t = t
            self._wp_start_t = t
            self.msg = f"前往 {nxt.name}（{self.wp_idx + 1}/{len(self.waypoints)}）"
            return

        # 若 goal 丢失（例如重规划后清空或切完态），补设
        if self.nav.goal is None and self.nav.mode != "manual":
            self._set_waypoint_goal(wp)

        # D) 卡滞与不可达检测（连续发速 >3s 位移 <0.05m、全局规划连续无解 ≥6 次、或单航点超时 → RECOVERY/返航）
        replan_fails = int(getattr(self.nav, "_replan_fail_count", 0))
        if replan_fails >= 6:
            self.nav._replan_fail_count = 0
            self._enter_recovery(t, STATE_NAV_TO_WAYPOINT, f"目标 {wp.name} 连续 {replan_fails} 次规划无可行路径（完全阻断）")
            return
        wp_to = float(self.cfg.get("waypoint_timeout_s", 45.0))
        if self._wp_start_t is not None and (t - self._wp_start_t) >= wp_to:
            self._enter_return_home(t, f"航点 {wp.name} 持续阻断超时（{wp_to:.0f}s），安全放弃并返航 HOME")
            return
        self._check_stuck(t, x, y, origin_state=STATE_NAV_TO_WAYPOINT)

    def _check_stuck(self, t: float, x: float, y: float, origin_state: str):
        win_s = float(self.cfg.get("stuck_window_s", 3.0))
        min_mv = float(self.cfg.get("stuck_min_move_m", 0.05))
        _, _, yaw, _ = self._get_pose()
        if t < self._stuck_grace_until:
            # 刚设目标/刚起步：刷新锚点，不判卡滞
            self._stuck_anchor_xy = (x, y)
            self._stuck_anchor_yaw = yaw
            self._stuck_anchor_t = t
            self._stuck_xy_only_t = t
            return
        if self._stuck_anchor_xy is None:
            self._stuck_anchor_xy = (x, y)
            self._stuck_anchor_yaw = yaw
            self._stuck_anchor_t = t
            self._stuck_xy_only_t = t
            return
        moved = math.hypot(x - self._stuck_anchor_xy[0], y - self._stuck_anchor_xy[1])
        if moved >= min_mv:
            self._stuck_anchor_xy = (x, y)
            self._stuck_anchor_yaw = yaw
            self._stuck_anchor_t = t
            self._stuck_xy_only_t = t
            if moved >= 0.25:
                self.recovery_attempts = 0
            return
        # 正常大角度原地转向绕行时，朝向每转过 20° 刷新短窗口，但纯平移超过 2*win_s 仍判卡滞
        dyaw = abs(_wrap(yaw - self._stuck_anchor_yaw))
        if dyaw >= math.radians(20.0):
            self._stuck_anchor_yaw = yaw
            self._stuck_anchor_t = t
        active = (self.nav.goal is not None) or (abs(self.nav.shell.last_v) > 0.015) or (abs(self.nav.shell.last_w) > 0.05)
        if active and ((t - self._stuck_anchor_t) >= win_s or (t - self._stuck_xy_only_t) >= win_s * 2.0):
            self._enter_recovery(t, origin_state, f"连续 {t - self._stuck_xy_only_t:.1f}s 位移仅 {moved:.3f}m")

    # ---------------- 状态 3：INTERACTING（Phase 3 五步安全交接） ----------------
    def _enter_interacting(self, now: float, reason: str, visitor: dict, return_state: str):
        # 严格互斥：立即停下肢并锁移动
        self._zero_motion(f"进入接待：{reason}")
        self.motion_locked = True
        self._interact_sub = "settle_stop"
        self._interact_sub_t = now
        self._interact_reason = reason
        self._interact_visitor = dict(visitor or {})
        self._interact_return_state = return_state
        self._transition(STATE_INTERACTING, f"停稳 1s 准备接待（{reason}）")

    def _step_interacting(self, t: float, x: float, y: float, yaw: float):
        # 阶段 1：下肢停稳 1.0s
        if self._interact_sub == "settle_stop":
            self.nav.set_velocity(0.0, 0.0, manual=False)
            settle_s = float(self.cfg.get("settle_before_interact_s", 1.0))
            if t - self._interact_sub_t >= settle_s:
                self._interact_sub = "align"
                self._interact_sub_t = t
            return

        # 阶段 2：转向对准访客（失败不阻断，退出必归零角速度）
        if self._interact_sub == "align":
            align_ok, align_msg = True, "跳过对准"
            if self.face_guest is not None:
                try:
                    align_ok, align_msg = self.face_guest(timeout=4.0)
                except Exception as e:  # noqa: BLE001
                    align_ok, align_msg = False, f"对准异常：{e}"
                finally:
                    # 铁律：退出对准必须清零角速度，防止原地打转
                    try:
                        self.nav.set_velocity(0.0, 0.0, manual=False)
                        self.nav.resume_auto()
                    except Exception:  # noqa: BLE001
                        pass
            self._log(f"访客对准：{'✓' if align_ok else '⚠(不阻断)'} {align_msg}")
            self._interact_sub = "act"
            self._interact_sub_t = t
            return

        # 阶段 3：锁定下肢移动，执行上肢动作 + 语音 + 本地 Ollama 提炼记忆点与出票
        if self._interact_sub == "act":
            self.motion_locked = True
            self.nav.set_velocity(0.0, 0.0, manual=False)
            vis = self._interact_visitor or {}
            greeting = "你好呀！我是时迁，今天的校园接待员。请说一句想被记住的话吧！"
            if self.speak:
                try:
                    self.speak(greeting)
                except Exception:  # noqa: BLE001
                    pass
            if self.play_pose:
                try:
                    self.play_pose("wave")
                except Exception:  # noqa: BLE001
                    pass

            guest_text = str(vis.get("text") or "").strip()
            visitor_id = str(vis.get("visitor_id") or "").strip()
            if not guest_text and self.listen is not None:
                try:
                    guest_text = str(self.listen(6.0) or "").strip()
                except Exception:  # noqa: BLE001
                    guest_text = ""

            ticket_res = None
            if self.on_guest_info is not None and guest_text:
                try:
                    ticket_res = self.on_guest_info(guest_text, issue=True, visitor_id=visitor_id)
                except TypeError:
                    # 兼容旧 2 参回调签名 handle(text, issue=True)
                    ticket_res = self.on_guest_info(guest_text, True)
                except Exception as e:  # noqa: BLE001
                    ticket_res = {"ok": False, "msg": str(e)}
                if ticket_res and ticket_res.get("ok") and self.speak:
                    tk = ticket_res.get("ticket") or {}
                    say_tail = (
                        f"为你记下：{ticket_res.get('memory', '')}。"
                        + ("请收好核销小票兑换礼品！" if tk.get("gift", True) else "为你送上专属纪念小票！")
                    )
                    try:
                        self.speak(say_tail)
                    except Exception:  # noqa: BLE001
                        pass

            self.last_interaction = {
                "t": round(t, 2),
                "reason": self._interact_reason,
                "visitor_id": visitor_id,
                "guest_text": guest_text,
                "result": ticket_res,
            }
            self.interactions_done += 1
            self._log(f"接待协同完成（第 {self.interactions_done} 次）：{self._interact_reason}")
            self._interact_sub = "arm_reset"
            self._interact_sub_t = t
            if self.arm_reset is not None:
                try:
                    self.arm_reset()
                except Exception:  # noqa: BLE001
                    pass
            return

        # 阶段 4：上肢复位确认 0.5s
        if self._interact_sub == "arm_reset":
            self.nav.set_velocity(0.0, 0.0, manual=False)
            reset_s = float(self.cfg.get("arm_reset_after_interact_s", 0.5))
            if t - self._interact_sub_t >= reset_s:
                self._interact_sub = "unlock"
            return

        # 阶段 5：解锁下肢续行
        self.motion_locked = False
        self._last_interact_ts = t
        self._stuck_anchor_xy = (x, y)
        self._stuck_anchor_yaw = yaw
        self._stuck_anchor_t = t
        self._stuck_xy_only_t = t
        ret = self._interact_return_state
        if ret == STATE_RETURN_HOME:
            self._enter_return_home(t, self._return_reason or "接待完成后自动返航 HOME")
        elif ret == STATE_IDLE:
            self._finish_to_idle(t, "就地接待完成，稳姿待命")
        else:
            if self.wp_idx < len(self.waypoints):
                wp = self.waypoints[self.wp_idx]
                self._set_waypoint_goal(wp)
                self._transition(STATE_NAV_TO_WAYPOINT, f"上肢复位完成，继续前往 {wp.name}")
            else:
                self._enter_return_home(t, "巡逻站点全部完成，自动返航 HOME")

    # ---------------- 状态 4：RECOVERY（脱困） ----------------
    def _enter_recovery(self, now: float, origin_state: str, why: str):
        self.recovery_attempts += 1
        self.total_recoveries += 1
        self._recovery_origin = origin_state
        max_try = int(self.cfg.get("max_recovery_attempts", 3))
        if self.recovery_attempts > max_try:
            self._zero_motion("连续脱困超限")
            if origin_state == STATE_NAV_TO_WAYPOINT:
                if bool(self.cfg.get("skip_on_recovery_fail", False)) and (self.wp_idx + 1 < len(self.waypoints)):
                    skipped = self.waypoints[self.wp_idx].name
                    self.wp_idx += 1
                    self.recovery_attempts = 0
                    nxt = self.waypoints[self.wp_idx]
                    self._set_waypoint_goal(nxt)
                    self._stuck_anchor_xy = None
                    self._transition(STATE_NAV_TO_WAYPOINT, f"跳过受阻航点 {skipped}，改往 {nxt.name}")
                else:
                    self._enter_return_home(now, f"连续 {max_try} 次脱困失败（{why}），安全放弃并返航 HOME")
            else:
                self._finish_to_idle(now, f"返航路径持续堵死（{max_try} 次脱困失败），原地稳姿待命")
            return

        self._zero_motion(f"脱困第 {self.recovery_attempts}/{max_try} 次")
        self._recovery_sub = "stabilize"
        self._recovery_sub_t = now
        # 选更空旷一侧转向（奇数次优先看左右空旷，偶次反方向避免原地来回卡死）
        secs = self._sector_clearances()
        if self.recovery_attempts == 1:
            self._recovery_turn_dir = 1.0 if secs["left"] >= secs["right"] else -1.0
        elif self.recovery_attempts == 2:
            self._recovery_turn_dir = -self._recovery_turn_dir
        else:
            self._recovery_turn_dir = 1.0
        self._transition(
            STATE_RECOVERY,
            f"触发脱困第 {self.recovery_attempts}/{max_try} 次（{why}）",
        )

    def _step_recovery(self, t: float, x: float, y: float, yaw: float, sectors: Dict[str, float]):
        # 1) 稳姿 + 冲刷动态障碍残影
        if self._recovery_sub == "stabilize":
            self.nav.set_velocity(0.0, 0.0, manual=True)
            if t - self._recovery_sub_t >= 0.4:
                try:
                    self.nav.gm.decay_dynamic(now=t, ttl_s=1.0, decay_rate=1.8, dt=0.5)
                except Exception:  # noqa: BLE001
                    pass
                # 前方贴脸且后方空旷 → 先小步退让 0.6s，否则直接原地清障转向
                if sectors["front"] < 0.60 and sectors["back"] > 0.65:
                    self._recovery_sub = "backup"
                else:
                    self._recovery_sub = "turn"
                self._recovery_sub_t = t
            return

        # 2) 安全微退（仅当后方空旷 >0.65m）
        if self._recovery_sub == "backup":
            if sectors["back"] <= 0.50 or (t - self._recovery_sub_t >= 0.65):
                self.nav.set_velocity(0.0, 0.0, manual=True)
                self._recovery_sub = "turn"
                self._recovery_sub_t = t
            else:
                self.nav.set_velocity(-0.08, 0.0, manual=True)
            return

        # 3) 原地清障转向（转向更空旷方向，第 3 次多转一些试图调头）
        if self._recovery_sub == "turn":
            turn_dur = 1.5 if self.recovery_attempts < 3 else 2.4
            w_turn = min(float(self.cfg.get("w_max", 0.35)), 0.35) * self._recovery_turn_dir
            if t - self._recovery_sub_t >= turn_dur:
                self.nav.set_velocity(0.0, 0.0, manual=False)
                self.nav.resume_auto()
                self._stuck_anchor_xy = (x, y)
                self._stuck_anchor_yaw = yaw
                self._stuck_anchor_t = t
                self._stuck_xy_only_t = t
                if self._recovery_origin == STATE_RETURN_HOME:
                    self.nav.set_goal(self.home_pose[0], self.home_pose[1], "HOME")
                    self._stuck_grace_until = t + float(self.cfg.get("startup_grace_s", 4.0))
                    self._transition(STATE_RETURN_HOME, "脱困转向完成，重新规划返航 HOME")
                else:
                    wp = self.waypoints[self.wp_idx]
                    self._set_waypoint_goal(wp)
                    self._transition(STATE_NAV_TO_WAYPOINT, f"脱困转向完成，重新规划前往 {wp.name}")
            else:
                self.nav.set_velocity(0.0, w_turn, manual=True)

    # ---------------- 状态 5：RETURN_HOME ----------------
    def _enter_return_home(self, now: float, reason: str):
        self._return_reason = reason
        self._return_sub = "go_home"
        self.recovery_attempts = 0
        self._yielding_since = None
        self._surrounded_since = None
        self.motion_locked = False
        self.nav.resume_auto()
        self.nav.set_goal(self.home_pose[0], self.home_pose[1], "HOME")
        self._stuck_grace_until = now + float(self.cfg.get("startup_grace_s", 4.0))
        x, y, _, _ = self._get_pose()
        self._stuck_anchor_xy = (x, y)
        self._stuck_anchor_t = now
        self._transition(STATE_RETURN_HOME, reason)

    def _step_return_home(self, t: float, x: float, y: float, yaw: float, sectors: Dict[str, float]):
        hx, hy, hyaw = self.home_pose
        dist_h = math.hypot(hx - x, hy - y)
        tol_h = float(self.cfg.get("home_arrive_tol_m", 0.35))

        if self._return_sub == "go_home":
            if dist_h <= tol_h or self.nav.state == "arrived":
                self._zero_motion("抵达 HOME，准备对齐初始朝向")
                self._return_sub = "align_yaw"
                self._align_start_t = t
                self.msg = f"抵达 HOME（误差 {dist_h:.2f}m），对齐初始朝向"
                self._log(self.msg)
                return
            if self.nav.goal is None and self.nav.mode != "manual":
                self.nav.resume_auto()
                self.nav.set_goal(hx, hy, "HOME")
            self._check_stuck(t, x, y, origin_state=STATE_RETURN_HOME)
            return

        # 对齐初始朝向（超时保护 + 退出必归零角速度）
        err = _wrap(hyaw - yaw)
        tol_rad = math.radians(float(self.cfg.get("home_yaw_tol_deg", 7.0)))
        if abs(err) <= tol_rad or (t - self._align_start_t >= 6.0):
            self.nav.set_velocity(0.0, 0.0, manual=False)
            self.nav.resume_auto()
            self._zero_motion("HOME 朝向对齐完成")
            self._finish_to_idle(
                t,
                f"已安全返航 HOME（位置误差 {dist_h:.2f}m，朝向误差 {math.degrees(err):+.1f}°｜{self._return_reason}）",
            )
            return

        w_max = float(self.cfg.get("w_max", 0.35))
        w_min = float(self.cfg.get("w_min_eff", 0.12))
        w_cmd = float(max(-w_max, min(w_max, err * 1.4)))
        if abs(w_cmd) < w_min:
            w_cmd = math.copysign(min(w_max, w_min), err)
        self.nav.set_velocity(0.0, w_cmd, manual=True)

    # ---------------- 状态 6：IDLE & 轨迹导出 ----------------
    def _finish_to_idle(self, t: float, reason: str):
        self._zero_motion(reason)
        self.motion_locked = False
        self._run_active = False
        self._transition(STATE_IDLE, reason)
        if self.trajectory:
            self.export_trajectory_csv()

    def export_trajectory_csv(self, path: Optional[str] = None) -> str:
        os.makedirs(self.export_dir, exist_ok=True)
        if path is None:
            ts = time.strftime("%Y%m%d_%H%M%S")
            path = os.path.join(self.export_dir, f"patrol_trace_{self.profile_name}_{ts}.csv")
        cols = ["t", "x", "y", "yaw_deg", "v", "w", "state", "target", "front_m", "soc"]
        with open(path, "w", encoding="utf-8-sig", newline="") as f:
            w = csv.DictWriter(f, fieldnames=cols)
            w.writeheader()
            for row in self.trajectory:
                w.writerow({k: row.get(k, "") for k in cols})
        self.last_csv_path = path
        return path

    def status(self) -> dict:
        with self._lock:
            wp_name = (self.waypoints[self.wp_idx].name
                       if 0 <= self.wp_idx < len(self.waypoints) else "")
            return {
                "state": self.state,
                "msg": self.msg,
                "profile": self.profile_name,
                "profile_label": self.cfg.get("label", self.profile_name),
                "geofence_radius_m": self.cfg.get("geofence_radius_m"),
                "home": [round(self.home_pose[0], 3), round(self.home_pose[1], 3),
                         round(math.degrees(self.home_pose[2]), 1)],
                "wp_idx": self.wp_idx,
                "wp_total": len(self.waypoints),
                "wp_name": wp_name,
                "laps_done": self.laps_done,
                "motion_locked": self.motion_locked,
                "recovery_attempts": self.recovery_attempts,
                "total_recoveries": self.total_recoveries,
                "interactions_done": self.interactions_done,
                "last_interaction": self.last_interaction,
                "yielding": self._yielding_since is not None,
                "surrounded": self._surrounded_since is not None,
                "return_reason": self._return_reason,
                "trace_points": len(self.trajectory),
                "last_csv": self.last_csv_path,
            }


def main():
    ap = argparse.ArgumentParser(description="G1 双场景自主巡逻与返航状态机")
    ap.add_argument("--profile", default="indoor_demo",
                    choices=["outdoor_test", "indoor_demo"],
                    help="场景配置：outdoor_test（室外空旷）或 indoor_demo（室内展示）")
    ap.add_argument("--config", default=DEFAULT_CONFIG_PATH, help="巡逻配置文件路径")
    ap.add_argument("--dry", action="store_true", default=True, help="干跑（默认不动）")
    ap.add_argument("--live", action="store_true", help="真走模式（需确认现场安全）")
    ap.add_argument("--check", action="store_true", help="仅校验配置并打印参数，不连接硬件")
    args = ap.parse_args()

    name, cfg = load_patrol_config(args.profile, args.config)
    print("=" * 72)
    print(f"  G1 自主巡逻状态机  profile={name}（{cfg.get('label', '')}）")
    print("=" * 72)
    print(f"  电子围栏半径 : {cfg['geofence_radius_m']} m（允许 {cfg['geofence_min_m']}~{cfg['geofence_max_m']} m）")
    print(f"  速度限制     : v_max={cfg['v_max']} m/s, w_max={cfg['w_max']} rad/s, v_min_eff={cfg['v_min_eff']} m/s")
    print(f"  避障距离     : 减速 {cfg['slow_dist_m']}m / 绕行 {cfg['avoid_dist_m']}m / 急停 {cfg['stop_dist_m']}m")
    print(f"  礼让/被围    : 礼让 {cfg['yield_wait_s']}s / 四周被围保护 {cfg['surrounded_hold_s']}s")
    print(f"  脱困阈值     : 连续 {cfg['stuck_window_s']}s 位移 < {cfg['stuck_min_move_m']}m → 最多 {cfg['max_recovery_attempts']} 次")
    print(f"  航点数量     : {len(cfg.get('waypoints') or [])} 个 | 静态禁行区: {len(cfg.get('keepout_zones') or [])} 个")
    # 校验围栏硬约束
    r_lim = float(cfg["geofence_radius_m"])
    assert float(cfg["geofence_min_m"]) <= r_lim <= float(cfg["geofence_max_m"]), "围栏半径超出配置区间"
    assert float(cfg["stop_dist_m"]) >= 0.45, "急停安全距离不可低于 0.45m"
    for wp in cfg.get("waypoints") or []:
        d = math.hypot(float(wp["x"]) - float(cfg["home"]["x"]), float(wp["y"]) - float(cfg["home"]["y"]))
        assert d <= r_lim, f"航点 {wp['name']} 距 HOME {d:.2f}m 超出电子围栏 {r_lim}m"
    print("  ✓ 配置与安全约束校验通过")
    if args.check:
        return 0

    from .controller import Navigator  # noqa: PLC0415
    dry = not args.live
    nav = Navigator(dry=dry, mode="auto", inflation=float(cfg.get("inflation_m", 0.30)))
    if not nav.start():
        print(f"  ✗ Navigator 启动失败：{nav.msg}")
        return 1
    fsm = PatrolFSM(nav, profile=name, config_path=args.config)
    ok, msg = fsm.start(run_thread=True)
    print(f"  启动：{ok} {msg}")
    try:
        while fsm.state not in (STATE_IDLE, STATE_EMERGENCY_STOP):
            time.sleep(0.5)
            st = fsm.status()
            print(f"  [{st['state']}] {st['msg']}  wp={st['wp_idx']}/{st['wp_total']}")
    except KeyboardInterrupt:
        fsm.stop("Ctrl+C 中止")
    finally:
        nav.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
