# -*- coding: utf-8 -*-
"""Phase 3：虚拟画线解析、路线存档、断点续跑与 1→2→3→4→5→6 巡逻引擎

能力清单
--------
1. **画线解析（`parse_virtual_line`）**：
   - 接收前端鼠标绘制的原始世界坐标点列 → Douglas-Peucker 抽稀 → Chaikin 平滑 →
     均匀重采样（遵循当前档位 `max_segment_m`）→ 可通行性校验（禁止穿过禁行区 Keep-out 或已知强占据墙体）。
2. **路线库持久化（`data/routes/*.json`）**：
   - 原子写入/读取/列表/删除/重命名（支持 `route_1` ~ `route_6` 及任意命名），
     同时保存每条路线的可选站点接待动作绑定。
3. **断点持久化（`data/checkpoints/checkpoint.json`）**：
   - 每次到达航点、暂停、急停或脱困中止时原子落盘（临时文件 + `os.replace`），
     记录地图 ID、巡逻队列、当前路线序号、航点索引与机器人最后位姿，支持【从断点续跑】或【从头重跑】。
4. **巡逻队列引擎（`PatrolEngine`）**：
   - 依序执行 `1 → 2 → 3 → 4 → 5 → 6`（单次走完待命或循环返航 `HOME`）；
   - 站点可选接待动作严格串行：
     `停稳 1.0s → 转向对准(退出必归零角速并恢复 auto) → 上肢动作 / 语音(经 VoiceGate) / 小票 → 上肢复位 0.5s → 续行`；
   - 走完终点自动 `StopMove` + `SetBalanceMode(0)` 稳站进入 `idle`。
"""
from __future__ import annotations

import json
import math
import os
import re
import threading
import time
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from .voice_gate import VoiceGate, get_voice_gate

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_ROUTES_DIR = os.path.join(ROOT_DIR, "data", "routes")
DEFAULT_CHECKPOINTS_DIR = os.path.join(ROOT_DIR, "data", "checkpoints")


def _atomic_write_json(path: str, data: dict) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    tmp = f"{path}.{os.getpid()}.{threading.get_ident()}.tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, ensure_ascii=False, indent=2)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def _sanitize_route_id(name: str) -> str:
    raw = str(name or "").strip()
    if not raw:
        return f"route_{int(time.time())}"
    safe = re.sub(r"[^\w\u4e00-\u9fff\-]+", "_", raw).strip("_")
    return safe or f"route_{int(time.time())}"


def _point_line_dist(pt: Tuple[float, float], a: Tuple[float, float], b: Tuple[float, float]) -> float:
    ax, ay = a
    bx, by = b
    px, py = pt
    dx, dy = bx - ax, by - ay
    denom = dx * dx + dy * dy
    if denom <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / denom))
    proj_x = ax + t * dx
    proj_y = ay + t * dy
    return math.hypot(px - proj_x, py - proj_y)


def _rdp(pts: List[Tuple[float, float]], eps: float) -> List[Tuple[float, float]]:
    """Douglas-Peucker 折线抽稀。"""
    if len(pts) <= 2 or eps <= 0:
        return list(pts)
    dmax = 0.0
    idx = 0
    for i in range(1, len(pts) - 1):
        d = _point_line_dist(pts[i], pts[0], pts[-1])
        if d > dmax:
            dmax = d
            idx = i
    if dmax > eps:
        left = _rdp(pts[: idx + 1], eps)
        right = _rdp(pts[idx:], eps)
        return left[:-1] + right
    return [pts[0], pts[-1]]


def _chaikin_smooth(pts: List[Tuple[float, float]], iters: int = 2) -> List[Tuple[float, float]]:
    """Chaikin 保端点折线平滑。"""
    cur = list(pts)
    for _ in range(max(0, int(iters))):
        if len(cur) <= 2:
            break
        nxt = [cur[0]]
        for i in range(len(cur) - 1):
            x0, y0 = cur[i]
            x1, y1 = cur[i + 1]
            q = (0.75 * x0 + 0.25 * x1, 0.75 * y0 + 0.25 * y1)
            r = (0.25 * x0 + 0.75 * x1, 0.25 * y0 + 0.75 * y1)
            nxt.append(q)
            nxt.append(r)
        nxt.append(cur[-1])
        cur = nxt
    return cur


def _resample_polyline(pts: List[Tuple[float, float]], step: float) -> List[Tuple[float, float]]:
    """按固定弧长重采样折线，并保证保留终点。"""
    if len(pts) <= 1:
        return list(pts)
    step = max(0.08, float(step))
    out = [pts[0]]
    carry = 0.0
    for i in range(len(pts) - 1):
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        seg = math.hypot(x1 - x0, y1 - y0)
        if seg <= 1e-6:
            continue
        ux, uy = (x1 - x0) / seg, (y1 - y0) / seg
        dist = step - carry
        while dist <= seg + 1e-9:
            out.append((x0 + ux * dist, y0 + uy * dist))
            dist += step
        carry = seg - (dist - step)
    if math.hypot(out[-1][0] - pts[-1][0], out[-1][1] - pts[-1][1]) > 0.05:
        out.append(pts[-1])
    else:
        out[-1] = pts[-1]
    return out


def polyline_length(pts: Sequence[Sequence[float]]) -> float:
    if not pts or len(pts) < 2:
        return 0.0
    total = 0.0
    for i in range(len(pts) - 1):
        total += math.hypot(float(pts[i + 1][0]) - float(pts[i][0]),
                            float(pts[i + 1][1]) - float(pts[i][1]))
    return round(total, 3)


def parse_virtual_line(
    raw_points: Sequence[Sequence[float]],
    gridmap=None,
    simplify_eps: float = 0.08,
    smooth_iters: int = 2,
    sample_step: float = 0.35,
    max_segment_m: float = 2.0,
) -> dict:
    """解析前端鼠标绘制的原始世界系点列 → 抽稀 + 平滑 + 采样 + 可通行性校验。

    返回:
      {
        "ok": bool,
        "waypoints": [[x, y], ...],
        "length_m": float,
        "warnings": [...],
        "errors": [...],
      }
    """
    warnings: List[str] = []
    errors: List[str] = []
    cleaned: List[Tuple[float, float]] = []
    for p in (raw_points or []):
        try:
            x, y = float(p[0]), float(p[1])
            if not (math.isfinite(x) and math.isfinite(y)):
                continue
        except (TypeError, ValueError, IndexError):
            continue
        if not cleaned or math.hypot(x - cleaned[-1][0], y - cleaned[-1][1]) >= 0.02:
            cleaned.append((x, y))

    if len(cleaned) < 2:
        return {
            "ok": False,
            "waypoints": [[round(p[0], 3), round(p[1], 3)] for p in cleaned],
            "length_m": 0.0,
            "warnings": warnings,
            "errors": ["虚拟线至少需要 2 个不重合的点"],
        }

    # 1) Douglas-Peucker 抽稀去抖
    simplified = _rdp(cleaned, eps=max(0.0, float(simplify_eps)))
    # 2) Chaikin 平滑
    smoothed = _chaikin_smooth(simplified, iters=smooth_iters)
    # 3) 按安全步距重采样（不超过当前档位 max_segment_m）
    eff_step = min(max(0.15, float(sample_step)), max(0.20, float(max_segment_m)))
    waypoints = _resample_polyline(smoothed, step=eff_step)

    # 4) 可通行性校验（禁止穿过禁行区 Keep-out 或已知强占据墙体）
    if gridmap is not None:
        occ = gridmap.occupancy()
        res = float(gridmap.res)
        for i in range(len(waypoints) - 1):
            x0, y0 = waypoints[i]
            x1, y1 = waypoints[i + 1]
            seg = math.hypot(x1 - x0, y1 - y0)
            n_chk = max(2, int(math.ceil(seg / max(0.04, res))))
            for k in range(n_chk + 1):
                t = k / n_chk
                wx = x0 + (x1 - x0) * t
                wy = y0 + (y1 - y0) * t
                if hasattr(gridmap, "in_keepout") and gridmap.in_keepout(wx, wy):
                    errors.append(f"路段 {i+1} 穿过禁行区（{wx:.2f}, {wy:.2f}）")
                    break
                ix, iy = gridmap.world_to_idx(wx, wy)
                if not gridmap.in_bounds(ix, iy):
                    warnings.append(f"航点 ({wx:.2f}, {wy:.2f}) 超出当前地图范围")
                    break
                if int(occ[iy, ix]) == 100:
                    errors.append(f"路段 {i+1} 穿过已知障碍/墙体（{wx:.2f}, {wy:.2f}）")
                    break
            if errors:
                break

    wp_list = [[round(x, 3), round(y, 3)] for x, y in waypoints]
    return {
        "ok": len(errors) == 0,
        "waypoints": wp_list,
        "length_m": polyline_length(wp_list),
        "raw_count": len(cleaned),
        "wp_count": len(wp_list),
        "warnings": warnings,
        "errors": errors,
    }


class RouteManager:
    """路线库（data/routes/）与断点文件（data/checkpoints/checkpoint.json）持久化管理器。"""

    def __init__(
        self,
        routes_dir: str = DEFAULT_ROUTES_DIR,
        checkpoints_dir: str = DEFAULT_CHECKPOINTS_DIR,
    ):
        self.routes_dir = os.path.abspath(routes_dir)
        self.checkpoints_dir = os.path.abspath(checkpoints_dir)
        self.checkpoint_path = os.path.join(self.checkpoints_dir, "checkpoint.json")
        self._lock = threading.RLock()
        os.makedirs(self.routes_dir, exist_ok=True)
        os.makedirs(self.checkpoints_dir, exist_ok=True)

    # ---------------- 路线 CRUD ----------------
    def _route_path(self, route_id: str) -> str:
        sid = _sanitize_route_id(route_id)
        return os.path.join(self.routes_dir, f"{sid}.json")

    def save_route(
        self,
        route_id: str,
        points: Sequence[Sequence[float]],
        name: Optional[str] = None,
        stations: Optional[List[dict]] = None,
        meta: Optional[dict] = None,
        gridmap=None,
        parse: bool = True,
        sample_step: float = 0.35,
        max_segment_m: float = 2.0,
    ) -> Tuple[bool, dict]:
        sid = _sanitize_route_id(route_id)
        if parse:
            parsed = parse_virtual_line(
                points,
                gridmap=gridmap,
                sample_step=sample_step,
                max_segment_m=max_segment_m,
            )
            if not parsed["ok"]:
                return False, {
                    "ok": False,
                    "msg": "；".join(parsed["errors"]),
                    "errors": parsed["errors"],
                    "warnings": parsed["warnings"],
                }
            waypoints = parsed["waypoints"]
            warnings = parsed["warnings"]
        else:
            waypoints = [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in (points or [])]
            if len(waypoints) < 2:
                return False, {"ok": False, "msg": "路线至少需要 2 个航点"}
            warnings = []

        record = {
            "id": sid,
            "name": str(name or sid),
            "waypoints": waypoints,
            "length_m": polyline_length(waypoints),
            "stations": [dict(s) for s in (stations or [])],
            "meta": dict(meta or {}),
            "updated_at": round(time.time(), 3),
        }
        with self._lock:
            _atomic_write_json(self._route_path(sid), record)
        return True, {"ok": True, "route": record, "warnings": warnings, "msg": f"路线 {sid} 已保存"}

    def get_route(self, route_id: str) -> Optional[dict]:
        path = self._route_path(route_id)
        with self._lock:
            if not os.path.isfile(path):
                return None
            with open(path, "r", encoding="utf-8") as f:
                return json.load(f)

    def list_routes(self) -> List[dict]:
        out = []
        with self._lock:
            if not os.path.isdir(self.routes_dir):
                return out
            for fn in sorted(os.listdir(self.routes_dir)):
                if not fn.endswith(".json"):
                    continue
                fp = os.path.join(self.routes_dir, fn)
                try:
                    with open(fp, "r", encoding="utf-8") as f:
                        d = json.load(f)
                    if isinstance(d, dict) and d.get("id"):
                        out.append(d)
                except Exception:  # noqa: BLE001
                    continue
        # 按 route_1..route_6 自然序号排序
        def _nat_key(rec):
            s = str(rec.get("id", ""))
            m = re.match(r"^(.*?)(\d+)$", s)
            return (m.group(1), int(m.group(2))) if m else (s, 0)
        out.sort(key=_nat_key)
        return out

    def delete_route(self, route_id: str) -> Tuple[bool, str]:
        path = self._route_path(route_id)
        with self._lock:
            if not os.path.isfile(path):
                return False, f"路线 {route_id} 不存在"
            os.remove(path)
        return True, f"已删除路线 {route_id}"

    # ---------------- 断点读写（原子持久化） ----------------
    def save_checkpoint(
        self,
        queue: Sequence[str],
        route_idx: int,
        wp_idx: int,
        last_pose: Sequence[float],
        status: str = "running",
        map_id: str = "default",
        loop_mode: str = "once",
        completed_routes: Optional[Sequence[str]] = None,
        reason: str = "",
    ) -> dict:
        ckpt = {
            "map_id": str(map_id or "default"),
            "queue": [str(r) for r in queue],
            "loop_mode": str(loop_mode or "once"),
            "route_idx": int(route_idx),
            "wp_idx": int(wp_idx),
            "last_pose": [round(float(v), 4) for v in last_pose[:3]],
            "status": str(status),
            "reason": str(reason),
            "completed_routes": list(completed_routes or []),
            "updated_at": round(time.time(), 3),
        }
        with self._lock:
            _atomic_write_json(self.checkpoint_path, ckpt)
        return ckpt

    def load_checkpoint(self) -> Optional[dict]:
        with self._lock:
            if not os.path.isfile(self.checkpoint_path):
                return None
            try:
                with open(self.checkpoint_path, "r", encoding="utf-8") as f:
                    d = json.load(f)
                return d if isinstance(d, dict) else None
            except Exception:  # noqa: BLE001
                return None

    def clear_checkpoint(self) -> None:
        with self._lock:
            if os.path.isfile(self.checkpoint_path):
                os.remove(self.checkpoint_path)

    def has_resumable_checkpoint(self) -> bool:
        ckpt = self.load_checkpoint()
        if not ckpt:
            return False
        if ckpt.get("status") == "completed":
            return False
        q = ckpt.get("queue") or []
        ridx = int(ckpt.get("route_idx", 0))
        return bool(q) and 0 <= ridx < len(q)


class PatrolEngine:
    """1→2→3→4→5→6 巡逻队列、断点续跑与站点串行接待协同引擎。"""

    def __init__(
        self,
        nav,
        route_manager: Optional[RouteManager] = None,
        voice_gate: Optional[VoiceGate] = None,
        speak_backend: Optional[Callable[[str], object]] = None,
        pose_backend: Optional[Callable[[str], object]] = None,
        face_guest_backend: Optional[Callable[[], Tuple[bool, str]]] = None,
        ticket_backend: Optional[Callable[[str], dict]] = None,
        settle_s: float = 1.0,
        arm_reset_s: float = 0.5,
        log_fn: Optional[Callable[[str], None]] = None,
    ):
        self.nav = nav
        self.rm = route_manager or RouteManager()
        self.voice_gate = voice_gate or get_voice_gate()
        self.speak_backend = speak_backend
        self.pose_backend = pose_backend
        self.face_guest_backend = face_guest_backend
        self.ticket_backend = ticket_backend
        self.settle_s = float(settle_s)
        self.arm_reset_s = float(arm_reset_s)
        self._log = log_fn or (lambda m: print(f"[patrol] {m}", flush=True))

        self._lock = threading.RLock()
        self._stop_ev = threading.Event()
        self._th: Optional[threading.Thread] = None

        self.state = "idle"           # idle / running / paused / estop / returning_home / blocked / completed
        self.msg = "待命"
        self.map_id = "default"
        self.queue: List[str] = []
        self.loop_mode = "once"       # once / loop_home
        self.route_idx = 0
        self.wp_idx = 0
        self.completed_routes: List[str] = []
        self.cycles_done = 0
        self.current_route: Optional[dict] = None
        self.station_events: List[dict] = []

    def _current_pose3(self) -> Tuple[float, float, float]:
        try:
            x, y, yaw, _ = self.nav.hub.pose()
            return float(x), float(y), float(yaw)
        except Exception:  # noqa: BLE001
            return 0.0, 0.0, 0.0

    def _persist(self, status: str, reason: str = "") -> dict:
        return self.rm.save_checkpoint(
            queue=self.queue,
            route_idx=self.route_idx,
            wp_idx=self.wp_idx,
            last_pose=self._current_pose3(),
            status=status,
            map_id=self.map_id,
            loop_mode=self.loop_mode,
            completed_routes=self.completed_routes,
            reason=reason,
        )

    def _park_safe_idle(self, reason: str) -> None:
        """终极安全停稳：StopMove + BalanceMode(0) 进入待命，绝不发 Damp(1)。"""
        try:
            self.nav.cancel()
        except Exception:  # noqa: BLE001
            pass
        try:
            self.nav.shell.stop(reason)
        except Exception:  # noqa: BLE001
            pass
        try:
            if getattr(self.nav, "l1", None) is not None:
                self.nav.l1.set_balance_mode(0)
        except Exception:  # noqa: BLE001
            pass

    # ---------------- 队列启动 / 暂停 / 续跑 / 返航 ----------------
    def start_queue(
        self,
        route_ids: Sequence[str],
        loop_mode: str = "once",
        map_id: str = "default",
        start_route_idx: int = 0,
        start_wp_idx: int = 0,
        completed_routes: Optional[Sequence[str]] = None,
        run_async: bool = True,
    ) -> Tuple[bool, str]:
        q = [str(r) for r in (route_ids or [])]
        if not q:
            return False, "巡逻队列为空"
        missing = [rid for rid in q if self.rm.get_route(rid) is None]
        if missing:
            return False, f"找不到路线：{missing}"

        self.stop_worker()
        with self._lock:
            self.queue = q
            self.loop_mode = "loop_home" if str(loop_mode) == "loop_home" else "once"
            self.map_id = str(map_id or "default")
            self.route_idx = max(0, min(int(start_route_idx), len(q) - 1))
            self.wp_idx = max(0, int(start_wp_idx))
            self.completed_routes = list(completed_routes or [])
            self.current_route = self.rm.get_route(self.queue[self.route_idx])
            self.state = "running"
            self.msg = f"开始巡逻：{' → '.join(self.queue)}（第 {self.route_idx + 1} 段，航点 #{self.wp_idx}）"
            self._stop_ev.clear()
            self._persist("running", "启动巡逻")

        self._dispatch_current_wp()
        self._log(self.msg)
        if run_async:
            self._th = threading.Thread(target=self._worker_loop, name="patrol-engine", daemon=True)
            self._th.start()
        return True, self.msg

    def resume_from_checkpoint(self, run_async: bool = True) -> Tuple[bool, str]:
        ckpt = self.rm.load_checkpoint()
        if not ckpt:
            return False, "没有可恢复的断点文件"
        if ckpt.get("status") == "completed":
            return False, "上次巡逻已全部完成，无需续跑（请重新选择路线）"
        q = ckpt.get("queue") or []
        ridx = int(ckpt.get("route_idx", 0))
        widx = int(ckpt.get("wp_idx", 0))
        if not q or ridx >= len(q):
            return False, "断点队列无效"
        # 解除可能遗留的软急停提示（若是硬件急停则由上层显式解除）
        ok, msg = self.start_queue(
            route_ids=q,
            loop_mode=ckpt.get("loop_mode", "once"),
            map_id=ckpt.get("map_id", "default"),
            start_route_idx=ridx,
            start_wp_idx=widx,
            completed_routes=ckpt.get("completed_routes") or [],
            run_async=run_async,
        )
        if ok:
            self._log(f"▶ 已从断点续跑：路线 {q[ridx]} ({ridx+1}/{len(q)}) 航点 #{widx}")
        return ok, msg

    def pause_and_checkpoint(self, reason: str = "人工暂停并保存断点") -> Tuple[bool, dict]:
        self._stop_ev.set()
        with self._lock:
            self.state = "paused"
            self.msg = reason
            ckpt = self._persist("paused", reason)
        self._park_safe_idle(reason)
        self._log(f"⏸ {reason}（断点已保存：{ckpt['queue'][ckpt['route_idx']] if ckpt['queue'] else '-'} #{ckpt['wp_idx']}）")
        return True, ckpt

    def estop_and_checkpoint(self, reason: str = "人工急停") -> Tuple[bool, dict]:
        self._stop_ev.set()
        with self._lock:
            self.state = "estop"
            self.msg = reason
            ckpt = self._persist("estop", reason)
        try:
            self.nav.shell.estop(reason)
        except Exception:  # noqa: BLE001
            pass
        try:
            self.nav.cancel()
        except Exception:  # noqa: BLE001
            pass
        self._log(f"⛔ 急停并已落盘断点：{reason}")
        return True, ckpt

    def return_home(self, run_async: bool = True) -> Tuple[bool, str]:
        self.stop_worker()
        hx, hy, _ = getattr(self.nav, "home_pose", (0.0, 0.0, 0.0))
        with self._lock:
            self.state = "returning_home"
            self.msg = f"正在返航 HOME ({hx:.2f}, {hy:.2f})"
            self._stop_ev.clear()
        self.nav.set_goal(hx, hy, name="HOME")
        self._log(self.msg)
        if run_async:
            self._th = threading.Thread(target=self._home_loop, name="patrol-home", daemon=True)
            self._th.start()
        return True, self.msg

    def stop_worker(self) -> None:
        self._stop_ev.set()
        th = self._th
        if th is not None and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=1.5)
        self._th = None

    # ---------------- 单步推进（后台线程与仿真测试共用） ----------------
    def _dispatch_current_wp(self) -> None:
        with self._lock:
            if not self.queue or self.route_idx >= len(self.queue):
                return
            rt = self.rm.get_route(self.queue[self.route_idx])
            self.current_route = rt
            if not rt or not rt.get("waypoints"):
                return
            wps = rt["waypoints"]
            self.wp_idx = max(0, min(self.wp_idx, len(wps) - 1))
            # 若机器人当前已紧贴起点航点（例如画线从当前脚下开始）且该点无站点动作，直接前进到下一航点
            px, py, _ = self._current_pose3()
            bound_wps = {int(s.get("wp_idx", -1)) for s in (rt.get("stations") or [])}
            while (
                self.wp_idx + 1 < len(wps)
                and self.wp_idx not in bound_wps
                and math.hypot(wps[self.wp_idx][0] - px, wps[self.wp_idx][1] - py) < 0.15
            ):
                self.wp_idx += 1
            remaining_line = [tuple(p) for p in wps[self.wp_idx:]]
            target = wps[self.wp_idx]
            wp_name = f"{rt['id']}#WP{self.wp_idx + 1}"
            self.msg = f"执行 {rt['name']} ({self.route_idx + 1}/{len(self.queue)}) → 航点 {self.wp_idx + 1}/{len(wps)}"
        # 下发当前航点，同时把剩余虚拟线作为参考线以便动态绕障回线
        self.nav.set_goal(target[0], target[1], name=wp_name, ref_path=remaining_line)

    def _run_station_actions_serial(self, route: dict, wp_idx: int) -> None:
        """可选站点接待动作（严格串行：停稳1s → 转向对准 → 上肢/语音/小票 → 上肢复位0.5s → 续行）。"""
        stations = [s for s in (route.get("stations") or []) if int(s.get("wp_idx", -1)) == int(wp_idx)]
        if not stations:
            return
        for st in stations:
            # 1) 停稳 1.0s + BalanceMode=0
            self.nav.shell.stop("站点停稳")
            if getattr(self.nav, "l1", None) is not None:
                self.nav.l1.set_balance_mode(0)
            if self.settle_s > 0:
                time.sleep(self.settle_s)

            # 2) 可选转向对准（退出必归零角速并 resume_auto）
            if st.get("face_guest") and self.face_guest_backend is not None:
                try:
                    self.face_guest_backend()
                finally:
                    try:
                        self.nav.set_velocity(0.0, 0.0)
                        self.nav.resume_auto()
                    except Exception:  # noqa: BLE001
                        pass

            # 3) 上肢动作 / 语音（强制过 VoiceGate 默认静音总开关）/ 小票三道闸
            pose_name = st.get("pose")
            if pose_name and self.pose_backend is not None:
                try:
                    self.pose_backend(str(pose_name))
                except Exception:  # noqa: BLE001
                    pass

            say_text = st.get("say")
            sent_voice = False
            if say_text:
                sent_voice, vmsg = self.voice_gate.dispatch(
                    str(say_text),
                    sender_fn=self.speak_backend,
                    source=f"station:{route.get('id')}#{wp_idx}",
                )
                self._log(vmsg)

            ticket_res = None
            if st.get("issue_ticket") and self.ticket_backend is not None:
                try:
                    ticket_res = self.ticket_backend(str(st.get("ticket_text") or f"站点 {route.get('id')} 接待"))
                except Exception:  # noqa: BLE001
                    ticket_res = None

            # 4) 上肢复位 0.5s
            if pose_name and self.pose_backend is not None:
                try:
                    self.pose_backend("reset")
                except Exception:  # noqa: BLE001
                    pass
                if self.arm_reset_s > 0:
                    time.sleep(self.arm_reset_s)

            self.station_events.append({
                "route_id": route.get("id"),
                "wp_idx": wp_idx,
                "pose": pose_name,
                "voice_sent": sent_voice,
                "ticket": ticket_res,
                "t": round(time.time(), 3),
            })

    def tick(self) -> str:
        """非阻塞推进一次巡逻状态机（供后台线程和确定性仿真闭环测试调用）。返回当前 state。"""
        with self._lock:
            if self.state != "running":
                return self.state
            rt = self.current_route

        st = self.nav.status()
        nav_state = st.get("state")

        # 急停或脱困 3 次失败 → 立刻落盘断点并安全停稳
        if st.get("estop"):
            self.estop_and_checkpoint("导航触发急停")
            return self.state
        if st.get("recovery_state") == "failed":
            with self._lock:
                self.state = "blocked"
                self.msg = st.get("msg") or "脱困失败，已落盘断点并安全停稳"
                self._persist("recovery_stopped", self.msg)
            self._park_safe_idle(self.msg)
            return self.state

        if nav_state == "arrived":
            if rt is None:
                return self.state
            wps = rt.get("waypoints") or []
            finished_wp = self.wp_idx
            # 执行可选站点串行接待动作
            self._run_station_actions_serial(rt, finished_wp)

            with self._lock:
                if self.wp_idx + 1 < len(wps):
                    self.wp_idx += 1
                    self._persist("running", f"已到达 {rt['id']}#WP{finished_wp + 1}")
                    need_next_wp = True
                    finished_all = False
                else:
                    # 当前路线走完
                    self.completed_routes.append(rt["id"])
                    if self.route_idx + 1 < len(self.queue):
                        self.route_idx += 1
                        self.wp_idx = 0
                        self._persist("running", f"路线 {rt['id']} 完成，切下一条")
                        need_next_wp = True
                        finished_all = False
                    elif self.loop_mode == "loop_home":
                        self.cycles_done += 1
                        self.route_idx = 0
                        self.wp_idx = 0
                        self._persist("running", f"第 {self.cycles_done} 轮巡逻完成，循环重跑")
                        need_next_wp = True
                        finished_all = False
                    else:
                        self.cycles_done += 1
                        self.state = "idle"
                        self.msg = f"全部 {len(self.queue)} 条路线已走完，双脚停稳待命"
                        self._persist("completed", self.msg)
                        need_next_wp = False
                        finished_all = True

            if finished_all:
                self._park_safe_idle(self.msg)
                self._log(f"✓ {self.msg}")
            elif need_next_wp:
                self._dispatch_current_wp()

        return self.state

    def _worker_loop(self) -> None:
        while not self._stop_ev.is_set():
            st = self.tick()
            if st in ("idle", "paused", "estop", "blocked", "completed"):
                break
            time.sleep(0.15)

    def _home_loop(self) -> None:
        while not self._stop_ev.is_set():
            st = self.nav.status()
            if st.get("state") == "arrived":
                with self._lock:
                    self.state = "idle"
                    self.msg = "已返航 HOME 并停稳待命"
                self._park_safe_idle(self.msg)
                self._log(f"✓ {self.msg}")
                break
            if st.get("estop") or st.get("recovery_state") == "failed":
                with self._lock:
                    self.state = "blocked"
                    self.msg = st.get("msg") or "返航中断"
                self._park_safe_idle(self.msg)
                break
            time.sleep(0.15)

    def status(self) -> dict:
        ckpt = self.rm.load_checkpoint()
        with self._lock:
            rt = self.current_route
            total_wps = len(rt.get("waypoints") or []) if rt else 0
            return {
                "state": self.state,
                "msg": self.msg,
                "queue": list(self.queue),
                "loop_mode": self.loop_mode,
                "route_idx": self.route_idx,
                "route_id": self.queue[self.route_idx] if (0 <= self.route_idx < len(self.queue)) else None,
                "wp_idx": self.wp_idx,
                "total_wps": total_wps,
                "completed_routes": list(self.completed_routes),
                "cycles_done": self.cycles_done,
                "has_checkpoint": self.rm.has_resumable_checkpoint(),
                "checkpoint": ckpt,
                "voice": self.voice_gate.status(),
            }
