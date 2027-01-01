# -*- coding: utf-8 -*-
"""把接待能力（剧本 / 三段状态机 / 找人 / 语音 / 小票 / 大模型）接进 LidarNav

★ 2026-12-28 整合（用户拍板：合并成一个独立桌面软件，而不是网页）

原先接待逻辑散在 `reception_app.py`（1778 行，含 HTTP 5020 + 网页界面）里，
现在本模块是「唯一实现」：

    · 接待的**核心逻辑**（剧本、导演、状态机、能力注入、找人判定）从
      reception_app.py 搬到这里，只依赖纯逻辑（不依赖网页/HTTP 服务器）；
    · `reception_app.py` 退化为**可选兼容薄壳**（保留 HTTP 接口给自动化测试）；
    · 界面由 `lidar_nav/main.py`（PySide6 单窗口、双模式）直接调用本模块。

依赖的解耦点
------------
1. 导航：`RecepcionDirector` 只 duck-typing 用 `nav.set_goal / set_velocity /
   cancel / status / hub.pose`，`lidar_nav.core.runner.NavRunner` 已补齐同名方法。
2. 点云：`lidar_person.snapshot()` 原来自己拉 `127.0.0.1:5011/lidar/cloud`，
   但 lidar_nav 直连 MID-360 56301，两者抢同一个 UDP 口。这里改成
   **可注入点云来源**（`cloud_provider`），由 NavRunner 的点云提供。
3. 语音/动作/大模型：仍走时迁桥（5011 TTS + mic、5012 arm_sdk 动作、5013 视觉、
   11434 ollama）——这些桥不碰雷达，可以和 lidar_nav 同时开。
   ★ 5011 的 sensor_bridge 必须带 `SHIQIAN_LIDAR_ENABLE=0` 才不抢 56301。
"""
from __future__ import annotations

import json
import math
import threading
import time

# ============================================================================
# 常量与三段式状态机（原 reception_app.py 里的 PHASE_SCRIPTS 等，原样保留）
# ============================================================================
PHASE_ORDER = ("searching", "found", "guiding")
VOTE_MIN = 2.8          # 雷达投票阈值（≥ 才算"有访客"）
TTS_TAIL_S = 1.2        # 说完话再听，防自听（软件 AEC 尾巴）
PRESENT_HOLD_S = 1.0    # "有访客"要持续这么久才认

# 找人的绝对硬上限（米）——安全参数，不靠剧本自觉（见 nav/reception.py）
MAX_SEARCH_RADIUS = 5.0
SEARCH_LEG = 0.80

# 三段式小剧本（★ 与旧 reception_app.py 完全一致，text/文案不要随意改）
PHASE_SCRIPTS = {
    # ---- ① 找人态：一圈一圈找，找到就退出这一阶段 ----
    "searching": {
        "name": "找人",
        "stations": {"待机点": [0.0, 0.0]},
        "script": [
            {"do": "label", "name": "again"},
            {"do": "search_guest", "radius": 5.0, "legs": 6,
             "settle": 1.2, "timeout": 180,
             # 找一圈没找到不是"失败"，是"接着找"。
             "on_fail": "restart"},
            {"do": "stop"},
        ],
    },
    # ---- ② 待触发态：对准人、发邀请，然后停住等人按按钮 ----
    "found": {
        "name": "已找到人（等待开始接待）",
        "stations": {},
        "script": [
            {"do": "face", "deg": 0},
            {"do": "say", "text": "你好呀！我是时迁，今天的校园接待员。"},
            {"do": "pose", "name": "wave"},
            # timeout 必须覆盖说完话后的余量（say 异步，listen 先被 tts_until 挡）
            {"do": "listen", "timeout": 12.0},
            {"do": "mark", "text": "等待「开始接待」按钮"},
            {"do": "stop"},
        ],
    },
    # ---- ③ 接待态：带到站台。内部导航自动避障，人不用管 ----
    "guiding": {
        "name": "接待引导",
        "stations": {"站台": [2.0, 0.8]},
        "script": [
            {"do": "say", "text": "这边请，我带你过去。"},
            {"do": "pose", "name": "present"},
            {"do": "goto", "station": "站台", "timeout": 120,
             "on_fail": "retry", "max_retry": 2},
            {"do": "face", "deg": 0},
            {"do": "say", "text": "到了，这里就是我们要去的地方。"},
            {"do": "pose", "name": "present"},
            {"do": "listen", "timeout": 12.0},
            {"do": "stop"},
        ],
    },
}
DEFAULT_SCRIPT = PHASE_SCRIPTS["searching"]

# 默认站点（与旧剧本一致；界面详细模式可改）
DEFAULT_STATIONS = {
    "迎宾点": (0.0, 0.0),
    "展台A": (2.4, 1.2),
    "出口": (-0.5, 3.0),
}

# 桥地址（与旧 reception_app 一致）
SENSOR = "http://127.0.0.1:5011"
MOTION = "http://127.0.0.1:5012"
VISION = "http://127.0.0.1:5013"

# 起立链路常量（原样保留：0/1/2/3 → 1 → 4 → 200 → (501)）
SPEED_OK = (200, 501, 801, 802)
KNEE_FREE = 1.0


def _http_json(url, payload=None, timeout=4.0):
    """极简 HTTP JSON 帮助函数（不依赖 requests）。"""
    import urllib.request
    data = None
    headers = {}
    if payload is not None:
        data = json.dumps(payload).encode("utf-8")
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=data, headers=headers)
    with urllib.request.urlopen(req, timeout=timeout) as r:
        raw = r.read()
    try:
        return json.loads(raw.decode("utf-8", "replace"))
    except Exception:
        return {}


# ============================================================================
# 能力注入（语音 / 动作 / 视觉 / 大模型）——从 reception_app 原样移植
# ============================================================================
class ReceptionIo:
    """接待用到的全部外部能力（语音、动作、视觉、小票、大模型）。

    与导航完全解耦：只通过 HTTP 调的走 HTTP；需要点云的走 `cloud_provider`
    注入（由 NavRunner 提供，避免和 lidar_nav 抢 56301）。
    """

    def __init__(self, cloud_provider=None, sensor=SENSOR, motion=MOTION,
                 vision=VISION):
        self.sensor = sensor
        self.motion = motion
        self.vision = vision
        self.cloud_provider = cloud_provider   # callable() -> (N,3) 机体系点云
        self.tts_until = 0.0
        self.last_ticket = None
        self._kit = None
        self._kit_tried = False

    # ---------------- 语音合成 ----------------
    def speak(self, text):
        """发 TTS 并记下"预计说完时间"（软件 AEC：说完前不收音）。"""
        text = str(text or "").strip()
        if not text:
            return False
        dur = 0.6 + len(text) / 4.5 + TTS_TAIL_S
        self.tts_until = max(self.tts_until, time.time() + dur)
        try:
            _http_json(self.sensor + "/tts", {"text": text}, timeout=6.0)
            return True
        except Exception:
            return False

    # ---------------- 麦克风 ----------------
    def listen(self, timeout=12.0):
        """等 TTS 结束 → 开麦克风 → 只认新且晚于 tts_guard 的片段。"""
        t_end = self.tts_until + 0.3
        wait = max(0.0, t_end - time.time())
        if wait > 0:
            time.sleep(min(wait, 6.0))
        guard = self.tts_until
        try:
            before = _http_json(self.sensor + "/segments", timeout=3.0)
            seen = {s.get("id") for s in (before.get("segments") or [])}
            _http_json(self.sensor + "/mic/start", {"auto": True}, timeout=4.0)
        except Exception:
            return ""
        t0 = time.time()
        best = ""
        while time.time() - t0 < float(timeout):
            time.sleep(0.4)
            try:
                d = _http_json(self.sensor + "/segments", timeout=3.0)
            except Exception:
                continue
            for s in (d.get("segments") or []):
                if s.get("id") in seen:
                    continue
                if float(s.get("ts") or 0) <= guard:
                    continue
                txt = str(s.get("text") or "").strip()
                if len(txt) >= 2 and len(txt) > len(best):
                    best = txt
        return best

    # ---------------- 动作 ----------------
    def play_pose(self, name, speed=0.2):
        try:
            _http_json(self.motion + "/play",
                       {"name": name, "speed": speed, "mode": "arm_sdk"},
                       timeout=4.0)
            return True
        except Exception:
            return False

    # ---------------- 视觉 ----------------
    def vision_state(self):
        try:
            return _http_json(self.vision + "/state", timeout=2.0)
        except Exception:
            return {}

    # ---------------- 小票 + 大模型 ----------------
    def kit(self):
        if self._kit_tried:
            return self._kit
        self._kit_tried = True
        try:
            from helpers.shiqian_bridge import ShiqianKit
            self._kit = ShiqianKit()
        except Exception:
            self._kit = None
        return self._kit

    def guest_info(self, text):
        """把访客说的话交给大模型记忆并出小票。返回 dict（含 ok/memory/ticket）。"""
        k = self.kit()
        if k is None:
            return {"ok": False, "msg": "时迁桥不可用（helpers/shiqian_bridge.py）"}
        try:
            r = k.remember_and_issue(text)
            if isinstance(r, dict) and r.get("ticket"):
                self.last_ticket = r
            return r
        except Exception as e:  # noqa: BLE001
            return {"ok": False, "msg": f"小票/大模型失败：{e}"}

    def volume(self):
        try:
            return _http_json(self.sensor + "/volume", timeout=2.0)
        except Exception:
            return {}

    def set_volume(self, v):
        try:
            return _http_json(self.sensor + "/volume", {"volume": int(v)}, timeout=2.0)
        except Exception:
            return {}


# ============================================================================
# 雷达找人（原 lidar_person.py 的判定，改成可注入点云）
# ============================================================================
class PersonFinder:
    """用机体系点云找人。点云由 cloud_provider 注入（来自 NavRunner）。"""

    LEG_Z = (0.10, 0.95)
    BODY_Z = (0.95, 1.55)
    SELF_R = 0.45
    MAX_R = 5.0
    WIDTH_MIN = 0.15
    WIDTH_MAX = 0.75
    VSPAN_MIN = 0.32
    MIN_PTS = 6
    CACHE_TTL = 0.35
    VOTE_FRAMES = 6
    VOTE_DECAY = 0.88

    def __init__(self, cloud_provider=None):
        self.cloud_provider = cloud_provider
        # ★ RLock（非重入锁）：snapshot() 持锁里调 _vote() 又要同一把锁 → 死锁
        self._lock = threading.RLock()
        self._votes = []
        self._cache = None
        self._cache_t = 0.0
        self._last_n = 0

    def reset_votes(self):
        with self._lock:
            self._votes = []

    def snapshot(self, yaw_deg=None, max_r=MAX_R):
        """返回 {ok, person, cands, n_points, vote, vote_deg, rel_deg, side, msg}。

        点云来源：优先 cloud_provider，其次 lidar_person.fetch_cloud（兼容旧环境）。
        """
        now = time.time()
        with self._lock:
            if self._cache is not None and now - self._cache_t < self.CACHE_TTL:
                base = dict(self._cache)
                return self._with_yaw(base, yaw_deg)
        pts = None
        if self.cloud_provider is not None:
            try:
                pts = self.cloud_provider()
            except Exception:
                pts = None
        if pts is None:
            try:
                import lidar_person as _lp
                pts = _lp.fetch_cloud()
            except Exception:
                pts = None
        if pts is None:
            return {"ok": False, "person": False, "cands": [], "n_points": 0,
                    "vote": 0.0, "vote_deg": None, "rel_deg": None,
                    "side": "", "msg": "无点云"}
        import numpy as np
        P = np.asarray(pts, dtype=np.float32)
        if P.ndim != 2 or P.shape[1] < 3:
            return {"ok": False, "person": False, "cands": [], "n_points": 0,
                    "vote": 0.0, "vote_deg": None, "rel_deg": None,
                    "side": "", "msg": "点云格式错"}
        self._last_n = int(len(P))
        cands = self._cluster(P, max_r)
        cands = self._score(cands)
        with self._lock:
            self._vote(cands)
            best = max(self._votes, key=lambda c: c["score"]) if self._votes else None
            person = bool(best and best["score"] >= VOTE_MIN)
            base = {
                "ok": True, "person": person, "cands": cands,
                "n_points": int(len(P)),
                "vote": round(best["score"], 2) if best else 0.0,
                "vote_deg": round(best["deg"], 1) if best else None,
                "msg": "",
            }
            self._cache = base
            self._cache_t = now
        return self._with_yaw(base, yaw_deg)

    def _with_yaw(self, base, yaw_deg):
        out = dict(base)
        if yaw_deg is None:
            return out
        vd = out.get("vote_deg")
        if vd is None:
            out.update(rel_deg=None, side="")
            return out
        rel = (float(vd) - float(yaw_deg) + 180.0) % 360.0 - 180.0
        out["rel_deg"] = round(rel, 1)
        out["side"] = "右" if rel < 0 else ("左" if rel > 0 else "正前")
        return out

    # --- 聚类（2° 方位箱合并）---
    def _cluster(self, P, max_r):
        import numpy as np
        r = np.hypot(P[:, 0], P[:, 1])
        z = P[:, 2]
        m = (r > self.SELF_R) & (r < float(max_r)) & (z > self.LEG_Z[0]) & (z < self.BODY_Z[1])
        P, r, z = P[m], r[m], z[m]
        if len(P) < self.MIN_PTS:
            return []
        ang = np.degrees(np.arctan2(P[:, 1], P[:, 0]))
        bins = np.round(ang / 2.0).astype(int)
        order = np.argsort(bins)
        out = []
        cur_b, cur = None, []
        for i in order:
            b = int(bins[i])
            if cur_b is None or b == cur_b or b == cur_b + 1:
                cur.append(i)
                cur_b = b
            else:
                c = self._mk(P, r, z, cur)
                if c:
                    out.append(c)
                cur, cur_b = [i], b
        c = self._mk(P, r, z, cur)
        if c:
            out.append(c)
        # 相邻合并（径向差 < 0.30 且竖直重叠 > -0.10）
        merged = []
        for c in sorted(out, key=lambda c: c["r"]):
            if merged and abs(c["r"] - merged[-1]["r"]) < 0.30 and \
                    c["z0"] <= merged[-1]["z1"] + 0.10 and c["z1"] >= merged[-1]["z0"] - 0.10:
                m0 = merged[-1]
                tot = m0["n"] + c["n"]
                m0["r"] = (m0["r"] * m0["n"] + c["r"] * c["n"]) / tot
                m0["deg"] = (m0["deg"] * m0["n"] + c["deg"] * c["n"]) / tot
                m0["z0"] = min(m0["z0"], c["z0"])
                m0["z1"] = max(m0["z1"], c["z1"])
                m0["n"] = tot
            else:
                merged.append(dict(c))
        return merged

    def _mk(self, P, r, z, idx):
        import numpy as np
        if len(idx) < self.MIN_PTS:
            return None
        idx = np.asarray(idx)
        rr = r[idx]
        zz = z[idx]
        width = float(rr.max() - rr.min())
        span = float(zz.max() - zz.min())
        if not (self.WIDTH_MIN <= width <= self.WIDTH_MAX):
            return None
        if span < self.VSPAN_MIN:
            return None
        deg = float(np.degrees(np.arctan2(P[idx, 1].mean(), P[idx, 0].mean())))
        return dict(r=float(rr.mean()), deg=deg, z0=float(zz.min()),
                    z1=float(zz.max()), n=int(len(idx)), score=0.0)

    def _score(self, cands):
        for c in cands:
            s = 0.0
            if 0.8 <= c["r"] <= 2.5:
                s += 2.5
            if abs(c["deg"]) > 26:
                s -= 2.0
            s += min(1.5, 0.3 * c["n"] / 6.0)
            c["score"] = s
        return cands

    def _vote(self, cands):
        best = max(cands, key=lambda c: c["score"]) if cands else None
        with self._lock:
            vs = [(c["deg"], c["score"]) for c in self._votes]
            vs = [(d, s * self.VOTE_DECAY) for d, s in vs]
            if best is not None and best["score"] > 0:
                vs.append((best["deg"], best["score"]))
            self._votes = [dict(deg=d, score=s) for d, s in vs[-self.VOTE_FRAMES:]]


# ============================================================================
# 接待会话控制器（Director 包装 + 三段状态机 + 找人看守线程）
# ============================================================================
class ReceptionSession:
    """接待的完整状态机（原 reception_app 的 RT + phase_set + _phase_watch）。

    只做状态和流程编排，界面（PySide6 或旧 HTTP 薄壳）调这几个方法：
        start_searching()   开始找人
        begin_guiding()     开始接待（仅 found 态允许）
        abort()             中止
        load_script(dict)   载入自定义剧本
        snapshot()          给界面看的状态
    """

    def __init__(self, nav=None, io=None, log=None, dry=False):
        self.nav = nav
        self.io = io or ReceptionIo()
        self._log = log or (lambda m: print(f"[接待] {m}", flush=True))
        self.dry = bool(dry)
        self.director = None
        self.phase = "idle"        # idle / searching / found / guiding
        self.phase_msg = ""
        self.last_err = ""
        self.logs = []             # [(t, text)] 最多 300 条
        self._lock = threading.RLock()
        self._watcher = None
        self._shutdown = threading.Event()
        self.stations = dict(DEFAULT_STATIONS)

    # ---------------- 日志 ----------------
    def add_log(self, msg):
        with self._lock:
            self.logs.append((time.time(), str(msg)))
            if len(self.logs) > 300:
                self.logs = self.logs[-300:]
        self._log(msg)

    # ---------------- 能力接线 ----------------
    def _make_guest_present(self):
        """雷达为主（person and vote>=VOTE_MIN），视觉为辅。"""
        finder = getattr(self.io, "finder", None)

        def gp():
            try:
                if finder is not None:
                    s = finder.snapshot()
                    if s.get("person") and float(s.get("vote") or 0) >= VOTE_MIN:
                        return True
                vs = self.io.vision_state() or {}
                if vs.get("present") and int(vs.get("faces") or 0) >= 1:
                    return True
            except Exception:  # noqa: BLE001
                pass
            return False

        return gp

    def _make_face_guest(self):
        """转向客人：用雷达方位闭环（rel<0 人在右→w 负）。"""
        def fg(max_deg=45.0, timeout=6.0):
            finder = getattr(self.io, "finder", None)
            t0 = time.time()
            while time.time() - t0 < float(timeout):
                if self.nav is None:
                    return False, "无导航"
                try:
                    x, y, yaw, _ = self.nav.hub.pose()
                except Exception:  # noqa: BLE001
                    return False, "无位姿"
                rel = None
                if finder is not None:
                    s = finder.snapshot(yaw_deg=math.degrees(yaw))
                    rel = s.get("rel_deg")
                if rel is None:
                    return False, "看不到访客"
                if abs(rel) < 7.0:
                    self.nav.set_velocity(0.0, 0.0)
                    return True, "已对准"
                if abs(rel) > float(max_deg):
                    return False, f"偏差 {rel:.0f}° 超限"
                w = max(-0.45, min(0.45, rel * 0.012))
                self.nav.set_velocity(0.0, w)
                time.sleep(0.15)
            self.nav.set_velocity(0.0, 0.0)
            return False, "对准超时"

        return fg

    def _make_guest_info(self):
        def info(text, issue=True):
            return self.io.guest_info(text) if issue else {"ok": True}
        return info

    def make_director(self):
        """建（或复用）ReceptionDirector 并注入全部能力。"""
        if self.director is not None:
            return self.director
        try:
            from nav.reception import ReceptionDirector
        except Exception as e:  # noqa: BLE001
            self.add_log(f"⚠ 无法导入 ReceptionDirector：{e}")
            return None
        d = ReceptionDirector(self.nav, dry=self.dry,
                              log=lambda m: self.add_log(f"[导演] {m}"))
        d.speak = self.io.speak
        d.play_pose = self.io.play_pose
        d.guest_present = self._make_guest_present()
        d.face_guest = self._make_face_guest()
        d.listen = lambda timeout=12.0: self.io.listen(timeout)
        d.on_guest_info = self._make_guest_info()
        self.director = d
        return d

    # ---------------- 剧本 ----------------
    def load_script(self, payload):
        """payload: {"name","stations":{n:[x,y]},{"script":[...]}。返回 (ok, msg)。"""
        from nav.reception import Script, Station
        if not isinstance(payload, dict):
            return False, "剧本为空"
        stations = {}
        for n, v in (payload.get("stations") or {}).items():
            if isinstance(v, dict):
                stations[n] = Station(n, v.get("x", 0), v.get("y", 0),
                                      v.get("yaw_deg"), v.get("note", ""))
            else:
                stations[n] = Station(n, float(v[0]), float(v[1]))
        sc = Script(payload.get("script") or [], payload.get("name", "接待"))
        errs, warns = sc.validate(set(stations))
        if errs:
            return False, "剧本有问题：" + "；".join(errs)
        for w in warns:
            self.add_log(f"⚠ {w}")
        self.stations = {n: (s.x, s.y) for n, s in stations.items()}
        if self.nav is None:
            return True, "剧本校验通过（导航未启动，未载入）"
        try:
            self.nav.waypoints.update({n: [s.x, s.y] for n, s in stations.items()})
        except Exception:  # noqa: BLE001
            pass
        d = self.make_director()
        if d is None:
            return False, "导演创建失败"
        d.load_stations(stations)
        d.load_script(sc)
        self.add_log(f"剧本已载入：{sc.name}，{len(sc.steps)} 步，{len(stations)} 站点")
        return True, "剧本已载入"

    # ---------------- 三段式状态机 ----------------
    def phase_set(self, phase, extra=None):
        from nav.reception import Script
        if phase not in PHASE_SCRIPTS:
            return False, f"未知阶段 {phase}"
        if self.nav is None:
            return False, "导航没启动"
        d = self.director or self.make_director()
        if d is None:
            return False, "还没载入剧本"
        try:
            st = str((d.status() or {}).get("state") or "")
        except Exception:  # noqa: BLE001
            st = ""
        if st in ("running", "waiting", "searching", "listening", "paused"):
            d.abort(f"切阶段到 {phase}")
        p = PHASE_SCRIPTS[phase]
        stations = dict(p.get("stations") or {})
        if extra:
            stations.update(extra)
        sc = Script(list(p.get("script") or []), p.get("name", phase))
        d.load_stations(stations)
        d.load_script(sc)
        errs, warns = d.validate()
        if errs:
            return False, f"{phase} 剧本有问题：" + "；".join(errs)
        for w in warns:
            self.add_log(f"⚠ {w}")
        ok, msg = d.start()
        if not ok:
            return False, f"{phase} 启动失败：{msg}"
        with self._lock:
            self.phase = phase
            self.phase_msg = p.get("name", phase)
        self.add_log(f"阶段 → {phase}（{p.get('name', phase)}）")
        return True, f"已进入 {p.get('name', phase)}"

    def start_searching(self):
        ok, m = self.phase_set("searching")
        if ok:
            self._ensure_watcher()
        return ok, m

    def begin_guiding(self):
        with self._lock:
            ph = self.phase
        if ph == "guiding":
            return True, "已经在接待中"
        if ph != "found":
            return False, (f"当前是「{ph}」，还没找到人。"
                           f"先点「开始找人」，看到人之后再点开始接待")
        d = self.director
        if d is not None:
            try:
                d.abort("开始接待")
            except Exception:  # noqa: BLE001
                pass
        ok, m = self.phase_set("guiding")
        if ok:
            self.add_log("▶ 人工触发：开始接待")
        return ok, m

    def abort(self, why="人工中止"):
        d = self.director
        if d is not None:
            try:
                d.abort(why)
            except Exception:  # noqa: BLE001
                pass
        if self.nav is not None:
            try:
                self.nav.cancel()
            except Exception:  # noqa: BLE001
                pass
        with self._lock:
            self.phase = "idle"
            self.phase_msg = why
        self.add_log(f"接待中止：{why}")
        return True, "已中止"

    # ---------------- 找人看守线程 ----------------
    def _ensure_watcher(self):
        if self._watcher is not None and self._watcher.is_alive():
            return
        self._watcher = threading.Thread(target=self._watch, daemon=True)
        self._watcher.start()

    def _watch(self):
        """找人阶段看到人 → 停住 → 切 found 等人按「开始接待」。"""
        while not self._shutdown.is_set():
            time.sleep(0.3)
            with self._lock:
                ph, d, nav = self.phase, self.director, self.nav
            if ph != "searching" or d is None or nav is None:
                continue
            try:
                ds = d.status() or {}
            except Exception:  # noqa: BLE001
                continue
            if ds.get("state") != "searching":
                continue
            try:
                gp = self._make_guest_present()
                hit1 = gp()
            except Exception:  # noqa: BLE001
                continue
            if not hit1:
                continue
            time.sleep(0.5)
            try:
                hit2 = gp()
            except Exception:  # noqa: BLE001
                continue
            if not hit2:
                continue
            try:
                d.abort("已找到访客")
            except Exception:  # noqa: BLE001
                pass
            try:
                nav.cancel()
                nav.set_velocity(0.0, 0.0)
            except Exception:  # noqa: BLE001
                pass
            ok, m = self.phase_set("found")
            if not ok:
                self.add_log(f"⚠ 切到待接待失败：{m}")
                self.phase_set("searching")

    def close(self):
        self._shutdown.set()
        d = self.director
        if d is not None:
            try:
                d.abort("程序退出")
            except Exception:  # noqa: BLE001
                pass

    # ---------------- 状态快照 ----------------
    def snapshot(self):
        ds = {}
        if self.director is not None:
            try:
                ds = self.director.status() or {}
            except Exception:  # noqa: BLE001
                ds = {}
        return dict(
            phase=self.phase, phase_msg=self.phase_msg,
            director=ds,
            last_err=self.last_err,
            logs=[f"{t:.0f} {m}" for t, m in self.logs[-60:]],
        )
