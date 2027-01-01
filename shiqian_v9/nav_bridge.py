# -*- coding: utf-8 -*-
r"""
L3 导航桥（nav bridge）
========================

为什么单独一个进程
------------------
和 sensor_bridge / motion_bridge 同一个理由：主控台便携版的 runtime 是
Python 3.14，没有 numpy / cyclonedds / unitree_sdk2py。L3 要用点云建图、
A*/DWA 规划、走 L1 的 LocoClient，全都要 conda g1（Python 3.10）。
所以这里单跑一个服务，主控台只负责拉起、转发、展示。

它把 `nav/` 包（D:\DATAWORK\G1\nav）包成 HTTP。**nav 包不知道这个文件存在**，
也不知道时迁存在 —— 依赖是单向的：nav_bridge → nav。

对外接口（默认 127.0.0.1:5014）
--------------------------------
    GET  /health                存活 + 版本
    GET  /state                 状态快照（位姿/目标/路径/安全闸/地图格数/心跳）
    GET  /map.png               占据栅格图（PNG）
    GET  /map                   地图统计（格数、占据率、分辨率）
    POST /start                 {"dry": false, "mode": "auto"|"vfh"}
    POST /stop                  停车并释放（StopMove，**绝不 Damp**）
    POST /goal                  {"x": 1.2, "y": 0.0, "name": "前台"}
    POST /goto                  {"name": "前台"}        按航点名走
    POST /route                 {"names": ["A","B"]}    多站路线
    POST /cancel                取消当前目标
    POST /velocity              {"v": 0.2, "w": 0.0}    手动（游戏直连，仍过安全壳）
    POST /resume                回到自动
    POST /estop                 急停 / 解除
    POST /waypoints             {"迎宾点": [0.8, 0.0], ...} 一次设全部航点
    GET  /script                剧本内容 + 静态检查结果
    POST /script                载入剧本 {"stations": {...}, "script": [...], "name": "..."}
    POST /script/validate       只做静态检查，不落地
    POST /reception/start       开跑剧本
    POST /reception/abort       中止剧本
    GET  /reception             剧本运行状态

安全设计（这一节是这个文件最重要的部分）
----------------------------------------
1. **没有传感器不许 start**。先问一次 bridge /state，DDS 不就绪就拒绝，
   而不是"启动了但走一步触发一次保护"。
2. **本体状态缺失 = 不许走**。倾角/膝力矩读不到时 SafetyShell 直接拦。
   nav 包内部已经这么做，这里只负责把 `body_ok` 透出来让人看得见。
3. **所有 /start 都默认 dry**。要真动必须显式 `{"dry": false}`。
   这是照着 12-10 那次"没问就跑"的教训定的：默认值站在安全一侧。
4. **绝不发 Damp**。停止一律 StopMove。702 那次卸力的坑写进 nav/README 了。
5. 剧本里的 goto 由 Navigator 执行，速度仍然过安全壳；
   剧本层拿不到"绕过安全壳"的入口 —— 它只能调公开方法。

环境变量
--------
    SHIQIAN_NAV_HOST / SHIQIAN_NAV_PORT      默认 127.0.0.1:5014
    SHIQIAN_NAV_DIR                          nav 包所在目录（默认 D:\DATAWORK\G1）
    SHIQIAN_SENSOR_PORT                      用它判断传感器桥在不在（默认 5011）
    SHIQIAN_ROBOT_IP                         默认 192.168.123.161
"""

import argparse
import json
import os
import sys
import threading
import time
import traceback
import urllib.request
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

_NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))

HOST = os.environ.get("SHIQIAN_NAV_HOST", "127.0.0.1")
PORT = int(os.environ.get("SHIQIAN_NAV_PORT", "5014") or 5014)
NAV_ROOT = os.environ.get("SHIQIAN_NAV_DIR") or os.path.normpath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
SENSOR_PORT = int(os.environ.get("SHIQIAN_SENSOR_PORT", "5011") or 5011)
ROBOT_IP = os.environ.get("SHIQIAN_ROBOT_IP", "192.168.123.161")

# nav 包不在 sys.path 里也没关系，这里明确加一次。
# 便携版 embeddable Python 会忽略 PYTHONPATH，只能靠代码自己插。
if NAV_ROOT not in sys.path:
    sys.path.insert(0, NAV_ROOT)

# ------------------------------------------------------------------ 日志
_logs = deque(maxlen=300)
_log_lock = threading.Lock()


def log(msg):
    line = f"[{time.strftime('%H:%M:%S')}] {msg}"
    with _log_lock:
        _logs.append(line)
    try:
        print(line, flush=True)
    except Exception:  # noqa: BLE001
        pass


# ------------------------------------------------------------------ 全局
NAV = None                 # Navigator
DIRECTOR = None            # ReceptionDirector
_rt_lock = threading.RLock()
_rt = {
    "started_at": None,
    "dry": True,           # ★ 默认干跑
    "reception": "idle",   # idle/running/done/error
    "reception_msg": "",
    "script": None,        # dict
    "validate": None,      # {"errors": [], "warnings": []}
    "last_err": "",
}


def _sensor_base():
    return f"http://127.0.0.1:{SENSOR_PORT}"


def _probe_sensor(timeout=2.0):
    """问传感器桥：DDS 通不通。不通就没有点云/IMU/电量，任何导航都不许开始。"""
    import urllib.request
    try:
        with _NO_PROXY_OPENER.open(_sensor_base() + "/state", timeout=timeout) as r:
            d = json.loads(r.read().decode("utf-8"))
    except Exception as e:  # noqa: BLE001
        return False, f"传感器桥没响应（{type(e).__name__}）"
    if not (d.get("dds") or {}).get("ready"):
        why = (d.get("dds") or {}).get("error") or "DDS 未就绪"
        return False, f"传感器桥在，但连不上机器人：{why}"
    return True, "ok"


# ================================================================== 生命周期
def do_start(dry=True, mode="auto", map_size=14.0):
    """★ 这是唯一创建 Navigator 的地方。重复 start 会重置。"""
    global NAV, DIRECTOR

    ok, why = _probe_sensor()
    if not ok:
        return False, why

    with _rt_lock:
        if NAV is not None:
            log("重新 start：先停旧的")
            try:
                NAV.stop()
            except Exception:  # noqa: BLE001
                pass
            NAV = None
            DIRECTOR = None

        try:
            from nav import Navigator
            # 航点从剧本里带的 stations 读，这里先空着，载入剧本后再补
            nav = Navigator(dry=bool(dry), mode=mode, map_size=float(map_size))
        except Exception as e:  # noqa: BLE001
            _rt["last_err"] = f"import nav 失败：{e}"
            log(_rt["last_err"])
            traceback.print_exc()
            return False, _rt["last_err"]

        if not nav.start():
            _rt["last_err"] = nav.msg or "Navigator.start() 失败"
            log(_rt["last_err"])
            return False, _rt["last_err"]

        NAV = nav
        _rt.update(started_at=time.strftime("%Y-%m-%d %H:%M:%S"),
                   dry=bool(dry), reception="idle", reception_msg="", last_err="")
        log(f"导航已启动 dry={dry} mode={mode}")
        return True, "导航已启动" + ("（干跑，不会真动）" if dry else "（★ 会真动）")


def do_stop(why="人工停止"):
    global NAV, DIRECTOR
    with _rt_lock:
        if DIRECTOR is not None:
            try:
                DIRECTOR.abort(why)
            except Exception:  # noqa: BLE001
                pass
        if NAV is not None:
            try:
                NAV.stop()          # 内部只 StopMove，不发 Damp
            except Exception as e:  # noqa: BLE001
                log(f"停止时报错：{e}")
        NAV = None
        DIRECTOR = None
        _rt["reception"] = "idle"
        _rt["reception_msg"] = why
    log(f"导航已停止（{why}）")
    return True, "已停止"


def _need_nav():
    if NAV is None:
        return None
    return NAV


# ================================================================== 剧本
def set_script(payload):
    """载入航点 + 剧本，并跑静态检查。

    静态检查**一定要跑**：剧本里把「展台A」写成「展台a」，到现场才发现
    就只能在一堆观众面前查代码。这里返回错误，让界面直接红。
    """
    global DIRECTOR
    from nav import Script, Station

    stations_raw = payload.get("stations") or {}
    stations = {}
    for name, v in stations_raw.items():
        if isinstance(v, dict):
            stations[name] = Station(name, v.get("x", 0.0), v.get("y", 0.0),
                                     v.get("yaw_deg"), v.get("note", ""))
        else:
            stations[name] = Station(name, v[0], v[1])

    script = Script(payload.get("script") or [], payload.get("name") or "未命名")
    errs, warns = script.validate(stations)

    wp = {k: (s.x, s.y) for k, s in stations.items()}
    if NAV is not None:
        NAV.waypoints = dict(wp)
        # 剧本变更时重建导演，避免旧剧本的中间状态残留
        DIRECTOR = _mk_director(NAV)

    with _rt_lock:
        _rt["script"] = {"name": script.name, "stations": stations_raw,
                         "script": script.steps}
        _rt["validate"] = {"errors": errs, "warnings": warns}

    if errs:
        log(f"剧本有 {len(errs)} 处错误：" + "；".join(errs))
        return False, {"errors": errs, "warnings": warns}
    log(f"剧本已载入：{script.name}，{len(script.steps)} 步，"
        f"{len(stations)} 个站点" + (f"（{len(warns)} 条提醒）" if warns else ""))
    return True, {"errors": errs, "warnings": warns}


def _mk_director(nav):
    """建导演，并把时迁的能力接进去。

    · speak      → 走传感器桥 /tts（机器人喇叭）
    · play_pose  → 走动作桥 /play（arm_sdk）
    · guest_present → 走视觉桥 /state 的 present

    三样都是"尽力而为"：桥没起就跳过那一步，不阻断剧本。
    这是现场必须的 —— 麦克风坏了不该让整场接待停摆。
    """
    from nav import ReceptionDirector
    d = ReceptionDirector(nav, dry=_rt["dry"], log=lambda m: log(f"[导演] {m}"))

    def _speak(text):
        import re
        import urllib.request
        try:
            clean = re.sub(r"\|\||[#*`_~<>^\[\]()]", "", str(text or ""))
            clean = re.sub(r"\s*[\r\n]+\s*", " ", clean).strip()
            body = json.dumps({"text": clean[:200]}).encode("utf-8")
            req = urllib.request.Request(_sensor_base() + "/tts", data=body,
                                         headers={"Content-Type": "application/json"})
            _NO_PROXY_OPENER.open(req, timeout=8.0).read()
            return True
        except Exception as e:  # noqa: BLE001
            log(f"播报跳过：{type(e).__name__}")
            return False

    def _pose(name):
        import urllib.request
        try:
            body = json.dumps({"name": name, "speed": 0.2,
                               "mode": "arm_sdk"}).encode("utf-8")
            req = urllib.request.Request(f"http://127.0.0.1:5012/play", data=body,
                                         headers={"Content-Type": "application/json"})
            _NO_PROXY_OPENER.open(req, timeout=6.0).read()
            return True
        except Exception as e:  # noqa: BLE001
            log(f"动作跳过 {name}：{type(e).__name__}")
            return False

    def _present():
        import urllib.request
        try:
            with _NO_PROXY_OPENER.open("http://127.0.0.1:5013/state", timeout=1.0) as r:
                d = json.loads(r.read().decode("utf-8"))
            return bool(d.get("present"))
        except Exception:  # noqa: BLE001
            return False

    d.speak = _speak
    d.play_pose = _pose
    d.guest_present = _present
    return d


def set_stations_only(stations_raw):
    """只更新航点（不动剧本）。界面手动加点位时用。"""
    from nav import Station
    st = {}
    for name, v in (stations_raw or {}).items():
        if isinstance(v, dict):
            st[name] = Station(name, v.get("x", 0.0), v.get("y", 0.0),
                               v.get("yaw_deg"), v.get("note", ""))
        else:
            st[name] = Station(name, v[0], v[1])
    if NAV is not None:
        NAV.waypoints = {k: (s.x, s.y) for k, s in st.items()}
    with _rt_lock:
        s = _rt["script"] or {}
        s["stations"] = stations_raw
        _rt["script"] = s
    return True, f"{len(st)} 个航点"


def reception_start():
    global DIRECTOR
    if NAV is None:
        return False, "导航没启动"
    with _rt_lock:
        sc = _rt["script"]
        v = _rt["validate"] or {}
    if not sc or not sc.get("script"):
        return False, "还没载入剧本"
    if v.get("errors"):
        return False, "剧本还有错误：" + "；".join(v["errors"])

    from nav import Script, Station
    stations = {}
    for name, val in (sc.get("stations") or {}).items():
        if isinstance(val, dict):
            stations[name] = Station(name, val.get("x", 0.0), val.get("y", 0.0),
                                     val.get("yaw_deg"), val.get("note", ""))
        else:
            stations[name] = Station(name, val[0], val[1])

    d = _mk_director(NAV)
    d.load_stations(stations)
    d.load_script(Script(sc["script"], sc.get("name") or "未命名"))
    DIRECTOR = d
    d.start()
    with _rt_lock:
        _rt["reception"] = "running"
        _rt["reception_msg"] = "已开跑"
    log("剧本开跑")
    return True, "剧本已开跑"


def reception_abort(why="人工中止"):
    with _rt_lock:
        d = DIRECTOR
    if d is None:
        return False, "没有在跑的剧本"
    try:
        d.abort(why)
    except Exception as e:  # noqa: BLE001
        return False, f"中止失败：{e}"
    with _rt_lock:
        _rt["reception"] = "idle"
        _rt["reception_msg"] = why
    log(f"剧本中止：{why}")
    return True, "已中止"


# ================================================================== 状态
def snapshot():
    with _rt_lock:
        rt = dict(_rt)
        nav = NAV
        d = DIRECTOR

    out = {
        "ok": True,
        "ts": time.time(),
        "service": "nav",
        "running": nav is not None,
        "dry": rt["dry"],
        "started_at": rt["started_at"],
        "last_err": rt["last_err"],
        "validate": rt["validate"],
        "script": {"name": (rt["script"] or {}).get("name"),
                   "steps": len((rt["script"] or {}).get("script") or []),
                   "stations": len((rt["script"] or {}).get("stations") or {})}
        if rt["script"] else None,
        "waypoints": {k: list(v) for k, v in (nav.waypoints.items() if nav else [])},
        "log": list(_logs)[-40:],
    }

    if nav is not None:
        try:
            out["nav"] = nav.status()
        except Exception as e:  # noqa: BLE001
            out["nav"] = {"error": f"{type(e).__name__}: {e}"}
    else:
        out["nav"] = None

    if d is not None:
        try:
            out["reception"] = d.status()
        except Exception as e:  # noqa: BLE001
            out["reception"] = {"error": f"{type(e).__name__}: {e}"}
    else:
        out["reception"] = {"state": rt["reception"], "msg": rt["reception_msg"]}

    # 传感器桥在不在，一并透出来 —— 界面要能一眼看出"为什么走不了"
    ok, why = _probe_sensor(timeout=0.8)
    out["sensor"] = {"ok": ok, "msg": why}
    return out


def map_png():
    nav = NAV
    if nav is None:
        return None
    try:
        return nav.map_png()
    except Exception as e:  # noqa: BLE001
        log(f"出图失败：{e}")
        return None


# ================================================================== HTTP
class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):
        return

    def _json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _png(self, data, code=200):
        self.send_response(code)
        self.send_header("Content-Type", "image/png")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _body(self):
        try:
            n = int(self.headers.get("Content-Length") or 0)
            if not n:
                return {}
            raw = self.rfile.read(n)
            return json.loads(raw.decode("utf-8") or "{}")
        except Exception:  # noqa: BLE001
            return {}

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET,POST")
        self.end_headers()

    # ---------------- GET ----------------
    def do_GET(self):
        path = self.path.split("?")[0]
        if path in ("/health", "/"):
            return self._json({"ok": True, "service": "nav", "port": PORT,
                               "running": NAV is not None})
        if path == "/state":
            return self._json(snapshot())
        if path == "/map.png":
            data = map_png()
            if not data:
                return self._json({"ok": False, "msg": "导航未启动或地图为空"}, 404)
            return self._png(data)
        if path == "/map":
            nav = _need_nav()
            if nav is None:
                return self._json({"ok": False, "msg": "导航未启动"}, 409)
            return self._json({"ok": True, "data": nav.gm.stats()})
        if path == "/script":
            with _rt_lock:
                return self._json({"ok": True, "data": _rt["script"],
                                   "validate": _rt["validate"]})
        if path == "/reception":
            with _rt_lock:
                d = DIRECTOR
            if d is None:
                return self._json({"ok": True, "data": {"state": "idle"}})
            return self._json({"ok": True, "data": d.status()})
        if path == "/waypoints":
            nav = _need_nav()
            if nav is None:
                return self._json({"ok": False, "msg": "导航未启动"}, 409)
            return self._json({"ok": True, "data": {k: list(v)
                                                    for k, v in nav.waypoints.items()}})
        return self._json({"ok": False, "msg": "not found"}, 404)

    # ---------------- POST ----------------
    def do_POST(self):
        path = self.path.split("?")[0]
        b = self._body()
        try:
            return self._route_post(path, b)
        except Exception as e:  # noqa: BLE001
            # ★ 兜住所有异常并**回一个 JSON**。
            #   不兜的话 BaseHTTPRequestHandler 会直接断连接，
            #   前端只看到 "Empty reply from server" —— 既不知道哪一行错，
            #   也不知道是代码问题还是网络问题。12-11 就卡在这上面。
            msg = f"{type(e).__name__}: {e}"
            log(f"✗ POST {path} 出错：{msg}")
            traceback.print_exc()
            return self._json({"ok": False, "msg": f"服务端异常：{msg}"}, 500)

    def _route_post(self, path, b):
        if path == "/start":
            # ★ 默认 dry。要真动必须显式写 false —— 默认值站在安全一侧。
            dry = bool(b.get("dry", True))
            ok, msg = do_start(dry=dry, mode=str(b.get("mode") or "auto"),
                               map_size=float(b.get("map_size") or 14.0))
            return self._json({"ok": ok, "msg": msg}, 200 if ok else 409)

        if path == "/stop":
            ok, msg = do_stop(str(b.get("why") or "人工停止"))
            return self._json({"ok": ok, "msg": msg})

        if path == "/goal":
            nav = _need_nav()
            if nav is None:
                return self._json({"ok": False, "msg": "导航未启动"}, 409)
            try:
                nav.set_goal(float(b["x"]), float(b["y"]), str(b.get("name") or ""))
            except (KeyError, TypeError, ValueError):
                return self._json({"ok": False, "msg": "要 {x, y}"}, 400)
            return self._json({"ok": True, "msg": "目标已设置"})

        if path == "/goto":
            nav = _need_nav()
            if nav is None:
                return self._json({"ok": False, "msg": "导航未启动"}, 409)
            ok, err = nav.goto(str(b.get("name") or ""))
            return self._json({"ok": ok, "msg": err or "已在前往"}, 200 if ok else 400)

        if path == "/route":
            nav = _need_nav()
            if nav is None:
                return self._json({"ok": False, "msg": "导航未启动"}, 409)
            ok, err = nav.set_route(list(b.get("names") or []))
            return self._json({"ok": ok, "msg": err or "路线已设置"}, 200 if ok else 400)

        if path == "/cancel":
            nav = _need_nav()
            if nav is None:
                return self._json({"ok": False, "msg": "导航未启动"}, 409)
            nav.cancel()
            return self._json({"ok": True, "msg": "已取消"})

        if path == "/velocity":
            nav = _need_nav()
            if nav is None:
                return self._json({"ok": False, "msg": "导航未启动"}, 409)
            try:
                nav.set_velocity(float(b.get("v", 0.0)), float(b.get("w", 0.0)))
            except (TypeError, ValueError):
                return self._json({"ok": False, "msg": "要 {v, w}"}, 400)
            # ★ 手动速度照样过安全壳：这里没有任何"绕过"的口子
            return self._json({"ok": True, "msg": "已下发（仍受安全壳限制）"})

        if path == "/resume":
            nav = _need_nav()
            if nav is None:
                return self._json({"ok": False, "msg": "导航未启动"}, 409)
            nav.resume_auto()
            return self._json({"ok": True, "msg": "回到自动"})

        if path == "/estop":
            nav = _need_nav()
            if nav is None:
                return self._json({"ok": False, "msg": "导航未启动"}, 409)
            on = bool(b.get("on", True))
            try:
                if on:
                    nav.shell.estop("界面急停")
                else:
                    nav.shell.release_estop()
            except Exception as e:  # noqa: BLE001
                return self._json({"ok": False, "msg": str(e)}, 500)
            return self._json({"ok": True, "msg": "急停" if on else "已解除急停"})

        if path == "/waypoints":
            ok, msg = set_stations_only(b.get("stations") or {})
            return self._json({"ok": ok, "msg": msg})

        if path == "/script":
            ok, r = set_script(b)
            return self._json({"ok": ok, "validate": r,
                               "msg": "剧本已载入" if ok else "剧本有错误"},
                              200 if ok else 400)

        if path == "/script/validate":
            # 只检查，不落地 —— 界面上边打字边校验用
            try:
                from nav import Script, Station
                stations = {}
                for name, v in (b.get("stations") or {}).items():
                    if isinstance(v, dict):
                        stations[name] = Station(name, v.get("x", 0.0), v.get("y", 0.0))
                    else:
                        stations[name] = Station(name, v[0], v[1])
                sc = Script(b.get("script") or [], b.get("name") or "未命名")
                errs, warns = sc.validate(stations)
            except Exception as e:  # noqa: BLE001
                return self._json({"ok": False, "msg": str(e)}, 400)
            return self._json({"ok": not errs,
                               "data": {"errors": errs, "warnings": warns}})

        if path == "/reception/start":
            ok, msg = reception_start()
            return self._json({"ok": ok, "msg": msg}, 200 if ok else 409)

        if path == "/reception/abort":
            ok, msg = reception_abort(str(b.get("why") or "人工中止"))
            return self._json({"ok": ok, "msg": msg}, 200 if ok else 409)

        return self._json({"ok": False, "msg": "not found"}, 404)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=HOST)
    ap.add_argument("--port", type=int, default=PORT)
    args = ap.parse_args()

    log(f"L3 导航桥启动 http://{args.host}:{args.port}")
    log(f"nav 包目录 {NAV_ROOT}")
    ok, why = _probe_sensor()
    log(f"传感器桥 {'可用' if ok else '不可用：' + why}")
    log("★ 默认不会动：要动请显式 POST /start {\"dry\": false}，"
        "且先确认前方无人无物")

    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            do_stop("进程退出")
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    main()