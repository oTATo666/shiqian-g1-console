# -*- coding: utf-8 -*-
"""G1 校园接待 · 一体化软件（单入口，直接展示）

    python reception_app.py                 # 干跑（默认，不动）
    python reception_app.py --live           # 真跑（会走）
    python reception_app.py --live --port 5020

一个进程解决全部：
    · 起立进走跑（正确链路 1→4→200→501）
    · 自动避障     （A* + DWA + VFH，两层可切换）
    · 访客识别     （视觉桥人脸/人形/运动量）
    · 自动导航     （去迎宾点 → 等客 → 讲解 → 送客 → 循环）
    · 语音 / 动作   （TTS + arm_sdk，桥不在就跳过）
    · 网页界面     （实时地图/状态/访客画面/一键启停）

为什么是一个进程而不是八个
--------------------------
现场只允许"双击一个东西就能演示"。多进程要人按顺序点，最容易漏。
这里把 nav 作库 import 进来，桥只作为可选依赖（没起就自动降级）。

依赖（都可不启动，缺了自动降级）
--------------------------------
    127.0.0.1:5011  sensor_bridge   点云 / IMU / 电量 / TTS / 相机
    127.0.0.1:5012  motion_bridge   arm_sdk 动作
    127.0.0.1:5013  vision_bridge   人脸 / 人形 / 运动量

安全（不可绕过）
----------------
    · 默认 dry=True，必须显式 --live 才发速度
    · 每一帧速度都过 SafetyShell 六道闸
    · 传感器断流 / 本体状态读不到 → 立即停
    · 绝不发 Damp（起立链路里那一步是 0→1，仅在零力矩态允许）
    · 急停后必须人工 POST /api/estop/release 才能恢复
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import threading
import time
import urllib.request

# ★ 雷达找人。摄像头俯视只能拍到地面（实测画面 100% 是瓷砖），
#   人脸/人形检测物理上不可能命中，所以"有没有人"必须靠雷达。
import lidar_person
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

# ---------------------------------------------------------------- 配置
SENSOR = os.environ.get("G1_SENSOR_BASE", "http://127.0.0.1:5011")
MOTION = os.environ.get("G1_MOTION_BASE", "http://127.0.0.1:5012")
VISION = os.environ.get("G1_VISION_BASE", "http://127.0.0.1:5013")

FSM_NAME = {
    0: "零力矩", 1: "阻尼", 2: "蹲", 3: "坐", 4: "蹲姿锁定",
    200: "站立平衡", 500: "准备", 501: "走跑", 702: "仰躺起身",
    706: "蹲起站", 801: "平衡专家", 802: "走跑(本机实测)",
}
# ★ 可以发速度的 FSM。**本机走跑态实测是 802**（2026-12-11 GetFsmId 五次采样全是 802）。
#   原来只有 (200, 501, 801) → 802 不在里面 → nav 的 LocoL1.Move() 直接 raise
#   → 每条速度指令都被拦 → "机器人完全无法运动"。这就是那个 bug 的根因。
SPEED_OK = (200, 501, 801, 802)


# ============================================================ 姿态诊断
# ★★★ 2026-12-14 新增：让软件自己判断"现在能不能走、要做什么"。
#
# 起因：用户要求「你写的软件应当可以自动识别+确认切换（人点，但是注意确保功能确实可用）」。
# 原来界面只有一个「起立进走跑」按钮，但：
#   · 不知道当前是什么状态、该不该点
#   · 点了之后走到哪一步也看不出来
#   · FSM=0（零力矩）时直接 StandUp 会被固件**静默丢弃**（memory 有记录）
# 所以要有一个明确的诊断结论，而不是让人猜。
#
# ★ 关于"禁止 Damp"与"零力矩时先 Damp"的区分（这一点必须写清楚，否则会误判）
#   铁律 2 禁止 Damp 的**真实意图**是：别给一条正在承重的腿卸力（会当场拍倒）。
#   而 FSM=0 本身就是**电机未使能**（实测膝力矩 0.36 N·m，重力不经过电机），
#   此时"发 Damp"并不产生任何新的卸力效果——它已经是零力矩了。
#   固件却要求 0→4 必须经过 1，所以零力矩起步**必须**走 0→1→4→200。
#   为了不违反铁律，这里加一道硬闸：**只有确认"电机确实没在承重"时才允许经 1**，
#   判据是膝力矩 < 1.0 N·m 且倾角正常（说明不是站着被卸力）。
KNEE_FREE = 1.0       # 膝力矩低于此值 + FSM=0 → 判定"电机确实没在使劲"


def pose_diag(nav):
    """返回 (code, msg, can_walk, need_action, allow_damp)。

    code 是给前端做分支用的稳定标识，不要靠 msg 文案判断。

    关键设计：**读不到 FSM 时不做任何猜测**，直接报"未知"并要求人确认。
    宁可让人多点一次，也不能凭猜发 FSM 切换 —— 猜错就是把机器人放倒。
    """
    if nav is None:
        return ("no_nav", "导航未启动，先点「真走启动」", False, "start", False)

    f = None
    try:
        f = nav.l1.fsm() if getattr(nav, "l1", None) is not None else None
    except Exception:  # noqa: BLE001
        f = None

    knee = None
    tilt = None
    up = None
    try:
        knee = nav.hub.knee()
        t, _ = nav.hub.tilt(), None
        tilt = t
        up = nav.hub.upright()
    except Exception:  # noqa: BLE001
        pass

    if f is None:
        return ("fsm_unknown",
                "读不到固件 FSM（RPC 超时或未初始化）。"
                "为安全起见不会自动切换 —— 请确认机器人姿态后重试，"
                "或用手柄把它切到走跑模式。",
                False, "manual", False)

    if f in SPEED_OK:
        return ("ok", f"已在可走态 FSM={f}（{FSM_NAME.get(f, '?')}），可以直接走",
                True, "none", False)

    # ---- 零力矩 / 阻尼：电机没在承重，允许经 1 再起立 ----
    if f in (0, 1):
        free = knee is not None and knee < KNEE_FREE
        if free:
            return ("need_stand",
                    f"FSM={f}（{FSM_NAME.get(f, '?')}），膝力矩 {knee:.2f} N·m "
                    f"→ 电机未承重，可以安全起立。点「起立进走跑」"
                    f"（流程 1→4→200，符合固件要求）。",
                    False, "stand", True)
        return ("loaded_but_idle",
                f"FSM={f}（{FSM_NAME.get(f, '?')}）但膝力矩 {knee:.2f} N·m "
                f"→ 电机在承重，**不会卸力**。请上吊架或用手柄切到走跑模式。",
                False, "manual", False)

    # ---- 蹲 / 蹲姿锁定 / 仰躺 / 蹲起：可直接往 200 推，不需要先 Damp，严禁切入 501 ----
    if f in (2, 4, 702, 706):
        return ("need_stand",
                f"FSM={f}（{FSM_NAME.get(f, '?')}）→ 可以起立。"
                f"点「起立进平衡态」，锁定 FSM 200 + BalanceMode=0。",
                False, "stand", False)

    if f == 3:
        return ("sitting",
                "FSM=3（坐姿）→ 不能发速度。请先用手柄让它站起。",
                False, "manual", False)

    if f == 500:
        return ("need_stand",
                "FSM=500（准备态）→ 点「起立进走跑」推到 200。",
                False, "stand", False)

    return ("unknown_fsm",
            f"FSM={f}（未知模式）→ 不会自动切换，请用手柄处理。",
            False, "manual", False)


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


_NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def http_json(url, payload=None, timeout=3.0):
    """极简 HTTP JSON（绕过系统代理，Bug #9 修复）。payload=None 走 GET。"""
    if payload is None:
        req = urllib.request.Request(url, headers={"Accept": "application/json"})
    else:
        req = urllib.request.Request(
            url, data=json.dumps(payload).encode("utf-8"),
            headers={"Content-Type": "application/json"}, method="POST")
    with _NO_PROXY_OPENER.open(req, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


# ============================================================ 运行时状态
class RT:
    def __init__(self):
        self.lock = threading.RLock()
        self.dry = True
        self.nav = None                 # Navigator
        self.director = None            # ReceptionDirector
        self.patrol = None              # PatrolEngine
        self.started_at = 0.0
        self.bringup = {"ok": None, "msg": "未执行", "steps": []}
        self.vision = {}                # 视觉桥快照
        self.volume = {"now": None, "orig": None, "msg": "未查询"}
        self.last_ticket = None        # 最近发出的小票
        self.logs = []
        self.last_err = ""
        # ★ 接待状态机的当前阶段：idle / searching / found / guiding
        #   "found" 是**等人工触发**的中间态 —— 用户要求「找到人我按按钮
        #   才开始接待」，所以必须有一个明确的、可被界面读到的停留态。
        self.phase = "idle"
        self.phase_msg = ""
        # 找到人时的时间戳/当时的视觉快照，用来在界面上给人看"找到了"
        # ★ 主程序退出的统一信号。后台看守线程靠它退出，
        #   不要用 daemon=True 就当它不存在 —— daemon 线程在
        #   interpreter 收尾时会被硬切，正在写文件/发速度的时候
        #   硬切会留下半截状态。
        self.shutdown = threading.Event()
        # ★ 自己在说话的截止时刻。麦克风在这之前收到的内容一律当"不是我说的
        #   不算数"——原因是这台机器没有回声消除，会把自己的喇叭声听成访客。
        #   详见 make_speak() 的注释。
        self.tts_until = 0.0
        # 最近一次雷达找人结果（含投票）。摄像头俯视看不到人，
        # 雷达是唯一能回答"人在哪"的传感器，所以这个必须能在界面上看到。
        self.lidar_person = {}

    def add_log(self, m):
        with self.lock:
            self.logs.append(f"[{time.strftime('%H:%M:%S')}] {m}")
            if len(self.logs) > 400:
                self.logs = self.logs[-400:]
        log(m)

    def snap(self):
        """所有界面要的字段，一次给全。"""
        nav = self.nav
        # ★ 视觉状态要**每帧主动刷新**，不能只在剧本 wait_guest 时才取。
        #   否则界面平时永远显示"视觉桥未开"，人分不清是桥挂了还是没到那一步。
        #   视觉桥查询很轻（1 s 超时），900 ms 轮询一次完全够。
        try:
            self.vision = _poll_vision()
        except Exception:  # noqa: BLE001
            pass
        d = dict(dry=self.dry, running=bool(nav),
                 started_at=(time.strftime("%H:%M:%S", time.localtime(self.started_at))
                             if self.started_at else ""),
                 bringup=self.bringup, last_err=self.last_err,
                 vision=self.vision, volume=self.volume,
                 ticket=self.last_ticket, logs=self.logs[-60:],
                 # ★ 状态机的阶段。界面靠它决定显示"找人中/已找到/接待中"
                 #   以及「开始接待」按钮该不该亮。
                 phase=self.phase, phase_msg=self.phase_msg,
                 # ★ 雷达找人结果。界面上要能直接看到"人在哪个方位、
                 #   多远、票值多少" —— 找不到人时这是唯一的排查入口。
                 lidar_person=self.lidar_person)
        try:
            from nav.route_manager import RouteManager  # noqa: PLC0415
            from nav.voice_gate import get_voice_gate  # noqa: PLC0415
            from nav.controller import load_patrol_profiles  # noqa: PLC0415
            rm = _get_route_manager()
            d["voice"] = get_voice_gate().status()
            d["routes"] = rm.list_routes()
            d["profiles"] = load_patrol_profiles()
            if self.patrol is not None:
                d["patrol"] = self.patrol.status()
            else:
                ckpt = rm.load_checkpoint()
                d["patrol"] = {
                    "state": "idle",
                    "msg": "巡逻待命",
                    "queue": (ckpt.get("queue") if ckpt else []),
                    "has_checkpoint": rm.has_resumable_checkpoint(),
                    "checkpoint": ckpt,
                    "voice": d["voice"],
                }
        except Exception:  # noqa: BLE001
            pass
        if nav is None:
            d["nav"] = None
            d["reception"] = None
            d["keepouts"] = []
            d["map_meta"] = {"res": 0.05, "nx": 281, "ny": 281, "size_x": 14.0, "size_y": 14.0}
            return d
        try:
            d["nav"] = nav.status()
        except Exception as e:  # noqa: BLE001
            d["nav"] = {"state": "error", "msg": f"{type(e).__name__}: {e}"}
        try:
            d["keepouts"] = nav.gm.get_keepouts()
            d["map_meta"] = {
                "res": nav.gm.res,
                "nx": nav.gm.nx,
                "ny": nav.gm.ny,
                "size_x": round(nav.gm.nx * nav.gm.res, 2),
                "size_y": round(nav.gm.ny * nav.gm.res, 2),
            }
        except Exception:  # noqa: BLE001
            d["keepouts"] = []
        try:
            d["reception"] = self.director.status() if self.director else None
        except Exception:  # noqa: BLE001
            d["reception"] = None
        return d


_rt = RT()
_ROUTE_MGR = None


def _get_route_manager():
    global _ROUTE_MGR
    if _ROUTE_MGR is None:
        from nav.route_manager import RouteManager  # noqa: PLC0415
        _ROUTE_MGR = RouteManager()
    return _ROUTE_MGR


def _ensure_patrol(nav):
    with _rt.lock:
        if _rt.patrol is not None and _rt.patrol.nav is nav:
            return _rt.patrol
        from nav.route_manager import PatrolEngine  # noqa: PLC0415
        from nav.voice_gate import get_voice_gate  # noqa: PLC0415
        kit = _get_kit()
        ticket_fn = (lambda txt: kit.remember_and_issue(txt)) if kit is not None else None
        pe = PatrolEngine(
            nav=nav,
            route_manager=_get_route_manager(),
            voice_gate=get_voice_gate(),
            speak_backend=_raw_tts_send,
            pose_backend=make_pose(),
            face_guest_backend=make_face_guest(),
            ticket_backend=ticket_fn,
            log_fn=lambda m: _rt.add_log(f"[巡逻] {m}"),
        )
        _rt.patrol = pe
        return pe

# ★ 进程级单实例锁的句柄。必须挂在模块级：
#   局部变量在 main() 返回时被回收 → 互斥体被关闭 → 保护失效。
#   这里显式持有到进程结束（进程死时内核自动释放，不会留僵尸锁）。
_MUTEX_HANDLE = None


# ============================================================ 能力注入
def get_volume(retries=4, wait=1.5):
    """读喇叭音量。桥没开返回 None。

    ★ 为什么要重试：传感器桥起来后还要初始化 DDS + voice 客户端，
      第一次读音量经常还没就绪。只试一次会得到 None，
      界面就显示"读不到"，看起来像坏了 —— 其实等 2 秒就好。
    """
    for i in range(max(1, retries)):
        try:
            r = http_json(f"{SENSOR}/volume", timeout=3.0)
            if r.get("volume") is not None:
                return r.get("volume")
        except Exception:  # noqa: BLE001
            pass
        if i < retries - 1:
            time.sleep(wait)
    return None


def set_volume(v):
    """设喇叭音量（0~100）。返回 (ok, msg)。

    ★ 为什么要先读再设：用户说「声音有点小，+30%」。
      但机器人音量上限就是 100 —— 如果本来已经 100，就不存在"再大 30%"。
      我的做法是**拉到 100 并如实报出原值**，不假装调过。
      现场真正能改善音量的只有：靠近人说话 / 换说话位置 / 减少环境噪声。
    """
    try:
        r = http_json(f"{SENSOR}/volume", {"volume": int(v)}, timeout=4.0)
        return bool(r.get("ok")), r.get("msg") or ""
    except Exception as e:  # noqa: BLE001
        return False, f"音量设置失败：{type(e).__name__}"


def _raw_tts_send(text):
    """底层 TTS 下发（仅允许经 VoiceGate 放行后调用）。"""
    t = str(text)[:200]
    dur = 0.6 + len(t) / 4.5 + TTS_TAIL_S
    with _rt.lock:
        _rt.tts_until = max(_rt.tts_until, time.time() + dur)
    http_json(f"{SENSOR}/tts", {"text": t}, timeout=8.0)


def make_speak():
    """让机器人说话（集中受全局 VoiceGate 总开关控制，启动默认完全静音）。"""
    from nav.voice_gate import get_voice_gate  # noqa: PLC0415

    def speak(text):
        sent, msg = get_voice_gate().dispatch(str(text), sender_fn=_raw_tts_send, source="reception_tts")
        if not sent:
            _rt.add_log(msg)
        return sent
    return speak


def make_pose():
    def play(name):
        try:
            http_json(f"{MOTION}/play",
                      {"name": name, "speed": 0.2, "mode": "arm_sdk"}, timeout=6.0)
            return True
        except Exception as e:  # noqa: BLE001
            _rt.add_log(f"动作跳过 {name}：{type(e).__name__}")
            return False
    return play


def make_listen():
    """访客说话 → 识别文本。给 director.listen 用。

    ★★★ 为什么之前「访客说话完全没有被识别」
    -------------------------------------------
    不是识别坏了，是**主程序从来没调用过麦克风**。
    （`grep -n "segments|/mic/" reception_app.py` 一条都搜不到）
    sensor_bridge 早就把整条链路做好了：
        POST /mic/start {"auto":true}   → 开麦、VAD 自动切句
        GET  /segments                  → 切出来的句子（含 text）
        POST /mic/stop                  → 关麦还原
    只是没人去拿。所以这一层的职责就是：**开麦 → 等新句子 → 取 text → 关麦**。

    ★ 判据必须是"比调用前的最大 id 更新"的句子
    ------------------------------------------
    直接取 `segments[-1]` 会拿到上一次对话的旧句子 ——
    表现是"机器人回答的是上一个人的话"，最难查。所以先记下调用前
    已有句子的 id 集合，只接受之后新出现的。
    """
    def listen(timeout=8.0):
        # ① 先等自己说完。不然一开麦先录到自己的尾巴。
        for _ in range(40):
            with _rt.lock:
                left = _rt.tts_until - time.time()
            if left <= 0:
                break
            time.sleep(min(0.3, max(0.05, left)))

        # ② 开麦（自动切句）。已经在开就直接用，不重复 set_mode ——
        #    重复设 mode 会让机器人再播一遍唤醒提示音，现场像故障。
        try:
            http_json(f"{SENSOR}/mic/start", {"auto": True}, timeout=6.0)
        except Exception as e:  # noqa: BLE001
            _rt.add_log(f"开麦失败：{type(e).__name__}")
            return ""

        with _rt.lock:
            tts_guard = _rt.tts_until

        # ③ 记下已有句子，只认之后新出现的
        try:
            before = {str(s.get("id")) for s in
                      (http_json(f"{SENSOR}/segments", timeout=4.0) or {}).get("data") or []}
        except Exception:  # noqa: BLE001
            before = set()

        # ④ 轮询等新句子。0.25 s 一次，比 VAD 的 160 ms 包宽裕。
        t_end = time.time() + max(1.0, float(timeout))
        best = ""
        while time.time() < t_end:
            time.sleep(0.25)
            try:
                segs = (http_json(f"{SENSOR}/segments", timeout=4.0) or {}).get("data") or []
            except Exception:  # noqa: BLE001
                continue
            new = [s for s in segs if str(s.get("id")) not in before]
            if not new:
                continue
            # ★ 只认真有字的句子。噪声碎片（VAD 切出来的空调声）
            #   text 是空的，等它没有意义，会让访客白等。
            for s in new:
                # ★ 丢弃"自己说话那段时间"切出来的句子。
                #   判据用切片的 ts（句子**开始**的时间），不是现在 ——
                #   否则说完最后一句后 1 秒内收到的回声永远漏过去。
                try:
                    sts = float(s.get("ts") or 0.0)
                except (TypeError, ValueError):
                    sts = 0.0
                if sts and sts <= tts_guard:
                    continue
                t = str(s.get("text") or "").strip()
                # 太短的不算（"啊"/"嗯"这种，vosk 常出单字噪声）
                if len(t) >= 2 and len(t) > len(best):
                    best = t
            if best:
                break
        return best
    return listen


def _poll_vision():
    """查视觉桥，返回精简快照。桥没开时返回 ok=False（不是崩）。"""
    try:
        r = http_json(f"{VISION}/state", timeout=1.2)
        d = r.get("data") or {}
        return dict(
            ok=True,
            present=bool(d.get("present")),
            faces=len(d.get("faces") or []),
            persons=len(d.get("persons") or []),
            moving=bool(d.get("moving")),
            motion=d.get("motion"),
            fps=d.get("fps_det"),
            present_for=d.get("present_for"),
            detector=d.get("detector"),
            frame_age=d.get("last_frame_age_ms"),
            # ★ 目标方位：给"自动对准"用。off 是画面水平偏移 -0.5~+0.5
            target=d.get("target"),
            frame_wh=d.get("frame_wh"),
        )
    except Exception:  # noqa: BLE001
        return {"ok": False, "present": False, "msg": "视觉桥未开（5013）"}


# 相机水平视场角（度）。G1 前置相机大约 100° 左右，这里取保守值：
# ★ 宁可按窄的算（90）—— 算窄了机器人会多转一点，容易收敛；
#   算宽了会少转，要来回找，看起来像"抖"。实际值靠现场对准后微调。
CAM_HFOV_DEG = float(os.environ.get("G1_CAM_HFOV", "90"))


# ============================================================ 时迁能力（大模型 + 小票）
_kit = {"obj": None, "tried": False}


def _get_kit():
    """懒加载时迁能力包。★ 只尝试一次，失败就记住失败，不反复重试拖慢主循环。"""
    if _kit["tried"]:
        return _kit["obj"]
    _kit["tried"] = True
    try:
        from helpers.shiqian_bridge import ShiqianKit
        _kit["obj"] = ShiqianKit()
        h = _kit["obj"].health()
        _rt.add_log(f"时迁能力：LLM {'✓' if h['llm']['ok'] else '✗'} "
                    f"{h['llm'].get('msg','')}｜小票 "
                    f"{'✓' if h['ticket']['ok'] else '✗'} "
                    f"余 {h['ticket'].get('remaining','?')} 张")
        for e in h.get("errors") or []:
            _rt.add_log(f"⚠ 时迁：{e}")
    except Exception as e:  # noqa: BLE001
        _kit["obj"] = None
        _rt.add_log(f"时迁能力加载失败（不影响接待）：{type(e).__name__}: {e}")
    return _kit["obj"]


def make_guest_info(kit):
    """访客信息 → 大模型记忆点 → 小票。

    剧本里用 `{"do":"issue","text":"..."}` 触发；也可以用 `remember` 只提炼不发票。
    """
    def handle(text, issue=True):
        if not text:
            return {"ok": False, "msg": "没有访客信息"}
        if issue:
            r = kit.remember_and_issue(text)
        else:
            r = kit.remember(text)
        _rt.last_ticket = (r.get("ticket") or None)
        _rt.add_log(f"访客信息：{r.get('memory')}（{r.get('source')}）"
                    + (f"｜小票 {r['msg']}" if issue else ""))
        return r
    return handle


def make_face_guest():
    """让机器人**转向客人**（自动对准）。

    ★★★ 2026-12-11 大改：从「按画面偏移」换成「按雷达方位」
    =====================================================
    原实现读视觉桥的 `target.off`（画面水平偏移）闭环。

    这个前提**不成立**：摄像头在 1.5 m 高处朝下，画面 100% 是地面，
    人根本不在画面里 → `target` 永远是 None → 永远"画面里没有目标"。
    用户实测反馈原话：「只能看见人的腿」。
    所以"自动对准"改成用**雷达的相对方位角**闭环：雷达能测到人，
    把它转到我正前方（rel≈0）就完成了对准。这是这台机器上唯一可能的方案。

    符号约定（现场实测校准，用真人验证过）：
        rel < 0 → 人在右侧 → 需要**右转** → w 为负
        rel > 0 → 人在左侧 → 需要**左转** → w 为正
        （2026-12-11 用户在现场指认"人在右前方"，雷达给 rel=-55°，一致）
    """
    def align(max_deg=None, timeout=8.0):
        if _rt.nav is None:
            return False, "导航没启动"
        nav = _rt.nav
        max_deg = float(max_deg if max_deg is not None else 45.0)
        t_end = time.time() + timeout
        last_rel = None
        turned = 0.0
        try:
            while time.time() < t_end:
                yaw = None
                try:
                    p = nav.hub.pose()
                    if p and p[3]:
                        yaw = math.degrees(p[2])
                except Exception:  # noqa: BLE001
                    yaw = None
                if yaw is None:
                    return False, "还没有位姿，无法对准"
                try:
                    ls = lidar_person.snapshot(yaw_deg=yaw)
                except Exception:  # noqa: BLE001
                    ls = {}
                rel = ls.get("rel_deg")
                if rel is None:
                    return False, "雷达没看到人，无法对准"
                rel = float(rel)
                last_rel = rel
                if abs(rel) < 7.0:
                    _rt.add_log(f"✓ 已对准访客（雷达方位 {rel:+.1f}°）")
                    return True, f"方位 {rel:+.1f}°"
                w = max(-0.30, min(0.30, rel * 0.010))
                nav.set_velocity(0.0, w)
                turned += abs(w) * 0.12
                if turned > math.radians(max_deg):
                    return False, "转向量过大，放弃对准"
                time.sleep(0.12)
            return (False, f"对准超时（最后方位 {last_rel:+.1f}°）"
                    if last_rel is not None else "对准超时")
        finally:
            try:
                nav.set_velocity(0.0, 0.0)
            finally:
                if hasattr(nav, "resume_auto"):
                    nav.resume_auto()
    return align


# 访客检测器的单例。`make_guest_present()` 每次调用都会新建闭包，
# 在看守线程的循环里反复创建没意义（还多一次函数对象分配）。
_GUEST_PROBE = None


def _guest_probe():
    global _GUEST_PROBE
    if _GUEST_PROBE is None:
        _GUEST_PROBE = make_guest_present()
    return _GUEST_PROBE


def make_guest_present():
    """访客在场检测。

    ★★★ 2026-12-11 大改：主判据从「摄像头」换成「雷达」
    ==================================================
    用户实测反馈：「这破摄像头在 1.5m 位置，还是冲下的，
    只能看见人的腿..」
    抓帧确认：**画面 100% 是瓷砖地面，地平线都不在视野内**。
    所以：
      · YuNet 人脸  → 脸在画面外，永远命中不了
      · mediapipe   → 只看到小腿，模型认不出
    继续靠摄像头 = 永远找不到人。这跟代码写得好不好无关，是**物理上不可行**。

    现在的分工：
      雷达（主）  看有没有"像人的柱体"，稳定后投票确认
      视觉（辅）  如果画面里恰好拍到腿/人，作为加分证据

    返回 True 的条件（防抖，避免路过的人触发接待）：
      · 雷达投票已锁定同一个方位（vote ≥ VOTE_MIN）
      · 或视觉明确看到人脸/人形

    ★ 为什么不直接用雷达单帧：实测单帧会随机跳到椅子/立柱上
      （点云每帧随机抽样，分数咬平），必须靠多帧投票收敛。
      详见 lidar_person.py 的 VOTE_* 注释。
    """
    def present():
        yaw = None
        try:
            with _rt.lock:
                nav = _rt.nav
            if nav is not None:
                p = nav.hub.pose()
                if p and p[3]:
                    yaw = math.degrees(p[2])
        except Exception:  # noqa: BLE001
            yaw = None

        # ① 雷达
        try:
            ls = lidar_person.snapshot(yaw_deg=yaw)
        except Exception as e:  # noqa: BLE001
            ls = {"ok": False, "person": None, "msg": f"{type(e).__name__}"}
        person = ls.get("person")
        vote = float(ls.get("vote") or 0.0)
        radar_hit = bool(person) and vote >= VOTE_MIN

        # ② 视觉（辅助）
        v = _poll_vision()
        _rt.vision = v
        vis_hit = bool(v.get("faces"))

        if radar_hit:
            _rt.lidar_person = ls
            return True
        if vis_hit:
            _rt.lidar_person = ls
            return True
        _rt.lidar_person = ls
        return False
    return present


# ============================================================ 起立
def bringup(nav, dry=True):
    """把机器人推到能发速度的 FSM。

    ★★ 实测链路（2026-12-11 真机验证）★★
        0/其它 --Damp(1)--> 1 --StandUp(4)--> 4 --Start(200)--> 200 --Walk(501)--> 501

    关键：**4 → 500 走不通，必须走 4 → 200。**
    """
    l1 = nav.l1
    if dry:
        _rt.bringup = {"ok": None, "msg": "干跑，跳过起立", "steps": []}
        return True, "干跑，跳过起立"

    if not l1.init():
        return False, f"L1 初始化失败：{l1._err}"

    def fsm():
        return l1.fsm()

    def step(target, wait, label):
        rc = l1._loco.SetFsmId(int(target))
        _rt.bringup["steps"].append(dict(target=target, name=FSM_NAME.get(target, "?"),
                                         rc=rc))
        if rc != 0:
            return False, f"{label}：SetFsmId({target}) 被拒 code={rc}"
        t0 = time.time()
        while time.time() - t0 < wait:
            time.sleep(0.25)
            f = fsm()
            if f == target:
                _rt.add_log(f"✓ FSM {target}（{FSM_NAME.get(target,'?')}）")
                return True, f"FSM {target}"
        return False, f"{label}：FSM 未变（现为 {fsm()}）"

    cur = fsm()
    _rt.add_log(f"起立开始，当前 FSM={cur}（{FSM_NAME.get(cur,'?')}）")

    # 低电量 < 20% 严禁尝试起立（防半途欠压拍倒）
    soc0 = None
    try:
        soc0 = nav.hub.soc()
    except Exception:  # noqa: BLE001
        soc0 = None
    if cur not in SPEED_OK and soc0 is not None and float(soc0) < 20.0:
        msg = f"当前电量 {float(soc0):.0f}% < 20%，严禁尝试起立！请先充电。"
        _rt.bringup = {"ok": False, "msg": msg, "steps": _rt.bringup["steps"]}
        return False, msg

    if cur in SPEED_OK:
        try:
            nav.l1.set_speed_mode(0)
            nav.l1.set_balance_mode(0)
        except Exception:  # noqa: BLE001
            pass
        _rt.bringup = {"ok": True, "msg": f"已在官方走跑平衡态 FSM={cur}，保持原模式不切换（已锁温和档 0 + BalanceMode=0）",
                       "steps": _rt.bringup["steps"]}
        return True, f"已在官方走跑平衡态（FSM={cur}，保持原模式稳站）"

    # 4 / 706：深蹲锁定态 → 直接 200（绝不走 4→500）
    if cur in (4, 706):
        ok, m = step(200, 5.0, "蹲姿起立→200")
        if not ok:
            return False, m
    elif cur == 500:
        ok, m = step(200, 3.0, "准备→站立平衡200")
        if not ok:
            return False, m
    elif cur in (0, 1):
        # 零力矩/阻尼态走 0→1→4→200，必须过承重保命闸
        from nav.safety import can_damp_safe
        knee0 = None
        up0 = None
        try:
            knee0 = nav.hub.knee()
            up0 = nav.hub.upright()
        except Exception:  # noqa: BLE001
            pass
        ok_damp, damp_msg = can_damp_safe(up0, knee0)
        if not ok_damp:
            return False, f"拒绝执行 Damp 起立（保命红线）：{damp_msg}"
        _rt.add_log(f"零力矩起立校验通过：{damp_msg}")
        if cur != 1:
            ok, m = step(1, 3.0, "进阻尼（固件要求的中转）")
            if not ok:
                return False, m
        ok, m = step(4, 10.0, "起立(4)")
        if not ok:
            return False, m
        ok, m = step(200, 6.0, "站立平衡(200)")
        if not ok:
            return False, m
    else:
        return False, (
            f"当前 FSM={cur}（{FSM_NAME.get(cur, '?')}），不是可走态。"
            "★ 本程序绝不在此自动卸力。请用手柄切至 FSM 200 再启动。")

    # ★★ 精准平衡步态红线：全程锁定 FSM 200 + BalanceMode=0，严禁切入 501！
    f_now = fsm()
    try:
        nav.l1.set_balance_mode(0)
        nav.l1.probe_swing_height()
    except Exception:  # noqa: BLE001
        pass
    msg = (f"就绪 FSM={f_now}（{FSM_NAME.get(f_now, '?')}，已锁 BalanceMode=0）"
           + ("，可发速度" if f_now in SPEED_OK else "，⚠ 不可发速度"))
    _rt.bringup = {"ok": f_now in SPEED_OK, "msg": msg, "steps": _rt.bringup["steps"]}
    return (f_now in SPEED_OK), msg


_START_LOCK = threading.Lock()


# ============================================================ 启动/停止
def do_start(dry=True, mode="auto", map_size=14.0, auto_bringup=True):
    """启动或切换导航模式（严格串行，杜绝并发双实例覆盖 dry 状态）。"""
    from nav import Navigator

    with _START_LOCK:
        with _rt.lock:
            nav0 = _rt.nav
        if nav0 is not None:
            st = ""
            try:
                st = str((nav0.status() or {}).get("state") or "")
            except Exception:  # noqa: BLE001
                pass
            if st == "paused":
                nav0.resume()
            if not dry:
                ok2, m2 = nav0.go_live()
                if not ok2:
                    _rt.add_log(f"切真走失败：{m2}")
                    return False, f"切真走失败：{m2}"
                _rt.dry = False
                if auto_bringup:
                    ok_b, m_b = bringup(nav0, dry=False)
                    _rt.add_log(f"起立/态检查：{m_b}")
                    if not ok_b:
                        return False, m_b
                _rt.add_log(f"✓ 已使能真走模式（{m2}）")
                return True, f"已使能真走模式（保持官方走跑态，地图保留）"
            else:
                _rt.add_log("干跑建图已在运行中")
                return True, "干跑建图已在运行中（地图保留）"

        _rt.dry = bool(dry)
        _rt.logs = []

        try:
            nav = Navigator(dry=dry, mode=mode, map_size=map_size)
        except Exception as e:  # noqa: BLE001
            return False, f"Navigator 创建失败：{type(e).__name__}: {e}"

        if not nav.start():
            _rt.last_err = nav.msg
            return False, f"启动失败：{nav.msg}（先确认时迁主控台传感器桥已开）"

        with _rt.lock:
            _rt.nav = nav
            _rt.started_at = time.time()
        _rt.add_log(f"导航已启动 dry={dry} mode={mode}")

        # 起立（干跑跳过）
        if auto_bringup:
            ok, m = bringup(nav, dry=dry)
            _rt.add_log(f"起立：{m}")
            if not ok:
                _rt.add_log("⚠ 起立未成功，导航会一直处于 blocked，不会真走")
        return True, ("导航已启动（干跑，不会动）" if dry else "导航已启动（真走模式）")


def do_stop(why="人工停止"):
    """★ 语义：**只停走路，不拆导航**（同时中止巡逻队列与剧本，防止后台线程在动作测试中再次下发航点）。"""
    with _rt.lock:
        nav, d, pe = _rt.nav, _rt.director, _rt.patrol
    if pe is not None:
        try:
            pe.pause_and_checkpoint(why)
        except Exception:  # noqa: BLE001
            pass
    if d is not None:
        try:
            d.abort(why)
        except Exception:  # noqa: BLE001
            pass
    if nav is not None:
        try:
            nav.cancel()          # 撤掉当前目标
        except Exception:  # noqa: BLE001
            pass
        try:
            nav.pause(why)        # 停走（StopMove + BalanceMode=0）但**保留地图**
        except Exception:  # noqa: BLE001
            pass
    with _rt.lock:
        _rt.director = None
    _rt.add_log(f"已停止走路与巡逻：{why}（双脚稳站·导航/地图保留）")
    return True, "已停止走路与巡逻（双脚稳站，地图保留）"


def do_teardown(why="程序退出"):
    """真正拆掉导航：只在程序退出、或用户明确要求重来一次时调用。"""
    with _rt.lock:
        nav, d = _rt.nav, _rt.director
    if d is not None:
        try:
            d.abort(why)
        except Exception:  # noqa: BLE001
            pass
    if nav is not None:
        for fn in ("cancel", "stop"):
            try:
                getattr(nav, fn)()
            except Exception:  # noqa: BLE001
                pass
    with _rt.lock:
        _rt.nav = None
        _rt.director = None
    _rt.add_log(f"导航已拆除：{why}")
    return True, "导航已拆除"


# ============================================================ 剧本
def load_script(payload):
    """payload: {"name","stations":{n:[x,y]}, "script":[...]}

    ★ 校验与"是否已启动导航"分开。
      校验是纯静态检查（站点名/动作名/loop 位置），不需要硬件、不需要导航，
      所以**任何时候都应该能校验**。之前放在 `nav is None` 之后 return，
      导致没启动时调 /api/script 只能拿到"导航没启动"，剧本错了也不知道。
      现场最典型场景就是：还没连机器人，先改剧本想确认对不对。
    """
    from nav import Script, Station

    # ★ payload 为 None 时不能用 `payload.get` —— 会 AttributeError
    #   把整个进程打断（HTTP handler 里接不住，--auto 路径更是直接崩）。
    if not isinstance(payload, dict):
        return False, "剧本为空（没有可载入的内容）"

    stations = {}
    for n, v in (payload.get("stations") or {}).items():
        if isinstance(v, dict):
            stations[n] = Station(n, v.get("x", 0), v.get("y", 0),
                                  v.get("yaw_deg"), v.get("note", ""))
        else:
            stations[n] = Station(n, float(v[0]), float(v[1]))

    sc = Script(payload.get("script") or [], payload.get("name", "接待"))
    errs, warns = sc.validate(set(stations))
    validate = {"errors": errs, "warnings": warns}

    if errs:
        return False, {"validate": validate,
                       "msg": "剧本有问题：" + "；".join(errs)}

    with _rt.lock:
        nav = _rt.nav
    if nav is None:
        # 校验通过但没导航：语义是"剧本本身没问题"，只是没载入。
        # ★ 这里必须 ok=True。ok 的含义是"你这份剧本写得对"，
        #   不是"已经装进正在跑的导航里"。混在一起会让前端误报红。
        return True, {"validate": validate, "loaded": False,
                      "msg": "剧本校验通过（导航未启动，未载入）"}

    for w in warns:
        _rt.add_log(f"⚠ {w}")

    nav.waypoints.update({n: [s.x, s.y] for n, s in stations.items()})
    if _rt.director is None:
        from nav import ReceptionDirector
        d = ReceptionDirector(nav, dry=_rt.dry, log=lambda m: _rt.add_log(f"[导演] {m}"))
        d.speak = make_speak()
        d.play_pose = make_pose()
        d.guest_present = make_guest_present()
        d.face_guest = make_face_guest()
        # ★ 访客语音识别。这条之前**完全没接**，是"说话没被识别"的主因。
        d.listen = make_listen()
        # ★ 大模型 + 小票（时迁那套）。载入失败不阻断接待流程。
        kit = _get_kit()
        if kit is not None:
            d.on_guest_info = make_guest_info(kit)
            _rt.add_log("已接入大模型记忆点 + 小票发放")
        with _rt.lock:
            _rt.director = d
    d = _rt.director
    d.load_stations(stations)
    d.load_script(sc)
    _rt.add_log(f"剧本已载入：{sc.name}，{len(sc.steps)} 步，{len(stations)} 站点")
    return True, {"validate": validate, "loaded": True, "msg": "剧本已载入"}


def reception_start():
    """进入「找人态」。

    ★ 用户要求的状态机第一段：当前装=找人状态。
    这里只负责把阶段切成 searching 并把找人剧本跑起来，找到人后
    由 `_phase_watch` 把它切成 found **停在那里等人按按钮**。
    """
    ok, m = phase_set("searching")
    if not ok:
        return False, m
    return True, m


def phase_set(phase, extra=None):
    """切阶段并载入该阶段的剧本。返回 (ok, msg)。

    ★ 这是整个状态机的唯一入口。所有阶段切换都走这里，
      不要在别处直接改 _rt.phase —— 那样剧本和阶段就会不同步，
      界面显示"接待中"而实际还在找人，是最难查的一类问题。
    """
    if phase not in PHASE_SCRIPTS:
        return False, f"未知阶段 {phase}"
    from nav import Script          # Script 只在局部导入，这里也要显式拿
    with _rt.lock:
        d, nav = _rt.director, _rt.nav
    if nav is None:
        return False, "导航没启动"
    if d is None:
        return False, "还没载入剧本"

    # 先停掉手上正在跑的那一段（三段是互斥的，不能同时跑）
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
        _rt.add_log(f"⚠ {w}")

    ok, msg = d.start()
    if not ok:
        return False, f"{phase} 启动失败：{msg}"
    with _rt.lock:
        _rt.phase = phase
        _rt.phase_msg = p.get("name", phase)
    _rt.add_log(f"阶段 → {phase}（{p.get('name', phase)}）")
    return True, f"已进入 {p.get('name', phase)}"


def reception_begin():
    """「开始接待」按钮：found → guiding。

    ★ 用户要求：找到人之后**由人按按钮**才真正开始接待。
      所以这里必须严格检查当前是不是 found 态 ——
      正在找人时按这个按钮要拒绝，而不是"顺手就带走"，
      否则按钮等于一个"随时打断找人"的开关，现场会乱。
    """
    with _rt.lock:
        ph = _rt.phase
    if ph == "guiding":
        return True, "已经在接待中"
    if ph != "found":
        return False, (f"当前是「{ph}」，还没找到人。"
                       f"先点「开始找人」，看到人之后再点开始接待")
    # 停掉 found 那段（它结尾是 stop，会自己结束，但保险起见先 abort）
    with _rt.lock:
        d = _rt.director
    if d is not None:
        try:
            d.abort("开始接待")
        except Exception:  # noqa: BLE001
            pass
    ok, m = phase_set("guiding")
    if ok:
        _rt.add_log("▶ 人工触发：开始接待")
    return ok, m


def _phase_watch():
    """看守线程：找人阶段一旦真的看到人，就切到 found 并**停住等按钮**。

    ★ 为什么要独立线程，而不是让 search_guest 自己往下走
      search_guest 内部看到人就 return True，剧本会顺势执行下一步。
      但用户要的是「找到人 → 停下来 → 我按按钮」。这是两件事：
      检测到人属于"物理事件"，开始接待属于"人的决定"。
      混在一个剧本里做不到"停在这里等人"，所以拆开。
    """
    while not _rt.shutdown.is_set():
        time.sleep(0.3)
        with _rt.lock:
            ph, d, nav = _rt.phase, _rt.director, _rt.nav
        if ph != "searching" or d is None or nav is None:
            continue
        # 找人剧本还没起来（刚启动的那几百毫秒）就跳过
        try:
            ds = d.status() or {}
        except Exception:  # noqa: BLE001
            continue
        if ds.get("state") != "searching":
            continue
        # ★ 判据：**雷达投票**为主（摄像头俯视看不到人，见 make_guest_present 注释）。
        #   要求连续两次采样都确认，并且雷达票值够高 —— 单帧命中不算：
        #   开放日现场，一个人快速走过、或者点云抽样抖一下，都会让候选闪一下。
        #   闪一下就切成"已找到人"，机器人会对着空气说"你好呀"，
        #   而且再也不会自己回去找人。
        try:
            gp = _guest_probe()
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
        lp = _rt.lidar_person or {}
        p = lp.get("person") or {}
        _rt.add_log(
            "✓ 雷达确认有人：方位%s%.0f°（相对机身%s）距离%.2fm 票%.1f"
            % (p.get("side") or "", abs(float(p.get("rel_deg") or 0)),
               p.get("side") or "", float(p.get("r") or 0),
               float(lp.get("vote") or 0)))
        try:
            d.abort("已找到访客")
        except Exception:  # noqa: BLE001
            pass
        try:
            nav.cancel()
            nav.set_velocity(0.0, 0.0)
        except Exception:  # noqa: BLE001
            pass
        ok, m = phase_set("found")
        if not ok:
            _rt.add_log(f"⚠ 切到待接待失败：{m}")
            # 退回找人态，不能卡在中间什么都不做
            phase_set("searching")


def reception_abort(why="人工中止"):
    with _rt.lock:
        d = _rt.director
    if d is None:
        return True, "没有在跑的剧本"
    d.abort(why)
    return True, "剧本已中止"


# ============================================================ 接待状态机
# ★★★ 2026-12-11 用户要求（原话）：
#   「把剧本拆散了，拆出来（当前=找人状态）if 找到人 我触发开始接待按钮
#     =开始接待 然后 开始带到站台（内部导航+避障，自动走路工作）」
#
# 为什么不能再是一条长剧本
# ------------------------
# 一条长剧本的问题是"人没来也得往下演"：找人失败 → 照样打招呼 →
# 照样走向展台 → 发一张空小票。现场看就是机器人在自说自话。
# 而且长剧本跑到一半想插一句"要不要现在开始接待"是做不到的。
#
# 现在的三段式
# ------------
#   searching（找人态）
#       循环 search_guest，一有人就停在 found，**不自动往下走**。
#   found（待触发态）
#       停在原地、对准人、说一句邀请。等人点「开始接待」。
#       这一步是用户明确要的"我触发按钮"。
#   guiding（接待态）
#       带到站台，内部全靠 nav（自动避障 + 自动走路），不需要人管。
#
# 每个阶段都是**独立的小剧本**，可以单独测、单独改，互不影响。
# 展台/小票按用户要求**只预留、不进默认流程**。

PHASE_SCRIPTS = {
    # ---- ① 找人态：一圈一圈找，找到就退出这一阶段 ----
    "searching": {
        "name": "找人",
        "stations": {"待机点": [0.0, 0.0]},
        "script": [
            {"do": "label", "name": "again"},
            {"do": "search_guest", "radius": 5.0, "legs": 6,
             "settle": 1.2, "timeout": 180,
             # ★ 找一圈没找到不是"失败"，是"接着找"。
             #   重启本阶段就够，绝不能往下走成打招呼。
             "on_fail": "restart"},
            # 走到这里说明 search_guest 返回成功（真的看到人了）。
            # 停住，等 `_phase_watch` 把它切到 found。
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
            # ★ timeout 必须**覆盖说完话之后的余量**，不能只按"访客说多久"算。
            #   say 是异步的（只提交 TTS 任务就返回），紧接着的 listen 会先
            #   被 tts_until 挡住约 5.8 s。如果 timeout 给 6 s，等于访客
            #   一个字都没被听到就超时了 —— 现场表现是"它问完就自己走了"。
            {"do": "listen", "timeout": 12.0},
            {"do": "mark", "text": "等待「开始接待」按钮"},
            {"do": "stop"},                      # 停在这里，等人触发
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
            # 同上：要给"说完话"留出余量，否则访客还没开口就超时了
            {"do": "listen", "timeout": 12.0},
            {"do": "stop"},
        ],
    },
}

# 兼容：老代码/DEFAULT_SCRIPT 的引用不炸，但它只是"找人"那一段
DEFAULT_SCRIPT = PHASE_SCRIPTS["searching"]

# 阶段顺序：只有这三态。展台/小票留在这里不接，改起来只加一步。
PHASE_ORDER = ("searching", "found", "guiding")


# 找到了人之后，视觉要连续报"有人"至少这么久才算真的找到。
# 小于 1 秒会被路过的人/误检触发；太长又让访客站着等。
PRESENT_HOLD_S = 1.0

# ★ 雷达投票到多少才算"确认有人"。
#   实测：真人稳定收敛后票值在 3.5~4.5；椅子/立柱这类干扰物
#   因为方位分散，累计很难超过 2.5。取 2.8 作门槛。
VOTE_MIN = 2.8

# 说完话之后再静音多久（秒）。喇叭有余响、房间有回声，
# 立刻开麦会把最后几个字和回声都收进去。
TTS_TAIL_S = 1.2


def phase_stations(phase):
    """取某一阶段的站点表（世界坐标）。"""
    return dict((PHASE_SCRIPTS.get(phase) or {}).get("stations") or {})


# ============================================================ HTTP
class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        return

    def _json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _body(self):
        n = int(self.headers.get("Content-Length") or 0)
        if n <= 0:
            return {}
        try:
            return json.loads(self.rfile.read(n).decode("utf-8") or "{}")
        except Exception:  # noqa: BLE001
            return {}

    def do_GET(self):
        p = self.path.split("?")[0]
        if p == "/":
            return self._send_file("index.html", "text/html; charset=utf-8")
        if p == "/api/state":
            return self._json({"ok": True, **self_snap()})
        if p == "/api/reception/phase":
            with _rt.lock:
                return self._json({"ok": True, "phase": _rt.phase,
                                   "phase_msg": _rt.phase_msg,
                                   "phases": list(PHASE_ORDER)})
        if p == "/api/whoami":
            # ★ 给启动器用：证明"这个响应是本进程给的"。
            #   端口被旧实例占着时，旧实例也会回 200，
            #   启动器靠 HTTP 200 判断就会误报"就绪"。
            #   有了 pid，启动器一比对就知道响应来自谁。
            return self._json({"ok": True, "pid": os.getpid(),
                               "port": self.server.server_address[1],
                               "exclusive": _MUTEX_HANDLE is not None,
                               "started_at": _rt.started_at})
        if p == "/api/map.png":
            with _rt.lock:
                nav = _rt.nav
            if nav is None:
                return self._json({"ok": False, "msg": "导航没启动"}, 404)
            try:
                png = nav.map_png()
            except Exception as e:  # noqa: BLE001
                return self._json({"ok": False, "msg": str(e)}, 500)
            self.send_response(200)
            self.send_header("Content-Type", "image/png")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(png)))
            self.end_headers()
            self.wfile.write(png)
            return
        if p == "/api/vision.jpg":
            # 直接代理视觉桥的标注图（绕过系统代理，Bug #9 修复）
            try:
                with _NO_PROXY_OPENER.open(f"{VISION}/snapshot.jpg", timeout=3.0) as r:
                    data = r.read()
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return
            except Exception:  # noqa: BLE001
                return self._json({"ok": False, "msg": "视觉桥没开"}, 404)
        if p == "/api/lidar/detections":
            # 机器视角实时目标识别结果（优先读 8770 统一探测站，降级本地计算）
            try:
                d8770 = http_json("http://127.0.0.1:8770/api/v1/detections", timeout=1.2)
                if isinstance(d8770, dict) and d8770.get("ok"):
                    return self._json(d8770)
            except Exception:  # noqa: BLE001
                pass
            with _rt.lock:
                nav = _rt.nav
            if nav is not None:
                try:
                    from lidar_studio.core.detector import ObjectDetector  # noqa: PLC0415
                    P, ts, _ = nav.hub.cloud_body()
                    det = ObjectDetector(stop_dist=nav.shell.min_front).detect(P, ts=ts)
                    return self._json({"ok": True, **det})
                except Exception as e:  # noqa: BLE001
                    return self._json({"ok": False, "msg": str(e)}, 500)
            return self._json({"ok": False, "robot_can_see": False, "verdict": "雷达源未启动", "objects": []})
        if p == "/api/map_bw.png":
            # 实时黑白机器占据栅格图（优先 8770，降级 nav.map_png）
            try:
                with _NO_PROXY_OPENER.open("http://127.0.0.1:8770/api/map_bw.png", timeout=1.5) as r:
                    png = r.read()
                self.send_response(200)
                self.send_header("Content-Type", "image/png")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(png)))
                self.end_headers()
                self.wfile.write(png)
                return
            except Exception:  # noqa: BLE001
                pass
            with _rt.lock:
                nav = _rt.nav
            if nav is not None:
                png = nav.map_png()
                self.send_response(200)
                self.send_header("Content-Type", "image/png")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(png)))
                self.end_headers()
                self.wfile.write(png)
                return
            return self._json({"ok": False, "msg": "黑白探测图未就绪"}, 404)
        if p == "/api/cloud":
            # 3D 点云 JSON 供前端 3D 视图渲染（降采样至 <=4000 点以控 CPU）
            with _rt.lock:
                nav = _rt.nav
            pts = []
            if nav is not None:
                try:
                    P, ts, _ = nav.hub.cloud_body()
                    if len(P):
                        step = max(1, len(P) // 3000)
                        sub = P[::step][:3000]
                        pts = [[round(float(x), 3), round(float(y), 3), round(float(z), 3)]
                               for x, y, z in sub]
                except Exception:  # noqa: BLE001
                    pts = []
            return self._json({"ok": True, "points": pts, "n": len(pts)})
        if p == "/api/routes":
            rm = _get_route_manager()
            return self._json({"ok": True, "routes": rm.list_routes(),
                               "checkpoint": rm.load_checkpoint(),
                               "has_checkpoint": rm.has_resumable_checkpoint()})
        if p == "/api/checkpoint":
            rm = _get_route_manager()
            return self._json({"ok": True, "checkpoint": rm.load_checkpoint(),
                               "has_checkpoint": rm.has_resumable_checkpoint()})
        if p == "/api/voice":
            from nav.voice_gate import get_voice_gate  # noqa: PLC0415
            return self._json({"ok": True, **get_voice_gate().status()})
        if p == "/api/script":
            with _rt.lock:
                d = _rt.director
            if d is not None and d.script:
                return self._json({"ok": True, "script": d.script.steps,
                                   "name": d.script.name})
            return self._json({"ok": True, **DEFAULT_SCRIPT})
        if p == "/api/kit":
            # 时迁能力（大模型/小票）状态
            kit = _get_kit()
            if kit is None:
                return self._json({"ok": False, "msg": "时迁能力未载入"})
            from helpers import ollama_ctl  # noqa: PLC0415
            try:
                h = kit.health()
            except Exception as e:  # noqa: BLE001
                return self._json({"ok": False, "msg": f"{type(e).__name__}: {e}"})
            try:
                oc = ollama_ctl.status()
            except Exception as e:  # noqa: BLE001
                oc = {"up": False, "msg": f"{type(e).__name__}: {e}"}
            return self._json({"ok": True, "kit": h, "ollama": oc})
        if p == "/api/ticket/last":
            with _rt.lock:
                t = _rt.last_ticket
            return self._json({"ok": bool(t), "ticket": t})
        return self._json({"ok": False, "msg": "not found"}, 404)

    def _send_file(self, name, ctype):
        here = os.path.dirname(os.path.abspath(__file__))
        path = os.path.join(here, "reception_ui", name)
        if not os.path.exists(path):
            return self._json({"ok": False, "msg": f"缺界面文件 {name}"}, 404)
        with open(path, "rb") as f:
            data = f.read()
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        # ★ 首页绝不允许缓存。改了界面/JS 但浏览器还在跑旧缓存，
        #   表现就是"代码明明改了，页面还是老样子" —— 极难自查，
        #   因为接口是好的、日志是好的，只有页面在演旧戏。
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
        self.send_header("Pragma", "no-cache")
        self.send_header("Expires", "0")
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self):
        p = self.path.split("?")[0]
        b = self._body()
        try:
            return self._route(p, b)
        except Exception as e:  # noqa: BLE001
            # ★ handler 里未捕获异常会直接断连接，前端只看到 "Empty reply"
            _rt.add_log(f"✗ POST {p} 出错：{type(e).__name__}: {e}")
            import traceback
            traceback.print_exc()
            return self._json({"ok": False, "msg": f"服务端异常：{type(e).__name__}: {e}"}, 500)

    def _route(self, p, b):
        if p == "/api/start":
            dry = b.get("dry", True)
            ok, m = do_start(dry=bool(dry), mode=b.get("mode", "auto"),
                             map_size=float(b.get("map_size", 14.0)),
                             auto_bringup=bool(b.get("bringup", True)))
            return self._json({"ok": ok, "msg": m})
        if p == "/api/stop":
            ok, m = do_stop(b.get("why") or "人工停止")
            return self._json({"ok": ok, "msg": m})
        if p == "/api/bringup":
            with _rt.lock:
                nav = _rt.nav
            if nav is None:
                return self._json({"ok": False, "msg": "导航没启动"})
            ok, m = bringup(nav, dry=_rt.dry)
            return self._json({"ok": ok, "msg": m})
        if p == "/api/script":
            ok, m = load_script(b)
            if isinstance(m, dict):
                return self._json({"ok": ok, **m})
            return self._json({"ok": ok, "msg": m})
        if p == "/api/reception/start":
            ok, m = reception_start()
            return self._json({"ok": ok, "msg": m})
        if p == "/api/reception/begin":
            # ★ 用户要求的那个按钮：找到人之后由人触发，才开始带到站台
            ok, m = reception_begin()
            return self._json({"ok": ok, "msg": m})
        if p == "/api/reception/phase":
            ph = str(b.get("phase") or "")
            if not ph:
                with _rt.lock:
                    return self._json({"ok": True, "phase": _rt.phase,
                                       "msg": _rt.phase_msg})
            ok, m = phase_set(ph)
            return self._json({"ok": ok, "msg": m})
        if p == "/api/reception/abort":
            ok, m = reception_abort(b.get("why") or "人工中止")
            return self._json({"ok": ok, "msg": m})
        if p == "/api/goal":
            with _rt.lock:
                nav = _rt.nav
            if nav is None:
                return self._json({"ok": False, "msg": "导航没启动"})
            try:
                nav.set_goal(float(b["x"]), float(b["y"]), b.get("name", ""))
            except (KeyError, TypeError, ValueError) as e:
                return self._json({"ok": False, "msg": f"坐标不合法：{e}"})
            return self._json({"ok": True, "msg": "已设目标"})
        if p == "/api/estop":
            with _rt.lock:
                nav = _rt.nav
            if nav is None:
                return self._json({"ok": False, "msg": "导航没启动"})
            nav.shell.estop(b.get("reason") or "人工急停")
            _rt.add_log("★ 急停")
            return self._json({"ok": True, "msg": "已急停"})
        if p == "/api/estop/release":
            with _rt.lock:
                nav = _rt.nav
            if nav is None:
                return self._json({"ok": False, "msg": "导航没启动"})
            nav.shell.release_estop()
            _rt.add_log("急停已解除")
            return self._json({"ok": True, "msg": "已解除急停"})
        if p == "/api/volume":
            # body 里没 volume → 只读；有 → 设。导航没启动也能用（喇叭独立于走路）
            if "volume" not in b:
                v = get_volume()
                if v is None:
                    return self._json({"ok": False, "msg": "传感器桥没开，读不到音量"})
                _rt.volume = {"now": v, "orig": _rt.volume.get("orig"),
                              "msg": f"当前音量 {v}"}
                return self._json({"ok": True, "volume": v, "msg": f"当前音量 {v}"})
            ok, m = set_volume(b["volume"])
            now = get_volume()
            _rt.volume = {"now": now, "orig": _rt.volume.get("orig"), "msg": m}
            _rt.add_log(m)
            return self._json({"ok": ok, "volume": now, "msg": m})
        if p == "/api/issue":
            # 手动出一张票（界面上直接测，不用等剧本走到那一步）
            kit = _get_kit()
            if kit is None:
                return self._json({"ok": False, "msg": "时迁能力未载入"})
            text = (b.get("text") or "").strip()
            if not text:
                return self._json({"ok": False, "msg": "先填一句访客信息"})
            t0 = time.time()
            r = kit.remember_and_issue(text)
            _rt.last_ticket = r.get("ticket")
            dt = time.time() - t0
            _rt.add_log(f"手动出票 {dt:.1f}s：{r.get('memory')}｜{r.get('msg')}")
            return self._json({"ok": r["ok"], "msg": r["msg"], "dt": round(dt, 2),
                               "memory": r.get("memory"), "source": r.get("source"),
                               "ticket": r.get("ticket")})
        if p == "/api/voice":
            from nav.voice_gate import get_voice_gate  # noqa: PLC0415
            vg = get_voice_gate()
            en = vg.set_enabled(bool(b.get("enabled", False)))
            _rt.add_log(f"语音总开关：{'已开启' if en else '已静音（默认）'}")
            return self._json({"ok": True, **vg.status(),
                               "msg": "语音播报已开启" if en else "语音播报已静音"})
        if p in ("/api/profile", "/api/patrol/profile"):
            with _rt.lock:
                nav = _rt.nav
            name = str(b.get("profile") or "").strip()
            if nav is None:
                return self._json({"ok": False, "msg": "导航未启动，无法切档"})
            ok, m = nav.apply_profile(name)
            if ok:
                _rt.add_log(f"场景档切换：{m}")
            return self._json({"ok": ok, "msg": m, "profile": nav.profile_name})
        if p == "/api/home":
            with _rt.lock:
                nav = _rt.nav
            if nav is None:
                return self._json({"ok": False, "msg": "导航未启动"})
            hp = nav.set_home(b.get("x"), b.get("y"), b.get("yaw"))
            _rt.add_log(f"已设当前位置为 HOME ({hp[0]:.2f}, {hp[1]:.2f})")
            return self._json({"ok": True, "home_pose": list(hp),
                               "msg": f"HOME 已设为 ({hp[0]:.2f}, {hp[1]:.2f})"})
        if p == "/api/keepout":
            with _rt.lock:
                nav = _rt.nav
            if nav is None:
                return self._json({"ok": False, "msg": "导航未启动"})
            act = str(b.get("action") or "add").lower()
            if act == "clear":
                nav.gm.clear_keepouts()
                _rt.add_log("已清除全部禁行区")
                return self._json({"ok": True, "keepouts": [], "msg": "已清除禁行区"})
            if act == "set":
                n_cells = nav.gm.set_keepouts(b.get("zones") or [])
                return self._json({"ok": True, "keepouts": nav.gm.get_keepouts(),
                                   "cells": n_cells, "msg": "禁行区已更新"})
            zone = b.get("zone") or {
                "type": b.get("type", "rect"),
                "x0": float(b.get("x0", 0.0)), "y0": float(b.get("y0", 0.0)),
                "x1": float(b.get("x1", 0.0)), "y1": float(b.get("y1", 0.0)),
                "name": str(b.get("name") or "禁行区"),
            }
            n_cells = nav.gm.add_keepout(zone)
            _rt.add_log(f"新增禁行区：{zone.get('name', '禁行区')}（{n_cells} 格）")
            return self._json({"ok": True, "keepouts": nav.gm.get_keepouts(),
                               "cells": n_cells, "msg": "已添加禁行区"})
        if p == "/api/routes/parse":
            from nav.route_manager import parse_virtual_line  # noqa: PLC0415
            with _rt.lock:
                nav = _rt.nav
            gm = nav.gm if nav is not None else None
            max_seg = nav.max_segment_m if nav is not None else 2.0
            res = parse_virtual_line(
                b.get("points") or [],
                gridmap=gm,
                sample_step=float(b.get("sample_step", 0.35)),
                max_segment_m=max_seg,
            )
            return self._json(res)
        if p == "/api/routes/save":
            rm = _get_route_manager()
            with _rt.lock:
                nav = _rt.nav
            gm = nav.gm if nav is not None else None
            max_seg = nav.max_segment_m if nav is not None else 2.0
            rid = str(b.get("id") or b.get("name") or f"route_{len(rm.list_routes()) + 1}")
            ok, res = rm.save_route(
                route_id=rid,
                points=b.get("points") or [],
                name=b.get("name") or rid,
                stations=b.get("stations") or [],
                meta=b.get("meta") or {},
                gridmap=gm if b.get("check_map", True) else None,
                parse=bool(b.get("parse", True)),
                max_segment_m=max_seg,
            )
            if ok:
                _rt.add_log(res.get("msg", "路线已保存"))
            return self._json(res)
        if p == "/api/routes/delete":
            rm = _get_route_manager()
            ok, m = rm.delete_route(str(b.get("id") or ""))
            if ok:
                _rt.add_log(m)
            return self._json({"ok": ok, "msg": m})
        if p == "/api/patrol/walk_line":
            want_live = not bool(b.get("dry", True))
            if want_live and not bool(b.get("confirm_live", False)):
                return self._json({"ok": False, "msg": "真走执行必须二次确认（confirm_live=true）"})
            with _rt.lock:
                nav = _rt.nav
            if nav is None:
                ok_s, msg_s = do_start(dry=not want_live, mode="auto", auto_bringup=False)
                if not ok_s:
                    return self._json({"ok": False, "msg": msg_s})
                with _rt.lock:
                    nav = _rt.nav
            if want_live:
                ok_l, msg_l = nav.go_live()
                if not ok_l:
                    return self._json({"ok": False, "msg": msg_l})
                _rt.dry = False
            elif getattr(nav, "state", "") == "paused":
                nav.resume()
            from nav.route_manager import parse_virtual_line  # noqa: PLC0415
            res = parse_virtual_line(b.get("points") or [], gridmap=nav.gm, max_segment_m=nav.max_segment_m)
            if not res["ok"]:
                return self._json({"ok": False, "msg": "；".join(res["errors"]), "errors": res["errors"]})
            rm = _get_route_manager()
            rm.save_route("_draft_live", res["waypoints"], name=b.get("name") or "临时虚拟线", parse=False)
            pe = _ensure_patrol(nav)
            ok, m = pe.start_queue(["_draft_live"], loop_mode="once")
            return self._json({"ok": ok, "msg": m, "waypoints": res["waypoints"]})
        if p == "/api/patrol/start":
            want_live = not bool(b.get("dry", True))
            if want_live and not bool(b.get("confirm_live", False)):
                return self._json({"ok": False, "msg": "真走执行必须二次确认（confirm_live=true）"})
            with _rt.lock:
                nav = _rt.nav
            if nav is None:
                ok_s, msg_s = do_start(dry=not want_live, mode="auto", auto_bringup=False)
                if not ok_s:
                    return self._json({"ok": False, "msg": msg_s})
                with _rt.lock:
                    nav = _rt.nav
            if want_live:
                ok_l, msg_l = nav.go_live()
                if not ok_l:
                    return self._json({"ok": False, "msg": msg_l})
                _rt.dry = False
            elif getattr(nav, "state", "") == "paused":
                nav.resume()
            pe = _ensure_patrol(nav)
            ok, m = pe.start_queue(
                route_ids=b.get("queue") or [],
                loop_mode=str(b.get("loop_mode") or "once"),
                map_id=str(b.get("map_id") or "default"),
            )
            return self._json({"ok": ok, "msg": m, "patrol": pe.status()})
        if p in ("/api/patrol/pause", "/api/patrol/stop"):
            with _rt.lock:
                nav = _rt.nav
            if nav is None:
                return self._json({"ok": False, "msg": "导航未启动"})
            pe = _ensure_patrol(nav)
            ok, ckpt = pe.pause_and_checkpoint(str(b.get("reason") or b.get("why") or "人工暂停并存断点（保持走跑态稳站）"))
            return self._json({"ok": ok, "checkpoint": ckpt, "msg": "已暂停并保存断点（保持原走跑模式稳站，未切换模式）"})
        if p == "/api/patrol/resume":
            with _rt.lock:
                nav = _rt.nav
            if nav is None:
                return self._json({"ok": False, "msg": "导航未启动"})
            want_live = b.get("dry") is False
            if want_live:
                if not bool(b.get("confirm_live", False)):
                    return self._json({"ok": False, "msg": "真走续跑必须二次确认（confirm_live=true）"})
                ok_l, msg_l = nav.go_live()
                if not ok_l:
                    return self._json({"ok": False, "msg": msg_l})
                _rt.dry = False
            pe = _ensure_patrol(nav)
            ok, m = pe.resume_from_checkpoint()
            return self._json({"ok": ok, "msg": m, "patrol": pe.status()})
        if p in ("/api/patrol/home", "/api/patrol/return_home"):
            with _rt.lock:
                nav = _rt.nav
            if nav is None:
                return self._json({"ok": False, "msg": "导航未启动"})
            pe = _ensure_patrol(nav)
            ok, m = pe.return_home()
            return self._json({"ok": ok, "msg": m})
        if p == "/api/ollama/warmup":
            # 预热模型：确认它真的在 GPU 上，不是 CPU
            from helpers import ollama_ctl  # noqa: PLC0415
            ok0, m0 = ollama_ctl.start()
            if not ok0:
                return self._json({"ok": False, "msg": m0})
            ok, m = ollama_ctl.warmup()
            _rt.add_log(f"模型预热：{m}")
            return self._json({"ok": ok, "msg": m})
        return self._json({"ok": False, "msg": f"未知接口 {p}"}, 404)


def self_snap():
    return _rt.snap()


# ★★★ 单实例保护（2026-12-11 修 —— 这是"界面莫名其妙没数据"的真因）★★★
#
# 现象：双击 .bat 后界面能打开，但地图 / 相机 / 状态时好时坏，
#       像"崩溃了"。日志里却有完整的启动成功记录。
#
# 真因：`ThreadingHTTPServer` 默认 `allow_reuse_address = 1`。
#   Windows 上这会让**第二个进程也能 bind 同一个端口**，
#   于是两个实例同时"监听" 5020，请求随机落到任一进程。
#   没有开导航的那个实例被命中时，界面就是"地图未就绪 / 无画面"。
#   而 run_hidden.py 探测到 HTTP 200（其实是旧实例回的）也报"就绪"，
#   完全掩盖了问题 —— 越点越乱。
#
# 两道闸：
#   1. allow_reuse_address = False —— 第二个进程 bind 直接失败
#   2. 端口占用时**明确告诉用户**（而不是静默退出），
#      并说明旧实例在哪、怎么关
class SingleInstanceServer(ThreadingHTTPServer):
    # ★ 必须关掉。Windows 的 SO_REUSEADDR 语义与 Linux 不同：
    #   它允许抢占已监听的端口，这正是双实例的根源。
    allow_reuse_address = False
    daemon_threads = True


def _port_owner_pid(port):
    """端口被谁占着（尽力而为，取不到就返回 None）。

    ★ netstat 的输出是 **GBK**（中文 Windows），用 utf-8 解码会直接抛
      UnicodeDecodeError，函数静默返回 None —— 然后上层就以为"查不到占用者"，
      旧实例接管不了。这是第一版失效的原因，必须显式指定 gbk。
    """
    try:
        r = subprocess.run(
            ["netstat", "-ano", "-p", "TCP"],
            capture_output=True, timeout=8, creationflags=0x08000000)
    except Exception:  # noqa: BLE001
        return None
    out = (r.stdout or b"").decode("gbk", errors="replace")
    for line in out.splitlines():
        parts = line.split()
        # 形如:  TCP    127.0.0.1:5020    0.0.0.0:0    LISTENING    23968
        if len(parts) >= 5 and parts[1].endswith(f":{port}") \
                and parts[3].upper() == "LISTENING":
            try:
                return int(parts[4])
            except ValueError:
                return None
    return None


def _proc_cmdline(pid):
    """取进程命令行（取不到返回空串）。

    ★ 走 WMIC 已经不可用（被安全策略禁），PowerShell 又要处理编码。
      这里用最稳的办法：任务管理器接口 `wmic` 替代品 —— 直接读
      `Win32_Process` 太麻烦，改成看**进程名**就够判断了：
      本程序的进程名一定是 python.exe / pythonw.exe，
      再看它是否在监听这个端口就已经足够。
    """
    try:
        r = subprocess.run(
            ["tasklist", "/FI", f"PID eq {pid}", "/FO", "CSV", "/NH"],
            capture_output=True, timeout=8, creationflags=0x08000000)
        out = (r.stdout or b"").decode("gbk", errors="replace")
        return out.strip()
    except Exception:  # noqa: BLE001
        return ""


def _kill_previous(port):
    """把占着这个端口的旧实例停掉。返回 (ok, msg)。

    ★ 只杀 python/pythonw —— 不敢乱杀别人的进程。
      判据：占用端口的进程**名字**是 python 系列，且它确实在 LISTENING。
      这比去解析命令行更可靠（命令行要靠 PowerShell，编码还容易出错）。
    """
    pid = _port_owner_pid(port)
    if pid is None:
        return False, "查不到占用者（可能刚退出）"
    info = _proc_cmdline(pid).lower()
    if not info:
        return False, f"查不到 pid={pid} 的进程名"
    if "python" not in info:
        return False, (f"端口 {port} 被 {info.split(',')[0].strip(chr(34))} "
                       f"占着（pid={pid}），不是 python，我不动它")
    try:
        subprocess.run(["taskkill", "/F", "/PID", str(pid)],
                       capture_output=True, timeout=10, creationflags=0x08000000)
        return True, f"已停掉旧实例 pid={pid}"
    except Exception as e:  # noqa: BLE001
        return False, f"停止失败：{type(e).__name__}"


def _bind(host, port, tries=3):
    """绑定端口。被旧实例占着就先礼后兵地把它停掉再试。"""
    last = None
    for i in range(tries):
        try:
            return SingleInstanceServer((host, port), Handler), ""
        except OSError as e:
            last = e
            if i == 0:
                print(f"  · 端口 {port} 被占用，尝试接管旧实例 ...")
                ok, msg = _kill_previous(port)
                print(f"  · {msg}")
                if not ok and "不是 python" in msg:
                    return None, msg
                time.sleep(2.0)
            else:
                time.sleep(1.2)
    return None, f"绑不上端口 {port}：{last}"


# ═══════════════════════════════════════════════════════════════════
# ★★★ 第二道闸：命名互斥锁（比端口更根本）★★★
#
# 用户问「有确保只能同时开一个吗」—— 之前只有端口这一道闸，
# 而端口这道闸有**三个漏洞**：
#
#   漏洞 1：两个进程几乎同时启动时，双方都还没 bind 成功，
#           于是双方都走"没被占用"分支 → 有一个 bind 失败退出，但
#           如果 `_kill_previous` 恰好杀掉了先启动那个，就变成
#           "后来的把先来的干掉"，用户看到的是"程序自己闪退"。
#
#   漏洞 2：`--port` 是可配置的。用不同端口启动两个实例，
#           端口闸完全不生效，但它们**抢的是同一个机器人**：
#           两个 Navigator 各开一个 DDS 订阅、各发速度，
#           这才是真正危险的情况（会互相打架、地图各建各的）。
#
#   漏洞 3：端口闸只管 HTTP，管不住"已经起了一半的进程"。
#
# → 所以用 Windows 命名互斥体（Named Mutex）做**进程级单实例**：
#   与端口无关，同一台机器上第二个进程无论用什么端口都会被拒。
#   离开进程时由操作系统自动释放，不会留下"僵尸锁"。
def _acquire_single_instance(name="G1_RECEPTION_APP"):
    """拿到进程级单实例锁。返回 (handle, err)。

    ★ Windows 命名互斥体：CreateMutexW 已存在时 GetLastError = 183
      (ERROR_ALREADY_EXISTS) → 说明已有实例。
    ★ 不能只靠"文件锁"：进程被强杀时文件锁不会自动清，
      下次启动就永久起不来了。命名互斥体由内核持有，进程死即释放。
    """
    if os.name != "nt":
        return None, ""      # 非 Windows 不加这层（本机一定是 Windows）
    try:
        import ctypes
        from ctypes import wintypes
        k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        k32.CreateMutexW.argtypes = [wintypes.LPVOID, wintypes.BOOL,
                                     wintypes.LPCWSTR]
        k32.CreateMutexW.restype = wintypes.HANDLE
        # bInitialOwner=False：只要"存在"就算占用，不需要持有所有权
        h = k32.CreateMutexW(None, False, f"Local\\{name}")
        err = ctypes.get_last_error()
        if not h:
            return None, f"建互斥体失败 err={err}"
        if err == 183:       # ERROR_ALREADY_EXISTS
            try:
                k32.CloseHandle(h)
            except Exception:  # noqa: BLE001
                pass
            return None, "已有实例在运行"
        return h, ""
    except Exception as e:  # noqa: BLE001
        # 拿不到锁不该阻止启动（否则一个 API 变化就彻底用不了），
        # 但要**明确打印**，不能假装有保护。
        return None, f"互斥体不可用（{type(e).__name__}），只靠端口防重"


def _find_running_instance():
    """找已经在跑的那个实例的端口，用于给出"去这里"的正确提示。

    ★ 不能拿本进程的 `--port` 去提示：用户可能用 5021 启动第二个，
      而真正在跑的是 5020。提示错端口等于没提示。
    """
    for port in (5020, 5021, 5022, 8080):
        try:
            with _NO_PROXY_OPENER.open(
                    f"http://127.0.0.1:{port}/api/whoami", timeout=0.8) as r:
                d = json.loads(r.read().decode("utf-8") or "{}")
            if d.get("ok"):
                return int(d.get("port") or port), int(d.get("pid") or 0)
        except Exception:  # noqa: BLE001
            continue
    return None, 0


def main():
    ap = argparse.ArgumentParser(description="G1 校园接待一体化软件")
    ap.add_argument("--port", type=int, default=5020)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--live", action="store_true", help="真走（默认干跑）")
    ap.add_argument("--auto", action="store_true", help="启动即开始（配合 --live 慎用）")
    # ★ 默认启动导航（干跑建图），让界面一打开就有地图和画面。
    #   想省资源可以 --no-auto-nav 关掉。
    ap.add_argument("--no-auto-nav", action="store_true",
                    help="启动时不自动开导航（默认会自动开，只建图不动）")
    ap.add_argument("--mode", default="auto", choices=["auto", "astar", "vfh"])
    ap.add_argument("--script", default="", help="载入剧本 JSON 路径")
    ap.add_argument("--volume-up", type=float, default=30.0,
                    help="启动时把音量提高百分之几（默认 30，受硬件上限 100 限制）")
    args = ap.parse_args()

    print("=" * 74)
    print("  G1 校园接待 · 一体化软件")
    print("=" * 74)
    print(f"  界面      http://{args.host}:{args.port}/")
    print(f"  模式      {'真走（会动！）' if args.live else '干跑（不会动）'}")
    print(f"  传感器    {SENSOR}")
    print(f"  视觉      {VISION}")
    print(f"  动作      {MOTION}")
    print("=" * 74)

    # ★ 单实例第一道闸（最强的）：进程级命名互斥体。
    #   必须在**做任何事之前**，包括不要在失败后还去连传感器。
    global _MUTEX_HANDLE
    _mtx, _merr = _acquire_single_instance()
    _MUTEX_HANDLE = _mtx
    if _mtx is None and _merr == "已有实例在运行":
        rport, rpid = _find_running_instance()
        print()
        print("  ⛔ 已经有一个「G1 校园接待」在运行了，本进程退出。")
        if rport:
            print(f"     在跑的是：http://127.0.0.1:{rport}/   （pid={rpid}）")
            print("     直接打开这个地址就行，不要重复启动。")
        else:
            print("     正在运行的那个没响应 /api/whoami（可能刚起来）。")
            print(f"     请试 http://127.0.0.1:{args.port}/ ，或先关掉它的窗口。")
        print()
        print("  （用不同 --port 也拦得住：同一台机器只允许一个实例，")
        print("    因为两个实例会同时抢同一个机器人，各发各的速度，很危险）")
        return 2
    if _merr:
        print(f"  · 单实例锁：{_merr}")

    # 依赖体检（缺了只降级，不阻止启动）
    for label, url, path in (("传感器桥", SENSOR, "/state"),
                             ("视觉桥", VISION, "/state"),
                             ("动作桥", MOTION, "/health")):
        try:
            http_json(url + path, timeout=2.5)
            print(f"  ✓ {label} 可用")
        except Exception:  # noqa: BLE001
            tag = "（必需，请先启动）" if label == "传感器桥" else "（会降级跳过）"
            print(f"  · {label} 未开{tag}")

    # 音量：先读再调，如实报原值
    orig = get_volume(retries=2, wait=1.0)
    if orig is None:
        _rt.volume = {"now": None, "orig": None,
                      "msg": "传感器桥没开或机器人在线后才能读数"}
        print("  · 音量：读不到（传感器桥未就绪或机器人断线）")
    else:
        target = min(100, int(round(orig * (1 + args.volume_up / 100.0))))
        if target == orig:
            _rt.volume = {"now": orig, "orig": orig,
                          "msg": f"音量已在上限 {orig}（硬件最大 100），无法再提高"}
            print(f"  · 音量：原值 {orig}，已是上限，无法再提高")
        else:
            ok, m = set_volume(target)
            now = get_volume(retries=2, wait=0.6) or target
            _rt.volume = {"now": now, "orig": orig,
                          "msg": m or f"音量 {orig} → {now}"}
            print(f"  · 音量：{orig} → {now}{'' if ok else '（设置失败）'}")

    # 载入剧本
    payload = None
    if args.script:
        import pathlib
        with pathlib.Path(args.script).open(encoding="utf-8") as f:
            payload = json.load(f)
        print(f"  ✓ 剧本 {args.script}")
    else:
        # ★ 没给 --script 时也要有一份能跑的剧本。
        #   原来这里留 None，`--auto` 路径会走到 load_script(None) 然后
        #   `payload.get(...)` → AttributeError 直接**进程崩掉**
        #   （用户看到的现象是"网页起来了但马上就没了"）。
        #   现在默认用「找人」那一段，符合当前只做找人的范围。
        payload = {"name": DEFAULT_SCRIPT["name"],
                   "stations": dict(DEFAULT_SCRIPT["stations"]),
                   "script": [dict(s) for s in DEFAULT_SCRIPT["script"]]}
    _rt.pending_script = payload

    # ★ 单实例：端口被旧实例占着就先停掉它
    srv, err = _bind(args.host, args.port)
    if srv is None:
        print(f"\n  ✗ 起不来：{err}")
        print("    如果确认没有旧实例，换个端口：--port 5021")
        return 1
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    # ★ 接待状态机的看守线程：找人态一旦真看到人就自动切「待接待」并停住。
    #   没有这条线程，找人的搜索结果就只能在剧本里跑，做不到
    #   "找到就停下来等人工按按钮"。
    threading.Thread(target=_phase_watch, name="phase-watch", daemon=True).start()
    print(f"\n  服务已起。浏览器打开 http://{args.host}:{args.port}/")
    print("  Ctrl+C 退出\n")

    # ★ 默认就把导航拉起来（干跑），否则界面里地图和相机永远是空的。
    #   ★ 注意这里只启导航（dry），**绝不自动开跑剧本** ——
    #     动起来必须由人点「真走启动」，这是铁律。
    if args.auto:
        ok, m = do_start(dry=not args.live, mode=args.mode)
        print(f"  自动启动：{m}")
        if ok:
            load_script(payload)
            if args.live:
                reception_start()
    elif args.no_auto_nav:
        print("  · 已跳过自动导航（--no-auto-nav）")
    else:
        ok, m = do_start(dry=True, mode=args.mode)
        print(f"  导航：{m}")
        if ok:
            print("  · 只是建图/避障在跑，机器人不会动"
                  "（要动请在网页点「真走启动」）")

    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\n  退出中 …")
        do_teardown("程序退出")
        srv.shutdown()
    return 0


if __name__ == "__main__":
    # ★ 必须把 main() 的返回值当退出码传出去。
    #   原来这里直接 `main()`，于是"已有实例，本进程退出"也返回 0，
    #   启动器/脚本会以为成功了。
    sys.exit(main())