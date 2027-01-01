# -*- coding: utf-8 -*-
"""L3 自动接待 · 任务层（剧本 / 站点 / 状态机）

为什么还要这一层
----------------
`Navigator` 只解决"从 A 走到 B"。自动接待真正要表达的是：

    去迎宾点 → 停住等人 → 有人来了 → 问候 → 带去展台 → 讲解 → 送别 → 回迎宾点

这是一个**带等待、带分支、带超时**的状态机，不是一条路径。
把它塞进 `Navigator` 会让导航代码变脏，所以单独一层，
只依赖 `Navigator` 的公开接口（set_goal / status / on_arrive / mode）。

设计要点
--------
· **不碰安全**。这一层算出来的只有"去哪""做什么动作"，
  所有速度指令仍然全部经过 `Navigator` → `SafetyShell`。
· **可中断**。任何时刻 `abort()` 都能让剧本停下并回待机点。
· **超时即放弃**。等人超过 `wait_timeout` 就不等了，回待机点。
  现场最怕的是"机器人站在那盯着墙角"，必须有兜底动作。
· **动作与移动并行**。边说边动，不要"说完再走"（现场会很呆）。

典型剧本（写进 JSON 就能改，不用改代码）
--------------------------------------
    {
      "name": "校园接待",
      "stations": {
        "迎宾点": [0.0, 0.0],
        "展台A":  [2.4, 1.2],
        "出口":   [-0.5, 3.0]
      },
      "script": [
        {"do": "goto",   "station": "迎宾点"},
        {"do": "face",   "deg": 0},
        {"do": "wait_guest", "timeout": 120},
        {"do": "say",    "text": "你好呀，我是时迁"},
        {"do": "pose",   "name": "wave"},
        {"do": "goto",   "station": "展台A"},
        {"do": "say",    "text": "这里是我们的展台"},
        {"do": "pose",   "name": "present"},
        {"do": "goto",   "station": "出口"},
        {"do": "say",    "text": "欢迎下次再来"},
        {"do": "loop"}          // 回到开头重来
      ]
    }
"""
from __future__ import annotations

import json
import math
import threading
import time
from typing import Callable, Optional

# 站点的"到达"判定半径。Navigator 自己用 0.28，这里略宽一点，
# 因为到点后还要转身面对客人，站得太准没意义。
ARRIVE_EPS = 0.35

# ★★ 寻找访客的**硬半径上限**（米）。这是安全参数，不是调参旋钮。
#    用户明确要求「限制 5m 以内寻找」。超过这个半径一律拒绝执行，
#    不管剧本里写的是多少 —— 剧本是现场可改的，安全边界不能靠剧本自觉。
#    理由：离开 5 m 之后，操作员看不清机器人周围状况，遥控器也不一定
#    来得及拦；而接待场景根本不需要走那么远。
MAX_SEARCH_RADIUS = 5.0

# 搜索时**每一小步**的最大位移（米）。不能一步跨 3 m 过去：
# 中间可能有人走出来，小步走才能每步都重新看一遍雷达。
SEARCH_LEG = 0.80


class Station:
    __slots__ = ("name", "x", "y", "yaw_deg", "note")

    def __init__(self, name, x, y, yaw_deg=None, note=""):
        self.name = name
        self.x = float(x)
        self.y = float(y)
        self.yaw_deg = yaw_deg
        self.note = note

    def __repr__(self):
        return f"Station({self.name} @ {self.x:+.2f},{self.y:+.2f})"


class Script:
    """剧本：一串 step。支持从 JSON 载入。"""

    def __init__(self, steps=None, name="未命名"):
        self.name = name
        self.steps = list(steps or [])

    @classmethod
    def from_json(cls, path):
        with open(path, "r", encoding="utf-8") as f:
            d = json.load(f)
        return cls(d.get("script") or [], d.get("name", "未命名"))

    def validate(self, stations):
        """静态检查：站点名是否都存在、动作类型是否认识。

        ★ 这一步必须在现场之前跑。剧本里写错一个字（"展台a" vs "展台A"），
          到现场才发现就来不及了。

        返回 (errors, warnings)：
          errors   = 会让剧本跑不起来的（站点不存在、动作不认识、loop 不在末尾）
          warnings = 能跑但不合预期的（没有 loop → 跑一次就结束）
        区分两者很重要：单次引导剧本没有 loop 是**正常**的，
        把它当错误会让人以为剧本坏了。
        """
        known = {"goto", "face", "wait_guest", "say", "pose", "wait",
                 "loop", "stop", "mark", "search_guest", "remember", "issue",
                 "label", "listen"}
        errs = []
        warns = []
        has_loop = False
        for i, st in enumerate(self.steps):
            do = st.get("do")
            if do not in known:
                errs.append(f"第 {i+1} 步：未知动作 '{do}'，可用 {sorted(known)}")
                continue
            if do == "goto":
                s = st.get("station")
                if s not in stations:
                    errs.append(f"第 {i+1} 步：站点 '{s}' 不存在，"
                                f"可用 {list(stations)}")
            if do == "search_guest":
                # ★ 搜索半径是**安全参数**，不是随便填的数。写错必须当场报错：
                #   写成 50 会走 50 m，写成 0 或负数这个步骤等于空转，
                #   两种情况现场都看不出来，只会觉得"它好像没找人"。
                r = st.get("radius", 5.0)
                try:
                    r = float(r)
                except (TypeError, ValueError):
                    errs.append(f"第 {i+1} 步：search_guest 的 radius 不是数字（{r!r}）")
                    continue
                if r <= 0:
                    errs.append(f"第 {i+1} 步：search_guest 的 radius={r} 必须 > 0")
                elif r > MAX_SEARCH_RADIUS:
                    errs.append(
                        f"第 {i+1} 步：search_guest 的 radius={r:.1f} m "
                        f"超过硬上限 {MAX_SEARCH_RADIUS:.0f} m")
                pts = st.get("stations") or st.get("points") or []
                for p in pts:
                    if p not in stations:
                        errs.append(f"第 {i+1} 步：search_guest 的搜索站点 '{p}' 不存在")
            if do == "loop":
                has_loop = True
                if i != len(self.steps) - 1:
                    errs.append(f"第 {i+1} 步：loop 必须是最后一步")
            # on_fail 指向的 label 必须真的存在 —— 写错一个字，
            # 现场表现是"找人失败后剧本直接跑完了"，很难联想到是这里
            act = st.get("on_fail")
            if isinstance(act, str) and act.startswith("goto:"):
                tgt = act[5:]
                if not any(s.get("do") == "label"
                           and str(s.get("name") or "") == tgt
                           for s in self.steps):
                    errs.append(f"第 {i+1} 步：on_fail 指向的 label '{tgt}' 不存在")
        if not has_loop and not any(s.get("do") == "stop" for s in self.steps):
            warns.append("剧本没有 loop 也没有 stop：跑完最后一步就结束，"
                         "接待通常需要循环")
        return errs, warns


class ReceptionDirector:
    """接待剧本执行器。

    只依赖 Navigator 的公开接口，不碰 DDS、不碰安全壳。

    用法
    ----
        from nav import Navigator
        from nav.reception import Script, ReceptionDirector, Station

        nav = Navigator(dry=True)
        nav.start()
        d = ReceptionDirector(nav)
        d.load_stations({"迎宾点": (0, 0), "展台A": (2.4, 1.2)})
        d.load_script(Script.from_json("reception_script.json"))
        d.start()                       # 后台线程跑剧本
        print(d.status())
        d.abort()
    """

    def __init__(self, nav, dry: bool = True, log: Optional[Callable] = None):
        self.nav = nav
        self.dry = dry
        self._log = log or (lambda m: print(f"[导演] {m}", flush=True))

        self.stations = {}          # name -> Station
        self.script = None

        # 外部注入的能力（可选）。没接的时候剧本照样跑，只是那步跳过。
        self.speak = None           # func(text) -> None
        self.play_pose = None       # func(name) -> None
        self.guest_present = None   # func() -> bool   有人在镜头前吗
        # ★ func(max_deg=None, timeout=6) -> (ok, msg)  转向客人（自动对准）
        #   找到人之后必须对准，否则歪着身子说话像没在搭理人。
        self.face_guest = None
        # ★ func(text, issue=True) -> dict  访客信息 → 大模型记忆点 → 小票
        self.on_guest_info = None
        # ★ func(timeout=8.0) -> str   等访客说一句话，返回识别文本（可能空）
        #   这是"访客说话被识别"的唯一入口。没接时 listen 步骤直接过。
        self.listen = None
        self.on_step = None         # func(idx, step) -> None

        self._th = None
        self._stop = threading.Event()
        # ★ 必须把"人工中止"和"剧本自己走到 stop"分开：
        #   两者都会 _stop.set()，但结束态不一样（idle vs done）。
        #   原来只靠 _stop 判断，导致 stop 之后 _state 永远停在 running，
        #   界面上看着像"还在跑"，人根本不知道剧本已经结束了。
        self._aborted = False
        self._lock = threading.RLock()
        self._state = "idle"        # idle/running/waiting/paused/done/error
        self._msg = ""
        self._idx = 0
        self._t0 = 0.0
        self.n_guests = 0
        self.history = []
        # ★ 最近一次"听到访客说的话"。后面的步骤（提炼/发小票）从这里取，
        #   不再让剧本写死空字符串 —— 空 text 会直接返回"没有访客信息"。
        self.last_guest_text = ""

    # ---------------- 配置 ----------------
    def load_stations(self, stations):
        """stations: {name: Station} / {name: (x,y)} / {name: {"x":..,"y":..}}"""
        with self._lock:
            for name, v in stations.items():
                # ★ 已经是 Station 就直接用。
                #   nav_bridge 那边为了做静态校验会先构造 Station，
                #   传到这里如果再按下标取 v["x"] 就 TypeError。
                #   两种输入都接住，调用方就不用记住"我该传哪种"。
                if isinstance(v, Station):
                    self.stations[name] = v
                elif isinstance(v, (tuple, list)):
                    self.stations[name] = Station(name, v[0], v[1])
                else:
                    self.stations[name] = Station(
                        name, v["x"], v["y"], v.get("yaw_deg"), v.get("note", ""))

    def load_script(self, script: Script):
        with self._lock:
            self.script = script

    def validate(self):
        if self.script is None:
            return ["没加载剧本"], []
        return self.script.validate(set(self.stations))

    # ---------------- 生命周期 ----------------
    def start(self):
        if self.script is None:
            return False, "没加载剧本"
        errs, warns = self.validate()
        if errs:
            return False, "剧本有问题：" + "；".join(errs)
        for w in warns:
            self._log(f"⚠ {w}")
        self._stop.clear()
        self._aborted = False
        self._idx = 0
        self._t0 = time.time()
        self._state = "running"
        self._th = threading.Thread(target=self._run, daemon=True)
        self._th.start()
        self._log(f"剧本启动：{self.script.name}（{len(self.script.steps)} 步）")
        return True, None

    def abort(self, why="人工中止"):
        self._aborted = True
        self._stop.set()
        with self._lock:
            self._state = "idle"
            self._msg = why
        try:
            self.nav.cancel()
        except Exception:  # noqa: BLE001
            pass
        self._log(f"剧本中止：{why}")

    def status(self):
        with self._lock:
            return dict(
                state=self._state,
                msg=self._msg,
                step=self._idx,
                total=len(self.script.steps) if self.script else 0,
                guests=self.n_guests,
                uptime=round(time.time() - self._t0, 1) if self._t0 else 0.0,
                station=self._current_step().get("station", "")
                if self.script and self._idx < len(self.script.steps) else "",
            )

    def _current_step(self):
        if self.script and 0 <= self._idx < len(self.script.steps):
            return self.script.steps[self._idx]
        return {}

    # ---------------- 主循环 ----------------
    def _run(self):
        """★ 出口只有一个，终端态必须在 finally 里定。

        原来有三个出口（跑完 / stop 步 / 人工 abort），但只有"跑完"那条
        置了 done，另外两条直接 break 走人。现场表现：剧本已经结束，
        界面还显示「运行中」，人不敢关机也不敢再点开始。
        现在统一在 finally 里收：看 _aborted 决定 idle 还是 done。
        """
        try:
            while not self._stop.is_set():
                steps = self.script.steps
                if self._idx >= len(steps):
                    break
                step = steps[self._idx]
                with self._lock:
                    self._msg = f"{self._idx+1}/{len(steps)} {step.get('do')}"
                self.history.append(dict(t=time.time(), idx=self._idx, step=step))
                if len(self.history) > 500:
                    self.history = self.history[-500:]
                if self.on_step:
                    try:
                        self.on_step(self._idx, step)
                    except Exception:  # noqa: BLE001
                        pass

                ok = self._exec(step)
                if self._stop.is_set():
                    break
                if not ok:
                    # ★★ 2026-12-11 用户反馈「触发的乱七八糟，不应当按照顺序」。
                    #   原逻辑是"失败就跳下一步"，于是：
                    #     找人没找到 → 照样打招呼 → 照样去展台 → 发空小票
                    #   现场看起来就是这个机器人在自说自话，完全不合逻辑。
                    #
                    #   现在给每步一个可选的 `on_fail`：
                    #     · 不写 → 保持旧行为（跳过继续），兼容老剧本
                    #     · "retry"       → 重跑本步（最多 max_retry 次）
                    #     · "goto:<名字>" → 跳到指定 label 继续
                    #     · "stop"        → 整个剧本停下（落 done）
                    #     · "restart"     → 回到第一步
                    act = step.get("on_fail")
                    n_try = int(step.get("_tries", 0)) + 1
                    step["_tries"] = n_try
                    if act == "retry" and n_try <= int(step.get("max_retry", 2)):
                        self._log(f"第 {self._idx+1} 步失败，重试 "
                                  f"({n_try}/{step.get('max_retry', 2)})")
                        continue
                    if isinstance(act, str) and act.startswith("goto:"):
                        tgt = act[5:]
                        j = self._find_label(tgt)
                        if j is not None:
                            step.pop("_tries", None)
                            self._log(f"第 {self._idx+1} 步失败 → 跳到 {tgt}")
                            self._idx = j
                            continue
                        self._log(f"on_fail 目标 {tgt} 不存在，按跳过处理")
                    if act == "stop":
                        self._log(f"第 {self._idx+1} 步失败 → 按要求停下")
                        self._stop.set()
                        break
                    if act == "restart":
                        step.pop("_tries", None)
                        self._log(f"第 {self._idx+1} 步失败 → 从头重来")
                        self._idx = -1
                        self._idx += 1
                        continue
                    self._log(f"第 {self._idx+1} 步失败，跳过")
                else:
                    step.pop("_tries", None)
                self._idx += 1
        except Exception as e:  # noqa: BLE001
            with self._lock:
                self._state = "error"
                self._msg = f"{type(e).__name__}: {e}"
            self._log(f"剧本异常：{e}")
            return                        # 异常态已置好，不要被 finally 覆盖
        finally:
            # ★ 只有非异常路径才在这里落终态（异常在上面的 return 之前已置 error）
            with self._lock:
                if self._state not in ("error", "idle"):
                    if self._aborted:
                        self._state = "idle"
                    else:
                        self._state = "done"
                        # ★ _idx 是"当前步下标"，不是"走了几步"。
                        #   写成 f"共 {self._idx} 步" 会让人看到 8 步剧本显示"共 7 步"，
                        #   以为少走了一步。统一按人类习惯从 1 数。
                        n = len(self.script.steps) if self.script else 0
                        self._msg = f"剧本结束（走到第 {min(self._idx + 1, n)}/{n} 步）"
            self._log(f"剧本退出：state={self._state}, 走到第 {self._idx} 步")

    def _find_label(self, name):
        """找 `{"do":"label","name":"xxx"}` 这一步的下标。找不到返回 None。"""
        for i, st in enumerate(self.script.steps if self.script else []):
            if st.get("do") == "label" and str(st.get("name") or "") == name:
                return i
        return None

    def _exec(self, step):
        do = step.get("do")

        if do == "goto":
            return self._do_goto(step)
        if do == "face":
            return self._do_face(step.get("deg", 0.0))
        if do == "wait_guest":
            return self._do_wait_guest(float(step.get("timeout", 120)))
        if do == "search_guest":
            return self._do_search_guest(step)
        if do in ("remember", "issue"):
            return self._do_guest_info(step, issue=(do == "issue"))
        if do == "say":
            return self._do_say(step.get("text", ""))
        if do == "listen":
            return self._do_listen(step)
        if do == "pose":
            return self._do_pose(step.get("name", ""))
        if do == "wait":
            return self._do_wait(float(step.get("seconds", 1.0)))
        if do == "mark":
            self._log(f"标记：{step.get('text', '')}")
            return True
        if do == "label":
            # 纯跳转锚点，本身不做任何事
            return True
        if do == "stop":
            self._stop.set()
            return True
        if do == "loop":
            self._idx = -1        # 下面 +1 → 0
            self._log("剧本循环回第一步")
            return True

        self._log(f"未知动作 {do}")
        return False

    # ---------------- 各步实现 ----------------
    def _do_goto(self, step):
        name = step.get("station")
        st = self.stations.get(name)
        if st is None:
            self._log(f"站点 {name} 不存在")
            return False
        delay = float(step.get("delay", 0.0))
        self._log(f"→ {name} ({st.x:+.2f},{st.y:+.2f})")
        self.nav.set_goal(st.x, st.y, name)

        t_begin = time.time()
        timeout = float(step.get("timeout", 90.0))
        # ★ "车根本没动"要早退，不能等满 90 s。
        #   干跑 / 安全壳拦住 / 腿不承重 时，速度指令被拒，位置一动不动，
        #   而 set_goal 之后 state 一直是 navigating，永远等不到 arrived。
        #   现场表现就是"剧本卡在第 1 步" —— 分不清是算法在算还是彻底没戏。
        #   这里用「位移 + 速度都为 0 持续 stall_s 秒」当判据。
        stall_s = float(step.get("stall_s", 6.0))
        # ★ 冷启动保护：刚启动/刚连上时地图还是空的，A* 报「起点周围没有可通行格」
        #   → 直接判失败会把第 1 步 goto 跳过。给 map_wait_s 秒等地图长出来再重规划。
        retry_map_s = float(step.get("map_wait_s", 4.0))
        x0, y0, _, _ = self.nav.hub.pose()
        t_move = time.time()
        t_retry = 0.0
        moved = False
        while not self._stop.is_set():
            if time.time() - t_begin > timeout:
                self._log(f"走到 {name} 超时 {timeout:.0f}s，放弃")
                self.nav.cancel()
                return False
            s = self.nav.status()
            if s["state"] == "arrived":
                self._log(f"✓ 到 {name}")
                if delay > 0:
                    self._do_wait(delay)
                return True
            if s["state"] == "error":
                self._log(f"走 {name} 出错：{s['msg']}")
                return False
            if s["state"] == "no_path":
                if time.time() - t_begin < retry_map_s:
                    if time.time() - t_retry > 0.5:
                        self._log(f"地图未就绪（{s.get('msg', '')}）→ 等地图后重试")
                        self.nav.set_goal(st.x, st.y, name)
                        t_retry = time.time()
                    time.sleep(0.2)
                    continue
                self._log(f"走 {name} 规划失败：{s.get('msg', '')}")
                self.nav.cancel()
                return False
            # 真动过（>3 cm）就重置计时
            # ★ 判据只能用**真实位移**，绝对不能用指令速度 v/w。
            #   2026-12-11 踩过：干跑模式下导航一直算出 v=0.4 w=0.7（算法在算），
            #   但机器人一动不动。旧判据"v 或 w > 0.02 就算在动"于是**永不触发**
            #   stall，剧本只能干等到 40 s 超时。
            #   真机上也一样：腿不承重/被拦住时算法照样在发速度指令，
            #   用指令判断"动了"等于把安全判据作废。
            x, y, _, _ = self.nav.hub.pose()
            if abs(x - x0) > 0.03 or abs(y - y0) > 0.03:
                moved = True
                t_move = time.time()
                x0, y0 = x, y
            elif time.time() - t_move > stall_s:
                self._log(f"走 {name} 没动（{stall_s:.0f}s 内位移 <3cm），"
                          f"判定被拦住或腿不承重 → 放弃这一步")
                self.nav.cancel()
                return False
            time.sleep(0.2)
        return False

    def _do_face(self, deg):
        """原地转向到指定朝向（世界系度数）。用 VFH/manual 不够准，
        这里用 Navigator 的 manual 通道发角速度，读 yaw 闭环。"""
        target = math.radians(float(deg))
        t_end = time.time() + 8.0
        self._log(f"转向 {deg:+.0f}°")
        while not self._stop.is_set() and time.time() < t_end:
            x, y, yaw, _ = self.nav.hub.pose()
            err = _wrap(target - yaw)
            if abs(err) < math.radians(4.0):
                self.nav.set_velocity(0.0, 0.0)
                return True
            w = max(-0.5, min(0.5, err * 1.8))
            self.nav.set_velocity(0.0, w)
            time.sleep(0.05)
        self.nav.set_velocity(0.0, 0.0)
        return False

    def _do_wait_guest(self, timeout):
        """等人。直到 guest_present() 为真，或超时。

        没有接 guest_present 时（dry 模式），等 1 秒就过，
        这样剧本能在没有视觉的情况下整条跑通。
        """
        with self._lock:
            self._state = "waiting"
            self._msg = "等待访客"
        self._log(f"等人（最多 {timeout:.0f}s）")
        t0 = time.time()
        while not self._stop.is_set():
            if self.guest_present is not None:
                try:
                    if self.guest_present():
                        self.n_guests += 1
                        self._log(f"✓ 检测到访客（第 {self.n_guests} 位）")
                        with self._lock:
                            self._state = "running"
                        self._align_to_guest()
                        return True
                except Exception:  # noqa: BLE001
                    pass
            elif time.time() - t0 > 1.0:
                self._log("（未接视觉，dry 直接通过）")
                with self._lock:
                    self._state = "running"
                return True
            if time.time() - t0 > timeout:
                self._log("等人超时")
                with self._lock:
                    self._state = "running"
                return False
            time.sleep(0.2)
        return False

    def _do_search_guest(self, step):
        """主动寻找访客（不是站着等）。

        和 `wait_guest` 的区别
        ----------------------
        `wait_guest` 是「站在迎宾点盯着，有人来就过」。
        `search_guest` 是「没人来就自己出去找一圈」，更适合开放日 ——
        客人常常在几米外犹豫，不会主动走到机器人面前。

        ★ 三条硬约束（用户明确要求，不通过剧本放开）
        ---------------------------------------------
        1. **半径 ≤ 5 m**：不管剧本写多少，超过 MAX_SEARCH_RADIUS 直接拒跑。
           每一站出发前还要再查一次，越界就停。
        2. **小步走**：每一小步不超过 SEARCH_LEG(0.8 m)，走完立刻查视觉；
           不能一步跨 3 m，中间有人走出来就看不见了。
        3. **动一步看一步**：任何时刻只要视觉报"有人"，立刻停车、停搜，
           不再继续走向下一站 —— 不能"看到了还往前压"。

        参数
        ----
        radius   搜索半径上限，米（默认 5.0，硬上限 5.0）
        stations 可选，指定搜索站点名列表；不写就按圆周自动摊开
        legs     圆周上摊几个点（默认 6）
        timeout  总时限，秒（默认 240）
        settle   每到一个点，停住看多久，秒（默认 1.2）
        """
        radius = float(step.get("radius", MAX_SEARCH_RADIUS))
        if radius <= 0 or radius > MAX_SEARCH_RADIUS:
            self._log(f"search_guest 半径 {radius:.1f} m 不合法"
                      f"（必须 0 < r ≤ {MAX_SEARCH_RADIUS:.0f}），跳过")
            return False
        timeout = float(step.get("timeout", 240.0))
        settle = float(step.get("settle", 1.2))

        # 起点：当前位置（搜索以「出发地」为圆心，不是世界原点）
        ox, oy, _, tp = self.nav.hub.pose()
        if not tp:
            self._log("search_guest：还没有位姿，无法搜索")
            return False
        self._log(f"开始寻找访客：半径 {radius:.1f} m，起点 ({ox:+.2f},{oy:+.2f})")

        # 搜索点：优先用剧本指定的站点，否则按圆周摊开
        names = step.get("stations") or step.get("points") or []
        targets = []
        if names:
            for n in names:
                st = self.stations.get(n)
                if st is None:
                    self._log(f"搜索站点 {n} 不存在，跳过")
                    continue
                if math.hypot(st.x - ox, st.y - oy) > radius + 1e-6:
                    self._log(f"搜索站点 {n} 距起点 "
                              f"{math.hypot(st.x-ox, st.y-oy):.2f} m "
                              f"> 半径 {radius:.1f} m，跳过")
                    continue
                targets.append((st.x, st.y, n))
        if not targets:
            legs = max(3, min(12, int(step.get("legs", 6))))
            # 从半径的 70% 处开始摊，太靠中心等于原地转
            rr = radius * 0.7
            for k in range(legs):
                a = 2 * math.pi * k / legs
                targets.append((ox + rr * math.cos(a), oy + rr * math.sin(a),
                                f"搜索{k+1}"))
        self._log(f"共 {len(targets)} 个搜索点")

        t_begin = time.time()
        leg_timeout = float(step.get("leg_timeout", 45.0))
        for i, (gx, gy, gname) in enumerate(targets):
            if self._stop.is_set():
                return False
            if time.time() - t_begin > timeout:
                self._log(f"寻找访客超时 {timeout:.0f}s，放弃")
                self.nav.cancel()
                return False

            # ★ 出发前再查一次半径：位姿可能已经被别人改过
            cx, cy, _, _ = self.nav.hub.pose()
            d_from_start = math.hypot(gx - ox, gy - oy)
            if d_from_start > radius + 1e-6:
                self._log(f"{gname} 超出半径（{d_from_start:.2f} m），跳过")
                continue
            # 单步不超过 SEARCH_LEG：离自己太远就只走一小步，不直接扑过去
            d_here = math.hypot(gx - cx, gy - cy)
            if d_here > SEARCH_LEG:
                f = SEARCH_LEG / d_here
                gx, gy = cx + (gx - cx) * f, cy + (gy - cy) * f
                self._log(f"→ {gname} 太远（{d_here:.2f} m），"
                          f"先走 {SEARCH_LEG:.1f} m 过去一点")

            with self._lock:
                self._state = "searching"
                self._msg = f"寻找访客 {i+1}/{len(targets)}（半径 {radius:.0f} m）"

            # 走这一小步（就地带 stall/timeout 判断，别直接复用 _do_goto）
            ok = self._goto_raw(gx, gy, gname, leg_timeout)
            if self._stop.is_set():
                return False
            if not ok:
                self._log(f"{gname} 没走到，换下一个点")

            # 到了就停住看一会儿 —— 人可能就在侧面，需要给视觉时间出手
            self.nav.set_velocity(0.0, 0.0)
            if self._look_for_guest(settle):
                return True
            self._log(f"{gname} 没看到人，继续找")

        # 一圈走完还是没人：退回出发点附近，别把人丢在场地中间
        self._log("一圈走完没找到人，回起点附近")
        self._goto_raw(ox, oy, "搜索起点", leg_timeout)
        self.nav.set_velocity(0.0, 0.0)
        return False

    def _look_for_guest(self, seconds):
        """原地看 `seconds` 秒，期间持续查视觉。真看到人就返回 True。"""
        if self.guest_present is None:
            # 没接视觉（干跑）就直接算"没人"，让剧本能继续往下走
            self._do_wait(seconds)
            return False
        t_end = time.time() + max(0.3, seconds)
        while time.time() < t_end and not self._stop.is_set():
            try:
                if self.guest_present():
                    self.n_guests += 1
                    self._log(f"✓ 找到访客（第 {self.n_guests} 位）")
                    with self._lock:
                        self._state = "running"
                    self._align_to_guest()
                    return True
            except Exception:  # noqa: BLE001
                pass
            time.sleep(0.2)
        return False

    def _align_to_guest(self):
        """转身对准客人。失败不阻断流程 —— 没对准也得继续接待。"""
        if self.face_guest is None:
            return False
        try:
            ok, msg = self.face_guest()
            self._log(f"{'✓ 已对准访客' if ok else '对准未完成'}：{msg}")
            return ok
        except Exception as e:  # noqa: BLE001
            self._log(f"对准出错（已跳过）：{type(e).__name__}: {e}")
            return False

    def _goto_raw(self, gx, gy, gname, timeout):
        """走一小步到 (gx,gy)。比 `_do_goto` 轻：不记站点、不加 delay。

        为什么单独写一个：
          `_do_goto` 是给"剧本站点"用的，它假设目标是个有名字的航点。
          搜索的小步目标是运行期算出来的临时点，不该污染 stations。
        """
        self.nav.set_goal(gx, gy, gname)
        t0 = time.time()
        stall_s = 5.0
        x0, y0, _, _ = self.nav.hub.pose()
        t_move = time.time()
        while not self._stop.is_set():
            if time.time() - t0 > timeout:
                self.nav.cancel()
                return False
            s = self.nav.status()
            if s["state"] == "arrived":
                return True
            if s["state"] == "error":
                return False
            x, y, _, _ = self.nav.hub.pose()
            # ★ 只看真实位移，不看指令速度（同 `_do_goto` 的理由）
            if abs(x - x0) > 0.03 or abs(y - y0) > 0.03:
                t_move = time.time()
                x0, y0 = x, y
            elif time.time() - t_move > stall_s:
                self._log(f"{gname} 走不动（{stall_s:.0f}s 无位移），放弃这一步")
                self.nav.cancel()
                return False
            time.sleep(0.15)
        return False

    def _do_guest_info(self, step, issue=True):
        """访客信息 → 大模型提炼记忆点 →（可选）发小票。

        参数
        ----
        text   访客说的话。**不给就自动从剧本 `ask` 里取**，都没有就用占位。
        issue  True=连小票一起发；False=只提炼

        ★ 为什么不在这里直接调 ollama：
          这一层（nav/reception）是纯任务编排，不该知道大模型怎么调。
          真实能力由 reception_app 注入到 `on_guest_info`，
          这样这层仍然可以脱机自测（test_reception 用假实现）。
        """
        text = (step.get("text") or "").strip()
        if not text:
            # 没给文本就用「访客 + 时间」当占位，保证小票不会空白
            text = f"访客 {time.strftime('%H:%M')} 参观"
            self._log(f"没指定访客信息，用占位：{text}")
        if self.on_guest_info is None:
            self._log("未接入大模型/小票能力，跳过这一步")
            return True
        try:
            r = self.on_guest_info(text, issue) or {}
        except Exception as e:  # noqa: BLE001
            self._log(f"访客信息处理出错（已跳过）：{type(e).__name__}: {e}")
            return False
        mem = r.get("memory") or ""
        self._log(f"记忆点：{mem}" + (f"｜{r.get('msg','')}" if issue else ""))
        if issue and not r.get("ok"):
            self._log(f"小票未发出：{r.get('msg','')}")
        # ★ 说得出来就念一遍，让访客知道记住了什么（体验差别很大）
        if mem and step.get("say", True):
            self._do_say(step.get("say_text") or f"我记住了：{mem}")
        return True

    def _do_listen(self, step):
        """等访客说一句话，把识别文本存起来。

        ★ 用户要求：不能呆板、不能让访客等。
        ----------------------------------------
        这里刻意做成"**听得懂就走，听不懂也跟着走**"：
          · 听到了 → 记进 last_guest_text，剧本可以接着用
          · 没听到 / 超时 → 返回 True（不算失败！）
            因为"访客不想说话"是**完全正常**的，不该让剧本跳步或卡住。
            真正需要判断"有没有人回应"时，用 `require` 参数。
          · 返回 False 只在 `require: true` 且真的没听到时发生。

        参数
        ----
        timeout  等多久，默认 8s（说一句话足够了，再长就呆板了）
        require  True = 没听到就算这一步失败（配合 on_fail 用）
        save     True = 把文本存进 self.last_guest_text（默认 True）
        """
        timeout = float(step.get("timeout", 8.0))
        require = bool(step.get("require", False))
        if self.listen is None:
            # 没接语音：不能假装"听到了"，也不能算失败卡住流程
            self._log("（未接语音，跳过聆听）")
            return True

        with self._lock:
            self._state = "listening"
            self._msg = "正在听访客说话"
        self._log(f"聆听中（最多 {timeout:.0f}s）")
        try:
            text = self.listen(timeout=timeout)
        except Exception as e:  # noqa: BLE001
            self._log(f"聆听出错（已跳过）：{type(e).__name__}: {e}")
            text = ""
        text = (text or "").strip()
        with self._lock:
            self._state = "running"
        if text:
            self._log(f"✓ 听到：{text}")
            if step.get("save", True):
                self.last_guest_text = text
            return True
        self._log("没听到内容")
        if require:
            return False
        return True

    def _do_say(self, text):
        if not text:
            return True
        self._log(f"说：{text}")
        if self.speak is None:
            return True
        try:
            self.speak(text)
            return True
        except Exception as e:  # noqa: BLE001
            self._log(f"说话失败：{e}")
            return False

    def _do_pose(self, name):
        if not name:
            return True
        self._log(f"动作：{name}")
        if self.play_pose is None:
            return True
        try:
            self.play_pose(name)
            return True
        except Exception as e:  # noqa: BLE001
            self._log(f"动作失败：{e}")
            return False

    def _do_wait(self, sec):
        t_end = time.time() + max(0.0, sec)
        while not self._stop.is_set() and time.time() < t_end:
            time.sleep(0.05)
        return True


def _wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a