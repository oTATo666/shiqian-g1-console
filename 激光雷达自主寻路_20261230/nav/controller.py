# -*- coding: utf-8 -*-
"""L3 导航底层 · 核心控制器

一个 `Navigator` 对象就是你的游戏和 L1 之间的全部接口：

    nav = Navigator()
    nav.start()                       # 启动：接传感器、建图、等位姿
    nav.set_goal(2.0, 1.0)            # 设目标（世界系，米）
    nav.goto("前台")                   # 或者用命名航点
    state = nav.status()              # 随时查状态（给界面用）
    nav.stop()                        # 停

自动接待的典型用法
-----------------
    nav.set_route(["门口", "展台A", "出口"])   # 一条多站路线，自动逐站走完
    # 每站到达后触发回调（播语音/给票/挥手），游戏侧自己处理

分层
----
感知(sensors) → 建图(gridmap) → 全局规划(planner/A*) → 局部(local_avoid)
    → 限速(safety.SpeedLimit) → 安全壳(safety.SafetyShell) → L1(LocoL1)

切换逻辑
--------
mode = "auto"    : 有路走 DWA，DWA 连续失败切 VFH
mode = "astar"   : 强制 A*+DWA
mode = "vfh"     : 纯反应式，不建图不规划
mode = "manual"  : 只做安全壳，速度由外部 set_velocity() 给
"""
from __future__ import annotations

import math
import threading
import time

import numpy as np

from .local_avoid import (
    DWA, VFH, PurePursuit, SpeedLimit, V_MAX, W_MAX, _wrap,
)
from .planner import AStar, path_length
from .safety import LocoL1, SafetyShell
from .sensors import SensorHub, attach_dds
from .gridmap import GridMap


class Navigator:
    def __init__(self, dry: bool = False, mode: str = "auto",
                 res: float = 0.05, map_size: float = 14.0,
                 inflation: float = 0.30, waypoints=None):
        self.dry = dry
        self.mode = mode
        # 到点容差（米）。0.28 偏紧：机器人过冲一点点就判不到，
        # 实测能一路走过目标 1.8 m。放到 0.45 更适合接待带路这种"走到人附近"。
        self.arrive_tol = 0.45
        # ★ 到点还要求"真的走过"。2026-12-14 踩过：
        #   目标只有 0.4 m，而 arrive_tol=0.45 —— 出发瞬间就判"已到达"，
        #   机器人一步没动就结束了。容差不能大于目标距离，
        #   所以再加一条"本段至少推进了 X 米"的判据。
        self.arrive_min_move = 0.10
        self._goal_start = None     # 设目标时的位姿，用来算"走了多远"

        self.hub = SensorHub()
        self.gm = GridMap(res=res, size_x=map_size, size_y=map_size,
                          inflation=inflation)
        self.astar = AStar(self.gm, allow_unknown=False)
        self.dwa = DWA()
        self.vfh = VFH()
        self.pp = PurePursuit()
        self.limiter = SpeedLimit()
        self.l1 = LocoL1(dry=dry)
        self.shell = SafetyShell(loco=self.l1, dry=dry)
        # ★ 2026-12-28 速度上限单一真源：默认取 SPEED_V_START/SPEED_W_START，
        #   UI 可通过 set_speed_limits(v,w) 往下调或调到 SPEED_V_MAX；越界硬夹。
        self.v_limit = V_MAX
        self.w_limit = W_MAX

        self.waypoints = dict(waypoints or {})

        self._lock = threading.RLock()
        self._stop = False
        self._th = None
        self._dds_sub = None

        # 目标与路径
        self.goal = None              # (x,y) 世界系
        self.goal_name = ""
        self.path = []                # [(x,y), ...] 世界系
        self.path_i = 0
        self.route = []               # 多站路线
        self._replan_t = 0.0
        self._replan_every = 1.2

        # 建图节流：地图 10 Hz 够用，把控制周期留给决策
        self._map_every = 0.10
        self._map_t = 0.0

        # 状态
        self.state = "idle"           # idle/mapping/navigating/arrived/blocked/manual/error
        self.msg = ""
        self.manual_v = 0.0
        self.manual_w = 0.0
        self.mode_now = "none"
        self.on_arrive = None         # 回调：到达某站时调用 func(name, pose)
        self.trace = []               # 走过的轨迹
        self.t0 = time.time()

        # ★ 主循环健康度：心跳 + 上一次异常。
        #   `_beat` 为 0 表示从未跑过；超过 1 s 没更新表示线程死了。
        self._beat = 0.0
        self._loop_err = ""
        # FSM 缓存。见 _read_fsm() 的注释：status() 绝不能包含 RPC，
        # 否则前端轮询会把 DDS 堵死，连主循环都停。
        # ★ 真实固件 FSM（200/501/802…），由 _fsm_worker 后台 2 Hz 刷新。
        #   和 mode_machine（机型编号，恒为 5）**完全不是一回事**，别混用。
        self._fsm_cache = None
        self._fsm_live = False        # 是否真的从固件读到过
        self._fsm_t = 0.0
        self._fsm_ttl = 0.5
        self._last_t = time.time()
        self._dwa_fail = 0
        self._vfh_until = 0.0
        self._blocked_n = 0

    # ---------------- 生命周期 ----------------
    def start(self) -> bool:
        print("[nav] 启动传感器 …")
        if not self.hub.start():
            self.state = "error"
            self.msg = f"传感器不可用：{self.hub._err}"
            print(f"[nav] ✗ {self.msg}")
            print("[nav]  先确认时迁主控台已启动（127.0.0.1:5011）")
            return False

        # ★★ 2026-12-11 顺序修正：**先接 DDS，再初始化 L1**。
        #
        #   原来是反的（先 l1.init()，后 attach_dds()），后果：
        #     `LocoClient().Init()` 内部要用 DDS 的 `_ref`，
        #     而此时 `ChannelFactoryInitialize` 还没调 → 抛
        #     `AttributeError: 'NoneType' object has no attribute '_ref'`
        #     → L1 初始化失败 → **真走模式根本起不来**。
        #
        #   现场表现是"点了真走启动，报一句 L1 初始化失败就没了"，
        #   用户看到的就是"机器人完全无法运动"。
        #   ★ 这不是硬件问题、也不是 dry/damping 问题，纯粹是调用顺序错了。
        #     我一开始按 fsm=None + knee≈5 误判成"腿不承重"，是错的方向。
        try:
            self._dds_sub = attach_dds(self.hub)
            print("[nav] DDS 已接入 rt/odommodestate")
        except Exception as e:  # noqa: BLE001
            print(f"[nav] ⚠ DDS 接入失败：{e}")
            print("[nav]   没有里程计就无法定位，只能跑 VFH 反应式")

        if not self.dry:
            if not self.l1.init():
                self.state = "error"
                self.msg = f"L1 初始化失败：{self.l1._err}"
                print(f"[nav] ✗ {self.msg}")
                return False

        # 等位姿，最多 6 s
        t = time.time()
        while time.time() - t < 6.0 and not self.hub.pose_ready():
            time.sleep(0.1)
        if not self.hub.pose_ready():
            print("[nav] ⚠ 6 s 内没拿到里程计，位姿未知 → 强制 VFH 模式")
            self.mode = "vfh"

        self._stop = False
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()
        # ★ 真实 FSM 的独立读线程。必须和主循环分开：
        #   RPC 一旦阻塞会直接卡死控制循环，分开后最多是显示不更新。
        if not self.dry:
            self._fsm_th = threading.Thread(target=self._fsm_worker, daemon=True)
            self._fsm_th.start()
        self.state = "mapping" if self.mode != "vfh" else "navigating"
        print(f"[nav] ✓ 就绪  mode={self.mode}  {self.hub.describe()}")
        return True

    def stop(self):
        self._stop = True
        try:
            self.shell.stop("程序退出")
        except Exception:  # noqa: BLE001
            pass
        # ★ 订阅必须显式关掉。不关的话反复启停会累积 subscriber，
        #   每个都在往同一个 hub 回调里写，帧率越跑越怪。
        #   注意：只 Close 订阅，**不要**去 deinit ChannelFactory ——
        #   那个在同一进程里不能重复初始化（见 sensors.attach_dds 的说明）。
        try:
            if self._dds_sub is not None:
                self._dds_sub.Close()
                self._dds_sub = None
        except Exception:  # noqa: BLE001
            pass
        self.hub.stop()

    # ---------------- 目标设置 ----------------
    def set_goal(self, x, y, name=""):
        with self._lock:
            self.goal = (float(x), float(y))
            self.goal_name = name or f"({x:.1f},{y:.1f})"
            self.path = []
            self.path_i = 0
            self._replan_t = 0.0
            self.state = "navigating"
            self.msg = f"目标 {self.goal_name}"
            # 记下出发位姿：到点判据要区分"本来就在目标附近"和"真的走到了"
            try:
                sx, sy, _, _ = self.hub.pose()
                self._goal_start = (sx, sy)
            except Exception:  # noqa: BLE001
                self._goal_start = None
        print(f"[nav] 目标 → {self.goal_name}  ({x:.2f}, {y:.2f})")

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
            self.route = []
            self.path_i = 0
            self.state = "idle"
            self.msg = "已取消"
        self.shell.stop("取消导航")

    def pause(self, why="暂停"):
        """★ 停走但**保留地图与传感器**。

        和 `stop()` 的区别（这个区别很重要）：
          · `stop()`   = 关订阅、停 hub、线程退出 → 之后地图/相机全空，
                         界面会显示"地图未就绪"，用户以为程序崩了。
          · `pause()`  = 只把速度清零、撤目标，循环照跑、继续建图，随时能再走。

        用户 2026-12-11 报的「程序跑到 3-4 然后拉起网页就崩了、地图未就绪无画面」
        **一次都没崩**，是停止按钮走了 `stop()` 把导航拆了。
        """
        with self._lock:
            self.goal = None
            self.goal_name = ""
            self.path = []
            self.route = []
            self.path_i = 0
            self.manual_v = self.manual_w = 0.0
            self.state = "paused"
            self.msg = why
        try:
            self.shell.stop(why)
        except Exception:  # noqa: BLE001
            pass
        print(f"[nav] ⏸ 暂停：{why}（地图与传感器保留，可随时继续）")

    def resume(self):
        """从 pause 恢复（只是允许再设目标，不需要重建任何东西）。"""
        with self._lock:
            if self.state != "paused":
                return False, f"当前不是暂停态（state={self.state}）"
            self.state = "mapping" if self.mode != "vfh" else "navigating"
            self.msg = ""
        print("[nav] ▶ 已恢复")
        return True, "已恢复"

    def go_live(self):
        """把对象从"干跑"切到"真走"。

        ★★★ 2026-12-14 新增。这是一个**真实存在的漏洞**，不是补丁：
        ------------------------------------------------------------
        `Navigator.__init__(dry=...)` 把 dry 存成实例属性，`start()` 里
        用 `if not self.dry` 决定两件事：
            1. 要不要 `self.l1.init()`（初始化运动客户端）
            2. 要不要启动 `_fsm_worker` 读固件 FSM
        但 `reception_app.do_start()` 在导航**已存在**时，只改
        `_rt.dry = bool(dry)` —— 那是全局状态标志，**不是 nav.dry**。
        于是：
            · 进程用 dry=True 起来 → 用户点「真走启动」→ 界面显示 dry=False
            · 但 nav.dry 还是 True，l1 从没 init，FSM 线程从没启动
            · `fsm` 永远 None、`fsm_live` 永远 False
            · 界面看不出异常（它读的是 _rt.dry），实际根本没在真走
        ★ 症状：**一切显示正常，就是不按指令动**。和 802 白名单那次同类。
        实测 2026-12-14：点「真走启动」后 fsm=None 一直不变，
        要用只读探针才能测出机器人其实是 200。

        这里补上"切换 dry 时该做的两件事"，且**绝不发 Damp / SetFsmId**：
        只初始化客户端、开线程、把状态标志对齐。
        """
        changed = []
        if self.dry:
            self.dry = False
            changed.append("dry→False")
        # ★★★ 必须同步改 l1.dry —— 这是第二层同款陷阱，2026-12-14 实测踩到。
        #
        #   `LocoL1.__init__` 把 dry 存成实例属性，而 `init()` 开头是：
        #       if self.dry:
        #           self._inited = True
        #           return True          # ← 假成功：标了已初始化，实际没建客户端
        #   于是 `self._loco` 永远是 None → `fsm()` 第一行就 `return None`。
        #
        #   只改 nav.dry 不改 l1.dry，症状是：
        #     go_live 报"L1 已初始化"（因为 init 返回 True），
        #     但 FSM 线程每 0.5 s 拿到一次 None，`_fsm_live` 永远 False。
        #   **报成功、实际没做** —— 这类假成功比报错难查得多。
        try:
            l1 = getattr(self, "l1", None)
            if l1 is not None and getattr(l1, "dry", False):
                l1.dry = False
                # dry 分支会把 _inited 置 True 而不建客户端，必须复位才能真初始化
                if getattr(l1, "_loco", None) is None:
                    l1._inited = False
                changed.append("l1.dry→False")
            # ★★★ 第三层同款陷阱（2026-12-28 修）：SafetyShell 也有 dry 属性，
            #   go_live 一直漏改它 → shell.dry 还是 True → command() 里
            #   `if not self.dry: loco.Move(...)` 永远不执行，却照常记账并
            #   return True（报"已放行"但没下发）。这就是 B 组作废的原因。
            sh = getattr(self, "shell", None)
            if sh is not None and getattr(sh, "dry", False):
                sh.dry = False
                changed.append("shell.dry→False")
        except Exception as e:  # noqa: BLE001
            return False, f"同步 dry 失败：{e}"
        # l1 初始化（幂等：已 init 的再调一次不会重复建通道）
        # ★ 判据用 `_loco is None` 而不是 `_inited`：dry 分支会把 _inited
        #   置 True 却不建客户端，只看 _inited 会**跳过真正的初始化**，
        #   然后报一句"已初始化"——又是假成功。
        try:
            if self.l1 is not None and getattr(self.l1, "_loco", None) is None:
                if not self.l1.init():
                    return False, f"L1 初始化失败：{getattr(self.l1, '_err', '?')}"
                if getattr(self.l1, "_loco", None) is None:
                    return False, "L1 初始化返回成功但客户端仍为空（dry 分支未复位？）"
                changed.append("L1 客户端已建立")
        except Exception as e:  # noqa: BLE001
            return False, f"L1 初始化异常：{type(e).__name__}: {e}"
        # FSM 读线程（只缺失时才起，避免重复起两条）
        try:
            th = getattr(self, "_fsm_th", None)
            if th is None or not th.is_alive():
                self._fsm_th = threading.Thread(target=self._fsm_worker, daemon=True)
                self._fsm_th.start()
                changed.append("FSM 读线程已启动")
        except Exception as e:  # noqa: BLE001
            return False, f"FSM 线程启动失败：{e}"
        msg = "已切真走：" + ("、".join(changed) if changed else "无需变更")
        print(f"[nav] {msg}")
        return True, msg

    # ---------------- 手动（游戏直连） ----------------
    def set_velocity(self, v, w):
        """manual 模式下由游戏直接给速度。仍然过安全壳。"""
        with self._lock:
            self.manual_v = float(v)
            self.manual_w = float(w)
            if self.mode == "auto" and self.state not in ("navigating",):
                self.mode = "manual"

    def resume_auto(self):
        with self._lock:
            self.mode = "auto"
            self.state = "idle"
            self.manual_v = self.manual_w = 0.0

    def set_speed_limits(self, v=None, w=None):
        """单一真源调速入口（界面滑条调用）。v∈[0.05, SPEED_V_MAX]，w∈[0.10, SPEED_W_MAX]。"""
        from .safety import SPEED_V_MAX, SPEED_W_MAX
        with self._lock:
            if v is not None:
                self.v_limit = float(max(0.05, min(SPEED_V_MAX, float(v))))
                self.limiter.v_max = self.v_limit
            if w is not None:
                self.w_limit = float(max(0.10, min(SPEED_W_MAX, float(w))))
                self.limiter.w_max = self.w_limit
        return self.v_limit, self.w_limit

    # ---------------- 主循环 ----------------
    def _loop(self):
        last_t = time.time()
        dwa_fail = 0
        vfh_until = 0.0

        while not self._stop:
            # ★ 心跳：让"主循环死了"变成可观测状态。
            #   2026-12-10 踩过：`v, w = self._react(...)` 只解 2 个值而函数返回 3 个，
            #   线程第一轮就抛 ValueError 静默退出，而 status() 依然显示一切正常、
            #   地图定格不动。**自检竟然全绿** —— 因为没有人在检查"循环还活着吗"。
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
            # 从 _one_iter 里带出来的状态（用实例变量避免多返回值）
            last_t = self._last_t
            dwa_fail = self._dwa_fail
            vfh_until = self._vfh_until
            time.sleep(0.05)

    def _one_iter(self, last_t, dwa_fail, vfh_until):
        """单次迭代。抽出来是为了能整体 try/except。

        ★ 注意：这里对 last_t / dwa_fail / vfh_until 的修改通过实例变量
          带出去（`_last_t` 等），因为迭代内部要改它们。
        """
        now = time.time()
        dt = max(1e-3, now - last_t)
        last_t = now
        self._last_t = now

        self.shell.feed()            # 喂看门狗

        if not self.hub.healthy():
            self.shell.stop("传感器断流")
            self.state = "blocked"
            self.msg = f"传感器断流 {self.hub.age_ms():.0f}ms"
            self._blocked_n += 1
            self._dwa_fail, self._vfh_until = dwa_fail, vfh_until
            time.sleep(0.1)
            return

        # ★ 恢复：健康回来了就必须退出 blocked。
        #   2026-12-10 踩过：启动第一帧点云只有 170 点（<200），state 被设成
        #   "blocked" 后就**再也不会改回来** —— 后面每帧都健康、地图一直在长，
        #   但 state 永远显示 blocked。这是单次锁存，不是保护。
        #   现场后果：界面一直红着，人以为系统坏了，或者反过来忽略真正的中断。
        if self.state == "blocked":
            self.state = "navigating" if self.goal else "mapping"
            self.msg = f"传感器已恢复（中断 {self._blocked_n} 次）"
            print(f"[nav] ✓ 传感器恢复：{self.msg}")

        # --- 建图（非 vfh 模式） ---
        # ★ 建图必须限速，否则会把主循环拖死。
        #   实测 carve_free 单次 18~88 ms（O(点数×步数)），而控制周期是 50 ms，
        #   点云一次 1.2 万点。每帧都建图 → 循环周期被拉长到 100ms+，
        #   age_ms 随之涨，healthy() 误判断流。
        #   地图不需要 20 Hz —— 10 Hz 足够规划，且留出控制余量。
        if self.mode in ("auto", "astar"):
            if now - self._map_t >= self._map_every:
                Wp, t_cloud = self.hub.cloud_world()
                if len(Wp):
                    self.gm.integrate(Wp)
                    # ★ 必须打空，否则地图里全是"占据"，A* 无路可走
                    px, py, _, _ = self.hub.pose()
                    self.gm.carve_free((px, py), Wp)
                    # ★★ 再补一遍**全向固定射线**打空。
                    #   carve_free 的射线从障碍点长出来，"没有障碍的方向"
                    #   一根都没有 → 那块扇形永远未知 → A* 当墙
                    #   → 地图呈现放射状楔形，机器人被锁在几条白扇形里。
                    #   这里按 0.5° 撒 720 根、长度取到 4.5 m（近处有障碍
                    #   就只打到障碍前），把这些方向补成可走。
                    self.gm.clear_rays_free((px, py), Wp)  # n_rays 自适应，见 gridmap
                self._map_t = now

        x, y, yaw, t_pose = self.hub.pose()
        if t_pose > 0:
            self.trace.append((x, y))
            if len(self.trace) > 4000:
                self.trace = self.trace[-4000:]

        # --- 决定速度 ---
        v = w = 0.0
        rsn = ""
        info = {}          # ★ 提前占位：到点判断要读 info["arrive"]，
                           #   而 vfh 分支不一定给这个键，未定义会 NameError
        guard = _HubGuard(self.hub)

        # ★★★ 2026-12-11 安全修正：**没有目标就一律不动**。
        #
        #   原逻辑是：
        #     elif self.mode == "vfh" or (self.goal is None and state != navigating):
        #         v, w = self._react(...)      # 算出速度 → 安全壳 → 真发
        #   于是「只启动导航、没点开始找人」时，主循环每 50 ms 都在
        #   朝最空的方向自己挪（上限 ~0.09 m/s）。现场表现为：
        #   **谁都没按按钮，机器人自己走了**。
        #
        #   这直接违反铁律 1（会动的测试必须先问用户）。
        #   当时 v=0.0 只是因为眼前有障碍，VFH 恰好算出 0 ——
        #   前方一空出 ~0.9 m 它就会动，是最难复现的一类事故。
        #
        #   现在：goal 为空 → 只建图 / 只看，速度恒为 0，绝不自主漂移。
        #   要动必须由剧本 set_goal（找人/带路）或 manual 显式给速度。
        if self.mode == "manual":
            v, w = self.manual_v, self.manual_w
            rsn = "manual"
            self.mode_now = "manual"

        elif self.goal is None:
            # 无目标：站着。建图在上面已经做了，这里只需要不产生速度。
            v = w = 0.0
            self.mode_now = "idle(no-goal)"
            rsn = "无目标，保持静止"

        else:
            # 有目标：需要路径
            if self.goal is not None and (
                    not self.path or now - self._replan_t > self._replan_every):
                self._replan(x, y, yaw)
                self._replan_t = now

            if not self.path:
                # 没路 → 反应式兜底
                v, w, info = self._react(t_pose > 0)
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
                    self.mode_now = "dwa"
                    rsn = info.get("reason", "")
                    if info.get("fail"):
                        dwa_fail += 1
                        if dwa_fail >= 4:
                            vfh_until = now + 3.0
                            dwa_fail = 0
                            print("[nav] DWA 连续失败 → 切 VFH 3 s")
                    else:
                        dwa_fail = 0

                # ★★★ 2026-12-11 到点判断修正（修"走过目标不停"）
                #
                #   原来只有 `gd < 0.28` 一条判据，而且嵌在"有路径"的 else 分支里。
                #   实测后果：目标 0.5 m，机器人走到 **2.28 m 还没停**，
                #   最后自己转了 153° 才被人工 stop。
                #
                #   两个漏洞：
                #     ① DWA 已经返回 `arrive=True`（路径走完），但上层**没读这个字段**；
                #     ② 只判"距离够近"，不判"已经越过"——
                #        目标在身后时距离会越走越大，永远触发不了 < 0.28。
                #
                #   现在三条一起判：够近 / DWA 说到点 / 已越过目标投影。
                g_now = self.goal
                if g_now is not None:
                    gd = math.hypot(g_now[0] - x, g_now[1] - y)
                    # ★ "已经走过至少 arrive_min_move" —— 防止目标距离比容差还近时
                    #   出发瞬间就判到达（2026-12-14 实测：目标 0.4 m、容差 0.45，
                    #   机器人一步没动就 arrived）。
                    moved = True
                    tol = self.arrive_tol
                    if self._goal_start is not None:
                        gd0 = math.hypot(g_now[0] - self._goal_start[0],
                                         g_now[1] - self._goal_start[1])
                        # ★ 容差必须小于目标距离，否则"还没出发就算到了"。
                        #   实测：目标 0.4 m + 固定容差 0.45 → 一步没走就 arrived。
                        #   取目标距离的一半，上限仍是 arrive_tol。
                        tol = min(self.arrive_tol, max(0.08, gd0 * 0.5))
                        moved = (math.hypot(x - self._goal_start[0],
                                            y - self._goal_start[1])
                                 >= min(self.arrive_min_move, gd0 * 0.5))
                    arrived = moved and gd < tol
                    if info.get("arrive") and moved:
                        arrived = True
                    # 越过判据：目标相对机体的 x 已经到身后，且横向偏差不大
                    # ★ 2026-12-14 修正：越过只在"确实到了目标跟前"才允许成立。
                    #   实测目标 0.4 m，走到 0.2 m 时 yaw 抖到 -3.7°，
                    #   目标在机体系的 bx 已接近 0/负 → 误判"已越过"，
                    #   只走一半就停了。加 `gd < 0.30` 把误判窗口关掉。
                    if not arrived and moved and gd < 0.30:
                        c, s = math.cos(-yaw), math.sin(-yaw)
                        dx, dy = g_now[0] - x, g_now[1] - y
                        bx = dx * c - dy * s
                        by = dx * s + dy * c
                        if bx < 0.0 and abs(by) < 0.30:
                            arrived = True
                    if arrived:
                        self._arrive()

        # --- 限速整形 ---
        # ★★ 2026-12-14 短距离自适应降速（治"跺脚"）
        #
        #   用户反馈「有点使劲了吧，跺脚啊」。
        #   根因不只是速度上限高，而是**短距离目标**：
        #   目标 0.4 m 时，按 0.25 m/s 走 1.6 s，其中一半时间在加速、
        #   一半在刹车，中间几乎没有匀速 —— 每一步都是"猛迈再刹"。
        #   对机器人来说这种加减速交替最容易跺脚。
        #
        #   做法：把"到目标还剩多远"告诉限速器，距离越短允许的峰值速度越低。
        #   0.4 m 目标 → 峰值约 0.13 m/s，走起来是碎的慢步，不会跺。
        #
        # ★★★ 2026-12-14 修正：上面这个公式**上一版是错的，等于没限速**。
        #
        #   原来写的是：
        #       v_cap = min(V_MAX, sqrt(2.0*0.35*remain))
        #       self.limiter.v_max = max(0.06, min(V_MAX, v_cap + 0.06))
        #   代入 0.4 m：sqrt(2*0.35*0.4) = 0.529 → 比 V_MAX(0.25) 还大，
        #   于是 v_cap = 0.25，再 +0.06 被 min 卡回 0.25 —— **一个字节都没限住**。
        #   实测印证：0.4 m 目标时峰值 v 依然是 0.200（顶到上限）。
        #
        #   两处错：
        #     1. `+0.06` 是往**上**抬，和"降速"目的相反；本该往下压
        #     2. `a=0.35` 当作刹车能力太乐观，而且没道理"刹车越快允许速度越高"
        #   正确的关系只有一条：**速度必须满足能在剩余距离内停住**
        #       v ≤ sqrt(2 · a_brk · remain)
        #   超过这个值，到了目标跟前就只能硬刹 → 那一下就是跺脚。
        #
        #   现在 V_MAX 已降到 0.15，这个闸平时不触发（0.4 m 的刹车距离只要
        #   0.15²/(2*0.30)=0.038 m），它只在**贴近目标最后几厘米**时接管，
        #   保证末段是减速滑行而不是"刹停"。留 0.03 下限以免彻底走不动。
        if self.goal is not None:
            remain = math.hypot(self.goal[0] - x, self.goal[1] - y)
            a_brk = 0.30            # 保守估计的可用减速度 m/s²
            v_brk = math.sqrt(max(0.0, 2.0 * a_brk * max(0.0, remain)))
            self.limiter.v_max = max(0.03, min(self.v_limit, v_brk))
        else:
            self.limiter.v_max = self.v_limit
        self.limiter.w_max = self.w_limit
        v, w = self.limiter.apply(v, w, dt)

        # --- 安全壳放行 ---
        ok = self.shell.command(v, w, guard=guard,
                                tilt=self._tilt(), knee=self._knee(),
                                body_ok=self.hub.body_ok(),
                                soc=self.hub.soc(),
                                reason=rsn)
        if not ok:
            self.limiter.reset()
            if self.state == "navigating" and self.shell._stop_reason:
                self.msg = self.shell._stop_reason

        self._dwa_fail, self._vfh_until = dwa_fail, vfh_until

    # ---------------- 子行为 ----------------
    def _replan(self, x, y, yaw):
        # ★ 必须先取**快照**再判空，不能两次读 self.goal。
        #   2026-12-11 事故：`if self.goal is None: return` 读了一次、
        #   `plan((x,y), self.goal)` 又读了第二次 —— 中间导演线程调了
        #   `cancel()` 把 goal 置 None，于是 `world_to_idx(*None)` TypeError，
        #   主循环按"停机"处理 → **整台机器人不动**，而且只表现为
        #   "每个点都走不动"，看不出根因。这就是"机器人完全没有任何行动"。
        goal = self.goal
        if goal is None:
            return
        pts, err = self.astar.plan((x, y), goal)
        if pts is None:
            # 放宽：允许穿未知区
            self.astar.allow_unknown = True
            pts, err = self.astar.plan((x, y), goal)
            if pts is None:
                self.msg = f"规划失败：{err}"
                return
        with self._lock:
            self.path = pts
            self.path_i = 0
        self.msg = f"路径 {len(pts)} 点 / {path_length(pts):.2f} m"

    def _path_body(self, x, y, yaw):
        """把世界系路径转成机体系点列。"""
        if not self.path:
            return []
        c, s = math.cos(-yaw), math.sin(-yaw)
        out = []
        for px, py in self.path:
            dx, dy = px - x, py - y
            out.append((dx * c - dy * s, dx * s + dy * c))
        return out

    def _dwa_follow(self, x, y, yaw):
        pb = self._path_body(x, y, yaw)
        if not pb:
            return 0.0, 0.0, dict(fail=True, reason="无路径")
        cloud, _, _ = self.hub.cloud_body()
        v, w, info = self.dwa.compute(cloud, pb, self.shell.last_v, self.shell.last_w)
        if v <= 0.001 and w == 0.0:
            info["fail"] = True
        # 若 DWA 想停但路径空，用纯追踪给个兜底
        if info.get("fail"):
            v2, w2, i2 = self.pp.compute(self.path, x, y, yaw)
            if v2 > 0:
                return v2 * 0.8, w2, dict(reason="dwa失败→pp", fail=False)
        return v, w, info

    def _vfh_toward_path(self, x, y, yaw):
        pb = self._path_body(x, y, yaw)
        if pb:
            gx, gy = pb[min(2, len(pb) - 1)]
            target = math.atan2(gy, gx)
        elif self.goal:
            dx, dy = self.goal[0] - x, self.goal[1] - y
            c, s = math.cos(-yaw), math.sin(-yaw)
            target = math.atan2(dx * s + dy * c, dx * c - dy * s)
        else:
            target = 0.0
        cloud, _, _ = self.hub.cloud_body()
        return self.vfh.compute(cloud, target)

    def _react(self, has_pose):
        """无目标时的反应式：只往最空的方向挪，不冲。"""
        cloud, _, _ = self.hub.cloud_body()
        v, w, info = self.vfh.compute(cloud, 0.0)
        # 没有目标就别快跑
        return min(v, 0.18) * 0.5, w * 0.6, info

    def _arrive(self):
        name = self.goal_name
        x, y, yaw, _ = self.hub.pose()
        self.shell.stop(f"到达 {name}")
        with self._lock:
            self.path = []
            self.goal = None
            self._goal_start = None
            self.state = "arrived"
            self.msg = f"到达 {name}"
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

    # 力矩/倾角读数：直接问 SensorHub（它从 bridge /state 拿，不另开 DDS）
    def _tilt(self):
        return self.hub.tilt()

    def _knee(self):
        return self.hub.knee()

    # ---------------- 状态查询（给游戏/界面） ----------------
    def status(self):
        x, y, yaw, tp = self.hub.pose()
        beat_age = (time.time() - self._beat) if self._beat > 0 else -1.0
        alive = (self._th is not None and self._th.is_alive()
                 and beat_age >= 0 and beat_age < 1.0)
        with self._lock:
            st = dict(
                state=self.state,
                msg=self.msg,
                mode=self.mode,
                mode_now=self.mode_now,
                pose=[round(x, 3), round(y, 3), round(math.degrees(yaw), 1)],
                goal=list(self.goal) if self.goal else None,
                goal_name=self.goal_name,
                route=list(self.route),
                path=[(round(px, 2), round(py, 2)) for px, py in self.path],
                v=round(self.shell.last_v, 3),
                w=round(self.shell.last_w, 3),
                estop=self.shell.is_estop(),
                blocked=self.shell.n_blocked,
                sensor_age_ms=round(self.hub.age_ms(), 1),
                tilt=self.hub.tilt(),
                knee=self.hub.knee(),
                soc=self.hub.soc(),
                body_ok=self.hub.body_ok(),
                upright=self.hub.upright(),
                map=self.gm.stats(),
                uptime=round(time.time() - self.t0, 1),
                # ★ 主循环健康度。alive=False 时**上面所有字段都不可信** ——
                #   线程死了但 status() 还是会把最后一次的值照常返回。
                alive=alive,
                beat_age_ms=round(beat_age * 1000.0, 1) if beat_age >= 0 else None,
                loop_err=self._loop_err,
                # ★ FSM 要暴露给界面。用户最需要一眼看到的是"现在到底能不能走"，
                #   而 FSM 是唯一权威判据 —— 倾角/膝力矩都只是必要条件。
                #
                # ★★ 2026-12-11 修正：原来写成 `if not self.dry else None`，
                #   于是干跑时界面永远显示 fsm=None，看起来像"读不到固件状态"。
                #   这是个**假象**：真正的原因是干跑根本没初始化 L1，
                #   自然没有 FSM 可读。但这条代码让"干跑"和"读不到"混成一件
                #   看不出来的事，排查时会误判成硬件问题（我自己就误判过：
                #   看到 fsm=None + knee≈5，以为腿不承重，其实机器人在正常站立）。
                #
                #   现在改成：能读到就读，读不到给明确标记。
                #
                # ★★ 2026-12-11 再修正：`fsm` 现在是真的固件 FSM
                #   （由 _fsm_worker 后台 2 Hz 读），**不再是 mode_machine**。
                #   `mode_machine` 单独暴露为机型编号（4/5/6），两者别混。
                fsm=self._read_fsm(),
                fsm_live=self._fsm_live,
                mode_machine=self._read_mode_machine(),
                # ★ 精简后：倾角/膝力矩/电量/前方距离只告警不拦，界面看这个
                warn=list(self.shell.warn_text()),
                v_limit=self.v_limit,
                w_limit=self.w_limit,
            )
        return st

    def _read_fsm(self):
        """读固件模式。**纯内存，绝不在这里发 RPC**。

        ★★★ 2026-12-11 严重教训（我自己把整台机器搞卡了）
        ------------------------------------------------
        为了"干跑也显示 FSM"，我曾把这里改成每次 status() 都调
        `l1.fsm()` → `LocoClient.GetFsmId()`。后果是灾难性的：
          · `status()` 被前端每秒轮询多次，`GetFsmId()` 是 **DDS RPC**
          · 主循环每 50 ms 也在同一个 DDS 通道发 `Move()`
          · 两个方向互相堵 → **整个 DDS 事件循环卡死**
          · 表现：beat_age 从 100ms 涨到 8000ms 不回头、alive=False、
            **连 HTTP 请求都超时**（整个进程卡住），但 loop_err 是空的
            （不是抛异常，是卡在 C 层调用里出不来）

        ★★ 2026-12-11 第二个错误：`mode_machine` 不是 FSM
        ------------------------------------------------
        我一度改成读传感器桥的 `link.mode_machine` 当 FSM，理由是"零 RPC"。
        省事是对的，但**那个字段根本不是固件模式**：
            mode_machine = 机型编号（4 = 23DOF / 5 = 29DOF / 6 = 27DOF 锁腰）
        它是个**常量 5**，永远是 5。于是界面上那个"fsm=5 稳定"
        从头到尾都在报告"这台机器有 29 个关节"，而不是"机器人能不能走"。
        ★ 症状是"看起来很正常，其实就是假的" —— 比报错更坏。

        正解（现在这套）：
          · 一个**独立低频线程**（2 Hz）调 GetFsmId() 把值写进 _fsm_cache
          · status() 只读这个缓存，一次 RPC 都不发
          · 2 Hz 远低于主循环 20 Hz 的 Move()，不会堵死 DDS
        """
        return self._fsm_cache

    def _read_mode_machine(self):
        """机型编号（4=23DOF / 5=29DOF / 6=27DOF 锁腰）。**纯内存**。

        ★ 这**不是** FSM。它是个常量，用来确认关节数量和 URDF 对得上。
          之前我错把它当 FSM 显示，界面上"fsm=5 稳定"其实在报机型。
        """
        try:
            d = self.hub.bridge_link()
            if isinstance(d, dict):
                v = d.get("mode_machine")
                return int(v) if v is not None else None
        except Exception:  # noqa: BLE001
            pass
        return None

    def _fsm_worker(self):
        """后台低频读真实 FSM。**2 Hz**，和主循环的 Move() 错开。

        ★ 为什么必须独立线程而不是塞进主循环：
          主循环 50 ms 一轮，塞进去就是 20 Hz 的 RPC，仍可能把 DDS 压垮；
          而且 RPC 一旦阻塞会**直接卡住整个控制循环**（这是最致命的）。
          放独立线程里，它卡住最多是 FSM 显示不更新，不会影响走路。
        """
        while not self._stop:
            try:
                l1 = getattr(self, "l1", None)
                # ★ 2026-12-28：改走 refresh_fsm() 写缓存，Move() 不再读 FSM
                v = None
                if l1 is not None:
                    if hasattr(l1, "refresh_fsm"):
                        v = l1.refresh_fsm()
                    else:
                        v = l1.fsm()
                if v is not None:
                    self._fsm_cache = int(v)
                    self._fsm_live = True
            except Exception:  # noqa: BLE001
                pass
            time.sleep(0.5)

    def map_png(self):
        return self.gm.to_png_bytes()


class _HubGuard:
    """把 SensorHub 包成 SafetyShell 认识的 guard 接口。"""

    def __init__(self, hub: SensorHub):
        self.hub = hub
        self._front = 99.0

    def healthy(self):
        return self.hub.healthy()

    def stale_ms(self):
        return self.hub.age_ms()

    def front(self):
        # 前方走廊最近距离（机体系，|y|<0.42，已去地面）
        P, _, _ = self.hub.cloud_body()
        if len(P) == 0:
            return 99.0
        m = (P[:, 0] > 0.15) & (P[:, 0] < 2.0) & (np.abs(P[:, 1]) < 0.42)
        if not m.any():
            return 99.0
        self._front = float(P[m][:, 0].min())
        return self._front