# -*- coding: utf-8 -*-
"""LidarNav —— 独立桌面软件（PySide6），接待 + 自主寻路 合一

★ 2026-12-28 整合：接待（找人 → 待触发 → 引导）与激光雷达寻路合并到同一个
  独立桌面程序（用户拍板「合成一个独立软件，而不是网页」）。
  界面双模式（用户拍板「精简模式 + 详细参数模式」）：
    · 精简模式（默认）：自动化、智能化展示，只留核心按钮，状态自动诊断/引导
    · 详细参数模式：全部参数 + 自定义剧本/站点 + 说明文字用悬浮 tooltip 隐藏

左侧面板 + 中间 3D 点阵（首版 LiDAR Studio 观感）+ 右侧 2D 栅格地图：
  · 左键单击 2D 地图 = 设目标点（自动规划 + 自主避障走过去）
  · 左键拖拽 2D 地图 = 画一条路线，松手后逐段规划、依次经过
  · 右键平移、滚轮缩放、双击复位

底线：**绝不 Damp**。停止/暂停/关窗只发 StopMove（速度 0），不发模式指令。
安全锁只保留 5 条：绝不 Damp / 急停 / 看门狗 / 断流停 / 硬限速；其余只告警。
"""
from __future__ import annotations

import json
import math
import os
import sys
import threading
import time

import numpy as np
from PySide6 import QtCore, QtGui, QtWidgets

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
# ★ 根目录也要在 sys.path：接待导演/剧本在根目录 nav/，时迁桥在 helpers/。
#   `启动接待软件.bat` 会 pushd 到 lidar_nav 再跑 main.py，此时 sys.path[0]
#   只有 lidar_nav → `from nav.reception import ...` 静默失败（只是往日志写一行
#   ⚠），接待导演直接不可用。故显式把项目根加进来（排在 HERE 之后）。
ROOT = os.path.dirname(HERE)
if os.path.isdir(os.path.join(ROOT, "nav")) and ROOT not in sys.path:
    sys.path.insert(1, ROOT)

from core.runner import (INFLATE, MAP_RES, MAP_SIZE, REAL_V_START,  # noqa: E402
                         REAL_W_START, V_HW_MAX, W_HW_MAX, NavRunner)
from core.speed import SPEED_V_MAX, SPEED_W_MAX, SPEED_V_START, SPEED_W_START  # noqa: E402
from core.sim import SimBackend  # noqa: E402
from core.reception import (DEFAULT_STATIONS, PHASE_ORDER, PHASE_SCRIPTS,  # noqa: E402
                            PersonFinder, ReceptionIo, ReceptionSession)
from core import scene_store as SS  # noqa: E402
from core import applog  # noqa: E402
from core import depth_guard as DG  # noqa: E402
from core.gridmap import GridMap  # noqa: E402
from ui.view2d import MapView2D  # noqa: E402
from ui.view3d import View3D  # noqa: E402

BG_QSS = """
QMainWindow, QWidget { background: #0b1116; color: #cfe3ea; }
QToolBar { background: #0e171e; border: 0; spacing: 6px; padding: 4px 6px; }
QToolButton { background: #14222b; color: #d8eef4; border: 1px solid #1f3a44;
              border-radius: 4px; padding: 5px 10px; }
QToolButton:hover { background: #1b303c; }
QToolButton:checked { background: #1d4a4a; border-color: #2ee6c5; }
QToolButton:disabled { color: #5a6a72; border-color: #1a2a32; }
QLabel { color: #9fc0cc; }
QStatusBar { background: #0e171e; color: #a7c6d2; }
QSlider::groove:horizontal { height: 4px; background: #1c2e38; border-radius: 2px; }
QSlider::handle:horizontal { width: 12px; margin: -5px 0; border-radius: 6px;
                             background: #2ee6c5; }
QPlainTextEdit, QTextEdit { background: #0a1015; color: #9fc0cc; border: 1px solid #1a2a32;
                            border-radius: 4px; }
QGroupBox { border: 1px solid #1a2a32; border-radius: 6px;
            margin-top: 10px; padding-top: 8px; color: #2ee6c5; }
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; }
QScrollArea { border: 0; }
"""

BTN_BIG = """
QToolButton { font-size: 15px; font-weight: 600; padding: 10px 12px;
              border-radius: 8px; background: #14222b; color: #d8eef4;
              border: 1px solid #1f3a44; }
QToolButton:hover { background: #1b303c; }
QToolButton:disabled { color: #4a5a62; }
"""


class MainWindow(QtWidgets.QMainWindow):
    sig_sim_ready = QtCore.Signal(object, object)
    sig_real_ready = QtCore.Signal(object, str)
    sig_bg_ready = QtCore.Signal(object, int)
    sig_mode_done = QtCore.Signal(bool, str)

    def __init__(self):
        super().__init__()
        self.setWindowTitle("LidarNav · G1 激光雷达自主寻路 + 校园接待（独立桌面版）")
        self.resize(1500, 900)
        self.setStyleSheet(BG_QSS)

        self.runner: NavRunner | None = None
        self.backend = None
        self.is_sim = False
        self._started = False
        self._last_cloud_ver = -1
        self._last_cloud_t = 0.0
        self._last_plan_ver = -1
        self._last_state_txt = ""
        self._last_state = ""
        self._connecting = False
        self._bg_busy = False
        self._bg_ver = -1
        # ★ 2026-12-28：「进入走跑模式」+「开始走路确认」
        self._walk_armed = False        # 真机：人已确认可以真走
        self._bringup_busy = False
        self._last_fsm = None
        self._last_fsm_txt = ""
        self._mode_prompted = False     # 连真机后是否已弹过「自动进入走跑模式」确认框
        self._prompt_after_estop = False  # 急停解除后首次弹框用「默认否」文案
        self._last_state_prev = ""      # 上一次 FSM 状态（给状态提示变化用）

        # ---- 接待 ----
        self.io: ReceptionIo | None = None
        self.finder: PersonFinder | None = None
        self.session: ReceptionSession | None = None
        self._estop = False
        self._mode = "compact"       # compact / detailed
        self._log_lines = []

        # ★ 2026-12-30：运行日志落盘（logs/app_*.log + latest.log + telemetry_*.log）
        #   此前只有界面日志框，关窗即丢。现在启动即建文件，界面每条日志同步写盘，
        #   每 0.5 s 写一行结构化遥测；未捕获异常进 crash 日志。
        try:
            self._log_dir = applog.init(ROOT)
            applog.install_hooks()
        except Exception:
            self._log_dir = None
        self._last_tele_t = 0.0
        self._tele_cols = ["t", "iso", "state", "x", "y", "yaw_deg",
                           "v_cmd", "w_cmd", "vx", "vy", "wz",
                           "fsm", "stream_ok", "stream_lost_n", "clear",
                           "avoid", "v_max", "w_max"]
        self._tele_logged = False

        # ★ 2026-12-30：头部深度相机避障（#15）+ 摄像头辅助显示（#13）
        self.depth_guard = None       # core.depth_guard.DepthGuard（全局只建一个）
        self.depth_cam = None         # DepthCam / HttpDepthCam（读帧线程）
        self._depth_on = False        # 用户是否打开「深度避障」
        self._depth_prev_t = 0.0      # 深度预览节流
        self._cam_busy = False        # 摄像头取帧中（防重入）
        self._cam_fail_n = 0
        self._cam_prev_t = 0.0
        self._cam_url_idx = 0

        self._build_ui()
        if self._log_dir:
            self._add_log(f"运行日志已写入：{self._log_dir}（app_*.log / latest.log / telemetry_*.log）")
        self.sig_sim_ready.connect(self._sim_ready)
        self.sig_real_ready.connect(self._real_ready)
        self.sig_bg_ready.connect(self._on_bg_ready, QtCore.Qt.QueuedConnection)
        self.sig_mode_done.connect(self._on_mode_done, QtCore.Qt.QueuedConnection)
        self._timer = QtCore.QTimer(self)
        self._timer.setInterval(100)
        self._timer.timeout.connect(self._refresh)
        self._timer.start()
        self._apply_mode()

    # ============================================================ 界面
    def _btn(self, text, tip="", checkable=False, slot=None, big=False):
        b = QtWidgets.QToolButton()
        b.setText(text)
        b.setToolTip(tip)
        b.setCheckable(checkable)
        b.setSizePolicy(QtWidgets.QSizePolicy.Expanding,
                        QtWidgets.QSizePolicy.Fixed)
        if big:
            b.setStyleSheet(BTN_BIG)
        if slot is not None:
            b.clicked.connect(slot)
        return b

    def _build_ui(self):
        # ---- 顶部工具栏 ----
        tb = QtWidgets.QToolBar("主工具栏")
        tb.setMovable(False)
        tb.setIconSize(QtCore.QSize(16, 16))
        self.addToolBar(tb)

        self.btn_mode = self._btn(
            "切换到详细参数", "精简模式：只看状态与三个按钮；详细模式：全部参数、"
                         "剧本、站点、音量、大模型/小票（说明见各控件悬浮提示）",
            slot=self._toggle_mode)
        tb.addWidget(self.btn_mode)
        tb.addSeparator()

        self.btn_real = self._btn(
            "连接真机", "雷达直连（UDP 56301）+ DDS 里程计 + LocoClient\n"
                       "只建连，不改变机器人模式，不读 FSM，不发 Damp",
            slot=self._on_real)
        tb.addWidget(self.btn_real)
        self.btn_sim = self._btn(
            "载入仿真", "用历史点云房间离线仿真（不连机器人）", slot=self._start_sim)
        tb.addWidget(self.btn_sim)
        self.btn_fit = self._btn("适配地图", "2D 地图缩放到已探索区域", slot=self._fit_map)
        tb.addWidget(self.btn_fit)
        self.btn_clear = self._btn(
            "清空点阵", "一键清掉历史点阵与历史障碍（3D 点云 + 2D 地图 + 当前规划）。\n"
                      "清完用实时雷达帧重新长地图（约 1~2 s 补回真正的墙）。\n"
                      "注意：平时的「人走开留下的虚假点」已由置信衰减自动清掉，"
                      "这个按钮是手动兜底（比如地图已经积累了很多脏点）",
            slot=self._on_clear_cloud)
        tb.addWidget(self.btn_clear)
        self.btn_view = self._btn("复位视角", "3D 与 2D 视图都复位", slot=self._reset_view)
        tb.addWidget(self.btn_view)
        tb.addSeparator()

        # ★ 2026-12-28：真机「进入走跑模式」+「走路确认」
        #   · 进入走跑：自动走 1(Damp)→4(StandUp)→200(Start/平衡)→[501]，
        #     每步轮询 FSM 确认；直立且腿承重时拒绝 Damp；702 只提示断电。
        #   · 走路确认：人点了才允许真机发速度（点目标/画线/开始找人前必须已确认）。
        self.btn_walk = self._btn(
            "进入走跑模式",
            "让机器人自动进入准备/走跑模式：\n"
            "  0/1/2(腿未承重) → Damp(1) → StandUp(4) → Start(200) → [Walk(501)]\n"
            "每步都读 FSM 确认；读不到 FSM/姿态不动；直立且膝力矩≥1 拒绝 Damp（不卸力）。\n"
            "已在可走态（200/501/801/802）则不动。",
            slot=self._on_walk_mode)
        tb.addWidget(self.btn_walk)
        self.btn_arm = self._btn(
            "走路确认",
            "★ 开始走路前的人工确认：勾上=允许真机发速度。\n"
            "勾选时会核对：FSM 在可走态(200/501/801/802)、本体状态新鲜、电量≥12%。\n"
            "停止/急停后自动取消，需要重新确认。",
            checkable=True, slot=self._on_arm_walk)
        tb.addWidget(self.btn_arm)
        # 注：暂停/继续按钮只放在精简页（重复对象名会互相覆盖）
        tb.addSeparator()

        self.btn_estop = self._btn(
            "急停", "安全锁②：立刻 StopMove 并锁死全部速度指令，必须点解除才能再动",
            slot=self._on_estop)
        self.btn_estop.setStyleSheet(
            "QToolButton{background:#3a1414;border:1px solid #a33;"
            "color:#ff9a9a;padding:5px 12px;border-radius:4px;font-weight:600;}")
        tb.addWidget(self.btn_estop)
        self.btn_estop_rel = self._btn(
            "解除急停", "安全锁②：解除急停锁定", slot=self._on_estop_release)
        tb.addWidget(self.btn_estop_rel)
        tb.addSeparator()

        # ★ 2026-12-30：日志目录（运行日志/遥测/崩溃日志落盘在 <项目根>/logs/）
        self.btn_logs = self._btn(
            "日志目录",
            "打开运行日志文件夹（<项目根>/logs/）\n"
            "  app_日期_时间.log   每次运行完整日志\n"
            "  latest.log          最近一次运行（方便直接发人）\n"
            "  telemetry_日期.log  遥测 CSV：时间/状态/位姿/指令速度/实测速度/FSM\n"
            "  crash_日期.log      未捕获异常堆栈\n"
            "点开按修改时间排好的资源管理器，最新文件在最上面",
            slot=self._on_open_logs)
        tb.addWidget(self.btn_logs)
        tb.addSeparator()

        # ---- 中央：QTabWidget（「导航 / 接待」+「场景与路线」独立选项卡）----
        self.tabs = QtWidgets.QTabWidget()
        self.tabs.setDocumentMode(True)
        split = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        self.split = split

        self.left = QtWidgets.QWidget()
        self.left.setMinimumWidth(300)
        self.left.setMaximumWidth(430)
        lv = QtWidgets.QVBoxLayout(self.left)
        lv.setContentsMargins(8, 8, 8, 8)
        lv.setSpacing(6)

        self.stack = QtWidgets.QStackedWidget()
        self.stack.addWidget(self._build_compact_page())
        self.stack.addWidget(self._build_detailed_page())
        lv.addWidget(self.stack, 1)

        lv.addWidget(QtWidgets.QLabel("日志"))
        self.log_box = QtWidgets.QPlainTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMaximumHeight(150)
        self.log_box.setStyleSheet("font-size:11px;")
        lv.addWidget(self.log_box)
        split.addWidget(self.left)

        self.view3d = View3D()
        self.view2d = MapView2D()
        self.view2d.goalClicked.connect(self._on_goal)
        self.view2d.routeDrawn.connect(self._on_route)
        split.addWidget(self.view3d)
        split.addWidget(self.view2d)
        split.setStretchFactor(0, 0)
        split.setStretchFactor(1, 3)
        split.setStretchFactor(2, 2)
        split.setSizes([360, 900, 600])
        self.tabs.addTab(split, " 导航 / 接待 ")
        self.tabs.addTab(self._build_scene_page(), " 场景与路线 ")
        self.setCentralWidget(self.tabs)

        self.lb_hint = QtWidgets.QLabel(
            "  先在工具栏「连接真机」或「载入仿真」→ 点「开始找人」/ 在 2D 地图左键点目标")
        self.lb_hint.setStyleSheet("color:#6f93a1; padding:3px 8px;")
        self.statusBar().addPermanentWidget(self.lb_hint, 1)
        self.lb_state = QtWidgets.QLabel("未连接")
        self.lb_state.setStyleSheet("color:#2ee6c5; padding:3px 8px;")
        self.statusBar().addPermanentWidget(self.lb_state)

    # ---------------- 精简模式页 ----------------
    def _build_compact_page(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(8)

        self.c_phase = QtWidgets.QLabel("待机")
        self.c_phase.setAlignment(QtCore.Qt.AlignCenter)
        self.c_phase.setStyleSheet(
            "font-size:26px; font-weight:700; color:#2ee6c5; padding:14px 6px;"
            "background:#0e171e; border:1px solid #1f3a44; border-radius:8px;")
        self.c_phase.setToolTip("当前接待阶段：待机 / 找人 / 已找到人 / 引导中")
        v.addWidget(self.c_phase)

        self.c_guide = QtWidgets.QLabel(
            "① 点「连接真机」或「载入仿真」\n"
            "② 真机：点工具栏「进入走跑模式」（自动 1→4→200→[501]）\n"
            "③ 真机：勾上「走路确认」后才允许真走\n"
            "④ 点「开始找人」，或直接在 2D 地图点目标 / 画路线")
        self.c_guide.setWordWrap(True)
        self.c_guide.setStyleSheet(
            "color:#9fc0cc; font-size:12px; padding:8px; background:#0e171e;"
            "border:1px solid #1a2a32; border-radius:6px;")
        v.addWidget(self.c_guide)

        self.c_warn = QtWidgets.QLabel("")
        self.c_warn.setWordWrap(True)
        self.c_warn.setStyleSheet("color:#f0c674; font-size:12px; padding:4px;")
        v.addWidget(self.c_warn)

        # ★ 2026-12-28：真机模式/走路确认一栏（精简模式也能看到当前 FSM 与能不能走）
        self.c_mode = QtWidgets.QLabel("真机未连接")
        self.c_mode.setWordWrap(True)
        self.c_mode.setStyleSheet(
            "color:#cfe3ea; font-size:12px; padding:8px; background:#0e171e;"
            "border:1px solid #1a2a32; border-radius:6px;")
        self.c_mode.setToolTip(
            "真机状态：FSM / 倾角 / 膝力矩 / 电量 / 走路确认。\n"
            "「进入走跑模式」会自动完成 1→4→200→[501]；「走路确认」是开始走前的人工确认。")
        v.addWidget(self.c_mode)

        grid = QtWidgets.QGridLayout()
        grid.setSpacing(6)
        self.btn_search = self._btn(
            "开始找人", "进入找人态：雷达 5 m 内绕圈找人；找到后有语音+挥手，"
                      "随后**停住**等人按「开始接待」", slot=self._rec_start_search, big=True)
        self.btn_begin = self._btn(
            "开始接待", "仅「已找到人」时可用：带到站台（内部自动导航+避障）",
            slot=self._rec_begin, big=True)
        self.btn_abort = self._btn(
            "中止", "中止当前接待/找人，只发 StopMove", slot=self._rec_abort, big=True)
        self.btn_stop2 = self._btn(
            "停止", "清掉目标、发 StopMove（绝不 Damp）", slot=self._stop, big=True)
        self.btn_pause2 = self._btn(
            "暂停/继续", "暂停：只发 StopMove、保留当前计划与走路确认；再点继续走",
            slot=self._on_pause, big=True)
        self.btn_pause2.setEnabled(False)
        grid.addWidget(self.btn_search, 0, 0)
        grid.addWidget(self.btn_begin, 0, 1)
        grid.addWidget(self.btn_abort, 1, 0)
        grid.addWidget(self.btn_stop2, 1, 1)
        grid.addWidget(self.btn_pause2, 2, 0, 1, 2)
        v.addLayout(grid)

        # ★ 2026-12-30：头部深度避障（精简模式也放一行状态，一眼能看到「前方有没有坑/台阶」）
        self.c_depth = QtWidgets.QLabel("深度避障：未开启")
        self.c_depth.setWordWrap(True)
        self.c_depth.setStyleSheet(
            "color:#cfe3ea; font-size:12px; padding:6px 8px; background:#0e171e;"
            "border:1px solid #1a2a32; border-radius:6px;")
        self.c_depth.setToolTip(
            "头部 D435i 深度相机避障（勾「深度避障」开启）：\n"
            "  · 前方坑/下降（地面消失/更低）→ 停\n"
            "  · 前方台阶/门槛/栏杆（高出地面 >9cm）→ 停\n"
            "  · 正前方 <0.45m 有障碍 → 停\n"
            "  · 深度图几乎无有效点/帧过期（看不见）→ 停\n"
            "危险解除后需人工点「暂停/继续」才续走；绝不 Damp。")
        v.addWidget(self.c_depth)

        self.c_kv = QtWidgets.QLabel("")
        # ★ 2026-12-30 #14：可选「后退 / 左移 / 右移」（按住才动，松开立刻停；走限幅器+速度总闸）
        self.btn_jog_back = self._btn("◀ 后退", "按住后退（最多 0.15 m/s，松开停）· 走速度总闸/走路确认",
                                      slot=None)
        self.btn_jog_left = self._btn("左移 ↖", "按住左移（横移，最多 0.12 m/s，松开停）", slot=None)
        self.btn_jog_right = self._btn("右移 ↗", "按住右移（横移，最多 0.12 m/s，松开停）", slot=None)
        for _b, _k in ((self.btn_jog_back, "back"), (self.btn_jog_left, "left"),
                       (self.btn_jog_right, "right")):
            _b.pressed.connect(lambda k=_k: self._on_jog(k, True))
            _b.released.connect(lambda k=_k: self._on_jog(k, False))
        self.c_kv.setWordWrap(True)
        self.c_kv.setStyleSheet(
            "color:#9fc0cc; font-size:12px; padding:8px; background:#0e171e;"
            "border:1px solid #1a2a32; border-radius:6px;")
        self.c_kv.setToolTip("实时状态摘要（位姿 / 速度 / 雷达 / 里程计 / 访客）")
        v.addWidget(self.c_kv)

        # #14 可选后退/平移：一行三个「按住才动」按钮（精简模式也有，方便现场挪车）
        jrow = QtWidgets.QHBoxLayout()
        jrow.setSpacing(6)
        for _b in (self.btn_jog_back, self.btn_jog_left, self.btn_jog_right):
            jrow.addWidget(_b)
        v.addLayout(jrow)

        self.btn_toggle2 = self._btn("显示详细参数 →", "展开全部参数、剧本与站点",
                                     slot=self._toggle_mode)
        v.addWidget(self.btn_toggle2)
        v.addStretch(1)
        w.setLayout(v)
        return w

    # ---------------- 详细参数页 ----------------
    def _build_detailed_page(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        v.setContentsMargins(0, 0, 0, 0)
        v.setSpacing(6)

        # 限速
        g = QtWidgets.QGroupBox("限速（单一真源 speed.py）")
        gl = QtWidgets.QVBoxLayout(g)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("v"))
        self.sl_v = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.sl_v.setRange(5, int(V_HW_MAX * 100))
        self.sl_v.setValue(int(round(SPEED_V_START * 100)))
        self.sl_v.setToolTip(
            f"线速度上限（m/s）。单一真源 SPEED_V_START={SPEED_V_START}，"
            f"允许上限 SPEED_V_MAX={SPEED_V_MAX}（官方 Move 允许 1.0，这里收紧）")
        self.sl_v.valueChanged.connect(self._on_vmax)
        row.addWidget(self.sl_v, 1)
        self.lb_v = QtWidgets.QLabel(f"{SPEED_V_START:.2f}")
        self.lb_v.setFixedWidth(46)
        row.addWidget(self.lb_v)
        gl.addLayout(row)

        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("w"))
        self.sl_w = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.sl_w.setRange(10, int(W_HW_MAX * 100))
        self.sl_w.setValue(int(round(SPEED_W_START * 100)))
        self.sl_w.setToolTip(
            f"角速度上限（rad/s）。SPEED_W_START={SPEED_W_START}，"
            f"官方 Move 的 vyaw 硬上限 0.5")
        self.sl_w.valueChanged.connect(self._on_wmax)
        row.addWidget(self.sl_w, 1)
        self.lb_w = QtWidgets.QLabel(f"{SPEED_W_START:.2f}")
        self.lb_w.setFixedWidth(46)
        row.addWidget(self.lb_w)
        gl.addLayout(row)
        v.addWidget(g)

        # 寻路参数
        g2 = QtWidgets.QGroupBox("寻路 / 传感器参数")
        f = QtWidgets.QFormLayout(g2)
        f.setLabelAlignment(QtCore.Qt.AlignRight)
        self.sp_zlo = QtWidgets.QDoubleSpinBox()
        self.sp_zlo.setRange(-1.5, 0.5)
        self.sp_zlo.setSingleStep(0.05)
        self.sp_zlo.setValue(-0.55)
        self.sp_zlo.setToolTip("建图/避障用点云的高度带下沿（米，机体基座系）。"
                               "地面通常低于此值被丢弃")
        self.sp_zhi = QtWidgets.QDoubleSpinBox()
        self.sp_zhi.setRange(0.3, 2.5)
        self.sp_zhi.setSingleStep(0.05)
        self.sp_zhi.setValue(0.95)
        self.sp_zhi.setToolTip("高度带上沿：吊架/天花板高于此值被丢弃")
        f.addRow("高度带 下沿", self.sp_zlo)
        f.addRow("高度带 上沿", self.sp_zhi)
        self.sp_inflate = QtWidgets.QDoubleSpinBox()
        self.sp_inflate.setRange(0.0, 1.0)
        self.sp_inflate.setSingleStep(0.02)
        self.sp_inflate.setValue(INFLATE)
        self.sp_inflate.setToolTip("栅格膨胀半径（米）：障碍周围这么多格子视为不可走")
        f.addRow("膨胀半径", self.sp_inflate)
        self.sp_arrive = QtWidgets.QDoubleSpinBox()
        self.sp_arrive.setRange(0.05, 1.0)
        self.sp_arrive.setSingleStep(0.05)
        self.sp_arrive.setValue(0.20)
        self.sp_arrive.setToolTip("到点判定容差（米）：离段终点小于它就算到达")
        f.addRow("到点容差", self.sp_arrive)
        self.btn_apply_param = self._btn("应用到正在运行的导航", "立即生效",
                                        slot=self._apply_params)
        f.addRow(self.btn_apply_param)
        v.addWidget(g2)

        # ★ 2026-12-30：头部深度相机避障（坑 / 台阶 / 贴脸 / 盲区）
        gd = QtWidgets.QGroupBox("头部深度避障（D435i · 别掉坑/别硬越障）")
        lg = QtWidgets.QVBoxLayout(gd)
        r_d0 = QtWidgets.QHBoxLayout()
        self.btn_depth = self._btn(
            "深度避障：关", "开启/关闭头部深度相机避障。\n"
            "开启后每拍读深度图判断：坑（地面消失/更低）/ 台阶（高出>9cm）/ "
            "正前方障碍(<0.45m) / 看不见（无有效点/帧过期）→ 安全锁在速度总闸处 "
            "StopMove 并暂停（保留计划，不自动续走）。\n"
            "相机没接/打不开 → 按「看不见」处理（停）；想走就关掉开关。",
            checkable=True, slot=self._on_depth_toggle)
        r_d0.addWidget(self.btn_depth)
        self.btn_depth_src = self._btn(
            "深度来源…", "选择深度相机来源：\n"
            "  · 本机 D435i（pyrealsense2 直读，与 lite3_cam 互斥）\n"
            "  · HTTP 深度桥（机器人侧/另一进程把 z16 原始深度喂过来）\n"
            "  · 模拟测试源（把一张合成深度图当输入，仅验证算法/闸门）",
            slot=self._on_depth_source)
        r_d0.addWidget(self.btn_depth_src)
        lg.addLayout(r_d0)
        r_d1 = QtWidgets.QHBoxLayout()
        self.sp_dh = QtWidgets.QDoubleSpinBox()
        self.sp_dh.setRange(0.30, 1.20)
        self.sp_dh.setSingleStep(0.05)
        self.sp_dh.setValue(DG.DEFAULTS["cam_h"])
        self.sp_dh.setToolTip("相机光轴离地高度（米）。现场实测后改：太高/太低都会让地面估计"
                              "与坑/台阶的阈值偏移。")
        self.sp_dpitch = QtWidgets.QDoubleSpinBox()
        self.sp_dpitch.setRange(-10.0, 45.0)
        self.sp_dpitch.setSingleStep(1.0)
        self.sp_dpitch.setValue(DG.DEFAULTS["cam_pitch_deg"])
        self.sp_dpitch.setToolTip("相机向下俯仰角（度，正=朝下）。头部低垂时调大。")
        self.btn_depth_apply = self._btn("应用安装参数", "改写 DepthGuard 的 cam_h / cam_pitch_deg",
                                         slot=self._on_depth_apply)
        r_d1.addWidget(QtWidgets.QLabel("高"))
        r_d1.addWidget(self.sp_dh)
        r_d1.addWidget(QtWidgets.QLabel("俯"))
        r_d1.addWidget(self.sp_dpitch)
        r_d1.addWidget(self.btn_depth_apply)
        lg.addLayout(r_d1)
        self.lb_depth = QtWidgets.QLabel("深度：未开启")
        self.lb_depth.setWordWrap(True)
        self.lb_depth.setStyleSheet("color:#9fc0cc; font-size:11px;")
        lg.addWidget(self.lb_depth)
        v.addWidget(gd)

        # ★ 2026-12-30：摄像头辅助显示（#13）—— 只看不控
        gc = QtWidgets.QGroupBox("摄像头辅助显示（只看，不参与控制）")
        lc = QtWidgets.QVBoxLayout(gc)
        r_c0 = QtWidgets.QHBoxLayout()
        self.btn_cam = self._btn(
            "摄像头：停", "开/关摄像头画面（每 ~0.3 s 取一帧，不阻塞导航）。\n"
            "来源：5011 sensor_bridge /video/frame.jpg（前端彩色）；"
            "取不到时回退 192.168.123.164:8081/stream。\n"
            "另附深度伪彩预览（开了深度避障才有）。",
            checkable=True, slot=self._on_cam_toggle)
        r_c0.addWidget(self.btn_cam)
        self.btn_cam_src = self._btn("切换来源", "在「5011 /video/frame.jpg」与 "
                                    "「.164:8081/stream」之间切换", slot=self._on_cam_src)
        r_c0.addWidget(self.btn_cam_src)
        lc.addLayout(r_c0)
        r_c1 = QtWidgets.QHBoxLayout()
        self.lb_cam = QtWidgets.QLabel("摄像头未开")
        self.lb_cam.setAlignment(QtCore.Qt.AlignCenter)
        self.lb_cam.setMinimumSize(200, 112)
        self.lb_cam.setStyleSheet("background:#0a1015; color:#6f93a1; font-size:11px;"
                                  "border:1px solid #1a2a32;")
        r_c1.addWidget(self.lb_cam)
        self.lb_cam_depth = QtWidgets.QLabel("深度预览：—")
        self.lb_cam_depth.setAlignment(QtCore.Qt.AlignCenter)
        self.lb_cam_depth.setMinimumSize(200, 112)
        self.lb_cam_depth.setStyleSheet("background:#0a1015; color:#6f93a1; font-size:11px;"
                                        "border:1px solid #1a2a32;")
        r_c1.addWidget(self.lb_cam_depth)
        lc.addLayout(r_c1)
        v.addWidget(gc)

        # 剧本
        g3 = QtWidgets.QGroupBox("剧本 / 站点（JSON，可自定义）")
        l3 = QtWidgets.QVBoxLayout(g3)
        self.te_script = QtWidgets.QPlainTextEdit()
        self.te_script.setFont(QtGui.QFont("Consolas", 9))
        self.te_script.setPlaceholderText("站点与剧本 JSON …")
        self.te_script.setToolTip(
            "剧本 JSON：stations={名称:[x,y]}；script=[{do:goto/face/say/pose/"
            "wait/listen/search_guest/loop/stop/label …}]\n"
            "校验规则：goto 站点必须存在；search_guest 半径 ≤ 5.0 米（硬上限）；"
            "loop 必须在末尾且无 loop/stop 会告警")
        self.te_script.setPlainText(json.dumps(
            {"name": "自定义接待", "stations": {k: list(v) for k, v in DEFAULT_STATIONS.items()},
             "script": [
                 {"do": "goto", "station": "迎宾点"},
                 {"do": "face", "deg": 0},
                 {"do": "say", "text": "你好，我是时迁"},
                 {"do": "wait_guest", "timeout": 60},
                 {"do": "goto", "station": "展台A"},
                 {"do": "say", "text": "这里是展台"},
                 {"do": "stop"},
             ]}, ensure_ascii=False, indent=1))
        l3.addWidget(self.te_script)
        r3 = QtWidgets.QHBoxLayout()
        self.btn_load_script = self._btn("载入并校验", "校验剧本并把站点写入导航航点",
                                         slot=self._on_load_script)
        self.btn_run_script = self._btn("按剧本开跑", "从头跑这份自定义剧本",
                                        slot=self._on_run_script)
        self.btn_phase = self._btn("三段式（找人/待触发/引导）",
                                   "载入内置三段式状态机：不会一次跑完，"
                                   "找到人后停住等「开始接待」",
                                   slot=self._on_load_phase)
        r3.addWidget(self.btn_load_script)
        r3.addWidget(self.btn_run_script)
        l3.addLayout(r3)
        r3b = QtWidgets.QHBoxLayout()
        r3b.addWidget(self.btn_phase)
        l3.addLayout(r3b)
        v.addWidget(g3)

        # 语音 / 视觉 / 大模型
        g4 = QtWidgets.QGroupBox("语音 · 视觉 · 大模型")
        l4 = QtWidgets.QFormLayout(g4)
        self.sp_vol = QtWidgets.QSpinBox()
        self.sp_vol.setRange(0, 100)
        self.sp_vol.setValue(100)
        self.sp_vol.setToolTip("扬声器音量（0~100）。发送到时迁 sensor_bridge 5011 /volume")
        self.btn_vol = self._btn("设置音量", "下发到 5011 /volume", slot=self._on_volume)
        l4.addRow("音量", self.sp_vol)
        l4.addRow(self.btn_vol)
        self.le_issue = QtWidgets.QLineEdit()
        self.le_issue.setPlaceholderText("访客信息（交给大模型记忆并出小票）")
        self.le_issue.setToolTip("大模型记忆点 + 小票发放（时迁桥 ShiqianKit）")
        self.btn_issue = self._btn("出小票", "调用大模型记忆并打印小票", slot=self._on_issue)
        l4.addRow(self.le_issue, self.btn_issue)
        self.lb_kit = QtWidgets.QLabel("大模型/小票：未查询")
        self.lb_kit.setWordWrap(True)
        self.lb_kit.setToolTip("点击查询时迁桥健康状态（ollama 11434 / 小票 / 错误）")
        self.btn_kit = self._btn("查询大模型/小票状态", "", slot=self._on_kit)
        l4.addRow(self.lb_kit)
        l4.addRow(self.btn_kit)
        v.addWidget(g4)

        self.lb_detail = QtWidgets.QLabel("")
        self.lb_detail.setWordWrap(True)
        self.lb_detail.setStyleSheet("color:#8fb0bc; font-size:11px;")
        v.addWidget(self.lb_detail)
        self.btn_toggle3 = self._btn("← 收起为精简模式", "回到精简模式",
                                     slot=self._toggle_mode)
        v.addWidget(self.btn_toggle3)
        v.addStretch(1)
        w.setLayout(v)

        sc = QtWidgets.QScrollArea()
        sc.setWidgetResizable(True)
        sc.setWidget(w)
        sc.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        return sc

    # ---------------- 模式切换 ----------------
    def _toggle_mode(self):
        self._mode = "detailed" if self._mode == "compact" else "compact"
        self._apply_mode()

    def _apply_mode(self):
        if self._mode == "compact":
            self.stack.setCurrentIndex(0)
            self.btn_mode.setText("切换到详细参数")
        else:
            self.stack.setCurrentIndex(1)
            self.btn_mode.setText("切换到精简模式")

    # ============================================================ 启动/连接
    def _ensure_runner(self, backend, sim):
        if self.runner is not None:
            self.runner.shutdown()
        self.backend = backend
        self.is_sim = bool(sim)
        self.runner = NavRunner(backend, sim=sim)
        # ★ 2026-12-30：换后端/重载仿真后，把深度避障重新挂到新 runner 上（开关状态保留）
        if self._depth_on:
            self.runner.set_depth_guard(self._ensure_depth_guard(), on=True)
        self.runner.set_vmax(self.sl_v.value() / 100.0)
        self.runner.set_wmax(self.sl_w.value() / 100.0)
        self.runner.arrive_tol = float(self.sp_arrive.value())
        self.runner.waypoints = {}
        self.view2d.set_map(self.runner.gm)
        self.view2d.set_path([])
        self.view2d.set_route([])
        self._last_cloud_ver = -1
        self._last_plan_ver = -1
        self._last_state_txt = ""
        self.view3d.reset_view((0, 0, 0))
        self.view3d.set_path([])
        self.view3d.set_route([])
        self.runner.start()
        self._started = True

        # 接待会话（点云来源接到 NavRunner；语音/小票仍走时迁桥）
        self.io = ReceptionIo(cloud_provider=self._cloud_provider)
        self.finder = PersonFinder(self._cloud_provider)
        self.io.finder = self.finder
        self.session = ReceptionSession(nav=self.runner, io=self.io,
                                        log=self._add_log, dry=False)
        self._add_log("接待会话已就绪（雷达找人/语音/小票）")

    def _cloud_provider(self):
        """给寻人器的机体系点云：直接来自 NavRunner 当前帧（不抢 56301）。"""
        r = self.runner
        if r is None:
            return None
        try:
            if r.sim:
                return r.backend.cloud_body()
            return r.backend.cloud_body(voxel=0.04, max_points=40000)
        except Exception:
            return None

    def _start_sim(self):
        cloud = os.path.join(HERE, "demo", "scene_lab.json")
        if not os.path.exists(cloud):
            QtWidgets.QMessageBox.warning(self, "缺文件", f"找不到历史点云：\n{cloud}")
            return
        self.lb_state.setText("仿真加载中…")
        QtWidgets.QApplication.processEvents()

        def work():
            try:
                b = SimBackend(cloud)
                err = None
            except Exception as e:  # noqa: BLE001
                b, err = None, f"{type(e).__name__}: {e}"
            self.sig_sim_ready.emit(b, err)

        threading.Thread(target=work, daemon=True).start()

    @QtCore.Slot(object, object)
    def _sim_ready(self, b, err):
        if b is None:
            QtWidgets.QMessageBox.critical(self, "仿真失败", str(err))
            self.lb_state.setText("仿真失败")
            return
        self._ensure_runner(b, sim=True)
        self._walk_armed = True
        self.btn_arm.setChecked(False)
        self.btn_arm.setEnabled(False)
        self.btn_walk.setEnabled(False)
        self.btn_sim.setText("重新载入仿真")
        self._last_fsm = None
        self._last_fsm_txt = ""
        self.lb_state.setText("仿真中 · 等待目标")
        self._refresh()
        QtCore.QTimer.singleShot(1200, self._fit_map)

    def _on_real(self):
        if self._connecting:
            return
        if self.runner is not None and not self.is_sim:
            ans = QtWidgets.QMessageBox.question(
                self, "已连真机", "当前已连着真机。要断开吗？\n（断开只发 StopMove，绝不 Damp）")
            if ans == QtWidgets.QMessageBox.Yes:
                self._stop()
                if self.session is not None:
                    self.session.close()
                    self.session = None
                if self.runner is not None:
                    self.runner.shutdown()
                if self.backend is not None and hasattr(self.backend, "close"):
                    try:
                        self.backend.close()
                    except Exception:
                        pass
                self.runner = None
                self.backend = None
                self._started = False
                self.lb_state.setText("未连接")
            return
        ip = QtWidgets.QInputDialog.getText(
            self, "连接真机", "机器人 / 雷达 IP：", text="192.168.123.120")
        if not ip or not ip[0].strip():
            return
        lidar_ip = ip[0].strip()
        self._connecting = True
        self.lb_state.setText("正在连接真机…")
        QtWidgets.QApplication.processEvents()

        def work():
            from core.real import RealBackend
            b = None
            err = ""
            try:
                b = RealBackend(lidar_ip=lidar_ip)
                ok, msg = b.start_lidar()
                if not ok:
                    err = msg
                if ok:
                    b.start_odom()
                    b.start_loco()
            except Exception as e:  # noqa: BLE001
                err = f"{type(e).__name__}: {e}"
            self.sig_real_ready.emit(b, err)

        threading.Thread(target=work, daemon=True).start()

    @QtCore.Slot(object, str)
    def _real_ready(self, b, err):
        self._connecting = False
        if b is None:
            QtWidgets.QMessageBox.critical(
                self, "连接失败", f"雷达/真机没连上：\n{err}\n\n"
                "检查：\n· 电脑网卡是否 192.168.123.x\n· 机器人是否上电、雷达到线\n"
                "· 别同时开 lidar_studio/sensor_bridge（56301 独占）")
            self.lb_state.setText("连接失败")
            return
        self._set_speed_sliders(REAL_V_START, REAL_W_START)
        self._ensure_runner(b, sim=False)
        self._walk_armed = False
        self._mode_prompted = False
        self._prompt_after_estop = False
        self._sync_send_ok()
        self.btn_arm.setEnabled(True)
        self.btn_arm.setChecked(False)
        self.btn_walk.setEnabled(True)
        self.btn_arm.setText("走路确认")
        st = b.status()
        ok_l = "雷达无帧" if st.get("stale", True) else f"雷达{st.get('pt_rate', 0)}点/s"
        extra = "，".join(x for x in [st.get("err") or "", st.get("odom_err") or ""] if x)
        self.lb_state.setText(f"真机已连接 · {ok_l}" + (f" · {extra}" if extra else ""))
        self.btn_sim.setText("载入仿真")
        self.view2d.set_robot(0.0, 0.0, 0.0)
        # ★ 2026-12-30：把连接时读到的后端自检信息写进日志（先落盘，便于复盘）
        try:
            if applog.enabled():
                applog.log(
                    f"[真机已连接] lidar={ok_l} 帧龄={st.get('frame_age_ms')}ms "
                    f"里程计龄={st.get('pose_age_ms')}ms fsm={st.get('fsm')}"
                    f"({st.get('fsm_name', '—')}) 电量={st.get('soc')}% "
                    f"点/s={st.get('pt_rate')} err={st.get('err')!r} odom_err={st.get('odom_err')!r}",
                    "EVENT")
        except Exception:
            pass

    # ============================================================ 真机模式 / 走路确认
    def _real_status(self):
        """真机后端状态 dict 或 None（仿真/未连接返回 None）。"""
        if self.runner is None or self.is_sim:
            return None
        b = self.backend
        if b is None or not hasattr(b, "status"):
            return None
        try:
            return b.status()
        except Exception:
            return None

    def _on_walk_mode(self):
        """进入准备/走跑模式：0/1/2 → 1 → 4 → 200 → [501]，每步轮询 FSM 确认。"""
        if self.runner is None or self.is_sim:
            self._add_log("「进入走跑模式」只对真机有效（仿真无需模式切换）")
            return
        b = self.backend
        if b is None or not hasattr(b, "bringup_to_walk"):
            self._add_log("当前后端不支持模式切换")
            return
        if self._bringup_busy:
            return
        if self._estop:
            self._add_log("⛔ 急停中：先解除急停再切模式")
            return
        st = self._real_status() or {}
        cur = st.get("fsm")
        if cur in (200, 501, 801, 802):
            self._add_log(f"已在可走态 FSM={cur}（{st.get('fsm_name', '?')}），无需切换")
            self._refresh()
            return
        self._bringup_busy = True
        self.btn_walk.setEnabled(False)
        self.btn_walk.setText("切换中…")
        self._add_log(f"进入走跑模式：当前 FSM={cur}（{st.get('fsm_name', '?')}）"
                      f" 倾角 {st.get('tilt_deg')}° 膝tau {st.get('knee_tau')} 电量 {st.get('soc')}%")

        def work():
            ok, msg = False, "异常"
            try:
                ok, msg = b.bringup_to_walk()
            except Exception as e:  # noqa: BLE001
                msg = f"异常：{type(e).__name__}: {e}"
            self.sig_mode_done.emit(bool(ok), str(msg))

        threading.Thread(target=work, daemon=True).start()

    @QtCore.Slot(bool, str)
    def _on_mode_done(self, ok, msg):
        self._bringup_busy = False
        self.btn_walk.setEnabled(True)
        self.btn_walk.setText("进入走跑模式")
        self._add_log(("✓ " if ok else "✗ ") + msg)
        st = self._real_status() or {}
        if ok:
            self.lb_state.setText(f"已就绪 FSM={st.get('fsm')}（{st.get('fsm_name', '?')}）"
                                  " · 勾「走路确认」后可点目标/画线")
        else:
            self.lb_state.setText(f"模式切换未完成：{msg}")
        self._refresh()

    def _on_arm_walk(self, checked):
        """「走路确认」：勾上=允许真机发速度；勾选时核对 FSM/姿态/电量。"""
        if self.is_sim or self.runner is None:
            self._walk_armed = False
            self.btn_arm.setChecked(False)
            self.lb_state.setText("仿真无需走路确认")
            return
        if checked and self._estop:
            # 急停中一律不允许确认（否则 armed=True 而按钮未勾 → 状态不一致）
            self._walk_armed = False
            try:
                self.btn_arm.setChecked(False)
            except Exception:
                pass
            self._add_log("✗ 急停中：先点「解除急停」再勾「走路确认」")
            self.lb_state.setText("急停中：先解除急停")
            return
        if not checked:
            self._walk_armed = False
            self._sync_send_ok()
            if self.runner is not None:
                self.runner.clear_plan()
                self.runner.clear_manual()
                try:
                    self.runner.backend.stop()
                except Exception:
                    pass
            self.lb_state.setText("走路确认已取消（只发 StopMove，绝不 Damp）")
            self._refresh()
            return
        st = self._real_status() or {}
        why = ""
        fsm = st.get("fsm")
        if fsm is None:
            why = "读不到 FSM（先点「进入走跑模式」或检查运控服务）"
        elif fsm not in (200, 501, 801, 802):
            why = f"FSM={fsm}（{st.get('fsm_name', '?')}）不是可走态 → 先点「进入走跑模式」"
        elif st.get("low_age_ms") is None or (st.get("low_age_ms") or 0) > 1500:
            why = "本体状态 rt/lowstate 过期，读不到姿态"
        elif (st.get("tilt_deg") or 0) > 18:
            why = f"倾角 {st.get('tilt_deg')}° > 18°，姿态不对"
        elif st.get("soc") is not None and st.get("soc") < 12:
            why = f"电量仅 {st.get('soc')}% < 12%"
        if why:
            self._walk_armed = False
            self._sync_send_ok()
            self.btn_arm.setChecked(False)
            self._add_log(f"✗ 不能确认走路：{why}")
            self.lb_state.setText(f"不能确认走路：{why}")
            return
        self._walk_armed = True
        self._sync_send_ok()
        self._add_log(f"✓ 已确认走路：FSM={fsm}（{st.get('fsm_name', '?')}）"
                      f" 倾角 {st.get('tilt_deg')}° 膝tau {st.get('knee_tau')} 电量 {st.get('soc')}%"
                      " → 现在点目标/画线才会真走")

    def _safety_supervise(self):
        """★ 兜底：只要本进程正要发速度（自动走 / 导演手动速度），就必须满足
        「已走路确认 + FSM 可走 + 本体新鲜 + 未急停」。任一不满足 → 立即停发并抬掉意图。
        只处理「正在发」的情况（driving / _manual）；已暂停的不重复处理（不会刷屏）。
        ★ 注意：急停时 _walk_gate() 只返回「未走路确认」（因为 _walk_armed 已被清），
          所以急停/已停的判定不再走 _walk_gate，而是先看 _estop。
        """
        if self.is_sim or self.runner is None:
            return
        try:
            s = self.runner.snapshot()
        except Exception:
            return
        if not s:
            return
        # 只有「正在真正发速度」才拦（paused 的 driving 不算，否则每 100ms 重复 StopMove）
        active = bool((s.get("driving") and not s.get("paused"))
                      or getattr(self.runner, "_manual", False))
        if not active:
            return
        if self._estop:
            why = "急停"
        elif not self._walk_armed:
            why = "走路确认已取消"
        else:
            ok, why = self._walk_gate()
            if ok:
                return
        did_arm = False
        if self._walk_armed:
            self._walk_armed = False
            did_arm = True
        try:
            self.runner._send_ok = False
            self.runner.pause("安全兜底")
            self.runner.clear_manual()
            self.backend.stop()
        except Exception:
            pass
        if did_arm:
            try:
                self.btn_arm.setChecked(False)
            except Exception:
                pass
        if why != getattr(self, "_last_block_why", ""):
            self._last_block_why = why
            self._add_log(f"⚠ 已拦停：{why} → 只发 StopMove（未 Damp，计划保留）")
        self.lb_state.setText(f"已拦停：{why}")

    def _walk_gate(self):
        """真机真走前的闸：已确认走路 + FSM 仍可走 + 本体新鲜。返回 (ok, why)。"""
        if self.is_sim or self.runner is None:
            return True, ""
        if not self._walk_armed:
            return False, "真机要先点「走路确认」（勾上才允许发速度）"
        st = self._real_status() or {}
        fsm = st.get("fsm")
        if fsm is None or fsm not in (200, 501, 801, 802):
            self._walk_armed = False
            try:
                self.btn_arm.setChecked(False)
            except Exception:
                pass
            return False, f"FSM={fsm}（{st.get('fsm_name', '?')}）已不是可走态 → 重新「进入走跑模式」再确认"
        if st.get("low_age_ms") is None or (st.get("low_age_ms") or 0) > 1500:
            return False, "本体状态过期（读不到姿态）→ 先检查连接"
        return True, ""

    # ============================================================ 交互
    def _on_goal(self, x, y):
        if self._estop:
            self.lb_state.setText("急停中：请先点「解除急停」")
            return
        if self.runner is None:
            self.lb_state.setText("先载入仿真或连接真机")
            return
        ok, why = self._walk_gate()
        if not ok:
            self.lb_state.setText(f"未起步：{why}")
            self._add_log(f"✗ 未起步：{why}")
            return
        if self.session is not None and self.session.phase in ("searching", "guiding"):
            self.session.abort("人工点选新目标")
        self.runner.set_goal(x, y)
        self.view2d.set_route([])
        self.lb_state.setText(f"目标 ({x:.2f}, {y:.2f})")
        self._refresh()

    def _on_route(self, pts):
        if self._estop:
            self.lb_state.setText("急停中：请先点「解除急停」")
            return
        if self.runner is None:
            self.lb_state.setText("先载入仿真或连接真机")
            return
        ok, why = self._walk_gate()
        if not ok:
            self.lb_state.setText(f"未起步：{why}")
            self._add_log(f"✗ 未起步：{why}")
            return
        pts = [(float(a), float(b)) for a, b in pts]
        if len(pts) < 2:
            return
        if self.session is not None and self.session.phase in ("searching", "guiding"):
            self.session.abort("人工绘制新路线")
        self.runner.set_route(pts)
        self.view2d.set_route(pts)
        self.lb_state.setText(f"路线 {len(pts)} 个点，开始逐段走")
        self._refresh()

    def _on_clear_cloud(self):
        """一键清空历史点阵 + 历史障碍（3D 视图 + 2D 栅格 + 当前规划）。"""
        if self.runner is None:
            self.lb_state.setText("先载入仿真或连接真机")
            return
        n = self.runner.clear_map()
        self.view3d.clear_cloud()
        self._last_cloud_ver = -1
        self.view2d.set_route([])
        self.view2d.set_path([])
        self.view3d.set_route([])
        self.view3d.set_path([])
        self._add_log(f"🧹 已清空历史点阵与历史障碍（清了 {n} 个占据格；实时帧会重建地图）")
        self.lb_state.setText(f"已清空历史点阵（原 {n} 格）· 用实时帧重建中…")
        self._refresh()

    def _stop(self):
        if self.runner is None:
            return
        if self.session is not None and self.session.phase != "idle":
            self.session.abort("停止")
        self.runner.clear_plan()
        self.runner.clear_manual()
        # 停止后取消「走路确认」：再走需要重新确认（防误触；只发 StopMove，绝不 Damp）
        if self._walk_armed and not self.is_sim:
            self._walk_armed = False
            self._sync_send_ok()
            try:
                self.btn_arm.setChecked(False)
            except Exception:
                pass
        self.view2d.set_route([])
        self.view2d.set_path([])
        self.view3d.set_route([])
        self.view3d.set_path([])
        self.lb_state.setText("已停止（StopMove）")
        self._refresh()

    # ---- 急停 ----
    def _on_estop(self):
        self._estop = True
        self._estop_t = time.time()
        was_armed = self._walk_armed
        self._walk_armed = False
        self._sync_send_ok()
        try:
            if self.backend is not None and hasattr(self.backend, "halt"):
                self.backend.halt(True)
        except Exception:
            pass
        try:
            self.btn_arm.setChecked(False)
        except Exception:
            pass
        if self.runner is not None:
            try:
                # ★ 急停要立刻停发速度，但**不能清计划**：否则解除急停后
                #   「继续走」没有路径，用户点了目标之外什么也做不了（就是本轮
                #   「按了急停后不走了」的根因之一）。这里只抬走意图 + 保留计划。
                self.runner.pause("急停")
                self.runner.clear_manual()
                self.runner.backend.stop()
            except Exception:
                pass
        # ★ 2026-12-28：急停也要打断后台「进入走跑模式」线程 —— 否则它在急停后又
        #   自己发 4/200/501，机器人"急停后还自己站起来/走"。后端每步之间检查 _closed。
        if self._bringup_busy:
            try:
                b = self.backend
                if b is not None and hasattr(b, "abort_mode"):
                    b.abort_mode("急停")
            except Exception:
                pass
            self._add_log("⛔ 急停：已中断进行中的模式切换")
        self._add_log("⛔ 急停：已 StopMove 并锁死；已取消「走路确认」"
                      + ("（之前是已确认状态，解除急停后要重新勾选）" if was_armed else "")
                      + "；计划与路线保留，解除后重新确认可续走")
        try:
            applog.log(f"[急停] 按下 was_armed={was_armed} fsm={self._last_fsm}", "EVENT")
        except Exception:
            pass
        self._apply_estop_ui()

    def _on_estop_release(self):
        self._estop = False
        self._walk_armed = False
        self._sync_send_ok()
        try:
            if self.backend is not None:
                if hasattr(self.backend, "halt_clear"):
                    self.backend.halt_clear(True)
                elif hasattr(self.backend, "halt"):
                    self.backend.halt(False)
        except Exception:
            pass
        # 急停解除后允许再弹一次「是否进入走跑模式」（默认按钮=否）
        try:
            self._mode_prompted = False
            self._prompt_after_estop = True
        except Exception:
            pass
        try:
            self.btn_arm.setChecked(False)
        except Exception:
            pass
        # 解除急停：只清「手动速度」（导演用的），**保留自动走的计划/路线**，
        # 这样重新勾「走路确认」后点「暂停/继续」即可续走；不沿用急停前的 FSM 缓存
        if self.runner is not None:
            try:
                self.runner.clear_manual()
            except Exception:
                pass
            try:
                if hasattr(self.backend, "refresh_fsm"):
                    self.backend.refresh_fsm()
            except Exception:
                pass
        self._add_log("✓ 急停已解除；继续走的三步：看「真机模式」栏 FSM 是否可走 → "
                      "重新勾「走路确认」→ 点「暂停/继续」续走（或重新点目标）")
        self._apply_estop_ui()
        self._refresh()

    def _apply_estop_ui(self):
        for b in (self.btn_search, self.btn_begin, self.btn_run_script, self.btn_pause2,
                  self.btn_jog_back, self.btn_jog_left, self.btn_jog_right):
            b.setEnabled(not self._estop)
        # 急停时「走路确认」不可勾；解除后才允许（勾选时还会再核对 FSM/姿态/电量）
        try:
            self.btn_arm.setEnabled((not self._estop)
                                    and (self.is_sim is False)
                                    and self._arm_allowed())
        except Exception:
            pass
        self.c_phase.setText("急停" if self._estop else self.c_phase.text())

    def _arm_allowed(self):
        """当前是否允许勾「走路确认」（只看只读状态，不触发任何动作）。"""
        st = self._real_status() or {}
        return st.get("fsm") in (200, 501, 801, 802)

    def _sync_send_ok(self):
        """把「能不能发速度」同步给 runner 的发送总闸（_send_ok）。
        真机：必须 已走路确认 且 未急停；仿真恒 True。"""
        if self.runner is None:
            return
        try:
            self.runner._send_ok = bool(self.is_sim
                                        or (self._walk_armed and not self._estop))
        except Exception:
            pass

    def _on_jog(self, kind, on):
        """#14 可选后退/平移：按住动、松开停（走 runner.jog → 限幅器 → 速度总闸）。"""
        if self.runner is None:
            self.lb_state.setText("先载入仿真或连接真机")
            return
        if on:
            if self._estop:
                self.lb_state.setText("急停中：先解除急停")
                return
            ok, why = self._walk_gate()
            if not ok:
                self.lb_state.setText(f"未挪车：{why}")
                self._add_log(f"✗ 未挪车：{why}")
                return
        ok, m = self.runner.jog(kind, bool(on))
        if on and ok:
            nm = {"back": "后退", "left": "左移", "right": "右移"}.get(kind, kind)
            self.lb_state.setText(f"手动挪车：{nm}（松开停）")
            self._add_log(f"手动挪车：{nm}（{m}，松开停；已暂停自动走）")

    def _on_pause(self):
        """暂停/继续导航（不清计划、不取消走路确认；继续前重新过 _walk_gate）。"""
        if self._estop:
            self.lb_state.setText("急停中：请先点「解除急停」")
            return
        if self.runner is None:
            return
        if self.runner.paused or self.runner.state in ("paused", "blocked"):
            # 从暂停/拦停恢复：必须先过走路闸（防止急停/掉态后直接继续）
            ok, why = self._walk_gate()
            if not ok:
                self.lb_state.setText(f"不能继续：{why}")
                self._add_log(f"✗ 不能继续走：{why}")
                return
        self.runner.toggle_pause()
        self._sync_send_ok()
        s = self.runner.snapshot()
        if s.get("paused"):
            self.lb_state.setText("已暂停（StopMove，计划保留）· 再点「暂停/继续」继续")
        else:
            self.lb_state.setText("继续走")
        self._refresh()

    # ---- 接待按钮 ----
    def _rec_start_search(self):
        if self._estop:
            return
        if self.session is None or self.runner is None:
            self._add_log("先连接真机或载入仿真")
            return
        ok, why = self._walk_gate()
        if not ok:
            self._add_log(f"✗ 未开始找人：{why}")
            self.lb_state.setText(f"未开始：{why}")
            return
        ok, m = self.session.start_searching()
        self._add_log(f"开始找人：{'✓' if ok else '✗'} {m}")

    def _rec_begin(self):
        if self._estop:
            return
        if self.session is None:
            return
        ok0, why = self._walk_gate()
        if not ok0:
            self._add_log(f"✗ 未开始接待：{why}")
            self.lb_state.setText(f"未开始：{why}")
            return
        ok, m = self.session.begin_guiding()
        self._add_log(f"开始接待：{'✓' if ok else '✗'} {m}")
        if not ok:
            self.lb_hint.setText(f"  {m}")

    def _rec_abort(self):
        if self.session is not None:
            self.session.abort("人工中止")
        if self.runner is not None:
            self.runner.clear_plan()
            self.runner.clear_manual()
        self.lb_hint.setText("  已中止 · 可重新「开始找人」")

    # ---- 详细页操作 ----
    def _on_vmax(self, val):
        v = val / 100.0
        self.lb_v.setText(f"{v:.2f}")
        if self.runner is not None:
            self.runner.set_vmax(v)

    def _on_wmax(self, val):
        w = val / 100.0
        self.lb_w.setText(f"{w:.2f}")
        if self.runner is not None:
            self.runner.set_wmax(w)

    def _apply_params(self):
        if self.runner is None:
            return
        self.runner.z_lo = float(self.sp_zlo.value())
        self.runner.z_hi = float(self.sp_zhi.value())
        gm = self.runner.gm
        with gm._lk:
            gm.inflate = float(self.sp_inflate.value())
            gm._cost = None
            gm._cost_inflate = None
            gm._version += 1
        self._bg_ver = -1
        self.runner.arrive_tol = float(self.sp_arrive.value())
        self._add_log("参数已应用")

    def _on_load_script(self):
        if self.session is None:
            self._add_log("先连接真机或载入仿真")
            return
        try:
            payload = json.loads(self.te_script.toPlainText())
        except Exception as e:  # noqa: BLE001
            self._add_log(f"剧本 JSON 解析失败：{e}")
            return
        ok, m = self.session.load_script(payload)
        self._add_log(f"载入剧本：{'✓' if ok else '✗'} {m}")

    def _on_run_script(self):
        if self._estop:
            return
        if self.session is None or self.runner is None:
            return
        ok, why = self._walk_gate()
        if not ok:
            self._add_log(f"✗ 未开跑：{why}")
            self.lb_state.setText(f"未开跑：{why}")
            return
        try:
            payload = json.loads(self.te_script.toPlainText())
        except Exception as e:  # noqa: BLE001
            self._add_log(f"✗ 剧本 JSON 解析失败：{e}")
            return
        ok, m = self.session.load_script(payload)
        if not ok:
            self._add_log(f"✗ {m}")
            return
        d = self.session.make_director()
        if d is not None:
            ok, msg = d.start()
            self._add_log(f"剧本开跑：{'✓' if ok else '✗'} {msg}")

    def _on_load_phase(self):
        if self._estop:
            return
        if self.session is None:
            return
        ok, why = self._walk_gate()
        if not ok:
            self._add_log(f"✗ 未进入找人：{why}")
            self.lb_state.setText(f"未开始：{why}")
            return
        ok, m = self.session.start_searching()
        self._add_log(f"三段式入口 → 找人：{'✓' if ok else '✗'} {m}")

    def _on_volume(self):
        if self.io is None:
            return
        r = self.io.set_volume(self.sp_vol.value())
        self._add_log(f"设定音量 {self.sp_vol.value()} → {r}")

    def _on_issue(self):
        if self.io is None:
            return
        txt = self.le_issue.text().strip()
        if not txt:
            return
        r = self.io.guest_info(txt)
        self._add_log(f"小票/记忆：{r}")

    def _on_kit(self):
        if self.io is None:
            return
        k = self.io.kit()
        if k is None:
            self.lb_kit.setText("时迁桥不可用")
            return
        try:
            h = k.health()
            self.lb_kit.setText(json.dumps(h, ensure_ascii=False)[:200])
        except Exception as e:  # noqa: BLE001
            self.lb_kit.setText(f"查询失败：{e}")

    # ---- 视图 ----
    def _on_open_logs(self):
        """打开运行日志文件夹（本地资源管理器，只读展示，不改任何文件）。"""
        d = getattr(self, "_log_dir", None) or applog.log_dir_for(ROOT)
        try:
            os.makedirs(d, exist_ok=True)
            if os.name == "nt":
                os.startfile(d)  # noqa: S606 - 只打开文件夹
            else:
                QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(d))
            self._add_log(f"日志目录：{d}")
        except Exception as e:
            self._add_log(f"打不开日志目录：{e}（路径：{d}）")

    # ---- 头部深度避障（#15）----
    def _ensure_depth_guard(self):
        if self.depth_guard is None:
            self.depth_guard = DG.DepthGuard()
        return self.depth_guard

    def _on_depth_toggle(self, checked):
        """开/关深度避障。开：建 guard + 起相机线程（打不开 → 状态提示「看不见」，
        走路会被拦停；仿真里没有真相机时可以挂模拟测试源）。"""
        self._depth_on = bool(checked)
        try:
            self.btn_depth.setChecked(self._depth_on)
        except Exception:
            pass
        try:
            self.btn_depth.setText("深度避障：开" if self._depth_on else "深度避障：关")
        except Exception:
            pass
        g = self._ensure_depth_guard()
        if self._depth_on:
            if self.depth_cam is None:
                self._start_depth_cam()
            if self.runner is not None:
                self.runner.set_depth_guard(g, on=True)
            self._add_log("深度避障：已开启（坑/台阶/贴脸障碍/看不见 → 速度总闸处 StopMove）")
        else:
            if self.runner is not None:
                self.runner.set_depth_guard_on(False)
            self._stop_depth_cam()
            self._add_log("深度避障：已关闭")
        self._refresh_depth_ui()
        if self.runner is not None:
            self._refresh()

    def _start_depth_cam(self):
        self._stop_depth_cam()
        g = self._ensure_depth_guard()
        try:
            cams = DG.list_depth_cams()
        except Exception:  # noqa: BLE001
            cams = []
        real = [c for c in cams if not str(c).startswith("!")]
        if real:
            cam = DG.DepthCam(g)
            cam.start()
            self.depth_cam = cam
            self._add_log(f"深度相机：本机 RealSense（{real[0]}）已启动")
            return
        url = os.environ.get("LIDARNAV_DEPTH_URL", "").strip()
        if url:
            cam = DG.HttpDepthCam(g, url)
            cam.start()
            self.depth_cam = cam
            self._add_log(f"深度相机：HTTP 深度桥 {url} 已启动")
            return
        if self.is_sim:
            # 仿真里没有真相机：自动挂「平地」模拟深度源，方便先验证算法/闸门
            self._depth_synth = "平地"
            self.depth_cam = DG.SynthDepthCam(g, "flat")
            self.depth_cam.start()
            self._add_log("深度相机：仿真模式 → 模拟测试源（平地）；可在「深度来源…」换成 坑/台阶/墙/无回波")
            return
        # 没有真深度相机 → guard 报「无帧 = 看不见」（会挡住走路），提示用户
        self._add_log("⚠ 没找到深度相机（本机无 RealSense，也没设 LIDARNAV_DEPTH_URL）"
                      "→ 深度图无帧 = 看不见 = 走路会被拦停；请接相机/配置来源，或关掉深度避障")

    def _stop_depth_cam(self):
        cam = self.depth_cam
        self.depth_cam = None
        if cam is not None:
            try:
                cam.stop()
            except Exception:
                pass

    def _on_depth_source(self):
        items = ["本机 D435i（pyrealsense2 直读）",
                 "HTTP 深度桥（LIDARNAV_DEPTH_URL）",
                 "模拟测试源：平地", "模拟测试源：前方坑", "模拟测试源：前方台阶",
                 "模拟测试源：贴脸墙", "模拟测试源：无回波（看不见）"]
        it, ok = QtWidgets.QInputDialog.getItem(
            self, "深度来源", "选择深度图来源（测试源只用于验证算法/闸门）：",
            items, 0, False)
        if not ok:
            return
        if it.startswith("模拟测试源"):
            kind = it.split("：")[-1]
            g = self._ensure_depth_guard()
            self._stop_depth_cam()
            self._depth_synth = kind
            try:
                self.depth_cam = DG.SynthDepthCam(g, kind)
                self.depth_cam.start()
            except Exception as e:  # noqa: BLE001
                self._add_log(f"模拟深度源启动失败：{e}")
                return
            self._add_log(f"深度来源：模拟测试源（{kind}）")
        elif it.startswith("HTTP"):
            url = os.environ.get("LIDARNAV_DEPTH_URL", "").strip()
            if not url:
                url, ok2 = QtWidgets.QInputDialog.getText(
                    self, "HTTP 深度桥", "原始深度 URL（GET 返回 uint16 小端 640x480x2）：",
                    text="http://127.0.0.1:5014/depth")
                if not ok2 or not url.strip():
                    return
                os.environ["LIDARNAV_DEPTH_URL"] = url.strip()
            self._depth_synth = None
            self._stop_depth_cam()
            self.depth_cam = DG.HttpDepthCam(self._ensure_depth_guard(), url.strip())
            self.depth_cam.start()
            self._add_log(f"深度来源：HTTP 深度桥 {url.strip()}")
        else:
            self._depth_synth = None
            if self._depth_on:
                self._start_depth_cam()
        self._refresh_depth_ui()

    def _on_depth_apply(self):
        g = self._ensure_depth_guard()
        try:
            g.cfg["cam_h"] = float(self.sp_dh.value())
            g.cfg["cam_pitch_deg"] = float(self.sp_dpitch.value())
            self._add_log(f"深度安装参数：高 {g.cfg['cam_h']:.2f} m 俯仰 {g.cfg['cam_pitch_deg']:.1f}°")
        except Exception as e:  # noqa: BLE001
            self._add_log(f"深度参数应用失败：{e}")

    def _refresh_depth_ui(self):
        d = {}
        if self.runner is not None and getattr(self.runner, "depth_guard_on", False):
            try:
                d = self.runner._depth_info or {}
            except Exception:
                d = {}
        if not self._depth_on:
            self.c_depth.setText("深度避障：未开启")
            self.lb_depth.setText("深度：未开启")
            return
        if not d:
            self.c_depth.setText("深度避障：已开 · 等待第一帧判断…")
            self.lb_depth.setText("深度：已开启 · 等待检测")
            return
        age = d.get("age_ms")
        age_s = "—" if age is None else f"{float(age):.0f}ms"
        if d.get("ok", False):
            parts = []
            if d.get("d_front") is not None:
                parts.append(f"正前 {float(d['d_front']):.2f}m")
            if d.get("d_step") is not None:
                parts.append(f"台阶 {float(d['d_step']):.2f}m")
            if d.get("d_pit") is not None:
                parts.append(f"坑 {float(d['d_pit']):.2f}m")
            s = "安全 · " + ("，".join(parts) if parts else "前方净空")
            self.c_depth.setText(f"深度避障：{s}")
            self.lb_depth.setText(
                f"安全 · 有效 {float(d.get('valid_pct', 0)):.0f}% · 帧龄 {age_s} · "
                f"地面 z={float(d.get('ground_z', 0)):+.2f} 坡度 {float(d.get('ground_tilt', 0)):+.2f}")
        else:
            why = d.get("why", "") or "不安全"
            self.c_depth.setText(f"深度避障：⚠ {why}")
            self.lb_depth.setText(
                f"⚠ {why} · 有效 {float(d.get('valid_pct', 0)):.0f}% · 帧龄 {age_s}")
        if self.depth_cam is not None:
            try:
                cs = self.depth_cam.status()
                if cs.get("error"):
                    self.lb_depth.setText(self.lb_depth.text() + f" · 相机：{cs['error']}")
            except Exception:
                pass
        # 深度伪彩预览（节流 ~4 Hz）
        now = time.time()
        if now - getattr(self, "_depth_prev_t", 0.0) >= 0.25 and self.depth_guard is not None \
                and self.depth_guard.has_frame():
            self._depth_prev_t = now
            try:
                import cv2
                d_mm = None
                with self.depth_guard._lock:
                    d_mm = None if self.depth_guard._depth is None else self.depth_guard._depth
                col = DG.colorize(d_mm) if d_mm is not None else None
                if col is not None:
                    col = cv2.cvtColor(col, cv2.COLOR_BGR2RGB)
                    hh, ww = col.shape[:2]
                    qimg = QtGui.QImage(col.tobytes(), ww, hh, ww * 3,
                                        QtGui.QImage.Format_RGB888).copy()
                    self.lb_cam_depth.setPixmap(QtGui.QPixmap.fromImage(qimg).scaled(
                        200, 112, QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation))
            except Exception:
                pass

    # ---- 摄像头辅助显示（#13）----
    def _cam_urls(self):
        return ["http://127.0.0.1:5011/video/frame.jpg",
                "http://192.168.123.164:8081/stream"]

    def _on_cam_toggle(self, checked):
        self._cam_on = bool(checked)
        try:
            self.btn_cam.setChecked(self._cam_on)
            self.btn_cam.setText("摄像头：开" if self._cam_on else "摄像头：停")
        except Exception:
            pass
        if not self._cam_on:
            self.lb_cam.setPixmap(QtGui.QPixmap())
            self.lb_cam.setText("摄像头未开")
            self.lb_cam_depth.setPixmap(QtGui.QPixmap())
            self.lb_cam_depth.setText("深度预览：—")
        else:
            self._cam_fail_n = 0
            self._add_log(f"摄像头：已开（来源 {self._cam_urls()[self._cam_url_idx]}）")

    def _on_cam_src(self):
        self._cam_url_idx = (self._cam_url_idx + 1) % len(self._cam_urls())
        self._cam_fail_n = 0
        self._add_log(f"摄像头来源切换 → {self._cam_urls()[self._cam_url_idx]}")

    def _pull_camera(self):
        """后台线程抓一帧彩色（不阻塞 UI/导航）；结果经 sig 回来贴在 lb_cam。"""
        if self._cam_busy:
            return
        self._cam_busy = True
        url = self._cam_urls()[self._cam_url_idx]

        def work():
            data = None
            err = ""
            try:
                import urllib.request
                opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
                with opener.open(url, timeout=1.2) as r:
                    data = r.read(2_000_000)
            except Exception as e:  # noqa: BLE001
                err = f"{type(e).__name__}: {e}"
            self._cam_ready(data, err)

        threading.Thread(target=work, daemon=True).start()

    def _cam_ready(self, data, err):
        self._cam_busy = False
        if not self._cam_on:
            return
        if not data:
            self._cam_fail_n += 1
            if self._cam_fail_n in (1, 10):   # 不刷屏
                self.lb_cam.setText("摄像头无画面\n" + (err or "空响应")[:60])
                self._add_log(f"摄像头取帧失败：{err or '空响应'}")
            return
        self._cam_fail_n = 0
        img = QtGui.QImage.fromData(data)
        if img.isNull():
            self._cam_fail_n += 1
            return
        pm = QtGui.QPixmap.fromImage(img).scaled(
            200, 112, QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation)
        self.lb_cam.setPixmap(pm)

    def _reset_view(self):
        x, y, _ = self.runner.backend.pose() if self.runner is not None else (0, 0, 0)
        self.view3d.reset_view((x, y, 0.0))
        self.view2d.center = (x, y)
        self.view2d.zoom = 14.0
        self.view2d.update()

    def _fit_map(self):
        self.view2d.fit_map()
        if self.runner is not None:
            self.view3d.reset_view((self.view2d.center[0], self.view2d.center[1], 0.0))

    def _set_speed_sliders(self, v, w):
        for sl in (self.sl_v, self.sl_w):
            sl.blockSignals(True)
        self.sl_v.setValue(int(round(v * 100)))
        self.sl_w.setValue(int(round(w * 100)))
        for sl in (self.sl_v, self.sl_w):
            sl.blockSignals(False)
        self.lb_v.setText(f"{min(v, V_HW_MAX):.2f}")
        self.lb_w.setText(f"{min(w, W_HW_MAX):.2f}")
        if self.runner is not None:
            self.runner.set_vmax(self.sl_v.value() / 100.0)
            self.runner.set_wmax(self.sl_w.value() / 100.0)

    @QtCore.Slot(object, int)
    def _on_bg_ready(self, qimg, ver):
        self._bg_busy = False
        self._bg_ver = ver
        self.view2d.set_bg_image(qimg, ver)

    # ============================================================ 日志
    def _add_log(self, msg):
        line = f"{time.strftime('%H:%M:%S')} {msg}"
        self._log_lines.append(line)
        if len(self._log_lines) > 200:
            self._log_lines = self._log_lines[-200:]
        try:
            self.log_box.appendPlainText(line)
        except Exception:
            pass
        # ★ 2026-12-30：同步落盘（logs/app_*.log + logs/latest.log）
        try:
            applog.log(msg, "UI")
        except Exception:
            pass

    def _log_telemetry(self, s, r):
        """每 0.5 s 把一帧遥测写进 logs/telemetry_YYYYMMDD.log（CSV）。"""
        try:
            now = time.time()
            if now - getattr(self, "_last_tele_t", 0.0) < 0.5:
                return
            self._last_tele_t = now
            av = s.get("avoid") or {}
            row = {
                "t": f"{now:.2f}",
                "iso": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(now)),
                "state": s.get("state", ""),
                "x": f"{float(s.get('x', 0.0)):.3f}",
                "y": f"{float(s.get('y', 0.0)):.3f}",
                "yaw_deg": f"{math.degrees(float(s.get('yaw', 0.0))):.1f}",
                "v_cmd": f"{float(s.get('v', 0.0)):+.3f}",
                "w_cmd": f"{float(s.get('w', 0.0)):+.3f}",
                "vx": f"{float(s.get('vx', 0.0)):+.3f}",
                "vy": f"{float(s.get('vy', 0.0)):+.3f}",
                "wz": f"{float(s.get('wz', 0.0)):+.3f}",
                "fsm": ("" if s.get("fsm") is None else s.get("fsm")),
                "stream_ok": int(bool(s.get("stream_ok", True))),
                "stream_lost_n": int(s.get("stream_lost_n", 0) or 0),
                "clear": f"{float(av.get('clear', 0.0)):.2f}",
                "avoid": av.get("mode", ""),
                "v_max": f"{float(s.get('v_max', 0.0)):.2f}",
                "w_max": f"{float(s.get('w_max', 0.0)):.2f}",
            }
            # 真机/仿真实测速度：从后端 status() 补进来（仿真后端没有就不填）
            try:
                if self.backend is not None and hasattr(self.backend, "status"):
                    bst = self.backend.status() or {}
                    if bst.get("vx") is not None:
                        row["vx"] = f"{float(bst.get('vx')):+.3f}"
                    if bst.get("vy") is not None:
                        row["vy"] = f"{float(bst.get('vy')):+.3f}"
                    if bst.get("wz") is not None:
                        row["wz"] = f"{float(bst.get('wz')):+.3f}"
                    if bst.get("fsm") is not None and not row["fsm"]:
                        row["fsm"] = bst.get("fsm")
            except Exception:
                pass
            if not self._tele_logged:
                applog.log("遥测列: " + ",".join(self._tele_cols), "TELE")
                self._tele_logged = True
            applog.telemetry(row, header=self._tele_cols)
        except Exception:
            pass

    # ============================================================ 刷新
    def _refresh(self):
        r = self.runner
        if r is None:
            return
        s = r.snapshot()
        x, y, yaw = s["x"], s["y"], s["yaw"]

        # ★ 2026-12-30：遥测落盘（每 0.5 s 一行 CSV）
        self._log_telemetry(s, r)

        now = time.time()
        if (s["cloud_ver"] != self._last_cloud_ver
                and now - getattr(self, "_last_cloud_t", 0.0) >= 0.24):
            xyz, refl, _ = r.cloud_snapshot()
            self.view3d.set_cloud(xyz, refl)
            self._last_cloud_ver = s["cloud_ver"]
            self._last_cloud_t = now
        pv = s.get("plan_ver", 0)
        if pv != self._last_plan_ver:
            self._last_plan_ver = pv
            path = s["path"] or []
            route = s["route"] or []
            self.view3d.set_path(path)
            self.view2d.set_path(path)
            self.view3d.set_route(route)
            self.view2d.set_route(route)
        self.view3d.set_robot(x, y, yaw)
        self.view2d.set_robot(x, y, yaw)

        gm = r.gm
        if (not self._bg_busy) and gm._version != self._bg_ver:
            self._bg_busy = True

            def work(v=gm._version):
                try:
                    qimg, ver = self.view2d._build_bg_image()
                except Exception:
                    qimg, ver = None, v
                self.sig_bg_ready.emit(qimg, ver)

            threading.Thread(target=work, daemon=True).start()

        # 状态：阶段/提示/告警
        ph = self.session.phase if self.session is not None else "idle"
        phase_txt = {"idle": "待机", "searching": "找人中", "found": "已找到人",
                     "guiding": "引导中"}.get(ph, ph)
        # ★ 真机：每次 _refresh 只读一次 backend.status()，复用给 FSM 日志和状态栏
        bst = None
        if not self.is_sim and self.backend is not None and hasattr(self.backend, "status"):
            try:
                bst = self.backend.status() or {}
                f2 = bst.get("fsm")
                if f2 != self._last_fsm:
                    self._last_fsm = f2
                    self._add_log(f"FSM → {f2}（{bst.get('fsm_name', '—')}）")
            except Exception:
                bst = None
        if self._estop:
            phase_txt = "急停"
        elif self.c_phase.text() == "急停":
            phase_txt = "待机"
        if self.c_phase.text() != phase_txt:
            self.c_phase.setText(phase_txt)
            color = {"待机": "#2ee6c5", "找人中": "#6fc3ff", "已找到人": "#ffd166",
                     "引导中": "#2ee6c5", "急停": "#ff9a9a"}.get(phase_txt, "#2ee6c5")
            self.c_phase.setStyleSheet(
                f"font-size:26px; font-weight:700; color:{color}; padding:14px 6px;"
                "background:#0e171e; border:1px solid #1f3a44; border-radius:8px;")

        # 访客/雷达
        gp = ""
        if self.finder is not None:
            try:
                sn = self.finder.snapshot(yaw_deg=None)
                p = sn.get("person")
                gp = f"访客 {'✓' if p else '—'} 票{float(sn.get('vote') or 0):.1f}"
            except Exception:
                gp = "访客 ?"

        warn = ""
        if not s.get("stream_ok", True):
            warn = f"⚠ {s.get('stream_why', '')}（恢复后自动续行）"
        # ★ 2026-12-30：深度避障状态（开/关 + 安全/危险）
        dg = s.get("depth") or {}
        if s.get("depth_on"):
            if dg and not dg.get("ok", True):
                warn = (warn + "；" if warn else "") + f"⚠ 深度避障：{dg.get('why', '')}"
        self._refresh_depth_ui()
        # ★ 2026-12-30：摄像头辅助显示（开了才抓帧，~0.3 s 一帧，后台线程不阻塞）
        if getattr(self, "_cam_on", False) and (now - getattr(self, "_cam_prev_t", 0.0) >= 0.3):
            self._cam_prev_t = now
            self._pull_camera()

        av = s.get("avoid") or {}
        st = s["state"]
        extra = ""
        if bst is not None:
            age = bst.get("pose_age_ms")
            extra = f" 里程计 {('—' if age is None else f'{age:.0f}ms')}"
            psrc = bst.get("pose_src")
            if psrc:
                extra += f" 位姿:{psrc}"
            if bst.get("odom_yaw_frozen"):
                extra += " ⚠里程计yaw冻结→IMU"
            if bst.get("pose_valid") is False:
                extra += " ⚠位姿无效"
            if bst.get("err"):
                extra += " !" + str(bst["err"])[:30]
            if bst.get("odom_err"):
                extra += " !" + str(bst["odom_err"])[:30]
        txt = (
            f"{'仿真' if self.is_sim else '真机'} | {st} | "
            f"x={x:+.2f} y={y:+.2f} yaw={math.degrees(yaw):+.0f}° | "
            f"v={s['v']:+.2f} w={s['w']:+.2f} | "
            f"{av.get('mode', '')} 余量{float(av.get('clear', 0.0)):.2f}m | "
            f"点{s['frame_pts']} 帧{s['frames']} 循环{s['loop_ms']:.0f}ms{extra}")
        if txt != self._last_state_txt:
            self._last_state_txt = txt
            self.lb_state.setText(txt)
            self.c_kv.setText(
                f"位姿 ({x:+.2f}, {y:+.2f}, {math.degrees(yaw):+.0f}°)   速度 {s['v']:+.2f} m/s / {s['w']:+.2f} rad/s\n"
                f"避障 {av.get('mode', '—')} 余量 {float(av.get('clear', 0.0)):.2f} m   点云 {s['frame_pts']} 点\n"
                f"{gp}\n状态 {st} · {s.get('msg', '')}"
                + (f"\n{warn}" if warn else ""))
            self.c_warn.setText(warn)
            self.lb_detail.setText(
                f"v_max={s.get('v_max', 0):.2f} w_max={s.get('w_max', 0):.2f} | "
                f"阶段 {ph} | 帧 {s['frames']} 循环 {s['loop_ms']:.0f}ms | "
                f"断流 {s.get('stream_lost_n', 0)} 次")

        # ★ 2026-12-28：「场景与路线」选项卡同步（位姿 + 场景底图；不可见时几乎零开销）
        self._refresh_scene_tab()
        # ★ 2026-12-28：精简模式「真机模式」栏 + 走路确认按钮可用性
        self._refresh_mode_ui()
        # ★ 2026-12-28 二次修：免确认的「快路」来源（导航/导演手动速度）也要过 FSM 闸。
        #   手动速度走 _manual 不经 _drive_step，旧代码完全没检查；且 _refresh_walk_mode
        #   在未勾「走路确认」时直接 return。这里兜底：非可走态/未确认/本体过期 → 停车 +
        #   清 manual + 抬掉所有走意图（不清计划，方便重新确认后继续）。
        self._safety_supervise()
        self._sync_send_ok()
        # （_refresh_walk_mode 已合并进 _safety_supervise：统一走 _walk_gate 判定，
        #  避免两处重复取消确认/重复写日志）

        if st != self._last_state:
            self._last_state = st
            if st == "arrived":
                self.lb_hint.setText("  已到达目标 · 可继续在 2D 地图点新目标或画路线")
            elif st == "no_path":
                self.lb_hint.setText(f"  {s.get('msg', '')} · 换个目标点试试")
            elif st == "blocked":
                self.lb_hint.setText(f"  {s.get('msg', '')}")
            elif st == "driving" and self._last_state_prev in ("blocked", "paused", "idle"):
                self.lb_hint.setText("  正在走 · 随时可按「急停」或「停止」")
        self._last_state_prev = st

    def _maybe_prompt_mode(self, fsm, fname):
        """连真机后首次发现 FSM 非可走态 → 弹确认框问是否自动进入走跑模式（只弹一次）。

        只对「能自动切」的态弹：0/1/2（腿未承重）、4/706（蹲姿锁定）、500（准备）。
        3（坐）/702（终态锁）不弹，界面已有说明。切换走后台线程 bringup_to_walk()，
        直立且膝承重时会被承重闸拒绝（铁律 2：绝不卸承重腿）。
        ★ 急停解除后允许再弹一次（默认按钮=否，防止误点把刚急停的机器人又站起来）。
        """
        if self._mode_prompted or self._bringup_busy or self._estop or self._connecting:
            return
        if fsm not in (0, 1, 2, 4, 500, 706):
            return
        self._mode_prompted = True
        extra = ""
        if fsm in (0, 1, 2):
            extra = "\n（若机器人已直立且腿在承重，会被「绝不卸力」闸拒绝，需先用手柄/遥控器扶住）"
        after_estop = bool(getattr(self, "_prompt_after_estop", False))
        title = "急停后：重新进入走跑模式？" if after_estop else "进入走跑模式？"
        body = (
            (f"急停解除后检测到机器人 FSM={fsm}（{fname}），当前不能走。\n\n"
             if after_estop else
             f"检测到机器人 FSM={fsm}（{fname}），当前还不能走。\n\n")
            + "是否自动进入准备/走跑模式？\n流程：1(阻尼；直立承重时拒绝)→4(起立)→200(站立平衡)→[501(走跑)]"
            + extra
            + "\n\n选「否」可稍后点工具栏「进入走跑模式」。")
        ans = QtWidgets.QMessageBox.question(
            self, title, body,
            QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
            QtWidgets.QMessageBox.No if after_estop else QtWidgets.QMessageBox.Yes)
        if ans == QtWidgets.QMessageBox.Yes:
            self._on_walk_mode()

    def _refresh_mode_ui(self):
        """刷新精简模式「真机模式」栏与「走路确认」按钮可用性（仿真时禁用）。"""
        if not hasattr(self, "c_mode"):
            return
        if self.runner is None:
            return
        if self.is_sim:
            txt = "仿真模式（不连机器人）· 可直接点目标/画线"
            if self.c_mode.text() != txt:
                self.c_mode.setText(txt)
            if self.btn_arm.isEnabled():
                self.btn_arm.setEnabled(False)
            return
        st = self._real_status() or {}
        fsm = st.get("fsm")
        fname = st.get("fsm_name", "—")
        tilt = st.get("tilt_deg")
        knee = st.get("knee_tau")
        soc = st.get("soc")
        parts = [f"FSM {fsm if fsm is not None else '—'}（{fname}）"]
        if tilt is not None:
            parts.append(f"倾角 {tilt}°")
        if knee is not None:
            parts.append(f"膝tau {knee}")
        if soc is not None:
            parts.append(f"电量 {soc}%")
        line1 = " · ".join(parts)
        if fsm is None:
            line2 = "⚠ 读不到 FSM → 点「进入走跑模式」或检查运控服务"
            can_arm = False
        elif fsm in (200, 501, 801, 802):
            # 急停中 / 暂停中 / 正常 三种不同提示（急停后不说「可点目标」）
            paused_now = False
            try:
                sn = self.runner.snapshot() if self.runner is not None else {}
                paused_now = bool(sn.get("paused")) and bool(sn.get("path"))
            except Exception:
                paused_now = False
            if self._estop:
                line2 = "⛔ 急停中：先点「解除急停」→ 重新勾「走路确认」→ 点「暂停/继续」"
            elif self._walk_armed:
                line2 = ("✓ 已确认走路：点「暂停/继续」续走原路线" if paused_now
                         else "✓ 可走态：已确认走路，可点目标/画线")
            else:
                line2 = ("✓ 可走态：已取消确认 → 重新勾「走路确认」后点「暂停/继续」续走"
                         if paused_now else "✓ 可走态：↑ 勾「走路确认」后才会真走")
            can_arm = not self._estop
        elif fsm == 702:
            line2 = "⛔ FSM=702 终态锁：只能断电重启"
            can_arm = False
        else:
            line2 = f"未进入走跑：点工具栏「进入走跑模式」自动完成 1→4→200→[501]"
            can_arm = False
            self._maybe_prompt_mode(fsm, fname)
        if st.get("body_err"):
            line2 += f"  ⚠ {st.get('body_err')}"
        if soc is not None and soc < 12:
            line2 += f"  ⚠ 电量仅 {soc}%"
        txt = line1 + "\n" + line2
        if txt != self.c_mode.text():
            self.c_mode.setText(txt)
        if not self._bringup_busy:
            if self.btn_arm.isEnabled() != can_arm:
                self.btn_arm.setEnabled(can_arm)
        # 暂停/继续：有计划且未急停时才可用
        try:
            s_snap = self.runner.snapshot() if self.runner is not None else {}
            has_plan = bool(s_snap.get("path"))
            want_pause = has_plan and (not self._estop)
            if self.btn_pause2.isEnabled() != want_pause:
                self.btn_pause2.setEnabled(want_pause)
        except Exception:
            pass

    # ============================================================ 场景与路线（选项卡）
    def _build_scene_page(self):
        """独立选项卡「场景与路线」：固定场景保存/加载 + 记忆路线分段/合成/编辑/开走。"""
        page = QtWidgets.QWidget()
        lay = QtWidgets.QHBoxLayout(page)
        lay.setContentsMargins(6, 6, 6, 6)
        lay.setSpacing(6)

        panel = QtWidgets.QWidget()
        panel.setFixedWidth(360)
        pv = QtWidgets.QVBoxLayout(panel)
        pv.setContentsMargins(0, 0, 0, 0)
        pv.setSpacing(6)

        # --- 固定场景 ---
        g1 = QtWidgets.QGroupBox("① 固定场景地图（雷达扫描建模后保存）")
        l1 = QtWidgets.QVBoxLayout(g1)
        self.lb_sc_scene = QtWidgets.QLabel("当前场景：（未加载 · 实时建图）")
        self.lb_sc_scene.setWordWrap(True)
        self.lb_sc_scene.setStyleSheet("color:#cfe3ea; font-size:12px;")
        l1.addWidget(self.lb_sc_scene)
        row = QtWidgets.QHBoxLayout()
        self.le_sc_name = QtWidgets.QLineEdit()
        self.le_sc_name.setPlaceholderText("场景名称（如 实验室_1F）")
        self.le_sc_name.setStyleSheet("background:#0a1015; color:#cfe3ea; border:1px solid #1a2a32; border-radius:4px; padding:3px;")
        row.addWidget(self.le_sc_name, 1)
        self.btn_sc_save = self._btn("保存为固定场景",
                                     "把当前 2D 地图（雷达已扫到的固定障碍 + 空闲）保存成场景文件。\n"
                                     "固定障碍 = 存档里永远存在的墙；之后实时点云只会在场景上叠加「移动障碍」",
                                     slot=self._sc_save_scene)
        row.addWidget(self.btn_sc_save)
        l1.addLayout(row)
        self.lst_scenes = QtWidgets.QListWidget()
        self.lst_scenes.setMaximumHeight(92)
        self.lst_scenes.setStyleSheet("background:#0a1015; color:#cfe3ea; border:1px solid #1a2a32;")
        self.lst_scenes.itemDoubleClicked.connect(lambda *_: self._sc_load_scene())
        l1.addWidget(self.lst_scenes)
        r1 = QtWidgets.QHBoxLayout()
        self.btn_sc_load = self._btn("加载场景", "载入选中的固定场景作为底图（固定障碍永久有效，不被实时打空）",
                                     slot=self._sc_load_scene)
        self.btn_sc_unload = self._btn("卸载场景", "回到实时点云建图（旧行为）", slot=self._sc_unload_scene)
        self.btn_sc_del = self._btn("删除场景", "删除选中的场景文件", slot=self._sc_delete_scene)
        r1.addWidget(self.btn_sc_load); r1.addWidget(self.btn_sc_unload); r1.addWidget(self.btn_sc_del)
        l1.addLayout(r1)
        pv.addWidget(g1)

        # --- 记忆路线 ---
        g2 = QtWidgets.QGroupBox("② 记忆路线（分段画 → 合成 → 编辑 → 开走）")
        l2 = QtWidgets.QVBoxLayout(g2)
        self.lst_routes = QtWidgets.QListWidget()
        self.lst_routes.setMaximumHeight(96)
        self.lst_routes.setStyleSheet("background:#0a1015; color:#cfe3ea; border:1px solid #1a2a32;")
        self.lst_routes.itemDoubleClicked.connect(lambda *_: self._sc_load_route())
        l2.addWidget(self.lst_routes)
        r2 = QtWidgets.QHBoxLayout()
        self.btn_sc_new = self._btn("新建路线", "新建一条记忆路线并进入编辑模式（在右侧 2D 图上按住左键拖出第一段）",
                                    slot=self._sc_new_route)
        self.btn_sc_loadr = self._btn("载入编辑", "载入选中的路线进入编辑模式", slot=self._sc_load_route)
        self.btn_sc_delr = self._btn("删除路线", "删除选中的路线文件", slot=self._sc_delete_route)
        r2.addWidget(self.btn_sc_new); r2.addWidget(self.btn_sc_loadr); r2.addWidget(self.btn_sc_delr)
        l2.addLayout(r2)
        r3 = QtWidgets.QHBoxLayout()
        self.btn_sc_edit = self._btn("退出编辑", "进入/退出路线编辑模式（编辑模式下底图为固定场景，不叠加实时点云）",
                                     slot=self._sc_toggle_edit)
        self.btn_sc_undo = self._btn("撤销", "撤销上一次编辑（也可 Ctrl+Z）", slot=self._sc_undo)
        self.btn_sc_compose = self._btn("合成一条", "把当前所有分段按顺序拼成一条完整路线（段间缺口自动直线连接，\
规划时会绕开障碍）", slot=self._sc_compose)
        r3.addWidget(self.btn_sc_edit); r3.addWidget(self.btn_sc_undo); r3.addWidget(self.btn_sc_compose)
        l2.addLayout(r3)
        r4 = QtWidgets.QHBoxLayout()
        self.btn_sc_rev = self._btn("段反向", "把选中的分段首尾颠倒", slot=self._sc_reverse_seg)
        self.btn_sc_delseg = self._btn("删选中段", "删除选中的分段（或选中顶点后按 Delete）", slot=self._sc_del_seg)
        self.btn_sc_saver = self._btn("保存路线", "把当前分段保存到路线库（含合成结果）", slot=self._sc_save_route)
        r4.addWidget(self.btn_sc_rev); r4.addWidget(self.btn_sc_delseg); r4.addWidget(self.btn_sc_saver)
        l2.addLayout(r4)
        self.lb_sc_info = QtWidgets.QLabel("编辑：左键拖动顶点=移动 · 双击线段=插入点 · 右键顶点/Delete=删点 · "
                                           "空白处按住左键拖=画新分段 · 右键点段/点顶点=选中 · 右键拖动=平移 · 滚轮=缩放")
        self.lb_sc_info.setWordWrap(True)
        self.lb_sc_info.setStyleSheet("color:#8fb0bc; font-size:11px;")
        l2.addWidget(self.lb_sc_info)
        r5 = QtWidgets.QHBoxLayout()
        self.btn_sc_preview = self._btn("预览规划", "用固定场景算一遍「从当前位置沿这条路线到终点」的规划路径（只画线，不走）",
                                        slot=self._sc_preview)
        self.btn_sc_walk = self._btn("沿此路线走", "★ 真机必须先勾「走路确认」；把合成后的路线交给导航"
                                                 "（贴合路线 + 实时避障，移动障碍照样绕）",
                                     slot=self._sc_walk_route)
        r5.addWidget(self.btn_sc_preview); r5.addWidget(self.btn_sc_walk)
        l2.addLayout(r5)
        pv.addWidget(g2)
        pv.addStretch(1)
        lay.addWidget(panel)

        self.vw_sc = MapView2D()
        self.vw_sc.goalClicked.connect(self._on_sc_view_click)
        self.vw_sc.segsEdited.connect(self._sc_on_edited)
        lay.addWidget(self.vw_sc, 1)
        self.tabs.currentChanged.connect(self._on_tab_changed)

        self._sc_scene = ""
        self._sc_route = None
        self._sc_editing = False
        self._sc_offline_gm = None
        self._sc_bg_ver = None
        self._sc_wired = False
        self._sc_refresh_lists()
        self._sc_set_label()
        return page

    # ---------------- 场景与路线：辅助 ----------------
    def _sc_gm(self):
        if self.runner is not None:
            return self.runner.gm
        return self._sc_offline_gm

    def _sc_refresh_lists(self):
        """刷新场景/路线列表（保持当前选中项）。"""
        try:
            cur_s = self._sc_scene
            self.lst_scenes.clear()
            for s in SS.list_scenes():
                it = QtWidgets.QListWidgetItem(
                    f"{s.get('name', '?')}  ·  {s.get('occ_n', 0)} 障碍格  ·  {s.get('created', '')}")
                it.setData(QtCore.Qt.UserRole, s.get("file") or (s.get("name", "") + ".npz"))
                self.lst_scenes.addItem(it)
                if s.get("name") == cur_s:
                    self.lst_scenes.setCurrentItem(it)
            cur_r = self._sc_route.get("id") if isinstance(self._sc_route, dict) else None
            self.lst_routes.clear()
            for r in SS.list_routes():
                comb = r.get("combined") or SS.compose_segments(r.get("segments") or [])
                it = QtWidgets.QListWidgetItem(
                    f"{r.get('name', '?')}  ·  {len(r.get('segments') or [])} 段 / "
                    f"{len(comb)} 点 / {SS.route_length(r.get('segments') or []):.1f} m"
                    + (f"  ·  {r.get('scene')}" if r.get("scene") else ""))
                it.setData(QtCore.Qt.UserRole, r.get("id"))
                self.lst_routes.addItem(it)
                if r.get("id") == cur_r:
                    self.lst_routes.setCurrentItem(it)
        except Exception as e:  # noqa: BLE001
            self._add_log(f"场景/路线列表刷新失败：{e}")

    def _sc_sel_scene_file(self):
        it = self.lst_scenes.currentItem()
        return it.data(QtCore.Qt.UserRole) if it is not None else None

    def _sc_sel_route_id(self):
        it = self.lst_routes.currentItem()
        return it.data(QtCore.Qt.UserRole) if it is not None else None

    def _sc_set_label(self):
        gm = self._sc_gm()
        if self._sc_scene:
            txt = f"当前场景：{self._sc_scene}"
            if gm is not None:
                txt += f"（固定障碍 {int(gm.static_occ.sum()) if gm.static_occ is not None else 0} 格）"
        else:
            txt = "当前场景：（未加载 · 实时建图）"
        r = self._sc_route
        if isinstance(r, dict):
            nseg = len(r.get("segments") or [])
            txt += f"\n编辑路线：{r.get('name', '')} · {nseg} 段" + (" · 编辑中" if self._sc_editing else "")
        try:
            self.lb_sc_scene.setText(txt)
        except Exception:
            pass

    def _sc_on_edited(self, segs):
        """view2d 编辑回调：把分段写回当前 route（并提示段数/长度/缺口）。"""
        r = self._sc_route
        if isinstance(r, dict):
            r["segments"] = [[[float(p[0]), float(p[1])] for p in seg] for seg in (segs or [])]
            r["combined"] = SS.compose_segments(r["segments"])
        self._sc_update_info()

    def _sc_update_info(self):
        r = self._sc_route
        if not isinstance(r, dict):
            return
        segs = r.get("segments") or []
        gaps = SS.gaps_between(segs)
        txt = f"{r.get('name', '')}：{len(segs)} 段 / 总长 {SS.route_length(segs):.1f} m / 合成 {len(r.get('combined') or [])} 点"
        if gaps:
            txt += "  ⚠ 段间有 " + "、".join(f"S{i + 1}前 {g:.2f}m 缺口" for i, g in gaps)
        self.lb_sc_info.setText(txt + "\n" + "\n".join([
            "编辑：左键拖动顶点=移动 · 双击线段=插入点 · 右键顶点/Delete=删点",
            "空白处按住左键拖=画新分段 · 右键拖动=平移 · 滚轮=缩放 · 双击空白=适配",
            "Ctrl+Z=撤销 · 点「合成一条」把多段拼成完整路线 · 点「保存路线」落盘"]))
        self._sc_set_label()
        self._sc_refresh_lists()

    def _sc_ensure_view(self):
        """场景视图与当前 gm/场景对齐（首次或切换地图后调用）。"""
        gm = self._sc_gm()
        if gm is None:
            return
        if self.vw_sc.gm is not gm:
            old = self.vw_sc.gm
            self.vw_sc.set_map(gm)
            self._sc_bg_ver = None
            # 视图只认 gm：若之前是离线 gm 就切到 runner.gm
        if self.vw_sc.edit_scene and gm.static_occ is not None:
            pass
        if not self._sc_wired:
            self._sc_wired = True
        self.vw_sc._bg = None
        self.vw_sc._bg_version = -1
        self._sc_rebuild_bg()

    def _sc_rebuild_bg(self):
        gm = self._sc_gm()
        if gm is None or self.vw_sc.gm is None:
            return
        qimg, ver = self.vw_sc._build_bg_image()
        self.vw_sc.set_bg_image(qimg, ver)
        self._sc_bg_ver = (gm._version, bool(self.vw_sc.edit_scene), gm.scene_name)

    def _on_tab_changed(self, idx):
        if idx == 1:
            self._sc_bg_ver = None
            self._sc_ensure_view()
            self._sc_refresh_lists()
            self._sc_set_label()

    def _refresh_scene_tab(self):
        """主刷新里调：同步机器人位姿 + 场景视图背景（只在场景选项卡可见时重建）。"""
        if not hasattr(self, "vw_sc"):
            return
        gm = self._sc_gm()
        if gm is None:
            return
        if self.vw_sc.gm is not gm:
            self.vw_sc.set_map(gm)
            self._sc_bg_ver = None
        x, y, yaw = 0.0, 0.0, 0.0
        if self.runner is not None:
            try:
                x, y, yaw = self.runner.backend.pose()
            except Exception:
                pass
        self.vw_sc.set_robot(x, y, yaw)
        try:
            visible = self.tabs.currentIndex() == 1
        except Exception:
            visible = True
        gm_ver = (gm._version, bool(self.vw_sc.edit_scene), gm.scene_name)
        if visible and gm_ver != self._sc_bg_ver:
            self._sc_rebuild_bg()
            self._sc_bg_ver = gm_ver

    # ---------------- 场景操作 ----------------
    def _sc_save_scene(self):
        gm = self._sc_gm()
        if gm is None:
            self._add_log("没有地图可保存：先「连接真机」或「载入仿真」扫一圈")
            return
        occ, free = gm.static_layers()
        n_occ = int(occ.sum())
        if n_occ < 10:
            self._add_log("✗ 地图几乎没有障碍，先让雷达扫一圈再保存")
            return
        name = (self.le_sc_name.text() or "").strip() or time.strftime("场景_%m%d_%H%M")
        try:
            meta = SS.save_scene(name, occ, free, res=gm.res, size_m=gm.size_m,
                                 inflate=gm.inflate, note="雷达扫描实时建图保存")
        except Exception as e:  # noqa: BLE001
            self._add_log(f"✗ 保存场景失败：{e}")
            return
        self._add_log(f"✓ 已保存固定场景「{meta['name']}」：{meta['occ_n']} 个障碍格 / {meta['free_n']} 个空闲格")
        self.lb_hint.setText(f"  已保存固定场景：{meta['name']}")
        self._sc_refresh_lists()

    def _sc_load_scene(self):
        fn = self._sc_sel_scene_file()
        if not fn:
            return
        try:
            s = SS.load_scene(fn)
        except Exception as e:  # noqa: BLE001
            self._add_log(f"✗ 读取场景失败：{e}")
            return
        gm = self._sc_gm()
        if gm is None:
            gm = GridMap(res=s["res"], size_m=s["size_m"], inflate=s["inflate"])
            self._sc_offline_gm = gm
        if self.runner is not None:
            # 运行时地图换成固定场景：先把正在走的东西停掉（只 StopMove）
            try:
                if self.runner.driving and not self.runner.paused:
                    self.runner.pause("加载场景")
            except Exception:
                pass
        swapped = False
        if gm.n != s["occ"].shape[0]:
            # 分辨率/尺寸不一致：用场景自带参数新建地图，并同步切换 runner.gm
            gm = GridMap(res=s["res"], size_m=s["size_m"], inflate=s["inflate"])
            if self.runner is not None:
                with self.runner._lock:
                    self.runner.gm = gm
                self.view2d.set_map(gm)
                self._bg_ver = -1
            else:
                self._sc_offline_gm = gm
            swapped = True
        try:
            gm.load_static(s["occ"], s["free"], name=s["name"])
        except Exception as e:  # noqa: BLE001
            self._add_log(f"✗ 加载场景到地图失败：{e}")
            return
        self._sc_scene = s["name"]
        if self.runner is not None:
            with self.runner.gm._lk:
                self.runner.gm.inflate = float(s.get("inflate", gm.inflate))
                self.runner.gm._cost = None
                self.runner.gm._cost_inflate = None
                self.runner.gm._version += 1
            if not swapped:
                self._bg_ver = -1
        self.vw_sc.set_map(gm)
        self.vw_sc.fit_map()
        self._sc_bg_ver = None
        self._sc_set_label()
        self._sc_refresh_lists()
        self._add_log(f"✓ 已加载固定场景「{s['name']}」（固定障碍 {s['occ_n']} 格）→ "
                      "实时点云只在场景上叠加移动障碍，不会打空固定障碍")
        self.lb_hint.setText(f"  固定场景：{s['name']} · 可在右侧画/改记忆路线")

    def _sc_unload_scene(self):
        gm = self._sc_gm()
        if gm is None:
            return
        gm.clear_scene()
        self._sc_scene = ""
        self._bg_ver = -1
        self.vw_sc._bg = None
        self._sc_bg_ver = None
        self._sc_set_label()
        self._sc_refresh_lists()
        self._add_log("已卸载固定场景：回到实时点云建图（旧行为）")

    def _sc_delete_scene(self):
        fn = self._sc_sel_scene_file()
        if not fn:
            return
        ans = QtWidgets.QMessageBox.question(self, "删除场景", f"删除场景文件 {fn} ？（路线文件里的场景名不会自动改）")
        if ans != QtWidgets.QMessageBox.Yes:
            return
        if SS.delete_scene(fn):
            if self._sc_scene and fn.startswith(self._sc_scene):
                self._sc_unload_scene()
            self._add_log(f"已删除场景 {fn}")
            self._sc_refresh_lists()

    # ---------------- 路线操作 ----------------
    def _sc_new_route(self):
        name = (self.le_sc_name.text() or "").strip()
        nm, ok = QtWidgets.QInputDialog.getText(self, "新建路线", "路线名称：",
                                                text=name and f"{name}_巡检" or "巡检路线")
        if not ok or not (nm or "").strip():
            return
        r = SS.new_route(nm.strip(), scene=self._sc_scene)
        r = SS.save_route(r)
        self._sc_route = r
        self._sc_enter_edit(segs=[])
        self._sc_refresh_lists()
        self._add_log(f"✓ 新建路线「{r['name']}」：在右侧 2D 图上按住左键拖出第一段（每段=一次拖拽）")

    def _sc_enter_edit(self, segs=None):
        r = self._sc_route
        self._sc_ensure_view()
        self._sc_editing = True
        self.vw_sc.set_edit_mode(True, segs if segs is not None else (r.get("segments") if r else []))
        self._sc_bg_ver = None
        self.btn_sc_edit.setText("退出编辑")
        self.vw_sc.setFocus()
        self._sc_update_info()

    def _sc_exit_edit(self):
        self._sc_editing = False
        # 保留编辑结果到 route，然后退出编辑模式
        if isinstance(self._sc_route, dict):
            self._sc_route["segments"] = [[[float(p[0]), float(p[1])] for p in seg]
                                          for seg in (self.vw_sc.edit_segs or [])]
            self._sc_route["combined"] = SS.compose_segments(self._sc_route["segments"])
        self.vw_sc.set_edit_mode(False)
        self._sc_bg_ver = None
        self.btn_sc_edit.setText("进入编辑")
        self._sc_update_info()
        self._sc_rebuild_bg()

    def _sc_toggle_edit(self):
        if self._sc_editing:
            self._sc_exit_edit()
        else:
            if not isinstance(self._sc_route, dict):
                rid = self._sc_sel_route_id()
                if rid:
                    self._sc_load_route()
                    return
                self._add_log("先「新建路线」或选中一条路线「载入编辑」")
                return
            self._sc_enter_edit(segs=self._sc_route.get("segments") or [])

    def _sc_load_route(self):
        rid = self._sc_sel_route_id()
        if not rid:
            self._add_log("先在列表里选中一条路线")
            return
        try:
            r = SS.load_route(rid)
        except Exception as e:  # noqa: BLE001
            self._add_log(f"✗ 读取路线失败：{e}")
            return
        # 路线自带场景：若存在且未加载 → 自动加载为固定场景（路线在其上编辑）
        if r.get("scene") and r.get("scene") != self._sc_scene:
            try:
                s = SS.load_scene(r["scene"])
                gm = self._sc_gm()
                if gm is None:
                    gm = GridMap(res=s["res"], size_m=s["size_m"], inflate=s["inflate"])
                    self._sc_offline_gm = gm
                if gm.n == s["occ"].shape[0]:
                    gm.load_static(s["occ"], s["free"], name=s["name"])
                    self._sc_scene = s["name"]
                    self._sc_bg_ver = None
            except Exception:
                pass
        self._sc_route = r
        self._sc_enter_edit(segs=r.get("segments") or [])
        self._add_log(f"载入路线「{r['name']}」：{len(r.get('segments') or [])} 段 · 可拖动/插入/删除顶点")

    def _sc_delete_route(self):
        rid = self._sc_sel_route_id()
        if not rid:
            return
        r = self._sc_route or {}
        nm = r.get("name", rid) if r.get("id") == rid else rid
        ans = QtWidgets.QMessageBox.question(self, "删除路线", f"删除记忆路线「{nm}」？不可恢复")
        if ans != QtWidgets.QMessageBox.Yes:
            return
        if SS.delete_route(rid):
            if isinstance(self._sc_route, dict) and self._sc_route.get("id") == rid:
                self._sc_route = None
                self._sc_exit_edit()
            self._add_log(f"已删除路线 {nm}")
            self._sc_refresh_lists()

    def _sc_save_route(self):
        r = self._sc_route
        if not isinstance(r, dict):
            self._add_log("没有正在编辑的路线")
            return
        r["segments"] = [[[float(p[0]), float(p[1])] for p in seg] for seg in (self.vw_sc.edit_segs or [])]
        r["combined"] = SS.compose_segments(r["segments"]) if r["segments"] else (r.get("combined") or [])
        r["scene"] = r.get("scene") or self._sc_scene
        if not r["segments"]:
            self._add_log("✗ 路线是空的：先画至少一段再保存")
            return
        try:
            r = SS.save_route(r)
            self._sc_route = r
        except Exception as e:  # noqa: BLE001
            self._add_log(f"✗ 保存路线失败：{e}")
            return
        self._add_log(f"✓ 已保存路线「{r['name']}」：{len(r['segments'])} 段 · 合成 {len(r['combined'])} 点 · "
                      f"{SS.route_length(r['segments']):.1f} m")
        self._sc_refresh_lists()

    def _sc_undo(self):
        if self._sc_editing and self.vw_sc.undo():
            self._add_log("已撤销上一步编辑")
        else:
            self._add_log("没有可撤销的编辑")

    def _sc_compose(self):
        if not self._sc_editing:
            self._sc_toggle_edit()
            if not self._sc_editing:
                return
        segs = self.vw_sc.edit_segs
        if len(segs) < 1:
            return
        if len(segs) == 1:
            self._add_log("只有 1 段，已经是完整路线")
            return
        gaps = SS.gaps_between(segs)
        self.vw_sc._push_undo()
        comb = SS.compose_segments(segs)
        self.vw_sc.edit_segs = [[list(p) for p in comb]]
        self.vw_sc.sel = None
        self.vw_sc.sel_seg = 0
        self.vw_sc.segsEdited.emit(self.vw_sc.edit_segs)
        msg = f"✓ 已合成一条路线：{len(comb)} 点 / {SS.route_length([comb]):.1f} m"
        if gaps:
            msg += "（段间有缺口，规划时自动连接并绕障）"
        self._add_log(msg)
        self._sc_update_info()

    def _sc_reverse_seg(self):
        if not self._sc_editing:
            return
        si = self.vw_sc.sel_seg
        if si is None and self.vw_sc.sel is not None:
            si = self.vw_sc.sel[0]
        if si is None and len(self.vw_sc.edit_segs) == 1:
            si = 0
        if si is None or not (0 <= si < len(self.vw_sc.edit_segs)):
            self._add_log("先右键点一下要反向的分段（或选中它的一个顶点）")
            return
        self.vw_sc._push_undo()
        self.vw_sc.edit_segs[si] = list(reversed(self.vw_sc.edit_segs[si]))
        self.vw_sc.segsEdited.emit(self.vw_sc.edit_segs)
        self._add_log(f"分段 S{si + 1} 已反向")

    def _sc_del_seg(self):
        if not self._sc_editing:
            return
        si = self.vw_sc.sel_seg
        if si is None and self.vw_sc.sel is not None:
            si = self.vw_sc.sel[0]
        if si is None and len(self.vw_sc.edit_segs) == 1:
            si = 0
        if si is None or not (0 <= si < len(self.vw_sc.edit_segs)):
            self._add_log("先右键点一下要删除的分段（或选中它的一个顶点）")
            return
        self.vw_sc._push_undo()
        self.vw_sc.edit_segs.pop(si)
        self.vw_sc.sel_seg = None
        self.vw_sc.sel = None
        self.vw_sc.segsEdited.emit(self.vw_sc.edit_segs)
        self._add_log(f"已删除分段 S{si + 1}")

    def _sc_route_pts(self):
        """当前路线用于行走/预览的点列：优先合成结果（没有则现算）。"""
        r = self._sc_route
        if isinstance(r, dict):
            segs = r.get("segments") or []
            if segs:
                comb = r.get("combined") or SS.compose_segments(segs)
                if len(comb) >= 2:
                    return [(float(p[0]), float(p[1])) for p in comb]
        if self.vw_sc.edit_segs:
            comb = SS.compose_segments(self.vw_sc.edit_segs)
            if len(comb) >= 2:
                return [(float(p[0]), float(p[1])) for p in comb]
        return []

    def _sc_preview(self):
        gm = self._sc_gm()
        if gm is None:
            self._add_log("先载入场景/仿真或连接真机")
            return
        pts = self._sc_route_pts()
        if len(pts) < 2:
            self._add_log("路线为空：先画一段或载入路线")
            return
        if self.runner is not None:
            x, y, _ = self.runner.backend.pose()
        else:
            x, y = 0.0, 0.0
        path, err = gm.plan((x, y), pts[-1], allow_unknown=True, route_xy=pts)
        if path is None:
            self._add_log(f"✗ 预览规划失败：{err}")
            return
        self.vw_sc.set_path(path)
        self._add_log(f"预览：{len(path)} 个路点 / {SS.route_length([path]):.1f} m（只画线，没有发速度）")

    def _on_sc_view_click(self, x, y):
        """场景视图里单击空白：仅提示（防误触→不直接出发）。"""
        self.lb_hint.setText(f"  场景视图单击 ({x:+.2f}, {y:+.2f})：编辑模式请按住左键拖画分段")

    def _sc_walk_route(self):
        if self._estop:
            self._add_log("⛔ 急停中：先解除急停")
            return
        if self.runner is None:
            self.lb_state.setText("先载入仿真或连接真机")
            self._add_log("✗ 先连接真机或载入仿真")
            return
        pts = self._sc_route_pts()
        if len(pts) < 2:
            self._add_log("✗ 路线为空：先画一段并「合成一条」/「保存路线」")
            return
        ok, why = self._walk_gate()
        if not ok:
            self.lb_state.setText(f"未起步：{why}")
            self._add_log(f"✗ 未起步：{why}")
            return
        if self._sc_editing:
            self._sc_exit_edit()
        if self.session is not None and self.session.phase in ("searching", "guiding"):
            self.session.abort("人工沿记忆路线走")
        self.runner.set_route(pts)
        self.view2d.set_route(pts)
        nm = self._sc_route.get("name", "记忆路线") if isinstance(self._sc_route, dict) else "记忆路线"
        self.lb_state.setText(f"沿记忆路线「{nm}」走：{len(pts)} 点")
        self._add_log(f"沿记忆路线「{nm}」出发：{len(pts)} 点 · 贴合路线 + 实时避障（固定障碍/移动障碍都避）")
        self.tabs.setCurrentIndex(0)
        self._refresh()

    # ============================================================ 关窗
    def closeEvent(self, ev):
        try:
            self._timer.stop()
            applog.log("=== 窗口关闭：开始收尾（只 StopMove）===", "EVENT")
            try:
                self._stop_depth_cam()
            except Exception:
                pass
            if self.session is not None:
                self.session.close()
            if self.runner is not None:
                self.runner.shutdown()          # 只走 backend.stop() → StopMove
            if self.backend is not None and hasattr(self.backend, "close"):
                self.backend.close()
        except Exception:
            applog.log_exc("closeEvent")
        try:
            applog.log("=== LidarNav 退出 ===", "APP")
            applog.close()
        except Exception:
            pass
        ev.accept()


def main():
    app = QtWidgets.QApplication(sys.argv)
    app.setApplicationName("LidarNav")
    # ★ 2026-12-30：Qt 槽函数里的未捕获异常（PySide6 会吞掉）也要落盘到 crash 日志
    try:
        _orig_excepthook = sys.excepthook

        def _qt_hook(etype, val, tb):
            applog.log_exc("Qt 槽/主线程未捕获异常", (etype, val, tb))
            try:
                _orig_excepthook(etype, val, tb)
            except Exception:
                pass
        sys.excepthook = _qt_hook
    except Exception:
        pass
    font = QtGui.QFont("Microsoft YaHei", 9)
    app.setFont(font)
    w = MainWindow()
    w.show()
    if "--sim" in sys.argv:
        QtCore.QTimer.singleShot(200, w._start_sim)
    if "--detailed" in sys.argv:
        w._mode = "detailed"
        w._apply_mode()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
