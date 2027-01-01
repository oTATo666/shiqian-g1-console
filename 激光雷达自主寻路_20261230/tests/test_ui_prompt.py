# -*- coding: utf-8 -*-
"""验证 _maybe_prompt_mode（只弹一次/只对可自动切态弹/选是调 _on_walk_mode）
与 _safety_supervise（FSM 掉态/本体过期 → 自动取消确认 + 停车 + 保留计划）。"""
import sys, os
sys.path.insert(0, __import__("os").path.abspath(__import__("os").path.join(__import__("os").path.dirname(__file__), "..", "lidar_nav")))
from PySide6 import QtWidgets, QtCore
from main import MainWindow


class StubBackend:
    def __init__(self):
        self.stops = 0
        self.fsm_val = 0
        self.low_age = 100.0

    def stop(self):
        self.stops += 1

    def status(self):
        return {"fsm": self.fsm_val, "fsm_name": "x", "low_age_ms": self.low_age,
                "tilt_deg": 1.0, "knee_tau": 0.2, "soc": 80}

    def fsm(self):
        return self.fsm_val


class StubRunner:
    def __init__(self, b):
        self.backend = b
        self.paused = 0
        self.manual_cleared = 0
        self._manual = True
        self.driving = True
        self._send_ok = True
        self.sent_ok = []

    def snapshot(self):
        return {"driving": self.driving, "paused": bool(self.paused), "path": [(0, 0)]}

    def pause(self, why="暂停"):
        self.paused += 1

    def clear_manual(self):
        self.manual_cleared += 1
        self._manual = False

    def clear_plan(self):
        self.cleared = getattr(self, "cleared", 0) + 1


app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv)
w = MainWindow()
w._refresh = lambda: None
w.is_sim = False
b = StubBackend()
w.backend = b
w.runner = StubRunner(b)
w._sync_send_ok = lambda: None   # 桩：runner 是 StubRunner

calls = []
w._on_walk_mode = lambda: calls.append("walk_mode")

# 1) fsm=3 坐 → 不弹（不能自动切）
w._mode_prompted = False
w._maybe_prompt_mode(3, "坐")
assert calls == [] and not w._mode_prompted, (calls, w._mode_prompted)

# 2) fsm=0 → 弹一次，选 No 不调、标志置位
asked = []
QtWidgets.QMessageBox.question = staticmethod(
    lambda *a, **k: (asked.append(1), QtWidgets.QMessageBox.No)[1])
w._maybe_prompt_mode(0, "零力矩")
assert asked == [1] and calls == [] and w._mode_prompted

# 3) 已弹过不再弹
w._maybe_prompt_mode(1, "阻尼")
assert asked == [1]

# 4) 另一次选 Yes → 调 _on_walk_mode
w._mode_prompted = False
QtWidgets.QMessageBox.question = staticmethod(
    lambda *a, **k: QtWidgets.QMessageBox.Yes)
w._maybe_prompt_mode(4, "蹲姿锁定/起立")
assert calls == ["walk_mode"], calls

# 5) 急停/切换中 不弹
w._mode_prompted = False
w._estop = True
QtWidgets.QMessageBox.question = staticmethod(lambda *a, **k: asked.append(2) or QtWidgets.QMessageBox.Yes)
w._maybe_prompt_mode(0, "零力矩")
assert asked == [1], asked
w._estop = False

# 6) _safety_supervise：已确认 + FSM=200 → 不拦
w._walk_armed = True
b.fsm_val = 200
w._safety_supervise()
assert w._walk_armed, "200 应保持确认"
assert w.runner.paused == 0 and b.stops == 0

# 7) FSM 掉到 1 → 自动取消确认 + 停车（保留计划，不 clear_plan）
b.fsm_val = 1
w._safety_supervise()
assert not w._walk_armed, "FSM=1 应自动取消"
assert w.runner.paused == 1 and b.stops == 1 and getattr(w.runner, "cleared", 0) == 0
assert w.runner.manual_cleared == 1

# 8) 本体过期 → 自动取消 + 停车
w._walk_armed = True
w.runner.paused = 0          # 模拟重新确认后又在走（driving=True + paused=False）
b.fsm_val = 200
b.low_age = 5000.0
w._safety_supervise()
assert not w._walk_armed, "lowstate 过期应自动取消"
assert w.runner.paused == 1 and b.stops == 2

# 9) 已暂停（driving=True 但 paused=True）→ 不重复处理
w._walk_armed = False
w.runner.paused = 3
w._safety_supervise()
assert w.runner.paused == 3, "已暂停不该重复 pause"

print("PASS _maybe_prompt_mode + _safety_supervise 9 项")
