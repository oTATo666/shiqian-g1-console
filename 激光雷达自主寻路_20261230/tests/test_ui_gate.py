# -*- coding: utf-8 -*-
"""界面「走路确认」闸逻辑单元测试（不连机器人；用桩状态驱动）。"""
import os, sys
sys.path.insert(0, __import__("os").path.abspath(__import__("os").path.join(__import__("os").path.dirname(__file__), "..", "lidar_nav")))
from PySide6 import QtWidgets
import main as appmain

app = QtWidgets.QApplication(sys.argv)
w = appmain.MainWindow()

FakeR = object()
class StubRunner:
    def __init__(self): self.stopped = 0; self.cleared = 0
    def clear_plan(self): self.cleared += 1
    def clear_manual(self): pass

w.runner = StubRunner()
w.is_sim = False
w.backend = object()
st = {"fsm": 0, "fsm_name": "零力矩", "low_age_ms": 20, "tilt_deg": 1.0, "knee_tau": 0.4, "soc": 50}
w._real_status = lambda: st
w._refresh = lambda: None   # 测试闸逻辑，不刷界面

# 1) 未确认 → 闸拒绝
ok, why = w._walk_gate()
assert (not ok) and "走路确认" in why, (ok, why)
# 2) 确认但 FSM=0 → 勾选被拒（自动取消）
st.update(fsm=0, fsm_name="零力矩")
w._on_arm_walk(True)
assert w._walk_armed is False and w.btn_arm.isChecked() is False, "FSM=0 不应通过确认"
# 3) FSM=200 → 确认通过
st.update(fsm=200, fsm_name="站立平衡")
w._on_arm_walk(True)
assert w._walk_armed is True, "FSM=200 应通过确认"
ok, why = w._walk_gate()
assert ok, why
# 4) 确认后 FSM 掉到 1 → 闸拒绝并自动取消
st.update(fsm=1, fsm_name="阻尼")
ok, why = w._walk_gate()
assert (not ok) and w._walk_armed is False and w.btn_arm.isChecked() is False, why
# 5) 802 也可走
st.update(fsm=802, fsm_name="走跑(本机实测)")
w._on_arm_walk(True); ok, why = w._walk_gate()
assert ok, why
# 6) 急停 / 停止 都会取消确认（stop 要求 backend.stop）
w.backend = type("B", (), {"stop": lambda self: None})()
w._stop()
assert w._walk_armed is False, "停止应取消确认"
print("PASS UI 走路闸逻辑 6 项")
