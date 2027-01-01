# -*- coding: utf-8 -*-
"""界面 _refresh 全路径烟测：起窗口 + 仿真 + 点击目标（含确认）+ _refresh_mode_ui。"""
import os, sys, time
sys.path.insert(0, __import__("os").path.abspath(__import__("os").path.join(__import__("os").path.dirname(__file__), "..", "lidar_nav")))
from PySide6 import QtWidgets
import main as appmain

app = QtWidgets.QApplication(sys.argv)
w = appmain.MainWindow(); w.show(); app.processEvents()
w._start_sim()
t0 = time.time()
while w.runner is None and time.time() - t0 < 20:
    app.processEvents(); time.sleep(0.05)
assert w.runner is not None
for _ in range(3):
    app.processEvents(); time.sleep(0.1); w._refresh()
print("sim mode text:", w.c_mode.text().replace("\n", " | "))
assert "仿真" in w.c_mode.text()
# 仿真模式 _walk_armed 自动 True，点目标应能起步
w._on_goal(2.0, 0.8)
for _ in range(10):
    app.processEvents(); time.sleep(0.1)
s = w.runner.snapshot()
print("仿真 点目标 → state=", s["state"], "driving=", s["driving"])
assert s["driving"] is True or s["state"] in ("driving", "arrived", "planning")
w._stop(); w.runner.shutdown()
print("PASS UI refresh 烟测")
