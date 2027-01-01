# -*- coding: utf-8 -*-
"""离屏冒烟：起主窗口 -> 载入仿真 -> 设目标 -> 截图（不需要人看屏幕）。"""
import os
import sys
import time

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
# 默认用本机 windows 平台（GL 才有效）；想离屏可设 QT_QPA_PLATFORM=offscreen

from PySide6 import QtCore, QtGui, QtWidgets  # noqa: E402

import main as appmain  # noqa: E402


def shot(w, path):
    pm = w.grab()
    pm.save(path)
    print("shot", path, pm.width(), pm.height())
    # 单独抓 3D 的 GL 帧缓冲
    try:
        fb = w.view3d.grabFramebuffer()
        p3 = path.replace(".png", "_3d.png")
        fb.save(p3)
        print("shot3d", p3, fb.width(), fb.height())
    except Exception as e:  # noqa: BLE001
        print("grab3d fail:", e)


def main():
    app = QtWidgets.QApplication(sys.argv)
    w = appmain.MainWindow()
    w.resize(1500, 900)
    w.show()
    app.processEvents()
    w._start_sim()
    # 等仿真加载（后台线程）
    t0 = time.time()
    while w.runner is None and time.time() - t0 < 20:
        app.processEvents()
        time.sleep(0.05)
    assert w.runner is not None, "仿真没加载起来"
    print("runner ready, cloud pts", len(w.runner._view_xyz))
    # 把机器人放到房间里一点，让 3D 视图有内容
    w.runner.backend.reset(0.0, 0.0, 0.0)
    for _ in range(6):
        app.processEvents()
        time.sleep(0.12)
    w._refresh()
    shot(w, os.path.join(HERE, "demo", "_ui_0_loaded.png"))

    # 模拟点击 2D 地图上一个可走目标（2.0, 0.8）
    w._on_goal(2.0, 0.8)
    t0 = time.time()
    while time.time() - t0 < 40:
        app.processEvents()
        s = w.runner.snapshot()
        if s["state"] == "arrived":
            break
        time.sleep(0.1)
    s = w.runner.snapshot()
    print("after goal:", s["state"], round(s["x"], 2), round(s["y"], 2), s["msg"])
    w._refresh()
    shot(w, os.path.join(HERE, "demo", "_ui_1_arrived.png"))

    # 画一条多段路线
    w._on_route([(1.5, 0.5), (2.2, 1.2), (1.0, 1.6)])
    time.sleep(1.0)
    app.processEvents()
    w._refresh()
    shot(w, os.path.join(HERE, "demo", "_ui_2_route.png"))

    w.runner.shutdown()
    print("OK")


if __name__ == "__main__":
    main()
