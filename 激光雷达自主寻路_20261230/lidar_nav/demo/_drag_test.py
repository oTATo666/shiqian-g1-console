# -*- coding: utf-8 -*-
"""合成鼠标事件复现：2D 地图上左键拖拽画多段路线。"""
import os
import sys
import time
import traceback

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)

from PySide6 import QtCore, QtGui, QtWidgets  # noqa: E402

import main as appmain  # noqa: E402


def mk_ev(t, x, y, button, buttons):
    g = QtGui.QCursor.pos()
    return QtGui.QMouseEvent(
        t, QtCore.QPointF(x, y), QtCore.QPointF(g), button, buttons,
        QtCore.Qt.NoModifier)


def drag(w2d, pts_px, n_moves=24):
    x0, y0 = pts_px[0]
    x1, y1 = pts_px[-1]
    app = QtWidgets.QApplication.instance()
    app.sendEvent(w2d, mk_ev(QtCore.QEvent.MouseButtonPress, x0, y0,
                             QtCore.Qt.LeftButton, QtCore.Qt.LeftButton))
    print("  after press: drag_mode=%r len(_route_pts)=%d" % (
        w2d._drag_mode, len(w2d._route_pts)))
    for i in range(1, n_moves + 1):
        t = i / n_moves
        x = x0 + (x1 - x0) * t
        y = y0 + (y1 - y0) * t
        app.sendEvent(w2d, mk_ev(QtCore.QEvent.MouseMove, x, y,
                                 QtCore.Qt.NoButton, QtCore.Qt.LeftButton))
        if i in (1, n_moves // 2, n_moves):
            print("  move %d: len(_route_pts)=%d last=%r" % (
                i, len(w2d._route_pts), w2d._route_pts[-1] if w2d._route_pts else None))
    app.sendEvent(w2d, mk_ev(QtCore.QEvent.MouseButtonRelease, x1, y1,
                             QtCore.Qt.LeftButton, QtCore.Qt.NoButton))
    print("  after release: drag_mode=%r len(_route_pts)=%d" % (
        w2d._drag_mode, len(w2d._route_pts)))


def main():
    app = QtWidgets.QApplication(sys.argv)
    w = appmain.MainWindow()
    w.resize(1500, 900)
    w.show()
    app.processEvents()
    w._start_sim()
    t0 = time.time()
    while w.runner is None and time.time() - t0 < 20:
        app.processEvents()
        time.sleep(0.05)
    assert w.runner is not None, "仿真没加载起来"
    w.runner.backend.reset(0.0, 0.0, 0.0)
    for _ in range(8):
        app.processEvents()
        time.sleep(0.12)
    w._refresh()
    w.view2d.fit_map()
    app.processEvents()

    v2 = w.view2d
    fired = {"route": [], "goal": 0}
    v2.routeDrawn.connect(lambda pts: fired["route"].append(pts))
    v2.goalClicked.connect(lambda x, y: fired.__setitem__("goal", fired["goal"] + 1))

    print("view2d size", v2.width(), v2.height(), "zoom", round(v2.zoom, 2),
          "center", v2.center)

    # 在视图中用世界坐标 (1.0,0.4) -> (2.4,1.4) 拖一条线
    a = v2._to_screen(1.0, 0.4)
    b = v2._to_screen(2.4, 1.4)
    print("world (1.0,0.4)->screen", a, "  (2.4,1.4)->screen", b)
    drag(v2, [a, b], 24)

    print("fired routeDrawn:", len(fired["route"]),
          "pts:", [(round(p[0], 2), round(p[1], 2)) for p in fired["route"][0][:6]] if fired["route"] else None)
    print("fired goalClicked:", fired["goal"])
    s = w.runner.snapshot()
    print("runner: state=%r msg=%r route=%r path_n=%d plan_ver=%d" % (
        s["state"], s["msg"], s["route"], len(s["path"]), s["plan_ver"]))
    print("view2d.route:", [(round(p[0], 2), round(p[1], 2)) for p in v2.route])

    # 再来一次：短拖（80px）
    fired["route"].clear()
    fired["goal"] = 0
    a2 = v2._to_screen(1.2, 1.6)
    b2 = v2._to_screen(1.2 + 80 / v2.zoom, 1.6)
    drag(v2, [a2, b2], 10)
    print("short drag fired routeDrawn:", len(fired["route"]), "goalClicked:", fired["goal"])

    # 3) 单击（不移动 6 px 以上）→ 应发 goalClicked
    fired["route"].clear()
    fired["goal"] = 0
    c = v2._to_screen(2.2, 0.6)
    drag(v2, [c, c], 1)
    print("click fired goalClicked:", fired["goal"], "routeDrawn:", len(fired["route"]))

    w.runner.shutdown()


if __name__ == "__main__":
    try:
        main()
    except Exception:
        traceback.print_exc()
