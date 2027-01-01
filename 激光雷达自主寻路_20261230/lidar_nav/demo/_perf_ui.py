# -*- coding: utf-8 -*-
"""空闲 vs 行驶时的事件循环延迟；snapshot() 耗时；track 长度影响。"""
import os, sys, time
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
from PySide6 import QtCore, QtWidgets  # noqa: E402
import main as appmain  # noqa: E402


def measure(app, sec=4.0):
    stamps = []
    tm = QtCore.QTimer()
    tm.setInterval(16)
    tm.timeout.connect(lambda: stamps.append(time.perf_counter()))
    tm.start()
    t_end = time.time() + sec
    while time.time() < t_end:
        app.processEvents()
        time.sleep(0.004)
    tm.stop()
    gaps = sorted((b - a) * 1000 for a, b in zip(stamps, stamps[1:]))
    if not gaps:
        return None
    return (len(gaps), gaps[len(gaps) // 2], gaps[int(len(gaps) * 0.95)], gaps[-1],
            sum(1 for g in gaps if g > 50))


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
    for _ in range(10):
        app.processEvents()
        time.sleep(0.1)
    print("idle  n,med,p95,max,>50ms:", measure(app, 4.0))
    t = time.perf_counter(); [w.runner.snapshot() for _ in range(20)]
    print("snapshot ms: %.1f  track=%d path=%d" % ((time.perf_counter() - t) * 50,
          len(w.runner.track), len(w.runner.path)))
    w._on_route([(1.4, 0.3), (1.5, 1.0), (0.9, 1.6), (0.2, 1.9)])
    time.sleep(0.5)
    print("drive n,med,p95,max,>50ms:", measure(app, 5.0))
    print("track=%d path=%d loop_ms=%.1f" % (len(w.runner.track), len(w.runner.path),
          w.runner.snapshot()["loop_ms"]))
    w.runner.shutdown()
    print("OK")


if __name__ == "__main__":
    main()
