"""烟测 lite3_cam/main.py：真实启 Gor，3秒后保存窗口截图并退出（不依赖真实设备也行）。"""
import os, sys, time
sys.path.insert(0, r"D:/DATAWORK/G1/lite3_cam")
os.environ.setdefault("QT_QPA_PLATFORM", "windows")

from PySide6 import QtCore, QtWidgets, QtGui
import camcore as cc
cc.tune_cv_threads(1)

import main as M

app = QtWidgets.QApplication(sys.argv)
w = M.MainWindow()
w.show()
app.processEvents()

def snap():
    try:
        pm = w.grab()
        out = r"D:/tmp/lite3cam_ui.png"
        pm.save(out)
        print("UI_GRAB_SAVED", out, pm.width(), pm.height(), flush=True)
        print("STATUS:", w.statusBar().currentMessage(), flush=True)
        print("DEV:\n", w.txt_dev.toPlainText(), flush=True)
        print("UVC_INFO:", w.lbl_uvc_info.text(), flush=True)
    except Exception as e:
        print("grab err", e, flush=True)
    w.close()
    app.quit()

QtCore.QTimer.singleShot(4500, snap)
rc = app.exec()
print("EXIT", rc)

# 额外：纯离屏渲染保存（不依赖窗口是否可见）
import cv2, numpy as np
rs = cc.RsCam(); rs.start()
uv = cc.UvcCam(2); uv.start()
t0 = time.time()
rf = uf = None
while time.time() - t0 < 4.0:
    if rf is None: rf = rs.snapshot()
    if uf is None: uf = uv.snapshot()
    if rf is not None and uf is not None: break
    time.sleep(0.1)
print("RS:", None if rf is None else rf.shape, "frames", rs.frames, "fps", round(rs.fps,1), "err", rs.error)
print("UVC:", None if uf is None else uf.shape, "frames", uv.frames, "fps", round(uv.fps,1), "err", uv.error)
ex = rs.snapshot_extra()
print("EXTRA keys:", list(ex.keys()))
if rf is not None and uf is not None:
    d = ex.get("depth"); ir1 = ex.get("ir1"); ir2 = ex.get("ir2")
    tiles = [rf, cc.depth_to_color(d), ir1, ir2, cv2.resize(uf, (640, 480))]
    tiles = [cv2.cvtColor(t, cv2.COLOR_GRAY2BGR) if t.ndim == 2 else t for t in tiles if t is not None]
    while len(tiles) < 6: tiles.append(np.zeros((480, 640, 3), np.uint8))
    rows = [np.hstack(tiles[i:i+2]) for i in range(0, 6, 2)]
    cv2.imwrite("D:/tmp/lite3cam_compose.jpg", np.vstack(rows))
    print("COMPOSE_SAVED")
    with rs.lock: imu = dict(rs.imu)
    print("IMU:", imu)
rs.stop(); uv.stop()
time.sleep(0.3)
print("done")
