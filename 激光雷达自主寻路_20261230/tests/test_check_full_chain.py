import os, sys, time
sys.path.insert(0, __import__("os").path.abspath(__import__("os").path.join(__import__("os").path.dirname(__file__), "..", "lidar_nav")))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6 import QtWidgets, QtCore
import main as appmain
from core.sim import SimBackend
from core.runner import NavRunner

app = QtWidgets.QApplication(sys.argv)
w = appmain.MainWindow()
b = SimBackend(__import__("os").path.abspath(__import__("os").path.join(__import__("os").path.dirname(__file__), "..", "lidar_nav", "demo", "scene_lab.json")))
w._ensure_runner(b, sim=True)
w.runner.start()
# 让仿真循环跑起来
t0 = time.time()
while time.time() - t0 < 2.5:
    app.processEvents()
    time.sleep(0.02)
gm = w.runner.gm
print("sim map: occ=%d free=%d" % (int((gm.occ==1).sum()), int((gm.free==1).sum())))
# 固定场景：保存当前地图（仿真里已有墙）
w.tabs.setCurrentIndex(1)
w.le_sc_name.setText("仿真房间")
w._sc_save_scene()
assert w.lst_scenes.count() == 1
# 新建路线并画 2 段（用 view2d 编辑接口）
r = appmain.SS.new_route("仿真巡检", scene="仿真房间")
appmain.SS.save_route(r); w._sc_route = r; w._sc_enter_edit(segs=[])
w.vw_sc.add_edit_seg([(0.0, 0.0), (1.2, 0.0), (2.4, 0.3)])
w.vw_sc.add_edit_seg([(2.4, 0.3), (2.6, 1.6)])
w._sc_compose()
w._sc_save_route()
pts = w._sc_route_pts()
print("route pts:", len(pts))
# 预览规划（场景底图）
w._sc_preview()
print("preview path:", len(w.vw_sc.path))
# 沿路线走（仿真= _walk_gate 通过）
w._sc_walk_route()
print("after walk: state=", w.runner.state, "route=", len(w.runner.route), "driving=", w.runner.driving)
t0 = time.time()
while time.time() - t0 < 3.0:
    app.processEvents(); time.sleep(0.02)
s = w.runner.snapshot()
print("3s later: state=%s pos=(%.2f,%.2f) v=%.2f" % (s["state"], s["x"], s["y"], s["v"]))
w.runner.pause("测试")
# 重新加载场景 → 移动障碍检测（实时点云命中场景外格子 → moving 层）
w.tabs.setCurrentIndex(1); w.lst_scenes.setCurrentRow(0); w._sc_load_scene()
gm = w.runner.gm
assert gm.static_occ is not None, "场景应已加载"
import numpy as np
# 选一个「固定空闲、非固定障碍」的格，模拟有人站在那
ix0, iy0 = gm.w2c(0.5, 0.5)
placed = None
for dy in range(0, 30):
    for dx in range(-15, 16):
        ix, iy = ix0+dx, iy0+dy
        if 0 <= ix < gm.n and 0 <= iy < gm.n and (not gm.static_occ[iy, ix]) and gm.occ[iy, ix] == 0 and gm.free[iy, ix] == 1:
            px, py = gm.c2w(ix, iy)
            gm.integrate(np.array([[px, py, 0.3], [px+0.02, py, 0.3]], np.float32), robot_xy=(0.0, -0.5))
            placed = (ix, iy, px, py)
            break
    if placed: break
assert placed, "找不到可放人的空闲格"
ix, iy, px, py = placed
print("person at (%.2f,%.2f): occ=%d moving=%.2f static=%d" % (px, py, gm.occ[iy,ix], gm.moving[iy,ix], gm.static_occ[iy,ix]))
assert gm.occ[iy, ix] == 1 and gm.moving[iy, ix] > 0.5
# 固定障碍没有被这次 integrate 打空
n_static_after = int(gm.static_occ.sum())
print("static occ unchanged:", n_static_after == w._sc_scene and True or n_static_after, "moving cells:", int((gm.moving > 0.1).sum()))
w.close()
print("PASS full sim chain")
