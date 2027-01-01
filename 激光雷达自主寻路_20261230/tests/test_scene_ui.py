# -*- coding: utf-8 -*-
"""「场景与路线」选项卡 界面级烟测（离线，不连机器人，不移动机器人）"""
import os, sys, time, tempfile, shutil
sys.path.insert(0, __import__("os").path.abspath(__import__("os").path.join(__import__("os").path.dirname(__file__), "..", "lidar_nav")))
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6 import QtWidgets, QtCore
import numpy as np
import main as appmain
from core import scene_store as SS
from core.gridmap import GridMap

# 测试用临时目录，避免污染真实 data/
tmp = tempfile.mkdtemp(prefix="ln_ui_")
SS.DATA_DIR = tmp; SS.SCENE_DIR = os.path.join(tmp, "scenes"); SS.ROUTE_DIR = os.path.join(tmp, "routes")

app = QtWidgets.QApplication(sys.argv)
w = appmain.MainWindow()
assert w.tabs.count() == 2 and "场景与路线" in w.tabs.tabText(1)
assert w.tabs.widget(1) is not None

# 造一个离线 gm（不需要 runner）：墙 x=1.5
gm = GridMap(res=0.05, size_m=10.0, inflate=0.30)
pts = np.array([[1.5, y, 0.3] for y in np.linspace(-1.5, 1.5, 80)], np.float32)
pts2 = np.array([[0.0, y - 3.0 + 0.0, 0.3] for y in np.linspace(-4.0, 0.0, 60)], np.float32)  # 别的墙
gm.integrate(np.vstack([pts, np.array([[2.0, y, 0.3] for y in np.linspace(-1.0, 1.0, 30)], np.float32)]), robot_xy=None)
for y in np.linspace(-1.5, 1.5, 40):
    for x in np.linspace(0.0, 1.4, 20):
        ix, iy = gm.w2c(x, y)
        gm.free[iy, ix] = 1
w._sc_offline_gm = gm
w.tabs.setCurrentIndex(1)
app.processEvents()

# 1) 保存固定场景
w.le_sc_name.setText("测试间")
w._sc_save_scene()
assert w.lst_scenes.count() == 1, w.lst_scenes.count()
assert w.lst_scenes.item(0).data(QtCore.Qt.UserRole).endswith(".npz")
# 2) 卸载 → 加载
w._sc_unload_scene(); assert gm.static_occ is None
w.lst_scenes.setCurrentRow(0)
w._sc_load_scene()
assert w._sc_scene == "测试间" and gm.static_occ is not None
assert int(gm.static_occ.sum()) > 20
# 3) 新建路线（跳过对话框：直接构造 route）
r = SS.new_route("巡检A", scene="测试间")
SS.save_route(r); w._sc_route = r; w._sc_enter_edit(segs=[])
assert w.vw_sc.edit_mode
# 用 view2d 的 add_edit_seg 模拟画两段
w.vw_sc.add_edit_seg([(0.0, -1.0), (0.8, -1.0), (1.2, 0.0)])
w.vw_sc.add_edit_seg([(1.2, 0.0), (1.6, 1.0)])
assert len(w._sc_route["segments"]) == 2
w._sc_compose()
assert len(w.vw_sc.edit_segs) == 1 and len(w.vw_sc.edit_segs[0]) == 4, w.vw_sc.edit_segs
w._sc_save_route()
assert w.lst_routes.count() == 1
rr = SS.load_route(w._sc_route["id"])
assert rr["combined"] == [[0.0, -1.0], [0.8, -1.0], [1.2, 0.0], [1.6, 1.0]] or len(rr["combined"]) == 4, rr["combined"]
# 4) 编辑：拖动/插入/删除 + 撤销
w.vw_sc._push_undo(); w.vw_sc.edit_segs[0][1] = (0.7, -1.1); w.vw_sc.segsEdited.emit(w.vw_sc.edit_segs)
assert list(w._sc_route["segments"][0][1]) == [0.7, -1.1], w._sc_route["segments"]
w.vw_sc.undo(); assert list(w._sc_route["segments"][0][1]) == [0.8, -1.0], w._sc_route["segments"]
w._sc_reverse_seg(); assert list(w._sc_route["segments"][0][0]) == [1.6, 1.0], w._sc_route["segments"]
w._sc_reverse_seg()
# 5) 预览规划
w._sc_preview()
path = w.vw_sc.path
assert len(path) >= 2, "预览规划应给出路径"
# 6) 退出编辑
w._sc_exit_edit(); assert (not w.vw_sc.edit_mode) and w.btn_sc_edit.text() == "进入编辑"
# 7) 主视图也应有同样的选项卡结构
assert w.tabs.count() == 2
# 8) 删除路线
w.lst_routes.setCurrentRow(0)
SS.delete_route(w._sc_route["id"]); w._sc_refresh_lists()
w.tabs.setCurrentIndex(0); app.processEvents()

print("PASS 场景与路线 选项卡 UI 烟测（离线）")
w.close()
shutil.rmtree(tmp, ignore_errors=True)
