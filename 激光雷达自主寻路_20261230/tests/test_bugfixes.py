# -*- coding: utf-8 -*-
"""Regression tests for 2026-12-29 bugfixes (non-Qt, offline)."""
import ast
import importlib
import os
import sys
import threading
import time
import types

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
LIDAR_NAV = os.path.join(ROOT, "lidar_nav")
if LIDAR_NAV not in sys.path:
    sys.path.insert(0, LIDAR_NAV)
if ROOT not in sys.path:
    sys.path.insert(1, ROOT)

from core.gridmap import GridMap
from core.local_avoid import SpeedLimit
from core.real import RealBackend
from core.runner import NavRunner
from core.speed import SPEED_V_BACK


def test_gridmap_fixes():
    # 1) clear() with static scene preserves fixed walls & clears moving/live
    gm = GridMap(res=0.05, size_m=10.0, inflate=0.30)
    wall = np.array([[1.5, y, 0.3] for y in np.linspace(-1.0, 1.0, 40)], np.float32)
    gm.integrate(wall, robot_xy=None)
    st_occ = (gm.occ == 1).copy()
    st_free = (gm.free == 1).copy()
    gm.load_static(st_occ, st_free, name="lab")

    # Add a moving obstacle outside static_occ
    mv = np.array([[-1.0, 0.5, 0.3], [-1.0, 0.55, 0.3]], np.float32)
    gm.integrate(mv, robot_xy=(0.0, 0.0))
    jx, jy = gm.w2c(-1.0, 0.5)
    assert gm.occ[jy, jx] == 1 and gm.moving[jy, jx] > 0.5

    gm.clear()
    assert np.array_equal(gm.occ == 1, st_occ), "clear() must restore static_occ"
    assert gm.moving.max() == 0.0, "clear() must zero moving layer"
    assert gm.occ[jy, jx] == 0, "clear() must remove moving obstacle"
    assert gm.conf[st_occ].min() == gm.OCC_CAP

    # 2) clear() without static scene zeroes all
    gm.clear_scene()
    gm.integrate(wall, robot_xy=None)
    assert gm.occ.sum() > 0
    gm.clear()
    assert gm.occ.sum() == 0 and gm.free.sum() == 0 and gm.conf.sum() == 0

    # 3) _base_layers(allow_unknown=True) excludes unknown cells inside inflation radius
    gm2 = GridMap(res=0.05, size_m=6.0, inflate=0.30)
    wx, wy = gm2.w2c(0.0, 0.0)
    gm2.occ[wy, wx] = 1
    base, cvis = gm2._base_layers(allow_unknown=True)
    # 0.15 m away (3 cells < 6 cell inflate) is unknown and must NOT be walkable
    nx, ny = gm2.w2c(0.15, 0.0)
    assert gm2.free[ny, nx] == 0 and gm2.occ[ny, nx] == 0
    assert base[ny, nx] == 0.0 and not cvis[ny, nx], "unknown inside inflate must be blocked"
    # 1.0 m away (20 cells > 6 cell inflate) is unknown and should be walkable (40.0)
    fx, fy = gm2.w2c(1.0, 0.0)
    assert base[fy, fx] == 40.0 and cvis[fy, fx], "unknown outside inflate should be walkable"

    # 4) Changing inflate invalidates cached cost_grid()
    gm3 = GridMap(res=0.05, size_m=6.0, inflate=0.10)
    gm3.free[:, :] = 1
    gm3.occ[gm3.n // 2, gm3.n // 2] = 1
    c1 = gm3.cost_grid()
    n_walk_1 = int((c1 > 0).sum())
    gm3.inflate = 0.50
    c2 = gm3.cost_grid()
    n_walk_2 = int((c2 > 0).sum())
    assert n_walk_2 < n_walk_1, f"cost_grid cache did not invalidate: {n_walk_1} -> {n_walk_2}"
    print("PASS test_gridmap_fixes")


def test_real_backend_fixes():
    class FakeLoco:
        def __init__(self, fsm):
            self.fsm = fsm

        def GetFsmId(self):
            return 0, self.fsm

        def SetFsmId(self, t):
            self.fsm = t
            return 0

    # 1) status() honours FSM_TTL=5.0
    b = RealBackend(send_vel_enabled=False)
    b._fsm = 200
    b._fsm_t = time.time() - 4.0
    assert b.fsm() == 200
    assert b.status()["fsm"] == 200, "status() must treat 4.0s age as valid under FSM_TTL=5.0"
    b._fsm_t = time.time() - 5.5
    assert b.fsm() is None
    assert b.status()["fsm"] is None, "status() must expire at > FSM_TTL"

    # 2) bringup_to_walk() handles knee_tau=None without TypeError and rejects Damp when upright
    b2 = RealBackend(send_vel_enabled=False)
    b2._probe_loco = FakeLoco(0)
    b2._low_t = time.time()
    b2._tilt = 1.0
    b2._upright = True
    b2._knee_tau = None
    b2._soc = 80
    ok, msg = b2.bringup_to_walk()
    assert (not ok) and "拒绝 Damp" in msg, (ok, msg)
    print("PASS test_real_backend_fixes")


def test_speed_limit_fix():
    lim = SpeedLimit(v_max=0.80, w_max=0.50)
    v, w = lim.apply(-0.5, 0.0, 1.0)
    assert abs(v - (-SPEED_V_BACK)) < 1e-6, f"expected {-SPEED_V_BACK}, got {v}"
    lim2 = SpeedLimit(v_max=0.20, w_max=0.50)
    v2, _ = lim2.apply(-0.5, 0.0, 1.0)
    assert abs(v2 - (-0.10)) < 1e-6, f"expected -0.10, got {v2}"
    print("PASS test_speed_limit_fix")


def test_runner_fixes():
    class DummyBackend:
        def __init__(self):
            self.stops = 0

        def pose(self):
            return 0.0, 0.0, 0.0

        def send_vel(self, v, w):
            return True

        def stop(self):
            self.stops += 1

    b = DummyBackend()
    r = NavRunner(b, sim=True)
    r.gm.free[:, :] = 1

    # 1) set_route clears _manual
    r.set_velocity(0.2, 0.1)
    assert r._manual is True
    r.set_route([(0.0, 0.0), (1.0, 0.0)])
    assert r._manual is False and r._manual_v == 0.0 and r._manual_w == 0.0

    # 2) pause() in manual mode clears _manual & zeroes v, w
    r.set_velocity(0.2, 0.1)
    r.v, r.w = 0.2, 0.1
    r.pause("test")
    assert r._manual is False and r.v == 0.0 and r.w == 0.0

    # 3) resume() from paused/blocked sets driving=True and resets transient/limiter
    r.path = [(0.0, 0.0), (1.0, 0.0)]
    r.state = "blocked"
    r.paused = True
    r.driving = False
    r._replan_n = 4
    r._blocked_transient = True
    r._auto_ok_n = 2
    r.limiter.v = 0.25
    assert r.resume() is True
    assert r.driving is True and r.paused is False and r.state == "driving"
    assert r._replan_n == 0 and r._blocked_transient is False and r._auto_ok_n == 0
    assert r.limiter.v == 0.0

    # 4) Concurrent _aged_add / _view_prune vs clear_view raises no exception
    errs = []

    def writer():
        try:
            pts = np.array([[i * 0.1, 0.2, 0.3] for i in range(40)], np.float32)
            refl = np.zeros(len(pts), np.uint8)
            for _ in range(80):
                r._aged_add(pts, refl, time.time())
                r._view_prune(time.time())
        except Exception as e:
            errs.append(e)

    def clearer():
        try:
            for _ in range(80):
                r.clear_view()
                r.cloud_snapshot()
        except Exception as e:
            errs.append(e)

    t1 = threading.Thread(target=writer)
    t2 = threading.Thread(target=clearer)
    t1.start(); t2.start()
    t1.join(); t2.join()
    assert not errs, f"concurrent cloud errors: {errs}"
    print("PASS test_runner_fixes")


def test_view2d_mocked():
    # Lightweight mock only when PySide6 is unavailable
    captured = {}
    created_mock = False
    try:
        import PySide6  # noqa: F401
    except ImportError:
        created_mock = True
        pyside = types.ModuleType("PySide6")
        qtcore = types.ModuleType("PySide6.QtCore")
        qtgui = types.ModuleType("PySide6.QtGui")
        qtwidgets = types.ModuleType("PySide6.QtWidgets")

        class _Sig:
            def __init__(self, *a):
                pass

        class _QColor:
            def __init__(self, *a):
                self.args = a

        class _QImage:
            Format_RGB888 = 1

            def __init__(self, data, w, h, bpl, fmt):
                arr = np.frombuffer(data, dtype=np.uint8).reshape((h, w, 3)).copy()
                captured["img"] = arr

            def copy(self):
                return self

        class _QWidget:
            def __init__(self, parent=None):
                pass

            def setMinimumSize(self, *a):
                pass

            def setMouseTracking(self, *a):
                pass

            def setFocusPolicy(self, *a):
                pass

            def update(self):
                pass

            def width(self):
                return 600

            def height(self):
                return 600

        class _Qt:
            StrongFocus = 1

        qtcore.Signal = _Sig
        qtcore.Qt = _Qt
        qtgui.QColor = _QColor
        qtgui.QImage = _QImage
        qtwidgets.QWidget = _QWidget
        pyside.QtCore = qtcore
        pyside.QtGui = qtgui
        pyside.QtWidgets = qtwidgets
        sys.modules["PySide6"] = pyside
        sys.modules["PySide6.QtCore"] = qtcore
        sys.modules["PySide6.QtGui"] = qtgui
        sys.modules["PySide6.QtWidgets"] = qtwidgets

    view2d = importlib.import_module("ui.view2d")
    vw = view2d.MapView2D()
    gm = GridMap(res=0.1, size_m=4.0, inflate=0.2)
    # 1) fit_map() detects occ == 1 even when free == 0
    ix, iy = gm.w2c(1.0, 1.0)
    gm.occ[iy, ix] = 1
    vw.set_map(gm)
    vw.fit_map()
    assert abs(vw.center[0] - 1.05) < 0.1 and abs(vw.center[1] - 1.05) < 0.1, vw.center

    if created_mock:
        # 2) No scene: occ == 1 renders BG_OCC_LIVE (250, 92, 66)
        vw.edit_scene = False
        vw._build_bg_image()
        img = captured["img"]
        # Row 0 in QImage is flipped vertically (n - 1 - iy)
        assert tuple(img[gm.n - 1 - iy, ix]) == view2d.BG_OCC_LIVE, img[gm.n - 1 - iy, ix]

        # 3) Scene loaded + edit_scene=False: static(deep red), live(bright red), moving(orange)
        st_occ = np.zeros((gm.n, gm.n), bool)
        st_free = np.ones((gm.n, gm.n), bool)
        fx, fy = gm.w2c(-1.0, 0.0)
        st_occ[fy, fx] = True
        st_free[fy, fx] = False
        gm.load_static(st_occ, st_free, name="s1")

        lx, ly = gm.w2c(0.5, 0.5)
        gm.occ[ly, lx] = 1  # live unsaved obstacle (moving == 0)

        mx, my = gm.w2c(0.8, -0.5)
        gm.occ[my, mx] = 1
        gm.moving[my, mx] = 0.9  # moving obstacle

        vw.edit_scene = False
        vw._build_bg_image()
        img = captured["img"]
        assert tuple(img[gm.n - 1 - fy, fx]) == view2d.BG_OCC_STATIC, "fixed wall color mismatch"
        assert tuple(img[gm.n - 1 - ly, lx]) == view2d.BG_OCC_LIVE, "live color mismatch"
        assert tuple(img[gm.n - 1 - my, mx]) == view2d.BG_OCC_MOVING, "moving color mismatch"

        # 4) Scene loaded + edit_scene=True: ONLY fixed scene (no live, no moving)
        vw.edit_scene = True
        vw._build_bg_image()
        img_ed = captured["img"]
        assert tuple(img_ed[gm.n - 1 - fy, fx]) == view2d.BG_OCC_STATIC
        live_n = np.all(img_ed == view2d.BG_OCC_LIVE, axis=-1).sum()
        mv_n = np.all(img_ed == view2d.BG_OCC_MOVING, axis=-1).sum()
        assert live_n == 0 and mv_n == 0, f"edit_scene leaked live/moving: live={live_n} moving={mv_n}"
    print("PASS test_view2d_mocked")


def test_main_source_checks():
    src = open(os.path.join(LIDAR_NAV, "main.py"), "r", encoding="utf-8").read()
    tree = ast.parse(src)
    assert "grid.addWidget(self.btn_pause2, 2, 0, 1, 2)" in src
    assert 'txt + "\\n" + "\\n".join([' in src
    assert 'txt + "\\n" + "\\\\n".join([' not in src
    assert "if self.runner.paused or self.runner.state in (\"paused\", \"blocked\"):" in src
    assert "want_pause = has_plan and (not self._estop)" in src

    methods = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef):
            methods[node.name] = ast.get_source_segment(src, node)

    assert "if self._estop:" in methods["_on_pause"]
    assert "if self._estop:" in methods["_on_goal"]
    assert "if self._estop:" in methods["_on_route"]
    assert "self.session.abort(" in methods["_on_route"]
    assert "try:" in methods["_on_run_script"] and "json.loads" in methods["_on_run_script"]
    assert "if self._estop:" in methods["_on_load_phase"]
    assert "self._walk_gate()" in methods["_on_load_phase"]
    assert "self.runner.gm = gm" in methods["_sc_load_scene"]
    assert "self.view2d.set_map(gm)" in methods["_sc_load_scene"]
    assert "self._bg_ver = -1" in methods["_sc_load_scene"]
    assert "self._bg_ver = -1" in methods["_sc_unload_scene"]
    assert methods["_refresh"].count("self.backend.status()") == 1
    assert "pose_src" in methods["_refresh"]
    assert "odom_yaw_frozen" in methods["_refresh"]
    assert "pose_valid" in methods["_refresh"]
    print("PASS test_main_source_checks")


if __name__ == "__main__":
    test_gridmap_fixes()
    test_real_backend_fixes()
    test_speed_limit_fix()
    test_runner_fixes()
    test_view2d_mocked()
    test_main_source_checks()
    print("ALL BUGFIX TESTS OK")
