# -*- coding: utf-8 -*-
"""复现并验证：急停 → 解除急停 → 重新确认走路 → 再点目标 能否真走。

用假后端 + 真 NavRunner + 真 MainWindow（只把 _refresh 换成可手动调用）。
"""
import sys, time, math
sys.path.insert(0, __import__("os").path.abspath(__import__("os").path.join(__import__("os").path.dirname(__file__), "..", "lidar_nav")))
import numpy as np
from PySide6 import QtWidgets, QtCore
from main import MainWindow
from core.runner import NavRunner


class FakeBackend:
    SPEED_OK = (200, 501, 801, 802)

    def __init__(self):
        self.fsm_val = 802
        self.sent = []          # [(v, w, t)]
        self.stops = 0
        self._pose_t = time.time()
        self._frame_t = time.time()

    def pose(self):
        self._pose_t = time.time()
        return 0.0, 0.0, 0.0

    def frame(self, voxel=0.0, max_points=60000):
        self._frame_t = time.time()
        return np.zeros((0, 3), np.float32), np.zeros(0, np.uint8)

    def cloud_body(self, voxel=0.0, max_points=40000):
        return np.zeros((0, 3), np.float32)

    def fsm(self):
        return self.fsm_val

    def status(self):
        now = time.time()
        return {
            "frame_age_ms": (now - self._frame_t) * 1000,
            "pose_age_ms": (now - self._pose_t) * 1000,
            "fsm": self.fsm_val, "fsm_name": "走跑(本机实测)",
            "low_age_ms": 50.0, "tilt_deg": 1.0, "knee_tau": 5.0, "soc": 70,
            "err": "", "odom_err": "", "stale": False, "pt_rate": 100,
        }

    def send_vel(self, v, w):
        self.sent.append((round(float(v), 3), round(float(w), 3), time.time()))
        return True

    def stop(self):
        self.stops += 1
        self.sent.append((0.0, 0.0, time.time()))

    def bringup_to_walk(self):
        return True, "已在可走态 FSM=802，无需切换"


app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv)
w = MainWindow()
fb = FakeBackend()
r = NavRunner(fb, sim=False)
r.start()
w.backend = fb
w.runner = r
w.is_sim = False
w._refresh = lambda: None
w.btn_arm.setEnabled(True)

# 给一条短路径并让它在走
r.path = [(0.0, 0.0), (0.25, 0.0), (0.5, 0.0)]
r._legs = [(2, (0.5, 0.0))]
r.goal = (0.5, 0.0)
r.driving = True
r.paused = False
r.state = "driving"

# 模拟已确认
w._walk_armed = True
w.btn_arm.setChecked(True)
w._sync_send_ok()

time.sleep(0.7)
print("① 已确认走路时下发:", fb.sent[-3:])
n_move = sum(1 for v, ww, _ in fb.sent if abs(v) > 1e-6 or abs(ww) > 1e-6)
print("   非零速度帧数 =", n_move)
assert n_move > 0, "确认后应发 Move"

# ---- 急停 ----
w._on_estop()
time.sleep(0.4)
print("② 急停后 driving=%s paused=%s state=%s armed=%s send_ok=%s estop=%s" % (
    r.driving, r.paused, r.state, w._walk_armed, r._send_ok, w._estop))
mark = len(fb.sent)
time.sleep(0.5)
after_estop_moves = sum(1 for v, ww, _ in fb.sent[mark:] if abs(v) > 1e-6 or abs(ww) > 1e-6)
print("   急停后仍发非零速度帧数 =", after_estop_moves, " stops=", fb.stops)
assert after_estop_moves == 0, "急停后不应再发速度"
assert not w._walk_armed

# ---- 急停中尝试勾「走路确认」应被拒 ----
w._on_arm_walk(True)
print("③ 急停中勾走路确认 → armed=%s checked=%s" % (w._walk_armed, w.btn_arm.isChecked()))
assert not w._walk_armed, "急停中不应允许勾走路确认"

# ---- 解除急停 ----
w._on_estop_release()
print("④ 解除急停 → armed=%s fsm=%s" % (w._walk_armed, fb.fsm_val))
assert not w._walk_armed, "解除后仍需人工重新确认"

# ---- 重新勾走路确认 ----
w._on_arm_walk(True)
print("⑤ 重勾 → armed=%s send_ok=%s" % (w._walk_armed, r._send_ok))
assert w._walk_armed and r._send_ok, "重勾应成功（FSM=802）"

# ---- 重新给目标（runner.set_goal 需要 gm 规划，这里直接设 plan 更快） ----
r.path = [(0.0, 0.0), (0.25, 0.0), (0.5, 0.0)]
r._legs = [(2, (0.5, 0.0))]
r.goal = (0.5, 0.0)
r.driving = True
r.paused = False
r.state = "driving"
mark = len(fb.sent)
time.sleep(0.7)
moves2 = [x for x in fb.sent[mark:] if abs(x[0]) > 1e-6 or abs(x[1]) > 1e-6]
print("⑥ 解除+重勾后再走：非零速度帧 =", len(moves2), moves2[:2])
assert len(moves2) > 0, "解除急停重勾后应恢复发速度"

# ---- 再测：不再重勾就点目标（应走不了，且给明确原因） ----
w._on_estop(); w._on_estop_release()
print("⑦ 急停→解除（未重勾） armed=%s" % w._walk_armed)
ok, why = w._walk_gate()
print("   _walk_gate →", ok, why)
assert not ok

r.running = False
print("PASS 急停/解除/重勾 恢复路径")
