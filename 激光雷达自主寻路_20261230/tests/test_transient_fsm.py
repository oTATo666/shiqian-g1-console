# -*- coding: utf-8 -*-
"""验证：FSM 瞬时读不到(None) → blocked（不锁死），恢复 802 后 3 拍自动续走"""
import sys, time
sys.path.insert(0, __import__("os").path.abspath(__import__("os").path.join(__import__("os").path.dirname(__file__), "..", "lidar_nav")))
from core.runner import NavRunner

class B:
    SPEED_OK = (200, 501, 801, 802)
    def __init__(self):
        self.f = 802
        self.moves = []
        self.stops = 0
        self._pose_t = time.time()
    def fsm(self):
        return self.f
    def status(self):
        return {"frame_age_ms": 0, "pose_age_ms": 0}
    def pose(self):
        self._pose_t = time.time()
        return 0.0, 0.0, 0.0
    def frame(self, voxel=0.0, max_points=60000):
        import numpy as np
        return np.zeros((0, 3), np.float32), np.zeros(0, np.uint8)
    def cloud_body(self, **kw):
        import numpy as np
        return np.zeros((0, 3), np.float32)
    def send_vel(self, v, w):
        self.moves.append((v, w))
        return True
    def stop(self):
        self.stops += 1

b = B()
r = NavRunner(b, sim=False)
r.path = [(0.0, 0.0), (0.5, 0.0)]
r._legs = [(1, (0.5, 0.0))]
r.driving = True
r.paused = False
r.state = "driving"
r._send_ok = True
r.start()
time.sleep(0.8)
n1 = len([1 for v, w in b.moves if abs(v) > 1e-6 or abs(w) > 1e-6])
# 模拟 FSM 瞬时读不到
b.f = None
time.sleep(0.6)
st = r.snapshot()
print("① 瞬时读不到: state=%s paused=%s driving=%s v=%.2f msg=%s" % (st["state"], st["paused"], st["driving"], st["v"], st["msg"]))
assert st["state"] == "blocked" and st["paused"] and not st["driving"], "应 blocked 并保留计划"
assert len(r.path) > 0, "计划应保留"
assert r._blocked_transient, "应标记为瞬时"
# 恢复
b.f = 802
time.sleep(0.8)
st2 = r.snapshot()
n2 = len([1 for v, w in b.moves if abs(v) > 1e-6 or abs(w) > 1e-6])
print("② 恢复后: state=%s driving=%s paused=%s 非零帧 %d→%d msg=%s" % (st2["state"], st2["driving"], st2["paused"], n1, n2, st2["msg"]))
assert st2["state"] == "driving" and st2["driving"] and not st2["paused"], "应自动续走"
assert n2 > n1, "恢复后应真的发非零速度"
# 急停/未确认（_send_ok=False）不得自动恢复
r._send_ok = False
time.sleep(0.4)
st3 = r.snapshot()
print("③ _send_ok=False: state=%s msg=%s" % (st3["state"], st3["msg"]))
assert st3["state"] == "blocked" and not r._blocked_transient, "急停/未确认不得标记瞬时"
b.f = 802
time.sleep(0.8)
st4 = r.snapshot()
print("④ 仍 blocked（不自动恢复）: state=%s driving=%s" % (st4["state"], st4["driving"]))
assert st4["state"] == "blocked" and not st4["driving"]
r.shutdown()
print("PASS 瞬时 FSM 抖动 blocked → 恢复自动续走；非瞬时不自动恢复")
