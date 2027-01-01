# -*- coding: utf-8 -*-
"""验证：卡住 blocked(_replan_n=4) → toggle_pause 继续 → _replan_n 归零，不再立刻又 blocked"""
import sys, time
sys.path.insert(0, __import__("os").path.abspath(__import__("os").path.join(__import__("os").path.dirname(__file__), "..", "lidar_nav")))
from core.runner import NavRunner

class B:
    SPEED_OK = (200, 501, 801, 802)
    def __init__(self):
        self.f = 802; self.moves = []; self.stops = 0
    def fsm(self): return self.f
    def status(self): return {"frame_age_ms": 0, "pose_age_ms": 0}
    def pose(self): return 0.0, 0.0, 0.0
    def frame(self, voxel=0.0, max_points=60000):
        import numpy as np
        return np.zeros((0, 3), np.float32), np.zeros(0, np.uint8)
    def cloud_body(self, **kw):
        import numpy as np
        return np.zeros((0, 3), np.float32)
    def send_vel(self, v, w): self.moves.append((v, w)); return True
    def stop(self): self.stops += 1

b = B(); r = NavRunner(b, sim=False)
r.path = [(0.0, 0.0), (0.5, 0.0)]
r._legs = [(1, (0.5, 0.0))]
r._replan_n = 4            # 模拟：急停前已累计 4 次重规划
r.driving = False; r.paused = True; r.state = "blocked"
r._send_ok = True
r.start(); time.sleep(0.5)
print("① 继续前: state=%s paused=%s driving=%s _replan_n=%s" % (r.state, r.paused, r.driving, r._replan_n))
r.toggle_pause()
time.sleep(1.2)
print("② 继续后: state=%s paused=%s driving=%s _replan_n=%s 非零帧=%d" % (
    r.state, r.paused, r.driving, r._replan_n, sum(1 for v, w in b.moves if abs(v) > 1e-6)))
assert r._replan_n == 0, "继续后 _replan_n 应归零"
assert r.state == "driving" and r.driving and not r.paused, "应真的在走"
# 再卡 5 秒：不再立刻 blocked（因为 _replan_n 重新计数，会先重规划 1 次）
r._pos_ref = None; r._move_t = time.time()
time.sleep(1.0)
print("③ 1s 后: state=%s _replan_n=%s" % (r.state, r._replan_n))
assert r.state == "driving", "不应立刻又 blocked"
r.shutdown()
print("PASS 卡住后继续 → 重规划计数归零 → 不会立刻再 blocked")
