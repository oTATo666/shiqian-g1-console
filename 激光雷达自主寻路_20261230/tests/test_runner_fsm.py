# -*- coding: utf-8 -*-
"""验证发送总闸：FSM 不在可走态 / 读不到 FSM / _send_ok=False → 不发 Move，只 StopMove。

（2026-12-28：FSM 闸从 _drive_step 上移到 runner._send_step「速度下发总闸」，
  统一管 自动走 + 导演手动速度；计划保留便于重新确认后续走。）
"""
import sys, time
sys.path.insert(0, __import__("os").path.abspath(__import__("os").path.join(__import__("os").path.dirname(__file__), "..", "lidar_nav")))
import numpy as np
from core.runner import NavRunner


class FakeB:
    SPEED_OK = (200, 501, 801, 802)

    def __init__(self, fsm):
        self.fsm_val = fsm
        self.sent = []
        self.stops = 0
        self._t = time.time()

    def pose(self):
        self._t = time.time()
        return 0.0, 0.0, 0.0

    def frame(self, voxel=0.0, max_points=60000):
        self._t = time.time()
        return np.zeros((0, 3), np.float32), np.zeros(0, np.uint8)

    def cloud_body(self, voxel=0.0, max_points=40000):
        return np.zeros((0, 3), np.float32)

    def fsm(self):
        return self.fsm_val

    def status(self):
        return {"frame_age_ms": 0.0, "pose_age_ms": 0.0, "fsm": self.fsm_val}

    def send_vel(self, v, w):
        self.sent.append((float(v), float(w)))
        return True

    def stop(self):
        self.stops += 1
        self.sent.append((0.0, 0.0))


def mk(fsm):
    b = FakeB(fsm)
    r = NavRunner(b, sim=False)
    r.path = [(0.0, 0.0), (0.25, 0.0), (0.5, 0.0)]
    r._legs = [(2, (0.5, 0.0))]
    r.goal = (0.5, 0.0)
    r.driving = True
    r.paused = False
    r.state = "driving"
    r._send_ok = True
    return b, r


# 1) FSM=1（阻尼）→ 不发 Move，置 blocked，停一次
b, r = mk(1)
r.start()
time.sleep(0.6)
moves = [x for x in b.sent if abs(x[0]) > 1e-6 or abs(x[1]) > 1e-6]
print("FSM=1: moves=%d stops=%d state=%s driving=%s" % (len(moves), b.stops, r.state, r.driving))
assert moves == [], moves
assert r.state == "blocked" and r.driving is False
assert b.stops >= 1 and "不是可走态" in r.msg
assert r.path, "计划应保留（便于重新确认后续走）"
r.running = False
time.sleep(0.15)

# 2) FSM=200 → 正常发 Move
b, r = mk(200)
r.start()
time.sleep(0.7)
moves = [x for x in b.sent if abs(x[0]) > 1e-6]
print("FSM=200: moves=%d v=%.2f state=%s" % (len(moves), r.v, r.state))
assert len(moves) > 0 and r.state == "driving"
r.running = False
time.sleep(0.15)

# 3) fsm() 返回 None（读不到）→ 也必须停
b, r = mk(200)
b.fsm_val = None
r.start()
time.sleep(0.6)
moves = [x for x in b.sent if abs(x[0]) > 1e-6]
print("FSM=None: moves=%d state=%s msg=%s" % (len(moves), r.state, r.msg[:44]))
assert moves == [] and r.state == "blocked"
r.running = False
time.sleep(0.15)

# 4) _send_ok=False（急停/未确认）→ 即使 FSM=200 也不发
b, r = mk(200)
r._send_ok = False
r.start()
time.sleep(0.6)
moves = [x for x in b.sent if abs(x[0]) > 1e-6]
print("send_ok=False: moves=%d state=%s msg=%s" % (len(moves), r.state, r.msg[:44]))
assert moves == [] and r.state == "blocked"
r.running = False

print("PASS runner FSM/发送总闸")
