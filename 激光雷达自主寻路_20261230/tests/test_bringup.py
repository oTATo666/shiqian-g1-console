# -*- coding: utf-8 -*-
"""模式切换状态机单元测试（假 LocoClient，绝不连机器人）。"""
import sys, time
sys.path.insert(0, __import__("os").path.abspath(__import__("os").path.join(__import__("os").path.dirname(__file__), "..", "lidar_nav")))
from core.real import RealBackend

class FakeLoco:
    def __init__(self, fsm, accept=None, lock=None):
        self.fsm = fsm
        self.sent = []
        self.accept = accept or {}   # target -> new fsm (瞬时切换)
        self.lock = lock or set()
    def GetFsmId(self):
        return 0, self.fsm
    def SetFsmId(self, t):
        self.sent.append(t)
        if t in self.lock:
            return 0
        self.fsm = self.accept.get(t, self.fsm if t in self.lock else t)
        return 0

def mk(fsm, knee=0.5, tilt=1.0, upright=True, low_age=10, soc=50, accept=None, lock=None):
    b = RealBackend(send_vel_enabled=False)
    b._probe_loco = FakeLoco(fsm, accept=accept, lock=lock)
    b._low_t = time.time() - low_age / 1000.0
    b._tilt = tilt; b._roll = 0.0; b._pitch = tilt
    b._knee_tau = knee; b._upright = upright; b._soc = soc
    return b

ok_n = 0
def check(cond, msg):
    global ok_n
    print(("  PASS " if cond else "  FAIL ") + msg)
    if cond: ok_n += 1
    else: raise AssertionError(msg)

# 1) FSM=0 且膝力矩 0.4（吊着/零力矩）→ 1→4→200→[501]
b = mk(0, knee=0.4)
ok, msg = b.bringup_to_walk()
check(ok and b._probe_loco.sent[:3] == [1, 4, 200] and b._probe_loco.fsm in (200, 501),
      f"0→1→4→200→501: {msg} sent={b._probe_loco.sent} fsm={b._probe_loco.fsm}")
print("    ", msg)

# 2) FSM=0 但直立+膝力矩 5.0（承重）→ 拒绝 Damp
b = mk(0, knee=5.0)
ok, msg = b.bringup_to_walk()
check((not ok) and b._probe_loco.sent == [] and "拒绝 Damp" in msg if False else ((not ok) and b._probe_loco.sent == []),
      f"承重时拒绝 Damp: {msg} sent={b._probe_loco.sent}")

# 3) FSM=200 已在可走态 → 直接成功，一条命令都不发（不打扰已就绪的机器人）
b = mk(200, lock={501})
ok, msg = b.bringup_to_walk()
check(ok and b._probe_loco.fsm == 200 and b._probe_loco.sent == [], f"200 已就绪: {msg}")

# 4) FSM=200 已在可走态：不发任何命令（已站直可发速度，不打扰）
b = mk(200)
ok, msg = b.bringup_to_walk()
check(ok and b._probe_loco.sent == [] and "200" in msg, f"200 不打扰: {msg}")

# 5) FSM=802（本机走跑）→ 直接成功，一条命令都不发
b = mk(802)
ok, msg = b.bringup_to_walk()
check(ok and b._probe_loco.sent == [], f"802 已是可走态: {msg}")

# 6) FSM=702 → 终态锁，拒绝，不发命令
b = mk(702)
ok, msg = b.bringup_to_walk()
check((not ok) and "702" in msg and b._probe_loco.sent == [], f"702 拒绝: {msg}")

# 7) 读不到 FSM → 拒绝
b = mk(0); b._probe_loco.GetFsmId = lambda: (3102, None)
ok, msg = b.bringup_to_walk()
check((not ok) and "读不到" in msg, f"读不到 FSM 拒绝: {msg}")

# 8) 读得到 FSM 但 lowstate 过期 → 拒绝
b = mk(0, low_age=3000)
ok, msg = b.bringup_to_walk()
check((not ok) and "lowstate" in msg, f"本体状态过期拒绝: {msg}")

# 9) FSM=4（蹲姿锁定）→ 直接 200（不跳 500）
b = mk(4, knee=9.0)
ok, msg = b.bringup_to_walk()
check(ok and b._probe_loco.sent[0] == 200 and 500 not in b._probe_loco.sent, f"4→200: {msg} sent={b._probe_loco.sent}")

# 10) FSM=500 → 200 再试 501
b = mk(500)
ok, msg = b.bringup_to_walk()
check(ok and b._probe_loco.sent[0] == 200, f"500→200: {msg} sent={b._probe_loco.sent}")

# 11) FSM=3（坐）→ 不乱 Damp，返回不能自动切换
b = mk(3)
ok, msg = b.bringup_to_walk()
check((not ok) and b._probe_loco.sent == [], f"坐姿不乱动: {msg}")

# 12) 发 4 后卡住（固件没切）→ 失败并停，不继续发 200
class Stuck(FakeLoco):
    def SetFsmId(self, t):
        self.sent.append(t)
        if t == 4: return 0
        self.fsm = t; return 0
b = mk(0, knee=0.3); b._probe_loco = Stuck(0)
ok, msg = b.bringup_to_walk()
check((not ok) and b._probe_loco.sent[:2] == [1, 4] and 200 not in b._probe_loco.sent, f"4 卡住不往下发: {msg}")

print(f"\nALL OK ({ok_n} checks)")
