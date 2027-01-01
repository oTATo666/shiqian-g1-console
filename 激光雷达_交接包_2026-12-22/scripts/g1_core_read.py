# -*- coding: utf-8 -*-
"""Read a few core G1 topics with plain CycloneDDS readers (read-only sanity check)."""
import importlib
import os
import sys
import time

CFG = """<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <Interfaces>
        <NetworkInterface address="{ip}" priority="default" multicast="default"/>
      </Interfaces>
    </General>
  </Domain>
</CycloneDDS>"""

base = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), ".cdds")
os.makedirs(base, exist_ok=True)
cfg = os.path.join(base, "cyclonedds.xml")
with open(cfg, "w", encoding="utf-8") as f:
    f.write(CFG.format(ip="192.168.123.222"))
os.environ["CYCLONEDDS_URI"] = cfg.replace("\\", "/")

from cyclonedds.domain import DomainParticipant
from cyclonedds.sub import DataReader
from cyclonedds.topic import Topic

MAP = {
    "rt/lowstate": ("unitree_sdk2py.idl.unitree_hg.msg.dds_", "LowState_"),
    "rt/lf/bmsstate": ("unitree_sdk2py.idl.unitree_hg.msg.dds_", "BmsState_"),
    "rt/lf/mainboardstate": ("unitree_sdk2py.idl.unitree_hg.msg.dds_", "MainBoardState_"),
    "rt/wirelesscontroller": ("unitree_sdk2py.idl.unitree_go.msg.dds_", "WirelessController_"),
    "rt/state_estimator/fusion_odom": ("unitree_sdk2py.idl.nav_msgs.msg.dds_", "Odometry_"),
}

dp = DomainParticipant(0)
readers = {}
for t, (mod, cls) in MAP.items():
    typ = getattr(importlib.import_module(mod), cls)
    readers[t] = DataReader(dp, Topic(dp, t, typ))

got = {t: 0 for t in readers}
first = {}
deadline = time.time() + 5.0
while time.time() < deadline:
    for t, r in readers.items():
        for s in r.take(N=20) or []:
            got[t] += 1
            if t not in first and s is not None:
                first[t] = s
    time.sleep(0.05)

print("== read check (5s) ==")
for t in readers:
    print(f"  {t:<34} {got[t]:>4} msgs")

ls = first.get("rt/lowstate")
if ls is not None:
    print(f"\nLowState: mode_machine={ls.mode_machine} tick={ls.tick} motors={len(ls.motor_state)}")
    print(f"  imu rpy(deg) = {[round(v*57.2958,2) for v in ls.imu_state.rpy]}")

b = first.get("rt/lf/bmsstate")
if b is not None:
    print(f"\nBmsState: soc={getattr(b,'soc',None)} current={getattr(b,'current',None)} voltage={getattr(b,'voltage',None)}")

mb = first.get("rt/lf/mainboardstate")
if mb is not None:
    print(f"\nMainBoardState fields: {[f for f in dir(mb) if not f.startswith('_')][:14]}")