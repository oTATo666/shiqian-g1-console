# -*- coding: utf-8 -*-
"""List topics the robot SUBSCRIBES to (what we are allowed to publish)."""
import os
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

from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsSubscription
from cyclonedds.domain import DomainParticipant

dp = DomainParticipant(0)
r = BuiltinDataReader(dp, BuiltinTopicDcpsSubscription)
seen = {}
deadline = time.time() + 9.0
while time.time() < deadline:
    for s in r.take(N=500) or []:
        d = getattr(s, "data", s)
        try:
            seen[d.topic_name] = d.type_name
        except Exception:
            pass
    time.sleep(0.3)

print(f"== {len(seen)} subscribed topics ==")
for n in sorted(seen):
    print(f"  {n:<44} {seen[n]}")

hits = [n for n in seen if "lidar" in n.lower() or "utlidar" in n.lower()]
print("\n== lidar-related subscriptions ==")
print("  " + ("\n  ".join(hits) if hits else "(none)"))