# -*- coding: utf-8 -*-
"""Dump string state topics (service status) from the robot, read-only."""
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
from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_

topics = sys.argv[1:] or ["rt/servicestate", "rt/multiplestate", "rt/servicestateactivate"]
dp = DomainParticipant(0)
readers = {t: DataReader(dp, Topic(dp, t, String_)) for t in topics}

print("collecting 6s ...\n")
seen = {t: [] for t in topics}
deadline = time.time() + 6.0
while time.time() < deadline:
    for t, r in readers.items():
        for s in r.take(N=50) or []:
            try:
                if s.data not in seen[t]:
                    seen[t].append(s.data)
            except Exception:
                pass
    time.sleep(0.1)

for t in topics:
    print(f"== {t}  ({len(seen[t])} unique) ==")
    for v in seen[t][:12]:
        print("  ", v[:600])
    print()