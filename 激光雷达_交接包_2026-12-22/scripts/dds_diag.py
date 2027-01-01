# -*- coding: utf-8 -*-
"""Diagnose DDS discovery: participants, publications, subscriptions, topics."""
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
print("CYCLONEDDS_URI =", os.environ["CYCLONEDDS_URI"])

from cyclonedds.builtin import (
    BuiltinDataReader,
    BuiltinTopicDcpsParticipant,
    BuiltinTopicDcpsPublication,
    BuiltinTopicDcpsSubscription,
    BuiltinTopicDcpsTopic,
)
from cyclonedds.domain import DomainParticipant

dp = DomainParticipant(0)
readers = {
    "participant": BuiltinDataReader(dp, BuiltinTopicDcpsParticipant),
    "publication": BuiltinDataReader(dp, BuiltinTopicDcpsPublication),
    "subscription": BuiltinDataReader(dp, BuiltinTopicDcpsSubscription),
    "topic": BuiltinDataReader(dp, BuiltinTopicDcpsTopic),
}

deadline = time.time() + 12.0
counts = {k: 0 for k in readers}
details = {k: [] for k in readers}
while time.time() < deadline:
    for k, r in readers.items():
        try:
            samples = r.take(N=300) or []
        except Exception as e:
            print(f"{k} take error: {e}")
            samples = []
        for s in samples:
            counts[k] += 1
            if len(details[k]) < 600:
                details[k].append(getattr(s, "data", s))
    time.sleep(0.3)

print("\n== counts ==", counts)

print("\n== publications (topic_name / type_name) ==")
pubset = {}
for d in details["publication"]:
    try:
        pubset[d.topic_name] = d.type_name
    except Exception as e:
        print("  ???", e, d)
for n in sorted(pubset):
    print(f"  {n:<44} {pubset[n]}")
print(f"\ntotal unique published topics: {len(pubset)}")

print("\n== participants ==")
for d in details["participant"][:10]:
    try:
        print("  ", d.key)
    except Exception:
        print("  ", d)