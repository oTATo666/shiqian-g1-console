# -*- coding: utf-8 -*-
"""Check CycloneDDS can bind to each local IPv4 and see the robot's participants."""
import socket
import subprocess

import cyclonedds
from cyclonedds.domain import Domain
from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsParticipant

print("cyclonedds", cyclonedds.__version__ if hasattr(cyclonedds, "__version__") else "?")

# list local IPv4 addresses
host = socket.gethostname()
addrs = set()
try:
    for info in socket.getaddrinfo(host, None, socket.AF_INET):
        addrs.add(info[4][0])
except Exception as e:
    print("getaddrinfo fail", e)
addrs.add("127.0.0.1")
print("local IPv4:", sorted(addrs))

CFG = """<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <Interfaces>
        <NetworkInterface address="{ip}" priority="default" multicast="default"/>
      </Interfaces>
      <AllowMulticast>default</AllowMulticast>
    </General>
  </Domain>
</CycloneDDS>"""

for ip in ["192.168.123.222"]:
    print(f"\n== bind {ip} ==")
    try:
        dom = Domain(0, CFG.format(ip=ip))
    except Exception as e:
        print("  domain create FAIL:", e)
        continue
    r = BuiltinDataReader(dom, BuiltinTopicDcpsParticipant)
    import time
    time.sleep(4.0)
    samples = r.take(N=100)
    print(f"  participants seen: {len(samples)}")
    for s in samples:
        try:
            print("   ", s.data.key, s.data.name)
        except Exception:
            print("   ", s)