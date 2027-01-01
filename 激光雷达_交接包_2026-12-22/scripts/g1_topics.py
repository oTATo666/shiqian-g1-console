# -*- coding: utf-8 -*-
"""Discover robot DDS topics via builtin publication endpoints (read-only).

Usage:
    python scripts/g1_topics.py 192.168.123.222
"""
import sys
import time

CFG = """<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <Interfaces>
        <NetworkInterface address="$__IF_NAME__$" priority="default" multicast="default"/>
      </Interfaces>
    </General>
  </Domain>
</CycloneDDS>"""


def main():
    ip = sys.argv[1] if len(sys.argv) > 1 else "192.168.123.222"
    from unitree_sdk2py.core import channel

    channel.ChannelConfigHasInterface = CFG
    channel.ChannelFactoryInitialize(0, ip)
    print(f"DDS bound to address={ip}")

    from cyclonedds.builtin import (
        BuiltinDataReader,
        BuiltinTopicDcpsParticipant,
        BuiltinTopicDcpsPublication,
    )
    from cyclonedds.domain import DomainParticipant

    dp = DomainParticipant(0)
    r_pub = BuiltinDataReader(dp, BuiltinTopicDcpsPublication)
    r_par = BuiltinDataReader(dp, BuiltinTopicDcpsParticipant)
    time.sleep(5.0)

    parts = {}
    for s in r_par.take(N=500) or []:
        try:
            d = s.data
            parts[str(d.key[0]) + ":" + str(d.key[1]) + ":" + str(d.key[2])] = d.name
        except Exception:
            pass
    print(f"\nparticipants: {len(parts)}")
    for k, v in list(parts.items())[:12]:
        print(f"  {k}  ->  {v!r}")

    topics = {}
    for s in r_pub.take(N=800) or []:
        try:
            d = s.data
            topics[d.topic_name] = str(d.type_name)
        except Exception:
            pass
    print(f"\n== {len(topics)} published topics ==")
    for n in sorted(topics):
        print(f"  {n:<40} {topics[n]}")

    lidar = [n for n in topics if any(k in n.lower() for k in ("lidar", "cloud", "livox", "scan", "point"))]
    print("\n== lidar-ish ==")
    print("  " + ("\n  ".join(lidar) if lidar else "(none)"))
    return 0


if __name__ == "__main__":
    sys.exit(main())