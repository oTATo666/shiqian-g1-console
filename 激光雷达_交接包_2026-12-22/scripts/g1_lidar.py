# -*- coding: utf-8 -*-
"""Read G1 DDS topics with a plain CycloneDDS reader (no SDK channel factory).

The SDK's XML config template does not bind on this Windows host, so we point
CycloneDDS at a proper config file through CYCLONEDDS_URI and build the reader
ourselves. The IDL types still come from unitree_sdk2py so field names match.

Usage:
    python scripts/g1_lidar.py --list                    # list all published topics
    python scripts/g1_lidar.py --topic rt/utlidar/cloud  # subscribe and report
"""
import argparse
import os
import sys
import tempfile
import time
import uuid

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


def set_env_config(ip):
    base = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), ".cdds")
    os.makedirs(base, exist_ok=True)
    path = os.path.join(base, "cyclonedds.xml")
    with open(path, "w", encoding="utf-8") as f:
        f.write(CFG.format(ip=ip))
    os.environ["CYCLONEDDS_URI"] = path.replace("\\", "/")
    return path


def list_topics():
    from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsPublication
    from cyclonedds.domain import DomainParticipant

    dp = DomainParticipant(0)
    r = BuiltinDataReader(dp, BuiltinTopicDcpsPublication)
    seen = {}
    deadline = time.time() + 8.0
    while time.time() < deadline:
        for s in r.take(N=300) or []:
            try:
                seen[s.data.topic_name] = str(s.data.type_name)
            except Exception:
                pass
        time.sleep(0.4)

    print(f"== {len(seen)} published topics ==")
    for n in sorted(seen):
        print(f"  {n:<40} {seen[n]}")
    lidar = [n for n in seen if any(k in n.lower() for k in ("lidar", "cloud", "livox", "point", "scan"))]
    print("\n== lidar-ish ==")
    print("  " + ("\n  ".join(lidar) if lidar else "(none)"))
    return seen


def subscribe(topic, seconds):
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.sub import DataReader
    from cyclonedds.topic import Topic

    import importlib

    # map topic -> IDL type
    CANDIDATES = {
        "rt/lowstate": ("unitree_sdk2py.idl.unitree_hg.msg.dds_", "LowState_"),
        "rt/sportmodestate": ("unitree_sdk2py.idl.unitree_go.msg.dds_", "SportModeState_"),
        "rt/utlidar/cloud": ("unitree_sdk2py.idl.sensor_msgs.msg.dds_", "PointCloud2_"),
        "rt/utlidar/cloud_deskewed": ("unitree_sdk2py.idl.sensor_msgs.msg.dds_", "PointCloud2_"),
        "rt/utlidar/registered_cloud": ("unitree_sdk2py.idl.sensor_msgs.msg.dds_", "PointCloud2_"),
    }
    if topic not in CANDIDATES:
        print(f"no IDL mapping for {topic}; add it to CANDIDATES")
        return 1
    mod, cls = CANDIDATES[topic]
    typ = getattr(importlib.import_module(mod), cls)

    dp = DomainParticipant(0)
    t = Topic(dp, topic, typ)
    reader = DataReader(dp, t)
    print(f"subscribed {topic} ({cls}); waiting {seconds}s ...")

    got = 0
    first = None
    deadline = time.time() + seconds
    while time.time() < deadline:
        for s in reader.take(N=20) or []:
            if s is None:
                continue
            got += 1
            if first is None:
                first = s
        time.sleep(0.05)

    print(f"  messages: {got}")
    if first is not None:
        if hasattr(first, "width"):
            print(f"  width={first.width} height={first.height} point_step={first.point_step} "
                  f"row_step={first.row_step} is_dense={first.is_dense}")
            print(f"  fields: {[(f.name, f.offset, f.datatype) for f in first.fields]}")
            print(f"  data bytes: {len(first.data)}")
        elif hasattr(first, "motor_state"):
            print(f"  tick={first.tick} mode_machine={first.mode_machine} joints={len(first.motor_state)}")
        else:
            print(f"  {first}")
    return 0 if got else 2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", default="192.168.123.222")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--topic")
    ap.add_argument("--seconds", type=float, default=5.0)
    a = ap.parse_args()

    set_env_config(a.ip)
    if a.list:
        list_topics()
        return 0
    if not a.topic:
        ap.print_help()
        return 1
    return subscribe(a.topic, a.seconds)


if __name__ == "__main__":
    sys.exit(main())