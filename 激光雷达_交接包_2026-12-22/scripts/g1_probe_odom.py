# -*- coding: utf-8 -*-
"""Probe odometry / nav related topics on G1 (read-only).

Usage:
    python scripts/g1_probe_odom.py 192.168.123.222
"""
import sys
import time

from unitree_sdk2py.core import channel
from unitree_sdk2py.core.channel import ChannelSubscriber


def bind(ip):
    channel.ChannelConfigHasInterface = channel.ChannelConfigHasInterface.replace(
        'name="$__IF_NAME__$"', f'address="{ip}"'
    )
    channel.ChannelFactoryInitialize(0, "lo")


CANDIDATES = [
    ("rt/slamware_ros_sdk_server_node/odom", "Odometry_"),
    ("rt/odommodestate", "Odometry_"),
    ("rt/odom", "Odometry_"),
    ("rt/lio_sam_ros2/mapping/odometry", "Odometry_"),
    ("rt/utlidar/robot_odom", "Odometry_"),
    ("rt/hispeed_state", None),
    ("rt/lf/bmsstate", None),
]


def main():
    ip = sys.argv[1] if len(sys.argv) > 1 else "192.168.123.222"
    bind(ip)

    from unitree_sdk2py.idl.nav_msgs.msg.dds_ import Odometry_
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import BmsState_

    types = {"Odometry_": Odometry_, "LowState_": LowState_, "BmsState_": BmsState_}

    hits = {}
    last = {}

    for name, tname in CANDIDATES:
        if tname is None:
            continue
        def cb(msg, n=name):
            hits[n] = hits.get(n, 0) + 1
            last[n] = msg
        try:
            ChannelSubscriber(name, types[tname]).Init(cb, 0)
        except Exception as e:  # noqa: BLE001
            print(f"  [skip] {name}: {e}")

    time.sleep(4.0)
    print("\n== odom probe (4s) ==")
    for name, _ in CANDIDATES:
        n = hits.get(name, 0)
        if not n:
            print(f"  [ -- ] {name}")
            continue
        m = last[name]
        try:
            p = m.pose.pose.position
            print(f"  [OK ] {name}  {n} msgs  x={p.x:+.3f} y={p.y:+.3f}")
        except Exception:  # noqa: BLE001
            print(f"  [OK ] {name}  {n} msgs")
    return 0


if __name__ == "__main__":
    sys.exit(main())