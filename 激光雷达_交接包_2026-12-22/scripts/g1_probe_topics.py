# -*- coding: utf-8 -*-
"""Probe candidate DDS topics: subscribe for a few seconds, report what arrived.

Read-only. Never publishes.

Usage:
    python scripts/g1_probe_topics.py 192.168.123.222 rt/lowstate rt/utlidar/cloud
"""
import sys
import time

from unitree_sdk2py.core import channel
from unitree_sdk2py.core.channel import ChannelSubscriber
from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_


def bind(iface):
    channel.ChannelConfigHasInterface = channel.ChannelConfigHasInterface.replace(
        'name="$__IF_NAME__$"', f'address="{iface}"'
    )
    channel.ChannelFactoryInitialize(0, "lo")


TYPES = {
    "rt/lowstate": LowState_,
    "rt/sportmodestate": SportModeState_,
    "rt/utlidar/cloud": PointCloud2_,
    "rt/utlidar/cloud_deskewed": PointCloud2_,
    "rt/utlidar/registered_cloud": PointCloud2_,
    "rt/lidar_state": None,
}


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    bind(sys.argv[1])

    topics = sys.argv[2:] or list(TYPES)
    hits = {t: 0 for t in topics}
    last = {}

    def make_cb(t):
        def cb(msg):
            hits[t] += 1
            last[t] = msg
        return cb

    for t in topics:
        typ = TYPES.get(t)
        if typ is None:
            continue
        try:
            ChannelSubscriber(t, typ).Init(make_cb(t), 0)
        except Exception as e:
            print(f"  [skip] {t}: {e}")

    time.sleep(4.0)
    print("\n== result (4s window) ==")
    for t in topics:
        msg = last.get(t)
        if hits[t]:
            extra = ""
            if hasattr(msg, "width"):
                extra = f" width={msg.width} point_step={msg.point_step} fields={[f.name for f in msg.fields]}"
            elif hasattr(msg, "motor_state"):
                extra = f" tick={msg.tick} mode_machine={msg.mode_machine}"
            print(f"  [OK ] {t:<32} {hits[t]:>5} msgs{extra}")
        else:
            print(f"  [ -- ] {t:<32} no data")
    return 0


if __name__ == "__main__":
    sys.exit(main())