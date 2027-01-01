# -*- coding: utf-8 -*-
"""List every DDS topic the robot publishes (builtin discovery, read-only).

Usage:
    python scripts/g1_discover_topics.py                # auto-detect adapter
    python scripts/g1_discover_topics.py 192.168.123.222
    python scripts/g1_discover_topics.py 以太网
"""
import sys
import time

from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsTopic
from cyclonedds.domain import DomainParticipant


def bind(iface: str | None):
    """Bind the DDS domain to one interface.

    CycloneDDS on Windows expects the friendly adapter name in <NetworkInterface>,
    but a non-ASCII name (e.g. 以太网) cannot be written into the XML config, so we
    rewrite the template to bind by IPv4 address instead.
    """
    from unitree_sdk2py.core import channel

    if iface is None:
        channel.ChannelFactoryInitialize(0)
        return "auto-determine"

    if iface.count(".") == 3:  # already an address
        channel.ChannelConfigHasInterface = channel.ChannelConfigHasInterface.replace(
            'name="$__IF_NAME__$"', f'address="{iface}"'
        )
        channel.ChannelFactoryInitialize(0, "lo")
        return f"address={iface}"

    try:
        iface.encode("ascii")
    except UnicodeEncodeError:
        raise SystemExit(
            f"adapter name '{iface}' is non-ASCII; pass the IPv4 address instead, "
            "e.g. 192.168.123.222"
        )
    channel.ChannelFactoryInitialize(0, iface)
    return f"name={iface}"


def main():
    iface = sys.argv[1] if len(sys.argv) > 1 else None
    used = bind(iface)
    print(f"DDS bound to: {used}")

    dp = DomainParticipant(0)
    reader = BuiltinDataReader(dp, BuiltinTopicDcpsTopic)
    time.sleep(3.0)  # let discovery settle

    seen = {}
    for _ in range(6):
        samples = reader.take(N=200)
        if not samples:
            time.sleep(0.5)
            continue
        for s in samples:
            try:
                seen[s.data.name] = s.data.type_name
            except Exception:
                pass

    print(f"\n== {len(seen)} topics discovered ==")
    for name in sorted(seen):
        print(f"  {name:<36} {seen[name]}")

    lidar = [n for n in seen if any(k in n.lower() for k in ("lidar", "cloud", "livox", "scan"))]
    print("\n== lidar-ish topics ==")
    print("  " + ("\n  ".join(lidar) if lidar else "(none)"))
    return 0


if __name__ == "__main__":
    sys.exit(main())