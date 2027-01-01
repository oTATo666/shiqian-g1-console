# -*- coding: utf-8 -*-
"""枚举 DDS 上的发布者与话题名（纯只读），再对疑似相机话题试订阅。

注意：`ChannelFactoryInitialize(0, "192.168.123.222")` 在本机会报
"does not match an available interface"（网卡名是中文「以太网」），
所以必须用 `ChannelFactoryInitialize(0)` 自动选卡。
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from unitree_sdk2py.core.channel import ChannelFactoryInitialize  # noqa: E402


def main():
    ChannelFactoryInitialize(0)
    print("DDS 已初始化（自动选卡）")

    from cyclonedds.builtin import (  # noqa: E402
        BuiltinDataReader,
        BuiltinTopicDcpsPublication,
        BuiltinTopicDcpsParticipant,
    )
    from cyclonedds.domain import DomainParticipant  # noqa: E402

    dp = DomainParticipant(0)
    r_pub = BuiltinDataReader(dp, BuiltinTopicDcpsPublication)
    r_par = BuiltinDataReader(dp, BuiltinTopicDcpsParticipant)

    print("收集 6 秒…")
    names = {}
    t0 = time.time()
    pubs = set()
    while time.time() - t0 < 6.0:
        for s in r_pub.take(N=200) or []:
            try:
                pubs.add(s.data.topic_name)
            except Exception:  # noqa: BLE001
                pass
        for s in r_par.take(N=200) or []:
            try:
                d = s.data
                names[bytes(d.key).hex()] = d.name
            except Exception:  # noqa: BLE001
                pass
        time.sleep(0.2)

    print()
    print(f"参与进程 {len(names)}:")
    for v in list(names.values())[:20]:
        print(f"   {v}")
    print()
    print(f"发布话题 {len(pubs)}:")
    for nm in sorted(pubs):
        tag = ""
        low = nm.lower()
        if any(k in low for k in ("video", "camera", "image", "img", "stream")):
            tag = "   ← 疑似相机"
        print(f"   {nm}{tag}")
    print()


if __name__ == "__main__":
    main()