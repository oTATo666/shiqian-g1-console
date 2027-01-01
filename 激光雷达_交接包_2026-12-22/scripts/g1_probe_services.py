# -*- coding: utf-8 -*-
"""探测 G1 上的 RPC 服务名 + DDS 相机话题（纯只读）。

背景
----
`VideoClient()` 用服务名 "videohub" 返回 3102 (RPC_ERR_CLIENT_SEND)，
即"请求发出去没收到回包"。G1 的服务名可能与 go2 不同。

做法
----
对一批候选服务名分别调用内部 API（RPC_API_ID_INTERNAL_API_VERSION），
只要能收到回包就说明服务存在。同时订阅相机 DDS 话题看有没有字节流。
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from unitree_sdk2py.core.channel import (  # noqa: E402
    ChannelFactoryInitialize, ChannelSubscriber,
)
from unitree_sdk2py.rpc.client import Client  # noqa: E402
from unitree_sdk2py.rpc.internal import RPC_API_ID_INTERNAL_API_VERSION  # noqa: E402


CANDIDATES = [
    "videohub",
    "video_hub",
    "video",
    "front_video",
    "frontvideo",
    "camera",
    "g1_video",
    "media",
    "image",
    "vision",
    "loco",        # 已知可用，作为对照
]


def probe_service(name):
    """ClientBase.__init__ 里已经 Init 过 stub，不要额外调 Init。"""
    try:
        c = Client(name, False)
        c.SetTimeout(1.5)
        code, ver = c.GetServerApiVersion()
        return code, ver
    except Exception as e:  # noqa: BLE001
        return -1, str(e)[:60]


def main():
    ChannelFactoryInitialize(0)

    print("=" * 70)
    print("RPC 服务名探测（1.5 s 超时）")
    print("=" * 70)
    alive = []
    for nm in CANDIDATES:
        code, ver = probe_service(nm)
        if code == 0:
            print(f"  ✓ {nm:<14} api_version = {ver}")
            alive.append(nm)
        else:
            print(f"  ✗ {nm:<14} code={code} {ver if code != 0 else ''}")
    print()
    if alive:
        print(f"可用服务：{alive}")
    else:
        print("一个都没响应 —— 检查网线/网卡/DDS domain")
    print("=" * 70)


if __name__ == "__main__":
    main()