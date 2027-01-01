# -*- coding: utf-8 -*-
"""直接试订阅相机 DDS 话题（纯只读，不发运动指令）。

为什么这么做
------------
`VideoClient()`（服务名 videohub，api 1001）返回 3102 = RPC_ERR_CLIENT_SEND，
即 rt/api/videohub/request 上没有服务应答。但 G1 可能像 go2 一样有
**直接推流**的 DDS 话题：
    rt/frontvideostream   unitree_go::msg::dds_::Go2FrontVideoData_
    rt/videohub/inner
本脚本对这些名字逐个试订阅，谁有数据就打印字节数。

用法
----
    python scripts/g1_cam_probe.py
    python scripts/g1_cam_probe.py --topic rt/videohub/inner
    python scripts/g1_cam_probe.py --topic rt/frontvideostream --save
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from unitree_sdk2py.core.channel import (  # noqa: E402
    ChannelFactoryInitialize, ChannelSubscriber,
)
from unitree_sdk2py.idl.unitree_go.msg.dds_ import Go2FrontVideoData_  # noqa: E402

CANDIDATES = [
    "rt/frontvideostream",
    "rt/videohub/inner",
    "rt/videohub/front",
    "rt/camera/inner",
]

STATE = {}


def make_cb(name):
    def cb(m):
        video = getattr(m, "video720p", None)
        n720 = len(video) if video is not None else -1
        n360 = len(getattr(m, "video360p", []) or []) if hasattr(m, "video360p") else -1
        n180 = len(getattr(m, "video180p", []) or []) if hasattr(m, "video180p") else -1
        d = STATE.setdefault(name, {"n": 0, "t": 0.0, "m": None})
        d["n"] += 1
        d["t"] = time.time()
        d["m"] = (n720, n360, n180)
    return cb


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--topic", default=None, help="只试这一个话题")
    ap.add_argument("--seconds", type=float, default=4.0)
    ap.add_argument("--save", action="store_true", help="把首帧存成 jpg")
    args = ap.parse_args()

    topics = [args.topic] if args.topic else CANDIDATES

    ChannelFactoryInitialize(0)

    subs = []
    for nm in topics:
        try:
            s = ChannelSubscriber(nm, Go2FrontVideoData_)
            s.Init(make_cb(nm), 5)
            subs.append((nm, s))
            print(f"  订阅 {nm}")
        except Exception as e:  # noqa: BLE001
            print(f"  ✗ {nm} 订阅失败: {e}")

    print()
    print(f"观察 {args.seconds:.1f} s …")
    t_end = time.time() + args.seconds
    while time.time() < t_end:
        time.sleep(0.4)

    print()
    print("=" * 70)
    ok = []
    for nm, _ in subs:
        d = STATE.get(nm)
        if d and d["n"] > 0:
            n720, n360, n180 = d["m"]
            print(f"✓ {nm}")
            print(f"   收到 {d['n']} 帧   720p {n720} 字节  360p {n360}  180p {n180}")
            ok.append(nm)
        else:
            print(f"✗ {nm}   无数据")
    print("=" * 70)

    if args.save and ok:
        import cv2
        import numpy as np
        nm = ok[0]
        d = STATE[nm]
        # 重订阅一次拿完整帧
        got = {}

        def cb(m):
            for key in ("video720p", "video360p", "video180p"):
                v = getattr(m, key, None)
                if v is not None and len(v) > 0 and key not in got:
                    got[key] = bytes(v)

        s = ChannelSubscriber(nm, Go2FrontVideoData_)
        s.Init(cb, 5)
        t0 = time.time()
        while time.time() - t0 < 5.0 and not got:
            time.sleep(0.2)
        os.makedirs("output/snap", exist_ok=True)
        for key, buf in got.items():
            img = cv2.imdecode(np.frombuffer(buf, dtype=np.uint8), cv2.IMREAD_COLOR)
            if img is not None:
                p = f"output/snap/cam_{key}.jpg"
                cv2.imwrite(p, img)
                print(f"已保存 {p}  {img.shape[1]}x{img.shape[0]}")
            else:
                print(f"{key} 解码失败（{len(buf)} 字节，可能不是 jpeg）")

    if not ok:
        print()
        print("结论：这些话题都没有数据。相机可能：")
        print("  · 未上电/未启动（时迁控制台里看看）")
        print("  · 需要先用 videohub RPC 打开（但 RPC 现在 3102 不通）")
        print("  · G1 前置相机走的是别的通道")


if __name__ == "__main__":
    main()