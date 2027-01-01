# -*- coding: utf-8 -*-
"""G1 前置相机抓图（只读，不发任何运动指令）。

用途
----
避障标定不能只靠雷达点云猜形状。2026-12-10 的教训：
我把「前方 0.41 m 有一片 y 很窄、z 中位 +0.46」判成"吊架立柱"，
实际是**桌子的前沿横棱**，结果把检测起点抬到 0.55 m 把桌子滤掉了，
机器人直接撞上桌子。这次先用视觉把场景看清楚。

G1 的 video hub 与 go2 共用 `videohub` 服务（api 1001 GetImageSample），
SDK 里没有 g1/video 子模块，直接复用 go2 的 VideoClient 即可。

用法
----
    python scripts/g1_snapshot.py                 # 抓 1 张
    python scripts/g1_snapshot.py --n 5 --gap 0.5 # 连抓 5 张
    python scripts/g1_snapshot.py --out out/x.jpg
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from unitree_sdk2py.core.channel import ChannelFactoryInitialize  # noqa: E402
from unitree_sdk2py.go2.video.video_client import VideoClient  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=1, help="抓几张")
    ap.add_argument("--gap", type=float, default=0.6, help="间隔秒")
    ap.add_argument("--out", default=None, help="输出路径（单张时有效）")
    ap.add_argument("--dir", default="output/snap", help="多张时的输出目录")
    args = ap.parse_args()

    outdir = args.dir
    os.makedirs(outdir, exist_ok=True)

    ChannelFactoryInitialize(0)
    client = VideoClient()
    client.SetTimeout(5.0)
    client.Init()

    saved = []
    for k in range(args.n):
        code, data = client.GetImageSample()
        if code != 0:
            print(f"✗ 第 {k+1} 张失败 code={code}")
            print("  可能原因：相机服务未启动 / 被别的进程占用 / 网络问题")
            continue
        buf = np.frombuffer(bytes(data), dtype=np.uint8)
        img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if img is None:
            print(f"✗ 第 {k+1} 张解码失败（{len(data)} 字节）")
            continue
        if args.n == 1 and args.out:
            path = args.out
            os.makedirs(os.path.dirname(os.path.abspath(path)) or ".", exist_ok=True)
        else:
            path = os.path.join(outdir, f"snap_{time.strftime('%H%M%S')}_{k:02d}.jpg")
        cv2.imwrite(path, img)
        saved.append(path)
        h, w = img.shape[:2]
        print(f"✓ {path}   {w}x{h}  {len(data)} 字节")
        if k + 1 < args.n:
            time.sleep(args.gap)

    if not saved:
        sys.exit("一张都没抓到")
    print()
    for p in saved:
        print(os.path.abspath(p))


if __name__ == "__main__":
    main()