# -*- coding: utf-8 -*-
"""建图调试：扫 N 秒，把地图存成 PNG 并打印统计分布。

用法
----
    python scripts/nav_map_probe.py --seconds 10 --out output/nav_map.png
"""
import argparse
import math
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from nav.gridmap import GridMap  # noqa: E402
from nav.sensors import SensorHub, attach_dds  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--out", default="output/nav_map.png")
    ap.add_argument("--res", type=float, default=0.05)
    ap.add_argument("--size", type=float, default=12.0)
    ap.add_argument("--inflation", type=float, default=0.30)
    args = ap.parse_args()

    hub = SensorHub()
    if not hub.start():
        sys.exit("传感器起不来")
    attach_dds(hub)
    t = time.time()
    while time.time() - t < 6.0 and not hub.pose_ready():
        time.sleep(0.1)
    if not hub.pose_ready():
        hub.stop()
        sys.exit("拿不到位姿")

    gm = GridMap(res=args.res, size_x=args.size, size_y=args.size,
                 inflation=args.inflation)

    print("=" * 70)
    print(f"建图 {args.seconds:.0f} s")
    print("=" * 70)

    t0 = time.time()
    last_print = 0
    while time.time() - t0 < args.seconds:
        Wp, _ = hub.cloud_world()
        if len(Wp):
            gm.integrate(Wp)
            px, py, _, _ = hub.pose()
            gm.carve_free((px, py), Wp)
        time.sleep(0.12)
        if time.time() - t0 - last_print > 2.0:
            last_print = time.time() - t0
            s = gm.stats()
            x, y, yaw, _ = hub.pose()
            print(f"  {last_print:4.0f}s  已知{s['known']:>6} 占据{s['occ']:>6} "
                  f"空闲{s['free']:>6}  位姿({x:+.2f},{y:+.2f},{math.degrees(yaw):+.0f}°)")

    s = gm.stats()
    print()
    print(f"最终：已知 {s['known']} 格  占据 {s['occ']}  空闲 {s['free']}")
    print(f"     空闲/占据 = {s['free']/max(1,s['occ']):.2f}（健康的图应该 > 2）")

    # 存图
    occ = gm.occupancy()
    img = np.full(occ.shape, 128, dtype=np.uint8)
    img[occ == 0] = 254       # 空闲 白
    img[occ == 100] = 0       # 占据 黑
    img = np.flipud(img)      # 让 +y 朝上
    os.makedirs(os.path.dirname(os.path.abspath(args.out)) or ".", exist_ok=True)
    cv2.imwrite(args.out, img)
    print(f"\n地图已存：{os.path.abspath(args.out)}  {img.shape[1]}x{img.shape[0]}")

    # 代价图也存一份
    cost = gm.cost_grid()
    cimg = np.flipud(cost)
    cv2.imwrite(args.out.replace(".png", "_cost.png"), cimg)
    print(f"代价图：{os.path.abspath(args.out.replace('.png','_cost.png'))}")

    # 尝试规划一条路，验证地图可规划
    from nav.planner import AStar, path_length
    ast = AStar(gm, allow_unknown=False)
    x, y, yaw, _ = hub.pose()
    # 往正前方 1.5 m 试规划
    gx = x + 1.5 * math.cos(yaw)
    gy = y + 1.5 * math.sin(yaw)
    path, err = ast.plan((x, y), (gx, gy))
    if path:
        print(f"\n✓ 可规划：往正前 1.5 m，{len(path)} 点 / {path_length(path):.2f} m")
        for p in path:
            print(f"   ({p[0]:+.2f}, {p[1]:+.2f})")
    else:
        print(f"\n✗ 规划失败：{err}")

    hub.stop()


if __name__ == "__main__":
    main()