# -*- coding: utf-8 -*-
"""细看某个方向上的障碍是什么形状（纯只读）。

用法
----
    python scripts/g1_look_dir.py --dir back
    python scripts/g1_look_dir.py --dir left --far 2.0
"""
import argparse
import json
import math
import urllib.request

import numpy as np

BASE = "http://127.0.0.1:5011"
DIRS = {"front": 0, "left": 90, "back": 180, "right": -90}


def get_cloud():
    with urllib.request.urlopen(BASE + "/lidar/cloud", timeout=6.0) as r:
        d = json.loads(r.read())
    return np.asarray(d["points"], dtype=np.float32)[:, :3]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default="back", choices=list(DIRS))
    ap.add_argument("--far", type=float, default=2.5)
    ap.add_argument("--half-width", type=float, default=0.60,
                    help="横向半宽 m（看这个方向有多宽是空的）")
    args = ap.parse_args()

    P = get_cloud()
    r = np.linalg.norm(P, axis=1)
    Q = P[(P[:, 2] > -0.10) & (P[:, 2] < 1.60) & (r > 0.25)]

    ang = DIRS[args.dir]
    a = math.radians(ang)
    fx, fy = math.cos(a), math.sin(a)
    # 沿该方向的距离 / 横向偏移
    along = Q[:, 0] * fx + Q[:, 1] * fy
    lat = -Q[:, 0] * fy + Q[:, 1] * fx

    print("=" * 72)
    print(f"方向 {args.dir}（{ang:+d}°）细看")
    print("=" * 72)
    print(f"点云 {len(Q)} 点   横向半宽 {args.half_width:.2f} m   纵深 {args.far:.2f} m")

    m = (along > 0.15) & (along < args.far) & (np.abs(lat) < args.half_width)
    sel = Q[m]
    if len(sel) == 0:
        print(f"✓ 这个方向 {args.far:.1f} m 内、横向 ±{args.half_width:.2f} m 完全空")
        return

    al = along[m]
    la = lat[m]
    print(f"  共 {len(sel)} 点   最近 {al.min():.2f} m")
    print()
    print(f"{'纵深段':>14}{'点数':>8}{'横向范围':>20}{'高度范围':>18}")
    print("-" * 72)
    for lo in np.arange(0.15, args.far, 0.20):
        hi = lo + 0.20
        mm = (al >= lo) & (al < hi)
        n = int(mm.sum())
        if n == 0:
            print(f"{lo:6.1f}~{hi:<6.1f}{n:>8}{'—':>20}{'—':>18}")
            continue
        s = sel[mm]
        l0, l1 = la[mm].min(), la[mm].max()
        z0, z1 = s[:, 2].min(), s[:, 2].max()
        print(f"{lo:6.1f}~{hi:<6.1f}{n:>8}"
              f"{f'[{l0:+.2f},{l1:+.2f}]':>20}"
              f"{f'[{z0:+.2f},{z1:+.2f}]':>18}")

    # 最近那批的形状
    dmin = float(al.min())
    near = sel[al < dmin + 0.25]
    if len(near):
        la_n = la[al < dmin + 0.25]
        print()
        print(f"最近障碍（{dmin:.2f} m 起 25 cm 厚）: {len(near)} 点")
        print(f"   横向宽度 {la_n.max()-la_n.min():.2f} m  "
              f"范围 [{la_n.min():+.2f},{la_n.max():+.2f}]")
        print(f"   高度 {near[:,2].min():+.2f}~{near[:,2].max():+.2f} m")
        w = la_n.max() - la_n.min()
        if w > 0.70:
            print("   → 宽物体（桌子/墙/柜子）")
        elif w < 0.35:
            print("   → 窄物体（柱子/椅腿/人腿）")
        else:
            print("   → 中等宽度")
    print("=" * 72)


if __name__ == "__main__":
    main()