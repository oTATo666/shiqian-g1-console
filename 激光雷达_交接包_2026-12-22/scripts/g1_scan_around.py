# -*- coding: utf-8 -*-
"""全方位障碍扫描：告诉用户往哪个方向转最空（纯只读）。

雷达 12 个扇区（每 30°）各自给出最近距离。
但扇区最近值会被近处杂物拉低，所以再算一遍"1.2 m 网格内每 30° 扇形的
可达半径"，两者一起看。

用法
----
    python scripts/g1_scan_around.py
    python scripts/g1_scan_around.py --need 1.0    # 要求某方向至少 1.0 m 净空
"""
import argparse
import json
import math
import sys
import urllib.request

import numpy as np

BASE = "http://127.0.0.1:5011"


def get_cloud():
    with urllib.request.urlopen(BASE + "/lidar/cloud", timeout=6.0) as r:
        d = json.loads(r.read())
    return np.asarray(d["points"], dtype=np.float32)[:, :3]


def get_sectors():
    with urllib.request.urlopen(BASE + "/lidar/state", timeout=4.0) as r:
        return json.loads(r.read())["data"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--need", type=float, default=1.0, help="要求净空 m")
    args = ap.parse_args()

    st = get_sectors()
    P = get_cloud()

    print("=" * 74)
    print("全方位障碍扫描")
    print("=" * 74)
    print(f"雷达 {st['work_state_name']}  {st['points_per_sec']:.0f} 点/秒  "
          f"点云 {len(P)} 点  冷却 {st['cloud_age_ms']} ms")

    # 排除地面 + 自身 + **高处平面**
    # ★ 关键：必须砍掉 z>1.10 的点。桌面/台面常高出雷达扫掠面，
    #   会在"最近距离"里冒充障碍。2026-12-10 就因此把正后 4.15 m 的
    #   空旷通道误报成 0.79 m"宽物体"。
    r = np.linalg.norm(P, axis=1)
    Q = P[(P[:, 2] > -0.10) & (P[:, 2] < 1.10) & (r > 0.25)]
    print(f"去掉地面/自身/高处平面后 {len(Q)} 点")

    # 按 30° 扇形统计，x 是前，y 是左
    # 雷达系：x 前，y 左，z 上。朝向角 theta = atan2(y, x)
    th = np.degrees(np.arctan2(Q[:, 1], Q[:, 0]))
    rad = np.linalg.norm(Q[:, :2], axis=1)

    print()
    print("每 30° 扇形的最近距离与 1.5 m 内点数:")
    print(f"{'方位':>8}{'角度范围':>16}{'最近m':>9}{'1.5m内点数':>12}   {'判断':<10}")
    print("-" * 74)

    best = []
    for k in range(12):
        lo = -180 + k * 30
        hi = lo + 30
        m = (th >= lo) & (th < hi)
        n = int(m.sum())
        if n == 0:
            dmin = 99.0
        else:
            dmin = float(rad[m].min())
        name = f"{lo:+d}~{hi:+d}"
        # 名字：0 是正前，+90 是左，-90 是右，180 是后
        cn = ""
        if lo <= 0 < hi:
            cn = "正前"
        elif lo <= 90 < hi:
            cn = "正左"
        elif lo <= -90 < hi or (lo <= -90 + 360 < hi):
            cn = "正右"
        elif lo <= 180 < hi or lo <= -180 < hi:
            cn = "正后"
        judge = ""
        if dmin >= args.need:
            judge = "✓ 够开"
            best.append((dmin, cn or name))
        elif dmin > 0.8:
            judge = "~ 勉强"
        else:
            judge = "✗ 挡"
        print(f"{cn or '':>8}{name:>16}{dmin:>9.2f}{n:>12}   {judge:<10}")

    print("-" * 74)
    if best:
        best.sort(reverse=True)
        print(f"最开阔方向（≥{args.need:.1f} m）：")
        for dmin, nm in best[:4]:
            print(f"   {nm:<8} {dmin:.2f} m")
    else:
        print(f"⛔ 没有任何方向有 {args.need:.1f} m 净空。必须清场。")

    # 四个主方向：横向 ±0.45 m，z 已限 1.10 m（机身高度内）
    print()
    print("四个主方向（走廊 |横向|<0.45 m，机身高度内）:")
    res = []
    for nm, ang in [("正前", 0), ("正左", 90), ("正后", 180), ("正右", -90)]:
        a = math.radians(ang)
        fx, fy = math.cos(a), math.sin(a)
        along = Q[:, 0] * fx + Q[:, 1] * fy
        lat = -Q[:, 0] * fy + Q[:, 1] * fx
        m = (along > 0.20) & (np.abs(lat) < 0.45)
        if m.any():
            d = float(along[m].min())
            n = int(m.sum())
            judge = "✓ 安全" if d >= args.need else ("~ 勉强" if d >= 0.6 else "✗ 挡")
            print(f"   {nm}({ang:+4d}°)  最近 {d:5.2f} m   点数 {n:>5}   {judge}")
            res.append((d, nm, ang))
        else:
            print(f"   {nm}({ang:+4d}°)  0.20~∞ 全空")
            res.append((99.0, nm, ang))
    res.sort(reverse=True)
    print()
    if res and res[0][0] >= args.need:
        d, nm, ang = res[0]
        print(f"★ 最开阔：{nm}（{ang:+d}°），{d:.2f} m 净空 → 往这个方向走")
    else:
        print(f"⛔ 四个主方向都没有 {args.need:.1f} m 净空。必须清场。")
    print("=" * 74)


if __name__ == "__main__":
    main()