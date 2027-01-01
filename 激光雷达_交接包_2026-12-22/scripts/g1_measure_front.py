# -*- coding: utf-8 -*-
"""从时迁 bridge 取点云 + 画面，测量前方障碍物（纯只读）。

为什么用 bridge 的数据
----------------------
MID360 的点云**只推给一个目标**。时迁的 `sensor_bridge.py` 已经占了 56301，
所以本机再直接 bind 56301 是收不到的（会以为"雷达坏了"，其实雷达好好的）。
bridge 已经把点云缓存下来，用 HTTP 拿即可：
    GET http://127.0.0.1:5011/lidar/cloud   → JSON {"points": [[x,y,z,refl], ...]}
    GET http://127.0.0.1:5011/lidar/state   → 12 扇区最近距离
    GET http://127.0.0.1:5011/video/frame.jpg → 前置相机一帧

坐标系（2026-12-10 实测）
------------------------
雷达装头部，z 朝上，**地面在 z ≈ -0.35**。
前方 = x 正方向。
"""
import json
import sys
import urllib.request

import numpy as np

BASE = "http://127.0.0.1:5011"


def fetch(path, timeout=8.0):
    with urllib.request.urlopen(BASE + path, timeout=timeout) as r:
        return r.read()


def get_cloud():
    raw = fetch("/lidar/cloud")
    d = json.loads(raw)
    P = np.array(d["points"], dtype=np.float32)
    return P, d


def get_sectors():
    d = json.loads(fetch("/lidar/state"))
    return d["data"]


def analyse(P, x_far=2.5):
    print("=" * 76)
    print("前方障碍物测量")
    print("=" * 76)
    print(f"点数 {len(P)}   范围 x[{P[:,0].min():.2f},{P[:,0].max():.2f}]  "
          f"y[{P[:,1].min():.2f},{P[:,1].max():.2f}]  "
          f"z[{P[:,2].min():.2f},{P[:,2].max():.2f}]")

    # 排除地面：z <= -0.10 当地面砍掉
    Q = P[P[:, 2] > -0.10]
    print(f"去掉地面后 {len(Q)} 点")

    # 机器人本体反射：同时距原点很近的点（头/肩/手臂）
    r = np.linalg.norm(P[:, :3], axis=1)
    print(f"距原点 <0.25 m 的点 {int((r < 0.25).sum())} 个（自身反射，应忽略）")

    # 走廊：|y| < 0.42（机身半宽的 1.2 倍），x 从 0.20 起
    cor = Q[(Q[:, 0] > 0.20) & (Q[:, 0] < x_far) & (np.abs(Q[:, 1]) < 0.42)]
    print(f"前方走廊 |y|<0.42, 0.20<x<{x_far}: {len(cor)} 点")
    if len(cor) == 0:
        print("✓ 走廊内没有障碍")
        return None

    xmin = float(cor[:, 0].min())
    print()
    print(f"★ 走廊内最近障碍  x = {xmin:.3f} m")

    # 最近 30 cm 那一片的形状
    near = Q[(Q[:, 0] > xmin - 0.05) & (Q[:, 0] < xmin + 0.30) &
             (np.abs(Q[:, 1]) < 1.20)]
    if len(near):
        yw = float(near[:, 1].max() - near[:, 1].min())
        zh = float(near[:, 2].max() - near[:, 2].min())
        print()
        print("最近障碍（取最近 30 cm 厚度，视野 |y|<1.2）:")
        print(f"   点数 {len(near)}")
        print(f"   x 范围 [{near[:,0].min():.2f}, {near[:,0].max():.2f}]")
        print(f"   y 范围 [{near[:,1].min():.2f}, {near[:,1].max():.2f}]  宽度 {yw:.2f} m")
        print(f"   z 范围 [{near[:,2].min():.2f}, {near[:,2].max():.2f}]  高度 {zh:.2f} m")
        print()
        if yw > 0.70:
            print("   → 判读：**宽物体（桌子/台面/柜子/墙）**")
        elif yw < 0.35:
            print("   → 判读：**窄物体（立柱/腿/人腿）**")
        else:
            print("   → 判读：中等宽度，按障碍物对待")

    # 按 x 分带，看纵深结构
    print()
    print("按 x 深度分带（|y|<0.42 走廊内）:")
    for lo in np.arange(0.2, x_far, 0.2):
        hi = lo + 0.2
        m = (cor[:, 0] >= lo) & (cor[:, 0] < hi)
        n = int(m.sum())
        if n == 0:
            print(f"   x[{lo:.1f},{hi:.1f}) : {n:>6}")
        else:
            zs = cor[m][:, 2]
            print(f"   x[{lo:.1f},{hi:.1f}) : {n:>6} 点   z [{zs.min():+.2f},{zs.max():+.2f}]")
    return xmin


def main():
    print("从时迁 bridge 读传感器（只读，不发运动）")
    try:
        st = get_sectors()
        print(f"雷达：{st['work_state_name']}  {st['points_per_sec']:.0f} 点/秒  "
              f"扇区点数 {st['cloud_points']}  冷却 {st['cloud_age_ms']} ms")
        print(f"扇区最近距离（每 30°）: {[round(s,2) for s in st['sectors']]}")
        print()
    except Exception as e:  # noqa: BLE001
        print(f"⚠ 读 /lidar/state 失败: {e}")

    try:
        P, d = get_cloud()
    except Exception as e:  # noqa: BLE001
        sys.exit(f"✗ 读点云失败: {e}")

    xmin = analyse(P)
    print("=" * 76)
    if xmin is not None:
        print(f"结论：前方 {xmin:.2f} m 有障碍。")
        print(f"     如果现在往前走，{max(0.0, xmin-0.15):.2f} m 内就会接触。")
    return xmin


if __name__ == "__main__":
    main()