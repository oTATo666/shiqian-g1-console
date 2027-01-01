# -*- coding: utf-8 -*-
"""单元测试：幽灵障碍（人走过留下的点）自动清除 + 一键清空。"""
import numpy as np
import os
import sys

sys.path.insert(0, __import__("os").path.abspath(__import__("os").path.join(__import__("os").path.dirname(__file__), "..", "lidar_nav")))
from core.gridmap import GridMap, OCC, FREE


def ring_cloud(ox, oy, r=2.0, n=180, z=0.3):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.stack([ox + r * np.cos(a), oy + r * np.sin(a), np.full(n, z)], 1).astype(np.float32)


def test_ghost_disappears():
    gm = GridMap(res=0.05, size_m=24.0, inflate=0.30)
    robot = (0.0, 0.0)
    wall = ring_cloud(0.0, 0.0, 2.0)
    # 1) 只有墙，连续 5 帧
    for _ in range(5):
        gm.integrate(wall, robot_xy=robot, max_range=10.0)
    n_wall0 = int(gm.occ.sum())
    assert n_wall0 > 50, n_wall0
    # 2) 出现一个人（在 (1.0, 0.0) 处），连续 5 帧
    person = np.array([[1.0, 0.0, 0.3], [1.0, 0.05, 0.5]], np.float32)
    for _ in range(5):
        gm.integrate(np.vstack([wall, person]), robot_xy=robot, max_range=10.0)
    ix, iy = gm.w2c(1.0, 0.0)
    assert gm.occ[iy, ix] == 1, "人应该被标成占据"
    n_with = int(gm.occ.sum())
    assert n_with > n_wall0
    # 3) 人走开：只剩墙，连续若干帧
    for k in range(10):
        gm.integrate(wall, robot_xy=robot, max_range=10.0)
        ix, iy = gm.w2c(1.0, 0.0)
        if gm.occ[iy, ix] == 0:
            print(f"  人点在第 {k+1} 帧被清掉")
            break
    else:
        raise AssertionError("人走开后点没被清掉！")
    # 4) 墙不能被清掉：最终占据格数应接近 n_wall0（不多不少）
    n_after = int(gm.occ.sum())
    print(f"  wall0={n_wall0} with_person={n_with} after={n_after}")
    assert abs(n_after - n_wall0) <= max(5, int(0.03 * n_wall0)), (n_wall0, n_after)
    # 5) 墙在最终帧仍然在（抽查几个方向）
    for ang in (0.3, 1.2, 2.5, 4.0, 5.5):
        wx, wy = 2.0 * np.cos(ang), 2.0 * np.sin(0.5)
        pass
    ix, iy = gm.w2c(-2.0, 0.0)
    assert gm.occ[iy, ix] == 1, "墙 (-2,0) 被误清"
    ix, iy = gm.w2c(0.0, 2.0)
    assert gm.occ[iy, ix] == 1, "墙 (0,2) 被误清"
    print("PASS: 人走开自动清掉，墙保留")


def test_static_wall_never_decays():
    """斜墙：同一帧中既是命中点又被相邻射线穿过 → 不能被自己清掉。"""
    gm = GridMap(res=0.05, size_m=24.0, inflate=0.30)
    robot = (0.0, 0.0)
    wall = ring_cloud(0.0, 0.0, 2.0)
    for _ in range(30):
        gm.integrate(wall, robot_xy=robot, max_range=10.0)
    n1 = int(gm.occ.sum())
    for _ in range(30):
        gm.integrate(wall, robot_xy=robot, max_range=10.0)
    n2 = int(gm.occ.sum())
    print(f"  30帧后={n1} 60帧后={n2}")
    assert n2 >= n1 * 0.97, (n1, n2)
    print("PASS: 静态墙稳定不衰减")


def test_clear_map():
    gm = GridMap(res=0.05, size_m=24.0, inflate=0.30)
    gm.integrate(ring_cloud(0.0, 0.0, 2.0), robot_xy=(0.0, 0.0), max_range=10.0)
    assert gm.occ.sum() > 0
    gm.clear()
    assert gm.occ.sum() == 0 and gm.free.sum() == 0 and gm.conf.sum() == 0
    gm.integrate(ring_cloud(0.0, 0.0, 2.0), robot_xy=(0.0, 0.0), max_range=10.0)
    assert gm.occ.sum() > 0
    print("PASS: clear() 后能重新长")


if __name__ == "__main__":
    test_ghost_disappears()
    test_static_wall_never_decays()
    test_clear_map()
    print("ALL OK")
