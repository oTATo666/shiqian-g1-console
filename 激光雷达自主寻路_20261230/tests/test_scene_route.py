# -*- coding: utf-8 -*-
"""固定场景 / 记忆路线 / 固定-移动障碍 单元测试（离线，不连机器人）"""
import os, sys, shutil, tempfile
import numpy as np
sys.path.insert(0, __import__("os").path.abspath(__import__("os").path.join(__import__("os").path.dirname(__file__), "..", "lidar_nav")))
from core.gridmap import GridMap
from core import scene_store as SS

tmp = tempfile.mkdtemp(prefix="ln_test_")
try:
    # ---------- 1) GridMap 固定场景 + 移动障碍 ----------
    gm = GridMap(res=0.05, size_m=10.0, inflate=0.30)
    # 离线建一个静态房间：x=1.5 的墙（沿 y）
    pts = np.array([[1.5, y, 0.3] for y in np.linspace(-1.5, 1.5, 80)], np.float32)
    gm.integrate(pts, robot_xy=None)
    occ_saved = (gm.occ == 1).copy()
    free_saved = (gm.free == 1).copy()
    m = SS.save_scene("test_lab", occ_saved, free_saved, res=gm.res,
                      size_m=gm.size_m, inflate=gm.inflate,
                      note="单测场景", data_dir=tmp)
    assert m["occ_n"] > 20, m
    ls = SS.list_scenes(data_dir=tmp)
    assert ls and ls[0]["name"] == "test_lab", ls
    s = SS.load_scene("test_lab", data_dir=tmp)
    assert s["occ"].shape == (gm.n, gm.n) and s["occ"].sum() == occ_saved.sum()

    # 加载到新地图
    gm2 = GridMap(res=gm.res, size_m=gm.size_m, inflate=gm.inflate)
    gm2.load_static(s["occ"], s["free"], name=s["name"])
    assert int(gm2.occ.sum()) == int(occ_saved.sum())
    assert gm2.scene_name == "test_lab"
    # 固定障碍：实时射线穿过它不得打空
    wall_y = 0.0
    hit_static = np.array([[1.5, wall_y, 0.2]], np.float32)
    gm2.integrate(hit_static, robot_xy=(0.0, 0.0))
    assert gm2.occ[gm2.w2c(1.5, wall_y)[1], gm2.w2c(1.5, wall_y)[0]] == 1
    for _ in range(6):
        gm2.integrate(hit_static, robot_xy=(0.0, 0.0))
    ix, iy = gm2.w2c(1.5, wall_y)
    assert gm2.occ[iy, ix] == 1, "固定障碍被实时打空了！"
    assert gm2.static_occ[iy, ix], "static_occ 丢了"

    # 移动障碍：场景里没有的一块（人站在 (-1.0, 0.5)）
    mv_pt = np.array([[-1.0, 0.5, 0.2], [-1.0, 0.55, 0.2], [-1.02, 0.52, 0.3]], np.float32)
    gm2.integrate(mv_pt, robot_xy=(0.0, 0.0))
    jx, jy = gm2.w2c(-1.0, 0.5)
    assert gm2.occ[jy, jx] == 1, "移动障碍应进入 occ（当前避障）"
    assert gm2.moving[jy, jx] > 0.5, "移动障碍应标 moving"
    mv_before = float(gm2.moving.max())
    # 人走开：不再命中 + 射线打空 → occ 应清掉、moving 归零
    for _ in range(12):
        gm2.integrate(hit_static, robot_xy=(0.0, 0.0))   # 射线从原点扫过，穿不到 -1.0 那边
    # 射线打空只朝命中方向（+x），-1.0 那边不被打空 → 但 conf 会衰减？(不会被穿)
    # 用近点射线强制扫过 (-1,0.5)：加一个更远的命中点在该方向上
    far = np.array([[-2.0, 1.0, 0.2]], np.float32)
    for _ in range(8):
        gm2.integrate(far, robot_xy=(0.0, 0.0))
    assert gm2.occ[jy, jx] == 0, "人走开后移动障碍应自动清掉"
    assert gm2.moving[jy, jx] < 0.1, f"moving 应衰减/归零，实际 {gm2.moving[jy,jx]}"
    # 固定障碍仍在
    assert gm2.occ[iy, ix] == 1, "固定障碍不应被清"

    # clear_moving
    gm2.integrate(mv_pt, robot_xy=(0.0, 0.0))
    nclr = gm2.clear_moving()
    assert nclr >= 1 and gm2.moving.max() == 0.0
    # static_layers / clear_scene
    so, sf = gm2.static_layers()
    assert so.sum() == int(occ_saved.sum())
    gm2.clear_scene()
    assert gm2.static_occ is None and gm2.occ.sum() == 0

    # ---------- 2) 场景存取/删除 ----------
    assert SS.delete_scene("test_lab", data_dir=tmp)
    assert not SS.list_scenes(data_dir=tmp)
    assert not os.path.exists(os.path.join(tmp, "scenes", "test_lab.npz"))

    # ---------- 3) 路线：保存/加载/合成/编辑 ----------
    r = SS.new_route("巡检路线A", scene="test_lab", note="单测")
    r["segments"] = [
        [(0.0, 0.0), (1.0, 0.0)],
        [(1.0, 0.0), (1.0, 1.0)],          # 首尾相接
        [(1.2, 1.0), (2.0, 1.0)],          # 有 0.2 m 缺口
    ]
    r["combined"] = SS.compose_segments(r["segments"])
    assert len(r["combined"]) == 5, r["combined"]
    assert abs(SS.route_length(r["segments"]) - (1.0 + 1.0 + 0.8)) < 1e-6
    gaps = SS.gaps_between(r["segments"], bridge_tol=0.1)
    assert gaps and gaps[0][0] == 2 and abs(gaps[0][1] - 0.2) < 1e-6, gaps
    r2 = SS.save_route(r, data_dir=tmp)
    rr = SS.load_route(r["id"], data_dir=tmp)
    assert rr["name"] == "巡检路线A" and rr["scene"] == "test_lab"
    assert len(rr["segments"]) == 3 and len(rr["combined"]) == 5
    assert rr["segments"][0] == [[0.0, 0.0], [1.0, 0.0]]
    lsr = SS.list_routes(data_dir=tmp)
    assert len(lsr) == 1 and lsr[0]["id"] == r["id"]

    # 编辑纯函数
    assert SS.seg_insert([(0, 0), (2, 0)], 1, (1, 0)) == [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]]
    assert SS.seg_delete([(0, 0), (1, 0), (2, 0)], 1) == [[0.0, 0.0], [2.0, 0.0]]
    assert SS.seg_move([(0, 0), (1, 0)], 1, (5, 5)) == [[0.0, 0.0], [5.0, 5.0]]
    assert SS.seg_reverse([(0, 0), (1, 0)]) == [[1.0, 0.0], [0.0, 0.0]]
    q, d, t = SS.project_to_segment((0.5, 1.0), (0.0, 0.0), (1.0, 0.0))
    assert abs(d - 1.0) < 1e-6 and abs(t - 0.5) < 1e-6 and abs(q[0] - 0.5) < 1e-6
    # 合成时应去重首尾相接点
    comb = SS.compose_segments([[(0, 0), (1, 0)], [(1, 0), (1, 1)]])
    assert comb == [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]], comb
    assert SS.delete_route(r["id"], data_dir=tmp)
    assert SS.list_routes(data_dir=tmp) == []

    print("PASS 场景/路线/固定-移动障碍 单元测试")
finally:
    shutil.rmtree(tmp, ignore_errors=True)
