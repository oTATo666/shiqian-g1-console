# -*- coding: utf-8 -*-
"""用假真机后端测 runner：3D 点阵过期清除 + 2D 地图幽灵清除 + clear_map。"""
import sys, time, math
import numpy as np

sys.path.insert(0, __import__("os").path.abspath(__import__("os").path.join(__import__("os").path.dirname(__file__), "..", "lidar_nav")))
from core.runner import NavRunner


class FakeReal:
    """墙在半径 2 m 处；人先在 (1.0,0)，t>1.2s 后消失。"""
    def __init__(self):
        self.t0 = time.time()
        self.x = self.y = self.yaw = 0.0
        self.stopped = 0
        self.dead = False
        a = np.linspace(0, 2 * math.pi, 180, endpoint=False)
        self.wall = np.stack([2.0 * np.cos(a), 2.0 * np.sin(a),
                              np.full(180, 0.3)], 1).astype(np.float32)

    def pose(self):
        return self.x, self.y, self.yaw

    def frame(self, voxel=0.0, max_points=60000):
        if self.dead:
            return np.zeros((0, 3), np.float32), np.zeros(0, np.uint8)
        pts = self.wall
        if time.time() - self.t0 < 1.2:
            person = np.array([[1.0, 0.0, 0.3], [1.02, 0.03, 0.6],
                               [0.98, -0.02, 0.45]], np.float32)
            pts = np.vstack([pts, person])
        return pts, np.zeros(len(pts), np.uint8)

    def stop(self):
        self.stopped += 1

    def status(self):
        return {"frame_age_ms": 10, "pose_age_ms": 10}


def main():
    b = FakeReal()
    r = NavRunner(b, sim=False)
    assert not r.sim
    r.start()
    # 等人出现(0~1.2s)又走开，再等 3D TTL(2.5s) 过期
    time.sleep(4.2)
    gm = r.gm
    ix, iy = gm.w2c(1.0, 0.0)
    p_occ_after = int(gm.occ[iy, ix])
    n_occ = int(gm.occ.sum())
    xyz, refl, ver = r.cloud_snapshot()
    # 3D 视图中"人"的位置 (1.0,0) 附近是否有体素
    near_person = int(np.sum((np.abs(xyz[:, 0] - 1.0) < 0.15) &
                             (np.abs(xyz[:, 1]) < 0.15))) if len(xyz) else 0
    print(f"4.2s 后: occ(1,0)={p_occ_after} 总占据={n_occ} 3D点数={len(xyz)} 人附近3D体素={near_person}")
    assert p_occ_after == 0, "2D 地图上人的格应在人走开后清掉"
    assert near_person <= 1, f"3D 视图中人的点应清掉（还剩 {near_person}）"
    # 墙还在
    ix2, iy2 = gm.w2c(-2.0, 0.0)
    assert gm.occ[iy2, ix2] == 1, "墙应保留"

    # 等 3D 点阵 TTL 到期前先测 clear_map
    n = r.clear_map()
    print(f"clear_map 返回清了 {n} 格; 之后 occ={int(r.gm.occ.sum())} 3D={len(r.cloud_snapshot()[0])}")
    assert r.gm.occ.sum() == 0
    assert len(r.cloud_snapshot()[0]) == 0
    time.sleep(1.2)   # 实时帧重建
    n2 = int(r.gm.occ.sum())
    print(f"clear_map 后 1.2s 实时帧重建: occ={n2}")
    assert n2 > 50, "实时帧应把墙重新长回来"

    # 长时间不观测（停掉 backend 更新？）——测 _view_prune TTL：把 ttl 调小验证
    r.view_ttl = 0.05
    b.dead = True      # 雷达不再给点（最坏情况：一帧都不来也要能过期）
    time.sleep(1.5)  # 让 prune 跑
    xyz2, _, _ = r.cloud_snapshot()
    print(f"ttl=0.05 后 1.5s 3D 点数={len(xyz2)}")
    assert len(xyz2) == 0, "超时体素应被清掉"

    r.shutdown()
    # 关键：绝不 Damp / 无该接口；只调 stop
    print("PASS: 3D 过期清除 / 2D 幽灵清除 / clear_map 重建 均正常")


if __name__ == "__main__":
    main()
