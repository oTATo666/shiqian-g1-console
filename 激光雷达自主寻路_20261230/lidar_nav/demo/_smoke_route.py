# -*- coding: utf-8 -*-
"""离线仿真冒烟：单目标 + 多段路线，验证 legs / route_i / arrived。"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from core.sim import SimBackend
from core.runner import NavRunner

HERE = os.path.dirname(os.path.abspath(__file__))
CLOUD = os.path.join(HERE, "scene_lab.json")


def run_until(r, cond, timeout=90.0, label=""):
    t0 = time.time()
    while time.time() - t0 < timeout:
        s = r.snapshot()
        if cond(s):
            print(f"[{label}] 到达: {s['state']} ({s['x']:.2f},{s['y']:.2f}) "
                  f"frames={s['frames']} loop_ms={s['loop_ms']}")
            return s
        time.sleep(0.2)
    s = r.snapshot()
    print(f"[{label}] 超时: state={s['state']} pos=({s['x']:.2f},{s['y']:.2f}) "
          f"v={s['v']:.2f} w={s['w']:.2f} route_i={r._route_i} "
          f"legs={r._legs} msg={s['msg']}")
    return s


def main():
    b = SimBackend(CLOUD)
    r = NavRunner(b, sim=True)
    r.start()
    time.sleep(1.0)

    # 1) 单目标
    r.set_goal(2.0, 0.8)
    s = run_until(r, lambda s: s["state"] == "arrived", 60.0, "单目标2.0,0.8")
    print("  path", [(round(p[0], 2), round(p[1], 2)) for p in s["path"]][:8])
    print("  legs after single:", r._legs)
    r.clear_plan()
    time.sleep(0.3)

    # 2) 多段路线
    pts = [(1.5, 0.5), (2.5, 1.5), (1.0, 2.0)]
    r.set_route(pts)
    s = run_until(r, lambda s: s["state"] == "arrived", 120.0,
                  "多段路线")
    print("  legs:", r._legs)
    print("  route_i:", r._route_i, "route:", r.route)
    print("  final:", round(s["x"], 2), round(s["y"], 2), s["state"], s["msg"])
    print("  track_pts:", len(s["track"]))
    # 检查每段终点都真的经过
    tr = s["track"]
    for i, g in enumerate(pts):
        dmin = min((g[0] - x) ** 2 + (g[1] - y) ** 2 for x, y in tr) ** 0.5 if tr else 99
        print(f"  段{i+1} 终点 {g} 轨迹最近距离 {dmin:.2f}")

    r.shutdown()
    b.close() if hasattr(b, "close") else None


if __name__ == "__main__":
    main()
