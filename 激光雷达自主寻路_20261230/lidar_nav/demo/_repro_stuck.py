# -*- coding: utf-8 -*-
"""复现「特定路线卡死」：0.6 m/s 跑多条路线，卡住(>5s 原地)打印诊断。"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np  # noqa: E402

from core.runner import NavRunner  # noqa: E402
from core.sim import SimBackend  # noqa: E402

CLOUD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "scene_lab.json")

ROUTES = [
    ("loop-大圈", [(1.2, 0.6), (1.6, 1.4), (1.5, 2.2), (0.8, 2.7), (-0.3, 2.4),
                 (-0.6, 1.4), (-0.4, 0.6), (0.4, 0.6)]),
    ("Z字", [(0.5, 0.4), (1.6, 1.0), (0.4, 1.7), (1.6, 2.3), (0.6, 2.6)]),
    ("贴墙", [(1.4, 0.3), (1.5, 1.0), (0.9, 1.6), (0.2, 1.9), (0.1, 1.2), (0.3, 0.5)]),
    ("小圈", [(0.6, 0.5), (1.2, 0.9), (0.9, 1.5), (0.3, 1.1)]),
]


def run(name, route, vmax=0.60, wmax=0.45, timeout=90.0):
    b = SimBackend(CLOUD)
    r = NavRunner(b, sim=True)
    r.set_vmax(vmax)
    r.set_wmax(wmax)
    r.start()
    time.sleep(0.8)
    r.set_route(route)
    t0 = time.time()
    last_pos = (0.0, 0.0)
    last_move_t = time.time()
    stuck_reported = False
    while time.time() - t0 < timeout:
        s = r.snapshot()
        x, y = s["x"], s["y"]
        if math.hypot(x - last_pos[0], y - last_pos[1]) > 0.08:
            last_pos = (x, y)
            last_move_t = time.time()
            stuck_reported = False
        if s["state"] in ("arrived", "blocked", "no_path"):
            break
        if time.time() - last_move_t > 6.0 and not stuck_reported and s["state"] == "driving":
            stuck_reported = True
            av = s.get("avoid") or {}
            print(f"  卡住 {name}: pos=({x:.2f},{y:.2f}) yaw={math.degrees(s['yaw']):.0f} "
                  f"v={s['v']:.2f} w={s['w']:.2f} ri={r._route_i}/{len(r._legs)} "
                  f"pi={r.path_i} legs={[(i, round(g[0],2), round(g[1],2)) for i, g in r._legs]} "
                  f"mode={av.get('mode')} msg={s.get('msg')!r}")
        time.sleep(0.1)
    s = r.snapshot()
    print(f"[{name}] state={s['state']} pos=({s['x']:.2f},{s['y']:.2f}) "
          f"t={time.time()-t0:.1f}s ri={r._route_i}/{len(r._legs)} msg={s.get('msg')!r}")
    r.shutdown()


if __name__ == "__main__":
    names = sys.argv[1:]
    for nm, rt in ROUTES:
        if names and nm not in names:
            continue
        run(nm, rt)
