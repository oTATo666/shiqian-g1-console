# -*- coding: utf-8 -*-
"""限速/贴合度回归基准：0.6 与 0.25 两种上限下的多段路线与单点。"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np  # noqa: E402

from core.runner import NavRunner  # noqa: E402
from core.sim import SimBackend  # noqa: E402

CLOUD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "scene_lab.json")


def run(vmax, route, label, wmax=0.45, timeout=150.0):
    b = SimBackend(CLOUD)
    r = NavRunner(b, sim=True)
    r.set_vmax(vmax)
    r.set_wmax(wmax)
    r.start()
    time.sleep(0.8)
    if len(route) == 1:
        r.set_goal(*route[0])
    else:
        r.set_route(route)
    t0 = time.time()
    v_peak = 0.0
    v_turn_peak = 0.0
    while time.time() - t0 < timeout:
        s = r.snapshot()
        v_peak = max(v_peak, abs(s["v"]))
        if abs(s["w"]) > 0.15:
            v_turn_peak = max(v_turn_peak, abs(s["v"]))
        if s["state"] in ("arrived", "blocked"):
            break
        time.sleep(0.1)
    s = r.snapshot()
    tr = np.array(s["track"])
    res, org = 0.05, b._occ.origin
    occ = b._occ.occ
    ix = np.clip(((tr[:, 0] - org) / res).astype(int), 0, 479)
    iy = np.clip(((tr[:, 1] - org) / res).astype(int), 0, 479)
    hit = int(occ[iy, ix].sum())
    P = np.array(r.path)
    dev = []
    if len(P) > 1:
        for x, y in tr[::2]:
            dev.append(float(np.min(np.hypot(P[:, 0] - x, P[:, 1] - y))))
    print(f"[{label}] vmax={vmax} state={s['state']} pos=({s['x']:.2f},{s['y']:.2f}) "
          f"t={time.time()-t0:.1f}s hit_occ={hit} ri={r._route_i} "
          f"v_peak={v_peak:.2f} v@turn={v_turn_peak:.2f} "
          f"dev mean={np.mean(dev) if dev else 0:.2f} max={np.max(dev) if dev else 0:.2f}")
    r.shutdown()


if __name__ == "__main__":
    run(0.60, [(1.5, 0.5), (2.5, 1.5), (1.0, 2.0)], "0.6-多段")
    run(0.25, [(1.5, 0.5), (2.5, 1.5), (1.0, 2.0)], "0.25-多段")
    run(0.60, [(2.0, 0.8)], "0.6-单点")
