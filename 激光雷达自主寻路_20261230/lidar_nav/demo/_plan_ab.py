# -*- coding: utf-8 -*-
"""新旧规划链路对比（离线仿真）：逐点 A*（旧）vs plan_along 贴合规划（新）。

旧链路：对画线每个 waypoint 各跑一次 A* + 0.10 m 重采样拼接。
新链路：NavRunner._plan_chain → gm.plan(route_xy=画线) → plan_along
（修引导线 + 分段进度走廊 A* + 带内拉直 + 余量不变差弹性带）。
输出：段数 / 路径长 / 总转角 / 规划耗时。
"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from core.gridmap import path_length, resample_path  # noqa: E402
from core.runner import NavRunner  # noqa: E402
from core.sim import SimBackend  # noqa: E402

CLOUD = os.path.join(os.path.dirname(os.path.abspath(__file__)), "scene_lab.json")


def dense(c, step=0.15):
    out = [c[0]]
    for a, b in zip(c[:-1], c[1:]):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        k = max(1, int(L / step))
        for i in range(1, k + 1):
            t = i / k
            out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t))
    return out


def turn_deg(pts):
    tot = 0.0
    for i in range(1, len(pts) - 1):
        ax, ay = pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]
        bx, by = pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]
        la, lb = math.hypot(ax, ay), math.hypot(bx, by)
        if la > 1e-6 and lb > 1e-6:
            cc = max(-1.0, min(1.0, (ax * bx + ay * by) / (la * lb)))
            tot += math.degrees(math.acos(cc))
    return tot


def old_chain(gm, rt):
    full = []
    cur = (0.0, 0.0)
    legs = 0
    for g in rt:
        seg, err = gm.plan(cur, g, allow_unknown=True)
        if seg is None:
            return None, 0
        seg = resample_path(seg, 0.10)
        legs += 1
        if full and len(seg) > 1:
            full.extend(seg[1:])
        elif not full:
            full = list(seg)
        cur = seg[-1]
    return full, legs


ROUTES = {
    "截图型7点": [(1.2, 1.0), (2.2, 1.6), (2.0, 0.9), (2.8, 0.4), (3.4, 1.0),
                (4.0, 0.6), (4.6, 1.4)],
    "循环4点": [(1.5, 0.5), (2.5, 1.5), (1.0, 2.0)],
    "Z字": [(0.5, 0.4), (1.6, 1.0), (0.4, 1.7), (1.6, 2.3), (0.6, 2.6)],
    "圆弧": [(1.0, 0.3), (1.6, 0.9), (1.4, 1.6), (2.2, 2.2), (3.0, 1.8), (3.6, 1.2)],
}


def main():
    b = SimBackend(CLOUD)
    r = NavRunner(b, sim=True)
    r.start()
    time.sleep(1.4)
    gm = r.gm
    for name, ctrl in ROUTES.items():
        for tag, rt in (("ctrl", ctrl), ("dense", dense(ctrl))):
            old, ol = old_chain(gm, rt)
            t0 = time.time()
            new, nl, fail = r._plan_chain((0.0, 0.0), rt)
            t_new = (time.time() - t0) * 1000
            print("%-8s %-5s n=%2d | OLD legs=%2d len=%.2f turn=%4.0f | NEW legs=%d "
                  "len=%.2f turn=%3.0f (%.0f ms)" % (
                      name, tag, len(rt), ol, path_length(old), turn_deg(old),
                      len(nl), path_length(new), turn_deg(new), t_new))
    r.shutdown()


if __name__ == "__main__":
    main()
