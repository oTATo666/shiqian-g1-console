"""用 MID-360 点云判断"前方有没有人"，替代物理上不可用的俯视摄像头。

★★★ 为什么必须换传感器（2026-12-11 实测）
==========================================
用户：「这破摄像头在 1.5m 位置，还是冲下的，只能看见人的腿..」

抓一帧 1280x720 实测：**画面 100% 是瓷砖地面**，地平线都不在视野里。
  · YuNet 人脸检测   → 脸在画面外，永远不可能命中
  · mediapipe 人形   → 只看得到小腿以下，模型认不出
  · 按画面偏移对准   → 没有依据
继续用摄像头找人 = 永远找不到。

★ 坐标系实测标定（这一步错了后面全废）
======================================
`GET 5011/lidar/cloud` 返回的是**机器人基座系，原点在脚底**：
    地面       z ≈ 0.00        （3~4 m 处 302 个点确认）
    吊架横梁   z ≈ 1.25        （7684 个点，离雷达近所以水平距离只有 1~2 m）
    人腿       z ≈ 0.10~0.95
    人躯干     z ≈ 0.95~1.55
2026-12-11 之前我按"雷达在原点"算，把高度带写成 z=-1.55~-0.55，
结果一个点都不在里面 —— 这是最容易犯又最难自查的错：
**高度带写错时，程序不报错，只是永远找不到人。**

判据
====
不是"认出人的形状"，而是"**这个方位有一段竖直的柱体，且宽度像人**"。
  · 高度带内有点（0.10~0.95 是腿，0.95~1.55 是躯干）
  · 水平方向聚成一团，宽度 0.15~0.75 m（更窄是杆子，更宽是墙/柜）
  · 距离 0.45~5.0 m
  · 竖直跨度够大（≥0.35 m）—— 地面/桌面这种平面跨度很小
墙会被"宽度"筛掉，地面会被"竖直跨度"筛掉，剩下的柱体才可能是人。
"""
from __future__ import annotations

import json
import math
import time
import urllib.request

SENSOR = "http://127.0.0.1:5011"
_NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))

# 高度带（机器人基座系，z=0 是地面）。见文件头标定说明。
LEG_Z = (0.10, 0.95)        # 小腿到大腿
BODY_Z = (0.95, 1.55)       # 躯干

MIN_R = 0.45                # 太近的是自身反射/脚下地面
MAX_R = 5.0                 # 用户要求的硬半径
SELF_R = 0.45               # 自身半径，这个圈内的点一律不算

WIDTH_MIN = 0.10            # 更窄的是杆子/桌腿
WIDTH_MAX = 0.75            # 更宽的是墙/柜子/门
VSPAN_MIN = 0.35            # 竖直跨度下限，用来筛掉地面/桌面
MIN_PTS = 6                 # 一个柱体至少这么多点


def fetch_cloud(max_n=30000, max_r=6.0, timeout=8.0):
    """取一帧点云。注意接口的 max_r 只是抽样上限，返回里可能更远 —— 要自己再筛。"""
    url = f"{SENSOR}/lidar/cloud?max_n={int(max_n)}&max_r={float(max_r)}"
    with _NO_PROXY_OPENER.open(url, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def cluster_columns(points, zrange, cell=0.15):
    """把高度带内的点按水平网格聚类，合并 8 邻域。

    用网格而不是 DBSCAN：
      · DBSCAN 在 1 万点上几十毫秒，控制周期扛不住
      · 网格结果可预测，不会因为参数抖动时有时无
    """
    z0, z1 = zrange
    buckets = {}
    for p in points:
        try:
            x, y, z = float(p[0]), float(p[1]), float(p[2])
        except (TypeError, ValueError, IndexError):
            continue
        if not (z0 <= z <= z1):
            continue
        r = math.hypot(x, y)
        if r < SELF_R or r > MAX_R:
            continue
        k = (int(math.floor(x / cell)), int(math.floor(y / cell)))
        g = buckets.get(k)
        if g is None:
            g = [0.0, 0.0, 0, 1e9, -1e9]
            buckets[k] = g
        g[0] += x
        g[1] += y
        g[2] += 1
        g[3] = min(g[3], z)
        g[4] = max(g[4], z)

    seen = set()
    out = []
    for k in list(buckets):
        if k in seen:
            continue
        stack = [k]
        seen.add(k)
        sx = sy = 0.0
        n = 0
        zlo, zhi = 1e9, -1e9
        cells = []
        while stack:
            ck = stack.pop()
            cells.append(ck)
            g = buckets[ck]
            sx += g[0]
            sy += g[1]
            n += g[2]
            zlo = min(zlo, g[3])
            zhi = max(zhi, g[4])
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    nk = (ck[0] + dx, ck[1] + dy)
                    if nk in buckets and nk not in seen:
                        seen.add(nk)
                        stack.append(nk)
        if n < MIN_PTS:
            continue
        cx, cy = sx / n, sy / n
        xs = [c[0] for c in cells]
        ys = [c[1] for c in cells]
        width = max((max(xs) - min(xs) + 1), (max(ys) - min(ys) + 1)) * cell
        out.append(dict(cx=round(cx, 2), cy=round(cy, 2), n=n,
                        r=round(math.hypot(cx, cy), 2),
                        ang=round(math.degrees(math.atan2(cy, cx)), 1),
                        width=round(width, 2),
                        vspan=round(zhi - zlo, 2),
                        zlo=round(zlo, 2), zhi=round(zhi, 2)))
    out.sort(key=lambda d: -d["n"])
    return out


def find_person(points, max_r=MAX_R):
    """返回最像"人腿/人"的柱体，没有则 None。

    打分而不是硬筛：现场情况千变万化，硬筛一条不满足就全空。
      点数多   → 反射强，离得近/正面朝向
      宽度接近 0.35 m（人的肩宽/腿宽合理区间）→ 加分
      竖直跨度大 → 加分
    """
    cands = []
    for zr, tag in ((LEG_Z, "legs"), (BODY_Z, "body")):
        for c in cluster_columns(points, zr):
            if c["r"] > max_r:
                continue
            if not (WIDTH_MIN <= c["width"] <= WIDTH_MAX):
                continue        # 杆子 / 墙 / 柜子
            if c["vspan"] < VSPAN_MIN:
                continue        # 地面 / 桌面（平面，竖直跨度小）
            c["band"] = tag
            # 打分：宽度越接近 0.35 越高；跨度越大越高；点数取 log 削峰
            w_score = 1.0 - min(1.0, abs(c["width"] - 0.35) / 0.40)
            c["score"] = round(
                math.log10(max(1, c["n"])) * 1.2
                + w_score
                + min(1.0, c["vspan"]) * 1.5, 2)
            cands.append(c)
    if not cands:
        return None
    # 同一个人可能在腿带/躯干带各出一次，25 cm 内合并
    cands.sort(key=lambda d: -d["score"])
    keep = []
    for c in cands:
        dup = False
        for k in keep:
            if math.hypot(c["cx"] - k["cx"], c["cy"] - k["cy"]) < 0.35:
                k["n"] += c["n"]
                k["score"] = max(k["score"], c["score"])
                if c["band"] not in k.get("bands", []):
                    k.setdefault("bands", [k["band"]]).append(c["band"])
                dup = True
                break
        if not dup:
            c.setdefault("bands", [c["band"]])
            keep.append(c)
    keep.sort(key=lambda d: -d["score"])
    return keep[0] if keep else None


def snapshot():
    """给主程序用的精简接口：{ok, person, cands, age_ms}。"""
    try:
        d = fetch_cloud()
    except Exception as e:  # noqa: BLE001
        return {"ok": False, "person": None, "cands": [], "msg": f"{type(e).__name__}"}
    pts = d.get("points") or []
    if not pts:
        return {"ok": False, "person": None, "cands": [], "msg": "没有点云"}
    cands = []
    for zr, tag in ((LEG_Z, "legs"), (BODY_Z, "body")):
        for c in cluster_columns(pts, zr):
            c["band"] = tag
            cands.append(c)
    cands.sort(key=lambda d: -d["n"])
    p = find_person(pts)
    return {"ok": True, "person": p, "cands": cands[:12],
            "n_points": len(pts),
            "age_ms": round((time.time() - (d.get("ts") or time.time())) * 1000)}


if __name__ == "__main__":
    d = fetch_cloud()
    pts = d.get("points") or []
    print(f"点数 {len(pts)}  时间 {time.strftime('%H:%M:%S')}")
    for zr, name in ((LEG_Z, "腿带"), (BODY_Z, "躯干带")):
        cs = cluster_columns(pts, zr)
        print(f"\n{name} z={zr}: {len(cs)} 个柱体")
        for c in cs[:8]:
            ok = ("✓" if (WIDTH_MIN <= c["width"] <= WIDTH_MAX
                          and c["vspan"] >= VSPAN_MIN) else "✗")
            print("  %s 方位%+7.1f° 距离%.2fm 宽%.2f 竖跨%.2f 点%4d z[%.2f,%.2f]"
                  % (ok, c["ang"], c["r"], c["width"], c["vspan"],
                     c["n"], c["zlo"], c["zhi"]))
    p = find_person(pts)
    print("\n最可能是人:", json.dumps(p, ensure_ascii=False) if p else "无")