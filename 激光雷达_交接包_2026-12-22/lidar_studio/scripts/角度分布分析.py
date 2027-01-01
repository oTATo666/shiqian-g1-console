# -*- coding: utf-8 -*-
r"""分析当前帧点云的角度分布，定位"正前方没点"是真盲区还是渲染问题。"""
import json
import math
import sys
import urllib.request

import numpy as np

BASE = "http://127.0.0.1:8770"


def get_cloud(maxp=60000):
    with urllib.request.urlopen(f"{BASE}/api/cloud.bin?max={maxp}&voxel=0", timeout=10) as r:
        raw = r.read()
        total = r.headers.get("X-Total")
    a = np.frombuffer(raw, dtype=np.float32).reshape(-1, 4)
    return a[:, :3], a[:, 3], total


xyz, refl, total = get_cloud()
n = len(xyz)
print(f"帧点数 {n} (未抽样总数 {total})")

# 方位角：atan2(y, x)，0 = 正前(+x)，逆时针为正
az = np.degrees(np.arctan2(xyz[:, 1], xyz[:, 0]))
# 俯仰角
el = np.degrees(np.arctan2(xyz[:, 2], np.hypot(xyz[:, 0], xyz[:, 1])))
r = np.linalg.norm(xyz[:, :2], axis=1)

print(f"方位角范围 {az.min():.1f} .. {az.max():.1f} deg")
print(f"俯仰角范围 {el.min():.1f} .. {el.max():.1f} deg")
print(f"水平距离    {r.min():.2f} .. {r.max():.2f} m")

print("\n=== 方位角 5 度分辨率直方图（看点是否均匀绕一圈）===")
bins = np.arange(-180, 181, 5)
hist, _ = np.histogram(az, bins=bins)
mx = hist.max()
for i in range(len(hist)):
    lo = bins[i]
    bar = "#" * int(hist[i] / mx * 46)
    flag = ""
    if hist[i] == 0:
        flag = "  <<< 空"
    elif hist[i] < mx * 0.15:
        flag = "  < 稀疏"
    print(f"  {lo:+6.0f}..{lo+5:+6.0f}  {hist[i]:5d}  {bar}{flag}")

print("\n=== 正前方 ±60 度内细分（10 度）===")
for lo in range(-60, 60, 10):
    m = (az >= lo) & (az < lo + 10)
    cnt = int(m.sum())
    if cnt:
        print(f"  {lo:+4d}..{lo+10:+4d}  {cnt:5d} 点   "
              f"r:{r[m].min():.2f}-{r[m].max():.2f}  "
              f"el:{el[m].min():.0f}..{el[m].max():.0f}")
    else:
        print(f"  {lo:+4d}..{lo+10:+4d}      0 点   <<< 完全无点")

print("\n=== 俯仰角分布（看垂直视场是否被截断）===")
for lo in range(-90, 90, 15):
    m = (el >= lo) & (el < lo + 15)
    cnt = int(m.sum())
    bar = "#" * int(cnt / n * 200)
    print(f"  {lo:+4d}..{lo+15:+4d}  {cnt:5d}  {bar}")