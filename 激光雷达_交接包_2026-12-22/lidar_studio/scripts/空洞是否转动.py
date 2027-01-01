# -*- coding: utf-8 -*-
r"""
关键验证：单帧空洞是固定的（物理遮挡）还是会转动的（非重复扫描）。
连续抓多帧，比较每帧的方位角空洞位置。
"""
import time
import urllib.request

import numpy as np

BASE = "http://127.0.0.1:8770"


def grab(n=12):
    frames = []
    last = None
    for _ in range(n * 6):
        try:
            with urllib.request.urlopen(
                    f"{BASE}/api/cloud.bin?max=60000&voxel=0", timeout=8) as r:
                raw = r.read()
                fr = r.headers.get("X-Frame")
            if fr != last:
                last = fr
                a = np.frombuffer(raw, dtype=np.float32).reshape(-1, 4)
                frames.append((fr, a[:, :3].copy()))
            if len(frames) >= n:
                break
        except Exception:
            pass
        time.sleep(0.09)
    return frames


def void_profile(xyz, bin_deg=10):
    """返回每个角度桶的点数，标出空洞。"""
    az = np.degrees(np.arctan2(xyz[:, 1], xyz[:, 0]))
    bins = np.arange(-180, 181, bin_deg)
    hist, _ = np.histogram(az, bins=bins)
    return hist, bins


frames = grab(10)
print(f"抓到 {len(frames)} 个不同帧\n")

if len(frames) < 3:
    print("帧数不足，无法比较")
    raise SystemExit

print("每帧 10° 角分辨率点数（低点=空洞位置）：")
print("角度   " + " ".join(f"{fr:>5}" for fr, _ in frames))
allh = {}
for fr, xyz in frames:
    h, bins = void_profile(xyz)
    allh[fr] = h

for i in range(len(bins := np.arange(-180, 180, 10))):
    row = " ".join(f"{allh[fr][i]:5d}" for fr, _ in frames)
    mark = ""
    if all(allh[fr][i] < 20 for fr, _ in frames):
        mark = "  <<< 所有帧都空（真遮挡）"
    print(f"{bins[i]:+5.0f}  {row}{mark}")

# 找每帧的空洞中心
print("\n=== 每帧最大空洞的位置与宽度 ===")
for fr, xyz in frames:
    h, bins = void_profile(xyz, 5)
    low = h < np.percentile(h, 15)
    # 找连续低区
    idx = np.where(low)[0]
    if len(idx):
        centers = (bins[idx] + 2.5).astype(int)
        span = centers.max() - centers.min()
        print(f"  帧 {fr:>4}: 稀疏区间 {centers.min():+4d}..{centers.max():+4d}°  "
              f"跨 {span:3d}°  稀疏桶 {len(idx)}/72")
    else:
        print(f"  帧 {fr:>4}: 无明显空洞")

# 合并所有帧后还有洞吗
merged = np.vstack([xyz for _, xyz in frames])
print(f"\n=== 合并 {len(frames)} 帧（{len(merged)} 点）后 ===")
h, bins = void_profile(merged, 10)
print(f"  最少的 10° 桶：{h.min()} 点；为零的桶数：{(h == 0).sum()}")
for i in range(len(bins)):
    print(f"  {bins[i]:+5.0f}° {h[i]:6d}  {'#' * int(h[i] / max(h.max(), 1) * 40)}")