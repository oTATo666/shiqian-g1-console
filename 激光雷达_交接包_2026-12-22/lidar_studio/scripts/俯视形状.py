# -*- coding: utf-8 -*-
r"""ASCII 俯视极坐标图：直观看点云在水平面上的覆盖形状。"""
import urllib.request

import numpy as np

BASE = "http://127.0.0.1:8770"

with urllib.request.urlopen(f"{BASE}/api/cloud.bin?max=60000&voxel=0", timeout=10) as r:
    raw = r.read()
a = np.frombuffer(raw, dtype=np.float32).reshape(-1, 4)
xyz = a[:, :3]
refl = a[:, 3]

# 只看躯干高度附近（-0.5 .. 1.2 m），这是避障关心的层
m = (xyz[:, 2] > -0.5) & (xyz[:, 2] < 1.2)
p = xyz[m]
print(f"全部 {len(xyz)} 点，躯干层(-0.5..1.2m) {len(p)} 点")

W, H = 79, 39
rng = 8.0                      # 显示 8 米半径
grid = np.zeros((H, W), np.int32)

# 世界 x(前) -> 屏幕列右，y(左) -> 屏幕行上
for x, y, z in p:
    if abs(x) > rng or abs(y) > rng:
        continue
    col = int((x + rng) / (2 * rng) * (W - 1))
    row = int((rng - y) / (2 * rng) * (H - 1))
    if 0 <= row < H and 0 <= col < W:
        grid[row, col] += 1

chars = " .:-=+*#%@"
mx = grid.max() or 1
print(f"\n俯视图（上=左/+y，右=前/+x，范围 ±{rng:.0f} m，躯干层）")
print("+" + "-" * W + "+")
for row in range(H):
    line = ""
    for col in range(W):
        v = grid[row, col]
        if v == 0:
            line += " "
        else:
            line += chars[min(len(chars) - 1, int(v / mx * (len(chars) - 1)) + 1)]
    # 标出雷达原点
    if row == int(rng / (2 * rng) * (H - 1)):
        line = line[:W // 2] + "O" + line[W // 2 + 1:]
    print("|" + line + "|")
print("+" + "-" * W + "+")
print("  O = 雷达位置，右 = 正前(+x)，上 = 左(+y)")

# 近距自反射检查
print("\n=== 正前方 ±45° 内的点，按距离分桶 ===")
az = np.degrees(np.arctan2(xyz[:, 1], xyz[:, 0]))
r2 = np.linalg.norm(xyz[:, :2], axis=1)
front = (az >= -45) & (az <= 45)
for lo, hi in [(0.09, 0.15), (0.15, 0.3), (0.3, 0.6), (0.6, 1.5), (1.5, 4.0), (4.0, 99)]:
    mm = front & (r2 >= lo) & (r2 < hi)
    print(f"  {lo:>4.2f}-{hi:<4.2f} m : {int(mm.sum()):5d} 点")

print("\n=== 对比：其他方位同样分桶（-135..-45 度）===")
side = (az >= -135) & (az <= -45)
for lo, hi in [(0.09, 0.15), (0.15, 0.3), (0.3, 0.6), (0.6, 1.5), (1.5, 4.0), (4.0, 99)]:
    mm = side & (r2 >= lo) & (r2 < hi)
    print(f"  {lo:>4.2f}-{hi:<4.2f} m : {int(mm.sum()):5d} 点")