# -*- coding: utf-8 -*-
r"""
1. 正前方近距点（疑似遮挡物表面）的 3D 形状
2. 各扇区的实际点数 —— 判断避障是否存在"少点误报距离"的假安全
"""
import math
import urllib.request

import numpy as np

BASE = "http://127.0.0.1:8770"

with urllib.request.urlopen(f"{BASE}/api/cloud.bin?max=80000&voxel=0", timeout=10) as r:
    raw = r.read()
a = np.frombuffer(raw, dtype=np.float32).reshape(-1, 4)
xyz = a[:, :3]
refl = a[:, 3]

az = np.degrees(np.arctan2(xyz[:, 1], xyz[:, 0]))
el = np.degrees(np.arctan2(xyz[:, 2], np.hypot(xyz[:, 0], xyz[:, 1])))
horiz = np.linalg.norm(xyz[:, :2], axis=1)

print("=" * 66)
print("1. 正前方 ±50° 内、水平距离 < 0.6 m 的点（疑似遮挡物）")
print("=" * 66)
m = (az >= -50) & (az <= 45) & (horiz < 0.6)
sel = np.where(m)[0]
print(f"共 {len(sel)} 点")
if len(sel):
    print(f"  x 范围 {xyz[sel,0].min():+.3f} .. {xyz[sel,0].max():+.3f} m")
    print(f"  y 范围 {xyz[sel,1].min():+.3f} .. {xyz[sel,1].max():+.3f} m")
    print(f"  z 范围 {xyz[sel,2].min():+.3f} .. {xyz[sel,2].max():+.3f} m")
    print(f"  水平距离 {horiz[sel].min():.3f} .. {horiz[sel].max():.3f} m")
    print(f"  反射率  {refl[sel].min():.0f} .. {refl[sel].max():.0f}")
    print("\n  明细（前 30 点，按水平距离）:")
    order = sel[np.argsort(horiz[sel])]
    for i in order[:30]:
        print(f"    x={xyz[i,0]:+.3f} y={xyz[i,1]:+.3f} z={xyz[i,2]:+.3f}  "
              f"r={horiz[i]:.3f} az={az[i]:+6.1f} el={el[i]:+5.1f} refl={refl[i]:.0f}")

print()
print("=" * 66)
print("2. 12 扇区实际点数（避障层 -1.0..1.5 m）—— 查假安全")
print("=" * 66)
layer = (xyz[:, 2] >= -1.0) & (xyz[:, 2] <= 1.5)
p_az, p_h = az[layer], horiz[layer]
ok = (p_h > 0.35) & (p_h <= 6.0)
p_az, p_h = p_az[ok], p_h[ok]

print(f"避障层有效点 {len(p_az)}")
print(f"\n{'扇区':>4} {'角度':>12} {'点数':>6} {'最近':>8}  判断")
bad = []
for i in range(12):
    lo = i * 30 - 15
    hi = lo + 30
    # 处理跨 ±180
    if lo < -180:
        mm = (p_az >= lo + 360) | (p_az < hi)
    elif hi > 180:
        mm = (p_az >= lo) | (p_az < hi - 360)
    else:
        mm = (p_az >= lo) & (p_az < hi)
    cnt = int(mm.sum())
    near = float(p_h[mm].min()) if cnt else None
    verdict = ""
    if cnt == 0:
        verdict = "完全盲区！"
        bad.append(i)
    elif cnt < 30:
        verdict = f"点太少（{cnt}），距离不可信"
        bad.append(i)
    print(f"{i:>4} {lo:+5.0f}..{hi:+4.0f} {cnt:>6} "
          f"{('%.3f' % near) if near else '   -':>8}  {verdict}")

print()
if bad:
    print(f"!! 有 {len(bad)} 个扇区点数不足，其中可能包含假安全读数：{bad}")
    print("   这些扇区报出来的距离基于极少量点，不能用于安全判定。")
else:
    print("所有扇区点数充足。")

print()
print("=" * 66)
print("3. 当前帧垂直覆盖（俯仰角）在各方位是否一致")
print("=" * 66)
for lo in (-180, -120, -60, -50, 0, 45, 60, 120):
    hi = lo + 60
    mm = (az >= lo) & (az < hi)
    if mm.sum() > 20:
        print(f"  {lo:+4d}..{hi:+4d}°  {int(mm.sum()):5d} 点  "
              f"el {el[mm].min():+5.1f}..{el[mm].max():+5.1f}°")
    else:
        print(f"  {lo:+4d}..{hi:+4d}°  {int(mm.sum()):5d} 点  <<< 几乎无点")