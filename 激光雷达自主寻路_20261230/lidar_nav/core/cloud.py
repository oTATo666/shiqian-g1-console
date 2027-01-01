# -*- coding: utf-8 -*-
"""点云处理：坐标换算 / 体素降采样 / 高度着色（复用首版网页的点阵配色）

首版 LiDAR Studio 网页的点阵效果来自三级逻辑，这里原样搬过来：
  1. 高度 → 颜色：HEIGHT_STOPS 五段停靠点 + sqrt 拉伸
  2. 反射率做 ±12% 明暗调制
  3. 深色底 + 小圆点（pxMode，屏幕像素固定大小）
"""
from __future__ import annotations

import numpy as np

# 与 lidar_studio/static/app.js 的 HEIGHT_STOPS 完全一致
HEIGHT_STOPS = [
    (0.00, 0.10, 0.26, 0.46),
    (0.28, 0.11, 0.60, 0.80),
    (0.52, 0.18, 0.90, 0.77),
    (0.76, 0.58, 1.00, 0.88),
    (1.00, 0.74, 0.68, 1.00),
]

BG_COLOR = (0.043, 0.067, 0.086, 1.0)      # 0x0b1116


def to_numpy(points_mm):
    """[(x_mm,y_mm,z_mm,refl,tag), ...] -> (N,3) float32 米 + (N,) uint8 反射率"""
    if not points_mm:
        return np.zeros((0, 3), np.float32), np.zeros(0, np.uint8)
    arr = np.asarray(points_mm, dtype=np.float32)
    xyz = arr[:, :3] * 0.001
    refl = arr[:, 3].astype(np.uint8)
    return xyz, refl


def voxel_downsample(xyz, refl=None, voxel=0.05):
    """体素降采样（每格取一个代表点）"""
    if len(xyz) == 0:
        return xyz, refl if refl is not None else np.zeros(0, np.uint8)
    keys = np.floor(xyz / max(1e-6, voxel)).astype(np.int64)
    k = ((keys[:, 0] + 1_000_000) * 4_000_000_000_000
         + (keys[:, 1] + 1_000_000) * 4_000_000
         + (keys[:, 2] + 1_000_000))
    _, idx = np.unique(k, return_index=True)
    idx.sort()
    return xyz[idx], (refl[idx] if refl is not None else np.zeros(0, np.uint8))


def range_filter(xyz, min_r=0.25, max_r=30.0):
    if len(xyz) == 0:
        return xyz
    r = np.hypot(xyz[:, 0], xyz[:, 1])
    return xyz[(r >= min_r) & (r <= max_r)]


def colors_by_height(xyz, refl):
    """(N,3) 点 + (N,) 反射率 -> (N,4) RGBA float32，首版网页同款配色。"""
    n = len(xyz)
    if n == 0:
        return np.zeros((0, 4), np.float32)
    z = xyz[:, 2].astype(np.float32)
    t = np.sqrt(np.clip((z + 1.2) / 3.0, 0.0, 1.0))
    stops = np.array(HEIGHT_STOPS, dtype=np.float32)
    xs = stops[:, 0]
    rgb = np.empty((n, 3), np.float32)
    # np.interp 逐通道（5 段线性插值，和 JS 的 while 分段等价）
    for c in range(3):
        rgb[:, c] = np.interp(t, xs, stops[:, c + 1])
    r = refl.astype(np.float32) if refl is not None else np.zeros(n, np.float32)
    boost = (0.88 + np.clip(r, 0.0, 200.0) / 200.0 * 0.24)[:, None]
    out = np.empty((n, 4), np.float32)
    out[:, :3] = rgb * boost
    out[:, 3] = 0.92
    return out


def slice_height(xyz, z_lo=-0.7, z_hi=1.3):
    if len(xyz) == 0:
        return xyz
    m = (xyz[:, 2] >= z_lo) & (xyz[:, 2] <= z_hi)
    return xyz[m]


def transform_xy(xyz, x=0.0, y=0.0, yaw=0.0):
    """把机体系点云平移到世界系（绕 z 旋转 yaw + 平移）。"""
    if len(xyz) == 0 or (abs(x) < 1e-9 and abs(y) < 1e-9 and abs(yaw) < 1e-9):
        return xyz
    c, s = np.cos(yaw), np.sin(yaw)
    out = np.empty_like(xyz)
    out[:, 0] = xyz[:, 0] * c - xyz[:, 1] * s + x
    out[:, 1] = xyz[:, 0] * s + xyz[:, 1] * c + y
    out[:, 2] = xyz[:, 2]
    return out


def load_cloud_json(path):
    """读历史/导出的点云 JSON（points: [[x,y,z,refl], ...]）。"""
    import json
    with open(path, "r", encoding="utf-8") as f:
        d = json.load(f)
    pts = d.get("points") or []
    if not pts:
        return np.zeros((0, 3), np.float32), np.zeros(0, np.uint8)
    arr = np.asarray(pts, dtype=np.float32)
    return arr[:, :3], arr[:, 3].astype(np.uint8)
