# -*- coding: utf-8 -*-
r"""
测绘核心：多帧累积 + 二维占据栅格 + 点云降采样
==============================================

为什么不用 open3d / scipy 做重活
    本机只有 numpy（scipy 也在但慢），open3d 默认没装且 400MB。
    以下全部用 numpy 向量化实现，10 万点级别单帧处理在 10~30 ms。

三个用途
    1. PointAccumulator  多帧叠加 -> 提高点密度（静止累积或外部位姿拼接）
    2. OccupancyGrid     二维俯视占据栅格 -> 房间轮廓 + 可导出 PGM(ROS map 格式)
    3. voxel_downsample  体素降采样 -> 给前端减负

坐标系约定
    雷达自身：x 前, y 左, z 上，单位米
    栅格：origin 在左下，col = (x - x0)/res, row = (y - y0)/res
          value: -1 未知, 0 空闲, 100 占据
"""

import math

import numpy as np


# ---------------------------------------------------------- 点云容器 ----
def to_numpy(points_mm):
    """[(x_mm,y_mm,z_mm,refl,tag), ...] -> (N,3) float32 米 + (N,) 反射率"""
    if not points_mm:
        return np.zeros((0, 3), np.float32), np.zeros(0, np.uint8)
    arr = np.asarray(points_mm, dtype=np.float32)
    xyz = arr[:, :3] * 0.001
    refl = arr[:, 3].astype(np.uint8)
    return xyz, refl


def voxel_downsample(xyz, refl=None, voxel=0.05):
    """体素降采样：每格取一个代表点（首点），保留反射率。"""
    if len(xyz) == 0:
        return xyz, refl if refl is not None else np.zeros(0, np.uint8)
    keys = np.floor(xyz / voxel).astype(np.int64)
    # 用位运算把三轴压成一个 int64 作为唯一键
    k = (keys[:, 0] + 1_000_000) * 4_000_000_000_000 + \
        (keys[:, 1] + 1_000_000) * 4_000_000 + (keys[:, 2] + 1_000_000)
    _, idx = np.unique(k, return_index=True)
    idx.sort()
    out = xyz[idx]
    return out, (refl[idx] if refl is not None else np.zeros(0, np.uint8))


def range_filter(xyz, min_r=0.15, max_r=40.0):
    """按水平距离裁掉无效近点（雷达近距盲区）和超远噪点。"""
    if len(xyz) == 0:
        return xyz
    r = np.linalg.norm(xyz[:, :2], axis=1)
    mask = (r >= min_r) & (r <= max_r)
    return xyz[mask]


def ground_remove_simple(xyz, z_thresh=-0.9, sensor_z=0.0):
    """粗略去地面：保留高于传感器的点（雷达装在腰部，地面在负向）。

    真正的斜坡地形要用 RANSAC 拟合平面，这里按 G1 站立场景做简化。
    """
    if len(xyz) == 0:
        return xyz
    return xyz[xyz[:, 2] > (sensor_z + z_thresh)]


# ------------------------------------------------------- 多帧累积器 ----
class PointAccumulator:
    """多帧叠加。支持两种模式：
        static  假设机器人不动，直接叠加（提高同一点密度）
        pose    外部给位姿，按位姿变换后叠加（真测绘必须用这个）

    内存保护：超过 max_points 时按体素降采样后重开，避免 OOM。
    """

    def __init__(self, max_points=1_500_000, voxel=0.05):
        self.max_points = max_points
        self.voxel = voxel
        self._xyz = np.zeros((0, 3), np.float32)
        self._refl = np.zeros(0, np.uint8)
        self.frames_in = 0
        self.last_add = 0.0
        self._lock_owner = None
        # 累计"喂进来过多少点"，单调递增，永不回退。
        # 因为超过 max_points 会做体素降采样，_xyz 的长度会周期性回落
        # （1.2M -> 0.35M -> 又涨上去），界面上看着像丢数据，所以单独记一个计数。
        self.integrated = 0
        self.downsample_hits = 0

    @property
    def size(self):
        return len(self._xyz)

    def add(self, xyz, refl=None, pose=None):
        """加入一帧。pose 为 (x,y,z,yaw) 时按位姿变换（yaw 弧度）。"""
        if len(xyz) == 0:
            return 0
        if pose is not None:
            x, y, z, yaw = pose
            c, s = math.cos(yaw), math.sin(yaw)
            out = np.empty_like(xyz)
            out[:, 0] = xyz[:, 0] * c - xyz[:, 1] * s + x
            out[:, 1] = xyz[:, 0] * s + xyz[:, 1] * c + y
            out[:, 2] = xyz[:, 2] + z
            xyz = out
        if refl is None:
            refl = np.zeros(len(xyz), np.uint8)
        self._xyz = np.vstack([self._xyz, xyz]) if len(self._xyz) else xyz
        self._refl = np.concatenate([self._refl, refl]) if len(self._refl) else refl
        self.frames_in += 1
        self.last_add = len(xyz)
        self.integrated += len(xyz)

        if len(self._xyz) > self.max_points:
            before = len(self._xyz)
            self._xyz, self._refl = voxel_downsample(self._xyz, self._refl, self.voxel)
            self.downsample_hits += 1
            self.last_downsample = (before, len(self._xyz))
        return len(xyz)

    def reset(self):
        self._xyz = np.zeros((0, 3), np.float32)
        self._refl = np.zeros(0, np.uint8)
        self.frames_in = 0
        self.last_add = 0
        self.integrated = 0
        self.downsample_hits = 0

    def get(self, voxel=None, max_range=None):
        xyz, refl = self._xyz, self._refl
        if voxel:
            xyz, refl = voxel_downsample(xyz, refl, voxel)
        if max_range:
            if len(xyz):
                r = np.linalg.norm(xyz, axis=1)
                m = r <= max_range
                xyz, refl = xyz[m], refl[m]
        return xyz, refl

    def stats(self):
        if len(self._xyz) == 0:
            return {"points": 0, "frames": self.frames_in,
                    "integrated": self.integrated,
                    "downsamples": self.downsample_hits}
        lo, hi = self._xyz.min(axis=0), self._xyz.max(axis=0)
        return {
            "points": int(len(self._xyz)),
            "frames": self.frames_in,
            "integrated": self.integrated,
            "downsamples": self.downsample_hits,
            "bbox_min": [round(float(v), 2) for v in lo],
            "bbox_max": [round(float(v), 2) for v in hi],
            "extent": [round(float(hi[i] - lo[i]), 2) for i in range(3)],
        }


# ------------------------------------------------------ 二维占据栅格 ----
class OccupancyGrid:
    """俯视占据栅格（2D LiDAR 扫描匹配 / 导航 map 常用格式）。

    写入逻辑：被雷达点击中的格子 = 占据(100)；
             从雷达到命中点之间的格子 = 空free(0)。
    导出：PGM（纯灰度，ROS map_server 可直接读）+ YAML 元信息。
    """

    def __init__(self, resolution=0.05, size_m=24.0):
        self.res = float(resolution)
        self.size_m = float(size_m)
        n = int(round(self.size_m / self.res))
        self.n = n
        self.origin = -self.size_m / 2.0        # 左下角 x=y=origin
        # -1 未知 / 0 空闲 / 100 占据
        self.grid = np.full((n, n), -1, np.int8)
        # 实时黑白探测层：log-odds 置信度，支持实时动态更新（搬走箱子立刻清回白色！）
        self.logodds = np.zeros((n, n), np.float32)
        self.live_occ = np.zeros((n, n), dtype=bool)   # 当前帧实测障碍（供机器与界面区分"此刻看到"与"历史墙"）
        self.hits = 0
        self.frames = 0

    def reset(self):
        self.grid.fill(-1)
        self.logodds.fill(0.0)
        self.live_occ.fill(False)
        self.hits = 0
        self.frames = 0

    # ---------- 坐标换算 ----------
    def _to_cell(self, x, y):
        col = ((x - self.origin) / self.res).astype(np.int32)
        row = ((y - self.origin) / self.res).astype(np.int32)
        ok = (col >= 0) & (col < self.n) & (row >= 0) & (row < self.n)
        return col, row, ok

    def insert(self, xyz, max_range=20.0, pose=None):
        """插入一帧点云（俯视投影）。pose=(x,y,yaw) 时先变换。"""
        if len(xyz) == 0:
            return 0
        pts = xyz
        if pose is not None:
            px, py, yaw = pose
            c, s = math.cos(yaw), math.sin(yaw)
            pts = np.empty_like(xyz)
            pts[:, 0] = xyz[:, 0] * c - xyz[:, 1] * s + px
            pts[:, 1] = xyz[:, 0] * s + xyz[:, 1] * c + py
            pts[:, 2] = xyz[:, 2]

        # 自适应高度带：兼容脚底基座系(z>0)与雷达光心系(z≈0)
        z = pts[:, 2]
        z_med = float(np.median(z))
        if z_med < -0.15:
            layer = (z > -0.65) & (z < 0.75)
        else:
            layer = (z > 0.12) & (z < 1.35)
        pts = pts[layer]
        if len(pts) == 0:
            return 0

        r = np.linalg.norm(pts[:, :2], axis=1)
        pts = pts[(r > 0.25) & (r < max_range)]
        if len(pts) == 0:
            return 0

        col, row, ok = self._to_cell(pts[:, 0], pts[:, 1])
        col, row = col[ok], row[ok]
        # 实时动态 log-odds：轻微衰减旧障碍（搬走箱子可自动清白）+ 叠加当前实测障碍
        self.logodds *= 0.94
        self.live_occ.fill(False)
        self.live_occ[row, col] = True
        self.logodds[row, col] = np.minimum(4.0, self.logodds[row, col] + 1.35)
        # 同步实时射线打空：从原点到当前实测点之间的格子标为白色可通行（让黑白图每帧都鲜活！）
        px = float(pose[0]) if pose is not None else 0.0
        py = float(pose[1]) if pose is not None else 0.0
        step_n = 14
        sub_pts = pts[::max(1, len(pts) // 450)]
        if len(sub_pts):
            dx = sub_pts[:, 0] - px
            dy = sub_pts[:, 1] - py
            for k in range(1, step_n):
                t = (k / step_n) * 0.92
                fc, fr, fok = self._to_cell(px + dx * t, py + dy * t)
                fc, fr = fc[fok], fr[fok]
                self.logodds[fr, fc] = np.maximum(-3.0, self.logodds[fr, fc] - 0.38)
        # 更新三态 grid（0=白空闲，100=黑占据，-1=灰未知）
        self.grid.fill(-1)
        self.grid[self.logodds < -0.25] = 0
        self.grid[self.logodds > 0.55] = 100
        self.grid[row, col] = 100
        self.hits += int(ok.sum())
        self.frames += 1
        return int(ok.sum())

    def raycast_free(self, pose, max_range=20.0):
        """从位姿向已占据点投影，把射线经过的格子标成空闲（Bresenham 简化版）。"""
        occ_r, occ_c = np.where(self.grid == 100)
        if len(occ_r) == 0:
            return
        # 占据点 -> 世界坐标
        wx = occ_c * self.res + self.origin + self.res / 2
        wy = occ_r * self.res + self.origin + self.res / 2
        px, py = pose[0], pose[1]
        d = np.hypot(wx - px, wy - py)
        m = (d > 0.2) & (d <= max_range)
        wx, wy, d = wx[m], wy[m], d[m]
        if len(wx) == 0:
            return
        # 每条射线取 12 个采样点（够用且快）
        steps = 12
        for i in range(1, steps):
            t = i / steps
            sx = px + (wx - px) * t
            sy = py + (wy - py) * t
            c, r, ok = self._to_cell(sx, sy)
            c, r = c[ok], r[ok]
            empty = self.grid[r, c] == -1
            self.grid[r[empty], c[empty]] = 0

    # ---------- 统计与导出 ----------
    def stats(self):
        total = self.grid.size
        occ = int((self.grid == 100).sum())
        free = int((self.grid == 0).sum())
        unk = int((self.grid == -1).sum())
        return {
            "resolution": self.res, "size_m": self.size_m, "cells": int(self.n),
            "occupied": occ, "free": free, "unknown": unk,
            "occupied_ratio": round(occ / total * 100, 2) if total else 0,
            "frames": self.frames, "hits": self.hits,
        }

    def to_png_gray(self):
        """转成 8bit 黑白灰度数组（0=纯黑占据, 255=纯白空闲可通行, 200=浅灰未知），图像行序。"""
        img = np.full(self.grid.shape, 200, np.uint8)
        img[self.grid == 0] = 255
        img[self.grid == 100] = 0
        return np.flipud(img)

    def to_bw_png_bytes(self):
        """导出标准黑白占据栅格 PNG（机器可直接读，人也能一眼看清黑白通行域）。"""
        gray = self.to_png_gray()
        try:
            import cv2  # noqa: PLC0415
            ok, buf = cv2.imencode(".png", gray)
            if ok:
                return buf.tobytes()
        except Exception:  # noqa: BLE001
            pass
        # 无 cv2 时纯标准库 zlib 生成灰度 PNG
        import struct
        import zlib
        h, w = gray.shape
        raw = b"".join(b"\x00" + gray[y].tobytes() for y in range(h))

        def _chunk(tag, data):
            return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

        ihdr = struct.pack(">IIBBBBB", w, h, 8, 0, 0, 0, 0)
        return b"\x89PNG\r\n\x1a\n" + _chunk(b"IHDR", ihdr) + _chunk(b"IDAT", zlib.compress(raw, 6)) + _chunk(b"IEND", b"")

    def to_yaml(self, image_name):
        return (f"image: {image_name}\n"
                f"resolution: {self.res}\n"
                f"origin: [{self.origin:.3f}, {self.origin:.3f}, 0.0]\n"
                "negate: 0\n"
                "occupied_thresh: 0.65\n"
                "free_thresh: 0.196\n")

    def to_json_cells(self, max_cells=40000):
        """给前端画 2D 地图：只返回占据格（压缩成行列索引）。"""
        r, c = np.where(self.grid == 100)
        n = len(r)
        if n > max_cells:
            step = max(1, n // max_cells)
            r, c = r[::step], c[::step]
        return {"res": self.res, "origin": self.origin, "n": self.n,
                "rows": r.astype(np.int32).tolist(),
                "cols": c.astype(np.int32).tolist()}


# ------------------------------------------------------------ 写 PGM ----
def write_pgm(path, gray):
    """写 PGM P5（ROS map_server 认这个格式）。"""
    h, w = gray.shape
    with open(path, "wb") as f:
        f.write(f"P5\n{w} {h}\n255\n".encode("ascii"))
        f.write(gray.tobytes())


def write_pcd(path, xyz, refl=None):
    """写 ASCII PCD，CloudCompare / MeshLab / Open3D 都能开。"""
    n = len(xyz)
    header = ("VERSION .7\n"
              "FIELDS x y z intensity\n"
              "SIZE 4 4 4 1\nTYPE F F F U\nCOUNT 1 1 1 1\n"
              f"WIDTH {n}\nHEIGHT 1\nPOINTS {n}\nDATA ascii\n")
    with open(path, "w", encoding="ascii") as f:
        f.write(header)
        if refl is None:
            refl = np.zeros(n, np.uint8)
        for i in range(n):
            f.write(f"{xyz[i, 0]:.4f} {xyz[i, 1]:.4f} {xyz[i, 2]:.4f} {int(refl[i])}\n")


def write_ply(path, xyz, refl=None, binary=True):
    """写 PLY，前端 Three.js / 各类建模软件都能直接读。"""
    n = len(xyz)
    have_rgb = refl is not None
    with open(path, "wb") as f:
        head = ["ply", "format binary_little_endian 1.0" if binary else "format ascii 1.0",
                f"element vertex {n}", "property float x", "property float y",
                "property float z"]
        if have_rgb:
            head.append("property uchar intensity")
        head.append("end_header")
        f.write(("\n".join(head) + "\n").encode("ascii"))
        if binary:
            dt = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("i", "u1")]) \
                if have_rgb else np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4")])
            rec = np.empty(n, dt)
            rec["x"], rec["y"], rec["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
            if have_rgb:
                rec["i"] = refl
            f.write(rec.tobytes())
        else:
            for i in range(n):
                line = f"{xyz[i,0]:.4f} {xyz[i,1]:.4f} {xyz[i,2]:.4f}"
                if have_rgb:
                    line += f" {int(refl[i])}"
                f.write((line + "\n").encode("ascii"))