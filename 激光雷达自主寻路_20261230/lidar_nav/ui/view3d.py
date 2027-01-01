# -*- coding: utf-8 -*-
"""3D 点阵视图（PySide6 + pyqtgraph.opengl）

复刻首版网页 LiDAR Studio 的点阵观感：
  · 深色底 0x0b1116
  · 点按高度着色（HEIGHT_STOPS 五段），反射率轻微调制明暗
  · 屏幕像素固定大小的圆点（pxMode）
  · 原点青色小环 + 朝前箭头
额外叠加：全局路径（青）、用户画的路线（橙）、机器人位姿箭头（红）。
"""
from __future__ import annotations

import math

import numpy as np
import pyqtgraph.opengl as gl
from pyqtgraph.Qt import QtGui

from core.cloud import BG_COLOR, colors_by_height

ROBOT_COLOR = (1.0, 0.32, 0.30, 1.0)
PATH_COLOR = (0.18, 0.90, 0.78, 1.0)
ROUTE_COLOR = (1.0, 0.62, 0.15, 1.0)
AXIS_COLOR = (0.18, 0.90, 0.78, 0.9)


class View3D(gl.GLViewWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setBackgroundColor(BG_COLOR)
        self.setCameraPosition(distance=11.0, elevation=38, azimuth=35)
        self.opts["fov"] = 55

        # 地面参考网格
        self._grid = gl.GLGridItem()
        self._grid.setSize(24, 24)
        self._grid.setSpacing(1.0, 1.0)
        self._grid.setColor((28, 58, 63, 110))
        self._grid.setDepthValue(10)
        self.addItem(self._grid)

        # 原点装饰：环 + 前向
        ang = np.linspace(0, 2 * math.pi, 40)
        ring = np.stack([0.18 * np.cos(ang), 0.18 * np.sin(ang),
                         np.zeros_like(ang)], axis=1)
        self._ring = gl.GLLinePlotItem(pos=ring, color=AXIS_COLOR, width=1.5,
                                       antialias=True, mode="line_strip")
        self._ring.setDepthValue(9)
        self.addItem(self._ring)
        arrow = np.array([[0.0, 0.0, 0.02], [0.45, 0.0, 0.02]])
        self._fwd = gl.GLLinePlotItem(pos=arrow, color=AXIS_COLOR, width=2.0,
                                      antialias=True, mode="lines")
        self.addItem(self._fwd)

        # 点云（opaque，避免首版里 additive 把亮部洗白）
        self._cloud = gl.GLScatterPlotItem(
            pos=np.zeros((0, 3), np.float32),
            color=np.zeros((0, 4), np.float32),
            size=2.2, pxMode=True, glOptions="opaque")
        self._cloud.setDepthValue(5)
        self.addItem(self._cloud)

        # 路径 / 路线 / 机器人
        self._path = gl.GLLinePlotItem(pos=np.zeros((0, 3), np.float32),
                                       color=PATH_COLOR, width=3.0,
                                       antialias=True, mode="line_strip")
        self._path.setDepthValue(2)
        self.addItem(self._path)

        self._route = gl.GLLinePlotItem(pos=np.zeros((0, 3), np.float32),
                                        color=ROUTE_COLOR, width=2.0,
                                        antialias=True, mode="line_strip")
        self._route.setDepthValue(3)
        self.addItem(self._route)

        self._robot = gl.GLLinePlotItem(pos=np.zeros((0, 3), np.float32),
                                        color=ROBOT_COLOR, width=3.0,
                                        antialias=True, mode="line_strip")
        self._robot.setDepthValue(1)
        self.addItem(self._robot)

        self.setMinimumSize(420, 320)

    # ---------------- 数据接口 ----------------
    def set_cloud(self, xyz, refl=None):
        if xyz is None or len(xyz) == 0:
            self._cloud.setData(pos=np.zeros((0, 3), np.float32),
                                color=np.zeros((0, 4), np.float32))
            return
        pos = np.ascontiguousarray(xyz, dtype=np.float32)
        col = colors_by_height(pos, refl)
        self._cloud.setData(pos=pos, color=col, size=2.2)

    def clear_cloud(self):
        """清空 3D 点阵（一键清空用）。"""
        self._cloud.setData(pos=np.zeros((0, 3), np.float32),
                            color=np.zeros((0, 4), np.float32))

    def set_path(self, pts_world):
        if not pts_world or len(pts_world) < 2:
            self._path.setData(pos=np.zeros((0, 3), np.float32))
            return
        P = np.array([[p[0], p[1], 0.03] for p in pts_world], dtype=np.float32)
        self._path.setData(pos=P)

    def set_route(self, pts_world):
        if not pts_world:
            self._route.setData(pos=np.zeros((0, 3), np.float32))
            return
        P = np.array([[p[0], p[1], 0.03] for p in pts_world], dtype=np.float32)
        if len(P) == 1:
            P = np.vstack([P, P])
        self._route.setData(pos=P)

    def set_robot(self, x, y, yaw):
        L = 0.32
        c, s = math.cos(yaw), math.sin(yaw)
        tip = (x + L * c, y + L * s, 0.06)
        tail = (x - 0.18 * c, y - 0.18 * s, 0.06)
        wl = (x - 0.05 * c - 0.18 * s, y - 0.05 * s + 0.18 * c, 0.06)
        wr = (x - 0.05 * c + 0.18 * s, y - 0.05 * s - 0.18 * c, 0.06)
        pts = np.array([tail, tip, wl, tip, wr], dtype=np.float32)
        self._robot.setData(pos=pts, mode="lines")

    def reset_view(self, center=(0, 0, 0)):
        self.opts["center"] = QtGui.QVector3D(float(center[0]), float(center[1]),
                                             float(center[2]))
        self.setCameraPosition(distance=11.0, elevation=38, azimuth=35)
