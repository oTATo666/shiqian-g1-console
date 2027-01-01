# -*- coding: utf-8 -*-
"""2D 地图视图（QPainter）：用于在栅格地图上画路线 / 点目标

交互
    · 左键拖拽：画路线（多段折线），松手后由主程序规划
    · 左键单击（不拖动）：设单个目标点
    · 右键拖拽：平移；滚轮：缩放
    · 双击：复位视图
背景图按地图版本号缓存为 QImage，10 Hz 重绘也不卡。
"""
from __future__ import annotations

import math
import time

import numpy as np
from PySide6 import QtCore, QtGui, QtWidgets

from core.gridmap import FREE
from core.scene_store import project_to_segment as _project_to_segment

BG = QtGui.QColor(11, 17, 22)
C_UNKNOWN = QtGui.QColor(44, 24, 28)
C_FREE = QtGui.QColor(40, 128, 88)
C_OCC = QtGui.QColor(236, 74, 64)
C_INFL = QtGui.QColor(108, 44, 44)
C_PATH = QtGui.QColor(46, 230, 197)
C_ROUTE = QtGui.QColor(255, 158, 38)
C_ROBOT = QtGui.QColor(90, 170, 255)
C_GOAL = QtGui.QColor(255, 210, 80)

# ★ 2026-12-30：2D 底图「可走 / 不可走」配色（用户要求：可走=绿，不能走=红）
#   可走：绿色（余量充足更亮）；不可走：红系（固定障碍=深红，实时障碍=亮红，
#   移动障碍=橙红，膨胀/缓冲带=暗红，未知=暗红灰）。所有格子的 occ 实际取值是
#   0/1（不是常量 OCC=2），所以障碍判定一律用 occ > 0。
BG_UNKNOWN = (44, 24, 28)          # 未知（不可走）
BG_BLOCKED = (108, 44, 44)         # 已探索但不可走（膨胀区/贴障碍缓冲带）
BG_WALK = (38, 120, 82)            # 可走
BG_WALK_FAR = (46, 150, 104)       # 可走且离障碍较远（余量充足，更亮）
BG_OCC_STATIC = (196, 52, 48)      # 固定障碍（场景墙）
BG_OCC_LIVE = (250, 92, 66)        # 实时/未固化障碍
BG_OCC_MOVING = (255, 150, 60)     # 移动障碍（人/临时物）


def _rdp(pts, eps):
    """Ramer-Douglas-Peucker 折线抽稀：保留形状，去掉冗余点。"""
    if len(pts) <= 2 or eps <= 0:
        return list(pts)
    x0, y0 = pts[0]
    x1, y1 = pts[-1]
    dx, dy = x1 - x0, y1 - y0
    L = math.hypot(dx, dy)
    imax, dmax = 0, 0.0
    for i in range(1, len(pts) - 1):
        px, py = pts[i]
        if L < 1e-9:
            d = math.hypot(px - x0, py - y0)
        else:
            d = abs(dy * (px - x0) - dx * (py - y0)) / L
        if d > dmax:
            dmax, imax = d, i
    if dmax > eps:
        left = _rdp(pts[:imax + 1], eps)
        right = _rdp(pts[imax:], eps)
        return left[:-1] + right
    return [pts[0], pts[-1]]


class MapView2D(QtWidgets.QWidget):
    goalClicked = QtCore.Signal(float, float)          # 世界坐标
    routeDrawn = QtCore.Signal(object)                 # [(x,y), ...] 世界坐标
    segsEdited = QtCore.Signal(object)                 # 编辑模式：分段列表被改动

    EDIT_COLORS = (QtGui.QColor(199, 146, 234), QtGui.QColor(121, 196, 255),
                   QtGui.QColor(240, 198, 116), QtGui.QColor(129, 236, 180),
                   QtGui.QColor(255, 158, 38), QtGui.QColor(248, 113, 113))

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(300, 300)
        self.setMouseTracking(True)
        self.setFocusPolicy(QtCore.Qt.StrongFocus)

        self.gm = None
        self.path = []            # [(x,y)]
        self.route = []           # 用户画的线 [(x,y)]
        self.robot = (0.0, 0.0, 0.0)
        self.robot_visible = True

        self.zoom = 14.0          # 像素 / 米
        self.center = (0.0, 0.0)  # 世界坐标（视图中心）
        self._bg = None
        self._bg_version = -1
        self._drag_mode = None    # 'route' | 'pan' | 'vertex'
        self._pan_start = None
        self._pan_center = None
        self._route_pts = []       # 已采样的路线点（按间距 append）
        self._route_hover = None   # 鼠标当前位置（只用于画跟手虚线，不参与间距判定）

        # ★ 2026-12-28 路线编辑模式（「场景与路线」选项卡用）
        self.edit_mode = False
        self.edit_segs = []        # [[(x,y),...], ...] 正在编辑的分段（深拷贝自路线库）
        self.edit_scene = False    # True 时底图来自固定场景（只读，不参与实时建图）
        self.sel = None            # (seg_i, v_i) 选中的顶点
        self.sel_seg = None        # 选中的分段（高亮）
        self._undo = []            # 编辑撤销栈（最多 40 步）
        self._drag_vi = None
        self._drag_moved = False

    # ---------------- 数据 ----------------
    def set_map(self, gm):
        self.gm = gm
        self._bg = None
        self._bg_version = -1
        self._bg_t = 0.0
        self.update()

    def set_path(self, path):
        self.path = list(path or [])
        self.update()

    def set_route(self, route):
        self.route = list(route or [])
        self.update()

    def set_robot(self, x, y, yaw, visible=True):
        self.robot = (x, y, yaw)
        self.robot_visible = visible
        self.update()

    # ---------------- 路线编辑模式 ----------------
    def set_edit_mode(self, on, segs=None):
        """进入/退出编辑模式。进入时把 segs 深拷贝进 edit_segs（原路线不被改）。"""
        self.edit_mode = bool(on)
        self.edit_scene = bool(on)
        self._drag_mode = None
        self._route_pts = []
        self._route_hover = None
        self.sel = None
        self.sel_seg = None
        self._undo = []
        self._drag_vi = None
        if on:
            self.edit_segs = [[(float(p[0]), float(p[1])) for p in seg]
                              for seg in (segs or [])]
        else:
            self.edit_segs = []
        self.update()

    def set_edit_segs(self, segs, keep_undo=False):
        if not keep_undo:
            self._undo = []
        self.edit_segs = [[(float(p[0]), float(p[1])) for p in seg]
                          for seg in (segs or [])]
        self.sel = None
        self.sel_seg = None
        self.update()

    def _push_undo(self):
        self._undo.append([[list(p) for p in seg] for seg in self.edit_segs])
        if len(self._undo) > 40:
            self._undo = self._undo[-40:]

    def undo(self):
        if not self._undo:
            return False
        self.edit_segs = [[tuple(p) for p in seg] for seg in self._undo.pop()]
        self.sel = None
        self.sel_seg = None
        self.segsEdited.emit(self.edit_segs)
        self.update()
        return True

    def set_sel_seg(self, i):
        self.sel_seg = i
        self.sel = None
        self.update()

    def add_edit_seg(self, pts):
        if len(pts) >= 2:
            self._push_undo()
            self.edit_segs.append([(float(p[0]), float(p[1])) for p in pts])
            self.sel_seg = len(self.edit_segs) - 1
            self.sel = None
            self.segsEdited.emit(self.edit_segs)
            self.update()

    def _seg_world_pt(self, seg_i, frac=0.5):
        """取分段上按弧长比例 frac 处的点（给「插入点」用）。"""
        if not (0 <= seg_i < len(self.edit_segs)):
            return None
        pts = self.edit_segs[seg_i]
        if len(pts) < 2:
            return None
        L = sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
                for i in range(len(pts) - 1))
        if L <= 1e-9:
            return None
        want = L * max(0.0, min(1.0, frac))
        acc = 0.0
        for i in range(len(pts) - 1):
            d = math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
            if acc + d >= want:
                t = (want - acc) / d if d > 1e-9 else 0.0
                return (pts[i][0] + (pts[i + 1][0] - pts[i][0]) * t,
                        pts[i][1] + (pts[i + 1][1] - pts[i][1]) * t)
            acc += d
        return None

    def _nearest_vertex(self, wx, wy, max_px=12.0):
        """找离世界点 (wx,wy) 最近的顶点 → (seg_i, v_i, dist_px) 或 None。"""
        best = None
        for si, seg in enumerate(self.edit_segs):
            for vi, (x, y) in enumerate(seg):
                d = math.hypot(x - wx, y - wy) * self.zoom
                if d <= max_px and (best is None or d < best[2]):
                    best = (si, vi, d)
        return best

    def fit_map(self):
        """按已探索（free/occ）区域自动适配；地图还空就复位默认视图。"""
        gm = self.gm
        if gm is None:
            self.zoom = 14.0
            self.center = (0.0, 0.0)
            self.update()
            return
        with gm._lk:
            explore = (gm.free == FREE) | (gm.occ > 0)
        if not explore.any():
            self.zoom = 14.0
            self.center = (0.0, 0.0)
            self.update()
            return
        ys, xs = np.nonzero(explore)
        x0 = gm.origin + float(xs.min()) * gm.res
        x1 = gm.origin + float(xs.max() + 1) * gm.res
        y0 = gm.origin + float(ys.min()) * gm.res
        y1 = gm.origin + float(ys.max() + 1) * gm.res
        cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        w = max(1.0, x1 - x0)
        h = max(1.0, y1 - y0)
        vw, vh = max(200, self.width()), max(200, self.height())
        self.zoom = float(np.clip(min(vw * 0.88 / w, vh * 0.88 / h), 4.0, 90.0))
        self.center = (cx, cy)
        self.update()

    # ---------------- 坐标换算 ----------------
    def _to_screen(self, x, y):
        w, h = self.width(), self.height()
        return (w / 2 + (x - self.center[0]) * self.zoom,
                h / 2 - (y - self.center[1]) * self.zoom)

    def _to_world(self, sx, sy):
        w, h = self.width(), self.height()
        return (self.center[0] + (sx - w / 2) / self.zoom,
                self.center[1] - (sy - h / 2) / self.zoom)

    # ---------------- 背景缓存 ----------------
    def _build_bg_image(self):
        """由 gm 生成 QImage（耗时 ~14 ms，放在后台线程调用，主线程只做接管）。

        ★ 2026-12-30 可走/不可走配色（用户：可走=绿、不能走=红）：
            未知                  = 暗红灰（不能走）
            已探索但不可走         = 暗红（膨胀区/贴障碍缓冲带，cost==0）
            可走（cost>0）         = 绿色（离障碍越远越亮）
            固定障碍 static_occ    = 深红（场景墙，永不衰减）
            实时/未固化障碍 occ>0  = 亮橙红（实时点云新建、尚未固化进场景）
            移动障碍 moving>0.10   = 橙色（人/临时物，只在当前避障里有效）
        编辑模式（edit_scene）只看固定场景，不叠加实时点云（底图干净、可编辑）。
        """
        gm = self.gm
        if gm is None:
            return None, -1
        n = gm.n
        img = np.empty((n, n, 3), np.uint8)
        img[:, :] = BG_UNKNOWN                   # 未知（不可走）
        with gm._lk:
            cost = gm.cost_grid().copy()
            occ = (gm.occ > 0).copy()            # ★ 实际 occ 取值是 0/1，不是常量 OCC=2
            free = (gm.free == FREE).copy()
            st = gm.static_occ.copy() if gm.static_occ is not None else None
            sf = gm.static_free.copy() if (st is not None and gm.static_free is not None) else None
            mv = (gm.moving > 0.10).copy() if st is not None else None
            ver = gm._version
        if st is not None and self.edit_scene:
            # 编辑模式只看干净的固定场景（不叠加实时/移动障碍）
            walk = (cost > 0) & (sf if sf is not None else True)
            img[walk] = BG_WALK
            img[walk & (cost >= 100)] = BG_WALK_FAR
            if sf is not None:
                img[sf & (~walk) & (~st)] = BG_BLOCKED
            img[st] = BG_OCC_STATIC
        else:
            # 可走（有通行代价）：绿色，余量越充足越亮
            walk = cost > 0
            img[walk] = BG_WALK
            far = walk & (cost >= 100)
            img[far] = BG_WALK_FAR
            # 已探索但不可走（在膨胀区/贴障碍缓冲带内）→ 暗红
            img[free & (~walk) & (~occ)] = BG_BLOCKED
            if st is not None:
                if sf is not None:
                    img[sf & (~walk) & (~st)] = BG_BLOCKED
                img[st] = BG_OCC_STATIC          # 固定障碍（深红）
                live = occ & (~st)
                img[live] = BG_OCC_LIVE          # 实时/未固化（亮橙红）
                if mv is not None:
                    img[mv & (~st)] = BG_OCC_MOVING  # 移动障碍（橙）
            else:
                img[occ] = BG_OCC_LIVE           # 实时障碍（亮橙红）
        img = np.ascontiguousarray(np.flipud(img))  # 行 0 在上 = y 大
        qimg = QtGui.QImage(img.data, n, n, n * 3, QtGui.QImage.Format_RGB888).copy()
        return qimg, ver

    # 编辑模式只显示固定场景底图
    def _rebuild_bg(self):
        qimg, ver = self._build_bg_image()
        self._bg = qimg
        self._bg_version = ver
        self._bg_t = time.time()

    def set_bg_image(self, qimg, ver):
        """接收后台线程生成的背景（主线程调用，只换指针）。"""
        if qimg is None:
            return
        self._bg = qimg
        self._bg_version = ver
        self._bg_t = time.time()
        self.update()

    # ---------------- 绘制 ----------------
    def paintEvent(self, ev):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing, True)
        p.fillRect(self.rect(), BG)

        gm = self.gm
        if gm is not None:
            # 背景由后台线程按需生成（_bg);主线程这里只在还没有时兜底建一次
            if self._bg is None:
                self._rebuild_bg()
            if self._bg is not None:
                n = gm.n
                # 地图左下角 -> 屏幕
                x0, y0 = self._to_screen(gm.origin, gm.origin + gm.size_m)
                size = gm.size_m * self.zoom
                p.setRenderHint(QtGui.QPainter.SmoothPixmapTransform, False)
                p.drawImage(QtCore.QRectF(x0, y0, size, size), self._bg)

        # 网格（每 1 m）
        if self.zoom >= 8:
            pen = QtGui.QPen(QtGui.QColor(255, 255, 255, 22), 1)
            p.setPen(pen)
            w, h = self.width(), self.height()
            cx = self.center[0]
            cy = self.center[1]
            half_x = w / 2 / self.zoom
            half_y = h / 2 / self.zoom
            x = math.floor(cx - half_x)
            while x <= cx + half_x:
                sx, _ = self._to_screen(x, 0)
                p.drawLine(int(sx), 0, int(sx), h)
                x += 1
            y = math.floor(cy - half_y)
            while y <= cy + half_y:
                _, sy = self._to_screen(0, y)
                p.drawLine(0, int(sy), w, int(sy))
                y += 1

        # ★ 路线编辑模式：分段（每段不同颜色）+ 顶点 + 选中高亮
        if self.edit_mode:
            self._paint_edit(p)

        # 路线（用户画的，橙）
        if self.route and not self.edit_mode:
            pen = QtGui.QPen(C_ROUTE, 2.5)
            pen.setCapStyle(QtCore.Qt.RoundCap)
            p.setPen(pen)
            pts = [self._to_screen(x, y) for x, y in self.route]
            for i in range(len(pts) - 1):
                p.drawLine(QtCore.QPointF(*pts[i]), QtCore.QPointF(*pts[i + 1]))
            for pt in pts:
                p.setBrush(C_ROUTE)
                p.drawEllipse(QtCore.QPointF(*pt), 3.5, 3.5)

        # 规划路径（青）
        if len(self.path) >= 2:
            pen = QtGui.QPen(C_PATH, 2.5)
            pen.setCapStyle(QtCore.Qt.RoundCap)
            p.setPen(pen)
            pts = [self._to_screen(x, y) for x, y in self.path]
            for i in range(len(pts) - 1):
                p.drawLine(QtCore.QPointF(*pts[i]), QtCore.QPointF(*pts[i + 1]))
            # 终点
            p.setBrush(C_GOAL)
            p.setPen(QtGui.QPen(C_GOAL, 1))
            p.drawEllipse(QtCore.QPointF(*pts[-1]), 4.5, 4.5)

        # 正在拖的路线（已采样点 + 跟手的当前点）
        if self._route_pts or self._route_hover is not None:
            pen = QtGui.QPen(C_ROUTE, 2.0, QtCore.Qt.DashLine)
            p.setPen(pen)
            pts = [self._to_screen(x, y) for x, y in self._route_pts]
            if self._route_hover is not None:
                pts.append(self._to_screen(*self._route_hover))
            for i in range(len(pts) - 1):
                p.drawLine(QtCore.QPointF(*pts[i]), QtCore.QPointF(*pts[i + 1]))

        # 机器人
        if self.robot_visible:
            rx, ry, yaw = self.robot
            s = self._to_screen(rx, ry)
            p.save()
            p.translate(s[0], s[1])
            p.rotate(-math.degrees(yaw))
            p.setPen(QtGui.QPen(C_ROBOT, 2))
            p.setBrush(QtGui.QColor(90, 170, 255, 110))
            p.drawPolygon(QtGui.QPolygonF([
                QtCore.QPointF(12, 0), QtCore.QPointF(-8, 7),
                QtCore.QPointF(-5, 0), QtCore.QPointF(-8, -7)]))
            p.restore()

        # 比例尺
        self._draw_scale(p)
        # ★ 图例（可走=绿，不可走=红）
        if gm is not None:
            self._draw_legend(p)
        p.end()

    def _draw_legend(self, p):
        """左上角图例：可走=绿、不可走=红（含固定/实时/移动障碍色块）。"""
        items = [
            ("可走", BG_WALK_FAR),
            ("不可走", BG_BLOCKED),
            ("固定障碍", BG_OCC_STATIC),
            ("实时障碍", BG_OCC_LIVE),
            ("移动障碍", BG_OCC_MOVING),
        ]
        x0, y0 = 10, 10
        sw, sh, gap = 13, 11, 6
        try:
            p.setFont(QtGui.QFont("Microsoft YaHei", 8))
        except Exception:
            pass
        fm = p.fontMetrics()
        total_w = 0
        for name, _ in items:
            total_w += sw + 4 + fm.horizontalAdvance(name) + 10
        # 半透明底
        p.setPen(QtCore.Qt.NoPen)
        p.setBrush(QtGui.QColor(8, 13, 17, 190))
        p.drawRoundedRect(QtCore.QRectF(x0 - 6, y0 - 4, total_w + 8, sh + 10), 4, 4)
        cx = x0
        for name, col in items:
            p.setPen(QtGui.QPen(QtGui.QColor(0, 0, 0, 120), 1))
            p.setBrush(QtGui.QColor(*col))
            p.drawRect(QtCore.QRectF(cx, y0, sw, sh))
            p.setPen(QtGui.QPen(QtGui.QColor(214, 232, 240), 1))
            p.drawText(QtCore.QPointF(cx + sw + 4, y0 + sh - 2), name)
            cx += sw + 4 + fm.horizontalAdvance(name) + 10

    def _paint_edit(self, p):
        """编辑模式绘制：各分段不同颜色 + 顶点（可拖）+ 选中顶点（白圈）。"""
        for si, seg in enumerate(self.edit_segs):
            col = self.EDIT_COLORS[si % len(self.EDIT_COLORS)]
            if si == self.sel_seg:
                col = QtGui.QColor(col.red(), col.green(), col.blue(), 255)
            pts = [self._to_screen(x, y) for x, y in seg]
            pen = QtGui.QPen(col, 4.0 if si == self.sel_seg else 2.6)
            pen.setCapStyle(QtCore.Qt.RoundCap)
            p.setPen(pen)
            for i in range(len(pts) - 1):
                p.drawLine(QtCore.QPointF(*pts[i]), QtCore.QPointF(*pts[i + 1]))
            # 段首/段尾标记（绿=起点，红=终点）
            if pts:
                p.setPen(QtGui.QPen(QtGui.QColor(80, 230, 140), 1))
                p.setBrush(QtGui.QColor(80, 230, 140))
                p.drawEllipse(QtCore.QPointF(*pts[0]), 5.0, 5.0)
            # 顶点
            for vi, pt in enumerate(pts):
                sel = (self.sel == (si, vi))
                p.setPen(QtGui.QPen(QtGui.QColor(255, 255, 255), 2 if sel else 1))
                p.setBrush(QtGui.QColor(255, 255, 255) if sel else col)
                p.drawEllipse(QtCore.QPointF(*pt), 5.5 if sel else 3.2,
                              5.5 if sel else 3.2)
            # 段号
            if len(pts) >= 1:
                p.setPen(QtGui.QPen(QtGui.QColor(230, 240, 245), 1))
                p.setFont(QtGui.QFont("Microsoft YaHei", 8, QtGui.QFont.Bold))
                p.drawText(QtCore.QPointF(pts[0][0] + 7, pts[0][1] - 7), f"S{si + 1}")
        # 正在拖的顶点：虚线连到原位置
        if self._drag_vi is not None and self.sel is not None:
            si, vi = self.sel
            if 0 <= si < len(self.edit_segs) and 0 <= vi < len(self.edit_segs[si]):
                wx, wy = self.edit_segs[si][vi]
                sx, sy = self._to_screen(wx, wy)
                p.setPen(QtGui.QPen(QtGui.QColor(255, 255, 255, 180), 1.5,
                                    QtCore.Qt.DashLine))
                p.drawLine(QtCore.QPointF(sx - 12, sy), QtCore.QPointF(sx + 12, sy))
                p.drawLine(QtCore.QPointF(sx, sy - 12), QtCore.QPointF(sx, sy + 12))

    def _draw_scale(self, p):
        target_px = 80.0
        meters = target_px / self.zoom
        nice = 1.0
        for c in (0.5, 1, 2, 5, 10, 20):
            if c >= meters:
                nice = c
                break
        else:
            nice = 20.0
        px = nice * self.zoom
        x0 = self.width() - px - 20
        y0 = self.height() - 24
        p.setPen(QtGui.QPen(QtGui.QColor(200, 220, 230, 180), 1.5))
        p.drawLine(QtCore.QPointF(x0, y0), QtCore.QPointF(x0 + px, y0))
        p.drawLine(QtCore.QPointF(x0, y0 - 4), QtCore.QPointF(x0, y0 + 4))
        p.drawLine(QtCore.QPointF(x0 + px, y0 - 4), QtCore.QPointF(x0 + px, y0 + 4))
        p.setPen(QtGui.QColor(200, 220, 230, 200))
        p.setFont(QtGui.QFont("Microsoft YaHei", 8))
        p.drawText(QtCore.QPointF(x0, y0 - 8), f"{nice:g} m")

    # ---------------- 鼠标 ----------------
    def mousePressEvent(self, ev):
        pos = ev.position()
        wx, wy = self._to_world(pos.x(), pos.y())
        if ev.button() == QtCore.Qt.LeftButton:
            if self.edit_mode:
                hit = self._nearest_vertex(wx, wy)
                if hit is not None:
                    si, vi, _d = hit
                    self.sel = (si, vi)
                    self.sel_seg = si
                    self._drag_vi = (si, vi)
                    self._drag_moved = False
                    self._drag_mode = "vertex"
                    self._undo_snap = [[list(p) for p in seg] for seg in self.edit_segs]
                    self.update()
                    return
                near = self._nearest_on_segs(wx, wy, max_px=10.0)
                if near is not None and not (ev.modifiers() & QtCore.Qt.ShiftModifier):
                    self.sel_seg = near[0]
                    self.sel = None
                    self._drag_mode = None
                    self.update()
                    return
            self._drag_mode = "route"
            self._route_pts = [(wx, wy)]
            self._route_hover = (wx, wy)
            self._down_screen = (pos.x(), pos.y())
        elif ev.button() == QtCore.Qt.RightButton:
            self._drag_mode = "pan"
            self._pan_start = (pos.x(), pos.y())
            self._pan_center = self.center
            self._r_down_screen = (pos.x(), pos.y())
            self._r_down_vertex = self._nearest_vertex(wx, wy) if self.edit_mode else None
        self.update()

    def mouseMoveEvent(self, ev):
        pos = ev.position()
        if self._drag_mode == "vertex" and self.sel is not None and (ev.buttons() & QtCore.Qt.LeftButton):
            wx, wy = self._to_world(pos.x(), pos.y())
            si, vi = self.sel
            if 0 <= si < len(self.edit_segs) and 0 <= vi < len(self.edit_segs[si]):
                self.edit_segs[si][vi] = (wx, wy)
                self._drag_moved = True
            self.update()
            return
        if self._drag_mode == "route" and (ev.buttons() & QtCore.Qt.LeftButton):
            wx, wy = self._to_world(pos.x(), pos.y())
            self._route_hover = (wx, wy)
            if not self._route_pts:
                self._route_pts = [(wx, wy)]
            else:
                # 间距只和「上一个已采样点」比，跟手点不参与比较
                # （旧版把末点当跟手点直接覆写 → 相邻帧永远小于阈值 → 永远只有一个点）
                lx, ly = self._route_pts[-1]
                if math.hypot(wx - lx, wy - ly) >= self._route_step():
                    self._route_pts.append((wx, wy))
            self.update()
        elif self._drag_mode == "pan" and self._pan_start is not None:
            dx = (pos.x() - self._pan_start[0]) / self.zoom
            dy = (pos.y() - self._pan_start[1]) / self.zoom
            self.center = (self._pan_center[0] - dx, self._pan_center[1] + dy)
            self.update()

    def _nearest_on_segs(self, wx, wy, max_px=10.0):
        """找离世界点 (wx,wy) 最近的分段上的点 → (seg_i, dist_px) 或 None。"""
        best = None
        for si, seg in enumerate(self.edit_segs):
            for i in range(len(seg) - 1):
                _q, d, _t = _project_to_segment((wx, wy), seg[i], seg[i + 1])
                dp = d * self.zoom
                if dp <= max_px and (best is None or dp < best[1]):
                    best = (si, dp)
        return best

    def _route_step(self):
        """采样间距：屏幕上约 6 px，但不小于 0.08 m（跟缩放走）。"""
        return max(0.08, 6.0 / self.zoom)

    def mouseReleaseEvent(self, ev):
        if self._drag_mode == "vertex":
            si, vi = self.sel if self.sel is not None else (-1, -1)
            if self._drag_moved and getattr(self, "_undo_snap", None) is not None:
                self._undo.append(self._undo_snap)
                if len(self._undo) > 40:
                    self._undo = self._undo[-40:]
                self.segsEdited.emit(self.edit_segs)
            self._drag_mode = None
            self._drag_vi = None
            self._undo_snap = None
            self.update()
            return
        if ev.button() == QtCore.Qt.RightButton and self.edit_mode:
            pos = ev.position()
            ds = (pos.x() - getattr(self, "_r_down_screen", (pos.x(), pos.y()))[0],
                  pos.y() - getattr(self, "_r_down_screen", (pos.x(), pos.y()))[1])
            if math.hypot(*ds) < 5.0:
                hit = getattr(self, "_r_down_vertex", None)
                if hit is not None:
                    si, vi, _d = hit
                    self._push_undo()
                    self.edit_segs[si].pop(vi)
                    if len(self.edit_segs[si]) < 2:
                        self.edit_segs.pop(si)
                        self.sel_seg = None
                    self.sel = None
                    self.segsEdited.emit(self.edit_segs)
                    self.update()
                    return
            self._drag_mode = None
            self._pan_start = None
            self.update()
            return
        if self._drag_mode == "route" and ev.button() == QtCore.Qt.LeftButton:
            pts = list(self._route_pts)
            ds = (ev.position().x() - self._down_screen[0],
                  ev.position().y() - self._down_screen[1])
            moved = math.hypot(*ds)
            # 松手位置也补进路线（快速拖拽可能最后一个 move 没超过采样间距）
            wx, wy = self._to_world(ev.position().x(), ev.position().y())
            if pts and math.hypot(wx - pts[-1][0], wy - pts[-1][1]) > 1e-6:
                if math.hypot(wx - pts[-1][0], wy - pts[-1][1]) >= self._route_step() * 0.5:
                    pts.append((wx, wy))
                else:
                    pts[-1] = (wx, wy)
            self._route_pts = []
            self._route_hover = None
            self._drag_mode = None
            if self.edit_mode:
                if len(pts) >= 2:
                    simp = [pts[0]]
                    for q in pts[1:]:
                        if math.hypot(q[0] - simp[-1][0], q[1] - simp[-1][1]) >= 0.15:
                            simp.append(q)
                    if math.hypot(simp[-1][0] - pts[-1][0], simp[-1][1] - pts[-1][1]) > 1e-6:
                        simp.append(pts[-1])
                    simp = _rdp(simp, 0.06)
                    self.add_edit_seg(simp)
                self.update()
                return
            if moved < 6.0 and len(pts) <= 2:
                self.goalClicked.emit(wx, wy)
            elif len(pts) >= 2:
                # 路径简化：① 间距 <0.15 m 合并（去抖）② RDP 抽稀（容差 0.06 m）
                #   —— 画线只作为「走廊引导线」，点太多既占内存又让橙线看着糊；
                #   规划本身已不依赖逐点经过，这里只保留形状。
                simp = [pts[0]]
                for q in pts[1:]:
                    if math.hypot(q[0] - simp[-1][0], q[1] - simp[-1][1]) >= 0.15:
                        simp.append(q)
                if math.hypot(simp[-1][0] - pts[-1][0], simp[-1][1] - pts[-1][1]) > 1e-6:
                    simp.append(pts[-1])
                simp = _rdp(simp, 0.06)
                self.routeDrawn.emit(simp)
            self.update()
        elif ev.button() == QtCore.Qt.RightButton:
            self._drag_mode = None
            self._pan_start = None
            self.update()

    def wheelEvent(self, ev):
        d = ev.angleDelta().y()
        if d == 0:
            return
        factor = 1.15 if d > 0 else 1 / 1.15
        self.zoom = float(np.clip(self.zoom * factor, 4.0, 90.0))
        self.update()

    def mouseDoubleClickEvent(self, ev):
        if self.edit_mode and ev.button() == QtCore.Qt.LeftButton:
            pos = ev.position()
            wx, wy = self._to_world(pos.x(), pos.y())
            hit = self._nearest_vertex(wx, wy)
            if hit is not None:
                return
            near = self._nearest_on_segs(wx, wy, max_px=12.0)
            if near is not None:
                si = near[0]
                self._push_undo()
                seg = self.edit_segs[si]
                # 找最近线段并插入
                best = None
                for i in range(len(seg) - 1):
                    q, d, _t = _project_to_segment((wx, wy), seg[i], seg[i + 1])
                    if best is None or d < best[1]:
                        best = (i, d, q)
                if best is not None:
                    i, _d, q = best
                    seg.insert(i + 1, q)
                    self.sel = (si, i + 1)
                    self.sel_seg = si
                    self.segsEdited.emit(self.edit_segs)
                    self.update()
                return
        self.fit_map()

    def keyPressEvent(self, ev):
        if self.edit_mode:
            if ev.key() in (QtCore.Qt.Key_Delete, QtCore.Qt.Key_Backspace):
                if self.sel is not None:
                    si, vi = self.sel
                    if 0 <= si < len(self.edit_segs) and 0 <= vi < len(self.edit_segs[si]):
                        self._push_undo()
                        self.edit_segs[si].pop(vi)
                        if len(self.edit_segs[si]) < 2:
                            self.edit_segs.pop(si)
                            self.sel_seg = None
                        self.sel = None
                        self.segsEdited.emit(self.edit_segs)
                        self.update()
                    return
                if self.sel_seg is not None and 0 <= self.sel_seg < len(self.edit_segs):
                    self._push_undo()
                    self.edit_segs.pop(self.sel_seg)
                    self.sel_seg = None
                    self.segsEdited.emit(self.edit_segs)
                    self.update()
                    return
            if (ev.modifiers() & QtCore.Qt.ControlModifier) and ev.key() == QtCore.Qt.Key_Z:
                self.undo()
                return
        super().keyPressEvent(ev)
