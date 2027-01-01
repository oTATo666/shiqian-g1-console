# -*- coding: utf-8 -*-
"""輕量電腦端定位模組（Mid-360 2D 掃描配準 + 200Hz IMU 融合 + ArUco 歸零口）

定位架構
--------
針對實機在無線/無原生里程計場景下的重複巡邏（1→2→3→4→5→6）與斷點續跑需求：
1. **預測層（高頻 IMU + 速度外推）**：
   - 使用 `lowstate` 200Hz IMU 航向角增量（`d_yaw`）與指令速度 `(vx, vy, wz)` 推算先驗位姿。
2. **校正層（2D Scan-to-Map 相關匹配）**：
   - 將當前幀 Mid-360 障礙帶點雲下採樣到 ≤220 點，在先驗位姿鄰域內進行兩級
     Coarse-to-Fine 相關評分搜尋（對齊 `GridMap` 已知佔據/距離場），有效抑制里程計漂移。
   - 僅當匹配得分高於信賴閾值且相對先驗位移合理時才融合更新（拒絕離群跳變）。
3. **視覺地標歸零口（預留 ArUco 鉤子）**：
   - `apply_aruco_correction(marker_id, map_pose, obs_body, weight=1.0)` 供室內展示時
     看到已知 ArUco 二維碼立即消除累積漂移。
"""
from __future__ import annotations

import math
import threading
import time
from typing import Callable, Dict, Optional, Tuple

import numpy as np


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class ScanMatcherLocalizer:
    """純 numpy 輕量 2D 雷達配準 + IMU 融合定位器。"""

    def __init__(
        self,
        initial_pose: Tuple[float, float, float] = (0.0, 0.0, 0.0),
        max_scan_pts: int = 220,
        search_xy_m: float = 0.20,
        search_yaw_deg: float = 8.0,
        min_match_score: float = 0.25,
        blend_alpha: float = 0.65,
    ):
        self._lock = threading.RLock()
        self.x = float(initial_pose[0])
        self.y = float(initial_pose[1])
        self.yaw = _wrap(float(initial_pose[2]))
        self._last_ts = time.time()

        self._imu_yaw_ref: Optional[float] = None
        self._imu_yaw_last: Optional[float] = None

        self.max_scan_pts = int(max_scan_pts)
        self.search_xy_m = float(search_xy_m)
        self.search_yaw_rad = math.radians(float(search_yaw_deg))
        self.min_match_score = float(min_match_score)
        self.blend_alpha = float(blend_alpha)

        # 狀態統計
        self.source = "init"
        self.match_score = 0.0
        self.n_scans = 0
        self.n_matched = 0
        self.n_aruco = 0
        self.last_aruco_id: Optional[str] = None
        self.last_aruco_ts = 0.0

        # 外部位姿同步回調（例如注入 lidar_studio PoseSource / POST /api/v1/pose）
        self._pose_sink: Optional[Callable[[float, float, float, str], None]] = None

        # ArUco 已知地標表：{marker_id: (mx, my, myaw)}
        self.aruco_landmarks: Dict[str, Tuple[float, float, float]] = {}

    def set_pose_sink(self, fn: Optional[Callable[[float, float, float, str], None]]) -> None:
        self._pose_sink = fn

    def _emit_pose(self) -> None:
        sink = self._pose_sink
        if sink is not None:
            try:
                sink(self.x, self.y, self.yaw, self.source)
            except Exception:  # noqa: BLE001
                pass

    # ---------------- 重置 / 手動標定 ----------------
    def reset_pose(self, x: float = 0.0, y: float = 0.0, yaw: float = 0.0, source: str = "reset") -> None:
        with self._lock:
            self.x = float(x)
            self.y = float(y)
            self.yaw = _wrap(float(yaw))
            self._imu_yaw_ref = None
            self._imu_yaw_last = None
            self._last_ts = time.time()
            self.source = source
        self._emit_pose()

    # ---------------- 預測層：IMU + 速度 ----------------
    def update_imu_and_cmd(
        self,
        imu_yaw_rad: Optional[float] = None,
        vx: float = 0.0,
        vy: float = 0.0,
        wz: float = 0.0,
        now: Optional[float] = None,
    ) -> Tuple[float, float, float]:
        """用 200Hz IMU 航向增量與速度外推先驗位姿。"""
        t = float(now if now is not None else time.time())
        with self._lock:
            dt = max(0.0, min(0.5, t - self._last_ts))
            self._last_ts = t

            if imu_yaw_rad is not None and math.isfinite(imu_yaw_rad):
                if self._imu_yaw_last is None:
                    self._imu_yaw_ref = float(imu_yaw_rad)
                    self._imu_yaw_last = float(imu_yaw_rad)
                else:
                    dyaw = _wrap(float(imu_yaw_rad) - self._imu_yaw_last)
                    self._imu_yaw_last = float(imu_yaw_rad)
                    self.yaw = _wrap(self.yaw + dyaw)
            elif abs(wz) > 1e-6 and dt > 0:
                self.yaw = _wrap(self.yaw + float(wz) * dt)

            if dt > 0 and (abs(vx) > 1e-6 or abs(vy) > 1e-6):
                c, s = math.cos(self.yaw), math.sin(self.yaw)
                self.x += (float(vx) * c - float(vy) * s) * dt
                self.y += (float(vx) * s + float(vy) * c) * dt
                if self.source == "init":
                    self.source = "imu_odom"

            pose = (self.x, self.y, self.yaw)
        self._emit_pose()
        return pose

    # ---------------- 校正層：2D Scan-to-Map 配準 ----------------
    def update_scan(self, cloud_body: np.ndarray, gridmap, imu_yaw_rad: Optional[float] = None) -> Tuple[float, float, float, float]:
        """用當前幀機體點雲對齊 GridMap 已知佔據場，返回 (x, y, yaw, score)。"""
        if imu_yaw_rad is not None:
            self.update_imu_and_cmd(imu_yaw_rad=imu_yaw_rad)

        with self._lock:
            x0, y0, yaw0 = self.x, self.y, self.yaw
            self.n_scans += 1

        if cloud_body is None or len(cloud_body) < 20 or gridmap is None:
            return x0, y0, yaw0, 0.0

        # 檢查地圖是否已有足夠佔據格可配準（首幾幀建圖期直接用先驗）
        occ_field = self._build_likelihood_field(gridmap)
        if occ_field is None:
            return x0, y0, yaw0, 0.0

        # 抽稀掃描點到 max_scan_pts，剔除近身與超遠點
        P = np.asarray(cloud_body, dtype=np.float32)[:, :2]
        rr = np.hypot(P[:, 0], P[:, 1])
        P = P[(rr > 0.30) & (rr < 6.0)]
        if len(P) < 15:
            return x0, y0, yaw0, 0.0
        if len(P) > self.max_scan_pts:
            step = max(1, len(P) // self.max_scan_pts)
            P = P[::step][:self.max_scan_pts]

        res = float(gridmap.res)
        nx, ny = int(gridmap.nx), int(gridmap.ny)
        hx, hy = nx // 2, ny // 2

        def eval_pose(px: float, py: float, pyaw: float) -> float:
            c, s = math.cos(pyaw), math.sin(pyaw)
            wx = P[:, 0] * c - P[:, 1] * s + px
            wy = P[:, 0] * s + P[:, 1] * c + py
            ix = np.floor(wx / res).astype(np.int32) + hx
            iy = np.floor(wy / res).astype(np.int32) + hy
            ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
            if not ok.any():
                return 0.0
            return float(occ_field[iy[ok], ix[ok]].mean())

        # Level 1: 粗搜尋
        best_s = eval_pose(x0, y0, yaw0)
        best_p = (x0, y0, yaw0)
        base_s = best_s

        dxy_c = max(res, self.search_xy_m / 2.0)
        dyaw_c = self.search_yaw_rad / 2.0
        for dyaw in (-self.search_yaw_rad, -dyaw_c, 0.0, dyaw_c, self.search_yaw_rad):
            tyaw = _wrap(yaw0 + dyaw)
            c, s = math.cos(tyaw), math.sin(tyaw)
            rx = P[:, 0] * c - P[:, 1] * s
            ry = P[:, 0] * s + P[:, 1] * c
            for dx in (-self.search_xy_m, -dxy_c, 0.0, dxy_c, self.search_xy_m):
                for dy in (-self.search_xy_m, -dxy_c, 0.0, dxy_c, self.search_xy_m):
                    ix = np.floor((rx + x0 + dx) / res).astype(np.int32) + hx
                    iy = np.floor((ry + y0 + dy) / res).astype(np.int32) + hy
                    ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
                    if not ok.any():
                        continue
                    sc = float(occ_field[iy[ok], ix[ok]].mean())
                    # 輕微先驗正則，避免空曠走廊沿牆滑移
                    reg = 0.04 * (math.hypot(dx, dy) / max(1e-6, self.search_xy_m)) + 0.03 * (abs(dyaw) / max(1e-6, self.search_yaw_rad))
                    if (sc - reg) > (best_s - 1e-9):
                        best_s = sc - reg
                        best_p = (x0 + dx, y0 + dy, tyaw)

        # Level 2: 精細搜尋（半格步長）
        bx, by, byaw = best_p
        step_f = res * 0.5
        ang_f = math.radians(1.5)
        for dyaw in (-ang_f, 0.0, ang_f):
            tyaw = _wrap(byaw + dyaw)
            for dx in (-step_f, 0.0, step_f):
                for dy in (-step_f, 0.0, step_f):
                    sc = eval_pose(bx + dx, by + dy, tyaw)
                    if sc > best_s + 1e-6:
                        best_s = sc
                        best_p = (bx + dx, by + dy, tyaw)

        raw_score = eval_pose(*best_p)
        if raw_score >= self.min_match_score and raw_score >= base_s - 0.02:
            a = self.blend_alpha
            with self._lock:
                self.x = x0 + a * (best_p[0] - x0)
                self.y = y0 + a * (best_p[1] - y0)
                self.yaw = _wrap(yaw0 + a * _wrap(best_p[2] - yaw0))
                self.match_score = round(raw_score, 3)
                self.n_matched += 1
                self.source = "scan_match+imu"
                out = (self.x, self.y, self.yaw, raw_score)
            self._emit_pose()
            return out

        with self._lock:
            self.match_score = round(raw_score, 3)
            return self.x, self.y, self.yaw, raw_score

    def match_scan(self, cloud_body: np.ndarray, gridmap, imu_yaw_rad: Optional[float] = None) -> bool:
        """update_scan 的布尔快捷封装：返回本次是否成功匹配并融合。"""
        before = self.n_matched
        self.update_scan(cloud_body, gridmap, imu_yaw_rad=imu_yaw_rad)
        return self.n_matched > before

    @staticmethod
    def _build_likelihood_field(gridmap) -> Optional[np.ndarray]:
        """將 GridMap 佔據格擴散成高斯似然場（0..1），用於穩健 Scan-to-Map 評分。"""
        with gridmap._lock:
            occ = (gridmap.logodds > 0.8)
            if int(occ.sum()) < 25:
                return None
            field = occ.astype(np.float32)
        try:
            import cv2  # noqa: PLC0415
            # 距離變換：距離最近牆 d 格 → exp(-d^2 / (2*sigma^2)), sigma=1.6 格 (8cm)
            free_u8 = (~occ).astype(np.uint8)
            dist = cv2.distanceTransform(free_u8, cv2.DIST_L2, 3)
            field = np.exp(-0.5 * (dist / 1.6) ** 2).astype(np.float32)
            field[dist > 5.0] = 0.0
            return field
        except Exception:  # noqa: BLE001
            # 無 cv2 時用 3×3 鄰域擴散兜底
            pad = np.pad(field, 1, mode="constant")
            blur = (
                pad[1:-1, 1:-1] * 0.6
                + (pad[:-2, 1:-1] + pad[2:, 1:-1] + pad[1:-1, :-2] + pad[1:-1, 2:]) * 0.1
            )
            return np.clip(blur, 0.0, 1.0)

    # ---------------- 預留：ArUco 視覺地標歸零口 ----------------
    def register_aruco_landmark(self, marker_id: str, x: float, y: float, yaw: float) -> None:
        with self._lock:
            self.aruco_landmarks[str(marker_id)] = (float(x), float(y), _wrap(float(yaw)))

    def apply_aruco_correction(
        self,
        marker_id: str,
        robot_pose_world: Optional[Tuple[float, float, float]] = None,
        marker_in_robot: Optional[Tuple[float, float, float]] = None,
        weight: float = 1.0,
    ) -> Tuple[bool, str]:
        """當相機辨識到 ArUco 地標時消除累積漂移（可傳直接世界位姿，或傳地標在機體系觀測反推）。"""
        mid = str(marker_id)
        w = max(0.0, min(1.0, float(weight)))
        target = robot_pose_world
        if target is None and marker_in_robot is not None:
            lm = self.aruco_landmarks.get(mid)
            if lm is None:
                return False, f"未註冊 ArUco 地標 {mid}"
            mx, my, myaw = lm
            bx, by, byaw = marker_in_robot
            # 反推機器人在世界系位姿
            ryaw = _wrap(myaw - byaw)
            c, s = math.cos(ryaw), math.sin(ryaw)
            rx = mx - (bx * c - by * s)
            ry = my - (bx * s + by * c)
            target = (rx, ry, ryaw)
        if target is None:
            return False, "缺少 robot_pose_world 或 marker_in_robot"

        with self._lock:
            self.x = self.x + w * (float(target[0]) - self.x)
            self.y = self.y + w * (float(target[1]) - self.y)
            self.yaw = _wrap(self.yaw + w * _wrap(float(target[2]) - self.yaw))
            self.n_aruco += 1
            self.last_aruco_id = mid
            self.last_aruco_ts = time.time()
            self.source = f"aruco:{mid}"
        self._emit_pose()
        return True, f"已由 ArUco({mid}) 歸零校正至 ({self.x:.2f}, {self.y:.2f}, {math.degrees(self.yaw):.1f}°)"

    def pose(self) -> Tuple[float, float, float, float]:
        with self._lock:
            return self.x, self.y, self.yaw, self._last_ts

    def status(self) -> dict:
        with self._lock:
            return {
                "x": round(self.x, 3),
                "y": round(self.y, 3),
                "yaw_deg": round(math.degrees(self.yaw), 1),
                "source": self.source,
                "match_score": self.match_score,
                "n_scans": self.n_scans,
                "n_matched": self.n_matched,
                "n_aruco": self.n_aruco,
                "last_aruco_id": self.last_aruco_id,
            }
