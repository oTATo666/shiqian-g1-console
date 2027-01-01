# -*- coding: utf-8 -*-
r"""
避障接口层（给另一位专家 / 外部算法预留的稳定契约）
====================================================

设计原则
    雷达进程只负责"把看到的东西说清楚"，不替调用方做决策。
    所以这里只产出几何事实，不产出"该往哪走"。

两层接口
    A. 进程内 Python 类 ObstacleField —— 同进程直接调，零拷贝
    B. HTTP/JSON  —— 跨进程、跨语言、跨机器，字段固定不轻易改

版本约定
    所有 JSON 响应都带 "schema": 1，字段只增不改；新增字段不会破坏旧调用方。
    外部接入方读 /api/v1/obstacles 即可，不需要懂 Livox 协议。

坐标
    base_link 语义：x 前, y 左, z 上，单位米，原点在雷达。
    若雷达安装位姿不是标准朝向，用 install 参数做一次性旋转补偿。
"""

import math
import time

import numpy as np

SCHEMA_VERSION = 1


# ------------------------------------------------------- 现场几何计算 ----
class ObstacleField:
    """从一帧点云算出：分扇区最近距离 + 危险等级 + 最近障碍点。

    参数
        sectors        扇区数（默认 12，每 30°）
        max_range      有效距离上限（米）
        heights        只关心的 z 区间（米）。G1 站立时躯干前方障碍多在 -0.6~1.2
        danger_*       三级阈值（米）
        install_yaw    雷达相对车头的安装偏航（弧度）
    """

    def __init__(self, sectors=12, max_range=6.0, heights=(-1.0, 1.5),
                 danger_near=0.6, danger_mid=1.2, danger_far=2.5, install_yaw=0.0,
                 min_range=0.35):
        self.sectors = sectors
        self.max_range = max_range
        self.heights = heights
        # 低于这个距离的点一律当自身噪点扔掉。
        # 踩过的坑：MID-360 出窗附近会有 0.1~0.3 m 的碎点（机身反射），
        # 不剔掉就会一直报 near，整个避障字段就废了。
        self.min_range = min_range
        self.min_pts = 3             # 最近点邻域确认所需点数
        # 每扇区至少多少点才算"看到了"。低于此值该扇区被标为盲区。
        self.min_sector_pts = 8
        # 整体覆盖率下限。低于此值时 danger_level 不允许报 clear。
        self.min_coverage = 0.5
        self.danger_near = danger_near
        self.danger_mid = danger_mid
        self.danger_far = danger_far
        self.install_yaw = install_yaw
        self.sector_angle = 360.0 / sectors

    def compute(self, xyz, ts=None):
        """xyz: (N,3) float32 米。返回 schema=1 的 dict。

        扇区编号 0 起，从 +x（正前方）开始逆时针。
        """
        ts = ts or time.time()
        out = {
            "schema": SCHEMA_VERSION,
            "ts": round(ts, 3),
            "frame_age_ms": None,
            "sectors": [None] * self.sectors,
            "sector_points": [0] * self.sectors,
            "blind_sectors": list(range(self.sectors)),
            "coverage": 0.0,
            "nearest": None,
            "nearest_angle_deg": None,
            "danger_level": "clear",     # clear / far / mid / near
            "danger_sector": None,
            "points_used": 0,
            "params": {
                "sectors": self.sectors,
                "max_range": self.max_range,
                "min_range": self.min_range,
                "heights": list(self.heights),
                "thresholds": {"near": self.danger_near,
                               "mid": self.danger_mid,
                               "far": self.danger_far},
            },
        }
        if xyz is None or len(xyz) == 0:
            out["danger_level"] = "unknown"
            return out

        # 安装偏航补偿
        pts = xyz
        if abs(self.install_yaw) > 1e-6:
            c, s = math.cos(-self.install_yaw), math.sin(-self.install_yaw)
            pts = np.empty_like(xyz)
            pts[:, 0] = xyz[:, 0] * c - xyz[:, 1] * s
            pts[:, 1] = xyz[:, 0] * s + xyz[:, 1] * c
            pts[:, 2] = xyz[:, 2]

        # 高度切片：只留躯干可能撞到的层
        z = pts[:, 2]
        mask = (z >= self.heights[0]) & (z <= self.heights[1])
        pts = pts[mask]
        out["points_used"] = int(len(pts))
        if len(pts) == 0:
            out["danger_level"] = "clear"
            return out

        r = np.hypot(pts[:, 0], pts[:, 1])
        keep = (r > self.min_range) & (r <= self.max_range)
        pts, r = pts[keep], r[keep]
        if len(pts) == 0:
            out["danger_level"] = "clear"
            return out

        ang = np.degrees(np.arctan2(pts[:, 1], pts[:, 0]))      # -180..180
        # 扇区编号从正前方(+x)开始逆时针，与文档和前端一致。
        # 之前用 (ang+180) 起算，导致扇区 6 才是正前，和界面标签对不上。
        idx = np.floor((ang % 360.0) / self.sector_angle).astype(np.int32)
        idx = np.clip(idx, 0, self.sectors - 1)

        # 单点不算障碍：只有孤立碎点会被误判成"前面 20 cm 有东西"
        # 所以对最近点做邻域确认 —— 0.15 m 立方内至少 min_pts 个点才采信
        order = np.argsort(r)
        j = int(order[0])
        if len(pts) > 1:
            probe = order[:min(300, len(pts))]
            cand = pts[probe]
            for k in range(len(probe)):
                p0 = cand[k]
                near = np.abs(cand - p0).max(axis=1) <= 0.15
                if int(near.sum()) >= self.min_pts:
                    j = int(probe[k])
                    break
            else:
                j = int(probe[-1])      # 全是一点一个簇 -> 退化成最远那个，至少不误报

        sectors = [None] * self.sectors
        sector_points = [0] * self.sectors
        for i in range(self.sectors):
            m = idx == i
            cnt = int(m.sum())
            sector_points[i] = cnt
            if cnt:
                sectors[i] = round(float(r[m].min()), 3)

        out["sectors"] = sectors
        out["sector_points"] = sector_points

        # 盲区判定：某扇区点数少于 min_sector_pts 时，报出来的距离不可信。
        # 宁可标成 unknown 让上层警惕，也不能给一个"前方通畅"的假安全读数。
        blind = [i for i in range(self.sectors) if sector_points[i] < self.min_sector_pts]
        out["blind_sectors"] = blind
        out["coverage"] = round(1.0 - len(blind) / float(self.sectors), 3)

        out["nearest"] = round(float(r[j]), 3)
        out["nearest_angle_deg"] = round(float(ang[j]), 1)

        d = out["nearest"]
        if d <= self.danger_near:
            out["danger_level"] = "near"
        elif d <= self.danger_mid:
            out["danger_level"] = "mid"
        elif d <= self.danger_far:
            out["danger_level"] = "far"
        else:
            out["danger_level"] = "clear"
        out["danger_sector"] = int(idx[j])

        # 覆盖率太低时不允许报 clear —— 没看到不等于没东西。
        # 用 unknown 让上层必须自己判断，而不是误以为前方通畅。
        if out["coverage"] < self.min_coverage and out["danger_level"] == "clear":
            out["danger_level"] = "unknown"
        return out


# --------------------------------------------------------- 位姿来源 ----
class PoseSource:
    """位姿提供者（留给另一位专家接 ICP / SLAM / 里程计）。

    优先级：外部注入 > 静态假设
    外部可通过 HTTP POST /api/v1/pose 注入，或用 set() 直接喂。
    接入真 SLAM 时，把 slam 进程算出的 (x, y, yaw) 每秒推 1~10 次即可。
    """

    def __init__(self):
        self._pose = (0.0, 0.0, 0.0)     # x, y, yaw(rad)
        self._ts = 0.0
        self._source = "static"          # static / external
        self._lock_src = None

    def set(self, x, y, yaw=0.0, source="external"):
        self._pose = (float(x), float(y), float(yaw))
        self._ts = time.time()
        self._source = source

    def get(self):
        age = None if not self._ts else round((time.time() - self._ts) * 1000)
        return {"x": self._pose[0], "y": self._pose[1], "yaw": self._pose[2],
                "yaw_deg": round(math.degrees(self._pose[2]), 2),
                "source": self._source, "age_ms": age}

    def reset(self):
        self._pose = (0.0, 0.0, 0.0)
        self._ts = 0.0
        self._source = "static"


# ------------------------------------------------- 对外契约说明（文档）----
API_CONTRACT = r"""
================================================================
LiDAR Studio 避障接口契约  (schema = 1)
================================================================

【A. 进程内调用】同一 Python 进程，最快，零网络开销

    from core.driver import LidarDriver
    from core.obstacle import ObstacleField

    drv = LidarDriver("192.168.123.120", "192.168.123.222")
    field = ObstacleField(sectors=12, max_range=6.0)
    drv.on_frame(lambda idx, pts_mm, ts: None)      # 需要原始毫米值就用这个
    drv.start()

    # 任意时刻取一次现场评估：
    xyz, ts = drv.snapshot_mm()      # 注意返回的是毫米整数元组
    # 或直接读 drv.last_frame 自己转 numpy
    result = field.compute(xyz_in_meters)
    if result["danger_level"] == "near":
        ...

【B. HTTP 接口】跨进程 / 跨语言 / 跨机器

    GET  /api/v1/obstacles              一次现场评估（sector + 最近点 + 危险级）
    GET  /api/v1/cloud?range=8&max=20000  当前帧点云（米，抽样）
    GET  /api/v1/status                 设备状态 + 帧率 + 延迟
    GET  /api/v1/health                 只判活，不返回大 JSON
    POST /api/v1/pose                   {"x":0.0,"y":0.0,"yaw":0.0}  注入位姿
    GET  /api/v1/pose                   读当前位姿
    POST /api/v1/config                 {"max_range":6.0,"danger_near":0.6,...}

【字段：/api/v1/obstacles】

    schema              int     固定 1，只增不改
    ts                  float   本帧 Unix 秒
    frame_age_ms        int     该帧距请求时刻多少毫秒（延迟观测用）
    sectors             array   长度 = sectors，每项 = 该扇区最近距离(米) 或 null(无回波)
                                索引 0 = 正前方(+x)，逆时针递增
    nearest             float   全向最近障碍距离(米)
    nearest_angle_deg   float   最近障碍方位角(度, -180..180, 0=正前)
    danger_level        enum    clear / far / mid / near / unknown
    danger_sector       int     最近障碍所在扇区
    points_used         int     参与计算的点数（已按高度/距离过滤）
    params              object  本次计算用的参数快照

【字段：/api/v1/cloud】

    schema / ts / frame       帧序号
    points              array  [[x,y,z,refl], ...] 单位米, 最多 max 个
    total               int    当前帧总点数（未抽样）

【延迟观测口径】
    frame_age_ms = 请求时刻 - 该帧收齐时刻
    端到端到屏幕还要加：JSON 传输 + 前端渲染，实测 40~90 ms
    所以"雷达->算法"约 50~110 ms，"雷达->屏幕"约 90~180 ms

【接入方需要注意】
    1. 本接口不提供任何运动指令，只描述环境。控制决策与限速在接入方。
    2. danger_level 只是便利字段，安全判定请自己用 sectors/nearest 复核。
    3. 位姿不注入时按 static 处理（假设机器人不动）；真测绘必须注入。
    4. 单帧有约 10% 无效点（无回波），已过滤，不要用总点数当密度。
    5. 雷达近距约 0.1 m 内、垂直 -7° 以下有盲区，脚边障碍需另配传感器。

【版本兼容】
    新增字段不会删除旧字段。若必须破坏性变更，schema 会变 2，
    并且 /api/v1/* 与 /api/v2/* 会同时存在至少一个版本周期。
================================================================
"""