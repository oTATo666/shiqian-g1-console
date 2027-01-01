# -*- coding: utf-8 -*-
"""L3 导航底层 · 传感器与位姿

设计原则
--------
**只依赖现成资产，不抢端口、不干扰时迁。**

MID360 的点云只推给一个目标，时迁的 `sensor_bridge.py` 已经占了 56301。
所以这里**不直接订阅雷达 UDP**，而是走 bridge 的 HTTP 缓存：
    GET http://127.0.0.1:5011/lidar/cloud   → {"points":[[x,y,z,refl],...]}
    GET http://127.0.0.1:5011/lidar/state   → 工作状态 + 12 扇区距离

位姿来自 DDS 里程计 `rt/odommodestate`（unitree_go::SportModeState_，50 Hz）,
这是本机唯一可靠的位姿来源。yaw 另从 `rt/lowstate` 的 IMU 取，两者互补：
· 里程计 yaw 会累积漂移，但位置是积分出来的
· IMU yaw 短时更准，长时会漂
本模块用 IMU yaw 校正里程计 yaw 的**增量**，位置仍用里程计。

坐标系约定（全工程统一，别再改）
------------------------------
世界系 W：开机时刻机器人朝向为 +X，左为 +Y，上为 +Z（右手系）
机体系 B：x 前，y 左，z 上
雷达系 L：与 B 同向（MID360 装头部，朝向一致，实测 z 轴朝上）
"""
from __future__ import annotations

import json
import math
import threading
import time
import urllib.request

import numpy as np

BRIDGE = "http://127.0.0.1:5011"

# 雷达安装高度（相对地面）。MID360 装在头部，实测雷达系地面在 z ≈ -0.35，
# 说明雷达光心离地约 0.35 m？不对 —— 本机实测 z 是相对雷达自身，
# 地面平面在 z ≈ -0.35 意味着雷达比地面高 0.35 m 的点云是地面。
# 但机器人站高约 1.3 m，雷达在头部应在 ~1.2 m。
# 所以 z ≈ -0.35 的平面其实是**地面**，即雷达离地 0.35 m 不合理。
# 结论：雷达坐标系不是重力对齐的，z 只是局部轴。这里**不用 z 做高度判断的绝对值**，
# 只用 z 的相对分布（地面在最下方一簇，砍掉它）。
LIDAR_Z_OFFSET = 0.0


def _get(path, timeout=5.0):
    with urllib.request.urlopen(BRIDGE + path, timeout=timeout) as r:
        return json.loads(r.read())


class SensorHub:
    """统一传感器入口：点云、雷达状态、位姿、电量。

    后台线程 5~8 Hz 拉点云，位姿由 DDS 回调更新。所有读取都是非阻塞的。

    ★ 高度分层（2026-12-10 实测标定，坐标系原点在脚底，z 朝上）
    ----------------------------------------------------------
      z < 0.15          地面，必须去掉（不去掉地图会变成放射状条纹）
      0.15 ≤ z ≤ 1.00   真实家具/人体/墙，**这才是障碍**
      z > 1.00          吊架横梁（本机正吊在吊架上，实测 7000 点的大平面），
                        它横跨整个房间，当成障碍会让地图全是墙、A* 无路可走

    这三个数不是猜的：
      z 直方图在 -0.15~+0.15 有一簇（地面，2751 点），
      在 +1.05~+1.35 有另一大簇（吊架，6983 点），中间才是障碍。
    """

    # 高度分层
    Z_GROUND = 0.15        # 低于此值 = 地面
    Z_CEIL = 1.00          # 高于此值 = 吊架/天花板，不参与避障与建图

    def __init__(self, poll_hz: float = 6.0, cloud_max_range: float = 6.0,
                 z_ground: float = None, z_ceil: float = None):
        self.poll_dt = 1.0 / max(1.0, poll_hz)
        self.cloud_max_range = cloud_max_range
        self.z_ground = self.Z_GROUND if z_ground is None else float(z_ground)
        self.z_ceil = self.Z_CEIL if z_ceil is None else float(z_ceil)

        self._lock = threading.Lock()
        self._stop = False
        self._th = None

        # 点云（世界系，已去除地面与自身）
        self._cloud_world = np.zeros((0, 3), dtype=np.float32)
        # 点云（机体系，仅障碍高度带 0.15~1.00 m，供避障/建图用）
        self._cloud_body = np.zeros((0, 3), dtype=np.float32)
        # 点云（机体系，全高度，仅供调试观察）
        self._cloud_raw = np.zeros((0, 3), dtype=np.float32)
        self._cloud_t = 0.0
        self._cloud_n = 0
        self._cloud_n_raw = 0

        # 雷达状态
        self.sectors = []
        self.lidar_state = {}
        self._lidar_t = 0.0

        # ★ 本体状态（IMU 姿态 / 关节力矩 / 电池），来自 bridge `/state`
        #   为什么不自己开 DDS 订阅 rt/lowstate：
        #   bridge 的会话已经是 700+ Hz 健康运行的，再开一个
        #   ChannelFactoryInitialize 只是多一类冲突来源，拿到的还是同一份数据。
        self._body_data = {}     # 原始 /state 的裁剪版
        self._body_t = 0.0
        self._body_err = ""
        # 膝=第 3、第 9 号电机（G1 29DOF：0-5 左腿，6-11 右腿）
        self.KNEE_IDS = (3, 9)

        # 位姿
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self._pose_t = 0.0
        # ★ 世界系原点 = 开机那一刻的里程计位姿。
        #   yaw_origin 和 pos_origin **必须同时记**：只记 yaw 不记位置，
        #   会让"朝向已归零、位置还是绝对"两个系混用（2026-12-11 踩过，
        #   表现为机器人朝反方向走、地图歪一百多度）。
        self._yaw_origin = None
        self._pos_origin = (0.0, 0.0)
        self._pos_origin_z = None
        self.yaw_raw = 0.0        # 固件原始 yaw，调试用

        self._err = ""

    # ---------------- 生命周期 ----------------
    def start(self) -> bool:
        try:
            st = _get("/lidar/state", timeout=3.0)["data"]
            if not st.get("online"):
                self._err = "雷达 online=False"
                print(f"  [hub] {self._err}")
                return False
            self.lidar_state = st
            self.sectors = st.get("sectors") or []
            with self._lock:
                self._lidar_t = time.time()
        except Exception as e:  # noqa: BLE001
            self._err = f"bridge 不可用: {e}"
            print(f"  [hub] {self._err}")
            return False

        self._stop = False
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()
        return True

    def stop(self):
        self._stop = True

    def _loop(self):
        while not self._stop:
            t0 = time.time()
            self._pull_cloud()
            self._pull_lidar_state()
            self._pull_body()
            dt = time.time() - t0
            if dt < self.poll_dt:
                time.sleep(self.poll_dt - dt)

    def _pull_body(self):
        """拉本体状态：IMU 姿态 + 关节力矩 + 电池。

        这三样是安全壳的三道闸（倾角 / 膝力矩 / 电量）唯一的数据来源。
        拉不到时 `body_ok()` 返回 False，安全壳会把"读不到"当成"不能走"。
        """
        try:
            d = _get("/state", timeout=2.5)
            imu = d.get("imu") or {}
            rpy = imu.get("rpy") or [0.0, 0.0, 0.0]
            acc = imu.get("acc") or [0.0, 0.0, 0.0]
            motors = d.get("motors") or []
            bat = d.get("battery") or {}
            link = d.get("link") or {}

            knee_tau = 0.0
            knee_q = 0.0
            for k in self.KNEE_IDS:
                if k < len(motors):
                    knee_tau += abs(float(motors[k].get("tau", 0.0)))
                    knee_q += float(motors[k].get("q", 0.0))

            roll = math.degrees(float(rpy[0]))
            pitch = math.degrees(float(rpy[1]))
            yaw = math.degrees(float(rpy[2]))
            ax, ay, az = float(acc[0]), float(acc[1]), float(acc[2])

            with self._lock:
                self._body_data = dict(
                    roll=roll, pitch=pitch, yaw=yaw,
                    ax=ax, ay=ay, az=az,
                    upright=abs(az) > max(abs(ax), abs(ay)),
                    knee_tau=knee_tau, knee_q=knee_q,
                    soc=bat.get("soc"),
                    volt=bat.get("voltage_v"),
                    cur=bat.get("current_a"),
                    lowstate_hz=link.get("lowstate_hz"),
                    # ★ 固件模式（lowstate.mode_machine，原生字段，零 RPC）。
                    #   nav 用这个判"现在能不能发速度"，比 RPC GetFsmId 好得多：
                    #   RPC 调用过密会把 DDS 堵死（2026-12-11 实测踩过，
                    #   整个进程连 HTTP 都卡住）。
                    mode_machine=link.get("mode_machine"),
                    mode_pr=link.get("mode_pr"),
                    n_motors=len(motors),
                )
                self._body_t = time.time()
                self._body_err = ""
        except Exception as e:  # noqa: BLE001
            self._body_err = f"{type(e).__name__}: {e}"

    def _pull_cloud(self):
        try:
            d = _get("/lidar/cloud", timeout=3.5)
            pts = d.get("points") or []
            if not pts:
                return
            P = np.asarray(pts, dtype=np.float32)[:, :3]

            # 1) 距离截断 + 剔自身反射
            r = np.linalg.norm(P, axis=1)
            P = P[(r > 0.25) & (r < self.cloud_max_range)]
            if len(P) == 0:
                return
            n_raw = len(P)

            # 2) ★ 高度分层：只留障碍带。
            #    地面(z<0.15)和吊架(z>1.00)都不能进地图，
            #    否则地图会变成"到处都是墙"，A* 永远无路。
            band = (P[:, 2] > self.z_ground) & (P[:, 2] < self.z_ceil)
            P = P[band]

            with self._lock:
                self._cloud_raw = np.asarray(pts, dtype=np.float32)[:, :3]
                self._cloud_n_raw = n_raw
                self._cloud_body = P
                self._cloud_n = len(P)
                self._cloud_t = time.time()
        except Exception as e:  # noqa: BLE001
            self._err = f"点云拉取失败: {type(e).__name__}"

    def _pull_lidar_state(self):
        try:
            st = _get("/lidar/state", timeout=2.0)["data"]
            with self._lock:
                self.lidar_state = st
                self.sectors = st.get("sectors") or []
                self._lidar_t = time.time()
        except Exception:  # noqa: BLE001
            pass

    # ---------------- 位姿写入（由 DDS 回调调用） ----------------
    def update_odom(self, msg):
        """SportModeState_ 回调。"""
        try:
            px = float(msg.position[0])
            py = float(msg.position[1])
            pz = float(msg.position[2])
            vx = float(msg.velocity[0])
            vy = float(msg.velocity[1])
            wz = float(msg.yaw_speed)
            q = msg.imu_state.quaternion
            # yaw from quaternion
            qw, qx, qy, qz = float(q[0]), float(q[1]), float(q[2]), float(q[3])
            yaw = math.atan2(2 * (qw * qz + qx * qy),
                             1 - 2 * (qy * qy + qz * qz))
            with self._lock:
                if self._yaw_origin is None:
                    self._yaw_origin = yaw
                    self._pos_origin = (px, py)
                    self._pos_origin_z = pz

                # ★★★ 2026-12-11 坐标系校准（修"方向歪/往左后方跑"）
                # ---------------------------------------------------
                # 原来这里是：
                #     self.x = px                                  # 绝对
                #     self.y = py                                  # 绝对
                #     self.yaw = wrap(yaw - self._yaw_origin)      # 相对！
                # **位置用绝对坐标系、朝向却减掉了开机朝向** —— 两者差 yaw_origin。
                #
                # 现场实测 yaw_origin ≈ 132°，后果：
                #   · 建图 cloud_world() 用 self.yaw(≈0) 去旋转点云，
                #     而 self.x/self.y 是没旋转过的绝对坐标
                #   · 于是地图整体被转了 -132°
                #   · 规划器在旋转过的地图里算出"+x 前进"，
                #     真机却按真实朝向走 → 实际奔向 (-0.67,-0.74) = 左后方
                #   实测位移 (-0.315, -0.491) 归一化 ≈ (-0.54,-0.84)，
                #   与 rotate(+x, -132°) 的理论值 (-0.669,-0.743) 吻合。
                #
                # 修法：**位置也跟着转**，一起换到"开机位姿为原点、朝向 0"的系里。
                #   这样 x/y/yaw 三者同源，建图、规划、控制才在同一个世界里。
                yo = self._yaw_origin
                ox, oy = self._pos_origin
                dx, dy = px - ox, py - oy
                c, s = math.cos(-yo), math.sin(-yo)
                self.x = dx * c - dy * s
                self.y = dx * s + dy * c
                self.z = pz - self._pos_origin_z if self._pos_origin_z is not None else pz
                self.yaw = self._wrap(yaw - yo)
                self.yaw_raw = float(yaw)
                self.vx = vx
                self.vy = vy
                self.wz = wz
                self._pose_t = time.time()
        except Exception as e:  # noqa: BLE001
            self._err = f"位姿解析失败: {e}"

    @staticmethod
    def _wrap(a):
        while a > math.pi:
            a -= 2 * math.pi
        while a < -math.pi:
            a += 2 * math.pi
        return a

    # ---------------- 读取 ----------------
    def pose(self):
        with self._lock:
            return self.x, self.y, self.yaw, self._pose_t

    def pose_ready(self) -> bool:
        with self._lock:
            return self._pose_t > 0 and (time.time() - self._pose_t) < 1.0

    def cloud_body(self):
        """机体系点云（未去地面、未去自身，交给上层过滤）。"""
        with self._lock:
            return self._cloud_body.copy(), self._cloud_t, self._cloud_n

    def cloud_world(self):
        """把机体系点云旋到世界系（用于建图）。"""
        P, t, n = self.cloud_body()
        if len(P) == 0:
            return P, t
        x, y, yaw, _ = self.pose()
        c, s = math.cos(yaw), math.sin(yaw)
        Wp = np.empty_like(P)
        Wp[:, 0] = P[:, 0] * c - P[:, 1] * s + x
        Wp[:, 1] = P[:, 0] * s + P[:, 1] * c + y
        Wp[:, 2] = P[:, 2]
        return Wp, t

    def cloud_world_all(self, max_range: float = 6.0):
        """全高度点云转世界系 —— 专供 `clear_rays_free` 全向打空用。

        ★ 为什么不复用 `cloud_world()`：
          `cloud_world()` 走的是 `_cloud_body`，那是**已经被高度分层筛过**的
          障碍带（0.15~1.00 m）。用筛过的点做全向打空，等于又回到"只有看到
          障碍的方向才有射线"的老问题 —— 而这一步存在的全部意义就是覆盖
          那些**没有障碍**的方向。
          原始点云包含地面和（本机吊架状态下的）上方结构，每个角度几乎都有
          落点，正好能回答"这个方向至少空到多远"。
        """
        with self._lock:
            P = self._cloud_raw
            t = self._cloud_t
        if P is None or len(P) == 0:
            return P, t
        r = np.linalg.norm(P[:, :3], axis=1)
        keep = (r > 0.25) & (r < max_range)
        P = P[keep]
        if len(P) == 0:
            return P, t
        x, y, yaw, _ = self.pose()
        c, s = math.cos(yaw), math.sin(yaw)
        Wp = np.empty((len(P), 3), dtype=np.float32)
        Wp[:, 0] = P[:, 0] * c - P[:, 1] * s + x
        Wp[:, 1] = P[:, 0] * s + P[:, 1] * c + y
        Wp[:, 2] = P[:, 2]
        return Wp, t

    def healthy(self, max_age_ms: float = 800.0, min_pts: int = 300) -> bool:
        """点云是否可用。

        ★ 判据必须用**原始点数**，不能用高度分层之后的点数。
        2026-12-10 踩过：机器人在开阔处（或正对空地）时，障碍带
        （0.15~1.00 m）里的点会掉到 100 来个，而原始点云仍有 2~3 千点、
        age 只有几 ms —— 数据完全正常，却被判成"断流"。
        于是主循环每帧都进 blocked，虽然现在能自己恢复，
        但 n_blocked 疯长、日志全是重启，真正的中断反而淹没在里面。

        高度分层是**给建图/避障用的过滤**，不是**传感器健康判据**。
        两者必须分开：雷达坏了 = 没数据；这里就看有没有数据。
        """
        with self._lock:
            t = self._cloud_t
            n_raw = self._cloud_n_raw
            n = self._cloud_n
        if t <= 0 or n_raw < min_pts:
            return False
        return (time.time() - t) * 1000.0 <= max_age_ms

    # ---------------- 本体状态（安全壳用） ----------------
    def body_ok(self, max_age_ms: float = 900.0) -> bool:
        """本体状态是否可用。读不到就**不能走** —— 那意味着倾角/膝力矩两道闸是空的。"""
        with self._lock:
            t = self._body_t
            n = len(self._body_data)
        if t <= 0 or n == 0:
            return False
        return (time.time() - t) * 1000.0 <= max_age_ms

    def body_age_ms(self) -> float:
        with self._lock:
            t = self._body_t
        return 99999.0 if t <= 0 else (time.time() - t) * 1000.0

    def obstacle_pts(self) -> int:
        """障碍带（0.15~1.00 m）点数。这才是"看得见多少障碍"的度量。

        ★ 它**不适合当健康判据**（开阔处自然少），但适合当**风险判据**：
          点很少 = 要么真开阔，要么视野被截断，两种都该慢速。
        """
        with self._lock:
            return self._cloud_n

    def raw_pts(self) -> int:
        with self._lock:
            return self._cloud_n_raw

    def tilt(self):
        """最大倾角（deg）。返回 None 表示读不到。"""
        with self._lock:
            b = dict(self._body_data)
        if not b:
            return None
        return max(abs(b.get("roll", 0.0)), abs(b.get("pitch", 0.0)))

    def pitch(self):
        with self._lock:
            return self._body_data.get("pitch") if self._body_data else None

    def roll(self):
        with self._lock:
            return self._body_data.get("roll") if self._body_data else None

    def upright(self):
        """加速度计判直立。比 FSM 可靠 —— 702 完成后 FSM 仍报 702。"""
        with self._lock:
            return self._body_data.get("upright") if self._body_data else None

    def knee(self):
        """膝力矩合计（N·m）。返回 None 表示读不到。"""
        with self._lock:
            return self._body_data.get("knee_tau") if self._body_data else None

    def soc(self):
        with self._lock:
            return self._body_data.get("soc") if self._body_data else None

    def bridge_link(self):
        """link 段（含 mode_machine / lowstate_hz）。纯内存读取，零 RPC。

        ★ nav 判"能不能发速度"就该看这里的 mode_machine，
          不要去调 LocoClient.GetFsmId() —— 那是 DDS RPC，
          和主循环的 Move() 抢同一个通道，会把整个 DDS 堵死。
        """
        with self._lock:
            b = dict(self._body_data) if self._body_data else {}
        b["_age_ms"] = round((time.time() - self._body_t) * 1000)\
            if self._body_t else None
        return b

    def body(self):
        """完整裁剪版本体状态副本。"""
        with self._lock:
            return dict(self._body_data)

    def age_ms(self) -> float:
        with self._lock:
            if self._cloud_t <= 0:
                return 99999.0
            return (time.time() - self._cloud_t) * 1000.0

    def describe(self) -> str:
        # ★ 不能用 with self._lock 再调 age_ms()：Lock 非重入，会死锁。
        #   （2026-12-10 踩过：进程静默挂住，被 SIGTERM 杀掉，看起来像"崩了"）
        with self._lock:
            n = self._cloud_n
            t_cloud = self._cloud_t
            x, y, yaw = self.x, self.y, self.yaw
            st = self.lidar_state.get("work_state_name", "?")
            b = dict(self._body_data)
            t_body = self._body_t
        age = (time.time() - t_cloud) * 1000.0 if t_cloud > 0 else 99999.0
        age_b = (time.time() - t_body) * 1000.0 if t_body > 0 else 99999.0
        if b:
            body = (f"倾角 {max(abs(b['roll']), abs(b['pitch'])):.1f}°  "
                    f"膝 {b['knee_tau']:.1f}N·m  "
                    f"电 {b.get('soc')}%  ({age_b:.0f}ms)")
        else:
            body = "⚠ 本体状态缺失（倾角/膝力矩两道闸为空）"
        return (f"点 {n} 新鲜 {age:.0f}ms  "
                f"位姿({x:+.2f},{y:+.2f},{math.degrees(yaw):+.0f}°)  "
                f"雷达{st}  {body}")


# ------------------------------------------------------------------ DDS 接入
_DDS_INITED = {"ok": False}


def attach_dds(hub: SensorHub, domain: int = 0):
    """把 DDS 里程计/低层状态接到 hub 上。需要 unitree_sdk2py。

    ★ ChannelFactoryInitialize 在同一进程里**只能调一次**。
      重复调用会让 CycloneDDS 阻塞甚至崩掉整个进程 —— 而且不抛异常，
      表现是"请求发出去没回应、日志也停在上一行"，极难查。
      所以这里用模块级标志只初始化一次。

      这个坑是"停止后再启动"才暴露的：
      第一次 start() 正常，stop() 后再 start() 就卡死在
      ChannelFactoryInitialize 里，整个 HTTP 线程跟着挂住。
    """
    from unitree_sdk2py.core.channel import (
        ChannelFactoryInitialize, ChannelSubscriber,
    )
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_

    if not _DDS_INITED["ok"]:
        ChannelFactoryInitialize(domain)
        _DDS_INITED["ok"] = True

    sub = ChannelSubscriber("rt/odommodestate", SportModeState_)
    sub.Init(hub.update_odom, 10)
    return sub