# -*- coding: utf-8 -*-
"""导航运行器：把 视角/图/规划/避障/发速度 串起来（界面只跟它打交道）

两个后端
    SimBackend  离线仿真（历史点云当房间，带遮挡的模拟雷达）
    RealBackend 真机（MID-360 直连 UDP + DDS 里程计 + LocoClient.Move）

用户明确要求：**不要安全门**。除了「绝不 Damp」这条底线（stop() 只发
StopMove，绝不调 Damp/ZeroTorque/SetFsmId），其他一律不拦：
    · 不读 FSM 判能不能走
    · 不查倾角/膝力矩/电量
    · 速度只受界面上的 V_MAX / W_MAX 限制（默认 0.25 / 0.45）
"""
from __future__ import annotations

import math
import threading
import time

import numpy as np

from .cloud import slice_height, transform_xy
from .gridmap import GridMap, resample_path
from .local_avoid import DWA, PurePursuit, SpeedLimit, VFH, wrap_angle

# ★★★ 2026-12-28：速度上限单一真源 → lidar_nav/core/speed.py（与 nav/safety.py 同值）
#   原来这里写 0.25/0.45 + V_HW_MAX=0.60，与 nav/safety.py 0.20、nav/local_avoid 0.15
#   四份打架。现在全工程只这一套 SPEED_*。
from .speed import (SPEED_V_START, SPEED_W_START, SPEED_V_MAX, SPEED_W_MAX,
                    clip_v, clip_w)

V_MAX_DEFAULT = SPEED_V_START
W_MAX_DEFAULT = SPEED_W_START
# 界面滑条硬上限 = 单一真源允许上限（官方 Move 范围之内）
W_HW_MAX = SPEED_W_MAX
V_HW_MAX = SPEED_V_MAX
# 真机首次连接的保守起步值
REAL_V_START = SPEED_V_START
REAL_W_START = SPEED_W_START
MAP_SIZE = 24.0
MAP_RES = 0.05
INFLATE = 0.30


class NavRunner:
    def __init__(self, backend, sim=False):
        self.backend = backend
        self.sim = bool(sim)
        self.gm = GridMap(res=MAP_RES, size_m=MAP_SIZE, inflate=INFLATE)
        self.dwa = DWA()
        self.pp = PurePursuit()
        self.vfh = VFH()
        self.limiter = SpeedLimit(v_max=V_MAX_DEFAULT, w_max=W_MAX_DEFAULT)

        self.v_max = V_MAX_DEFAULT
        self.w_max = W_MAX_DEFAULT
        self.z_lo = -0.55
        self.z_hi = 0.95

        self._lock = threading.RLock()
        self._manual = False
        self._manual_v = 0.0
        self._manual_w = 0.0
        self._manual_vy = 0.0     # #14 横移：机体系左正（m/s），默认 0
        self.vy = 0.0             # 当前下发横移（仅手动平移时非 0）
        self.waypoints = {}
        self.goal_name = ""
        self.running = False
        self.driving = False          # 是否正在自动走
        self.paused = False
        # ★ 真机总闸的第二把锁：由界面在「走路确认/急停/解除急停」时同步
        #   （False → 一律不发 Move，只 StopMove）。它与 FSM 检查 AND 在一起。
        self._send_ok = True
        # ★ 2026-12-28 二次修：被总闸因「读不到 FSM（瞬时抖动）」拦停后允许自动续走
        self._blocked_transient = False
        self._auto_ok_n = 0
        self.follow = True            # 启动时自动跟随规划
        self._thread = None

        # 导航状态
        self.path = []                # 世界系路径点
        self.route = []               # 用户画的路线（世界系）
        self.path_i = 0
        self._route_i = 0
        self._route_prog = 0
        self._pose_warn_logged = False
        self._legs = []               # [(end_idx, goal_xy)] 每段终点
        self.goal = None
        self.state = "idle"           # idle / planning / driving / arrived / blocked / no_path
        self.msg = ""
        self.v = 0.0
        self.w = 0.0
        self.avoid_info = {}
        self.track = []               # 实际走过轨迹（世界系）
        self.frame_count = 0
        self.last_frame_pts = 0
        self.last_loop_ms = 0.0
        self.arrived_t = None
        self.plan_ver = 0             # 路径/路线版本号（界面据此决定是否重传）
        self._replan_t = 0.0
        self._replan_n = 0            # 重规划次数（每段）
        self._replan_max = 4          # 连续重规划上限：超过就换策略，不再原地空转
        self.arrive_tol = 0.20        # 到点判定容差（米）；界面「到点容差」sp_arrive 可调
        self._start_t = 0.0
        self._stuck_t = 0.0
        self._blocked_n = 0
        self._drive_thread = None

        # ★ 2026-12-28 安全锁 ④：雷达/里程计断流 → StopMove，恢复后自动续行。
        #   此前 lidar_nav 真机循环**没有任何断流保护**（旧 nav 有 hub.healthy），
        #   雷达到线丢了还在持续发 Move 是"蒙眼走"。
        self._stream_ok = True
        self._stream_why = ""
        self._stream_lost_n = 0
        self._stream_t = 0.0
        self.stream_pos_ms = 1200    # 里程计超过这么旧 → 停
        self.stream_lidar_ms = 1500  # 雷达超过这么旧 → 停

        # ★ 2026-12-30 头部深度避障（可选，界面开关）：核心模块 core/depth_guard.py。
        #   《深度图 → 坑 / 台阶 / 贴脸障碍 / 看不见（盲区）》 → 不 ok 就在速度下发
        #   总闸处 StopMove + 抬走意图（保留计划，不自动续走 → 人工确认后点「暂停/继续」）。
        #   关着的时候完全不影响原有行为（默认关）。
        self.depth_guard = None       # DepthGuard 实例（或任何有 .check() 的对象）
        self.depth_guard_on = False
        self._depth_info = {}
        self._depth_lost_n = 0

        # 3D 视图用：累计的世界系点云（全高度，非建图高度带）
        self._view_xyz = np.zeros((0, 3), np.float32)
        self._view_refl = np.zeros(0, np.uint8)
        self._view_ver = 0
        self.view_cap = 160000
        # ★ 2026-12-28 点阵按体素聚合（0.08 m）并带「最后看到时间」：
        self._vox = {}            # key -> [x, y, z, refl, last_t]
        self._vox_tick = 0
        self.view_ttl = 2.5       # 3D 点阵：>2.5 s 没再被扫到就从视图里消失（人走开不残留）
        #                           2D 占据格走置信衰减（约 1 s 清），3D 靠这个 TTL 兜底同步清
        self._last_view_t = 0.0   # 上次 prune 的时间
        if self.sim and hasattr(backend, "world_xyz") and len(backend.world_xyz):
            from .cloud import voxel_downsample
            vx, vr = voxel_downsample(backend.world_xyz, backend.world_refl, 0.03)
            self._view_xyz = np.asarray(vx, np.float32)
            self._view_refl = np.asarray(vr, np.uint8)
            self._view_ver += 1

    # ================= 生命周期 =================
    def start(self):
        if self.running:
            return
        self.running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def shutdown(self):
        self.running = False
        self.driving = False
        try:
            self.backend.stop()
        except Exception:
            pass
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.5)

    # ================= 主循环（10 Hz） =================
    def _loop(self):
        last = time.time()
        while self.running:
            t0 = time.time()
            dt = max(1e-3, min(0.2, t0 - last))
            last = t0
            try:
                self._tick(dt)
            except Exception as e:  # noqa: BLE001
                self.msg = f"主循环异常: {type(e).__name__}: {e}"
            self.last_loop_ms = round((time.time() - t0) * 1000, 1)
            # 速度下发：仿真推进 + 真机 5 Hz
            try:
                self._send_step(dt)
            except Exception as e:  # noqa: BLE001
                self.msg = f"下发异常: {type(e).__name__}: {e}"
            time.sleep(max(0.0, 0.10 - (time.time() - t0)))

    def _send_step(self, dt=0.1):
        """★ 速度下发总闸（唯一的出口）：自动走 + 导演手动速度都过这里。

        真机必须同时满足：FSM ∈ SPEED_OK（非 None）、刚过安全校验 _send_ok（界面按
        「走路确认」设）、雷达/里程计新鲜（断流保护）。任一不满足 → 只发 StopMove，
        并抬掉走意图（保留计划），不会「急停后又自己走」或「读不到 FSM 还继续 Move」。
        """
        # ★ 2026-12-28 二次修（「只是动一下就没了」）：被总闸拦停后**不会自己恢复**。
        #   拦停原因若是「读不到 FSM（缓存过期）」这种瞬时传感器抖动（不是急停/取消确认/
        #   掉态），且走路确认仍有效、FSM 已连续 3 拍（约 0.3 s）读回可走态 → 自动续走。
        #   急停/取消确认（_send_ok=False）、FSM 真掉态（非 SPEED_OK）一律不自动恢复。
        if (not self.sim and self.state == "blocked" and self.paused and self.path
                and getattr(self, "_blocked_transient", False)):
            allow = bool(getattr(self, "_send_ok", True))
            if not allow:
                self._blocked_transient = False
            else:
                f2 = None
                try:
                    f2 = self.backend.fsm()
                except Exception:  # noqa: BLE001
                    f2 = None
                speed_ok2 = getattr(self.backend, "SPEED_OK", None) or (200, 501, 801, 802)
                if f2 is not None and f2 in speed_ok2:
                    self._auto_ok_n = getattr(self, "_auto_ok_n", 0) + 1
                    if self._auto_ok_n >= 3:
                        self.paused = False
                        self.driving = True
                        self.state = "driving"
                        self.msg = "FSM 恢复可走 → 已自动续走"
                        self._stuck_t = time.time()
                        self._move_t = time.time()
                        self._pos_ref = None
                        self._auto_ok_n = 0
                        self._blocked_transient = False
                else:
                    self._auto_ok_n = 0
        # want_send：自动寻路在走，或导演手动速度（set_velocity）在走
        want_send = ((self.driving and not self.paused)
                     or bool(getattr(self, "_manual", False)))
        # ---- 深度避障闸（可选；仿真/真机都生效，且排在 FSM 闸之前：不安全就不发） ----
        if want_send and self.depth_guard_on and self.depth_guard is not None:
            di = self._depth_info or {}
            if not di.get("ok", True):
                self._depth_stop(di.get("why") or "深度避障不安全")
                return
        # ---- 真机总闸（后端有 fsm() 才启用：老的单测假后端没有 fsm，不应被拦） ----
        if want_send and not self.sim and hasattr(self.backend, "fsm"):
            allow = bool(getattr(self, "_send_ok", True))
            why = ""
            if not allow:
                why = "未通过安全校验（急停/未走路确认/本体过期）"
            else:
                f = None
                try:
                    f = self.backend.fsm()
                except Exception:  # noqa: BLE001
                    f = None
                speed_ok = getattr(self.backend, "SPEED_OK", None) or (200, 501, 801, 802)
                if f is None:
                    why = "读不到 FSM（缓存过期）"
                elif f not in speed_ok:
                    why = f"FSM={f} 不是可走态"
            if why:
                self._stream_sent_stop = False
                try:
                    self.backend.stop()
                except Exception:
                    pass
                self.v = 0.0
                self.w = 0.0
                if getattr(self, "_manual", False):
                    self._manual = False
                    self._manual_v = self._manual_w = self._manual_vy = 0.0
                    self.vy = 0.0
                    self.state = "idle"
                    self.msg = f"{why} → 已停手动速度（只 StopMove）"
                if self.driving:
                    # 自动走：抬掉走意图但保留计划，重新确认/进可走态后点「继续」可续走
                    self.driving = False
                    self.paused = True
                    self.state = "blocked"
                    self.msg = f"{why} → 已停（只 StopMove）"
                    # 只有「读不到 FSM（缓存过期）」属于瞬时抖动、可自动续走；
                    # 急停/未确认/FSM 真掉态不自动恢复（必须人工重新确认）。
                    # ★ "不是可走态" 也可能是 GetFsmId RPC 超时读出 None 之后被 5 s TTL
                    #   判过期——上面 f is None 分支已覆盖；f not in SPEED_OK 时是真掉态。
                    self._blocked_transient = (why == "读不到 FSM（缓存过期）")
                    self._auto_ok_n = 0
                self._was_driving = False
                return
        if self.sim:
            self.backend.step(dt)
            if want_send:
                if time.time() - getattr(self, "_last_send", 0) > 0.1:
                    self._raw_send(self.v, self.w, float(getattr(self, "vy", 0.0)))
                    self._last_send = time.time()
            elif getattr(self, "_was_driving", False):
                self._raw_send(0.0, 0.0, 0.0)
            self._was_driving = want_send
            return
        now = time.time()
        if want_send:
            # ★ 2026-12-28 安全锁 ④：断流保护。雷达/里程计过期就 StopMove
            #   并暂停下发；恢复（age 回到阈值内）自动继续，不用人工干预。
            if not self._check_stream(now):
                if getattr(self, "_stream_sent_stop", False) is False:
                    self.backend.stop()
                    self._stream_sent_stop = True
                    self._stream_lost_n += 1
            else:
                self._stream_sent_stop = False
                # 真机 5 Hz 下发就够（机器人 0.5 s 收不到会自己停）
                if now - getattr(self, "_last_send", 0) >= 0.2:
                    self._raw_send(self.v, self.w, float(getattr(self, "vy", 0.0)))
                    self._last_send = now
        elif getattr(self, "_was_driving", False):
            self.backend.stop()
            self._stream_sent_stop = False
        self._was_driving = want_send

    def _check_stream(self, now):
        """安全锁 ④：返回 True=雷达与里程计都新鲜；否则置 _stream_why 并返回 False。"""
        if self.sim:
            self._stream_ok, self._stream_why = True, ""
            return True
        ok = True
        why = ""
        try:
            st = self.backend.status()
        except Exception:  # noqa: BLE001
            st = {}
        age_l = st.get("frame_age_ms")
        if age_l is None or age_l > self.stream_lidar_ms:
            ok = False
            why = f"雷达断流（{age_l if age_l is not None else '无帧'}）"
        age_p = st.get("pose_age_ms")
        if age_p is None or age_p > self.stream_pos_ms:
            ok = False
            why = (why + "；" if why else "") + f"里程计断流（{age_p if age_p is not None else '无'}）"
        self._stream_ok = ok
        self._stream_why = why
        if not ok:
            self.msg = f"⚠ {why} → 已停，恢复后自动续行"
        return ok

    # ================= 头部深度避障（2026-12-30） =================
    def set_depth_guard(self, guard, on=None):
        """挂深度避障守卫（DepthGuard 或任何有 .check() 的对象）；on=None 不改开关。"""
        with self._lock:
            self.depth_guard = guard
            if on is not None:
                self.depth_guard_on = bool(on)
            self._depth_info = {}

    def set_depth_guard_on(self, on):
        with self._lock:
            self.depth_guard_on = bool(on)
            if not on:
                self._depth_info = {}
                self._depth_lost_n = 0

    def _depth_stop(self, why):
        """深度避障不 ok：只 StopMove + 抬走意图（保留计划，不自动续走，绝不 Damp）。"""
        self._stream_sent_stop = False
        try:
            self.backend.stop()
        except Exception:
            pass
        self.v = 0.0
        self.w = 0.0
        self.limiter.apply(0.0, 0.0, 0.1)
        self._depth_lost_n = getattr(self, "_depth_lost_n", 0) + 1
        if getattr(self, "_manual", False):
            self._manual = False
            self._manual_v = self._manual_w = self._manual_vy = 0.0
            self.vy = 0.0
            self.state = "blocked"
            self.msg = f"⛔ 深度避障：{why} → 已停（只 StopMove）"
        if self.driving:
            self.driving = False
            self.paused = True
            self.state = "blocked"
            self.msg = f"⛔ 深度避障：{why} → 已停（只 StopMove，计划保留）"
        # 不自动续走：深度危险（坑/台阶/看不见）必须人工确认后点「暂停/继续」
        self._blocked_transient = False
        self._auto_ok_n = 0
        self._was_driving = False

    def _raw_send(self, v, w, vy=0.0):
        """下发速度（真机自动走恒 vy=0；手动挪车才非 0）。兼容旧假后端 send_vel(v, w)。"""
        if vy:
            try:
                self.backend.send_vel(v, w, vy)
                return
            except TypeError:
                pass
        self.backend.send_vel(v, w)

    def _tick(self, dt):
        # 0. 深度避障：每拍读一次最新判断（即使没在走也更新，界面要显示）
        if self.depth_guard_on and self.depth_guard is not None:
            try:
                self._depth_info = self.depth_guard.check()
            except Exception as e:  # noqa: BLE001
                self._depth_info = dict(ok=False, why=f"深度检测异常: {e}", blind=True)
        # 1. 取一帧点云（真机绑定采集时刻位姿，防止旋转拖影/相对-绝对错位）
        if self.sim:
            x, y, yaw = self.backend.pose()
            fx, fy, fyaw = x, y, yaw
            pose_ok = True
            xyz_body = self.backend.cloud_body()
            refl = None
            if len(xyz_body):
                rng = np.random.default_rng(int(time.time() * 10) % 100000)
                refl = rng.integers(0, 200, len(xyz_body), dtype=np.uint8).astype(np.uint8)
        else:
            if hasattr(self.backend, "frame_with_pose"):
                xyz_body, refl, fpose, pose_ok = self.backend.frame_with_pose(
                    voxel=0.04, max_points=60000)
                fx, fy, fyaw = fpose
                x, y, yaw = self.backend.pose()
            else:
                xyz_body, refl = self.backend.frame(voxel=0.04, max_points=60000)
                x, y, yaw = self.backend.pose()
                fx, fy, fyaw = x, y, yaw
                pose_ok = True
        self.frame_count += 1
        self.last_frame_pts = int(len(xyz_body))

        # 1b. 累计世界系点云（给 3D 点阵视图看整间房）
        #   ★ 2026-12-28：改为「体素 + 最后看到时间」，超过 view_ttl 没再被扫到就自动消失。
        #   ★ 2026-12-30：只有位姿有效时才按采集时刻位姿 (fx, fy, fyaw) 投到世界系。
        if len(xyz_body) and not self.sim and pose_ok:
            wt = transform_xy(xyz_body, fx, fy, fyaw)
            # 每帧抽稀：最多 ~2000 点，避免无限膨胀
            if len(wt) > 2000:
                step = int(math.ceil(len(wt) / 2000))
                wt = wt[::step]
                wr = refl[::step] if refl is not None and len(refl) == len(xyz_body) else None
            else:
                wr = refl
            if wr is None or len(wr) != len(wt):
                wr = np.zeros(len(wt), np.uint8)
            self._aged_add(wt, wr, time.time())
        # 即使本帧没有点（雷达安静/人走远），也要按时间踢掉过期 3D 体素
        _now_v = time.time()
        if _now_v - self._last_view_t > 0.5:
            self._view_prune(_now_v)

        # 2. 建图（世界系高度带内点云 -> 栅格）。每 3 帧做一次，省 CPU
        #   ★ 2026-12-30：真机未收到里程计/IMU 位姿时暂停建图，绝不把相对障碍盖到世界地图上
        self._map_tick = getattr(self, "_map_tick", 0) + 1
        if not self.sim and not pose_ok:
            self._stream_ok = False
            self._stream_why = "未收到里程计/IMU位姿（已暂停建图防旋转错位）"
            if not self._pose_warn_logged:
                self.msg = self._stream_why
                self._pose_warn_logged = True
        elif len(xyz_body) and self._map_tick % 3 == 0:
            self._pose_warn_logged = False
            band = slice_height(xyz_body, self.z_lo, self.z_hi)
            if len(band):
                wpts = transform_xy(band, fx, fy, fyaw)
                self.gm.integrate(wpts, robot_xy=(fx, fy), max_range=10.0)

        # 3. 记录轨迹
        if pose_ok:
            with self._lock:
                if not self.track or math.hypot(x - self.track[-1][0], y - self.track[-1][1]) > 0.03:
                    self.track.append((x, y))
                    if len(self.track) > 5000:
                        self.track = self.track[::2]

        # 4. 驱动状态机
        if getattr(self, "_manual", False):
            # 手动速度（导演用的原地转向/让路）：仍过限幅器，受单一真源约束
            v, w = self.limiter.apply(self._manual_v, self._manual_w, dt)
            self.v, self.w = float(v), float(w)
            self.vy = float(self.limiter.apply_vy(getattr(self, "_manual_vy", 0.0), dt))
            self.state = "manual"
            self.msg = "手动速度"
        elif self.driving and not self.paused:
            self.vy = 0.0
            xyz_drive = xyz_body
            if not self.sim and pose_ok and len(xyz_body):
                dyaw = wrap_angle(fyaw - yaw)
                if abs(dyaw) > math.radians(1.0):
                    xyz_drive = transform_xy(xyz_body, 0.0, 0.0, dyaw)
            self._drive_step(xyz_drive, x, y, yaw, dt)
        else:
            self.v = 0.0
            self.w = 0.0
            self.vy = 0.0
            self.limiter.apply(0.0, 0.0, dt)
            self.limiter.apply_vy(0.0, dt)
            if self.state == "driving":
                self.state = "paused" if self.paused else "idle"

    # ================= 3D 历史点阵（体素 + 最后看到时间） =================
    def _aged_add(self, wt, wr, now):
        """把本帧世界系点并入体素历史；不重建整张视图（只增量）。"""
        if len(wt) == 0:
            return
        vs = 0.08
        kx = np.floor(wt[:, 0] / vs).astype(np.int64)
        ky = np.floor(wt[:, 1] / vs).astype(np.int64)
        kz = np.floor(wt[:, 2] / vs).astype(np.int64)
        keys = ((kx + 100000) * 200000 + (ky + 100000)) * 200000 + (kz + 100000)
        uniq, idx = np.unique(keys, return_index=True)
        with self._lock:
            vx = self._vox
            for k, i in zip(uniq.tolist(), idx.tolist()):
                old = vx.get(k)
                if old is None:
                    vx[k] = [float(wt[i, 0]), float(wt[i, 1]), float(wt[i, 2]),
                             int(wr[i]), float(now)]
                else:
                    # 指数滑动平均位置（更稳）+ 刷新时间
                    old[0] = old[0] * 0.6 + float(wt[i, 0]) * 0.4
                    old[1] = old[1] * 0.6 + float(wt[i, 1]) * 0.4
                    old[2] = old[2] * 0.6 + float(wt[i, 2]) * 0.4
                    old[3] = int(wr[i])
                    old[4] = float(now)
            self._vox_tick += 1
            need_prune = (self._vox_tick % 20 == 0 or (now - self._last_view_t) > 0.5)
        if need_prune:
            self._view_prune(now)

    def _view_prune(self, now):
        """踢掉过期体素并刷新视图（每 ~0.5 s 或每 20 帧一次）。"""
        with self._lock:
            vx = self._vox
            ttl = float(self.view_ttl)
            done = [(k, v) for k, v in vx.items() if now - v[4] > ttl]
            for k, _ in done:
                vx.pop(k, None)
            self._last_view_t = now
            if not vx:
                if len(self._view_xyz):
                    self._view_xyz = np.zeros((0, 3), np.float32)
                    self._view_refl = np.zeros(0, np.uint8)
                    self._view_ver += 1
                return
            arr = np.asarray(list(vx.values()), dtype=np.float32)
            self._view_xyz = arr[:, :3].copy()
            self._view_refl = np.clip(arr[:, 3], 0, 255).astype(np.uint8)
            self._view_ver += 1

    def clear_view(self):
        """一键清空 3D 历史点阵（不动 2D 地图）。"""
        with self._lock:
            self._vox.clear()
            self._view_xyz = np.zeros((0, 3), np.float32)
            self._view_refl = np.zeros(0, np.uint8)
            self._view_ver += 1
            self.msg = "已清空历史点阵"

    # ================= 规划入口 =================
    def set_goal(self, gx, gy, follow=True):
        """点击单点目标：从当前位姿规划过去并开始走。"""
        with self._lock:
            self._manual = False
            self._manual_v = self._manual_w = self._manual_vy = 0.0
            self.vy = 0.0
            self.route = []
            self._route_prog = 0
            self.goal = (float(gx), float(gy))
            self.follow = bool(follow)
            self._start_t = time.time()
            self.state = "planning"
            self.msg = "规划中…"
            self._do_plan()

    def set_route(self, pts, follow=True):
        """用户画的折线：依次经过每个点，逐段规划。"""
        with self._lock:
            self._manual = False
            self._manual_v = self._manual_w = self._manual_vy = 0.0
            self.vy = 0.0
            self.route = [(float(p[0]), float(p[1])) for p in (pts or [])]
            self._route_prog = 0
            if not self.route:
                return
            self.goal = self.route[-1]
            self.follow = bool(follow)
            self._start_t = time.time()
            self.state = "planning"
            self.msg = "规划中…"
            self._do_plan()

    def _plan_chain(self, cur, pts):
        """规划到 pts 的终点，返回 (full, legs, None) 或 (None, None, (idx, err))。

        ★ 2026-12-28 规划质量优化：不再「逐 waypoint 独立 A* + 强制穿过每个点」。
          · pts 是用户画的多点线 → 交给 gm.plan(route_xy=pts) → plan_along：
            修引导线（穿障/贴障段绕行、留 0.12 m 余量）+ 分段进度走廊 A*（沿弧长
            每 0.8 m 一段，只在本段画线 ±0.22 m 带内走，带内余量 ≥0.12 m）
            + 带内视线拉直 + 进度约束弹性带（余量不变差）。
            画线全程有余量时原样贴合画线；画线穿障/回折时绕行且不跳段、不抄近路。
          · 单点目标 → 普通 A*（同一入口，无走廊项）。
        full 由 gm.plan 内部给出（0.10 m 重采样 + 弹性带）。
        legs 只保留 1 段：终点 = 路径末端。
        """
        g = pts[-1]
        guide = pts if len(pts) >= 2 else None
        seg, err = self.gm.plan(cur, g, allow_unknown=True, route_xy=guide)
        if seg is None:
            return None, None, (0, err)
        full = list(seg)
        # 实际到点坐标用规划器给出的末端（目标落在障碍/膨胀区时会换成最近可走格）
        legs = [(len(full) - 1, (float(full[-1][0]), float(full[-1][1])))]
        return full, legs, None

    def _do_plan(self):
        x, y, _ = self.backend.pose()
        if self.route:
            full, legs, fail = self._plan_chain((x, y), self.route)
            if full is None:
                self.state = "no_path"
                self.msg = f"第 {fail[0] + 1} 段规划失败：{fail[1]}"
                self.path = []
                self._legs = []
                self.driving = False
                self.plan_ver += 1
                return
            self.path = full
            self.path_i = 0
            self._route_i = 0
            self._legs = legs
            self.plan_ver += 1
            self.driving = True
            self.paused = False
            self.state = "driving"
            self.msg = f"已规划路线：{len(self.route)} 个点 / {len(self.path)} 个路点"
            self.arrived_t = None
            self._replan_n = 0
        else:
            full, legs, fail = self._plan_chain((x, y), [self.goal])
            if full is None:
                self.state = "no_path"
                self.msg = f"规划失败：{fail[1]}"
                self.path = []
                self._legs = []
                self.driving = False
                self.plan_ver += 1
                return
            self.path = full
            self.path_i = 0
            self._route_i = 0
            self._legs = legs
            self.plan_ver += 1
            self.driving = True
            self.paused = False
            self.state = "driving"
            self.msg = f"已规划：{len(self.path)} 个路点"
            self.arrived_t = None
            self._replan_n = 0

    def clear_map(self):
        """一键清空：清掉 3D 历史点阵 + 2D 占据栅格（幽灵障碍）+ 当前规划。

        清空后地图从**接下来的实时帧**重新长（约 1~2 s 就能把当前看到的墙补回来）。
        正在走时清空 → 先 StopMove 并清掉规划，避免拿空地图硬走。
        返回清空前的 2D 占据格数。
        """
        with self._lock:
            if self.driving and not self.paused:
                self._stop_robot()
            n_occ_old = int(self.gm.occ.sum())
            self.gm.clear()
            self._vox.clear()
            self._view_xyz = np.zeros((0, 3), np.float32)
            self._view_refl = np.zeros(0, np.uint8)
            self._view_ver += 1
            self.path = []
            self.route = []
            self._legs = []
            self._route_i = 0
            self._route_prog = 0
            self.driving = False
            self.paused = False
            self.plan_ver += 1
            self.state = "idle"
            self.v = 0.0
            self.w = 0.0
            self.msg = "已清空历史点阵（正在用实时帧重建地图）"
        self.last_clear_t = time.time()
        return n_occ_old

    def clear_plan(self):
        with self._lock:
            self.path = []
            self.route = []
            self.goal = None
            self._route_i = 0
            self._route_prog = 0
            self.plan_ver += 1
            self._legs = []
            self.driving = False
            self.paused = False
            self.state = "idle"
            self.msg = ""
            self.v = 0.0
            self.w = 0.0
            self._replan_n = 0
            self._blocked_transient = False
            self._auto_ok_n = 0
            self._stop_robot()

    def _stop_robot(self):
        try:
            self.backend.stop()
        except Exception:
            pass

    def toggle_pause(self):
        """暂停/继续。继续时要求「有路径 且 当前是 paused/blocked」，否则什么都不做
        （防止用一个空计划把状态置成 driving → 界面显示在走、其实不动）。
        ★ 2026-12-28：继续时必须同时把 driving 置 True（被总闸拦停后 driving=False，
          旧写法只改 paused → 界面显示 driving 但根本不发速度）；还要把卡死计时重置。
        """
        with self._lock:
            if not self.path:
                return
            if self.paused or self.state in ("paused", "blocked"):
                # 被深度避障拦停的：深度不安全就不让手工「继续」硬闯
                if self.state == "blocked" and self.depth_guard_on and self._depth_info \
                        and not self._depth_info.get("ok", True):
                    self.msg = (f"深度避障未解除：{self._depth_info.get('why', '')} → "
                                "先排除危险/挪开障碍或关掉深度避障再继续")
                    return
                self.paused = False
                self.driving = True
                self.state = "driving"
                self.msg = "继续"
                self._stuck_t = time.time()
                self._move_t = time.time()
                self._pos_ref = None
                # ★ 2026-12-28 三次修（「按了急停又走不了了」根因）：
                #   _replan_n 只在「到达一段/重新规划」时清零，**暂停后又继续时不清**。
                #   急停/暂停前若已累计 4 次重规划，继续后 5 秒原地不动 → 立刻又判
                #   「卡住：连续重规划 4 次」→ blocked，看起来就是「按了急停再也不能走」。
                #   继续 = 用户明确要求接着走 → 重规划计数重新开始（安全闸都不受影响）。
                self._replan_n = 0
                self._blocked_transient = False
                self._auto_ok_n = 0
                self._last_stop_send = 0.0
                self.limiter.reset()
            else:
                self.paused = True
                self._manual = False
                self._manual_v = self._manual_w = self._manual_vy = 0.0
                self.v = 0.0
                self.w = 0.0
                self.vy = 0.0
                self._stop_robot()
                self.state = "paused"
                self.msg = "已暂停"

    # ================= 行驶一步 =================
    def _drive_step(self, xyz_body, x, y, yaw, dt):
        if not self.path:
            self.driving = False
            self.state = "idle"
            return
        # ★ FSM 闸移到 runner._tick 的「速度下发总闸」（send-gate）里统一处理，
        #   不在这里重复：这里只管规划/跟踪。
        path = self.path
        legs = self._legs or [(len(path) - 1, path[-1])]
        # 当前要完成的段：取第一个还没到的终点（按顺序推进）
        if self._route_i >= len(legs):
            self._arrive()
            return
        leg_end_idx, leg_goal = legs[self._route_i]
        P = np.asarray(path, dtype=float)
        # 找最近路径点：在「当前段起点 .. 当前段终点」窗口里找，避免跳过当前目标；
        # 到了就顺序切下一段（切入新段时在它的窗口里重新定位最近点）
        # ★ 2026-12-28：在路径回折处（S 弯 / 走廊绕行后折回）只取「全局最近点」会跳段：
        #   机器人还在前半段，后半段恰好从旁边经过 → path_i 一下跳到后面 → 前视点
        #   落在回折后的远处 → 原地转圈。改为只在「上一次 path_i 往前 0.6 m 的窗口」里找，
        #   找不到再退回全窗口（重规划后 path_i 归 0，不受影响）。
        search_win = int(round(0.6 / max(0.02, self.gm.res)))   # 0.6 m / 0.05 = 12 点
        while True:
            prev_end = legs[self._route_i - 1][0] + 1 if self._route_i > 0 else 0
            # ★ 2026-12-30：单调前向搜索窗口（避免在回折/U型路径上回跳到 0 或跨段抄近路）
            lo = min(leg_end_idx, max(prev_end, int(getattr(self, "path_i", 0)) - 2))
            hi = min(leg_end_idx, max(lo, int(getattr(self, "path_i", 0)) + search_win))
            sub_all = P[lo:hi + 1]
            if len(sub_all) == 0:
                sub_all = P[max(0, leg_end_idx - 1):leg_end_idx + 1]
                lo = max(0, leg_end_idx - 1)
            d = np.hypot(sub_all[:, 0] - x, sub_all[:, 1] - y)
            self.path_i = min(leg_end_idx, lo + int(np.argmin(d)))
            if len(sub_all) and float(np.min(d)) > 0.60 and (lo > prev_end or hi < leg_end_idx):
                # 窗口内离得太远（刚被重置/绕行偏离），退回整段重定位
                sub_all = P[prev_end:leg_end_idx + 1]
                d = np.hypot(sub_all[:, 0] - x, sub_all[:, 1] - y)
                self.path_i = min(leg_end_idx, prev_end + int(np.argmin(d)))

            # 到达判定：离段终点 < tol，且该段路径已推进到段末附近
            dist_goal = math.hypot(leg_goal[0] - x, leg_goal[1] - y)
            tol = float(getattr(self, "arrive_tol", 0.20))
            end_margin = max(2, int(math.ceil(tol / 0.10)) + 1)
            near_end_idx = self.path_i >= leg_end_idx - end_margin
            if dist_goal < tol and near_end_idx:
                self._route_i += 1
                self._replan_n = 0
                if self._route_i >= len(legs):
                    self._arrive()
                    return
                leg_end_idx, leg_goal = legs[self._route_i]
                continue
            break
        if self.route:
            p0 = min(int(getattr(self, "_route_prog", 0)), len(self.route) - 1)
            p1 = min(len(self.route), p0 + 6)
            for ri in range(p0, p1):
                rx, ry = self.route[ri]
                if math.hypot(rx - x, ry - y) < 0.35:
                    self._route_prog = max(self._route_prog, ri)
        self.state = "driving"

        # 取前方路径段（世界系，限制在当前段终点） -> 机体系
        a = max(0, self.path_i - 1)
        b = max(a + 1, leg_end_idx + 1)
        sub = path[a:b]
        if not sub:
            sub = [leg_goal]
        sub_body = []
        c, s = math.cos(-yaw), math.sin(-yaw)
        for px, py in sub:
            dx, dy = px - x, py - y
            sub_body.append((dx * c - dy * s, dx * s + dy * c))

        # 局部避障：点云高度带 + 转机体系
        cb = xyz_body
        if len(cb):
            cb = slice_height(cb, self.z_lo, self.z_hi)
        else:
            cb = np.zeros((0, 3), np.float32)

        # 先纯追踪：算出参考 (v_ref, w_ref) 与本拍允许的最高线速度 v_cap（转弯/到点自动降速）
        v_des, w_des, pp_info = self.pp.compute(
            sub, x, y, yaw, v_max=self.v_max, w_max=self.w_max)
        v_cap = float(pp_info.get("v_cap", self.v_max))
        w_ref = float(pp_info.get("w_ref", w_des))
        dist_end = math.hypot(leg_goal[0] - x, leg_goal[1] - y)
        v, w, info = self.dwa.compute(cb, sub_body, self.limiter.v, self.limiter.w,
                                      v_max=self.v_max, v_cap=v_cap,
                                      v_ref=v_des, w_ref=w_ref, w_max=self.w_max,
                                      near_goal=dist_end < 0.6,
                                      look_body=pp_info.get("look_body"))
        # 若 DWA 无解，退回 VFH 反应式（同样受 v_cap 约束）
        if info.get("fail"):
            gx_b, gy_b = sub_body[min(6, len(sub_body) - 1)] if sub_body else (1.0, 0.0)
            goal_dir = math.atan2(gy_b, gx_b)
            v, w, info = self.vfh.compute(cb, goal_dir, v_max=v_cap, w_max=self.w_max)
            info["mode"] = "vfh"
            self._blocked_n += 1
        else:
            info["mode"] = "dwa"
            self._blocked_n = 0
        # 限加速度（加速缓、减速快）
        v, w = self.limiter.apply(v, w, dt)
        # 转弯耦合保护：限幅后若 v*|w| 仍超横向加速度上限，优先压 v 而不是压 w（避免冲出去）
        if abs(w) > 1e-6 and v * abs(w) > self.pp.a_lat * 1.15:
            v = self.pp.a_lat * 1.15 / abs(w)
            self.limiter.v = float(v)
        self.v, self.w = float(v), float(w)
        self.avoid_info = info
        self.msg = info.get("reason", "")

        # 卡死检测（按「位置/朝向是否在动」判，不按 v/w）：
        #   ★ 2026-12-30 修「原地转身被误判卡死」：旧逻辑只看位置（位移 ≤0.08 m → 5 s 算卡死）。
        #   原地转向（α>80°，v=0 只转 w）不产生位移 → 转 180° 需要 ~9 s（w=0.35）/
        #   ~6 s（w=0.50）→ 转到一半（约 100°）就被判「走不动」→ 触发 _replan →
        #   实际转过 ~100° 后路径被重算 → 用户看到「原地打转 + 速度慢」。
        #   现在：转向累计超过 ANG_CALM(25°) 也算「在动」，重置计时；
        #   **转向卡死另有兜底**：v≈0 且 |w| 很小（想转却转不动）才按位置判卡死。
        if not hasattr(self, "_pos_ref") or self._pos_ref is None:
            self._pos_ref = (x, y)
            self._yaw_ref = float(yaw)
            self._move_t = time.time()
        moved_pos = math.hypot(x - self._pos_ref[0], y - self._pos_ref[1]) > 0.08
        turned = abs(wrap_angle(float(yaw) - float(getattr(self, "_yaw_ref", yaw)))) > math.radians(25.0)
        if moved_pos or turned:
            self._pos_ref = (x, y)
            self._yaw_ref = float(yaw)
            self._move_t = time.time()
        if time.time() - self._move_t > 5.0:
            if self._replan_n >= self._replan_max:
                self.driving = False
                self.state = "blocked"
                self.msg = f"卡住：连续重规划 {self._replan_n} 次仍走不动"
                self._stop_robot()
            else:
                self._replan()
            self._move_t = time.time()
            self._pos_ref = (x, y)
            self._yaw_ref = float(yaw)

    def _replan(self):
        """卡死重规划：只重规划当前段及之后，不把已走过的段倒回去。

        _legs[i] 的终点是 _route_i 之后各段；当前段终点 = legs[_route_i][1]。
        重规划后 _route_i 归零（legs 里只剩「当前段起的」剩余段）。
        """
        x, y, _ = self.backend.pose()
        had_route = bool(self.route)
        if had_route:
            # ★ 2026-12-30：只从 _route_prog 开始的局部前向窗口切片，防回折处切回起点
            rp = np.asarray(self.route, dtype=float)
            p0 = min(int(getattr(self, "_route_prog", 0)), len(self.route) - 1)
            p1 = min(len(self.route), p0 + 12)
            d_win = np.hypot(rp[p0:p1, 0] - x, rp[p0:p1, 1] - y)
            idx = p0 + int(np.argmin(d_win))
            if float(np.min(d_win)) > 0.80 and p1 < len(self.route):
                d_all = np.hypot(rp[p0:, 0] - x, rp[p0:, 1] - y)
                idx = p0 + int(np.argmin(d_all))
            idx = min(idx, len(self.route) - 1)
            pts = [(float(a), float(b)) for a, b in self.route[idx:]]
        else:
            pts = [self.goal] if self.goal else []
        if not pts:
            return
        full, legs, fail = self._plan_chain((x, y), pts)
        if full is None:
            self.state = "blocked"
            self.msg = f"重规划失败：{fail[1]}"
            return
        # 关键：重规划后的 route 也要裁成「剩余段」。
        if had_route:
            self.route = [(float(g[0]), float(g[1])) for g in pts]
            self._route_prog = 0
        self.path = full
        self.plan_ver += 1
        self.path_i = 0
        self._route_i = 0
        self._legs = legs
        self._replan_n += 1
        self.msg = f"已重规划（第 {self._replan_n} 次）"
        self.limiter.reset()

    def _arrive(self):
        self.driving = False
        self.state = "arrived"
        self.msg = "已到达"
        self.v = 0.0
        self.w = 0.0
        self.limiter.reset()
        self.arrived_t = time.time()
        self._stop_robot()
        self._was_driving = False

    # ================= 参数 =================
    def set_vmax(self, v):
        """界面调速：更新限幅器与纯追踪/避障的上限（不会放宽到 >V_HW_MAX=SPEED_V_MAX）。"""
        v = float(max(0.05, min(V_HW_MAX, v)))
        with self._lock:
            self.v_max = v
            self.limiter.v_max = v

    def set_wmax(self, w):
        """角速度上限：真机 Move 的 vyaw 只支持 ±0.5 rad/s，这里硬夹到 W_HW_MAX。"""
        w = float(max(0.10, min(W_HW_MAX, w)))
        with self._lock:
            self.w_max = w
            self.limiter.w_max = w

    # ================= 接待导演兼容层（2026-12-28 新增） =================
    # nav/reception.py 的 ReceptionDirector 是按旧 Navigator 的公开接口写的，
    # 只用到 set_goal / set_velocity / cancel / status() / hub.pose()。
    # 这里给 NavRunner 补齐同名方法，导演即可直接驱动本软件（不用两套导航）。
    def set_velocity(self, v, w, vy=0.0):
        """手动速度（导演用来原地转向/让路；#14 可选后退/平移）。经限幅器，受单一真源约束。

        v: 前进(+)/后退(-)；w: 原地转向；vy: 横移（机体系左正）。都夹在 speed.py 硬界内。
        """
        with self._lock:
            self._manual = True
            self.driving = False
            self.paused = False
            self.path = []
            self._manual_v = float(v)
            self._manual_w = float(w)
            self._manual_vy = float(vy)
            self.state = "manual"
            self.msg = "手动速度"

    def jog(self, kind, on=True):
        """★ 2026-12-30 #14：可选「后退 / 左移 / 右移」（手动挪车，走限幅器 + 速度总闸）。

        kind: 'back'（后退 SPEED_V_BACK）/ 'left'（左移 +SPEED_VY_MAX）/
              'right'（右移 -SPEED_VY_MAX）。on=True 开始；on=False 停止（只 StopMove）。
        与自动导航的关系：开始挪车时把自动走暂停（driving=False，路径保留）；
        停止挪车后若还有路径 → 置 paused（点「暂停/继续」接着走），不会悄悄自己走。
        注意：只发 Move 小速度，绝不 Damp；真机仍要过 走路确认 / FSM 总闸。
        """
        from .speed import SPEED_V_BACK, SPEED_VY_MAX
        with self._lock:
            kind = str(kind or "").lower()
            if not on:
                if getattr(self, "_manual", False):
                    self.clear_manual()
                return True, "已停"
            if kind == "back":
                v, vy, nm = -float(SPEED_V_BACK), 0.0, f"后退 {SPEED_V_BACK:.2f} m/s"
            elif kind == "left":
                v, vy, nm = 0.0, float(SPEED_VY_MAX), f"左移 {SPEED_VY_MAX:.2f} m/s"
            elif kind == "right":
                v, vy, nm = 0.0, -float(SPEED_VY_MAX), f"右移 {SPEED_VY_MAX:.2f} m/s"
            else:
                return False, f"未知挪车方向 {kind!r}"
            if self.driving and not self.paused:
                self.paused = True
            self._manual = True
            self.driving = False
            self._manual_v = v
            self._manual_w = 0.0
            self._manual_vy = vy
            self.state = "manual"
            self.msg = f"手动挪车：{nm}"
            return True, nm

    def clear_manual(self):
        with self._lock:
            self._manual = False
            self._manual_v = self._manual_w = self._manual_vy = 0.0
            self.vy = 0.0
            if self.state == "manual":
                if self.path:
                    # 挪车结束但还有路径：停在 paused，等用户点「暂停/继续」再走
                    self.paused = True
                    self.state = "paused"
                    self.msg = "手动挪车结束 · 点「暂停/继续」接着走"
                else:
                    self.state = "idle"
                    self.msg = ""

    def cancel(self):
        """取消目标并清零速度（导演中止用）。"""
        self.clear_plan()

    def pause(self, why="暂停"):
        with self._lock:
            self._manual = False
            self._manual_v = self._manual_w = self._manual_vy = 0.0
            self.v = 0.0
            self.w = 0.0
            self.vy = 0.0
            self._stop_robot()
            if self.driving or self.state in ("driving", "paused", "planning"):
                self.driving = False
                self.paused = True
                self.state = "paused"
                self.msg = why or "暂停"
            else:
                # 没有自动走在跑（比如只有导演手动速度）：只停，不把状态改成 paused
                if self.state == "manual":
                    self.state = "idle"
                self.msg = why or "暂停"

    def resume(self):
        with self._lock:
            if self.state in ("paused", "blocked"):
                self.paused = False
                self.driving = bool(self.path)
                self.state = "driving" if self.path else "idle"
                self.msg = "已恢复"
                self._replan_n = 0
                self._blocked_transient = False
                self._auto_ok_n = 0
                self._stuck_t = time.time()
                self._move_t = time.time()
                self._pos_ref = None
                self.limiter.reset()
                return True
            return False

    def goto(self, x, y, name=""):
        self.set_goal(x, y)
        self.goal_name = name or ""

    def set_speed_limits(self, v=None, w=None):
        if v is not None:
            self.set_vmax(v)
        if w is not None:
            self.set_wmax(w)
        return self.v_max, self.w_max

    @property
    def hub(self):
        """导演需要 nav.hub.pose()；返回一个最小适配对象。"""
        return _RunnerHub(self)

    def map_png(self):
        """2D 栅格图 PNG 字节（接待界面/自动化用）。"""
        r = self.gm
        # 未知 128 / 空闲 254 / 占据 0
        img = np.full((r.n, r.n), 128, np.uint8)
        img[r.free > 0] = 254
        img[r.occ > 0] = 0
        try:
            import cv2
            return cv2.imencode(".png", img)[1].tobytes()
        except Exception:
            return b""

    def hub_pose(self):
        """给导演的 hub.pose() 替代：返回 (x, y, yaw, t)。"""
        try:
            x, y, yaw = self.backend.pose()
        except Exception:
            x, y, yaw = 0.0, 0.0, 0.0
        return x, y, yaw, time.time()

    def status(self):
        """导演视角的状态（旧 Navigator.status() 的最小子集）。"""
        with self._lock:
            return dict(
                state=self.state, msg=self.msg,
                v=round(self.v, 3), w=round(self.w, 3),
                pose=list(self.hub_pose()[:3]),
                goal=list(self.goal) if self.goal else None,
                stream_ok=self._stream_ok, stream_why=self._stream_why,
                fsm=(None if self.sim else getattr(self.backend, "fsm", lambda: None)()),
            )

    # ================= 点云快照（给 3D 视图） =================
    def cloud_snapshot(self):
        """返回 (xyz_world, refl, version)；version 没变界面就不用重传 GPU。"""
        with self._lock:
            return self._view_xyz, self._view_refl, self._view_ver

    # ================= 状态快照 =================
    def snapshot(self):
        x, y, yaw = self.backend.pose()
        with self._lock:
            return dict(
                x=x, y=y, yaw=yaw,
                path=list(self.path), route=list(self.route),
                state=self.state, msg=self.msg,
                v=self.v, w=self.w, vy=float(getattr(self, "vy", 0.0)),
                driving=self.driving, paused=self.paused,
                avoid=dict(self.avoid_info),
                track=list(self.track),
                frames=self.frame_count, frame_pts=self.last_frame_pts,
                loop_ms=self.last_loop_ms,
                v_max=self.v_max, w_max=self.w_max,
                plan_ver=self.plan_ver,
                cloud_ver=self._view_ver,
                cloud_pts=int(len(self._view_xyz)),
                stream_ok=self._stream_ok, stream_why=self._stream_why,
                stream_lost_n=self._stream_lost_n,
                depth_on=bool(self.depth_guard_on),
                depth=dict(self._depth_info) if self.depth_guard_on else {},
                depth_lost_n=self._depth_lost_n,
            )


class _RunnerHub:
    """把 NavRunner 包装成旧导演认得的 hub 接口（只要 pose）。"""

    def __init__(self, runner):
        self._r = runner

    def pose(self):
        return self._r.hub_pose()
