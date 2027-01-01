# -*- coding: utf-8 -*-
"""真机后端：雷达直连（UDP 56301）+ 里程计（DDS rt/odommodestate）+ 本体状态 + 速度（LocoClient）

设计原则
--------
    · send_vel 直接调 LocoClient.Move(vx, 0, wz, continous_move=True)
    · stop() 只发 StopMove（SetVelocity 0），**绝不发 Damp / ZeroTorque**
    · 速度不设额外安全门（速度由 runner 的急停/看门狗/断流/限速管）
    · 但「进入走跑模式」是一条**显式**链路（用户要求自动进入准备→走跑）：
        0/1/2(且腿未承重) --Damp(1)--> 1 --StandUp(4)--> 4 --Start(200)--> 200 [--Walk(501)--> 501]
      每一步都轮询 GetFsmId 确认；读不到 FSM 不动；FSM=702 是终态锁只提示断电；
      直立且膝力矩 ≥ KNEE_FREE 时**拒绝 Damp**（铁律：不给承重的腿卸力）。
    · 可走态：SPEED_OK = (200, 501, 801, 802)   ★ 本机实测走跑态常报 802
"""
from __future__ import annotations

from collections import deque
import math
import os
import re
import threading
import time

import numpy as np

from .cloud import to_numpy, transform_xy, voxel_downsample
from .mid360 import POINT_PORT, LidarDriver

# 官方/实测 FSM 编号
FSM_NAME = {
    0: "零力矩", 1: "阻尼", 2: "蹲", 3: "坐", 4: "蹲姿锁定/起立",
    200: "站立平衡", 500: "准备", 501: "走跑", 702: "仰躺起身",
    706: "蹲起站", 801: "平衡专家", 802: "走跑(本机实测)",
}
# 可以发速度的 FSM（本机实测走跑态常报 802；200 已实测 Move rc=0）
SPEED_OK = (200, 501, 801, 802)
# 702 完成后固件不交还控制权：任何 SetFsmId 全部无效，只能断电重启
DEADLOCK = (702,)
# 正在/可能承重但不处于走跑态的中间态（不能跳 500，只能 4→200）
STANDING_ONLY = (4, 706)
# 可以经 Damp(1) → StandUp(4) 起来的状态
CAN_DAMP_STAND = (0, 1, 2)
# 膝力矩低于此值 + 直立 → 判定「电机没在承重」（吊着/零力矩），此时经 1 才不算卸力
KNEE_FREE = 1.0
# ★ DDS 同进程只能 ChannelFactoryInitialize 一次（重复调用会阻塞不抛异常）
_DDS_BOOTED = False


class RealBackend:
    FSM_TTL = 5.0               # FSM 缓存过期阈值（秒）；见 fsm() 注释
    def __init__(self, lidar_ip="192.168.123.120", host_ip="192.168.123.222",
                 frame_sec=0.10, read_odom=True, send_vel_enabled=True):
        self.lidar_ip = lidar_ip
        self.host_ip = host_ip
        self.drv = LidarDriver(lidar_ip, host_ip, frame_sec=frame_sec)
        self.read_odom = bool(read_odom)
        self.send_vel_enabled = bool(send_vel_enabled)

        self._lock = threading.RLock()
        self._xyz = np.zeros((0, 3), np.float32)
        self._refl = np.zeros(0, np.uint8)
        self._frame_ts = 0.0
        self._frame_seq = 0

        # 位姿（开机位置为原点，朝向 0）
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._pose_t = 0.0
        self._yaw_origin = None
        self._pos_origin = None
        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0
        self._odom_err = ""
        # ★ 2026-12-30：位姿历史队列（插值帧采集时刻位姿）+ IMU yaw 兜底/冻结检测
        self._pose_hist = deque(maxlen=120)
        self._frame_pose = (0.0, 0.0, 0.0)
        self._frame_pose_ok = False
        self._imu_yaw_raw = None
        self._imu_yaw_init = None
        self._imu_yaw_origin = None
        self._imu_t = 0.0
        self._odom_yaw_init = None
        self._odom_yaw_frozen = False
        self._pose_src = "none"
        self._dds_iface = None
        self._dds_ip = None
        try:
            self.lidar_yaw_offset = math.radians(
                float(os.environ.get("LIDAR_YAW_OFFSET_DEG", "0.0") or 0.0))
        except Exception:
            self.lidar_yaw_offset = 0.0

        self._loco = None
        self._msc = None
        self._probe_loco = None    # 仅给模式切换用的 LocoClient（可被外部替换，便于单测）
        self._dds_inited = False
        self._err = ""
        self._last_stop_send = 0.0
        self._subs = []

        # ★ 2026-12-28：本体状态（rt/lowstate + rt/lf/bmsstate），给「进入准备/走跑」用
        self._low_t = 0.0
        self._bms_t = 0.0
        self._tilt = None          # 倾角（度）
        self._pitch = None
        self._roll = None
        self._knee_tau = None      # 膝力矩合计（左3 + 右9）
        self._upright = None       # 加速度计判直立
        self._soc = None           # 电量 %
        self._body_err = ""
        # FSM 缓存（后台 2 Hz 刷，绝不放进 10 Hz 控制循环）
        self._fsm = None
        self._fsm_t = 0.0
        self._fsm_thread = None
        self._closed = False
        # 模式切换（bringup_to_walk）的进度/互斥
        self._mode_busy = False
        self._mode_step = ""
        self._mode_lock = threading.Lock()
        self._mode_abort = False   # ★ 急停/取消：置 True 后 bringup 每步之间立即放弃
        self._halt = False         # ★ 急停锁：True 时 send_vel 一律改发 StopMove
        # ★ 2026-12-28 二次修（「只是动一下就没了」根因）：
        #   同一个 LocoClient 被 FSM 轮询线程(0.5s) 与发速度线程(0.2s) **并发调用**
        #   → RPC 偶发 3104(超时 2.0s)/3105(响应错配)。超时把 0.5s 轮询拖成 2.5s，
        #   连续两次失败 → _fsm 缓存 age > 3.0s → fsm() 返 None → 发送总闸 blocked 锁死。
        #   修：所有对 LocoClient 的 RPC 都在这把锁里串行（实测 30/30 成功 0 失败）。
        self._rpc_lock = threading.RLock()
        self._fsm_fail_n = 0       # 连续读 FSM 失败次数（给状态/日志用）

        self.drv.on_frame(self._on_frame)

    # ---------------- 雷达 ----------------
    def _on_frame(self, idx, pts_mm, ts):
        xyz, refl = to_numpy(pts_mm)
        if len(xyz) == 0:
            return
        if abs(self.lidar_yaw_offset) > 1e-9:
            xyz = transform_xy(xyz, 0.0, 0.0, self.lidar_yaw_offset)
        half_sec = 0.5 * float(getattr(self.drv, "frame_sec", 0.10))
        cap_ts = float(ts) - half_sec
        with self._lock:
            fpose = self.pose_at(cap_ts)
            fok = self.pose_valid()
            self._xyz = xyz
            self._refl = refl
            self._frame_ts = ts
            self._frame_seq = idx
            self._frame_pose = fpose
            self._frame_pose_ok = fok

    def start_lidar(self):
        ok, msg = self.drv.start()
        if not ok:
            self._err = msg
        return ok, msg

    def stop_lidar(self):
        try:
            self.drv.stop(standby=True)
        except Exception:
            pass

    # ---------------- DDS ----------------
    def _init_dds(self):
        # ★ ChannelFactoryInitialize 同进程只能调一次；重复调用 CycloneDDS 会阻塞不抛异常
        #   （表现为 HTTP 没回应、日志停住）。所以用模块级 _DDS_BOOTED 记住已初始化。
        global _DDS_BOOTED
        if self._dds_inited:
            return True
        if _DDS_BOOTED:
            self._dds_inited = True
            return True
        from unitree_sdk2py.core import channel
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        # 找 192.168.123.x 网卡；没有则退回默认
        iface, ip = _resolve_iface()
        self._dds_iface = iface
        self._dds_ip = ip
        try:
            if iface is None or not ip:
                ChannelFactoryInitialize(0)
            else:
                # ★ 2026-12-30：幂等改为按 IPv4 address 绑定，避免中文网卡名("以太网 2")
                #   被误截为 "2" 或 CycloneDDS 找不到网卡导致 rt/odommodestate 零帧。
                cfg = getattr(channel, "ChannelConfigHasInterface", None)
                if isinstance(cfg, str):
                    channel.ChannelConfigHasInterface = re.sub(
                        r'(<NetworkInterface\b[^>]*?)\b(?:name|address)="[^"]*"',
                        rf'\1address="{ip}"',
                        cfg,
                    )
                ChannelFactoryInitialize(0, ip)
        except Exception as e:  # noqa: BLE001
            self._odom_err = f"DDS 初始化失败: {e}"
            return False
        _DDS_BOOTED = True
        self._dds_inited = True
        return True

    def start_odom(self):
        """订阅 rt/odommodestate。失败返回 False，由界面显示状态。"""
        if not self.read_odom:
            return False
        try:
            if not self._init_dds():
                return False
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_

            def cb(msg):
                try:
                    px, py, pz = (float(msg.position[0]), float(msg.position[1]),
                                  float(msg.position[2]))
                    yaw = _extract_yaw(msg.imu_state)
                    now = time.time()
                    with self._lock:
                        if self._pos_origin is None:
                            self._pos_origin = (px, py)
                        if self._yaw_origin is None and yaw is not None:
                            self._yaw_origin = yaw
                            self._odom_yaw_init = yaw
                        # 检测里程计 yaw 冻结但 IMU yaw 在动
                        if (yaw is not None and self._odom_yaw_init is not None
                                and self._imu_yaw_raw is not None
                                and self._imu_yaw_init is not None
                                and (now - self._imu_t) < 0.5):
                            odom_d = abs(_wrap(yaw - self._odom_yaw_init))
                            imu_d = abs(_wrap(self._imu_yaw_raw - self._imu_yaw_init))
                            if odom_d < math.radians(1.0) and imu_d > math.radians(5.0):
                                self._odom_yaw_frozen = True
                            elif odom_d > math.radians(2.0):
                                self._odom_yaw_frozen = False
                        yo = self._yaw_origin if self._yaw_origin is not None else 0.0
                        ox, oy = self._pos_origin
                        dx, dy = px - ox, py - oy
                        c, s = math.cos(-yo), math.sin(-yo)
                        self._x = dx * c - dy * s
                        self._y = dx * s + dy * c
                        if yaw is not None and not self._odom_yaw_frozen and self._yaw_origin is not None:
                            self._yaw = _wrap(yaw - self._yaw_origin)
                            self._pose_src = "odom"
                            if self._imu_yaw_raw is not None and (now - self._imu_t) < 0.8:
                                self._imu_yaw_origin = _wrap(self._imu_yaw_raw - self._yaw)
                        elif self._imu_yaw_raw is not None and (now - self._imu_t) < 0.8:
                            if self._imu_yaw_origin is None:
                                self._imu_yaw_origin = self._imu_yaw_raw
                            self._yaw = _wrap(self._imu_yaw_raw - self._imu_yaw_origin)
                            self._pose_src = "odom+imu"
                        else:
                            self._pose_src = "odom_pos_only"
                        self._vx = float(msg.velocity[0])
                        self._vy = float(msg.velocity[1])
                        self._wz = float(msg.yaw_speed)
                        self._pose_t = now
                        self._pose_hist.append((now, self._x, self._y, self._yaw))
                except Exception as e:  # noqa: BLE001
                    self._odom_err = f"里程计解析失败: {e}"

            sub = ChannelSubscriber("rt/odommodestate", SportModeState_)
            sub.Init(cb, 10)
            self._subs.append(sub)
            return True
        except Exception as e:  # noqa: BLE001
            self._odom_err = f"订阅 rt/odommodestate 失败: {e}"
            return False

    def start_loco(self):
        """建 LocoClient + 订阅本体状态 + 起 FSM 轮询线程。只建连，不发任何模式指令。"""
        if not self.send_vel_enabled:
            return False
        try:
            if not self._init_dds():
                return False
            from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
            from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import (
                MotionSwitcherClient,
            )
            c = LocoClient()
            c.SetTimeout(2.0)
            c.Init()
            self._loco = c
            try:
                m = MotionSwitcherClient()
                m.SetTimeout(3.0)
                m.Init()
                self._msc = m
            except Exception:  # noqa: BLE001
                self._msc = None
            self._start_body()
            self._start_fsm_thread()
            return True
        except Exception as e:  # noqa: BLE001
            self._err = f"LocoClient 初始化失败: {e}"
            return False

    # ---------------- 本体状态（lowstate / bms） ----------------
    def _start_body(self):
        """订阅 rt/lowstate（倾角/膝力矩/直立）与 rt/lf/bmsstate（电量）。
        失败只记 body_err，不影响雷达/里程计；但进入走跑会因此拒绝（读不到姿态）。"""
        if self._low_t > 0 or self._bms_t > 0 or not self._dds_inited:
            return
        from unitree_sdk2py.core.channel import ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_, BmsState_

        def on_low(msg, self=self):
            try:
                rpy = msg.imu_state.rpy
                acc = msg.imu_state.accelerometer
                roll = math.degrees(float(rpy[0]))
                pitch = math.degrees(float(rpy[1]))
                imu_yaw = _extract_yaw(msg.imu_state)
                knee = abs(float(np.atleast_1d(msg.motor_state[3].tau_est)[0])) + \
                    abs(float(np.atleast_1d(msg.motor_state[9].tau_est)[0]))
                ax, ay, az = float(acc[0]), float(acc[1]), float(acc[2])
                now = time.time()
                with self._lock:
                    self._roll = roll
                    self._pitch = pitch
                    self._tilt = math.hypot(roll, pitch)
                    self._knee_tau = knee
                    self._upright = abs(az) > max(abs(ax), abs(ay))
                    self._low_t = now
                    if imu_yaw is not None:
                        self._imu_yaw_raw = imu_yaw
                        self._imu_t = now
                        if self._imu_yaw_init is None:
                            self._imu_yaw_init = imu_yaw
                        if self._imu_yaw_origin is None:
                            self._imu_yaw_origin = imu_yaw
                        if self._pose_t <= 0 or (now - self._pose_t) > 0.5:
                            self._yaw = _wrap(imu_yaw - self._imu_yaw_origin)
                            self._pose_src = "imu_only"
                            self._pose_hist.append((now, self._x, self._y, self._yaw))
            except Exception as e:  # noqa: BLE001
                self._body_err = f"lowstate 解析失败: {e}"

        def on_bms(msg, self=self):
            try:
                with self._lock:
                    self._soc = int(msg.soc)
                    self._bms_t = time.time()
            except Exception:
                pass

        try:
            s1 = ChannelSubscriber("rt/lowstate", LowState_)
            s1.Init(on_low, 10)
            self._subs.append(s1)
        except Exception as e:  # noqa: BLE001
            self._body_err = f"订阅 rt/lowstate 失败: {e}"
        try:
            s2 = ChannelSubscriber("rt/lf/bmsstate", BmsState_)
            s2.Init(on_bms, 10)
            self._subs.append(s2)
        except Exception as e:  # noqa: BLE001
            self._body_err = (self._body_err + "；" if self._body_err else "") + \
                f"订阅 bmsstate 失败: {e}"

    def _start_fsm_thread(self):
        if self._fsm_thread is not None and self._fsm_thread.is_alive():
            return

        def loop(self=self):
            while not self._closed:
                f = self._read_fsm()
                if f is None and not self._closed:
                    # ★ 读失败（RPC 超时/错配）→ 立刻再试一次，别让缓存 age 直接跨过 TTL
                    time.sleep(0.05)
                    f = self._read_fsm()
                if f is not None:
                    with self._lock:
                        self._fsm = f
                        self._fsm_t = time.time()
                        self._fsm_fail_n = 0
                else:
                    with self._lock:
                        self._fsm_fail_n += 1
                time.sleep(0.5)

        self._fsm_thread = threading.Thread(target=loop, daemon=True, name="g1-fsm")
        self._fsm_thread.start()

    def refresh_fsm(self):
        """立刻读一次 FSM 并刷新缓存（解除急停后调用，避免界面用到急停前的旧缓存）。"""
        f = self._read_fsm()
        if f is not None:
            with self._lock:
                self._fsm = f
                self._fsm_t = time.time()
                self._fsm_fail_n = 0
        return f

    def abort_mode(self, why="急停"):
        """打断进行中的 bringup_to_walk（只置标志；不发任何指令）。"""
        self._mode_abort = True
        self._mode_step = f"已中断（{why}）"

    def _read_fsm(self):
        """立即读固件 FSM（RPC，慢；只给模式切换/后台线程用）。所有 RPC 串行。"""
        c = self._loco if self._loco is not None else self._probe_loco
        if c is None:
            return None
        try:
            with self._rpc_lock:
                code, f = c.GetFsmId()
            return int(f) if code == 0 and f is not None else None
        except Exception:  # noqa: BLE001
            return None

    def fsm(self):
        """缓存的 FSM（不触发 RPC）。超过 FSM_TTL 视为过期返回 None。

        ★ 2026-12-28 二次修：TTL 3.0 → 5.0 s。轮询周期 0.5 s，单次 RPC 正常 1 ms；
          只有叠加超时（2.0 s）才可能把 age 拉长。5 s 给足 2 次失败重试的余量，
          又不至于「读不到还当可走态」——真断 DDS 时 5 s 内必定过期拦停。
        """
        with self._lock:
            if self._fsm is None or time.time() - self._fsm_t > self.FSM_TTL:
                return None
            return self._fsm

    def body(self):
        """本体状态快照（倾角/膝力矩/直立/电量/新鲜度）。"""
        now = time.time()
        with self._lock:
            return dict(
                tilt=self._tilt, pitch=self._pitch, roll=self._roll,
                knee_tau=self._knee_tau, upright=self._upright, soc=self._soc,
                low_age_ms=(round((now - self._low_t) * 1000, 0) if self._low_t else None),
                bms_age_ms=(round((now - self._bms_t) * 1000, 0) if self._bms_t else None),
                body_err=self._body_err,
            )

    def mode_name(self):
        """运控模式名（ai / ...）；没有 MotionSwitcher 或失败返回 ''。"""
        m = self._msc
        if m is None:
            return ""
        try:
            code, res = m.CheckMode()
            if code == 0 and isinstance(res, dict):
                return str(res.get("name", ""))
        except Exception:  # noqa: BLE001
            pass
        return ""

    # ---------------- 进入准备 / 走跑模式 ----------------
    def _set_fsm(self, target, wait):
        """发 SetFsmId 并轮询确认真的到了 target。返回 (ok, fsm_now)。"""
        c = self._loco if self._loco is not None else self._probe_loco
        if c is None:
            return False, None
        try:
            with self._rpc_lock:
                rc = c.SetFsmId(int(target))
        except Exception:  # noqa: BLE001
            return False, self._read_fsm()
        if rc != 0:
            return False, self._read_fsm()
        t0 = time.time()
        cur = None
        while time.time() - t0 < wait:
            time.sleep(0.2)
            if self._mode_abort or self._closed:
                return False, self._read_fsm()
            cur = self._read_fsm()
            if cur == target:
                return True, cur
            if cur in DEADLOCK:
                return False, cur
        return False, cur

    def _log_mode(self, msg):
        self._mode_step = msg
        self._err = msg

    def bringup_to_walk(self):
        """从任意非走跑态，把机器人推到可发速度的站立/走跑态。返回 (ok, msg)。

        ★★ 实测链路（2026-12-11 真机验证）★★
            0/1/2(腿未承重) --Damp(1)--> 1 --StandUp(4)--> 4 --Start(200)--> 200 [--Walk(501)--> 501]
          4→500 本机固件不接受，必须走 4→200（200 实测 Move rc=0）。
        铁律：绝不 Damp 一个「直立且腿在承重」的机器人；读不到姿态/FSM 一律不动。
        """
        if self._loco is None and self._probe_loco is None:
            return False, "LocoClient 未初始化"
        if not self._mode_lock.acquire(blocking=False):
            return False, "已有模式切换在执行，请稍候"
        self._mode_busy = True
        self._mode_abort = False
        try:
            return self._bringup_impl()
        finally:
            self._mode_busy = False
            self._mode_lock.release()

    def _bringup_impl(self):
        self._mode_step = "读取当前 FSM…"
        if self._closed:
            return False, "已关闭，取消模式切换"
        cur = self._read_fsm()
        if cur is None:
            # DDS 回调可能还在起/FSM 线程刚刷新，重试 2 次（只读，不危险）
            for _ in range(2):
                time.sleep(0.4)
                cur = self._read_fsm()
                if cur is not None:
                    break
        if cur is None:
            return False, "读不到固件 FSM（RPC 失败）→ 为安全不切换，请确认连线/运控服务"
        if self._mode_abort or self._closed:
            return False, "已中断（急停/取消），未改动机器人模式"
        if cur in DEADLOCK:
            return False, "FSM=702 终态锁：SetFsmId 全部无效，只能断电重启"
        if cur in SPEED_OK:
            return True, f"已在可走态 FSM={cur}（{FSM_NAME.get(cur, '?')}），无需切换"

        b = self.body()
        low_age = b.get("low_age_ms")
        if low_age is None or low_age > 1500:
            for _ in range(3):
                time.sleep(0.3)
                b = self.body()
                low_age = b.get("low_age_ms")
                if low_age is not None and low_age <= 1500:
                    break
        if low_age is None or low_age > 1500:
            return False, "读不到本体状态 rt/lowstate（或过期）→ 为安全不切换"
        tilted = b["tilt"] if b["tilt"] is not None else 99.0
        upright = bool(b["upright"]) and tilted < 15.0
        knee = b["knee_tau"]
        soc = b.get("soc")

        if soc is not None and soc < 12:
            return False, f"电量仅 {soc}% < 12%：先充电，不做起身/走路"

        knee_str = "未知" if knee is None else f"{knee:.1f}"
        self._log_mode(f"准备切换：当前 FSM={cur}（{FSM_NAME.get(cur, '?')}）"
                       f" 倾角 {tilted:.1f}° 膝tau {knee_str} 电量 {soc}")

        def fail(step, f, extra=""):
            self._log_mode(f"{step}失败：current FSM={f} {extra}")
            return False, f"{step}失败：FSM 仍为 {f}（{FSM_NAME.get(f, '?')}）{extra}"

        def aborted():
            return self._mode_abort or self._closed

        # ---- 4 / 706：蹲姿锁定/起立中 → 只能 4→200（不能跳 500） ----
        if cur in STANDING_ONLY:
            if aborted():
                return False, "已中断（急停/取消），未改动机器人模式"
            ok, f = self._set_fsm(200, 5.0)
            if not ok:
                return fail("蹲姿→站立平衡(200)", f)
            cur = f
        # ---- 200 / 500：已在站立/准备态 → 200 够，最好再试 501 ----
        elif cur in (200, 500):
            if cur == 500:
                if aborted():
                    return False, "已中断（急停/取消），未改动机器人模式"
                ok, f = self._set_fsm(200, 3.0)
                if not ok:
                    return fail("准备(500)→站立平衡(200)", f)
                cur = f
        # ---- 0 / 1 / 2：先过承重闸，再经 Damp(1) → StandUp(4) → 200 ----
        elif cur in CAN_DAMP_STAND:
            if upright and (knee is None or knee >= KNEE_FREE):
                return False, (f"当前 FSM={cur}（{FSM_NAME.get(cur, '?')}）机身直立且膝力矩 "
                               f"{knee if knee is None else round(knee, 1)} N·m（腿在承重）："
                               "拒绝 Damp（铁律：不卸承重腿）。请用遥控器/手柄切到走跑模式")
            if cur != 1:
                if aborted():
                    return False, "已中断（急停/取消），未改动机器人模式"
                ok, f = self._set_fsm(1, 2.5)
                if not ok:
                    return fail("进阻尼(1)", f)
                cur = f
            if aborted():
                return False, f"已中断（急停/取消），机器人停在 FSM={cur}（{FSM_NAME.get(cur, '?')}）"
            ok, f = self._set_fsm(4, 8.0)
            if not ok:
                return fail("起立(4)", f)
            cur = f
            if aborted():
                return False, f"已中断（急停/取消），机器人停在 FSM={cur}（{FSM_NAME.get(cur, '?')}）"
            ok, f = self._set_fsm(200, 5.0)
            if not ok:
                return fail("站立平衡(200)", f)
            cur = f
        else:
            # 3(坐) / 500 以外的未知态：不自动 Damp（可能是坐/其它有支撑的姿态）
            return False, (f"当前 FSM={cur}（{FSM_NAME.get(cur, '?')}）不能自动切换："
                           "请先用手柄/遥控器让它站起或进入走跑模式")

        # ---- 已到 200：再试 501（上去更好；上不去 200 实测也能发速度，不算失败） ----
        if cur == 200 and not aborted():
            ok, f = self._set_fsm(501, 2.0)
            if ok:
                cur = f
            elif f is not None:
                cur = f
        if cur in SPEED_OK:
            self._log_mode(f"已就绪：FSM={cur}（{FSM_NAME.get(cur, '?')}），可发速度")
            return True, f"已进入可走态：FSM={cur}（{FSM_NAME.get(cur, '?')}）"
        return fail("进走跑", cur if cur is not None else -1)

    # ---------------- 机器人接口 ----------------
    def pose(self):
        with self._lock:
            return self._x, self._y, self._yaw

    def pose_age_ms(self):
        with self._lock:
            if self._pose_t <= 0:
                return None
            return round((time.time() - self._pose_t) * 1000, 1)

    def pose_valid(self, max_odom_s=1.2, max_imu_s=0.8):
        """当前是否有新鲜可用的位姿源（odom 或 imu_only）。"""
        now = time.time()
        with self._lock:
            if self._pose_src == "none":
                return False
            odom_ok = self._pose_t > 0 and (now - self._pose_t) <= float(max_odom_s)
            imu_ok = self._imu_t > 0 and (now - self._imu_t) <= float(max_imu_s)
            return bool(odom_ok or imu_ok)

    def pose_at(self, ts):
        """按时间戳线性插值历史位姿（yaw 按最短角差插值）。"""
        with self._lock:
            hist = self._pose_hist
            if not hist:
                return self._x, self._y, self._yaw
            if ts <= hist[0][0]:
                return hist[0][1], hist[0][2], hist[0][3]
            if ts >= hist[-1][0]:
                return hist[-1][1], hist[-1][2], hist[-1][3]
            for i in range(len(hist) - 1, 0, -1):
                t0, x0, y0, a0 = hist[i - 1]
                t1, x1, y1, a1 = hist[i]
                if t0 <= ts <= t1:
                    u = (ts - t0) / max(1e-6, t1 - t0)
                    return (
                        x0 + (x1 - x0) * u,
                        y0 + (y1 - y0) * u,
                        _wrap(a0 + _wrap(a1 - a0) * u),
                    )
            return self._x, self._y, self._yaw

    def frame_with_pose(self, voxel=0.0, max_points=60000):
        """一次取出 (xyz, refl, frame_pose, frame_pose_ok)，与点云采集时刻对齐。"""
        with self._lock:
            xyz, refl = self._xyz, self._refl
            fpose = self._frame_pose
            fok = bool(self._frame_pose_ok)
        if voxel:
            xyz, refl = voxel_downsample(xyz, refl, voxel)
        if max_points and len(xyz) > max_points:
            step = int(math.ceil(len(xyz) / max_points))
            xyz, refl = xyz[::step], refl[::step]
        if len(refl) != len(xyz):
            refl = np.zeros(len(xyz), np.uint8)
        return xyz, refl, fpose, fok

    def cloud_body(self, voxel=0.0, max_points=60000):
        with self._lock:
            xyz, refl = self._xyz, self._refl
        if voxel:
            xyz, refl = voxel_downsample(xyz, refl, voxel)
        if max_points and len(xyz) > max_points:
            step = int(math.ceil(len(xyz) / max_points))
            xyz, refl = xyz[::step], refl[::step]
        return xyz

    def cloud_refl(self):
        with self._lock:
            return self._refl

    def frame(self, voxel=0.0, max_points=60000):
        """一次取出 (xyz, refl)，两者长度保证一致（给建图/显示用）。"""
        with self._lock:
            xyz, refl = self._xyz, self._refl
        if voxel:
            xyz, refl = voxel_downsample(xyz, refl, voxel)
        if max_points and len(xyz) > max_points:
            step = int(math.ceil(len(xyz) / max_points))
            xyz, refl = xyz[::step], refl[::step]
        if len(refl) != len(xyz):
            refl = np.zeros(len(xyz), np.uint8)
        return xyz, refl

    def send_vel(self, v, w, vy=0.0):
        """发速度（Move）。失败只记录错误，不拦。

        ★ 2026-12-28：先做「可走态」双保险（runner 的发送总闸之外再查一次）：
          急停/断开/FSM 不在 SPEED_OK → 改用 StopMove，绝不把 Move 发到不可走态。
          （旧 bug：急停解除后如果在半秒内固件 FSM 掉了，这里会继续 Move。）
        """
        c = self._loco
        if c is None:
            self._err = "LocoClient 未初始化"
            return False
        if getattr(self, "_halt", False):
            # 急停/断连：强制只发停止
            try:
                with self._rpc_lock:
                    c.StopMove()
            except Exception:
                pass
            return False
        f = self.fsm()
        if f is not None and f not in SPEED_OK:
            try:
                with self._rpc_lock:
                    c.StopMove()
            except Exception:
                pass
            return False
        try:
            with self._rpc_lock:
                # vy：机体系横向（左正）。自动导航/普通手动恒 0；只有「手动平移」（#14）非 0。
                c.Move(float(v), float(vy), float(w), continous_move=True)
            return True
        except Exception as e:  # noqa: BLE001
            self._err = f"Move 失败: {e}"
            return False

    def halt(self, on=True):
        """急停/断连时置位：之后 send_vel 一律改发 StopMove（不发 Move）。"""
        self._halt = bool(on)
        if on:
            self.stop()

    def halt_clear(self, *a):
        """解除急停锁（参数兼容两种调用）：halt_clear() 或 halt_clear(True) 都清掉。"""
        self._halt = False

    def stop(self):
        """收尾只发 StopMove（0 速度），绝不 Damp。"""
        c = self._loco
        if c is None:
            return
        try:
            with self._rpc_lock:
                c.StopMove()
        except Exception as e:  # noqa: BLE001
            self._err = f"StopMove 失败: {e}"

    def close(self):
        self._closed = True
        self._mode_abort = True
        self.stop()
        self.stop_lidar()
        for s in self._subs:
            try:
                s.Close()
            except Exception:
                pass
        self._subs.clear()

    def status(self):
        st = self.drv.status()
        st["pose_age_ms"] = self.pose_age_ms()
        st["odom_err"] = self._odom_err
        st["err"] = self._err
        st["loco_ready"] = self._loco is not None
        # ★ 2026-12-28：暴露里程计实测速度（给断流保护和走行标定）
        with self._lock:
            st["vx"] = round(self._vx, 3)
            st["vy"] = round(self._vy, 3)
            st["wz"] = round(self._wz, 3)
            # ★ 2026-12-28：FSM 缓存 + 本体状态（给界面「进入准备/走跑」与告警用）
            # ★ 2026-12-30：过期窗口统一用 FSM_TTL（原硬编码 3.0 与 fsm() 的 5.0 不一致
            #   → 界面显示「可走」而 runner 总闸判过期，拦截原因前后打架）
            fsm = self._fsm if (self._fsm is not None
                                and time.time() - self._fsm_t <= self.FSM_TTL) else None
            st["fsm"] = fsm
            st["fsm_name"] = FSM_NAME.get(fsm, "?") if fsm is not None else "—"
            st["fsm_age_ms"] = (round((time.time() - self._fsm_t) * 1000, 0)
                                if self._fsm_t else None)
            st["tilt_deg"] = None if self._tilt is None else round(self._tilt, 1)
            st["knee_tau"] = None if self._knee_tau is None else round(self._knee_tau, 1)
            st["upright"] = self._upright
            st["soc"] = self._soc
            st["low_age_ms"] = (round((time.time() - self._low_t) * 1000, 0)
                                if self._low_t else None)
            st["body_err"] = self._body_err
            st["mode_step"] = self._mode_step
            st["mode_busy"] = self._mode_busy
            st["pose_src"] = self._pose_src
            st["odom_yaw_frozen"] = bool(self._odom_yaw_frozen)
            st["pose_valid"] = self.pose_valid()
            st["dds_iface"] = self._dds_iface
            st["dds_ip"] = self._dds_ip
        return st


def _wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def _extract_yaw(imu_state):
    """从 IMU 状态提取 yaw（弧度）：优先归一化有效四元数，退化时回退 rpy[2]。"""
    try:
        q = getattr(imu_state, "quaternion", None)
        if q is not None and len(q) >= 4:
            qw, qx, qy, qz = float(q[0]), float(q[1]), float(q[2]), float(q[3])
            n2 = qw * qw + qx * qx + qy * qy + qz * qz
            if math.isfinite(n2) and 0.25 < n2 < 4.0:
                inv = 1.0 / math.sqrt(n2)
                qw, qx, qy, qz = qw * inv, qx * inv, qy * inv, qz * inv
                return _wrap(math.atan2(2.0 * (qw * qz + qx * qy),
                                        1.0 - 2.0 * (qy * qy + qz * qz)))
    except Exception:
        pass
    try:
        rpy = getattr(imu_state, "rpy", None)
        if rpy is not None and len(rpy) >= 3:
            y = float(rpy[2])
            if math.isfinite(y):
                return _wrap(y)
    except Exception:
        pass
    return None


def _resolve_iface(ipconfig_text=None):
    """找 192.168.123.x 的网卡（返回 完整适配器名, IP）。没有返回 (None, None)。"""
    if ipconfig_text is None:
        import subprocess
        try:
            out = subprocess.run(["ipconfig"], capture_output=True, text=True,
                                 encoding="gbk", errors="replace").stdout
        except Exception:
            return None, None
    else:
        out = str(ipconfig_text)
    alias, ips = None, []
    blocks = []
    for line in out.splitlines():
        s = line.strip()
        if not s:
            continue
        if ("adapter" in s.lower() or "适配器" in s) and (s.endswith(":") or s.endswith("：")):
            if alias:
                blocks.append((alias, ips))
            head = s.rstrip(":：").strip()
            m = re.search(r"(?:adapter|适配器)\s+(.+)$", head, flags=re.IGNORECASE)
            alias = m.group(1).strip() if m else head
            ips = []
        elif alias and "IPv4" in s:
            m = re.search(r"(\d+\.\d+\.\d+\.\d+)", s)
            if m:
                ips.append(m.group(1))
    if alias:
        blocks.append((alias, ips))
    for a, ip_list in blocks:
        for ip in ip_list:
            if ip.startswith("192.168.123."):
                return a, ip
    return None, None
