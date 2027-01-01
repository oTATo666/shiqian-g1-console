# -*- coding: utf-8 -*-
"""上半身播放器：走 `rt/arm_sdk`，腿的平衡仍归机器人自己。

为什么不是 `rt/lowcmd`：
  lowcmd 是"我全都要"——一写就把内置运控挤掉，腿失去平衡，机器人只能吊着。
  arm_sdk 是"我只改上半身"——固件按权重混合：
      executed = 内部运控 * (1 - w) + 我们的目标 * w
  w 放在 motor_cmd[29].q 里。w=1 时腰+双臂完全听我们的，腿依旧由固件稳住。
  这条通道必须机器人处于 **ai 运控模式**（不是调试模式）。

安全设计：
  1) 必须显式 activate()；使能瞬间先把目标设成"机器人此刻的姿势"，不可能跳。
  2) 每帧按关节限速裁剪（肩/腰 2.5 rad/s，腕 5 rad/s），IK 偶尔蹦一下也拦得住。
  3) 目标超时（默认 400 ms）→ 冻结在最后一个姿势，不外推。
  4) estop() → 权重 0.15 s 内降到 0，交还给内置运控。
"""
from __future__ import annotations

import threading
import time
from typing import Optional, Sequence

import numpy as np

from ..g1_model import Q_MIN, Q_MAX
from . import kin

UPPER = list(range(12, 29))
WEIGHT_JOINT = 29
_MARGIN = np.deg2rad(3.0)
LO = Q_MIN + _MARGIN
HI = Q_MAX - _MARGIN

# 每个关节的角速度上限（rad/s）：腰和肩慢一点，手腕可以快
RATE = np.full(17, 2.5)
RATE[7] = 5.0      # L wrist roll
RATE[13] = 5.0     # R wrist roll
RATE[8:10] = 4.0   # L wrist pitch/yaw
RATE[14:16] = 4.0  # R wrist pitch/yaw
RATE[0:3] = 1.8    # 腰


class UpperBodyPlayer:
    def __init__(self, iface: str = "auto", dry_run: bool = False,
                 kp: float = 60.0, kd: float = 1.5, kp_scale: float = 0.8,
                 rate_scale: float = 1.0, speed: float = 1.0,
                 pub_hz: float = 100.0, log=print):
        self.iface_pref = iface
        self.dry_run = dry_run
        self.kp = float(kp)
        self.kd = float(kd)
        self.kp_scale = float(kp_scale)
        self.rate = RATE * float(rate_scale)
        self.speed = float(speed)
        self.period = 1.0 / pub_hz
        self.log = log

        self._low = None
        self._sub = None
        self._pub = None
        self._crc = None
        self._cmd = None
        self._mode_machine = 0

        self._q = np.zeros(17)          # 当前下发目标（17 维，对应 12~28）
        self._traj: Optional[np.ndarray] = None
        self._fps = 50.0
        self._t = 0.0
        self._playing = False
        self._hold_at_end = True
        self._weight = 0.0
        self._weight_target = 0.0
        self._engaged = False
        self._stop = False
        self._thread: Optional[threading.Thread] = None
        self._last_cmd_t = 0.0
        self._q_robot0 = np.zeros(17)
        self._freeze_warned = False

    # ------------------------------------------------------------ 连接
    def connect(self, timeout: float = 5.0) -> None:
        if self.dry_run:
            self.log("[dry-run] 上半身播放器就绪（rt/arm_sdk，仅腰+双臂）")
            self._q_robot0 = np.zeros(17)
            return
        from unitree_sdk2py.core.channel import (
            ChannelPublisher, ChannelSubscriber,
        )
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
        from unitree_sdk2py.utils.crc import CRC
        from ..dds_init import init_dds_auto

        desc = init_dds_auto(self.iface_pref)
        self.log(f"DDS: {desc}")

        self._sub = ChannelSubscriber("rt/lowstate", LowState_)
        self._sub.Init(self._on_low, 10)
        self._pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
        self._pub.Init()
        self._crc = CRC()
        self._cmd = unitree_hg_msg_dds__LowCmd_()
        for i in range(35):
            self._cmd.motor_cmd[i].mode = 0
            self._cmd.motor_cmd[i].kp = 0.0
            self._cmd.motor_cmd[i].kd = 0.0

        t0 = time.time()
        while self._low is None and time.time() - t0 < timeout:
            time.sleep(0.05)
        if self._low is None:
            raise RuntimeError("rt/lowstate 没数据：网卡/网段/机器人上电，三者查一个")
        self._mode_machine = int(getattr(self._low, "mode_machine", 0))
        self._q_robot0 = self.robot_q()
        self.log(f"当前上半身：最大关节 {np.rad2deg(np.abs(self._q_robot0).max()):.0f}°，"
                 f"mode_machine={self._mode_machine}")

    def _on_low(self, msg) -> None:
        self._low = msg

    def robot_q(self) -> np.ndarray:
        if self._low is None:
            return np.zeros(17)
        return np.array([self._low.motor_state[i].q for i in UPPER], float)

    # ------------------------------------------------------------ 使能 / 释放
    def activate(self, ramp_s: float = 2.0) -> None:
        """使能：权重立刻=1，但目标从"机器人此刻姿势"平滑爬到第一个姿势。"""
        if self.dry_run:
            self._engaged = True
            self._weight = self._weight_target = 1.0
            self.log("[dry-run] arm_sdk 使能（权重 1）")
            return
        self._q_robot0 = self.robot_q()
        self._q = self._q_robot0.copy()
        self._weight = 1.0
        self._weight_target = 1.0
        self._engaged = True
        self._stop = False
        self._last_cmd_t = time.time()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        # 先空转几拍，把"保持当前姿势"发出去，固件接管从这一刻开始
        time.sleep(max(0.2, ramp_s * 0.2))
        self.log(f"arm_sdk 已使能（kp={self.kp:.0f}×{self.kp_scale:.2f}, kd={self.kd}）")

    def release(self, ramp_s: float = 1.5) -> None:
        if not self._engaged:
            return
        if self.dry_run:
            self._engaged = False
            self._weight = 0.0
            self.log("[dry-run] arm_sdk 释放（权重 0）")
            return
        self._playing = False
        t0 = time.time()
        while time.time() - t0 < ramp_s:
            s = (time.time() - t0) / ramp_s
            self._weight = 1.0 - s * s * (3 - 2 * s)
            time.sleep(self.period)
        self._weight = 0.0
        time.sleep(0.3)
        self._stop = True
        if self._thread:
            self._thread.join(timeout=1.0)
        self._engaged = False
        self.log("arm_sdk 已释放，控制权交还内置运控")

    def estop(self) -> None:
        """急停：权重快速降 0（不是断电，机器人会自己站稳）。"""
        self._playing = False
        self._traj = None
        if self.dry_run:
            self.log("[dry-run] **上半身急停**")
            return
        self._weight_target = 0.0
        t0 = time.time()
        while time.time() - t0 < 0.15:
            self._weight = max(0.0, self._weight - 0.15)
            time.sleep(self.period)
        self._weight = 0.0
        self.log("**急停**：上半身已交还运控")

    # ------------------------------------------------------------ 播放
    def play(self, frames: Sequence[Sequence[float]], fps: float,
             blocking: bool = True, hold_end: bool = True) -> None:
        arr = np.asarray(frames, float)
        if arr.ndim != 2 or arr.shape[1] != 17:
            raise ValueError(f"动作帧形状应为 (N,17)，收到 {arr.shape}")
        if not self._engaged:
            self.activate()
        dur = len(arr) / float(fps) / max(0.05, self.speed)
        if self.dry_run:
            peak = float(np.abs(np.diff(arr, axis=0)).max() * fps) if len(arr) > 1 else 0.0
            self.log(f"[dry-run] 播「{getattr(self, '_last_name', '')}」"
                     f"{len(arr)} 帧 / {dur:.2f}s，峰值 {peak:.2f} rad/s")
            time.sleep(dur)
            return
        self._traj = np.clip(arr, LO[12:29], HI[12:29])
        self._fps = float(fps)
        self._t = 0.0
        self._playing = True
        self._hold_at_end = hold_end
        if blocking:
            time.sleep(dur + 0.05)

    def play_pose(self, name: str, blocking: bool = True) -> None:
        from . import poses
        frames, fps = poses.get(name)
        self._last_name = name
        self.play(frames, fps, blocking=blocking)

    @property
    def busy(self) -> bool:
        return self._playing

    def wait_done(self, timeout: float = 15.0) -> bool:
        t0 = time.time()
        while self._playing and time.time() - t0 < timeout:
            time.sleep(0.05)
        return not self._playing

    # ------------------------------------------------------------ 控制线程
    def _loop(self) -> None:
        prev = self._q.copy()
        last_t = time.time()
        while not self._stop:
            now = time.time()
            dt = min(0.05, now - last_t)
            last_t = now

            if self._playing and self._traj is not None:
                self._t += dt * self.speed
                idx = self._t * self._fps
                n = len(self._traj)
                if idx >= n - 1:
                    self._q = self._traj[-1].copy()
                    if self._hold_at_end:
                        self._playing = False
                    else:
                        self._playing = False
                        self._traj = None
                else:
                    i = int(idx)
                    s = idx - i
                    self._q = (1 - s) * self._traj[i] + s * self._traj[i + 1]

            # 限速：这一拍最多走 rate*dt
            step = self._q - prev
            lim = self.rate * dt
            prev = prev + np.clip(step, -lim, lim)
            if not self.dry_run:
                self._publish(prev)
            time.sleep(self.period)

    def _publish(self, q17: np.ndarray) -> None:
        now = time.time()
        if now - self._last_cmd_t > 0.4 and not self._freeze_warned:
            self._freeze_warned = True
            self.log("⚠ 目标超过 400 ms 没更新，冻结在最后姿势")
        self._last_cmd_t = now
        q = np.clip(q17, LO[12:29], HI[12:29])
        cmd = self._cmd
        for k, j in enumerate(UPPER):
            m = cmd.motor_cmd[j]
            m.mode = 1
            m.q = float(q[k])
            m.dq = 0.0
            m.kp = float(self.kp * self.kp_scale)
            m.kd = float(self.kd)
            m.tau = 0.0
        cmd.motor_cmd[WEIGHT_JOINT].q = float(np.clip(self._weight, 0.0, 1.0))
        cmd.mode_machine = self._mode_machine
        cmd.crc = self._crc.Crc(cmd)     # 不算是不会报错的，机器人直接丢包
        self._pub.Write(cmd)
