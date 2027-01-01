# -*- coding: utf-8 -*-
"""真机连接层：把"站起来 / 走过去 / 说话 / 看状态"包成几个函数。

关键认知（这决定了整个方案能不能落地）：
  G1 的**腿和平衡不归我们管**。机器人身上跑着宇树自己的运控（走路/站立策略），
  我们通过 `LocoClient` 这类 RPC 命令它"站起来""往前走"，
  通过 `rt/arm_sdk` 这个带权重的通道叠加**上半身**动作。
  一旦用 `rt/lowcmd` 直接写 29 个关节，内置运控就被释放，机器人立刻变成一摊，
  只能吊在架子上——这正是 MocapLive 现在的用法，也是它不能下地的原因。

DDS 细节：
  真机 domain = 0（仿真才是 1）；网卡必须是有 192.168.123.x 地址的那块。
"""
from __future__ import annotations

import subprocess
import math
import threading
import time
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from ..dds_init import resolve_iface, iface_ipv4

ROBOT_SUBNET = "192.168.123."

# 官方 FSM 号
FSM_ZERO_TORQUE = 0
FSM_DAMP = 1
FSM_SIT = 3
FSM_START = 500        # 主运控（走跑）
FSM_LIE2STAND = 702
FSM_SQUAT2STAND = 706
FSM_LOCK_STAND = 801   # 部分固件用这个表示"锁定站立"

# ⚠ 702(Lie2StandUp) 完成后 FSM **就停在 702**，不会自动变 500/801。
# 用户的真机实测：702 成功后机器人进入走跑模式站直，FSM 报 702。
# 如果这里不含 702，stand() 会误判"没站起来"并再发 Damp(1) → 直接放倒。
STANDING_FSM = (FSM_START, FSM_LOCK_STAND, 4, 200, 501, 706, 702)

# 机载 SLAM 里程计：G1 EDU 装了 MID360 且 slamware 服务在跑时才有这条话题。
# 没有它也能走，只是"走多远"只能靠速度×时间（开环，会累积误差）。
ODOM_TOPIC = "rt/slamware_ros_sdk_server_node/odom"


@dataclass
class RobotState:
    connected: bool = False
    mode_name: str = ""          # ai / 空（调试模式） / advanced
    fsm: Optional[int] = None
    battery: float = 0.0         # 母线电压 V（来自 lowstate.motor_state[0].vol）
    soc: Optional[int] = None    # 真实电量 %（来自 rt/lf/bmsstate）
    soh: Optional[int] = None    # 电池健康度 %
    current_a: Optional[float] = None   # 电流 A（负=放电）
    tilt_deg: float = 0.0
    mode_machine: int = 0
    enabled: int = 0
    note: str = ""


class G1Link:
    """一条通往真机的链路。没有硬件时用 dry_run=True 走同一条代码路径。"""

    def __init__(self, iface: str = "auto", dry_run: bool = False, log=print):
        self.iface_pref = iface
        self.dry_run = dry_run
        self.log = log
        self.state = RobotState()
        self.iface = ""
        self._low_state = None
        self._sub = None
        self._bms = None
        self._bms_sub = None
        self._loco = None
        self._audio = None
        self._msc = None
        self._lock = threading.Lock()
        self._tilt_warned = False
        self._odom = None
        self._odom_t = 0.0
        self._odom_name = ""

    # ------------------------------------------------------------ 连接
    def connect(self, timeout: float = 6.0) -> RobotState:
        if self.dry_run:
            self.state = RobotState(True, "ai", FSM_START, 57.6, 0.0, 5, 29,
                                    "dry-run：没有真机，只打印将要下发的指令")
            self.log("[dry-run] 假装已连接 G1（domain=0, iface=auto）")
            return self.state

        from unitree_sdk2py.core.channel import ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

        alias, ip = resolve_iface(self.iface_pref)
        if not alias:
            raise RuntimeError(
                "没有找到 192.168.123.x 的网卡。\n"
                "① 网线接 G1 脖子后面的网口；② 本机网卡设成 192.168.123.222 / 255.255.255.0（不填网关）。"
            )
        self._init_dds(alias, ip)
        self.iface = alias
        self._sub = ChannelSubscriber("rt/lowstate", LowState_)
        self._sub.Init(self._on_low_state, 10)
        self._subscribe_bms()

        t0 = time.time()
        while self._low_state is None and time.time() - t0 < timeout:
            time.sleep(0.05)
        if self._low_state is None:
            raise RuntimeError("连不上 rt/lowstate：网卡选错 / 机器人没上电 / 不在同一网段")

        self.state.connected = True
        self._refresh()
        self._subscribe_odom()
        soc = f"，电量 {self.state.soc}%" if self.state.soc is not None else ""
        self.log(f"DDS 已连：{alias}  mode_machine={self.state.mode_machine}  "
                 f"母线 {self.state.battery:.1f}V{soc}  使能 {self.state.enabled}/29")
        return self.state

    def _subscribe_bms(self) -> None:
        """订阅 rt/lf/bmsstate 拿真实电量。拿不到不影响基本功能。"""
        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.unitree_hg.msg.dds_ import BmsState_

            self._bms_sub = ChannelSubscriber("rt/lf/bmsstate", BmsState_)
            self._bms_sub.Init(self._on_bms, 10)
        except Exception:  # noqa: BLE001
            self._bms_sub = None

    def _subscribe_odom(self) -> None:
        """订阅机载 SLAM 里程计。没有 SLAM 服务就没有这条话题 —— 不影响其他功能。"""
        try:
            from unitree_sdk2py.core.channel import ChannelSubscriber
            from unitree_sdk2py.idl.nav_msgs.msg.dds_ import Odometry_

            self._odom_sub = ChannelSubscriber(ODOM_TOPIC, Odometry_)
            self._odom_sub.Init(self._on_odom, 10)
            self._odom_name = ODOM_TOPIC
            time.sleep(0.3)
            self.log("里程计：已订阅 " + ODOM_TOPIC + ("" if self._odom else "（还没数据）"))
        except Exception as e:  # noqa: BLE001
            self.log(f"里程计订阅失败（{e}）—— 距离闭环会退化成'速度×时间'")

    def _on_odom(self, msg) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        vx = float(getattr(msg.twist.twist.linear, "x", 0.0))
        with self._lock:
            self._odom = {"x": float(p.x), "y": float(p.y), "yaw": yaw, "vx": vx}
            self._odom_t = time.time()

    def odom(self, age_max: float = 0.6) -> Optional[dict]:
        """当前位姿 {x,y,yaw,vx}；超过 age_max 秒没更新就返回 None。"""
        with self._lock:
            if self._odom is None or (time.time() - self._odom_t) > age_max:
                return None
            return dict(self._odom)

    def _init_dds(self, alias: str, ip: Optional[str]) -> None:
        from unitree_sdk2py.core import channel
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize

        if ip is None:
            ip = iface_ipv4(alias)
        try:
            alias.encode("ascii")
            ChannelFactoryInitialize(0, alias)      # 0 = 真机 domain
        except UnicodeEncodeError:
            if not ip:
                raise RuntimeError(f"网卡 '{alias}' 没有 IPv4（网线插了吗？）")
            channel.ChannelConfigHasInterface = channel.ChannelConfigHasInterface.replace(
                'name="$__IF_NAME__$"', f'address="{ip}"'
            )
            ChannelFactoryInitialize(0, alias)

    def _on_low_state(self, msg) -> None:
        with self._lock:
            self._low_state = msg

    def _on_bms(self, msg) -> None:
        """真实电池状态。rt/lf/bmsstate 才有 soc/soh/电流。

        注意：不要用 motor_state[i].vol 去推电量 —— 那是母线电压，
        大电流时会被拉低，静置也会漂，估出来的 SOC 偏差极大
        （实测母线法算 18%，BMS 报 31%）。
        """
        with self._lock:
            self._bms = msg

    # ------------------------------------------------------------ 状态
    def _refresh(self) -> RobotState:
        with self._lock:
            ls = self._low_state
        if ls is None:
            return self.state
        try:
            rpy = ls.imu_state.rpy
            self.state.tilt_deg = float(np.rad2deg(np.hypot(rpy[0], rpy[1])))
            self.state.battery = float(ls.motor_state[0].vol)
            self.state.mode_machine = int(getattr(ls, "mode_machine", 0)) or self.state.mode_machine
            self.state.enabled = sum(
                1 for i in range(29) if int(getattr(ls.motor_state[i], "mode", 0)) == 1)
        except Exception:  # noqa: BLE001
            pass
        # 真实电量：优先 BMS，拿不到再退回 None（不要用母线电压硬猜）
        with self._lock:
            bms = self._bms
        if bms is not None:
            try:
                self.state.soc = int(bms.soc)
                self.state.soh = int(bms.soh)
                self.state.current_a = round(float(bms.current) / 1000.0, 2)
            except Exception:  # noqa: BLE001
                pass
        return self.state

    def mode(self) -> tuple:
        """返回 (mode_name, fsm)。mode_name 为空 = 调试模式（运控已释放）。"""
        if self.dry_run:
            return self.state.mode_name, self.state.fsm
        self._ensure_msc()
        try:
            code, res = self._msc.CheckMode()
            name = (res or {}).get("name", "") if code == 0 else ""
        except Exception:  # noqa: BLE001
            name = "?"
        fsm = None
        try:
            code, f = self._loco_ref().GetFsmId()
            fsm = f if code == 0 else None
        except Exception:  # noqa: BLE001
            pass
        self.state.mode_name, self.state.fsm = name, fsm
        return name, fsm

    def _ensure_msc(self):
        if self._msc is None:
            from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import (
                MotionSwitcherClient,
            )
            self._msc = MotionSwitcherClient()
            self._msc.SetTimeout(5.0)
            self._msc.Init()
        return self._msc

    def _loco_ref(self):
        if self._loco is None:
            from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
            self._loco = LocoClient()
            self._loco.SetTimeout(10.0)
            self._loco.Init()
        return self._loco

    def ensure_ai(self) -> bool:
        """确保机器人在官方运控（ai）模式下——只有这个模式下腿才有平衡。"""
        if self.dry_run:
            self.log("[dry-run] 假定已在 ai 运控模式")
            return True
        name, fsm = self.mode()
        if name == "ai":
            self.log(f"运控模式 = ai（fsm={fsm}），腿由机器人自己保持平衡 ✓")
            return True
        if name == "":
            self.log("⚠ 当前是**调试模式**（运控已释放）。请用遥控器 L2+B 进阻尼、再 L2+A 回主运控；"
                     "调试模式只能吊架用，站不起来。")
            return False
        self.log(f"当前运控 = {name!r}，尝试切回 ai …")
        msc = self._ensure_msc()
        for _ in range(5):
            try:
                code, _ = msc.SelectMode("ai")
            except Exception as e:  # noqa: BLE001
                self.log(f"  切换异常：{e}")
                code = -1
            time.sleep(1.0)
            name, fsm = self.mode()
            if name == "ai":
                self.log(f"已切回 ai（fsm={fsm}）")
                return True
            self.log(f"  重试（code={code}）…")
        self.log("切不回 ai：请重启机器人（开机默认就是 ai）")
        return False

    # ------------------------------------------------------------ 站 / 坐 / 走
    def stand(self, kind: str = "squat", timeout: float = 12.0) -> bool:
        """站起来。kind=squat（蹲姿→站）/ lie（躺卧→站）。

        机器人必须先在**地面**上、周围 1.5 m 无人、遥控器在手。

        ⚠ 2026-12-10 事故教训（必须保留这段注释）
        ------------------------------------------
        702(Lie2StandUp) **成功之后 FSM 仍停在 702**，不会自动变成 500/801。
        原来的 `STANDING_FSM` 元组里没有 702，于是：
            702 成功 → 本函数认为"还没站起来" → 发 Damp(1) 卸力
            → 机器人 0 力矩直接拍在地上
        这是真实发生过的事故。用户明确要求："以后不要卸力！"

        所以现在卸力前必须过两道闸：
          1. FSM 在真正的站立态（含 702 完成后）→ 直接返回，不碰
          2. 姿态已经直立（重力沿机身竖轴）→ 无论 FSM 是什么都不许 Damp
        """
        if self.dry_run:
            self.log(f"[dry-run] LocoClient.Damp() → {'Squat2StandUp' if kind=='squat' else 'Lie2StandUp'}()")
            self.state.fsm = FSM_SQUAT2STAND
            return True
        if not self.ensure_ai():
            return False
        loco = self._loco_ref()
        _, fsm = self.mode()
        st = self._refresh()

        # 闸门 1：已经在站立态（702 = 仰躺起身已完成的稳态，必须算）
        if fsm in STANDING_FSM and st.tilt_deg < 15:
            self.log(f"已经在站立状态（fsm={fsm}, 倾角 {st.tilt_deg:.0f}°），不重复起身")
            return True

        # 闸门 2：姿态判据 —— 重力主要沿机身 z 轴 = 直立。
        # 这一步不依赖 FSM（FSM 可能报错或滞后），是独立的物理事实。
        if self._is_upright():
            self.log(f"⚠ 姿态已直立（fsm={fsm}）→ **拒绝卸力**。"
                     "若要重新起身，请先人工确认它确实倒下或坐稳。")
            return True

        self.log("阻尼 0.4 s（让关节松一下，避免带力矩起步）…")
        loco.Damp()
        time.sleep(0.4)
        self.log("起身中，请扶稳/看住…")
        if kind == "lie":
            loco.Lie2StandUp()
        else:
            loco.Squat2StandUp()
        t0 = time.time()
        while time.time() - t0 < timeout:
            time.sleep(0.5)
            st = self._refresh()
            _, fsm = self.mode()
            if st.tilt_deg < 12 and fsm in STANDING_FSM:
                self.log(f"站住了（fsm={fsm}, 倾角 {st.tilt_deg:.0f}°, 用时 {time.time()-t0:.1f}s）")
                return True
        self.log(f"⚠ 起身超时（fsm={fsm}, 倾角 {self.state.tilt_deg:.0f}°）。"
                 "常见原因：地面太软/太滑、有人扶着、或者该用 lie 模式。")
        return False

    def _is_upright(self) -> bool:
        """重力是否主要沿机身 z 轴（= 直立）。躺下时重力在 x/y 轴上。

        这是比 FSM 更可靠的判据：FSM 会停在 702 这类"已完成动作"的值上，
        但加速度计永远说实话。
        """
        try:
            with self._lock:
                ls = self._low_state
            if ls is None:
                return False
            acc = [float(np.atleast_1d(ls.imu_state.accelerometer[k])[0]) for k in range(3)]
            return abs(acc[2]) > abs(acc[0]) and abs(acc[2]) > abs(acc[1])
        except Exception:  # noqa: BLE001
            return False

    def walk(self, vx: float, vy: float = 0.0, wz: float = 0.0,
             duration: float = 2.0, stop_after: bool = True) -> None:
        """走一段。vx 前(+)/后(-) m/s，vy 左(+)/右(-) m/s，wz 逆时针 rad/s。"""
        if self.dry_run:
            self.log(f"[dry-run] Move(vx={vx}, vy={vy}, wz={wz}) 持续 {duration}s "
                     f"→ 约 {vx*duration:+.2f} m")
            time.sleep(min(duration, 0.4))
            return
        loco = self._loco_ref()
        self.log(f"行走 vx={vx:+.2f} vy={vy:+.2f} wz={wz:+.2f}，{duration:.1f}s")
        loco.Move(vx, vy, wz, continous_move=True)
        try:
            time.sleep(duration)
        finally:
            if stop_after:
                loco.StopMove()
                self.log("已停止行走")

    def stop_walk(self) -> None:
        if self.dry_run:
            return
        try:
            self._loco_ref().StopMove()
        except Exception:  # noqa: BLE001
            pass

    # ------------------------------------------------------------ 走"距离"（里程计闭环）
    def walk_distance(self, meters: float, speed: float = 0.20,
                      timeout: Optional[float] = None, tol: float = 0.04) -> bool:
        """走指定距离。meters 为负表示后退。

        固件只有速度接口，"走 1 米"必须自己闭环：
            订阅 odom → 累计已走弧长 → 速度随剩余距离衰减 → 到点停车。
        没有里程计时退化成 "速度 × 时间"，并在日志里明确警告。
        """
        target = abs(float(meters))
        sign = 1.0 if meters >= 0 else -1.0
        speed = max(0.05, abs(float(speed)))
        if target < 1e-3:
            return True

        if self.dry_run:
            self.log(f"[dry-run] 里程闭环：走 {meters:+.2f} m，限速 {speed:.2f} m/s")
            time.sleep(min(1.0, target / speed))
            return True

        o = self.odom()
        if o is None:
            dur = target / speed
            self.log(f"⚠ 没有里程计 → 开环：{target:.2f} m ÷ {speed:.2f} m/s = {dur:.1f}s"
                     f"（每次会差十几厘米，别指望它自己纠正）")
            self.walk(sign * speed, 0.0, 0.0, duration=dur)
            return True

        x0, y0 = o["x"], o["y"]
        loco = self._loco_ref()
        t0 = time.time()
        timeout = timeout or (target / speed * 3.0 + 6.0)
        self.log(f"里程闭环：目标 {meters:+.2f} m，起点 ({x0:+.2f},{y0:+.2f})")
        try:
            while True:
                time.sleep(0.05)
                if time.time() - t0 > timeout:
                    self.log(f"⚠ 超时（{timeout:.1f}s），停车")
                    return False
                ok, msg = self.safety_check()
                if not ok:
                    self.log(f"⛔ {msg} → 停车")
                    return False
                o = self.odom()
                if o is None:
                    self.log("⚠ 里程计断了 → 停车（不猜）")
                    return False
                traveled = math.hypot(o["x"] - x0, o["y"] - y0)
                remain = target - traveled
                if remain <= tol:
                    self.log(f"到位：已走 {traveled:.2f} m（剩余 {remain*100:.1f} cm）")
                    return True
                # 末段减速，避免冲过头
                v = min(speed, max(0.08, 0.9 * remain))
                if remain < 0.25:
                    v = min(v, 0.12)
                loco.Move(sign * v, 0.0, 0.0, continous_move=True)
        finally:
            loco.StopMove()

    def turn_by(self, deg: float, wz: float = 0.35) -> bool:
        """原地转指定角度（正 = 逆时针/向左）。有里程计就闭环，没有就按角速度估时。"""
        target = math.radians(float(deg))
        sign = 1.0 if target >= 0 else -1.0
        wz = max(0.1, abs(float(wz)))
        if abs(target) < math.radians(2):
            return True

        if self.dry_run:
            self.log(f"[dry-run] 转身 {deg:+.0f}°（wz={sign*wz:.2f}）")
            time.sleep(0.5)
            return True

        o = self.odom()
        if o is None:
            dur = abs(target) / wz
            self.log(f"⚠ 没有里程计 → 按角速度估时 {deg:+.0f}° ≈ {dur:.1f}s")
            self.walk(0.0, 0.0, sign * wz, duration=dur)
            return True

        yaw0 = o["yaw"]
        loco = self._loco_ref()
        t0 = time.time()
        self.log(f"转身闭环：{deg:+.0f}°，起始 yaw {math.degrees(yaw0):+.0f}°")
        try:
            while True:
                time.sleep(0.05)
                if time.time() - t0 > abs(target) / wz * 3 + 5:
                    self.log("⚠ 转身超时，停车")
                    return False
                o = self.odom()
                if o is None:
                    return False
                d = (o["yaw"] - yaw0 + math.pi) % (2 * math.pi) - math.pi
                remain = target - d
                if abs(remain) <= math.radians(2):
                    self.log(f"到位：转了 {math.degrees(d):+.1f}°")
                    return True
                v = min(wz, max(0.08, 1.2 * abs(remain)))
                loco.Move(0.0, 0.0, math.copysign(v, remain), continous_move=True)
        finally:
            loco.StopMove()

    def sit(self) -> None:
        if self.dry_run:
            self.log("[dry-run] SetFsmId(3) 坐下")
            return
        self._loco_ref().Sit()

    def damp(self) -> None:
        if self.dry_run:
            self.log("[dry-run] Damp()")
            return
        self._loco_ref().Damp()

    # ------------------------------------------------------------ 说话 / 灯
    def say(self, text: str, speaker_id: int = 0, wait: bool = True) -> bool:
        """用机器人自己的喇叭说话；失败就退回本机 Windows 语音（别哑场）。"""
        if self.dry_run:
            self.log(f"[dry-run] TTS：「{text}」")
            if wait:
                time.sleep(min(3.0, 0.18 * len(text)))
            return True
        ok = False
        try:
            if self._audio is None:
                from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
                self._audio = AudioClient()
                self._audio.SetTimeout(3.0)
                self._audio.Init()
            code = self._audio.TtsMaker(text, speaker_id)
            ok = (code == 0)
            if not ok:
                self.log(f"机器 TTS 返回 {code}，改用本机语音")
        except Exception as e:  # noqa: BLE001
            self.log(f"机器 TTS 不可用（{e}），改用本机语音")
        if not ok:
            self._say_local(text)
        if wait:
            # 中文大约 5 字/秒，留一点余量
            time.sleep(min(12.0, 0.20 * len(text) + 0.6))
        return ok

    @staticmethod
    def _say_local(text: str) -> None:
        """Windows 自带 SAPI 兜底（中文音色取决于系统装了哪个）。"""
        safe = text.replace('"', "'")
        ps = (
            "Add-Type -AssemblyName System.Speech;"
            "$s=New-Object System.Speech.Synthesis.SpeechSynthesizer;"
            f"$s.Speak(\"{safe}\")"
        )
        try:
            subprocess.Popen(["powershell", "-NoProfile", "-Command", ps],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception:  # noqa: BLE001
            pass

    def led(self, r: int, g: int, b: int) -> None:
        if self.dry_run:
            return
        try:
            if self._audio is None:
                from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
                self._audio = AudioClient()
                self._audio.SetTimeout(3.0)
                self._audio.Init()
            self._audio.LedControl(int(r), int(g), int(b))
        except Exception:  # noqa: BLE001
            pass

    # ------------------------------------------------------------ 安全检查
    def safety_check(self) -> tuple:
        """返回 (ok, 消息)。倾角过大/电量过低就拒绝继续。

        电量判据用 **BMS 的 SOC**，不是母线电压。
        G1 是 13 串锂电：满 54.6 V / 标称 46.8 V / 空 39.0 V，
        所以"46 V"是标称附近，不是没电。用固定电压当红线会误杀。
        """
        st = self._refresh()
        if self.dry_run:
            return True, "dry-run"
        if st.tilt_deg > 25:
            return False, f"机身倾角 {st.tilt_deg:.0f}° 过大，可能快摔了"
        if st.soc is not None:
            if st.soc < 15:
                return False, f"电量仅 {st.soc}%，请先充电再做动作"
            if st.soc < 25:
                return True, f"电量 {st.soc}%（偏低）倾角 {st.tilt_deg:.0f}° —— 只做轻负载动作"
            return True, f"电量 {st.soc}%  倾角 {st.tilt_deg:.0f}°"
        # BMS 没数据时退回母线电压，但阈值按 13S 真实下限给（3.25 V/cell ≈ 42.3 V）
        if st.battery and st.battery < 42.0:
            return False, f"母线电压 {st.battery:.1f}V（低于 42V≈3.2V/cell），请充电"
        return True, f"倾角 {st.tilt_deg:.0f}°，母线 {st.battery:.1f}V（BMS 无数据）"

    def close(self) -> None:
        self.stop_walk()
