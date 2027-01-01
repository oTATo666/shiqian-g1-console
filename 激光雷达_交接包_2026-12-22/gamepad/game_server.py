# -*- coding: utf-8 -*-
r"""
G1 游戏控制台（后端服务）
=========================
浏览器当手柄：WASD 移动 + 模式按钮 + 相机辅助画面。

链路（全部复用本机已验证的东西，不新造轮子）：
  · 运动指令：直连 DDS —— LocoClient（domain 0，自动选 192.168.123.x 网卡）
  · 运控模式：MotionSwitcherClient（ai / 调试模式切换）
  · 状态/电量/里程：订阅 rt/lowstate、rt/lf/bmsstate、rt/odommodestate
  · 相机 + 雷达：读时迁 sensor_bridge 的 HTTP（127.0.0.1:5011）
                 相机网页里直接 <img src="http://127.0.0.1:5011/video.mjpg">
  · 避障：scripts/lidar_guard.py（bridge 模式，不抢 UDP 端口）

安全（见 safety.py，全是硬闸门，不是建议）：
  · 默认上锁，网页心跳维持；失联/关页/刷新 > 0.6s 立即 StopMove 并回锁
  · 雷达不健康 / 前方 99m / 障碍过近 / 电量低 / 倾角大 —— 一律拒绝移动
  · 站姿禁止 Damp/ZeroTorque；起身只在真躺/真坐时发；收尾只 StopMove

运行（conda g1 解释器，Python 3.10 + cyclonedds + unitree_sdk2py）：
  C:/Users/<user>/miniconda3/envs/g1/python.exe gamepad/game_server.py --port 8090
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

BASE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, BASE)
sys.path.insert(0, os.path.join(BASE, "scripts"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from safety import SafetyGate  # noqa: E402
from lidar_guard import LidarGuard  # noqa: E402
from pipeline.dds_init import init_dds_auto  # noqa: E402

WEB_DIR = os.path.dirname(os.path.abspath(__file__))
BRIDGE = "http://127.0.0.1:5011"
FSM_NAME = {0: "ZeroTorque", 1: "Damp", 2: "Squat", 3: "Sit", 4: "StandUp",
            200: "Start", 500: "Start/balance", 501: "Walk", 702: "Lie2StandUp",
            706: "Squat2StandUp", 801: "BalanceExpert"}
WALK_FSMS = (501, 801)


def _http_json(url, timeout=2.0):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8", "replace"))


class Controller:
    """把所有东西拢在一起：DDS 链路 + 状态缓存 + 安全闸门 + 控制循环。"""

    def __init__(self):
        self.gate = SafetyGate()
        self.lock = threading.RLock()
        self.low = None
        self.bms = None
        self.odo = None
        self.odo_t = 0.0
        self.fsm = None
        self.mode_name = ""
        self.iface = ""
        self.loco = None
        self.msc = None
        self.guard = None
        self.guard_on = False
        self.keys = {"w": False, "a": False, "s": False, "d": False,
                     "q": False, "e": False, "shift": False}
        self.moving = False
        self.logs = []
        self.last_move_t = 0.0
        self.sent_cmds = 0
        self.started = time.time()
        self._stop = threading.Event()

    def log(self, msg):
        line = f"[{time.strftime('%H:%M:%S')}] {msg}"
        self.logs.append(line)
        if len(self.logs) > 120:
            self.logs.pop(0)
        print(line, flush=True)

    # ------------------------------------------------------------ DDS
    def connect(self):
        iface = init_dds_auto()
        self.iface = iface
        from unitree_sdk2py.core.channel import ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_, BmsState_
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_

        ChannelSubscriber("rt/lowstate", LowState_).Init(self._on_low, 10)
        ChannelSubscriber("rt/lf/bmsstate", BmsState_).Init(self._on_bms, 5)
        ChannelSubscriber("rt/odommodestate", SportModeState_).Init(self._on_odo, 10)

        from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
        from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
        self.loco = LocoClient()
        self.loco.SetTimeout(10.0)
        self.loco.Init()
        self.msc = MotionSwitcherClient()
        self.msc.SetTimeout(5.0)
        self.msc.Init()

        self.log(f"DDS 已连 {iface}")
        # 等第一帧 lowstate
        t0 = time.time()
        while time.time() - t0 < 6 and self.low is None:
            time.sleep(0.05)
        if self.low is None:
            raise RuntimeError("连不上 rt/lowstate：检查网线 / 机器人上电")
        self.guard = LidarGuard()
        self.guard_on = self.guard.start()
        self.log(f"雷达桥 {'已启动' if self.guard_on else '未启动'}（源={self.guard.source}）")
        threading.Thread(target=self._fsm_loop, daemon=True, name="fsm").start()
        threading.Thread(target=self._control_loop, daemon=True, name="control").start()
        return iface

    def _on_low(self, m):
        with self.lock:
            self.low = m

    def _on_bms(self, m):
        with self.lock:
            self.bms = m

    def _on_odo(self, m):
        with self.lock:
            self.odo = m
            self.odo_t = time.time()

    # ------------------------------------------------------------ 状态读取
    def _snap_low(self):
        with self.lock:
            m = self.low
        if m is None:
            return None
        try:
            rpy = m.imu_state.rpy
            acc = [float(m.imu_state.accelerometer[k]) for k in range(3)]
            # 膝力矩（左3/右9）：判断腿是否承重。吊着≈0.4，站地上>5。
            try:
                knee = (abs(float(np.atleast_1d(m.motor_state[3].tau_est)[0]))
                        + abs(float(np.atleast_1d(m.motor_state[9].tau_est)[0])))
            except Exception:
                knee = None
            return {
                "pitch": math.degrees(float(rpy[1])),
                "roll": math.degrees(float(rpy[0])),
                "tilt": math.degrees(math.hypot(float(rpy[0]), float(rpy[1]))),
                "acc": acc,
                "knee_tau": knee,
            }
        except Exception:
            return None

    def _soc(self):
        with self.lock:
            b = self.bms
        if b is None:
            return None
        try:
            return int(b.soc)
        except Exception:
            return None

    def _fsm_loop(self):
        while not self._stop.is_set():
            try:
                code, f = self.loco.GetFsmId()
                if code == 0:
                    self.fsm = f
                code, res = self.msc.CheckMode()
                if code == 0 and isinstance(res, dict):
                    self.mode_name = res.get("name", "")
            except Exception:
                pass
            time.sleep(0.4)

    # ------------------------------------------------------------ 相机/雷达（走 5011 桥）
    def _bridge_alive(self):
        try:
            st = _http_json(BRIDGE + "/state", 1.5)
            return bool(st.get("ok"))
        except Exception:
            return False

    def snapshot(self) -> dict:
        low = self._snap_low()
        front = self.guard.front() if (self.guard and self.guard_on) else None
        healthy = bool(self.guard and self.guard_on and self.guard.healthy())
        pitch = low["pitch"] if low else 0.0
        tilt = low["tilt"] if low else 0.0
        acc = low["acc"] if low else (0, 0, 9.8)
        st = {
            "ok": True,
            "connected": self.low is not None,
            "iface": self.iface,
            "fsm": self.fsm,
            "fsm_name": FSM_NAME.get(self.fsm, "?"),
            "mode_name": self.mode_name,
            "soc": self._soc(),
            "pitch": round(pitch, 1),
            "tilt": round(tilt, 1),
            "upright": self.gate.upright(acc),
            "lying": self.gate.lying(pitch, acc),
            "front": round(front, 2) if front is not None else None,
            "min_radius": round(self.guard.min_radius(), 2) if self.guard else None,
            "lidar_ok": healthy,
            "lidar_source": self.guard.source if self.guard else "none",
            "bridge_alive": self._bridge_alive(),
            "camera_url": BRIDGE + "/video.mjpg",
            "moving": self.moving,
            "sent_cmds": self.sent_cmds,
            "uptime": round(time.time() - self.started, 1),
            "safety": self.gate.snapshot(),
            "logs": self.logs[-14:],
        }
        # 提前告知当前能不能走（按钮状态用）
        ok, why = self.gate.can_move(
            guard=self.guard, guard_healthy=healthy, front_m=front,
            soc=self._soc(), tilt_deg=tilt, fsm=self.fsm, walk_fsms=WALK_FSMS)
        st["move_ready"] = ok
        st["move_block"] = "" if ok else why
        # 针对当前 FSM 给下一步引导（用户不会看代码，必须说人话）
        if self.fsm in (0, 1, 2, 3, 4, 706):
            st["hint"] = f"当前 FSM={self.fsm}（{FSM_NAME.get(self.fsm,'?')}）未就绪 → 先点左侧【准备状态】或【走跑模式】按钮自动完成启动链路"
        elif self.fsm in self.DEADLOCK:
            st["hint"] = "机器人卡在 702 终态锁：SetFsmId 全部无效，只能断电重启"
        elif not st.get("bridge_alive"):
            st["hint"] = "相机/雷达离线：请启动【时迁主控台 → 传感器桥】(5011)。没有雷达会拒绝移动"
        else:
            st["hint"] = ""
        # 低电量明确警告（起身/行走都吃电）
        soc_now = self._soc()
        if soc_now is not None and soc_now < 25:
            warn = f"⚠ 电量仅 {soc_now}%：起身/行走可能掉电保护，建议充电到 30%+"
            st["hint"] = (warn + " | " + st["hint"]) if st.get("hint") else warn
        st["knee_tau"] = round(low["knee_tau"], 1) if (low and low.get("knee_tau") is not None) else None
        return st

    # ------------------------------------------------------------ 控制循环
    def _control_loop(self):
        last_move_cmd = 0.0
        while not self._stop.is_set():
            time.sleep(0.05)  # 20Hz
            gate = self.gate
            low = self._snap_low()
            tilt = low["tilt"] if low else 0.0
            front = self.guard.front() if (self.guard and self.guard_on) else None
            healthy = bool(self.guard and self.guard_on and self.guard.healthy())

            ok, why = gate.can_move(
                guard=self.guard, guard_healthy=healthy, front_m=front,
                soc=self._soc(), tilt_deg=tilt, fsm=self.fsm, walk_fsms=WALK_FSMS)

            # 目标速度（未解锁 / 心跳丢失 => 全 0）
            if not ok:
                vx = vy = wz = 0.0
                if self.moving:
                    self.log(f"自动停车：{why}")
            else:
                k = self.keys
                boost = 1.5 if k.get("shift") else 1.0
                vx = ((1 if k["w"] else 0) - (1 if k["s"] else 0)) * 0.15 * boost
                vy = ((1 if k["d"] else 0) - (1 if k["a"] else 0)) * 0.10 * boost
                wz = ((1 if k["e"] else 0) - (1 if k["q"] else 0)) * 0.30 * boost
                vx, vy, wz = gate.clamp_velocity(vx, vy, wz)
                # 转身时前方桌子贴脸会误拦，改用全向最小半径
                if abs(wz) > 0.01 and vx == 0 and vy == 0:
                    r = self.guard.min_radius() if self.guard else 99.0
                    if r < 0.42:
                        vx = vy = wz = 0.0
                        self.log(f"转身空间不足（全向半径 {r:.2f}m）")

            want_move = (abs(vx) + abs(vy) + abs(wz)) > 1e-4
            try:
                if want_move:
                    self.loco.Move(vx, vy, wz, continous_move=True)
                    self.sent_cmds += 1
                    self.last_move_t = time.time()
                    self.moving = True
                elif self.moving:
                    self.loco.StopMove()
                    self.sent_cmds += 1
                    self.moving = False
                    self.log("StopMove（未发 Damp）")
            except Exception as e:
                self.moving = False
                self.log(f"下发失败：{type(e).__name__}: {e}")
                gate.estop(True)
            last_move_cmd = time.time()

    def shutdown(self):
        self._stop.set()
        self.gate.arm(False)
        try:
            if self.loco and self.moving:
                self.loco.StopMove()
        except Exception:
            pass
        if self.guard:
            self.guard.stop()

    # ------------------------------------------------------------ FSM 工具
    STANDING = (4, 200, 500, 501, 706, 801)
    DEADLOCK = (702,)          # 702 是终态锁，任何 SetFsmId 都不响应，只能断电
    SQUATTING = (1, 2, 3)      # 阻尼/蹲/坐：可由 StandUp(4) 起

    def _fsm_now(self):
        """立即读 FSM（不走缓存），用于确认每一步切换。"""
        try:
            code, f = self.loco.GetFsmId()
            if code == 0:
                self.fsm = f
                return f
        except Exception:
            pass
        return None

    def _set_fsm(self, target: int, wait: float = 3.0) -> tuple:
        """发 SetFsmId 并轮询确认 FSM 真的到了 target。返回 (ok, 说明)。
        官方 bringup 链路要求每步都验证，绝不盲目往下发。"""
        try:
            rc = self.loco.SetFsmId(int(target))
        except Exception as e:
            return False, f"SetFsmId({target}) 异常 {type(e).__name__}: {e}"
        if rc != 0:
            return False, f"SetFsmId({target}) 被拒绝 code={rc}"
        t0 = time.time()
        while time.time() - t0 < wait:
            time.sleep(0.25)
            f = self._fsm_now()
            if f == target:
                return True, f"FSM {target}"
            if f in self.DEADLOCK:
                return False, "机器人卡在 702 终态锁：只能断电重启"
        return False, f"SetFsmId({target}) 已发但 FSM 未变（现为 {self._fsm_now()}），固件未执行"

    def _bringup_to_walk(self) -> tuple:
        """从任意非站立态走到可发速度的站立态。

        ★★ 实测链路（2026-12-11 真机验证，吊架状态）★★
            0/其它 --Damp(1)--> 1 --StandUp(4)--> 4 --Start(200)--> 200 [--Walk(501)--> 501]

        **关键：4 → 500 走不通，必须走 4 → 200。**
        12-10 那次卡在 4→500 以为是电量问题，其实是固件不接受这条跳转。
        4→200 一步到位：pitch −0.8°、膝力矩 27.8 N·m（完全站直承重）。

        为什么 200 就够
        ---------------
        FSM=200（Start/balance）下 `SetVelocity` 返回 rc=0，可以发速度。
        501 上不去不影响走 —— 200 本身就是站立平衡态。
        """
        cur = self._fsm_now()
        if cur in self.DEADLOCK:
            return False, "FSM=702 终态锁，拒绝任何切换（需断电重启）"
        if cur in (501, 801):
            return True, f"已在走跑态（FSM={cur}），可直接用 WASD"
        if cur == 200:
            # 已站直可走。再试一次 501，上去更好，上不去也不影响
            ok, m = self._set_fsm(501, 2.0)
            if ok:
                return True, "走跑模式就绪（FSM=501），可用 WASD"
            return True, "站立就绪（FSM=200，可发速度；501 本机不响应，不影响走）"
        if cur == 500:
            ok, m = self._set_fsm(200, 3.0)
            if not ok:
                return True, f"已在 FSM=500；200 未达成（{m}），可试直接发速度"
            return True, "站立就绪（FSM=200），可用 WASD"
        if cur in (4, 706):
            # ★ 4 是深蹲锁定态：不能跳 500，只能走 200
            ok, m = self._set_fsm(200, 4.0)
            if not ok:
                return False, f"从蹲姿起立失败：{m}"
            ok, m = self._set_fsm(501, 2.0)
            if ok:
                return True, "走跑模式就绪（FSM=501），可用 WASD"
            return True, "站立就绪（FSM=200，可发速度）"
        else:
            # 0(零力矩) / 1(阻尼) / 2(蹲) / 3(坐) / 其它：先到阻尼，再 StandUp
            if cur != 1:
                # ★ 铁律：绝不Damp一个"站立承重"的机器人（会直接拍地上）。
                # 判据=姿态直立 AND 膝力矩承重(>5N·m)。
                # 吊架场景：机身也直立，但膝力矩≈0.4（腿悬空不承重）→ 放行。
                low = self._snap_low()
                knee = low.get("knee_tau") if low else None
                upright = bool(low and self.gate.upright(low["acc"]) and low["tilt"] < 15)
                if upright and knee is not None and knee >= 5.0:
                    return False, (f"机器人直立且腿承重（膝力矩 {knee:.1f}N·m）：拒绝 Damp，"
                                   "否则会拍倒。请上吊架或先躺下/坐稳")
                if upright and knee is None:
                    return False, "无法读膝力矩，保守起见拒绝 Damp（避免放倒）"
                if upright and (knee is not None and knee < 5.0):
                    self.log(f"吊架/悬空场景：膝力矩 {knee:.1f}N·m，允许进阻尼")
                ok, m = self._set_fsm(1, 2.0)
                if not ok:
                    return False, f"进阻尼失败：{m}（{cur}→1）"
            ok, m = self._set_fsm(4, 8.0)   # StandUp 需要几秒
            if not ok:
                return False, f"起身失败：{m}（1→4）。确认机器人吊着/蹲姿、周围无人"
            # ★★ 这里是 200，不是 500。4→500 本机固件不接受。
            ok, m = self._set_fsm(200, 4.0)
            if not ok:
                return False, f"进站立态失败：{m}（4→200）"
        # 已到 200，再试 501（成功更好，失败不影响）
        ok, m = self._set_fsm(501, 2.0)
        if ok:
            return True, "走跑模式就绪（FSM=501），可用 WASD"
        return True, "站立就绪（FSM=200，可发速度；501 本机不响应，不影响走）"

    # ------------------------------------------------------------ 模式动作
    def do_mode(self, mode: str, confirm: bool = False) -> tuple:
        """返回 (ok, 说明)。所有危险动作都要 confirm=True（前端二次确认）。"""
        gate = self.gate
        low = self._snap_low()
        pitch = low["pitch"] if low else 0.0
        acc = low["acc"] if low else (0, 0, 9.8)
        upright = gate.upright(acc)
        soc = self._soc()

        # 模式切换不要求雷达，避障只对"移动"生效；这里只读一次当前 FSM
        cur_fsm = self._fsm_now()

        try:
            if mode == "ai":
                # 运控层：确保官方运控（腿有平衡）
                name = self.mode_name
                if name == "ai":
                    return True, "运控已是 ai 模式"
                for _ in range(5):
                    self.msc.SelectMode("ai")
                    time.sleep(0.8)
                    code, res = self.msc.CheckMode()
                    name = (res or {}).get("name", "") if code == 0 else ""
                    if name == "ai":
                        self.log("已切到 ai 运控模式")
                        return True, "已切到 AI 运控模式（腿由机器人自己平衡）"
                return False, "切不回 ai：重启机器人（开机默认 ai）"

            if mode in ("damp", "zero"):
                if not gate.is_armed():
                    return False, "请先【解锁控制】"
                if not confirm:
                    return False, "危险操作：需要再次确认"
                okz, why = gate.can_damp_or_zero(upright, knee_tau=low.get("knee_tau") if low else None)
                if not okz:
                    return False, why
                self.loco.StopMove()
                self.moving = False
                target = 1 if mode == "damp" else 0
                ok, m = self._set_fsm(target, 2.5)
                if not ok:
                    return False, f"切换失败：{m}"
                self.log(f"已进入 FSM {target}（姿态已确认非直立）")
                return True, f"已进入{'阻尼(1)' if mode=='damp' else '零力矩(0)'}模式"

            if mode == "stand_ready":
                # 准备状态：走到 500 平衡站立。从 0/1 等态必须走完整链路，不能跳。
                if not gate.is_armed():
                    return False, "请先【解锁控制】"
                if cur_fsm in self.DEADLOCK:
                    return False, "FSM=702 终态锁，需断电重启"
                if cur_fsm in (500, 501, 801, 200):
                    return True, f"已在准备/走跑态（FSM={cur_fsm}）"
                self.loco.StopMove()
                self.moving = False
                ok, m = self._bringup_to_walk()
                # 到 501 也算准备好了（501 本身就是站立走跑）
                if ok:
                    self.log(f"准备状态完成：{m}")
                    return True, "准备状态就绪：" + m
                return False, "进入准备态失败：" + m

            if mode == "walk":
                if not gate.is_armed():
                    return False, "请先【解锁控制】"
                ok, m = self._bringup_to_walk()
                self.log(f"走跑准备：{m}")
                if not ok:
                    return False, m
                return True, m

            if mode == "standup":
                if not gate.is_armed():
                    return False, "请先【解锁控制】"
                if not confirm:
                    return False, "起身属于运动，需要再次确认"
                oks, why = gate.can_stand(upright, pitch, acc)
                if not oks:
                    return False, why
                self.loco.StopMove()
                self.moving = False
                kind = "lie" if gate.lying(pitch, acc) else "squat"
                ok, _ = self._set_fsm(1, 2.0)   # Damp
                if not ok:
                    return False, "起身前阻尼失败，已停止"
                target = 702 if kind == "lie" else 706
                rc = self.loco.SetFsmId(target)
                if rc != 0:
                    return False, f"起身指令被拒绝 code={rc}（{target}）"
                self.log(f"起身 {kind}：已发 FSM {target}，发完即停，不再补指令")
                return True, f"起身中（{'仰躺→站 702' if kind=='lie' else '蹲→站 706'}），请扶稳看住"

            if mode == "sit":
                if not gate.is_armed():
                    return False, "请先【解锁控制】"
                if not confirm:
                    return False, "坐下属于运动，需要再次确认"
                self.loco.StopMove()
                self.moving = False
                ok, m = self._set_fsm(3, 3.0)
                if not ok:
                    return False, f"坐下失败：{m}"
                return True, "已坐下（FSM=3）"

            if mode == "release":
                # 释放运控进调试模式（低层用，普通用户别点）
                if not confirm:
                    return False, "需要再次确认"
                self.msc.ReleaseMode()
                return True, "已释放运控（调试模式）—— 只能吊架用"

            return False, f"未知模式 {mode}"
        except Exception as e:
            self.log(f"模式 {mode} 失败：{type(e).__name__}: {e}")
            return False, f"失败：{type(e).__name__}: {e}"


CTL = Controller()


# ---------------------------------------------------------------- HTTP
class Handler(BaseHTTPRequestHandler):
    server_version = "G1Gamepad/1.0"

    def log_message(self, *a):
        return

    def _json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def _body(self):
        try:
            n = int(self.headers.get("Content-Length") or 0)
            raw = self.rfile.read(n) if n else b"{}"
            return json.loads(raw.decode("utf-8") or "{}")
        except Exception:
            return {}

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET,POST")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()

    def do_GET(self):
        path = self.path.split("?")[0]
        if path in ("/", "/index.html"):
            with open(os.path.join(WEB_DIR, "index.html"), "rb") as f:
                data = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        if path == "/state":
            return self._json(CTL.snapshot())
        if path == "/frame.jpg":
            try:
                with urllib.request.urlopen(BRIDGE + "/video/frame.jpg", timeout=3) as r:
                    data = r.read()
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            except Exception:
                self._json({"ok": False, "msg": "相机无画面"}, 404)
            return
        return self._json({"ok": False, "msg": "not found"}, 404)

    def do_POST(self):
        path = self.path.split("?")[0]
        body = self._body()
        if path == "/heartbeat":
            CTL.gate.beat()
            if isinstance(body.get("keys"), dict):
                for k in CTL.keys:
                    CTL.keys[k] = bool(body["keys"].get(k, False))
            return self._json({"ok": True, "armed": CTL.gate.is_armed()})
        if path == "/arm":
            on = bool(body.get("on"))
            CTL.gate.arm(on)
            CTL.log("已解锁控制" if on else "已上锁（并停车）")
            if not on:
                try:
                    if CTL.loco:
                        CTL.loco.StopMove()
                    CTL.moving = False
                except Exception:
                    pass
            return self._json({"ok": True, "armed": on})
        if path == "/estop":
            CTL.gate.estop(True)
            try:
                if CTL.loco and CTL.moving:
                    CTL.loco.StopMove()
                CTL.moving = False
            except Exception:
                pass
            CTL.log("⛔ 急停（软件锁存）")
            return self._json({"ok": True})
        if path == "/reset_estop":
            CTL.gate.reset_estop()
            CTL.log("解除急停")
            return self._json({"ok": True})
        if path == "/mode":
            mode = str(body.get("mode", ""))
            confirm = bool(body.get("confirm", False))
            ok, msg = CTL.do_mode(mode, confirm)
            return self._json({"ok": ok, "msg": msg}, 200 if ok else 409)
        if path == "/clear_log":
            CTL.logs.clear()
            return self._json({"ok": True})
        return self._json({"ok": False, "msg": "not found"}, 404)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--host", default="127.0.0.1")
    args = ap.parse_args()
    print("=" * 72, flush=True)
    print("G1 游戏控制台 —— 后端", flush=True)
    print("=" * 72, flush=True)
    print("连接机器人（直连 DDS domain=0）...", flush=True)
    try:
        CTL.connect()
    except Exception as e:
        print(f"连接失败：{type(e).__name__}: {e}", flush=True)
        print("请确认：网线 / 机器人上电 / 网卡 192.168.123.x", flush=True)
        return
    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    url = f"http://{args.host}:{args.port}/"
    print(f"\n控制台已就绪：{url}", flush=True)
    print("浏览器打开就是手柄。默认【上锁】，先点【解锁控制】。", flush=True)
    print("提示：相机/雷达来自时迁桥 5011 —— 请先启动【时迁主控台 + 传感器桥】。", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        CTL.shutdown()
        srv.server_close()


if __name__ == "__main__":
    main()
