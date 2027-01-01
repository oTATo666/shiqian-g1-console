# -*- coding: utf-8 -*-
"""
G1 站立原地手部舞蹈引擎（纯标准库，无 numpy 依赖）。

安全不变量（严格执行）：
  1) 仅驱动双臂关节 15..28（ARM_ONLY_JOINTS）；
  2) 腰部关节 12..14（WAIST_JOINTS）每拍强制锁定为起始站立角 q0[j]，身体绝不扭腰/俯仰；
  3) 腿部关节 0..11 绝不写入，绝不调用 LocoClient.Move / SetVelocity / Damp / SetFsmId；
  4) 起动前检查：lowstate 新鲜度 <1.0s、加速度计直立、倾角 <=12°、若可读到 FSM 则不得在 {0,1,2,3}；
  5) 运行中保护：倾角 >15° 或 lowstate 断流 >0.5s 立即中止并平滑降权交还上半身；
  6) 正常结束时平滑回到 q0，再将 arm_sdk 权重从 1.0 渐变到 0.0。
"""
from __future__ import annotations

import math
import threading
import time

NUM_JOINTS = 29
WAIST_JOINTS = (12, 13, 14)
ARM_ONLY_JOINTS = tuple(range(15, 29))
UPPER_JOINTS = tuple(range(12, 29))
WEIGHT_JOINT = 29
ARM_DT = 0.01          # 100 Hz
GENTLE_KP = 35.0
GENTLE_KD = 1.5
START_MAX_TILT_DEG = 12.0
RUN_MAX_TILT_DEG = 15.0
LOWSTATE_START_MAX_AGE = 1.0
LOWSTATE_RUN_MAX_AGE = 0.5
INVALID_STANDING_FSMS = (0, 1, 2, 3)

# 官方 g1_29dof.urdf 关节限位
Q_MIN = (
    -2.53, -0.52, -2.27, -0.09, -0.87, -0.26,
    -2.53, -2.97, -2.27, -0.09, -0.87, -0.26,
    -2.62, -0.52, -1.92,
    -3.09, -1.59, -2.62, -1.05, -1.92, -1.92, -1.92,
    -3.09, -2.25, -2.62, -1.05, -1.92, -1.92, -1.92,
)
Q_MAX = (
    2.88, 2.97, 2.27, 2.36, 0.52, 0.26,
    2.88, 0.52, 2.27, 2.36, 0.52, 0.26,
    2.62, 0.52, 1.92,
    2.67, 1.90, 2.62, 2.09, 1.92, 1.92, 1.92,
    2.67, 1.90, 2.62, 2.09, 1.92, 1.92, 1.92,
)

# 保守增量限幅（来自 motion_bridge.py）
LOCAL_JOINT_LIMITS = {
    12: 0.0, 13: 0.0, 14: 0.0,   # 腰部强制 0 增量
    15: 2.00, 16: 0.75, 17: 0.55, 18: 0.85, 19: 1.00, 20: 0.80, 21: 0.80,
    22: 2.00, 23: 0.75, 24: 0.55, 25: 0.85, 26: 1.00, 27: 0.80, 28: 0.80,
}


def _smooth_cos(alpha: float) -> float:
    a = max(0.0, min(1.0, float(alpha)))
    return 0.5 * (1.0 - math.cos(math.pi * a))


def _clamp(val: float, lo: float, hi: float) -> float:
    if val < lo:
        return lo
    if val > hi:
        return hi
    return val


def _arm_delta(side: str, up=0.0, out=0.0, inward=0.0, elbow=0.0, wr=0.0, wp=0.0, wy=0.0) -> dict:
    up_v = -abs(float(up))
    out_v = abs(float(out))
    in_v = abs(float(inward))
    if side == "L":
        return {15: up_v, 16: out_v, 17: -in_v, 18: elbow, 19: wr, 20: wp, 21: wy}
    return {22: up_v, 23: -out_v, 24: in_v, 25: elbow, 26: wr, 27: wp, 28: wy}


def _both_delta(**kw) -> dict:
    d = _arm_delta("L", **kw)
    d.update(_arm_delta("R", **kw))
    return d


def build_gesture_sequence() -> list:
    """5 组轻柔站立唱歌专用手部舞蹈动作（纯双臂，零腰部动作）。"""
    left_lead = _arm_delta("L", up=0.72, out=0.22, elbow=-0.42, wr=0.08)
    left_lead.update(_arm_delta("R", up=0.35, out=0.14, elbow=-0.20))

    right_lead = _arm_delta("R", up=0.72, out=0.22, elbow=-0.42, wr=-0.08)
    right_lead.update(_arm_delta("L", up=0.35, out=0.14, elbow=-0.20))

    return [
        # 1) 右手温柔挥手致意
        ("右手挥手", [
            (1.1, _arm_delta("R", up=0.88, out=0.16, elbow=-0.40, wy=0.08), 2.2,
             {24: (0.20, 2.0, 0.0), 26: (0.14, 2.5, 0.0)}),
        ]),
        # 2) 双臂温和展开歌唱律动
        ("双臂展开", [
            (1.2, _both_delta(up=0.62, out=0.34, elbow=-0.30), 2.4,
             {15: (0.08, 2.0, 0.0), 22: (0.08, 2.0, 180.0), 16: (0.07, 1.5, 0.0), 23: (-0.07, 1.5, 0.0)}),
        ]),
        # 3) 右手轻抚胸口
        ("抚胸致谢", [
            (1.1, _arm_delta("R", up=0.58, out=0.05, inward=0.28, elbow=-0.40, wr=-0.16), 2.0,
             {22: (0.05, 1.0, 0.0)}),
        ]),
        # 4) 左右手交替打拍
        ("交替打拍", [
            (0.85, left_lead, 0.9, {18: (0.08, 1.0, 0.0)}),
            (0.85, right_lead, 0.9, {25: (0.08, 1.0, 0.0)}),
            (0.85, left_lead, 0.9, {18: (0.08, 1.0, 0.0)}),
            (0.85, right_lead, 0.9, {25: (0.08, 1.0, 0.0)}),
        ]),
        # 5) 双手轻聚再舒展
        ("轻聚舒展", [
            (1.0, _both_delta(up=0.72, out=0.08, inward=0.28, elbow=-0.38, wp=-0.18), 0.9, None),
            (1.0, _both_delta(up=0.68, out=0.40, elbow=-0.30, wp=0.08), 1.4,
             {19: (0.10, 1.5, 0.0), 26: (-0.10, 1.5, 180.0)}),
        ]),
    ]


def build_pose(q0: list[float], delta: dict) -> list[float]:
    """根据起始站立角 q0 生成目标角，严格锁定腰部与腿部为 q0。"""
    q = list(q0)
    for j in WAIST_JOINTS:
        q[j] = q0[j]
    for j, d in (delta or {}).items():
        if j not in ARM_ONLY_JOINTS:
            continue
        lim = LOCAL_JOINT_LIMITS.get(j, 0.0)
        dd = _clamp(float(d), -lim, lim)
        q[j] = _clamp(q0[j] + dd, Q_MIN[j], Q_MAX[j])
    return q


def evaluate_tilt_deg(lowstate_msg) -> float:
    rpy = lowstate_msg.imu_state.rpy
    return max(abs(math.degrees(float(rpy[0]))), abs(math.degrees(float(rpy[1]))))


def is_upright_accel(lowstate_msg) -> bool:
    try:
        acc = lowstate_msg.imu_state.accelerometer
        ax, ay, az = abs(float(acc[0])), abs(float(acc[1])), abs(float(acc[2]))
        if ax + ay + az < 0.5:
            return True  # 全零/无加速度数据时不误判，由倾角检查兜底
        return az > max(ax, ay)
    except Exception:
        return True


def preflight_standing_check(get_lowstate, get_fsm_id=None):
    """返回 (ok: bool, reason: str, lowstate_msg_or_none)。"""
    msg, age = get_lowstate()
    if msg is None or age is None or age >= LOWSTATE_START_MAX_AGE:
        return False, "lowstate 未就绪或已超时", None
    if not is_upright_accel(msg):
        return False, "加速度计显示机身非直立", None
    tilt = evaluate_tilt_deg(msg)
    if tilt > START_MAX_TILT_DEG:
        return False, f"机身倾角过大 ({tilt:.1f}° > {START_MAX_TILT_DEG:.1f}°)", None
    if get_fsm_id is not None:
        try:
            fsm = get_fsm_id()
            if fsm is not None and int(fsm) in INVALID_STANDING_FSMS:
                return False, f"当前 FSM={fsm} 非站立平衡态", None
        except Exception:
            pass
    return True, "ok", msg


class ArmDanceWorker:
    """后台站立手部舞蹈线程，可安全调用 stop() 并等待平滑归位。"""

    def __init__(self, get_lowstate, duration_sec: float, log_fn=print, get_fsm_id=None, pub=None):
        self._get_lowstate = get_lowstate
        self._duration_sec = max(2.0, float(duration_sec))
        self._log = log_fn
        self._get_fsm_id = get_fsm_id
        self._pub_override = pub
        self._stop_evt = threading.Event()
        self._thread = None
        self.skipped_reason = ""

    def start(self) -> bool:
        ok, why, ls0 = preflight_standing_check(self._get_lowstate, self._get_fsm_id)
        if not ok:
            self.skipped_reason = why
            self._log(f"[arm] 跳过手部舞蹈（仅播放歌曲）：{why}")
            return False
        q0 = [float(ls0.motor_state[i].q) for i in range(NUM_JOINTS)]
        self._stop_evt.clear()
        self._thread = threading.Thread(
            target=self._run, args=(q0,), name="arm-dance", daemon=True
        )
        self._thread.start()
        return True

    def stop(self, timeout: float = 4.5) -> None:
        self._stop_evt.set()
        t = self._thread
        if t is not None and t.is_alive() and t is not threading.current_thread():
            t.join(timeout=timeout)

    def _run(self, q0: list[float]) -> None:
        from unitree_sdk2py.core.channel import ChannelPublisher
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
        from unitree_sdk2py.utils.crc import CRC

        pub = self._pub_override
        if pub is None:
            pub = ChannelPublisher("rt/arm_sdk", LowCmd_)
            pub.Init()
        crc = CRC()
        cmd = unitree_hg_msg_dds__LowCmd_()
        cur_q = list(q0)
        weight_now = 0.0
        end_at = time.monotonic() + self._duration_sec
        gestures = build_gesture_sequence()

        def check_ok():
            if self._stop_evt.is_set():
                return False, "收到停止"
            msg, age = self._get_lowstate()
            if msg is None or age is None or age > LOWSTATE_RUN_MAX_AGE:
                return False, "lowstate 断流"
            tilt = evaluate_tilt_deg(msg)
            if tilt > RUN_MAX_TILT_DEG:
                return False, f"倾角超限 {tilt:.1f}°"
            return True, ""

        def send(q_tgt: list[float], weight: float) -> None:
            nonlocal weight_now
            w = _clamp(weight, 0.0, 1.0)
            weight_now = w
            # 仅写入 UPPER_JOINTS（腰 12..14 死锁为 q0；腿 0..11 绝不触碰）
            for j in WAIST_JOINTS:
                cmd.motor_cmd[j].tau = 0.0
                cmd.motor_cmd[j].q = _clamp(q0[j], Q_MIN[j], Q_MAX[j])
                cmd.motor_cmd[j].dq = 0.0
                cmd.motor_cmd[j].kp = GENTLE_KP
                cmd.motor_cmd[j].kd = GENTLE_KD
            for j in ARM_ONLY_JOINTS:
                cmd.motor_cmd[j].tau = 0.0
                cmd.motor_cmd[j].q = _clamp(q_tgt[j], Q_MIN[j], Q_MAX[j])
                cmd.motor_cmd[j].dq = 0.0
                cmd.motor_cmd[j].kp = GENTLE_KP
                cmd.motor_cmd[j].kd = GENTLE_KD
            cmd.motor_cmd[WEIGHT_JOINT].q = w
            cmd.crc = crc.Crc(cmd)
            pub.Write(cmd)

        def run_phase(dur_s: float, fn, allow_stop_break: bool = True) -> None:
            steps = max(1, int(round(dur_s / ARM_DT)))
            period = float(dur_s) / steps
            t0 = time.perf_counter()
            for k in range(steps):
                if allow_stop_break:
                    ok, why = check_ok()
                    if not ok:
                        raise RuntimeError(why)
                q_t, w_t = fn((k + 1) / float(steps))
                send(q_t, w_t)
                next_t = t0 + (k + 1) * period
                while True:
                    rem = next_t - time.perf_counter()
                    if rem <= 0.0005:
                        break
                    if rem > 0.002:
                        time.sleep(rem - 0.0015)

        aborted_hard = False
        try:
            self._log(f"[arm] 手部舞蹈启动（仅双臂 15~28，腰部锁定，计划 {self._duration_sec:.1f}s）")
            # 1) 平滑接管权重 0 -> 1
            run_phase(1.0, lambda a: (q0, _smooth_cos(a)))

            # 2) 循环手部动作直至歌曲结束或停止
            idx = 0
            while time.monotonic() < end_at and not self._stop_evt.is_set():
                _label, steps = gestures[idx % len(gestures)]
                idx += 1
                for move_sec, delta, hold_sec, osc in steps:
                    if time.monotonic() >= end_at or self._stop_evt.is_set():
                        break
                    qt = build_pose(q0, delta)
                    src_q = list(cur_q)

                    def move_to(a, src_q=src_q, qt=qt):
                        s = _smooth_cos(a)
                        for j in ARM_ONLY_JOINTS:
                            cur_q[j] = src_q[j] * (1.0 - s) + qt[j] * s
                        for j in WAIST_JOINTS:
                            cur_q[j] = q0[j]
                        return cur_q, 1.0

                    run_phase(move_sec, move_to)

                    eff_hold = min(hold_sec, max(0.0, end_at - time.monotonic()))
                    if eff_hold > 0.05:
                        def hold_fn(a, qt=qt, osc=osc):
                            for j in ARM_ONLY_JOINTS:
                                v = qt[j]
                                if osc and j in osc:
                                    amp, cycles, ph_deg = osc[j]
                                    v = _clamp(
                                        v + amp * math.sin(2.0 * math.pi * cycles * a + math.radians(ph_deg)),
                                        Q_MIN[j],
                                        Q_MAX[j],
                                    )
                                cur_q[j] = v
                            for j in WAIST_JOINTS:
                                cur_q[j] = q0[j]
                            return cur_q, 1.0

                        run_phase(eff_hold, hold_fn)
        except Exception as e:
            msg = str(e)
            if "收到停止" not in msg:
                aborted_hard = True
                self._log(f"[arm] 安全中止（{msg}），立即平滑降权交还")
            else:
                self._log("[arm] 收到停止，平滑归位")
        finally:
            try:
                if not aborted_hard:
                    end_q = list(cur_q)
                    ret_steps = max(1, int(round(1.2 / ARM_DT)))
                    for k in range(ret_steps):
                        s = _smooth_cos((k + 1) / float(ret_steps))
                        for j in ARM_ONLY_JOINTS:
                            cur_q[j] = end_q[j] * (1.0 - s) + q0[j] * s
                        for j in WAIST_JOINTS:
                            cur_q[j] = q0[j]
                        send(cur_q, 1.0)
                        time.sleep(ARM_DT)
                # 无论正常/中止，务必将权重降到 0.0 交还机器人固件
                rel_steps = max(1, int(round(1.0 / ARM_DT)))
                w0 = weight_now
                for k in range(rel_steps):
                    w = w0 * (1.0 - _smooth_cos((k + 1) / float(rel_steps)))
                    send(cur_q, w)
                    time.sleep(ARM_DT)
                send(q0, 0.0)
                self._log("[arm] 手部舞蹈已结束并释放 arm_sdk 权重")
            except Exception as e:
                self._log(f"[arm] 释放权重时异常：{e}")
