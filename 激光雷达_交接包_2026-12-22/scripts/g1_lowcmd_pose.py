# -*- coding: utf-8 -*-
"""通过 rt/lowcmd 接管双腿，把它摆成标准蹲姿（为 Squat2StandUp 706 做准备）。

为什么需要这个
--------------
2026-12-10 实测：702(Lie2StandUp) 执行完躯干抬起后，**FSM 卡死在 702**，
之后任何 SetFsmId(0/1/3/4/200/500/501/702/706/801)、SwitchToUserCtrl、
SelectMode("ai") 全部返回 code=0 但 FSM 纹丝不动，关节角也一动不动。
同时 `rt/lowcmd` 仍以 ~988 Hz 在发，但 **kp=0 / tau=0，只有 kd（阻尼）**。
→ 固件在 702 终态下退化成"只输出阻尼"，不再响应任何状态机命令。

结论：想把它从这个姿态弄出来，只能**在这条已经打开的 lowcmd 上接管**，
用 kp 主动把腿控到目标角度。绕开 FSM。

安全前提（缺一不可）
--------------------
1. **必须吊着**。接管瞬间腿会按 kp 追目标角，地面支撑会打架。
2. **缓启动**：kp 从 0 线性升到目标，8 秒内到位，避免猛甩。
3. **限幅**：每帧目标相对上一帧的变化有上限；总目标限制在生理范围内。
4. **随时可退**：Ctrl+C 后 kp 线性降回 0，交还固件原来的纯阻尼状态。
5. 全程打印实际关节角，肉眼核对是否在跟着走。

目标姿态（Squat2StandUp 的起点）
-------------------------------
  髋俯仰 HIP_P  -0.60 rad（约 -34°，屈髋）
  髋侧摆 HIP_Y   0.00（并拢，消除当前 -0.8/-1.08 的外撇）
  髋旋转 HIP_R   0.00
  膝   KNEE     +1.00 rad（约 +57°，蹲）
  踝   ANK_P    -0.40 rad（脚掌压平）
  髋滚转 HIP_R 保持 0

用法:
    python scripts/g1_lowcmd_pose.py --dry                  # 只打印计划，不发
    python scripts/g1_lowcmd_pose.py --hold 10              # 摆好保持 10s 再交还
    python scripts/g1_lowcmd_pose.py --target squat --hold 10
    python scripts/g1_lowcmd_pose.py --target zero --hold 5 # 所有腿关节回 0（吊着伸直）
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from unitree_sdk2py.core.channel import (  # noqa: E402
    ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber,
)
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_  # noqa: E402
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_  # noqa: E402

# 关节顺序（G1 29dof）
L_HIP_P, L_HIP_R, L_HIP_Y, L_KNEE, L_ANK_P, L_ANK_R = 0, 1, 2, 3, 4, 5
R_HIP_P, R_HIP_R, R_HIP_Y, R_KNEE, R_ANK_P, R_ANK_R = 6, 7, 8, 9, 10, 11
LEG = list(range(12))
NAMES = ["L_HIP_P", "L_HIP_R", "L_HIP_Y", "L_KNEE", "L_ANK_P", "L_ANK_R",
         "R_HIP_P", "R_HIP_R", "R_HIP_Y", "R_KNEE", "R_ANK_P", "R_ANK_R"]

# 目标姿态：标准蹲姿
TARGET_SQUAT = {
    L_HIP_P: -0.60, L_HIP_R: 0.00, L_HIP_Y: 0.00, L_KNEE: +1.00,
    L_ANK_P: -0.40, L_ANK_R: 0.00,
    R_HIP_P: -0.60, R_HIP_R: 0.00, R_HIP_Y: 0.00, R_KNEE: +1.00,
    R_ANK_P: -0.40, R_ANK_R: 0.00,
}
# 全部归零（吊着、腿伸直）
TARGET_ZERO = {i: 0.0 for i in LEG}

# 各关节 kp（位置刚度）。腿要能扛住自重，但不要太大以免猛冲
KP = {L_HIP_P: 80.0, L_HIP_R: 60.0, L_HIP_Y: 60.0, L_KNEE: 120.0,
      L_ANK_P: 40.0, L_ANK_R: 40.0,
      R_HIP_P: 80.0, R_HIP_R: 60.0, R_HIP_Y: 60.0, R_KNEE: 120.0,
      R_ANK_P: 40.0, R_ANK_R: 40.0}
KD = {L_HIP_P: 3.0, L_HIP_R: 2.0, L_HIP_Y: 2.0, L_KNEE: 4.0,
      L_ANK_P: 1.5, L_ANK_R: 1.5,
      R_HIP_P: 3.0, R_HIP_R: 2.0, R_HIP_Y: 2.0, R_KNEE: 4.0,
      R_ANK_P: 1.5, R_ANK_R: 1.5}

# 生理范围限幅（rad），超出就夹住，绝不发疯
LIMIT = {L_HIP_P: (-1.6, 0.9), L_HIP_R: (-0.6, 0.6), L_HIP_Y: (-0.9, 0.9),
         L_KNEE: (-0.2, 2.7), L_ANK_P: (-0.9, 0.6), L_ANK_R: (-0.4, 0.4),
         R_HIP_P: (-1.6, 0.9), R_HIP_R: (-0.6, 0.6), R_HIP_Y: (-0.9, 0.9),
         R_KNEE: (-0.2, 2.7), R_ANK_P: (-0.9, 0.6), R_ANK_R: (-0.4, 0.4)}

STA = {"m": None}


def on_state(m):
    STA["m"] = m


def read_q():
    m = STA["m"]
    if m is None:
        return None
    return np.array([float(np.atleast_1d(m.motor_state[i].q)[0]) for i in LEG])


def read_tau():
    m = STA["m"]
    return np.array([float(np.atleast_1d(m.motor_state[i].tau_est)[0]) for i in LEG])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--target", default="squat", choices=["squat", "zero"])
    ap.add_argument("--ramp", type=float, default=8.0, help="kp 从 0 升到目标的秒数")
    ap.add_argument("--transit", type=float, default=6.0, help="姿态过渡秒数")
    ap.add_argument("--hold", type=float, default=8.0, help="到位后保持秒数")
    ap.add_argument("--release", type=float, default=5.0, help="kp 降回 0 的秒数")
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args()

    tgt = TARGET_SQUAT if args.target == "squat" else TARGET_ZERO

    ChannelFactoryInitialize(0)
    ChannelSubscriber("rt/lowstate", LowState_).Init(on_state, 10)
    t0 = time.time()
    while time.time() - t0 < 5.0 and STA["m"] is None:
        time.sleep(0.05)
    if STA["m"] is None:
        sys.exit("没收到 rt/lowstate")

    q0 = read_q()
    print("=" * 96)
    print(f"目标姿态：{args.target}")
    print("=" * 96)
    print(f"{'关节':>9}{'当前q':>9}{'目标q':>9}{'差':>9}{'kp':>7}{'kd':>6}{'限幅':>16}")
    for k, i in enumerate(LEG):
        lo, hi = LIMIT[i]
        print(f"{NAMES[k]:>9}{q0[k]:>+9.3f}{tgt[i]:>+9.3f}{tgt[i]-q0[k]:>+9.3f}"
              f"{KP[i]:>7.1f}{KD[i]:>6.1f}   [{lo:+.2f},{hi:+.2f}]")
    print()
    print(f"流程：kp 缓升 {args.ramp:.0f}s → 姿态过渡 {args.transit:.0f}s → "
          f"保持 {args.hold:.0f}s → kp 缓降 {args.release:.0f}s")

    if args.dry:
        print("\n[dry] 不发送")
        return

    print()
    print("⚠ 必须吊着！开始后腿会主动追目标角。Ctrl+C 会立即把 kp 降回 0。")
    print("3 秒后开始…")
    for k in (3, 2, 1):
        print(f"  {k}…")
        time.sleep(1.0)

    low_cmd = unitree_hg_msg_dds__LowCmd_()
    for i in range(35):
        low_cmd.motor_cmd[i].mode = 1
        low_cmd.motor_cmd[i].q = 0.0
        low_cmd.motor_cmd[i].dq = 0.0
        low_cmd.motor_cmd[i].kp = 0.0
        low_cmd.motor_cmd[i].kd = 0.0
        low_cmd.motor_cmd[i].tau = 0.0

    pub = ChannelPublisher("rt/lowcmd", LowCmd_)
    pub.Init()

    q_start = q0.copy()
    t_begin = time.time()
    t_ramp_end = t_begin + args.ramp
    t_transit_end = t_ramp_end + args.transit
    t_hold_end = t_transit_end + args.hold
    t_end = t_hold_end + args.release

    print()
    hdr = f"{'t':>6}{'阶段':>8}" + "".join(f"{n.replace('_','')[:6]:>8}" for n in NAMES) + f"{'膝tau':>7}"
    print(hdr)
    print("-" * len(hdr))

    last_print = -1.0
    released = False
    try:
        while True:
            now = time.time()
            t = now - t_begin
            if t > t_end + 1.0:
                break

            # --- kp 缓升 / 缓降 ---
            if t < args.ramp:
                k = t / args.ramp
                ph = "升kp"
            elif t < t_transit_end:
                k = 1.0
                ph = "过渡"
            elif t < t_hold_end:
                k = 1.0
                ph = "保持"
            else:
                k = max(0.0, 1.0 - (t - t_hold_end) / args.release)
                ph = "降kp"

            # --- 目标角平滑插值 ---
            if t < args.ramp:
                alpha = 0.0
            elif t < t_transit_end:
                alpha = (t - args.ramp) / max(1e-6, args.transit)
                alpha = min(1.0, alpha)
                # 缓入缓出，避免端点速度突变
                alpha = alpha * alpha * (3 - 2 * alpha)
            else:
                alpha = 1.0

            for kk, i in enumerate(LEG):
                q_des = q_start[kk] + alpha * (tgt[i] - q_start[kk])
                lo, hi = LIMIT[i]
                q_des = min(hi, max(lo, q_des))
                low_cmd.motor_cmd[i].mode = 1
                low_cmd.motor_cmd[i].q = float(q_des)
                low_cmd.motor_cmd[i].dq = 0.0
                low_cmd.motor_cmd[i].kp = float(KP[i] * k)
                low_cmd.motor_cmd[i].kd = float(KD[i] * k)
                low_cmd.motor_cmd[i].tau = 0.0
            # 手臂/腰: 纯阻尼，不动
            for i in range(12, 35):
                low_cmd.motor_cmd[i].mode = 1
                low_cmd.motor_cmd[i].kp = 0.0
                low_cmd.motor_cmd[i].kd = 1.0 if i < 29 else 0.0
                low_cmd.motor_cmd[i].q = 0.0

            pub.Write(low_cmd)

            q_now = read_q()
            tau = read_tau()
            if q_now is not None and t - last_print >= 0.4:
                last_print = t
                s = f"{t:>6.2f}{ph:>8}"
                s += "".join(f"{np.degrees(v):>8.0f}" for v in q_now)
                s += f"{abs(tau[3]) + abs(tau[9]):>7.1f}"
                print(s)
            time.sleep(0.002)  # ~500 Hz

    except KeyboardInterrupt:
        print("\n手动中断 → 立即把 kp 降到 0")
        for i in LEG:
            low_cmd.motor_cmd[i].kp = 0.0
            low_cmd.motor_cmd[i].kd = float(KD[i])
        for _ in range(200):
            pub.Write(low_cmd)
            time.sleep(0.002)
        released = True

    if not released:
        # 正常收尾：kd 保持一点阻尼，kp 已为 0
        for i in LEG:
            low_cmd.motor_cmd[i].kp = 0.0
            low_cmd.motor_cmd[i].kd = float(KD[i])
        for _ in range(400):
            pub.Write(low_cmd)
            time.sleep(0.002)

    q_end = read_q()
    print()
    print("=" * 96)
    print("结束")
    print("-" * 96)
    if q_end is not None:
        print(f"{'关节':>9}{'起始':>9}{'结束':>9}{'目标':>9}")
        for k, i in enumerate(LEG):
            print(f"{NAMES[k]:>9}{np.degrees(q0[k]):>+9.1f}{np.degrees(q_end[k]):>+9.1f}"
                  f"{np.degrees(tgt[i]):>+9.1f}")
    print()
    print("已交还控制（kp=0，只剩阻尼）。")
    print("注意：固件仍在 702 终态，可能重新以自己的逻辑输出。")
    print("=" * 96)


if __name__ == "__main__":
    main()