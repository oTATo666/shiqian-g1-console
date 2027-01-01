# -*- coding: utf-8 -*-
"""只读姿态体检：当前 FSM / 倾角 / 关节角 / 力矩 / 电量。不发任何命令。

为什么要单独一个脚本
--------------------
`g1_fsm_probe.py` 里写死了 `ChannelFactoryInitialize(0, "192.168.123.222")`，
本机网卡名是中文「以太网」，CycloneDDS 会报
`does not match an available interface`。所以这里一律用
`ChannelFactoryInitialize(0)` 让它自动选卡 —— 和 g1_bms.py 一样。

判据（本轮建立的方法论）
  · 倾角：IMU rpy 与加速度计反算交叉验证，两者一致才可信
  · 承重：膝 tau 绝对值之和 > 15 N·m 才算腿在扛
  · 姿态：看髋角判断是站(-0.3 左右)还是坐(<-1.0)
"""
import sys
import time

import numpy as np

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_, BmsState_

JOINTS = ["L_HIP_P", "L_HIP_R", "L_HIP_Y", "L_KNEE", "L_ANK_P", "L_ANK_R",
          "R_HIP_P", "R_HIP_R", "R_HIP_Y", "R_KNEE", "R_ANK_P", "R_ANK_R"]

FSM_NAME = {0: "ZeroTorque", 1: "Damp", 2: "FixStand/蹲", 3: "Sit(坐)",
            4: "StandStanding", 200: "?", 500: "Start/走跑", 501: "?",
            702: "Lie2StandUp", 706: "Squat2StandUp", 801: "LockStand"}

LOW = {"m": None, "t": 0.0}
BMS = {"m": None, "t": 0.0}


def on_low(m):
    LOW["m"] = m
    LOW["t"] = time.time()


def on_bms(m):
    BMS["m"] = m
    BMS["t"] = time.time()


def fvec(obj, name, n):
    out = []
    for i in range(n):
        try:
            out.append(float(np.atleast_1d(getattr(obj.motor_state[i], name))[0]))
        except Exception:  # noqa: BLE001
            out.append(0.0)
    return np.array(out)


def main():
    want = float(sys.argv[1]) if len(sys.argv) > 1 else 1.5
    ChannelFactoryInitialize(0)
    ChannelSubscriber("rt/lowstate", LowState_).Init(on_low, 10)
    ChannelSubscriber("rt/lf/bmsstate", BmsState_).Init(on_bms, 10)

    t0 = time.time()
    while time.time() - t0 < 5.0:
        if LOW["m"] is not None:
            break
        time.sleep(0.05)
    if LOW["m"] is None:
        sys.exit("没收到 rt/lowstate —— 网线/网段/机器人电源检查一下")

    # 采样一小段，顺便算标准差（区分"锁定"还是"在动"）
    qs, taus, pitches = [], [], []
    t1 = time.time()
    while time.time() - t1 < want:
        m = LOW["m"]
        qs.append(fvec(m, "q", 12))
        taus.append(fvec(m, "tau_est", 12))
        pitches.append(np.degrees(float(m.imu_state.rpy[1])))
        time.sleep(0.02)

    Q = np.array(qs)
    T = np.array(taus)
    P = np.array(pitches)
    m = LOW["m"]

    roll = np.degrees(float(m.imu_state.rpy[0]))
    pitch = np.degrees(float(m.imu_state.rpy[1]))
    yaw = np.degrees(float(m.imu_state.rpy[2]))
    acc = [float(m.imu_state.accelerometer[k]) for k in range(3)]
    acc_tilt = float(np.degrees(np.arctan2(acc[0], acc[2])))
    gyro = [float(m.imu_state.gyroscope[k]) for k in range(3)]

    print("=" * 78)
    print("G1 只读姿态体检")
    print("=" * 78)
    print(f"IMU    roll {roll:+7.1f}°  pitch {pitch:+7.1f}°  yaw {yaw:+7.1f}°")
    print(f"       倾角(roll/pitch 合成) {float(np.hypot(roll, pitch)):.1f}°")
    print(f"加速度计 acc = [{acc[0]:+.2f} {acc[1]:+.2f} {acc[2]:+.2f}] m/s²")
    print(f"       由 acc 反算倾角 atan2(acc_x, acc_z) = {acc_tilt:+.1f}°")
    print(f"陀螺仪 gyro = [{gyro[0]:+.3f} {gyro[1]:+.3f} {gyro[2]:+.3f}] rad/s")
    if abs(acc_tilt) > 15 and np.hypot(roll, pitch) > 15 and np.sign(acc_tilt) != np.sign(pitch):
        print("       ⚠ 注意：acc 反算值与 IMU pitch 符号相反，历史上这是吊带拉偏的痕迹")
    print()
    print(f"{'关节':>10}{'q (rad)':>10}{'q (deg)':>10}{'tau (N·m)':>12}{'q_std':>9}{'tau_std':>9}")
    print("-" * 78)
    for i, nm in enumerate(JOINTS):
        print(f"{nm:>10}{Q[-1, i]:>+10.3f}{np.degrees(Q[-1, i]):>+10.1f}"
              f"{T[-1, i]:>+12.2f}{Q[:, i].std():>9.4f}{T[:, i].std():>9.3f}")

    knee = abs(T[:, 3]).mean() + abs(T[:, 9]).mean()
    hip = abs(T[:, 0]).mean() + abs(T[:, 6]).mean()
    ank = abs(T[:, 4]).mean() + abs(T[:, 10]).mean()

    print()
    print(f"{'腿力矩':>10}{'均值 N·m':>12}")
    print("-" * 24)
    print(f"{'髋':>10}{hip:>12.1f}")
    print(f"{'膝':>10}{knee:>12.1f}")
    print(f"{'踝':>10}{ank:>12.1f}")

    print()
    print(f"pitch 标准差 {P.std():.2f}°   极差 {P.max() - P.min():.2f}°")
    print(f"髋L q 标准差 {Q[:, 0].std():.4f}   膝关节总位移幅度 "
          f"{float(np.abs(Q[:, 3] - Q[0, 3]).max()):.3f} rad")

    print()
    print("=" * 78)
    print("判读")
    print("=" * 78)
    hip_l = Q[-1, 0]
    knee_q = Q[-1, 3]
    if hip_l < -1.0:
        print(f"  · 髋 L = {hip_l:+.3f} rad（{np.degrees(hip_l):+.0f}°）→ **屈髋明显，坐姿/收腿**")
    elif hip_l < -0.5:
        print(f"  · 髋 L = {hip_l:+.3f} rad → 深蹲")
    else:
        print(f"  · 髋 L = {hip_l:+.3f} rad → 接近站立")
    if knee > 15:
        print(f"  · 膝力矩合计 {knee:.1f} N·m → **腿在承重**（真扛重量）")
    elif knee > 5:
        print(f"  · 膝力矩合计 {knee:.1f} N·m → 轻支撑 / 部分承重")
    else:
        print(f"  · 膝力矩合计 {knee:.1f} N·m → **腿没扛重量**（吊着或坐着）")
    if P.std() < 0.5:
        print(f"  · pitch 标准差 {P.std():.2f}° → 姿态**被锁死**，没有主动平衡在动")
    else:
        print(f"  · pitch 标准差 {P.std():.2f}° → 姿态有小幅主动调整")

    if BMS["m"] is not None:
        b = BMS["m"]
        cells = list(getattr(b, "cell_vol", []) or [])
        vmin = min(cells) / 1000.0 if cells else 0.0
        print()
        print(f"电量 SOC {int(getattr(b, 'soc', 0))}%   整包 "
              f"{float(list(getattr(b, 'bmsvoltage', [0]) or [0])[0]) / 1000.0:.2f} V   "
              f"最低节 {vmin:.3f} V   电流 "
              f"{float(getattr(b, 'current', 0)) / 1000.0:+.2f} A")
        if vmin and vmin < 3.35:
            print("  ⚠ 单节已进低压区，起身（大电流）会明显掉压 —— 建议先充电")
    print("=" * 78)


if __name__ == "__main__":
    main()