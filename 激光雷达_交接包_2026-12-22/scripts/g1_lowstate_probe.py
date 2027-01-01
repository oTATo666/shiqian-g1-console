# -*- coding: utf-8 -*-
"""读 lowstate：电压、倾角、各电机力矩、是否被支撑。纯只读。

G1 的 LowState_ 没有 power_v 字段（那是 Go2 的字段），
电压要从 BMS 话题读；没有 BMS 时退化为"用力矩判断是否上电"。
"""
import sys
import time

import numpy as np

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

LOW = {"m": None}


def on_msg(m):
    LOW["m"] = m


def quat_to_rpy(w, x, y, z):
    r21 = 2 * (x * y + z * w)
    r31 = 2 * (x * z - y * w)
    r33 = 1 - 2 * (x * x + y * y)
    roll = np.degrees(np.arctan2(-r21, r33))
    pitch = np.degrees(np.arcsin(np.clip(r31, -1, 1)))
    yaw = np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    tilt = np.degrees(np.arccos(np.clip(r33, -1, 1)))
    return roll, pitch, yaw, tilt


def main():
    ChannelFactoryInitialize(0)
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(on_msg, 10)

    t0 = time.time()
    while LOW["m"] is None and time.time() - t0 < 5.0:
        time.sleep(0.05)
    if LOW["m"] is None:
        sys.exit("5 秒内没收到 rt/lowstate —— 检查网线/网段")

    m = LOW["m"]
    n = len(m.motor_state)
    q = np.array([m.motor_state[i].q for i in range(n)])
    tau = np.array([m.motor_state[i].tau_est for i in range(n)])
    temp = np.array([m.motor_state[i].temperature for i in range(n)])

    print("=" * 62)
    print(f"电机数量       : {n}")
    print(f"mode_machine   : {m.mode_machine}   mode_pr: {m.mode_pr}")
    nz = int((np.abs(tau) > 0.05).sum())
    print(f"有输出力矩     : {nz}/{n}   最大 |tau| {np.abs(tau).max():.2f} N·m")
    print(f"电机温度       : {temp.min():.0f}~{temp.max():.0f} ℃")

    quat = np.array([m.imu_state.quaternion[i] for i in range(4)])
    roll, pitch, yaw, tilt = quat_to_rpy(*quat)
    print(f"姿态           : roll {roll:+.1f}°  pitch {pitch:+.1f}°  yaw {yaw:+.1f}°")
    print(f"相对竖直倾角   : {tilt:.1f}°")
    print(f"左膝 / 右膝    : {q[3]:+.3f} / {q[8]:+.3f} rad")
    print(f"陀螺仪 |w|     : {np.linalg.norm([m.imu_state.gyroscope[i] for i in range(3)]):.3f} rad/s")
    print("=" * 62)

    print("判读：")
    if np.abs(tau).max() < 0.5:
        print("  · 电机几乎无力矩 → 零力矩/阻尼态，腿是软的。")
        print("    此时【绝不能】切 FSM 101，跳舞需要腿支撑。")
    elif tilt > 30:
        print("  · 有力矩但机身倾斜 → 坐着/躺着被支撑。")
    else:
        print("  · 有力矩且直立 → 站立运控中，具备跳舞条件。")

    if n != 29:
        print(f"  ⚠ 电机数不是 29（是 {n}），请确认机型是否 29dof。")


if __name__ == "__main__":
    main()