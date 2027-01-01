# -*- coding: utf-8 -*-
"""逐电机转储：35 个槽位各自的 q / dq / tau / 温度。

为什么要 35 槽
--------------
G1 的 LowState_ 固定 35 个 motor_state 槽位，但 29dof 机型只用前 29 个
（0..28）。剩下 6 个是给灵巧手/扩展留的，读出来全是 0 或无效值。
误把它们当成"第 30~35 个关节"会让任何策略的观测构造直接崩掉。

用法:
    python scripts/g1_motor_dump.py            # 打印一次
    python scripts/g1_motor_dump.py --repeat 3 # 每 1 秒打一次，看有无漂移
"""
import argparse
import time

import numpy as np

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

NAMES_29 = [
    "L_HIP_PITCH", "L_HIP_ROLL", "L_HIP_YAW", "L_KNEE", "L_ANK_PITCH", "L_ANK_ROLL",
    "R_HIP_PITCH", "R_HIP_ROLL", "R_HIP_YAW", "R_KNEE", "R_ANK_PITCH", "R_ANK_ROLL",
    "WAIST_YAW", "WAIST_ROLL", "WAIST_PITCH",
    "L_SH_PITCH", "L_SH_ROLL", "L_SH_YAW", "L_ELBOW", "L_WR_ROLL", "L_WR_PITCH", "L_WR_YAW",
    "R_SH_PITCH", "R_SH_ROLL", "R_SH_YAW", "R_ELBOW", "R_WR_ROLL", "R_WR_PITCH", "R_WR_YAW",
]

LOW = {"m": None}


def on_msg(m):
    LOW["m"] = m


def _f(x):
    """motor_state 的字段可能是 float，也可能是长度为 1 的列表。"""
    if isinstance(x, (list, tuple)):
        return float(x[0]) if x else 0.0
    return float(x)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--interval", type=float, default=1.0)
    args = ap.parse_args()

    ChannelFactoryInitialize(0)
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(on_msg, 10)

    for r in range(args.repeat):
        LOW["m"] = None
        t0 = time.time()
        while LOW["m"] is None and time.time() - t0 < 5.0:
            time.sleep(0.02)
        if LOW["m"] is None:
            raise SystemExit("收不到 rt/lowstate")

        m = LOW["m"]
        n = len(m.motor_state)
        print(f"\n===== 第 {r + 1} 次  n={n}  mode_machine={m.mode_machine} "
              f"mode_pr={m.mode_pr} =====")
        print(f"{'#':>3} {'关节名':<14}{'q(rad)':>9}{'dq':>9}{'tau':>8}{'T(C)':>6}")
        for i in range(n):
            ms = m.motor_state[i]
            q, dq, tau, T = _f(ms.q), _f(ms.dq), _f(ms.tau_est), _f(ms.temperature)
            name = NAMES_29[i] if i < 29 else "(空槽/手)"
            mark = ""
            if i >= 29 and abs(q) < 1e-6 and abs(tau) < 1e-6:
                mark = "  ← 无效"
            print(f"{i:>3} {name:<14}{q:>+9.3f}{dq:>+9.3f}{tau:>+8.2f}{T:>6.0f}{mark}")

        quat = [_f(m.imu_state.quaternion[i]) for i in range(4)]
        w, x, y, z = quat
        r33 = 1 - 2 * (x * x + y * y)
        r31 = 2 * (x * z - y * w)
        r21 = 2 * (x * y + z * w)
        print(f"IMU  roll {np.degrees(np.arctan2(-r21, r33)):+.1f}°  "
              f"pitch {np.degrees(np.arcsin(np.clip(r31, -1, 1))):+.1f}°  "
              f"tilt {np.degrees(np.arccos(np.clip(r33, -1, 1))):.1f}°")
        if r + 1 < args.repeat:
            time.sleep(args.interval)


if __name__ == "__main__":
    main()