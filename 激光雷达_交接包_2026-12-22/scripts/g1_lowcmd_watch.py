# -*- coding: utf-8 -*-
"""探测场上谁在驱动电机：监听 rt/lowcmd，看有没有人在发指令。

判据
----
机器人上有第三方运控（switch_model -c g1_stable_mocap）在跑时：
  · rt/lowstate 会持续更新，力矩是外部算法的位置-阻尼输出
  · rt/lowcmd  会有持续的高频帧（外部程序在发）
宇树固件运控自己驱动时，rt/lowcmd 通常**看不到帧**（固件内部闭环）。

所以"lowcmd 有没有帧"就是判断"运控被外部接管"的硬证据。
纯只读，不发任何指令。
"""
import sys
import time

import numpy as np

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_

CMD = {"n": 0, "last": None}
STA = {"n": 0, "last": None}


def on_cmd(m):
    CMD["n"] += 1
    CMD["last"] = m


def on_sta(m):
    STA["n"] += 1
    STA["last"] = m


def _f(x):
    if isinstance(x, (list, tuple)):
        return float(x[0]) if x else 0.0
    return float(x)


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 3.0
    ChannelFactoryInitialize(0)

    ChannelSubscriber("rt/lowcmd", LowCmd_).Init(on_cmd, 10)
    ChannelSubscriber("rt/lowstate", LowState_).Init(on_sta, 10)

    t0 = time.time()
    while time.time() - t0 < dur:
        time.sleep(0.05)

    el = time.time() - t0
    print("=" * 60)
    print(f"采样 {el:.1f} s")
    print(f"  rt/lowstate 帧数 {STA['n']:>6}  ≈ {STA['n'] / el:>7.1f} Hz")
    print(f"  rt/lowcmd   帧数 {CMD['n']:>6}  ≈ {CMD['n'] / el:>7.1f} Hz")
    print("=" * 60)

    if CMD["n"] > 10:
        m = CMD["last"]
        n = len(m.motor_cmd)
        q = [float(np.atleast_1d(m.motor_cmd[i].q)[0]) for i in range(min(n, 29))]
        kp = [float(np.atleast_1d(m.motor_cmd[i].kp)[0]) for i in range(min(n, 29))]
        kd = [float(np.atleast_1d(m.motor_cmd[i].kd)[0]) for i in range(min(n, 29))]
        tau = [float(np.atleast_1d(m.motor_cmd[i].tau)[0]) for i in range(min(n, 29))]
        print("有人正在发 rt/lowcmd → **运控已被外部程序接管**")
        print(f"  电机槽 {n}，前 29 个的 kp: {min(kp):.1f}~{max(kp):.1f}  "
              f"kd: {min(kd):.2f}~{max(kd):.2f}")
        print(f"  目标 q 前 6: {[round(v, 3) for v in q[:6]]}")
        print(f"  tau 前 6   : {[round(v, 2) for v in tau[:6]]}")
        print()
        print("  含义：想用宇树固件的 LocoClient / SetFsmId(101) 跳舞之前，")
        print("        必须先停掉外部运控，否则两路同时写 lowcmd 会打架。")
    else:
        print("没有 rt/lowcmd 帧 → 运控由固件内部闭环（正常 ai 模式）")
        print("  此时 LocoClient.SetFsmId(101) 才可用。")

    if STA["n"] > 10:
        m = STA["last"]
        n = len(m.motor_state)
        tau = np.array([_f(m.motor_state[i].tau_est) for i in range(min(n, 29))])
        print(f"  lowstate 力矩范围 {tau.min():+.2f} ~ {tau.max():+.2f} N·m  "
              f"(|tau|均值 {np.abs(tau).mean():.2f})")


if __name__ == "__main__":
    main()