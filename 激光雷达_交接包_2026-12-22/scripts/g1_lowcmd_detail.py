# -*- coding: utf-8 -*-
"""深挖 rt/lowcmd：kp/kd/tau 全 0，那机器人力矩从哪来？

可能性
------
(a) 真有个"DDS 桥"只转发、不参与控制，真正运算控的是 switch_model 内部
(b) 发 lowcmd 的程序确实把 kp/kd/tau 置 0，靠别的手段出力
(c) lowstate 的 tau_est 是"估计值"，在阻尼状态下本来就接近 0

不管哪种，都要把 lowcmd 的**全部字段**看清楚，包括 mode / mode_machine，
以及是否存在非零的 q 之外的量。
"""
import time

import numpy as np

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_

CMD, STA = {"n": 0, "last": None}, {"n": 0, "last": None}


def on_cmd(m):
    CMD["n"] += 1
    CMD["last"] = m


def on_sta(m):
    STA["n"] += 1
    STA["last"] = m


def slots(o):
    s = getattr(o, "__slots__", None)
    if s:
        return [a for a in s if a not in ("deserialize", "serialize")]
    return [a for a in dir(o) if not a.startswith("_") and a not in ("deserialize", "serialize")]


def main():
    ChannelFactoryInitialize(0)
    ChannelSubscriber("rt/lowcmd", LowCmd_).Init(on_cmd, 10)
    ChannelSubscriber("rt/lowstate", LowState_).Init(on_sta, 10)
    time.sleep(2.0)

    if CMD["last"] is None:
        raise SystemExit("没收到 lowcmd")

    m = CMD["last"]
    print("=" * 62)
    print("LowCmd_ 顶层字段:", slots(m))
    print(f"mode_pr      = {m.mode_pr}")
    print(f"mode_machine = {m.mode_machine}")

    n = len(m.motor_cmd)
    print(f"motor_cmd 槽数 = {n}")
    print("motor_cmd[0] 字段:", slots(m.motor_cmd[0]))

    print(f"\n{'#':>3} {'mode':>5}{'q':>9}{'dq':>9}{'kp':>8}{'kd':>7}{'tau':>8}")
    for i in range(min(n, 29)):
        c = m.motor_cmd[i]
        g = lambda a: float(np.atleast_1d(getattr(c, a))[0])  # noqa: E731
        print(f"{i:>3} {int(g('mode')):>5}{g('q'):>9.3f}{g('dq'):>9.3f}"
              f"{g('kp'):>8.2f}{g('kd'):>7.2f}{g('tau'):>8.2f}")

    # 统计所有非零项
    nz = []
    for i in range(n):
        c = m.motor_cmd[i]
        for a in ("q", "dq", "kp", "kd", "tau"):
            v = abs(float(np.atleast_1d(getattr(c, a))[0]))
            if v > 1e-9:
                nz.append((i, a, v))
    print(f"\n非零字段共 {len(nz)} 个:")
    for i, a, v in nz[:20]:
        print(f"  motor_cmd[{i}].{a} = {v:.4f}")

    if STA["last"] is not None:
        s = STA["last"]
        print("\nLowState_ 顶层字段:", slots(s))
        q = [float(np.atleast_1d(s.motor_state[i].q)[0]) for i in range(29)]
        print(f"实际 q 前 6: {[round(v, 3) for v in q[:6]]}")

    print("\n" + "=" * 62)
    print("如果 motor_cmd 全是 0（mode/kp/kd/tau 都 0）而 lowstate 有非零 q，")
    print("说明这个 lowcmd 话题上只有'空帧'，真正出力的是固件/另一个进程。")


if __name__ == "__main__":
    main()