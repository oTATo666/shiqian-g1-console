# -*- coding: utf-8 -*-
"""只读：拿真实的固件 FSM。**不发任何指令、不 SetFsmId、不 Damp**。

为什么单独写这个
----------------
`mode_machine=5` 是**机型编号**（5 = 29DOF），不是固件 FSM。
nav/controller.py 的 `_read_fsm()` 之前把它当 FSM 显示，
所以界面上那个 "fsm=5" 是假的，从没反映过机器人到底在哪个模式。

真 FSM 只能通过 `LocoClient.GetFsmId()`（DDS RPC）拿到。
RPC 不能高频调（会把 DDS 堵死，memory 里记过），
所以这里是**一次性、独立进程、低频**地读几个样本。

用法：
    python scripts/probe_fsm_only.py
"""
from __future__ import annotations

import sys
import time

FSM_NAME = {
    0: "ZeroTorque 零力矩", 1: "Damp 卸力", 2: "FixStand/蹲",
    3: "Sit 坐", 4: "StandUp 起立", 200: "Start/balance 站立平衡",
    500: "Start/balance", 501: "Walk 走跑", 702: "Lie2StandUp",
    706: "Squat2StandUp", 801: "BalanceExpert",
}


def main() -> int:
    # ★ 必须先 ChannelFactoryInitialize 且**同进程只调一次**。
    #   网卡名是中文「以太网」，传 IP 会报网卡不匹配 → 必须不传第二参。
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize  # noqa: PLC0415

    ChannelFactoryInitialize(0)

    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient  # noqa: PLC0415

    c = LocoClient()
    c.SetTimeout(5.0)
    c.Init()

    print("=== 只读探测真实 FSM（不 SendFsmId / 不 Damp / 不 Move）===")
    vals = []
    for i in range(5):
        try:
            code, v = c.GetFsmId()
            if code == 0:
                vals.append(v)
                print(f"  #{i + 1}  code=0  FSM={v}  ({FSM_NAME.get(v, '?')})")
            else:
                print(f"  #{i + 1}  code={code}  读失败")
        except Exception as e:  # noqa: BLE001
            print(f"  #{i + 1}  异常 {type(e).__name__}: {e}")
        time.sleep(0.8)

    print()
    if vals:
        print(f"FSM 采样: {vals}")
        print(f"可发速度（200/501/801）: {any(v in (200, 501, 801) for v in vals)}")
    else:
        print("★ 一个都没读到 —— 不能用 bringup，它会在 fsm=None 时走 Damp 分支")
    return 0


if __name__ == "__main__":
    sys.exit(main())