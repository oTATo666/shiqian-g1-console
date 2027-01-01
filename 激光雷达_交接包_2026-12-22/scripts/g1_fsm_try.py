# -*- coding: utf-8 -*-
"""最小诊断：LocoClient 的 FSM 命令到底有没有被接受？

只做一件事：发一条 SetFsmId，读回返回码和 GetFsmId 的实际值，
看固件是"拒收"还是"收下但不执行"。这两者的处置完全不同：

  · 返回码 != 0        → RPC 层就被拒（参数非法 / 状态机不允许 / 权限）
  · 返回码 == 0 但没变 → 固件收下了，但内部条件不满足，自己不做动作
                         （这时要考虑先经过某个中间态，比如先 Damp）

用法:
    python scripts/g1_fsm_try.py 702            # 发一条，看结果
    python scripts/g1_fsm_try.py 1 --watch 3    # 发 Damp，观察 3 秒
    python scripts/g1_fsm_try.py --seq 1,702    # 按顺序发一串
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber  # noqa: E402
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_  # noqa: E402
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient  # noqa: E402

FSM_NAME = {0: "ZeroTorque", 1: "Damp", 2: "FixStand/蹲", 3: "Sit(坐)", 4: "Stand",
            200: "?", 500: "Start/走跑", 501: "?", 702: "Lie2StandUp",
            706: "Squat2StandUp", 801: "LockStand"}

LOW = {"m": None}


def on_low(m):
    LOW["m"] = m


def brief():
    """压成一行：pitch / 髋 / 膝 / 膝力矩"""
    m = LOW["m"]
    if m is None:
        return "无 lowstate"
    q = [float(np.atleast_1d(m.motor_state[i].q)[0]) for i in (0, 3)]
    tau = abs(float(np.atleast_1d(m.motor_state[3].tau_est)[0])) + \
          abs(float(np.atleast_1d(m.motor_state[9].tau_est)[0]))
    pitch = np.degrees(float(m.imu_state.rpy[1]))
    return (f"pitch {pitch:+6.1f}°  髋L {q[0]:+.3f}  膝L {q[1]:+.3f}  "
            f"膝tau {tau:5.1f}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("fsm", nargs="?", type=int, default=None)
    ap.add_argument("--seq", default=None, help="逗号分隔的一串 FSM，依次发")
    ap.add_argument("--watch", type=float, default=6.0, help="每条发完观察多久")
    ap.add_argument("--gap", type=float, default=1.0, help="两条之间间隔")
    args = ap.parse_args()

    seq = ([int(x) for x in args.seq.split(",")] if args.seq
           else ([args.fsm] if args.fsm is not None else []))
    if not seq:
        sys.exit("给一个 FSM 号，或者用 --seq 1,702")

    ChannelFactoryInitialize(0)
    ChannelSubscriber("rt/lowstate", LowState_).Init(on_low, 10)
    t0 = time.time()
    while time.time() - t0 < 5.0 and LOW["m"] is None:
        time.sleep(0.05)
    if LOW["m"] is None:
        sys.exit("没收到 rt/lowstate")

    loco = LocoClient()
    loco.SetTimeout(10.0)
    loco.Init()

    code, cur = loco.GetFsmId()
    print("=" * 88)
    print(f"当前 FSM = {cur}（{FSM_NAME.get(cur, '?')}）   {brief()}")
    print(f"待发序列 = {seq}")
    print("=" * 88)

    for i, f in enumerate(seq):
        code = loco.SetFsmId(int(f))
        print(f"\n[{i + 1}/{len(seq)}] SetFsmId({f}) → 返回 code = {code}"
              f"   {'✓ 接受' if code == 0 else '✗ 被拒'}")
        print(f"        发送前：{brief()}")

        t1 = time.time()
        changed = False
        last = None
        while time.time() - t1 < args.watch:
            time.sleep(0.15)
            _, now = loco.GetFsmId()
            if now != last:
                if last is not None and now != last:
                    changed = True
                last = now
            el = time.time() - t1
            print(f"   +{el:4.1f}s  FSM={now}({FSM_NAME.get(now, '?')})   {brief()}")
        _, now = loco.GetFsmId()
        print(f"        → 结束时 FSM = {now}（{FSM_NAME.get(now, '?')}）  "
              f"{'★ 变了' if now != cur else '· 没变'}")
        if i < len(seq) - 1:
            time.sleep(args.gap)

    print()
    print("=" * 88)
    print("判读要点")
    print("-" * 88)
    print("  · code != 0            → RPC 层拒绝：该 FSM 号此固件不认，或状态机不允许")
    print("  · code == 0 但 FSM 没变 → 固件收下了但内部条件不满足，不会做动作")
    print("  · code == 0 且 FSM 变了  → 命令生效，看姿态有没有跟着动")
    print("=" * 88)


if __name__ == "__main__":
    main()