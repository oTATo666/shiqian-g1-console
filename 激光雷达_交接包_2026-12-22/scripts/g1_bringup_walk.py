# -*- coding: utf-8 -*-
"""吊架常规启动：Damp → StandUp(4) → Start(500) → 走跑模式。

为什么要有这条路径
------------------
702(Lie2StandUp) 是**原厂一次性救援动作**，对初始条件极敏感：
  · 必须真仰躺（|pitch|>75°、|acc_x|>|acc_z|）
  · 踝必须背屈 +25~30°（脚后跟先着地，收腿时脚才踩得住）
  · 地面必须 hard/flat/rough
  · 成功后会锁死 FSM=702，任何命令都不再响应，只能断电重启
2026-12-10 实测：起点踝 +29° 时成功；踝 -6° 时收腿打滑，抬到 -21° 又掉回。

日常不该走这条路。日常应该是：
    吊架吊起 → Damp(1) → StandUp(4) → Start(500) → 走跑
这条路径不依赖地面摩擦、不需要仰躺、不需要人搬机器人。

本脚本做的就是这个，并且**每一步都验证 FSM 真的切换成功才继续**，
任何一步没成功就停住报告，绝不盲目往下发。

安全设计
--------
· 绝不发 Damp 除非当前确认不是站立态（复用 _is_upright 思路）
· 每步之间检查 FSM，没变就不继续
· 不做自动重试（避免重复触发造成意外）
· 结束不发任何收尾命令

用法:
    python scripts/g1_bringup_walk.py --dry         # 只看当前状态和计划
    python scripts/g1_bringup_walk.py                # 跑完整链路
    python scripts/g1_bringup_walk.py --to stand     # 只到 StandUp(4)
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber  # noqa: E402
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_, BmsState_  # noqa: E402
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient  # noqa: E402
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import (  # noqa: E402
    MotionSwitcherClient,
)

FSM_NAME = {0: "ZeroTorque", 1: "Damp", 2: "Squat", 3: "Sit", 4: "StandUp",
            200: "Start", 500: "Start/balance", 501: "Walk", 702: "Lie2StandUp",
            706: "Squat2StandUp", 801: "BalanceExpert"}

STANDING = (4, 200, 500, 501, 706, 801)
DEADLOCK = (702,)  # 702 是终态锁，只能断电

LOW = {"m": None}
BMS = {"m": None}


def on_low(m):
    LOW["m"] = m


def on_bms(m):
    BMS["m"] = m


def snap():
    m = LOW["m"]
    if m is None:
        return None
    q = np.array([float(np.atleast_1d(m.motor_state[i].q)[0]) for i in range(12)])
    tau = np.array([float(np.atleast_1d(m.motor_state[i].tau_est)[0]) for i in range(12)])
    acc = [float(m.imu_state.accelerometer[k]) for k in range(3)]
    rpy = [np.degrees(float(m.imu_state.rpy[k])) for k in range(3)]
    return dict(q=q, tau=tau, acc=acc, rpy=rpy,
                tilt=float(np.hypot(rpy[0], rpy[1])),
                knee=float(abs(tau[3]) + abs(tau[9])),
                knee_q=float(abs(q[3]) + abs(q[9])),
                upright=abs(acc[2]) > max(abs(acc[0]), abs(acc[1])))


def show(s, tag=""):
    hip = " ".join(f"{np.degrees(v):+.0f}" for v in (s["q"][0], s["q"][6]))
    kn = " ".join(f"{np.degrees(v):+.0f}" for v in (s["q"][3], s["q"][9]))
    print(f"  {tag:>10} 倾角{s['tilt']:>6.1f}°  髋P[{hip}]  膝[{kn}]  "
          f"膝tau {s['knee']:>5.1f}  {'直立' if s['upright'] else '躺/斜'}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--to", default="walk", choices=["stand", "start", "walk"],
                    help="走到哪一步：stand=4, start=500, walk=501")
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--wait", type=float, default=4.0, help="每步等待秒数")
    args = ap.parse_args()

    ChannelFactoryInitialize(0)
    ChannelSubscriber("rt/lowstate", LowState_).Init(on_low, 10)
    ChannelSubscriber("rt/lf/bmsstate", BmsState_).Init(on_bms, 10)
    t0 = time.time()
    while time.time() - t0 < 5.0 and LOW["m"] is None:
        time.sleep(0.05)
    if LOW["m"] is None:
        sys.exit("没收到 rt/lowstate")

    loco = LocoClient()
    loco.SetTimeout(10.0)
    loco.Init()
    msc = MotionSwitcherClient()
    msc.SetTimeout(5.0)
    msc.Init()

    code, fsm = loco.GetFsmId()
    s = snap()
    soc = int(getattr(BMS["m"], "soc", -1)) if BMS["m"] is not None else -1
    modename = (msc.CheckMode()[1] or {}).get("name", "?")

    print("=" * 92)
    print("吊架常规启动链路")
    print("=" * 92)
    print(f"FSM = {fsm}（{FSM_NAME.get(fsm,'?')}）   mode = {modename}   SOC = {soc}%")
    show(s, "当前")

    # 死锁检测
    if fsm in DEADLOCK:
        print()
        print("⛔ 检测到 FSM=702 终态锁。")
        print("   702 完成后固件不交还控制权：SetFsmId(0/1/3/4/200/500/501/706/801)、")
        print("   SwitchToUserCtrl、SelectMode(ai)、lowcmd 接管**全部无效**（实测）。")
        print("   → 必须断电重启。")
        print("=" * 92)
        return

    if modename != "ai":
        print(f"\n⚠ 运控模式是 {modename!r}，不是 ai。先等下或重启。")
        return
    if soc >= 0 and soc < 30:
        print(f"\n⚠ 电量 {soc}% 偏低，站起/走路前建议充电")

    # 计划
    plan = [("Damp(1)", 1, 1.5), ("StandUp(4)", 4, args.wait)]
    if args.to in ("start", "walk"):
        plan.append(("Start(500)", 500, args.wait))
    if args.to == "walk":
        plan.append(("Walk(501)", 501, args.wait))

    print()
    print("计划的 FSM 链路：")
    for nm, f, w in plan:
        print(f"  → SetFsmId({f:>3})  {nm:<12} 等 {w:.1f}s")
    print()
    print("说明：StandUp(4) 是**从坐/蹲姿态起**，吊着时腿自然下垂近似蹲姿，")
    print("      不需要仰躺、不依赖地面摩擦。这是日常该走的路径。")

    if args.dry:
        print("\n[dry] 不发送")
        print("=" * 92)
        return

    # 安全闸：只有在"已经站立"时才拒绝继续，避免把站着的机器人打回
    if s["upright"] and s["tilt"] < 15 and fsm in STANDING:
        print(f"\n✓ 已经是站立稳态（FSM={fsm}, 倾角 {s['tilt']:.0f}°），无需 bringup。")
        print("=" * 92)
        return

    print()
    print("⚠ 人必须在场。3 秒后开始…")
    for k in (3, 2, 1):
        print(f"  {k}…")
        time.sleep(1.0)

    prev = fsm
    for nm, f, wait in plan:
        rc = loco.SetFsmId(int(f))
        print(f"\n[{nm}] SetFsmId({f}) code={rc}")
        t1 = time.time()
        last = None
        changed = False
        while time.time() - t1 < wait:
            time.sleep(0.15)
            _, cur = loco.GetFsmId()
            if cur != last:
                last = cur
                if cur != prev:
                    changed = True
                s2 = snap()
                if s2:
                    show(s2, f"{time.time()-t1:>4.1f}s")
        _, cur = loco.GetFsmId()
        s2 = snap()
        print(f"   → FSM {prev} → {cur}（{FSM_NAME.get(cur,'?')}）  "
              f"{'✓ 切换成功' if cur != prev else '✗ 没切换'}")

        if cur in DEADLOCK:
            print("   ⛔ 进了 702 终态，立即停止后续步骤。")
            break
        if cur == prev:
            print(f"   这一步没生效，停止后续（不盲目往下发）。")
            break
        prev = cur

    print()
    print("=" * 92)
    print("结果")
    print("-" * 92)
    _, fin = loco.GetFsmId()
    sf = snap()
    show(sf, "最终")
    print(f"FSM = {fin}（{FSM_NAME.get(fin,'?')}）")
    if fin == 501:
        print("✓✓ 已进入走跑模式，可以发速度指令")
    elif fin == 500:
        print("✓ 已进入平衡主控，下一步试 501 走路")
    elif fin == 4:
        print("✓ 已站起（FSM 4）。下一步试 500")
    else:
        print("未到达目标。看上面哪一步卡住。")
    print("=" * 92)


if __name__ == "__main__":
    main()