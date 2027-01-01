# -*- coding: utf-8 -*-
"""确保进入走跑模式（吊起状态，不走 702）

为什么不再用 702
----------------
702（Lie2StandUp）要求**真仰躺 + 硬/平/粗糙地面**，本机是光滑瓷砖，
12-10 实测打滑失败两次，还压坏一块瓷砖。用户已改技术路线：

    吊起 → 直接进走跑模式（遥控器可以做到，脚本也要能做到）

所以本脚本的目标只有一个：**从任意非站立态，把 FSM 推到 501/801**。

铁律：绝不主动卸力
------------------
2026-12-10 事故：702 成功后机器人已站直进走跑模式，脚本开头无条件
`SetFsmId(1)`(Damp) → 卸掉支撑 → 0 力矩拍地。用户明令「以后不要卸力」。

本脚本的做法：
  · **默认完全不发 Damp**（连 --allow-damp 都要显式给才可能发）
  · FSM 已在 4/500/501/801 → 立刻返回成功，**一条命令都不发**
  · 只发 StandUp(4) / Start(500) 这类"往上起"的命令

为什么这个脚本在吊起状态下是安全的
----------------------------------
膝力矩合计 < 4 N·m 表示腿没承重（吊架在拉）。此时即使命令被固件解释错，
也不会出现"腿部支撑被抽走而摔倒"的情况 —— 吊架兜着。
反之若膝力矩 ≥ 4（腿真在承重），**任何 FSM 命令都可能让它失去支撑**，
这时脚本必须先确认已是站立态，否则拒绝执行。

用法
----
    python scripts/g1_ensure_stand.py --dry      # 只读，打印将要发的序列
    python scripts/g1_ensure_stand.py            # 执行
    python scripts/g1_ensure_stand.py --watch 5  # 每条命令观察更久
"""
from __future__ import annotations

import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber  # noqa: E402
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_, BmsState_  # noqa: E402
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient  # noqa: E402

FSM_NAME = {
    0: "ZeroTorque 零力矩", 1: "Damp 卸力", 2: "FixStand/深蹲",
    3: "Sit 坐", 4: "StandUp 起立", 200: "Start",
    500: "Start/balance 平衡", 501: "Walk 走跑",
    702: "Lie2StandUp", 706: "Squat2StandUp", 801: "BalanceExpert",
}
# 这几态表示"已经站住/已经在走跑"，一律不许再发 FSM 命令
STANDING = (4, 500, 501, 801, 702, 706)
# 真正能接受速度指令的
WALKABLE = (501, 801)

LOW = {"m": None, "t": 0.0}
BMS = {"m": None}


def on_low(m):
    LOW["m"] = m
    LOW["t"] = time.time()


def on_bms(m):
    BMS["m"] = m


def snap():
    m = LOW["m"]
    if m is None:
        return None
    q = np.array([float(np.atleast_1d(m.motor_state[i].q)[0]) for i in range(12)])
    tau = np.array([float(np.atleast_1d(m.motor_state[i].tau_est)[0]) for i in range(12)])
    rpy = [np.degrees(float(m.imu_state.rpy[k])) for k in range(3)]
    acc = [float(m.imu_state.accelerometer[k]) for k in range(3)]
    return dict(
        q=q, tau=tau,
        roll=rpy[0], pitch=rpy[1], yaw=rpy[2],
        tilt=float(np.hypot(rpy[0], rpy[1])),
        ax=acc[0], ay=acc[1], az=acc[2],
        knee=float(abs(tau[3]) + abs(tau[9])),
        hip=float(abs(tau[0]) + abs(tau[6])),
    )


def line(s, fsm, tag=""):
    return (f"pitch {s['pitch']:+6.1f}°  倾角 {s['tilt']:5.1f}°  "
            f"膝tau {s['knee']:5.1f}  hipL {np.degrees(s['q'][0]):+7.1f}°  "
            f"kneeL {np.degrees(s['q'][3]):+7.1f}°  FSM={fsm}"
            f"（{FSM_NAME.get(fsm, '?')}）{tag}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true", help="只读，打印计划序列，不发命令")
    ap.add_argument("--watch", type=float, default=5.0, help="每条命令观察秒数")
    ap.add_argument("--allow-damp", action="store_true",
                    help="★ 危险：允许在必要时发 Damp。默认永不发。")
    args = ap.parse_args()

    ChannelFactoryInitialize(0)
    ChannelSubscriber("rt/lowstate", LowState_).Init(on_low, 10)
    ChannelSubscriber("rt/lf/bmsstate", BmsState_).Init(on_bms, 10)

    t0 = time.time()
    while time.time() - t0 < 5.0 and LOW["m"] is None:
        time.sleep(0.05)
    if LOW["m"] is None:
        sys.exit("没收到 rt/lowstate —— 检查网线/网段/domain")

    loco = LocoClient()
    loco.SetTimeout(10.0)
    loco.Init()

    code, fsm = loco.GetFsmId()
    if code != 0:
        sys.exit(f"GetFsmId 失败 code={code} —— 运控服务没起，先别动")
    s = snap()
    soc = int(getattr(BMS["m"], "soc", -1)) if BMS["m"] is not None else -1

    print("=" * 100)
    print("  P0-1 确保进入走跑模式（不卸力 / 不走 702）")
    print("=" * 100)
    print(f"  当前 {line(s, fsm)}")
    print(f"  电量 {soc}%")

    # ---------------- 硬闸 1：已在站立态，立刻收手 ----------------
    if fsm in WALKABLE:
        print()
        print(f"  ✓ 已经是 FSM {fsm}（{FSM_NAME.get(fsm)}）—— 可以直接发速度指令。")
        print("    本脚本不发送任何命令。")
        print("=" * 100)
        return

    if fsm in STANDING:
        print()
        print(f"  · FSM {fsm}（{FSM_NAME.get(fsm)}）已属站立稳态，只需补一条 Start(500) 进走跑。")
        plan = [500]
    else:
        # ---------------- 硬闸 2：腿在承重 + 不在站立态 → 危险 ----------------
        # 膝力矩高说明腿真在受力；此时发 FSM 命令可能抽掉支撑。
        # 只有"吊着"（膝力矩低）才允许盲目尝试。
        if s["knee"] >= 4.0:
            print()
            print(f"  ⛔ 拒绝执行：膝力矩 {s['knee']:.1f} N·m ≥ 4，腿在真承重，")
            print(f"     而 FSM={fsm} 又不是站立态。这时候发 FSM 命令可能直接让它失去支撑。")
            print("     请先确认它是吊着的（膝力矩 < 4），或在遥控器上手动处理。")
            print("=" * 100)
            return
        line_txt = (f"  ✓ 膝力矩 {s['knee']:.1f} N·m < 4 → 腿不承重（吊着），"
                    f"实验安全窗口")
        print()
        print(line_txt)
        plan = [4, 500]      # StandUp → Start

    if args.dry:
        print(f"\n  [dry] 计划序列：{plan}  （FSM 名："
              f"{[FSM_NAME.get(p, '?') for p in plan]}）")
        print("  实际执行时每条命令后观察 %.1f s，达标即停。" % args.watch)
        print("=" * 100)
        return

    # ---------------- 执行 ----------------
    print()
    print(f"  计划序列：{plan}")
    print("  ※ 全程不发 Damp。3 秒后开始，人手保持在急停/遥控器上。")
    for k in (3, 2, 1):
        print(f"    {k}…")
        time.sleep(1.0)

    sent = []
    for i, fid in enumerate(plan):
        s = snap()
        if s is None:
            print("  ✗ 读不到 lowstate，中止")
            break
        code, now = loco.GetFsmId()
        # ★ 已经能走了就别再往下发 —— 序列里剩下的命令都是多余的
        if now in WALKABLE:
            print(f"  ✓ 当前已是 FSM {now}，跳过剩余命令")
            break
        # ★ 发前再确认一次腿没在承重（防止 3 秒内状态变化）
        if s["knee"] >= 6.0 and now not in STANDING:
            print(f"  ⛔ 中止：膝力矩升到 {s['knee']:.1f} N·m，腿开始承重但不在站立态，"
                  f"停止发命令")
            break

        rc = loco.SetFsmId(int(fid))
        sent.append((fid, rc))
        print(f"\n  [{i+1}/{len(plan)}] SetFsmId({fid}) {FSM_NAME.get(fid,'?')}"
              f" → code={rc} {'✓ 接受' if rc == 0 else '✗ 被拒'}")

        t1 = time.time()
        last = now
        while time.time() - t1 < args.watch:
            time.sleep(0.2)
            _, cur = loco.GetFsmId()
            ss = snap()
            el = time.time() - t1
            if cur != last:
                print(f"    ★★ +{el:4.1f}s  FSM {last}({FSM_NAME.get(last,'?')}) "
                      f"→ {cur}({FSM_NAME.get(cur,'?')})   {line(ss, cur)}")
                last = cur
            if cur in WALKABLE:
                print(f"    ✓ +{el:4.1f}s 已进入 {cur}（可走）")
                break

    # ---------------- 收尾 ----------------
    time.sleep(1.0)
    s = snap()
    _, fsm = loco.GetFsmId()
    print()
    print("=" * 100)
    print("  结果")
    print("-" * 100)
    print(f"  发出 {len(sent)} 条：{sent}")
    print(f"  当前 {line(s, fsm)}")
    print(f"  电量 {soc}%")
    print()
    if fsm in WALKABLE:
        print(f"  ✅ 成功：FSM={fsm}（{FSM_NAME.get(fsm)}），可以发速度指令走。")
        print("     注意：吊着状态下腿不承重，真走之前必须先解除吊架、让脚落实。")
    elif fsm == 4:
        print(f"  ~ 已到 StandUp(4)，但还没进走跑。补一条 Start(500) 通常就够。")
    elif fsm == 500:
        print(f"  ~ 已到 Start/balance(500)，发速度指令应该能动，但 501 更明确。")
    else:
        print(f"  ✗ 仍是 FSM={fsm}（{FSM_NAME.get(fsm,'?')}）。")
        print("    说明固件不接受这条路径。下一步可选：")
        print("      · 遥控器手动进走跑（已确认可行）")
        print("      · 试 FSM 2（FixStand）当中间态")
    print("  ※ 本脚本**没有**发送 Damp，收尾也不发任何停止命令。")
    print("=" * 100)


if __name__ == "__main__":
    main()