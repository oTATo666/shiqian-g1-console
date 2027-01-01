# -*- coding: utf-8 -*-
"""从坐/躺姿态起身，全程监控，不做任何自动干预。

设计原则（来自被用户纠正的教训）
-------------------------------
1. **不加自动保护**。上一次我写了"倾角 >28° 自动退回阻尼"，结果在 20~23°
   就自己打断，掩盖了固件的真实行为，导致我把"它主动收腿"误读成"站不稳"。
   这个脚本只在**人工按 Ctrl+C** 时停止，其余一律只记录。
2. **只读 + 一条运动命令**。除了 --cmd 指定的那一条 SetFsmId，
   不额外发任何指令（Damp 也是可选的，默认不发）。
3. **FSM 3 = Sit（坐）**，不是 Velocity。见 g1_loco_client.py:
       def Sit(self): self.SetFsmId(3)

为什么起身命令要分情况
----------------------
  · Squat2StandUp = 706：预期"脚踩地、膝盖弯 30~40°、躯干基本竖直"的蹲姿
  · Lie2StandUp   = 702：预期"躯干接近平躺、腿伸直或半屈"的躺姿
  发错命令会让固件在错误的初始条件下做大幅动作，可能猛甩或直接扑倒。
  所以用 --cmd 显式指定，不要猜。

用法:
    python scripts/g1_standup.py --cmd 706 --seconds 25
    python scripts/g1_standup.py --cmd 702 --seconds 25
    python scripts/g1_standup.py --cmd 706 --damp-first --dry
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

FSM_NAME = {0: "ZeroTorque", 1: "Damp", 2: "FixStand/蹲", 3: "Sit(坐)", 4: "Stand",
            200: "?", 500: "Start/走跑", 501: "?", 702: "Lie2StandUp",
            706: "Squat2StandUp", 801: "LockStand"}

LOW = {"m": None, "t": 0.0}
BMS = {"m": None, "t": 0.0}


def on_low(m):
    LOW["m"] = m
    LOW["t"] = time.time()


def on_bms(m):
    BMS["m"] = m
    BMS["t"] = time.time()


def snap():
    m = LOW["m"]
    if m is None:
        return None
    q = np.array([float(np.atleast_1d(m.motor_state[i].q)[0]) for i in range(12)])
    tau = np.array([float(np.atleast_1d(m.motor_state[i].tau_est)[0]) for i in range(12)])
    dq = np.array([float(np.atleast_1d(m.motor_state[i].dq)[0]) for i in range(12)])
    rpy = [np.degrees(float(m.imu_state.rpy[k])) for k in range(3)]
    acc = [float(m.imu_state.accelerometer[k]) for k in range(3)]
    return dict(
        q=q, tau=tau, dq=dq,
        roll=rpy[0], pitch=rpy[1], yaw=rpy[2],
        tilt=float(np.hypot(rpy[0], rpy[1])),
        acc_tilt=float(np.degrees(np.arctan2(acc[0], acc[2]))),
        knee=float(abs(tau[3]) + abs(tau[9])),
        hip=float(abs(tau[0]) + abs(tau[6])),
        ank=float(abs(tau[4]) + abs(tau[10])),
    )


def describe(s):
    """把当前姿态翻译成'它现在是什么姿势'，用于判断该发哪条命令。"""
    pelvis = s["pitch"]
    hip = np.degrees(s["q"][0])
    knee = np.degrees(s["q"][3])
    thigh = pelvis + hip
    shank = thigh - knee
    if pelvis < -70:
        pose = "接近平躺"
    elif pelvis < -35:
        pose = "仰坐/后靠"
    elif pelvis < -15:
        pose = "微后倾"
    elif pelvis > 15:
        pose = "前倾"
    else:
        pose = "躯干竖直"
    return f"{pose}（pelvis {pelvis:+.0f}° / 大腿 {thigh:+.0f}° / 小腿 {shank:+.0f}°）"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cmd", type=int, required=False, default=None,
                    help="要发的 FSM 号：706=Squat2StandUp 702=Lie2StandUp 500=Start 4=Stand")
    ap.add_argument("--damp-first", action="store_true",
                    help="先发 Damp(1) 松一下再发 --cmd（默认不发，避免姿态垮掉）")
    ap.add_argument("--seconds", type=float, default=25.0)
    ap.add_argument("--interval", type=float, default=0.4)
    ap.add_argument("--dry", action="store_true", help="只看状态，不发任何命令")
    args = ap.parse_args()

    ChannelFactoryInitialize(0)
    ChannelSubscriber("rt/lowstate", LowState_).Init(on_low, 10)
    ChannelSubscriber("rt/lf/bmsstate", BmsState_).Init(on_bms, 10)

    t0 = time.time()
    while time.time() - t0 < 5.0 and LOW["m"] is None:
        time.sleep(0.05)
    if LOW["m"] is None:
        sys.exit("没收到 rt/lowstate —— 检查网线 / 网段 / 机器人电源")

    loco = LocoClient()
    loco.SetTimeout(10.0)
    loco.Init()
    code, f0 = loco.GetFsmId()

    s = snap()
    soc = int(getattr(BMS["m"], "soc", -1)) if BMS["m"] is not None else -1

    print("=" * 100)
    print("起步状态")
    print("-" * 100)
    print(f"FSM = {f0}（{FSM_NAME.get(f0, '?')}）      电量 SOC = {soc}%")
    print(f"姿态 = {describe(s)}")
    print(f"倾角 = {s['tilt']:.1f}°   （IMU pitch {s['pitch']:+.1f}° / acc 反算 {s['acc_tilt']:+.1f}°）")
    print(f"关节：髋L {s['q'][0]:+.3f}  膝L {s['q'][3]:+.3f}  踝L {s['q'][4]:+.3f}")
    print(f"力矩：髋 {s['hip']:.1f}  膝 {s['knee']:.1f}  踝 {s['ank']:.1f}  N·m")

    # 姿态 vs 命令的匹配检查
    print()
    print("姿态 / 命令 匹配检查")
    print("-" * 100)
    if args.cmd == 706:
        hip_deg = np.degrees(s["q"][0])
        ok_pose = (-60 < hip_deg < 10) and s["pitch"] > -40
        print(f"  706 Squat2StandUp 要求：脚踩地、髋 -60~0°、躯干不要过度后仰")
        print(f"  当前髋 {hip_deg:+.0f}°、pelvis {s['pitch']:+.0f}°  →  "
              f"{'基本匹配' if ok_pose else '⚠ 不太匹配，固件可能做大幅修正动作'}")
    elif args.cmd == 702:
        print(f"  702 Lie2StandUp 要求：躯干接近平躺、腿伸直或半屈")
        print(f"  当前 pelvis {s['pitch']:+.0f}°  →  "
              f"{'匹配' if s['pitch'] < -35 else '⚠ 躯干不够平，可能不匹配'}")
    else:
        print("  未指定 / 其他命令，跳过匹配检查")

    if soc >= 0 and soc < 20:
        print(f"\n  ⚠ 电量仅 {soc}%，起身是大电流动作，低压会自动降功率甚至保护性下蹲")

    if args.dry or args.cmd is None:
        print("\n[dry] 只读模式，没有发送任何运动命令。")
        print("=" * 100)
        return

    print()
    print("=" * 100)
    print(f"即将发送：" + (f"Damp(1) → " if args.damp_first else "") + f"SetFsmId({args.cmd})"
          f"（{FSM_NAME.get(args.cmd, '?')}）")
    print("⚠ 本轮**不做任何自动保护/自动退回**，只在 Ctrl+C 时停止记录。")
    print("⚠ 人必须在场，手放在急停/遥控器上。3 秒后执行…")
    print("=" * 100)
    for k in (3, 2, 1):
        print(f"  {k}…")
        time.sleep(1.0)

    if args.damp_first:
        rc = loco.SetFsmId(1)
        print(f"  Damp(1) 返回 code={rc}，等 1.0 s")
        time.sleep(1.0)

    rc = loco.SetFsmId(int(args.cmd))
    print(f"  SetFsmId({args.cmd}) 返回 code={rc}   （0 = 指令被接受）")
    t_send = time.time()

    hdr = (f"{'t':>6} {'FSM':>4} {'':>14} {'pitch':>7} {'acc倾':>7} {'倾角':>6} "
           f"{'髋L':>7} {'膝L':>6} {'踝L':>7} {'膝tau':>7} {'髋tau':>7} {'|dq|max':>8}")
    print()
    print(hdr)
    print("-" * len(hdr))

    rows = []
    fsm_seq = []
    last_print = -1.0
    last_fsm = f0

    try:
        while time.time() - t_send < args.seconds:
            s = snap()
            if s is None:
                time.sleep(0.02)
                continue
            el = time.time() - t_send
            _, f = loco.GetFsmId()
            if f != last_fsm:
                fsm_seq.append((el, last_fsm, f))
                print(f"  ★★ FSM {last_fsm}({FSM_NAME.get(last_fsm,'?')}) "
                      f"→ {f}({FSM_NAME.get(f,'?')})  @ {el:.2f}s")
                last_fsm = f

            rows.append(dict(t=el, fsm=f, **s))

            if el - last_print >= args.interval:
                last_print = el
                if s["knee"] > 15:
                    note = "承重!"
                elif abs(s["q"][3]) > 1.5:
                    note = "腿收起"
                elif s["tilt"] > 30:
                    note = "还没起"
                else:
                    note = ""
                print(f"{el:>6.2f} {str(f):>4} {note:>14} {s['pitch']:>+7.1f} "
                      f"{s['acc_tilt']:>+7.1f} {s['tilt']:>6.1f} "
                      f"{s['q'][0]:>+7.3f} {s['q'][3]:>+6.2f} {s['q'][4]:>+7.3f} "
                      f"{s['knee']:>7.1f} {s['hip']:>7.1f} "
                      f"{float(np.abs(s['dq']).max()):>8.3f}")
            time.sleep(0.02)
    except KeyboardInterrupt:
        print("\n手动中断（没有发任何停止命令，机器人保持当前状态）")

    # ---------------------------------------------------------------- 复盘
    print()
    print("=" * 100)
    print("复盘")
    print("=" * 100)
    if len(rows) < 5:
        print("采样太少，看不出东西")
        return

    P = np.array([r["pitch"] for r in rows])
    KN = np.array([r["knee"] for r in rows])
    TILT = np.array([r["tilt"] for r in rows])
    FS = [r["fsm"] for r in rows]

    if fsm_seq:
        print("FSM 变化：")
        for t, a, b in fsm_seq:
            print(f"  {t:>6.2f}s  {a}({FSM_NAME.get(a,'?')}) → {b}({FSM_NAME.get(b,'?')})")
    else:
        print(f"全程 FSM 保持 {FS[-1]}，命令**没被固件接受或没生效**")

    print()
    n = len(rows)
    seg = max(1, n // 6)
    print(f"{'时段(s)':>12}{'FSM':>6}{'pitch':>9}{'倾角':>8}{'膝tau':>9}{'髋L':>9}{'特征':>14}")
    for i in range(0, n, seg):
        blk = rows[i:i + seg]
        if not blk:
            continue
        p = np.mean([r["pitch"] for r in blk])
        tl = np.mean([r["tilt"] for r in blk])
        k = np.mean([r["knee"] for r in blk])
        h = np.mean([r["q"][0] for r in blk])
        feat = ("承重站立" if k > 15 and tl < 20 else
                "在动" if np.std([r["pitch"] for r in blk]) > 1.5 else
                "锁定未动")
        print(f"{blk[0]['t']:>5.1f}-{blk[-1]['t']:>5.1f}"
              f"{str(blk[-1]['fsm']):>6}{p:>+9.1f}{tl:>8.1f}{k:>9.1f}{h:>+9.2f}{feat:>14}")

    print()
    print(f"pitch   : {P.min():+.1f}° ~ {P.max():+.1f}°  末值 {P[-1]:+.1f}°  "
          f"(变化 {P[-1] - P[0]:+.1f}°)")
    print(f"倾角    : 最小 {TILT.min():.1f}°   末值 {TILT[-1]:.1f}°")
    print(f"膝力矩  : 峰值 {KN.max():.1f} N·m   末值 {KN[-1]:.1f} N·m")

    print()
    print("判读：")
    if not fsm_seq:
        print("  ✗ FSM 没有变化 → 这条命令在当前姿态下**不被接受**。")
        print("    换一条（706 ↔ 702），或者先 Damp 让它松掉再由人扶成标准蹲姿。")
    elif TILT[-1] < 15 and KN[-1] > 15:
        print(f"  ✓ 起来了：倾角收敛到 {TILT[-1]:.1f}°，膝力矩 {KN[-1]:.1f} N·m 在真承重。")
        print("    → 下一步可以做平衡验证（看 pitch 标准差是否 > 0.5，说明有主动修正）")
    elif TILT[-1] > 30:
        print(f"  ✗ 仍然倒着（倾角 {TILT[-1]:.1f}°）。看 FSM 有没有跳回 1/3 —— 跳回说明固件放弃。")
    else:
        print(f"  ? 中间态：倾角 {TILT[-1]:.1f}°，膝力矩 {KN[-1]:.1f} N·m。看上面的分段表判断。")

    if KN.max() > 15:
        print(f"  ✓ 出现过真承重（膝峰值 {KN.max():.1f} N·m），说明电机有劲儿、地面也没问题")
    else:
        print(f"  ✗ 全程膝力矩 < 15 N·m（峰值 {KN.max():.1f}），腿始终没扛重量")
    print("=" * 100)


if __name__ == "__main__":
    main()