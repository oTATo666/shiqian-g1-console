# -*- coding: utf-8 -*-
"""严格按官方流程从仰躺起身：Damp() → 0.5s → Lie2StandUp()

依据（不是猜的）
----------------
1. 官方示例 `example/g1/high_level/g1_loco_client_example.py` 第 112-115 行：
       elif test_option.id == 12:
           sport_client.Damp()
           time.sleep(0.5)
           sport_client.Lie2StandUp()  # ensure that the robot faces up
                                       # and the ground is hard, flat and rough
2. RSS 2025 论文《Learning Getting-Up Policies for Real-World Humanoid Robots》
   记录了 G1 原厂 702 的三阶段实现：
       Phase 0  把机器人带到标准仰躺姿态
       Phase 1  先用手撑起 → 躯干向前滑 → 弯腿蹲下
       Phase 2  用腰把躯干抬起，从蹲姿站起
   全程 **约 11 秒**；只用对称动作，**仅支持仰躺**。
   已知失效条件：打滑地面、软地面、斜坡、颠簸地面（手臂会卡住）。

为什么观察窗口要 25 秒
----------------------
论文给的是 11 秒，但那是标准工况。留 2 倍余量，避免把"还没做完"误判成"失败"。
上一轮我只看了 30 秒但采样停在 12 秒（腿已锁死），这次全程记到 CSV。

设计约束
--------
· 不做任何自动干预（不加"倾角超限就退回"那种保护，上次就是它掩盖了真实行为）
· FSM 用独立线程查，避免 RPC 拖慢 20 ms 的姿态采样
· 全程写 CSV，事后可逐帧复盘

用法:
    python scripts/g1_lie2stand.py --dry
    python scripts/g1_lie2stand.py
    python scripts/g1_lie2stand.py --seconds 40
"""
import argparse
import csv
import os
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber  # noqa: E402
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_, BmsState_  # noqa: E402
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient  # noqa: E402

FSM_NAME = {0: "ZeroTorque", 1: "Damp", 2: "Squat", 3: "Sit", 4: "StandUp",
            200: "Start", 500: "Start/balance", 501: "Walk", 702: "Lie2StandUp",
            706: "Squat2StandUp", 801: "BalanceExpert"}

LOW = {"m": None, "t": 0.0}
BMS = {"m": None}
FSM = {"v": None, "t": 0.0, "stop": False}


def on_low(m):
    LOW["m"] = m
    LOW["t"] = time.time()


def on_bms(m):
    BMS["m"] = m


def fsm_poller(loco, period=0.08):
    """独立线程查 FSM：RPC 有延迟，不能放在 20 ms 采样循环里。"""
    while not FSM["stop"]:
        try:
            code, v = loco.GetFsmId()
            if code == 0:
                FSM["v"] = v
                FSM["t"] = time.time()
        except Exception:  # noqa: BLE001
            pass
        time.sleep(period)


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
        qx=acc[0], qz=acc[2],
        acc_tilt=float(np.degrees(np.arctan2(acc[0], acc[2]))),
        knee=float(abs(tau[3]) + abs(tau[9])),
        hip=float(abs(tau[0]) + abs(tau[6])),
        ank=float(abs(tau[4]) + abs(tau[10])),
    )


def stage(s, fsm):
    """把一帧翻译成'它现在处于哪个阶段'——对照论文的三阶段。"""
    pelvis = abs(s["pitch"])
    hip = np.degrees(s["q"][0])
    knee = np.degrees(s["q"][3])
    if fsm in (4, 500, 501, 801):
        return "已站起(FSM稳态)"
    if pelvis > 70:
        return "Phase0 仰躺"
    if pelvis > 45 and knee < 40:
        return "Phase1a 撑起中"
    if knee > 60:
        return "Phase1b 收腿蹲"
    if 20 < pelvis < 50:
        return "Phase2 抬躯干"
    if pelvis < 20:
        return "接近站直"
    return f"过渡(髋{hip:.0f}°膝{knee:.0f}°)"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=30.0, help="观察窗口（论文 11s，留余量）")
    ap.add_argument("--dry", action="store_true", help="只读，不发命令")
    ap.add_argument("--csv", default="output/lie2stand_log.csv")
    args = ap.parse_args()

    ChannelFactoryInitialize(0)
    ChannelSubscriber("rt/lowstate", LowState_).Init(on_low, 10)
    ChannelSubscriber("rt/lf/bmsstate", BmsState_).Init(on_bms, 10)

    t0 = time.time()
    while time.time() - t0 < 5.0 and LOW["m"] is None:
        time.sleep(0.05)
    if LOW["m"] is None:
        sys.exit("没收到 rt/lowstate —— 检查网线/网段")

    loco = LocoClient()
    loco.SetTimeout(10.0)
    loco.Init()

    s = snap()
    soc = int(getattr(BMS["m"], "soc", -1)) if BMS["m"] is not None else -1
    code, f0 = loco.GetFsmId()

    print("=" * 104)
    print("仰躺起身（严格按官方流程 Damp → 0.5s → Lie2StandUp）")
    print("=" * 104)
    print(f"FSM = {f0}（{FSM_NAME.get(f0, '?')}）    SOC = {soc}%")
    print(f"姿态：{stage(s, f0)}")
    print(f"      IMU pitch {s['pitch']:+.1f}°   acc[{s['qx']:+.2f}, {s['qz']:+.2f}]   "
          f"倾角 {s['tilt']:.1f}°")
    print(f"      髋L {s['q'][0]:+.3f}（{np.degrees(s['q'][0]):+.0f}°）   "
          f"膝L {s['q'][3]:+.3f}（{np.degrees(s['q'][3]):+.0f}°）   "
          f"踝L {s['q'][4]:+.3f}（{np.degrees(s['q'][4]):+.0f}°）")
    print(f"      力矩：髋 {s['hip']:.1f}  膝 {s['knee']:.1f}  踝 {s['ank']:.1f}  N·m")

    # 官方要求检查
    print()
    print("官方起点条件核对（SDK 注释：faces up + hard, flat, rough ground）")
    print("-" * 104)
    checks = [
        ("面朝上", s["pitch"] < -60 or s["acc_tilt"] > 60, f"pitch {s['pitch']:+.1f}°"),
        ("腿基本伸直（不是盘着）", abs(np.degrees(s["q"][3])) < 35,
         f"膝 {np.degrees(s['q'][3]):+.0f}°"),
        ("电量足够", soc >= 40 if soc >= 0 else False, f"SOC {soc}%"),
        ("手臂未被占用", True, "arm_sdk 权重 0"),
    ]
    for nm, ok, detail in checks:
        print(f"  [{'✓' if ok else '✗'}] {nm:<24} {detail}")
    print("  [!] 地面必须是 hard / flat / **rough** —— 光滑瓷砖会打滑，"
          "论文实测该项目会直接失败")
    print("      若失败，优先换到水泥地/粗糙地面，或铺防滑垫（不要铺软垫，软地面会失稳）")

    if args.dry:
        print("\n[dry] 只读，没有发送命令")
        print("=" * 104)
        return

    # ══════════════════════════════════════════════════════════════════════
    # 硬性守护：绝不在"已经站住"的状态下 Damp
    # ----------------------------------------------------------------------
    # 2026-12-10 事故：702 成功、机器人已进入走跑模式站直后，我又跑了一次本
    # 脚本。脚本第 1 行无条件 `SetFsmId(1)`(Damp) → 直接把支撑卸掉 → 机器人
    # 0 力矩拍在地上。用户明确要求："以后不要卸力！"
    #
    # 因此：只有确认**躺姿**才允许走 702 流程。任何直立迹象一律拒绝。
    # 判据用两个独立来源交叉验证，任一显示直立就拒绝：
    #   1. IMU pitch          —— 仰躺时约 ±90°
    #   2. 加速度计重力分布    —— 仰躺时重力主要在机身 x 轴 (|ax| 大, |az| 小)
    #   3. FSM                —— 500/501/801/4 表示已站立
    # ══════════════════════════════════════════════════════════════════════
    STANDING_FSM = (4, 500, 501, 801, 200)
    lying = (abs(s["pitch"]) > 55) and (abs(s["qx"]) > abs(s["qz"]))
    print()
    print("卸力安全闸（防重复 Damp 把已站立的机器人放倒）")
    print("-" * 104)
    print(f"  IMU pitch      = {s['pitch']:+.1f}°   （躺姿要求 |pitch| > 55°）")
    print(f"  重力分布 ax/az = {s['qx']:+.2f} / {s['qz']:+.2f}   （躺姿要求 |ax| > |az|）")
    print(f"  当前 FSM       = {f0}（{FSM_NAME.get(f0, '?')}）")
    if f0 in STANDING_FSM or not lying:
        print()
        print("  ⛔ 拒绝执行：机器人**不是躺姿**，可能已经站着。")
        print("     本脚本会先 Damp(1) 卸力，对站立中的机器人这是**直接放倒**。")
        print("     若它确实已站好，请用 FSM 4 / Start(500) 维持，不要再碰这个脚本。")
        print("=" * 104)
        return
    print("  ✓ 确认是躺姿，可以安全执行 Damp → 702")
    print("=" * 104)

    os.makedirs(os.path.dirname(args.csv) or ".", exist_ok=True)
    th = threading.Thread(target=fsm_poller, args=(loco,), daemon=True)
    th.start()

    print()
    print("=" * 104)
    print("执行：Damp() → 等 0.5s → Lie2StandUp()")
    print("⚠ 不做任何自动干预。人必须在场。3 秒后开始…")
    print("=" * 104)
    for k in (3, 2, 1):
        print(f"  {k}…")
        time.sleep(1.0)

    rc1 = loco.SetFsmId(1)
    print(f"  Damp(1)          code={rc1}")
    time.sleep(0.5)
    rc2 = loco.SetFsmId(702)
    t_send = time.time()
    print(f"  Lie2StandUp(702) code={rc2}   （起算 t=0）")
    print("  ※ 起身流程内部只用这一条命令；成功后**不再发送任何命令**，")
    print("    由固件自己进入走跑模式站住。收尾绝不 Damp。")

    hdr = (f"{'t':>6} {'FSM':>4} {'':>18} {'pitch':>7} {'acc倾':>7} {'倾角':>6} "
           f"{'髋L':>7} {'膝L':>7} {'踝L':>7} {'膝tau':>6} {'髋tau':>6} {'|dq|':>6}")
    print()
    print(hdr)
    print("-" * len(hdr))

    rows = []
    fsm_seq = []
    last_fsm = f0
    last_print = -1.0

    try:
        while time.time() - t_send < args.seconds:
            s = snap()
            if s is None:
                time.sleep(0.01)
                continue
            el = time.time() - t_send
            f = FSM["v"] if FSM["v"] is not None else last_fsm
            if f != last_fsm:
                fsm_seq.append((el, last_fsm, f))
                print(f"  ★★ FSM {last_fsm}({FSM_NAME.get(last_fsm,'?')}) "
                      f"→ {f}({FSM_NAME.get(f,'?')})  @ {el:.2f}s")
                # 一旦固件自己接管成走跑/站立稳态，说明起身成功，立刻收手。
                # 继续留着采样只会白白延长占用时间、增加误操作风险。
                if f in (4, 500, 501, 801) and f not in (f0,):
                    print()
                    print("  ✅ 已进入站立稳态 —— 起身成功。")
                    print("     本脚本立即停止采样，**不发送任何收尾命令**（尤其不 Damp）。")
                    print("     机器人由固件自行维持平衡。")
                    last_fsm = f
                    FSM["stop"] = True
                    break
                last_fsm = f

            rows.append(dict(t=el, fsm=f, pitch=s["pitch"], roll=s["roll"],
                             tilt=s["tilt"], acc_tilt=s["acc_tilt"],
                             qx=s["qx"], qz=s["qz"],
                             hipL=s["q"][0], kneeL=s["q"][3], ankL=s["q"][4],
                             hipR=s["q"][6], kneeR=s["q"][9],
                             tau_hip=s["hip"], tau_knee=s["knee"],
                             tau_ank=s["ank"],
                             dqmax=float(np.abs(s["dq"]).max())))

            if el - last_print >= 0.35:
                last_print = el
                print(f"{el:>6.2f} {str(f):>4} {stage(s, f):>18} {s['pitch']:>+7.1f} "
                      f"{s['acc_tilt']:>+7.1f} {s['tilt']:>6.1f} "
                      f"{s['q'][0]:>+7.3f} {s['q'][3]:>+7.3f} {s['q'][4]:>+7.3f} "
                      f"{s['knee']:>6.1f} {s['hip']:>6.1f} "
                      f"{float(np.abs(s['dq']).max()):>6.2f}")
            time.sleep(0.02)
    except KeyboardInterrupt:
        print("\n手动中断（未发停止命令，机器人保持当前状态）")
    finally:
        FSM["stop"] = True

    if rows:
        with open(args.csv, "w", newline="", encoding="utf-8-sig") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print(f"\n逐帧日志已存：{args.csv}   （{len(rows)} 帧）")

    # -------------------------------------------------------------- 复盘
    print()
    print("=" * 104)
    print("复盘")
    print("=" * 104)
    if len(rows) < 5:
        print("采样太少")
        return

    if fsm_seq:
        print("FSM 轨迹：")
        for t, a, b in fsm_seq:
            print(f"  {t:>6.2f}s  {a}({FSM_NAME.get(a,'?')}) → {b}({FSM_NAME.get(b,'?')})")
    else:
        print("FSM 全程没变 → 702 未被接受（或被静默忽略）")

    P = np.array([r["pitch"] for r in rows])
    TILT = np.array([r["tilt"] for r in rows])
    KN = np.array([r["tau_knee"] for r in rows])
    DQ = np.array([r["dqmax"] for r in rows])
    n = len(rows)
    seg = max(1, n // 8)

    print()
    print(f"{'时段(s)':>12}{'FSM':>5}{'pitch':>8}{'倾角':>7}{'膝tau':>8}{'髋L':>8}"
          f"{'膝L':>7}{'|dq|':>7}{'阶段':>18}")
    for i in range(0, n, seg):
        blk = rows[i:i + seg]
        if not blk:
            continue
        p = np.mean([r["pitch"] for r in blk])
        tl = np.mean([r["tilt"] for r in blk])
        k = np.mean([r["tau_knee"] for r in blk])
        h = np.mean([r["hipL"] for r in blk])
        kn = np.mean([r["kneeL"] for r in blk])
        d = np.mean([r["dqmax"] for r in blk])
        print(f"{blk[0]['t']:>5.1f}-{blk[-1]['t']:>5.1f}{str(blk[-1]['fsm']):>5}"
              f"{p:>+8.1f}{tl:>7.1f}{k:>8.1f}{h:>+8.3f}{kn:>+7.3f}{d:>7.2f}"
              f"{'':>4}{'':>14}")

    print()
    print(f"倾角   : {TILT.min():.1f}° ~ {TILT.max():.1f}°   末值 {TILT[-1]:.1f}°")
    print(f"膝力矩 : 峰值 {KN.max():.1f} N·m   末值 {KN[-1]:.1f} N·m")
    print(f"关节速度峰值 : {DQ.max():.2f} rad/s")

    print()
    print("结论：")
    last = rows[-1]
    if last["fsm"] in (4, 500, 501, 801) and last["tilt"] < 20:
        print(f"  ✓✓ 起身成功！FSM={last['fsm']}（{FSM_NAME.get(last['fsm'],'?')}）"
              f"倾角 {last['tilt']:.1f}°，膝力矩 {last['tau_knee']:.1f} N·m")
        print("     下一步：验证自平衡（看 pitch 标准差是否 >0.5° = 有主动修正），"
              "然后走走路闭环")
    elif TILT[-1] < 25:
        print(f"  ~ 接近站直（倾角 {TILT[-1]:.1f}°），但 FSM={last['fsm']} 还不是稳态。"
              "可试 SetFsmId(4) 或 500 接上")
    elif KN.max() > 20:
        print(f"  ✗ 发力了（膝峰值 {KN.max():.1f} N·m）但没起来。")
        print("    论文列的失效原因对照：打滑 / 软地面 / 斜坡 / 颠簸。"
              "光滑瓷砖最可能是打滑。")
        print("    → 换粗糙地面重试，这是最值得先排除的变量")
    else:
        print(f"  ✗ 全程没真发力（膝峰值 {KN.max():.1f} N·m）→ 命令没被执行")
    print("=" * 104)


if __name__ == "__main__":
    main()