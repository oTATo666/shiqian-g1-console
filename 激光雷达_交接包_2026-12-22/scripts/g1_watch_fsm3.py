# -*- coding: utf-8 -*-
"""FSM 3 纯观察模式：不干预，只记录固件自己在做什么。

为什么改成"不干预"
------------------
上一次我加了"倾角 >28° 自动退回阻尼"的保护，结果在 20~23° 就手动打断了。
但用户观察到的事实是：**机器人语音播报"阻尼模式"，然后主动把腿收起来悬空**。

这说明：
  · 倾角 20~23° 可能不是"站不稳"，而是它自己选择的行为
  · 膝力矩只有 1.6 N·m，因为**腿根本没踩地**（主动收腿了）
  · 髋屈到 -1.25 rad 不是"蹲下自保"，是**收腿悬空**的姿态

所以之前的判据完全错了。必须重新看：
  · FSM 会不会自己掉回 1（Damp）
  · 倾角是否会持续增大（真摔）还是稳定（主动选择）
  · 腿是先承重再收起来，还是一直没收

本脚本不做任何保护性干预，只记录。人必须在场看护。
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pipeline.reception.robot import G1Link  # noqa: E402

# FSM 3 = Sit（坐），不是 Velocity！
# 依据：unitree_sdk2py/g1/loco/g1_loco_client.py
#     def Sit(self): self.SetFsmId(3)
# 之前写成 "Velocity" 是照抄 rl_sar/config.yaml，与本机固件实际不符。
# 这解释了髋弯到 -1.25 rad（-72°）、姿态锁死、膝力矩只剩 1~5 N·m 的全部现象：
# 它真的在"坐着"。
FSM_NAME = {0: "ZeroTorque", 1: "Damp", 2: "FixStand/蹲", 3: "Sit(坐)", 4: "Stand",
            702: "Lie2Stand", 706: "Squat2Stand", 500: "Start", 801: "LockStand"}


def snap(link):
    with link._lock:
        ls = link._low_state
    if ls is None:
        return None
    q = np.array([float(np.atleast_1d(ls.motor_state[i].q)[0]) for i in range(12)])
    tau = np.array([float(np.atleast_1d(ls.motor_state[i].tau_est)[0]) for i in range(12)])
    dq = np.array([float(np.atleast_1d(ls.motor_state[i].dq)[0]) for i in range(12)])
    rpy = [np.degrees(float(ls.imu_state.rpy[k])) for k in range(3)]
    # 用加速度计独立算倾角（交叉验证 IMU）
    acc = [float(ls.imu_state.accelerometer[k]) for k in range(3)]
    acc_tilt = float(np.degrees(np.arctan2(acc[0], acc[2])))
    return dict(q=q, tau=tau, dq=dq, roll=rpy[0], pitch=rpy[1], yaw=rpy[2],
                tilt=float(np.hypot(rpy[0], rpy[1])), acc_tilt=acc_tilt,
                knee=float(abs(tau[3]) + abs(tau[9])),
                ank=float(abs(tau[4]) + abs(tau[10])),
                hip=float(abs(tau[0]) + abs(tau[6])))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fsm", type=int, default=3)
    ap.add_argument("--seconds", type=float, default=40.0)
    ap.add_argument("--interval", type=float, default=0.5, help="打印间隔")
    ap.add_argument("--iface", default="auto")
    args = ap.parse_args()

    link = G1Link(iface=args.iface, dry_run=False)
    link.connect()
    time.sleep(0.6)
    loco = link._loco_ref()

    s0 = snap(link)
    _, f0 = link.mode()
    st = link._refresh()
    print("=" * 96)
    print(f"起始 FSM={f0}({FSM_NAME.get(f0, '?')})  pitch={s0['pitch']:+.1f}°  "
          f"SOC={st.soc}%  膝tau={s0['knee']:.1f}")
    print("=" * 96)
    print(f"切到 FSM {args.fsm}（{FSM_NAME.get(args.fsm, '?')}），"
          f"纯观察 {args.seconds:.0f}s，**本轮不做任何保护性干预**")
    print("⚠ 人必须看护，随时准备扶住或按急停\n")

    loco.Damp()
    time.sleep(1.0)
    try:
        loco.SetFsmId(int(args.fsm))
        print(f"已发送 SetFsmId({args.fsm})\n")
    except Exception as e:  # noqa: BLE001
        print(f"SetFsmId 异常：{e}")
        return

    hdr = (f"{'t':>5} {'FSM':>4} {'记录':>16} {'pitch':>7} {'acc倾':>7} {'倾角':>6} "
           f"{'髋L':>7} {'膝L':>6} {'踝L':>7} {'膝tau':>6} {'踝tau':>6} {'dq':>6}")
    print(hdr)
    print("-" * len(hdr))

    rows = []
    fsm_changes = []
    t0 = time.time()
    last = -1.0
    last_fsm = None

    try:
        while time.time() - t0 < args.seconds:
            s = snap(link)
            if s is None:
                time.sleep(0.05)
                continue
            _, f = link.mode()
            el = time.time() - t0

            if last_fsm is not None and f != last_fsm:
                fsm_changes.append((el, last_fsm, f))
                print(f"  ★★ FSM 变化 {last_fsm}({FSM_NAME.get(last_fsm,'?')}) "
                      f"→ {f}({FSM_NAME.get(f,'?')})  @ {el:.1f}s")
            last_fsm = f

            rows.append(dict(t=el, fsm=f, **{k: s[k] for k in
                                             ("q", "tau", "pitch", "tilt", "acc_tilt",
                                              "knee", "ank", "hip", "dq")}))

            if el - last >= args.interval:
                last = el
                note = ""
                if abs(s["q"][3]) > 1.5:
                    note = "腿收起来了"
                elif s["knee"] > 15:
                    note = "腿在承重"
                print(f"{el:>5.1f} {str(f):>4} {note:>16} {s['pitch']:>+7.1f} "
                      f"{s['acc_tilt']:>+7.1f} {s['tilt']:>6.1f} "
                      f"{s['q'][0]:>+7.3f} {s['q'][3]:>+6.2f} {s['q'][4]:>+7.3f} "
                      f"{s['knee']:>6.1f} {s['ank']:>6.1f} "
                      f"{np.abs(s['dq']).max():>6.3f}")

            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\n手动中断")

    print("\n" + "=" * 96)
    print("时间线还原")
    print("=" * 96)
    if len(rows) < 5:
        print("数据太少")
        return

    Q = np.array([r["q"] for r in rows])
    T = np.array([r["tau"] for r in rows])
    pitch = np.array([r["pitch"] for r in rows])
    knee_tau = np.array([r["knee"] for r in rows])

    print(f"共 {len(rows)} 帧 / {rows[-1]['t']:.1f}s")

    if fsm_changes:
        print("\nFSM 切换事件：")
        for t, a, b in fsm_changes:
            print(f"  {t:>5.1f}s  {a}({FSM_NAME.get(a,'?')}) → {b}({FSM_NAME.get(b,'?')})")
    else:
        print(f"\n全程保持 FSM {rows[-1]['fsm']}，没有自行切走")

    # 分阶段看：按 5 秒切片
    print(f"\n{'时段':>10}{'pitch均值':>11}{'膝tau均值':>11}{'髋L均值':>10}{'阶段特征':>16}")
    n = len(rows)
    for i in range(0, n, max(1, n // 8)):
        seg = rows[i:i + max(1, n // 8)]
        if not seg:
            continue
        p = np.mean([r["pitch"] for r in seg])
        k = np.mean([r["knee"] for r in seg])
        h = np.mean([r["q"][0] for r in seg])
        feat = ("屈腿悬空" if h < -0.8 else "承重站立" if k > 10 else "轻支撑")
        print(f"{seg[0]['t']:>4.0f}-{seg[-1]['t']:>4.0f}s{p:>11.1f}{k:>11.1f}"
              f"{h:>10.2f}{feat:>16}")

    print(f"\n倾角：min {pitch.min():.1f}°  max {pitch.max():.1f}°  "
          f"末值 {pitch[-1]:.1f}°")
    print(f"膝tau：min {knee_tau.min():.1f}  max {knee_tau.max():.1f}  "
          f"末值 {knee_tau[-1]:.1f}")
    print()
    print("关键判断：")
    if fsm_changes:
        print("  ★ 固件自行切换了 FSM → 说明它有自己的安全判断逻辑")
        print("    这是重要信息：可能它认为当前条件不适合进入此模式")
    if knee_tau.max() > 15:
        print(f"  ✓ 曾出现承重（膝tau峰值 {knee_tau.max():.1f} N·m）")
    if abs(Q[-1, 3]) > 1.5:
        print("  ★ 最终腿是收起来的 → 它主动放弃站立")
    print("=" * 96)


if __name__ == "__main__":
    main()