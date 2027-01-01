# -*- coding: utf-8 -*-
"""承重判别实验：松吊带的瞬间，腿力矩会不会跳升？

为什么这个实验是决定性的
------------------------
FSM 2/4 都会"主动维持关节角"，所以光看力矩小 + 姿态稳，
无法区分下面两种情况：
  (a) 脚踩实地面，腿在承重，力矩只用来微调平衡
  (b) 吊带承担了大部分重量，腿只是在维持姿势

判别方法：**在机器人保持 FSM 4 的情况下，让人把吊带松开（不是拆掉，只是放到松弛）**。
  · 如果原本是 (b)：吊带一松，重量压到脚上，膝/踝力矩会**明显跳升**，
    可能伴随站高小幅下降、倾角短暂变化后收敛。
  · 如果原本是 (a)：吊带松开后力矩**基本不变**（本来就在承重）。

判定阈值
--------
  · 踝 pitch 力矩（左右合计）> 25 N·m  → 强承重证据
  · 膝 力矩（左右合计）> 12 N·m        → 承重证据
  · 变化幅度 > 50% 且方向为"上升"      → 之前是吊带承重

用法:
    python scripts/g1_load_test.py --seconds 60
然后按提示：前 20 秒保持吊带不动（记基线），听到提示后松吊带，后 40 秒看变化。
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pipeline.reception.robot import G1Link  # noqa: E402


def sample(link):
    with link._lock:
        ls = link._low_state
    if ls is None:
        return None
    q = np.array([float(np.atleast_1d(ls.motor_state[i].q)[0]) for i in range(12)])
    tau = np.array([float(np.atleast_1d(ls.motor_state[i].tau_est)[0]) for i in range(12)])
    rpy = [np.degrees(float(ls.imu_state.rpy[k])) for k in range(3)]
    dq = np.array([float(np.atleast_1d(ls.motor_state[i].dq)[0]) for i in range(12)])
    return {
        "q": q, "tau": tau, "rpy": rpy,
        "tilt": float(np.hypot(rpy[0], rpy[1])),
        "hip": abs(tau[0]) + abs(tau[6]),
        "knee": abs(tau[3]) + abs(tau[9]),
        "ank": abs(tau[4]) + abs(tau[10]),
        "dq_max": float(np.abs(dq).max()),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--baseline", type=float, default=20.0, help="松吊带前的基线时长")
    ap.add_argument("--iface", default="auto")
    args = ap.parse_args()

    link = G1Link(iface=args.iface, dry_run=False)
    link.connect()
    time.sleep(1.0)
    _, fsm = link.mode()
    st = link._refresh()

    print("=" * 74)
    print(f"当前：FSM={fsm}  倾角 {st.tilt_deg:.1f}°  SOC {st.soc}%  电压 {st.battery:.1f}V")
    if fsm != 4:
        print(f"⚠ FSM 不是 4（站立），当前 {fsm}。请先确认机器人在站立态再跑这个实验。")
    print("=" * 74)
    print("\n实验步骤：")
    print(f"  阶段 1（前 {args.baseline:.0f} 秒）：【什么都不要动】，记录吊带紧绷时的基线")
    print(f"  阶段 2（后 {args.seconds - args.baseline:.0f} 秒）：【慢慢松开吊带】，只放到松弛")
    print("           不要拆掉吊带，只让它在危急时还能接住")
    print("           松的过程中人不要离开，手留在吊带附近\n")

    rows = []
    t0 = time.time()
    phase2_announced = False
    print(f"{'t(s)':>5} {'阶段':>6} {'pitch':>7} {'髋':>6} {'膝':>6} {'踝':>6} {'dq':>7} {'SOC':>4}")
    print("-" * 62)

    while time.time() - t0 < args.seconds:
        s = sample(link)
        if s is None:
            time.sleep(0.2)
            continue
        el = time.time() - t0
        phase = 1 if el < args.baseline else 2
        if phase == 2 and not phase2_announced:
            print("\n" + "★" * 30)
            print("★ 现在开始松吊带！我在盯着。")
            print("★" * 30 + "\n")
            phase2_announced = True

        soc = link._refresh().soc
        print(f"{el:>5.1f} {'基线' if phase == 1 else '松带':>6} "
              f"{s['rpy'][1]:>7.1f} {s['hip']:>6.1f} {s['knee']:>6.1f} "
              f"{s['ank']:>6.1f} {s['dq_max']:>7.3f} {str(soc):>4}")
        rows.append(dict(t=el, phase=phase, **{k: s[k] for k in
                                                ("tilt", "hip", "knee", "ank", "dq_max")}))
        time.sleep(0.5)

    print("\n" + "=" * 74)
    print("结果分析")
    print("=" * 74)

    p1 = [r for r in rows if r["phase"] == 1]
    p2 = [r for r in rows if r["phase"] == 2]
    if not p1 or not p2:
        print("数据不足")
        return

    def avg(rs, k):
        return float(np.mean([r[k] for r in rs]))

    print(f"{'指标':<10}{'基线(吊带紧绷)':>16}{'松带后':>12}{'变化':>12}")
    for k, label in (("hip", "髋力矩"), ("knee", "膝力矩"), ("ank", "踝力矩"),
                     ("tilt", "倾角"), ("dq_max", "最大角速度")):
        a, b = avg(p1, k), avg(p2, k)
        if a > 1e-6:
            pct = (b - a) / a * 100
            print(f"{label:<10}{a:>16.2f}{b:>12.2f}{pct:>+11.0f}%")
        else:
            print(f"{label:<10}{a:>16.2f}{b:>12.2f}{'—':>12}")

    knee1, knee2 = avg(p1, "knee"), avg(p2, "knee")
    ank1, ank2 = avg(p1, "ank"), avg(p2, "ank")
    tilt2 = avg(p2, "tilt")

    print()
    print("判读：")
    if knee2 > 12 or ank2 > 25:
        print("  ✓ 腿在承重（力矩已达到支撑 35 kg 的量级）")
        if knee2 > knee1 * 1.5:
            print("  ✓ 且松带后明显上升 → 之前**确实主要靠吊带**，现在脚真正受力了")
        print("  → 可以进入走路闭环。但仍建议保留吊带兜底，先超低速试。")
    elif knee2 > knee1 * 1.5 or ank2 > ank1 * 1.5:
        print("  △ 松带后力矩明显上升，但绝对量级仍偏低。")
        print("  → 腿在承重，但可能吊带仍未完全松弛，或机器人没有真正坐到脚上。")
        print("  → 建议再松一点，或检查脚底是否完全贴地。")
    else:
        print("  ✗ 松带后力矩几乎没变，且量级很低。")
        print("  → 两种可能：")
        print("    (1) 吊带仍然承担大部分重量（腿只是维持姿势）")
        print("    (2) 脚虽然触地，但体重压在吊架的机械限位上")
        print("  → 【不要】做走路测试。请把吊架整体再放低 3~5 cm，让吊带彻底松弛后重测。")

    if tilt2 > 20:
        print(f"  ⚠ 松带后倾角 {tilt2:.1f}° 偏大，重心可能不稳，暂不要走路。")
    if avg(p2, "dq_max") > 0.5:
        print(f"  ⚠ 松带后最大角速度 {avg(p2, 'dq_max'):.2f} rad/s，机器人可能在晃。")

    print("=" * 74)


if __name__ == "__main__":
    main()