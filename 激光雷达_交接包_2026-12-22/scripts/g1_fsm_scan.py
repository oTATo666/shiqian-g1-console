# -*- coding: utf-8 -*-
"""扫描 FSM：在吊架保护下逐个试 SetFsmId，找出哪个才是"站立"。

背景（实测踩出来的）
--------------------
在本机固件上：
  · FSM 0 = ZeroTorque（软腿）
  · FSM 1 = Damp（阻尼）
  · FSM 2 = FixStand —— 但实测目标是 髋 -2.25 / 膝 +2.50 rad，
            这是**蹲姿（squat）**，不是站立！
  · FSM 500/501 在这台机器上也试过（旧常量表里有），但没验证过

而 rl_sar 的 config.yaml 写的是 Velocity=3。
LocoClient 还有 StandUp2Squat / HighStand / LowStand / BalanceStand 等方法，
说明这台固件的站立语义可能分散在几个 FSM 里。

本脚本按候选表逐个尝试，每次都记录：
  · 是否接受（FSM 真的变了）
  · 变完后的腿部姿态（髋/膝角度）
  · 是否接近"直立"（髋≈-0.1~-0.3、膝≈0.2~0.3、倾角<12°）

安全
----
· 必须吊架
· 每次切换前先 Damp，切换后观察 4 秒
· 姿态明显不对就立刻 Damp 回来
· 全程可 Ctrl-C
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pipeline.reception.robot import G1Link  # noqa: E402

# 候选 FSM。按"最可能是站立"的顺序排。
# 说明：数值来自 rl_sar config.yaml + 旧常量表 + 常见固件约定。
CANDIDATES = [
    (2, "FixStand（已知=蹲姿，作基线对照）"),
    (4, "常见固件：站立/平衡站"),
    (200, "旧常量表：站立相关"),
    (500, "旧常量表：主运控/Start"),
    (501, "旧常量表：站立相关"),
    (801, "旧常量表：LockStand"),
    (706, "旧常量表：Squat2StandUp"),
    (702, "旧常量表：Lie2StandUp"),
]

# 站立判据（G1 直立的典型腿部角度）
STAND_HIP = (-0.35, 0.05)     # 髋 pitch 合理区间
STAND_KNEE = (0.05, 0.55)     # 膝 合理区间
STAND_TILT = 12.0             # 倾角上限


def leg_q(link):
    with link._lock:
        ls = link._low_state
    if ls is None:
        return None
    return np.array([float(np.atleast_1d(ls.motor_state[i].q)[0]) for i in range(12)])


def imu_tilt(link):
    with link._lock:
        ls = link._low_state
    if ls is None:
        return None
    rpy = ls.imu_state.rpy
    return float(np.rad2deg(np.hypot(float(rpy[0]), float(rpy[1]))))


def snapshot(link):
    q = leg_q(link)
    tilt = imu_tilt(link)
    _, fsm = link.mode()
    return q, tilt, fsm


def is_standing(q, tilt):
    if q is None or tilt is None:
        return False
    hip_ok = STAND_HIP[0] <= q[0] <= STAND_HIP[1] and STAND_HIP[0] <= q[6] <= STAND_HIP[1]
    knee_ok = STAND_KNEE[0] <= q[3] <= STAND_KNEE[1] and STAND_KNEE[0] <= q[9] <= STAND_KNEE[1]
    return hip_ok and knee_ok and tilt < STAND_TILT


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--observe", type=float, default=4.0)
    ap.add_argument("--iface", default="auto")
    args = ap.parse_args()

    link = G1Link(iface=args.iface, dry_run=args.dry)
    link.connect()
    time.sleep(0.8)

    q, tilt, fsm = snapshot(link)
    print("=" * 72)
    print(f"起始：FSM={fsm}  倾角={tilt:.1f}°  "
          f"髋L={q[0]:+.2f} 膝L={q[3]:+.2f}" if q is not None else "起始：无数据")
    ok, msg = link.safety_check()
    print(f"安全检查：{msg}")
    if not ok:
        sys.exit(2)

    results = []
    for fsm_id, desc in CANDIDATES:
        print("\n" + "-" * 72)
        print(f"尝试 FSM {fsm_id}  （{desc}）")
        if args.dry:
            print("  [dry-run] 跳过")
            continue

        loco = link._loco_ref()
        # 先回阻尼，保证每次起点干净
        loco.Damp()
        time.sleep(1.2)
        _, f0 = link.mode()

        try:
            loco.SetFsmId(int(fsm_id))
        except Exception as e:  # noqa: BLE001
            print(f"  SetFsmId 异常：{e}")
            continue

        # 观察
        time.sleep(args.observe)
        q, tilt, f1 = snapshot(link)
        if q is None:
            print("  无数据")
            continue

        accepted = (f1 == fsm_id)
        standing = is_standing(q, tilt)
        results.append((fsm_id, desc, f1, q[0], q[3], tilt, accepted, standing))

        print(f"  → FSM {f0} → {f1}   倾角 {tilt:>5.1f}°")
        print(f"    髋L {q[0]:+.3f}  膝L {q[3]:+.3f}   髋R {q[6]:+.3f}  膝R {q[9]:+.3f}")
        print(f"    接受={'是' if accepted else '否'}"
              f"   站姿={'✓ 是' if standing else '否'}")

        if standing:
            print("  ★ 找到站立 FSM，停止扫描")
            break

        # 不在站立就退回来，避免一直保持怪姿态
        if not standing and f1 != 1:
            print("  退回阻尼…")
            loco.Damp()
            time.sleep(0.8)

    print("\n" + "=" * 72)
    print("扫描结果汇总")
    print(f"{'FSM':>5} {'接受':>4} {'倾角':>7} {'髋L':>8} {'膝L':>8} {'站姿':>5}  说明")
    for fid, desc, f1, hip, knee, tl, acc, st in results:
        print(f"{fid:>5} {'是' if acc else '否':>4} {tl:>6.1f}° "
              f"{hip:>+8.3f} {knee:>+8.3f} {'✓' if st else '':>5}  {desc}")

    if any(r[7] for r in results):
        good = [r for r in results if r[7]][0]
        print(f"\n结论：FSM {good[0]} 是站立姿态 → A 方案应从这里接上半身动作")
    else:
        print("\n结论：候选里没有一个是'直立'。")
        print("     可能这台固件的站立需要先用遥控器 LT+up 触发一次，")
        print("     或者 LocoClient 的 BalanceStand()/HighStand()/LowStand() 才是入口。")


if __name__ == "__main__":
    main()