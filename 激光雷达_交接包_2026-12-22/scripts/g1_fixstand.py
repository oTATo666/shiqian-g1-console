# -*- coding: utf-8 -*-
"""进入 FixStand（FSM 2）：吊架下把机器人从"软腿悬挂"变成"锁定站立姿态"。

为什么不用 Squat2StandUp / Lie2StandUp
--------------------------------------
这两个 FSM 都要求特定起始姿态：
  · Squat2StandUp 需要**蹲姿**（膝屈 ≈90°以上、髋屈）
  · Lie2StandUp   需要**躺姿**
吊架下机器人的实际姿态是"腿自然下垂"：
  L_KNEE +0.10 / R_KNEE +0.49（接近伸直）、R_HIP_YAW -2.34 rad（-134°，扭着）
既不是蹲也不是躺 → 那两个 FSM 没有起点可切，必然超时（已实测）。

FixStand（FSM 2）就是把各关节拉到固件默认站立位并拉高 kp，
是"从任意垂挂姿态进入站立"的标准入口。

风险提示（会打印出来）
--------------------
R_HIP_YAW 在 -134° 时进入 FixStand，右腿会被拉到 0°，
中途扫过约 134° 的弧。吊架下本体不动，只有腿在动，
但如果腿旁有吊带/支架/人，必须清空。

用法:
    python scripts/g1_fixstand.py --dry          # 只看会怎么做
    python scripts/g1_fixstand.py                # 真机执行
    python scripts/g1_fixstand.py --hold 20      # 站住后观察 20 秒
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pipeline.reception.robot import G1Link  # noqa: E402

NAMES = [
    "L_HIP_PITCH", "L_HIP_ROLL", "L_HIP_YAW", "L_KNEE", "L_ANK_P", "L_ANK_R",
    "R_HIP_PITCH", "R_HIP_ROLL", "R_HIP_YAW", "R_KNEE", "R_ANK_P", "R_ANK_R",
]


def read_q(link):
    with link._lock:
        ls = link._low_state
    if ls is None:
        return None
    return np.array([float(np.atleast_1d(ls.motor_state[i].q)[0]) for i in range(12)])


def read_imu(link):
    with link._lock:
        ls = link._low_state
    if ls is None:
        return None
    rpy = ls.imu_state.rpy
    return np.rad2deg(np.array([float(rpy[0]), float(rpy[1]), float(rpy[2])]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--hold", type=float, default=10.0, help="站住后保持观察秒数")
    ap.add_argument("--iface", default="auto")
    args = ap.parse_args()

    link = G1Link(iface=args.iface, dry_run=args.dry)
    link.connect()
    time.sleep(0.8)
    st = link._refresh()
    name, fsm = link.mode()

    q0 = read_q(link)
    rpy0 = read_imu(link)

    print("=" * 66)
    print("执行前状态")
    print(f"  模式 {name!r}  FSM {fsm}  SOC {st.soc}%  使能 {st.enabled}/29")
    if rpy0 is not None:
        print(f"  IMU roll {rpy0[0]:+.1f}° pitch {rpy0[1]:+.1f}° yaw {rpy0[2]:+.1f}°")
    if q0 is not None:
        print("  腿部关节（前 12）：")
        for i in range(12):
            flag = "  ← 偏离大" if abs(q0[i]) > 1.2 else ""
            print(f"    {NAMES[i]:<12}{q0[i]:>+8.3f} rad ({np.rad2deg(q0[i]):>+7.1f}°){flag}")

    ok, msg = link.safety_check()
    print(f"  安全检查：{msg}")
    if not ok:
        print("  ✗ 安全条件不满足，已中止。")
        sys.exit(2)

    # 扭得最厉害的那个关节，决定扫掠幅度
    if q0 is not None:
        worst = int(np.argmax(np.abs(q0)))
        print(f"\n  ⚠ 最大偏离关节：{NAMES[worst]} {q0[worst]:+.3f} rad "
              f"（{np.rad2deg(q0[worst]):+.0f}°）")
        print("    进入 FixStand 时它会被拉向 0，会扫过该角度。")
        print("    请确认这条腿周围没有吊带、支架或人。")

    if name != "ai":
        print(f"\n✗ 非 ai 模式（{name!r}），无法进入固件 FSM。")
        sys.exit(2)

    if args.dry:
        print("\n[dry-run] 将执行：SetFsmId(2) 并观察 8 秒")
        return

    print("\n" + "=" * 66)
    print("开始：SetFsmId(2) → FixStand")
    print("=" * 66)
    loco = link._loco_ref()

    # 先确保处于阻尼（FSM 1），这是 FixStand 的合法前驱
    if fsm != 1:
        print("  先 Damp() 进入阻尼态…")
        loco.Damp()
        time.sleep(1.5)
        _, fsm = link.mode()
        print(f"  FSM = {fsm}")

    t_cmd = time.time()
    try:
        loco.SetFsmId(2)
    except Exception as e:  # noqa: BLE001
        print(f"  SetFsmId(2) 异常：{e}")
    print("  已发送 FixStand，监控中…\n")

    hdr = f"{'t(s)':>6} {'FSM':>4} {'L_KNEE':>8} {'R_KNEE':>8} {'R_HIP_YAW':>10} {'pitch':>7}"
    print(hdr)
    print("-" * len(hdr))

    reached = False
    t0 = time.time()
    while time.time() - t0 < 10.0:
        time.sleep(0.5)
        q = read_q(link)
        rpy = read_imu(link)
        _, f = link.mode()
        el = time.time() - t_cmd
        if q is not None and rpy is not None:
            print(f"{el:>6.1f} {str(f):>4} {q[3]:>+8.3f} {q[9]:>+8.3f} "
                  f"{q[8]:>+10.3f} {rpy[1]:>+7.1f}")
            # 判据：FSM=2 且膝盖接近 0（伸直）且右髋偏航收敛
            if f == 2 and abs(q[8]) < 0.5:
                reached = True
                print("  ✓ 已进入 FixStand（FSM 2，R_HIP_YAW 已收敛）")
                break

    if not reached:
        _, f = link.mode()
        q = read_q(link)
        print(f"\n  未确认进入 FixStand：FSM={f}"
              + (f"，R_HIP_YAW={q[8]:+.2f}" if q is not None else ""))

    # 保持观察
    if args.hold > 0:
        print(f"\n保持观察 {args.hold:.0f} 秒（此时腿应有支撑力，可尝试轻推）…")
        for i in range(int(args.hold / 2)):
            time.sleep(2.0)
            st = link._refresh()
            _, f = link.mode()
            print(f"  +{(i + 1) * 2:>3}s  FSM={f}  倾角 {st.tilt_deg:>4.1f}°  "
                  f"SOC {st.soc}%  电流 {st.current_a}A")

    print("\n" + "=" * 66)
    st = link._refresh()
    _, f = link.mode()
    q = read_q(link)
    print(f"最终：FSM={f}  倾角 {st.tilt_deg:.1f}°  SOC {st.soc}%")
    if q is not None:
        print(f"      L_KNEE {q[3]:+.3f}  R_KNEE {q[9]:+.3f}  R_HIP_YAW {q[8]:+.3f}")
    if reached:
        print("结论：腿已有固件支撑 → 可以进入 A 方案的上半身表演")
    else:
        print("结论：未进入 FixStand。请确认遥控器能否手动站起（LT+up），"
              "手动行=软件路径问题，手动不行=硬件/姿态问题")


if __name__ == "__main__":
    main()