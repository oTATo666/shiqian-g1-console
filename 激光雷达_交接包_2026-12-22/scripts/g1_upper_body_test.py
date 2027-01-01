# -*- coding: utf-8 -*-
"""A 方案验证：站立（FSM 4）+ arm_sdk 上半身动作叠加。

为什么这一步是 A 方案的核心
--------------------------
A 方案的意图是"腿由固件保证平衡，上半身由我们编排"。
腿站住了（FSM 4 已验证）只是一半，必须证明：
  在 FSM 4 站立状态下，arm_sdk 能真的让手臂动，且**不会把机器人弄倒**。

arm_sdk 的原理（见 upperbody.py 注释）：
   executed = 固件运控目标 × (1-w) + 我们的目标 × w
  w 放在 motor_cmd[29].q。所以它是"叠加"，不是"接管" —— 腿始终归固件。

用法:
    python scripts/g1_upper_body_test.py --dry
    python scripts/g1_upper_body_test.py --pose wave
    python scripts/g1_upper_body_test.py --pose wave --pose heart   # 连续多个
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pipeline.reception.robot import G1Link  # noqa: E402
from pipeline.reception.upperbody import UpperBodyPlayer  # noqa: E402
from pipeline.reception import poses as poses_mod  # noqa: E402


def leg_state(link):
    with link._lock:
        ls = link._low_state
    if ls is None:
        return None, None
    q = np.array([float(np.atleast_1d(ls.motor_state[i].q)[0]) for i in range(12)])
    rpy = [np.degrees(float(ls.imu_state.rpy[k])) for k in range(3)]
    return q, float(np.hypot(rpy[0], rpy[1]))


def arm_state(link):
    with link._lock:
        ls = link._low_state
    if ls is None:
        return None
    # 15..21 左臂，22..28 右臂
    return np.array([float(np.atleast_1d(ls.motor_state[i].q)[0]) for i in range(15, 29)])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--pose", action="append", default=None,
                    help="动作名，可重复；默认 wave")
    ap.add_argument("--seconds", type=float, default=6.0, help="每个动作持续")
    ap.add_argument("--iface", default="auto")
    args = ap.parse_args()

    poses = args.pose or ["wave"]

    link = G1Link(iface=args.iface, dry_run=args.dry)
    link.connect()
    time.sleep(0.8)
    st = link._refresh()
    name, fsm = link.mode()
    q, tilt = leg_state(link)

    print("=" * 66)
    print(f"起始：模式 {name!r}  FSM {fsm}  SOC {st.soc}%")
    if q is not None:
        print(f"      倾角 {tilt:.1f}°  髋L {q[0]:+.3f}  膝L {q[3]:+.3f}")

    if not args.dry and fsm != 4:
        print(f"\n  ⚠ 当前 FSM={fsm}，不是站立态（4）。先切过去…")
        loco = link._loco_ref()
        loco.Damp()
        time.sleep(1.0)
        loco.SetFsmId(4)
        time.sleep(3.5)
        _, fsm = link.mode()
        q, tilt = leg_state(link)
        print(f"  → FSM={fsm}  倾角 {tilt:.1f}°  髋L {q[0]:+.3f}  膝L {q[3]:+.3f}")

    ok, msg = link.safety_check()
    print(f"安全检查：{msg}")
    if not ok:
        sys.exit(2)

    library = poses_mod.load_library()
    missing = [p for p in poses if p not in library]
    if missing:
        sys.exit(f"动作不存在：{missing}\n可用：{sorted(library)}")

    print(f"\n准备播放：{poses}（每个约 {args.seconds:.0f}s 上限）")

    player = UpperBodyPlayer(iface=args.iface, dry_run=args.dry)
    player.connect()          # 必须先 connect：_cmd 在这里初始化
    a0 = arm_state(link)
    if a0 is not None:
        print(f"播放前左臂 q：{[round(float(v), 3) for v in a0[:7]]}")

    try:
        player.activate()
        print("arm_sdk 已接管上半身（权重渐变，腿仍归固件）")
        time.sleep(0.5)

        for pname in poses:
            print(f"\n--- 播放 {pname} ---")
            t_play = time.time()
            player.play_pose(pname, blocking=True)
            # 动作自带时长；额外停一会看稳定性
            time.sleep(max(0.0, min(2.0, args.seconds - (time.time() - t_play))))
            a1 = arm_state(link)
            q1, t1 = leg_state(link)
            _, f1 = link.mode()
            if a1 is not None:
                print(f"  左臂 q：{[round(float(v), 3) for v in a1[:7]]}")
                moved = float(np.abs(a1 - a0).max()) if a0 is not None else 0.0
                print(f"  相对开播前最大变化：{moved:.3f} rad "
                      f"{'（手臂确实动了）' if moved > 0.15 else '（手臂几乎没动 ⚠）'}")
            if q1 is not None and t1 is not None:
                print(f"  腿：FSM={f1}  倾角 {t1:.1f}°  髋L {q1[0]:+.3f}  膝L {q1[3]:+.3f}")
            else:
                print(f"  腿：FSM={f1}（无 lowstate）")
            if t1 is not None and t1 > 25:
                print("  ⚠ 倾角过大，中止")
                break
            a0 = a1

    except KeyboardInterrupt:
        print("\n手动中断")
    finally:
        print("\n释放 arm_sdk（权重 0.15s 降到 0，交还固件）…")
        try:
            player.estop()
        except Exception as e:  # noqa: BLE001
            print(f"  estop 异常：{e}")
        time.sleep(0.6)
        try:
            player.close()
        except Exception:  # noqa: BLE001
            pass
        st = link._refresh()
        _, f = link.mode()
        q, tilt = leg_state(link)
        a1 = arm_state(link)
        print("=" * 66)
        tilt_s = f"{tilt:.1f}" if tilt is not None else "?"
        print(f"结束：FSM={f}  倾角 {tilt_s}°  SOC {st.soc}%")
        if a1 is not None:
            print(f"      左臂 q：{[round(float(v), 3) for v in a1[:7]]}")


if __name__ == "__main__":
    main()