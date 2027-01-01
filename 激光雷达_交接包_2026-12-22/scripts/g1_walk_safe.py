# -*- coding: utf-8 -*-
"""arm_sdk 走路验证：里程计闭环 + 硬限距 2 m + 实时安全监控。

技术路线（已实测打通，2026-12-10）
---------------------------------
吊着 → Damp(1) → StandUp(4) → Walk(501)，全程约 10 秒。
不用 702、不用搬机器人、不依赖地面摩擦。

本脚本只做"走路"这一段：假定已经在 FSM=501。

实测到的 G1 话题（不要再用那些不存在的）
--------------------------------------
✓ rt/odommodestate            unitree_go::msg::dds_::SportModeState_
                              50 Hz，有 position[3] / velocity[3] / imu_state
                              → 这是**唯一可靠**的里程计
✗ rt/sportmodestate           有话题名但无数据
✗ unitree_hg SportModeState_  该 IDL 里根本没有这个类型
✗ rt/utlidar/range_info       有话题名但雷达未推流，无数据
✗ ObstaclesAvoidClient        返回 3102「服务不存在」，G1 没有 go2 那套避障

安全设计（按用户要求：最多 2 m、避免一切危险）
----------------------------------------------
0. **★ 前置雷达闸（最重要）**：雷达不健康 → **直接拒绝执行**。
   2026-12-10 事故就是雷达"以为坏了"（其实是被时迁 bridge 占了端口），
   脚本照跑，直接撞上桌子。现在 unhealthy 一律 return。
1. **★ 实时避障**：每 50 ms 读一次前方走廊最近距离，
   小于 --stop-dist 立即 StopMove。
2. **硬限距**：累计里程 ≥ --max-dist 立即 StopMove，绝不超
3. **硬限速**：vx 上限 0.25 m/s（远低于固件默认），实际用 0.15
4. **倾角监控**：|pitch| 或 |roll| 超 --max-tilt 立即停
5. **膝力矩监控**：力矩骤降到 <5 N·m 说明腿不承重（打滑/要倒）立即停
6. **小步推进**：不是一次发 2 m，而是每 0.5 m 一段，每段结束 StopMove 再评估
7. **Ctrl+C** 立即 StopMove
8. 结束时**不发 Damp**（702 事故教训），只 StopMove

用法:
    python scripts/g1_walk_safe.py --dry                  # 只看，不发指令
    python scripts/g1_walk_safe.py --dist 1.0             # 走 1 m
    python scripts/g1_walk_safe.py --dist 2.0 --speed 0.12
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber  # noqa: E402
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_  # noqa: E402
from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_  # noqa: E402
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient  # noqa: E402

from lidar_guard import LidarGuard  # noqa: E402

FSM_NAME = {0: "ZeroTorque", 1: "Damp", 2: "Squat", 3: "Sit", 4: "StandUp",
            200: "Start", 500: "Start/balance", 501: "Walk", 702: "Lie2StandUp",
            706: "Squat2StandUp", 801: "BalanceExpert"}
WALK_OK = (501, 801)

LOW = {"m": None}
ODO = {"m": None, "n": 0}


def on_low(m):
    LOW["m"] = m


def on_odo(m):
    ODO["m"] = m
    ODO["n"] += 1


def leg():
    m = LOW["m"]
    if m is None:
        return None
    q = np.array([float(np.atleast_1d(m.motor_state[i].q)[0]) for i in range(12)])
    tau = np.array([float(np.atleast_1d(m.motor_state[i].tau_est)[0]) for i in range(12)])
    rpy = [np.degrees(float(m.imu_state.rpy[k])) for k in range(3)]
    return dict(q=q, tau=tau, pitch=rpy[1], roll=rpy[0],
                tilt=float(np.hypot(rpy[0], rpy[1])),
                knee=float(abs(tau[3]) + abs(tau[9])),
                hip_q=float(q[0]))


def odo_pos():
    m = ODO["m"]
    if m is None:
        return None, None
    return (np.array([float(m.position[k]) for k in range(3)]),
            np.array([float(m.velocity[k]) for k in range(3)]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dist", type=float, default=1.0, help="总距离 m（硬上限 2.0）")
    ap.add_argument("--speed", type=float, default=0.15, help="速度 m/s（硬上限 0.25）")
    ap.add_argument("--chunk", type=float, default=0.5, help="每小段距离 m")
    ap.add_argument("--max-tilt", type=float, default=18.0, help="倾角上限 deg")
    ap.add_argument("--min-knee", type=float, default=5.0, help="膝力矩下限 N·m")
    ap.add_argument("--stop-dist", type=float, default=0.60,
                    help="前方障碍距离小于此值立即停（m）")
    ap.add_argument("--arm", default=None, help="走路时播放的上半身动作（可选）")
    ap.add_argument("--dry", action="store_true")
    ap.add_argument("--no-lidar", action="store_true",
                    help="⚠ 关闭避障（仅调试用，默认永远开）")
    args = ap.parse_args()

    # 硬限幅
    dist = min(abs(args.dist), 2.0)
    speed = min(abs(args.speed), 0.25)
    if dist < args.dist:
        print(f"⚠ 距离被限幅到 2.0 m（要求 {args.dist}）")
    if speed < args.speed:
        print(f"⚠ 速度被限幅到 0.25 m/s（要求 {args.speed}）")

    ChannelFactoryInitialize(0)
    ChannelSubscriber("rt/lowstate", LowState_).Init(on_low, 10)
    ChannelSubscriber("rt/odommodestate", SportModeState_).Init(on_odo, 10)

    t0 = time.time()
    while time.time() - t0 < 5.0 and LOW["m"] is None:
        time.sleep(0.05)
    if LOW["m"] is None:
        sys.exit("没收到 rt/lowstate")

    # 等里程计
    t1 = time.time()
    while time.time() - t1 < 3.0 and ODO["m"] is None:
        time.sleep(0.05)
    if ODO["m"] is None:
        sys.exit("没收到 rt/odommodestate —— 走路无法闭环，拒绝执行")

    loco = LocoClient()
    loco.SetTimeout(10.0)
    loco.Init()
    code, fsm = loco.GetFsmId()
    L = leg()
    p0, v0 = odo_pos()

    print("=" * 92)
    print("arm_sdk 走路验证（雷达避障 + 里程计闭环 + 硬限距）")
    print("=" * 92)
    print(f"FSM = {fsm}（{FSM_NAME.get(fsm,'?')}）")
    print(f"姿态：pitch {L['pitch']:+.1f}°  倾角 {L['tilt']:.1f}°  "
          f"髋 {L['hip_q']:+.3f}  膝力矩 {L['knee']:.1f} N·m")
    print(f"里程计原点：{np.round(p0, 3)}   速度 {np.round(v0, 3)}")

    # ---------------- 雷达闸（绝不跳过） ----------------
    guard = None
    if args.no_lidar:
        print()
        print("⛔⛔ --no-lidar 已指定：**避障被关闭**。这只允许在空旷场地调试时用。")
        if not args.dry:
            print("   出于安全，这个参数只在 --dry 下允许。拒绝执行。")
            return
    else:
        print()
        print("雷达自检（用时迁 bridge，不抢端口）…")
        guard = LidarGuard()
        if not guard.start():
            print("⛔ 雷达启动失败 → **拒绝走路**。")
            print("   排查：curl http://127.0.0.1:5011/lidar/state")
            return
        # 等数据稳定
        t_w = time.time()
        while time.time() - t_w < 2.0 and not guard.healthy():
            time.sleep(0.2)
        if not guard.healthy():
            print(f"⛔ 雷达不健康（源={guard.source} 点={guard.total_points()} "
                  f"新鲜={guard.stale_ms():.0f}ms）→ **拒绝走路**。")
            guard.stop()
            return
        print(f"✓ 雷达可用：源 {guard.source}，{guard.total_points()} 点，"
              f"新鲜 {guard.stale_ms():.0f} ms")
        print(f"  扇区最近距离: {[round(s,2) for s in guard.get_sectors()]}")
        print(f"  前方走廊最近障碍: **{guard.front():.2f} m**")

    print()
    print(f"计划：走 {dist:.2f} m @ {speed:.2f} m/s，分 {max(1, int(np.ceil(dist/args.chunk)))} 段")
    print(f"保护：倾角 > {args.max_tilt:.0f}° 停 / 膝力矩 < {args.min_knee:.0f} 停 / "
          f"累计 ≥ {dist:.2f} m 停")
    if guard is not None:
        print(f"      前方障碍 < {args.stop_dist:.2f} m 立即停")

    if fsm not in WALK_OK:
        print()
        print(f"⛔ 当前 FSM={fsm}，不是走跑模式（需要 501 或 801）。")
        print("   先跑：python scripts/g1_bringup_walk.py")
        print("=" * 92)
        if guard:
            guard.stop()
        return

    # 起步前先看路够不够（dry 也判，只是不强制退出）
    blocked_reason = None
    if guard is not None:
        fm = guard.front()
        if fm < args.stop_dist + dist:
            blocked_reason = (f"前方只有 {fm:.2f} m，走 {dist:.2f} m 会撞上"
                              f"（阈值 {args.stop_dist:.2f} m）")

    if args.dry:
        print()
        if blocked_reason:
            print(f"⛔ 真跑会被拒绝：{blocked_reason}")
            print("   需要先清障 / 减小 --dist / 换方向")
        else:
            print("✓ 真跑会通过前置检查")
        print("\n[dry] 不发送任何运动指令")
        print("=" * 92)
        if guard:
            guard.stop()
        return

    if blocked_reason:
        print()
        print(f"⛔ {blocked_reason}")
        print("   **拒绝执行**。")
        print("=" * 92)
        guard.stop()
        return

    arm_player = None
    if args.arm:
        try:
            from pipeline.reception.upperbody import UpperBodyPlayer
            arm_player = UpperBodyPlayer(iface="auto", dry_run=False)
            arm_player.connect()
            print(f"\n上半身：准备播放 {args.arm}")
        except Exception as e:  # noqa: BLE001
            print(f"\n⚠ 上半身不可用（{e}），只走路")

    print()
    print("⚠ 人必须在场，手放急停。3 秒后开始…")
    for k in (3, 2, 1):
        print(f"  {k}…")
        time.sleep(1.0)

    origin = p0[:2].copy()
    traveled = 0.0
    aborted = None
    log = []

    try:
        if arm_player is not None:
            arm_player.activate()
            time.sleep(0.3)
            arm_player.play_pose(args.arm, blocking=False)

        n_chunks = max(1, int(np.ceil(dist / args.chunk)))
        hdr = f"\n{'段':>3}{'目标m':>8}{'实走m':>8}{'总m':>8}{'前方m':>8}{'vx':>6}"
        hdr += f"{'pitch':>8}{'倾角':>7}{'膝tau':>7}{'状态':>16}"
        print(hdr)
        print("-" * 88)

        for ci in range(n_chunks):
            if aborted:
                break
            this_target = min(args.chunk, dist - traveled)
            if this_target <= 1e-3:
                break

            seg_start = traveled
            t_seg = time.time()
            # 该段的时间预算：起步/停止各有惯性，实际速度会低于指令值，
            # 所以给 3 倍余量 + 3 秒（实测 0.12 m/s 指令实际约 0.06 m/s）
            seg_timeout = this_target / max(0.03, speed) * 3.0 + 3.0
            loco.Move(speed, 0.0, 0.0, continous_move=True)

            while True:
                time.sleep(0.05)
                p, v = odo_pos()
                if p is None:
                    continue
                # 累计弧长
                now_xy = p[:2]
                traveled = float(np.linalg.norm(now_xy - origin))

                L2 = leg()
                el = time.time() - t_seg

                # --- 保护判据 ---
                if guard is not None:
                    # 雷达数据断了也要停下来 —— 不能在"看不见"的情况下继续走
                    if guard.stale_ms() > 700.0:
                        aborted = f"雷达数据断流 {guard.stale_ms():.0f}ms"
                        break
                    fm = guard.front()
                    if fm < args.stop_dist:
                        aborted = f"前方障碍 {fm:.2f}m < {args.stop_dist:.2f}m"
                        break
                if L2["tilt"] > args.max_tilt:
                    aborted = f"倾角 {L2['tilt']:.1f}° > {args.max_tilt:.0f}°"
                    break
                if L2["knee"] < args.min_knee and el > 0.6:
                    aborted = f"膝力矩 {L2['knee']:.1f} < {args.min_knee:.0f}（腿不承重，可能打滑）"
                    break
                if traveled >= dist - 1e-3:
                    aborted = "到达目标距离"
                    break
                if el > seg_timeout:
                    aborted = f"本段超时 {el:.1f}s（未达到 {this_target:.2f} m）"
                    break

            loco.StopMove()
            time.sleep(0.35)

            p, v = odo_pos()
            if p is not None:
                traveled = float(np.linalg.norm(p[:2] - origin))
            L2 = leg()
            st = "OK" if not aborted else aborted[:16]
            if p is not None:
                lateral = float(abs((p[:2] - origin)[1]))
            else:
                lateral = 0.0
            fm = guard.front() if guard is not None else 99.0
            print(f"{ci+1:>3}{this_target:>8.2f}{traveled-seg_start:>8.2f}"
                  f"{traveled:>8.2f}{fm:>8.2f}{speed:>6.2f}"
                  f"{L2['pitch']:>+8.1f}{L2['tilt']:>7.1f}{L2['knee']:>7.1f}{st:>16}")
            log.append(dict(seg=ci + 1, traveled=traveled, tilt=L2["tilt"],
                            knee=L2["knee"], pitch=L2["pitch"], front=fm))

            if aborted and aborted != "到达目标距离":
                break
            if traveled >= dist - 1e-3:
                aborted = "到达目标距离"
                break

    except KeyboardInterrupt:
        print("\n手动中断")
        aborted = "人工中断"
    finally:
        try:
            loco.StopMove()
        except Exception:  # noqa: BLE001
            pass
        if arm_player is not None:
            try:
                arm_player.estop()
                time.sleep(0.3)
                arm_player.close()
            except Exception:  # noqa: BLE001
                pass
        if guard is not None:
            guard.stop()
        print("\n已 StopMove（**未发 Damp**）")

    # ---------------- 复盘 ----------------
    print()
    print("=" * 92)
    print("复盘")
    print("=" * 92)
    p, v = odo_pos()
    L2 = leg()
    _, fin = loco.GetFsmId()
    if p is not None:
        print(f"实际位移：{np.round(p[:2]-origin, 3)}   直线距离 {traveled:.2f} m")
        print(f"目标 {dist:.2f} m   达成率 {min(100, traveled/dist*100):.0f}%")
    print(f"末态：FSM={fin}（{FSM_NAME.get(fin,'?')}）  pitch {L2['pitch']:+.1f}°  "
          f"倾角 {L2['tilt']:.1f}°  膝力矩 {L2['knee']:.1f} N·m")
    if aborted:
        print(f"结束原因：{aborted}")
    print()
    if traveled >= dist * 0.85 and L2["tilt"] < args.max_tilt:
        print(f"✓ 走路闭环成功：走了 {traveled:.2f} m，姿态稳定（倾角 {L2['tilt']:.1f}°）")
        print("  → 里程计闭环可用，可做精确位移（接待路线可以按米规划）")
    elif L2["tilt"] > args.max_tilt:
        print(f"✗ 倾角超限（{L2['tilt']:.1f}°），可能打滑或地面问题")
    else:
        print(f"~ 只走了 {traveled:.2f} m（目标 {dist:.2f}）")
    print("=" * 92)


if __name__ == "__main__":
    main()