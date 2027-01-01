# -*- coding: utf-8 -*-
"""原地转身（yaw 闭环 + 雷达保护）。

为什么不用时间估算
------------------
`Move(vx, vy, omega)` 里的 omega 是**指令角速度**，机器人实际转速受地面摩擦、
重心、固件斜坡限制，用"发 2 秒大约转 90°"这种做法必然偏。所以这里读 IMU 的
yaw 做闭环：到角度就 StopMove。

安全设计
--------
1. **雷达闸**：转身前确认雷达健康；转身过程中如果前方距离骤降（说明撞到东西）
   立即停。
2. **yaw 闭环**：读 `rt/lowstate` 的 `imu_state.rpy[2]`，累计转过的角度到目标就停。
3. **超时**：`预计时间 × 3 + 3 s`，转不动就停，绝不无限发指令。
4. **倾角保护**：单独转身时倾角变化大立即停。
5. 收尾**只 StopMove，绝不 Damp**。

用法
----
    python scripts/g1_turn.py --deg 90 --dry        # 只看当前 yaw
    python scripts/g1_turn.py --deg 90              # 左转 90°
    python scripts/g1_turn.py --deg -90             # 右转 90°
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
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient  # noqa: E402

from lidar_guard import LidarGuard  # noqa: E402

FSM_NAME = {0: "ZeroTorque", 1: "Damp", 2: "Squat", 3: "Sit", 4: "StandUp",
            200: "Start", 500: "Start/balance", 501: "Walk", 702: "Lie2StandUp",
            706: "Squat2StandUp", 801: "BalanceExpert"}
WALK_OK = (501, 801)

LOW = {"m": None}


def on_low(m):
    LOW["m"] = m


def yaw_deg():
    m = LOW["m"]
    if m is None:
        return None
    return float(np.degrees(float(m.imu_state.rpy[2])))


def tilt_deg():
    m = LOW["m"]
    if m is None:
        return None
    return float(np.hypot(np.degrees(float(m.imu_state.rpy[0])),
                          np.degrees(float(m.imu_state.rpy[1]))))


def unwrap_delta(a, b):
    """b 相对 a 转过的角度，处理 ±180 环绕，返回带符号角度。"""
    d = b - a
    while d > 180:
        d -= 360
    while d < -180:
        d += 360
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--deg", type=float, default=90.0, help="目标角度，正=左转")
    ap.add_argument("--speed", type=float, default=0.40, help="角速度 rad/s（硬上限 0.6）")
    ap.add_argument("--tol", type=float, default=6.0, help="到位容差 deg")
    ap.add_argument("--max-tilt", type=float, default=15.0)
    ap.add_argument("--min-radius", type=float, default=0.35,
                    help="全向最小半径下限 m（原地转不位移，看这个而不是正前方）")
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args()

    target = args.deg
    if abs(target) > 180:
        print(f"⚠ 目标 {target}° 超过 180°，限幅")
        target = 180.0 if target > 0 else -180.0
    omega = min(abs(args.speed), 0.60) * (1 if target >= 0 else -1)

    ChannelFactoryInitialize(0)
    ChannelSubscriber("rt/lowstate", LowState_).Init(on_low, 10)

    t0 = time.time()
    while time.time() - t0 < 5.0 and LOW["m"] is None:
        time.sleep(0.05)
    if LOW["m"] is None:
        sys.exit("没收到 rt/lowstate")

    loco = LocoClient()
    loco.SetTimeout(10.0)
    loco.Init()
    _, fsm = loco.GetFsmId()
    y0 = yaw_deg()

    print("=" * 84)
    print("原地转身（yaw 闭环）")
    print("=" * 84)
    print(f"FSM = {fsm}（{FSM_NAME.get(fsm,'?')}）")
    print(f"当前 yaw = {y0:+.1f}°   倾角 {tilt_deg():.1f}°")
    print(f"目标：{target:+.0f}°  角速度 {omega:+.2f} rad/s  容差 ±{args.tol:.0f}°")

    if fsm not in WALK_OK:
        print()
        print(f"⛔ FSM={fsm} 不在走跑模式（需要 501/801），拒绝执行。")
        return

    # 雷达闸
    guard = LidarGuard()
    if not guard.start():
        print("⛔ 雷达启动失败 → 拒绝转身")
        return
    t_w = time.time()
    while time.time() - t_w < 2.0 and not guard.healthy():
        time.sleep(0.2)
    if not guard.healthy():
        print(f"⛔ 雷达不健康（源={guard.source} 点={guard.total_points()}）→ 拒绝转身")
        guard.stop()
        return
    print(f"✓ 雷达可用：源 {guard.source}  前方 {guard.front():.2f} m  "
          f"全向最小半径 {guard.refresh_radius():.2f} m")
    rad0 = guard.min_radius()
    if rad0 < args.min_radius:
        print()
        print(f"⛔ 全向最小半径 {rad0:.2f} m < {args.min_radius:.2f} m，"
              f"转身会刮到东西 → 拒绝执行")
        guard.stop()
        return

    if args.dry:
        print("\n[dry] 不发送")
        print("=" * 84)
        guard.stop()
        return

    # 预估时间：|deg| 换成弧度除以角速度，给 3 倍余量 + 3 秒
    est = abs(np.radians(target)) / max(0.05, abs(omega))
    t_limit = est * 3.0 + 3.0
    print()
    print(f"预估 {est:.1f}s，超时上限 {t_limit:.1f}s")
    print("⚠ 人必须在场。2 秒后开始…")
    for k in (2, 1):
        print(f"  {k}…")
        time.sleep(1.0)

    done = 0.0
    reason = None
    t_start = time.time()
    hist = []
    try:
        loco.Move(0.0, 0.0, omega, continous_move=True)
        while True:
            time.sleep(0.05)
            y = yaw_deg()
            if y is None:
                continue
            done = unwrap_delta(y0, y)
            el = time.time() - t_start
            tl = tilt_deg()
            fm = guard.front()
            rad = guard.min_radius()

            if abs(done) >= abs(target) - args.tol:
                reason = "到位"
                break
            if tl is not None and tl > args.max_tilt:
                reason = f"倾角 {tl:.1f}° > {args.max_tilt:.0f}°"
                break
            if guard.stale_ms() > 700:
                reason = f"雷达断流 {guard.stale_ms():.0f}ms"
                break
            if rad < args.min_radius:
                reason = f"全向半径 {rad:.2f}m < {args.min_radius:.2f}m"
                break
            if el > t_limit:
                reason = f"超时 {el:.1f}s（只转了 {done:+.1f}°）"
                break
            if len(hist) == 0 or el - hist[-1][0] > 0.5:
                hist.append((el, done, tl, rad))
    except KeyboardInterrupt:
        reason = "人工中断"
    finally:
        try:
            loco.StopMove()
        except Exception:  # noqa: BLE001
            pass
        guard.stop()
        print("\n已 StopMove（**未发 Damp**）")

    # 复盘
    time.sleep(0.4)
    y1 = yaw_deg()
    _, fsm2 = loco.GetFsmId()
    print()
    print("=" * 84)
    print("复盘")
    print("=" * 84)
    print(f"{'时刻s':>7}{'转过°':>10}{'倾角°':>9}{'全向半径m':>12}")
    for el, d, tl, rd in hist:
        print(f"{el:>7.1f}{d:>+10.1f}{(tl if tl is not None else 0):>9.1f}{rd:>12.2f}")
    print()
    print(f"起始 yaw {y0:+.1f}°  →  结束 yaw {y1:+.1f}°   实际转过 {unwrap_delta(y0, y1):+.1f}°")
    print(f"目标 {target:+.0f}°   误差 {abs(unwrap_delta(y0, y1) - target):.1f}°")
    print(f"末态：FSM={fsm2}（{FSM_NAME.get(fsm2,'?')}）  倾角 {tilt_deg():.1f}°")
    if reason:
        print(f"结束原因：{reason}")
    print()
    if reason == "到位":
        print("✓ 转身闭环成功 —— Move 的 omega 指令、IMU yaw 反馈、StopMove 全部正常")
    print("=" * 84)


if __name__ == "__main__":
    main()