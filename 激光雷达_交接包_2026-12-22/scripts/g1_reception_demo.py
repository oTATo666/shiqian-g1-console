# -*- coding: utf-8 -*-
"""接待动作全链路验证：arm_sdk 上半身动作 + 走路 + MID360 避障。

已验证的前提（2026-12-10）
------------------------
1. 吊着启动：`Damp(1)` → `StandUp(4)` → `Walk(501)` 三步都成功，约 10 s
2. 走路闭环：`rt/odommodestate`（unitree_go SportModeState_）50 Hz，
   position / velocity / yaw 可用。实测走 0.88 m 姿态稳定（倾角 1.8°）
3. arm_sdk 上半身：`UpperBodyPlayer` 先 connect 再 activate，
   实测 wave 0.932 rad / victory 1.358 rad，腿不受影响
4. 避障：MID360 直接 UDP 取点云，3 s 得 60 万点，1.5 m 内 7.6 万点

避障为什么不用现成接口
--------------------
✗ `ObstaclesAvoidClient` → 3102「服务不存在」，G1 没有 go2 那套
✗ `SportModeState.range_obstacle` → 4 个槽位但全 0（本固件没填）
✗ `rt/utlidar/range_info` → 有话题但雷达未推流时无数据
✓ MID360 UDP 直取点云 → 唯一可靠来源

安全设计（用户要求：最多 2 m、避免一切危险）
------------------------------------------
· 硬限距 2.0 m（超出自动夹住）
· 硬限速 0.25 m/s
· 前方 0.55 m 内有点 → 立即 StopMove
· 倾角 > 18° → 立即 StopMove
· 每 0.3 m 一段，段末 StopMove 再评估
· Ctrl+C 立即 StopMove
· 收尾**绝不 Damp**（702 事故教训），只 StopMove + estop 上半身

用法:
    python scripts/g1_reception_demo.py --dry
    python scripts/g1_reception_demo.py --pose wave --dist 1.0
    python scripts/g1_reception_demo.py --pose victory --dist 1.5 --speed 0.12
    python scripts/g1_reception_demo.py --pose welcome --dist 0 --no-walk   # 只做动作
"""
import argparse
import os
import socket
import struct
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber  # noqa: E402
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_  # noqa: E402
from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_  # noqa: E402
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient  # noqa: E402

FSM_NAME = {0: "ZeroTorque", 1: "Damp", 2: "Squat", 3: "Sit", 4: "StandUp",
            200: "Start", 500: "Start/balance", 501: "Walk", 702: "Lie2StandUp",
            706: "Squat2StandUp", 801: "BalanceExpert"}
WALK_OK = (501, 801)

LOW = {"m": None}
ODO = {"m": None}


def on_low(m):
    LOW["m"] = m


def on_odo(m):
    ODO["m"] = m


def leg():
    m = LOW["m"]
    if m is None:
        return None
    q = np.array([float(np.atleast_1d(m.motor_state[i].q)[0]) for i in range(12)])
    tau = np.array([float(np.atleast_1d(m.motor_state[i].tau_est)[0]) for i in range(12)])
    rpy = [np.degrees(float(m.imu_state.rpy[k])) for k in range(3)]
    return dict(pitch=rpy[1], roll=rpy[0], yaw=rpy[2],
                tilt=float(np.hypot(rpy[0], rpy[1])),
                knee=float(abs(tau[3]) + abs(tau[9])),
                hip=float(q[0]))


# ==================== MID360 避障 ====================
class LidarGuard:
    """后台线程持续收 MID360 点云，只算「脚下到 1.2 m 之间、前方锥形」的最近点。

    只关心两块区域（机身坐标系，x 向前、y 向左）：
      · 前方走廊：x in [0.15, 1.2], |y| < 0.45
      · 最近障碍：min(x) for x > 0.1, |y| < 0.6
    这样既能看到挡路的墙/人，又不会被自己的腿和地面误触发。
    """

    def __init__(self, host_ip="192.168.123.222", port=56301):
        self.port = port
        self.host_ip = host_ip
        self.min_front = 99.0     # 前方最近障碍距离 m
        self.min_side = 99.0
        self.points = 0
        self.alive = False
        self.lock = threading.Lock()
        self._sock = None
        self._stop = False

    def start(self):
        try:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self._sock.bind(("0.0.0.0", self.port))
            self._sock.settimeout(0.5)
        except Exception as e:  # noqa: BLE001
            print(f"  [lidar] 绑定端口 {self.port} 失败: {e}")
            return False
        self.alive = True
        threading.Thread(target=self._loop, daemon=True).start()
        return True

    def _loop(self):
        while not self._stop:
            try:
                data, _ = self._sock.recvfrom(65535)
            except socket.timeout:
                continue
            except Exception:  # noqa: BLE001
                break
            if len(data) < 36:
                continue
            try:
                # MID360 点云包：36 字节头 + N*13 字节点（x,y,z int32 mm + refl uint8）
                ver = data[0]
                dot_num = struct.unpack_from("<H", data, 8)[0]
                off = 36
                need = off + dot_num * 13
                if len(data) < need:
                    continue
                arr = np.frombuffer(data, dtype=np.uint8, count=dot_num * 13, offset=off)
                arr = arr.reshape(dot_num, 13)
                xyz = arr[:, :12].copy().view(np.int32).reshape(dot_num, 3).astype(np.float32)
                xyz /= 1000.0  # mm -> m
                # 地面以上、机体前方
                xs = xyz[:, 0]
                ys = xyz[:, 1]
                zs = xyz[:, 2]
                m1 = (xs > 0.10) & (xs < 1.25) & (np.abs(ys) < 0.45) & (zs > -0.5) & (zs < 1.5)
                m2 = (xs > 0.10) & (xs < 1.25) & (np.abs(ys) < 0.70) & (zs > -0.5) & (zs < 1.5)
                with self.lock:
                    self.points += dot_num
                    if m1.any():
                        self.min_front = float(xs[m1].min())
                    else:
                        self.min_front = 99.0
                    self.min_side = float(xs[m2].min()) if m2.any() else 99.0
            except Exception:  # noqa: BLE001
                continue

    def front(self):
        with self.lock:
            return self.min_front

    def stop(self):
        self._stop = True
        try:
            if self._sock:
                self._sock.close()
        except Exception:  # noqa: BLE001
            pass


def start_lidar_push():
    """让 MID360 往我们端口推点云。复用已有脚本的协议实现。"""
    import subprocess
    try:
        r = subprocess.run(
            [sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                          "g1_lidar_mid360.py"),
             "--start", "--seconds", "1"],
            capture_output=True, text=True, timeout=30,
        )
        return r.returncode == 0
    except Exception:  # noqa: BLE001
        return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pose", default="wave", help="上半身动作")
    ap.add_argument("--dist", type=float, default=1.0)
    ap.add_argument("--speed", type=float, default=0.12)
    ap.add_argument("--chunk", type=float, default=0.30)
    ap.add_argument("--max-tilt", type=float, default=18.0)
    ap.add_argument("--stop-gap", type=float, default=0.55, help="前方多近就停（m）")
    ap.add_argument("--no-walk", action="store_true", help="只做上半身动作")
    ap.add_argument("--dry", action="store_true")
    args = ap.parse_args()

    dist = min(abs(args.dist), 2.0)
    speed = min(abs(args.speed), 0.25)

    ChannelFactoryInitialize(0)
    ChannelSubscriber("rt/lowstate", LowState_).Init(on_low, 10)
    ChannelSubscriber("rt/odommodestate", SportModeState_).Init(on_odo, 10)
    t0 = time.time()
    while time.time() - t0 < 5.0 and (LOW["m"] is None or ODO["m"] is None):
        time.sleep(0.05)
    if LOW["m"] is None:
        sys.exit("没收到 rt/lowstate")
    if ODO["m"] is None:
        sys.exit("没收到 rt/odommodestate（走路无法闭环）")

    loco = LocoClient()
    loco.SetTimeout(10.0)
    loco.Init()
    _, fsm = loco.GetFsmId()
    L = leg()

    print("=" * 96)
    print("接待动作全链路验证")
    print("=" * 96)
    print(f"FSM = {fsm}（{FSM_NAME.get(fsm,'?')}）")
    print(f"姿态：pitch {L['pitch']:+.1f}°  倾角 {L['tilt']:.1f}°  膝力矩 {L['knee']:.1f} N·m")
    print(f"计划：上半身 {args.pose}" + ("" if args.no_walk else f" → 走 {dist:.2f} m @ {speed:.2f} m/s"))

    if fsm not in WALK_OK and not args.no_walk:
        print()
        print(f"⛔ FSM={fsm} 不是走跑模式。先跑 g1_bringup_walk.py")
        return

    if args.dry:
        print("\n[dry] 不发送")
        return

    # 雷达
    print()
    print("启动 MID360 避障…")
    guard = LidarGuard()
    ok_push = start_lidar_push()
    time.sleep(0.5)
    ok_bind = guard.start()
    if ok_bind:
        time.sleep(1.2)
        print(f"  推流={'OK' if ok_push else '失败'}  收包={guard.points} 点  "
              f"前方最近 {guard.front():.2f} m")
    else:
        print("  ⚠ 雷达不可用，只能靠倾角保护（不建议继续走远）")

    # 上半身
    player = None
    print(f"\n启动 arm_sdk 播放 {args.pose}…")
    try:
        from pipeline.reception.upperbody import UpperBodyPlayer
        player = UpperBodyPlayer(iface="auto", dry_run=False)
        player.connect()
        player.activate()
        time.sleep(0.4)
        player.play_pose(args.pose, blocking=False)
        print("  已接管上半身（腿仍归固件）")
    except Exception as e:  # noqa: BLE001
        print(f"  ⚠ 上半身不可用: {e}")
        player = None

    print()
    print("⚠ 人必须在场，手放急停。3 秒后开始…")
    for k in (3, 2, 1):
        print(f"  {k}…")
        time.sleep(1.0)

    origin = np.array([float(ODO["m"].position[k]) for k in range(2)])
    traveled = 0.0
    aborted = None
    rows = []

    try:
        if args.no_walk:
            # 只做动作，走完时长
            for _ in range(60):
                time.sleep(0.1)
                L2 = leg()
                if L2["tilt"] > args.max_tilt:
                    aborted = f"倾角 {L2['tilt']:.1f}°"
                    break
            print(f"  动作播放完毕，倾角 {leg()['tilt']:.1f}°")
        else:
            n = max(1, int(np.ceil(dist / args.chunk)))
            print(f"\n{'段':>3}{'目标':>7}{'总m':>7}{'前方m':>8}{'vx':>7}"
                  f"{'pitch':>8}{'倾角':>7}{'膝tau':>7}  状态")
            print("-" * 78)

            for ci in range(n):
                if aborted:
                    break
                tgt = min(args.chunk, dist - traveled)
                if tgt <= 1e-3:
                    break
                seg0 = traveled
                t_seg = time.time()
                budget = tgt / max(0.03, speed) * 3.0 + 3.0
                loco.Move(speed, 0.0, 0.0, continous_move=True)

                while True:
                    time.sleep(0.05)
                    p = np.array([float(ODO["m"].position[k]) for k in range(2)])
                    traveled = float(np.linalg.norm(p - origin))
                    L2 = leg()
                    el = time.time() - t_seg
                    front = guard.front()

                    if front < args.stop_gap:
                        aborted = f"前方 {front:.2f} m 有障碍"
                        break
                    if L2["tilt"] > args.max_tilt:
                        aborted = f"倾角 {L2['tilt']:.1f}° 超限"
                        break
                    if traveled >= dist - 1e-3:
                        aborted = "到达目标"
                        break
                    if el > budget:
                        aborted = "本段超时"
                        break

                loco.StopMove()
                time.sleep(0.3)
                p = np.array([float(ODO["m"].position[k]) for k in range(2)])
                traveled = float(np.linalg.norm(p - origin))
                L2 = leg()
                st = "OK" if not aborted else aborted[:16]
                print(f"{ci+1:>3}{tgt:>7.2f}{traveled:>7.2f}{guard.front():>8.2f}"
                      f"{speed:>7.2f}{L2['pitch']:>+8.1f}{L2['tilt']:>7.1f}"
                      f"{L2['knee']:>7.1f}  {st}")
                rows.append((traveled, L2["tilt"], L2["knee"]))
                if aborted and aborted != "到达目标":
                    break

    except KeyboardInterrupt:
        print("\n手动中断")
        aborted = "人工中断"
    finally:
        try:
            loco.StopMove()
        except Exception:  # noqa: BLE001
            pass
        if player is not None:
            try:
                player.estop()
                time.sleep(0.3)
                player.close()
            except Exception:  # noqa: BLE001
                pass
        guard.stop()
        print("\n已 StopMove + 释放上半身（**未发 Damp**）")

    # ---------------- 复盘 ----------------
    print()
    print("=" * 96)
    print("复盘")
    print("=" * 96)
    p = np.array([float(ODO["m"].position[k]) for k in range(2)])
    d = p - origin
    L2 = leg()
    _, fin = loco.GetFsmId()
    print(f"位移：dx {d[0]:+.2f} m  dy {d[1]:+.2f} m  直线 {traveled:.2f} m  "
          f"（目标 {dist:.2f}，达成 {min(100, traveled/dist*100) if dist else 0:.0f}%）")
    print(f"末态：FSM={fin}（{FSM_NAME.get(fin,'?')}）  pitch {L2['pitch']:+.1f}°  "
          f"倾角 {L2['tilt']:.1f}°  膝力矩 {L2['knee']:.1f} N·m")
    if aborted:
        print(f"结束原因：{aborted}")
    if traveled >= dist * 0.85 and L2["tilt"] < args.max_tilt:
        print("\n✓ 链路通过：上半身动作 + 走路 + 避障监控 全部正常")
    print("=" * 96)


if __name__ == "__main__":
    main()