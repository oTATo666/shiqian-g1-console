# -*- coding: utf-8 -*-
"""L3 上机前置 · 只读体检（绝不发任何运动指令）

要回答四个问题：
  1. FSM 是多少？能不能走（501/801）？
  2. 腿在不在承重？（膝 tau 合计）
  3. 倾角多少？会不会已经在歪？
  4. `rt/odommodestate` 到底有没有数据？（bridge 说 sportmodestate 未发布，
     如果 odom 也没有，nav 就失去定位，只能跑 VFH）

用法：
  python scripts/nav_probe_state.py          # 只读 5 秒
  python scripts/nav_probe_state.py --odom 8 # 多听几秒里程计计帧率

为什么不用低层 DDS 读 IMU/tau
------------------------------
bridge 的 `GET /state` 已经把 IMU rpy 和 29 路电机 tau 全吐出来了，
而且它自己的 DDS 会话是健康的（lowstate_hz 700+）。
所以倾角/膝力矩这两道闸可以直接走 HTTP，**不用在本进程再开一套 DDS 订阅**，
少一个 ChannelFactoryInitialize 就少一类冲突。
"""
from __future__ import annotations

import json
import math
import sys
import time
import urllib.request

BRIDGE = "http://127.0.0.1:5011"

FSM_NAME = {
    0: "ZeroTorque 零力矩", 1: "Damp 卸力", 2: "FixStand/蹲",
    3: "Sit 坐", 4: "StandUp 起立", 200: "Start",
    500: "Start/balance", 501: "Walk 走跑", 702: "Lie2StandUp",
    706: "Squat2StandUp", 801: "BalanceExpert",
}
WALK_FSM = (501, 801)


def _get(path, timeout=4.0):
    with urllib.request.urlopen(BRIDGE + path, timeout=timeout) as r:
        return json.loads(r.read())


def read_bridge():
    d = _get("/state")
    imu = d.get("imu") or {}
    rpy = imu.get("rpy") or [0, 0, 0]
    motors = d.get("motors") or []
    # G1 29DOF 顺序：0..11 腿（L:0-5, R:6-11），膝 = 3 与 9
    knee_tau = 0.0
    knee_q = 0.0
    if len(motors) >= 12:
        knee_tau = abs(float(motors[3].get("tau", 0))) + abs(float(motors[9].get("tau", 0)))
        knee_q = float(motors[3].get("q", 0)) + float(motors[9].get("q", 0))
    bat = d.get("battery") or {}
    link = d.get("link") or {}
    return dict(
        roll=math.degrees(float(rpy[0])),
        pitch=math.degrees(float(rpy[1])),
        yaw=math.degrees(float(rpy[2])),
        acc=imu.get("acc") or [],
        knee_tau=knee_tau,
        knee_q=knee_q,
        soc=bat.get("soc"),
        volt=bat.get("voltage_v"),
        cur=bat.get("current_a"),
        lowstate_hz=link.get("lowstate_hz"),
        mode_machine=link.get("mode_machine"),
        n_motors=len(motors),
    )


def read_fsm():
    """只用 GetFsmId 判断服务可用性 —— GetServerApiVersion 在 G1 上恒返 3102。"""
    try:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
    except Exception as e:  # noqa: BLE001
        return None, f"SDK 不可用: {e}"
    try:
        ChannelFactoryInitialize(0)
    except Exception:  # noqa: BLE001
        pass   # 已初始化过会抛，忽略
    try:
        c = LocoClient()
        c.SetTimeout(6.0)
        c.Init()
        code, v = c.GetFsmId()
        if code != 0:
            return None, f"GetFsmId code={code}"
        return int(v), ""
    except Exception as e:  # noqa: BLE001
        return None, f"{type(e).__name__}: {e}"


def count_odom(seconds=4.0):
    """订阅 rt/odommodestate 数帧。只订阅，不发。"""
    try:
        from unitree_sdk2py.core.channel import (
            ChannelFactoryInitialize, ChannelSubscriber,
        )
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_
    except Exception as e:  # noqa: BLE001
        return None, f"SDK 不可用: {e}"
    try:
        ChannelFactoryInitialize(0)
    except Exception:  # noqa: BLE001
        pass

    box = {"n": 0, "last": None}

    def cb(m):
        box["n"] += 1
        try:
            box["last"] = (float(m.position[0]), float(m.position[1]),
                           float(m.position[2]))
        except Exception:  # noqa: BLE001
            pass

    try:
        sub = ChannelSubscriber("rt/odommodestate", SportModeState_)
        sub.Init(cb, 10)
    except Exception as e:  # noqa: BLE001
        return None, f"订阅失败: {e}"

    t0 = time.time()
    while time.time() - t0 < seconds:
        time.sleep(0.05)
    try:
        sub.Close()
    except Exception:  # noqa: BLE001
        pass
    return box["n"], box["last"]


def main():
    odom_sec = 4.0
    if "--odom" in sys.argv:
        i = sys.argv.index("--odom")
        if i + 1 < len(sys.argv):
            odom_sec = float(sys.argv[i + 1])

    print("=" * 62)
    print("  L3 上机前置体检（只读，不发任何指令）")
    print("=" * 62)

    try:
        s = read_bridge()
    except Exception as e:  # noqa: BLE001
        sys.exit(f"✗ bridge 不可用（127.0.0.1:5011）：{e}\n  先把时迁主控台打开")

    print(f"  电量        {s['soc']}%  {s['volt']:.2f} V  {s['cur']:+.2f} A")
    print(f"  低层频率    {s['lowstate_hz']:.0f} Hz   mode_machine={s['mode_machine']}"
          f"   电机 {s['n_motors']} 路")
    print(f"  IMU 倾角    roll {s['roll']:+.1f}°  pitch {s['pitch']:+.1f}°"
          f"  yaw {s['yaw']:+.1f}°")
    if s["acc"]:
        ax, ay, az = s["acc"]
        print(f"  IMU 加速度  x{ax:+.2f} y{ay:+.2f} z{az:+.2f}"
              f"   → {'直立' if abs(az) > max(abs(ax), abs(ay)) else '⚠ 非直立（躺/趴）'}")
    print(f"  膝力矩合计  {s['knee_tau']:.1f} N·m   膝角合计 {s['knee_q']:+.2f} rad")

    fsm, err = read_fsm()
    if fsm is None:
        print(f"  FSM         ?  （{err}）")
        print("              ⚠ 读不到 FSM 就不能确认在走跑模式，禁止发速度")
    else:
        print(f"  FSM         {fsm}  {FSM_NAME.get(fsm, '未知')}"
              f"   {'✓ 可走' if fsm in WALK_FSM else '⛔ 不可走'}")

    print(f"\n  听 rt/odommodestate {odom_sec:.0f} s …")
    n, last = count_odom(odom_sec)
    if n is None:
        print(f"  ✗ {last}")
    elif n == 0:
        print("  ✗ 0 帧 —— 没有里程计，nav 无法定位，只能跑 VFH 反应式")
    else:
        hz = n / odom_sec
        print(f"  ✓ {n} 帧 / {hz:.1f} Hz   最后位置 {last}")
        if hz < 10:
            print("  ⚠ 频率偏低，定位会抖，建议只跑 ≤0.25 m/s")

    # ---------------- 判定 ----------------
    print("\n" + "-" * 62)
    blockers = []
    if s["soc"] is not None and s["soc"] < 40:
        blockers.append(f"电量 {s['soc']}% < 40%，实走前先充")
    if fsm is not None and fsm not in WALK_FSM:
        blockers.append(f"FSM={fsm} 不是走跑模式（需 501/801）")
    if s["knee_tau"] < 4.0:
        blockers.append(f"膝力矩 {s['knee_tau']:.1f} N·m 太低，腿没承重（会直接塌）")
    if abs(s["pitch"]) > 18 or abs(s["roll"]) > 18:
        blockers.append(f"姿态倾斜 roll {s['roll']:.0f}° pitch {s['pitch']:.0f}°")
    if n == 0:
        blockers.append("无里程计 → 只能 VFH，不能做 A* 闭环")

    if blockers:
        print("  ⛔ 现在不能做实走验证：")
        for b in blockers:
            print(f"     · {b}")
    else:
        print("  ✓ 硬件条件齐备，可以做实走验证（仍需人工确认）")
    print("-" * 62)


if __name__ == "__main__":
    main()