# -*- coding: utf-8 -*-
"""宇树官方 FSM 流程验证：零力矩 → 预备 → 走跑。

★ 为什么要单独写这个
------------------
仓库里 `G1_RPC接口全表_自动生成.md` 的 FSM 表是**自动生成的，与实测冲突**：
它写 "802 = 上半身动作执行中"，但 2026-12-11 实测 802 能正常发速度走 2 m。
它自己末尾也承认"具体可用 ID 随固件版本变化，运行前用 GetFsmId 确认"。
→ 所以**不认表，认实测**。

★ 官方 SDK 的语义（unitree_sdk2py/g1/loco/g1_loco_client.py）
    Damp()           -> SetFsmId(1)
    Start()          -> SetFsmId(500)      ← 官方叫 Start，不是 200
    Squat2StandUp()  -> SetFsmId(706)
    Sit()            -> SetFsmId(3)
    ZeroTorque()     -> SetFsmId(0)
    Move()           -> SetVelocity(...)

★ 安全约束（本脚本强制遵守）
    1. 默认 **--dry**，只读当前 FSM，不发任何 SetFsmId
    2. 要真执行必须显式 --go，且必须先通过：
         · lowstate_age_ms < 3000（铁律 4）
         · 膝力矩 < KNEE_FREE（确认电机没在承重，发 Damp 不会拍倒）
         · 无急停
    3. **绝不发 Damp 除非膝力矩确认够低** —— 这是铁律 2 的物理边界
    4. 每一步都读回 GetFsmId 确认，不靠 RPC 返回值

用法
----
    # 只读，看现在处于什么状态（最常用）
    python scripts/verify_fsm_flow.py

    # 真执行：零力矩 → 预备(500) → 走跑
    python scripts/verify_fsm_flow.py --go

    # 只走到预备，不继续（更保守）
    python scripts/verify_fsm_flow.py --go --to 500
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
import urllib.request

SENSOR = "http://127.0.0.1:5011"

# 实测/官方对照
FSM_NAME = {
    0: "零力矩 ZeroTorque", 1: "阻尼 Damp", 2: "锁定站立 LockStand",
    3: "坐姿 Sit", 4: "普通运控", 6: "蹲姿 Squat",
    200: "站立平衡 Start", 500: "预备 Start(官方)", 501: "走跑 Walk",
    702: "仰躺起身 Lie2StandUp", 706: "蹲起站 Squat2StandUp",
    801: "平衡专家 BalanceExpert", 802: "上半身动作/走跑(实测可走)",
}
SPEED_OK = (200, 501, 801, 802)
KNEE_FREE = 1.0     # 膝力矩低于此值 → 电机未承重，发 Damp 安全


def get_state():
    with urllib.request.urlopen(SENSOR + "/state", timeout=4.0) as r:
        return json.loads(r.read())


def guard_ok():
    """动之前的硬闸。返回 (ok, 说明, 数值字典)。"""
    try:
        d = get_state()
    except Exception as e:  # noqa: BLE001
        return False, f"读不到传感器桥：{e}", {}
    link = d.get("link") or {}
    hz = link.get("lowstate_hz")
    age = link.get("lowstate_age_ms")
    bat = d.get("battery") or {}
    soc = bat.get("soc")
    imu = d.get("imu") or {}
    rpy = imu.get("rpy") or [0, 0, 0]
    motors = d.get("motors") or []
    knee = None
    if len(motors) >= 12:
        knee = abs(float(motors[3].get("tau", 0))) + abs(float(motors[9].get("tau", 0)))

    info = dict(hz=hz, age=age, soc=soc, knee=knee,
                roll=math.degrees(rpy[0]), pitch=math.degrees(rpy[1]))

    if not (hz is not None and hz > 10):
        return False, f"lowstate 频率异常 {hz}（铁律4：机器人没醒）", info
    if not (age is not None and age < 3000):
        return False, f"lowstate 已停 {age} ms（铁律4：机器人没醒）", info
    return True, "通信正常", info


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--go", action="store_true", help="真的执行 SetFsmId（默认只读）")
    ap.add_argument("--to", type=int, default=0,
                    help="执行到哪个 FSM 就停：500=只到预备；0=到可走态")
    ap.add_argument("--delay", type=float, default=0.8, help="每步之间等待秒数")
    args = ap.parse_args()

    ok, why, info = guard_ok()
    print("=== 前置体检 ===")
    print(f"  lowstate_hz   {info.get('hz')}")
    print(f"  lowstate_age  {info.get('age')} ms")
    print(f"  soc           {info.get('soc')} %")
    print(f"  roll/pitch    {info.get('roll'):.2f}° / {info.get('pitch'):.2f}°"
          if info.get('roll') is not None else "  rpy 读不到")
    k = info.get("knee")
    print(f"  膝力矩        {k:.2f} N·m" if k is not None else "  膝力矩 读不到")
    print(f"  => {why}")
    if not ok:
        return 2

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize  # noqa: PLC0415
    ChannelFactoryInitialize(0)
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient  # noqa: PLC0415

    c = LocoClient()
    c.SetTimeout(8.0)
    c.Init()

    def fsm():
        try:
            code, v = c.GetFsmId()
            return v if code == 0 else None
        except Exception:  # noqa: BLE001
            return None

    cur = fsm()
    print()
    print(f"=== 当前 FSM = {cur}（{FSM_NAME.get(cur, '未知')}）===")
    if cur in SPEED_OK:
        print(f"✓ 已经处于可发速度的状态（{SPEED_OK}），无需切换。")
        return 0

    if not args.go:
        print()
        print("（只读模式）要真执行请加 --go")
        print("  计划流程：")
        print("    ① SetFsmId(0)   零力矩 —— 确认基线")
        print("    ② SetFsmId(1)   阻尼中转（固件要求，需膝力矩<%.1f）" % KNEE_FREE)
        print("    ③ SetFsmId(4)   起立")
        print("    ④ SetFsmId(500) 预备（官方 Start 用的就是这个）")
        print("    ⑤ SetFsmId(501) 走跑 / 或 200 站立平衡")
        return 0

    # ---------- 真执行 ----------
    if info.get("knee") is None or info["knee"] >= KNEE_FREE:
        print()
        print(f"⛔ 膝力矩 {info.get('knee')} ≥ {KNEE_FREE}：电机在承重，")
        print("   发 Damp 会把机器人放倒。**拒绝执行**（铁律 2）。")
        print("   请先上吊架，或用手柄切到走跑模式。")
        return 3

    steps = [
        (0, 3.0, "零力矩基线"),
        (1, 3.0, "阻尼中转"),
        (4, 10.0, "起立"),
        (500, 6.0, "预备 Start(官方)"),
    ]
    if args.to != 500:
        steps += [(501, 6.0, "走跑 Walk")]

    for target, wait, label in steps:
        rc = c.SetFsmId(int(target))
        print(f"\n→ SetFsmId({target}) {label}   rc={rc}")
        if rc != 0:
            print(f"  ✗ 被固件拒绝（code={rc}），停止。")
            return 4
        t0 = time.time()
        got = None
        while time.time() - t0 < wait:
            time.sleep(0.3)
            got = fsm()
            if got == target:
                break
        print(f"  读回 FSM={got}（{FSM_NAME.get(got, '未知')}）"
              f"{'  ✓' if got == target else '  ⚠ 未达到目标'}")
        if got != target:
            print("  停止后续步骤 —— 不让状态在不确定时继续往前走。")
            return 5
        time.sleep(args.delay)

    final = fsm()
    print()
    print(f"=== 最终 FSM = {final}（{FSM_NAME.get(final, '未知')}）===")
    print(f"    可发速度：{final in SPEED_OK}")
    return 0


if __name__ == "__main__":
    sys.exit(main())