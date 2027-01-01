# -*- coding: utf-8 -*-
"""从当前 FSM 推到目标 FSM，**绝不发 Damp**。

专门解决 4 → 500 走不通、必须 4 → 200 的情况。

为什么单独写
------------
`verify_fsm_flow.py` 走的是 0→1→4→500 全链。实测 **4→500 上不去**
（fsm 停在 4），与 memory 里"4 → 500 本机走不通，必须走 4 → 200"一致。
这个脚本只做"单步推进"，且**永不含 1**，所以从 FSM=4 往上推是安全的。

用法
----
    python scripts/push_fsm.py 200      # 推到站立平衡
    python scripts/push_fsm.py 501      # 推到走跑
    python scripts/push_fsm.py           # 不带参：只读当前状态
"""
from __future__ import annotations

import sys
import time

FSM_NAME = {
    0: "零力矩", 1: "阻尼", 2: "锁定站立", 3: "坐姿", 4: "普通运控",
    6: "蹲姿", 200: "站立平衡", 500: "预备", 501: "走跑",
    702: "仰躺起身", 706: "蹲起站", 801: "平衡专家", 802: "走跑/上半身(实测可走)",
}
SPEED_OK = (200, 501, 801, 802)

# ★ 允许作为**起点**的 FSM —— 都是电机会使力、机器人已经站着的状态。
#   从这些状态往上推是安全的；但如果目标是 1（Damp）就绝对禁止。
SAFE_FROM = (2, 4, 6, 200, 500, 501, 702, 706, 801, 802)


def main() -> int:
    target = int(sys.argv[1]) if len(sys.argv) > 1 else None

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
    print(f"当前 FSM = {cur}（{FSM_NAME.get(cur, '未知')}）")
    if target is None:
        return 0

    # ★ 铁律 2：本脚本永不发 1（Damp）
    if target == 1:
        print("⛔ 拒绝：本脚本不允许发 Damp(1)（铁律 2）。")
        return 2
    if cur not in SAFE_FROM:
        print(f"⛔ 当前 FSM={cur} 不在安全起点集合 {SAFE_FROM} 内，"
              f"请先确认机器人姿态（可能需要完整起立链）。")
        return 3

    rc = c.SetFsmId(int(target))
    print(f"→ SetFsmId({target}) {FSM_NAME.get(target,'?')}   rc={rc}")
    if rc != 0:
        print("  ✗ 固件拒绝")
        return 4

    t0 = time.time()
    got = cur
    while time.time() - t0 < 8.0:
        time.sleep(0.3)
        got = fsm()
        if got == target:
            break
    print(f"  读回 FSM={got}（{FSM_NAME.get(got, '未知')}）"
          f"{'  ✓' if got == target else '  ⚠ 未达到'}")
    if got == target:
        print(f"  可发速度：{got in SPEED_OK}")
        return 0
    return 5


if __name__ == "__main__":
    sys.exit(main())