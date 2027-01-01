# -*- coding: utf-8 -*-
"""查 MotionSwitcher 模式：ai / normal / advanced / lowlevel。

为什么这一步最关键
------------------
宇树 G1 的运控模式决定了"谁能动腿"：
  · ai / normal / advanced  → 固件运控在跑，LocoClient.Move/SetFsmId 有效
  · lowlevel（调试模式）    → 固件运控已释放，只剩 lowcmd 直控，**没有平衡**
  · FSM 0 (ZeroTorque)      → 腿是软的，谁都不能直接让它走

现在实测 FSM=0、力矩 0.09 N·m —— 必须先搞清是"固件在但零力矩"
还是"固件已被释放"。这两者的救法完全不同。纯只读。
"""
import sys

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient


def main():
    ChannelFactoryInitialize(0)
    print("=" * 62)

    # ---- LocoClient 侧 ----
    loco = LocoClient()
    loco.SetTimeout(10.0)
    loco.Init()
    try:
        r = loco.GetFsmId()
        print(f"LocoClient.GetFsmId() -> {r}")
    except Exception as e:  # noqa: BLE001
        print(f"GetFsmId 失败: {e}")
    try:
        r = loco.GetApiVersion()
        print(f"LocoClient.GetApiVersion() -> {r}")
    except Exception as e:  # noqa: BLE001
        print(f"GetApiVersion 失败: {e}")
    try:
        r = loco.GetLeaseId()
        print(f"LocoClient.GetLeaseId() -> {r}")
    except Exception as e:  # noqa: BLE001
        print(f"GetLeaseId 失败: {e}")

    print("-" * 62)

    # ---- MotionSwitcher 侧（这里才是真相）----
    msc = MotionSwitcherClient()
    try:
        msc.SetTimeout(10.0)
        msc.Init()
    except Exception as e:  # noqa: BLE001
        print(f"MotionSwitcher 初始化失败: {e}")
        sys.exit(1)

    name, form = None, None
    try:
        code, res = msc.CheckMode()
        print(f"MotionSwitcher.CheckMode() code={code}")
        print(f"  res = {res}")
        if isinstance(res, dict):
            name = res.get("name", "")
            form = res.get("form", "")
    except Exception as e:  # noqa: BLE001
        print(f"CheckMode 失败: {e}")

    print("-" * 62)
    mode = (name or "").strip()
    if mode == "":
        print("当前模式名 = 空串")
        print("  → 这是**调试模式（lowlevel）**：固件运控已释放，")
        print("    腿没有固件平衡，lowcmd 直控才生效。")
        print("    救法：遥控器 L2+B 进阻尼，再 L2+A 回主运控；")
        print("          或用 MotionSwitcherClient.SelectMode('ai')")
    elif mode in ("ai", "normal", "advanced"):
        print(f"当前模式 = {mode}（固件运控在跑）")
        print("  → LocoClient 的运动指令有效，SetFsmId(2) 可站起。")
    else:
        print(f"当前模式 = {mode}（未知，需现场确认）")
    print("=" * 62)
    print("注意：本脚本只读，没有切换任何模式、没有发运动指令。")


if __name__ == "__main__":
    main()