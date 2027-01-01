# -*- coding: utf-8 -*-
"""只读探测：机器人当前 FSM / 模式 / 是否具备固件级舞蹈。

为什么要它
----------
DevKit 的 config.yaml 写着固件 FSM 表：
    Passive=1  FixStand=2  Velocity=3  Mimic_Dance_102=101  Mimic_Gangnam_Style=102
如果固件真的带 101，那"跳舞"这件事根本不需要吊架、不需要调试模式、
不需要在电脑上跑策略 —— 用 SetFsmId(101) 就够了。

这个脚本只读，不发任何运动指令。
"""
import sys
import time

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient

FSM_NAMES = {
    0: "ZeroTorque",
    1: "Passive/Damp",
    2: "FixStand",
    3: "Velocity(走)",
    4: "Squat2StandUp",
    5: "StandUp2Squat",
    6: "Lie2StandUp",
    101: "Mimic_Dance_102 ★",
    102: "Mimic_Gangnam_Style ★",
    200: "??",
    702: "HighStand?",
    706: "LowStand?",
}


def main():
    iface = sys.argv[1] if len(sys.argv) > 1 else "192.168.123.222"
    ChannelFactoryInitialize(0, iface)

    loco = LocoClient()
    loco.SetTimeout(10.0)
    loco.Init()

    print("=" * 60)
    try:
        code, ver = loco.GetApiVersion()
        print(f"运动服务 API 版本 : {ver if code == 0 else 'ERR ' + str(code)}")
    except Exception as e:  # noqa: BLE001
        print(f"API 版本          : 取不到（{e}）")

    try:
        code, fsm = loco.GetFsmId()
        if code == 0:
            name = FSM_NAMES.get(fsm, "未知")
            print(f"当前 FSM          : {fsm}  ({name})")
        else:
            print(f"当前 FSM          : ERR code={code}")
    except Exception as e:  # noqa: BLE001
        print(f"当前 FSM          : 取不到（{e}）")

    try:
        code, lease = loco.GetLeaseId()
        print(f"Lease             : {lease if code == 0 else 'ERR'}")
    except Exception as e:  # noqa: BLE001
        print(f"Lease             : 取不到（{e}）")

    try:
        ac = AudioClient()
        ac.Init()
        code, vol = ac.GetVolume()
        print(f"音量              : {vol if code == 0 else 'ERR'}")
    except Exception as e:  # noqa: BLE001
        print(f"音量              : 取不到（{e}）")

    print("=" * 60)
    print("说明：本脚本只读，没有发送任何运动指令。")
    print("      FSM 101/102 若可用 = 固件自带整身舞蹈，无需吊架与调试模式。")


if __name__ == "__main__":
    main()