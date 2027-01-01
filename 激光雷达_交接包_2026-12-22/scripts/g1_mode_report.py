# -*- coding: utf-8 -*-
"""Read-only robot mode report: FSM id, motion mode name, battery.

Usage:
    python scripts/g1_mode_report.py 192.168.123.222
"""
import sys
import time

from unitree_sdk2py.core import channel
from unitree_sdk2py.core.channel import ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_


def bind(ip):
    channel.ChannelConfigHasInterface = channel.ChannelConfigHasInterface.replace(
        'name="$__IF_NAME__$"', 'address="%s"' % ip)
    channel.ChannelFactoryInitialize(0, "lo")


def main():
    ip = sys.argv[1] if len(sys.argv) > 1 else "192.168.123.222"
    bind(ip)

    state = {}

    def cb(msg):
        state["ls"] = msg

    ChannelSubscriber("rt/lowstate", LowState_).Init(cb, 10)
    time.sleep(1.5)

    ls = state.get("ls")
    if ls is not None:
        print("lowstate: mode_machine=%s tick=%s" % (ls.mode_machine, ls.tick))
        print("  battery=%.1fV" % float(ls.motor_state[0].vol))
        rpy = ls.imu_state.rpy
        print("  rpy=(%.3f, %.3f, %.3f) rad" % (rpy[0], rpy[1], rpy[2]))
        en = 0
        for i in range(29):
            ms = ls.motor_state[i]
            if int(getattr(ms, "mode", 0)) == 1:
                en += 1
        print("  enabled motors=%d/29" % en)
    else:
        print("lowstate: NO DATA")

    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
    lc = LocoClient()
    lc.SetTimeout(5.0)
    lc.Init()
    print("LocoClient.GetFsmId ->", lc.GetFsmId())

    try:
        from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
        ac = AudioClient()
        ac.SetTimeout(3.0)
        ac.Init()
        print("AudioClient.GetVolume ->", ac.GetVolume())
    except Exception as e:  # noqa: BLE001
        print("AudioClient:", e)
    return 0


if __name__ == "__main__":
    sys.exit(main())