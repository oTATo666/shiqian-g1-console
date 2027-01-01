# -*- coding: utf-8 -*-
"""读真实 BMS 电池状态：rt/lf/bmsstate。

为什么这个才对
--------------
之前我用 `motor_state[i].vol`（电机母线电压）去猜 SOC，那是错的：
  · 母线电压在大电流时会被拉低，静置也会漂
  · G1 的 BMS 直接上报 **soc / soh / 电流 / 每节电压 / 循环次数**
时迁主控台（shiqian_v9/sensor_bridge.py 的 on_bms）用的就是这条，
所以控制台里显示的电量是准的。

话题：rt/lf/bmsstate（unitree_hg.msg.dds_.BmsState_）
字段：soc, soh, current(mA), bmsvoltage[0](mV), cell_vol[](mV),
      temperature[], cycle, ...
"""
import sys
import time

import numpy as np

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import BmsState_

LOW = {"m": None, "t": 0.0, "n": 0}


def on_msg(m):
    LOW["m"] = m
    LOW["t"] = time.time()
    LOW["n"] += 1


def g(obj, name, default=None):
    try:
        return getattr(obj, name)
    except Exception:  # noqa: BLE001
        return default


def main():
    wait = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
    ChannelFactoryInitialize(0)
    sub = ChannelSubscriber("rt/lf/bmsstate", BmsState_)
    sub.Init(on_msg, 10)

    t0 = time.time()
    while LOW["m"] is None and time.time() - t0 < wait:
        time.sleep(0.05)

    if LOW["m"] is None:
        print("=" * 60)
        print(f"{wait:.0f} 秒内没收到 rt/lf/bmsstate。")
        print("可能原因：")
        print("  · 这台机器的 BMS 走别的域/网段")
        print("  · 控制台是通过 SSH 在机器人本机读的（域不同）")
        print("  · 该固件版本不发布此话题")
        print("=" * 60)
        sys.exit(1)

    m = LOW["m"]
    soc = g(m, "soc")
    soh = g(m, "soh")
    cur = g(m, "current")
    volts = list(g(m, "bmsvoltage", []) or [])
    cells = list(g(m, "cell_vol", []) or [])
    temps = list(g(m, "temperature", []) or [])
    cycle = g(m, "cycle")

    print("=" * 60)
    print("G1 真实 BMS 状态（rt/lf/bmsstate）")
    print("-" * 60)
    if soc is not None:
        print(f"电量 SOC       : {int(soc)} %")
    if soh is not None:
        print(f"健康度 SOH     : {int(soh)} %")
    if cur is not None:
        print(f"电流           : {float(cur) / 1000.0:+.2f} A")
    if volts:
        # bmsvoltage[0] 单位 mV，是整包电压
        print(f"整包电压       : {float(volts[0]) / 1000.0:.2f} V")
    real_cells = [int(v) for v in cells if int(v) > 0]
    if real_cells:
        print(f"电芯数         : {len(real_cells)} 串")
        print(f"电芯电压       : {min(real_cells)} ~ {max(real_cells)} mV "
              f"（{min(real_cells)/1000:.3f} ~ {max(real_cells)/1000:.3f} V）")
        print(f"压差           : {max(real_cells) - min(real_cells)} mV "
              f"{'（均衡良好）' if max(real_cells)-min(real_cells) < 80 else '（压差偏大，需关注）'}")
    real_temps = [int(t) for t in temps if -40 < int(t) < 120]
    if real_temps:
        print(f"电芯温度       : {min(real_temps)} ~ {max(real_temps)} ℃")
    if cycle is not None:
        print(f"循环次数       : {int(cycle)}")
    print(f"数据新鲜度     : {(time.time() - LOW['t']) * 1000:.0f} ms  "
          f"（累计 {LOW['n']} 帧）")
    print("=" * 60)


if __name__ == "__main__":
    main()