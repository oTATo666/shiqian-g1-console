# -*- coding: utf-8 -*-
"""读真实电池状态：13S 锂电的电压 → 每节电压 → 估算 SOC。

为什么不用固定 48 V 阈值
------------------------
G1 EDU 是 **13 串锂电池**（官方参数）：
    满电 4.2 V/cell × 13 = 54.6 V
    标称 3.6 V/cell × 13 = 46.8 V
    空 3.0 V/cell × 13 = 39.0 V
所以"46 V"不是"没电"，而是**接近标称的中间电量**。
用固定 48 V 当红线是错的 —— 它会把 60% 电量误判成不足。

本脚本按每节电压查锂电放电曲线估 SOC，并给出真实可用性判断。
"""
import sys
import time

import numpy as np

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

CELLS = 13
V_FULL = 4.20
V_NOM = 3.60
V_EMPTY = 3.00

# 单节锂电静置电压 → SOC 经验曲线（3.0~4.2V）
CURVE = [
    (4.20, 100), (4.10, 95), (4.00, 88), (3.95, 82), (3.90, 76),
    (3.85, 68), (3.80, 60), (3.75, 52), (3.70, 44), (3.65, 36),
    (3.60, 30), (3.55, 24), (3.50, 18), (3.45, 13), (3.40, 9),
    (3.30, 5), (3.20, 2), (3.00, 0),
]

LOW = {"m": None}


def on_msg(m):
    LOW["m"] = m


def estimate_soc(v_cell):
    """按静置曲线插值。"""
    if v_cell >= CURVE[0][0]:
        return 100.0
    if v_cell <= CURVE[-1][0]:
        return 0.0
    for (v1, s1), (v2, s2) in zip(CURVE, CURVE[1:]):
        if v2 <= v_cell <= v1:
            t = (v_cell - v2) / (v1 - v2)
            return s2 + t * (s1 - s2)
    return 0.0


def main():
    n_samples = int(sys.argv[1]) if len(sys.argv) > 1 else 30
    ChannelFactoryInitialize(0)
    ChannelSubscriber("rt/lowstate", LowState_).Init(on_msg, 10)

    vs = []
    temps = []
    for _ in range(n_samples):
        LOW["m"] = None
        t0 = time.time()
        while LOW["m"] is None and time.time() - t0 < 3.0:
            time.sleep(0.02)
        if LOW["m"] is None:
            continue
        m = LOW["m"]
        n = len(m.motor_state)
        vs.append([float(m.motor_state[i].vol) for i in range(min(n, 29))])
        temps.append([float(np.atleast_1d(m.motor_state[i].temperature)[0])
                      for i in range(min(n, 29))])
        time.sleep(0.1)

    if not vs:
        sys.exit("没读到 lowstate")

    V = np.array(vs)                    # (samples, 29)
    T = np.array(temps)
    v_pack = float(np.median(V))        # 29 个电机报的是同一路母线电压
    v_cell = v_pack / CELLS
    soc = estimate_soc(v_cell)

    print("=" * 64)
    print("G1 EDU 电池状态（13 串锂电，官方：满电 54.6 V / 标称 46.8 V）")
    print("-" * 64)
    print(f"母线电压       : {v_pack:.2f} V   （采样 {len(V)} 次，"
          f"波动 {V.min():.2f}~{V.max():.2f} V）")
    print(f"单节电压       : {v_cell:.3f} V/cell")
    print(f"估算电量 SOC   : 约 {soc:.0f}%")
    print(f"电机温度       : {T.min():.0f}~{T.max():.0f} ℃")
    print("-" * 64)

    # 满电/标称/空 的对照
    print(f"对照：满电 {V_FULL * CELLS:.1f} V  标称 {V_NOM * CELLS:.1f} V  "
          f"空电 {V_EMPTY * CELLS:.1f} V")
    print()

    if v_cell >= 3.85:
        verdict = "电量健康，可正常演出（跳舞等高负载也没问题）"
    elif v_cell >= 3.70:
        verdict = "电量中等，可演出；跳整身舞建议先补电"
    elif v_cell >= 3.55:
        verdict = "电量偏低，适合短时动作；整身舞/长时间行走建议充电"
    elif v_cell >= 3.40:
        verdict = "电量低，只建议做站立与上半身动作，尽快充电"
    else:
        verdict = "电量很低，请立即充电，不要做高负载动作"
    print(f"判读：{verdict}")
    print("=" * 64)
    print("注意：这是**静置电压**估算法。大电流动作时电压会被拉低")
    print("      （瞬态掉到 42~43 V 属正常），停止后会回升，不代表没电。")


if __name__ == "__main__":
    main()