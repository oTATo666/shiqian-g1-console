# -*- coding: utf-8 -*-
"""FSM 3（Velocity / RLBase）自平衡验证。

要回答的问题
------------
FSM 4 已实测证明只是"姿态锁定"：
  · 松吊带后 pitch 从 5.4° 变 18.2°，但关节角一点没变（髋 -0.293 / 膝 +0.607）
  · 膝力矩只有 2 N·m，远低于承重所需的 20 N·m
  → 它不会主动把重心拉回来

FSM 3 在 rl_sar/config.yaml 里标为 `Velocity: type: RLBase`，
是强化学习步态策略，理论上具备真正的平衡能力。

判据（关键：区分"锁定"和"平衡"）
------------------------------
  ★ 平衡的特征：关节角**会变**（策略在微调），力矩**波动**且量级上到承重区间
  ★ 锁定的特征：关节角**固定**，力矩**恒定**，倾角**固定**
  所以本脚本重点看 q 和 tau 的**标准差**，而不是只看均值。

安全
----
· 全程 20 Hz 监控，pitch/roll 超过阈值立刻自动 Damp 回退
· 支持 Ctrl-C，退出时自动 Damp
· 必须保留吊带（绷紧要能兜住）
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pipeline.reception.robot import G1Link  # noqa: E402

# 安全阈值
TILT_ABORT = 28.0       # 倾角到这里立刻退回阻尼
TILT_WARN = 22.0


def snap(link):
    with link._lock:
        ls = link._low_state
    if ls is None:
        return None
    q = np.array([float(np.atleast_1d(ls.motor_state[i].q)[0]) for i in range(12)])
    tau = np.array([float(np.atleast_1d(ls.motor_state[i].tau_est)[0]) for i in range(12)])
    dq = np.array([float(np.atleast_1d(ls.motor_state[i].dq)[0]) for i in range(12)])
    rpy = [np.degrees(float(ls.imu_state.rpy[k])) for k in range(3)]
    return dict(q=q, tau=tau, dq=dq, roll=rpy[0], pitch=rpy[1], yaw=rpy[2],
                tilt=float(np.hypot(rpy[0], rpy[1])),
                knee=float(abs(tau[3]) + abs(tau[9])),
                ank=float(abs(tau[4]) + abs(tau[10])),
                hip=float(abs(tau[0]) + abs(tau[6])))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fsm", type=int, default=3, help="要验证的 FSM，默认 3")
    ap.add_argument("--seconds", type=float, default=25.0)
    ap.add_argument("--hold-damp-first", type=float, default=1.2)
    ap.add_argument("--iface", default="auto")
    args = ap.parse_args()

    link = G1Link(iface=args.iface, dry_run=False)
    link.connect()
    time.sleep(0.8)
    loco = link._loco_ref()

    s0 = snap(link)
    _, f0 = link.mode()
    st = link._refresh()
    print("=" * 76)
    print(f"起始 FSM={f0}  pitch={s0['pitch']:+.1f}°  roll={s0['roll']:+.1f}°  SOC={st.soc}%")
    print(f"     髋 {s0['q'][0]:+.3f}/{s0['q'][6]:+.3f}  膝 {s0['q'][3]:+.3f}/{s0['q'][9]:+.3f}  "
          f"膝tau {s0['knee']:.1f}")
    print("=" * 76)
    print(f"\n切到 FSM {args.fsm}（{args.seconds:.0f} 秒监控，倾角 >{TILT_ABORT:.0f}° 自动退回）")
    print("⚠ 请确保吊带已绷紧、能兜住，人不要离开\n")

    # 先阻尼，保证干净起点
    print(f"  先 Damp() {args.hold_damp_first:.1f}s…")
    loco.Damp()
    time.sleep(args.hold_damp_first)

    try:
        loco.SetFsmId(int(args.fsm))
        print(f"  已发送 SetFsmId({args.fsm})")
    except Exception as e:  # noqa: BLE001
        print(f"  SetFsmId 异常：{e}")
        return

    rows = []
    aborted = False
    t0 = time.time()
    print(f"\n{'t(s)':>5} {'FSM':>4} {'pitch':>7} {'roll':>6} {'倾角':>6} "
          f"{'髋(L/R)':>14} {'膝(L/R)':>14} {'膝tau':>6} {'踝tau':>6}")
    print("-" * 90)
    last_print = 0.0

    try:
        while time.time() - t0 < args.seconds:
            s = snap(link)
            if s is None:
                time.sleep(0.05)
                continue
            _, f = link.mode()
            el = time.time() - t0
            rows.append(dict(t=el, fsm=f, **{k: s[k] for k in
                                             ("q", "tau", "roll", "pitch", "tilt",
                                              "knee", "ank", "hip")}))

            if el - last_print >= 1.0:
                last_print = el
                print(f"{el:>5.1f} {str(f):>4} {s['pitch']:>+7.1f} {s['roll']:>+6.1f} "
                      f"{s['tilt']:>6.1f} "
                      f"{s['q'][0]:>+6.2f}/{s['q'][6]:>+6.2f} "
                      f"{s['q'][3]:>+6.2f}/{s['q'][9]:>+6.2f} "
                      f"{s['knee']:>6.1f} {s['ank']:>6.1f}")

            if s["tilt"] > TILT_ABORT:
                print(f"\n  ⚠ 倾角 {s['tilt']:.1f}° 超过 {TILT_ABORT:.0f}°，自动退回阻尼！")
                loco.Damp()
                aborted = True
                break

            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\n  手动中断，退回阻尼…")
        loco.Damp()
        aborted = True

    time.sleep(0.5)
    s1 = snap(link)
    _, f1 = link.mode()

    print("\n" + "=" * 76)
    print("分析")
    print("=" * 76)
    if not rows:
        print("无数据")
        return

    Q = np.array([r["q"] for r in rows])
    T = np.array([r["tau"] for r in rows])
    pitch = np.array([r["pitch"] for r in rows])
    tilt = np.array([r["tilt"] for r in rows])

    print(f"采样 {len(rows)} 帧 / {rows[-1]['t']:.1f}s   结束 FSM={f1}  "
          f"{'（因倾角过大被中止）' if aborted else ''}")
    print()
    print(f"{'指标':<12}{'均值':>10}{'标准差':>10}{'范围':>20}")
    for name, arr in (("pitch", pitch), ("倾角", tilt),
                      ("髋L", Q[:, 0]), ("膝L", Q[:, 3]), ("踝PL", Q[:, 4]),
                      ("膝tau", T[:, 3] + T[:, 9])):
        print(f"{name:<12}{arr.mean():>10.2f}{arr.std():>10.3f}"
              f"{f'{arr.min():.2f} ~ {arr.max():.2f}':>20}")

    print()
    print("判读（关键看标准差）：")
    q_std = float(Q[:, [0, 3, 4, 6, 9, 10]].std(axis=0).mean())
    tau_std = float((T[:, 3] + T[:, 9]).std())
    knee_abs = float(abs(T[:, 3] + T[:, 9]).mean())
    pitch_std = float(pitch.std())

    if q_std > 0.01 and tau_std > 1.0:
        print(f"  ✓ 关节角在动（std {q_std:.4f}）且力矩在变（std {tau_std:.2f}）")
        print("    → 这是**主动平衡控制**的特征，策略在实时修正")
        if knee_abs > 12:
            print(f"  ✓ 膝力矩均值 {knee_abs:.1f} N·m，已到承重区间")
            print("  → FSM {} 具备自平衡承重能力，可以进入走路测试".format(args.fsm))
        else:
            print(f"  △ 膝力矩均值仅 {knee_abs:.1f} N·m，可能吊带仍在分担重量")
            print("  → 平衡是真的，但还没完全承重；建议再松吊带一点重测")
    elif pitch_std < 0.5 and q_std < 0.005:
        print(f"  ✗ 关节角几乎不动（std {q_std:.5f}），倾角固定（std {pitch_std:.2f}）")
        print("    → 又是**姿态锁定**，不是平衡控制。FSM {} 也不具备自平衡。".format(args.fsm))
        print("  → 需要走遥控器手动路径，或检查固件是否需要特定前置条件")
    else:
        print(f"  △ 介于两者之间：q_std {q_std:.4f} / tau_std {tau_std:.2f} / "
              f"pitch_std {pitch_std:.2f}")
        print("  → 建议延长观察时间，或检查吊带松紧是否影响了判断")

    if tilt.max() > TILT_WARN:
        print(f"  ⚠ 倾角峰值 {tilt.max():.1f}°，重心偏得较多，走路前要解决")

    print("=" * 76)


if __name__ == "__main__":
    main()