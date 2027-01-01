# -*- coding: utf-8 -*-
"""诊断：低相关性是不是"相位错位"造成的？

l3_verify_motion 里 rec_ref 用绝对时间 t 采样，但 ObsBuilder 内部的
builder.t 是从 settle 之后才从 0 开始的 —— 差了 settle 秒。
本脚本做时移搜索，看把参考平移多少帧后相关性回到正常水平。
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pipeline import policy_runner as P  # noqa: E402


def collect(seconds=29.0, settle=0.6, policy_hz=50.0, control_dt=0.002):
    import mujoco

    policy_dir = P.POLICY_DIR
    motion = os.path.join(policy_dir, "G1_Take_102.bvh_60hz.csv")
    cfg = P.PolicyConfig(policy_dir)
    ref = P.MotionRef(motion, fps=P._guess_fps(motion))
    pol = P.Policy(cfg)
    builder = P.ObsBuilder(cfg, ref)

    model = mujoco.MjModel.from_xml_path(P.MJCF)
    model.dof_damping[:] = 0.6
    model.dof_armature[:] = 0.02
    data = mujoco.MjData(model)
    jids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in P.SDK_JOINT_NAMES]
    qadr = [model.jnt_qposadr[j] for j in jids]
    vadr = [model.jnt_dofadr[j] for j in jids]
    act_for_sdk = {}
    for a in range(model.nu):
        jid = int(model.actuator_trnid[a, 0])
        if jid in jids:
            act_for_sdk[jids.index(jid)] = a

    data.qpos[:] = model.qpos0
    data.qpos[0:3] = [0.0, 0.0, 0.775]
    data.qpos[3:7] = [1, 0, 0, 0]
    default_sdk = cfg.to_sdk(cfg.default)
    for k, adr in enumerate(qadr):
        data.qpos[adr] = default_sdk[k]
    mujoco.mj_forward(model, data)
    builder.reset(np.array([1, 0, 0, 0]), default_sdk)

    every = int(round(1.0 / policy_hz / control_dt))
    steps = int(seconds / control_dt)
    Q, Tsim, Tref, Z, YAW = [], [], [], [], []
    target_sdk = default_sdk.copy()
    action = np.zeros(29)

    for step in range(steps):
        t = step * control_dt
        if t >= settle and step % every == 0:
            q_sdk = np.array([data.qpos[a] for a in qadr])
            dq_sdk = np.array([data.qvel[a] for a in vadr])
            obs = builder.build(np.array(data.qpos[3:7]), np.array(data.qvel[3:6]), q_sdk, dq_sdk)
            action = pol.act(obs)
            builder.prev_action = action
            Q.append(q_sdk.copy())
            Tsim.append(t)
            Tref.append(builder.t)          # ← 真正送入观测的参考时间
            Z.append(float(data.qpos[2]))
            qw, qx, qy, qz = data.qpos[3:7]
            YAW.append(float(np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))))
            builder.advance(every * control_dt)
            target_sdk = cfg.to_sdk(cfg.default + cfg.scale * action)

        q_sdk = np.array([data.qpos[a] for a in qadr])
        dq_sdk = np.array([data.qvel[a] for a in vadr])
        tau = cfg.kp * (cfg.to_training(target_sdk) - cfg.to_training(q_sdk)) \
            - cfg.kd * cfg.to_training(dq_sdk)
        tau = np.clip(tau, -cfg.torque_limits, cfg.torque_limits)
        tau_sdk = cfg.to_sdk(tau)
        for k, a in act_for_sdk.items():
            data.ctrl[a] = tau_sdk[k]
        mujoco.mj_step(model, data)

    return (np.array(Q), np.array(Tsim), np.array(Tref), np.array(Z),
            np.array(YAW), ref, cfg)


def corr(a, b):
    if a.std() < 1e-9 or b.std() < 1e-9:
        return 0.0
    return float(np.corrcoef(a, b)[0, 1])


def main():
    Q, Tsim, Tref, Z, YAW, ref, cfg = collect()
    R = np.array([ref.sample(t)[0] for t in Tref])

    print(f"仿真 {len(Q)} 帧 / {Tsim[0]:.2f}~{Tsim[-1]:.2f}s  参考时间 {Tref[0]:.2f}~{Tref[-1]:.2f}s")
    print(f"机身高度 min {Z.min():.3f} mean {Z.mean():.3f}  偏航角 {np.degrees(YAW[0]):.1f}°→{np.degrees(YAW[-1]):.1f}°"
          f" (跨度 {np.degrees(YAW.max()-YAW.min()):.1f}°)")

    legs, arms = slice(0, 12), slice(15, 29)
    print("\nA. 与实际送入观测的参考对齐（反映跟踪质量）")
    print(f"   腿 corr {np.mean([corr(Q[:,i],R[:,i]) for i in range(12)]):.3f}  "
          f"err {np.abs(Q[:,legs]-R[:,legs]).mean():.3f}")
    print(f"   臂 corr {np.mean([corr(Q[:,i],R[:,i]) for i in range(15,29)]):.3f}  "
          f"err {np.abs(Q[:,arms]-R[:,arms]).mean():.3f}")

    print("\nB. 时移搜索（假设参考整体平移 k 帧）")
    fps_pol = 50.0
    best = None
    for k in range(-30, 31):
        if k >= 0:
            a, b = Q[:len(Q)-k], R[k:len(R)]
        else:
            a, b = Q[-k:], R[:len(R)+k]
        if len(a) < 100:
            continue
        c = np.mean([corr(a[:, i], b[:, i]) for i in range(29)])
        if best is None or c > best[1]:
            best = (k, c, k / fps_pol)
    print(f"   最佳平移 {best[0]} 帧 = {best[2]:+.2f}s → 平均 corr {best[1]:.3f}")

    print("\nC. 逐关节（对齐后）")
    print(f"{'关节':<26}{'实测std':>9}{'参考std':>9}{'corr':>8}{'err':>8}")
    for i, n in enumerate(P.SDK_JOINT_NAMES):
        print(f"{n:<26}{Q[:,i].std():>9.3f}{R[:,i].std():>9.3f}"
              f"{corr(Q[:,i],R[:,i]):>8.2f}{np.abs(Q[:,i]-R[:,i]).mean():>8.3f}")


if __name__ == "__main__":
    main()