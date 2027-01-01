# -*- coding: utf-8 -*-
"""L3 验证：策略到底"在跳"还是"站着不动"？

policy_sim 只报"未摔"，但未摔有两个可能：
  (a) 真的跟上了参考动作   (b) 策略放弃了跟踪，原地站着保平衡

本脚本补三个判据：
  1. 关节运动幅度 —— 实测各关节角的标准差，跟参考动作比
  2. 参考-实测相关性 —— 每个关节的相关系数，低了说明没跟
  3. 渲染 —— 抽 8 帧拼图，肉眼确认

用法:
    python scripts/l3_verify_motion.py --seconds 29
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pipeline import policy_runner as P  # noqa: E402


def run(seconds=29.0, policy_dir=None, motion=None, policy_hz=50.0,
        control_dt=0.002, settle=0.6):
    import mujoco

    policy_dir = policy_dir or P.POLICY_DIR
    motion = motion or os.path.join(policy_dir, "G1_Take_102.bvh_60hz.csv")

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

    every = max(1, int(round(1.0 / policy_hz / control_dt)))
    steps = int(seconds / control_dt)

    rec_q, rec_ref, rec_z, rec_t = [], [], [], []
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
            builder.advance(every * control_dt)
            target_sdk = cfg.to_sdk(cfg.default + cfg.scale * action)
            rec_q.append(q_sdk.copy())
            rec_ref.append(ref.sample(t)[0].copy())
            rec_z.append(float(data.qpos[2]))
            rec_t.append(t)

        q_sdk = np.array([data.qpos[a] for a in qadr])
        dq_sdk = np.array([data.qvel[a] for a in vadr])
        tau = cfg.kp * (cfg.to_training(target_sdk) - cfg.to_training(q_sdk)) \
            - cfg.kd * cfg.to_training(dq_sdk)
        tau = np.clip(tau, -cfg.torque_limits, cfg.torque_limits)
        tau_sdk = cfg.to_sdk(tau)
        for k, a in act_for_sdk.items():
            data.ctrl[a] = tau_sdk[k]
        mujoco.mj_step(model, data)

    Q = np.array(rec_q)
    R = np.array(rec_ref)
    Z = np.array(rec_z)

    # 判据 1：实测各关节 std vs 参考 std
    std_q = Q.std(axis=0)
    std_r = R.std(axis=0)
    ratio = std_q / np.maximum(std_r, 1e-6)

    # 判据 2：逐关节相关系数
    corr = np.zeros(29)
    for i in range(29):
        a, b = Q[:, i], R[:, i]
        if a.std() < 1e-9 or b.std() < 1e-9:
            corr[i] = 0.0
        else:
            corr[i] = float(np.corrcoef(a, b)[0, 1])

    # 判据 3：跟踪误差
    err = np.abs(Q - R).mean(axis=0)

    legs = slice(0, 12)
    arms = slice(15, 29)

    report = {
        "frames": len(Q),
        "min_z": round(float(Z.min()), 3),
        "mean_z": round(float(Z.mean()), 3),
        # 腿：如果策略只是站着，腿几乎不动，ratio 会很小
        "leg_std_meas": round(float(std_q[legs].mean()), 3),
        "leg_std_ref": round(float(std_r[legs].mean()), 3),
        "leg_ratio": round(float(ratio[legs].mean()), 3),
        "leg_corr": round(float(corr[legs].mean()), 3),
        "leg_err": round(float(err[legs].mean()), 3),
        # 臂：手臂是"跳舞"的直观指标
        "arm_std_meas": round(float(std_q[arms].mean()), 3),
        "arm_std_ref": round(float(std_r[arms].mean()), 3),
        "arm_ratio": round(float(ratio[arms].mean()), 3),
        "arm_corr": round(float(corr[arms].mean()), 3),
        "arm_err": round(float(err[arms].mean()), 3),
    }

    # 逐关节明细（名字 + std + corr）
    per = []
    for i, n in enumerate(P.SDK_JOINT_NAMES):
        per.append({
            "joint": n,
            "std_meas": round(float(std_q[i]), 3),
            "std_ref": round(float(std_r[i]), 3),
            "corr": round(float(corr[i]), 3),
        })

    return report, per, Q, R, Z, model, data


def render_frames(model, data, seconds, policy_dir=None, motion=None,
                  n_frames=8, out="output/l3_frames.png", size=(360, 480)):
    """重跑一遍并抽帧渲染拼图。"""
    import mujoco

    policy_dir = policy_dir or P.POLICY_DIR
    motion = motion or os.path.join(policy_dir, "G1_Take_102.bvh_60hz.csv")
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

    renderer = mujoco.Renderer(model, height=size[1], width=size[0])
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.distance = 2.6
    cam.azimuth = 135
    cam.elevation = -12
    cam.lookat[:] = [0, 0, 0.7]

    every = 10
    total = int(seconds / 0.002)
    want = set(int(total * (i + 0.5) / n_frames) for i in range(n_frames))
    imgs = []
    target_sdk = default_sdk.copy()
    action = np.zeros(29)

    for step in range(total):
        t = step * 0.002
        if t >= 0.6 and step % every == 0:
            q_sdk = np.array([data.qpos[a] for a in qadr])
            dq_sdk = np.array([data.qvel[a] for a in vadr])
            obs = builder.build(np.array(data.qpos[3:7]), np.array(data.qvel[3:6]), q_sdk, dq_sdk)
            action = pol.act(obs)
            builder.prev_action = action
            builder.advance(0.02)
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

        if step in want:
            renderer.update_scene(data, camera=cam)
            imgs.append(renderer.render().copy())

    try:
        import cv2
        os.makedirs(os.path.dirname(out), exist_ok=True)
        cols = 4
        rows = (len(imgs) + cols - 1) // cols
        h, w = imgs[0].shape[:2]
        sheet = np.zeros((rows * h, cols * w, 3), dtype=np.uint8)
        for i, im in enumerate(imgs):
            r, c = divmod(i, cols)
            sheet[r * h:(r + 1) * h, c * w:(c + 1) * w] = im

            cv2.putText(sheet, f"{(i + 0.5) / len(imgs) * seconds:.1f}s",
                        (c * w + 8, r * h + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        cv2.imwrite(out, cv2.cvtColor(sheet, cv2.COLOR_RGB2BGR))
        return out
    except ImportError:
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=29.0)
    ap.add_argument("--policy-dir", default=None)
    ap.add_argument("--motion", default=None)
    ap.add_argument("--render", action="store_true")
    ap.add_argument("--out", default="output/l3_frames.png")
    args = ap.parse_args()

    rep, per, Q, R, Z, model, data = run(args.seconds, args.policy_dir, args.motion)
    print("=" * 66)
    print(f"仿真帧数 {rep['frames']}  机身高度 min {rep['min_z']} / mean {rep['mean_z']}")
    print(f"腿部: 实测std {rep['leg_std_meas']} / 参考std {rep['leg_std_ref']} "
          f"→ 幅度比 {rep['leg_ratio']}  corr {rep['leg_corr']}  err {rep['leg_err']}")
    print(f"手臂: 实测std {rep['arm_std_meas']} / 参考std {rep['arm_std_ref']} "
          f"→ 幅度比 {rep['arm_ratio']}  corr {rep['arm_corr']}  err {rep['arm_err']}")
    print("-" * 66)
    print(f"{'关节':<26}{'实测std':>9}{'参考std':>9}{'相关':>8}")
    for d in per:
        flag = "  ← 没跟上" if d["corr"] < 0.5 and d["std_ref"] > 0.05 else ""
        print(f"{d['joint']:<26}{d['std_meas']:>9.3f}{d['std_ref']:>9.3f}{d['corr']:>8.2f}{flag}")
    print("=" * 66)
    print(f"保存: {args.out}")

    if args.render:
        path = render_frames(model, data, args.seconds, args.policy_dir, args.motion, out=args.out)
        print(f"渲染: {path}")


if __name__ == "__main__":
    main()