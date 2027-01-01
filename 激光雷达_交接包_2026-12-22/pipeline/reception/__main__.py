# -*- coding: utf-8 -*-
"""接待模式命令行。

  python -m pipeline.reception check                 只连接、看状态，不动
  python -m pipeline.reception stand                 站起来（机器人必须先在地面）
  python -m pipeline.reception walk 0.15 0 0 2       向前走 2 秒
  python -m pipeline.reception pose heart            做一个动作（比心）
  python -m pipeline.reception poses                 列出动作库
  python -m pipeline.reception preview               渲染每个动作的中间帧到 output/poses/
  python -m pipeline.reception build                 重新解算动作库（改了 poses.py 之后）
  python -m pipeline.reception serve                 完整接待流程
  python -m pipeline.reception serve --dry-run       不接机器人，空跑整条流程

任何命令都支持 --dry-run；`--iface` 可指定网卡名（默认自动找 192.168.123.x）。
"""
from __future__ import annotations

import argparse
import os
import sys

from . import config, poses


def _p(msg: str) -> None:
    print(msg, flush=True)


def cmd_build(a) -> int:
    lib = poses.build_all(verbose=True, save=True)
    bad = [k for k, v in lib.items() if not v["ok"]]
    if bad:
        _p(f"❌ 这些动作没通过几何断言：{bad}")
        return 1
    _p("✅ 全部动作通过：限位、IK 残差、几何断言")
    return 0


def cmd_poses(a) -> int:
    lib = poses.load_library()
    _p(f"{'名字':<12}{'说明':<18}{'帧数':>5}{'时长':>7}{'峰值rad/s':>11}  断言")
    for k, v in lib.items():
        n = len(v["frames"])
        _p(f"{k:<12}{v['label']:<18}{n:>5}{n/v['fps']:>6.1f}s{v['peak_rad_s']:>11.2f}  "
           f"{'OK' if v['ok'] else 'FAIL'}")
    return 0


def cmd_preview(a) -> int:
    import numpy as np
    from . import kin

    out = os.path.join("output", "poses")
    os.makedirs(out, exist_ok=True)
    for k, v in poses.load_library().items():
        fr = np.asarray(v["frames"], float)
        # 取偏离自然站姿最大的那一帧，才是动作的"最像"瞬间
        dev = np.abs(fr - np.zeros(17)).sum(axis=1)
        idx = int(dev.argmax())
        q = np.zeros(29)
        q[12:29] = fr[idx]
        p = kin.render(q, os.path.join(out, f"{k}.png"))
        _p(f"  {k:<12} 第 {idx:>3} 帧 → {p}")
    _p(f"✅ 图在 {out}/，肉眼过一遍再上机")
    return 0


def cmd_check(a) -> int:
    from .robot import G1Link
    cfg = config.load()
    r = G1Link(a.iface or cfg.iface, dry_run=a.dry_run, log=_p)
    r.connect()
    name, fsm = r.mode()
    st = r._refresh()
    _p(f"运控模式：{name or '（调试模式）'}   fsm={fsm}")
    _p(f"机身倾角：{st.tilt_deg:.1f}°   电压：{st.battery:.1f} V   使能电机：{st.enabled}/29")
    ok, msg = r.safety_check()
    _p(("✅ " if ok else "⛔ ") + msg)
    o = r.odom()
    if o is None:
        _p("里程计：无数据 → 走距离只能开环（速度×时间），会累积误差")
    else:
        _p(f"里程计：({o['x']:+.2f}, {o['y']:+.2f}) yaw={o['yaw']*57.3:+.0f}° "
           f"vx={o['vx']:+.2f} → 可以走「指定米数」并闭环")
    if name == "" and not a.dry_run:
        _p("⚠ 现在能发 lowcmd，但腿没有平衡。接待流程要的是 ai 模式。")
    return 0 if ok else 1


def cmd_stand(a) -> int:
    from .robot import G1Link
    cfg = config.load()
    r = G1Link(a.iface or cfg.iface, dry_run=a.dry_run, log=_p)
    r.connect()
    ok = r.stand(kind=a.kind or cfg.stand_kind)
    return 0 if ok else 1


def cmd_walk(a) -> int:
    from .robot import G1Link
    cfg = config.load()
    r = G1Link(a.iface or cfg.iface, dry_run=a.dry_run, log=_p)
    r.connect()
    r.ensure_ai()
    try:
        if a.meters is not None:
            ok = r.walk_distance(a.meters, speed=a.speed or 0.2)
            return 0 if ok else 1
        r.walk(a.vx, a.vy, a.wz, duration=a.sec)
    finally:
        r.stop_walk()
    return 0


def cmd_turn(a) -> int:
    from .robot import G1Link
    cfg = config.load()
    r = G1Link(a.iface or cfg.iface, dry_run=a.dry_run, log=_p)
    r.connect()
    r.ensure_ai()
    ok = r.turn_by(a.deg)
    return 0 if ok else 1


def cmd_pose(a) -> int:
    from .upperbody import UpperBodyPlayer
    cfg = config.load()
    arm = UpperBodyPlayer(a.iface or cfg.iface, dry_run=a.dry_run,
                          kp_scale=a.kp_scale if a.kp_scale is not None else cfg.kp_scale,
                          speed=a.speed if a.speed is not None else cfg.pose_speed, log=_p)
    arm.connect()
    try:
        arm.activate(ramp_s=cfg.ramp_in_s)
        for name in a.names:
            _p(f"▶ {name}")
            arm.play_pose(name)
        if a.hold > 0:
            _p(f"保持 {a.hold:.1f}s")
            import time
            time.sleep(a.hold)
    finally:
        arm.release(ramp_s=cfg.ramp_out_s)
    return 0


def cmd_verify(a) -> int:
    from .verify import verify
    rep = verify(a.path, montage=not a.no_render)
    print(rep.text())
    return 0 if rep.verdict != "FAIL" else 2


def cmd_follow(a) -> int:
    from .follow import FollowCfg, FollowRunner
    from .robot import G1Link

    cfg = config.load()
    fc = FollowCfg(cam=a.cam, target_dist=a.target, show=not a.no_show,
                   record=a.record or "", vx_max=a.vx_max, wz_max=a.wz_max)
    robot = None
    if not a.dry_run:
        robot = G1Link(a.iface or cfg.iface, log=_p)
        robot.connect()
        if not robot.ensure_ai():
            _p("⛔ 不在 ai 运控模式，跟随会没有平衡")
            return 1
    runner = FollowRunner(fc, robot=robot, dry_run=a.dry_run, detector=a.detector, log=_p)
    try:
        runner.run()
    except KeyboardInterrupt:
        runner.stop()
    return 0


def cmd_serve(a) -> int:
    from .serve import Ctx, Reception
    cfg = config.load()
    if a.iface:
        cfg.iface = a.iface
    if a.school:
        cfg.school = a.school
    if a.printer:
        cfg.printer_mode = a.printer
    if a.printer_target:
        cfg.printer_target = a.printer_target
    if a.no_walk:
        cfg.walk_route = []
    if a.speed is not None:
        cfg.pose_speed = a.speed
    if a.kp_scale is not None:
        cfg.kp_scale = a.kp_scale
    if a.say:
        cfg.asr_backend = "script"
        cfg.script_lines = list(a.say)
    Reception(Ctx(cfg=cfg, dry_run=a.dry_run)).run()
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="pipeline.reception", description="G1 校园接待模式")
    ap.add_argument("--dry-run", action="store_true", help="不连机器人，只走流程")
    ap.add_argument("--iface", default="", help="网卡名，默认自动找 192.168.123.x")
    sub = ap.add_subparsers(dest="cmd")

    sub.add_parser("build", help="重新解算动作库")
    sub.add_parser("poses", help="列出动作库")
    sub.add_parser("preview", help="渲染动作预览图")
    sub.add_parser("check", help="连接并查看状态")

    sp = sub.add_parser("stand", help="站起来")
    sp.add_argument("--kind", default="", choices=["", "squat", "lie"])

    sp = sub.add_parser("walk", help="走一段（按速度或按距离）")
    sp.add_argument("vx", type=float, nargs="?", default=0.15)
    sp.add_argument("vy", type=float, nargs="?", default=0.0)
    sp.add_argument("wz", type=float, nargs="?", default=0.0)
    sp.add_argument("sec", type=float, nargs="?", default=2.0)
    sp.add_argument("--meters", type=float, default=None,
                    help="走多少米（有里程计就闭环；负=后退）")
    sp.add_argument("--speed", type=float, default=None, help="闭环限速 m/s")

    sp = sub.add_parser("turn", help="原地转指定角度")
    sp.add_argument("--deg", type=float, required=True, help="正=左转，负=右转")

    sp = sub.add_parser("pose", help="做一个或多个动作")
    sp.add_argument("names", nargs="+", help="动作名，见 poses 子命令")
    sp.add_argument("--hold", type=float, default=0.0, help="最后再保持几秒")
    sp.add_argument("--speed", type=float, default=None)
    sp.add_argument("--kp-scale", type=float, default=None)

    sp = sub.add_parser("serve", help="完整接待流程")
    sp.add_argument("--school", default="", help="学校名，打到小票上")
    sp.add_argument("--no-walk", action="store_true", help="不走路，原地接待")
    sp.add_argument("--printer", default="", help="file|windows|escpos|serial")
    sp.add_argument("--printer-target", default="")
    sp.add_argument("--speed", type=float, default=None)
    sp.add_argument("--kp-scale", type=float, default=None)
    sp.add_argument("--say", action="append", default=[],
                    help="预置台词（可多次），用来空跑整条流程")

    sp = sub.add_parser("follow", help="跟着人走（视觉闭环）")
    sp.add_argument("--cam", default="0", help="0=电脑摄像头 / http://...=/stream / 视频文件")
    sp.add_argument("--target", type=float, default=1.6, help="保持距离（米）")
    sp.add_argument("--vx-max", type=float, default=0.35, dest="vx_max")
    sp.add_argument("--wz-max", type=float, default=0.7, dest="wz_max")
    sp.add_argument("--no-show", action="store_true", help="不开预览窗口")
    sp.add_argument("--detector", default="auto",
                    choices=["auto", "yunet", "haar", "hog"], help="检测器")
    sp.add_argument("--record", default="", help="录像到 mp4")

    sp = sub.add_parser("verify", help="上机前验证一段动作")
    sp.add_argument("path", help=".g1motion / .csv / .npy")
    sp.add_argument("--no-render", action="store_true", help="不渲染拼图（更快）")

    a = ap.parse_args(argv)
    if not a.cmd:
        ap.print_help()
        return 0
    return {
        "build": cmd_build, "poses": cmd_poses, "preview": cmd_preview,
        "check": cmd_check, "stand": cmd_stand, "walk": cmd_walk,
        "pose": cmd_pose, "serve": cmd_serve, "follow": cmd_follow,
        "verify": cmd_verify, "turn": cmd_turn,
    }[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
