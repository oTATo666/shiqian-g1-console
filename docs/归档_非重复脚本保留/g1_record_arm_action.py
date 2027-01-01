# -*- coding: utf-8 -*-
"""纯只读录制：从 rt/lowstate 采集前 29 关节位置，导出 .g1motion。

不发送任何控制指令，只订阅 DDS 状态话题。

用法::

    python scripts/g1_record_arm_action.py --seconds 10            # 默认 dry，只打印
    python scripts/g1_record_arm_action.py --seconds 10 --out motions/recorded_arm.g1motion

Windows 下 CycloneDDS 初始化遵循与 motion_bridge.py 相同的约定：
移除 <Tracing> 节点，并把网卡模板替换为 address="192.168.123.100"。
"""
import argparse
import json
import os
import re
import subprocess
import sys
import threading
import time
import zipfile

import numpy as np

DDS_ADDR = os.environ.get("SHIQIAN_DDS_IFACE_ADDR", "192.168.123.100").strip() or "192.168.123.100"
NUM_JOINTS = 29

JOINT_NAMES = [
    "LeftHipPitch", "LeftHipRoll", "LeftHipYaw", "LeftKnee", "LeftAnklePitch", "LeftAnkleRoll",
    "RightHipPitch", "RightHipRoll", "RightHipYaw", "RightKnee", "RightAnklePitch", "RightAnkleRoll",
    "WaistYaw", "WaistRoll", "WaistPitch",
    "LeftShoulderPitch", "LeftShoulderRoll", "LeftShoulderYaw", "LeftElbow",
    "LeftWristRoll", "LeftWristPitch", "LeftWristYaw",
    "RightShoulderPitch", "RightShoulderRoll", "RightShoulderYaw", "RightElbow",
    "RightWristRoll", "RightWristPitch", "RightWristYaw",
]


def _iface_alias_for(ip):
    """用 ipconfig 反查该 IP 的网卡名（兼容中文网卡名）。"""
    try:
        out = subprocess.run(["ipconfig"], capture_output=True, text=True,
                             encoding="gbk", errors="replace").stdout
    except Exception:  # noqa: BLE001
        return ""
    alias = None
    for line in out.splitlines():
        s = line.strip()
        if ("adapter" in s.lower() or "适配器" in s) and s.endswith(":"):
            alias = s.rstrip(":").split()[-1]
        elif alias and ip in s and "IPv4" in s:
            return alias
    return ""


def init_dds(addr=DDS_ADDR, iface=""):
    """绑定到 addr 所在网卡，返回实际使用的网卡名。"""
    from unitree_sdk2py.core import channel
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize

    # Windows：移除 <Tracing>/tmp/cdds.LOG，否则 CycloneDDS 初始化失败
    base_cfg = re.sub(r"<Tracing>.*?</Tracing>", "", channel.ChannelConfigHasInterface or "", flags=re.S)
    channel.ChannelConfigHasInterface = base_cfg.replace(
        'name="$__IF_NAME__$"', f'address="{addr}"')
    name = iface or os.environ.get("SHIQIAN_DDS_IFACE_NAME", "").strip() or _iface_alias_for(addr)
    if name:
        try:
            name.encode("ascii")
        except UnicodeEncodeError:
            name = ""
    name = name or "eth0"
    ChannelFactoryInitialize(0, name)
    return name


def _q_from_msg(msg):
    ms = msg.motor_state
    q = np.zeros(NUM_JOINTS, dtype=np.float64)
    n = min(NUM_JOINTS, len(ms))
    for i in range(n):
        q[i] = float(np.atleast_1d(ms[i].q)[0])
    return q


def build_meta(frames, hz, note=""):
    return {
        "format": "g1motion",
        "source": "rt/lowstate",
        "source_bvh": "",
        "note": note or "recorded from rt/lowstate (read-only)",
        "joints": list(JOINT_NAMES),
        "dof": NUM_JOINTS,
        "fps": float(hz),
        "frames": int(frames),
        "duration": round(int(frames) / float(hz), 3) if hz else 0.0,
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
    }


def save_g1motion(path, q, hz, note=""):
    """写 zip：meta.json + joints.npy，shape (N, 29)。"""
    q = np.asarray(q, dtype=np.float64)
    if q.ndim != 2 or q.shape[1] != NUM_JOINTS:
        raise ValueError(f"joints.npy 形状不对：{q.shape}，应为 (N, {NUM_JOINTS})")
    parent = os.path.dirname(os.path.abspath(path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    meta = build_meta(q.shape[0], hz, note)
    with zipfile.ZipFile(path, "w", compression=zipfile.ZIP_DEFLATED) as z:
        z.writestr("meta.json", json.dumps(meta, ensure_ascii=False, indent=2))
        with z.open("joints.npy", "w") as f:
            np.save(f, q)
    return meta


def record(seconds=10.0, hz=100.0, addr=DDS_ADDR, iface=""):
    """订阅 rt/lowstate 并按 hz 采样，返回 (frames array, 信息 dict)。"""
    from unitree_sdk2py.core.channel import ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

    actual_iface = init_dds(addr, iface)
    latest = {"q": None, "n": 0}

    def on_msg(m):
        latest["q"] = _q_from_msg(m)
        latest["n"] += 1

    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(on_msg, 10)
    try:
        t0 = time.time()
        while latest["q"] is None and time.time() - t0 < 5.0:
            time.sleep(0.02)
        if latest["q"] is None:
            raise TimeoutError("5 秒内没收到 rt/lowstate，检查网线/网段/网卡绑定")

        period = 1.0 / float(hz)
        frames = []
        t_start = time.time()
        next_t = t_start
        while True:
            now = time.time()
            elapsed = now - t_start
            if elapsed >= seconds:
                break
            if now >= next_t:
                frames.append(latest["q"].copy())
                next_t += period
            else:
                time.sleep(min(0.005, max(0.0, next_t - now)))
    finally:
        try:
            sub.Close()
        except Exception:
            pass

    info = {
        "iface": actual_iface,
        "addr": addr,
        "msg_count": latest["n"],
        "frames": len(frames),
        "hz": float(hz),
        "seconds": round(time.time() - t_start, 3),
    }
    return (np.asarray(frames, dtype=np.float64) if frames else
            np.zeros((0, NUM_JOINTS), dtype=np.float64)), info


def main():
    ap = argparse.ArgumentParser(description="只读录制 G1 前 29 关节为 .g1motion（不发任何控制指令）")
    ap.add_argument("--seconds", type=float, default=10.0, help="录制时长（秒）")
    ap.add_argument("--hz", type=float, default=100.0, help="采样率（默认 100 Hz）")
    ap.add_argument("--out", default="", help="输出 .g1motion 路径；不传则只打印不写盘")
    ap.add_argument("--dry", action="store_true", help="仅打印，不写盘（即使传了 --out）")
    ap.add_argument("--addr", default=DDS_ADDR, help=f"DDS 绑定地址（默认 {DDS_ADDR}）")
    ap.add_argument("--iface", default="", help="网卡名（留空自动探测）")
    args = ap.parse_args()

    if args.seconds <= 0 or args.hz <= 0:
        sys.exit("--seconds 和 --hz 必须大于 0")

    print(f"[录制] rt/lowstate  addr={args.addr}  hz={args.hz:g}  seconds={args.seconds:g}")
    try:
        q, info = record(args.seconds, args.hz, args.addr, args.iface)
    except KeyboardInterrupt:
        print("\n[中断] 用户中止，未保存。")
        return 130
    except Exception as e:  # noqa: BLE001
        sys.exit(f"[失败] {type(e).__name__}: {e}")

    print(f"[完成] 网卡={info['iface']}  收到消息={info['msg_count']}  "
          f"采样帧={info['frames']}  历时={info['seconds']:.2f}s")
    if info["frames"] == 0:
        sys.exit("[失败] 没采到任何帧")
    print(f"[首帧] 前 6 关节: {np.round(q[0, :6], 3).tolist()}  "
          f"后 6 关节: {np.round(q[0, -6:], 3).tolist()}")
    print(f"[末帧] 前 6 关节: {np.round(q[-1, :6], 3).tolist()}  "
          f"后 6 关节: {np.round(q[-1, -6:], 3).tolist()}")

    if args.dry or not args.out:
        print("[dry] 仅打印，未写盘（需要保存请加 --out motions/recorded_arm.g1motion）")
        return 0

    out = args.out if args.out.lower().endswith(".g1motion") else args.out + ".g1motion"
    meta = save_g1motion(out, q, args.hz)
    print(f"[保存] {os.path.abspath(out)}  frames={meta['frames']}  "
          f"fps={meta['fps']:g}  duration={meta['duration']}s  shape={q.shape}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
