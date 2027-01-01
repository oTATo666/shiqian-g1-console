# -*- coding: utf-8 -*-
"""把身外化身的动作录下来，之后还能放。

录什么：
    36 维 qpos = 根 xyz(3) + 根四元数(4) + 29 关节
    —— 和主控台 `motion_bridge.py` 的"策略模式"、GRIT 的参考流完全同格式。

一份录像出三种产物（都在同一个目录）：

    <名字>_36col.csv     50 Hz 定频、无表头，36 列。主控台「策略模式」/ rl_sar 直接用
    <名字>.g1motion      只留 29 关节（zip + meta.json + joints.npy）
                         主控台「动作模组」预选列表 → arm_sdk 上半身回放
    <名字>.meta.json     时长/帧数/来源/四元数顺序，方便以后追溯

为什么要定频：
    实时流是"来一帧算一帧"，抖动很大；回放需要等间隔，所以停下时按时间戳
    线性重采样到 50 Hz（和策略训练/推理的频率一致）。

用法：
    # 边化身边录（在 teleop_zmq 里加 --record）
    python -m pipeline.reception.teleop_zmq --source idle --record 欢迎_01

    # 已有 CSV 转成 .g1motion 并塞进主控台动作库
    python -m pipeline.reception.record --convert xxx_36col.csv --to-console
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import time
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np

QPOS_SIZE = 36
JOINTS = 29

OUT_DIR = os.path.join("output", "teleop")

# 主控台动作库（便携版默认位置；console_ui 可用 SHIQIAN_MOTION_DIR 覆盖）
CONSOLE_MOTION_DIRS = [
    r"C:/Users/<user>/Desktop/时迁主控台_1.1.0_便携版/时迁主控台_1.1.0/motions",
    r"C:/Users/<user>/Desktop/时迁主控台_1.1.0_便携版/shiqian_v9/motions",
    r"D:/DATAWORK/G1/pipeline/reception/motions",
]


def _resample(ts: np.ndarray, q: np.ndarray, fps: float) -> np.ndarray:
    """按时间戳线性重采样到等间隔 fps。"""
    if len(ts) < 2:
        return q.copy()
    t0 = ts[0]
    ts = ts - t0
    n = max(2, int(round(ts[-1] * fps)) + 1)
    grid = np.arange(n) / fps
    out = np.empty((n, q.shape[1]), dtype=np.float32)
    for j in range(q.shape[1]):
        out[:, j] = np.interp(grid, ts, q[:, j])
    return out


@dataclass
class Recorder:
    name: str = ""
    fps: float = 50.0
    out_dir: str = OUT_DIR
    source: str = "teleop"
    quat_order: str = "xyzw"
    _ts: List[float] = field(default_factory=list)
    _q: List[np.ndarray] = field(default_factory=list)
    _t0: float = 0.0
    _on: bool = False

    def start(self, name: Optional[str] = None) -> None:
        self.name = name or self.name or time.strftime("化身_%m%d_%H%M%S")
        self._ts.clear()
        self._q.clear()
        self._t0 = time.time()
        self._on = True

    def add(self, qpos: np.ndarray, t: Optional[float] = None) -> None:
        if not self._on:
            return
        q = np.asarray(qpos, dtype=np.float32).reshape(-1)
        if q.size != QPOS_SIZE:
            return
        self._ts.append(float(t if t is not None else time.time()))
        self._q.append(q.copy())

    def stop(self) -> dict:
        self._on = False
        if len(self._q) < 3:
            return {"ok": False, "msg": "帧太少（<3），没存"}
        ts = np.asarray(self._ts, dtype=np.float64)
        q = np.asarray(self._q, dtype=np.float32)
        order = np.argsort(ts)
        ts, q = ts[order], q[order]
        # 去掉重复时间戳（同一帧被推了两次）
        keep = np.concatenate([[True], np.diff(ts) > 1e-4])
        ts, q = ts[keep], q[keep]

        uni = _resample(ts, q, self.fps)
        os.makedirs(self.out_dir, exist_ok=True)
        csv_path = os.path.join(self.out_dir, f"{self.name}_36col.csv")
        np.savetxt(csv_path, uni, delimiter=",", fmt="%.6f")

        paths = {"csv": csv_path}
        try:
            paths["g1motion"] = export_g1motion(uni, self.name, self.out_dir, fps=self.fps)
        except Exception as e:  # noqa: BLE001
            paths["g1motion_error"] = str(e)

        meta = {
            "name": self.name,
            "source": self.source,
            "fps": self.fps,
            "frames": int(len(uni)),
            "duration_s": round(len(uni) / self.fps, 2),
            "raw_frames": int(len(q)),
            "quat_order": self.quat_order,
            "created": time.strftime("%Y-%m-%d %H:%M:%S"),
            "note": "qpos36 = root_xyz(3) + quat(4) + 29 joints(rad)，G1 SDK 关节顺序",
        }
        meta_path = os.path.join(self.out_dir, f"{self.name}.meta.json")
        with open(meta_path, "w", encoding="utf-8") as f:
            json.dump(meta, f, ensure_ascii=False, indent=2)
        paths["meta"] = meta_path
        paths["ok"] = True
        return paths


def export_g1motion(q36: np.ndarray, name: str, out_dir: str,
                    fps: float = 50.0) -> str:
    """36 维 → .g1motion（29 关节）。root 丢掉，因为 .g1motion 只有关节。"""
    from ..motion_io import save_motion

    q36 = np.asarray(q36, dtype=np.float32)
    if q36.ndim != 2 or q36.shape[1] != QPOS_SIZE:
        raise ValueError(f"需要 (N,{QPOS_SIZE})，收到 {q36.shape}")
    path = os.path.join(out_dir, f"{name}.g1motion")
    save_motion(path, q36[:, 7:7 + JOINTS], fps,
                name=name, source_bvh="", preset="teleop",
                note="由身外化身录制（L3 teleop），含全身；arm_sdk 回放只取上半身")
    return path


def find_console_dir() -> Optional[str]:
    for d in CONSOLE_MOTION_DIRS:
        if os.path.isdir(d):
            return d
    return None


def copy_to_console(files: List[str]) -> List[str]:
    dst = find_console_dir()
    if not dst:
        return []
    done = []
    for f in files:
        if f and os.path.isfile(f):
            shutil.copy2(f, os.path.join(dst, os.path.basename(f)))
            done.append(os.path.join(dst, os.path.basename(f)))
    return done


def convert(csv_path: str, name: Optional[str] = None, out_dir: str = OUT_DIR,
            fps: float = 50.0, to_console: bool = False) -> dict:
    data = np.loadtxt(csv_path, delimiter=",", skiprows=_skip(csv_path))
    if data.ndim == 1:
        data = data[None, :]
    if data.shape[1] < QPOS_SIZE:
        raise ValueError(f"{csv_path} 只有 {data.shape[1]} 列，需要 {QPOS_SIZE}")
    q36 = data[:, :QPOS_SIZE].astype(np.float32)
    name = name or os.path.splitext(os.path.basename(csv_path))[0].replace("_36col", "")
    os.makedirs(out_dir, exist_ok=True)
    gm = export_g1motion(q36, name, out_dir, fps=fps)
    out = {"g1motion": gm, "frames": len(q36), "fps": fps}
    if to_console:
        out["copied"] = copy_to_console([gm])
    return out


def _skip(path: str) -> int:
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        first = f.readline()
    return 1 if any(c.isalpha() for c in first) else 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="把 36 列录像转成主控台可用的动作模组")
    ap.add_argument("--convert", required=True, help="36 列 CSV")
    ap.add_argument("--name", default="", help="动作名（默认取文件名）")
    ap.add_argument("--fps", type=float, default=50.0)
    ap.add_argument("--out-dir", default=OUT_DIR)
    ap.add_argument("--to-console", action="store_true", help="顺便复制进主控台动作库")
    a = ap.parse_args(argv)
    r = convert(a.convert, a.name or None, a.out_dir, a.fps, a.to_console)
    print(f"✅ {r['g1motion']}  （{r['frames']} 帧 @ {r['fps']:.0f} Hz）")
    for p in r.get("copied", []):
        print(f"   已复制进主控台：{p}")
    if a.to_console and not r.get("copied"):
        print("   ⚠ 没找到主控台 motions 目录，手动复制即可")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
