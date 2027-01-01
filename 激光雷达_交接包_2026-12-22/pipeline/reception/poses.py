# -*- coding: utf-8 -*-
"""接待动作库：用"手该到哪"定义姿势，IK 反解成关节角。

为什么不用手写关节角：
  肩 pitch 的正方向和小腿一样反直觉，写错一格机器人就把手甩到背后。
  这里每个姿势只描述"左手/右手在骨盆坐标系的哪个点"，
  关节角由 kin.solve_pose() 反解，再用几何断言 + 渲染图双重验证。

文件：
  poses.json  预解好的关节帧（运行时不需要 scipy/mujoco），
              结构 {name: {"label":..., "fps":..., "frames":[[17 个角], ...]}}
"""
from __future__ import annotations

import json
import os
from typing import Dict, List, Optional

import numpy as np

from . import kin

POSE_FILE = os.path.join(os.path.dirname(__file__), "poses.json")

# 静止站姿下的双手位置（由 FK 实测，骨盆坐标系，单位 m）
REST_L = [0.241, 0.152, 0.095]
REST_R = [0.241, -0.152, 0.095]

# 每个 key：dur=到这一帧用多少秒；L/R=左右手目标（None 表示保持静止位）；
#          waist=[yaw, roll, pitch]；add={关节序号: 增量} 用来做手腕抖动等
SPECS: Dict[str, dict] = {
    "rest": {
        "label": "自然站姿",
        "fps": 50,
        "keys": [
            {"dur": 0.6, "L": REST_L, "R": REST_R},
        ],
    },
    "wave": {
        "label": "招手",
        "fps": 50,
        "keys": [
            {"dur": 0.9, "L": [0.17, 0.34, 0.60], "R": REST_R},
            {"dur": 0.35, "L": [0.17, 0.34, 0.60], "R": REST_R, "add": {19: 0.55}},
            {"dur": 0.35, "L": [0.17, 0.34, 0.60], "R": REST_R, "add": {19: -0.55}},
            {"dur": 0.35, "L": [0.17, 0.34, 0.60], "R": REST_R, "add": {19: 0.55}},
            {"dur": 0.35, "L": [0.17, 0.34, 0.60], "R": REST_R, "add": {19: -0.55}},
            {"dur": 0.5, "L": [0.17, 0.34, 0.60], "R": REST_R},
            {"dur": 0.9, "L": REST_L, "R": REST_R},
        ],
    },
    "heart": {
        "label": "比心",
        "fps": 50,
        "keys": [
            {"dur": 0.9, "L": [0.20, 0.055, 0.33], "R": [0.20, -0.055, 0.33]},
            {"dur": 0.35, "L": [0.185, 0.035, 0.335], "R": [0.185, -0.035, 0.335]},
            {"dur": 0.9, "L": [0.20, 0.055, 0.33], "R": [0.20, -0.055, 0.33]},
            {"dur": 0.9, "L": REST_L, "R": REST_R},
        ],
    },
    "open_arms": {
        "label": "张开双臂",
        "fps": 50,
        "keys": [
            {"dur": 1.0, "L": [0.06, 0.52, 0.28], "R": [0.06, -0.52, 0.28]},
            {"dur": 1.2, "L": [0.05, 0.55, 0.31], "R": [0.05, -0.55, 0.31]},
            {"dur": 1.0, "L": REST_L, "R": REST_R},
        ],
    },
    "raise_hand": {
        "label": "举手",
        "fps": 50,
        "keys": [
            {"dur": 1.1, "L": [0.13, 0.28, 0.66], "R": REST_R},
            {"dur": 1.4, "L": [0.13, 0.28, 0.66], "R": REST_R},
            {"dur": 0.9, "L": REST_L, "R": REST_R},
        ],
    },
    "bow": {
        "label": "鞠躬/欠身",
        "fps": 50,
        "keys": [
            {"dur": 1.0, "L": [0.26, 0.14, 0.05], "R": [0.26, -0.14, 0.05],
             "waist": [0.0, 0.0, 0.40]},
            {"dur": 0.8, "L": [0.26, 0.14, 0.05], "R": [0.26, -0.14, 0.05],
             "waist": [0.0, 0.0, 0.40]},
            {"dur": 1.0, "L": REST_L, "R": REST_R, "waist": [0.0, 0.0, 0.0]},
        ],
    },
    "point": {
        "label": "指路",
        "fps": 50,
        "keys": [
            {"dur": 1.0, "L": REST_L, "R": [0.54, -0.30, 0.30], "waist": [-0.20, 0.0, 0.0]},
            {"dur": 1.6, "L": REST_L, "R": [0.54, -0.30, 0.30], "waist": [-0.20, 0.0, 0.0]},
            {"dur": 1.0, "L": REST_L, "R": REST_R, "waist": [0.0, 0.0, 0.0]},
        ],
    },
    "handshake": {
        "label": "握手",
        "fps": 50,
        "keys": [
            {"dur": 1.0, "L": REST_L, "R": [0.48, -0.06, 0.26]},
            {"dur": 0.9, "L": REST_L, "R": [0.50, -0.06, 0.28]},
            {"dur": 0.9, "L": REST_L, "R": [0.48, -0.06, 0.24]},
            {"dur": 1.0, "L": REST_L, "R": REST_R},
        ],
    },
    "clap": {
        "label": "鼓掌",
        "fps": 50,
        "keys": [
            {"dur": 0.7, "L": [0.30, 0.06, 0.28], "R": [0.30, -0.06, 0.28]},
            {"dur": 0.22, "L": [0.30, 0.015, 0.28], "R": [0.30, -0.015, 0.28]},
            {"dur": 0.22, "L": [0.30, 0.07, 0.28], "R": [0.30, -0.07, 0.28]},
            {"dur": 0.22, "L": [0.30, 0.015, 0.28], "R": [0.30, -0.015, 0.28]},
            {"dur": 0.22, "L": [0.30, 0.07, 0.28], "R": [0.30, -0.07, 0.28]},
            {"dur": 0.7, "L": REST_L, "R": REST_R},
        ],
    },
    "welcome": {
        "label": "欢迎（张臂微欠身）",
        "fps": 50,
        "keys": [
            {"dur": 1.1, "L": [0.12, 0.48, 0.26], "R": [0.12, -0.48, 0.26],
             "waist": [0.0, 0.0, 0.16]},
            {"dur": 1.2, "L": [0.10, 0.50, 0.30], "R": [0.10, -0.50, 0.30],
             "waist": [0.0, 0.0, 0.12]},
            {"dur": 1.1, "L": REST_L, "R": REST_R, "waist": [0.0, 0.0, 0.0]},
        ],
    },
    # ---------------- 下面几个是"进阶动作"：多段、带身体配合 ----------------
    "fist_bow": {
        "label": "抱拳作揖",
        "fps": 50,
        "keys": [
            {"dur": 0.9, "L": [0.26, 0.06, 0.30], "R": [0.26, -0.06, 0.30]},
            {"dur": 0.7, "L": [0.24, 0.05, 0.29], "R": [0.24, -0.05, 0.29],
             "waist": [0.0, 0.0, 0.22]},
            {"dur": 0.9, "L": [0.24, 0.05, 0.29], "R": [0.24, -0.05, 0.29],
             "waist": [0.0, 0.0, 0.26]},
            {"dur": 1.0, "L": REST_L, "R": REST_R, "waist": [0.0, 0.0, 0.0]},
        ],
    },
    "victory": {
        "label": "比耶",
        "fps": 50,
        "keys": [
            {"dur": 0.8, "L": [0.14, 0.24, 0.56], "R": REST_R, "waist": [-0.08, 0.0, 0.0]},
            {"dur": 0.6, "L": [0.14, 0.24, 0.56], "R": REST_R, "add": {19: 0.35},
             "waist": [0.05, 0.06, 0.0]},
            {"dur": 0.6, "L": [0.14, 0.24, 0.56], "R": REST_R, "add": {19: -0.35},
             "waist": [-0.05, -0.06, 0.0]},
            {"dur": 0.8, "L": REST_L, "R": REST_R, "waist": [0.0, 0.0, 0.0]},
        ],
    },
    "stretch": {
        "label": "伸展（双手上举）",
        "fps": 50,
        "keys": [
            {"dur": 1.4, "L": [0.06, 0.30, 0.58], "R": [0.06, -0.30, 0.58],
             "waist": [0.0, 0.0, -0.10]},
            {"dur": 1.0, "L": [0.04, 0.32, 0.60], "R": [0.04, -0.32, 0.60],
             "waist": [0.0, 0.0, -0.14]},
            {"dur": 1.4, "L": REST_L, "R": REST_R, "waist": [0.0, 0.0, 0.0]},
        ],
    },
    "present": {
        "label": "请这边走（引导）",
        "fps": 50,
        "keys": [
            {"dur": 0.9, "L": REST_L, "R": [0.44, -0.34, 0.28], "waist": [-0.26, 0.0, 0.06]},
            {"dur": 1.4, "L": REST_L, "R": [0.46, -0.36, 0.30], "waist": [-0.30, 0.0, 0.04]},
            {"dur": 0.9, "L": REST_L, "R": REST_R, "waist": [0.0, 0.0, 0.0]},
        ],
    },
    "dance": {
        "label": "摇摆舞",
        "fps": 50,
        "keys": [
            {"dur": 0.6, "L": [0.10, 0.44, 0.34], "R": [0.16, -0.30, 0.16],
             "waist": [0.30, 0.0, 0.0]},
            {"dur": 0.6, "L": [0.16, 0.30, 0.16], "R": [0.10, -0.44, 0.34],
             "waist": [-0.30, 0.0, 0.0]},
            {"dur": 0.6, "L": [0.10, 0.44, 0.34], "R": [0.16, -0.30, 0.16],
             "waist": [0.30, 0.0, 0.0]},
            {"dur": 0.6, "L": [0.16, 0.30, 0.16], "R": [0.10, -0.44, 0.34],
             "waist": [-0.30, 0.0, 0.0]},
            {"dur": 0.9, "L": REST_L, "R": REST_R, "waist": [0.0, 0.0, 0.0]},
        ],
    },
}

# 几何断言：解完之后用它验证"这个姿势是不是真的做出来了"
CHECKS = {
    "wave":     lambda f: f["lh"][2] > f["ls"][2] + 0.15,
    "raise_hand": lambda f: f["lh"][2] > f["ls"][2] + 0.25,
    "open_arms": lambda f: abs(f["lh"][1] - f["rh"][1]) > 0.85,
    "heart":    lambda f: abs(f["lh"][1] - f["rh"][1]) < 0.16 and f["lh"][0] > 0.12,
    "clap":     lambda f: abs(f["lh"][1] - f["rh"][1]) < 0.20 and f["lh"][0] > 0.18,
    "point":    lambda f: f["rh"][0] > 0.40,
    "handshake": lambda f: f["rh"][0] > 0.35,
    "bow":      lambda f: f["lh"][0] > 0.22 and f["lh"][2] < 0.16,
    "fist_bow": lambda f: abs(f["lh"][1] - f["rh"][1]) < 0.18 and f["lh"][0] > 0.15,
    "victory":  lambda f: f["lh"][2] > f["ls"][2] + 0.18,
    "stretch":  lambda f: f["lh"][2] > f["ls"][2] + 0.22 and f["rh"][2] > f["rs"][2] + 0.22,
    "present":  lambda f: f["rh"][0] > 0.36 and f["rh"][1] < -0.24,
}


def _smooth(s: float) -> float:
    return s * s * (3.0 - 2.0 * s)


def build_pose(name: str, verbose: bool = False) -> dict:
    """把一个 SPEC 解成关节帧。返回 {label, fps, frames, err, ok}。"""
    spec = SPECS[name]
    fps = float(spec.get("fps", 50))
    prev = np.zeros(29)          # IK 的热启动（29 维）
    frames: List[np.ndarray] = []
    errs: List[float] = []

    for key in spec["keys"]:
        waist = key.get("waist", [0.0, 0.0, 0.0])
        tL = np.array(key.get("L") or REST_L, float)
        tR = np.array(key.get("R") or REST_R, float)
        # 腰部先转动时，手的绝对目标不变（腰部单独参与 IK）
        q, err = kin.solve_pose(tL, tR, waist=waist, pref=prev)
        for j, dv in (key.get("add") or {}).items():
            q[j] += float(dv)
        q = np.clip(q, kin.SOFT_MIN, kin.SOFT_MAX)
        errs.append(err)

        q17 = q[12:29]
        n = max(2, int(round(float(key["dur"]) * fps)))
        # 第一段从"自然站姿"起，不是从第一个关键帧起 —— 否则一播放就瞬移到抬起位
        start = frames[-1] if frames else np.zeros(17)
        for i in range(n):
            s = _smooth((i + 1) / n)
            frames.append((1 - s) * start + s * q17)
        prev = q

    arr = np.asarray(frames, float)
    ok = True
    note = ""
    if name in CHECKS:
        # 断言检查"整段里有没有做出来"，而不是最后一帧（最后一帧已经回站姿了）
        hit = [i for i in range(len(arr)) if CHECKS[name](kin.fk(_to29(arr[i])))]
        ok = bool(hit)
        if ok:
            note = f"第 {hit[0]}~{hit[-1]} 帧满足"
    peak = np.abs(np.diff(arr, axis=0)).max(axis=0) * fps if len(arr) > 1 else np.zeros(17)
    worst = float(peak.max())
    if verbose:
        print(f"  {name:12s} 帧={len(arr):4d} 时长={len(arr)/fps:4.2f}s "
              f"IK残差={max(errs)*100:4.1f}cm 峰值={worst:4.2f}rad/s "
              f"断言={'OK' if ok else 'FAIL'} {note}")
    return {"label": spec["label"], "fps": fps, "frames": arr.tolist(),
            "ok": ok, "err_cm": round(max(errs) * 100, 2),
            "peak_rad_s": round(worst, 3), "peak_per_joint": [round(float(v), 3) for v in peak]}


def _to29(q17) -> np.ndarray:
    q = np.zeros(29)
    q[12:29] = np.asarray(q17, float)
    return q


def build_all(verbose: bool = True, save: bool = True) -> dict:
    lib = {}
    if verbose:
        print("解算动作库（IK + 几何断言）：")
    for name in SPECS:
        lib[name] = build_pose(name, verbose=verbose)
    if save:
        with open(POSE_FILE, "w", encoding="utf-8") as f:
            json.dump(lib, f, ensure_ascii=False, indent=1)
        if verbose:
            print(f"已写入 {POSE_FILE}")
    return lib


def load_library() -> dict:
    if os.path.exists(POSE_FILE):
        with open(POSE_FILE, "r", encoding="utf-8") as f:
            return json.load(f)
    return build_all(verbose=False, save=True)


def get(name: str) -> tuple:
    """返回 (frames(N,17) float, fps)。"""
    lib = load_library()
    if name not in lib:
        raise KeyError(f"没有这个动作：{name}（可用：{', '.join(lib)}）")
    d = lib[name]
    return np.asarray(d["frames"], float), float(d["fps"])


def names() -> List[str]:
    return list(load_library().keys())
