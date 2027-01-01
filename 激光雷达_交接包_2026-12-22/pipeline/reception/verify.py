# -*- coding: utf-8 -*-
"""姿势验证器：一段动作上真机之前，先把该问的都问一遍。

检查项（任何一项不过都会写进报告，并给出可执行的修法）：

  1. 硬限位   有没有关节超出 URDF 限位 —— 超了会顶死、发烫、甚至报警
  2. 角速度   有没有关节超过实机速度上限（髋 roll 只有 20 rad/s，旧 URDF 写 32 是错的）
  3. 可播率   走 arm_sdk（只上半身）时，有多少帧会被限速器拖慢
  4. 平衡     锁腿播这段，重心投影还在不在脚掌多边形里（这是"能不能站着做"的判据）
  5. 出图     抽 6 帧渲染成一张拼图，肉眼确认姿势是不是你要的

输出：output/verify/<名字>.txt + <名字>_montage.png
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np

from ..g1_model import JOINT_NAMES, Q_MIN, Q_MAX, VEL_LIMITS
from .. import stability
from . import kin
from ..motion_io import load_motion

OUT_DIR = os.path.join("output", "verify")

GROUP_LIMIT = {}
for _name, _lim in VEL_LIMITS.items():
    GROUP_LIMIT[_name] = _lim


def _vel_limit(i: int) -> float:
    n = JOINT_NAMES[i].lower()
    if "hip" in n:
        return 20.0 if "roll" in n else VEL_LIMITS["hip"]
    if "knee" in n:
        return VEL_LIMITS["knee"]
    if "ankle" in n:
        return VEL_LIMITS["ankle"]
    if "waist" in n:
        return VEL_LIMITS["waist"]
    if "shoulder" in n:
        return VEL_LIMITS["shoulder"]
    if "elbow" in n:
        return VEL_LIMITS["elbow"]
    return VEL_LIMITS["wrist"]


@dataclass
class Report:
    name: str
    fps: float
    frames: int
    problems: List[str] = field(default_factory=list)
    notes: List[str] = field(default_factory=list)
    verdict: str = "OK"
    montage: str = ""

    def text(self) -> str:
        head = [
            f"动作：{self.name}",
            f"帧率：{self.fps:.1f} Hz   帧数：{self.frames}   时长：{self.frames/self.fps:.2f}s",
            f"结论：{self.verdict}",
            "",
            "问题：",
        ]
        head += [f"  ✗ {p}" for p in self.problems] or ["  （无）"]
        head += ["", "提示："] + [f"  · {n}" for n in self.notes]
        if self.montage:
            head += ["", f"拼图：{self.montage}"]
        return "\n".join(head)


def verify(path: str, name: Optional[str] = None, montage: bool = True) -> Report:
    data = load_motion(path)
    q = np.asarray(data["q"], float)
    fps = float(data["fps"])
    name = name or os.path.splitext(os.path.basename(path))[0]
    rep = Report(name=name, fps=fps, frames=len(q))

    # ---- 1. 硬限位 ----
    lo_v = np.minimum(q - Q_MIN, 0.0)
    hi_v = np.maximum(q - Q_MAX, 0.0)
    over = np.abs(lo_v + hi_v)
    if over.max() > 1e-6:
        worst = np.unravel_index(np.argmax(over), over.shape)
        f, j = int(worst[0]), int(worst[1])
        deg = np.rad2deg(over[f, j])
        rep.problems.append(
            f"第 {f} 帧 {JOINT_NAMES[j]} 超出硬限位 {deg:.1f}°"
            f"（限位 {np.rad2deg(Q_MIN[j]):.0f}~{np.rad2deg(Q_MAX[j]):.0f}°）"
            f" → 用「限幅」或降幅重定向")
        rep.verdict = "FAIL"
    else:
        rep.notes.append("限位：全部在 URDF 范围内")

    # ---- 2. 角速度 ----
    if len(q) > 1:
        vel = np.abs(np.diff(q, axis=0)) * fps
        peak = vel.max(axis=0)
        bad = []
        for j in range(29):
            lim = _vel_limit(j)
            if peak[j] > lim * 1.02:      # 2% 容差，别把"刚好等于上限"报成问题
                bad.append((float(peak[j]) - lim, j, float(peak[j]), lim))
        bad.sort(reverse=True)
        for excess, j, p, lim in bad[:3]:
            rep.problems.append(
                f"{JOINT_NAMES[j]} 峰值 {p:.2f} rad/s 超过上限 {lim:.1f}"
                f" → 整体降速到 {lim/p*100:.0f}% 或重采样")
            rep.verdict = "WARN" if rep.verdict == "OK" else rep.verdict
        if not bad:
            rep.notes.append(f"角速度：最大 {peak.max():.2f} rad/s，未超限")

    # ---- 3. arm_sdk 可播率（只播上半身时会被限速器拖慢多少）----
    rate = np.full(17, 2.5)
    rate[7] = rate[13] = 5.0
    rate[8:10] = rate[14:16] = 4.0
    rate[0:3] = 1.8
    up = q[:, 12:29]
    if len(up) > 1:
        v_up = np.abs(np.diff(up, axis=0)) * fps
        ratio = (v_up / rate[None, :]).max(axis=1)
        slow = float((ratio > 1.0).mean() * 100)
        rep.notes.append(
            f"arm_sdk：{slow:.0f}% 的帧会被限速器拖慢"
            f"（峰值需求 {v_up.max():.2f} rad/s，上限 {rate.max():.1f}）"
            + ("，建议整体 0.7x 播放" if slow > 25 else ""))

    # ---- 4. 平衡（锁腿播上半身）----
    try:
        q_lock = q.copy()
        q_lock[:, :12] = 0.0
        rev = stability.review(q_lock, fps, sample=max(1, int(fps // 20)))
        v = rev.get("verdict", "?")
        msg = rev.get("msg", "")
        m = rev.get("margin_cm")
        rep.notes.append(f"锁腿站立：{v} {msg}" + (f"（最小边距 {m:.1f} cm）" if m is not None else ""))
        if v == "unstable":
            rep.verdict = "FAIL"
            rep.problems.append("锁腿后重心仍出界 → 这段动作不是站着能做的")
    except Exception as e:  # noqa: BLE001
        rep.notes.append(f"平衡审查跳过（{e}）")

    # ---- 5. 出图 ----
    if montage:
        try:
            os.makedirs(OUT_DIR, exist_ok=True)
            rep.montage = _montage(q, os.path.join(OUT_DIR, f"{name}_montage.png"))
        except Exception as e:  # noqa: BLE001
            rep.notes.append(f"渲染跳过（{e}）")

    # ---- 落盘 ----
    os.makedirs(OUT_DIR, exist_ok=True)
    with open(os.path.join(OUT_DIR, f"{name}.txt"), "w", encoding="utf-8") as f:
        f.write(rep.text() + "\n")
    return rep


def _montage(q: np.ndarray, path: str, cols: int = 3, size: int = 260) -> str:
    from PIL import Image
    n = min(6, len(q))
    idx = np.linspace(0, len(q) - 1, n).astype(int)
    tiles = [kin.render(q[i], None, size=size) for i in idx]     # 直接返回图像，不落临时文件
    rows = (n + cols - 1) // cols
    sheet = Image.new("RGB", (cols * size, rows * size), (255, 255, 255))
    for k, im in enumerate(tiles):
        sheet.paste(im, ((k % cols) * size, (k // cols) * size))
    sheet.save(path)
    return path
