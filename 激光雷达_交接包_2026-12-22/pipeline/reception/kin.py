# -*- coding: utf-8 -*-
"""G1 上半身运动学：MuJoCo FK / IK / 离线渲染。

为什么要有这一层：
  手臂关节的正负号靠"猜"一定会错（肩 pitch 正好和直觉相反）。
  所以姿势不手写角度，而是写"手应该到哪个位置"，用 IK 反解出关节角，
  再用 FK 回算校验、用 MuJoCo 渲染出图肉眼确认。三层验证都过才算一个姿势可用。

坐标系：与 URDF 一致，X 前、Y 左、Z 上，原点在骨盆。
"""
from __future__ import annotations

import os
from typing import Iterable, Optional, Sequence, Tuple

import numpy as np

from ..g1_model import Q_MIN, Q_MAX

UPPER = list(range(12, 29))          # 腰 3 + 双臂 14
WAIST = [12, 13, 14]
L_ARM = list(range(15, 22))
R_ARM = list(range(22, 29))

# 软限位：留 3° 余量，别顶着硬限位
_MARGIN = np.deg2rad(3.0)
SOFT_MIN = Q_MIN + _MARGIN
SOFT_MAX = Q_MAX - _MARGIN

_XML_CANDIDATES = [
    r"D:/DATAWORK/G1/G1_DevKit/03_models/converted/mjcf/g1_29dof_mjcf.xml",
    r"D:/DATAWORK/G1/unitree_ros/robots/g1_description/g1_29dof.xml",
    r"D:/isaac/unitree_ros/robots/g1_description/g1_29dof.xml",
]

_MODEL = None
_DATA = None
_IDS = {}


def model_path() -> str:
    for p in _XML_CANDIDATES:
        if os.path.exists(p):
            return p
    raise FileNotFoundError(
        "找不到 G1 29dof 的 MuJoCo 模型，试过：\n  " + "\n  ".join(_XML_CANDIDATES)
    )


def _load():
    global _MODEL, _DATA
    if _MODEL is None:
        import mujoco
        _MODEL = mujoco.MjModel.from_xml_path(model_path())
        _DATA = mujoco.MjData(_MODEL)
        for key, body in (("lh", "left_rubber_hand"), ("rh", "right_rubber_hand"),
                          ("le", "left_wrist_yaw_link"), ("re", "right_wrist_yaw_link"),
                          ("ls", "left_shoulder_pitch_link"), ("rs", "right_shoulder_pitch_link")):
            bid = mujoco.mj_name2id(_MODEL, mujoco.mjtObj.mjOBJ_BODY, body)
            if bid < 0:
                bid = mujoco.mj_name2id(_MODEL, mujoco.mjtObj.mjOBJ_BODY,
                                        body.replace("rubber_", ""))
            _IDS[key] = bid
    return _MODEL, _DATA


def fk(q: Sequence[float]) -> dict:
    """正运动学：返回左右手、左右腕的世界坐标（骨盆系）。"""
    import mujoco
    m, d = _load()
    d.qpos[:] = np.asarray(q, float)
    mujoco.mj_forward(m, d)
    out = {k: d.xpos[i].copy() for k, i in _IDS.items() if i >= 0}
    return out


def solve_pose(t_left: Sequence[float], t_right: Sequence[float],
               waist: Sequence[float] = (0.0, 0.0, 0.0),
               pref: Optional[Sequence[float]] = None,
               w_reg: float = 0.6) -> Tuple[np.ndarray, float]:
    """解一个姿势：给定左右手目标位置 + 腰部角，返回 29 维关节角与残差（米）。"""
    from scipy.optimize import least_squares

    tL = np.asarray(t_left, float)
    tR = np.asarray(t_right, float)
    base = np.zeros(29)
    base[WAIST] = np.asarray(waist, float)
    p0 = np.zeros(29) if pref is None else np.asarray(pref, float).copy()
    p0[WAIST] = base[WAIST]
    lo, hi = SOFT_MIN[UPPER], SOFT_MAX[UPPER]

    def res(x):
        q = p0.copy()
        q[UPPER] = x
        f = fk(q)
        return np.concatenate([
            (tL - f["lh"]) / 0.03,
            (tR - f["rh"]) / 0.03,
            w_reg * (x - p0[UPPER]),
        ])

    x0 = np.clip(p0[UPPER], lo, hi)
    sol = least_squares(res, x0, bounds=(lo, hi), xtol=1e-10, max_nfev=400)
    q = p0.copy()
    q[UPPER] = sol.x
    f = fk(q)
    err = float(np.linalg.norm(f["lh"] - tL) + np.linalg.norm(f["rh"] - tR))
    return q, err


def render(q: Sequence[float], path: Optional[str] = None, size: int = 480,
           azimuth: float = 140.0, elevation: float = -10.0):
    """离线渲染。给了 path 就存盘并返回路径；不给就返回 PIL.Image（不出临时文件）。"""
    import mujoco
    from PIL import Image

    m, d = _load()
    d.qpos[:] = np.asarray(q, float)
    mujoco.mj_forward(m, d)
    r = mujoco.Renderer(m, size, size)
    cam = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(cam)
    cam.lookat[:] = [0.05, 0.0, 0.30]
    cam.distance = 1.6
    cam.azimuth = azimuth
    cam.elevation = elevation
    r.update_scene(d, cam)
    img = r.render()
    r.close()
    im = Image.fromarray(img)
    if path:
        im.save(path)
        return path
    return im


def limit_report(q: Sequence[float], margin_deg: float = 0.0) -> list:
    """返回越界关节清单 [(index, name, value, min, max)]，空表示都在软限位内。"""
    from ..g1_model import JOINT_NAMES
    q = np.asarray(q, float)
    m = np.deg2rad(margin_deg)
    bad = []
    for i in UPPER:
        if q[i] < Q_MIN[i] + m or q[i] > Q_MAX[i] - m:
            bad.append((i, JOINT_NAMES[i], float(q[i]), float(Q_MIN[i]), float(Q_MAX[i])))
    return bad
