# -*- coding: utf-8 -*-
"""固定场景地图 + 记忆路线库（JSON / NPZ 落盘）

设计（用户第 39 条需求）
    · 场景 = 雷达扫描建好的「固定障碍」地图（occ/free + 分辨率等元数据），
      保存后随时载入，不受实时点云（人/移动物）影响。
    · 路线 = 分段（segments）列表，每段是一串世界坐标折线点。
      第一次巡检可以人工在 2D 地图上「一段一段」画；之后把多段**合成**
      成一条完整路线（compose_segments），合成后仍可逐点编辑（拖动/插入/删除/
      反向/重排/删段）。
    · 全部是纯数据 + 纯函数，不依赖 Qt / 机器人，方便单测。

目录
    lidar_nav/data/scenes/<名称>.npz    固定场景（occ/free/meta）
    lidar_nav/data/routes/<id>.json     记忆路线（分段 + 合成缓存）

    scenes/<名称>.npz 键：occ(uint8 0/1), free(uint8 0/1), res, size_m, inflate,
                         meta(json 字符串：name/created/note/occ_n/free_n/...)
    routes/<id>.json 结构：
        {"id": "...", "name": "巡检路线1", "scene": "lab", "note": "",
         "created": "2026-12-28 13:00:00", "updated": "...",
         "segments": [[[x, y], ...], ...],
         "combined": [[x, y], ...]   # 合成缓存（可缺省，用时重算）}
"""
from __future__ import annotations

import json
import math
import os
import re
import time
import uuid

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(os.path.dirname(_HERE), "data")
SCENE_DIR = os.path.join(DATA_DIR, "scenes")
ROUTE_DIR = os.path.join(DATA_DIR, "routes")

_BAD = re.compile(r'[\\/:*?"<>|\r\n\t]+')


def _now():
    return time.strftime("%Y-%m-%d %H:%M:%S")


def _safe_name(name):
    s = _BAD.sub("_", str(name or "").strip())
    s = s.strip(" .")
    return s or "未命名"


def _ensure_dir(d):
    os.makedirs(d, exist_ok=True)
    return d


# ============================================================================
# 固定场景地图
# ============================================================================
def save_scene(name, occ, free, res=0.05, size_m=24.0, inflate=0.32,
               note="", extra=None, data_dir=None):
    """保存固定场景（固定障碍 + 空闲）。返回保存后的元数据 dict。"""
    sd = os.path.join(data_dir, "scenes") if data_dir else SCENE_DIR
    _ensure_dir(sd)
    nm = _safe_name(name)
    occ = (np.asarray(occ) != 0).astype(np.uint8)
    free = (np.asarray(free) != 0).astype(np.uint8) & (1 - occ)
    meta = {
        "name": str(name or nm),
        "file": nm + ".npz",
        "created": _now(),
        "note": str(note or ""),
        "res": float(res),
        "size_m": float(size_m),
        "inflate": float(inflate),
        "occ_n": int(occ.sum()),
        "free_n": int(free.sum()),
    }
    if extra:
        meta["extra"] = dict(extra)
    path = os.path.join(sd, nm + ".npz")
    np.savez_compressed(path, occ=occ, free=free,
                        res=np.float64(res), size_m=np.float64(size_m),
                        inflate=np.float64(inflate),
                        meta=np.array(json.dumps(meta, ensure_ascii=False)))
    return meta


def load_scene(name, data_dir=None):
    """按名称（或文件名）读取场景，返回 dict：name/file/occ/free/res/size_m/
    inflate/note/created/occ_n/free_n。"""
    sd = os.path.join(data_dir, "scenes") if data_dir else SCENE_DIR
    fn = str(name or "")
    if not fn.lower().endswith(".npz"):
        fn = _safe_name(fn) + ".npz"
    path = os.path.join(sd, fn)
    if not os.path.isfile(path):
        raise FileNotFoundError(path)
    with np.load(path, allow_pickle=False) as z:
        occ = z["occ"].astype(bool)
        free = z["free"].astype(bool)
        res = float(z["res"]) if "res" in z.files else 0.05
        size_m = float(z["size_m"]) if "size_m" in z.files else 24.0
        inflate = float(z["inflate"]) if "inflate" in z.files else 0.32
        meta = {}
        if "meta" in z.files:
            try:
                meta = json.loads(str(z["meta"]))
            except Exception:  # noqa: BLE001
                meta = {}
    out = dict(meta)
    out.update({"name": meta.get("name") or fn[:-4], "file": fn,
                "occ": occ, "free": free & (~occ), "res": res,
                "size_m": size_m, "inflate": inflate,
                "occ_n": int(occ.sum()), "free_n": int((free & (~occ)).sum()),
                "path": path})
    return out


def list_scenes(data_dir=None):
    """列出全部固定场景（按修改时间倒序），返回元数据列表。"""
    sd = os.path.join(data_dir, "scenes") if data_dir else SCENE_DIR
    if not os.path.isdir(sd):
        return []
    out = []
    for fn in sorted(os.listdir(sd)):
        if not fn.lower().endswith(".npz"):
            continue
        try:
            s = load_scene(fn, data_dir=data_dir)
            s["mtime"] = os.path.getmtime(os.path.join(sd, fn))
            s.pop("occ", None)
            s.pop("free", None)
            out.append(s)
        except Exception:  # noqa: BLE001
            continue
    out.sort(key=lambda d: d.get("mtime", 0.0), reverse=True)
    return out


def delete_scene(name, data_dir=None):
    sd = os.path.join(data_dir, "scenes") if data_dir else SCENE_DIR
    fn = str(name or "")
    if not fn.lower().endswith(".npz"):
        fn = _safe_name(fn) + ".npz"
    path = os.path.join(sd, fn)
    if os.path.isfile(path):
        os.remove(path)
        return True
    return False


# ============================================================================
# 记忆路线
# ============================================================================
def new_route(name="巡检路线", scene="", note=""):
    ts = time.strftime("%Y%m%d_%H%M%S")
    rid = f"r_{ts}_{uuid.uuid4().hex[:4]}"
    t = _now()
    return {"id": rid, "name": str(name or "巡检路线"), "scene": str(scene or ""),
            "note": str(note or ""), "created": t, "updated": t,
            "segments": [], "combined": []}


def _route_dir(data_dir=None):
    rd = os.path.join(data_dir, "routes") if data_dir else ROUTE_DIR
    _ensure_dir(rd)
    return rd


def save_route(route, data_dir=None):
    """保存路线（JSON）。自动补 id/时间戳。返回保存后的 route。"""
    rd = _route_dir(data_dir)
    r = dict(route)
    if not r.get("id"):
        r["id"] = new_route(r.get("name", ""))["id"]
    r.setdefault("name", "巡检路线")
    r.setdefault("scene", "")
    r.setdefault("note", "")
    r.setdefault("created", _now())
    r["updated"] = _now()
    r["segments"] = [[[float(p[0]), float(p[1])] for p in seg] for seg in (r.get("segments") or [])]
    r["combined"] = [[float(p[0]), float(p[1])] for p in (r.get("combined") or [])]
    path = os.path.join(rd, str(r["id"]) + ".json")
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(r, f, ensure_ascii=False, indent=1)
    os.replace(tmp, path)
    return r


def load_route(rid, data_dir=None):
    rd = _route_dir(data_dir)
    fn = str(rid)
    if not fn.lower().endswith(".json"):
        fn += ".json"
    path = os.path.join(rd, fn)
    with open(path, "r", encoding="utf-8") as f:
        r = json.load(f)
    r["id"] = r.get("id") or fn[:-5]
    r.setdefault("name", "巡检路线")
    r.setdefault("scene", "")
    r.setdefault("note", "")
    r.setdefault("segments", [])
    r.setdefault("combined", [])
    r["segments"] = [[[float(p[0]), float(p[1])] for p in seg] for seg in r["segments"]]
    r["combined"] = [[float(p[0]), float(p[1])] for p in r["combined"]]
    return r


def list_routes(data_dir=None):
    rd = _route_dir(data_dir)
    out = []
    for fn in sorted(os.listdir(rd)):
        if not fn.lower().endswith(".json"):
            continue
        try:
            out.append(load_route(fn, data_dir=data_dir))
        except Exception:  # noqa: BLE001
            continue
    out.sort(key=lambda r: str(r.get("updated", "")), reverse=True)
    return out


def delete_route(rid, data_dir=None):
    rd = _route_dir(data_dir)
    fn = str(rid)
    if not fn.lower().endswith(".json"):
        fn += ".json"
    path = os.path.join(rd, fn)
    if os.path.isfile(path):
        os.remove(path)
        return True
    return False


# ---------------- 分段/合成/编辑纯函数（世界坐标 x,y） ----------------
def seg_length(pts):
    return float(sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
                     for i in range(len(pts) - 1)))


def route_length(segments):
    return float(sum(seg_length(s) for s in (segments or [])))


def dedupe(pts, tol=0.05):
    out = []
    for p in pts or []:
        q = (float(p[0]), float(p[1]))
        if not out or math.hypot(q[0] - out[-1][0], q[1] - out[-1][1]) > tol:
            out.append(q)
    return out


def compose_segments(segments, bridge_tol=0.35):
    """把多段折线合成一条完整路线（点列）。

    段与段首尾相接时直接拼；有缺口时**不**额外造点（引导线会自然直线连接，
    规划器 plan_along 会把穿障段绕开），但返回 (pts, gaps) 信息方便提示。
    这里只返回点列；缺口信息由 gaps_between() 单独计算。
    """
    out = []
    for seg in (segments or []):
        seg = dedupe(seg, 0.05)
        if len(seg) < 2:
            continue
        for p in seg:
            if out and math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) <= 0.05:
                continue
            out.append([float(p[0]), float(p[1])])
    return out


def gaps_between(segments, bridge_tol=0.35):
    """返回段间缺口列表 [(seg_i, gap_m)]：上一段末点到下一段首点的距离。"""
    out = []
    prev_end = None
    for i, seg in enumerate(segments or []):
        seg = dedupe(seg)
        if len(seg) < 2:
            continue
        if prev_end is not None:
            g = math.hypot(seg[0][0] - prev_end[0], seg[0][1] - prev_end[1])
            if g > bridge_tol:
                out.append((i, float(g)))
        prev_end = seg[-1]
    return out


def seg_reverse(pts):
    return [[float(p[0]), float(p[1])] for p in reversed(pts or [])]


def seg_insert(pts, idx, xy):
    """在下标 idx 处插入顶点（idx=len 为末尾）。返回新列表（点用 [x,y]）。"""
    out = [[float(p[0]), float(p[1])] for p in (pts or [])]
    idx = max(0, min(len(out), int(idx)))
    out.insert(idx, [float(xy[0]), float(xy[1])])
    return out


def seg_delete(pts, idx):
    """删掉下标 idx 的顶点；删后不足 2 点返回剩余（由调用方决定是否删段）。"""
    out = [[float(p[0]), float(p[1])] for p in (pts or [])]
    if 0 <= idx < len(out):
        out.pop(idx)
    return out


def seg_move(pts, idx, xy):
    out = [[float(p[0]), float(p[1])] for p in (pts or [])]
    if 0 <= idx < len(out):
        out[idx] = [float(xy[0]), float(xy[1])]
    return out


def seg_points(pts, as_lists=False):
    """归一化点列：默认返回 [(x,y)]；as_lists=True 返回 [[x,y]]（给 JSON 存盘）。"""
    if as_lists:
        return [[float(p[0]), float(p[1])] for p in (pts or [])]
    return [(float(p[0]), float(p[1])) for p in (pts or [])]


def project_to_segment(p, a, b):
    """p 到线段 ab 的投影（返回 (投影点, 距离, t∈[0,1])）。"""
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 < 1e-12:
        return (float(ax), float(ay)), math.hypot(p[0] - ax, p[1] - ay), 0.0
    t = ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2
    t = max(0.0, min(1.0, t))
    qx, qy = ax + dx * t, ay + dy * t
    return (float(qx), float(qy)), math.hypot(p[0] - qx, p[1] - qy), float(t)


def coarse_dedup(pts, min_dist=0.15):
    """画线松手后的粗去抖：相邻点 < min_dist 合并（保留首尾）。"""
    out = []
    for p in pts or []:
        q = (float(p[0]), float(p[1]))
        if not out or math.hypot(q[0] - out[-1][0], q[1] - out[-1][1]) >= min_dist:
            out.append(q)
    if pts and out and (out[-1][0] != pts[-1][0] or out[-1][1] != pts[-1][1]):
        if math.hypot(out[-1][0] - pts[-1][0], out[-1][1] - pts[-1][1]) > 1e-9:
            out.append((float(pts[-1][0]), float(pts[-1][1])))
    return out
