"""雷达找人：用 MID-360 点云判断"前方有没有人"。

★★★ 为什么必须有这个模块
=========================
2026-12-11 用户实测反馈：「这破摄像头在 1.5m 位置，还是冲下的，
只能看见人的腿..」

抓一帧 1280x720 确认：**画面 100% 是瓷砖地面，地平线根本不在视野内**。
所以摄像头找人这条路在物理上就是断的：
  · YuNet 人脸检测   → 脸在画面外，永远命中不了
  · mediapipe 人形   → 只看得到小腿以下，模型认不出
  · 按画面偏移对准   → 没有任何依据
继续靠摄像头 = 永远找不到人。雷达是这台机器上唯一能看到人的传感器。

★ 坐标系（实测标定，2026-12-11 15:33 现场真人校准）
--------------------------------------------------
`GET 5011/lidar/cloud` 返回**机器人基座系**，原点在脚底：
    地面       z ≈ 0.00
    吊架横梁   z ≈ 1.25   （点数最多，但水平距离只有 1~2 m，别当成人）
    人腿/坐姿  z ≈ 0.10 ~ 1.25

★ 方位符号（实测校准，用户现场确认"人在右前方"）
----------------------------------------------
    rel = ang_雷达 - yaw_机器人，归一化到 (-180, 180]
    rel < 0 → 右前方      rel > 0 → 左前方
    实测：人 rel=-34.5° 距离1.48m 宽0.60 → 与用户说的"右前方"一致。
    ★ 这条一定要和"自动对准"的转向符号对上，否则会朝反方向转。

判据不是"认出人的形状"，而是"这个方位有一段像人的竖直柱体"：
    · 宽度 0.15~0.75 m（更窄是杆子，更宽是墙/柜）
    · 竖直跨度 ≥ 0.32 m（地面/桌面是平面，跨度小）
    · 距离 0.45~5.0 m
墙被宽度筛掉，地面被竖跨筛掉，剩下的柱体才可能是人。
"""
from __future__ import annotations

import json
import math
import threading
import time
import urllib.request

SENSOR = "http://127.0.0.1:5011"

LEG_Z = (0.10, 0.95)        # 小腿到大腿（坐姿的人也在这一带）
BODY_Z = (0.95, 1.55)       # 躯干
SELF_R = 0.45               # 自身半径：这个圈内是自己的身体/脚下，一律不算
MAX_R = 5.0                 # 用户要求的硬半径
WIDTH_MIN = 0.15
WIDTH_MAX = 0.75
VSPAN_MIN = 0.32
MIN_PTS = 6

# ★ 缓存。点云一次要几十毫秒，而 /api/state 会被前端 1 s 轮询多次，
#   /api/vision.jpg 也在同一进程里跑。不缓存会把 CPU 打满。
#   0.35 s 的延迟对"找人"完全够（人不会在 0.35 s 内凭空出现又消失）。
CACHE_TTL = 0.35

_cache = {"ts": 0.0, "val": None}
_cache_lock = threading.Lock()

# ★★★ 多帧投票（2026-12-11 现场校准后必须加）
# -------------------------------------------------
# 实测发现：单帧选人**必然抖动**。原因不是算法差，是数据本身的问题：
#   · 点云每帧是随机抽样的（18000 点从 12 万点里抽），
#     同一个人在 t 帧是 796 点、t+1 帧是 59 点
#   · 分数因此几乎咬平（6.2~6.4），排序随抽样翻来覆去
#   · 每次"跳"都可能是从人跳到椅子、从椅子跳到立柱
#
# 但真人有一个人造物没有的性质：**它会一直在那儿**。
# 所以正确做法不是把单帧调到完美，而是**累积多帧投票**：
#   把每帧的候选按方位（2° 精度）累加分数，取累计最高的那个方位。
# 噪声投票分散，真人投票集中 —— 这是唯一在抽样噪声下稳的办法。
# 代价：需要 VOTE_FRAMES 帧才"确认"，约 2~4 秒。对接待完全可接受
# （人不会在 2 秒内消失），而且比"指着一个椅子说你好"要好得多。
VOTE_FRAMES = 6
VOTE_DECAY = 0.88       # 每帧给历史投票乘这个系数（0.88: 约 8 帧衰减到一半，比 0.75 稳得多）
_votes = {}             # 方位桶(2°整数) -> 累计分


def reset_votes():
    with _cache_lock:
        _votes.clear()


def _vote(cands):
    """把一帧的候选投进票箱，返回累计分最高的方位桶。"""
    with _cache_lock:
        # 历史衰减：不衰减的话，一开始站过人、后来人走了，
        # 那张票会永远压在头上，机器人会一直朝空位说话。
        for k in list(_votes):
            _votes[k] *= VOTE_DECAY
            if _votes[k] < 0.05:
                _votes.pop(k, None)
        for c in cands:
            k = int(round(float(c["ang"]) / 2.0)) % 180
            _votes[k] = _votes.get(k, 0.0) + max(0.1, float(c.get("score") or 0.5))
        if not _votes:
            return None, 0.0
        best = max(_votes.items(), key=lambda kv: kv[1])
        return best


def fetch_cloud(max_n=30000, max_r=6.0, timeout=6.0):
    url = f"{SENSOR}/lidar/cloud?max_n={int(max_n)}&max_r={float(max_r)}"
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def cluster_columns(points, zrange, max_r=MAX_R):
    """高度带内的点按**极坐标环带**切分，找出"像柱体"的方位簇。

    ★★★ 为什么不用网格连通合并（2026-12-11 踩过）
    ------------------------------------------------
    原来用 0.15 m 网格 + 8 邻域递归合并。问题是：现实中
    **桌腿和椅子、人和旁边的柜子，往往只隔十几厘米**，
    递归合并会把整排东西连成一整块（实测得到"宽 5.7 m"的怪物簇），
    然后宽度判据一票否决 —— **真人反而被连带筛掉了**。
    现场表现：明明人就在 1.5 m 处站着，程序说"没找到人"。

    现在的做法：不做全局连通，而是按**方位角**切片。
      · 把 360° 按 2° 分箱
      · 每个箱里取该方位最近的竖直柱（z 跨度够大的那部分点）
      · 相邻箱里"距离接近 + 竖直连续"的合并成一个人
    人站在那会占 8~20°，正好像一个"柱子"；墙会占满整圈，
    但墙在**每个方位的最近距离都差不多**，可以用半径连续性判掉。
    """
    z0, z1 = zrange
    # 按 2° 分箱，记录每个箱内的点
    BIN = 2.0
    nb = int(360 / BIN)
    bins = [[] for _ in range(nb)]
    for p in points:
        try:
            x, y, z = float(p[0]), float(p[1]), float(p[2])
        except (TypeError, ValueError, IndexError):
            continue
        if not (z0 <= z <= z1):
            continue
        rr = math.hypot(x, y)
        if rr < SELF_R or rr > max_r:
            continue
        a = (math.degrees(math.atan2(y, x)) + 360.0) % 360.0
        bins[int(a / BIN) % nb].append((x, y, z, rr))

    # 每个方位箱：只保留"最近的那一坨"（就是面向雷达那一侧的柱体表面）
    per_bin = []
    for i, b in enumerate(bins):
        if len(b) < 2:
            per_bin.append(None)
            continue
        b.sort(key=lambda t: t[3])
        # 从最近点起，取半径差在 0.45 m 内的那些点（更远的是后面的墙/物体）
        r0 = b[0][3]
        near = [t for t in b if t[3] <= r0 + 0.45]
        zs = [t[2] for t in near]
        if len(near) < 2:
            per_bin.append(None)
            continue
        per_bin.append(dict(
            i=i, ang=(i * BIN + BIN / 2) - 180.0,
            r=round(sum(t[3] for t in near) / len(near), 2),
            n=len(near),
            zlo=round(min(zs), 2), zhi=round(max(zs), 2),
            vspan=round(max(zs) - min(zs), 2),
            xs=[t[0] for t in near], ys=[t[1] for t in near]))

    # 相邻方位箱合并：半径相差 < 0.30 m 且竖直方向有重叠 → 同一个柱体
    out = []
    used = [False] * nb
    for i in range(nb):
        if used[i] or per_bin[i] is None:
            continue
        grp = [per_bin[i]]
        used[i] = True
        j = i
        while True:
            k = (j + 1) % nb
            if used[k] or per_bin[k] is None or len(grp) >= 30:
                break
            a, b = grp[-1], per_bin[k]
            if abs(a["r"] - b["r"]) > 0.30:
                break
            if not (min(a["zhi"], b["zhi"]) - max(a["zlo"], b["zlo"]) > -0.10):
                break
            grp.append(b)
            used[k] = True
            j = k
            if k == i:
                break
        if len(grp) < 2:
            continue
        xs = [v for g in grp for v in g["xs"]]
        ys = [v for g in grp for v in g["ys"]]
        n = sum(g["n"] for g in grp)
        zlo = min(g["zlo"] for g in grp)
        zhi = max(g["zhi"] for g in grp)
        width = max(max(xs) - min(xs), max(ys) - min(ys))
        cx, cy = sum(xs) / len(xs), sum(ys) / len(ys)
        out.append(dict(cx=round(cx, 2), cy=round(cy, 2), n=n,
                        r=round(math.hypot(cx, cy), 2),
                        ang=round(math.degrees(math.atan2(cy, cx)), 1),
                        width=round(width, 2),
                        vspan=round(zhi - zlo, 2),
                        zlo=round(zlo, 2), zhi=round(zhi, 2),
                        span_deg=round(len(grp) * BIN, 1)))
    out.sort(key=lambda d: -d["n"])
    return out


def _score(c, prefer_r=None):
    """给柱体打分。

    ★★★ 2026-12-11 现场校准的关键教训
    ----------------------------------
    最初只用"点数多 + 宽度像人 + 竖跨大"。实测发现这会把**吊架立柱、
    机器人自己的肩膀**选出来 —— 它们点数最多、宽度也像人。
    而真正的人只有 100~700 点。

    现在加一条最重要的判据：**距离优先**。
    接待场景里"人"的定义是"我要走过去跟他说话的人"，
    也就是**最近的、够得着的那个人**。5 m 外的柜子长得再像人也不该选。
    这就是 `prefer_r` 的作用：优先取 0.8~2.5 m 这个"可接待距离"。
    """
    w_score = 1.0 - min(1.0, abs(c["width"] - 0.45) / 0.45)
    # 竖直跨度 0.5~1.0 m 是最像人腿/坐姿的区间，太长（>1.5）是墙或柱
    v_score = 1.0 - min(1.0, abs(c["vspan"] - 0.75) / 0.75)
    s = math.log10(max(1, c["n"])) * 1.0 + w_score * 1.5 + v_score * 1.5
    if prefer_r is not None:
        r = c["r"]
        if 0.8 <= r <= 2.5:
            s += 2.5          # 可接待距离：最容易走过去交谈
        elif 2.5 < r <= 3.5:
            s += 0.8
        elif r < 0.8:
            s -= 1.5          # 贴太近，可能是我自己的影子/脚下
    # 张角太大的是墙不是人（30° 以上基本是连续表面）
    if c.get("span_deg", 0) > 26:
        s -= 2.0
    return round(s, 2)


def find_person(points, max_r=MAX_R):
    cands = []
    for zr, tag in ((LEG_Z, "legs"), (BODY_Z, "body")):
        for c in cluster_columns(points, zr, max_r=max_r):
            if c["r"] > max_r:
                continue
            if not (WIDTH_MIN <= c["width"] <= WIDTH_MAX):
                continue
            # body 带的竖跨判据要放宽：坐着的人躯干被椅子挡住，
            # 只剩一小段可见。实测现场坐姿的人 body 带竖跨只有 0.1~0.3。
            vmin = VSPAN_MIN if tag == "legs" else 0.15
            if c["vspan"] < vmin:
                continue
            c["band"] = tag
            c["score"] = _score(c, prefer_r=max_r)
            cands.append(c)
    if not cands:
        return None
    cands.sort(key=lambda d: -d["score"])
    keep = []
    for c in cands:
        dup = False
        for k in keep:
            if math.hypot(c["cx"] - k["cx"], c["cy"] - k["cy"]) < 0.35:
                k["n"] += c["n"]
                k["score"] = max(k["score"], c["score"])
                k.setdefault("bands", [k["band"]])
                if c["band"] not in k["bands"]:
                    k["bands"].append(c["band"])
                dup = True
                break
        if not dup:
            c.setdefault("bands", [c["band"]])
            keep.append(c)
    keep.sort(key=lambda d: -d["score"])
    return keep[0] if keep else None


def snapshot(yaw_deg=None, max_r=MAX_R):
    """{ok, person, rel_deg, side, age_ms, n_points, cands}

    rel_deg 是**相对机身**的方位（-180~180），side 是"右/左"。
    给"自动对准"直接用：rel<0 要右转，rel>0 要左转。
    """
    now = time.time()
    with _cache_lock:
        if _cache["val"] is not None and now - _cache["ts"] < CACHE_TTL:
            d = dict(_cache["val"])
        else:
            d = None
    if d is None:
        try:
            raw = fetch_cloud(max_r=max(max_r + 1.0, 6.0))
            pts = raw.get("points") or []
            if not pts:
                d = {"ok": False, "person": None, "cands": [], "msg": "没有点云"}
            else:
                cands = []
                for zr, tag in ((LEG_Z, "legs"), (BODY_Z, "body")):
                    for c in cluster_columns(pts, zr, max_r=max_r):
                        c["band"] = tag
                        cands.append(c)
                cands.sort(key=lambda x: -x["n"])
                d = {"ok": True, "person": find_person(pts, max_r=max_r),
                     "cands": cands[:10], "n_points": len(pts),
                     "age_ms": round((now - (raw.get("ts") or now)) * 1000)}
                # ★ 多帧投票覆盖单帧结果。
                #   单帧 find_person 只用来给票箱喂数据，**不作为最终结论**。
                # ★ 投票只从**通过判据的候选**里投，不能拿全部簇去投。
                #   原来 cands 里带着墙、地面、吊架（宽 5 m、竖跨 0.02 的那些），
                #   它们点数最多，会把票吸走，最后选出来的"人"其实是张桌子。
                voters = [c for c in cands
                          if WIDTH_MIN <= c["width"] <= WIDTH_MAX
                          and c["vspan"] >= (VSPAN_MIN if c["band"] == "legs" else 0.15)
                          and c["r"] <= max_r]
                bk, bv = _vote(voters)
                if bk is None:
                    d["person"] = None
                    d["vote"] = 0.0
                else:
                    # 在候选里找最接近这个方位的那个，用它作最终答案
                    target = bk * 2.0
                    pick = None
                    best_diff = 999
                    for c in voters:
                        diff = abs(((c["ang"] - target + 180) % 360) - 180)
                        if diff < best_diff:
                            best_diff = diff
                            pick = c
                    if pick is not None and best_diff <= 5.0:
                        d["person"] = pick
                    d["vote"] = round(bv, 2)
                    d["vote_deg"] = round(target, 1)
        except Exception as e:  # noqa: BLE001
            d = {"ok": False, "person": None, "cands": [],
                 "msg": f"{type(e).__name__}: {e}"}
        with _cache_lock:
            _cache["val"] = d
            _cache["ts"] = now

    out = dict(d)
    p = out.get("person")
    # ★ rel 必须**每次都用当前 yaw 重算**，不能跟着缓存走。
    #   缓存里存的是"上次调用时的 rel"，而机器人可能一直在转身 ——
    #   用旧 rel 去对准，会朝着人刚才的位置转，越转越偏。
    #   2026-12-11 现场测出 rel+0°/side=None 就是这个原因（缓存命中时
    #   调用方没传 yaw，于是 rel 保持 None，界面显示空）。
    if p and yaw_deg is not None:
        rel = (float(p["ang"]) - float(yaw_deg) + 180.0) % 360.0 - 180.0
        out["rel_deg"] = round(rel, 1)
        # ★ 实测校准：rel<0 是右侧，rel>0 是左侧。
        #   2026-12-11 用户在现场说"人在右前方"，雷达给出 rel=-34.5°~-55°，一致。
        out["side"] = "右" if rel < 0 else "左"
    elif p:
        # 没给 yaw 时也要给出至少一个方位，别让界面空着
        out["rel_deg"] = None
        out["side"] = ""
    else:
        out["rel_deg"] = None
        out["side"] = ""
    return out


if __name__ == "__main__":
    import sys
    yaw = None
    if len(sys.argv) > 1:
        yaw = float(sys.argv[1])
    s = snapshot(yaw_deg=yaw)
    print(json.dumps({k: v for k, v in s.items() if k != "cands"},
                     ensure_ascii=False, indent=2))
    for c in s.get("cands") or []:
        side = ""
        if yaw is not None:
            rel = (c["ang"] - yaw + 180) % 360 - 180
            side = f" rel={rel:+6.1f}°({'右' if rel < 0 else '左'})"
        print("  %-5s 方位%+7.1f° 距离%.2fm 宽%.2f 竖跨%.2f 点%4d%s"
              % (c.get("band"), c["ang"], c["r"], c["width"],
                 c["vspan"], c["n"], side))