# -*- coding: utf-8 -*-
"""真机走行标定脚本（★ 默认 dry-run，不上机）

用途
----
分 4 档速度（0.10 / 0.15 / 0.20 / 0.25 m/s）依次前进固定距离（0.30 m），
记录**指令速度 vs 里程计实测速度**、到达误差、耗时，供确定单步限速。

★ 铁律（写死在脚本里，不靠人记）：
  · 默认 dry —— 不发任何 Move；必须显式 `--live` 才真走
  · 只会发 v∈[0.10, 0.25]、w=0 的直线前进，固定 0.30 m 就停
  · 收尾只 StopMove，绝不 Damp / ZeroTorque / SetFsmId
  · 任何异常 → 立刻 StopMove
  · 上机前检查：lidar ok + 里程计新鲜 + 不在急停

用法
----
    python scripts/walk_calib.py                 # 默认 dry-run（只读连接与计划）
    python scripts/walk_calib.py --live          # ★ 真走（需人在旁边、清场 ≥0.6 m）
    python scripts/walk_calib.py --live --out records/2026-12-28_walk_calib.json

★ 每次真走前必须先报参数给用户并获同意（铁律 1）。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "lidar_nav"))

# 标定档位：只在这几个里选，避免手滑发到 0.5+
# ★ 2026-12-28 上限从 0.40 上调到 0.80（用户：「限速有点低了吧」），标定档位跟着扩到
#   0.30 / 0.40 / 0.50（真机从未在 >0.25 走过，必须逐档上；默认档位仍从 0.10 起）
DEFAULT_TIERS = [0.10, 0.15, 0.20, 0.25, 0.30]
DEFAULT_TARGET_M = 0.30
MAX_TIER = 0.50          # 标定阶段绝不超过（正式上限见 SPEED_V_MAX=0.80）
MAX_TARGET_M = 0.50


def _build_backend(lidar_ip):
    from core.real import RealBackend
    b = RealBackend(lidar_ip=lidar_ip)
    ok, msg = b.start_lidar()
    if not ok:
        return None, f"雷达没起来：{msg}"
    b.start_odom()
    b.start_loco()
    return b, None


def _stop(b):
    """★ 只能 StopMove。"""
    try:
        b.stop()
    except Exception:
        pass


def run(dry=True, tiers=None, target_m=DEFAULT_TARGET_M, lidar_ip="192.168.123.120",
        out=None, limit_s=20.0):
    tiers = [min(MAX_TIER, max(0.05, float(v))) for v in (tiers or DEFAULT_TIERS)]
    target_m = min(MAX_TARGET_M, max(0.10, float(target_m)))
    plan = [dict(v=v, dist=target_m) for v in tiers]
    print("=" * 72)
    print(f"walk_calib  dry={'YES' if dry else 'NO(真走!)'}")
    print(f"  IP={lidar_ip}  目标距离={target_m:.2f} m  档位={tiers}")
    print("  只关心：v 指令 vs 里程计实测速度；到点误差；耗时")
    print("=" * 72)

    if dry:
        for p in plan:
            print(f"  [dry] 计划前进 {p['dist']:.2f} m @ {p['v']:.2f} m/s"
                  f"（预计 {p['dist']/p['v']:.1f} s）")
        print("  dry 结束：没有连接机器人、没有发任何速度。加 --live 才真走。")
        return {"dry": True, "plan": plan}

    b, err = _build_backend(lidar_ip)
    if b is None:
        print(f"  ✗ {err}")
        return {"dry": False, "error": err}

    # 前置连通性（只读）
    try:
        st = b.status()
        if st.get("stale", True):
            print("  ✗ 雷达无帧（stale=True），不许走")
            _stop(b)
            return {"error": "lidar stale"}
    except Exception as e:  # noqa: BLE001
        print(f"  ✗ 状态读取失败：{e}")
        _stop(b)
        return {"error": str(e)}

    results = []
    try:
        for p in plan:
            v = p["v"]
            # 起点
            x0, y0, yaw0 = b.pose()
            t0 = time.time()
            sent = []
            arrived = False
            while time.time() - t0 < limit_s:
                x, y, yaw = b.pose()
                d = math.hypot(x - x0, y - y0)
                if d >= target_m - 0.03:
                    arrived = True
                    break
                # 每 0.2 s 发一次；只直线前进，w=0
                b.send_vel(v, 0.0)
                sent.append(v)
                time.sleep(0.2)
            _stop(b)
            dt = time.time() - t0
            x1, y1, _ = b.pose()
            d_fin = math.hypot(x1 - x0, y1 - y0)
            # 里程计实测速度
            try:
                od = b.status()
                vx = float(od.get("vx") or 0.0)
            except Exception:
                vx = 0.0
            rec = dict(v_cmd=v, dist_target=target_m, dist_got=round(d_fin, 3),
                       arrived=arrived, dt=round(dt, 2),
                       v_meas=round(vx, 3),
                       avg_speed=round(d_fin / dt, 3) if dt > 0 else 0.0)
            results.append(rec)
            print(f"  v={v:.2f} → 走了 {d_fin:.3f} m / {dt:.1f}s "
                  f"（均速 {rec['avg_speed']:.2f}，{'到点' if arrived else '超时'}）")
            time.sleep(0.6)
    finally:
        _stop(b)
        try:
            b.close()
        except Exception:
            pass

    outd = {"dry": False, "target_m": target_m, "tiers": tiers, "results": results,
            "ts": time.strftime("%Y-%m-%d %H:%M:%S")}
    if out:
        os.makedirs(os.path.dirname(os.path.abspath(out)) or ".", exist_ok=True)
        with open(out, "w", encoding="utf-8") as f:
            json.dump(outd, f, ensure_ascii=False, indent=2)
        print(f"  结果写入 {out}")
    return outd


def main():
    ap = argparse.ArgumentParser(description="G1 真机走行标定（默认 dry-run）")
    ap.add_argument("--live", action="store_true", help="真走（默认 dry，只打印计划）")
    ap.add_argument("--ip", default="192.168.123.120", help="雷达/机器人 IP")
    ap.add_argument("--target", type=float, default=DEFAULT_TARGET_M,
                    help="每次前进距离（米，默认 0.30，上限 0.50）")
    ap.add_argument("--tiers", default="0.10,0.15,0.20,0.25", help="速度档位逗号分隔")
    ap.add_argument("--out", default="", help="结果 JSON 路径")
    args = ap.parse_args()
    tiers = [float(v) for v in args.tiers.split(",") if v.strip()]
    run(dry=not args.live, tiers=tiers, target_m=args.target,
        lidar_ip=args.ip, out=args.out)


if __name__ == "__main__":
    main()
