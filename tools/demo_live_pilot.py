# -*- coding: utf-8 -*-
"""G1 时迁现场直控与安全体检工具（纯标准库，零第三方依赖，可由 runtime 或 bridge_env 直接运行）。

用途：
  - 不依赖本地 9B 小模型，直接完成明早 8:30 展演的：
      1) 只读安全体检（FSM / 电量 / 倾角 / 膝力矩 / lowstate 新鲜度 / 激光雷达前后左右净空 / 抓拍相机画面）
      2) 一键走一圈 + 挥手 + 离线语音自我介绍 + 180° 掉头返回 + 抚胸致谢
      3) 现场自定义口播（--say）与安全上肢动作（--gesture A/B/C）
      4) 全局急停（--estop：仅 StopMove，绝不发 Damp）

示例：
  runtime\\python.exe tools\\demo_live_pilot.py --check-only --snap front.jpg
  runtime\\python.exe tools\\demo_live_pilot.py --dry --dist 1.5
  runtime\\python.exe tools\\demo_live_pilot.py --run --dist 1.5
  runtime\\python.exe tools\\demo_live_pilot.py --say "大家好，我是时迁！"
  runtime\\python.exe tools\\demo_live_pilot.py --gesture A
  runtime\\python.exe tools\\demo_live_pilot.py --estop
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
import urllib.error
import urllib.request

URL_5000 = "http://127.0.0.1:5000"
URL_5011 = "http://127.0.0.1:5011"
URL_5012 = "http://127.0.0.1:5012"
URL_5020 = "http://127.0.0.1:5020"

WALKABLE_FSMS = (200, 501, 801, 802)

# 与 shiqian_v9/data/tts_cache 预缓存完全一致（断网零延迟播报晓晓神经语音）
DEFAULT_INTRO_TEXT = (
    "大家好，我是时迁，很高兴见到大家！"
    "我搭载了激光雷达自主避障、视觉画线寻路和本地人工智能大脑，欢迎大家体验互动！"
)
DEFAULT_OUTRO_TEXT = "巡场演示完成，谢谢大家！随时可以和我说话互动哦！"


def _configure_stdio() -> None:
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass


def _http_get_json(url: str, timeout: float = 2.5):
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            return r.status, json.loads(r.read().decode("utf-8", "replace")), None
    except urllib.error.HTTPError as e:
        try:
            body = json.loads(e.read().decode("utf-8", "replace"))
        except Exception:
            body = None
        return e.code, body, f"HTTP {e.code}"
    except Exception as e:
        return 0, None, f"{type(e).__name__}: {e}"


def _http_post_json(url: str, payload: dict, timeout: float = 10.0):
    data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    req = urllib.request.Request(
        url,
        data=data,
        headers={"Content-Type": "application/json; charset=utf-8"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, json.loads(r.read().decode("utf-8", "replace")), None
    except urllib.error.HTTPError as e:
        try:
            body = json.loads(e.read().decode("utf-8", "replace"))
        except Exception:
            body = None
        return e.code, body, f"HTTP {e.code}"
    except Exception as e:
        return 0, None, f"{type(e).__name__}: {e}"


def _http_download(url: str, out_path: str, timeout: float = 3.0):
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            raw = r.read()
        if not raw:
            return False, "响应为空"
        parent = os.path.dirname(os.path.abspath(out_path))
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(out_path, "wb") as f:
            f.write(raw)
        return True, f"已保存 {len(raw)} 字节 -> {out_path}"
    except Exception as e:
        return False, f"{type(e).__name__}: {e}"


def _percentile(sorted_vals: list[float], pct: float):
    if not sorted_vals:
        return None
    idx = (len(sorted_vals) - 1) * (pct / 100.0)
    lo = int(math.floor(idx))
    hi = min(len(sorted_vals) - 1, lo + 1)
    frac = idx - lo
    return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac


def _analyze_lidar_clearance(cloud_data: dict | None) -> dict:
    """分析正前走廊净空与左右侧墙距离（净宽 ±0.24m，≥5 点去噪防门框/散点误判）。"""
    out = {
        "ok": False,
        "points": 0,
        "front_m": None,
        "left_m": None,
        "right_m": None,
    }
    if not isinstance(cloud_data, dict):
        return out
    pts = cloud_data.get("points") or []
    out["points"] = len(pts)
    if not pts:
        return out

    front_xs: list[float] = []
    # 注意：本机 Livox 倒装原始坐标系 +y 为机器人右侧，-y 为左侧
    left_ds: list[float] = []
    right_ds: list[float] = []

    for p in pts:
        if len(p) < 3:
            continue
        x, y, z = float(p[0]), float(p[1]), float(p[2])
        if z < 0.15 or z > 1.00:
            continue
        rr = x * x + y * y
        if rr < 0.0784:  # r < 0.28m 自反射剔除
            continue
        if x > 0.24 and abs(y) <= 0.24:
            front_xs.append(x)
        if 0.20 < x < 2.50:
            if y < -0.25:
                left_ds.append(-y)
            elif y > 0.25:
                right_ds.append(y)

    out["ok"] = True
    if len(front_xs) >= 5:
        front_xs.sort()
        out["front_m"] = round(front_xs[4], 3)  # 第 5 近点去噪
    else:
        out["front_m"] = 9.9

    if left_ds:
        left_ds.sort()
        out["left_m"] = round(_percentile(left_ds, 10.0), 2)
    if right_ds:
        right_ds.sort()
        out["right_m"] = round(_percentile(right_ds, 10.0), 2)
    return out


def collect_telemetry(snap_path: str | None = None) -> dict:
    """只读采集 5011 / 5012 / 5020 状态与雷达净空，绝不下发任何运动指令。"""
    _, st11, err11 = _http_get_json(f"{URL_5011}/state", timeout=2.5)
    _, cloud11, err_cloud = _http_get_json(f"{URL_5011}/lidar/cloud?max=3000&range=4.5", timeout=3.0)
    _, st12, err12 = _http_get_json(f"{URL_5012}/state", timeout=2.5)
    _, ps12, err_ps12 = _http_get_json(f"{URL_5012}/plan/state", timeout=2.5)
    _, st20, err20 = _http_get_json(f"{URL_5020}/api/state", timeout=2.5)

    lidar = _analyze_lidar_clearance(cloud11)

    lowstate_age_ms = None
    soc = None
    tilt_deg = None
    knee_tau = None
    lidar_online = False

    if isinstance(st11, dict):
        link = st11.get("link") or {}
        lowstate_age_ms = link.get("lowstate_age_ms")
        bat = st11.get("battery") or {}
        if bat.get("ok") and bat.get("soc") is not None:
            soc = bat.get("soc")
        imu = st11.get("imu") or {}
        rpy = imu.get("rpy") or []
        if len(rpy) >= 2:
            tilt_deg = round(max(abs(math.degrees(float(rpy[0]))), abs(math.degrees(float(rpy[1])))), 2)
        motors = st11.get("motors") or []
        if len(motors) >= 10:
            knee_tau = round(abs(float(motors[3].get("tau", 0.0))) + abs(float(motors[9].get("tau", 0.0))), 2)
        lidar_online = bool((st11.get("lidar") or {}).get("online"))

    fsm = None
    fsm_name = None
    plan_active = False
    if isinstance(st12, dict):
        fsm = st12.get("fsm")
        fsm_name = st12.get("fsm_name")
        if soc is None:
            soc = st12.get("soc")
        if tilt_deg is None:
            tilt_deg = st12.get("tilt_deg")
        if knee_tau is None:
            knee_tau = st12.get("knee_tau")
        plan_active = bool(st12.get("plan_active"))

    nav_pose = None
    nav_running = False
    nav_dry = True
    if isinstance(st20, dict):
        nav_running = bool(st20.get("running"))
        nav_dry = bool(st20.get("dry", True))
        nav_pose = (st20.get("nav") or {}).get("pose")

    snap_info = None
    if snap_path:
        ok_s, msg_s = _http_download(f"{URL_5011}/video/frame.jpg", snap_path, timeout=3.0)
        snap_info = {"ok": ok_s, "msg": msg_s}

    return {
        "s5011_ok": st11 is not None,
        "s5011_err": err11,
        "cloud_err": err_cloud,
        "s5012_ok": st12 is not None,
        "s5012_err": err12,
        "ps5012_ok": ps12 is not None,
        "ps5012_err": err_ps12,
        "s5020_ok": st20 is not None,
        "s5020_err": err20,
        "lowstate_age_ms": lowstate_age_ms,
        "fsm": fsm,
        "fsm_name": fsm_name,
        "soc": soc,
        "tilt_deg": tilt_deg,
        "knee_tau": knee_tau,
        "lidar_online": lidar_online,
        "lidar": lidar,
        "plan_active": plan_active,
        "nav_running": nav_running,
        "nav_dry": nav_dry,
        "nav_pose": nav_pose,
        "snap": snap_info,
    }


def evaluate_safety(t: dict, dist_m: float) -> tuple[bool, list[str]]:
    reasons: list[str] = []
    if not t["s5011_ok"]:
        reasons.append(f"5011 传感桥未在线 ({t['s5011_err']})")
    if not t["s5012_ok"]:
        reasons.append(f"5012 动作桥未在线 ({t['s5012_err']})")

    age = t["lowstate_age_ms"]
    if age is None or float(age) >= 1500.0:
        reasons.append(f"lowstate 不新鲜 (age_ms={age}, 需 < 1500ms)")

    fsm = t["fsm"]
    if fsm not in WALKABLE_FSMS:
        reasons.append(f"FSM={fsm} 不在可走态 {WALKABLE_FSMS}")

    soc = t["soc"]
    if soc is None or float(soc) < 20.0:
        reasons.append(f"电量不足/未知 (soc={soc}%, 需 >= 20%)")

    tilt = t["tilt_deg"]
    if tilt is None or float(tilt) >= 10.0:
        reasons.append(f"倾角过大/未知 (tilt={tilt}°, 需 < 10.0°)")

    if t["plan_active"]:
        reasons.append("5012 当前已有运动规划正在执行")

    front_m = t["lidar"].get("front_m")
    req_front = round(float(dist_m) + 0.50, 2)
    if not t["lidar"].get("ok") or front_m is None:
        reasons.append(f"激光雷达点云不可用 ({t['cloud_err'] or '无有效点云'})")
    elif float(front_m) < req_front:
        reasons.append(f"正前净空不足 (front={front_m:.2f}m < 需要 {req_front:.2f}m = 距离{dist_m:.2f}m+0.50m)")

    return len(reasons) == 0, reasons


def print_telemetry(t: dict, dist_m: float, ok: bool, reasons: list[str]) -> None:
    print("=" * 68)
    print("  时迁 G1 · 现场只读安全体检")
    print("=" * 68)
    print(f"  服务状态 : 5011={'OK' if t['s5011_ok'] else 'OFF'} | 5012={'OK' if t['s5012_ok'] else 'OFF'} | 5020={'OK' if t['s5020_ok'] else 'OFF'}")
    print(f"  核心遥测 : FSM={t['fsm']} ({t['fsm_name'] or '—'}) | 电量={t['soc']}% | 倾角={t['tilt_deg']}° | 膝力矩={t['knee_tau']} N·m")
    print(f"  心跳/雷达: lowstate_age={t['lowstate_age_ms']} ms | lidar_online={t['lidar_online']} | 点云={t['lidar']['points']} 点")
    print(f"  走廊净空 : 正前={t['lidar']['front_m']} m | 左侧={t['lidar']['left_m']} m | 右侧={t['lidar']['right_m']} m (需前向 >= {dist_m + 0.50:.2f} m)")
    if t["s5020_ok"]:
        print(f"  5020 导航: running={t['nav_running']} | dry={t['nav_dry']} | pose={t['nav_pose']}")
    if t["snap"]:
        print(f"  相机抓拍 : {'OK' if t['snap']['ok'] else 'FAIL'} · {t['snap']['msg']}")
    print("-" * 68)
    if ok:
        print("  结论: PASS（满足安全起走门禁，可执行 --run）")
    else:
        print("  结论: BLOCKED（已拦截真机移动，原因如下）")
        for r in reasons:
            print(f"    - {r}")
    print("=" * 68)


def build_demo_steps(dist_m: float, speed: float, intro_text: str, outro_text: str) -> list[dict]:
    dm = round(max(0.4, min(3.5, float(dist_m))), 2)
    spd = round(max(0.20, min(0.42, float(speed))), 2)
    return [
        {"type": "move", "label": f"稳步走近观众 {dm:.2f}m", "direction": "forward", "dist_m": dm, "speed": spd},
        {"type": "wait", "label": "双脚停稳 1.0s", "sec": 1.0},
        {"type": "tts", "label": "语音：自我介绍打招呼", "text": intro_text},
        {"type": "gentle_arm", "label": "右臂温柔挥手(A)", "action_id": "A", "hold_sec": 3.0},
        {"type": "wait", "label": "稳站播完介绍 3.5s", "sec": 3.5},
        {"type": "turn", "label": "原地左掉头 180°", "direction": "left", "deg": 180, "omega": 0.65},
        {"type": "wait", "label": "掉头停稳 1.0s", "sec": 1.0},
        {"type": "move", "label": f"稳步返回起点 {dm:.2f}m", "direction": "forward", "dist_m": dm, "speed": spd},
        {"type": "wait", "label": "归位停稳 1.0s", "sec": 1.0},
        {"type": "turn", "label": "原地左转 180° 面向观众", "direction": "left", "deg": 180, "omega": 0.65},
        {"type": "wait", "label": "停稳致谢 0.8s", "sec": 0.8},
        {"type": "tts", "label": "语音：演示完成致谢", "text": outro_text},
        {"type": "gentle_arm", "label": "右手抚胸致谢(C)", "action_id": "C", "hold_sec": 2.5},
    ]


def cmd_say(text: str) -> int:
    msg = text.strip()
    if not msg:
        print("错误：--say 文本不能为空")
        return 1
    st, d, err = _http_post_json(f"{URL_5011}/tts", {"text": msg, "async": True}, timeout=6.0)
    if st == 200 and isinstance(d, dict) and d.get("ok"):
        print(f"OK 语音已下发至 5011：{msg}")
        return 0
    print(f"FAIL 语音下发失败：status={st} err={err} body={d}")
    return 1


def cmd_gesture(action_id: str) -> int:
    aid = action_id.strip().upper()
    if aid not in ("A", "B", "C"):
        print("错误：--gesture 仅支持 A(挥手) / B(展开欢迎) / C(抚胸致谢)")
        return 1
    st, d, err = _http_post_json(f"{URL_5012}/gentle_arm", {"action_id": aid, "hold_sec": 2.5}, timeout=6.0)
    if st == 200 and isinstance(d, dict) and d.get("ok"):
        print(f"OK 安全上肢动作 {aid} 已启动：{d.get('msg', '')}")
        return 0
    print(f"FAIL 上肢动作失败：status={st} err={err} body={d}")
    return 1


def cmd_estop() -> int:
    """急停只发 StopMove（绝不发 Damp(1) 拍倒机器人）。"""
    st, d, err = _http_post_json(f"{URL_5000}/api/robot/estop", {}, timeout=3.0)
    if st == 200 and isinstance(d, dict):
        print(f"ESTOP(5000): ok={d.get('ok')} latched={d.get('estop_latched')} msg={d.get('msg')}")
        return 0 if d.get("estop_latched") or d.get("ok") else 1
    print(f"WARN 5000 急停未响应 ({err})，立即直连 5012 停步...")
    st1, d1, e1 = _http_post_json(f"{URL_5012}/plan/stop", {}, timeout=2.5)
    st2, d2, e2 = _http_post_json(f"{URL_5012}/fsm/switch", {"mode": "stop"}, timeout=2.5)
    print(f"ESTOP(5012 plan/stop): {st1} {e1 or (d1 or {}).get('msg', '')}")
    print(f"ESTOP(5012 fsm/stop) : {st2} {e2 or (d2 or {}).get('msg', '')}")
    return 0 if (st1 == 200 or st2 == 200) else 2


def cmd_plan_dry(steps: list[dict]) -> int:
    print("=" * 68)
    print(f"  走一圈 + 自我介绍 干跑序列（共 {len(steps)} 步，不动真机）")
    print("=" * 68)
    for i, s in enumerate(steps, 1):
        extra = ""
        if s["type"] == "tts":
            extra = f" | 「{s['text']}」"
        print(f"  {i:2d}. [{s['type']:<10}] {s['label']}{extra}")
    print("-" * 68)
    st, d, err = _http_post_json(
        f"{URL_5012}/plan/run",
        {"name": "现场直控·走一圈+挥手自我介绍", "steps": steps, "dry": True, "ensure_gait": True},
        timeout=8.0,
    )
    if st == 0:
        print(f"提示：5012 当前未启动（{err}），仅完成离线步骤预览。")
        return 0
    if st != 200 or not (isinstance(d, dict) and d.get("ok")):
        print(f"FAIL 5012 干跑启动失败：status={st} err={err} body={d}")
        return 1
    print(f"5012 干跑已启动：{d.get('msg', '')}")
    for _ in range(40):
        time.sleep(0.4)
        _, ps, _ = _http_get_json(f"{URL_5012}/plan/state", timeout=3.0)
        stt = (ps or {}).get("state") or {}
        if not stt.get("active"):
            print(f"DONE: step={stt.get('step_idx')}/{stt.get('total')} | {stt.get('last_msg', '')}")
            return 0
    print("WARN 干跑轮询超时")
    return 1


def cmd_plan_run(steps: list[dict], dist_m: float, snap_path: str | None) -> int:
    t = collect_telemetry(snap_path=snap_path)
    ok, reasons = evaluate_safety(t, dist_m=dist_m)
    print_telemetry(t, dist_m=dist_m, ok=ok, reasons=reasons)
    if not ok:
        print("ABORT：安全门禁未通过，绝不下发真机移动指令。")
        return 2

    st, d, err = _http_post_json(
        f"{URL_5012}/plan/run",
        {"name": "现场直控·走一圈+挥手自我介绍", "steps": steps, "dry": False, "ensure_gait": True},
        timeout=10.0,
    )
    if st != 200 or not (isinstance(d, dict) and d.get("ok")):
        print(f"FAIL 启动失败：status={st} err={err} body={d}")
        return 1
    print(f"LAUNCH OK：{d.get('msg', '')}")

    t0 = time.perf_counter()
    last_msg = ""
    while (time.perf_counter() - t0) < 120.0:
        time.sleep(1.0)
        _, ps, _ = _http_get_json(f"{URL_5012}/plan/state", timeout=3.0)
        stt = (ps or {}).get("state") or {}
        msg = stt.get("last_msg", "")
        if msg != last_msg or int(time.perf_counter() - t0) % 5 == 0:
            print(f"  [{time.perf_counter() - t0:4.1f}s] {stt.get('step_idx')}/{stt.get('total')} {msg}", flush=True)
            last_msg = msg
        if not stt.get("active"):
            break

    _, st_end, _ = _http_get_json(f"{URL_5012}/state", timeout=3.0)
    if isinstance(st_end, dict):
        print(f"FINAL: fsm={st_end.get('fsm')} soc={st_end.get('soc')}% tilt={st_end.get('tilt_deg')}° knee={st_end.get('knee_tau')} N·m")
        print("5012 LOG TAIL:")
        for line in (st_end.get("log") or [])[-10:]:
            print("  " + str(line))
    return 0


def main() -> int:
    _configure_stdio()
    parser = argparse.ArgumentParser(description="时迁 G1 现场直控与安全体检工具")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check-only", action="store_true", help="只读安全体检（默认）")
    mode.add_argument("--dry", action="store_true", help="打印步骤并在 5012 在线时执行干跑")
    mode.add_argument("--run", action="store_true", help="严格门禁通过后执行真机走一圈+挥手自我介绍")
    mode.add_argument("--say", type=str, help="直接通过 5011 /tts 播报一句话")
    mode.add_argument("--gesture", type=str, help="安全上肢动作 A/B/C（兼容 FSM 200/802）")
    mode.add_argument("--estop", action="store_true", help="立即执行急停（仅 StopMove，绝不 Damp）")

    parser.add_argument("--dist", type=float, default=1.5, help="单程前进距离（米，默认 1.5）")
    parser.add_argument("--speed", type=float, default=0.34, help="稳步速度 m/s（默认 0.34，官方1.2x档）")
    parser.add_argument("--intro", type=str, default=DEFAULT_INTRO_TEXT, help="自我介绍语音文本")
    parser.add_argument("--outro", type=str, default=DEFAULT_OUTRO_TEXT, help="收尾致谢语音文本")
    parser.add_argument("--snap", type=str, default="", help="可选：抓拍 5011 头部相机图片保存路径")
    args = parser.parse_args()

    if args.say is not None:
        return cmd_say(args.say)
    if args.gesture is not None:
        return cmd_gesture(args.gesture)
    if args.estop:
        return cmd_estop()

    steps = build_demo_steps(args.dist, args.speed, args.intro, args.outro)
    if args.dry:
        return cmd_plan_dry(steps)
    if args.run:
        return cmd_plan_run(steps, dist_m=args.dist, snap_path=(args.snap or None))

    # 默认 --check-only
    t = collect_telemetry(snap_path=(args.snap or None))
    ok, reasons = evaluate_safety(t, dist_m=args.dist)
    print_telemetry(t, dist_m=args.dist, ok=ok, reasons=reasons)
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())
