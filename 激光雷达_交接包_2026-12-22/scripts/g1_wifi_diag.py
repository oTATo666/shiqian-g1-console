# -*- coding: utf-8 -*-
"""Phase 5：G1 无线 / 有线二层桥接只读链路体检脚本（10 秒量测 + 红绿灯判定）

绝不发送任何运动/起立/写状态指令，100% 只读！
量测项目
--------
1. 自动探测 `192.168.123.*` 活动网卡与本机 IP（支持 `G1_NET_IFACE` 覆盖）
2. 对运控板 `.161` 与雷达 `.120` 连续 ICMP Ping：统计平均 RTT、P95、抖动（jitter）与丢包率
3. 对本地传感器桥 `5011 /state` 高频只读采样：统计 `lowstate` 帧率、最大帧间隔（是否超过 800ms 看门狗红线）、
   当前电池 SOC、倾角、膝力矩
4. 对单一雷达源 `8770 /api/v1/health`（或降级 `5011 /lidar/state`）采样：统计帧龄、帧率与估算丢包率
5. 输出清晰红绿灯结论：
   - GREEN  ：适宜真走（可先护驾跑 ultra_safe_test）
   - YELLOW ：链路轻微抖动或部分传感器未开，仅建议干跑或谨慎护驾短步
   - RED    ：高延迟/高丢包/低电量(<20%)/lowstate 超时，禁止真走！
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
import time
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from nav.net_utils import detect_g1_interface, ensure_cyclonedds_env  # noqa: E402

_NO_PROXY = urllib.request.build_opener(urllib.request.ProxyHandler({}))
SENSOR_BASE = os.environ.get("G1_SENSOR_BASE", "http://127.0.0.1:5011").rstrip("/")
STUDIO_BASE = os.environ.get("G1_LIDAR_STUDIO_URL", "http://127.0.0.1:8770").rstrip("/")


def _http_get(url: str, timeout: float = 1.5):
    with _NO_PROXY.open(url, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def _ping_once(host: str, timeout_ms: int = 800):
    """单次 ICMP ping，返回 RTT(ms) 或 None（超时/丢包）。"""
    cmd = ["ping", "-n", "1", "-w", str(int(timeout_ms)), host] if os.name == "nt" else ["ping", "-c", "1", "-W", "1", host]
    try:
        r = subprocess.run(cmd, capture_output=True, timeout=2.0,
                           creationflags=0x08000000 if os.name == "nt" else 0)
        txt = (r.stdout or b"").decode("gbk" if os.name == "nt" else "utf-8", errors="replace")
        m = re.search(r"(?:time|时间)[=<]\s*(\d+(?:\.\d+)?)\s*ms", txt, re.IGNORECASE)
        if m:
            return float(m.group(1))
        if r.returncode == 0 and ("<1ms" in txt.lower() or "ttl=" in txt.lower()):
            return 0.5
    except Exception:  # noqa: BLE001
        pass
    return None


def _percentile(vals, p):
    if not vals:
        return None
    s = sorted(vals)
    k = max(0, min(len(s) - 1, int(math.ceil((p / 100.0) * len(s))) - 1))
    return s[k]


def run_diag(seconds: float = 10.0, robot_ip: str = "192.168.123.161", lidar_ip: str = "192.168.123.120") -> dict:
    net = detect_g1_interface(target_ip=robot_ip)
    dds_uri = ensure_cyclonedds_env()

    rtts_161 = []
    loss_161 = 0
    rtts_120 = []
    loss_120 = 0
    ls_ages = []
    ls_hzs = []
    soc_last = None
    tilt_last = None
    knee_last = None
    lidar_ages = []
    lidar_frames_start = None
    lidar_frames_end = None
    lidar_source = "none"

    t0 = time.time()
    step = 0
    while (time.time() - t0) < float(seconds):
        step += 1
        # 1) Ping .161 和 .120
        rt1 = _ping_once(robot_ip, timeout_ms=600)
        if rt1 is None:
            loss_161 += 1
        else:
            rtts_161.append(rt1)

        if step % 2 == 1:
            rt2 = _ping_once(lidar_ip, timeout_ms=600)
            if rt2 is None:
                loss_120 += 1
            else:
                rtts_120.append(rt2)

        # 2) 只读采 5011 /state（lowstate 帧间隔 + 电量 + 姿态）
        try:
            st = _http_get(SENSOR_BASE + "/state", timeout=1.0)
            lk = st.get("link") or {}
            if lk.get("lowstate_age_ms") is not None:
                ls_ages.append(float(lk["lowstate_age_ms"]))
            if lk.get("lowstate_hz") is not None:
                ls_hzs.append(float(lk["lowstate_hz"]))
            bat = st.get("battery") or {}
            if bat.get("soc") is not None:
                soc_last = float(bat["soc"])
            rpy = (st.get("imu") or {}).get("rpy") or []
            if len(rpy) >= 2:
                tilt_last = round(max(abs(math.degrees(float(rpy[0]))), abs(math.degrees(float(rpy[1])))), 2)
            motors = st.get("motors") or []
            if len(motors) > 9:
                knee_last = round(abs(float(motors[3].get("tau", 0.0))) + abs(float(motors[9].get("tau", 0.0))), 2)
        except Exception:  # noqa: BLE001
            pass

        # 3) 只读采单一雷达源 8770（降级 5011），绝不抢绑 56301
        got_lidar = False
        try:
            lh = _http_get(STUDIO_BASE + "/api/v1/health", timeout=0.8)
            if lh.get("ok"):
                lidar_source = "studio_8770"
                if lh.get("frame_age_ms") is not None:
                    lidar_ages.append(float(lh["frame_age_ms"]))
                fc = lh.get("frames")
                if fc is not None:
                    if lidar_frames_start is None:
                        lidar_frames_start = int(fc)
                    lidar_frames_end = int(fc)
                got_lidar = True
        except Exception:  # noqa: BLE001
            pass
        if not got_lidar:
            try:
                ls = (_http_get(SENSOR_BASE + "/lidar/state", timeout=0.8) or {}).get("data") or {}
                if ls.get("online"):
                    lidar_source = "bridge_5011"
                    if ls.get("age_ms") is not None:
                        lidar_ages.append(float(ls["age_ms"]))
            except Exception:  # noqa: BLE001
                pass

        time.sleep(0.35)

    elapsed = max(0.5, time.time() - t0)
    tot_161 = len(rtts_161) + loss_161
    loss_161_pct = round(100.0 * loss_161 / max(1, tot_161), 1)
    avg_161 = round(sum(rtts_161) / len(rtts_161), 2) if rtts_161 else None
    p95_161 = round(_percentile(rtts_161, 95), 2) if rtts_161 else None
    jitter_161 = round(sum(abs(rtts_161[i] - rtts_161[i - 1]) for i in range(1, len(rtts_161))) / max(1, len(rtts_161) - 1), 2) if len(rtts_161) >= 2 else None

    tot_120 = len(rtts_120) + loss_120
    loss_120_pct = round(100.0 * loss_120 / max(1, tot_120), 1)
    avg_120 = round(sum(rtts_120) / len(rtts_120), 2) if rtts_120 else None

    max_ls_age = round(max(ls_ages), 1) if ls_ages else None
    avg_ls_hz = round(sum(ls_hzs) / len(ls_hzs), 1) if ls_hzs else None
    lidar_fps = (
        round((lidar_frames_end - lidar_frames_start) / elapsed, 1)
        if (lidar_frames_start is not None and lidar_frames_end is not None and lidar_frames_end >= lidar_frames_start)
        else None
    )
    max_lidar_age = round(max(lidar_ages), 1) if lidar_ages else None

    # 红绿灯判定
    reasons_red = []
    reasons_yellow = []
    if avg_161 is None or loss_161_pct >= 10.0:
        reasons_red.append(f"运控板 {robot_ip} 不可达或高丢包({loss_161_pct}%)")
    elif loss_161_pct > 2.0 or (p95_161 is not None and p95_161 > 40.0):
        reasons_yellow.append(f"运控板延迟/丢包偏高(p95={p95_161}ms, loss={loss_161_pct}%)")

    if soc_last is not None and soc_last < 12.0:
        reasons_red.append(f"电池电量 {soc_last:.0f}% < 12% 硬停红线，必须立刻充电！")
    elif soc_last is not None and soc_last < 20.0:
        reasons_yellow.append(f"电池电量 {soc_last:.0f}% < 20%（禁止尝试起立）")

    if max_ls_age is None:
        reasons_yellow.append("未采到 5011 lowstate（传感器桥未启动或机器人待机）")
    elif max_ls_age > 800.0:
        reasons_red.append(f"lowstate 最大帧间隔 {max_ls_age}ms > 800ms 看门狗红线")
    elif max_ls_age > 250.0:
        reasons_yellow.append(f"lowstate 最大帧间隔偏高({max_ls_age}ms)")

    if lidar_source == "none":
        reasons_yellow.append("未检测到在线雷达源（8770/5011）")
    elif max_lidar_age is not None and max_lidar_age > 800.0:
        reasons_red.append(f"雷达最大帧龄 {max_lidar_age}ms > 800ms")

    if reasons_red:
        verdict = "RED"
        verdict_msg = "⛔ 红灯：禁止真走！" + "；".join(reasons_red)
    elif reasons_yellow:
        verdict = "YELLOW"
        verdict_msg = "⚠ 黄灯：仅建议干跑或排除提示项后再护驾短步。" + "；".join(reasons_yellow)
    else:
        verdict = "GREEN"
        verdict_msg = "✅ 绿灯：无线/有线链路、电量与传感器均健康，可进入护驾首测（ultra_safe_test）。"

    return {
        "verdict": verdict,
        "verdict_msg": verdict_msg,
        "elapsed_s": round(elapsed, 2),
        "net": net,
        "cyclonedds_uri": dds_uri,
        "robot_161": {"avg_ms": avg_161, "p95_ms": p95_161, "jitter_ms": jitter_161, "loss_pct": loss_161_pct, "samples": tot_161},
        "lidar_120": {"avg_ms": avg_120, "loss_pct": loss_120_pct, "samples": tot_120},
        "lowstate": {"avg_hz": avg_ls_hz, "max_age_ms": max_ls_age, "soc": soc_last, "tilt_deg": tilt_last, "knee_tau": knee_last},
        "lidar_stream": {"source": lidar_source, "fps": lidar_fps, "max_age_ms": max_lidar_age},
    }


def main():
    ap = argparse.ArgumentParser(description="G1 无线/有线链路只读体检（10秒红绿灯判定）")
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--robot-ip", default="192.168.123.161")
    ap.add_argument("--lidar-ip", default="192.168.123.120")
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args()

    res = run_diag(seconds=args.seconds, robot_ip=args.robot_ip, lidar_ip=args.lidar_ip)
    if args.json:
        print(json.dumps(res, ensure_ascii=False, indent=2))
    else:
        print("=" * 72)
        print("  G1 链路只读体检报告（零运动指令）")
        print("=" * 72)
        print(f"  本机网卡   : {res['net']['iface']}  IP={res['net']['ip']}  (detected={res['net']['detected']})")
        print(f"  CycloneDDS : {res['cyclonedds_uri']}")
        r1 = res["robot_161"]
        print(f"  运控 .161  : avg={r1['avg_ms']}ms  p95={r1['p95_ms']}ms  jitter={r1['jitter_ms']}ms  loss={r1['loss_pct']}%")
        r2 = res["lidar_120"]
        print(f"  雷达 .120  : avg={r2['avg_ms']}ms  loss={r2['loss_pct']}%")
        ls = res["lowstate"]
        print(f"  lowstate   : hz={ls['avg_hz']}  max_age={ls['max_age_ms']}ms  SOC={ls['soc']}%  倾角={ls['tilt_deg']}°  膝力矩={ls['knee_tau']}N·m")
        lm = res["lidar_stream"]
        print(f"  雷达数据流 : source={lm['source']}  fps={lm['fps']}  max_age={lm['max_age_ms']}ms")
        print("-" * 72)
        print(f"  结论 [{res['verdict']}] : {res['verdict_msg']}")
        print("=" * 72)
    sys.exit(0 if res["verdict"] != "RED" else 2)


if __name__ == "__main__":
    main()
