# -*- coding: utf-8 -*-
"""L3 自动接待 · 可执行入口（把现有资产串起来）

这一层只做"接线"，不实现任何算法：
    导航  ← nav.Navigator（A*/DWA/VFH + 安全壳）
    说话  ← 时迁 bridge 的 TTS（`/tts` 或 audio 接口）
    动作  ← pipeline.reception.poses 的 15 个上半身动作
    视觉  ← 时迁 bridge 的 `/video/frame.jpg` + YuNet 人脸

用法
----
    # 1) 先空跑，确认剧本逻辑和站点连通（不发速度、不说话、不做动作）
    python -m nav.run_reception --dry --script nav/script_example.json

    # 2) 只看剧本静态检查（站点名、动作名写错会立刻报）
    python -m nav.run_reception --check --script nav/script_example.json

    # 3) 真跑（会用 Navigator 发速度）
    python -m nav.run_reception --live --script nav/script_example.json

★ 真跑之前必须先看体检：
    python scripts/nav_probe_state.py
  它会告诉你 FSM 是否 501、膝是否承重、电量够不够。任何一项不合格都别跑。

安全
----
· `--live` 之外全部 dry，绝不发速度。
· 说话/动作默认也是关的（`--voice` / `--pose` 显式开）。
  因为动作要走 arm_sdk，和走路叠加风险翻倍，必须分开验证过再叠。
"""
from __future__ import annotations

import argparse
import json
import sys
import threading
import time
import urllib.request

BRIDGE = "http://127.0.0.1:5011"


# ------------------------------------------------------------------ 语音
def make_speaker(bridge=BRIDGE):
    """返回 func(text)->bool。用 bridge 的 TTS 接口。

    bridge 的 TTS 入口在 `/tts?text=...`（GET）。失败时退化为打印，
    绝不因为"说不了话"让整个接待流程崩掉。
    """
    def speak(text):
        try:
            q = urllib.parse.quote(text)
            with urllib.request.urlopen(f"{bridge}/tts?text={q}", timeout=6) as r:
                r.read()
            return True
        except Exception as e:  # noqa: BLE001
            print(f"  ⚠ TTS 不可用（{type(e).__name__}），只打印不发声：{text}")
            return False
    return speak


# ------------------------------------------------------------------ 动作
def make_pose_player(dry=True):
    """返回 func(name)->bool。用 pipeline.reception 的动作库 + arm_sdk。

    必须懒加载：`pipeline.reception` 会 import unitree_sdk2py，
    没硬件时会抛。这里捕获住，退化为"只打印动作名"。
    """
    state = {"player": None, "err": ""}

    def _init():
        if state["player"] is not None or state["err"]:
            return
        if dry:
            state["err"] = "dry"
            return
        try:
            from pipeline.reception.upperbody import UpperBodyPlayer
            state["player"] = UpperBodyPlayer("auto", dry_run=False, kp_scale=0.8)
        except Exception as e:  # noqa: BLE001
            state["err"] = f"{type(e).__name__}: {e}"

    def play(name):
        if dry:
            print(f"  （dry）动作 {name}")
            return True
        _init()
        if state["player"] is None:
            print(f"  ⚠ 动作库不可用（{state['err']}），跳过 {name}")
            return False
        try:
            state["player"].play(name)
            return True
        except Exception as e:  # noqa: BLE001
            print(f"  ⚠ 动作 {name} 执行失败：{e}")
            return False

    return play


# ------------------------------------------------------------------ 视觉
def make_guest_detector(bridge=BRIDGE, min_face_px=48, need_frames=3):
    """返回 func()->bool。用 bridge 的 JPEG + OpenCV YuNet 人脸检测。

    判据：连续 `need_frames` 帧都检出 >=1 张脸，且脸宽 > min_face_px
    （太小的脸是远处路人，不该触发接待）。
    隔 0.2 s 抽样，避免拖慢主循环。
    """
    state = {"det": None, "fail": 0, "hits": 0, "last": 0.0}

    def _init():
        if state["det"] is not None or state["fail"] < 0:
            return
        try:
            import cv2  # noqa: PLC0415
            import os
            # YuNet 在时迁主控台里；找不到就用 Haar（够用）
            cand = [
                r"D:\DATAWORK\G1\时迁主控台_1.1.0\models\yunet.onnx",
                "models/yunet.onnx",
            ]
            for p in cand:
                if os.path.exists(p):
                    det = cv2.FaceDetectorYN.create(p, "", (320, 320), 0.6, 0.3, 5000)
                    state["det"] = ("yunet", det)
                    return
            cas = cv2.CascadeClassifier(
                cv2.data.haarcascades + "haarcascade_frontalface_default.xml")
            state["det"] = ("haar", cas)
        except Exception as e:  # noqa: BLE001
            print(f"  ⚠ 视觉不可用（{e}），等人这一步将退化为超时")
            state["fail"] = -1

    def detect():
        now = time.time()
        if now - state["last"] < 0.2:
            return state["hits"] >= need_frames
        state["last"] = now
        _init()
        if state["det"] is None:
            return False
        try:
            import cv2  # noqa: PLC0415
            import numpy as np
            with urllib.request.urlopen(f"{bridge}/video/frame.jpg", timeout=2.0) as r:
                buf = np.frombuffer(r.read(), dtype=np.uint8)
            img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
            if img is None:
                return False
            kind, det = state["det"]
            if kind == "yunet":
                h, w = img.shape[:2]
                det.setInputSize((w, h))
                _, faces = det.detect(img)
                big = 0
                if faces is not None:
                    for f in faces:
                        if float(f[2]) >= min_face_px:
                            big += 1
                found = big > 0
            else:
                gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
                faces = det.detectMultiScale(gray, 1.15, 5, minSize=(min_face_px,) * 2)
                found = len(faces) > 0
            if found:
                state["hits"] += 1
            else:
                state["hits"] = 0
            return state["hits"] >= need_frames
        except Exception:  # noqa: BLE001
            return False

    return detect


# ------------------------------------------------------------------ 入口
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--script", default="nav/script_example.json")
    ap.add_argument("--check", action="store_true", help="只做剧本静态检查")
    ap.add_argument("--dry", action="store_true", default=True,
                    help="dry：不发速度（默认）")
    ap.add_argument("--live", action="store_true", help="真跑，会发速度")
    ap.add_argument("--voice", action="store_true", help="开启 TTS")
    ap.add_argument("--pose", action="store_true", help="开启上半身动作")
    ap.add_argument("--guest", action="store_true", help="用视觉检测访客")
    ap.add_argument("--loop-n", type=int, default=0, help="跑 n 步后停（0=不限）")
    args = ap.parse_args()

    dry = not args.live

    from nav.reception import ReceptionDirector, Script, Station

    # 读剧本
    try:
        with open(args.script, "r", encoding="utf-8") as f:
            d = json.load(f)
    except Exception as e:  # noqa: BLE001
        sys.exit(f"✗ 读剧本失败：{e}")

    script = Script(d.get("script") or [], d.get("name", "未命名"))
    stations = {}
    for name, v in (d.get("stations") or {}).items():
        if isinstance(v, (list, tuple)):
            stations[name] = Station(name, v[0], v[1])
        else:
            stations[name] = Station(name, v["x"], v["y"], v.get("yaw_deg"))

    # 静态检查
    errs, warns = script.validate(set(stations))
    print("=" * 66)
    print(f"  剧本：{script.name}   站点 {len(stations)} 个   步数 {len(script.steps)}")
    print("=" * 66)
    for s in stations.values():
        print(f"  · {s.name:<8} ({s.x:+.2f}, {s.y:+.2f})")
    print()
    for i, st in enumerate(script.steps):
        print(f"  {i+1:>2}. {st.get('do'):<11} "
              f"{st.get('station') or st.get('text') or st.get('name') or st.get('deg') or st.get('seconds') or ''}")
    print()
    for w in warns:
        print(f"  ⚠ {w}")
    if errs:
        print("  ✗ 剧本有问题：")
        for e in errs:
            print(f"     · {e}")
        if args.check:
            sys.exit(1)
    else:
        print("  ✓ 剧本静态检查通过")
    if args.check:
        return

    if dry:
        print("\n  ⚠ DRY 模式：不发任何速度指令\n")
    else:
        print("\n  ⚠⚠ LIVE 模式：会用 Navigator 发速度。")
        print("      确认已读 scripts/nav_probe_state.py 的体检结论，且身边有人守急停。")
        print("      3 秒后开始……")
        time.sleep(3.0)

    from nav import Navigator
    nav = Navigator(dry=dry, mode="auto")
    if not nav.start():
        sys.exit("✗ Navigator 起不来（先看时迁主控台在不在）")

    director = ReceptionDirector(nav, dry=dry)
    director.stations = stations
    director.script = script

    if args.voice:
        director.speak = make_speaker()
        print("  ✓ TTS 已接")
    if args.pose:
        director.play_pose = make_pose_player(dry=dry)
        print(f"  ✓ 动作库已接（dry={dry}）")
    if args.guest:
        director.guest_present = make_guest_detector()
        print("  ✓ 访客检测已接")

    ok, err = director.start()
    if not ok:
        nav.stop()
        sys.exit(f"✗ 剧本启动失败：{err}")

    try:
        n = 0
        while True:
            time.sleep(1.0)
            st = director.status()
            ns = nav.status()
            print(f"  [{st['state']:<8}] 步 {st['step']}/{st['total']} "
                  f"{st['msg'][:28]:<28} | nav {ns['state']:<10} "
                  f"v={ns['v']:+.2f} w={ns['w']:+.2f} "
                  f"倾斜={ns.get('tilt')} 膝={ns.get('knee')} "
                  f"电={ns.get('soc')}%")
            n += 1
            if args.loop_n and n >= args.loop_n:
                print("  达到 --loop-n，结束")
                break
            if st["state"] in ("done", "error"):
                print(f"  剧本结束：{st['state']} {st['msg']}")
                break
    except KeyboardInterrupt:
        print("\n  收到 Ctrl-C")
    finally:
        director.abort("主程序退出")
        nav.stop()
        print("  已停止（只 StopMove，不 Damp）")


if __name__ == "__main__":
    main()