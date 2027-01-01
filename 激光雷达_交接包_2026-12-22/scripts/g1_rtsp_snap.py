# -*- coding: utf-8 -*-
"""从 .164 的 mediamtx 取一帧画面（纯只读，不发运动指令）。

背景
----
G1 的相机不走 DDS，也不响应 videohub RPC（3102）。
但 `.164`（Jetson）上跑着 `wlr-video-hub` + `mediamtx v1.16.3`，
RTSP 8554 / HLS 8888 端口都是通的 —— 这是最省事的视觉通道。

用法
----
    python scripts/g1_rtsp_snap.py                 # 自动试常见路径
    python scripts/g1_rtsp_snap.py --path front
    python scripts/g1_rtsp_snap.py --url rtsp://192.168.123.164:8554/front
"""
import argparse
import os
import sys
import time

import cv2

HOST = "192.168.123.164"

PATHS = [
    "front", "camera", "cam", "video", "front_camera", "frontvideo",
    "g1", "main", "stream", "live", "test", "front_720p", "frontvideo0",
]


def try_url(url, timeout_s=6.0, save=None):
    """打开一路流，最多等 timeout_s 秒拿一帧。"""
    cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG)
    if not cap.isOpened():
        cap.release()
        return None, "打不开"
    t0 = time.time()
    frame = None
    while time.time() - t0 < timeout_s:
        ok, f = cap.read()
        if ok and f is not None and f.size > 0:
            frame = f
            break
        time.sleep(0.05)
    cap.release()
    if frame is None:
        return None, "打开了但没有帧"
    if save:
        os.makedirs(os.path.dirname(os.path.abspath(save)) or ".", exist_ok=True)
        cv2.imwrite(save, frame)
    return frame, "OK"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--path", default=None, help="流路径名")
    ap.add_argument("--url", default=None, help="完整 URL")
    ap.add_argument("--save", default=None)
    args = ap.parse_args()

    print("=" * 70)
    print("从 .164 mediamtx 取帧")
    print("=" * 70)

    if args.url:
        cands = [args.url]
    elif args.path:
        cands = [f"rtsp://{HOST}:8554/{args.path}"]
    else:
        cands = [f"rtsp://{HOST}:8554/{p}" for p in PATHS]

    for url in cands:
        save = args.save or "output/snap/rtsp.jpg"
        f, msg = try_url(url, save=save)
        if f is not None:
            h, w = f.shape[:2]
            print(f"✓ {url}")
            print(f"   {w}x{h}   已存 {save}")
            print()
            print(os.path.abspath(save))
            return
        print(f"✗ {url}   {msg}")

    print()
    print("全部失败。下一步可以：")
    print(f"  ssh unitree@{HOST}（密码 123）看 mediamtx 的配置：")
    print("    ls /opt/*/mediamtx* 2>/dev/null; systemctl status mediamtx")
    print("    curl -s http://127.0.0.1:9997/v3/paths/list")
    sys.exit(1)


if __name__ == "__main__":
    main()