# -*- coding: utf-8 -*-
"""机载独立音频推流子进程（与 rt/lowstate 订阅隔离，避免 PlayStream rc=3104 RPC 超时）。"""
from __future__ import annotations

import argparse
import os
import sys
import time
import wave

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
VENDOR = os.path.join(HERE, "vendor")
if os.path.isdir(VENDOR) and VENDOR not in sys.path:
    sys.path.insert(0, VENDOR)

SAMPLE_RATE = 16000
BYTES_PER_SEC = SAMPLE_RATE * 2
CHUNK_BYTES = 32000      # 1.0s / 片
SEND_INTERVAL = 0.35     # 约 2.9x 预灌缓冲
FIRST_ATTEMPTS = 3
FIRST_RETRY_WAIT = 0.35
MAX_ATTEMPTS = 3
RETRY_WAIT = 0.10
MAX_BAD_CHUNKS = 5
TAIL_HOLD_SEC = 0.55
RPC_TIMEOUT = 2.0


def out(msg: str) -> None:
    print(msg, flush=True)


def read_wav_pcm(path: str):
    if not os.path.isfile(path):
        raise RuntimeError(f"音频文件不存在：{path}")
    with wave.open(path, "rb") as w:
        sr = w.getframerate()
        ch = w.getnchannels()
        sw = w.getsampwidth()
        n = w.getnframes()
        if sr != SAMPLE_RATE or ch != 1 or sw != 2:
            raise RuntimeError(f"仅支持 16kHz/16bit/mono WAV，当前 {sr}Hz/{sw * 8}bit/{ch}ch")
        pcm = w.readframes(n)
    if not pcm:
        raise RuntimeError("音频为空")
    return pcm, len(pcm) / float(BYTES_PER_SEC)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("wav")
    ap.add_argument("--stop-file", default="")
    ap.add_argument("--app", default="shiqian_song")
    ap.add_argument("--iface", default="")
    ap.add_argument("--ip", default="")
    args = ap.parse_args()

    stop_file = args.stop_file

    def should_stop() -> bool:
        return bool(stop_file) and os.path.exists(stop_file)

    try:
        pcm, dur = read_wav_pcm(args.wav)
    except Exception as e:
        out(f"ERROR {e}")
        return 1

    try:
        import g1_linux_net
        from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient

        g1_linux_net.init_dds_linux(iface_name=args.iface or None, local_ip=args.ip or None, domain=0)
        aud = AudioClient()
        aud.SetTimeout(RPC_TIMEOUT)
        aud.Init()
    except Exception as e:
        out(f"ERROR 音频通道初始化失败：{type(e).__name__}: {e}")
        return 1

    waited = 0.0
    while waited < 0.25:
        if should_stop():
            out("STOPPED elapsed=0.00")
            return 0
        time.sleep(0.05)
        waited += 0.05

    stream_id = str(int(time.time() * 1000))
    app = args.app

    # 首片发送确认连接；失败不调 PlayStop
    first_chunk = pcm[0:CHUNK_BYTES]
    first_rc = -1
    for attempt in range(1, FIRST_ATTEMPTS + 1):
        if should_stop():
            out("STOPPED elapsed=0.00")
            return 0
        try:
            res = aud.PlayStream(app, stream_id, first_chunk)
            first_rc = res[0] if isinstance(res, tuple) else res
        except Exception as e:
            first_rc = -1
            out(f"WARN 首片异常 attempt={attempt} {type(e).__name__}: {e}")
        if first_rc == 0:
            break
        if attempt < FIRST_ATTEMPTS:
            out(f"WARN 首片重试 {attempt}/{FIRST_ATTEMPTS} rc={first_rc}")
            time.sleep(FIRST_RETRY_WAIT)

    if first_rc != 0:
        out(f"ERROR PlayStream 首片失败 rc={first_rc}")
        return 1

    started_playback = True
    t0 = time.monotonic()
    rc_bad = 0
    stopped = False
    error = ""
    out(f"PLAYING dur={dur:.2f}")

    try:
        next_send_at = t0 + SEND_INTERVAL
        aborted = False
        for off in range(CHUNK_BYTES, len(pcm), CHUNK_BYTES):
            if should_stop():
                stopped = True
                break
            while True:
                if should_stop():
                    stopped = True
                    break
                remain = next_send_at - time.monotonic()
                if remain <= 0:
                    break
                time.sleep(min(0.05, remain))
            if stopped:
                break

            chunk = pcm[off: off + CHUNK_BYTES]
            code = -1
            for attempt in range(1, MAX_ATTEMPTS + 1):
                try:
                    res = aud.PlayStream(app, stream_id, chunk)
                    code = res[0] if isinstance(res, tuple) else res
                except Exception as e:
                    code = -1
                    if attempt == MAX_ATTEMPTS:
                        out(f"WARN 分片异常 off={off} {type(e).__name__}: {e}")
                if code == 0:
                    break
                if attempt < MAX_ATTEMPTS:
                    time.sleep(RETRY_WAIT)
            if code != 0:
                rc_bad += 1
                out(f"WARN 分片失败 off={off} rc={code} 累计={rc_bad}")
                if rc_bad >= MAX_BAD_CHUNKS:
                    aborted = True
                    break
            next_send_at += SEND_INTERVAL

        if not stopped and not aborted:
            out("BUFFERED")
            end_at = t0 + dur + TAIL_HOLD_SEC
            while True:
                if should_stop():
                    stopped = True
                    break
                remain = end_at - time.monotonic()
                if remain <= 0:
                    break
                time.sleep(min(0.05, remain))
        elif aborted:
            error = f"PlayStream 累计失败 {rc_bad} 片"
            out(f"ERROR {error}")
    except Exception as e:
        error = f"{type(e).__name__}: {e}"
        out(f"ERROR {error}")
    finally:
        if started_playback:
            try:
                aud.PlayStop(app)
            except Exception:
                pass

    elapsed = time.monotonic() - t0
    if stopped and not error:
        out(f"STOPPED elapsed={elapsed:.2f}")
        return 0
    if error:
        return 1
    out(f"DONE elapsed={elapsed:.2f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
