# -*- coding: utf-8 -*-
r"""
隔空空气琴 · 机器人喇叭常驻发声守护进程（由 sensor_bridge.py 拉起）

为什么单独一个常驻进程：
  1) sensor_bridge 主进程同时挂着视频/低状态 DDS 订阅，直接 PlayStream 容易 3104 超时；
  2) 每次弹音现拉 Python 子进程会慢 1~2 秒，无法实时演奏；
  3) 本进程只初始化一次 AudioClient，常驻读取 stdin JSON 行，仅保留最新待播音符，
     零积压、零卡顿地把 16kHz/16bit/mono 五声音阶单音直接推到 G1 机器人喇叭！

协议（stdin 每行一条 JSON）：
  {"freq": 392.0, "timbre": "guzheng", "dur": 0.80, "gain": 0.78}
  {"cmd": "stop"}
  {"cmd": "quit"}

输出（stdout 每行一条）：
  READY
  PLAYED rc=0 freq=392.00 bytes=25600
  STOPPED
  ERROR ...
"""
import argparse
from collections import OrderedDict
import json
import math
import os
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

SAMPLE_RATE = 16000
MAX_NOTE_BYTES = 28800   # 0.90s @ 16kHz int16 mono，保证单次 PlayStream 发完
RPC_TIMEOUT = 1.5
_PCM_CACHE_MAX = 64
_pcm_cache = OrderedDict()


def out(msg: str):
    print(msg, flush=True)


def synth_note_pcm(freq_hz: float, timbre: str = "guzheng", dur_s: float = 0.80, gain: float = 0.78) -> bytes:
    """纯 NumPy 合成 16kHz / 16bit / mono 五声音阶音符（古筝 / 竖琴 / 风铃），带防削波归一。"""
    f0 = max(110.0, min(2093.0, float(freq_hz or 392.0)))
    tb = str(timbre or "guzheng").strip().lower()
    if tb not in ("guzheng", "harp", "chime"):
        tb = "guzheng"
    dur = max(0.25, min(0.90, float(dur_s or 0.80)))
    amp = max(0.0, min(1.0, float(gain if gain is not None else 0.78)))

    key = (round(f0, 1), tb, round(dur, 2), round(amp, 2))
    cached = _pcm_cache.get(key)
    if cached is not None:
        _pcm_cache.move_to_end(key)
        return cached

    n = int(round(SAMPLE_RATE * dur))
    if n * 2 > MAX_NOTE_BYTES:
        n = MAX_NOTE_BYTES // 2
    t = np.arange(n, dtype=np.float32) / float(SAMPLE_RATE)

    if tb == "guzheng":
        # 古筝拨弦：微幅下滑起音 + 泛音快速衰减 + 温暖余韵
        f_inst = f0 * (1.0 + 0.012 * np.exp(-t / 0.022))
        ph = 2.0 * math.pi * np.cumsum(f_inst) / float(SAMPLE_RATE)
        sig = (
            1.00 * np.sin(ph) * np.exp(-t / 0.34)
            + 0.42 * np.sin(2.0 * ph) * np.exp(-t / 0.21)
            + 0.20 * np.sin(3.0 * ph) * np.exp(-t / 0.13)
            + 0.10 * np.sin(1.5 * ph) * np.exp(-t / 0.26)
        )
        atk = np.minimum(1.0, t / 0.005)
    elif tb == "chime":
        # 赛博风铃：非谐泛音金属清脆余音
        w = 2.0 * math.pi * f0 * t
        sig = (
            0.90 * np.sin(w) * np.exp(-t / 0.48)
            + 0.42 * np.sin(2.01 * w) * np.exp(-t / 0.32)
            + 0.22 * np.sin(2.98 * w) * np.exp(-t / 0.20)
        )
        atk = np.minimum(1.0, t / 0.003)
    else:
        # harp 科幻竖琴：清亮柔和基音 + 二次泛音 + 五度星光
        w = 2.0 * math.pi * f0 * t
        sig = (
            1.00 * np.sin(w) * np.exp(-t / 0.38)
            + 0.34 * np.sin(2.0 * w) * np.exp(-t / 0.24)
            + 0.14 * np.sin(1.5 * w) * np.exp(-t / 0.30)
        )
        atk = np.minimum(1.0, t / 0.012)

    # 尾部 30ms 淡出防爆音
    rel_n = min(n, int(0.030 * SAMPLE_RATE))
    rel = np.ones(n, dtype=np.float32)
    if rel_n > 0:
        rel[-rel_n:] = np.linspace(1.0, 0.0, rel_n, dtype=np.float32)

    sig = sig * atk * rel
    peak = float(np.max(np.abs(sig))) if n else 0.0
    if peak > 1e-6:
        sig = sig / peak
    sig = np.tanh(sig * 1.15) / math.tanh(1.15)
    pcm_i16 = np.clip(sig * (30000.0 * amp), -32767.0, 32767.0).astype("<i2")
    raw = pcm_i16.tobytes()

    _pcm_cache[key] = raw
    while len(_pcm_cache) > _PCM_CACHE_MAX:
        _pcm_cache.popitem(last=False)
    return raw


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--app", default="shiqian_airharp")
    ap.add_argument("--net-addr", default="")
    ap.add_argument("--net-kind", default="")
    args = ap.parse_args()

    try:
        import g1_netcfg
        from unitree_sdk2py.core import channel
        from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
    except Exception as e:
        out(f"ERROR 导入 SDK 失败：{type(e).__name__}: {e}")
        return 1

    net_addr = (args.net_addr or "").strip()
    net_kind = (args.net_kind or "").strip() or "wired"
    if net_addr:
        info = {"addr": net_addr, "kind": net_kind}
    else:
        try:
            info = g1_netcfg.resolve_g1_net()
        except Exception as e:
            out(f"ERROR 解析网卡失败：{type(e).__name__}: {e}")
            return 1

    addr = info.get("addr", net_addr)
    kind = info.get("kind", net_kind) or net_kind
    try:
        ok, msg, _conf = g1_netcfg.bind_channel_dds(
            channel, addr, kind=kind, domain=0, base_dir=HERE
        )
    except Exception as e:
        out(f"ERROR DDS 绑定异常：{type(e).__name__}: {e}")
        return 1
    if not ok:
        out(f"ERROR DDS 绑定失败：{msg}")
        return 1

    aud = AudioClient()
    aud.SetTimeout(RPC_TIMEOUT)
    aud.Init()
    app = args.app

    # 预热常用频段
    synth_note_pcm(392.0, "guzheng", 0.80, 0.78)
    out("READY")

    cond = threading.Condition()
    mailbox = {"cmd": None, "note": None, "quit": False}

    def reader():
        for line in sys.stdin:
            s = line.strip()
            if not s:
                continue
            try:
                msg = json.loads(s)
            except Exception:
                continue
            with cond:
                cmd = str(msg.get("cmd") or "").strip().lower()
                if cmd == "quit":
                    mailbox["quit"] = True
                    cond.notify()
                    break
                if cmd == "stop":
                    mailbox["cmd"] = "stop"
                    mailbox["note"] = None
                    cond.notify()
                elif "freq" in msg:
                    # 只保留最新音符，快速挥手绝不积压延迟
                    mailbox["note"] = msg
                    cond.notify()
        with cond:
            mailbox["quit"] = True
            cond.notify()

    threading.Thread(target=reader, name="airharp-stdin", daemon=True).start()

    while True:
        with cond:
            while not mailbox["quit"] and mailbox["cmd"] is None and mailbox["note"] is None:
                cond.wait(timeout=1.0)
            if mailbox["quit"]:
                break
            cmd = mailbox["cmd"]
            note = mailbox["note"]
            mailbox["cmd"] = None
            mailbox["note"] = None

        if cmd == "stop":
            try:
                aud.PlayStop(app)
            except Exception:
                pass
            out("STOPPED")
            continue

        if note is not None:
            try:
                freq = float(note.get("freq", 392.0))
                timbre = str(note.get("timbre", "guzheng"))
                dur = float(note.get("dur", 0.80))
                gain = float(note.get("gain", 0.78))
                pcm = synth_note_pcm(freq, timbre=timbre, dur_s=dur, gain=gain)
                # 先结束上一音避免流重叠，再推新单音
                try:
                    aud.PlayStop(app)
                except Exception:
                    pass
                sid = str(int(time.time() * 1000))
                res = aud.PlayStream(app, sid, pcm)
                rc = res[0] if isinstance(res, tuple) else res
                out(f"PLAYED rc={rc} freq={freq:.2f} bytes={len(pcm)}")
            except Exception as e:
                out(f"ERROR 播放音符失败：{type(e).__name__}: {e}")

    try:
        aud.PlayStop(app)
    except Exception:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
