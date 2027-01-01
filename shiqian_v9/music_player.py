# -*- coding: utf-8 -*-
r"""
歌曲点唱独立播放子进程（由 sensor_bridge.py 的 MicWorker.music_play 拉起）。

只做一件事：把本地 16kHz/16bit/mono WAV 用 AudioClient.PlayStream 推到机器人喇叭。
不发送任何运动/控制指令；只读音频流。停止由父进程写 --stop-file 标志文件协调。

为什么独立进程：
  sensor_bridge 进程同时挂着视频/低状态等 DDS 订阅，实测桥内直接 PlayStream 会间歇性
  返回 3104（RPC 超时），而独立进程只跑音频 RPC 稳定。

为什么这样推流不卡（2026-12-22 二次修复）：
  1) 上一版按真实时间线 + 1.5s 领先量一边播一边发：实测整首到 ~21.5s 处连续出现
     PlayStream RPC 超时（rc=3104/3102），每次卡 6s，导致后 60 秒几乎静音。
  2) 实测机器人音频端可快速吞下整首音频（83s PCM 全部 rc=0，仅用 ~2.5s），
     这与官方 example/g1/audio/wav.py「先灌缓冲再播」的用法一致。
  3) 新版改为「预灌整首 + 等待播完」：起播后按约 2.9 倍速（1.0s/片、间隔 0.35s）
     把整首歌全部灌进机器人音频缓冲，之后不再发任何 RPC，只按真实时间输出进度并
     等待到曲终再 PlayStop；播放期间完全不受 RPC 抖动/超时影响，彻底杜绝卡顿。
  4) 单次 RPC 超时缩短到 2.0s，偶发超时快速重试；重试期间机器人缓冲仍有余量。
  同时 DDS 网卡信息由父进程透传（--net-addr/--net-kind），省掉子进程 ~2s 的网卡扫描。

用法:
  python music_player.py <wav_path> [--stop-file <flag>] [--app shiqian_song]
                         [--net-addr 192.168.123.100] [--net-kind wired]

输出（一行一条，父进程按行解析）:
  READY dur=83.00
  PROGRESS pos=1.25
  WARN PlayStream 失败 off=32000 attempt=1 rc=3104
  ERROR ...
  DONE rc_bad=0 elapsed=83.40      # 正常播完
  STOPPED rc_bad=0 elapsed=12.30   # 手动停止
退出码：0 正常播完或手动停止；1 异常/失败。
"""
import argparse
import os
import sys
import time
import wave

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

SAMPLE_RATE = 16000
BYTES_PER_SEC = SAMPLE_RATE * 2   # 16bit mono
CHUNK_BYTES = 32000               # 1.0s / 片
SEND_INTERVAL = 0.35              # 灌缓冲节奏（约 2.9 倍速，先于播放把整首送入缓冲）
MAX_ATTEMPTS = 3                  # 单片最多尝试次数
RETRY_WAIT = 0.10                 # 重试间隔
MAX_BAD_CHUNKS = 5                # 累计失败片达到该数则放弃
TAIL_HOLD_SEC = 0.55              # 曲终后等机器人播完尾音再 PlayStop
RPC_TIMEOUT = 2.0                 # 单次 PlayStream RPC 超时（秒）
PROGRESS_STEP = 0.20              # PROGRESS 输出间隔（秒）


def out(msg: str):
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("wav")
    ap.add_argument("--stop-file", default="")
    ap.add_argument("--app", default="shiqian_song")
    ap.add_argument("--net-addr", default="")
    ap.add_argument("--net-kind", default="")
    args = ap.parse_args()

    stop_file = args.stop_file

    def should_stop():
        return bool(stop_file) and os.path.exists(stop_file)

    pcm, dur = read_wav_pcm(args.wav)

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
            out(f"ERROR 解析机器人网卡失败：{type(e).__name__}: {e}")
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
    stream_id = str(int(time.time() * 1000))
    out(f"READY dur={dur:.2f}")

    t0 = time.monotonic()
    rc_bad = 0
    stopped = False
    error = ""
    last_pos_out = -1.0

    def emit_progress(now: float, force: bool = False):
        nonlocal last_pos_out
        pos = min(dur, max(0.0, now - t0))
        if force or pos - last_pos_out >= PROGRESS_STEP or last_pos_out < 0:
            last_pos_out = pos
            out(f"PROGRESS pos={pos:.2f}")

    try:
        # 一阶段：按 SEND_INTERVAL 节奏把整首音频灌进机器人缓冲（约 2.9 倍速）
        next_send_at = t0
        aborted = False
        for off in range(0, len(pcm), CHUNK_BYTES):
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
                        out(f"WARN PlayStream 异常 off={off} attempt={attempt} {type(e).__name__}: {e}")
                if code == 0:
                    break
                if attempt < MAX_ATTEMPTS:
                    out(f"WARN PlayStream 失败 off={off} attempt={attempt} rc={code}")
                    time.sleep(RETRY_WAIT)
            if code != 0:
                rc_bad += 1
                if rc_bad == 1 or rc_bad >= MAX_BAD_CHUNKS:
                    out(f"ERROR PlayStream 失败 off={off} rc={code} 累计失败片={rc_bad}")
                if rc_bad >= MAX_BAD_CHUNKS:
                    aborted = True
                    break

            next_send_at += SEND_INTERVAL
            emit_progress(time.monotonic())

        # 二阶段：整首已入缓冲，这里只等真实时间走到曲终；不再发 RPC，进度照常输出
        if not stopped and not aborted:
            end_at = t0 + dur + TAIL_HOLD_SEC
            while True:
                now = time.monotonic()
                if should_stop():
                    stopped = True
                    break
                emit_progress(now)
                remain = end_at - now
                if remain <= 0:
                    break
                time.sleep(min(0.10, remain))
        elif aborted:
            error = f"PlayStream 累计失败 {rc_bad} 片"
    except Exception as e:
        error = f"{type(e).__name__}: {e}"
        out(f"ERROR {error}")
    finally:
        try:
            aud.PlayStop(app)
        except Exception:
            pass

    elapsed = time.monotonic() - t0
    if stopped and not error:
        out(f"STOPPED rc_bad={rc_bad} elapsed={elapsed:.2f}")
        return 0
    if error:
        out(f"DONE rc_bad={rc_bad} elapsed={elapsed:.2f} error={error}")
        return 1
    out(f"DONE rc_bad={rc_bad} elapsed={elapsed:.2f}")
    return 0 if rc_bad == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
