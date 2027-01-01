# -*- coding: utf-8 -*-
r"""
独立放歌脚本：仅将内置《阳光总在风雨后.wav》通过 CycloneDDS + Unitree AudioClient.PlayStream
推送至 G1 机器人扬声器，不发送任何运动 / LED / 音量指令。

stdout 行协议（UTF-8，flush=True）:
  STATUS <msg>
  NET addr=<ip> link=<有线|无线|未知> up=<1|0> name=<iface>
  PLAYING dur=<dur:.2f>
  PROGRESS pos=<pos:.2f> dur=<dur:.2f>
  BUFFERED
  WARN <msg>
  ERROR <msg>
  STOPPED elapsed=<sec:.2f>
  DONE elapsed=<sec:.2f>
"""
from __future__ import annotations

import argparse
import os
import sys
import time
import wave

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

SONG_FILENAME = "阳光总在风雨后.wav"
APP_NAME = "shiqian_song"
SAMPLE_RATE = 16000
BYTES_PER_SEC = SAMPLE_RATE * 2   # 16bit mono
CHUNK_BYTES = 32000               # 1.0s / 片
SEND_INTERVAL = 0.35              # 约 2.9 倍速预灌进机器人缓冲
FIRST_CHUNK_ATTEMPTS = 3          # 首片重试（覆盖冷启动 DDS 发现）
FIRST_RETRY_WAIT = 0.35
MAX_ATTEMPTS = 3
RETRY_WAIT = 0.10
MAX_BAD_CHUNKS = 5
TAIL_HOLD_SEC = 0.55
RPC_TIMEOUT = 2.0
PROGRESS_STEP = 0.20


def out(msg: str) -> None:
    print(msg, flush=True)


def _setup_utf8() -> None:
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(encoding="utf-8", errors="replace")
        except Exception:
            pass


def read_wav_pcm(path: str):
    if not os.path.isfile(path):
        raise RuntimeError(f"内置音频文件缺失：{path}")
    with wave.open(path, "rb") as w:
        sr = w.getframerate()
        ch = w.getnchannels()
        sw = w.getsampwidth()
        n = w.getnframes()
        if sr != SAMPLE_RATE or ch != 1 or sw != 2:
            raise RuntimeError(
                f"音频格式不符（仅支持 16kHz/16bit/mono WAV，当前 {sr}Hz/{sw * 8}bit/{ch}ch）"
            )
        pcm = w.readframes(n)
    if not pcm:
        raise RuntimeError("音频内容为空")
    return pcm, len(pcm) / float(BYTES_PER_SEC)


def _is_adapter_up(info: dict) -> bool:
    addr = str(info.get("addr") or "").strip()
    all_ifs = info.get("all") or []
    for it in all_ifs:
        if str(it.get("addr") or "").strip() == addr:
            return bool(it.get("up"))
    # env/route 指定但未在列表中找到时，默认按在线处理交给实际 RPC 判定
    return True


def _run_check_only(wav_path: str) -> int:
    try:
        _pcm, dur = read_wav_pcm(wav_path)
    except Exception as e:
        out(f"ERROR {e}")
        return 1

    try:
        import g1_netcfg
        import cyclonedds  # noqa: F401
        from unitree_sdk2py.core import channel  # noqa: F401
        from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient  # noqa: F401
    except Exception as e:
        out(f"ERROR 依赖导入失败：{type(e).__name__}: {e}")
        return 1

    net_ok = False
    net_addr = ""
    net_link = "未知"
    net_up = 0
    net_name = ""
    try:
        info = g1_netcfg.resolve_g1_net(force=True)
        net_ok = bool(info.get("ok"))
        net_addr = str(info.get("addr") or "")
        net_link = str(info.get("link") or "未知")
        net_name = str(info.get("name") or "")
        net_up = 1 if (net_ok and _is_adapter_up(info)) else 0
    except Exception as e:
        out(f"WARN 网卡探测异常：{type(e).__name__}: {e}")

    out(f"NET addr={net_addr} link={net_link} up={net_up} name={net_name}")
    out(f"CHECK_OK dur={dur:.2f} net_ok={1 if net_ok else 0}")
    return 0


class _MockAudioClient:
    """仅用于 --mock-test 离线验证状态机与 stop-file 逻辑。"""

    def __init__(self, fail_chunk0: bool = False):
        self.fail_chunk0 = fail_chunk0
        self.sent = 0
        self.stop_called = False

    def SetTimeout(self, _t: float) -> None:
        pass

    def Init(self) -> None:
        pass

    def PlayStream(self, _app: str, _stream_id: str, _chunk: bytes):
        if self.fail_chunk0 and self.sent == 0:
            return (3104, None)
        self.sent += 1
        time.sleep(0.02)
        return (0, None)

    def PlayStop(self, _app: str) -> int:
        self.stop_called = True
        return 0


def _stream_pcm(
    aud,
    pcm: bytes,
    dur: float,
    should_stop,
    *,
    selected_up: bool,
    selected_addr: str,
    chunk_bytes: int = CHUNK_BYTES,
    send_interval: float = SEND_INTERVAL,
    first_retry_wait: float = FIRST_RETRY_WAIT,
    retry_wait: float = RETRY_WAIT,
    tail_hold_sec: float = TAIL_HOLD_SEC,
    progress_step: float = PROGRESS_STEP,
) -> int:
    stream_id = str(int(time.time() * 1000))
    total_len = len(pcm)
    first_chunk = pcm[0:chunk_bytes]
    first_attempts = FIRST_CHUNK_ATTEMPTS if selected_up else 1

    # 首片探测：同时完成连接确认；失败时不调用 PlayStop，避免离线时多等一次超时
    first_rc = -1
    first_exc = ""
    for attempt in range(1, first_attempts + 1):
        if should_stop():
            out("STOPPED elapsed=0.00")
            return 0
        try:
            res = aud.PlayStream(APP_NAME, stream_id, first_chunk)
            first_rc = res[0] if isinstance(res, tuple) else res
            first_exc = ""
        except Exception as e:
            first_rc = -1
            first_exc = f"{type(e).__name__}: {e}"
        if first_rc == 0:
            break
        if attempt < first_attempts:
            out(f"WARN 首片发送重试 {attempt}/{first_attempts} rc={first_rc}")
            waited = 0.0
            while waited < first_retry_wait:
                if should_stop():
                    out("STOPPED elapsed=0.00")
                    return 0
                step = min(0.05, first_retry_wait - waited)
                time.sleep(step)
                waited += step

    if first_rc != 0:
        if not selected_up:
            out(
                f"ERROR 网卡 {selected_addr} 当前未连接（网线未插好），"
                f"请插好网线或连接机器人 Wi-Fi 后重试"
            )
        elif first_exc:
            out(f"ERROR 连接机器人音频服务失败：{first_exc}")
        else:
            out(
                f"ERROR 连接机器人音频服务失败（rc={first_rc}），"
                f"请确认机器人已开机且与本机同一网段"
            )
        return 1

    started_playback = True
    t0 = time.monotonic()
    rc_bad = 0
    stopped = False
    error = ""
    last_pos_out = -1.0

    def emit_progress(now: float, force: bool = False) -> None:
        nonlocal last_pos_out
        pos = min(dur, max(0.0, now - t0))
        if force or pos - last_pos_out >= progress_step or last_pos_out < 0:
            last_pos_out = pos
            out(f"PROGRESS pos={pos:.2f} dur={dur:.2f}")

    out(f"PLAYING dur={dur:.2f}")
    emit_progress(t0, force=True)

    try:
        # 一阶段：按约 2.9 倍速把剩余音频预灌入机器人缓冲
        next_send_at = t0 + send_interval
        aborted = False
        for off in range(chunk_bytes, total_len, chunk_bytes):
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
                emit_progress(time.monotonic())
            if stopped:
                break

            chunk = pcm[off: off + chunk_bytes]
            code = -1
            for attempt in range(1, MAX_ATTEMPTS + 1):
                try:
                    res = aud.PlayStream(APP_NAME, stream_id, chunk)
                    code = res[0] if isinstance(res, tuple) else res
                except Exception as e:
                    code = -1
                    if attempt == MAX_ATTEMPTS:
                        out(f"WARN PlayStream 异常 off={off} attempt={attempt} {type(e).__name__}: {e}")
                if code == 0:
                    break
                if attempt < MAX_ATTEMPTS:
                    out(f"WARN PlayStream 失败 off={off} attempt={attempt} rc={code}")
                    time.sleep(retry_wait)
            if code != 0:
                rc_bad += 1
                if rc_bad == 1 or rc_bad >= MAX_BAD_CHUNKS:
                    out(f"WARN 分片发送失败 off={off} rc={code} 累计={rc_bad}")
                if rc_bad >= MAX_BAD_CHUNKS:
                    aborted = True
                    break

            next_send_at += send_interval
            emit_progress(time.monotonic())

        if not stopped and not aborted:
            out("BUFFERED")
            # 二阶段：整首已进入机器人缓冲，不再发 RPC，仅按真实时间输出进度并等待播完
            end_at = t0 + dur + tail_hold_sec
            while True:
                now = time.monotonic()
                if should_stop():
                    stopped = True
                    break
                emit_progress(now)
                remain = end_at - now
                if remain <= 0:
                    break
                time.sleep(min(0.05, remain))
        elif aborted:
            error = f"音频传输连续失败（{rc_bad} 片），已中断"
            out(f"ERROR {error}")
    except Exception as e:
        error = f"{type(e).__name__}: {e}"
        out(f"ERROR 播放异常：{error}")
    finally:
        if started_playback:
            try:
                aud.PlayStop(APP_NAME)
            except Exception:
                pass

    elapsed = time.monotonic() - t0
    if stopped and not error:
        out(f"STOPPED elapsed={elapsed:.2f}")
        return 0
    if error:
        return 1
    emit_progress(t0 + dur, force=True)
    out(f"DONE elapsed={elapsed:.2f}")
    return 0


def _run_mock_test(stop_file: str) -> int:
    import tempfile
    import threading

    # 1) 正常播完路径
    out("STATUS mock-normal")
    fake_pcm = b"\x00\x00" * 16000  # 1.0s
    client1 = _MockAudioClient()
    rc1 = _stream_pcm(
        client1,
        fake_pcm,
        0.50,
        lambda: False,
        selected_up=True,
        selected_addr="192.168.123.100",
        chunk_bytes=10666,
        send_interval=0.05,
        tail_hold_sec=0.05,
        progress_step=0.10,
    )
    if rc1 != 0 or not client1.stop_called:
        out(f"ERROR mock normal failed rc={rc1} stop_called={client1.stop_called}")
        return 1

    # 2) stop-file 停止路径
    out("STATUS mock-stop")
    tmp_flag = stop_file or os.path.join(
        tempfile.gettempdir(), f"shiqian_song_mock_stop_{os.getpid()}.flag"
    )
    try:
        if os.path.exists(tmp_flag):
            os.remove(tmp_flag)
    except OSError:
        pass

    def _trigger_stop():
        time.sleep(0.18)
        with open(tmp_flag, "w", encoding="utf-8") as f:
            f.write("stop")

    t = threading.Thread(target=_trigger_stop, daemon=True)
    t.start()
    client2 = _MockAudioClient()
    rc2 = _stream_pcm(
        client2,
        fake_pcm,
        2.00,
        lambda: os.path.exists(tmp_flag),
        selected_up=True,
        selected_addr="192.168.123.100",
        chunk_bytes=10666,
        send_interval=0.05,
        tail_hold_sec=0.05,
        progress_step=0.10,
    )
    t.join(timeout=1.0)
    try:
        if os.path.exists(tmp_flag):
            os.remove(tmp_flag)
    except OSError:
        pass
    if rc2 != 0 or not client2.stop_called:
        out(f"ERROR mock stop failed rc={rc2} stop_called={client2.stop_called}")
        return 1

    # 3) 首片离线快速失败（不得调用 PlayStop）
    out("STATUS mock-offline")
    client3 = _MockAudioClient(fail_chunk0=True)
    rc3 = _stream_pcm(
        client3,
        fake_pcm,
        1.00,
        lambda: False,
        selected_up=False,
        selected_addr="192.168.123.100",
    )
    if rc3 != 1 or client3.stop_called:
        out(f"ERROR mock offline failed rc={rc3} stop_called={client3.stop_called}")
        return 1

    out("MOCK_OK")
    return 0


def main() -> int:
    _setup_utf8()

    ap = argparse.ArgumentParser()
    ap.add_argument("--wav", default=os.path.join(HERE, SONG_FILENAME))
    ap.add_argument("--stop-file", default="")
    ap.add_argument("--check-only", action="store_true")
    ap.add_argument("--mock-test", action="store_true")
    args = ap.parse_args()

    if args.mock_test:
        return _run_mock_test(args.stop_file)
    if args.check_only:
        return _run_check_only(args.wav)

    stop_file = args.stop_file

    def should_stop() -> bool:
        return bool(stop_file) and os.path.exists(stop_file)

    out("STATUS 正在加载内置歌曲...")
    try:
        pcm, dur = read_wav_pcm(args.wav)
    except Exception as e:
        out(f"ERROR {e}")
        return 1

    if should_stop():
        out("STOPPED elapsed=0.00")
        return 0

    out("STATUS 正在初始化音频通道...")
    try:
        import g1_netcfg
        from unitree_sdk2py.core import channel
        from unitree_sdk2py.g1.audio.g1_audio_client import AudioClient
    except Exception as e:
        out(f"ERROR 依赖加载失败：{type(e).__name__}: {e}")
        return 1

    out("STATUS 正在检测机器人网卡...")
    try:
        info = g1_netcfg.resolve_g1_net(force=True)
    except Exception as e:
        out(f"ERROR 探测机器人网卡失败：{type(e).__name__}: {e}")
        return 1

    if not info.get("ok"):
        reason = str(info.get("reason") or "未检测到可用网卡")
        out(f"ERROR 未找到机器人网段网卡（192.168.123.x）：{reason}")
        return 1

    addr = str(info.get("addr") or "").strip()
    kind = str(info.get("kind") or "wired").strip() or "wired"
    link = str(info.get("link") or "未知").strip()
    iface_name = str(info.get("name") or "").strip()
    selected_up = _is_adapter_up(info)
    out(f"NET addr={addr} link={link} up={1 if selected_up else 0} name={iface_name}")

    if should_stop():
        out("STOPPED elapsed=0.00")
        return 0

    out(f"STATUS 正在连接机器人（{link} {addr}）...")
    try:
        ok, msg, _conf = g1_netcfg.bind_channel_dds(
            channel, addr, kind=kind, domain=0, base_dir=HERE
        )
    except Exception as e:
        out(f"ERROR DDS 初始化异常：{type(e).__name__}: {e}")
        return 1
    if not ok:
        out(f"ERROR DDS 初始化失败：{msg}")
        return 1

    try:
        aud = AudioClient()
        aud.SetTimeout(RPC_TIMEOUT)
        aud.Init()
    except Exception as e:
        out(f"ERROR AudioClient 初始化失败：{type(e).__name__}: {e}")
        return 1

    # 预留 0.25s 给 DDS 端点发现预热
    waited = 0.0
    while waited < 0.25:
        if should_stop():
            out("STOPPED elapsed=0.00")
            return 0
        time.sleep(0.05)
        waited += 0.05

    return _stream_pcm(
        aud,
        pcm,
        dur,
        should_stop,
        selected_up=selected_up,
        selected_addr=addr,
    )


if __name__ == "__main__":
    sys.exit(main())
