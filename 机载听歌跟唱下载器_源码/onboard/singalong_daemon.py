# -*- coding: utf-8 -*-
"""
G1 机载听歌跟唱 + 站立手部舞蹈常驻守护进程。

功能：
  1) 监听机器人头部麦克风（UDP 组播 239.168.123.161:5555，16kHz/16bit/mono）与 rt/audio_msg；
  2) 本地离线 Vosk（libvosk.so + vosk-model-small-cn-0.22）流式识别中文歌词与口令；
  3) 听到歌曲歌词（如《阳光总在风雨后》）或口令（如“我唱一首歌”）立即触发：
     - 拉起独立子进程 onboard_play_wav.py 播放内置音频；
     - 收到 PLAYING 后并行启动 arm_dance.ArmDanceWorker（仅双臂 15..28，腰部锁定、腿脚零指令）；
     - 播歌期间自动暂停识别，防回声死循环；结束后冷却 2.0s 再恢复监听。
  4) 支持信号控制：
     - SIGUSR1：立即试唱默认歌曲 + 手部舞蹈
     - SIGUSR2：立即停止当前播放与手舞
     - SIGTERM / SIGINT：优雅退出
"""
from __future__ import annotations

import array
import json
import math
import os
import re
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import wave

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
VENDOR = os.path.join(HERE, "vendor")
if os.path.isdir(VENDOR) and VENDOR not in sys.path:
    sys.path.insert(0, VENDOR)

MCAST_GROUP = "239.168.123.161"
MCAST_PORT = 5555
SAMPLE_RATE = 16000
MIN_RMS_GATE = 0.008
PARTIAL_CHECK_INTERVAL = 0.40
POST_SONG_MUTE_SEC = 2.0
TRIGGER_COOLDOWN_SEC = 3.0

_CLEAN_RE = re.compile(r"[\s，。！？、；：,.!?;:'\"“”‘’（）()【】\[\]~～—…·]+")


def log(msg: str) -> None:
    ts = time.strftime("%Y-%m-%d %H:%M:%S")
    print(f"[{ts}] {msg}", flush=True)


def normalize_text(text: str) -> str:
    return _CLEAN_RE.sub("", str(text or "")).strip().lower()


def load_songs_config(path: str | None = None) -> dict:
    cfg_path = path or os.path.join(HERE, "songs.json")
    with open(cfg_path, "r", encoding="utf-8") as f:
        return json.load(f)


def match_trigger(text: str, songs_cfg: dict, is_playing: bool = False):
    """匹配停止口令或歌曲触发词。

    返回 tuple: (action, song_dict_or_none, reason_str)
      action ∈ ("stop", "play", None)
    """
    norm = normalize_text(text)
    if not norm:
        return None, None, ""

    if is_playing:
        for kw in songs_cfg.get("stop_keywords") or []:
            kwn = normalize_text(kw)
            if kwn and kwn in norm:
                return "stop", None, f"停止口令:{kw}"
        return None, None, ""

    for song in songs_cfg.get("songs") or []:
        for kw in song.get("command_keywords") or []:
            kwn = normalize_text(kw)
            if kwn and kwn in norm:
                return "play", song, f"口令:{kw}"
        for kw in song.get("lyric_keywords") or []:
            kwn = normalize_text(kw)
            if kwn and kwn in norm:
                return "play", song, f"歌词:{kw}"
        for pair in song.get("keyword_pairs") or []:
            if isinstance(pair, (list, tuple)) and len(pair) == 2:
                a, b = normalize_text(pair[0]), normalize_text(pair[1])
                if a and b and a in norm and b in norm:
                    return "play", song, f"组合词:{pair[0]}+{pair[1]}"

    return None, None, ""


def pcm_rms(pcm: bytes) -> float:
    n = len(pcm) // 2
    if n <= 0:
        return 0.0
    samples = array.array("h")
    samples.frombytes(pcm[: n * 2])
    if sys.byteorder != "little":
        samples.byteswap()
    acc = 0.0
    for s in samples:
        acc += s * s
    return math.sqrt(acc / n) / 32768.0


def extract_audio_msg_text(raw: str) -> str:
    s = str(raw or "").strip()
    if not s:
        return ""
    if s.startswith("{"):
        try:
            obj = json.loads(s)
            for key in ("text", "data", "asr", "content"):
                val = obj.get(key)
                if isinstance(val, str) and val.strip():
                    return val.strip()
        except Exception:
            pass
        return ""
    return s


def wav_duration(path: str) -> float:
    with wave.open(path, "rb") as w:
        sr = w.getframerate()
        n = w.getnframes()
        return (n / float(sr)) if sr else 0.0


class SingalongDaemon:
    def __init__(self, songs_cfg: dict, model_dir: str):
        self.songs_cfg = songs_cfg
        self.model_dir = model_dir
        self._shutdown = threading.Event()
        self._state_lock = threading.Lock()
        self._is_playing = False
        self._mute_until = 0.0
        self._last_trigger_ts = 0.0
        self._play_gen = 0
        self._play_proc = None
        self._stop_flag = ""
        self._arm_worker = None
        self._play_thread = None

        self._lowstate_lock = threading.Lock()
        self._lowstate_msg = None
        self._lowstate_ts = 0.0

        self._iface = "eth0"
        self._local_ip = "192.168.123.164"
        self._loco_client = None
        self._voice_client = None
        self._rec_lock = threading.Lock()
        self._recognizer = None
        self._model = None

    def _default_song(self) -> dict:
        def_id = self.songs_cfg.get("default_song_id")
        songs = self.songs_cfg.get("songs") or []
        for s in songs:
            if s.get("id") == def_id:
                return s
        if not songs:
            raise RuntimeError("songs.json 中没有可用歌曲")
        return songs[0]

    def _get_lowstate(self):
        with self._lowstate_lock:
            if self._lowstate_msg is None:
                return None, None
            return self._lowstate_msg, max(0.0, time.monotonic() - self._lowstate_ts)

    def _get_fsm_id(self):
        try:
            if self._loco_client is None:
                from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient

                c = LocoClient()
                c.SetTimeout(1.0)
                c.Init()
                self._loco_client = c
            rc, data = self._loco_client.GetFsmId()
            if rc == 0 and data is not None:
                if isinstance(data, dict):
                    return int(data.get("data"))
                return int(data)
        except Exception:
            pass
        return None

    def _ensure_voice_mode_on(self) -> None:
        try:
            from unitree_sdk2py.rpc.client import Client

            vc = Client("voice", False)
            vc.SetTimeout(2.0)
            vc.Init()
            vc._RegistApi(1007, 0)
            vc._RegistApi(1008, 0)
            self._voice_client = vc

            prev_mode = None
            code, data = vc._Call(1007, "{}")
            if code == 0 and data:
                try:
                    prev_mode = json.loads(data).get("mode")
                except Exception:
                    prev_mode = None
            if prev_mode == 1:
                log("voice 服务已是 mode=1，跳过 set_mode（避免重复播报唤醒提示）")
            else:
                vc._Call(1008, json.dumps({"mode": 1}))
                log(f"已开启 voice 麦克风模式 mode=1（原值 {prev_mode}）")
                time.sleep(0.8)
        except Exception as e:
            log(f"警告：检查/开启 voice 模式失败（仍尝试收组播）：{type(e).__name__}: {e}")

    def _reset_recognizer(self) -> None:
        with self._rec_lock:
            if self._recognizer is not None:
                try:
                    self._recognizer.Reset()
                except Exception:
                    pass

    def _on_recognized_text(self, text: str, source: str) -> None:
        now = time.monotonic()
        with self._state_lock:
            playing = self._is_playing
            muted = now < self._mute_until
            cooling = (now - self._last_trigger_ts) < TRIGGER_COOLDOWN_SEC

        if not text:
            return

        if playing:
            action, _song, reason = match_trigger(text, self.songs_cfg, is_playing=True)
            if action == "stop":
                log(f"[{source}] 识别到「{text}」-> 触发停止（{reason}）")
                self.stop_playback(reason=reason)
            return

        if muted or cooling:
            return

        action, song, reason = match_trigger(text, self.songs_cfg, is_playing=False)
        if action == "play" and song is not None:
            log(f"[{source}] 识别到「{text}」-> 触发跟唱《{song.get('title')}》（{reason}）")
            self.trigger_song(song, reason=reason)

    def trigger_song(self, song: dict | None = None, reason: str = "manual") -> bool:
        if song is None:
            song = self._default_song()
        rel = str(song.get("file") or "music/yangguang.wav")
        wav_path = rel if os.path.isabs(rel) else os.path.join(HERE, rel)
        if not os.path.isfile(wav_path):
            log(f"错误：音频文件不存在 {wav_path}")
            return False

        try:
            dur = wav_duration(wav_path)
        except Exception as e:
            log(f"错误：读取音频时长失败 {e}")
            return False

        with self._state_lock:
            if self._is_playing:
                log("当前正在播放中，忽略重复触发")
                return False
            self._is_playing = True
            self._play_gen += 1
            gen = self._play_gen
            self._last_trigger_ts = time.monotonic()
            self._mute_until = time.monotonic() + dur + POST_SONG_MUTE_SEC + 5.0

        self._reset_recognizer()
        t = threading.Thread(
            target=self._run_playback,
            args=(gen, song, wav_path, dur, reason),
            name=f"singalong-play-{gen}",
            daemon=True,
        )
        self._play_thread = t
        t.start()
        return True

    def stop_playback(self, reason: str = "stop") -> None:
        with self._state_lock:
            flag = self._stop_flag
            arm = self._arm_worker
            proc = self._play_proc
        if flag:
            try:
                with open(flag, "w", encoding="utf-8") as f:
                    f.write("stop")
            except OSError:
                pass
        if arm is not None:
            arm.stop(timeout=4.5)
        if proc is not None and proc.poll() is None:
            try:
                proc.wait(timeout=3.0)
            except Exception:
                try:
                    proc.terminate()
                    proc.wait(timeout=1.5)
                except Exception:
                    pass
        log(f"已停止当前播放/手舞（原因：{reason}）")

    def _run_playback(self, gen: int, song: dict, wav_path: str, dur: float, reason: str) -> None:
        import arm_dance

        title = str(song.get("title") or os.path.basename(wav_path))
        flag_path = os.path.join(
            tempfile.gettempdir(), f"shiqian_onboard_stop_{os.getpid()}_{gen}.flag"
        )
        try:
            if os.path.exists(flag_path):
                os.remove(flag_path)
        except OSError:
            pass

        with self._state_lock:
            self._stop_flag = flag_path

        cmd = [
            sys.executable, "-u", os.path.join(HERE, "onboard_play_wav.py"),
            wav_path, "--stop-file", flag_path,
            "--app", "shiqian_song",
            "--iface", self._iface, "--ip", self._local_ip,
        ]
        env = os.environ.copy()
        env["PYTHONUNBUFFERED"] = "1"
        env["PYTHONIOENCODING"] = "utf-8"
        if os.path.isdir(VENDOR):
            cur_pp = env.get("PYTHONPATH", "")
            env["PYTHONPATH"] = VENDOR + (os.pathsep + cur_pp if cur_pp else "")

        arm_worker = None
        proc = None
        try:
            log(f"开始播放《{title}》（{dur:.1f}s，触发：{reason}）")
            proc = subprocess.Popen(
                cmd,
                cwd=HERE,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                encoding="utf-8",
                errors="replace",
                bufsize=1,
                env=env,
            )
            with self._state_lock:
                self._play_proc = proc

            for raw in proc.stdout:
                line = (raw or "").strip()
                if not line:
                    continue
                log(f"[play] {line}")
                if line.startswith("PLAYING ") and arm_worker is None:
                    play_dur = dur
                    for part in line.split():
                        if part.startswith("dur="):
                            try:
                                play_dur = float(part.split("=", 1)[1])
                            except ValueError:
                                pass
                    arm_worker = arm_dance.ArmDanceWorker(
                        self._get_lowstate,
                        duration_sec=play_dur,
                        log_fn=log,
                        get_fsm_id=self._get_fsm_id,
                    )
                    with self._state_lock:
                        self._arm_worker = arm_worker
                    arm_worker.start()

            proc.wait()
        except Exception as e:
            log(f"播放线程异常：{type(e).__name__}: {e}")
        finally:
            if arm_worker is not None:
                arm_worker.stop(timeout=5.0)
            try:
                if os.path.exists(flag_path):
                    os.remove(flag_path)
            except OSError:
                pass
            with self._state_lock:
                if self._play_gen == gen:
                    self._is_playing = False
                    self._play_proc = None
                    self._arm_worker = None
                    self._stop_flag = ""
                    self._mute_until = time.monotonic() + POST_SONG_MUTE_SEC
            self._reset_recognizer()
            log(f"《{title}》流程结束，冷却 {POST_SONG_MUTE_SEC:.1f}s 后恢复听歌监听")

    def _listen_multicast_loop(self) -> None:
        sock = None
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
            # 关键：Linux 下接收组播必须 bind("", port)，绑定单播 IP 会收不到组播包
            sock.bind(("", MCAST_PORT))
            mreq = struct.pack(
                "4s4s", socket.inet_aton(MCAST_GROUP), socket.inet_aton(self._local_ip)
            )
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
            sock.settimeout(0.5)
            log(f"已加入头部麦克风组播 {MCAST_GROUP}:{MCAST_PORT}（网卡 {self._iface} / {self._local_ip}）")

            last_partial_ts = 0.0
            in_mute_prev = False
            while not self._shutdown.is_set():
                try:
                    data, _addr = sock.recvfrom(8192)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not data:
                    continue

                now = time.monotonic()
                with self._state_lock:
                    muted = now < self._mute_until
                    playing = self._is_playing

                if muted or playing:
                    if not in_mute_prev:
                        self._reset_recognizer()
                        in_mute_prev = True
                    continue
                if in_mute_prev:
                    in_mute_prev = False
                    self._reset_recognizer()

                if pcm_rms(data) < MIN_RMS_GATE:
                    # 静音包仍喂给 Vosk 帮助断句，但不触发 partial 检查
                    with self._rec_lock:
                        if self._recognizer.AcceptWaveform(data):
                            res_text = json.loads(self._recognizer.Result()).get("text") or ""
                            if res_text:
                                self._on_recognized_text(res_text, "mic-final")
                    continue

                res_text = ""
                partial_text = ""
                with self._rec_lock:
                    if self._recognizer.AcceptWaveform(data):
                        res_text = json.loads(self._recognizer.Result()).get("text") or ""
                    elif (now - last_partial_ts) >= PARTIAL_CHECK_INTERVAL:
                        last_partial_ts = now
                        partial_text = json.loads(self._recognizer.PartialResult()).get("partial") or ""

                if res_text:
                    log(f"[mic] 识别：{res_text}")
                    self._on_recognized_text(res_text, "mic-final")
                elif partial_text:
                    self._on_recognized_text(partial_text, "mic-partial")
        except Exception as e:
            log(f"麦克风组播监听异常：{type(e).__name__}: {e}")
        finally:
            if sock is not None:
                try:
                    sock.close()
                except Exception:
                    pass

    def _install_signal_handlers(self) -> None:
        def _on_term(_signum, _frame):
            log("收到退出信号，正在停止播放与手部舞蹈...")
            self._shutdown.set()
            self.stop_playback(reason="shutdown")

        signal.signal(signal.SIGTERM, _on_term)
        signal.signal(signal.SIGINT, _on_term)

        if hasattr(signal, "SIGUSR1"):
            def _on_usr1(_signum, _frame):
                log("收到 SIGUSR1：手动触发试唱")
                threading.Thread(
                    target=self.trigger_song, args=(None, "SIGUSR1试唱"), daemon=True
                ).start()
            signal.signal(signal.SIGUSR1, _on_usr1)

        if hasattr(signal, "SIGUSR2"):
            def _on_usr2(_signum, _frame):
                log("收到 SIGUSR2：手动停止播放")
                threading.Thread(
                    target=self.stop_playback, args=("SIGUSR2停止",), daemon=True
                ).start()
            signal.signal(signal.SIGUSR2, _on_usr2)

    def run(self) -> int:
        import g1_linux_net
        import vosk_ctypes

        self._install_signal_handlers()

        def_song = self._default_song()
        log(f"时迁机载听歌跟唱守护进程启动，默认曲目：《{def_song.get('title')}》")

        log(f"正在加载离线中文 Vosk 模型：{self.model_dir}")
        vosk_ctypes.SetLogLevel(-1)
        self._model = vosk_ctypes.Model(self.model_dir)
        self._recognizer = vosk_ctypes.KaldiRecognizer(self._model, SAMPLE_RATE)
        log("离线中文 Vosk 模型加载完成")

        self._iface, self._local_ip = g1_linux_net.init_dds_linux(domain=0)
        log(f"DDS 已初始化：{self._iface} / {self._local_ip}")

        from unitree_sdk2py.core.channel import ChannelSubscriber
        from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

        def on_lowstate(msg):
            with self._lowstate_lock:
                self._lowstate_msg = msg
                self._lowstate_ts = time.monotonic()

        def on_audio_msg(msg):
            try:
                txt = extract_audio_msg_text(getattr(msg, "data", ""))
                if txt:
                    self._on_recognized_text(txt, "audio_msg")
            except Exception:
                pass

        ChannelSubscriber("rt/lowstate", LowState_).Init(on_lowstate, 10)
        ChannelSubscriber("rt/audio_msg", String_).Init(on_audio_msg, 10)
        log("已订阅 rt/lowstate 与 rt/audio_msg")

        self._ensure_voice_mode_on()

        mic_thread = threading.Thread(
            target=self._listen_multicast_loop, name="mic-mcast", daemon=True
        )
        mic_thread.start()

        log("就绪：正在持续监听机器人头部麦克风（说「我唱一首歌」或唱《阳光总在风雨后》即可触发）")
        while not self._shutdown.is_set():
            time.sleep(0.25)

        self.stop_playback(reason="exit")
        mic_thread.join(timeout=1.5)
        log("守护进程已安全退出")
        return 0


def _run_self_test_logic() -> int:
    import arm_dance

    cfg = load_songs_config()

    # 1) 触发词与停止词测试
    cases = [
        ("我唱一首歌", False, "play"),
        ("给我放首歌吧", False, "play"),
        ("阳光总在风雨后 乌云上有晴空", False, "play"),
        ("请相信 有彩虹", False, "play"),
        ("今天天气真不错", False, None),
        ("机器人往前走两步", False, None),
        ("停止唱歌", True, "stop"),
        ("别唱了", True, "stop"),
        ("我唱一首歌", True, None),  # 播放中忽略重复开播
    ]
    for text, playing, expected in cases:
        act, song, reason = match_trigger(text, cfg, is_playing=playing)
        assert act == expected, f"match_trigger({text!r}, playing={playing}) got {act!r}, expected {expected!r}"
        if expected == "play":
            assert song is not None and song.get("id") == "yangguang"

    # 2) 回声静音屏蔽测试
    d = SingalongDaemon(cfg, model_dir="")
    triggered = []
    d.trigger_song = lambda song=None, reason="": triggered.append((song, reason)) or True
    with d._state_lock:
        d._mute_until = time.monotonic() + 10.0
    d._on_recognized_text("阳光总在风雨后", "mic-final")
    assert len(triggered) == 0, "回声静音期间不应触发"
    with d._state_lock:
        d._mute_until = 0.0
        d._last_trigger_ts = 0.0
    d._on_recognized_text("我唱一首歌", "mic-final")
    assert len(triggered) == 1, "解除静音后应正常触发"

    # 3) arm_dance 安全不变量测试：腰部锁定 + 腿部零改动 + 倾角/非站立保护
    q0 = [0.05] * arm_dance.NUM_JOINTS
    q0[12] = 0.12
    q0[13] = -0.04
    q0[14] = 0.03
    for _label, steps in arm_dance.build_gesture_sequence():
        for _mv, delta, _hd, _osc in steps:
            for k in delta.keys():
                assert k in arm_dance.ARM_ONLY_JOINTS, f"动作包含非双臂关节 {k}"
            pose = arm_dance.build_pose(q0, delta)
            for j in range(12):
                assert pose[j] == q0[j], f"腿部关节 {j} 被修改"
            for j in arm_dance.WAIST_JOINTS:
                assert pose[j] == q0[j], f"腰部关节 {j} 未锁定"

    # 构造伪 lowstate 测试 preflight_standing_check
    class _Imu:
        def __init__(self, r, p, az=9.8):
            self.rpy = (math.radians(r), math.radians(p), 0.0)
            self.accelerometer = (0.0, 0.0, az)

    class _Motor:
        q = 0.0

    class _LS:
        def __init__(self, r=0.0, p=0.0, az=9.8):
            self.imu_state = _Imu(r, p, az)
            self.motor_state = [_Motor() for _ in range(arm_dance.NUM_JOINTS)]

    ok1, _w1, _m1 = arm_dance.preflight_standing_check(lambda: (_LS(2.0, 3.0), 0.05), lambda: 200)
    assert ok1, "正常站立姿态应通过预检"
    ok2, _w2, _m2 = arm_dance.preflight_standing_check(lambda: (_LS(14.0, 0.0), 0.05), lambda: 200)
    assert not ok2, "倾角 >12° 应跳过手部舞蹈"
    ok3, _w3, _m3 = arm_dance.preflight_standing_check(lambda: (_LS(1.0, 1.0), 0.05), lambda: 1)
    assert not ok3, "FSM=1(Damp) 应跳过手部舞蹈"
    ok4, _w4, _m4 = arm_dance.preflight_standing_check(lambda: (_LS(1.0, 1.0), 2.5), lambda: 200)
    assert not ok4, "lowstate 超时应跳过手部舞蹈"

    # 4) audio_msg 解析与 RMS
    assert extract_audio_msg_text('{"text":"我唱一首歌"}') == "我唱一首歌"
    assert extract_audio_msg_text("阳光总在风雨后") == "阳光总在风雨后"
    assert pcm_rms(b"\x00\x00" * 100) == 0.0

    print("SELF_TEST_LOGIC_OK", flush=True)
    return 0


def main() -> int:
    if "--self-test-logic" in sys.argv:
        return _run_self_test_logic()

    songs_cfg = load_songs_config()
    model_dir = os.environ.get("SHIQIAN_VOSK_MODEL") or os.path.join(
        HERE, "models", "vosk-model-small-cn-0.22"
    )
    daemon = SingalongDaemon(songs_cfg, model_dir=model_dir)
    return daemon.run()


if __name__ == "__main__":
    sys.exit(main())
