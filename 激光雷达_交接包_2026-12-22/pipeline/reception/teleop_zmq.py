# -*- coding: utf-8 -*-
"""L3 参考流：把我们重定向出来的 36 维姿势，按 GRIT/wbc_fsm 的 ZMQ 协议喂给机载 WBC。

为什么要这一层：
    L2 是"我们发速度，固件迈步"；L3 是"我们发**整身参考姿势**，机载策略去跟踪"。
    机载 C++ 端（GRIT_Deploy_Onboard_G1）并不直接读文件，它用 **pull 模式** 向工作站要帧：
        机器人 → 请求 → 工作站回一帧 qpos → 策略用它当参考
    所以我们只要在电脑上起一个同协议的 ZMQ 服务，就能用**任何**动作源驱动它：
    录好的动作、SlimeVR 实时重定向、PICO 遥操……机器人那头不用改。

协议（从 GRIT 的 sim2real/teleop/serve_xrobot_teleop.py 读出来的）：
    PULL  bind 28701  收机器人的请求 JSON，例如 {"start": true}
    PUSH  bind 28702  回一帧：multipart [header_json, qpos float32]
                      header = {"start": bool, "num_frames": 1, "qpos_size": 36}
    PUSH  bind 28703  控制帧（手柄按键），固定频率，可不用

    qpos 36 维 = 根位置 xyz(3) + 根四元数(4) + 29 关节角(rad)
    ⚠ 四元数顺序 GRIT 侧用的是 wxyz；主控台/MocapLive 的 CSV 是 xyzw。
       差一个顺序就是"机器人整体歪 90°"，所以这里做成 --quat-order 参数，
       第一次联调务必两个都试一下（歪了就换）。

用法：
    # 1) 先用录制动作验证协议通不通（不需要机器人动）
    python -m pipeline.reception teleop --source replay:xxx.csv --quat-order xyzw

    # 2) 之后再接实时：把 MocapLive 的最新帧推进来（push_latest）
"""
from __future__ import annotations

import argparse
import json
import threading
import time
from collections import deque
from typing import Optional

import numpy as np

REQ_PORT = 28701
REP_PORT = 28702
CTRL_PORT = 28703
QPOS_SIZE = 36


class FrameRing:
    """最新的 N 帧（带接收时间戳），按时间插值取"那一刻"的姿势。

    机载端是 pull 模式：它问一次，我们回"请求到达前 lookback_ms 那一帧"，
    这样即使网络抖动，策略看到的参考也是连续的，不会一顿一顿。
    """

    def __init__(self, window_s: float = 2.0):
        self.window_ns = int(window_s * 1e9)
        self._buf: deque = deque()
        self._lock = threading.Lock()

    def push(self, qpos: np.ndarray, recv_ns: Optional[int] = None) -> None:
        q = np.ascontiguousarray(np.asarray(qpos, dtype=np.float32).reshape(-1))
        if q.size != QPOS_SIZE:
            raise ValueError(f"qpos 必须是 {QPOS_SIZE} 维，收到 {q.size}")
        t = int(recv_ns if recv_ns is not None else time.monotonic_ns())
        with self._lock:
            self._buf.append((t, q))
            while self._buf and (t - self._buf[0][0]) > self.window_ns:
                self._buf.popleft()

    def latest(self) -> Optional[np.ndarray]:
        with self._lock:
            return None if not self._buf else self._buf[-1][1].copy()

    def sample(self, target_ns: int) -> tuple:
        """返回 (qpos, used_fallback)。target 太旧就用最旧帧，太新就用最新帧。"""
        with self._lock:
            buf = list(self._buf)
        if not buf:
            return None, True
        if target_ns <= buf[0][0]:
            return buf[0][1].copy(), True
        if target_ns >= buf[-1][0]:
            return buf[-1][1].copy(), False
        for i in range(len(buf) - 1):
            t0, q0 = buf[i]
            t1, q1 = buf[i + 1]
            if t0 <= target_ns <= t1:
                a = 0.0 if t1 == t0 else (target_ns - t0) / (t1 - t0)
                return ((1 - a) * q0 + a * q1).astype(np.float32), False
        return buf[-1][1].copy(), False


def load_csv_36(path: str) -> tuple:
    """读 36 列 CSV（无表头或带表头都行），返回 (N,36) 与 fps。"""
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        first = f.readline()
    skip = 1 if any(c.isalpha() for c in first) else 0
    data = np.loadtxt(path, delimiter=",", skiprows=skip)
    if data.ndim == 1:
        data = data[None, :]
    if data.shape[1] != QPOS_SIZE:
        raise ValueError(f"需要 {QPOS_SIZE} 列（root 7 + 29 关节），这个文件是 {data.shape[1]} 列")
    return data.astype(np.float32), 50.0


class TeleopServer:
    def __init__(self, ring: FrameRing, quat_order: str = "wxyz",
                 lookback_ms: float = 0.0, log=print):
        self.ring = ring
        self.quat_order = quat_order
        self.lookback_ns = int(lookback_ms * 1e6)
        self.log = log
        self.start_flag = False
        self.stats = {"req": 0, "rep": 0, "drop": 0, "fallback": 0}
        self._stop = False

    def _fix_quat(self, q: np.ndarray) -> np.ndarray:
        if self.quat_order != "xyzw":
            return q
        out = q.copy()
        out[3], out[4], out[5], out[6] = q[6], q[3], q[4], q[5]   # xyzw -> wxyz
        return out

    def serve_forever(self) -> None:
        import zmq
        ctx = zmq.Context.instance()
        req = ctx.socket(zmq.PULL)
        req.setsockopt(zmq.LINGER, 0)
        req.setsockopt(zmq.RCVHWM, 500)
        req.bind(f"tcp://*:{REQ_PORT}")

        rep = ctx.socket(zmq.PUSH)
        rep.setsockopt(zmq.LINGER, 0)
        rep.setsockopt(zmq.SNDHWM, 500)
        rep.bind(f"tcp://*:{REP_PORT}")

        ctrl = ctx.socket(zmq.PUSH)
        ctrl.setsockopt(zmq.LINGER, 0)
        ctrl.setsockopt(zmq.SNDHWM, 500)
        ctrl.bind(f"tcp://*:{CTRL_PORT}")

        self.log(f"ZMQ 服务已起：req={REQ_PORT} rep={REP_PORT} ctrl={CTRL_PORT}  "
                 f"quat={self.quat_order} lookback={self.lookback_ns/1e6:.1f}ms")
        poller = zmq.Poller()
        poller.register(req, zmq.POLLIN)
        last_stats = time.time()

        while not self._stop:
            events = dict(poller.poll(timeout=100))
            if req in events:
                try:
                    payload = json.loads(req.recv_string(flags=zmq.NOBLOCK))
                except zmq.Again:
                    payload = {}
                except Exception:  # noqa: BLE001
                    payload = {}
                if isinstance(payload, dict) and payload.get("start"):
                    self.start_flag = True
                self.stats["req"] += 1

                now = time.monotonic_ns()
                qpos, fallback = self.ring.sample(now - self.lookback_ns)
                if qpos is None:
                    self.stats["drop"] += 1
                    continue
                self.stats["fallback"] += int(fallback)
                qpos = self._fix_quat(qpos).reshape(1, QPOS_SIZE)
                header = json.dumps({
                    "start": bool(self.start_flag),
                    "num_frames": 1,
                    "qpos_size": QPOS_SIZE,
                }).encode("utf-8")
                try:
                    rep.send_multipart([header, qpos], flags=zmq.NOBLOCK, copy=False)
                    self.stats["rep"] += 1
                except zmq.Again:
                    self.stats["drop"] += 1
                except Exception as e:  # noqa: BLE001
                    self.log(f"回包失败：{e}")

            if time.time() - last_stats > 2.0:
                last_stats = time.time()
                s = self.stats
                self.log(f"[stats] req={s['req']} rep={s['rep']} drop={s['drop']} "
                         f"fallback={s['fallback']}")

        for s in (req, rep, ctrl):
            s.close(0)

    def stop(self) -> None:
        self._stop = True


def _replay_worker(ring: FrameRing, path: str, fps: float, loop: bool = True) -> None:
    data, _ = load_csv_36(path)
    n = len(data)
    i = 0
    period = 1.0 / (fps or 50.0)
    while True:
        ring.push(data[i])
        i += 1
        if i >= n:
            if not loop:
                i = n - 1
            else:
                i = 0
        time.sleep(period)


def _record_worker(ring: FrameRing, rec, fps: float, stop: threading.Event) -> None:
    """按固定频率采样"当前服务出去的那一帧"，保证录下来和机器人看到的一致。"""
    period = 1.0 / fps
    last = None
    while not stop.is_set():
        q = ring.latest()
        if q is not None and (last is None or not np.array_equal(q, last)):
            rec.add(q)
            last = q
        time.sleep(period)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="把 36 维参考姿势按 GRIT 协议喂给机载 WBC")
    ap.add_argument("--source", default="replay:",
                    help="replay:<csv36> 或 idle（只发静止姿势，验证协议）")
    ap.add_argument("--fps", type=float, default=50.0)
    ap.add_argument("--quat-order", default="wxyz", choices=["wxyz", "xyzw"],
                    help="CSV 里四元数的顺序；机器人整体歪 90° 就换另一个")
    ap.add_argument("--lookback-ms", type=float, default=0.0)
    ap.add_argument("--record", default="", help="边化身边录，给个名字（如 欢迎_01）")
    ap.add_argument("--record-dir", default="", help="录像目录（默认 output/teleop）")
    ap.add_argument("--to-console", action="store_true",
                    help="录完自动把 .g1motion 复制进主控台动作库")
    a = ap.parse_args(argv)

    ring = FrameRing()
    if a.source == "idle":
        ring.push(np.zeros(QPOS_SIZE, dtype=np.float32))
        print("idle：只发全零姿势，用来验证端口/协议是否通", flush=True)
    else:
        path = a.source.split(":", 1)[-1]
        if not path:
            print("要指定文件：--source replay:xxx.csv")
            return 2
        threading.Thread(target=_replay_worker, args=(ring, path, a.fps, True),
                         daemon=True).start()
        print(f"replay：{path} @ {a.fps:.0f} Hz（循环）", flush=True)

    srv = TeleopServer(ring, quat_order=a.quat_order, lookback_ms=a.lookback_ms,
                       log=lambda s: print(s, flush=True))

    rec = None
    rec_stop = threading.Event()
    if a.record:
        from .record import OUT_DIR, Recorder

        rec = Recorder(name=a.record, fps=a.fps,
                       out_dir=a.record_dir or OUT_DIR,
                       source=f"teleop:{a.source}", quat_order=a.quat_order)
        rec.start(a.record)
        threading.Thread(target=_record_worker, args=(ring, rec, a.fps, rec_stop),
                         daemon=True).start()
        print(f"● 录制中：{a.record}（{a.fps:.0f} Hz）", flush=True)

    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        srv.stop()
        print("\n已停止", flush=True)
    finally:
        if rec is not None:
            rec_stop.set()
            res = rec.stop()
            if res.get("ok"):
                print(f"✅ 录像已存：{res['csv']}", flush=True)
                if res.get("g1motion"):
                    print(f"   动作模组：{res['g1motion']}", flush=True)
                if a.to_console:
                    from .record import copy_to_console
                    done = copy_to_console([res.get("g1motion", "")])
                    if done:
                        for p in done:
                            print(f"   已复制进主控台动作库：{p}", flush=True)
                    else:
                        print("   ⚠ 没找到主控台 motions 目录，手动复制即可", flush=True)
            else:
                print(f"⚠ 没存：{res.get('msg')}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
