# -*- coding: utf-8 -*-
"""全局语音播报总开关（默认完全静音）

安全与产品红线（Plan Section 2.4）
-----------------------------------
- 系统启动默认 `voice_enabled = False`（零语音输出）。
- 所有 TTS / AudioClient 播报入口必须经由本模块集中拦截：
  - `voice_enabled == False` 时：严禁下发任何音频/TTS 请求，仅记日志并统计 `n_suppressed`；
  - 仅当操作员在控制台明确打开【语音开关】后，才放行至底层播报函数。
"""
from __future__ import annotations

import threading
import time
from collections import deque
from typing import Callable, Optional, Tuple


class VoiceGate:
    """全局语音总闸门（默认静音）。"""

    def __init__(self, enabled: bool = False):
        self._lock = threading.RLock()
        self._enabled = bool(enabled)
        self.n_sent = 0
        self.n_suppressed = 0
        self.last_event = None
        self.history = deque(maxlen=100)

    def is_enabled(self) -> bool:
        with self._lock:
            return self._enabled

    def set_enabled(self, enabled: bool) -> bool:
        with self._lock:
            self._enabled = bool(enabled)
            ev = {
                "t": round(time.time(), 3),
                "action": "toggle",
                "enabled": self._enabled,
            }
            self.last_event = ev
            self.history.append(ev)
            return self._enabled

    def dispatch(
        self,
        text: str,
        sender_fn: Optional[Callable[[str], object]] = None,
        source: str = "tts",
    ) -> Tuple[bool, str]:
        """集中语音拦截入口。返回 `(actually_sent, msg)`。"""
        txt = str(text or "").strip()
        if not txt:
            return False, "空文本跳过"
        with self._lock:
            enabled = self._enabled
        if not enabled:
            with self._lock:
                self.n_suppressed += 1
                ev = {
                    "t": round(time.time(), 3),
                    "action": "suppressed",
                    "source": source,
                    "text": txt[:120],
                }
                self.last_event = ev
                self.history.append(ev)
            return False, f"语音开关已静音（默认），已拦截：{txt[:40]}"

        if sender_fn is None:
            with self._lock:
                self.n_sent += 1
                ev = {
                    "t": round(time.time(), 3),
                    "action": "sent_noop",
                    "source": source,
                    "text": txt[:120],
                }
                self.last_event = ev
                self.history.append(ev)
            return True, f"语音已放行（无后端回调）：{txt[:40]}"

        try:
            sender_fn(txt)
            with self._lock:
                self.n_sent += 1
                ev = {
                    "t": round(time.time(), 3),
                    "action": "sent",
                    "source": source,
                    "text": txt[:120],
                }
                self.last_event = ev
                self.history.append(ev)
            return True, f"语音已播报：{txt[:40]}"
        except Exception as e:  # noqa: BLE001
            with self._lock:
                ev = {
                    "t": round(time.time(), 3),
                    "action": "error",
                    "source": source,
                    "text": txt[:120],
                    "err": f"{type(e).__name__}: {e}",
                }
                self.last_event = ev
                self.history.append(ev)
            return False, f"语音发送失败：{type(e).__name__}: {e}"

    def status(self) -> dict:
        with self._lock:
            return {
                "voice_enabled": self._enabled,
                "n_sent": self.n_sent,
                "n_suppressed": self.n_suppressed,
                "last_event": dict(self.last_event) if isinstance(self.last_event, dict) else None,
            }


_GLOBAL_VOICE_GATE = VoiceGate(enabled=False)


def get_voice_gate() -> VoiceGate:
    return _GLOBAL_VOICE_GATE
