# -*- coding: utf-8 -*-
"""听 + 懂：语音识别（可换后端）与"一句话 → 一个动作"的意图匹配。

三种后端，现场按可用性自动降级：
  manual  运维在旁边打字/按数字（默认，最可靠，不依赖任何语音服务）
  sapi    Windows 自带 System.Speech（离线，需要系统装了中文识别器）
  whisper 本地 faster-whisper + sounddevice（识别最准，需要 pip 装两个包）

注意：G1 自己的麦克风阵列没有开放给 SDK 的 ASR 接口（AudioClient 只注册了
ASR 的 API ID 但没有实现方法），所以"听"这件事放在电脑侧做，最稳。
"""
from __future__ import annotations

import json
import os
import re
import subprocess
import tempfile
import time
from dataclasses import dataclass
from typing import Optional

# --------------------------------------------------------------------------
# 意图表：关键词 -> (动作, 回复, 小票上的标签)
# --------------------------------------------------------------------------
INTENTS = [
    {
        "id": "heart",
        "keys": ["比心", "爱心", "拍照", "合影", "照片", "来一张", "一起拍"],
        "pose": "heart",
        "reply": "好呀，比个心，看镜头——三、二、一！",
        "tag": "比心合影",
    },
    {
        "id": "direction",
        "keys": ["怎么走", "在哪", "哪里", "怎么去", "指路", "图书馆", "食堂",
                 "教学楼", "宿舍", "报告厅", "体育馆", "厕所在"],
        "pose": "point",
        "reply": "从这儿往前走，到第一个路口右转，再走两分钟就到了。",
        "tag": "问路指引",
    },
    {
        "id": "handshake",
        "keys": ["握手", "认识一下", "交个朋友", "握个手"],
        "pose": "handshake",
        "reply": "很高兴认识你，握个手！",
        "tag": "握手",
    },
    {
        "id": "praise",
        "keys": ["厉害", "好棒", "真棒", "帅", "跳舞", "表演", "再来一个", "鼓掌"],
        "pose": "clap",
        "reply": "谢谢夸奖，给你鼓个掌！",
        "tag": "鼓掌",
    },
    {
        "id": "bye",
        "keys": ["再见", "拜拜", "走了", "下次", "结束"],
        "pose": "wave",
        "reply": "再见，路上小心，欢迎下次再来！",
        "tag": "送别",
    },
    {
        "id": "victory",
        "keys": ["比耶", "耶", "摆个姿势", "拍照姿势", "来一张照片"],
        "pose": "victory",
        "reply": "看这里，比个耶！",
        "tag": "比耶",
    },
    {
        "id": "fist_bow",
        "keys": ["作揖", "抱拳", "拜年", "新年好", "久仰"],
        "pose": "fist_bow",
        "reply": "给您作个揖，欢迎光临！",
        "tag": "抱拳作揖",
    },
    {
        "id": "stretch",
        "keys": ["伸懒腰", "伸展", "累不累", "活动一下"],
        "pose": "stretch",
        "reply": "站久了，伸个懒腰——啊，舒服多了。",
        "tag": "伸展",
    },
    {
        "id": "dance",
        "keys": ["跳舞", "跳个舞", "来一段", "蹦一个", "舞"],
        "pose": "dance",
        "reply": "那我扭两下，别笑我。",
        "tag": "摇摆舞",
    },
    {
        "id": "present",
        "keys": ["带路", "请这边", "引导", "带我过去", "怎么进去"],
        "pose": "present",
        "reply": "这边请，我带你过去。",
        "tag": "引导",
    },
    {
        "id": "greet",
        "keys": ["你好", "您好", "hi", "hello", "嗨", "欢迎", "在吗"],
        "pose": "wave",
        "reply": "你好呀！我是时迁，今天的校园接待员，需要我带路或者合影吗？",
        "tag": "打招呼",
    },
]

DEFAULT_INTENT = {
    "id": "welcome",
    "keys": [],
    "pose": "welcome",
    "reply": "欢迎来到校园开放日，有什么可以帮你的？",
    "tag": "接待",
}


def _hit(key: str, text: str) -> int:
    """命中打分：完全包含=2，按顺序出现（允许"比个心"这种夹字）=1，否则 0。"""
    k = key.lower()
    if not k:
        return 0
    if k in text:
        return 2
    if len(k) < 2 or k.isascii():
        return 0
    it = iter(text)
    return 1 if all(ch in it for ch in k) else 0


def match(text: str) -> dict:
    """按关键词命中；一个都不中就返回默认欢迎。"""
    t = (text or "").strip().lower()
    if not t:
        return dict(DEFAULT_INTENT)
    best, best_score = None, 0.0
    for it in INTENTS:
        score = sum(_hit(k, t) for k in it["keys"])
        if score > best_score:
            best, best_score = it, score
    return dict(best or DEFAULT_INTENT)


# --------------------------------------------------------------------------
# 语音识别
# --------------------------------------------------------------------------
_SAPI_PS = r"""
Add-Type -AssemblyName System.Speech
try {
  $ci = [System.Globalization.CultureInfo]::GetCultureInfo('zh-CN')
  $r = New-Object System.Speech.Recognition.SpeechRecognitionEngine($ci)
  $r.SetInputToDefaultAudioDevice()
  $r.LoadGrammar((New-Object System.Speech.Recognition.DictationGrammar))
  $r.InitialSilenceTimeout = [TimeSpan]::FromSeconds(3)
  $r.BabbleTimeout = [TimeSpan]::FromSeconds(2)
  $res = $r.Recognize([TimeSpan]::FromSeconds(8))
  if ($res) { Write-Output ("TEXT:" + $res.Text) } else { Write-Output "EMPTY" }
} catch {
  Write-Output ("ERR:" + $_.Exception.Message)
}
"""


class Listener:
    """统一入口：listen() 返回识别到的文本（可能为空）。"""

    def __init__(self, backend: str = "auto", lang: str = "zh-CN", log=print,
                 script: Optional[list] = None):
        self.log = log
        self.script = list(script or [])
        self.backend = self._pick(backend)

    def _pick(self, backend: str) -> str:
        if backend and backend != "auto":
            return backend
        try:
            import faster_whisper  # noqa: F401
            import sounddevice    # noqa: F401
            return "whisper"
        except Exception:  # noqa: BLE001
            return "manual"

    def listen(self, prompt: str = "（请说话，或直接输入文字）") -> str:
        if self.backend == "script":
            if not self.script:
                self.log("（台词用完了，流程结束）")
                return "q"
            line = self.script.pop(0)
            self.log(f"🎤 台词：{line}")
            return line
        if self.backend == "manual":
            return self._manual(prompt)
        if self.backend == "sapi":
            return self._sapi()
        if self.backend == "whisper":
            return self._whisper()
        return self._manual(prompt)

    # ---------------------------------------------------------- 后端实现
    def _manual(self, prompt: str) -> str:
        try:
            return input(f"\n{prompt}\n> ").strip()
        except (EOFError, KeyboardInterrupt):
            return ""

    def _sapi(self) -> str:
        self.log("🎤 听 8 秒…（说完会自动结束）")
        try:
            r = subprocess.run(
                ["powershell", "-NoProfile", "-Command", _SAPI_PS],
                capture_output=True, text=True, encoding="utf-8", errors="replace",
                timeout=20,
            )
            out = (r.stdout or "").strip().splitlines()
            line = out[-1] if out else ""
        except Exception as e:  # noqa: BLE001
            self.log(f"System.Speech 不可用（{e}），改用打字")
            return self._manual("（语音不可用）")
        if line.startswith("TEXT:"):
            text = line[5:].strip()
            self.log(f"🎤 听到：{text}")
            return text
        if line.startswith("ERR:"):
            self.log(f"System.Speech 报错：{line[4:]}（系统可能没装中文识别器）")
            return self._manual("（语音不可用）")
        self.log("🎤 没听到内容")
        return ""

    def _whisper(self) -> str:
        try:
            import numpy as np
            import sounddevice as sd
            from faster_whisper import WhisperModel
        except Exception as e:  # noqa: BLE001
            self.log(f"whisper 依赖不全（{e}）：pip install faster-whisper sounddevice")
            return self._manual("（语音不可用）")
        sr, secs = 16000, 6
        self.log(f"🎤 录 {secs} 秒…")
        audio = sd.rec(int(secs * sr), samplerate=sr, channels=1, dtype="float32")
        sd.wait()
        audio = np.squeeze(audio)
        peak = float(np.abs(audio).max()) if audio.size else 0.0
        if peak < 0.01:
            self.log("🎤 音量太小（麦克风没选对？）")
            return ""
        model = getattr(self, "_wm", None)
        if model is None:
            model = WhisperModel("small", device="cpu", compute_type="int8")
            self._wm = model
        segs, _ = model.transcribe(audio, language="zh", vad_filter=True)
        text = "".join(s.text for s in segs).strip()
        self.log(f"🎤 听到：{text}")
        return text


# --------------------------------------------------------------------------
# 小票内容
# --------------------------------------------------------------------------
@dataclass
class Receipt:
    title: str
    lines: list
    footer: str

    def as_text(self) -> str:
        return "\n".join([self.title] + self.lines + ["", self.footer])


def make_receipt(school: str, tag: str, said: str, blessing: str = "学业顺利，前程似锦") -> Receipt:
    now = time.localtime()
    return Receipt(
        title=f"【{school} · 校园开放日】",
        lines=[
            f"时间：{time.strftime('%Y-%m-%d %H:%M', now)}",
            f"互动：{tag}",
            f"你说：{said[:18] or '（未识别）'}",
            f"寄语：{blessing}",
            "",
            "接待员：Unitree G1「时迁」",
        ],
        footer="—— 很高兴遇见你 ——",
    )
