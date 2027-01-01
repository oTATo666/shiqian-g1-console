# -*- coding: utf-8 -*-
"""纯标准库 ctypes Vosk 绑定（零 cffi 依赖，兼容 Linux aarch64 libvosk.so 与 Windows libvosk.dll）。"""
from __future__ import annotations

import ctypes
import os
import sys

_LIB = None


def _default_lib_candidates() -> list[str]:
    here = os.path.dirname(os.path.abspath(__file__))
    if sys.platform == "win32":
        return [
            os.path.join(here, "lib", "libvosk.dll"),
            os.path.join(here, "libvosk.dll"),
        ]
    return [
        os.path.join(here, "lib", "libvosk.so"),
        os.path.join(here, "libvosk.so"),
        "/usr/local/lib/libvosk.so",
        "/usr/lib/libvosk.so",
    ]


def load_libvosk(lib_path: str | None = None):
    global _LIB
    if _LIB is not None and not lib_path:
        return _LIB

    candidates = [lib_path] if lib_path else _default_lib_candidates()
    chosen = ""
    for p in candidates:
        if p and os.path.isfile(p):
            chosen = os.path.abspath(p)
            break
    if not chosen:
        raise FileNotFoundError(f"未找到 Vosk 动态库，已查找：{candidates}")

    if sys.platform == "win32":
        dll_dir = os.path.dirname(chosen)
        os.environ["PATH"] = dll_dir + os.pathsep + os.environ.get("PATH", "")
        if hasattr(os, "add_dll_directory"):
            os.add_dll_directory(dll_dir)

    lib = ctypes.CDLL(chosen)

    # 显式声明全部 64 位指针参数与返回类型，防止 aarch64 / x86_64 截断崩溃
    lib.vosk_set_log_level.argtypes = [ctypes.c_int]
    lib.vosk_set_log_level.restype = None

    lib.vosk_model_new.argtypes = [ctypes.c_char_p]
    lib.vosk_model_new.restype = ctypes.c_void_p

    lib.vosk_model_free.argtypes = [ctypes.c_void_p]
    lib.vosk_model_free.restype = None

    lib.vosk_recognizer_new.argtypes = [ctypes.c_void_p, ctypes.c_float]
    lib.vosk_recognizer_new.restype = ctypes.c_void_p

    lib.vosk_recognizer_free.argtypes = [ctypes.c_void_p]
    lib.vosk_recognizer_free.restype = None

    lib.vosk_recognizer_accept_waveform.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
    lib.vosk_recognizer_accept_waveform.restype = ctypes.c_int

    lib.vosk_recognizer_result.argtypes = [ctypes.c_void_p]
    lib.vosk_recognizer_result.restype = ctypes.c_char_p

    lib.vosk_recognizer_partial_result.argtypes = [ctypes.c_void_p]
    lib.vosk_recognizer_partial_result.restype = ctypes.c_char_p

    lib.vosk_recognizer_final_result.argtypes = [ctypes.c_void_p]
    lib.vosk_recognizer_final_result.restype = ctypes.c_char_p

    lib.vosk_recognizer_reset.argtypes = [ctypes.c_void_p]
    lib.vosk_recognizer_reset.restype = None

    if not lib_path:
        _LIB = lib
    return lib


def SetLogLevel(level: int, lib_path: str | None = None) -> None:
    load_libvosk(lib_path).vosk_set_log_level(int(level))


class Model:
    def __init__(self, model_path: str, lib_path: str | None = None):
        self._lib = load_libvosk(lib_path)
        self._handle = None
        if not model_path or not os.path.isdir(model_path):
            raise FileNotFoundError(f"Vosk 模型目录不存在：{model_path}")
        enc = os.path.abspath(model_path).encode("utf-8")
        handle = self._lib.vosk_model_new(enc)
        if not handle:
            raise RuntimeError(f"加载 Vosk 模型失败：{model_path}")
        self._handle = handle

    def close(self) -> None:
        if getattr(self, "_handle", None):
            try:
                self._lib.vosk_model_free(self._handle)
            except Exception:
                pass
            self._handle = None

    def __del__(self):
        self.close()


class KaldiRecognizer:
    def __init__(self, model: Model, sample_rate: float = 16000.0):
        self._lib = model._lib
        self._model = model
        self._handle = None
        handle = self._lib.vosk_recognizer_new(model._handle, float(sample_rate))
        if not handle:
            raise RuntimeError("创建 Vosk KaldiRecognizer 失败")
        self._handle = handle

    def AcceptWaveform(self, data: bytes) -> bool:
        if not data:
            return False
        res = self._lib.vosk_recognizer_accept_waveform(self._handle, data, len(data))
        if res < 0:
            raise RuntimeError("Vosk AcceptWaveform 失败")
        return bool(res)

    def Result(self) -> str:
        raw = self._lib.vosk_recognizer_result(self._handle)
        return raw.decode("utf-8", errors="replace") if raw else '{"text":""}'

    def PartialResult(self) -> str:
        raw = self._lib.vosk_recognizer_partial_result(self._handle)
        return raw.decode("utf-8", errors="replace") if raw else '{"partial":""}'

    def FinalResult(self) -> str:
        raw = self._lib.vosk_recognizer_final_result(self._handle)
        return raw.decode("utf-8", errors="replace") if raw else '{"text":""}'

    def Reset(self) -> None:
        if self._handle:
            self._lib.vosk_recognizer_reset(self._handle)

    def close(self) -> None:
        if getattr(self, "_handle", None):
            try:
                self._lib.vosk_recognizer_free(self._handle)
            except Exception:
                pass
            self._handle = None

    def __del__(self):
        self.close()
