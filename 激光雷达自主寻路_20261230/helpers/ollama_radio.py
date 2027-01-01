# -*- coding: utf-8 -*-
"""ollama 上线检查（给 .bat 调用的纯 ASCII 入口）

为什么单独一个文件
------------------
`.bat` 必须纯 ASCII（见 memory 里的编码铁律），
而这里要打印中文提示。所以中文交给 Python 印，.bat 只负责调用。

做了什么
--------
1. 看 ollama 在不在
2. 在 → 检查已加载模型是否真的在显存里（size_vram > 0）
      发现落在 CPU 上就**卸载并报错**，绝不假装正常
3. 不在 → 用强制 GPU 环境拉起来
4. 都不行 → 打印清楚的补救提示，然后返回 0
   （★ 返回 0 而不是 1：模型起不来不该阻止接待软件启动，
     没有大模型时小票会走"原话截断"兜底，流程仍然能演示）

用法
----
    python helpers/ollama_radio.py
"""
from __future__ import annotations

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def main():
    try:
        from helpers import ollama_ctl
    except Exception as e:  # noqa: BLE001
        print(f"  ! ollama_ctl 载入失败：{type(e).__name__}: {e}")
        return 0

    # 修复 backend 布局（幂等，每次启动都检查）
    changed, msgs = ollama_ctl.repair_backends()
    if msgs:
        print("  * 修复 ollama backend 布局：" + "；".join(msgs))

    # ★ ensure() 会自动判断要不要重启：
    #   文件修好了但旧进程 CUDA 还不通 → 重启；都正常 → 不动它。
    st = ollama_ctl.status()
    if not st["up"]:
        print("  - ollama 没在跑，尝试以 GPU 模式启动 ...")
    ok, msg = ollama_ctl.ensure(warm=False)
    print(f"  {'+' if ok else '!'} {msg}")
    if not ok:
        print("    大模型不可用：小票会退化成「原话截断」，接待流程照常。")
        return 0

    st = ollama_ctl.status()
    if not st["models"]:
        print("  ! ollama 在跑但没有任何模型")
        print("    先执行：ollama pull qwen3.5:9b    （或任意小模型）")
        print("    没有模型时小票走「原话截断」兜底。")
        return 0

    # 启动时**主动预热**：接待现场第一次说话时不该等 10 秒。
    # 预热同时把"真在 GPU"验一遍。
    print("  - 预热模型（首次要把权重搬进显存，约 10 s）...")
    wok, wmsg = ollama_ctl.warmup()
    print(f"  {'+' if wok else '!'} {wmsg}")
    if not wok:
        print("    预热没成功，但接待流程照常（小票走原话截断）。")
    return 0


if __name__ == "__main__":
    sys.exit(main())