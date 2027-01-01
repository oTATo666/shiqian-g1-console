# -*- coding: utf-8 -*-
"""起点：从 .bat 拉一个桥进程（中文路径只在 Python 里，避开 cmd 编码问题）

为什么要有这个小脚本
--------------------
.bat 必须保持纯 ASCII，否则 cmd.exe 用 GBK 解析 UTF-8 中文会把
"echo" 拆成 "cho"、把行从中间截断，报一屏 "不是内部或外部命令"。
但桥的目录名是中文（"时迁主控台_1.1.0_便携版\\shiqian_v9"）。

所以：`.bat` 只调用 `helpers\\start_bridge.py sensor`（纯 ASCII 路径），
中文目录拼接和进程启动都在 Python 里做。Python 处理 Unicode 路径没问题。

用法
----
    python helpers/start_bridge.py sensor     # 5011
    python helpers/start_bridge.py vision     # 5013
    python helpers/start_bridge.py motion     # 5012
"""
from __future__ import annotations

import os
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BRIDGE_DIR = os.path.join(ROOT, "时迁主控台_1.1.0_便携版", "shiqian_v9")

# name -> (脚本, 端口, 健康检查路径)
SPEC = {
    "sensor": ("sensor_bridge.py", 5011, "/state"),
    "vision": ("vision_bridge.py", 5013, "/state"),
    "motion": ("motion_bridge.py", 5012, "/health"),
}

# ★★ 这是「每次运行都弹一堆黑框」的真因（2026-12-11 修）
#
# 原来用的是 DETACHED_PROCESS(0x8) | CREATE_NEW_PROCESS_GROUP(0x200)。
# DETACHED_PROCESS 的语义是"**不要**继承父控制台"，子进程自己去申请——
# 结果就是每个桥都弹一个可见的 cmd 窗口，前台还抢焦点，打字被打断。
#
# 正确做法是 CREATE_NO_WINDOW(0x08000000)：
#   给它一个不显示的控制台，既继承不到父窗口，也不会弹出新窗口。
#   再配 CREATE_NEW_PROCESS_GROUP，父进程退出时不会把子进程一起带走。
#
# ★ 两者不能同时用：DETACHED_PROCESS 和 CREATE_NO_WINDOW 是互斥的，
#   同时传会以 DETACHED 优先，窗口照样出现。
CREATE_NO_WINDOW = 0x08000000
CREATE_NEW_PROCESS_GROUP = 0x00000200
HIDDEN = CREATE_NO_WINDOW | CREATE_NEW_PROCESS_GROUP

# 兼容旧名
DETACHED = HIDDEN


def alive(port, path, timeout=1.5):
    import urllib.request
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}{path}", timeout=timeout):
            return True
    except Exception:  # noqa: BLE001
        return False


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in SPEC:
        print(f"用法: python {sys.argv[0]} {{{'|'.join(SPEC)}}}")
        return 2
    name = sys.argv[1]
    script, port, hpath = SPEC[name]

    if alive(port, hpath):
        print(f"[{name}] 已在运行（{port}），跳过")
        return 0

    if not os.path.isdir(BRIDGE_DIR):
        print(f"[{name}] ✗ 桥目录不存在：{BRIDGE_DIR}")
        return 1
    path = os.path.join(BRIDGE_DIR, script)
    if not os.path.exists(path):
        print(f"[{name}] ✗ 脚本不存在：{path}")
        return 1

    os.makedirs(os.path.join(ROOT, "output"), exist_ok=True)
    logfile = os.path.join(ROOT, "output", f"{name}_bridge.log")
    f = open(logfile, "ab", buffering=0)
    args = [sys.executable, "-u", script]
    if name == "sensor":
        args += ["--port", str(port)]
    # ★★ 2026-12-28：sensor_bridge 不再开雷达 worker。
    #   MID-360 UDP 56301 由 lidar_nav 直连独占（避障/建图都要实时帧）；
    #   sensor_bridge 的 /lidar/* 一旦也去订阅广播就会抢口 → 两边都收不到。
    #   语音(TTS/麦克风/音量)、本体状态(/state)、IMU、电量 仍全部保留。
    #   要恢复旧行为：环境变量 SHIQIAN_LIDAR_ENABLE=1。
    env = dict(os.environ)
    if name == "sensor":
        env.setdefault("SHIQIAN_LIDAR_ENABLE", "0")

    try:
        p = subprocess.Popen(args, cwd=BRIDGE_DIR, stdout=f,
                             stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                             creationflags=HIDDEN, close_fds=True, env=env)
    except Exception as e:  # noqa: BLE001
        print(f"[{name}] ✗ 启动失败：{type(e).__name__}: {e}")
        return 1

    print(f"[{name}] 已启动 pid={p.pid}  日志 {logfile}")
    # 等它真的起来，起来就返回
    for _ in range(30):
        time.sleep(0.5)
        if alive(port, hpath):
            print(f"[{name}] ✓ 就绪 {port}{hpath}")
            return 0
        if p.poll() is not None:
            print(f"[{name}] ✗ 进程已退出 rc={p.returncode}，看日志 {logfile}")
            return 1
    print(f"[{name}] · 15 秒内未就绪，继续等（进程还活着 pid={p.pid}）")
    return 0


if __name__ == "__main__":
    sys.exit(main())