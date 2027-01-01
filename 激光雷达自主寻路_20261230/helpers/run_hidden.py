# -*- coding: utf-8 -*-
"""静默启动器：把接待主程序拉起来，但**不留可见控制台**。

为什么要这个文件
----------------
`.bat` 双击后必然有一个 cmd 窗口。主程序跑在前台，那个窗口就一直占着，
而且只在程序退出后才消失 —— 用户实际体验是"屏幕上永远挂着一个黑框"。

更烦的是桥的子进程：原来用了 `DETACHED_PROCESS`，它的语义是
"子进程自己去申请一个控制台"，于是每起一个桥就**闪光一个黑框**，
还会抢走输入焦点，正在打字就被打断。

这里做两件事：
1. 用 `CREATE_NO_WINDOW` 起主程序（有控制台但不显示）。
   注意**不能**用 `DETACHED_PROCESS`，两者互斥，DETACHED 优先时窗口照样出现。
2. 立刻返回，让 `.bat` 自己退出 —— 这样屏幕上不留任何窗口。
   `.bat` 里配合 `-Wait:$false`（其实 Python 侧不等待就等价于不等待）。

用法
----
    python helpers/run_hidden.py reception_app.py --port 5020

设计取舍
--------
· 不重定向 stdout 到 DEVNULL —— 出问题时**必须有日志**。
  日志统一落到 `output/app.log`，出问题看那里。
· 不在这里做"是否已运行"的检查：主程序自己 bind 失败会退出，
  重复启动会在日志里留一条"端口被占用"，比悄悄杀掉旧进程安全。
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import time
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CREATE_NO_WINDOW = 0x08000000
CREATE_NEW_PROCESS_GROUP = 0x00000200


def main():
    if len(sys.argv) < 2:
        print("用法: python helpers/run_hidden.py <script> [args...]")
        return 2

    script = sys.argv[1]
    args = sys.argv[2:]
    path = script if os.path.isabs(script) else os.path.join(ROOT, script)
    if not os.path.exists(path):
        print(f"✗ 找不到脚本：{path}")
        return 1

    # 端口从参数里捞（--port 5020），只用于启动后的就绪探测
    port = 5020
    if "--port" in args:
        try:
            port = int(args[args.index("--port") + 1])
        except Exception:  # noqa: BLE001
            pass

    logdir = os.path.join(ROOT, "output")
    os.makedirs(logdir, exist_ok=True)
    logfile = os.path.join(logdir, "app.log")
    f = open(logfile, "ab", buffering=0)

    env = dict(os.environ)
    env["PYTHONIOENCODING"] = "utf-8"
    env["PYTHONUTF8"] = "1"

    cmd = [sys.executable, "-u", path] + args
    try:
        p = subprocess.Popen(
            cmd, cwd=ROOT, env=env,
            stdout=f, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
            creationflags=CREATE_NO_WINDOW | CREATE_NEW_PROCESS_GROUP,
            close_fds=True)
    except Exception as e:  # noqa: BLE001
        print(f"✗ 启动失败：{type(e).__name__}: {e}")
        return 1

    # 等它真的能响应，再让 .bat 退出 —— 否则浏览器会比服务先打开，看到空白页
    #
    # ★ 关键：端口可能被**旧的同程序实例**占着。那种情况下
    #   旧实例照样回 200，于是这里会误报"就绪"，而新进程其实 bind 失败退出了。
    #   不能只靠 HTTP 200 判断，必须能证明"这个 200 是新进程给的"。
    #
    #   做法：拿 `/api/state` 里的 pid 字段比对。主程序会把自己的 os.getpid()
    #   放进 state，这样响应来源一清二楚。
    url = f"http://127.0.0.1:{port}/"
    health = url + "api/whoami"
    t0 = time.time()
    while time.time() - t0 < 30:
        if p.poll() is not None:
            print(f"✗ 进程已退出 rc={p.returncode}")
            print(f"   日志：{logfile}")
            print("   常见原因：端口被旧实例占着（日志里搜『端口』）")
            return 1
        try:
            with urllib.request.urlopen(health, timeout=1.5) as r:
                who = json.loads(r.read().decode("utf-8") or "{}")
            if int(who.get("pid") or 0) == p.pid:
                print(f"✓ 主程序就绪 {url}  （pid={p.pid}，无窗口）")
                print(f"  日志：{logfile}")
                return 0
            # 200 但不是我这个进程 → 是旧实例，继续等新进程接管
        except Exception:  # noqa: BLE001
            pass
        time.sleep(0.5)

    print(f"! 30 秒内没等到自己的实例就绪（端口被旧实例占着？）")
    print(f"  日志：{logfile}")
    return 1

    print(f"· 25 秒内没响应，但进程还活着（pid={p.pid}），看日志：{logfile}")
    return 0


if __name__ == "__main__":
    sys.exit(main())