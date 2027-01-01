# -*- coding: utf-8 -*-
"""软件运行日志落盘（2026-12-30 新增）

痛点：此前软件只有界面左下角那个「日志」文本框（`_log_lines` 最多 200 行），
关掉窗口就没了。真机跑一趟下来，事后没法复盘「为什么停 / 当时指令速度多少 /
机器人实测速度多少 / FSM 怎么跳的」——上一轮想查「旋转走路速度」翻遍磁盘都
没有实测记录。

本模块把运行期信息同步落盘到 `<项目根>/logs/`：

    app_YYYYMMDD_HHMMSS.log   本次运行的完整文字日志（界面日志 + 关键事件 + 异常）
    latest.log                最近一次运行（每次启动覆盖，方便直接发给别人看）
    telemetry_YYYYMMDD.log    结构化遥测 CSV（时间 / 状态 / 位姿 / 指令速度 /
                              实测速度 vx,vy,wz / FSM / 断流 / 避障余量）
    crash_YYYYMMDD.log        未捕获异常（主线程 + 子线程 + Qt 槽）

约定：
    · 全文件只用标准库；写失败绝不抛异常打断主循环（磁盘满/无权限只静默降级）
    · 环境变量 LIDARNAV_LOG_DIR 可改目录（测试用）；LIDARNAV_NO_LOG=1 完全关闭
    · 每次写入都 flush（崩了也不丢最后几行）
"""
from __future__ import annotations

import csv
import io
import os
import sys
import threading
import time
import traceback

_LOCK = threading.RLock()
_ST = {
    "inited": False,
    "dir": None,
    "app_fp": None,
    "latest_fp": None,
    "tele_fp": None,
    "run_file": None,
    "latest_file": None,
    "tele_file": None,
    "tele_has_header": False,
    "orig_stdout": None,
    "orig_stderr": None,
}


def _now_str():
    return time.strftime("%H:%M:%S") + f".{int((time.time() % 1) * 1000):03d}"


def log_dir_for(root=None):
    """决定日志目录（不创建）。"""
    d = os.environ.get("LIDARNAV_LOG_DIR")
    if d:
        return d
    root = root or os.getcwd()
    return os.path.join(root, "logs")


def init(root=None):
    """创建日志文件并打开。重复调用无害（已初始化则直接返回目录）。"""
    if os.environ.get("LIDARNAV_NO_LOG") == "1":
        return None
    with _LOCK:
        if _ST["inited"]:
            return _ST["dir"]
        d = log_dir_for(root)
        try:
            os.makedirs(d, exist_ok=True)
            stamp = time.strftime("%Y%m%d_%H%M%S")
            run_file = os.path.join(d, f"app_{stamp}.log")
            latest_file = os.path.join(d, "latest.log")
            tele_file = os.path.join(d, f"telemetry_{time.strftime('%Y%m%d')}.log")
            _ST["app_fp"] = open(run_file, "a", encoding="utf-8", errors="replace")
            _ST["latest_fp"] = open(latest_file, "w", encoding="utf-8", errors="replace")
            _ST["tele_fp"] = open(tele_file, "a", encoding="utf-8", errors="replace")
            _ST["run_file"] = run_file
            _ST["latest_file"] = latest_file
            _ST["tele_file"] = tele_file
            _ST["dir"] = d
            _ST["inited"] = True
            _prune(d, keep=60)
        except Exception:
            # 写不了日志不能拖垮软件
            _ST["inited"] = False
            _ST["dir"] = None
            return None
    log(f"=== LidarNav 启动 pid={os.getpid()} python={sys.version.split()[0]} ===", "APP")
    log(f"日志目录: {d}", "APP")
    return d


def _prune(d, keep=60):
    """只保留最近 keep 个 app_*.log，防止目录无限膨胀。"""
    try:
        fs = [f for f in os.listdir(d) if f.startswith("app_") and f.endswith(".log")]
        fs.sort()
        for f in fs[:-keep]:
            try:
                os.remove(os.path.join(d, f))
            except Exception:
                pass
    except Exception:
        pass


def enabled():
    return bool(_ST["inited"])


def files():
    """返回日志相关文件路径（未初始化返回空 dict）。"""
    if not _ST["inited"]:
        return {}
    return {"dir": _ST["dir"], "app": _ST["run_file"],
            "latest": _ST["latest_file"], "telemetry": _ST["tele_file"]}


def _write_line(line):
    with _LOCK:
        if not _ST["inited"]:
            return
        for k in ("app_fp", "latest_fp"):
            fp = _ST.get(k)
            if fp is None:
                continue
            try:
                fp.write(line + "\n")
                fp.flush()
            except Exception:
                pass


def log(msg, lvl="APP"):
    """写一行文字日志。绝不抛异常。"""
    if not _ST["inited"]:
        return
    try:
        s = str(msg).replace("\r\n", "\n").replace("\r", "\n")
        for i, part in enumerate(s.split("\n")):
            if i == 0:
                _write_line(f"[{_now_str()}] [{lvl}] {part}")
            else:
                _write_line(f"    {part}")
    except Exception:
        pass


def telemetry(row: dict, header=None):
    """追加一行结构化遥测（CSV）。row 的 key 顺序即列顺序（用 header 固定）。

    header 只在文件里还没有表头/列不一致时写一次；如果运行中列变了（新增字段），
    重写表头到一个新段落会破坏 CSV —— 所以这里约定列集合固定，多了会忽略、少了填空。
    """
    if not _ST["inited"]:
        return
    try:
        fp = _ST.get("tele_fp")
        if fp is None:
            return
        with _LOCK:
            cols = header or list(row.keys())
            if not _ST["tele_has_header"] or _needs_header(fp, cols):
                fp.write(",".join(cols) + "\n")
                _ST["tele_has_header"] = True
            buf = io.StringIO()
            w = csv.writer(buf, lineterminator="\n")
            w.writerow([row.get(c, "") for c in cols])
            fp.write(buf.getvalue())
            fp.flush()
    except Exception:
        pass


def _needs_header(fp, cols):
    """telemetry 文件被跨进程/跨天追加时，如果文件非空且最后一行不是表头就重写表头
    —— 不能 seek 到文件头改（会覆盖数据），所以按「文件大小 == 0」判断即可。"""
    try:
        return fp.tell() == 0
    except Exception:
        return True


def log_exc(where="", exc_info=None):
    """记录当前异常堆栈到 crash 日志 + 主日志（绝不抛异常）。"""
    try:
        if exc_info is None:
            exc_info = sys.exc_info()
        txt = "".join(traceback.format_exception(*exc_info)).strip()
        if not txt:
            return
        head = f"[{_now_str()}] [CRASH] {where}:\n{txt}"
        if _ST["inited"]:
            _write_line(head)
        # 即使日志已关闭（退出阶段崩溃），crash 文件仍要写（目录已确定）
        d = _ST.get("dir")
        if d:
            try:
                os.makedirs(d, exist_ok=True)
                cp = os.path.join(d, f"crash_{time.strftime('%Y%m%d')}.log")
                with open(cp, "a", encoding="utf-8", errors="replace") as f:
                    f.write(head + "\n\n")
            except Exception:
                pass
    except Exception:
        pass


# ---------------- 未捕获异常钩子 ----------------
def install_hooks():
    """接管 sys.excepthook / threading.excepthook（主线程与子线程的未捕获异常）。"""
    def _hook_main(etype, val, tb):
        if _ST["inited"]:
            log_exc("主线程未捕获异常", (etype, val, tb))
        if _ST.get("orig_stderr") is not None:
            try:
                traceback.print_exception(etype, val, tb, file=_ST.get("orig_stderr") or sys.__stderr__)
            except Exception:
                pass
        elif sys.__stderr__ is not None:
            try:
                traceback.print_exception(etype, val, tb)
            except Exception:
                pass

    def _hook_thread(args):
        if _ST["inited"]:
            log_exc(f"子线程未捕获异常 thread={getattr(args.thread, 'name', '?')}",
                    (args.exc_type, args.exc_value, args.exc_traceback))
        if _ST.get("orig_stderr") is not None:
            try:
                traceback.print_exception(args.exc_type, args.exc_value, args.exc_traceback,
                                          file=_ST.get("orig_stderr") or sys.__stderr__)
            except Exception:
                pass

    try:
        sys.excepthook = _hook_main
    except Exception:
        pass
    try:
        threading.excepthook = _hook_thread
    except Exception:
        pass


def close():
    """关闭日志文件（窗口关闭时调）。"""
    with _LOCK:
        for k in ("app_fp", "latest_fp", "tele_fp"):
            fp = _ST.get(k)
            if fp is not None:
                try:
                    fp.flush()
                    fp.close()
                except Exception:
                    pass
                _ST[k] = None
        _ST["inited"] = False
