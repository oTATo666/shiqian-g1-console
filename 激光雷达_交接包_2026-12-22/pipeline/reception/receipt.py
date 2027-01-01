# -*- coding: utf-8 -*-
"""小票打印：默认只落盘成 txt（没有打印机也能验收流程）。

支持的打印机（按配置选）：
  file     只写文件，output/receipts/*.txt —— 默认
  windows  走 Windows 打印队列（PowerShell Out-Printer），普通票据打印机都行
  escpos   直接发 ESC/POS 指令（网口 9100 / USB RAW），热敏机效果最好
  serial   串口 ESC/POS（需要 pyserial）

现场建议：先用 file 跑通整条流程，再接打印机；打印机型号变了只改 config.json。
"""
from __future__ import annotations

import os
import socket
import subprocess
import time

from .nlu import Receipt

OUT_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))), "output", "receipts")

WIDTH = 32     # 58 mm 热敏纸一行 32 个汉字位


def _wrap(text: str, width: int = WIDTH) -> list:
    out, line, w = [], "", 0
    for ch in text:
        cw = 2 if ord(ch) > 127 else 1     # 中文按两个西文位
        if w + cw > width:
            out.append(line)
            line, w = "", 0
        line += ch
        w += cw
    if line:
        out.append(line)
    return out


def render_text(r: Receipt) -> str:
    rows = ["=" * WIDTH, r.title.center(WIDTH), "-" * WIDTH]
    for ln in r.lines:
        rows.extend(_wrap(ln))
    rows += ["-" * WIDTH, r.footer.center(WIDTH), "=" * WIDTH]
    return "\n".join(rows) + "\n"


def _escpos_bytes(r: Receipt) -> bytes:
    b = bytearray()
    b += b"\x1b@"                       # init
    b += b"\x1ba\x01"                   # center
    b += b"\x1d!\x11"                   # double size
    b += (r.title + "\n").encode("gbk", "replace")
    b += b"\x1d!\x00"                   # normal size
    b += (("-" * WIDTH) + "\n").encode("gbk", "replace")
    b += b"\x1ba\x00"                   # left
    for ln in r.lines:
        for w in _wrap(ln):
            b += (w + "\n").encode("gbk", "replace")
    b += b"\x1ba\x01"
    b += (r.footer + "\n").encode("gbk", "replace")
    b += b"\x1b\x64\x03"                # feed 3
    b += b"\x1dVA\x00"                  # cut
    return bytes(b)


class Printer:
    def __init__(self, mode: str = "file", target: str = "", log=print):
        self.mode = mode
        self.target = target
        self.log = log
        self._seq = 0

    def print(self, r: Receipt) -> str:
        """打一张不带核销码的小票（兼容旧调用）。"""
        return self.print_text(render_text(r))

    def print_text(self, text: str, tag_for_name: str = "") -> str:
        """打一段已经排好版的 32 列文本。

        ★ 为什么要有这一层
        ------------------
        带核销码的小票是 `ticket.render_text()` 排的，它不是 `Receipt` 对象。
        与其把 Printer 改成认识两种输入，不如让它只认"排好版的文本"——
        `print()` 退化成薄薄一层包装。这样 ticket 包完全不用知道打印机存在。

        tag_for_name：文件名后缀（一般是核销码），方便现场按码找票补打。
        """
        os.makedirs(OUT_DIR, exist_ok=True)
        # 同一秒内连打两张时加序号，否则后一张会覆盖前一张
        self._seq += 1
        stem = time.strftime("%Y%m%d_%H%M%S")
        if self._seq > 1:
            stem += f"_{self._seq}"
        if tag_for_name:
            stem += "_" + "".join(ch for ch in tag_for_name if ch.isalnum() or ch in "-_")
        path = os.path.join(OUT_DIR, stem + ".txt")
        with open(path, "w", encoding="utf-8") as f:
            f.write(text)
        self.log(f"🧾 小票已生成：{path}")

        if self.mode == "file":
            return path
        try:
            if self.mode == "windows":
                self._windows(text)
            elif self.mode == "escpos":
                self._escpos_text(text)
            elif self.mode == "serial":
                self._serial_text(text)
            else:
                self.log(f"未知打印模式 {self.mode!r}，只落盘")
        except Exception as e:  # noqa: BLE001
            self.log(f"⚠ 打印失败（{e}），小票已存 {path}，可以手动补打")
        return path

    # ------------------------------------------------------------ 各后端
    def _windows(self, text: str) -> None:
        tmp = os.path.join(OUT_DIR, "_print_tmp.txt")
        with open(tmp, "w", encoding="utf-8") as f:
            f.write(text)
        name = self.target or ""
        ps = (f'Get-Content -Path "{tmp}" -Encoding UTF8 | Out-Printer'
              + (f' -Name "{name}"' if name else ""))
        subprocess.run(["powershell", "-NoProfile", "-Command", ps],
                       check=True, capture_output=True, timeout=30)
        self.log("🖨 已发送到 Windows 打印机")

    def _escpos(self, r: Receipt) -> None:
        data = _escpos_bytes(r)
        tgt = self.target or ""
        if tgt.startswith("tcp:"):
            host, _, port = tgt[4:].partition(":")
            with socket.create_connection((host, int(port or 9100)), timeout=5) as s:
                s.sendall(data)
                self.log(f"🖨 ESC/POS → {host}:{port or 9100}")
            return
        try:
            import win32print
        except Exception as e:  # noqa: BLE001
            raise RuntimeError("USB 直发需要 pywin32：pip install pywin32") from e
        name = tgt or win32print.GetDefaultPrinter()
        h = win32print.OpenPrinter(name)
        try:
            win32print.StartDocPrinter(h, 1, ("receipt", None, "RAW"))
            win32print.StartPagePrinter(h)
            win32print.WritePrinter(h, data)
            win32print.EndPagePrinter(h)
            win32print.EndDocPrinter(h)
        finally:
            win32print.ClosePrinter(h)
        self.log(f"🖨 ESC/POS → {name}")

    def _serial(self, r: Receipt) -> None:
        try:
            import serial
        except Exception as e:  # noqa: BLE001
            raise RuntimeError("串口打印需要 pyserial：pip install pyserial") from e
        with serial.Serial(self.target or "COM3", 9600, timeout=3) as s:
            s.write(_escpos_bytes(r))
        self.log(f"🖨 ESC/POS → {self.target}")
