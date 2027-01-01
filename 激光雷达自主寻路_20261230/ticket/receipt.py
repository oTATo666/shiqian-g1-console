# -*- coding: utf-8 -*-
"""小票渲染：把「访客信息 + 核销码」排成一张可打印、可扫码的票。

为什么二维码要和小票放在一起
--------------------------
现场流程是"出票 → 访客拿去核销台 → 工作人员扫码"。
如果码单独一张纸，访客会丢；印在票上，扫码时票就在手里。

两种输出
--------
· `render_text()`  纯文本，给 `receipt.Printer` 走热敏机 / txt 落盘
· `render_png()`   带二维码的图，给网页显示 / 现场平板上看
"""
from __future__ import annotations

import os
import time

from .pool import qr_png_bytes

# 58 mm 热敏纸一行约 32 个汉字位
WIDTH = 32


def _wrap(text: str, width: int = WIDTH) -> list:
    out, line, w = [], "", 0
    for ch in text:
        cw = 2 if ord(ch) > 127 else 1
        if w + cw > width:
            out.append(line)
            line, w = "", 0
        line += ch
        w += cw
    if line:
        out.append(line)
    return out


def render_text(school: str, code: str, tag: str = "", said: str = "",
                gift: bool = False, blessing: str = "学业顺利，前程似锦",
                when: float = None) -> str:
    """排成 32 列文本小票。码放在最显眼的位置（核销员一眼能看到）。"""
    when = time.time() if when is None else when
    ts = time.strftime("%Y-%m-%d %H:%M", time.localtime(when))

    rows = []
    rows.append("=" * WIDTH)
    rows.append(f"【{school} · 开放日】".center(WIDTH))
    rows.append("-" * WIDTH)
    rows.append("")
    if gift:
        rows.append("★ 恭喜获得奖品 ★".center(WIDTH))
        rows.append("")
    rows.append(f"  核销码  {code}".ljust(WIDTH))
    rows.append("")
    rows.append("-" * WIDTH)
    for ln in (f"时间：{ts}",
               f"互动：{tag or '参观'}",
               f"你说：{(said or '（未识别）')[:16]}",
               f"寄语：{blessing}"):
        rows.extend(_wrap(ln))
    rows.append("-" * WIDTH)
    if gift:
        rows.append("凭此码到核销台领取奖品".center(WIDTH))
    else:
        rows.append("纪念票 · 谢谢参与".center(WIDTH))
    rows.append("接待员：Unitree G1「时迁」".center(WIDTH))
    rows.append("=" * WIDTH)
    return "\n".join(rows) + "\n"


def render_png(school: str, code: str, tag: str = "", gift: bool = False,
               when: float = None, path: str = "") -> str:
    """带二维码的小票图（给网页 / 平板看）。返回图片路径。

    不想引 PIL 排版，直接用 cv2 画；中文用 cv2.putText 画不了，
    所以图里只放 **英文 + 数字 + 二维码**，中文交给文本小票。
    这也是热敏机的实际做法：码是给人扫的，字是给人看的，分开都行。
    """
    import cv2  # noqa: PLC0415
    import numpy as np

    W, H = 420, 560
    img = np.full((H, W, 3), 255, np.uint8)

    qr = cv2.imdecode(np.frombuffer(qr_png_bytes(code, module_px=8),
                                    np.uint8), cv2.IMREAD_COLOR)
    if qr is not None:
        qs = 300
        qr = cv2.resize(qr, (qs, qs), interpolation=cv2.INTER_NEAREST)
        img[40:40 + qs, (W - qs) // 2:(W - qs) // 2 + qs] = qr

    def put(txt, y, scale=0.6, thick=1):
        (tw, th), _ = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, scale, thick)
        cv2.putText(img, txt, ((W - tw) // 2, y),
                    cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick, cv2.LINE_AA)

    put(code, 380, 0.85, 2)
    put("Unitree G1  /  Campus Open Day", 415, 0.48)
    if gift:
        put("*** PRIZE ***", 450, 0.6, 2)
    put(time.strftime("%Y-%m-%d %H:%M", time.localtime(
        time.time() if when is None else when)), 490, 0.5)
    put("Show this code at the desk", 525, 0.45)

    if not path:
        d = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                         "output", "tickets")
        os.makedirs(d, exist_ok=True)
        path = os.path.join(d, f"{code}.png")
    cv2.imwrite(path, img)
    return path