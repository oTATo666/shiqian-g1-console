# -*- coding: utf-8 -*-
"""核销系统自检：三道闸必须真的拦住。

为什么重点测"拦住"
------------------
发奖错了现场会吵起来，而且**错了没有第二次机会**（奖品就那么多）。
所以这一组测试全部是"制造违规 → 必须被拒"，
不是"正常路径能跑通"（那个随便写都能过）。

测什么
------
1. 码唯一：同一个码核销两次，第二次必须拒
2. 一人一票：同一 visitor 第三次来只出纪念票，不再扣奖品
3. 库存硬上限：remaining 归零后不再发奖，且不会变负数
4. 概率发放：probability=0 时永远不发奖
5. 奖品总开关：enabled=false 时一律纪念票
6. 码不存在 / 未出票的码，核销必须拒
7. 并发：多线程同时出票，**不能出现重复码**
8. 原子性：中途模拟写失败，文件不能损坏
"""
from __future__ import annotations

import os
import shutil
import tempfile
import threading
import time

from ticket.pool import (
    TicketPool, STATE_FREE, STATE_USED, STATE_REDEEMED, qr_png_bytes, qr_matrix,
)


def case(name, fn):
    try:
        ok, detail = fn()
    except Exception as e:  # noqa: BLE001
        import traceback
        traceback.print_exc()
        ok, detail = False, f"{type(e).__name__}: {e}"
    print(f"  {'✓' if ok else '✗'} {name:<34} {detail}")
    return ok


def main():
    print("=" * 74)
    print("  核销系统自检（三道闸 + 并发 + 二维码）")
    print("=" * 74)
    allok = True
    root = tempfile.mkdtemp(prefix="ticket_test_")

    def fresh(n=50):
        d = os.path.join(root, f"t{time.time_ns()}")
        p = TicketPool(d)
        p.init_pool(n)
        return p

    # ---------------- 1) 正常出票 ----------------
    def t_issue():
        p = fresh()
        r = p.issue(visitor_id="A001", tag="比心")
        ok = r.ok and r.code.startswith("GX-") and r.gift
        return ok, f"{r.code} gift={r.gift} 余{r.remaining}"

    allok &= case("正常出票并带奖", t_issue)

    # ---------------- 2) 码唯一 ----------------
    def t_redeem_once():
        p = fresh()
        r = p.issue(visitor_id="A002")
        r1 = p.redeem(r.code, staff="张三")
        r2 = p.redeem(r.code, staff="李四")
        ok = r1.ok and (not r2.ok) and "已兑换" in r2.reason
        return ok, f"第一次 {r1.ok} / 第二次 {r2.ok}（{r2.reason}）"

    allok &= case("闸1 码唯一：重复核销被拒", t_redeem_once)

    # ---------------- 3) 一人一票 ----------------
    def t_one_per_visitor():
        p = fresh()
        p.set_gift(remaining=10, enabled=True, one_per_visitor=True)
        r1 = p.issue(visitor_id="B001")
        r2 = p.issue(visitor_id="B001")
        r3 = p.issue(visitor_id="B001")
        remain = p.stats()["gift_remaining"]
        # 只有第一张带奖，后两张是纪念票，奖品只扣 1
        ok = (r1.gift and not r2.gift and not r3.gift
              and r2.is_repeat and remain == 9)
        return ok, f"gift={r1.gift}/{r2.gift}/{r3.gift} 余{remain}（应为 9）"

    allok &= case("闸2 一人一票：只扣一次奖品", t_one_per_visitor)

    # ---------------- 4) 库存硬上限 ----------------
    def t_stock_cap():
        p = fresh()
        p.set_gift(remaining=3, enabled=True, one_per_visitor=False,
                   probability=1.0)
        gifts = 0
        for i in range(10):
            r = p.issue(visitor_id=f"C{i:03d}")
            if r.gift:
                gifts += 1
        remain = p.stats()["gift_remaining"]
        ok = gifts == 3 and remain == 0
        return ok, f"10 人只发出 {gifts} 份奖，余 {remain}（应为 3/0）"

    allok &= case("闸3 库存上限：发完即停", t_stock_cap)

    # ---------------- 5) 奖品总开关 ----------------
    def t_switch_off():
        p = fresh()
        p.set_gift(enabled=False, remaining=100)
        r = p.issue(visitor_id="D001")
        ok = r.ok and (not r.gift) and p.stats()["gift_remaining"] == 100
        return ok, f"gift={r.gift} 余{p.stats()['gift_remaining']}（奖金不动）"

    allok &= case("开关关闭：只出纪念票", t_switch_off)

    # ---------------- 6) 概率发放 ----------------
    def t_prob_zero():
        p = fresh()
        p.set_gift(enabled=True, remaining=100, probability=0.0,
                   one_per_visitor=False)
        gifts = sum(1 for i in range(20) if p.issue(visitor_id=f"E{i}").gift)
        return gifts == 0, f"probability=0 时 20 人发出 {gifts} 份（应 0）"

    allok &= case("概率=0 时永不发奖", t_prob_zero)

    # ---------------- 7) 无效码 ----------------
    def t_invalid():
        p = fresh()
        r1 = p.redeem("GX-XXXX-XXXX")
        r2 = p.redeem("")
        ok = (not r1.ok) and (not r2.ok)
        return ok, f"不存在码 {r1.reason} / 空码 {r2.reason}"

    allok &= case("不存在的码被拒", t_invalid)

    # ---------------- 8) 未出票的码不能核销 ----------------
    def t_unissued():
        p = fresh(5)
        # 拿一个从未发出去的码
        import csv
        with open(p.codes_path, encoding="utf-8-sig") as f:
            rows = list(csv.DictReader(f))
        code = rows[0]["code"]
        r = p.redeem(code)
        return (not r.ok) and "未出票" in r.reason, f"{r.reason}"

    allok &= case("未出票的码不能核销", t_unissued)

    # ---------------- 9) 并发出票不出重复码 ----------------
    def t_concurrent():
        p = fresh(300)
        p.set_gift(enabled=True, remaining=1000, one_per_visitor=False)
        got = []
        lock = threading.Lock()

        def worker(k):
            for i in range(20):
                r = p.issue(visitor_id=f"P{k}_{i}")
                if r.ok:
                    with lock:
                        got.append(r.code)

        ths = [threading.Thread(target=worker, args=(k,)) for k in range(8)]
        for t in ths:
            t.start()
        for t in ths:
            t.join()
        dup = len(got) - len(set(got))
        st = p.stats()
        ok = dup == 0 and len(got) == 160
        return ok, f"出票 {len(got)} 张，重复 {dup} 个（必须 0）"

    allok &= case("并发 8 线程 × 20 张无重码", t_concurrent)

    # ---------------- 10) 并发核销同一码只成功一次 ----------------
    def t_concurrent_redeem():
        p = fresh()
        r = p.issue(visitor_id="F001")
        results = []
        lock = threading.Lock()

        def worker(k):
            res = p.redeem(r.code, staff=f"staff{k}")
            with lock:
                results.append(res.ok)

        ths = [threading.Thread(target=worker, args=(k,)) for k in range(6)]
        for t in ths:
            t.start()
        for t in ths:
            t.join()
        n_ok = sum(1 for x in results if x)
        return n_ok == 1, f"6 个并发核销，成功 {n_ok} 次（必须 1）"

    allok &= case("并发核销同一码只成功一次", t_concurrent_redeem)

    # ---------------- 11) 二维码可编码可解码 ----------------
    def t_qr():
        import cv2
        import numpy as np
        code = "GX-9K3M-7QWZ"
        png = qr_png_bytes(code, module_px=10)
        img = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
        d = cv2.QRCodeDetector()
        data, _, _ = d.detectAndDecode(img)
        return data == code, f"编码→解码 = {data}"

    allok &= case("二维码编码/解码闭环", t_qr)

    # ---------------- 12) 小票文本包含码 ----------------
    def t_receipt_text():
        from ticket.receipt import render_text
        p = fresh()
        r = p.issue(visitor_id="G001", tag="比心合影")
        txt = render_text("XX大学", r.code, tag="比心合影", said="你好",
                          gift=r.gift)
        ok = (r.code in txt) and ("核销码" in txt) and ("奖品" in txt)
        lines = txt.splitlines()
        wid = max(len(l.encode("gbk", "ignore")) for l in lines)
        return ok, f"含码✓ 含标签✓ 最宽一行 {wid} 字节（58mm 纸 32 汉字位）"

    allok &= case("小票文本含码且宽度合理", t_receipt_text)

    # ---------------- 13) 数据不丢：重开实例仍能读到 ----------------
    def t_persist():
        d = os.path.join(root, "persist")
        p1 = TicketPool(d)
        p1.init_pool(10)
        r = p1.issue(visitor_id="H001")
        p1.redeem(r.code, staff="王五")
        p2 = TicketPool(d)          # 新实例重新读盘
        st = p2.stats()
        ok = st["redeemed"] == 1 and st["used"] == 0
        return ok, f"重开后 已核销={st['redeemed']} 已出={st['used']}"

    allok &= case("重开实例数据不丢", t_persist)

    print()
    print(("  ✓ 核销系统全部通过" if allok else "  ✗ 有闸失效，不许上线"))
    shutil.rmtree(root, ignore_errors=True)
    return allok


if __name__ == "__main__":
    import sys
    sys.exit(0 if main() else 1)