# -*- coding: utf-8 -*-
"""核销码与奖品管控（独立包）

小票带码 → 访客拿去核销 → 三道闸拦住"重复给 / 超量给"。

    from ticket import TicketPool
    pool = TicketPool()
    pool.init_pool(200)
    r = pool.issue(visitor_id="20230001", tag="比心合影")
    print(r.code, r.gift)
    pool.redeem(r.code, staff="张三")

核销台网页：`python -m ticket.server --port 5020 --init 200`
"""
from .pool import (
    TicketPool, Code, GiftCfg, IssueResult, RedeemResult,
    STATE_FREE, STATE_USED, STATE_REDEEMED, STATE_VOID,
    qr_png_bytes, qr_ascii, qr_decode,
)
from .receipt import render_text, render_png

__all__ = [
    "TicketPool", "Code", "GiftCfg", "IssueResult", "RedeemResult",
    "STATE_FREE", "STATE_USED", "STATE_REDEEMED", "STATE_VOID",
    "qr_png_bytes", "qr_ascii", "qr_decode",
    "render_text", "render_png",
]

__version__ = "0.1.0"