# -*- coding: utf-8 -*-
"""核销码池：发码 / 核销 / 奖品三道闸

为什么自己写一套
----------------
原来打算复用"时迁主控台"的 `codes.csv` + `atomic_csv` + `web_redeem_server`，
但那套目录已经不在工作区了（`时迁主控台_1.1.0/`、`shiqian_v9/` 都没了）。
所以这里做成**自包含**的：只依赖标准库 + cv2（二维码），不 import 任何外部工程。

三道闸（这是"不要谁都给、不重复给"的全部实现）
--------------------------------------------
1. **码唯一**：每个码只能核销一次。状态机 `未使用 → 已使用 → 已兑换`，
   已兑换的码再扫直接拒。
2. **一人一票**：`visitors.csv` 以 `visitor_id` 为主键。
   同一 visitor_id 第二次来只出"纪念票"（不带奖），不再消耗奖品库存。
3. **库存硬上限**：`gift.remaining` 计数，归零自动停发，不靠人盯。

★ 为什么必须用"文件锁 + 原子替换"而不是普通写
--------------------------------------------
接待现场很可能同时开着两个进程（接待流程 + 核销台网页），
普通 `open(...,'w')` 会互相截断，导致**同一个码发给两个人**。
这是唯一不能出错的地方（发重了就现场吵起来），所以：
· 读改写全程持 `flock`（Windows 用 `msvcrt.locking`）
· 写用「临时文件 + os.replace」保证原子
· 每次写前重新读盘，不信任内存里的副本

码的设计
--------
`XX-XXXX-XXXX`（去掉易混字符 0/O/1/I/L）。
前缀标识活动，后 8 位是随机。
**不用自增序号**：序号能被猜到，访客会试"下一个号"。
"""
from __future__ import annotations

import csv
import hashlib
import json
import os
import random
import secrets
import string
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass, field, asdict
from typing import List, Optional

# 去掉 0 O 1 I L —— 现场有人会照着票手打
ALPHABET = "23456789ABCDEFGHJKMNPQRSTUVWXYZ"

DATA_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                        "output", "tickets")

STATE_FREE = "未使用"
STATE_USED = "已使用"
STATE_REDEEMED = "已兑换"
STATE_VOID = "已作废"


# ------------------------------------------------------------------ 文件锁
class _FileLock:
    """跨进程排他锁。

    Windows 用 msvcrt.locking（必须锁固定字节数，先写一个字节占位）；
    POSIX 用 fcntl.flock。都不支持时退化为进程内锁（**会警告**，
    因为那就失去了跨进程保护）。
    """

    def __init__(self, path):
        self.path = path
        self._fh = None
        self._mode = ""

    def __enter__(self):
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        self._fh = open(self.path, "a+")
        try:
            import msvcrt
            self._fh.seek(0)
            if self._fh.read(1) == "":
                self._fh.write("\0")
                self._fh.flush()
            self._fh.seek(0)
            msvcrt.locking(self._fh.fileno(), msvcrt.LK_LOCK, 1)
            self._mode = "msvcrt"
            return self
        except Exception:  # noqa: BLE001
            pass
        try:
            import fcntl
            fcntl.flock(self._fh.fileno(), fcntl.LOCK_EX)
            self._mode = "fcntl"
            return self
        except Exception:  # noqa: BLE001
            self._mode = "none"
            print("  ⚠ 没有可用的文件锁，跨进程并发可能发重码！"
                  "（单进程运行时无影响）")
            return self

    def __exit__(self, *a):
        try:
            if self._mode == "msvcrt":
                import msvcrt
                self._fh.seek(0)
                msvcrt.locking(self._fh.fileno(), msvcrt.LK_UNLCK, 1)
            elif self._mode == "fcntl":
                import fcntl
                fcntl.flock(self._fh.fileno(), fcntl.LOCK_UN)
        except Exception:  # noqa: BLE001
            pass
        try:
            self._fh.close()
        except Exception:  # noqa: BLE001
            pass


@contextmanager
def _locked(path):
    with _FileLock(path):
        yield


def _atomic_write_csv(path, header, rows):
    """临时文件 + os.replace —— 保证读到的要么是旧全量，要么是新全量。"""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def _read_csv(path, header):
    if not os.path.exists(path):
        return []
    with open(path, "r", encoding="utf-8-sig", newline="") as f:
        r = csv.DictReader(f)
        if r.fieldnames is None:
            return []
        return [dict(x) for x in r]


# ------------------------------------------------------------------ 数据类
@dataclass
class Code:
    code: str
    state: str = STATE_FREE
    issued_at: str = ""
    visitor_id: str = ""
    redeemed_at: str = ""
    staff: str = ""
    note: str = ""

    def as_row(self):
        return [self.code, self.state, self.issued_at, self.visitor_id,
                self.redeemed_at, self.staff, self.note]


@dataclass
class GiftCfg:
    """奖品开关。现场改这一个文件就能"发/不发/发多少"。"""
    enabled: bool = True
    remaining: int = 30
    low_watermark: int = 5
    one_per_visitor: bool = True
    require_staff_confirm: bool = True
    # 随机采样：不是每个访客都有奖，按概率发
    # 1.0 = 人人有奖（但受 remaining 限制）；0.3 = 三成概率
    probability: float = 1.0

    @classmethod
    def load(cls, path):
        if not os.path.exists(path):
            c = cls()
            c.save(path)
            return c
        with open(path, "r", encoding="utf-8") as f:
            d = json.load(f)
        c = cls()
        for k, v in d.items():
            if hasattr(c, k):
                setattr(c, k, v)
        return c

    def save(self, path):
        with open(path, "w", encoding="utf-8") as f:
            json.dump(asdict(self), f, ensure_ascii=False, indent=2)


@dataclass
class IssueResult:
    ok: bool
    code: str = ""
    gift: bool = False
    reason: str = ""
    remaining: int = 0
    is_repeat: bool = False

    def as_text(self):
        if not self.ok:
            return f"不出票：{self.reason}"
        flag = "带奖品" if self.gift else "纪念票"
        extra = f"，重复访客" if self.is_repeat else ""
        return f"出票 {self.code}（{flag}{extra}），奖品余 {self.remaining}"


@dataclass
class RedeemResult:
    ok: bool
    code: str = ""
    gift: bool = False
    reason: str = ""
    visitor_id: str = ""
    remaining: int = 0


# ------------------------------------------------------------------ 码池
class TicketPool:
    """码池 + 访客台账 + 奖品库存。**唯一权威数据源**。

    用法
    ----
        pool = TicketPool()                 # 默认 output/tickets/
        pool.init_pool(200, prefix="XY")    # 首次生成 200 个码
        r = pool.issue(visitor_id="20230001", tag="比心合影")
        r = pool.redeem(r.code, staff="张三")
    """

    def __init__(self, data_dir: str = DATA_DIR, prefix: str = "GX"):
        self.dir = data_dir
        os.makedirs(self.dir, exist_ok=True)
        self.prefix = prefix
        self.codes_path = os.path.join(self.dir, "codes.csv")
        self.visitors_path = os.path.join(self.dir, "visitors.csv")
        self.issued_path = os.path.join(self.dir, "issued_tickets.csv")
        self.redeem_path = os.path.join(self.dir, "redeem_log.csv")
        self.gift_path = os.path.join(self.dir, "gift.json")
        self.lock_path = os.path.join(self.dir, ".lock")
        self._th_lock = threading.RLock()

    # ---------------- 初始化 ----------------
    CODE_HEADER = ["code", "state", "issued_at", "visitor_id",
                   "redeemed_at", "staff", "note"]
    VISITOR_HEADER = ["visitor_id", "first_seen", "last_seen", "n_visits",
                      "gift_given", "last_code", "note"]
    ISSUED_HEADER = ["ticket_no", "time", "code", "visitor_id", "tag",
                     "gift", "gift_reason"]
    REDEEM_HEADER = ["time", "code", "visitor_id", "staff", "ok", "reason"]

    def init_pool(self, n: int = 200, force: bool = False) -> int:
        """生成 n 个唯一码。已有码池时不重复生成（除非 force）。"""
        with self._th_lock, _locked(self.lock_path):
            exist = _read_csv(self.codes_path, self.CODE_HEADER)
            if exist and not force:
                return len(exist)
            codes = set()
            rows = []
            while len(codes) < n:
                c = self._gen_code()
                if c in codes:
                    continue
                codes.add(c)
                rows.append(Code(code=c).as_row())
            _atomic_write_csv(self.codes_path, self.CODE_HEADER, rows)
            return len(rows)

    def _gen_code(self) -> str:
        mid = "".join(secrets.choice(ALPHABET) for _ in range(4))
        tail = "".join(secrets.choice(ALPHABET) for _ in range(4))
        return f"{self.prefix}-{mid}-{tail}"

    # ---------------- 内部读写 ----------------
    def _load_codes(self):
        return _read_csv(self.codes_path, self.CODE_HEADER)

    def _load_visitors(self):
        return _read_csv(self.visitors_path, self.VISITOR_HEADER)

    def gift_cfg(self) -> GiftCfg:
        return GiftCfg.load(self.gift_path)

    def set_gift(self, **kw) -> GiftCfg:
        with self._th_lock, _locked(self.lock_path):
            cfg = self.gift_cfg()
            for k, v in kw.items():
                if hasattr(cfg, k):
                    setattr(cfg, k, v)
            cfg.save(self.gift_path)
            return cfg

    # ---------------- 出票（含三道闸） ----------------
    def issue(self, visitor_id: str = "", tag: str = "",
              staff: str = "", now: Optional[float] = None) -> IssueResult:
        """给一个访客出票。

        判定顺序（顺序很重要，先判"该不该给"再判"能不能给"）：
          1. 已作废/无码 → 失败
          2. 一人一票：这个 visitor_id 来过 → 只出纪念票（is_repeat=True）
          3. 奖品开关关 / 概率未命中 / 库存为 0 → 纪念票
          4. 否则额度内 → 带奖品
        """
        now = time.time() if now is None else now
        ts = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(now))

        with self._th_lock, _locked(self.lock_path):
            codes = self._load_codes()
            if not codes:
                return IssueResult(ok=False, reason="码池为空，先 init_pool()")
            visitors = self._load_visitors()
            cfg = self.gift_cfg()

            free = [c for c in codes if c["state"] == STATE_FREE]
            if not free:
                return IssueResult(ok=False, reason="码池耗尽")

            # --- 闸 2：一人一票 ---
            vid = (visitor_id or "").strip()
            prev = None
            if vid:
                for v in visitors:
                    if v["visitor_id"] == vid:
                        prev = v
                        break
            is_repeat = bool(prev and prev.get("gift_given") == "1")

            # --- 闸 3：奖品开关 / 概率 / 库存 ---
            gift_reason = ""
            gift = False
            if not cfg.enabled:
                gift_reason = "奖品总开关关闭"
            elif cfg.one_per_visitor and is_repeat:
                gift_reason = "该访客已领过奖品"
            elif cfg.remaining <= 0:
                gift_reason = "奖品已发完"
            elif cfg.probability < 1.0 and random.random() >= cfg.probability:
                gift_reason = "未抽中（概率发放）"
            else:
                gift = True
                gift_reason = "正常发放"

            if gift:
                cfg.remaining = max(0, cfg.remaining - 1)
                cfg.save(self.gift_path)

            # 取一个码（不用 random.choice 是为了可复现：按顺序发）
            pick = free[0]
            pick["state"] = STATE_USED
            pick["issued_at"] = ts
            pick["visitor_id"] = vid
            pick["note"] = tag
            _atomic_write_csv(self.codes_path, self.CODE_HEADER,
                              [[c.get(h, "") for h in self.CODE_HEADER]
                               for c in codes])

            # 访客台账
            if vid:
                if prev:
                    prev["last_seen"] = ts
                    prev["n_visits"] = str(int(prev.get("n_visits") or 0) + 1)
                    prev["last_code"] = pick["code"]
                    if gift:
                        prev["gift_given"] = "1"
                else:
                    visitors.append({
                        "visitor_id": vid, "first_seen": ts, "last_seen": ts,
                        "n_visits": "1",
                        "gift_given": "1" if gift else "0",
                        "last_code": pick["code"], "note": tag,
                    })
                _atomic_write_csv(self.visitors_path, self.VISITOR_HEADER,
                                  [[v.get(h, "") for h in self.VISITOR_HEADER]
                                   for v in visitors])

            # 出票流水
            issued = _read_csv(self.issued_path, self.ISSUED_HEADER)
            ticket_no = f"{time.strftime('%Y%m%d', time.localtime(now))}-{len(issued)+1:04d}"
            issued.append([ticket_no, ts, pick["code"], vid, tag,
                           "1" if gift else "0", gift_reason])
            _atomic_write_csv(self.issued_path, self.ISSUED_HEADER, issued)

            return IssueResult(ok=True, code=pick["code"], gift=gift,
                               reason=gift_reason, remaining=cfg.remaining,
                               is_repeat=is_repeat)

    # ---------------- 核销 ----------------
    def redeem(self, code: str, staff: str = "",
               now: Optional[float] = None) -> RedeemResult:
        """核销一个码。**同一个码只能成功一次**。"""
        code = (code or "").strip().upper().replace(" ", "")
        now = time.time() if now is None else now
        ts = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(now))

        with self._th_lock, _locked(self.lock_path):
            codes = self._load_codes()
            hit = None
            for c in codes:
                if c["code"] == code:
                    hit = c
                    break

            def _log(ok, reason):
                rows = _read_csv(self.redeem_path, self.REDEEM_HEADER)
                rows.append([ts, code, (hit or {}).get("visitor_id", ""),
                             staff, "1" if ok else "0", reason])
                _atomic_write_csv(self.redeem_path, self.REDEEM_HEADER, rows)

            if hit is None:
                _log(False, "码不存在")
                return RedeemResult(False, code, reason="码不存在")
            if hit["state"] == STATE_REDEEMED:
                _log(False, "已兑换过")
                return RedeemResult(False, code, True, "已兑换过",
                                    hit.get("visitor_id", ""),
                                    self.gift_cfg().remaining)
            if hit["state"] == STATE_VOID:
                _log(False, "已作废")
                return RedeemResult(False, code, reason="已作废")
            if hit["state"] != STATE_USED:
                _log(False, "未出票的码")
                return RedeemResult(False, code, reason="未出票的码")

            hit["state"] = STATE_REDEEMED
            hit["redeemed_at"] = ts
            hit["staff"] = staff
            _atomic_write_csv(self.codes_path, self.CODE_HEADER,
                              [[c.get(h, "") for h in self.CODE_HEADER]
                               for c in codes])
            _log(True, "核销成功")

            # 这个码当时带没带奖
            issued = _read_csv(self.issued_path, self.ISSUED_HEADER)
            gift = False
            for row in issued:
                if row.get("code") == code:
                    gift = row.get("gift") == "1"
                    break
            return RedeemResult(True, code, gift, "核销成功",
                                hit.get("visitor_id", ""),
                                self.gift_cfg().remaining)

    # ---------------- 查询 ----------------
    def stats(self) -> dict:
        codes = self._load_codes()
        cfg = self.gift_cfg()
        n = {STATE_FREE: 0, STATE_USED: 0, STATE_REDEEMED: 0, STATE_VOID: 0}
        for c in codes:
            n[c["state"]] = n.get(c["state"], 0) + 1
        visitors = _load_visitors_safe(self.visitors_path)
        return dict(
            total=len(codes), free=n[STATE_FREE], used=n[STATE_USED],
            redeemed=n[STATE_REDEEMED], void=n[STATE_VOID],
            visitors=len(visitors),
            gift_remaining=cfg.remaining, gift_enabled=cfg.enabled,
            low=cfg.remaining <= cfg.low_watermark,
        )


def _load_visitors_safe(path):
    try:
        return _read_csv(path, TicketPool.VISITOR_HEADER)
    except Exception:  # noqa: BLE001
        return []


# ------------------------------------------------------------------ 二维码
def qr_matrix(text: str):
    """返回 bool 矩阵（True=黑）。用 cv2 自带的 QRCodeEncoder，不装额外库。"""
    import cv2  # noqa: PLC0415
    enc = cv2.QRCodeEncoder.create()
    img = enc.encode(text)
    return img < 128


def qr_png_bytes(text: str, module_px: int = 8, border: int = 4) -> bytes:
    """生成二维码 PNG 字节（可直接给网页 <img>）。"""
    import cv2  # noqa: PLC0415
    import numpy as np
    m = qr_matrix(text)
    n = m.shape[0]
    size = (n + 2 * border) * module_px
    canvas = np.full((size, size), 255, np.uint8)
    for y in range(n):
        for x in range(n):
            if m[y, x]:
                y0 = (y + border) * module_px
                x0 = (x + border) * module_px
                canvas[y0:y0 + module_px, x0:x0 + module_px] = 0
    ok, buf = cv2.imencode(".png", canvas)
    return buf.tobytes() if ok else b""


def qr_ascii(text: str) -> str:
    """终端里也能看的二维码（两块字符=一个模块，避免太扁）。"""
    m = qr_matrix(text)
    n = m.shape[0]
    border = 1
    rows = ["  " * (n + 2 * border)]
    for y in range(-border, n + border):
        line = ""
        for x in range(-border, n + border):
            black = (0 <= y < n and 0 <= x < n and m[y, x])
            line += "██" if black else "  "
        rows.append(line)
    rows.append("  " * (n + 2 * border))
    return "\n".join(rows)


def qr_decode(img_bgr):
    """从图像里读码。返回字符串或 None。"""
    import cv2  # noqa: PLC0415
    d = cv2.QRCodeDetector()
    try:
        data, pts, _ = d.detectAndDecode(img_bgr)
        return data or None
    except Exception:  # noqa: BLE001
        return None