# -*- coding: utf-8 -*-
"""核销台：一个极小的 HTTP 服务，给现场工作人员用手机/平板打开。

为什么是网页而不是命令行
----------------------
核销台旁边站着志愿者，不能要求他会敲命令。手机浏览器扫一下就能用，
是现场唯一现实的方式。

功能
----
    GET  /                 核销页面（输入码 / 摄像头扫码）
    GET  /stats            码池与奖品余量（JSON）
    POST /redeem           核销 {code, staff}
    GET  /qr/<code>.png    某个码的二维码图
    POST /gift             改奖品设置 {enabled, remaining, probability}
    GET  /issued           最近出票记录

启动
----
    python -m ticket.server --port 5020
    然后手机连同一个 WiFi，打开 http://<电脑IP>:5020

安全（现场够用，不是公网服务）
--------------------------
· 默认只监听 0.0.0.0 是为了让手机能访问，**但仅限局域网**
· 核销要填工作人员名字（留痕），不填也允许但会记成 "未署名"
· 没有密码：现场是物理隔离的局域网。如果连了校园网，
  用 `--host 127.0.0.1` 只本机可访问，或者加 `--token`
"""
from __future__ import annotations

import argparse
import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from .pool import TicketPool, qr_png_bytes
from .receipt import render_text

POOL = None       # 由 main() 注入
TOKEN = ""        # 可选口令，空=不校验


PAGE = """<!doctype html>
<html lang="zh-CN"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>核销台 · 时迁</title>
<style>
  :root { --bg:#f6f7f9; --card:#fff; --line:#e3e6ea;
          --ok:#0a7d3f; --bad:#c0392b; --ink:#1c2330; --mute:#6b7684; }
  * { box-sizing:border-box; -webkit-tap-highlight-color:transparent; }
  body { margin:0; padding:16px; background:var(--bg); color:var(--ink);
         font:16px/1.5 -apple-system,"Segoe UI","Microsoft YaHei",sans-serif; }
  .wrap { max-width:560px; margin:0 auto; }
  h1 { font-size:19px; margin:0 0 4px; }
  .sub { color:var(--mute); font-size:13px; margin-bottom:14px; }
  .card { background:var(--card); border:1px solid var(--line);
          border-radius:14px; padding:16px; margin-bottom:12px; }
  label { display:block; font-size:13px; color:var(--mute); margin-bottom:6px; }
  input { width:100%; padding:13px 14px; font-size:17px; letter-spacing:1px;
          border:1px solid var(--line); border-radius:10px; outline:none;
          font-family:ui-monospace,Consolas,monospace; text-transform:uppercase; }
  input:focus { border-color:#8aa4c8; }
  button { width:100%; padding:14px; margin-top:10px; font-size:16px;
           border:0; border-radius:10px; background:var(--ink); color:#fff;
           font-weight:600; }
  button:active { opacity:.85; }
  button.ghost { background:#eef1f5; color:var(--ink); }
  #out { margin-top:14px; padding:14px; border-radius:12px; font-size:15px;
         display:none; white-space:pre-wrap; }
  #out.ok { display:block; background:#e8f6ee; border:1px solid #b8e0c8; color:var(--ok); }
  #out.bad { display:block; background:#fdecea; border:1px solid #f5c2bd; color:var(--bad); }
  .row { display:flex; gap:10px; }
  .row > div { flex:1; }
  .stat { display:flex; justify-content:space-between; font-size:14px;
          padding:6px 0; border-bottom:1px dashed var(--line); }
  .stat:last-child { border:0; }
  .big { font-size:22px; font-weight:700; }
  .warn { color:var(--bad); font-weight:600; }
</style></head><body>
<div class="wrap">
  <h1>核销台</h1>
  <div class="sub">输入票上的核销码，或让访客把二维码对着摄像头</div>

  <div class="card">
    <label>核销码</label>
    <input id="code" placeholder="GX-XXXX-XXXX" autocomplete="off"
           autocapitalize="characters" spellcheck="false">
    <label style="margin-top:12px">工作人员</label>
    <input id="staff" placeholder="你的名字（留痕用）" autocomplete="off">
    <button onclick="redeem()">核 销</button>
    <div id="out"></div>
  </div>

  <div class="card">
    <div class="stat"><span>未使用</span><span class="big" id="s_free">-</span></div>
    <div class="stat"><span>已出票</span><span class="big" id="s_used">-</span></div>
    <div class="stat"><span>已核销</span><span class="big" id="s_red">-</span></div>
    <div class="stat"><span>访客数</span><span class="big" id="s_vis">-</span></div>
    <div class="stat"><span>奖品余量</span><span class="big" id="s_gift">-</span></div>
  </div>

  <button class="ghost" onclick="loadStats()">刷新状态</button>
</div>

<script>
const $ = id => document.getElementById(id);

function show(msg, ok) {
  const o = $('out');
  o.className = ok ? 'ok' : 'bad';
  o.textContent = msg;
}

async function loadStats() {
  try {
    const r = await fetch('/stats');
    const d = await r.json();
    $('s_free').textContent = d.free;
    $('s_used').textContent = d.used;
    $('s_red').textContent  = d.redeemed;
    $('s_vis').textContent  = d.visitors;
    const g = $('s_gift');
    g.textContent = d.gift_enabled ? d.gift_remaining : '已关闭';
    g.className = (d.gift_enabled && d.low) ? 'big warn' : 'big';
  } catch (e) { }
}

async function redeem() {
  const code = $('code').value.trim().toUpperCase();
  if (!code) { show('请先输入核销码', false); return; }
  try {
    const r = await fetch('/redeem', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({code, staff: $('staff').value.trim()})
    });
    const d = await r.json();
    if (d.ok) {
      show(`✓ 核销成功\n码 ${d.code}\n${d.gift ? '★ 此票含奖品，请发放' : '纪念票，无奖品'}`
           + `\n奖品余量 ${d.remaining}`, true);
      $('code').value = '';
    } else {
      show(`✗ ${d.reason}\n码 ${d.code}`, false);
    }
    loadStats();
  } catch (e) { show('网络错误：' + e, false); }
}

$('code').addEventListener('keydown', e => { if (e.key === 'Enter') redeem(); });
loadStats();
setInterval(loadStats, 5000);
</script>
</body></html>
"""


class Handler(BaseHTTPRequestHandler):
    server_version = "ShiqianRedeem/1.0"

    def log_message(self, fmt, *args):  # 静默，别刷屏
        pass

    def _send(self, code, body, ctype="application/json; charset=utf-8"):
        if isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, code, obj):
        self._send(code, json.dumps(obj, ensure_ascii=False))

    def _authed(self):
        if not TOKEN:
            return True
        q = parse_qs(urlparse(self.path).query)
        return q.get("token", [""])[0] == TOKEN

    # ---------------- GET ----------------
    def do_GET(self):
        p = urlparse(self.path).path
        if p == "/" or p == "/index.html":
            return self._send(200, PAGE, "text/html; charset=utf-8")
        if not self._authed():
            return self._json(403, dict(ok=False, reason="token 错误"))
        if p == "/stats":
            return self._json(200, POOL.stats())
        if p.startswith("/qr/") and p.endswith(".png"):
            code = p[4:-4]
            return self._send(200, qr_png_bytes(code), "image/png")
        if p == "/issued":
            from .pool import _read_csv  # noqa: PLC0415
            rows = _read_csv(POOL.issued_path, POOL.ISSUED_HEADER)
            return self._json(200, dict(ok=True, rows=rows[-30:]))
        if p == "/text":
            q = parse_qs(urlparse(self.path).query)
            code = q.get("code", [""])[0]
            txt = render_text("XX大学", code, tag="参观")
            return self._send(200, txt, "text/plain; charset=utf-8")
        self._json(404, dict(ok=False, reason="未知路径"))

    # ---------------- POST ----------------
    def do_POST(self):
        p = urlparse(self.path).path
        n = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(n) if n else b"{}"
        try:
            body = json.loads(raw.decode("utf-8") or "{}")
        except Exception:  # noqa: BLE001
            return self._json(400, dict(ok=False, reason="JSON 解析失败"))

        if p == "/redeem":
            r = POOL.redeem(body.get("code", ""), body.get("staff", ""))
            return self._json(200, dict(ok=r.ok, code=r.code, gift=r.gift,
                                        reason=r.reason,
                                        visitor_id=r.visitor_id,
                                        remaining=r.remaining))
        if p == "/issue":
            r = POOL.issue(body.get("visitor_id", ""), body.get("tag", ""),
                           body.get("staff", ""))
            return self._json(200, dict(ok=r.ok, code=r.code, gift=r.gift,
                                        reason=r.reason,
                                        remaining=r.remaining,
                                        is_repeat=r.is_repeat))
        if p == "/gift":
            if not self._authed():
                return self._json(403, dict(ok=False, reason="token 错误"))
            kw = {}
            for k in ("enabled", "remaining", "probability",
                      "one_per_visitor", "require_staff_confirm"):
                if k in body:
                    kw[k] = body[k]
            cfg = POOL.set_gift(**kw)
            from dataclasses import asdict  # noqa: PLC0415
            return self._json(200, dict(ok=True, gift=asdict(cfg)))
        self._json(404, dict(ok=False, reason="未知路径"))


def main():
    global POOL, TOKEN
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=5020)
    ap.add_argument("--token", default="")
    ap.add_argument("--dir", default="")
    ap.add_argument("--init", type=int, default=0,
                    help="首次生成 N 个码（已有码池则跳过）")
    args = ap.parse_args()

    POOL = TicketPool(args.dir) if args.dir else TicketPool()
    TOKEN = args.token

    if args.init > 0:
        n = POOL.init_pool(args.init)
        print(f"  码池：{n} 个")

    s = POOL.stats()
    print("=" * 56)
    print("  核销台")
    print("=" * 56)
    print(f"  数据目录  {POOL.dir}")
    print(f"  码池      {s['total']} 个（未用 {s['free']} / 已出 {s['used']}"
          f" / 已核销 {s['redeemed']}）")
    print(f"  奖品      余 {s['gift_remaining']}"
          f"（{'开' if s['gift_enabled'] else '关'}）")
    print(f"  监听      http://{args.host}:{args.port}")
    if args.host == "0.0.0.0":
        import socket  # noqa: PLC0415
        try:
            tmp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            tmp.connect(("8.8.8.8", 80))
            ip = tmp.getsockname()[0]
            tmp.close()
            print(f"  手机打开  http://{ip}:{args.port}")
        except Exception:  # noqa: BLE001
            pass
    print()

    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    srv.daemon_threads = True
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\n  停止")
    finally:
        srv.server_close()


if __name__ == "__main__":
    main()