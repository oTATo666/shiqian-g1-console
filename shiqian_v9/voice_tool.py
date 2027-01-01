#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""独立子进程读取/设置机器人喇叭音量（voice RPC 1005/1006）。

2026-12-22 修复：sensor_bridge 进程内同时挂着视频/低状态等 DDS 订阅，
实测其常驻 voice 客户端 RPC 会 5s 超时；独立子进程只做一次请求应答稳定。

用法：
  voice_tool.py get [--net-addr IP --net-kind wired]
  voice_tool.py set 90 [...]
  voice_tool.py serve   # 常驻模式：stdin 逐行收 JSON 请求，stdout 回单行 JSON
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)


def out(line):
    print(line, flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["get", "set", "serve"])
    ap.add_argument("value", nargs="?", type=int)
    ap.add_argument("--net-addr", default="")
    ap.add_argument("--net-kind", default="")
    args = ap.parse_args()

    try:
        import g1_netcfg
        from unitree_sdk2py.core import channel
        from unitree_sdk2py.rpc.client import Client
    except Exception as e:
        out(json.dumps({"code": -1, "msg": f"导入 SDK 失败：{type(e).__name__}: {e}"}, ensure_ascii=False))
        return 1

    net_addr = (args.net_addr or "").strip()
    net_kind = (args.net_kind or "").strip() or "wired"
    if net_addr:
        info = {"addr": net_addr, "kind": net_kind}
    else:
        try:
            info = g1_netcfg.resolve_g1_net()
        except Exception as e:
            out(json.dumps({"code": -1, "msg": f"解析机器人网卡失败：{type(e).__name__}: {e}"}, ensure_ascii=False))
            return 1
    addr = info.get("addr", net_addr)
    kind = info.get("kind", net_kind) or net_kind
    try:
        ok, msg, _conf = g1_netcfg.bind_channel_dds(channel, addr, kind=kind, domain=0, base_dir=HERE)
    except Exception as e:
        out(json.dumps({"code": -1, "msg": f"DDS 绑定异常：{type(e).__name__}: {e}"}, ensure_ascii=False))
        return 1
    if not ok:
        out(json.dumps({"code": -1, "msg": f"DDS 绑定失败：{msg}"}, ensure_ascii=False))
        return 1

    try:
        c = Client("voice", False)
        c.SetTimeout(4.0)
        c._SetApiVerson("1.0.0.0")
        for api_id in range(1001, 1020):
            c._RegistApi(api_id, 0)
    except Exception as e:
        out(json.dumps({"code": -1, "msg": f"初始化 voice 客户端失败：{type(e).__name__}: {e}"}, ensure_ascii=False))
        return 1

    def do_call(mode, value=None):
        if mode == "get":
            code, data = c._Call(1005, "{}")
            volume = None
            if code == 0:
                try:
                    d = json.loads(data) if isinstance(data, (str, bytes)) else (data or {})
                    volume = int(d.get("volume"))
                except Exception:
                    volume = None
            return {"code": int(code), "volume": volume}
        if value is None:
            return {"code": -2, "msg": "缺少音量值"}
        try:
            v = int(max(0, min(100, int(value))))
        except (TypeError, ValueError):
            return {"code": -2, "msg": "音量值非法"}
        code, _ = c._Call(1006, json.dumps({"volume": v}))
        return {"code": int(code), "volume": v}

    if args.mode == "serve":
        out(json.dumps({"ready": True}, ensure_ascii=False))
        for raw in sys.stdin:
            s = raw.strip()
            if not s:
                continue
            try:
                req = json.loads(s)
            except Exception as e:
                out(json.dumps({"code": -3, "msg": f"请求 JSON 非法：{e}"}, ensure_ascii=False))
                continue
            mode = str(req.get("mode") or "get").strip().lower()
            try:
                if mode == "get":
                    res = do_call("get")
                elif mode == "set":
                    res = do_call("set", req.get("volume"))
                elif mode == "ping":
                    res = {"code": 0, "pong": True}
                else:
                    res = {"code": -2, "msg": f"未知指令：{mode}"}
            except Exception as e:
                res = {"code": -1, "msg": f"{type(e).__name__}: {e}"}
            out(json.dumps(res, ensure_ascii=False))
        return 0

    try:
        if args.mode == "get":
            res = do_call("get")
        else:
            res = do_call("set", args.value)
        out(json.dumps(res, ensure_ascii=False))
        return 0 if res.get("code") == 0 else 1
    except Exception as e:
        out(json.dumps({"code": -1, "msg": f"{type(e).__name__}: {e}"}, ensure_ascii=False))
        return 1


if __name__ == "__main__":
    sys.exit(main())
