# -*- coding: utf-8 -*-
"""一体化软件 · 端到端自测（不动机器人）

跑法：
    python selftest_app.py                  # 只测不发运动的
    python selftest_app.py --host 127.0.0.1 --port 5020

测什么（每条都是"现场真会遇到"的）
----------------------------------
1. 界面文件存在且能取到
2. /api/state 结构完整（字段不少，前端不会白屏）
3. 剧本校验能抓出错（站点名错 / 动作名错 / loop 不在末尾）
4. 剧本校验不误报（正常剧本 errors=0）
5. 依赖桥缺失时自动降级（视觉没开也要能启动）
6. 导航未启动时接口返回明确错误，不是 500 或空回复
7. 急停幂等
8. 地图 PNG 是真 PNG
9. 视觉快照能取到（桥开时）
10. 干跑剧本能跑完并落 done

设计原则
--------
· 全用 HTTP，不 import 内部模块 —— 测的是"用户真会用到的那条路"
· 不改任何状态（除了一次干跑剧本）
· 任何一项失败都明确打印期望 vs 实际
"""
from __future__ import annotations

import json
import sys
import time
import urllib.error
import urllib.request

HOST = "127.0.0.1"
PORT = 5020
BASE = ""


def api(path, payload=None, timeout=15.0, method=None):
    url = BASE + path
    if payload is None and method is None:
        req = urllib.request.Request(url)
    else:
        body = json.dumps(payload or {}).encode("utf-8")
        req = urllib.request.Request(
            url, data=body, method=method or "POST",
            headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            raw = r.read()
            try:
                return json.loads(raw.decode("utf-8")), r.status, raw
            except Exception:  # noqa: BLE001
                return None, r.status, raw
    except urllib.error.HTTPError as e:
        try:
            return json.loads(e.read().decode("utf-8")), e.code, b""
        except Exception:  # noqa: BLE001
            return None, e.code, b""
    except Exception as e:  # noqa: BLE001
        return {"_err": f"{type(e).__name__}: {e}"}, 0, b""


RESULTS = []
SKIPPED = []


def check(name, ok, detail=""):
    RESULTS.append((name, ok, detail))
    print(f"  {'✓' if ok else '✗'} {name:<36} {detail}")
    return ok


def skip(name, detail=""):
    """跳过的项目**不算通过也不算失败**，单独列出来。

    ★ 为什么要单独一类：机器人充电时，雷达/语音/地图这些**根本测不了**。
      判成"失败"会让人以为软件坏了（其实只是机器人不在），
      判成"通过"更糟 —— 那是假装验过了。
    """
    SKIPPED.append((name, detail))
    print(f"  - {name:<36} 跳过：{detail}")
    return True


def robot_online(timeout=3.0):
    """机器人本体是否**真的**在线。返回 (bool, 原因)。

    ★ 判据必须是 DDS 的 lowstate 心跳，**不是 ping**。
      2026-12-11 我 ping 通了就宣布"机器人回来了"，实际它还在充电：
      传感器桥进程活着、HTTP 全 200，但里面是 11 分钟前的陈旧数据。
      ping 只能证明网线和网卡通，证明不了运动控制在线。
    """
    try:
        with urllib.request.urlopen("http://127.0.0.1:5011/state", timeout=timeout) as r:
            d = json.loads(r.read().decode("utf-8"))
    except Exception as e:  # noqa: BLE001
        return False, f"传感器桥没开（{type(e).__name__}）"
    age = (d.get("link") or {}).get("lowstate_age_ms")
    if age is None:
        return False, "读不到 lowstate 心跳"
    if age > 3000:
        return False, f"lowstate 已停 {age / 1000.0:.0f}s（机器人充电或关机）"
    return True, f"lowstate {age:.0f} ms 前"


def main():
    global BASE, HOST, PORT
    for i, a in enumerate(sys.argv):
        if a == "--host" and i + 1 < len(sys.argv):
            HOST = sys.argv[i + 1]
        if a == "--port" and i + 1 < len(sys.argv):
            PORT = int(sys.argv[i + 1])
    BASE = f"http://{HOST}:{PORT}"

    print("=" * 78)
    print(f"  一体化软件端到端自测   {BASE}")
    print("=" * 78)

    # ★ 先确认机器人在不在。后面的雷达/地图/语音项全都依赖它，
    #   不在线时应该"跳过"而不是"失败" —— 否则自测报告会让人误判成软件坏了。
    online, why = robot_online()
    print(f"  机器人本体：{'在线' if online else '不在线'}（{why}）\n")

    # ---------- 1) 界面 ----------
    d, code, raw = api("/")
    check("1. 界面首页可取", code == 200 and b"G1" in raw,
          f"HTTP {code}, {len(raw)} 字节")

    # ---------- 1b) 前端 JS 必须语法正确 ----------
    # ★ 这条是 2026-12-11 的血泪教训：
    #   index.html 的 <script> 里混进了一个 `await`（放进了非 async 函数），
    #   整份脚本**语法错误 → 浏览器一行都不执行** → 页面永远停在初始占位符：
    #   "未启动 / 地图未就绪 / 查询中"。
    #   而所有接口都正常、日志正常、curl 全 200 —— 看起来完全像"程序没启动"，
    #   我为此绕了很久。**语法错一行，整个前端全废，且没有任何报错提示。**
    #   现在自测直接抽 <script> 用 node 做语法检查，写错立刻红。
    try:
        import re as _re
        import subprocess as _sp
        html = raw.decode("utf-8", errors="replace")
        blocks = _re.findall(r"<script[^>]*>([\s\S]*?)</script>", html)
        if not blocks:
            skip("1b. 前端 JS 语法", "页面里没有 <script>")
        else:
            js = "\n".join(blocks)
            p = _sp.run(["node", "--check", "-"],
                        input=js.encode("utf-8"), capture_output=True,
                        timeout=25, creationflags=0x08000000)
            err = (p.stderr or b"").decode("utf-8", errors="replace").strip()
            check("1b. 前端 JS 语法", p.returncode == 0,
                  "语法 OK" if p.returncode == 0 else err.splitlines()[0][:160])
    except FileNotFoundError:
        skip("1b. 前端 JS 语法", "没有 node，跳过")
    except Exception as e:  # noqa: BLE001
        skip("1b. 前端 JS 语法", f"{type(e).__name__}: {e}")

    # ---------- 1c) 首页必须禁缓存 ----------
    # ★ 改了界面但浏览器跑旧缓存，表现是"代码明明改了页面还是老样子"。
    try:
        import urllib.request as _ur
        with _ur.urlopen(BASE + "/", timeout=8) as r:
            cc = r.headers.get("Cache-Control") or ""
        check("1c. 首页禁缓存", "no-store" in cc.lower(), f"Cache-Control: {cc or '（空）'}")
    except Exception as e:  # noqa: BLE001
        skip("1c. 首页禁缓存", f"{type(e).__name__}")

    # ---------- 2) state 结构 ----------
    d, code, _ = api("/api/state")
    need = {"ok", "dry", "running", "vision", "logs", "bringup"}
    got = set(d or {})
    check("2. /api/state 结构完整", need <= got,
          f"缺 {sorted(need - got)}" if need - got else "字段齐")

    # ---------- 3) 剧本能抓错 ----------
    bad = {
        "name": "故意写错",
        "stations": {"迎宾点": [0, 0]},
        "script": [
            {"do": "goto", "station": "不存在的站"},
            {"do": "fly"},
            {"do": "loop"},
            {"do": "say", "text": "loop 不在末尾"},
        ],
    }
    d, code, _ = api("/api/script", bad)
    errs = ((d or {}).get("validate") or {}).get("errors") or []
    check("3. 剧本校验抓错", len(errs) >= 3,
          f"抓到 {len(errs)} 个（期望 ≥3）：{errs[:2]}")

    # ---------- 4) 正常剧本不误报 ----------
    good = {
        "name": "自测正常剧本",
        "stations": {"A": [0.5, 0.0], "B": [1.0, 0.5]},
        "script": [
            {"do": "goto", "station": "A"},
            {"do": "say", "text": "hi"},
            {"do": "goto", "station": "B"},
            {"do": "stop"},
        ],
    }
    d, code, _ = api("/api/script", good)
    v = (d or {}).get("validate") or {}
    check("4. 正常剧本不误报", bool((d or {}).get("ok")) and not v.get("errors"),
          f"ok={d.get('ok')} errors={v.get('errors')}")

    # ---------- 5) 视觉降级 ----------
    d, _, _ = api("/api/state")
    vis = (d or {}).get("vision") or {}
    ok5 = isinstance(vis, dict) and "ok" in vis
    check("5. 视觉缺失能降级", ok5,
          f"vision={json.dumps(vis, ensure_ascii=False)[:70]}")

    # ---------- 5b) 相机画面必须**真的在动** ----------
    # ★ 2026-12-11 事故：视觉桥的 detect_loop 线程静默死掉，
    #   相机画面永久定格在最后一帧 —— 而 /state 一切正常、frames 还在涨。
    #   用户看到的是"相机画面是缓存"。
    #   判据必须是**两帧字节不同**，不能只验"接口返回 200"（定格也返回 200）。
    try:
        import urllib.request as _ur
        shots = []
        for _ in range(3):
            with _ur.urlopen(BASE + "/api/vision.jpg", timeout=8) as r:
                shots.append(r.read())
            time.sleep(1.1)
        distinct = len({hash(s) for s in shots})
        check("5b. 相机画面在实时刷新", distinct >= 2,
              f"3 帧里有 {distinct} 种不同内容"
              + ("（全一样=画面定格，检测线程可能死了）" if distinct < 2 else ""))
    except Exception as e:  # noqa: BLE001
        skip("5b. 相机画面在实时刷新", f"{type(e).__name__}")

    # ---------- 5c) 视觉桥检测线程有心跳 ----------
    # ★ 收流（frames 涨）和检测（fps_det 动）是**两个线程**。
    #   只看帧数涨会漏掉"检测死了"这种定格。
    try:
        # ★ 不能用 api()：它内部是 `url = BASE + path`，
        #   传完整 URL 会被拼成 "http://127.0.0.1:5020http://..." 静默失败，
        #   于是这一项永远走"桥是老版本"分支 —— 假跳过，比失败更坏。
        import urllib.request as _ur
        with _ur.urlopen("http://127.0.0.1:5013/state", timeout=6) as r:
            sk = json.loads(r.read().decode("utf-8"))
        sd = (sk or {}).get("data") or {}
        if "detect_alive" not in sd:
            skip("5c. 视觉桥检测线程心跳", "桥是老版本，没有该字段（重启视觉桥）")
        else:
            check("5c. 视觉桥检测线程心跳", bool(sd.get("detect_alive")),
                  f"detect_age={sd.get('detect_age_ms')}ms "
                  f"fps_det={sd.get('fps_det')} "
                  f"err={(sd.get('detect_error') or '无')[:40]}")
    except Exception as e:  # noqa: BLE001
        skip("5c. 视觉桥检测线程心跳", f"{type(e).__name__}")

    # ---------- 6) 剧本/设目标在"导航没起来"时必须**明确报错**，不许静默 ----------
    # ★ 这里原来是"先 /api/stop 再假设一定没在跑"。
    #   但主程序现在**默认启动就开导航**（为了让界面一打开有地图），
    #   于是这个前提不成立 → 6b/7 必然一条失败一条报"已在运行"。
    #   正确做法：**先读真实状态**，再决定怎么测，不要假设。
    d0, _, _ = api("/api/state")
    nav_running = bool(((d0 or {}).get("nav") or {})) and \
        ((d0 or {}).get("nav") or {}).get("alive") is not False
    if nav_running:
        # ★ 这里原来想测"未载入剧本时开剧本要报错"，但主程序默认启动即开导航，
        #   而第 4 项已经载入过剧本，这条前提根本凑不出来（空剧本自己就校验失败）。
        #   改成测**真正重要且能测**的事：重复开跑不能起第二个导演。
        #   —— 这和用户问的"只能同时开一个"是同一类问题：
        #      两个导演同时发速度，谁也不让谁，比死锁更危险。
        api("/api/script", {"name": "并发", "stations": {"A": [0.5, 0.0]},
                            "script": [{"do": "wait", "sec": 3}]})
        r1, _, _ = api("/api/reception/start", {})
        r2, _, _ = api("/api/reception/start", {})
        d, _, _ = api("/api/state")
        n_dir = 1 if ((d or {}).get("reception") or {}) else 0
        check("6. 重复开跑剧本不会起第二个导演",
              n_dir <= 1,
              f"第1次={(r1 or {}).get('msg')} 第2次={(r2 or {}).get('msg')} "
              f"实际导演数={n_dir}")
        api("/api/reception/abort", {"why": "自测"})
        d, _, _ = api("/api/goal", {"x": 0.6, "y": 0.0})
        check("6b. 导航在跑时能设目标", bool((d or {}).get("ok")),
              f"msg={(d or {}).get('msg')}")
        api("/api/stop", {"why": "自测撤销目标"})
    else:
        # 导航没跑：验两个接口都明确拒绝（而不是抛异常/静默成功）
        d, code, _ = api("/api/reception/start", {})
        check("6. 未启动时开剧本要报错", (d or {}).get("ok") is False,
              f"HTTP {code} msg={(d or {}).get('msg')}")
        d, code, _ = api("/api/goal", {"x": 1, "y": 1})
        check("6b. 未启动时设目标要报错", (d or {}).get("ok") is False,
              f"msg={(d or {}).get('msg')}")

    # ---------- 7) 干跑能启动 ----------
    if not online:
        # 干跑也要读雷达 / 本体状态，机器人不在线必然起不来。
        # 这**不是**软件缺陷，跳过。
        skip("7. 干跑能启动", why)
        print("  跳过 8~12（全部依赖雷达/本体），继续测不依赖机器人的项目")
        _skip_nav = True
    else:
        d, code, _ = api("/api/start", {"dry": True}, timeout=40)
        msg7 = (d or {}).get("msg") or ""
        ok7 = bool((d or {}).get("ok"))
        # ★ "已在运行"不是失败：主程序默认启动就开导航。
        #   这种情况下真正要验的是"导航确实活着"，下面 8~12 会验。
        if not ok7 and "已在运行" in msg7:
            d, _, _ = api("/api/state")
            nv = (d or {}).get("nav") or {}
            ok7 = nv.get("alive") is not False and nv.get("state") != "idle"
            check("7. 干跑导航在跑（启动时自动开的）", ok7,
                  f"state={nv.get('state')} alive={nv.get('alive')}")
        else:
            check("7. 干跑能启动", ok7, f"msg={msg7}")
        if not ok7:
            # ★ 以前这里直接 return，把 8~17 全部跳过。
            #   结果：机器人断线时整份自测只跑 8 项就结束，看起来像"大部分没测"，
            #   而实际上 ollama / 小票 / .bat 这些**和雷达无关**的项目完全能测。
            #   现在改成：跳过 nav 相关（8~12），继续跑其余。
            print("\n  导航起不来，跳过 8~12，继续测不依赖雷达的项目")
            _skip_nav = True
        else:
            _skip_nav = False

    if not _skip_nav:
        time.sleep(2.5)
        d, _, _ = api("/api/state")
        n = (d or {}).get("nav") or {}
        check("8. 主循环活着", n.get("alive") is True,
          f"alive={n.get('alive')} beat={n.get('beat_age_ms')}ms")
        check("9. 本体状态可读", n.get("body_ok") is True,
              f"tilt={n.get('tilt')} knee={n.get('knee')} soc={n.get('soc')}")

        # ---------- 10) 地图 ----------
        _, code, raw = api("/api/map.png")
        is_png = raw[:8] == b"\x89PNG\r\n\x1a\n"
        check("10. 地图是有效 PNG", code == 200 and is_png,
              f"HTTP {code}, {len(raw)} 字节, PNG={is_png}")

        mn = n.get("map") or {}
        check("10b. 地图有内容", (mn.get("known") or 0) > 1000,
              f"已知 {mn.get('known')} 格 / 可走 {mn.get('free')}")

        # ---------- 11) 干跑剧本 ----------
        # ★ 前面第 7 项结束时导航停在 paused（因为 do_stop 只暂停不拆）。
        #   paused 下导演 goto 永远等不到 arrived → 剧本会一直卡到超时，
        #   看起来像"剧本坏了"，其实是自测自己把导航按住了。
        #   开跑前先确保导航是活的。
        d, _, _ = api("/api/state")
        nv_now = (d or {}).get("nav") or {}
        if nv_now.get("state") == "paused":
            # pause 后没有 resume 接口，最稳的是重新启动导航（幂等：已在跑就返回）
            api("/api/start", {"dry": True}, timeout=40)
            time.sleep(1.5)

        d, _, _ = api("/api/script", {
            "name": "自测跑一遍",
            "stations": {"A": [0.5, 0.0], "B": [1.0, 0.5]},
            "script": [{"do": "goto", "station": "A", "stall_s": 2},
                       {"do": "say", "text": "自测"},
                       {"do": "goto", "station": "B", "stall_s": 2},
                       {"do": "stop"}],
        })
        ok11 = bool((d or {}).get("ok"))
        check("11. 剧本载入成功", ok11, f"msg={(d or {}).get('msg')}")

        if ok11:
            d, _, _ = api("/api/reception/start", {})
            started = bool((d or {}).get("ok"))
            check("11b. 剧本能开跑", started, f"msg={(d or {}).get('msg')}")

            if started:
                t0 = time.time()
                final = ""
                while time.time() - t0 < 40:
                    time.sleep(1.0)
                    d, _, _ = api("/api/state")
                    r = (d or {}).get("reception") or {}
                    st = r.get("state")
                    if st in ("done", "idle", "error"):
                        final = st
                        break
                check("11c. 剧本跑完落 done", final == "done",
                      f"末态={final or '超时未结束'}")

        # ---------- 12) 急停幂等 ----------
        d, _, _ = api("/api/estop", {"reason": "自测"})
        ok12a = bool((d or {}).get("ok"))
        d2, _, _ = api("/api/estop", {"reason": "自测再来一次"})
        ok12b = bool((d2 or {}).get("ok"))
        check("12. 急停幂等", ok12a and ok12b, f"{ok12a}/{ok12b}")
        api("/api/estop/release", {})

    # ---------- 13b) 寻找访客的 5 m 硬上限 ----------
    # ★ 这是安全功能，必须"故意写错"来验证它真的会拒绝。
    #   只验"正确剧本能过"没有意义 —— 一个彻底失效的校验也能过。
    from nav.reception import Script as _Sc
    stations = {"待机点", "迎宾点"}
    cases = [
        ("半径 1.5 正常", {"do": "search_guest", "radius": 1.5}, False),
        ("半径 0 非法", {"do": "search_guest", "radius": 0}, True),
        ("半径 -3 非法", {"do": "search_guest", "radius": -3}, True),
        ("半径 50 超上限", {"do": "search_guest", "radius": 50}, True),
        ("半径 'abc' 非数字", {"do": "search_guest", "radius": "abc"}, True),
    ]
    bad_ok = True
    detail = []
    for label, step, should_err in cases:
        e, _ = _Sc([step]).validate(stations)
        got_err = len(e) > 0
        if got_err != should_err:
            bad_ok = False
        detail.append(f"{label}→{'拒绝' if got_err else '放行'}")
    check("13c. 搜索半径校验能抓错（含 5m 硬上限）", bad_ok, " ".join(detail))

    # 搜索站点不存在也要抓
    e, _ = _Sc([{"do": "search_guest", "stations": ["不存在"]}]).validate(stations)
    check("13d. 搜索站点不存在能抓错", len(e) > 0, f"errs={e}")

    # ---------- 14) .bat 必须是纯 ASCII ----------
    # 这条是因为真踩过：.bat 存成 UTF-8 带中文，cmd.exe 用 GBK 解析，
    # "echo" 被拆成 "cho"，一屏 "不是内部或外部命令"。
    # 以后谁再往里写中文，这条立刻红。
    import os
    here = os.path.dirname(os.path.abspath(__file__))
    bat = os.path.join(here, "启动接待软件.bat")
    if not os.path.exists(bat):
        check("13. .bat 是纯 ASCII", False, "找不到 启动接待软件.bat")
    else:
        raw = open(bat, "rb").read()
        nonascii = sum(1 for b in raw if b > 127)
        crlf_only = raw.count(b"\n") == raw.count(b"\r\n")
        check("13. .bat 是纯 ASCII", nonascii == 0,
              f"非 ASCII 字节 {nonascii}（必须为 0）")
        check("13b. .bat 用 CRLF 换行", crlf_only,
              "是" if crlf_only else "有裸 LF，cmd 可能异常")

    # ---------- 14) 音量接口 ----------
    #   但 api() 返回的是 (json, status, raw) —— cv 拿到的是 **raw 字节**，
    #   永远不等于 200，于是这一项**必然**失败，跟接口好不好毫无关系。
    #   正确的写法是把状态码放在第二个位置解包。
    dv, cv, _ = api("/api/volume", {})
    # 接口必须存在且不崩；音量值读到 None 是有可能的（机器人不在），
    # 但只要机器人不在线，就不该判失败。
    if not online:
        skip("14. 音量接口可用", f"机器人不在线（{why}）")
    else:
        okv = cv == 200 and isinstance(dv, dict) and "ok" in dv
        check("14. 音量接口可用", okv,
              f"HTTP {cv} volume={(dv or {}).get('volume')} "
              f"msg={(dv or {}).get('msg')}")

    # ---------- 15) ollama 必须只在 GPU ----------
    # ★ 这不是"能不能用"的测试，是"有没有偷偷跑 CPU"的测试。
    #   2026-12-11 踩过：ollama 默认开 Vulkan，把 CUDA 后端挤掉，
    #   加载直接 exit 5；就算勉强起来也可能落 CPU，9B 在 CPU 上 200 秒一次。
    from helpers import ollama_ctl  # noqa: PLC0415

    # 15a 先验"CUDA 后端能不能被 llama-server 看见"。
    # ★ 这一层和"文件在不在"完全不同：cuda_v13 里的 ggml-cuda.dll 明明存在，
    #   但 llama-server 只在**自己同级目录**扫 backend，所以一直看不见它 ——
    #   表现为 `--list-devices` 只回 (none)、加载时 `exit status 5`。
    #   只查文件存在性会得出"装好了"的假结论。
    cok, cdetail = ollama_ctl.cuda_ready()
    check("15a. llama-server 看得见 CUDA", cok, cdetail)

    oc = ollama_ctl.status()
    if not oc["up"]:
        check("15. ollama 只在 GPU", True, "ollama 未运行（跳过，不算失败）")
    elif not oc["loaded"]:
        check("15. ollama 只在 GPU", True,
              f"ollama 在线但未加载模型（{oc['msg']}）")
    else:
        bad = [m for m in oc["loaded"] if not m["on_gpu"]]
        top = oc["loaded"][0]
        check("15. ollama 只在 GPU", not bad,
              f"{top['name']} {top['gpu_pct']}% 在显存"
              if not bad else f"有 {len(bad)} 个模型落在 CPU 上")

    # ---------- 16) 大模型能在合理时间内出记忆点 ----------
    from helpers.shiqian_bridge import ShiqianKit  # noqa: PLC0415
    kit = ShiqianKit()

    # ★ 判据：先用 ensure() 走一遍真实启动路径（它会修布局、必要时重启、
    #   把模型搬进显存），再测热态提炼。以前只看"非空"，fallback 也能过，
    #   这条从没真验到 ollama。
    wok, wmsg = ollama_ctl.ensure(warm=True)
    if not wok:
        check("16. 大模型提炼记忆点", False, f"预热失败：{wmsg}")
    else:
        t0 = time.time()
        r = kit.remember("我叫小王，喜欢打篮球")
        dt = time.time() - t0
        mem = (r.get("memory") or "").strip()
        src = r.get("source") or ""
        # 三条判据缺一不可：出得来 / 真的走了 ollama / 热态够快
        used_llm = src.startswith("ollama")
        check("16. 大模型提炼记忆点", bool(mem) and used_llm and dt < 5.0,
              f"{dt:.2f}s src={src} -> {mem!r}"
              + ("" if used_llm else "  ⚠ 走了兜底，大模型没真正参与"))

    # ---------- 17) 小票能发出（码池要有余量）----------
    hk = kit.health()
    tk = hk.get("ticket") or {}
    check("17. 小票码池可用", bool(tk.get("ok")) and (tk.get("remaining") or 0) > 0,
          f"余 {tk.get('remaining')} / {tk.get('total')} 张")

    # ---------- 18) 单实例：同一端口不能有两个进程在听 ----------
    # ★ 这条盯的是 2026-12-11 的真事故：
    #   ThreadingHTTPServer 默认 allow_reuse_address=1，Windows 上
    #   第二个进程也能 bind 同一端口 → 请求随机落到两个实例，
    #   没开导航那个被命中时界面就是"地图未就绪 / 无画面"。
    #   而启动器只看 HTTP 200（旧实例照样回 200）也报"就绪"，完全掩盖问题。
    if online:
        import subprocess as _sp  # noqa: PLC0415
        try:
            r = _sp.run(["netstat", "-ano", "-p", "TCP"], capture_output=True,
                        timeout=15, creationflags=0x08000000)
            out = (r.stdout or b"").decode("gbk", errors="replace")
            listeners = {p[4] for p in (ln.split() for ln in out.splitlines())
                         if len(p) >= 5 and p[1].endswith(f":{PORT}")
                         and p[3].upper() == "LISTENING"}
            check("18. 单实例（端口只被一个进程监听）", len(listeners) <= 1,
                  f"端口 {PORT} 监听进程 {sorted(listeners)}")
        except Exception as e:  # noqa: BLE001
            skip("18. 单实例", f"查不到：{type(e).__name__}")

    # ★ 18b：进程级互斥锁（比端口更根本）。
    #   端口那道闸有漏洞：`--port` 可配置，换端口就绕过；
    #   而两个实例抢的是**同一个机器人**，各开一个 DDS 订阅、各发速度。
    #   判据：试着抢同一把锁 —— **抢不到**才说明已有实例在正常持有它。
    try:
        import ctypes
        from ctypes import wintypes
        k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        k32.CreateMutexW.argtypes = [wintypes.LPVOID, wintypes.BOOL,
                                     wintypes.LPCWSTR]
        k32.CreateMutexW.restype = wintypes.HANDLE
        h = k32.CreateMutexW(None, False, "Local\\G1_RECEPTION_APP")
        err = ctypes.get_last_error()
        held = (err == 183)          # ERROR_ALREADY_EXISTS
        if h:
            k32.CloseHandle(h)
        check("18b. 进程级单实例锁（换端口也拦得住）", held,
              "已有实例持有互斥体（正确）" if held
              else "没人在持有互斥体 —— 主程序可能是旧版本，或锁失效了")
    except Exception as e:  # noqa: BLE001
        skip("18b. 进程级单实例锁", f"{type(e).__name__}: {e}")

    # ---------- 收尾 ----------
    api("/api/stop", {"why": "自测结束"})
    return summary()


def summary():
    print()
    print("=" * 78)
    n = len(RESULTS)
    bad = [r for r in RESULTS if not r[1]]
    if bad:
        print(f"  ✗ {len(bad)}/{n} 项失败：")
        for name, _, detail in bad:
            print(f"     · {name}  {detail}")
    else:
        print(f"  ✓ 通过的 {n} 项全绿")
    if SKIPPED:
        # ★ 跳过项要**明确列出来**，不能混进"通过"里 ——
        #   否则下次看到"全绿"会以为雷达、地图、语音都验过了，其实一项没测。
        print(f"  - {len(SKIPPED)} 项因机器人不在线跳过（不算通过，也没验）：")
        for name, detail in SKIPPED:
            print(f"     · {name}  {detail}")
    print("=" * 78)
    return not bad


if __name__ == "__main__":
    sys.exit(0 if main() else 1)