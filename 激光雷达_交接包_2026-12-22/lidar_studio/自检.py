# -*- coding: utf-8 -*-
r"""
LiDAR Studio 自检
================

不重启服务、不干扰运行，只打一圈接口看是否都正常。

    python 自检.py                  默认 8770
    python 自检.py --port 8771

退出码 0 = 全通，1 = 有失败项。
"""

import argparse
import json
import sys
import time
import urllib.error
import urllib.request

PASS, FAIL, WARN = "OK", "!!", "--"


class Report:
    def __init__(self):
        self.items = []

    def add(self, ok, name, detail):
        self.items.append((ok, name, detail))
        icon = {True: "[ OK ]", False: "[ !! ]", None: "[ -- ]"}[ok]
        print(f"  {icon} {name:<26} {detail}")

    def summary(self):
        ok = sum(1 for i in self.items if i[0] is True)
        bad = sum(1 for i in self.items if i[0] is False)
        print("-" * 62)
        print(f"  {ok} 项通过 · {bad} 项失败 · {len(self.items)} 项合计")
        return bad == 0


def fetch(base, path, timeout=8, raw=False):
    url = base + path
    t0 = time.time()
    with urllib.request.urlopen(url, timeout=timeout) as r:
        body = r.read()
        hdrs = dict(r.headers)
    ms = (time.time() - t0) * 1000
    if raw:
        return body, hdrs, ms
    return json.loads(body.decode("utf-8")), hdrs, ms


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8770)
    a = ap.parse_args()
    base = f"http://127.0.0.1:{a.port}"

    print("=" * 62)
    print("  LiDAR Studio 自检")
    print("  " + base)
    print("=" * 62)

    rep = Report()

    # ---------- 1. 静态资源 ----------
    print("\n[页面与资源]")
    try:
        for path, name in [("/", "index.html"),
                           ("/static/app.js", "app.js"),
                           ("/static/style.css", "style.css"),
                           ("/static/vendor/three.min.js", "three.min.js")]:
            body, _, ms = fetch(base, path, raw=True)
            rep.add(len(body) > 1000, name, f"{len(body) / 1024:.0f} KB · {ms:.0f} ms")
    except Exception as e:
        rep.add(False, "静态资源", str(e))

    # ---------- 2. 存活与设备 ----------
    print("\n[设备状态]")
    st = None
    try:
        st, _, ms = fetch(base, "/api/v1/status")
        rep.add(True, "status 可达", f"{ms:.0f} ms")
        rep.add(bool(st.get("online")), "雷达在线",
                "是" if st.get("online") else "否 —— 检查网线/上电")
        rep.add(bool(st.get("discovered")), "广播发现",
                st.get("sn") or "未发现")
        ws = st.get("work_state")
        rep.add(ws == 1, "工作状态",
                f"{st.get('work_state_name')} (0x{ws:02x})" if ws else "未知")
        rep.add(st.get("pt_rate", 0) > 50000, "点率",
                f"{st.get('pt_rate')} 点/秒")
        age = st.get("frame_age_ms")
        rep.add(age is not None and age < 300, "帧延迟",
                f"{age} ms" if age is not None else "无帧")
        t = st.get("core_temp_c")
        rep.add(t is not None and t < 75, "内核温度",
                f"{t} ℃" if t is not None else "未知")
        rep.add(not st.get("last_error"), "运行错误",
                st.get("last_error") or "无")
    except Exception as e:
        rep.add(False, "status", f"{type(e).__name__}: {e}")

    # ---------- 3. 三个数据接口 ----------
    print("\n[数据接口]")
    try:
        body, hdrs, ms = fetch(base, "/api/cloud.bin?max=20000", raw=True)
        n = int(hdrs.get("X-Points", 0))
        expect = n * 16
        rep.add(len(body) == expect, "点云二进制",
                f"{n} 点 · {len(body) / 1024:.0f} KB · {ms:.0f} ms")
        rep.add(n > 1000, "点云规模", f"{n} 点" + ("（偏少）" if n <= 1000 else ""))
    except Exception as e:
        rep.add(False, "点云", str(e))

    try:
        body, hdrs, ms = fetch(base, "/api/map.bin", raw=True)
        n = int(hdrs.get("X-N", 0))
        rep.add(len(body) == n * n, "栅格二进制",
                f"{n}×{n} · {len(body) / 1024:.0f} KB · {ms:.0f} ms")
    except Exception as e:
        rep.add(False, "栅格", str(e))

    try:
        obs, _, ms = fetch(base, "/api/v1/obstacles")
        rep.add(obs.get("schema") == 1, "避障 schema", str(obs.get("schema")))
        secs = obs.get("sectors") or []
        cnt = len(secs)
        valid = sum(1 for s in secs if s is not None)
        rep.add(cnt in (8, 12, 16, 24), "扇区数", f"{cnt} 个")
        rep.add(valid >= cnt * 0.5, "有效扇区", f"{valid}/{cnt} 有回波")
        near = obs.get("nearest")
        rep.add(near is not None and near > 0.3, "最近距离",
                f"{near} m" if near is not None else "无")
        rep.add(obs.get("danger_level") in ("clear", "far", "mid", "near", "unknown"),
                "危险等级", str(obs.get("danger_level")))
        rep.add(ms < 200, "响应时间", f"{ms:.0f} ms")
    except Exception as e:
        rep.add(False, "避障", str(e))

    # ---------- 4. 测绘指标一致性 ----------
    print("\n[测绘一致性]")
    if st:
        acc, gr = st.get("accum", {}), st.get("grid", {})
        integ = acc.get("integrated", 0)
        mem = acc.get("points", 0)
        frames = acc.get("frames", 0)
        rep.add(frames > 0, "已融合帧", f"{frames} 帧")
        rep.add(integ >= mem, "点数计数", f"累积 {integ} ≥ 内存 {mem}")
        rep.add(gr.get("occupied", 0) > 0, "占据格", str(gr.get("occupied")))
        lost = st.get("frames", 0) - frames
        rep.add(lost <= 3, "丢帧检查",
                f"驱动器 {st.get('frames')} 帧 / 入图 {frames} 帧，差 {lost}")
        up = st.get("uptime_s", 0)
        if up > 60 and frames:
            rep.add(abs(st.get("frames", 0) / up - 10) < 2.5, "帧率稳定性",
                    f"{st.get('frames', 0) / up:.1f} Hz（期望 10 Hz）")

    # ---------- 5. 导出能力 ----------
    print("\n[导出]")
    for path, name in [("/api/export.pgm", "PGM"), ("/api/export.yaml", "YAML")]:
        try:
            body, _, ms = fetch(base, path, timeout=30, raw=True)
            rep.add(len(body) > 100, name, f"{len(body) / 1024:.0f} KB · {ms:.0f} ms")
        except Exception as e:
            rep.add(False, name, str(e))

    # ---------- 6. 位姿注入往返 ----------
    print("\n[位姿注入]")
    try:
        req = urllib.request.Request(
            base + "/api/v1/pose",
            data=json.dumps({"x": 1.5, "y": -0.5, "yaw": 0.785}).encode(),
            headers={"Content-Type": "application/json"}, method="POST")
        with urllib.request.urlopen(req, timeout=8) as r:
            res = json.loads(r.read())
        p = res.get("pose", {})
        ok = abs(p.get("x", 0) - 1.5) < 0.01 and abs(p.get("y", 0) + 0.5) < 0.01
        rep.add(ok, "写入位姿", f"x={p.get('x')} y={p.get('y')} yaw={p.get('yaw_deg')}°")
        rep.add(p.get("source") == "external", "位姿来源", str(p.get("source")))

        # 复位，别把测试位姿留在运行环境里
        req = urllib.request.Request(base + "/api/v1/pose/reset", data=b"{}",
                                     headers={"Content-Type": "application/json"},
                                     method="POST")
        with urllib.request.urlopen(req, timeout=8) as r:
            json.loads(r.read())
        rep.add(True, "位姿已复位", "回到 static")
    except Exception as e:
        rep.add(False, "位姿", str(e))

    print()
    ok = rep.summary()
    print("=" * 62)
    if ok:
        print("  全部正常，可以交付使用。")
    else:
        print("  有失败项，看上面 [ !! ] 的行。")
    print("=" * 62)
    return 0 if ok else 1


if __name__ == "__main__":
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass
    sys.exit(main())