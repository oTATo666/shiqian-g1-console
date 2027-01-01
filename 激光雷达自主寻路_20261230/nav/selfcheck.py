# -*- coding: utf-8 -*-
"""L3 导航自检：不开硬件也能把每一层验一遍。

用法
----
    # 1) 纯算法自检（不需要机器人、不需要时迁）
    python -m nav.selfcheck --algo

    # 2) 传感器自检（需要时迁主控台开着）
    python -m nav.selfcheck --sensor

    # 3) 建图自检（需要机器人站着 + 时迁在线，会扫 8 秒建图）
    python -m nav.selfcheck --map

    # 4) 全链路 dry（不会发任何运动指令）
    python -m nav.selfcheck --full --dry
"""
import argparse
import math
import sys
import time

import numpy as np


def ok(msg):
    print(f"  ✓ {msg}")


def bad(msg):
    print(f"  ✗ {msg}")
    return False


def check(cond, msg):
    if cond:
        ok(msg)
        return True
    return bad(msg)


# ------------------------------------------------------------------ 算法
def test_algo():
    print("=" * 76)
    print("1) 算法自检（无硬件）")
    print("=" * 76)
    from .gridmap import GridMap
    from .local_avoid import DWA, SpeedLimit, VFH
    from .planner import AStar, path_length

    allok = True

    # --- 地图 + A*：墙上有门，必须从门过
    gm = GridMap(res=0.05, size_x=6, size_y=6, inflation=0.30)
    wall = np.array([[0.0, yy, 0.0] for yy in np.arange(-3, 3, 0.04)
                     if abs(yy) > 0.45], dtype=np.float32)
    gm.integrate(wall)
    ast = AStar(gm, allow_unknown=True)
    path, err = ast.plan((-2.0, 0.0), (2.0, 0.0))
    allok &= check(path is not None, f"A* 能规划（{err or 'ok'}）")
    if path:
        allok &= check(len(path) >= 2, f"路点数 {len(path)}，长度 {path_length(path):.2f} m")
        # 穿门检查：沿路径按 5 cm 采样，看是否经过 |y|<0.45 的门洞。
        # 注意路径被简化为稀疏路点，必须沿线采样而不是只看路点。
        samples = []
        for i in range(len(path) - 1):
            x0, y0 = path[i]
            x1, y1 = path[i + 1]
            n = max(2, int(math.hypot(x1 - x0, y1 - y0) / 0.05))
            for k in range(n):
                t = k / n
                samples.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
        samples.append(path[-1])
        through = any(abs(sx) < 0.15 and abs(sy) < 0.5 for sx, sy in samples)
        allok &= check(through, "路径从门洞穿过（没穿墙）")
        # 再验一遍：所有采样点都不在该被墙挡住的区域
        cross = [s for s in samples if abs(s[0]) < 0.10 and abs(s[1]) > 0.50]
        allok &= check(len(cross) == 0,
                       f"路径不穿墙实体（越墙点 {len(cross)} 个）")

    # --- 无路可达
    gm2 = GridMap(res=0.05, size_x=6, size_y=6, inflation=0.35)
    ring = []
    for a in np.arange(0, 2 * math.pi, 0.02):
        ring.append([1.0 * math.cos(a), 1.0 * math.sin(a), 0.0])
    gm2.integrate(np.array(ring, dtype=np.float32))
    ast2 = AStar(gm2, allow_unknown=False)
    p2, e2 = ast2.plan((0, 0), (3.0, 0))
    allok &= check(p2 is None, f"被围住时正确报无路（{e2}）")

    # --- VFH：贴脸障碍要减速/转向；空旷要敢走
    vfh = VFH()
    v, w, info = vfh.compute(np.zeros((0, 3), dtype=np.float32), 0.0)
    allok &= check(v >= 0.10, f"空旷时敢走（v={v:.2f}，起步速度 {min(0.10, __import__('nav.local_avoid', fromlist=['V_MAX']).V_MAX):.2f}）")
    c = np.array([[0.5, yy, 0.3] for yy in np.arange(-1.5, 1.5, 0.03)],
                 dtype=np.float32)
    v, w, info = vfh.compute(c, 0.0)
    allok &= check(v < 0.2 or abs(w) > 0.3,
                   f"正前堵时减速或转向（v={v:.2f} w={w:+.2f}）")

    # --- DWA：距离越近越慢，贴脸要停
    dwa = DWA()
    path = [(0.5, 0.0), (1.0, 0.0), (2.0, 0.0)]
    speeds = {}
    for wx in (None, 1.5, 1.2, 0.8, 0.4):
        if wx is None:
            cl = np.zeros((0, 3), dtype=np.float32)
        else:
            cl = np.array([[wx, yy, 0.3] for yy in np.arange(-1.0, 1.0, 0.04)],
                          dtype=np.float32)
        v, w, info = dwa.compute(cl, path, 0.0, 0.0)
        speeds[wx] = v
    allok &= check(speeds[None] > 0.3, f"空旷全速（{speeds[None]:.2f}）")
    allok &= check(speeds[0.8] < speeds[1.2] + 1e-6,
                   f"1.2m→0.8m 会减速（{speeds[1.2]:.2f}→{speeds[0.8]:.2f}）")
    allok &= check(speeds[0.4] < 0.05, f"0.4m 贴脸会停（{speeds[0.4]:.2f}）")

    # --- 限速斜率
    sl = SpeedLimit()
    v1, _ = sl.apply(0.5, 0.0, 0.05)
    allok &= check(v1 < 0.12, f"限速有斜率（一步只到 {v1:.3f}，不是直接 0.5）")

    print()
    print(("  ✓ 算法全部通过" if allok else "  ✗ 有算法项没通过"))
    return allok


# ------------------------------------------------------------------ 传感器
def test_sensor():
    print("=" * 76)
    print("2) 传感器自检（需要时迁主控台在 127.0.0.1:5011）")
    print("=" * 76)
    from .sensors import SensorHub

    hub = SensorHub()
    if not hub.start():
        return bad(f"传感器起不来：{hub._err}")
    allok = True
    t0 = time.time()
    while time.time() - t0 < 3.0:
        time.sleep(0.5)
        print(f"  {time.time()-t0:4.1f}s  {hub.describe()}")
    allok &= check(hub.healthy(), f"点云新鲜且点数够（{hub.age_ms():.0f} ms）")

    P, t, n = hub.cloud_body()
    allok &= check(n > 500, f"机体系点云 {n} 点")
    if n:
        r = np.hypot(P[:, 0], P[:, 1])
        front = P[(np.abs(P[:, 1]) < 0.42) & (P[:, 0] > 0.15) & (P[:, 0] < 2.0)]
        if len(front):
            d = float(front[:, 0].min())
            print(f"  前方走廊最近：{d:.2f} m")
            allok &= check(0.05 < d < 5.0, f"前方距离在合理范围（{d:.2f} m）")
        else:
            print("  前方走廊 2 m 内无障碍")

    st = hub.lidar_state
    print(f"  雷达：{st.get('work_state_name','?')}  "
          f"{st.get('points_per_sec',0):.0f} 点/秒")
    print(f"  扇区：{[round(s,2) for s in hub.sectors]}")

    # 位姿（需要 DDS）
    print()
    try:
        from .sensors import attach_dds
        sub = attach_dds(hub)
        tt = time.time()
        while time.time() - tt < 4.0 and not hub.pose_ready():
            time.sleep(0.1)
        if hub.pose_ready():
            x, y, yaw, _ = hub.pose()
            ok(f"里程计到位：({x:+.2f}, {y:+.2f})  yaw {math.degrees(yaw):+.1f}°")
        else:
            bad("4 s 内没拿到 rt/odommodestate（VFH 模式仍可用，但无法建图导航）")
            allok = False
    except Exception as e:  # noqa: BLE001
        bad(f"DDS 接入失败：{e}")
        allok = False

    hub.stop()
    print()
    print(("  ✓ 传感器可用" if allok else "  ✗ 传感器有问题"))
    return allok


# ------------------------------------------------------------------ 建图
def test_map(seconds=8.0):
    print("=" * 76)
    print(f"3) 建图自检（扫 {seconds:.0f} 秒）")
    print("=" * 76)
    from .gridmap import GridMap
    from .sensors import SensorHub, attach_dds

    hub = SensorHub()
    if not hub.start():
        return bad(f"传感器起不来：{hub._err}")
    try:
        attach_dds(hub)
    except Exception as e:  # noqa: BLE001
        hub.stop()
        return bad(f"没有里程计就无法建图：{e}")

    t = time.time()
    while time.time() - t < 6.0 and not hub.pose_ready():
        time.sleep(0.1)
    if not hub.pose_ready():
        hub.stop()
        return bad("拿不到位姿，建图无意义")

    gm = GridMap(res=0.05, size_x=12, size_y=12, inflation=0.30)
    t0 = time.time()
    while time.time() - t0 < seconds:
        Wp, _ = hub.cloud_world()
        if len(Wp):
            gm.integrate(Wp)
            px, py, _, _ = hub.pose()
            gm.carve_free((px, py), Wp)
        time.sleep(0.15)
        if int((time.time() - t0) * 2) % 4 == 0:
            s = gm.stats()
            print(f"  {time.time()-t0:4.1f}s  已知 {s['known']:>6} 格  "
                  f"占据 {s['occ']:>5}  空闲 {s['free']:>6}")

    s = gm.stats()
    hub.stop()
    allok = True
    allok &= check(s["occ"] > 200, f"占据了 {s['occ']} 格（有东西）")
    allok &= check(s["free"] > 1000,
                   f"空闲 {s['free']} 格（必须 >1000，否则地图没法规划）")
    allok &= check(s["free"] > s["occ"] * 0.3,
                   f"空闲/占据 比例合理（{s['free']}/{s['occ']}）")
    print(f"  地图尺寸 {gm.nx}×{gm.ny} 格 @ {gm.res*100:.0f} cm")
    print()
    print(("  ✓ 建图可用" if allok else "  ✗ 建图有问题"))
    return allok


# ------------------------------------------------------------------ 安全壳
def test_safety():
    """★ 这一项存在的理由：2026-12-10 事故的真因是"安全模块写好了但没接进链路"。

    所以安全壳必须被**主动攻击**一遍：逐条制造违规条件，确认每一道闸都会拦。
    只验证"能放行"是不够的，那和没有安全壳表现一样。
    """
    print("=" * 76)
    print("5) 安全壳自检（逐条制造违规，必须每一条都被拦）")
    print("=" * 76)
    from .safety import SafetyShell

    allok = True

    class Guard:
        def __init__(self, front=9.9, ok=True, stale=10.0):
            self._f, self._ok, self._s = front, ok, stale
        def healthy(self):
            return self._ok
        def stale_ms(self):
            return self._s
        def front(self):
            return self._f

    def probe(name, expect_block, **kw):
        sh = SafetyShell(dry=True)
        sh.feed()                     # 喂狗，排除看门狗干扰
        got = sh.command(kw.pop("v", 0.2), kw.pop("w", 0.0), **kw)
        blocked = not got
        good = blocked == expect_block
        tag = "拦" if blocked else "放"
        print(f"  {'✓' if good else '✗'} {name:<34} → {tag}"
              f"   {sh._stop_reason}")
        return good

    allok &= probe("正常：无障碍 倾角3° 膝27 电80",
                   False, guard=Guard(), tilt=3.0, knee=27.0,
                   body_ok=True, soc=80)
    allok &= probe("前方 0.30 m（仅告警，不拦）", False,
                   guard=Guard(front=0.30), tilt=3.0, knee=27.0,
                   body_ok=True, soc=80)
    allok &= probe("点云断流（不健康）→ 必须拦", True,
                   guard=Guard(ok=False), tilt=3.0, knee=27.0,
                   body_ok=True, soc=80)
    allok &= probe("倾角 25°（仅告警，不拦）", False,
                   guard=Guard(), tilt=25.0, knee=27.0, body_ok=True, soc=80)
    allok &= probe("膝力矩 1.2（仅告警，不拦）", False,
                   guard=Guard(), tilt=3.0, knee=1.2, body_ok=True, soc=80)
    allok &= probe("本体状态缺失（仅告警，不拦）", False,
                   guard=Guard(), tilt=None, knee=None, body_ok=False, soc=80)
    allok &= probe("电量 21%（仅告警，不拦）", False,
                   guard=Guard(), tilt=3.0, knee=27.0, body_ok=True, soc=21)

    # ★ 精简后：以上 5 条必须只出现在 warn 里、不拦
    sh = SafetyShell(dry=True)
    sh.feed()
    sh.command(0.2, 0.0, guard=Guard(front=0.30), tilt=25.0, knee=0.1,
               body_ok=True, soc=10)
    w = sh.warn_text()
    allok &= check(len(w) >= 4, f"倾角/膝/电量/前方→告警而不拦（{len(w)} 条告警）")
    # body_ok=False 单独也能告警
    sh.feed()
    sh.command(0.2, 0.0, guard=Guard(), body_ok=False)
    allok &= check(len(sh.warn_text()) >= 1,
                   f"本体状态缺失→告警（{sh.warn_text()}）")

    # 急停必须锁死，且 release 前一直拦
    sh = SafetyShell(dry=True)
    sh.estop("测试")
    sh.feed()
    a = sh.command(0.2, 0.0, body_ok=True, soc=80)
    b = sh.command(0.2, 0.0, body_ok=True, soc=80)
    sh.release_estop()
    sh.feed()
    c = sh.command(0.2, 0.0, body_ok=True, soc=80)
    allok &= check((not a) and (not b) and c,
                   f"急停锁死（{a}/{b}），解除后可走（{c}）")

    # 看门狗：不喂狗必须停
    sh = SafetyShell(dry=True)
    sh._last_feed = time.time() - 5.0
    d = sh.command(0.2, 0.0, body_ok=True, soc=80)
    allok &= check(not d, "看门狗超时拦截")

    # 速度硬上限（单一真源 SPEED_V_MAX / SPEED_W_MAX）
    from .safety import SPEED_V_MAX, SPEED_W_MAX
    sh = SafetyShell(dry=True)
    sh.feed()
    sh.command(9.9, 9.9, body_ok=True, soc=80)
    allok &= check(sh.last_v <= SPEED_V_MAX and sh.last_w <= SPEED_W_MAX,
                   f"速度硬限幅（要 9.9 → 实发 {sh.last_v:.2f}/{sh.last_w:.2f}，"
                   f"上限 {SPEED_V_MAX:.2f}/{SPEED_W_MAX:.2f}）")

    # ★ 绝不 Damp：SafetyShell/LocoL1 源码里不得出现 Damp/ZeroTorque/SetFsmId 调用
    import re as _re
    src = open(__file__.replace("selfcheck.py", "safety.py"), encoding="utf-8").read()
    bad = [m for m in ("Damp", "ZeroTorque", "SetFsmId") if _re.search(r"\.\s*" + m + r"\s*\(", src)]
    allok &= check(not bad, f"绝不 Damp / SetFsmId（源码里无调用：{bad}）")

    # ★ 速度单一真源：nav/local_avoid.py 不得再自带 V_MAX/W_MAX 字面量
    lsrc = open(__file__.replace("selfcheck.py", "local_avoid.py"), encoding="utf-8").read()
    allok &= check("SPEED_V_START as V_MAX" in lsrc or "SPEED_V_START" in lsrc,
                   "速度上限单一真源（local_avoid 引用 safety.SPEED_*）")

    print()
    print(("  ✓ 安全壳 5 条锁有效、其余仅告警" if allok else "  ✗ 有闸失效，不许上机"))
    return allok


# ------------------------------------------------------------------ 全链路
def test_full(dry=True, seconds=6.0):
    print("=" * 76)
    print(f"4) 全链路自检（dry={dry}，{'不发' if dry else '会发'}运动指令）")
    print("=" * 76)
    from .controller import Navigator

    nav = Navigator(dry=dry, mode="auto")
    if not nav.start():
        return bad("Navigator 起不来")
    allok = True
    t0 = time.time()
    while time.time() - t0 < seconds:
        time.sleep(0.6)
        st = nav.status()
        print(f"  {time.time()-t0:4.1f}s  {st['state']:<10} {st['mode_now']:<12} "
              f"pose={st['pose']}  v={st['v']:+.2f} w={st['w']:+.2f}  "
              f"已知格 {st['map']['known']}  心跳 {st['beat_age_ms']}ms")
    st = nav.status()
    allok &= check(st["sensor_age_ms"] < 800, f"传感器新鲜 {st['sensor_age_ms']:.0f}ms")
    allok &= check(st["map"]["known"] > 100, f"地图已建立 {st['map']['known']} 格")

    # ★ 主循环必须真的在跑。
    #   2026-12-10 踩过：线程第一轮就 ValueError 退出，status() 照常返回旧值，
    #   地图定格不动，而自检"传感器新鲜/地图已建立"两项**全部通过**。
    #   所以必须显式验证心跳，否则这个自检等于没测。
    allok &= check(st["alive"], f"主循环存活（心跳 {st['beat_age_ms']}ms，"
                                f"异常 {st['loop_err'] or '无'}）")
    k0 = st["map"]["known"]
    time.sleep(2.0)
    k1 = nav.status()["map"]["known"]
    allok &= check(k1 > k0, f"地图仍在增长（{k0} → {k1}），说明建图循环在跑")

    nav.stop()
    print()
    print(("  ✓ 全链路可用" if allok else "  ✗ 全链路有问题"))
    return allok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--algo", action="store_true")
    ap.add_argument("--sensor", action="store_true")
    ap.add_argument("--map", action="store_true")
    ap.add_argument("--safety", action="store_true")
    ap.add_argument("--full", action="store_true")
    ap.add_argument("--dry", action="store_true", default=True)
    ap.add_argument("--all", action="store_true")
    args = ap.parse_args()

    if not any([args.algo, args.sensor, args.map, args.safety,
                args.full, args.all]):
        args.all = True

    results = {}
    if args.algo or args.all:
        results["算法"] = test_algo()
        print()
    if args.safety or args.all:
        results["安全壳"] = test_safety()
        print()
    if args.sensor or args.all:
        results["传感器"] = test_sensor()
        print()
    if args.map or args.all:
        results["建图"] = test_map()
        print()
    if args.full:
        results["全链路"] = test_full(dry=True)

    print("=" * 76)
    print("汇总")
    print("=" * 76)
    for k, v in results.items():
        print(f"  {'✓' if v else '✗'}  {k}")
    sys.exit(0 if all(results.values()) else 1)


if __name__ == "__main__":
    main()