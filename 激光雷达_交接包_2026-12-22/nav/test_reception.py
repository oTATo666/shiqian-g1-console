# -*- coding: utf-8 -*-
"""导演层离线自检：用假 Navigator 把剧本整套跑一遍，不碰硬件、不碰 bridge。

为什么必须有这个
----------------
剧本是"现场才跑"的东西。如果它本身有死循环、步进错位、
loop 回不去、abort 停不下来，会浪费现场最宝贵的时间。
这些都能在没有机器人的时候测出来，所以先测。

测什么
------
1. 每一步都被执行（顺序正确）
2. loop 能回到第一步
3. goto 能等到 arrived 再往下走
4. wait_guest 超时会放弃（不死等）
5. abort 能立刻停下来
6. goto 目标不存在时不崩、不卡
"""
from __future__ import annotations

import time

from nav.reception import ReceptionDirector, Script, Station


class FakeNav:
    """假 Navigator：只实现导演层用到的接口。"""

    def __init__(self, arrive_after=0.3):
        self.arrive_after = arrive_after
        self.goals = []
        self.cancels = 0
        self.vels = []
        self._goal_t = 0.0
        self._state = "idle"
        self._pos = (0.0, 0.0, 0.0)

        class _Hub:
            def pose(inner):
                return (0.0, 0.0, 0.0, time.time())

        self.hub = _Hub()

    def set_goal(self, x, y, name=""):
        self.goals.append((x, y, name))
        self._goal_t = time.time()
        self._state = "navigating"

    def set_velocity(self, v, w):
        self.vels.append((v, w))

    def cancel(self):
        self.cancels += 1
        self._state = "idle"

    def status(self):
        if self._state == "navigating" and time.time() - self._goal_t > self.arrive_after:
            self._state = "arrived"
        return dict(state=self._state, msg="", v=0.0, w=0.0)


def case(name, fn):
    try:
        ok, detail = fn()
    except Exception as e:  # noqa: BLE001
        ok, detail = False, f"{type(e).__name__}: {e}"
    print(f"  {'✓' if ok else '✗'} {name:<30} {detail}")
    return ok


def main():
    print("=" * 70)
    print("  导演层离线自检（假 Navigator，不碰硬件）")
    print("=" * 70)
    allok = True

    # ---- 1) 顺序执行 + loop ----
    def t_sequence():
        nav = FakeNav(arrive_after=0.05)
        d = ReceptionDirector(nav, dry=True, log=lambda m: None)
        d.stations = {"A": Station("A", 1, 0), "B": Station("B", 2, 1)}
        d.script = Script([
            {"do": "goto", "station": "A", "timeout": 5},
            {"do": "say", "text": "hi"},
            {"do": "goto", "station": "B", "timeout": 5},
            {"do": "loop"},
        ], "t1")
        seen = []
        d.on_step = lambda i, s: seen.append(s.get("do"))
        d.start()
        t0 = time.time()
        while time.time() - t0 < 4.0 and len(seen) < 8:
            time.sleep(0.05)
        d.abort()
        want = ["goto", "say", "goto", "loop", "goto", "say"]
        got = seen[:6]
        return got == want, f"执行序列 {got}"

    allok &= case("顺序执行 + loop 回第一步", t_sequence)

    # ---- 2) goto 等到 arrived ----
    def t_arrive():
        nav = FakeNav(arrive_after=0.3)
        d = ReceptionDirector(nav, dry=True, log=lambda m: None)
        d.stations = {"A": Station("A", 1, 0)}
        # 用 wait 占住第二步，让第一步的 goto 有时间看到 arrived
        d.script = Script([{"do": "goto", "station": "A", "timeout": 5},
                           {"do": "wait", "seconds": 2.0}], "t2")
        d.start()
        time.sleep(1.2)
        ok = len(nav.goals) == 1 and nav.goals[0][2] == "A"
        d.abort()
        return ok, f"设目标 {nav.goals}"

    allok &= case("goto 用站点名设目标", t_arrive)

    # ---- 3) goto 超时会放弃 ----
    def t_timeout():
        nav = FakeNav(arrive_after=99)      # 永远到不了
        d = ReceptionDirector(nav, dry=True, log=lambda m: None)
        d.stations = {"A": Station("A", 1, 0)}
        d.script = Script([{"do": "goto", "station": "A", "timeout": 0.5},
                           {"do": "wait", "seconds": 2.0}], "t3")
        d.start()
        time.sleep(1.5)
        st = d.status()
        ok = nav.cancels >= 1 and st["state"] != "error"
        d.abort()
        return ok, f"cancel {nav.cancels} 次，state={st['state']}"

    allok &= case("goto 超时放弃（不死等）", t_timeout)

    # ---- 4) wait_guest 无视觉时快速通过 ----
    def t_guest_dry():
        nav = FakeNav()
        d = ReceptionDirector(nav, dry=True, log=lambda m: None)
        d.stations = {}
        # 用 wait 占住第二步，避免 stop 太快导致测不出 wait_guest 的耗时
        d.script = Script([{"do": "wait_guest", "timeout": 60},
                           {"do": "wait", "seconds": 2.0}], "t4")
        t0 = time.time()
        d.start()
        # 等到第 2 步（说明 wait_guest 已通过）
        while time.time() - t0 < 3.0:
            if d.status()["step"] >= 1:
                break
            time.sleep(0.05)
        el = time.time() - t0
        d.abort()
        return el < 2.0, f"耗时 {el:.2f}s（不该等满 60s）"

    allok &= case("无视觉时 wait_guest 不等死", t_guest_dry)

    # ---- 5) wait_guest 有视觉时按检测结果 ----
    def t_guest_vision():
        nav = FakeNav()
        d = ReceptionDirector(nav, dry=True, log=lambda m: None)
        d.stations = {}
        d.script = Script([{"do": "wait_guest", "timeout": 30},
                           {"do": "wait", "seconds": 2.0}], "t5")
        hits = {"n": 0}

        def det():
            hits["n"] += 1
            return hits["n"] > 3          # 第 4 次才开始算"有人"

        d.guest_present = det
        t0 = time.time()
        d.start()
        while time.time() - t0 < 3.0:
            if d.status()["step"] >= 1:
                break
            time.sleep(0.05)
        el = time.time() - t0
        d.abort()
        return el < 2.0 and d.n_guests == 1, f"{el:.2f}s 访客计数 {d.n_guests}"

    allok &= case("有视觉时按检测触发", t_guest_vision)

    # ---- 6) abort 立刻停 ----
    def t_abort():
        nav = FakeNav(arrive_after=99)
        d = ReceptionDirector(nav, dry=True, log=lambda m: None)
        d.stations = {"A": Station("A", 1, 0)}
        d.script = Script([{"do": "goto", "station": "A", "timeout": 60},
                           {"do": "stop"}], "t6")
        d.start()
        time.sleep(0.3)
        d.abort("测试中止")
        time.sleep(0.4)
        st = d.status()
        ok = st["state"] == "idle" and nav.cancels >= 1
        return ok, f"state={st['state']} cancel={nav.cancels}"

    allok &= case("abort 立刻停下并 cancel", t_abort)

    # ---- 7) 站点不存在不卡死 ----
    def t_missing():
        nav = FakeNav()
        d = ReceptionDirector(nav, dry=True, log=lambda m: None)
        d.stations = {"A": Station("A", 1, 0)}
        d.script = Script([{"do": "goto", "station": "不存在"},
                           {"do": "stop"}], "t7")
        d.start()
        time.sleep(0.8)
        st = d.status()
        d.abort()
        return st["state"] in ("done", "idle"), f"state={st['state']}（没卡住）"

    allok &= case("站点不存在时跳过不卡死", t_missing)

    # ---- 8) 静态检查能抓到错误 ----
    def t_validate():
        s = Script([{"do": "goto", "station": "X"},
                    {"do": "fly"},
                    {"do": "loop"},
                    {"do": "say"}], "t8")
        errs, warns = s.validate({"A"})
        # 站点不存在 + 未知动作 + loop 不在末尾 = 3 个错误
        return len(errs) == 3, f"抓到 {len(errs)} 个错误（期望 3）"

    allok &= case("静态检查抓错", t_validate)

    # ---- 9) 没有 loop 只是警告，不算错误 ----
    def t_warn_only():
        s = Script([{"do": "say", "text": "只跑一次"},
                    {"do": "wait", "seconds": 1}], "t9")
        errs, warns = s.validate(set())
        return len(errs) == 0 and len(warns) == 1, \
            f"错误 {len(errs)} 警告 {len(warns)}（期望 0/1）"

    allok &= case("无 loop 只警告不当错误", t_warn_only)

    # ---- 10) 剧本跑完必须落 done ----
    def t_done_natural():
        """★ 这是 P0-5 演练里实际踩到的坑：8 步全走完，state 却还是 running。
        现场后果是"界面永远显示运行中"，人不敢关机也不敢再点开始。
        """
        nav = FakeNav(arrive_after=0.02)
        d = ReceptionDirector(nav, dry=True, log=lambda m: None)
        d.stations = {"A": Station("A", 1, 0)}
        d.script = Script([{"do": "say", "text": "byebye"}], "t10")
        d.start()
        t0 = time.time()
        while time.time() - t0 < 3.0:
            if d.status()["state"] in ("done", "error", "idle"):
                break
            time.sleep(0.05)
        st = d.status()
        return st["state"] == "done", f"state={st['state']}（期望 done）"

    allok &= case("剧本跑完落 done", t_done_natural)

    # ---- 11) stop 步也要落 done，不能停在 running ----
    def t_done_by_stop():
        """stop 步和人工 abort 都会 _stop.set()，但终态必须不同：
        stop = 剧本自己正常结束 → done；abort = 人喊停 → idle。
        """
        nav = FakeNav(arrive_after=0.02)
        d = ReceptionDirector(nav, dry=True, log=lambda m: None)
        d.stations = {"A": Station("A", 1, 0)}
        d.script = Script([{"do": "say", "text": "hi"},
                           {"do": "stop"}], "t11")
        d.start()
        t0 = time.time()
        while time.time() - t0 < 3.0:
            if d.status()["state"] in ("done", "error", "idle"):
                break
            time.sleep(0.05)
        st = d.status()
        return st["state"] == "done", f"state={st['state']}（stop 步应为 done）"

    allok &= case("stop 步落 done 不是 running", t_done_by_stop)

    print()
    print(("  ✓ 导演层全部通过" if allok else "  ✗ 导演层有问题"))
    return allok


if __name__ == "__main__":
    import sys
    sys.exit(0 if main() else 1)