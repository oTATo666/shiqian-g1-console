# -*- coding: utf-8 -*-
"""接待状态机：站起来 → 走到点位 → 打招呼 → 听 → 摆动作 → 打小票 → 循环。

设计原则：**每一步都可单独执行、单独验收**。
  现场出问题时不需要重跑整条流程，哪个环节坏了跑哪个子命令（见 __main__.py）。
  `--dry-run` 走完全相同的代码路径，只把 DDS 指令换成打印。
"""
from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional

from . import config, nlu, poses
from .receipt import Printer
from .robot import G1Link
from .upperbody import UpperBodyPlayer

STATES = ["准备", "起身", "就位", "打招呼", "聆听", "回应", "小票", "送别", "结束"]


@dataclass
class Ctx:
    cfg: config.ServeCfg
    dry_run: bool = False
    on_state: Optional[Callable[[str], None]] = None
    on_log: Optional[Callable[[str], None]] = None


class Reception:
    def __init__(self, ctx: Ctx):
        self.cfg = ctx.cfg
        self.dry_run = ctx.dry_run
        self._on_state = ctx.on_state or (lambda s: None)
        self._on_log = ctx.on_log or (lambda s: None)
        self.robot = G1Link(self.cfg.iface, dry_run=self.dry_run, log=self.log)
        self.arm = UpperBodyPlayer(
            self.cfg.iface, dry_run=self.dry_run,
            kp_scale=self.cfg.kp_scale, speed=self.cfg.pose_speed, log=self.log)
        self.listener = nlu.Listener(self.cfg.asr_backend, log=self.log,
                                     script=self.cfg.script_lines)
        self.printer = Printer(self.cfg.printer_mode, self.cfg.printer_target, log=self.log)
        self._abort = threading.Event()
        self.served = 0

    # ------------------------------------------------------------ 小工具
    def log(self, msg: str) -> None:
        print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)
        self._on_log(msg)

    def state(self, s: str) -> None:
        self.log(f"── {s} ──")
        self._on_state(s)

    def abort(self) -> None:
        self._abort.set()
        try:
            self.arm.estop()
        except Exception:  # noqa: BLE001
            pass
        try:
            self.robot.stop_walk()
        except Exception:  # noqa: BLE001
            pass

    def _guard(self) -> bool:
        ok, msg = self.robot.safety_check()
        if not ok:
            self.log(f"⛔ 安全检查未通过：{msg}")
            self.abort()
        return ok

    # ------------------------------------------------------------ 阶段
    def prepare(self) -> None:
        self.state("准备")
        self.robot.connect()
        if not self.dry_run:
            if not self.robot.ensure_ai():
                raise RuntimeError("机器人不在 ai 运控模式，腿没有平衡，不能下地")
        self.arm.connect()
        self.log("动作库：" + "、".join(f"{k}({v['label']})" for k, v in poses.load_library().items()))

    def stand(self) -> None:
        self.state("起身")
        if not self.robot.stand(kind=self.cfg.stand_kind):
            raise RuntimeError("起身失败——先确认：地面平、周围 1.5 m 无人、机器人不是躺在软垫上")

    def walk_in(self) -> None:
        self.state("就位")
        if self.cfg.walk_meters:
            if not self._guard():
                return
            self.robot.walk_distance(self.cfg.walk_meters, speed=self.cfg.walk_speed)
            return
        route = self.cfg.walk_route or []
        if not route:
            self.log("walk_route 为空：原地接待，不走动")
            return
        for vx, vy, wz, dur in route:
            if self._abort.is_set() or not self._guard():
                return
            self.robot.walk(vx, vy, wz, duration=float(dur))
        self.robot.stop_walk()

    def greet(self) -> None:
        self.state("打招呼")
        self.arm.activate(ramp_s=self.cfg.ramp_in_s)
        # 说话和动作并行：先起手，再开口
        t = threading.Thread(target=self.robot.say,
                             args=(self.cfg.greet_text,), kwargs={"wait": False},
                             daemon=True)
        t.start()
        self.arm.play_pose("wave")
        t.join(timeout=15)

    def listen(self) -> str:
        self.state("聆听")
        self.robot.led(0, 60, 255)      # 蓝灯 = 在听（如果灯效可用）
        text = self.listener.listen("请对观众说话（或直接打字）")
        self.robot.led(0, 0, 0)
        return text or ""

    def respond(self, text: str) -> dict:
        self.state("回应")
        it = nlu.match(text)
        self.log(f"意图：{it['id']}（{it['tag']}）→ 动作 {it['pose']}")
        t = threading.Thread(target=self.robot.say, args=(it["reply"],),
                             kwargs={"wait": False}, daemon=True)
        t.start()
        self.arm.play_pose(it["pose"])
        t.join(timeout=20)
        return it

    def print_receipt(self, intent: dict, said: str) -> None:
        self.state("小票")
        r = nlu.make_receipt(self.cfg.school, intent["tag"], said, self.cfg.blessing)
        self.printer.print(r)

    def farewell(self) -> None:
        self.state("送别")
        self.arm.play_pose("wave")
        self.arm.release(ramp_s=self.cfg.ramp_out_s)

    def shutdown(self) -> None:
        self.state("结束")
        try:
            self.arm.release(ramp_s=1.0)
        except Exception:  # noqa: BLE001
            pass
        self.robot.stop_walk()

    # ------------------------------------------------------------ 主循环
    def run(self) -> None:
        try:
            self.prepare()
            self.stand()
            self.walk_in()
            self.greet()
            while not self._abort.is_set():
                said = self.listen()
                if said.strip().lower() in ("q", "quit", "exit", "退出"):
                    break
                if self._abort.is_set():
                    break
                it = self.respond(said)
                self.print_receipt(it, said)
                self.served += 1
                self.log(f"已完成第 {self.served} 位")
                if self.cfg.max_guests and self.served >= self.cfg.max_guests:
                    break
                if not self._guard():
                    break
                # 下一位：回到打招呼
                self.arm.play_pose("open_arms")
            self.farewell()
        except KeyboardInterrupt:
            self.log("收到 Ctrl-C，急停并交还运控")
            self.abort()
        finally:
            self.shutdown()
