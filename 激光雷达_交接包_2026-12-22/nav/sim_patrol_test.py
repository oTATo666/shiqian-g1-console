# -*- coding: utf-8 -*-
"""Phase 6：纯电脑 2D 仿真闭环验收门禁（7 大场景 100% 必过，零真机指令）

严格验证总改造方案第 3 节 Phase 6 规定的全部 7 个必过场景：
  1. 鼠标虚拟线解析平滑化 → 模拟沿线以 vx ≤ 0.20 m/s、vy = 0、软斜坡平稳走完并停稳待命；
  2. 路线存档为 route_1 ~ route_6，依序重复执行 1 → 2 → 3 → 4 → 5 → 6 完整闭环；
  3. 模拟行走至路线 3 中途触发暂停/急停 → 自动落盘断点 → 重启后【从断点续跑】无缝接续剩馀路线；
  4. 重复跑已存路线时，中途突增静态障碍物与迎面移动行人 → 准确绕行并平滑切回原线；
  5. 模拟死胡同完全堵死 → 触发 RECOVERY 后安全原地停稳待命，不硬挤、不原地打转；
  6. 验证 voice_enabled=False（默认）全程零语音下发，开启开关后正常触发播报；
  7. 模拟无线断流 >800ms / 电量 <12% / 越界 → 立刻触发 StopMove（绝不对站立承重态发 Damp(1)）。
"""
from __future__ import annotations

import math
import os
import tempfile
import time
import unittest

import numpy as np

from nav.controller import Navigator
from nav.route_manager import PatrolEngine, RouteManager, parse_virtual_line
from nav.safety import DAMP_FORBID_KNEE, MIN_SOC, can_damp_safe
from nav.voice_gate import VoiceGate


class SimLocoSDK:
    """高保真 L1 固件仿真桩：记录全部 SetVelocity / StopMove / SetBalanceMode / SetFsmId 调用。"""

    def __init__(self, fsm_id: int = 200):
        self.fsm_id = fsm_id
        self.velocity_cmds = []   # (vx, vy, wz, duration)
        self.move_cmds = []
        self.balance_modes = []
        self.fsm_sets = []
        self.stops = 0
        self.last_vx = 0.0
        self.last_wz = 0.0

    def GetFsmId(self):
        return 0, self.fsm_id

    def SetFsmId(self, target):
        self.fsm_sets.append(int(target))
        self.fsm_id = int(target)
        return 0

    def SetBalanceMode(self, mode):
        self.balance_modes.append(int(mode))
        return 0

    def GetSwingHeight(self):
        return 0, 0.08

    def SetVelocity(self, vx, vy, wz, duration=0.6):
        self.velocity_cmds.append((float(vx), float(vy), float(wz), float(duration)))
        self.last_vx = float(vx)
        self.last_wz = float(wz)
        return 0

    def Move(self, vx, vy, wz, continous_move=False):
        self.move_cmds.append((float(vx), float(vy), float(wz), bool(continous_move)))
        return 0

    def StopMove(self):
        self.stops += 1
        self.last_vx = 0.0
        self.last_wz = 0.0
        return 0


class Sim2DWorld:
    """轻量 2D 运动学与激光点云仿真器（纯电脑闭环，零真机指令）。"""

    def __init__(self, profile: str = "outdoor_test"):
        self.sdk = SimLocoSDK(fsm_id=200)
        self.nav = Navigator(dry=False, profile=profile, map_size=16.0)
        self.nav.l1._loco = self.sdk
        self.nav.l1._inited = True
        self.nav.l1.dry = False
        self.nav.shell.dry = False
        self.nav.dry = False
        # 预填已知空闲区域便于快速仿真，墙体和动态障碍由点云实时写入
        self.nav.gm.logodds.fill(-2.0)
        self.nav.gm._dirty = True
        self.nav.arrive_tol = 0.25
        self.nav.arrive_min_move = 0.03

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.sim_t = 1000.0
        self.soc = 85.0
        self.tilt = 1.5
        self.knee = 12.0
        self.upright = True
        self.static_boxes = []   # [(x0, y0, x1, y1), ...]
        self.pedestrians = []    # [{"x":..,"y":..,"vx":..,"vy":..,"r":0.18}, ...]
        self.room_half = 3.8
        self.nav._map_every = 0.25

    def _synth_cloud_body(self) -> np.ndarray:
        pts_w = []
        # 房间四周墙（520 点全部在 r<5.4m 内，保证传感器健康判据 >=300 点）
        rh = self.room_half
        for s in np.linspace(-rh, rh, 130):
            pts_w.append([rh, s, 0.5])
            pts_w.append([-rh, s, 0.5])
            pts_w.append([s, rh, 0.5])
            pts_w.append([s, -rh, 0.5])
        # 静态障碍箱
        for (x0, y0, x1, y1) in self.static_boxes:
            for xx in np.linspace(x0, x1, max(4, int((x1 - x0) / 0.05) + 1)):
                for yy in np.linspace(y0, y1, max(4, int((y1 - y0) / 0.05) + 1)):
                    pts_w.append([xx, yy, 0.5])
        # 动态行人圆盘
        for ped in self.pedestrians:
            pr = ped.get("r", 0.18)
            for a in np.linspace(0, 2 * math.pi, 24, endpoint=False):
                pts_w.append([ped["x"] + pr * math.cos(a), ped["y"] + pr * math.sin(a), 0.5])

        W = np.asarray(pts_w, dtype=np.float32)
        dx = W[:, 0] - self.x
        dy = W[:, 1] - self.y
        c, s = math.cos(-self.yaw), math.sin(-self.yaw)
        bx = dx * c - dy * s
        by = dx * s + dy * c
        return np.stack([bx, by, W[:, 2]], axis=1).astype(np.float32)

    def inject(self, now: float = None, cloud_override=None):
        ts = float(now if now is not None else time.time())
        body = dict(
            roll=self.tilt,
            pitch=0.5,
            yaw=math.degrees(self.yaw),
            ax=0.0,
            ay=0.0,
            az=9.8 if self.upright else 1.0,
            upright=self.upright,
            knee_tau=self.knee,
            soc=self.soc,
        )
        cloud = cloud_override if cloud_override is not None else self._synth_cloud_body()
        self.nav.hub.inject_sim_state(
            cloud_body=cloud,
            pose=(self.x, self.y, self.yaw),
            body_data=body,
            now=ts,
        )

    def step(self, dt: float = 0.05, patrol: PatrolEngine = None):
        # 推进动态行人（模拟持续时间与真实时钟同步推进）
        for ped in self.pedestrians:
            ped["x"] += ped.get("vx", 0.0) * dt
            ped["y"] += ped.get("vy", 0.0) * dt
        self.sim_t += dt
        now = time.time()
        # 同步推进重规划与恢复计时，让高速仿真 loop 与真实时钟节拍一致
        self.nav._replan_t -= dt
        if self.nav._recovery_until > 0:
            self.nav._recovery_until -= dt
        if self.nav._yield_since > 0:
            self.nav._yield_since -= dt
        if self.nav._progress_t > 0:
            self.nav._progress_t -= dt
        self.inject(now=now)
        self.nav._one_iter(now - dt, self.nav._dwa_fail, self.nav._vfh_until, now=now)
        # 按 L1 实际收到的 (vx, wz) 推进 2D 运动学（vy 恒为 0）
        vx = self.sdk.last_vx
        wz = self.sdk.last_wz
        self.x += vx * math.cos(self.yaw) * dt
        self.y += vx * math.sin(self.yaw) * dt
        self.yaw = (self.yaw + wz * dt + math.pi) % (2.0 * math.pi) - math.pi
        if patrol is not None:
            patrol.tick()

    def min_dist_to_boxes(self) -> float:
        best = 99.0
        for (x0, y0, x1, y1) in self.static_boxes:
            cx = max(x0, min(self.x, x1))
            cy = max(y0, min(self.y, y1))
            best = min(best, math.hypot(self.x - cx, self.y - cy))
        return best


class TestSimPatrol7Scenarios(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.rm = RouteManager(
            routes_dir=os.path.join(self._tmp.name, "routes"),
            checkpoints_dir=os.path.join(self._tmp.name, "checkpoints"),
        )

    def tearDown(self):
        self._tmp.cleanup()

    # ------------------------------------------------------------------ 场景 1
    def test_scenario_1_virtual_line_gentle_walk_and_park(self):
        """场景 1：滑鼠虚拟线解析平滑化 → vx≤0.20, vy=0, 软斜坡走完并停稳待命。"""
        sim = Sim2DWorld(profile="outdoor_test")
        sim.inject()
        # 模拟带轻微手抖的滑鼠绘制折线（从 (0,0) 到 (1.6, 0.3)）
        raw_line = [
            [0.0, 0.0], [0.2, 0.04], [0.4, -0.02], [0.6, 0.06],
            [0.9, 0.12], [1.2, 0.22], [1.6, 0.30],
        ]
        parsed = parse_virtual_line(raw_line, gridmap=sim.nav.gm, sample_step=0.45)
        self.assertTrue(parsed["ok"], f"虚拟线解析应通过: {parsed}")
        ok, res = self.rm.save_route("draft_1", parsed["waypoints"], name="手绘测试线", parse=False)
        self.assertTrue(ok)

        vg = VoiceGate(enabled=False)
        pe = PatrolEngine(sim.nav, route_manager=self.rm, voice_gate=vg, settle_s=0.0, arm_reset_s=0.0)
        ok_s, msg_s = pe.start_queue(["draft_1"], loop_mode="once", run_async=False)
        self.assertTrue(ok_s, msg_s)

        for _ in range(420):
            sim.step(dt=0.05, patrol=pe)
            if pe.state == "idle":
                break

        self.assertEqual(pe.state, "idle", f"应走完并停稳待命，现态={pe.state} pose=({sim.x:.2f},{sim.y:.2f})")
        self.assertLess(math.hypot(sim.x - 1.6, sim.y - 0.30), 0.35)
        self.assertGreater(len(sim.sdk.velocity_cmds), 10)
        # 校验速度边界、零横移、短时 SetVelocity 与软斜坡
        max_vx = max(c[0] for c in sim.sdk.velocity_cmds)
        max_vy = max(abs(c[1]) for c in sim.sdk.velocity_cmds)
        self.assertLessEqual(max_vx, sim.nav.v_max_cfg + 1e-6, f"最大线速应 <={sim.nav.v_max_cfg} m/s，实测 {max_vx}")
        self.assertEqual(max_vy, 0.0, "常态巡航横移 vy 必须恒为 0")
        self.assertEqual(len(sim.sdk.move_cmds), 0, "严禁使用 Move(..., continous_move=True)")
        # 验证相邻两帧非停步加速不超过软斜坡上限
        diffs = [abs(sim.sdk.velocity_cmds[i][0] - sim.sdk.velocity_cmds[i - 1][0])
                 for i in range(1, len(sim.sdk.velocity_cmds))]
        self.assertLess(max(diffs), 0.08, "不得存在阶跃急加速/急刹")
        # 终点自动 StopMove + BalanceMode(0) 且绝不发 Damp(1)
        self.assertGreaterEqual(sim.sdk.stops, 1)
        self.assertEqual(sim.sdk.balance_modes[-1], 0)
        self.assertNotIn(1, sim.sdk.fsm_sets)

    # ------------------------------------------------------------------ 场景 2
    def test_scenario_2_routes_1_to_6_patrol_queue(self):
        """场景 2：存档 route_1 ~ route_6，依序完整执行 1 → 2 → 3 → 4 → 5 → 6 闭环。"""
        sim = Sim2DWorld(profile="outdoor_test")
        sim.inject()
        ring_pts = [
            [(0.0, 0.0), (0.6, 0.0)],
            [(0.6, 0.0), (1.1, 0.4)],
            [(1.1, 0.4), (1.1, 1.0)],
            [(1.1, 1.0), (0.5, 1.2)],
            [(0.5, 1.2), (0.0, 0.8)],
            [(0.0, 0.8), (0.0, 0.0)],
        ]
        q = []
        for idx, pts in enumerate(ring_pts, 1):
            rid = f"route_{idx}"
            ok, _ = self.rm.save_route(rid, pts, name=f"巡逻线{idx}", parse=False)
            self.assertTrue(ok)
            q.append(rid)

        pe = PatrolEngine(sim.nav, route_manager=self.rm, voice_gate=VoiceGate(False), settle_s=0.0, arm_reset_s=0.0)
        ok, _ = pe.start_queue(q, loop_mode="once", run_async=False)
        self.assertTrue(ok)

        for _ in range(1200):
            sim.step(dt=0.05, patrol=pe)
            if pe.state == "idle":
                break

        self.assertEqual(pe.state, "idle", f"未完成 1..6 巡逻，停在 {pe.status()}")
        self.assertEqual(pe.completed_routes, q)
        self.assertEqual(pe.cycles_done, 1)

    # ------------------------------------------------------------------ 场景 3
    def test_scenario_3_checkpoint_pause_restart_and_resume(self):
        """场景 3：行走至路线 3 中途暂停/急停 → 自动落盘断点 → 重启引擎后从断点无缝续跑剩馀路线。"""
        sim = Sim2DWorld(profile="outdoor_test")
        sim.inject()
        routes = [
            ("route_1", [(0.0, 0.0), (0.5, 0.0)]),
            ("route_2", [(0.5, 0.0), (1.0, 0.0)]),
            ("route_3", [(1.0, 0.0), (1.5, 0.0), (2.0, 0.0)]),
            ("route_4", [(2.0, 0.0), (2.0, 0.6)]),
            ("route_5", [(2.0, 0.6), (1.4, 0.6)]),
            ("route_6", [(1.4, 0.6), (0.8, 0.6)]),
        ]
        q = []
        for rid, pts in routes:
            self.rm.save_route(rid, pts, parse=False)
            q.append(rid)

        pe1 = PatrolEngine(sim.nav, route_manager=self.rm, voice_gate=VoiceGate(False), settle_s=0.0, arm_reset_s=0.0)
        pe1.start_queue(q, loop_mode="once", run_async=False)

        paused_at_r3 = False
        for _ in range(700):
            sim.step(dt=0.05, patrol=pe1)
            if pe1.route_idx == 2 and pe1.wp_idx >= 1:
                pe1.pause_and_checkpoint("路线 3 中途暂停测试")
                paused_at_r3 = True
                break
        self.assertTrue(paused_at_r3, f"应走到 route_3 中途再暂停，现 {pe1.status()}")
        self.assertTrue(self.rm.has_resumable_checkpoint())
        ckpt = self.rm.load_checkpoint()
        self.assertEqual(ckpt["route_idx"], 2)
        self.assertEqual(ckpt["status"], "paused")

        # 模拟重启：用全新 PatrolEngine 实例从断点续跑
        pe2 = PatrolEngine(sim.nav, route_manager=self.rm, voice_gate=VoiceGate(False), settle_s=0.0, arm_reset_s=0.0)
        ok_res, msg_res = pe2.resume_from_checkpoint(run_async=False)
        self.assertTrue(ok_res, msg_res)
        self.assertEqual(pe2.route_idx, 2)

        for _ in range(900):
            sim.step(dt=0.05, patrol=pe2)
            if pe2.state == "idle":
                break
        self.assertEqual(pe2.state, "idle", f"续跑未完成: {pe2.status()}")
        self.assertEqual(pe2.completed_routes, q)
        self.assertEqual(self.rm.load_checkpoint()["status"], "completed")

    # ------------------------------------------------------------------ 场景 4
    def test_scenario_4_dynamic_detour_and_rejoin_with_static_and_pedestrian(self):
        """场景 4：复走已存路线时突增静态障碍物 + 迎面移动行人 → 准确绕行并平滑切回原线。"""
        sim = Sim2DWorld(profile="outdoor_test")
        sim.nav.yield_wait_s = 0.05
        sim.inject()
        # 已存直线路线 (0,0) → (2.6,0)
        orig_line = [(0.0, 0.0), (0.6, 0.0), (1.2, 0.0), (1.8, 0.0), (2.6, 0.0)]
        self.rm.save_route("route_detour", orig_line, parse=False)

        # 中途在 (1.15, 0.0) 突增一个静态箱体 + 一个迎面移动穿过路线的行人
        sim.static_boxes.append((1.05, -0.22, 1.30, 0.22))
        sim.pedestrians.append({"x": 1.85, "y": 0.45, "vx": -0.10, "vy": -0.22, "r": 0.14})
        # 先预扫几帧使静态箱体进入地图
        for _ in range(6):
            sim.inject()
            Wp, _ = sim.nav.hub.cloud_world()
            sim.nav.gm.integrate(Wp)

        # 直接跟踪原虚拟线并跑完
        sim.nav.set_path_line(orig_line, name="route_detour")
        saw_detour = False
        max_lat = 0.0
        for _ in range(700):
            sim.step(dt=0.05)
            max_lat = max(max_lat, abs(sim.y))
            if sim.nav.detour_active:
                saw_detour = True
            if sim.nav.state == "arrived":
                break

        self.assertTrue(saw_detour, "遇新障碍应触发动态绕障模式")
        self.assertGreater(max_lat, 0.30, f"应绕离原中线避开箱体，max|y|={max_lat:.2f}")
        self.assertEqual(sim.nav.state, "arrived", f"绕行后应平滑回线到达终点，现态={sim.nav.state} ({sim.x:.2f},{sim.y:.2f})")
        self.assertLess(abs(sim.y), 0.35, "最终应平滑切回原直线终点附近")

    # ------------------------------------------------------------------ 场景 5
    def test_scenario_5_dead_end_recovery_safe_stop(self):
        """场景 5：死胡同完全堵死 → RECOVERY 3 次后安全停稳待命，不硬挤、不原地打转。"""
        sim = Sim2DWorld(profile="indoor_demo")
        sim.nav.yield_wait_s = 0.02
        sim.nav.recovery_stuck_s = 0.02
        sim.nav.surrounded_hold_s = 99.0
        # 0.36m 死胡同密闭围墙
        ring = np.array([[0.36 * math.cos(a), 0.36 * math.sin(a), 0.5]
                         for a in np.linspace(-math.pi, math.pi, 360)], dtype=np.float32)
        sim.inject(cloud_override=ring)
        sim.nav.set_goal(2.0, 0.0, "死胡同")

        # 第 1 帧进入礼让
        now = time.time()
        sim.nav._one_iter(now - 0.05, 0, 0.0)
        time.sleep(0.03)
        # 连续 3 次脱困窗口均无通路 → 安全停稳
        for _ in range(4):
            sim.inject(cloud_override=ring)
            sim.nav._recovery_until = time.time() - 0.1
            sim.nav._one_iter(time.time() - 0.05, 0, 0.0)

        self.assertEqual(sim.nav.recovery_state, "failed")
        self.assertEqual(sim.nav.state, "blocked")
        self.assertEqual(sim.nav.recovery_attempts, 3)
        self.assertEqual(sim.sdk.last_vx, 0.0)
        self.assertEqual(sim.sdk.last_wz, 0.0)
        self.assertNotIn(1, sim.sdk.fsm_sets, "死胡同脱困失败绝不可发 Damp(1)")

    # ------------------------------------------------------------------ 场景 6
    def test_scenario_6_voice_gate_default_muted_and_toggle(self):
        """场景 6：voice_enabled=False（默认）全程零语音下发；打开开关后正常触发播报。"""
        sim = Sim2DWorld(profile="outdoor_test")
        sim.inject()
        spoken = []
        vg = VoiceGate(enabled=False)  # 默认完全静音
        self.assertFalse(vg.is_enabled())

        # 保存带站点语音播报的短路线
        self.rm.save_route(
            "route_v",
            [(0.0, 0.0), (0.35, 0.0)],
            stations=[{"wp_idx": 1, "say": "欢迎参观时迁展台"}],
            parse=False,
        )
        pe = PatrolEngine(
            sim.nav,
            route_manager=self.rm,
            voice_gate=vg,
            speak_backend=lambda t: spoken.append(t),
            settle_s=0.0,
            arm_reset_s=0.0,
        )
        pe.start_queue(["route_v"], loop_mode="once", run_async=False)
        for _ in range(200):
            sim.step(dt=0.05, patrol=pe)
            if pe.state == "idle":
                break
        self.assertEqual(pe.state, "idle")
        self.assertEqual(len(spoken), 0, "默认静音时严禁有任何语音下发")
        self.assertGreaterEqual(vg.n_suppressed, 1)

        # 开启语音总开关后再跑一遍 → 正常播报
        vg.set_enabled(True)
        sim.x, sim.y, sim.yaw = 0.0, 0.0, 0.0
        pe.start_queue(["route_v"], loop_mode="once", run_async=False)
        for _ in range(200):
            sim.step(dt=0.05, patrol=pe)
            if pe.state == "idle":
                break
        self.assertEqual(pe.state, "idle")
        self.assertEqual(spoken, ["欢迎参观时迁展台"])
        self.assertEqual(vg.n_sent, 1)

    # ------------------------------------------------------------------ 场景 7
    def test_scenario_7_wifi_drop_low_battery_geofence_never_damp(self):
        """场景 7：无线断流 >800ms / 电量 <12% / 越界 → 立刻 StopMove，绝不对站立承重态发 Damp(1)。"""
        sim = Sim2DWorld(profile="ultra_safe_test")  # 围栏 1.5m
        sim.inject()
        sim.nav.set_home(0.0, 0.0, 0.0)
        sim.nav.set_goal(1.0, 0.0, "围栏测试")

        # 7a) 无线断流 > 800ms（传感器帧龄超限 + 看门狗超限）
        sim.nav.hub._cloud_t = time.time() - 1.2
        stops0 = sim.sdk.stops
        sim.nav._one_iter(time.time() - 0.05, 0, 0.0)
        self.assertEqual(sim.nav.state, "blocked")
        self.assertGreater(sim.sdk.stops, stops0)

        # 7b) 电量 < 12%
        sim.soc = MIN_SOC - 2.0  # 10%
        sim.inject()
        stops1 = sim.sdk.stops
        sim.nav.shell.feed()
        ok_bat = sim.nav.shell.command(0.12, 0.0, body_ok=True, soc=sim.soc, tilt=2.0, knee=12.0)
        self.assertFalse(ok_bat)
        self.assertGreater(sim.sdk.stops, stops1)

        # 7c) 越出电子围栏
        sim.soc = 85.0
        sim.x = sim.nav.geofence_m + 0.35
        sim.inject()
        stops2 = sim.sdk.stops
        sim.nav._one_iter(time.time() - 0.05, 0, 0.0)
        self.assertEqual(sim.nav.state, "blocked")
        self.assertIn("围栏", sim.nav.msg)
        self.assertGreater(sim.sdk.stops, stops2)

        # 全程绝不对站立承重态发 Damp(1)
        ok_damp, _ = can_damp_safe(True, DAMP_FORBID_KNEE)
        self.assertFalse(ok_damp)
        self.assertNotIn(1, sim.sdk.fsm_sets, "任何安全触发都只能 StopMove，绝不可发 Damp(1)")


if __name__ == "__main__":
    unittest.main(verbosity=2)
