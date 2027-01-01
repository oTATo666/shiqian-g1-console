# -*- coding: utf-8 -*-
"""Phase 1 + Phase 2 纯电脑离线闭环单元测试（绝不发任何真机指令）

覆盖项
------
Phase 1:
  1. GridMap 无 SciPy 的 cost_grid()、动态障碍衰减 decay_dynamic()、禁行区 Keep-out、正前走廊查询
  2. UnifiedLidarSource（sim 模式）统一分发 + 12 扇区 + 正前盲区记忆补偿（front_eff_m）
  3. ScanMatcherLocalizer：200Hz IMU + 2D 扫描配准收敛 + ArUco 地标归零钩子 + 位姿回调同步
  4. person_from_lidar 聚类宽度括号修复（Bug #11）+ UDP 56301 单源独占检测
Phase 2:
  5. 三套场景配置档（ultra_safe_test / outdoor_test / indoor_demo）切换与全链路参数同步
  6. LocoL1 官方精准平衡步态：FSM 200 + SetBalanceMode(0) + GetSwingHeight 只读探测 +
     短时 SetVelocity(duration=0.6s, vy=0) + 禁止 501 + 站立承重禁止 Damp(1) + 无同步 GetFsmId RPC
  7. SafetyShell 六道安全闸 + n_cmd / n_dry 分离 + go_live 三锁对齐（Bug #2）
  8. SpeedLimit 软斜坡 + 起步死区提升（修复 0.05 m/s STUCK）+ 先原地慢转对齐再直走
  9. 动态绕障 + 平滑切回原虚拟线（plan_detour_rejoin）+ 死胡同 RECOVERY 3 次失败后安全停稳
 10. Bug #3（set_goal 恢复 auto、set_velocity(0,0) 不劫持）、Bug #4（_react 指向真实目标）
"""
from __future__ import annotations

import math
import socket
import sys
import time
import unittest

import numpy as np

from nav.controller import Navigator, load_patrol_profiles
from nav.gridmap import GridMap
from nav.lidar_source import UnifiedLidarSource, is_udp_port_free
from nav.local_avoid import DWA, SpeedLimit, VFH, V_MIN_EFF
from nav.localizer import ScanMatcherLocalizer
from nav.planner import AStar
from nav.safety import (
    DAMP_FORBID_KNEE,
    MIN_KNEE,
    MIN_SOC,
    V_HARD_MAX,
    W_HARD_MAX,
    LocoL1,
    SafetyShell,
    can_damp_safe,
)
from nav.sensors import SensorHub


class FakeLocoSDK:
    """纯内存模拟宇树 LocoClient，校验每一条发往固件的 RPC。"""

    def __init__(self, fsm_id=200):
        self.fsm_id = fsm_id
        self.balance_modes = []
        self.velocity_cmds = []
        self.move_cmds = []
        self.stops = 0
        self.fsm_sets = []
        self.get_fsm_calls = 0
        self.swing_probes = 0

    def GetFsmId(self):
        self.get_fsm_calls += 1
        return 0, self.fsm_id

    def SetFsmId(self, target):
        self.fsm_sets.append(int(target))
        self.fsm_id = int(target)
        return 0

    def SetBalanceMode(self, mode):
        self.balance_modes.append(int(mode))
        return 0

    def GetSwingHeight(self):
        self.swing_probes += 1
        return 0, 0.08

    def SetVelocity(self, vx, vy, wz, duration=0.6):
        self.velocity_cmds.append((float(vx), float(vy), float(wz), float(duration)))
        return 0

    def Move(self, vx, vy, wz, continous_move=False):
        self.move_cmds.append((float(vx), float(vy), float(wz), bool(continous_move)))
        return 0

    def StopMove(self):
        self.stops += 1
        return 0


def _make_room_cloud(pose=(0.0, 0.0, 0.0), front_blind=False, extra_obs=None):
    """生成简单矩形房间机体系点云（墙在世界 x=±3, y=±3）。"""
    rx, ry, ryaw = pose
    pts_w = []
    for s in np.linspace(-3.0, 3.0, 120):
        pts_w.append([3.0, s, 0.5])
        pts_w.append([-3.0, s, 0.5])
        pts_w.append([s, 3.0, 0.5])
        pts_w.append([s, -3.0, 0.5])
    if extra_obs:
        pts_w.extend(extra_obs)
    W = np.asarray(pts_w, dtype=np.float32)
    dx = W[:, 0] - rx
    dy = W[:, 1] - ry
    c, s = math.cos(-ryaw), math.sin(-ryaw)
    bx = dx * c - dy * s
    by = dx * s + dy * c
    B = np.stack([bx, by, W[:, 2]], axis=1).astype(np.float32)
    if front_blind:
        ang = np.arctan2(B[:, 1], B[:, 0])
        B = B[np.abs(ang) >= math.radians(38.0)]
    return B


class TestPhase1(unittest.TestCase):
    def test_gridmap_no_scipy_decay_keepout_corridor(self):
        gm = GridMap(res=0.05, size_x=8.0, size_y=8.0, inflation=0.30)
        # 1) 写入动态行人点（仅 2 帧）+ 静态墙点（15 帧）
        ped = np.array([[1.2, 0.0, 0.5], [1.2, 0.05, 0.5]], dtype=np.float32)
        wall = np.array([[2.5, yy, 0.5] for yy in np.linspace(-1.0, 1.0, 40)], dtype=np.float32)
        t0 = 1000.0
        for k in range(2):
            gm.integrate(ped, now=t0 + k * 0.1)
        for k in range(15):
            gm.integrate(wall, now=t0 + k * 0.1)

        # cost_grid 必须不依赖 scipy 正常工作
        cg = gm.cost_grid()
        self.assertEqual(cg.shape, (gm.ny, gm.nx))
        px, py = gm.world_to_idx(1.2, 0.0)
        self.assertEqual(int(cg[py, px]), 0)

        # 2) 动态障碍衰减（>4s 后行人消退，静态墙保留）
        for step in range(8):
            gm.decay_dynamic(now=t0 + 6.0 + step * 0.5, ttl=4.0, rate=0.7, static_hits_thresh=12)
        occ = gm.occupancy()
        wx, wy = gm.world_to_idx(2.5, 0.0)
        self.assertEqual(int(occ[wy, wx]), 100, "静态墙不应被动态衰减擦除")
        self.assertNotEqual(int(occ[py, px]), 100, "超时动态行人应被衰减清除")

        # 3) 禁行区（rect + poly）
        gm.set_keepouts([
            {"type": "rect", "x0": -1.5, "y0": -0.5, "x1": -1.0, "y1": 0.5, "name": "玻璃墙"},
            {"type": "poly", "points": [[0.2, 1.0], [0.8, 1.0], [0.8, 1.6], [0.2, 1.6]], "name": "展台"},
        ])
        self.assertTrue(gm.in_keepout(-1.2, 0.0))
        self.assertTrue(gm.in_keepout(0.5, 1.3))
        self.assertFalse(gm.in_keepout(0.0, 0.0))
        self.assertFalse(gm.is_passable_world(-1.2, 0.0, allow_unknown=True))

        # 4) 正前走廊记忆查询（机器人朝 -X 看向玻璃墙）
        d_mem, _ = gm.query_corridor_min_dist((0.0, 0.0, math.pi), max_range=2.5, half_width=0.40)
        self.assertIsNotNone(d_mem)
        self.assertLess(d_mem, 1.15)

    def test_unified_lidar_source_and_front_blindspot_memory(self):
        src = UnifiedLidarSource(mode="sim")
        self.assertTrue(src.start())
        gm = GridMap(res=0.05, size_x=8.0, size_y=8.0, inflation=0.30)
        # 先在记忆地图中放入正前 0.55m 处的桌子（模拟此前侧视扫到的）
        obs_w = np.array([[0.55, yy, 0.5] for yy in np.linspace(-0.2, 0.2, 12)], dtype=np.float32)
        for _ in range(3):
            gm.integrate(obs_w)
        # 注入一帧带正前 ±38° 物理空洞的点云（实时看不到 0.55m 的桌子）
        cloud = _make_room_cloud(pose=(0.0, 0.0, 0.0), front_blind=True)
        src.inject_frame(cloud)
        ev = src.evaluate_obstacles(gridmap=gm, pose=(0.0, 0.0, 0.0))
        self.assertTrue(ev["front_blind"], "应识别出正前空洞盲区")
        self.assertIsNone(ev["front_live_m"], "盲区内实时点云应看不到障碍")
        self.assertIsNotNone(ev["front_memory_m"], "地图记忆应反投影补齐正前障碍")
        self.assertLess(ev["front_eff_m"], 0.65)
        self.assertEqual(ev["danger_level"], "near")
        src.stop()

    def test_scan_matcher_localizer_and_aruco_zeroing(self):
        gm = GridMap(res=0.05, size_x=10.0, size_y=10.0, inflation=0.30)
        # 构建房间墙体参考图
        room_w = _make_room_cloud(pose=(0.0, 0.0, 0.0), front_blind=False)
        for _ in range(4):
            gm.integrate(room_w)

        true_pose = (0.35, -0.20, math.radians(12.0))
        # 先验故意带 8cm / 3° 误差
        loc = ScanMatcherLocalizer(initial_pose=(0.27, -0.14, math.radians(9.0)), min_match_score=0.20)
        synced = []
        loc.set_pose_sink(lambda x, y, yaw, src: synced.append((x, y, yaw, src)))

        scan = _make_room_cloud(pose=true_pose, front_blind=False)
        matched = False
        for _ in range(3):
            if loc.match_scan(scan, gm):
                matched = True
        self.assertTrue(matched, "Scan-to-Map 应匹配成功")
        lx, ly, lyaw, _ = loc.pose()
        self.assertLess(math.hypot(lx - true_pose[0], ly - true_pose[1]), 0.12)
        self.assertGreater(len(synced), 0, "位姿回调应同步输出")

        # 测试 ArUco 地标归零钩子
        loc.register_aruco_landmark("HOME_TAG", 0.0, 0.0, 0.0)
        ok_ar, _ = loc.apply_aruco_correction("HOME_TAG", marker_in_robot=(1.0, 0.0, 0.0), weight=1.0)
        self.assertTrue(ok_ar)
        ax, ay, ayaw, _ = loc.pose()
        self.assertAlmostEqual(ax, -1.0, places=2)
        self.assertAlmostEqual(ay, 0.0, places=2)
        self.assertEqual(loc.n_aruco, 1)

    def test_person_from_lidar_width_and_udp_exclusive_check(self):
        from scripts.person_from_lidar import cluster_columns
        # 构造一个在 x 方向跨 3 格、y 方向跨 1 格的竖直柱体（验证 Bug #11 括号修复）
        pts = []
        for x in (1.02, 1.18, 1.34):
            for z in (0.20, 0.45, 0.70, 0.90):
                pts.append([x, 0.02, z])
        cols = cluster_columns(pts, (0.10, 0.95), cell=0.15)
        self.assertEqual(len(cols), 1)
        # 3 格 × 0.15 = 0.45m（修复前错算为 max(2, 1)*0.15 = 0.30m）
        self.assertAlmostEqual(cols[0]["width"], 0.45, places=2)

        # 验证 UDP 端口独占探测能识别已绑定端口
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
                s.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            s.bind(("0.0.0.0", 0))
            port = s.getsockname()[1]
            self.assertFalse(is_udp_port_free(port))
        finally:
            s.close()


class TestPhase2(unittest.TestCase):
    def test_profiles_load_and_switch(self):
        cfg = load_patrol_profiles()
        for k in ("ultra_safe_test", "outdoor_test", "indoor_demo"):
            self.assertIn(k, cfg["profiles"])
        nav = Navigator(dry=True, profile="ultra_safe_test")
        self.assertEqual(nav.profile_name, "ultra_safe_test")
        self.assertAlmostEqual(nav.geofence_m, 3.0, places=2)
        self.assertAlmostEqual(nav.shell.min_front, 0.60, places=2)
        self.assertLessEqual(max(nav.dwa.v_samples), 0.28 + 1e-6)

        ok, _ = nav.apply_profile("outdoor_test")
        self.assertTrue(ok)
        self.assertAlmostEqual(nav.geofence_m, 8.0, places=2)
        self.assertLessEqual(max(nav.dwa.v_samples), 0.38 + 1e-6)

        ok, _ = nav.apply_profile("indoor_demo")
        self.assertTrue(ok)
        self.assertAlmostEqual(nav.yield_wait_s, 5.0, places=2)
        self.assertAlmostEqual(nav.surrounded_hold_s, 10.0, places=2)
        self.assertAlmostEqual(nav.shell.min_front, 0.48, places=2)

    def test_locol1_precision_balanced_gait_and_red_lines(self):
        sdk = FakeLocoSDK(fsm_id=200)
        l1 = LocoL1(dry=False)
        l1._loco = sdk
        l1._inited = True
        l1.set_balance_mode(0)
        probe = l1.probe_swing_height()
        self.assertEqual(sdk.balance_modes[-1], 0)
        self.assertTrue(probe["supported"])

        # 严禁切入 501
        with self.assertRaises(RuntimeError):
            l1.set_fsm(501)

        # 站立承重态严禁发 Damp(1)
        ok_d, _ = can_damp_safe(True, DAMP_FORBID_KNEE)
        self.assertFalse(ok_d)
        with self.assertRaises(RuntimeError):
            l1.set_fsm(1, upright=True, knee_tau=6.5)

        # 未承重零力矩才允许中转 Damp(1)
        ok_d2, _ = can_damp_safe(False, 0.35)
        self.assertTrue(ok_d2)
        self.assertEqual(l1.set_fsm(1, upright=False, knee_tau=0.35), 0)
        # 切回 200 并验证短时 SetVelocity(vy=0, duration=0.5~1.0) 且不调同步 GetFsmId
        l1.set_fsm(200)
        calls_before = sdk.get_fsm_calls
        l1.Move(0.18, 0.99, 0.25, continous_move=True)  # 故意传 vy=0.99 和 continous_move=True
        self.assertEqual(sdk.get_fsm_calls, calls_before, "20Hz 速度下发绝不调同步 GetFsmId RPC")
        self.assertEqual(len(sdk.move_cmds), 0, "禁止调用 Move(..., continous_move=True)")
        self.assertEqual(len(sdk.velocity_cmds), 1)
        vx, vy, wz, dur = sdk.velocity_cmds[0]
        self.assertAlmostEqual(vx, 0.18, places=3)
        self.assertEqual(vy, 0.0, "常态巡航横向速度必须恒为 0")
        self.assertGreaterEqual(dur, 0.5)
        self.assertLessEqual(dur, 1.0)

        # StopMove 必须强制恢复 BalanceMode=0，绝不发 Damp
        l1.StopMove()
        self.assertEqual(sdk.stops, 1)
        self.assertEqual(sdk.balance_modes[-1], 0)
        self.assertNotIn(1, sdk.fsm_sets[-1:])

    def test_safety_six_gates_and_go_live_three_locks(self):
        sdk = FakeLocoSDK(fsm_id=200)
        nav = Navigator(dry=True, profile="outdoor_test")
        # 干跑下计数分离：n_cmd=0, n_dry>0
        nav.shell.feed()
        self.assertTrue(nav.shell.command(0.15, 0.0, body_ok=True, soc=80, tilt=2.0, knee=10.0))
        self.assertEqual(nav.shell.n_cmd, 0)
        self.assertEqual(nav.shell.n_dry, 1)

        # 注入 FakeLocoSDK 验证 go_live 一次性对齐 nav.dry / l1.dry / shell.dry 三把锁
        nav.l1._loco = sdk
        nav.l1._inited = True
        ok, msg = nav.go_live()
        self.assertTrue(ok, msg)
        self.assertFalse(nav.dry)
        self.assertFalse(nav.l1.dry)
        self.assertFalse(nav.shell.dry)
        nav.shell.feed()
        self.assertTrue(nav.shell.command(0.15, 0.0, body_ok=True, soc=80, tilt=2.0, knee=10.0))
        self.assertEqual(nav.shell.n_cmd, 1)
        self.assertEqual(len(sdk.velocity_cmds), 1)
        nav._stop = True

        # 验证六道闸低电量 <12% / 膝力矩 <3.0 / 超时 >800ms 拦截并仅发 StopMove
        sh = SafetyShell(loco=nav.l1, dry=False)
        sh.feed()
        self.assertFalse(sh.command(0.15, 0.0, body_ok=True, soc=MIN_SOC - 1, tilt=2.0, knee=10.0))
        self.assertFalse(sh.command(0.15, 0.0, body_ok=True, soc=80, tilt=2.0, knee=MIN_KNEE - 0.5))
        sh._last_feed = time.time() - 1.0
        self.assertFalse(sh.command(0.15, 0.0, body_ok=True, soc=80, tilt=2.0, knee=10.0))
        self.assertGreaterEqual(sdk.stops, 3)

    def test_speed_limit_deadzone_and_turn_align_first(self):
        # 起步死区提升：输入 0.05（旧 STUCK 速度）多步后爬升到 >= V_MIN_EFF，不卡在 0.05
        sl = SpeedLimit(v_max=0.40, w_max=0.65, a_v=0.35, a_w=0.75, v_min_eff=V_MIN_EFF)
        v = 0.0
        for _ in range(30):
            v, _ = sl.apply(0.05, 0.0, 0.05)
        self.assertGreaterEqual(v, V_MIN_EFF - 1e-3, f"应提升到最小起步速度 {V_MIN_EFF}，实得 {v}")

        # 软斜坡：单步 0.05s 从 0 阶跃请求 0.40，绝不会一步跳到 0.10 以上
        sl.reset()
        v1, _ = sl.apply(0.40, 0.0, 0.05)
        self.assertLess(v1, 0.03)

        # 先原地慢转对齐再直线缓走（目标在正左 90° 时 v 必须为 0）
        dwa = DWA(v_max=0.18, w_max=0.30, turn_align_deg=28.0)
        v_t, w_t, info = dwa.compute(np.zeros((0, 3), dtype=np.float32), [(0.0, 1.0), (0.0, 2.0)], 0.0, 0.0)
        self.assertEqual(v_t, 0.0, "航向偏差 90° 时必须先原地慢转，不可带线速横冲")
        self.assertGreater(w_t, 0.0)

    def test_dynamic_detour_rejoin_and_recovery_3fail_stop(self):
        # 1) 动态绕障 + 平滑切回原虚拟线
        gm = GridMap(res=0.05, size_x=8.0, size_y=8.0, inflation=0.25)
        # 先打空整片场地
        gm.logodds.fill(-2.0)
        gm._dirty = True
        ast = AStar(gm, allow_unknown=False)
        ref_line = [(0.0, 0.0), (0.5, 0.0), (1.0, 0.0), (1.5, 0.0), (2.0, 0.0), (2.5, 0.0)]
        clear0, _ = ast.is_path_clear(ref_line)
        self.assertTrue(clear0)
        # 中途 (1.2, 0.0) 突然出现一个障碍物块（5 帧确认占据）
        box = np.array([[xx, yy, 0.5]
                        for xx in np.linspace(1.05, 1.35, 10)
                        for yy in np.linspace(-0.25, 0.25, 16)], dtype=np.float32)
        for _ in range(5):
            gm.integrate(box)
        clear1, blk_idx = ast.is_path_clear(ref_line)
        self.assertFalse(clear1, "应检测到原路线中途出现新障碍")
        merged, rejoin_idx, err = ast.plan_detour_rejoin((0.3, 0.0), ref_line, lookahead_m=1.0)
        self.assertIsNotNone(merged, f"动态绕行规划失败: {err}")
        self.assertGreaterEqual(rejoin_idx, 3)
        self.assertAlmostEqual(merged[-1][0], 2.5, places=2)
        # 绕行路径中必须存在横向绕开点 (|y| > 0.30) 且最终切回 y=0
        self.assertTrue(any(abs(py) > 0.30 for _, py in merged), "绕行轨应侧向避开障碍")

        # 2) 死胡同完全堵死 → RECOVERY 连续 3 次失败后安全停稳待命（绝不硬挤）
        nav = Navigator(dry=True, profile="indoor_demo")
        nav.yield_wait_s = 0.05
        nav.recovery_stuck_s = 0.05
        nav.surrounded_hold_s = 99.0  # 专门测试 3 次 RECOVERY 失败停稳路径
        body_ok = dict(roll=1.0, pitch=1.0, yaw=0.0, ax=0.0, ay=0.0, az=9.8,
                       upright=True, knee_tau=12.0, soc=80.0)
        # 0.35m 半径圆墙把机器人完全围死
        ring = np.array([[0.35 * math.cos(a), 0.35 * math.sin(a), 0.5]
                         for a in np.linspace(-math.pi, math.pi, 360)], dtype=np.float32)
        nav.hub.inject_sim_state(cloud_body=ring, pose=(0.0, 0.0, 0.0), body_data=body_ok)
        nav.set_goal(2.0, 0.0, "死胡同终点")

        # 模拟推进时间，触发 3 次脱困窗口全部失败
        now = time.time()
        nav._one_iter(now - 0.05, 0, 0.0)  # 触发 yielding
        time.sleep(0.06)
        for attempt in range(4):
            nav.hub.inject_sim_state(cloud_body=ring, pose=(0.0, 0.0, 0.0), body_data=body_ok)
            nav._recovery_until = time.time() - 0.1
            nav._one_iter(time.time() - 0.05, 0, 0.0)
        self.assertEqual(nav.recovery_state, "failed")
        self.assertEqual(nav.state, "blocked")
        self.assertEqual(nav.recovery_attempts, 3)
        self.assertEqual(nav.shell.last_v, 0.0)
        self.assertEqual(nav.shell.last_w, 0.0)

    def test_bug3_and_bug4_fixes(self):
        nav = Navigator(dry=True, profile="outdoor_test")
        # Bug #3: set_velocity(0,0) 不应把 auto 劫持成 manual；set_goal 必恢复 auto
        nav.set_velocity(0.0, 0.0)
        self.assertEqual(nav.mode, "auto")
        nav.set_velocity(0.0, 0.2)
        self.assertEqual(nav.mode, "manual")
        nav.set_goal(1.0, 0.0, "目标A")
        self.assertEqual(nav.mode, "auto")

        # Bug #4: _react 指向真实目标方向（目标在左前方 90°，应左转 w > 0）
        nav.hub.inject_sim_state(
            cloud_body=np.zeros((0, 3), dtype=np.float32),
            pose=(0.0, 0.0, 0.0),
            body_data=dict(roll=0, pitch=0, yaw=0, ax=0, ay=0, az=9.8, upright=True, knee_tau=10.0, soc=80),
        )
        nav.set_goal(0.0, 2.0, "左侧目标")
        v, w, _ = nav._react(True, 0.0, 0.0, 0.0)
        self.assertGreater(w, 0.0, "_react 必须朝真实目标左转，而不是写死 0.0")


if __name__ == "__main__":
    unittest.main(verbosity=2)
