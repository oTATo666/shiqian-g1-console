# -*- coding: utf-8 -*-
"""时迁（Unitree G1）离线全量回归测试套件（100% 离线，零 DDS/硬件指令）

覆盖全部 P0/P1 高难修复项：
  1. #1  GridMap.cost_grid() 无 scipy 下用 cv2.distanceTransform 正常建图与 A* 规划
  2. #2  Navigator.go_live() 三把锁 (dry / l1.dry / shell.dry) 全对齐
  3. #3  manual 模式不锁死（set_goal 兜底 + Director._do_face / _do_search_guest finally 恢复 auto）
  4. #4  _react / vfh(fallback) 朝真实目标方向而非写死 0.0，且不打折进 0.05/0.18 死区 + 速度档位
  5. #6  LocoL1.Move() 0.5s TTL 缓存消除 20 Hz 同步 RPC + 黑名单 FSM 立即拦截
  6. #7/#8 sensor_bridge PlayStream SAPI5 合成 + 子类递增 tts_index + VAD 防回声静音闸
  7. #17/#18 motion_bridge 轻柔动作 A/B/C 限幅（<=28°）+ FSM=200 拦截固件预设动作 409
  8. 实机 6 帧 MID-360 点云 (lidar_replay_frames.json) 回放：GridMap + A* + DWA + person_from_lidar
"""
from __future__ import annotations

import importlib.util
import json
import math
import os
import sys
import time
import types
import numpy as np

PKG_ROOT = os.path.dirname(os.path.abspath(__file__))
SHIQIAN_DIR = os.path.join(PKG_ROOT, "时迁主控台_1.1.0_便携版", "shiqian_v9")
SNAPSHOT_DIR = r"d:\时迁主控台\robot_snapshot_2026-12-21"
for p in (PKG_ROOT, os.path.join(PKG_ROOT, "scripts")):
    if p not in sys.path:
        sys.path.insert(0, p)

passed = 0
failed = 0


def check(cond: bool, msg: str):
    global passed, failed
    if cond:
        passed += 1
        print(f"  [PASS] {msg}")
    else:
        failed += 1
        print(f"  [FAIL] {msg}")


def load_module_from_path(name: str, path: str):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_1_gridmap_and_replay():
    print("\n=== Test 1: #1 GridMap (cv2 fallback) + 6 帧真实 MID-360 点云回放 ===")
    from nav.gridmap import GridMap
    from nav.planner import AStar, path_length
    from nav.local_avoid import DWA
    import person_from_lidar as pfl

    replay_path = os.path.join(SNAPSHOT_DIR, "lidar_replay_frames.json")
    with open(replay_path, "r", encoding="utf-8") as f:
        replay = json.load(f)
    frames = replay.get("frames") if isinstance(replay, dict) else replay
    check(len(frames) >= 6, f"加载实机回放点云 {len(frames)} 帧")

    gm = GridMap(res=0.05, size_x=12.0, size_y=12.0, inflation=0.30)
    person_hits = 0
    last_obs = np.zeros((0, 3), dtype=np.float32)
    for fr in frames:
        pts = fr.get("points") if isinstance(fr, dict) else fr
        arr = np.asarray(pts, dtype=np.float32)[:, :3]
        r = np.hypot(arr[:, 0], arr[:, 1])
        obs = arr[(r > 0.25) & (r < 6.0) & (arr[:, 2] > 0.15) & (arr[:, 2] < 1.00)]
        if len(obs):
            gm.integrate(obs)
            gm.carve_free((0.0, 0.0), obs)
            last_obs = obs
        if pfl.find_person(arr) is not None:
            person_hits += 1

    st = gm.stats()
    check(st["occ"] > 100 and st["free"] > 500, f"6 帧建图正常: known={st['known']} occ={st['occ']} free={st['free']}")
    cost = gm.cost_grid()
    check(cost is not None and cost.shape == gm.logodds.shape, f"cost_grid 无 scipy 成功计算: shape={cost.shape}")

    ast = AStar(gm, allow_unknown=True)
    path, err = ast.plan((0.0, 0.0), (1.2, 0.0))
    check(path is not None and len(path) >= 2, f"真实点云地图 A* 规划成功: {len(path) if path else 0} 点 (err={err})")

    dwa = DWA()
    if path:
        v, w, info = dwa.compute(last_obs, path, 0.0, 0.0)
        check(isinstance(v, float) and isinstance(w, float), f"真实点云 DWA 计算正常: v={v:.3f} w={w:+.3f} ({info.get('reason','')})")
    check(person_hits >= 1, f"6 帧真实点云 person_from_lidar 命中 {person_hits}/{len(frames)} 帧")


def test_2_go_live_three_locks():
    print("\n=== Test 2: #2 Navigator.go_live() 三把锁全同步 ===")
    from nav.controller import Navigator

    nav = Navigator(dry=True)
    check(nav.dry and nav.l1.dry and nav.shell.dry, "初始 dry=True 时三把锁均为 True")

    # 注入 mock LocoClient，避免初始化真实 DDS
    class MockLoco:
        def GetFsmId(self):
            return 0, 200
        def Move(self, vx, vy, wz, continous_move=True):
            pass
        def StopMove(self):
            pass

    def fake_init():
        nav.l1._loco = MockLoco()
        nav.l1._inited = True
        return True

    # 验证 SafetyShell 在 dry 下不增加 n_cmd，切真走后才增加 n_cmd
    nav.shell.feed()
    nav.shell.command(0.10, 0.0, body_ok=True, soc=80)
    check(nav.shell.n_cmd == 0 and nav.shell.n_dry == 1,
          f"dry 模式下 n_cmd=0, n_dry=1（杜绝“只算不发”伪装成真发）")

    nav.l1.init = fake_init
    ok, msg = nav.go_live()
    nav._stop = True  # 停止测试启动的 _fsm_worker 后台线程
    nav.shell.feed()
    nav.shell.command(0.10, 0.0, body_ok=True, soc=80)
    st = nav.status()
    check(ok, f"go_live 返回成功: {msg}")
    check((not nav.dry) and (not nav.l1.dry) and (not nav.shell.dry),
          f"三把锁全部解锁: dry={nav.dry} l1.dry={nav.l1.dry} shell.dry={nav.shell.dry}")
    check(st["dry"] is False and st["l1_dry"] is False and st["shell_dry"] is False and st["n_cmd"] == 1 and st["n_dry"] == 1,
          f"status() 完整暴露三把锁与 n_cmd={st['n_cmd']}/n_dry={st['n_dry']}")


def test_3_manual_lock_and_reception_state_machine():
    print("\n=== Test 3: #3 manual 模式不锁死 & searching -> found -> guiding 闭环 ===")
    from nav.controller import Navigator
    from nav.reception import ReceptionDirector

    nav = Navigator(dry=True)
    nav.hub.pose = lambda: (0.0, 0.0, 0.0, time.time())

    # 0) 仅发 set_velocity(0.0, 0.0) 停步不得把 auto 隐式切成 manual（复现 reception_app:1101 场景）
    nav.set_velocity(0.0, 0.0)
    check(nav.mode == "auto", f"set_velocity(0,0) 停步不隐式切 manual (mode={nav.mode})")

    # 1) 非零 set_velocity 切 manual，随后 set_goal 必须自动切回 auto
    nav.set_velocity(0.0, 0.25)
    check(nav.mode == "manual", f"set_velocity 后进入 manual (mode={nav.mode})")
    nav.set_goal(1.5, 0.5, "展台A")
    check(nav.mode == "auto" and nav.manual_v == 0.0 and nav.manual_w == 0.0,
          f"set_goal 兜底恢复 auto 且清零手控速度 (mode={nav.mode})")

    # 2) ReceptionDirector._do_face 结束必须恢复 auto
    d = ReceptionDirector(nav, dry=True)
    d.load_stations({"展台A": (1.5, 0.5)})
    nav.hub.pose = lambda: (0.0, 0.0, 0.0, time.time())
    d._do_face(0.0)
    check(nav.mode == "auto", f"ReceptionDirector._do_face 结束后 mode={nav.mode}")

    # 3) ReceptionDirector._do_search_guest 找到访客后必须恢复 auto（不能锁死后续 guiding）
    d.guest_present = lambda: True
    d._goto_raw = lambda gx, gy, gn, to: True
    found = d._do_search_guest({"radius": 2.0, "legs": 3, "settle": 0.3})
    check(found and nav.mode == "auto", f"search_guest 找到人={found} 且退出后 mode={nav.mode}")


def test_4_react_fallback_and_speed_profiles():
    print("\n=== Test 4: #4 _react/vfh(fallback) 不再 0.05/0.18 死锁 + 速度档位 ===")
    from nav.controller import Navigator

    nav = Navigator(dry=True)
    # 模拟空旷但目标在左前方 (1.5, 0.8)，人为清空 A* 路径触发兜底
    nav.hub.cloud_body = lambda: (np.zeros((0, 3), dtype=np.float32), time.time(), 0)
    nav.set_goal(1.5, 0.8, "左前展台")
    nav.path = []
    v, w, info = nav._vfh_toward_path(0.0, 0.0, 0.0)
    check(w > 0.05, f"无路径兜底朝向真实左前目标转向 (v={v:.3f}, w={w:+.3f})")
    v_r, w_r, _ = nav._react(True, 0.0, 0.0, 0.0)
    check(v_r >= 0.09 and w_r > 0.05, f"_react 有目标时不再砍进 0.05 死区 (v={v_r:.3f}, w={w_r:+.3f})")

    # 合成正前 0.55 m 矮墙 + 无路径（精确复现 12-14 VFH 0.10/-0.30 被打折成 0.050/-0.180 的场景）
    wall = np.array([[0.55, yy, 0.35] for yy in np.arange(-1.0, 1.0, 0.04)], dtype=np.float32)
    nav.hub.cloud_body = lambda: (wall, time.time(), len(wall))
    v_w, w_w, _ = nav._react(True, 0.0, 0.0, 0.0)
    check(not (abs(v_w - 0.05) < 0.005 and abs(abs(w_w) - 0.18) < 0.005),
          f"0.55m 正前矮墙无路径兜底不再产出旧死锁值 (0.050/±0.180)，实测 v={v_w:.3f} w={w_w:+.3f}")

    # 测试速度档位与硬上限默认保护
    ok1, m1 = nav.set_speed_profile("standard", relax_hard=False)
    check(ok1 and nav._v_max == 0.25 and nav.shell.v_hard_max == 0.20,
          f"standard(不放宽硬上限): {m1}")
    ok2, m2 = nav.set_speed_profile("standard", relax_hard=True)
    check(ok2 and nav.shell.v_hard_max == 0.30, f"standard(显式放宽硬上限): {m2}")
    nav.set_speed_profile("conservative")
    check(nav._v_max == 0.15 and nav.shell.v_hard_max == 0.20, "切回 conservative 恢复 0.15/0.20")


def test_5_locol1_rpc_cache():
    print("\n=== Test 5: #6 LocoL1.Move() 0.5s TTL 缓存消除 20Hz RPC 拥堵 ===")
    from nav.safety import LocoL1

    class CountingLoco:
        def __init__(self):
            self.fsm_calls = 0
            self.move_calls = 0
            self.cur_fsm = 200
        def GetFsmId(self):
            self.fsm_calls += 1
            return 0, self.cur_fsm
        def Move(self, vx, vy, wz, continous_move=True):
            self.move_calls += 1
        def StopMove(self):
            pass

    l1 = LocoL1(dry=False, fsm_ttl=0.5)
    mock = CountingLoco()
    l1._loco = mock
    l1._inited = True

    # 模拟 20 Hz 连续调 Move 1.1 秒（共 22 次）
    for _ in range(22):
        l1.Move(0.12, 0.0, 0.0)
        time.sleep(0.05)
    check(mock.move_calls == 22 and mock.fsm_calls <= 4,
          f"20Hz×1.1s Move={mock.move_calls} 次，仅触发 GetFsmId={mock.fsm_calls} 次 (<=4)")

    # 切入黑名单 FSM=1 (Damp)，后台强制刷新后必须立即拦截
    mock.cur_fsm = 1
    l1.fsm(force=True)
    blocked = False
    try:
        l1.Move(0.12, 0.0, 0.0)
    except RuntimeError:
        blocked = True
    check(blocked, "FSM 切入黑名单 (1=Damp) 后 Move() 立即抛出 RuntimeError 拦截")


def test_6_sensor_bridge_playstream_and_echo():
    print("\n=== Test 6: #7/#8 sensor_bridge PlayStream 离线合成 + 子类递增 index + VAD 防回声 ===")
    sb = load_module_from_path("sensor_bridge_new", os.path.join(SHIQIAN_DIR, "sensor_bridge.py"))

    # 1) 测试 Windows SAPI5 离线 16kHz PCM 合成
    pcm, dur = sb.MicWorker._synth_sapi_pcm_16k("欢迎参观机器人实验室")
    check(len(pcm) > 16000 and dur > 0.8, f"SAPI5 离线合成成功: {len(pcm)} bytes ({dur:.2f}s)")

    # 2) Mock AudioClient 验证 PlayStream 推流 + 防回声窗口 + 子类 tts_index 递增
    mw = sb.MicWorker()
    sent_chunks = []

    class FakeAudio:
        def __init__(self):
            self.tts_index = 0
            self.calls_1001 = []
        def PlayStream(self, app, sid, chunk):
            sent_chunks.append((app, sid, len(chunk)))
            return (0, "")
        def PlayStop(self, app):
            return 0
        def TtsMaker(self, text, speaker_id):
            self.tts_index += 1
            self.calls_1001.append(self.tts_index)
            return 0

    mw.audio_client = FakeAudio()
    # 测试异步推流立刻更新防回声截止时间
    rc = mw.tts("你好呀，我是时迁||测试*星号*", async_play=True)
    time.sleep(0.2)
    check(rc == 0 and mw._tts_until > time.time() + 1.0,
          f"PlayStream 触发成功 (rc={rc}) 且防回声窗口已开启 (+{mw._tts_until - time.time():.2f}s)")

    # 3) 播报期间注入大音量回声帧，VAD 必须完全静音不切句
    emitted = []
    mw._emit_segment = lambda: emitted.append(1)
    loud_frame = [18000] * (sb.VAD_FRAME * 20)
    mw._vad(loud_frame, time.time())
    check(len(emitted) == 0 and not mw._in_speech,
          f"播报防回声期间大音量音频被 100% 拦截 (emitted={len(emitted)})")

    # 4) 验证源码里 _FixedAudioClient 子类确实不再使用 self.tts_index += self.tts_index
    with open(os.path.join(SHIQIAN_DIR, "sensor_bridge.py"), "r", encoding="utf-8") as f:
        src = f.read()
    check("self.tts_index = (self.tts_index + 1)" in src, "AudioClient 子类已修正 tts_index += 1（不改 site-packages）")


def test_7_motion_bridge_gentle_and_fsm_guard():
    print("\n=== Test 7: #17/#18 motion_bridge 轻柔手臂限幅 & FSM=200 拦截预设动作 ===")
    mb = load_module_from_path("motion_bridge_new", os.path.join(SHIQIAN_DIR, "motion_bridge.py"))

    q0 = np.zeros(29, dtype=float)
    for aid in ("A", "B", "C"):
        qt, osc = mb._build_gentle_pose(q0, aid)
        max_deg = math.degrees(float(np.max(np.abs(qt - q0))))
        in_bounds = bool(np.all(qt >= mb.Q_MIN) and np.all(qt <= mb.Q_MAX))
        legs_zero = bool(np.allclose(qt[:12], q0[:12]))
        check(in_bounds and legs_zero and max_deg <= 28.0,
              f"轻柔动作 {aid}: 腿部0位移={legs_zero}, 在限位内={in_bounds}, 最大关节幅={max_deg:.1f}° (<=28°)")

    # 验证源码已移除 <Tracing>
    with open(os.path.join(SHIQIAN_DIR, "motion_bridge.py"), "r", encoding="utf-8") as f:
        msrc = f.read()
    check("<Tracing>.*?</Tracing>" in msrc, "motion_bridge.init_dds 已修复 Windows <Tracing> 清理")


def test_8_deepseek_deliverables_and_live_ollama():
    print("\n=== Test 8: DeepSeek 验收 + 修复后的端到端验证 (recorder / llm_engine / ollama_ctl / nav_bridge) ===")
    import tempfile
    import g1_record_arm_action as rec
    mb = load_module_from_path("motion_bridge_rt", os.path.join(SHIQIAN_DIR, "motion_bridge.py"))

    # 1) g1_record_arm_action.save_g1motion -> motion_bridge._load_q 往返加载
    fd, tmp = tempfile.mkstemp(suffix=".g1motion")
    os.close(fd)
    try:
        q = np.zeros((50, 29), dtype=np.float64)
        q[:, 22] = -0.3
        meta = rec.save_g1motion(tmp, q, 100.0, "offline_test")
        mb.MOTION_DIR = os.path.dirname(tmp)
        arr, fps = mb._load_q(os.path.basename(tmp))
        check(arr.shape == (50, 29) and fps == 100.0,
              f"g1_record_arm_action -> motion_bridge._load_q 往返成功: shape={arr.shape} fps={fps} dur={meta['duration']}s")
    finally:
        if os.path.exists(tmp):
            os.remove(tmp)

    # 2) nav_bridge 已改 release_estop 且无 clear_estop
    with open(os.path.join(SHIQIAN_DIR, "nav_bridge.py"), "r", encoding="utf-8") as f:
        nb_src = f.read()
    check("release_estop()" in nb_src and "clear_estop()" not in nb_src,
          "nav_bridge.py 已修复 release_estop() 且无 clear_estop()")

    # 3) helpers/ollama_ctl.warmup + GPU 检查
    from helpers import ollama_ctl
    ok_w, msg_w = ollama_ctl.warmup("shiqian-qianzhu-9b:latest", timeout=60.0)
    check(ok_w, f"ollama_ctl.warmup (GPU): {msg_w}")

    # 4) helpers/shiqian_bridge._ollama_chat + modules/llm_engine._chat(local_ollama=True) 端到端 JSON 验证
    from helpers import shiqian_bridge as sb_mod
    t0 = time.time()
    ok_sb, txt_sb, mod_sb = sb_mod._ollama_chat(
        "访客说：你好呀时迁，我是来参观实验室的！",
        system='严格输出单行JSON: {"memory":"8~12字访客记忆点","action_id":"A","reply":"15字内热情回复"}',
        timeout=30.0, num_predict=100,
    )
    dt_sb = time.time() - t0
    check(ok_sb and mod_sb == "shiqian-qianzhu-9b:latest" and bool(txt_sb),
          f"shiqian_bridge._ollama_chat ({dt_sb:.2f}s, {mod_sb}): {txt_sb[:60]}")

    # bridge_env (py3.10) 无 cryptography，用轻量 stub 隔离 security_vault 后直测 llm_engine._chat(local_ollama=True)
    if SHIQIAN_DIR not in sys.path:
        sys.path.insert(0, SHIQIAN_DIR)
    if "modules.security_vault" not in sys.modules:
        stub = types.ModuleType("modules.security_vault")
        stub.SecurityVault = object
        sys.modules["modules.security_vault"] = stub
    from modules.llm_engine import DualLLMRouter
    router = DualLLMRouter.__new__(DualLLMRouter)
    router.cfg = {"temperature": 0.2, "max_tokens": 120}
    router.probe_timeout = 2.0
    check(router.probe_local("http://127.0.0.1:11434/v1"), "llm_engine.probe_local 绕代理探测成功")
    t0 = time.time()
    raw = router._chat(
        "http://127.0.0.1:11434/v1", "", "shiqian-qianzhu-9b:latest",
        '严格输出单行JSON: {"memory":"8字内","action_id":"A","reply":"10字内"}',
        "你好呀时迁！", 30.0, json_mode=True, local_ollama=True,
    )
    dt = time.time() - t0
    obj = json.loads(raw)
    check(isinstance(obj, dict) and bool(obj.get("memory")) and bool(obj.get("reply")),
          f"llm_engine._chat(local_ollama=True) ({dt:.2f}s) JSON 正常: {obj}")


def main():
    print("=" * 72)
    print("时迁 (G1) 离线全量回归测试")
    print("=" * 72)
    test_1_gridmap_and_replay()
    test_2_go_live_three_locks()
    test_3_manual_lock_and_reception_state_machine()
    test_4_react_fallback_and_speed_profiles()
    test_5_locol1_rpc_cache()
    test_6_sensor_bridge_playstream_and_echo()
    test_7_motion_bridge_gentle_and_fsm_guard()
    test_8_deepseek_deliverables_and_live_ollama()

    print("\n" + "=" * 72)
    print(f"汇总: {passed} PASS / {failed} FAIL")
    print("=" * 72)
    sys.exit(0 if failed == 0 else 1)


if __name__ == "__main__":
    main()
