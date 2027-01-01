# -*- coding: utf-8 -*-
"""shiqian_v9 v2 融合激光雷达避障算法单元测试（纯离线，零硬件依赖）。"""
import io
import json
import math
import os
import sys
import urllib.error

import pytest

SHIQIAN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if SHIQIAN_DIR not in sys.path:
    sys.path.insert(0, SHIQIAN_DIR)

import lidar_mid360 as lm  # noqa: E402
import motion_bridge as mb  # noqa: E402


def _cluster(cx, cy, cz, n=12, spread=0.04, refl=120):
    pts = []
    for i in range(n):
        ang = 2.0 * math.pi * i / n
        dx = spread * math.cos(ang)
        dy = spread * math.sin(ang)
        dz = 0.01 * ((i % 3) - 1)
        pts.append((cx + dx, cy + dy, cz + dz, refl))
    return pts


def _ring_points(radius=3.5, z=0.5, per_sector=10):
    pts = []
    for si in range(12):
        base_deg = si * 30.0 + 15.0
        for k in range(per_sector):
            ang = math.radians(base_deg + (k - per_sector / 2) * 1.2)
            pts.append((radius * math.cos(ang), radius * math.sin(ang), z, 100))
    return pts


def test_floor_and_ceiling_rejected_base_frame():
    # 基座脚底系：地面 z=0.02、天花板 z=2.2，应全部过滤
    pts = _ring_points(radius=1.8, z=0.02, per_sector=10) + _ring_points(radius=1.8, z=2.20, per_sector=10)
    obs = lm.evaluate_obstacles(pts, ts=10.0)
    assert obs["z_band"] == [0.12, 1.45]
    assert obs["points_used"] == 0
    assert obs["nearest"] is None
    assert obs["danger_level"] == "unknown"  # 覆盖率为 0，绝不误报 clear


def test_floor_and_ceiling_rejected_radar_center_frame():
    # 雷达光心系：大量地面点 z=-0.85 拉低中位数，少量天花板点 z=+1.30，应选用 [-0.65, 0.75] 并全部过滤
    pts = _ring_points(radius=1.5, z=-0.85, per_sector=12) + _ring_points(radius=1.5, z=1.30, per_sector=6)
    obs = lm.evaluate_obstacles(pts, ts=10.0)
    assert obs["z_band"] == [-0.65, 0.75]
    assert obs["points_used"] == 0
    assert obs["nearest"] is None
    assert obs["danger_level"] == "unknown"


def test_self_reflection_rejected():
    # r = 0.15~0.25m 机身/出窗自反射应全部剔除，远处 3.5m 全圈正常可见
    pts = _ring_points(radius=3.5, z=0.5, per_sector=10)
    pts.extend(_cluster(0.18, 0.0, 0.5, n=12, spread=0.02))
    pts.extend(_cluster(-0.22, 0.0, 0.5, n=12, spread=0.02))
    obs = lm.evaluate_obstacles(pts, ts=10.0)
    assert obs["front_corridor_m"] is None
    assert obs["nearest"] is not None and obs["nearest"] > 3.0
    assert obs["danger_level"] == "clear"
    assert obs["coverage"] == 1.0


def test_isolated_flying_noise_rejected():
    # 正前 0.40m 只有 2 个孤立飞点，不应触发 near 误报
    pts = _ring_points(radius=3.5, z=0.5, per_sector=10)
    pts.append((0.40, 0.02, 0.50, 80))
    pts.append((0.42, -0.03, 0.52, 80))
    obs = lm.evaluate_obstacles(pts, ts=10.0)
    assert obs["danger_level"] == "clear"
    assert obs["nearest"] is not None and obs["nearest"] > 3.0
    assert obs["front_corridor_m"] is None


def test_real_front_obstacle_cluster():
    # 正前 x=0.60m 实体障碍（15 点簇），应准确输出 front_corridor_m ~ 0.60、near、扇区 0
    pts = _ring_points(radius=3.5, z=0.5, per_sector=10)
    pts.extend(_cluster(0.60, 0.05, 0.50, n=15, spread=0.04))
    obs = lm.evaluate_obstacles(pts, ts=10.0)
    assert obs["front_corridor_m"] is not None
    assert 0.54 <= obs["front_corridor_m"] <= 0.66
    assert obs["danger_level"] == "near"
    assert obs["danger_sector"] == 0
    assert obs["nearest"] is not None and 0.54 <= obs["nearest"] <= 0.66


def test_blind_zone_forces_unknown_and_front_memory_holds():
    w = lm.LidarWorker(enable=False)
    # 帧 1：正前方 0.55m 看到障碍，但其余扇区空（覆盖率低）
    front_pts = _cluster(0.55, 0.05, 0.50, n=15, spread=0.04)
    w._publish_frame(front_pts, ts=100.0)
    o1 = w.obstacles()
    assert o1["front_live_m"] is not None and 0.49 <= o1["front_live_m"] <= 0.61
    assert o1["front_corridor_m"] == o1["front_live_m"]
    assert o1["danger_level"] == "near"
    assert o1["coverage"] < 0.5

    # 帧 2（0.8s 后）：正前方落入物理盲区（点数 0），只有后方远点；记忆应保留 ~0.55m
    blind_pts = [( -3.0, 0.0, 0.50, 90)] * 10
    w._publish_frame(blind_pts, ts=100.8)
    o2 = w.obstacles()
    assert o2["front_blind"] is True
    assert o2["front_live_m"] is None
    assert o2["front_memory_m"] == o1["front_live_m"]
    assert o2["front_corridor_m"] == o1["front_live_m"]
    assert o2["danger_level"] == "unknown"  # 覆盖率不足绝不报 clear

    # 帧 3（2.0s 后，超过 1.5s 记忆窗）：记忆自动失效
    w._publish_frame(blind_pts, ts=102.0)
    o3 = w.obstacles()
    assert o3["front_memory_m"] is None
    assert o3["front_corridor_m"] is None


def test_snapshot_backward_compatibility():
    w = lm.LidarWorker(enable=False)
    w._publish_frame(_ring_points(radius=2.0, z=0.5, per_sector=10), ts=50.0)
    snap = w.snapshot()
    for legacy_key in (
        "enabled", "ip", "online", "discovered", "sn", "model", "firmware",
        "work_state", "work_state_name", "core_temp_c", "mac",
        "packets", "frames", "points", "points_per_sec", "packets_per_sec",
        "frames_per_sec", "max_gap_ms", "pkt_gaps_200ms", "rcvbuf_bytes",
        "last_ts", "config_ok", "error", "note", "sectors",
        "cloud_age_ms", "cloud_points", "sector_count", "sector_angle", "stale",
    ):
        assert legacy_key in snap, f"missing legacy key: {legacy_key}"
    for v2_key in (
        "algo_version", "sector_points", "blind_sectors", "coverage",
        "nearest", "nearest_angle_deg", "danger_level", "danger_sector",
        "front_corridor_m", "front_blind",
    ):
        assert v2_key in snap, f"missing v2 key: {v2_key}"
    assert snap["algo_version"] == "v2_fused"
    assert snap["danger_level"] == "far"
    assert len(snap["sectors"]) == 12
    assert len(snap["sector_points"]) == 12


def test_motion_bridge_prefers_obstacles_then_falls_back(monkeypatch):
    import time as _t

    class _FakeResp(io.BytesIO):
        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

    calls = []

    def fake_urlopen_obs(url, timeout=0.5):
        calls.append(url)
        if url.endswith("/lidar/obstacles"):
            return _FakeResp(json.dumps({
                "ok": True,
                "frame_age_ms": 80,
                "coverage": 0.833,
                "danger_level": "far",
                "front_corridor_m": 0.62,
                "front_blind": False,
                "front_memory_m": None,
            }).encode("utf-8"))
        raise AssertionError(f"unexpected fallback call: {url}")

    mb._front_obs_cache.update({"ts": 0.0, "dist": None, "reason": ""})
    monkeypatch.setattr(mb.urllib.request, "urlopen", fake_urlopen_obs)
    d1 = mb._front_obstacle_dist_m()
    assert d1 == 0.62
    assert calls == [mb.SENSOR_URL + "/lidar/obstacles"]

    # 模拟旧版 sensor_bridge 无 /lidar/obstacles (404) -> 自动降级 /lidar/cloud 并校验新鲜度
    calls.clear()

    def fake_urlopen_fallback(url, timeout=0.5):
        calls.append(url)
        if url.endswith("/lidar/obstacles"):
            raise urllib.error.HTTPError(url, 404, "not found", None, None)
        pts = [[0.70 + i * 0.01, 0.0, 0.50, 100] for i in range(6)]
        return _FakeResp(json.dumps({"ok": True, "ts": _t.time(), "points": pts}).encode("utf-8"))

    mb._front_obs_cache.update({"ts": 0.0, "dist": None, "reason": ""})
    monkeypatch.setattr(mb.urllib.request, "urlopen", fake_urlopen_fallback)
    d2 = mb._front_obstacle_dist_m()
    assert d2 == pytest.approx(0.74, abs=1e-3)
    assert len(calls) == 2
    assert calls[0].endswith("/lidar/obstacles")
    assert "/lidar/cloud?" in calls[1]


def test_f1_unknown_or_low_coverage_blocks_forward_walk(monkeypatch):
    class _FakeResp(io.BytesIO):
        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

    # 低覆盖率 / unknown 盲区 -> 必须返回 0.0 触发停步，绝不折叠为 9.9
    def fake_blind(url, timeout=0.5):
        return _FakeResp(json.dumps({
            "ok": True,
            "frame_age_ms": 50,
            "coverage": 0.083,
            "danger_level": "unknown",
            "front_blind": True,
            "front_live_m": None,
            "front_memory_m": None,
            "front_corridor_m": None,
        }).encode("utf-8"))

    mb._front_obs_cache.update({"ts": 0.0, "dist": None, "reason": ""})
    monkeypatch.setattr(mb.urllib.request, "urlopen", fake_blind)
    assert mb._front_obstacle_dist_m() == 0.0
    assert "盲区" in mb._front_obs_cache["reason"]

    # 高覆盖率且非 unknown（正常走廊前方无障）-> 允许返回 9.9 放行
    def fake_open(url, timeout=0.5):
        return _FakeResp(json.dumps({
            "ok": True,
            "frame_age_ms": 50,
            "coverage": 0.833,
            "danger_level": "far",
            "front_blind": False,
            "front_live_m": None,
            "front_memory_m": None,
            "front_corridor_m": None,
        }).encode("utf-8"))

    mb._front_obs_cache.update({"ts": 0.0, "dist": None, "reason": ""})
    monkeypatch.setattr(mb.urllib.request, "urlopen", fake_open)
    assert mb._front_obstacle_dist_m() == 9.9


def test_f2_stale_obstacles_and_stale_cloud_return_stop(monkeypatch):
    import time as _t

    class _FakeResp(io.BytesIO):
        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

    calls = []

    def fake_stale_obs(url, timeout=0.5):
        calls.append(url)
        if url.endswith("/lidar/obstacles"):
            return _FakeResp(json.dumps({
                "ok": True,
                "frame_age_ms": 3000,
                "coverage": 1.0,
                "danger_level": "clear",
                "front_corridor_m": None,
            }).encode("utf-8"))
        raise AssertionError("stale /lidar/obstacles must NOT fall back to /lidar/cloud")

    mb._front_obs_cache.update({"ts": 0.0, "dist": None, "reason": ""})
    monkeypatch.setattr(mb.urllib.request, "urlopen", fake_stale_obs)
    assert mb._front_obstacle_dist_m() == 0.0
    assert "过期" in mb._front_obs_cache["reason"]
    assert len(calls) == 1

    # 旧版 404 回退到过期 /lidar/cloud -> 同样返回 0.0 停步
    def fake_stale_cloud(url, timeout=0.5):
        if url.endswith("/lidar/obstacles"):
            raise urllib.error.HTTPError(url, 404, "not found", None, None)
        return _FakeResp(json.dumps({
            "ok": True,
            "ts": _t.time() - 5.0,
            "points": [[2.0, 0.0, 0.5, 100]] * 10,
        }).encode("utf-8"))

    mb._front_obs_cache.update({"ts": 0.0, "dist": None, "reason": ""})
    monkeypatch.setattr(mb.urllib.request, "urlopen", fake_stale_cloud)
    assert mb._front_obstacle_dist_m() == 0.0
    assert "过期" in mb._front_obs_cache["reason"]


def test_f3_arm_only_fsm_whitelist_blocks_non_standing(monkeypatch):
    import types

    class _FakeMotor:
        q = 0.0

    class _FakeImu:
        rpy = [0.0, 0.0, 0.0]

    class _FakeLs:
        imu_state = _FakeImu()
        motor_state = [_FakeMotor() for _ in range(29)]

    monkeypatch.setattr(mb, "init_dds", lambda: (True, "mock"))
    monkeypatch.setattr(mb, "_robot_reachable", lambda: True)
    monkeypatch.setattr(mb, "ensure_lowstate_sub", lambda: None)
    monkeypatch.setattr(mb, "_lowstate", {"msg": _FakeLs(), "ts": 1e18})
    monkeypatch.setattr(mb, "_lowstate_age_s", lambda: 0.05)

    for bad_fsm in (0, 1, 2, 3, 4, 702, 706):
        monkeypatch.setattr(mb, "_read_fsm_id", lambda timeout=2.5, attempts=2, _f=bad_fsm: (_f, ""))
        ok, code, msg = mb.start_wholebody_dance("sway_groove", dry=True)
        assert not ok and code == 409, f"FSM={bad_fsm} should be rejected, got {(ok, code, msg)}"

    assert set(mb.ARM_ONLY_ALLOWED_FSMS) == {200, 500, 501, 801, 802}
    assert types is not None


def test_f4_waist_pitch_clamped_safe():
    import numpy as np

    for q0_14, expect in [(-0.35, -0.12), (-0.08, -0.08), (-0.03, -0.04), (0.20, -0.04)]:
        got = float(np.clip(min(float(q0_14), -0.04), -0.12, -0.04))
        assert got == pytest.approx(expect, abs=1e-6)


def test_f5_height_band_ceiling_heavy_radar_frame():
    # 90 个天花板点 z=+1.10 + 12 个地面点 z=-0.80 + 10 个低矮障碍点 z=-0.10（光心系）
    pts = (
        [(2.0, 0.2 * (i % 5), 1.10, 90) for i in range(90)]
        + [(2.0, 0.2 * (i % 4), -0.80, 90) for i in range(12)]
        + _cluster(0.75, 0.05, -0.10, n=10, spread=0.03)
    )
    obs_auto = lm.evaluate_obstacles(pts, ts=10.0)
    assert obs_auto["z_band"] == [-0.65, 0.75]
    assert obs_auto["front_corridor_m"] is not None
    assert 0.68 <= obs_auto["front_corridor_m"] <= 0.82

    obs_base = lm.evaluate_obstacles(pts, ts=10.0, frame_mode="base")
    assert obs_base["z_band"] == [0.12, 1.45]
    assert obs_base["params"]["frame_mode"] == "base"
    assert obs_base["front_corridor_m"] == pytest.approx(2.0, abs=0.05)  # 漏掉了 z=-0.10 的 0.75m 低矮障碍


def test_f8_obstacles_deepcopy_and_malformed_row_parity(monkeypatch):
    w = lm.LidarWorker(enable=False)
    w._publish_frame(_ring_points(radius=2.0, z=0.5, per_sector=10), ts=20.0)
    o1 = w.obstacles()
    o1["params"]["thresholds"]["near"] = 999.0
    o2 = w.obstacles()
    assert o2["params"]["thresholds"]["near"] == lm.DANGER_NEAR_M

    ragged = [
        (0.60, 0.02, 0.50, 100),
        (0.61, 0.03, 0.50, 100),
        (0.59, 0.01, 0.50, 100),
        (0.62,),  # 畸形短行
        "bad",    # 非数值行
    ] + _ring_points(radius=2.5, z=0.5, per_sector=8)
    r_np = lm.evaluate_obstacles(ragged, ts=10.0)
    monkeypatch.setattr(lm, "np", None)
    r_py = lm.evaluate_obstacles(ragged, ts=10.0)
    for k in ("z_band", "points_used", "sectors", "sector_points", "blind_sectors",
              "coverage", "front_blind", "nearest", "nearest_angle_deg",
              "danger_level", "danger_sector", "front_live_m"):
        assert r_np[k] == r_py[k], f"mismatch on {k}: {r_np[k]} vs {r_py[k]}"

