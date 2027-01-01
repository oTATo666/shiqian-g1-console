# -*- coding: utf-8 -*-
"""激光雷达「隔空空气琴」后端双臂指挥映射与安全闸门单元测试（纯离线）。"""
import os
import sys

import numpy as np
import pytest

SHIQIAN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if SHIQIAN_DIR not in sys.path:
    sys.path.insert(0, SHIQIAN_DIR)

import motion_bridge as mb  # noqa: E402


def _stand_q0():
    q0 = np.zeros(mb.NUM_JOINTS, dtype=float)
    q0[18] = 1.05
    q0[25] = 1.05
    q0[14] = 0.02
    return q0


def test_airharp_pose_safety_bounds_across_360():
    q0 = _stand_q0()
    for ang in range(-180, 181, 15):
        for dist in (0.5, 1.0, 1.6, 2.2):
            for pres in (False, True):
                qt = mb._compute_airharp_target_q(q0, angle_deg=ang, dist_m=dist, energy=0.9, present=pres, t_now=0.35)
                assert qt.shape == (mb.NUM_JOINTS,)
                assert np.all(qt >= mb.Q_MIN - 1e-9)
                assert np.all(qt <= mb.Q_MAX + 1e-9)
                # 腿部关节 0..11 零变化
                assert np.allclose(qt[:12], q0[:12])
                # 腰部直立锁死在 F4 安全范围内
                assert qt[13] == 0.0
                assert -0.12 <= qt[14] <= -0.04
                # 防前倾：shoulder pitch 增量不超过 0.90 rad
                assert (q0[15] - qt[15]) <= 0.90 + 1e-6
                assert (q0[22] - qt[22]) <= 0.90 + 1e-6


def test_airharp_left_right_center_symmetry():
    q0 = _stand_q0()
    ql = mb._compute_airharp_target_q(q0, angle_deg=45.0, dist_m=1.0, energy=0.8, present=True, t_now=0.0)
    qr = mb._compute_airharp_target_q(q0, angle_deg=-45.0, dist_m=1.0, energy=0.8, present=True, t_now=0.0)
    # 左侧来人左臂抬得更高；右侧来人镜像对称
    assert (q0[15] - ql[15]) > (q0[22] - ql[22])
    assert (q0[22] - qr[22]) > (q0[15] - qr[15])
    assert ql[15] == pytest.approx(qr[22], abs=1e-6)
    assert ql[16] == pytest.approx(-qr[23], abs=1e-6)

    qc = mb._compute_airharp_target_q(q0, angle_deg=0.0, dist_m=1.0, energy=0.8, present=True, t_now=0.0)
    assert qc[15] == pytest.approx(qc[22], abs=1e-6)
    assert qc[16] == pytest.approx(-qc[23], abs=1e-6)


def test_airharp_fsm_whitelist_and_dry_lifecycle(monkeypatch):
    for bad_fsm in (0, 1, 2, 3, 4, 702, 706):
        monkeypatch.setattr(mb, "_read_fsm_id", lambda timeout=2.5, attempts=2, _f=bad_fsm: (_f, ""))
        ok, code, _ = mb.start_airharp(dry=True)
        assert not ok and code == 409, f"FSM={bad_fsm} should be blocked"

    monkeypatch.setattr(mb, "_read_fsm_id", lambda timeout=2.5, attempts=2: (802, ""))
    ok, code, _ = mb.start_airharp(dry=True)
    assert ok and code == 200
    ok_t, info = mb.update_airharp_target(angle_deg=32.0, dist_m=1.25, energy=0.75, present=True)
    assert ok_t and info["active"] and info["angle_deg"] == 32.0
    st = mb.get_airharp_state()
    assert st["active"] and st["dry"] and st["dist_m"] == 1.25
    ok_s, _ = mb.stop_airharp()
    assert ok_s
    import time
    for _ in range(20):
        if not mb.get_airharp_state()["active"]:
            break
        time.sleep(0.05)
    assert not mb.get_airharp_state()["active"]


def test_airharp_speaker_synth_pcm_all_timbres():
    import airharp_speaker as spk

    for tb in ("guzheng", "harp", "chime"):
        raw = spk.synth_note_pcm(392.0, timbre=tb, dur_s=0.80, gain=0.80)
        assert isinstance(raw, bytes)
        assert len(raw) == int(round(16000 * 0.80)) * 2
        assert len(raw) <= spk.MAX_NOTE_BYTES
        arr = np.frombuffer(raw, dtype="<i2")
        assert np.max(np.abs(arr)) <= 32767
        assert float(np.sqrt(np.mean(arr.astype(np.float64) ** 2))) > 1000.0

