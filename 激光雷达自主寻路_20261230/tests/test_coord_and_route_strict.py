# -*- coding: utf-8 -*-
"""Comprehensive offline verification for 2026-12-30 coordinate frame & strict drawn-route fixes."""
import math
import os
import sys
import time
import types

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
LIDAR_NAV = os.path.join(ROOT, "lidar_nav")
if LIDAR_NAV not in sys.path:
    sys.path.insert(0, LIDAR_NAV)
if ROOT not in sys.path:
    sys.path.insert(1, ROOT)

from core.cloud import transform_xy
from core.local_avoid import DWA, PurePursuit, wrap_angle
from core.real import RealBackend, _extract_yaw, _resolve_iface, _wrap
from core.runner import NavRunner
from core.sim import SimBackend


def _yaw_to_quat(yaw):
    return (math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0))


def _world_to_body(pts_w, x, y, yaw):
    c, s = math.cos(-yaw), math.sin(-yaw)
    dx = pts_w[:, 0] - x
    dy = pts_w[:, 1] - y
    out = pts_w.copy()
    out[:, 0] = dx * c - dy * s
    out[:, 1] = dx * s + dy * c
    return out


def _make_fake_dds(monkey_subs):
    """Install minimal fake unitree_sdk2py modules to capture DDS callbacks."""
    pkg = types.ModuleType("unitree_sdk2py")
    core = types.ModuleType("unitree_sdk2py.core")
    ch = types.ModuleType("unitree_sdk2py.core.channel")
    idl = types.ModuleType("unitree_sdk2py.idl")
    ug = types.ModuleType("unitree_sdk2py.idl.unitree_go")
    ug_msg = types.ModuleType("unitree_sdk2py.idl.unitree_go.msg")
    ug_dds = types.ModuleType("unitree_sdk2py.idl.unitree_go.msg.dds_")
    uh = types.ModuleType("unitree_sdk2py.idl.unitree_hg")
    uh_msg = types.ModuleType("unitree_sdk2py.idl.unitree_hg.msg")
    uh_dds = types.ModuleType("unitree_sdk2py.idl.unitree_hg.msg.dds_")

    class _Sub:
        def __init__(self, topic, _typ):
            self.topic = topic

        def Init(self, cb, qlen=10):
            monkey_subs[self.topic] = cb

        def Close(self):
            pass

    ch.ChannelSubscriber = _Sub
    ch.ChannelFactoryInitialize = lambda *a, **k: None
    ch.ChannelConfigHasInterface = '<NetworkInterface name="$__IF_NAME__$" priority="default"/>'
    ug_dds.SportModeState_ = object
    uh_dds.LowState_ = object
    uh_dds.BmsState_ = object

    mods = {
        "unitree_sdk2py": pkg,
        "unitree_sdk2py.core": core,
        "unitree_sdk2py.core.channel": ch,
        "unitree_sdk2py.idl": idl,
        "unitree_sdk2py.idl.unitree_go": ug,
        "unitree_sdk2py.idl.unitree_go.msg": ug_msg,
        "unitree_sdk2py.idl.unitree_go.msg.dds_": ug_dds,
        "unitree_sdk2py.idl.unitree_hg": uh,
        "unitree_sdk2py.idl.unitree_hg.msg": uh_msg,
        "unitree_sdk2py.idl.unitree_hg.msg.dds_": uh_dds,
    }
    saved = {k: sys.modules.get(k) for k in mods}
    sys.modules.update(mods)
    return saved


def _restore_mods(saved):
    for k, v in saved.items():
        if v is None:
            sys.modules.pop(k, None)
        else:
            sys.modules[k] = v


class _Imu:
    def __init__(self, q, rpy):
        self.quaternion = q
        self.rpy = rpy
        self.accelerometer = (0.0, 0.0, 9.81)


class _Motor:
    def __init__(self, tau=0.0):
        self.tau_est = tau


class _OdomMsg:
    def __init__(self, px, py, q, rpy=(0.0, 0.0, 0.0)):
        self.position = (px, py, 0.0)
        self.imu_state = _Imu(q, rpy)
        self.velocity = (0.0, 0.0, 0.0)
        self.yaw_speed = 0.0


class _LowMsg:
    def __init__(self, q, rpy):
        self.imu_state = _Imu(q, rpy)
        self.motor_state = [_Motor(0.0) for _ in range(12)]


def _make_backend_with_cbs():
    subs = {}
    saved = _make_fake_dds(subs)
    try:
        b = RealBackend(read_odom=True, send_vel_enabled=False)
        b._dds_inited = True
        assert b.start_odom() is True
        b._start_body()
        return b, subs["rt/odommodestate"], subs["rt/lowstate"]
    finally:
        _restore_mods(saved)


def _room_wall_world():
    # A clean box room with fixed corner marker at (3.0, 0.0) and north wall at y=2.5
    pts = []
    for x in np.linspace(-2.0, 3.0, 26):
        pts.append([x, 2.5, 0.3])
        pts.append([x, -2.5, 0.3])
    for y in np.linspace(-2.5, 2.5, 26):
        pts.append([3.0, y, 0.3])
        pts.append([-2.0, y, 0.3])
    return np.asarray(pts, np.float32)


def _min_dist_to_route(x, y, route):
    best = 1e9
    for i in range(len(route) - 1):
        ax, ay = route[i]
        bx, by = route[i + 1]
        vx, vy = bx - ax, by - ay
        l2 = vx * vx + vy * vy
        t = 0.0 if l2 < 1e-9 else max(0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / l2))
        px, py = ax + t * vx, ay + t * vy
        d = math.hypot(x - px, y - py)
        if d < best:
            best = d
    return best


def test_resolve_iface():
    sample_zh = """
Windows IP Configuration

Ethernet adapter 以太网 2:

   Connection-specific DNS Suffix  . :
   IPv4 Address. . . . . . . . . . . : 192.168.123.222(Preferred)
   Subnet Mask . . . . . . . . . . . : 255.255.255.0

Ethernet adapter Ethernet:

   IPv4 Address. . . . . . . . . . . : 172.30.99.164
"""
    a, ip = _resolve_iface(sample_zh)
    assert a == "以太网 2" and ip == "192.168.123.222", (a, ip)

    sample_cn = """
以太网适配器 以太网:

   IPv4 地址 . . . . . . . . . . . . : 192.168.123.161(首选)
"""
    a2, ip2 = _resolve_iface(sample_cn)
    assert a2 == "以太网" and ip2 == "192.168.123.161", (a2, ip2)

    sample_en = """
Ethernet adapter Ethernet:

   IPv4 Address. . . . . . . . . . . : 192.168.123.200
"""
    a3, ip3 = _resolve_iface(sample_en)
    assert a3 == "Ethernet" and ip3 == "192.168.123.200", (a3, ip3)
    print("PASS test_resolve_iface")


def test_extract_yaw():
    # 1) Valid unit quaternion
    y = _extract_yaw(_Imu(_yaw_to_quat(math.radians(60)), (0.0, 0.0, 0.0)))
    assert abs(_wrap(y - math.radians(60))) < 1e-6, y
    # 2) Zero quaternion falls back to rpy[2]
    y2 = _extract_yaw(_Imu((0.0, 0.0, 0.0, 0.0), (0.0, 0.0, math.radians(-120))))
    assert abs(_wrap(y2 - math.radians(-120))) < 1e-6, y2
    # 3) Non-unit quaternion (norm^2 > 4) falls back to rpy[2]
    y3 = _extract_yaw(_Imu((3.0, 0.0, 0.0, 3.0), (0.0, 0.0, math.radians(35))))
    assert abs(_wrap(y3 - math.radians(35))) < 1e-6, y3
    # 4) Slightly unnormalized quaternion (0.25 < n2 < 4.0) gets normalized
    q = tuple(c * 1.3 for c in _yaw_to_quat(math.radians(-45)))
    y4 = _extract_yaw(_Imu(q, (0.0, 0.0, 0.0)))
    assert abs(_wrap(y4 - math.radians(-45))) < 1e-6, y4
    print("PASS test_extract_yaw")


def test_world_frame_invariance_modes():
    wall_w = _room_wall_world()
    angles = [0, 45, 90, 180, -90, 0]
    yaw0_world = math.radians(132.0)

    def check_mode(mode):
        b, odom_cb, low_cb = _make_backend_with_cbs()
        for deg in angles:
            ang = math.radians(deg)
            raw_yaw = _wrap(yaw0_world + ang)
            if mode == "odom_quat":
                odom_cb(_OdomMsg(1.0, 2.0, _yaw_to_quat(raw_yaw), (0, 0, raw_yaw)))
                assert b.status()["pose_src"] == "odom"
            elif mode == "odom_zero_quat_rpy":
                odom_cb(_OdomMsg(1.0, 2.0, (0.0, 0.0, 0.0, 0.0), (0, 0, raw_yaw)))
                assert b.status()["pose_src"] == "odom"
            elif mode == "odom_frozen_imu":
                low_cb(_LowMsg(_yaw_to_quat(raw_yaw), (0, 0, raw_yaw)))
                odom_cb(_OdomMsg(1.0, 2.0, _yaw_to_quat(yaw0_world), (0, 0, yaw0_world)))
                if abs(deg) > 10:
                    assert b.status()["pose_src"] == "odom+imu", (deg, b.status()["pose_src"])
            elif mode == "imu_only":
                low_cb(_LowMsg(_yaw_to_quat(raw_yaw), (0, 0, raw_yaw)))
                assert b.status()["pose_src"] == "imu_only"
            x, y, yaw = b.pose()
            body = _world_to_body(wall_w, x, y, yaw)
            recon = transform_xy(body, x, y, yaw)
            err = float(np.max(np.hypot(recon[:, 0] - wall_w[:, 0], recon[:, 1] - wall_w[:, 1])))
            assert err < 1e-4, f"{mode} deg={deg} err={err}"
            assert b.pose_valid() is True

    for m in ("odom_quat", "odom_zero_quat_rpy", "odom_frozen_imu", "imu_only"):
        check_mode(m)
    print("PASS test_world_frame_invariance_modes")


def test_frame_pose_sync_and_invalid_guard():
    b, odom_cb, _low_cb = _make_backend_with_cbs()
    wall_w = np.array([[2.0, 0.0, 0.3], [2.0, 0.5, 0.3], [2.0, -0.5, 0.3]], np.float32)

    # Simulate continuous rotation at 0.5 rad/s with pose history
    t0 = time.time() - 0.30
    w_rate = 0.5
    with b._lock:
        b._pose_src = "odom"
        b._yaw_origin = 0.0
        b._pos_origin = (0.0, 0.0)
        b._pose_hist.clear()
        for k in range(31):
            tk = t0 + k * 0.01
            b._pose_hist.append((tk, 0.0, 0.0, w_rate * (tk - t0)))
        b._pose_t = time.time()
        b._yaw = w_rate * 0.30

    # Frame finishes at t0 + 0.25 with frame_sec=0.10 -> midpoint is t0 + 0.20
    t_end = t0 + 0.25
    t_mid = t_end - 0.5 * b.drv.frame_sec
    true_yaw_mid = w_rate * (t_mid - t0)
    body_mid = _world_to_body(wall_w, 0.0, 0.0, true_yaw_mid)
    pts_mm = [(float(p[0] * 1000.0), float(p[1] * 1000.0), float(p[2] * 1000.0), 100, 0)
              for p in body_mid]
    b._on_frame(1, pts_mm, t_end)
    xyz, _refl, fpose, fok = b.frame_with_pose()
    assert fok is True
    recon = transform_xy(xyz, *fpose)
    max_err = float(np.max(np.hypot(recon[:, 0] - wall_w[:, 0], recon[:, 1] - wall_w[:, 1])))
    # Grid cell is 0.05m
    assert max_err < 0.05, f"pose sync error too high: {max_err}"

    # Verify pose_valid() == False blocks gm.integrate() in NavRunner._tick()
    b2, _o2, _l2 = _make_backend_with_cbs()
    r = NavRunner(b2, sim=False)
    # Seed a known world wall
    seed = np.array([[2.0, y, 0.3] for y in np.linspace(-1.0, 1.0, 21)], np.float32)
    r.gm.integrate(seed, robot_xy=None)
    occ_before = r.gm.occ.copy()

    # Inject a fake body-frame frame with pose_ok=False
    pts_bad = [(1000.0, float(y * 1000.0), 300.0, 100, 0) for y in np.linspace(-0.5, 0.5, 11)]
    b2._on_frame(1, pts_bad, time.time())
    assert b2.pose_valid() is False
    for _ in range(6):
        r._tick(0.1)
    assert np.array_equal(r.gm.occ, occ_before), "invalid pose must NOT corrupt world map"
    assert r._stream_ok is False
    print("PASS test_frame_pose_sync_and_invalid_guard")


def _run_route_sim(sim, route, max_steps=600, dt=0.10):
    r = NavRunner(sim, sim=True)
    # Warm up map with several ticks so room walls are integrated
    for _ in range(12):
        r._tick(dt)
    r.set_route(route)
    assert r.state == "driving", (r.state, r.msg)
    max_cte = 0.0
    vfh_steps = 0
    path_i_hist = []
    for step in range(max_steps):
        sim.step(dt)
        r._tick(dt)
        sim.send_vel(r.v, r.w, r.vy)
        x, y, _yaw = sim.pose()
        cte = _min_dist_to_route(x, y, route)
        if cte > max_cte:
            max_cte = cte
        if r.avoid_info.get("mode") == "vfh":
            vfh_steps += 1
        path_i_hist.append(r.path_i)
        if r.state == "arrived":
            return r, max_cte, vfh_steps, path_i_hist, step + 1
    return r, max_cte, vfh_steps, path_i_hist, max_steps


def _make_sim_from_pts(pts_xyz, start=(0.0, 0.0, 0.0)):
    import json, tempfile
    tmp = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False, encoding="utf-8")
    try:
        json.dump({"points": [[float(p[0]), float(p[1]), float(p[2]), 120] for p in pts_xyz]}, tmp)
        tmp.close()
        sim = SimBackend(tmp.name)
        sim.x, sim.y, sim.yaw = float(start[0]), float(start[1]), float(start[2])
        return sim
    finally:
        try:
            os.unlink(tmp.name)
        except OSError:
            pass


def _dense_box(xmin, xmax, ymin, ymax, step=0.05):
    pts = []
    for x in np.arange(xmin, xmax + 1e-6, step):
        pts.append([x, ymin, 0.3])
        pts.append([x, ymax, 0.3])
    for y in np.arange(ymin, ymax + 1e-6, step):
        pts.append([xmin, y, 0.3])
        pts.append([xmax, y, 0.3])
    return np.asarray(pts, np.float32)


def test_strict_drawn_routes():
    # (a) 180-degree opposite start on an L-route in an open room
    room = _dense_box(-2.0, 3.0, -2.5, 2.5, step=0.05)
    sim_a = _make_sim_from_pts(room, start=(0.0, 0.0, math.pi))
    route_a = [(0.0, 0.0), (1.2, 0.0), (1.2, 1.2)]
    r_a, cte_a, vfh_a, _pi_a, steps_a = _run_route_sim(sim_a, route_a, max_steps=500)
    assert r_a.state == "arrived", (r_a.state, r_a.msg, sim_a.pose(), steps_a)
    assert vfh_a == 0, f"unexpected VFH hijack on open L-route: {vfh_a}"
    assert cte_a < 0.20, f"L-route cross-track error too large: {cte_a:.3f}m"
    print(f"  L-route 180deg: arrived in {steps_a} steps, max_cte={cte_a:.3f}m, vfh={vfh_a}")

    # (b) Hairpin / U-turn route (no shortcutting or jumping back to 0)
    big_room = _dense_box(-2.0, 4.0, -3.0, 3.0, step=0.05)
    sim_b = _make_sim_from_pts(big_room, start=(0.0, 0.0, 0.0))
    route_b = [(0.0, 0.0), (2.2, 0.0), (2.2, 0.7), (0.2, 0.7)]
    r_b, cte_b, _vfh_b, pi_b, steps_b = _run_route_sim(sim_b, route_b, max_steps=700)
    assert r_b.state == "arrived", (r_b.state, r_b.msg, sim_b.pose(), steps_b)
    # Check robot actually reached the apex (x > 2.0) and didn't shortcut straight to (0.2, 0.7)
    max_x = max(p[0] for p in r_b.track)
    assert max_x > 2.0, f"U-turn shortcut detected! max_x={max_x:.2f}"
    assert cte_b < 0.20, f"U-turn cross-track error too large: {cte_b:.3f}m"
    print(f"  U-turn route: arrived in {steps_b} steps, max_x={max_x:.2f}m, max_cte={cte_b:.3f}m")

    # (c) Pre-rotated -90 deg in scene_lab.json room (demo/scene_lab.json)
    scene_path = os.path.join(LIDAR_NAV, "demo", "scene_lab.json")
    assert os.path.isfile(scene_path), f"missing {scene_path}"
    sim_c = SimBackend(scene_path)
    sim_c.x, sim_c.y, sim_c.yaw = 0.0, 0.0, -math.pi / 2.0
    r_c = NavRunner(sim_c, sim=True)
    for _ in range(12):
        r_c._tick(0.10)
    # Verify walls remain invariant after 180deg flip
    occ0 = r_c.gm.occ.copy()
    sim_c.yaw = math.pi / 2.0
    for _ in range(6):
        r_c._tick(0.10)
    overlap = int(((occ0 > 0) & (r_c.gm.occ > 0)).sum())
    total = max(1, int((occ0 > 0).sum()))
    ratio = overlap / total
    assert ratio > 0.90, f"scene_lab walls drifted on 180deg flip: overlap={ratio:.2f}"
    # Also walk a short collision-free route starting pre-rotated -90 deg
    sim_d = SimBackend(scene_path)
    sim_d.x, sim_d.y, sim_d.yaw = 0.0, 0.0, -math.pi / 2.0
    route_d = [(0.0, 0.0), (1.0, 0.0), (1.5, 0.5)]
    r_d, cte_d, vfh_d, _pi_d, steps_d = _run_route_sim(sim_d, route_d, max_steps=600)
    assert r_d.state == "arrived", (r_d.state, r_d.msg, sim_d.pose(), steps_d)
    print(f"  scene_lab 180deg wall overlap: {ratio:.3f}; -90deg route: arrived in {steps_d} steps, max_cte={cte_d:.3f}m, vfh={vfh_d}")
    print("PASS test_strict_drawn_routes")


if __name__ == "__main__":
    test_resolve_iface()
    test_extract_yaw()
    test_world_frame_invariance_modes()
    test_frame_pose_sync_and_invalid_guard()
    test_strict_drawn_routes()
    print("ALL COORD & ROUTE STRICT TESTS OK")
