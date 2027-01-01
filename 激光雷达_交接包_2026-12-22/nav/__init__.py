# -*- coding: utf-8 -*-
"""L3 导航底层 · 独立包

给游戏侧的唯一入口：

    from nav import Navigator

    nav = Navigator(dry=False)
    nav.start()
    nav.set_goal(2.0, 1.0, "前台")
    print(nav.status())

自动接待（任务层）：

    from nav import Navigator, ReceptionDirector, Script, Station

    d = ReceptionDirector(nav)
    d.stations = {"迎宾点": Station("迎宾点", 0.8, 0.0)}
    d.script = Script([{"do": "goto", "station": "迎宾点"},
                       {"do": "wait_guest", "timeout": 120},
                       {"do": "say", "text": "你好"}, {"do": "loop"}])
    d.speak = lambda t: ...      # 接 TTS
    d.play_pose = lambda n: ...  # 接 arm_sdk 动作库
    d.guest_present = lambda: ...  # 接视觉在场检测
    d.start()

设计约束（重要）
---------------
· **不 import `pipeline/` 或时迁的任何代码**。只通过 HTTP(5011) 和 DDS 交互。
· **不发 Damp**。只 StopMove。
· 传感器不健康 / 本体状态缺失 → 一律停（倾角与膝力矩读不到时不许走）。
"""
from .controller import Navigator, load_patrol_profiles
from .gridmap import GridMap
from .lidar_source import UnifiedLidarSource, is_udp_port_free
from .local_avoid import DWA, VFH, PurePursuit, SpeedLimit
from .localizer import ScanMatcherLocalizer
from .planner import AStar, path_length
from .reception import ReceptionDirector, Script, Station
from .route_manager import PatrolEngine, RouteManager, parse_virtual_line
from .safety import LocoL1, SafetyShell, can_damp_safe
from .sensors import SensorHub, attach_dds
from .voice_gate import VoiceGate, get_voice_gate

__all__ = [
    "Navigator", "load_patrol_profiles", "GridMap",
    "UnifiedLidarSource", "is_udp_port_free", "ScanMatcherLocalizer",
    "DWA", "VFH", "PurePursuit", "SpeedLimit",
    "AStar", "path_length", "LocoL1", "SafetyShell", "can_damp_safe",
    "SensorHub", "attach_dds",
    "ReceptionDirector", "Script", "Station",
    "PatrolEngine", "RouteManager", "parse_virtual_line",
    "VoiceGate", "get_voice_gate",
]

__version__ = "0.4.0"