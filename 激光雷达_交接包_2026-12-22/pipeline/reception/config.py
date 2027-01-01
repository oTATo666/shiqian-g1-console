# -*- coding: utf-8 -*-
"""接待模式的配置：全部落在一个 json 里，改现场参数不用改代码。"""
from __future__ import annotations

import json
import os
from dataclasses import asdict, dataclass, field
from typing import List

CFG_FILE = os.path.join(os.path.dirname(__file__), "config.json")


@dataclass
class ServeCfg:
    # 场地
    school: str = "XX大学"
    spot_name: str = "接待点"

    # 硬件
    iface: str = "auto"          # auto = 找 192.168.123.x 的网卡
    stand_kind: str = "squat"    # squat=蹲姿起身  lie=躺卧起身
    printer_mode: str = "file"   # file | windows | escpos | serial
    printer_target: str = ""     # tcp:192.168.1.50:9100 / 打印机名 / COM3

    # 动作
    pose_speed: float = 1.0      # 1.0 = 编排速度，0.6 = 慢放（首次调试）
    kp_scale: float = 0.8        # 首次上机建议 0.5~0.7
    ramp_in_s: float = 2.0
    ramp_out_s: float = 1.5

    # 走路：一串 (vx, vy, wz, 秒)。空列表 = 不走路，原地接待
    walk_route: List[list] = field(default_factory=lambda: [[0.15, 0.0, 0.0, 2.0]])
    # 走"固定米数"（有里程计就闭环，比 walk_route 准；非 0 时优先用它）
    walk_meters: float = 0.0
    walk_speed: float = 0.20

    # 语音
    asr_backend: str = "auto"    # auto | manual | sapi | whisper | script
    voice: bool = True
    script_lines: List[str] = field(default_factory=list)   # script 后端的台词

    # 流程
    max_guests: int = 0          # 0 = 一直循环，直到按 q
    greet_text: str = "你好呀！我是时迁，今天的校园接待员，需要带路、合影还是聊两句？"
    blessing: str = "学业顺利，前程似锦"


def load(path: str = CFG_FILE) -> ServeCfg:
    if not os.path.exists(path):
        cfg = ServeCfg()
        save(cfg, path)
        return cfg
    with open(path, "r", encoding="utf-8") as f:
        raw = json.load(f)
    cfg = ServeCfg()
    for k, v in raw.items():
        if hasattr(cfg, k):
            setattr(cfg, k, v)
    return cfg


def save(cfg: ServeCfg, path: str = CFG_FILE) -> None:
    with open(path, "w", encoding="utf-8") as f:
        json.dump(asdict(cfg), f, ensure_ascii=False, indent=2)
