# -*- coding: utf-8 -*-
"""全局路径规划封装（用 gridmap.GridMap 的 A*）"""
from __future__ import annotations

from .gridmap import GridMap, path_length  # noqa: F401

__all__ = ["GridMap", "path_length"]
