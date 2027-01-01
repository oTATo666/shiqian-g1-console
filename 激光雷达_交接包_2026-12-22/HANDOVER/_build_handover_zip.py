# -*- coding: utf-8 -*-
"""把交接需要的东西打成一个 zip。

★ 为什么用「显式清单」而不是 `zip -r .`
----------------------------------------
工作区里有 `_dist`(2.6 GB)、`G1_DevKit`(6.2 GB)、`.venv`(89 MB) 这类
纯历史遗留 —— 递归打包会直接爆出一个 7 GB 的压缩包，而且里面 95% 是垃圾。
所以这里**逐项点名**要包含谁，其余一概不碰。

★ 2026-12-22 改版（用户要求：带「激光雷达」名字 + 补小票台/表演剧本/最新修改）
--------------------------------------------------------------------------
上一版（`G1_交接包_2026-12-21.zip`）漏了这些，本版补上：
  · lidar_studio/            激光雷达测绘全套（含两张实测地图 + 诊断报告）
  · pipeline/                含 pipeline/reception/poses.json（剧本的 15 个动作）
  · gamepad/                 手柄直连控制台（另一个实验）
  · 接待模式.bat / pipeline_gui.bat   上面两个的入口
  · HANDOVER/04_12-21复查/   12-21 复查结论 + 同事原清单（只读副本）
  · HANDOVER/05_本轮追加_*.md 小票台/剧本/雷达测绘 用法
  · .workbuddy/memory/2026-12-21.md  12-21 复查要点
  · 时迁侧小票台 = 时迁主控台_1.1.0_便携版/（整体本来就在清单里：web_redeem_server.py /
    web/redeem_ui.html / modules/ticket_manager.py / data/codes.csv / 3_点我启动...bat）
  · 表演剧本 = nav/script_example.json（nav/ 整体在清单里）+ reception_app.py:1127 PHASE_SCRIPTS

★ 排除规则
-----------
1. `__pycache__` / `*.pyc`：机器相关，换了环境本来就会重建
2. `output/`：运行时日志目录（代码会往里写），不是交付物
3. `时迁主控台_1.1.0_便携版/runtime`：118 MB 的便携 Python 3.14，
   但我们的桥是用 **g1 环境的 python**（sys.executable）起的，
   不需要它自带的 runtime。**留着会白多 100+ MB**。
4. `models/G1标准版.stp`：82 MB 的 CAD 外壳图，运行不依赖它。
5. `lidar_studio/output/server.log`：12-10 那一次的运行日志（0.6 KB），
   不是交付物；同目录的 .pgm/.yaml 是实测地图，**要留**。

用法：
    python HANDOVER/_build_handover_zip.py
输出：
    D:/DATAWORK/G1/激光雷达_交接包_2026-12-22.zip
"""
from __future__ import annotations

import os
import sys
import time
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "激光雷达_交接包_2026-12-22.zip")

# ---- 顶层：整个目录都包含 ----
INCLUDE_DIRS = [
    "HANDOVER",
    "文档",
    "nav",
    "reception_ui",
    "helpers",
    "ticket",
    "lidar_studio",          # ★ 2026-12-22 新增：激光雷达测绘
    "pipeline",              # ★ 2026-12-22 新增：含 reception/poses.json（剧本动作）
    "gamepad",               # ★ 2026-12-22 新增：手柄直连控制台
    "records",
    "scripts",
    "tools",
    "unitree_sdk2_python",
    "归档_已废弃",
    ".workbuddy/memory",
    "时迁主控台_1.1.0_便携版",
    "models",
]

# ---- 顶层：只包含这些单文件 ----
INCLUDE_FILES = [
    "reception_app.py",
    "selftest_app.py",
    "lidar_person.py",
    "启动接待软件.bat",
    "接待模式.bat",           # ★ 2026-12-22 新增
    "pipeline_gui.bat",       # ★ 2026-12-22 新增
    "setup_g1_network.bat",
    "restore_ethernet_dhcp.bat",
    "rename_ethernet.bat",
    "start.bat",
]

# ---- 路径里出现这些片段就跳过 ----
SKIP_PARTS = {
    "__pycache__",
    ".pytest_cache",
    ".mypy_cache",
}

# ---- 具体跳过（相对 ROOT 的路径片段）----
SKIP_REL_PREFIX = (
    "时迁主控台_1.1.0_便携版/runtime",       # 118 MB 便携 Python 3.14（用不上）
    "models/G1标准版.stp",                    # 82 MB CAD
    "时迁主控台_1.1.0_便携版/shiqian_v9/printed_tickets_backup",
    "lidar_studio/output/server.log",         # 运行日志，非交付物
)


def _skip(rel: str) -> bool:
    rel = rel.replace("\\", "/")
    seg = rel.split("/")
    if any(p in SKIP_PARTS for p in seg):
        return True
    for p in SKIP_REL_PREFIX:
        if rel == p or rel.startswith(p + "/"):
            return True
    return rel.lower().endswith(".pyc")


def collect():
    items: list[tuple[str, str]] = []   # (abs, rel)
    for d in INCLUDE_DIRS:
        base = os.path.join(ROOT, d)
        if not os.path.isdir(base):
            print(f"  ⚠ 目录不存在，跳过: {d}")
            continue
        for dirpath, dirnames, filenames in os.walk(base):
            # 剪枝
            dirnames[:] = [x for x in dirnames if x not in SKIP_PARTS]
            for fn in filenames:
                ap = os.path.join(dirpath, fn)
                rel = os.path.relpath(ap, ROOT)
                if _skip(rel):
                    continue
                items.append((ap, rel))
    for f in INCLUDE_FILES:
        ap = os.path.join(ROOT, f)
        if os.path.isfile(ap):
            items.append((ap, f))
        else:
            print(f"  ⚠ 文件不存在，跳过: {f}")
    return items


def main() -> int:
    t0 = time.time()
    print("扫描文件…")
    items = collect()
    total = sum(os.path.getsize(ap) for ap, _ in items)
    print(f"  共 {len(items)} 个文件，{total / 1024 / 1024:.1f} MB（未压缩）")

    if os.path.exists(OUT):
        os.remove(OUT)
    print(f"写入 {OUT} …")
    with zipfile.ZipFile(OUT, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as z:
        for i, (ap, rel) in enumerate(items, 1):
            z.write(ap, rel)
            if i % 400 == 0:
                print(f"  {i}/{len(items)} …")
    sz = os.path.getsize(OUT) / 1024 / 1024
    print(f"完成：{sz:.1f} MB，用时 {time.time() - t0:.1f}s")
    print(f"输出：{OUT}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
