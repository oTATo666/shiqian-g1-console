# -*- coding: utf-8 -*-
"""打包：
1) 归档 zip → _backup/routehug_done_<时间>.zip（改过的代码 + 文档，不含大资源）
2) 可转发软件包 → 根目录 激光雷达自主寻路_软件包_2026-12-28.zip
   （显式清单，排除 runtime/segments/__pycache__/*.bak）
"""
from __future__ import annotations

import os
import sys
import time
import zipfile

ROOT = r"D:/DATAWORK/G1"


def walk_files(base_rel, skip_parts=(), skip_prefix=(), skip_ext=(".pyc", ".bak", ".bak2")):
    out = []
    base = os.path.join(ROOT, base_rel)
    if os.path.isfile(base):
        return [(base, base_rel)]
    if not os.path.isdir(base):
        print("  ! missing:", base_rel)
        return out
    for dp, dns, fns in os.walk(base):
        dns[:] = [d for d in dns if d not in skip_parts]
        for fn in fns:
            ap = os.path.join(dp, fn)
            rel = os.path.relpath(ap, ROOT).replace("\\", "/")
            if any(rel == p or rel.startswith(p + "/") for p in skip_prefix):
                continue
            if fn.lower().endswith(skip_ext) or ".bak" in fn:
                continue
            out.append((ap, rel))
    return out


SKIP_PARTS = {"__pycache__", ".pytest_cache", ".mypy_cache", ".git"}


def build_archive():
    ts = time.strftime("%Y%m%d_%H%M%S")
    dst = os.path.join(ROOT, "_backup", f"routehug_done_{ts}.zip")
    items = []
    items += walk_files("lidar_nav", SKIP_PARTS)
    items += walk_files("nav", SKIP_PARTS)
    items += walk_files("helpers", SKIP_PARTS)
    for f in ["scripts/walk_calib.py", "scripts/nav_probe_state.py", "scripts/check_env.py",
              "reception_app.py", "selftest_app.py", "lidar_person.py",
              "启动接待软件.bat", "接待模式.bat", "setup_g1_network.bat",
              "restore_ethernet_dhcp.bat", "rename_ethernet.bat", "start.bat"]:
        p = os.path.join(ROOT, f)
        if os.path.isfile(p):
            items.append((p, f))
        else:
            print("  ! missing file:", f)
    with zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as z:
        for ap, rel in items:
            z.write(ap, rel)
    print(f"[archive] {len(items)} files -> {dst} ({os.path.getsize(dst)/1e6:.2f} MB)")
    return dst


def build_release():
    ts = time.strftime("%Y%m%d")
    dst = os.path.join(ROOT, f"激光雷达自主寻路_软件包_{ts}.zip")
    items = []
    items += walk_files("lidar_nav", SKIP_PARTS)
    items += walk_files("nav", SKIP_PARTS)
    items += walk_files("helpers", SKIP_PARTS)
    items += walk_files("unitree_sdk2_python", SKIP_PARTS)
    items += walk_files("ticket", SKIP_PARTS)
    # 时迁：去掉便携 python runtime、历史录音段、打印备份、锁文件、zip 源包、.bak
    q = walk_files("时迁主控台_1.1.0_便携版", SKIP_PARTS,
                   skip_prefix=("时迁主控台_1.1.0_便携版/runtime",
                                "时迁主控台_1.1.0_便携版/shiqian_v9/data/segments",
                                "时迁主控台_1.1.0_便携版/shiqian_v9/printed_tickets_backup",
                                "时迁主控台_1.1.0_便携版/时迁主控台_1.1.0"),
                   skip_ext=(".pyc", ".bak", ".bak2", ".lock", ".pcd", ".wav"))
    q = [(a, r) for a, r in q if not r.endswith("vosk-cn.zip")]
    items += q
    for f in ["scripts/walk_calib.py", "scripts/nav_probe_state.py", "scripts/check_env.py",
              "reception_app.py", "selftest_app.py", "lidar_person.py",
              "启动接待软件.bat", "接待模式.bat", "setup_g1_network.bat",
              "restore_ethernet_dhcp.bat", "rename_ethernet.bat", "start.bat"]:
        p = os.path.join(ROOT, f)
        if os.path.isfile(p):
            items.append((p, f))
    # 说明文件
    readme = os.path.join(ROOT, "使用说明_发给他人.txt")
    if os.path.isfile(readme):
        items.append((readme, "使用说明_发给他人.txt"))
    else:
        print("  ! 缺 使用说明_发给他人.txt")
    total = sum(os.path.getsize(a) for a, _ in items)
    print(f"[release] {len(items)} files, raw {total/1e6:.1f} MB")
    with zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as z:
        for ap, rel in items:
            z.write(ap, rel)
    print(f"[release] -> {dst} ({os.path.getsize(dst)/1e6:.1f} MB)")
    return dst


if __name__ == "__main__":
    which = sys.argv[1] if len(sys.argv) > 1 else "both"
    if which in ("both", "archive"):
        build_archive()
    if which in ("both", "release"):
        build_release()
