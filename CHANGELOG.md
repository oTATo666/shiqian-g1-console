# 更新日志 · CHANGELOG

本文件记录时迁主控台（shiqian-g1-console）仓库的可追踪版本变化。
版本号与 `时迁主控台_1.1.0/console_ui.py`（`/api/bridge/status` 返回的 `version`）、`launcher.py` 及 Git Tag 保持一致。

## [1.1.2] - 2026-12-30

> 完整精简便携可改版：主控台 1.1.2 + LidarNav 2026-12-30 紧急修复版 + 12 月全部新功能源码入库。

### 新增（New）

- **LidarNav 独立桌面寻路软件**（`激光雷达自主寻路_20261230/`）
  - MID-360 点云建图 → 2D 地图点目标 / 拖拽画线 → A* 全局规划 + DWA/VFH 局部避障。
  - 导航与校园接待合并为同一个 PySide6 桌面程序，精简 / 详细双模式界面。
  - 2026-12-30 紧急修复：DDS 中文网卡名绑定、IMU yaw 兜底与位姿采集时刻同步（`pose_at` / `frame_with_pose`）、`pose_ok=False` 暂停建图；`plan_along` 对干净画线原样保留、急弯前瞻截断与共享 `look_body`；离线与仿真测试 9/9 通过。
  - 保留 2026-12-29 版全部功能修复（`view2d` / `gridmap` / `real` / `local_avoid` / `runner` / `main` / `ollama_ctl`）。
- **导航与接待一体化交接包**（`激光雷达_交接包_2026-12-22/`）
  - `reception_app.py`（:5020 导航接待台）、`nav/`、`lidar_studio/`（:8770 雷达测绘）、`gamepad/`、`pipeline/`、`reception_ui/`。
- **主控台 1.1.2 新功能**
  - 接待工作台：本地千逐 9B（Ollama）生成记忆点/小票，模型未启动时自动降级模板；歌曲点唱与才艺舞台（只唱歌 / 边唱边跳 / 只跳舞 / 停止表演）。
  - 隔空空气琴 `shiqian_v9/airharp_speaker.py` 与键鼠操控行走模式（运控与规划 → 区块 2）。
  - 系统设置页：配置保存自动备份与回滚，API Key / 核销口令写入 Windows DPAPI 凭据库。
- **运控与安全（2026-12-23 同步）**
  - 官方标准 1.2× 稳步步态：`speed_mode=1`、抬脚 0.06 m、停步自动 `BalanceMode=0`。
  - 动作 ↔ 行走强互锁（行走类指令执行中返回 HTTP 409）、低延迟并行急停（悬浮急停 + Esc + 急停锁存）。
  - 5011 并发响应缓存防 lowstate 断流；5012 门框去噪、200 Hz IMU 航向与转角闭环、预设 4 走廊往返。
  - 导航 5020 默认档 `outdoor_test`（v_max=0.38 m/s、停障 0.55 m、膨胀 0.62 m、围栏 8.0 m）。
- **伴随工具源码**
  - 放歌连接器：`放歌连接器_源码/`（`Launcher.cs`、`play_song.py`、`build.ps1`）。
  - 机载听歌跟唱下载器：`机载听歌跟唱下载器_源码/`（`build.ps1`、`onboard/`、`win/Deployer.cs`）。
- **文档中心**（`docs/`）
  - `00_文档总索引与变更日志.md`、`最新版_LidarNav交接与修复说明/`、`审查与测试报告/`、`知识与技术资料/`、`主控台与实机资料/`、`归档_非重复脚本保留/`。
- **运行配置** `config/cyclonedds_wifi.xml`（`shiqian_v9/g1_netcfg.py` 优先读取）、现场直控工具 `tools/demo_live_pilot.py`。
- **shiqian_v9 新增模块**：`lidar_mid360.py`、`nav_bridge.py`、`music_player.py`、`voice_tool.py`、`g1_netcfg.py`、`airharp_speaker.py` 及对应测试 `test_airharp.py`、`test_lidar_algo.py`。

### 变更（Changed）

- 版本号统一为 **1.1.2**（`console_ui.py` 桥接状态接口、`launcher.py` 启动横幅、README）。
- `00_先看这里.txt` 更新为 2026-12-28/30 版说明（启动方式、九大视图、默认端口、硬件依赖与排查）。
- 仓库不再收录 2026-12-05 之前的重复备份与可执行文件；`.gitignore` 补齐模型、运行时、日志、浏览器配置、本地凭据备份与二进制产物规则。
- 文档中的个人路径 / 微信目录已做脱敏占位处理（`<user>`、`<wxid_redacted>`）。

### 移除（Removed / 不入库）

- 不入库：`runtime/`、`bridge_env/`、`ollama/`、`ollama_models/`、`models/`、`data/`、`logs/`、`*.bak*`、`codes.csv`、`tickets.csv`、`*.exe`、`*.dll`、`*.wav`、`*.onnx`、`*.zip` 及 `docs/开发日志与记忆/`（个人开发记忆）。
- `激光雷达自主寻路_20261229/` 为 12-30 版之前的对比备份，未重复入库；如需查阅请取 Release 说明或本地历史包。

### 保留（Legacy）

- `G1_Toolbox_20261124/`、`launcher_src/`、`时迁主控台UI完整开发文档与源码_1.1.0.docx` 等 11 月已发布内容保持原样。

## [1.1.1] - 2026-11-27

- 桥接修复版：修复 Windows DDS 初始化（移除 `<Tracing><OutputFile>/tmp/cdds.LOG`）、桥接 Python 自动探测、动作桥 `/state` 超时放宽至 3s。
- 新增 Promise 跨端桥接（`/dev`、`/mobile`、`/api/bridge/*`）与 `SHIQIAN_BRIDGE_TOKEN` / `X-Shiqian-Token` 鉴权。
- 收录 `G1_Toolbox_20261124/` 三套 GUI 源码子集。
- 移除工具箱示例票码并忽略 `codes.csv`。
