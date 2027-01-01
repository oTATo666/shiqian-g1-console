# 时迁主控台 · G1 校园数字共创系统

面向宇树 G1 人形机器人的展台互动主控台 + 激光雷达自主寻路桌面软件：语音对话、动作回放、传感器遥测、视觉迎宾、出票与核销、歌曲点唱与才艺舞台、MID-360 建图与自主导航，全部本机离线可用。

> 当前仓库版本：**v1.1.2（2026-12-30）**。完整免安装包（含 Python 运行时、语音模型、示例动作等）请到 [Releases](https://github.com/oTATo666/shiqian-g1-console/releases/latest) 下载。
>
> 变更明细见 [CHANGELOG.md](CHANGELOG.md)。

## 2026 年 12 月新功能（1.1.1 → 1.1.2）

- **主控台 1.1.2 完整精简版**
  - 九大视图：系统概览、运控与规划、进程与日志、接待工作台、机器人传感、动作与剪影、核销中心、离线演示、系统设置。
  - 接待工作台：本地千逐 9B（Ollama）生成记忆点 / 小票，模型未启动时自动降级模板；歌曲点唱与才艺舞台（只唱歌 / 边唱边跳 / 只跳舞 / 停止表演）。
  - 隔空空气琴（`shiqian_v9/airharp_speaker.py`）与键鼠操控行走模式。
  - 系统设置页支持配置保存自动备份与回滚；API Key / 核销口令写入 Windows DPAPI 凭据库，页面仅显示 `********`。
- **LidarNav 独立桌面寻路软件**（`激光雷达自主寻路_20261230/`，2026-12-30 紧急修复版）
  - MID-360 点云建图 → 2D 地图点目标 / 拖拽画线 → A* 全局规划 + DWA/VFH 局部避障。
  - 12-30 修复：DDS 中文网卡名绑定、IMU yaw 兜底与采集时刻位姿同步、`pose_ok=False` 暂停建图；`plan_along` 对干净画线原样保留、急弯前瞻截断与共享 `look_body`。离线 + 仿真测试 9/9 通过。
  - 导航与校园接待（找人 / 引导 / 剧本 / 语音 / 小票 / 大模型）合并为同一个 PySide6 桌面程序，精简与详细双模式界面。
- **导航与接待一体化交接包**（`激光雷达_交接包_2026-12-22/`）
  - `reception_app.py`（:5020）、`nav/`、`lidar_studio/`（:8770 雷达测绘）、`gamepad/`、`pipeline/`、`reception_ui/`。
- **运控与安全**
  - 官方 1.2× 稳步步态：`speed_mode=1`、抬脚 0.06 m、停步自动 `BalanceMode=0`。
  - 动作 ↔ 行走强互锁（行走类指令执行中返回 HTTP 409）；悬浮急停 + Esc + 急停锁存条。
  - 5011 并发响应缓存防 lowstate 断流；5012 门框去噪、200 Hz IMU 航向与转角闭环；导航 5020 默认档 `outdoor_test`（v_max=0.38 m/s、停障 0.55 m、膨胀 0.62 m、围栏 8.0 m）。
- **伴随工具源码**：`放歌连接器_源码/`（C# 启动器 + `play_song.py`）、`机载听歌跟唱下载器_源码/`（`onboard/` + `win/Deployer.cs`）。
- **统一文档中心** `docs/`：总索引与持续更新日志、LidarNav 交接与修复说明、审查与测试报告、知识与技术资料、主控台与实机资料。
- **配置与工具**：`config/cyclonedds_wifi.xml`（`g1_netcfg.py` 优先读取）、`tools/demo_live_pilot.py`、`shiqian_v9/` 新增 `lidar_mid360.py`、`nav_bridge.py`、`music_player.py`、`voice_tool.py` 等模块。

## 架构

```text
浏览器 (http://127.0.0.1:5000)
        │
        ▼
时迁主控台 console_ui.py (Flask)  ── 配置/凭据：config.yaml + Windows DPAPI
        │  HTTP 代理 / 进程托管
        ├── sensor_bridge.py   :5011   DDS 遥测 / UDP 组播 / MJPEG
        ├── motion_bridge.py   :5012   DDS 动作回放 / 1.2× 稳步步态 / 急停
        ├── vision_bridge.py   :5013   OpenCV 人脸 / MediaPipe 行人
        ├── reception_app.py   :5020   导航接待台（激光雷达交接包）
        ├── lidar_studio       :8770   雷达测绘工具
        ├── Promise Bridge     :7100   跨端页面 / 受控写接口（可选）
        ├── Ollama LLM         :11434  本地千逐 9B（可选，缺省降级模板）
        └── mock_robot_server  :8080   离线替身机器人（无硬件演练）
                    │
                    ▼
        Unitree G1（192.168.123.161 / .164）+ Livox MID-360（.120）

LidarNav 独立桌面软件（PySide6，不经浏览器）
   MID-360 点云 → 栅格地图 → 点选/画线 → A* + DWA/VFH → G1 低速行走
```

主控台本体只需 Python 3.9+ 与 Flask / PyYAML / requests；三个桥需要 **Python 3.10 + unitree_sdk2py + cyclonedds + numpy + opencv + onnxruntime + vosk**，单独进程运行，主控台只负责拉起和代理。LidarNav 另需 PySide6、pyqtgraph、PyOpenGL。

## 目录

```text
.
├─ ①双击启动.bat                     # 免安装包入口（源码方式用 launcher.py）
├─ launcher.py                       # 启动器：定位 runtime、开浏览器、拉起 console_ui
├─ 00_先看这里.txt                   # 1.1.2 使用总说明（启动/视图/端口/硬件依赖/排障）
├─ CHANGELOG.md                      # 版本变更日志
├─ config/cyclonedds_wifi.xml        # DDS 网卡配置（优先读取）
├─ 时迁主控台_1.1.0/                  # 主控台本体（代码沿用 1.1.0 目录名，版本 1.1.2）
│  ├─ console_ui.py  config.yaml  _backend_runner.py  requirements.txt
│  ├─ templates/console.html  static/{app.js,style.css,tailwind.css,airharp.js,avatars/}
│  ├─ motions/                       # 示例动作（.g1motion 等）
│  └─ 使用说明.md
├─ shiqian_v9/                       # 业务工程：语音 / 出票 / 核销 / 三个桥 / 雷达
│  ├─ sensor_bridge.py  motion_bridge.py  vision_bridge.py  nav_bridge.py
│  ├─ lidar_mid360.py  music_player.py  voice_tool.py  airharp_speaker.py  g1_netcfg.py
│  ├─ modules/ tools/ tests/ web/ docs/  config.yaml
├─ 激光雷达自主寻路_20261230/         # ★ LidarNav 最新版（独立桌面软件）
│  ├─ lidar_nav/{core,ui,demo}  nav/  helpers/  scripts/  tests/
│  ├─ 启动接待软件.bat  lidar_nav/启动.bat  start.bat  使用说明_发给他人.txt
├─ 激光雷达_交接包_2026-12-22/        # 导航接待台 :5020 + 雷达测绘 :8770（主控台兼容依赖）
├─ 放歌连接器_源码/                   # 放歌工具源码（Launcher.cs / play_song.py / build.ps1）
├─ 机载听歌跟唱下载器_源码/            # 机载下载器源码（onboard/ / win/ / build.ps1）
├─ tools/demo_live_pilot.py          # 现场直控与安全体检工具
├─ docs/                             # 文档中心（索引：docs/00_文档总索引与变更日志.md）
├─ G1_Toolbox_20261124/              # 11 月已收录的三套 GUI 源码子集（保留）
├─ launcher_src/                     # 原生启动器源码（保留）
└─ 时迁主控台UI完整开发文档与源码_1.1.0.docx
```

> 不入库：`runtime/`、`bridge_env/`、`ollama/`、`ollama_models/`、`models/`、`data/`、`logs/`、`codes.csv`、`tickets.csv`、各类 `*.bak*`、`*.exe/*.dll` 与个人开发日志 `docs/开发日志与记忆/`。需要完整运行环境请下载 Release。

## 安装与运行

### 方式 A：免安装包（推荐现场使用）

1. 从 [Releases](https://github.com/oTATo666/shiqian-g1-console/releases/latest) 下载完整包并**整体解压**到任意目录（路径可含中文，建议剩余空间 ≥ 10 GB）。
2. 双击根目录 `①双击启动.bat`，或在根目录执行：

   ```bat
   runtime\python.exe -u launcher.py
   ```

3. 窗口出现 `地址：http://127.0.0.1:5000` 后浏览器会自动打开；不想自动开浏览器可先 `set SHIQIAN_NO_BROWSER=1`。
4. 进入页面点「系统概览 → 一键启动系统」，或到「进程与日志」逐个启动模块。主控台默认会拉起导航接待台（:5020，干跑模式）。

### 方式 B：源码运行主控台

前置：Windows 10/11、Python 3.9+（主控台）、可选 Python 3.10 桥接环境。

```bat
:: 1) 主控台依赖
cd 时迁主控台_1.1.0
python -m pip install -r requirements.txt

:: 2) 回到仓库根目录启动（launcher 会定位 时迁主控台_1.1.0 与桥接 Python）
cd ..
python launcher.py
```

也可直接运行 `python 时迁主控台_1.1.0\console_ui.py`，然后访问 `http://127.0.0.1:5000`。

桥接环境（做真机遥测 / 动作 / 视觉时准备，可选）：

```bat
py -3.10 -m venv %USERPROFILE%\G1_Bridge_Env
%USERPROFILE%\G1_Bridge_Env\Scripts\python.exe -m pip install ^
  numpy cyclonedds==0.10.2 opencv-python onnxruntime vosk
%USERPROFILE%\G1_Bridge_Env\Scripts\python.exe -m pip install ^
  git+https://github.com/unitreerobotics/unitree_sdk2_python.git
```

在「系统设置 → 桥接环境」填入该 Python 路径 → 检测 → 回「系统概览」一键启动。`shiqian_v9/models/` 下的 Vosk 中文模型与 MediaPipe 人脸模型体积较大，未入库，请从完整包获取或自行放入。

### 方式 C：LidarNav 独立桌面版（导航 + 接待）

```bat
python -m pip install PySide6 pyqtgraph PyOpenGL numpy opencv-python
:: 真机另需：pip install cyclonedds==0.10.2 && pip install -e unitree_sdk2_python
cd 激光雷达自主寻路_20261230
python lidar_nav\main.py --sim      :: 纯离线仿真，不需要机器人
```

真机 / 接待：双击 `激光雷达自主寻路_20261230\启动接待软件.bat`；仅导航双击 `lidar_nav\启动.bat`。详见 `使用说明_发给他人.txt` 与 `lidar_nav/README.md`。
> 首次真机行走请用低速档并有人看护，先运行 `scripts/walk_calib.py` 逐档标定。

### 方式 D：无硬件离线演练

主控台「离线演示」页一键拉起 `mock_robot_server`（:8080）；LidarNav 用 `--sim` 载入仿真场景。无需实体 G1 与雷达。

### 网络与端口

| 端口 | 服务 | 说明 |
|---|---|---|
| 5000 | 主控台 Web/API | `server.consoleport` |
| 5011 / 5012 / 5013 | 传感 / 动作 / 视觉桥 | 主控台代理 |
| 5020 | 导航接待台 `reception_app.py` | 固定端口 |
| 8770 | 雷达测绘 `lidar_studio` | 按需启动 |
| 5001 | 网页核销后台 | `server.redeemport` |
| 8080 | 离线替身机器人 | 仅演示 |
| 7100 | Promise 跨端桥接 | 可选，默认不连通属正常 |
| 11434 | Ollama 本地模型 | 可选，缺省走模板 |

真机需要：有线网卡设为 `192.168.123.100/24`，G1 `192.168.123.161 / .164` 可达，MID-360 `192.168.123.120` 上电。无硬件时相关页面如实显示离线，不会崩溃。

## 安全与配置

- 仓库不包含任何 API Key、核销口令、Token 或机器人密钥。密钥只从环境变量或 Windows 凭据库（DPAPI）读取；`config.yaml` 里的 `*_env` 字段只是变量名。
- Promise 跨端写接口需设置 `SHIQIAN_BRIDGE_TOKEN` 并在请求头携带 `X-Shiqian-Token`；不要把口令写进 `config.yaml`。
- `lowlevel` 模式会接管全部 29 个关节，**必须吊架**；动作回放、行走前确认周边无人并保留急停可用。
- 本仓库未附带开源许可证；公开发布 / 商用前请自行补充 LICENSE。
- 发现密钥误提交请立即在对应平台吊销并清理历史，不要仅删除文件。

## 历史版本 1.1.1 主要修复（保留说明）

- Windows DDS 初始化失败：初始化前移除 CycloneDDS 的 `<Tracing><OutputFile>/tmp/cdds.LOG` 段。
- 桥接 Python 自动探测：`~\G1_Bridge_Env`、包内 `bridge_env`、`%LOCALAPPDATA%\Programs\Python\Python310`、`C:\Python310`。
- 动作桥 `/state` 读取超时 0.9s → 3s，MotionSwitcher 模式查询加 5s 缓存。
- 新增 Promise 跨端桥接与令牌鉴权。

## 相关

- [CHANGELOG.md](CHANGELOG.md)
- [docs/00_文档总索引与变更日志.md](docs/00_文档总索引与变更日志.md)
- [00_先看这里.txt](00_先看这里.txt)
- Unitree SDK：<https://github.com/unitreerobotics/unitree_sdk2_python>
- Releases：<https://github.com/oTATo666/shiqian-g1-console/releases>
