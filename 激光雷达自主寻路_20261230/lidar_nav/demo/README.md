# lidar_nav · 可独立运行的依据（离线即可验，不需要机器人）

## 1) 直接打开软件（仿真）
双击 `lidar_nav\启动.bat` → 工具栏点「载入仿真」→
右侧 2D 地图：左键单击设目标 / 左键拖拽画路线（右键平移、滚轮缩放、双击适配）。
离线仿真用 `demo/scene_lab.json`（= 第一版网页扫出来的那间房，16 147 点）。

## 2) 命令行自测（会输出数字，方便交差）
```
cd D:\DATAWORK\G1\lidar_nav
C:\Users\<user>\miniconda3\envs\g1\python.exe demo\_smoke_route.py
C:\Users\<user>\miniconda3\envs\g1\python.exe demo\_smoke_ui.py
```
最近一次结果（2026-12-26）：
- 单目标 (2.0, 0.8)：`arrived`，停 (1.87, 0.75)，97 帧，循环 9 ms；
- 3 段路线 (1.5,0.5)→(2.5,1.5)→(1.0,2.0)：`arrived`，段 1/2/3 轨迹最近 0.09/0.10/0.30 m；
- 4 条"容易卡死"的路线（`_repro_stuck.py`）：全部 `arrived`（贴墙 23 s、大圈 63 s）；
- 界面事件循环延迟（`_perf_ui.py`）：空闲 p95 33 ms / 行驶 p95 32 ms（修前 62 / 155 ms max）；
- 界面截图：`demo/_ui_0_loaded.png`（刚加载）、`_ui_1_arrived.png`（到点）、
  `_ui_2_route.png`（画线），3D 点阵另见 `_ui_*_3d.png`。

## 3) 没网没机器人时还能验什么
- `core/mid360.py` 驱动原样来自 `lidar_studio/core/driver.py`（第一版已验证过）；
- `core/real.py` 的 `send_vel` 只有一行 `LocoClient.Move(v,0,w,continous_move=True)`，
  `stop()` 只有 `StopMove()`，**全文件搜不到 `Damp`/`ZeroTorque`/`SetFsmId`**；
- 真机连不上时界面状态栏会显示中文字样（雷达失败 / DDS 失败 / 里程计毫秒），不会静默。
