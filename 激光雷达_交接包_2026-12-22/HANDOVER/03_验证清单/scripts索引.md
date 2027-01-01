# scripts/ 索引（58 个一次性脚本怎么找）

> 这些**都不是运行依赖**（`reception_app.py` 只 import `lidar_person`）。
> 它们是我们一路探测/验证攒下来的工具。
> **不用全看**，按需要查下面这张表。

---

## ★ 最常用的 5 个（先记这几个）

| 脚本 | 干什么 | 会发指令吗 |
|---|---|---|
| `nav_probe_state.py` | **上机前置体检**：FSM/承重/倾角/电量/里程计，四问 | ❌ 只读 |
| `probe_fsm_only.py` | **只读**反复读真实固件 FSM（不发 SetFsmId / Damp / Move） | ❌ 只读 |
| `verify_fsm_flow.py` | 0→1→4→500 完整流程验证 | 默认 `--dry`；`--go` 才发 |
| `push_fsm.py` | 单步推到目标 FSM，**永不含 Damp(1)** | ✅ 发（但不含 1） |
| `watch_move.py` | 采样 `/api/state` 记 v/w/pose 时序（**排查跺脚/踏步**） | ❌ 只读 |

---

## 按用途分类

### A. 只读探测（绝对安全，随便跑）

| 脚本 | 用途 |
|---|---|
| `probe_fsm_only.py` | 只读 FSM（不 SetFsmId / 不 Damp / 不 Move） |
| `nav_probe_state.py` | 上机前置四问 |
| `g1_fsm_probe.py` | 只读探测 FSM / 模式 / 是否具备条件 |
| `g1_mode_report.py` | 只读模式报告：FSM id / 运动模式名 / 电量 |
| `g1_posture.py` | 只读姿态体检：FSM / 倾角 / 关节角 / 功率 |
| `g1_read_state.py` | 只读状态检查（订阅 lowstate 等） |
| `g1_lowstate_probe.py` | 读 lowstate：电压/倾角/各电机力矩 |
| `g1_motor_dump.py` | 逐电机转储：35 个槽位的 q/dq/tau/温度 |
| `g1_battery.py` | 读真实电池状态：13S 锂电逐节电压 |
| `g1_bms.py` | 读 BMS 电池状态（`rt/lf/bmsstate`） |
| `g1_core_read.py` | 用纯 CycloneDDS reader 读几个核心话题 |
| `g1_discover_topics.py` | 列出机器人发布的全部 DDS 话题 |
| `g1_topics.py` | 通过 builtin 发现端点查 DDS 话题 |
| `g1_topic_scan.py` | 枚举发布者与话题名 |
| `g1_probe_topics.py` | 探测候选话题（订阅几秒） |
| `g1_probe_odom.py` | 探测里程计/nav 相关话题 |
| `g1_probe_services.py` | 探测 RPC 服务名（⚠️ `GetServerApiVersion` 古板返 3102） |
| `g1_service_state.py` | dump 字符串状态话题 |
| `g1_mode_switch_probe.py` | 查 MotionSwitcher 模式（ai/normal/advanced） |
| `g1_lidar.py` | 用纯 CycloneDDS 读 G1 话题 |
| `g1_lidar_mid360.py` | Livox MID-360 直接 UDP（不需要 Livox-SDK2/ROS） |
| `g1_measure_front.py` | 从时迁 bridge 取点云+画面，量前方障碍距离与形状 |
| `g1_scan_around.py` | 全方位扫描：告诉用户往哪个方向转最空 |
| `g1_look_dir.py` | 细看某方向障碍的形状 |
| `nav_map_probe.py` | 建图调试：扫 N 秒 → PNG + 代价图 + 试规划 |
| `l3_phase_diag.py` | 诊断低相关性是不是"相位错位" |
| `l3_verify_motion.py` | 验证策略是"在跳"还是"站着不动" |
| `person_from_lidar.py` | 点云里找人（为什么必须换传感器的分析） |
| `g1_snapshot.py` | 抓图尝试（⚠️ **已证明不可用**，留作记录） |
| `g1_cam_probe.py` | 试订阅相机话题（⚠️ **0 帧，留作记录**） |
| `g1_rtsp_snap.py` | 试 mediamtx RTSP（⚠️ **404，留作记录**） |
| `check_env.py` | SDK 环境自检 |
| `dds_bind_test.py` | 检查 CycloneDDS 能否在各 IPv4 上 bind |
| `dds_bind_trials.py` | 试多种 Windows bind 方式并数域 |
| `dds_diag.py` | 诊断 DDS 发现：participants/publications/subscribers |
| `dds_sub_topics.py` | 列出机器人**订阅**的话题（我们能发的） |

### B. 会发指令（⚠️ 跑之前先问用户）

| 脚本 | 用途 | 发什么 |
|---|---|---|
| `verify_fsm_flow.py` | 官方 FSM 流程验证 | `--go` 时发 SetFsmId |
| `push_fsm.py` | 单步推进到目标 FSM | 发 SetFsmId（**含 Damp 时拒绝**） |
| `g1_fsm_scan.py` | 逐个试 SetFsmId 找可用 FSM | ⚠️ 发 SetFsmId |
| `g1_fsm_try.py` | 最小诊断：FSM 命令到底有没有用 | ⚠️ 发 SetFsmId |
| `g1_bringup_walk.py` | 起立：Damp → StandUp(4) → Start(500) | ⚠️ **含 Damp** |
| `g1_ensure_stand.py` | 保证进入走跑模式（吊起状态，不走 702） | ⚠️ 含 Damp（有膝力矩闸） |
| `g1_fixstand.py` | 进入 FixStand（FSM 2） | ⚠️ 发 SetFsmId |
| `g1_stand_test.py` | 起立验证：FSM 0（零力矩）→ 站立 | ⚠️ 发 SetFsmId |
| `g1_standup.py` | 从坐/躺起身，全程监控 | ⚠️ 发 SetFsmId |
| `g1_lie2stand.py` | 严格按官方流程从仰躺起身 | ⚠️ **含 Damp + 702** |
| `g1_load_test.py` | 承重判别实验 | ⚠️ 发指令 |
| `g1_watch_fsm3.py` | FSM 3 纯观察（不干预） | 只观察 |
| `g1_verify_balance.py` | FSM 3 自平衡验证 | 观察 |
| `g1_turn.py` | 原地转（yaw 闭环 + 雷达保护） | ⚠️ 发速度 |
| `g1_walk_safe.py` | arm_sdk 走路验证（硬限距 2 m） | ⚠️ 发速度 |
| `g1_look_dir.py` | —（见 A 组） | — |
| `g1_posture.py` | —（见 A 组） | — |
| `g1_reception_demo.py` | 接待动作全链路验证 | ⚠️ arm_sdk 上半身动作 |
| `g1_upper_body_test.py` | 站立(FSM 4) + arm_sdk 上半身动作 | ⚠️ 动作 |
| `g1_lowcmd_pose.py` | 用 rt/lowcmd 摆双臂姿态 | ⚠️ **低层** |
| `g1_lowcmd_detail.py` | 深化 rt/lowcmd 分析 | 只读/分析 |
| `g1_lowcmd_watch.py` | 监控 rt/lowcmd，看谁在驱动电机 | 只读/观察 |
| `lidar_guard.py` | MID360 避障守卫（独立可用） | 保护模块 |

### C. 调试/辅助

| 脚本 | 用途 |
|---|---|
| `watch_move.py` | 采样 `/api/state` → csv（v/w/pose/tilt 时序） |
| `g1_snapshot.py` | 抓图（已废） |
| `g1_cam_probe.py` | 相机话题探测（已废） |
| `g1_rtsp_snap.py` | RTSP 抓图（已废） |

---

## 目录里其它零散文件

| 文件 | 说明 |
|---|---|
| `_move_trace.csv` | 2026-12-14 0.4 m 测试的原始采样（跑 watch_move 生成的） |
| `_move_trace_2m.csv` | 2026-12-14 2 m 测试的原始采样（原地踏步那次） |
| **`records/2026-12-14_speed_test/`** | **上面两个的正式归档 + `README_待定.md`** |

> ⚠️ `scripts/_move_trace*.csv` 是**原始产物**，`records/` 里是归档副本。
> 归档副本**不要覆盖**（用户明确要求「注意别覆盖之前的数据」）。
