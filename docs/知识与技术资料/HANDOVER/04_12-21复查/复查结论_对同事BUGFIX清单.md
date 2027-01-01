# 2026-12-21 复查结论：对同事《BUGFIX 与审查清单》的核验

> 复查时间：2026-12-21（12-22 整理入包）
> 复查对象：`BUGFIX_与审查清单_2026-12-21.md`（同目录，同事在另一台机器上整理，原件只读）
> 复查方式：逐条读当前工作区源码 + 离线复现（不动机器人、不发任何速度）
> 结论标记：✅ 成立 ｜ ⚠️ 部分成立/已过期 ｜ ❌ 不成立 ｜ ★ 我们补充

---

## 一、一句话结论

清单 **大部分成立**，可以照着修；但有 **1 条关键推翻** 和 **2 条修正**，务必先看：

| # | 结论 | 影响 |
|---|---|---|
| ★ | **12-14 的 B 组（2 m，v=0.05/0.18 恒定 26 s）其实一条 `Move` 都没发出** | 「运控死区 / 有效速度下限」**不能**用 B 组作证；速度标定继续待定 |
| ⚠️ | 清单 #7（SDK `tts_index` 子类覆盖）**已过期** | 工作区 SDK 早已修好，且 `sensor_bridge.tts()` 不用 `TtsMaker`；真问题是 1001 不出声 → 走 PlayStream(1003) |
| ★ | 清单 #10 只说了 `--safety`，**漏了 `--algo`** | `--algo` 也有 2 项过期阈值，修 #10 时一并改 |

---

## 二、★ 最重要的推翻：B 组没有发过速度（`go_live()` 漏第三把锁）

### 根因

`nav/controller.py:72`

```python
self.l1 = LocoL1(dry=dry)
self.shell = SafetyShell(loco=self.l1, dry=dry)
```

`SafetyShell.command()`（`nav/safety.py:104-187`）：

```python
if not self.dry:
    self.loco.Move(v, 0.0, w, continous_move=True)   # 只有这才真的发
with self._lock:
    self.last_v = v; self.last_w = w; self.n_cmd += 1
...
return True                                           # dry 时也返回 True
```

`go_live()`（`nav/controller.py:281-354`）只把 `self.dry` 和 `self.l1.dry` 置 False，
**漏了 `self.shell.dry`**。于是：

- `/api/state` 照常显示 `v=0.05 / w=0.18`、`blocked=0`（dry 也记账、也 return True）
- 但 **一条 `Move` 都没发出** —— 这是「假成功」的第三次复发

### 时间线证据（文件 mtime）

| 时间 | 事件 |
|---|---|
| 17:25:54 | A 组 trace `scripts/_move_trace.csv` 落盘（早于 go_live 落地）→ A 组进程是 `dry=False` 直接起的（`output/app.log` 17:20:52 有 `导航已启动 dry=False mode=auto`）→ **真发了指令 → 走成 0.332 m** |
| 17:29:23 / 17:30:45 | `reception_app.py` / `nav/controller.py` 落入 go_live 改动 |
| 17:31:55 | B 组 trace `scripts/_move_trace_2m.csv`（晚于 go_live）→ 走「dry 起 → paused 恢复 → `go_live()`」→ **`shell.dry` 仍为 True** → 只算不发 |

旁证：B 组 yaw 26 秒只变 1°（按 w=0.18 应转约 268°），0.084 m 位移是里程计漂移。

### 推论

1. B 组**作废**，不是「低速踏步」的证据；
2. 「G1 有效速度下限 0.10~0.12」的推论没有依据；
3. 用户说的「之前能走」= A 组（0.332 m 那次），「今日方法错了」= 引入 `go_live()` 之后；
4. 修 #2 时：`go_live()` 补 `self.shell.dry = False`，并在 `status()` 暴露
   `dry / l1_dry / shell_dry` 三把锁；**建议 `SafetyShell.command()` 在 `dry` 时不要 `n_cmd += 1`**（否则假成功照样能出现在界面统计里）。

---

## 三、逐条核验（对照清单 #1 ~ #11）

| # | 清单说法 | 复查结论 | 我们核到的位置 / 说明 |
|---|---|---|---|
| 1 | `gridmap cost_grid()` 内 `from scipy import ndimage`，bridge_env 无 scipy 就崩 | ✅ 成立 | `nav/gridmap.py:260`；`nav/planner.py:71 _prep()` 每次 plan 都调。本机 g1 环境有 scipy 1.15.3 与 cv2，修法（`cv2.distanceTransform` 兜底）可行 |
| 2 | `go_live()` 漏 `shell.dry` | ✅ 成立 | 见上文第二节；`controller.py:72, 281-354`、`safety.py:179-192` |
| 3 | `set_velocity()` 隐式切 manual 后再不回 auto | ✅ 成立 | `controller.py:357-363`：`if self.mode == "auto" and self.state not in ("navigating",): self.mode = "manual"`；`set_goal()`（196-211）只设 `state="navigating"` 不碰 `mode`；全工作区 `resume_auto()` 只在 `nav_bridge.py:567` 被调过。`reception_app.py` 调用点 7 处（540/548/554/560/563/566/1084），`nav/reception.py` 5 处（503/506/508/649/657） |
| 4 | `_react()` 目标写死 0.0 再 ×0.5/×0.6 → 0.05/0.18 | ✅ 成立（数值已离线复现） | `controller.py:695-700`。用正前 0.55 m 矮墙合成点云调 `VFH.compute(P, 0.0)` 得 `(0.10, -0.30)`，reason「通道 240° 余量 2.70m」，pick −62.5° → 折扣后 **0.05 / −0.18**。⚠️ 它解释的是「为什么算出这两个数」，**不是「为什么没动」**（没动是 #2） |
| 5 | `nav_bridge.py:579` 调不存在的 `clear_estop()` | ✅ 成立 | `nav/safety.py:89` 只有 `release_estop()` |
| 6 | `LocoL1.Move()` 每 20 Hz 同步 `GetFsmId()` | ✅ 成立 | `safety.py:288-313`；与 `controller.py:851` 起 2 Hz `_fsm_worker` 缓存矛盾。改缓存（0.5 s TTL）即可 |
| 7 | 1001 无声 + SDK `tts_index += self.tts_index` 子类覆盖 | ⚠️ **一半过期** | ① 工作区 `unitree_sdk2_python/unitree_sdk2py/g1/audio/g1_audio_client.py:29-33` 已是 `self.tts_index += 1`（11-30 修，`.workbuddy/memory/2026-11-30.md:20`）；② `sensor_bridge.tts()`（`shiqian_v9/sensor_bridge.py:570-579`）直接 `c._Call(1001, json.dumps({...}))`，**不经 `TtsMaker`** → **无需子类覆盖**。真问题：1001 不出声 → 改 PlayStream(1003)（今日实机已验证有声）。另：g1 conda 环境无 pywin32/comtypes，SAPI 中文要走 `powershell -Command "Add-Type -AssemblyName System.Speech; ..."` |
| 8 | VAD 无播报期屏蔽 | ✅ 成立（未实测） | `shiqian_v9/sensor_bridge.py:750 _vad()` 无 `tts_until` 概念；常量 `VAD_ABS_FLOOR=0.012`、`VAD_MIN_SEC=0.80`、`VAD_THRESHOLD_RATIO=3.0`、`VAD_FRAME=320`（118-132 行） |
| 9 | 裸 `urlopen` 走代理超时 | ✅ 成立，且**范围更大** | 环境有 `HTTP_PROXY=http://127.0.0.1:54563`、`NO_PROXY=127.0.0.1,localhost,::1`。清单只列 8 个文件；实际还有 `helpers/shiqian_bridge.py:124,138,188`、`helpers/start_bridge.py:59`、`helpers/ollama_ctl.py:174,233,365`、`helpers/run_hidden.py:102`、`lidar_person.py:106`、`gamepad/game_server.py:55,588`、`lidar_studio/自检.py:44,175,186`、`scripts/g1_*.py` 多处、`nav/sensors.py:48`、`nav/run_reception.py:53,145`、`reception_app.py:177,1268,1625`。统一 `build_opener(ProxyHandler({}))` |
| 10 | `selfcheck` 阈值过期（--safety 2 项） | ✅ 成立，**漏了 --algo** | `nav/selfcheck.py:284-289` 写死 `<4`、`<40`，实跑 `--safety` 失败 2 项（膝力矩 1.2、电量 21% 被“放”）。★ `--algo` 也失败：`✗ 空旷时敢走（v=0.10）`（要求 `>0.1`）、`✗ 空旷全速（0.15）`（要求 `>0.3`）—— V_MAX 降 0.15 后阈值没同步。修法：阈值从 `V_MAX/V_HARD_MAX` 与 `safety.py` 常量读取 |
| 11 | `person_from_lidar.py:124` 宽度 `+1` 只加在 Y | ✅ 成立 | `width = max((max(xs)-min(xs)), (max(ys)-min(ys)) + 1) * cell` → 两方向都 `+1` 再乘 cell |

---

## 四、清单 #12 ~ #16（部署整合，属于同事那台机器）

本机核过：**本机没有** `d:\时迁主控台`、`时迁主控台_1.1.1_便携版`、`bridge_env`；全工作区 grep `qianzhu` 零结果（`shiqian_v9/config.yaml:19` 是 `qwen3:8b`）；本机 `codes.csv` 只有 **2 份**：

| 路径 | 修改时间 | 表头 | 现状 |
|---|---|---|---|
| `时迁主控台_1.1.0_便携版/shiqian_v9/data/codes.csv` | 12-11 15:27 | `code,status,used_at,memory,redeemed_at,redeemed_by` | 100 行：已使用 5 / 未使用 95；`116226` → 已使用 12-11 13:12:56 |
| `时迁主控台_1.1.0_便携版/时迁主控台_1.1.0/codes.csv` | 11-18 16:35 | `code,status,time` | 100 行：issued 23 / unused 77；`116226` → issued |

接待出票真实链路：`reception_app.py:495/1426` → `helpers/shiqian_bridge.py:374 issue()`（先 `chdir(SHIQIAN)`）→ `modules/ticket_manager.py` → `config.yaml:192 ticket.codes_csv_path: "data/codes.csv"` → **读 `shiqian_v9/data/codes.csv`**。

> 结论：**权威码池定为 `shiqian_v9/data/codes.csv`**（与同事建议一致）。同事表里 6 份中的
> `时迁主控台_1.1.0/codes.csv`（12-21 18:09 被改过）是**他们机器上的**，需他们确认当天是否真实发券/核销。

---

## 五、★ 复查中另外发现（清单里没有）

### 5.1 表演剧本的 `pose` 步骤目前打不到动作桥（12-22 补查）

- 主程序 `reception_app.py:339 make_pose()` → `POST http://127.0.0.1:5012/play {"name": "wave"|"present"|"bow", "mode": "arm_sdk"}`
- `motion_bridge.py:664 start_play()` → `_load_q(name)` → 去 `shiqian_v9/motions/` 找同名文件
- **该目录当前是空的**（0 个文件）；工作区里 15 个上半身动作存在
  `pipeline/reception/poses.json`（17 维 ×50 Hz，含 wave 187 帧 / present 160 / bow 140），
  由 `pipeline/reception/upperbody.py` 的 `UpperBodyPlayer.play_pose()` 直接播，**不经过 motion_bridge**
- 结果：`/play` 找不到文件 → `make_pose()` 返回 False，剧本「动作跳过」但流程不崩（静默降级）
- 要打通有两条路（**都还没做**）：
  1. 把 `poses.json` 的 15 个动作导出为 29 维 `.g1motion` 放进 `shiqian_v9/motions/`（`pipeline/motion_io.py:36 save_motion()` 可写）；
  2. 或主程序 `make_pose` 改调 `UpperBodyPlayer`（走 `rt/arm_sdk`，与 motion_bridge 的 arm_sdk 同通道，二选一别叠加）
- 另外 `shiqian_v9/motions/` 里现有的两个走路模组（`示例_18秒走路.g1motion`、`demo_走路_rlsar60.csv`）在
  `时迁主控台_1.1.0/时迁主控台_1.1.0/motions/` 和 `output/tmp/` 下，**不在** v9 的动作目录里。

### 5.2 小票有两套，别混用

| 套 | 位置 | 端口 | 数据目录 | 谁在用 |
|---|---|---|---|---|
| 时迁侧（**生产在用**） | `shiqian_v9/web_redeem_server.py` + `web/redeem_ui.html` + `modules/ticket_manager.py` / `redemption_manager.py` / `atomic_csv.py` | **8090**（`config.yaml redeem.port`） | `shiqian_v9/data/codes.csv`、`issued_tickets.csv`、`redeem_log.csv`、`printed_tickets_backup/`（5 张 PNG） | 接待出票 `helpers/shiqian_bridge.py` + `3_点我启动网页核销后台_Windows.bat` |
| 独立包（**未接线**） | `ticket/`（`pool.py / receipt.py / server.py / test_ticket.py`） | 默认 **5020** —— **和主程序抢端口** | `output/tickets/`（当前**不存在**；首次 `TicketPool()` 才建） | 无任何代码 import 或启动它（只有 `ticket/test_ticket.py` 自测，用临时目录） |

> 若要起 `ticket.server` 测独立核销台，必须 `--port 5021` 之类换端口，否则和主程序 5020 冲突。
> 独立包的码池 (`GX-...` 格式) 与生产码池（6 位数字）**不是同一批码**，奖品库存也不共享。

### 5.3 激光雷达测绘（`lidar_studio/`）的互斥关系

- HTTP `8770`，雷达 UDP `56301`；**与 `sensor_bridge`（5011）的 MID-360 取流互斥**（点云只推给一个进程）
- 用 LiDAR Studio 时先关时迁传感器桥；用接待软件时先关 Studio。冲突时程序会直接退出并说明原因（`启动.bat` 里的 exit code 2）
- 正前方约 90° 点云空洞（`诊断_正前方空洞.md`）：真机物理遮挡，未解决；影响 `nav` 的 `sensors` 点云质量
- 启动脚本里写死了 `PY=C:\Users\<user>\miniconda3\envs\g1\python.exe`（换电脑要改 `启动.bat` 的 PY 变量）

---

## 六、给同事的修改建议（在清单修法之上补充）

| 项 | 建议 |
|---|---|
| #2 | `go_live()` 补 `self.shell.dry = False`；`status()` 暴露 `dry / l1_dry / shell_dry`；加单测「dry 起 → go_live → 三把锁全 False」；`SafetyShell.command()` dry 时不计 `n_cmd` |
| #3 | `set_goal()` 内强制 `mode="auto"`；`set_velocity()` 加显式参数 `manual=True/False`，临时切 manual 的调用方 `try/finally` 里 `resume_auto()` |
| #4 | 兜底方向用真实目标方位；离线断言用「正前 0.55 m 矮墙合成点云 → 输出不再是 0.05/0.18」 |
| #6 | `Move()` 内改读缓存（0.5 s TTL + 锁），缓存过期才查 `GetFsmId` |
| #7 | 不要动 SDK、不用子类覆盖；`/tts` 走 `PlayStream(1003/1004)`；1001 保留备选 |
| #8 | `_vad()` 加 `tts_until` 窗口；底噪门限 + 空文本剔除；用今天抓的 `mic_segments_snapshot.json` 离线回放验证 |
| #10 | 两处：`--safety` 与 `--algo`；阈值从常量读，不写死 |
| 新增 | 剧本 `pose` 断链（§5.1）；独立 `ticket/` 端口 5020 冲突（§5.2）；`lidar_studio` 56301 互斥（§5.3） |

---

## 七、复查时的本机事实（备查）

- 本机此刻：ollama / 5011-5014 / 5020 / 5000 全部无监听（离线）；`nav.selfcheck` 退出码非 0；
- 工作区自 12-21 以来只有文档 / 记忆改动，业务代码无新改动（最新代码 mtime 仍是 12-14 17:30）；
- `nav/script_example.json` 静态检查通过（`python -m nav.run_reception --check --script nav/script_example.json` → 4 站点 22 步 ✓）；
- `python -m nav.test_reception` → 11 项全过；
- 机器人状态沿引 12-14 收尾记录（FSM=200、knee 30.8、soc 86%），**未重新体检**。
