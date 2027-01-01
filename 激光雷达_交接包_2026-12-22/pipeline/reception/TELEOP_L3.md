# L3（身外化身）：Slime 实时 → 机载 WBC/ONNX

> 你要的不是"录一段再回放"，是**穿戴上、机器人当场跟你动**。
> 这条路叫 whole-body teleoperation / motion tracking，L3 就是它。

---

## 一、L3 到底在跑什么

```
 你身上                你的电脑（Windows）                      机器人（机载 PC2 / Jetson）
┌────────┐   VMC    ┌──────────────────────────┐   ZMQ    ┌─────────────────────────────┐
│ Slime  │  UDP     │ 1. 解算人体骨架            │ 28701    │ 1. 向电脑"要"参考帧（pull）    │
│ 10 点  │ ───────► │ 2. IK 重定向 → 29 关节     │ ◄──────  │ 2. 参考 qpos[36] + 本体感知     │
│ 含双脚  │ 39539    │ 3. 补 root 位姿 → 36 维    │ ───────► │ 3. ONNX 策略 50 Hz 推理        │
└────────┘          │ 4. 时间插值，低延迟发帧      │ 28702    │ 4. 输出 29 关节目标 → 电机      │
                    └──────────────────────────┘          └─────────────────────────────┘
```

**关键差别**：L2 发的是"速度"，L3 发的是"**整身参考姿势**"。
机载策略（ONNX）吃 `qpos[36]`（根位置 3 + 根四元数 4 + 29 关节）+ 自己的 IMU/关节反馈，
输出电机目标。所以它既跟你的动作，又自己保持平衡——这就是"身外化身"。

骨架来源现成：`MocapLive` 已经在做第 1~2 步（GMR IK，60 Hz，2~7 ms）。
缺的是 **第 3 步（root 位姿）** 和 **第 4 步（ZMQ 参考流）**。

---

## 二、你的 Slime（10 点，含双脚）匹配吗？——匹配，全身可行

纯 IMU **测不到平移**，只能测朝向。L3 的策略需要 root 的**位置**，
这个位置只能从"脚踩在地上不动"反推（foot-locked root estimation，SlimeVR 自己的 positional tracking 也是这么做的）。

你确认的配置是 **胸、腰、双大臂、双大腿、双小腿、双**脚**（+头显/手柄）——**有脚，这一条就够了**。

| 配置 | root 可估？ | 能做到什么 |
|---|---|---|
| **你的 10 点（含双脚）** | ✅ 可以（脚锁） | **全身身外化身**，走路也能跟 |
| 8 点但只有大臂、没有脚 | ❌ | 上半身很像，腿会滑步、root 原地打转 |
| 5 点（胸+双大腿+双小腿） | ❌ | 只有上半身（= 现在 arm_sdk 的效果） |

**代价是要补一段代码**：`MocapLive/configs/*.yaml` 里现在是 `lock_xy: true`（root 锁死），
要改成由脚锁估计 root（接触脚不动 → 反推骨盆位移），再拼成 36 维。工作量半天到两天，必须在现场调。

---

## 三、"PICO4 程序在本机"——走 PICO 路线还缺什么

> 注意：**你现在不一定需要 PICO。** 你的 Slime 10 点含双脚，可以直接当参考源，
> 绕开整个 PICO/XRoboToolkit 链条（见本节末尾）。下面这张表只在你决定用 PICO 遥操时才需要。

GRIT 的 VR 模式要求（官方文档逐条）：

| # | 需要 | 你现在 | 说明 |
|---|---|---|---|
| 1 | **PICO Motion Tracker ×2，绑脚踝** | ❓ | 只有头+手柄拿不到脚，全身跟踪会滑；用 Slime 可免 |
| 2 | Ubuntu 22.04 / 24.04 x86 工作站 | ❌ 你是 Windows | 可先用 **WSL2（mirrored 网络）** 顶 |
| 3 | XRoboToolkit PC Service（.deb） | ❓ | 只有 Ubuntu 包 |
| 4 | XRoboToolkit PICO 客户端 + `Full body`/`Send` 开关 | ❓ | 头显里装 |
| 5 | PICO / 工作站 / G1 同一 5 GHz LAN，28701~28703 可达 | ❓ | 关掉 AP 的客户端隔离 |
| 6 | G1 机载：`cmake`、`libzmq3-dev`、aarch64 ONNX Runtime | ✅ 仓库自带 ORT | 用你的 SSH 上去编译 |
| 7 | 吊架 + 3 m 空地 + 人守急停 + 模型 hash 核对 | — | 第一次必做 |

**推荐路径（省钱、少一层）**：不用 PICO 全链路，改走我写的 ZMQ 服务
（`pipeline/reception/teleop_zmq.py`），让 **Slime 直接当参考源**——
机器人那头照样是 GRIT 的机载程序，它不知道参考来自谁。你有双脚 tracker，这条路是通的。
机载端需要的 2/3/4/5 全部省掉，只剩第 6、7 项。

---

## 四、我已经把协议那一段打通了（可直接跑）

从 GRIT 的 `serve_xrobot_teleop.py` 里读出来的协议，我实现成了兼容服务：

```
PULL bind 28701   收机器人请求 {"start": true}
PUSH bind 28702   回一帧 [header_json, qpos float32(36)]
PUSH bind 28703   控制帧（手柄，可不用）
header = {"start":bool, "num_frames":1, "qpos_size":36}
```

```bash
# 只发静止姿势，验证端口/协议（机器人那头会看到它站着不动）
python -m pipeline.reception.teleop_zmq --source idle

# 用一段录好的 36 列动作当参考（先验证机载能跟着动，再接实时）
python -m pipeline.reception.teleop_zmq --source replay:output/ours_60hz.csv --fps 50

# 四元数顺序：GRIT 用 wxyz，MocapLive/主控台 CSV 是 xyzw
python -m pipeline.reception.teleop_zmq --source replay:xxx.csv --quat-order xyzw
```

本机已自测：请求→回包→36 维 float32→header 正确，协议通。
**第一次联调必查的一件事**：机器人如果整体歪 90° 或躺着，就是四元数顺序反了，换 `--quat-order`。

---

## 五、到学校后怎么开始 L3（五阶段，每阶段有明确判据）

> 顺序很重要：**先证明 10 个点都进来了，再谈收 root、再谈喂策略**。
> 跳过第 0 阶段，后面所有"动作不对"都无从判断是佩戴、坐标、IK 还是策略的问题。

### 阶段 0：先把 Slime 的 10 个点接进来（30 分钟，不碰机器人）

```bash
cd D:\DATAWORK\G1\MocapLive
python tools\slime_check.py --seconds 10
```

它会逐个报：髋/胸/双大臂/双大腿/双小腿/**双脚**，各自的**原始骨骼名**和**更新率**。

判据：

| 输出 | 含义 | 下一步 |
|---|---|---|
| `✅ 10/10 齐`，每项 ≥50 Hz | 数据齐了 | 进阶段 0.5 |
| 缺 左/右脚 | 只能上半身 | 先查脚踝 tracker 有没有配对/贴错 |
| 少于 6 个 | Slime 没配好 | 回 MocapLive/README 第二节 |
| 一条都没有 | 端口/Enable/防火墙 | 同上，或 `4_VMC抓包.bat` |

然后看动作对不对（不动机器人）：

```bash
python -m mocap_live.cli --config configs/g1_10pt.yaml     # 输出=MuJoCo 仿真
```

判据：抬手是同一只手、迈步是同一只脚、转身不镜像、IK 不抖（P95 < 16 ms）。

### 阶段 0.5：不动硬件，先把"参考流"跑通（30 分钟）

```bash
python -m pipeline.reception check                  # 有没有 ai 模式、有没有里程计
python -m pipeline.reception.teleop_zmq --source idle
# 另开一个窗口，看 28701/28702 是否在监听
netstat -ano | findstr "2870"
```
判据：机载 GRIT 程序能连上、日志里 `req/rep` 在涨、机器人**站着不动**（idle 参考）。

### 阶段 1：吊架上跑录好的动作（1~2 小时）

1. 机器人吊在架子上，脚离地 5 cm；
2. 机载：`bash g1_sim2real/scripts/run_npz_onboard.sh --net eth0 --motion-file motions/`（先验 NPZ 通路）；
3. 我们的 ZMQ 服务 `--source replay:xxx.csv`；
4. 遥控器 `START` → 进 Loco → 按 GRIT 的键位进 WBC 模式。
判据：手臂/腰跟得上、不抽、不报警；**这时先别让它下地**。

### 阶段 2：吊架 + 实时 Slime（2~4 小时）

1. 穿 Slime、站直、校准（首帧当参考）；
2. `MocapLive` 起实时重定向（`configs/g1_10pt.yaml`），`lock_xy` 先保持 true；
3. 人做动作 → 吊架上的机器人跟（**只上半身**，腿还锁着）。
判据：延迟 < 150 ms、动作方向不反、关节不撞限位。
4. 这一阶段末尾才做 root 估计：改 `lock_xy: false` + 加脚锁，验收"人走 1 m，参考 root.x≈1 m（±15%）"。

### 阶段 3：下地（危险，必须两人）

1. 3 m 空地、硬地面、人守 L2+B 急停；
2. 先只做**原地**动作（举手、比心、扭腰），不做走；
3. 稳定 10 分钟后再试"原地踏步 → 机器人跟走"。
判据：连续 10 分钟不摔、不漂出 1 m。

---

## 六、录下来，以后还能放（本次新增）

化身不是一次性的。`teleop_zmq --record <名字>` 边驱动边录，停下时一次产出三样：

| 产物 | 内容 | 用在哪 |
|---|---|---|
| `<名字>_36col.csv` | 50 Hz 定频、36 列（root 7 + 29 关节）、无表头 | 主控台**策略模式**、rl_sar、GRIT 参考流 |
| `<名字>.g1motion` | 只有 29 关节（zip + meta + joints.npy） | 主控台**动作模组预选列表** → arm_sdk 回放 |
| `<名字>.meta.json` | 时长/帧数/来源/四元数顺序 | 以后追溯"这段是谁什么时候录的" |

```bash
# 边化身边录；停的时候 Ctrl-C，会自动存盘
python -m pipeline.reception.teleop_zmq --source idle --record 欢迎_01 --to-console

# 已经录好的 CSV → 转成动作模组，并塞进主控台动作库
python -m pipeline.reception.record --convert output/teleop/欢迎_01_36col.csv --to-console
```

`--to-console` 会复制到 `时迁主控台_1.1.0/motions/`，重启主控台的「动作模组」页就能看到。
（目录可用环境变量 `SHIQIAN_MOTION_DIR` 覆盖，代码里三个候选路径自动探测。）

**两个必须知道的事实**：

1. **`.g1motion` 没有 root 轨迹**。所以从主控台预选列表里播它，只能走 arm_sdk 播上半身
   （主控台自己的策略模式也只吃 36 列 CSV，源码里写得很明确）。
   要**全身**回放，就得走 36 列 CSV + 机载 WBC/策略，这是 L3 的路径，不是 arm_sdk 的。
2. 录制是"按固定 50 Hz 采服务实际发出的那一帧"，不是"来一帧存一帧"——
   所以抖动不会进到文件里，回放速度和当时一致。

---

## 七、给（到校后的）我的一段提示词（v2）

> 比 v1 多了：10 点配置、录制/复用、验收判据、明确禁止项。直接整段复制。

```
【背景】
D:\DATAWORK\G1 是 Unitree G1（29DOF，EDU）项目。本机 Windows，conda 环境名 g1。
机器人可 SSH（网段 192.168.123.x，机载目录 /home/unitree）。
目标：用 SlimeVR 做「身外化身」（L3 实时全身遥操），并且能把化身过程录下来、以后反复播放。

【已完成，不要重写】
- pipeline/reception/：L1（arm_sdk 上半身）、L2（LocoClient 速度 + 里程计闭环 + 视觉跟随）、
  verify（上机前验证：限位/角速度/平衡/拼图）
- teleop_zmq.py：按 GRIT 协议输出参考流（PULL 28701 收请求，PUSH 28702 回 [header, qpos36]，
  PUSH 28703 控制帧），本机回环自测通过；支持 --record 录制
- record.py：36 列 CSV → .g1motion → 复制进主控台动作库
- MocapLive：SlimeVR(VMC 39539) → GMR IK → 29 关节，60 Hz，2~7 ms；
  已加 10 点支持（point_mode "10"、configs/g1_10pt.yaml、tools/slime_check.py、6_十点自检.bat）

【硬件事实】
SlimeVR 是 10 点：胸、腰、双大臂、双大腿、双小腿、双**脚**（有脚！可以估 root）。
四元数：MocapLive/主控台 CSV 是 xyzw，GRIT 参考流是 wxyz —— 第一次联调必须验证。

【按顺序做，每步先给判据再往下】
0. 先接 Slime，**不碰机器人**：cd D:\DATAWORK\G1\MocapLive；先关主控台（它占着 39539）；
   python tools\slime_check.py --seconds 10 → 必须报 10/10（髋/胸/双大臂/双大腿/双小腿/双脚）。
   缺脚就停下，别往下做。再用 python -m mocap_live.cli --config configs/g1_10pt.yaml 看仿真里动作方向对不对。
1. python -m pipeline.reception check → 报 ai 运控模式、里程计有无、电压/倾角。
2. 关掉 MocapLive 的 lock_xy，实现「支撑脚不动」的 root 估计：
   每帧取接触脚（低高度+低速度），root 位移 = −(支撑脚相对骨盆的位移)；输出 36 维 qpos。
   验收：人向前走 1 m，参考流 root 的 x 也≈1 m（±15%），且没有原地漂移。
3. 用 teleop_zmq --source replay:<刚才录的> 喂机载，吊架验证：
   四元数顺序（歪 90° 就换）、关节方向、延迟 <150 ms（看 [stats]）。
4. 机载 GRIT 未编译就 ssh 上去按 README 编（aarch64 ONNX Runtime 仓库自带），
   先跑 motions/*.npz 验通路，再换我们的流。
5. 录一段 30 秒动作 → --to-console → 在主控台「动作模组」里确认能看到并 arm_sdk 回放。

【硬约束】
- 全程吊架优先；任何"下地"必须我先确认，且两人在场、3 m 空地、人守 L2+B。
- 不要改宇树内置运控相关代码；L3 出错一律先 Damp，不做"再试一次"。
- 不确定就停下来问我，不许猜关节正负号或四元数顺序——用渲染图/预览确认。
- 改完任何东西，给我一条能复现的命令，不要只说"已修好"。
```

---

## 八、现状清单

| 环节 | 状态 |
|---|---|
| **Slime 10 点接入 + 齐全性自检** | ✅ 本次实现（`slime_check.py`、`point_mode: "10"`、`g1_10pt.yaml`） |
| Slime → 29 关节（实时 IK） | ✅ 现成（MocapLive，60 Hz） |
| 36 维参考流 + ZMQ 协议 | ✅ 本次实现，本机自测通 |
| **化身录制 → CSV / .g1motion / 入主控台** | ✅ 本次实现，已自测（96 帧→1.92 s，往返无损） |
| root 平移估计（脚锁，10 点有脚） | ❌ 待实现（半天~两天，要现场调） |
| 机载 WBC/ONNX（GRIT / wbc_fsm） | ⚠ 代码开源，需 SSH 编译 + 吊架验证 |
| PICO 全链路（含脚踝 tracker） | ⚠ 缺 tracker + Ubuntu 工作站；用 Slime 可绕开 |
| 安全兜底（超时、倾角、急停） | ✅ L2 已有；L3 由机载程序负责，仍需人守 |
