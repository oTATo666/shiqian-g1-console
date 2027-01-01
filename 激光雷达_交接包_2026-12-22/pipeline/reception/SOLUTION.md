# 解决方案：跟随 + 姿势验证 + 更高级的动作

> 针对 2026-11-30 的问题：①怎么改主控台、准备导航；②怎么能跟着我走 + 要一个验证姿势的软件；
> ③10 个动作太基础；④RL 训练是目标。

---

## 一、先把"三个层级"分清楚（这是所有决策的前提）

| 层级 | 谁控制腿 | 能做什么 | 风险 | 现在能不能用 |
|---|---|---|---|---|
| **L1 固件 + arm_sdk** | 宇树固件（自带 RL 步态） | 站着/走着做上半身动作、说话、接待 | 低 | ✅ 已实现 |
| **L2 固件 + 视觉闭环** | 固件负责迈步，我们只发速度指令 | **跟着人走**、按手势前进后退 | 低 | ✅ 已实现（本次新增） |
| **L3 自研 WBC 策略** | 我们的 ONNX 策略（wbc_fsm / GRIT） | 跳舞、打拳、后空翻、VR 全身遥操 | 高（会摔，必须吊架先验） | ⚠ 需上机部署，本次给方案不代跑 |

**关键判断：跟随不需要 L3。** 跟随是"感知 + 速度指令"问题，不是步态问题。
我们只要以 10 Hz 告诉固件"往前 0.2 m/s、左转 0.1 rad/s"，对机器人来说和"人推摇杆"没有区别，
所以它稳。反过来，L3 一旦接管腿，就必须有自己的平衡策略，摔了是必然要经历的阶段。

---

## 二、跟随：`pipeline/reception/follow.py`（本次新增，已跑通）

### 控制律

```
bearing = (目标中心x − 画面中心x) / 半宽              ∈ [-1, 1]
距离 d  = 焦距 × 真实尺寸 / 像素尺寸                  单目估距
wz = clamp(−k_wz · bearing, ±0.7)                    目标在左 → 左转（+为逆时针）
vx = clamp( k_vx · (d − d_target), ±0.35)            太远前进、太近后退
死区（0.12 m / 0.05）+ 丢目标 1 s 立即停车
```

### 用法

```bash
# 电脑摄像头先试（不发指令）
python -m pipeline.reception --dry-run follow --cam 0

# 接机器人：用机载 MJPEG
python -m pipeline.reception follow --cam http://192.168.123.164:8081/stream --target 1.6

# 只想要"人形框"更准的估距（慢一些）
python -m pipeline.reception follow --cam 0 --detector hog
```

### 检测器为什么降级到 Haar（实测结论）

主控台自带的 `models/yunet.onnx` 是 **PyTorch 1.7 导出的**，OpenCV 的 ONNX importer
（4.10 和 5.0 都试过）**读不了**，报 `Can't read ONNX file`。不是文件坏了，是算子/IR 版本不兼容。

所以代码做成三级降级：`YuNet → Haar 人脸 → HOG 全身`，当前落到 **Haar**。
Haar 不需要模型文件，1~3 米正面脸够用。想要更稳：换一个 OpenCV Zoo 版 yunet.onnx 丢进 models/ 即可自动启用。

> **顺手修的环境问题**：conda `g1` 里的 opencv 原来是 **5.0.0（裁剪版：没有 CascadeClassifier / HOG，
> 且 ONNX 导入器换成了 importer2）**，已降到 **4.10.0.84**。
> 这同时修好了主控台的 `vision_bridge.py`（它按 4.x 写的）。

---

## 三、验证姿势的软件：`pipeline/reception/verify.py`（本次新增）

```bash
python -m pipeline.reception verify "某个动作.g1motion"
```

一次给 5 个结论：

| 检查 | 判据 | 不过怎么修 |
|---|---|---|
| 硬限位 | 关节角 vs URDF 限位 | 限幅 / 降幅重定向 |
| 角速度 | vs 实机上限（髋 roll 20 rad/s，不是 32） | 整体降速 / 重采样 |
| arm_sdk 可播率 | 有多少帧会被限速器拖慢 | 建议 0.7x 播放 |
| 平衡 | 锁腿后重心投影是否在脚掌多边形内 | 改成坐着/加支撑/换动作 |
| 出图 | 抽 6 帧渲染拼图 | 人眼确认姿势 |

实测主控台自带的 `示例_18秒走路.g1motion`：限位 OK、峰值 4.00 rad/s 未超限、
arm_sdk 0% 拖慢、锁腿站立 marginal（要 0.5x + 有人扶）。报告落在 `output/verify/`。

---

## 四、动作从 10 个到 15 个（本次新增 5 个进阶动作）

| 新增 | 说明 | 触发词 |
|---|---|---|
| `fist_bow` | 抱拳作揖（腰前倾配合） | 作揖 / 抱拳 / 拜年 |
| `victory` | 比耶（带腰部左右小摆） | 比耶 / 摆个姿势 |
| `stretch` | 双手上举伸展 | 伸懒腰 / 伸展 |
| `present` | "请这边走"引导手势 | 带路 / 请这边 / 引导 |
| `dance` | 摇摆舞（腰 yaw ±0.3，双手交替） | 跳舞 / 来一段 |

制作方式没变：**写"手该到哪" → MuJoCo IK 反解 → 几何断言 + 渲染图**。
15 个全部通过（`python -m pipeline.reception poses` 可看）。

> 这类动作的天花板是**上半身 17 个关节**。想要"整段舞蹈、出腿、转圈"，必须进 L3。

---

## 五、你给的 6 个开源仓库，到底各自解决什么

| 仓库 | 是什么 | 跑在哪 | 对我们的用处 |
|---|---|---|---|
| **ccrpRepo/wbc_fsm** | C++ WBC + 状态机（Passive/Loco/WBC），ONNX 推理，播 LAFAN1 重定向后的动作 | G1 机载 PC2 `/home/unitree`，`Init(0,"eth0")` | **L3 主力**。想做"跳舞/打拳"就从这进 |
| **ccrpRepo/AMP_mjlab** | AMP 步态策略训练（MuJoCo/MJX） | 训练机 | 训 Locomotion 策略；wbc_fsm 的 loco 模型就是这条线出来的 |
| **KurokoWeidong/GRIT_Deploy_Onboard_G1** | 机载 50 Hz C++：Loco + **PICO VR 全身遥操** + NPZ 动作回放，自带 WBC/loco ONNX | G1 机载 + 工作站（Ubuntu） | **最贴合你**（你有 PICO4）。三种模式 B 键循环，带站立过渡、超时保护、LED 指示 |
| **Axellwppr/motion_tracking (sim2real)** | 训练 + 部署参考（Isaac 训练 → 机载） | 训练机 + 机载 | 想自己训 WBC 时看它的 obs/奖励设计 |
| **ccrpRepo/robot_retargeter** | SMPL-X / 机器人 CSV → 目标人形 IK 重定向（mink+MuJoCo），带接触检测、膝盖偏置、贴地、防滑 | PC（CPU 可跑） | **重定向质量比我们现在的强**，尤其脚底接触和防滑；产出可直接喂 wbc_fsm |
| **Extreme-RGMT** | 惯性（IMU）全局运动跟踪研究 | 研究代码 | 纯 IMU 方案的天花板参考；工程上用 SlimeVR + IK 更现实 |

### 两条能立刻落地的路线

**路线 A（本周可做，风险低）**：PICO/SlimeVR → 我们的 BVH/动捕 → `pipeline` 重定向 → `.g1motion`
→ `arm_sdk` 回放。做的还是上半身动作，但**动作来源变成"你自己演一遍"**，比手搓 IK 快得多，也更自然。

**路线 B（要做"整身动作"才走）**：
1. `robot_retargeter` 把 SMPL-X/LAFAN1 重定向成 G1 动作（质量更好）
2. 转成 50 Hz NPZ（`joint_pos[T,29] / body_pos_w / body_quat_w / ...`）
3. `GRIT_Deploy_Onboard_G1` 机载部署，`--motion-file motions/你的.npz`
4. **必须**：先吊架 → 仿真验证 → 低速 → 有人守急停

---

## 六、怎么改主控台（"不要跟它抢"的落地方式）

主控台的架构是**一个 Flask 页面 + 多个独立 bridge 进程**：

```
时迁主控台_1.1.0/console_ui.py     Flask，Python 3.14（没有 numpy）
shiqian_v9/sensor_bridge.py        5011  传感器/麦克风/MJPEG
shiqian_v9/motion_bridge.py        5012  DDS 动作回放（arm_sdk / lowlevel）
shiqian_v3/vision_bridge.py        5013  人脸/人形检测
```

`console_ui.py` 里每个 bridge 是同一套三件套：`XXX_SCRIPT` 常量 → 启动函数（传环境变量）→ 代理路由。

**所以正确改法是"加第四个 bridge"，不是往 console_ui 里塞逻辑**（runtime 没有 numpy，塞了也跑不了）。

### 三步接入 `follow`

1. 把 `pipeline/reception/follow.py` 的能力包成 `shiqian_v9/follow_bridge.py`（HTTP，5014，
   暴露 `/state`、`/start`、`/stop`、`/stream.mjpg`），用 conda g1 启动。
2. `console_ui.py` 里照抄 vision 的三件套（约 25 行）：常量、启动函数、`@app.route("/api/follow/...")` 代理。
3. `templates/console.html` 加一个标签页：`<img src="/api/follow/stream.mjpg">` + 三个按钮（开始/停止/目标距离滑杆）。

> 这一层我没直接改 `console_ui.py`：便携版是 216 MB 的成品包，直接改核心文件风险大于收益，
> 而且你现在的环境连不上机器人也验证不了。等你回学校，我可以按上面三步一次性接进去。

### 语音（第 3 点）

主控台已有 `models/vosk-model-small-cn-0.22`（离线中文识别）+ `voice/` 模块，
SSH 桥接后可以直接在机器人侧录音（`arecord`）再把 PCM 送到 5011，
比在电脑侧抢麦克风稳。这块等你确认 SSH 的用户/端口，我再接。

---

## 七、现在还差什么（按优先级）

| 优先级 | 事项 | 状态 |
|---|---|---|
| P0 | 跟随的**实机联调**（人站 1.5~2 m，先 0.15 m/s，旁边有人守急停） | 代码就绪，等机器人在场 |
| P0 | `verify` 跑一遍你要用的每一段动作 | 工具就绪 |
| P1 | 主控台接入 follow bridge（三步，25 行） | 待你在场确认端口/环境 |
| P1 | PICO4 → 录制 → 重定向 → `.g1motion`（路线 A） | 需要 PICO 在手 |
| P2 | 路线 B：robot_retargeter + GRIT 机载部署 | 需要机载编译环境（aarch64） |
| P2 | 导航到任意点位（定位/避障） | 明确说先不管 |
| P3 | 打印 / 抓拍 / 积木 | 明确说先不管 |

---

## 八、追问：发速度的话，怎么让它"正好走 1 米"？

### 1. 固件没有"走 1 米"这个接口

`LocoClient.Move(vx, vy, wz)` 只有速度，单位 m/s 和 rad/s。
参数里那个 `duration` **不是距离**，只是"这条速度保持多久"（1 秒，或者 `continous_move=True` 时的 864000 秒 = 一直保持）。

所以想让机器人走 1 米，只有两种做法：

| 做法 | 公式 | 误差 |
|---|---|---|
| 开环 | 1 m ÷ 0.2 m/s = 5 s，发 0.2 m/s 走 5 秒 | 每次差 10~30 cm，**会累积** |
| **闭环** | 订阅里程计，累计已走弧长，到 1 m 停车 | 靠里程计精度（slamware 一般 1~3%） |

### 2. 里程计从哪来（已在代码里实现）

G1 EDU 装了 MID360 + slamware 时，会发布：

```
rt/slamware_ros_sdk_server_node/odom     nav_msgs/Odometry_  (位姿 + 速度)
```

`robot.py` 里已经订阅了它，并且实现了：

```bash
python -m pipeline.reception check                 # 会告诉你有没有里程计
python -m pipeline.reception walk --meters 2.0 --speed 0.2    # 走 2 米，闭环
python -m pipeline.reception turn --deg 90         # 原地左转 90°，也闭环
```

闭环逻辑：`剩余距离 → 速度衰减（末段 0.12 m/s）→ 到位停`，同时每 50 ms 查倾角/电压，
超时或里程计断流立刻停车（不猜、不外推）。

**没有里程计时会明确警告并退化成"速度×时间"**，绝不假装自己闭环了。

### 3. 关键事实：SlimeVR 5 点算不出"我走了多少"

| 设备 | 有没有绝对位移 | 能提供什么 |
|---|---|---|
| SlimeVR（5 点/8 点，纯 IMU） | ❌ **没有** | 各骨骼**朝向**；骨盆位置是推算的，基本钉在原地 |
| PICO4（6DoF inside-out） | ✅ 有，米级 | 头手 6DoF 位姿 → 真实位移/速度 |
| 动捕（光学） | ✅ 有 | 全身 6DoF |

所以"我戴着 Slime 往前走 1 米，机器人也跟着走 1 米"这件事，**Slime 本身给不出那个 1 米**。
它只能给你"腿抬了多高、迈得多快、身体朝哪"。

### 4. 于是有三种"我走它也走"的实现（按落地难度排）

| 模式 | 原理 | 需要 | 体验 |
|---|---|---|---|
| **A 定速/定时** | 说"往前走"→ 固定速度走固定距离（可闭环） | 现有代码 | 像电梯，够用但不像"跟着你" |
| **B 原地踏步驱动** | 从腿部关节角检测步频/摆幅 → 映射成 vx | 现有动捕数据 | 你在原地踏步，它按你的节奏走，**像遥控车** |
| **C 6DoF 差分** | PICO 头显位移 Δs/Δt → vx（限幅） | PICO4 + 遥操链路 | 最自然，但机器人最高 0.4 m/s，你走快了它会掉队 |

B 是"Slime 能玩"的最优解（因为它只要关节角，不要绝对位置）；C 才是"跟我走"的真解，得靠 PICO。

> 现在的 `follow` 是第 4 种：**机器人自己看人**（视觉闭环），不依赖你身上任何设备。
> 三者不冲突，现场可以叠：PICO 给速度 + 视觉给纠偏。
