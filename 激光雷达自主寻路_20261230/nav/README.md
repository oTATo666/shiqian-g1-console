# L3 导航底层

自动接待的**感知 / 建图 / 规划 / 避障 / 速度下发**。L1（固件运控 `LocoClient.Move`）已跑通，
这一层负责"往哪走、走多快、怎么不撞"。

**独立包**：不 import `pipeline/`，也不 import 时迁的任何代码。
只通过两个通道交互：HTTP（`127.0.0.1:5011`）+ DDS。

---

## 一、三层结构

```
┌─────────────────────────────────────────────────────────┐
│  你的游戏 / 接待流程（谁说、何时说、给不给票）            │  ← 你自己做
└───────────────────────┬─────────────────────────────────┘
                        │  nav.set_goal(x, y) / nav.status()
┌───────────────────────▼─────────────────────────────────┐
│  L3 导航底层（本包）                                     │
│                                                          │
│  sensors ──→ gridmap ──→ planner(A*) ──→ local_avoid     │
│   传感器      占据栅格      全局路径      DWA / VFH        │
│                                            │              │
│                                     SpeedLimit（限速）    │
│                                            │              │
│                                     SafetyShell（安全壳） │
└───────────────────────────────────────┬─────────────────┘
                        │  LocoClient.Move(vx, 0, wz)
┌───────────────────────▼─────────────────────────────────┐
│  L1 固件运控（已跑通，本包不改它）                        │
└─────────────────────────────────────────────────────────┘
```

---

## 二、怎么用

### 最小例子

```python
from nav import Navigator

nav = Navigator(dry=False)          # dry=True 只算不发，用于调试
nav.start()                         # 接传感器、等位姿

nav.set_goal(2.0, 1.0, "前台")       # 世界系坐标，单位米
while True:
    st = nav.status()
    print(st["state"], st["pose"], st["v"], st["w"])
    if st["state"] == "arrived":
        break
    time.sleep(0.2)

nav.stop()
```

### 多站路线（接待用）

```python
nav.waypoints = {
    "门口": (0.0, 0.0),
    "展台A": (3.2, 1.5),
    "出口": (-1.0, 4.0),
}

def 到站了(name, pose):
    print(f"到达 {name}，可以播语音 / 给票 / 挥手了")

nav.on_arrive = 到站了
nav.set_route(["门口", "展台A", "出口"])   # 自动逐站走完
```

### 游戏直连手动开

```python
nav.mode = "manual"
nav.set_velocity(0.2, 0.3)    # 前进 0.2 m/s，左转 0.3 rad/s
nav.resume_auto()             # 交回自动
```

### 自动接待（任务层）

`Navigator` 只管"从 A 到 B"，"等人 → 问候 → 带路 → 送别"是**带等待和分支的状态机**，
放在 `nav/reception.py` 里，只依赖 `Navigator` 的公开接口：

```python
from nav import Navigator, ReceptionDirector, Script, Station

nav = Navigator(dry=False)
nav.start()

d = ReceptionDirector(nav)
d.stations = {
    "迎宾点": Station("迎宾点", 1.2, 0.0),
    "展台A":  Station("展台A", 2.6, 1.0),
}
d.script = Script([
    {"do": "goto", "station": "迎宾点", "timeout": 60},
    {"do": "wait_guest", "timeout": 180},
    {"do": "say", "text": "你好呀！我是时迁"},
    {"do": "pose", "name": "wave"},
    {"do": "goto", "station": "展台A", "timeout": 90},
    {"do": "loop"},
])

# 三个能力按需注入，不接就跳过（dry 也能跑通整条剧本）
d.speak          = lambda t: ...   # TTS
d.play_pose      = lambda n: ...   # arm_sdk 上半身动作
d.guest_present  = lambda: ...     # 视觉在场检测

d.start()
print(d.status())      # state/step/total/guests/msg
d.abort()
```

**剧本写错在现场才发现最浪费时间**，所以有静态检查：

```bash
python -m nav.run_reception --check --script nav/script_example.json
```

它会抓出这类错（都是实测过的）：

```
✗ 第 1 步：站点 '展台a' 不存在，可用 ['迎宾点', '展台A']
✗ 第 2 步：未知动作 'fly'，可用 ['face', 'goto', 'loop', 'mark', ...]
✗ 第 3 步：loop 必须是最后一步
```

可用的 step 类型：

| do | 参数 | 行为 |
|---|---|---|
| `goto` | `station`, `timeout`, `delay` | 走到站点，等 `arrived`；超时放弃 |
| `face` | `deg` | 原地转到世界系指定朝向（yaw 闭环，4° 内算到位） |
| `wait_guest` | `timeout` | 等人。接视觉时按检测触发；没接时 1 s 放行 |
| `say` | `text` | 说话（接 TTS 才真的发声） |
| `pose` | `name` | 播上半身动作（wave/present/bow 等 15 个） |
| `wait` | `seconds` | 干等 |
| `mark` | `text` | 只打日志，方便看进度 |
| `loop` | — | 回第一步（必须是最后一步） |
| `stop` | — | 结束剧本 |

实测的 9 项离线自检（`python -m nav.test_reception`，用假 Navigator）：

```
✓ 顺序执行 + loop 回第一步     ✓ goto 用站点名设目标
✓ goto 超时放弃（不死等）       ✓ 无视觉时 wait_guest 不等死
✓ 有视觉时按检测触发           ✓ abort 立刻停下并 cancel
✓ 站点不存在时跳过不卡死        ✓ 静态检查抓错
✓ 无 loop 只警告不当错误
```

---

## 三、坐标系（全工程统一）

| 系 | 定义 |
|---|---|
| 世界系 W | 开机时刻机器人朝向为 **+X**，左为 **+Y**，上为 **+Z** |
| 机体系 B | x 前，y 左，z 上 |
| 雷达系 L | 与 B 同向（MID360 装头部） |

**高度分层（2026-12-10 实测标定，原点在脚底）**：

| z 范围 | 含义 | 处理 |
|---|---|---|
| < 0.15 | 地面 | **丢弃**（不丢会变成放射状条纹） |
| 0.15 ~ 1.00 | 真实障碍：家具/人/墙 | **保留** |
| > 1.00 | 吊架横梁（本机正吊着，实测 7000 点大平面） | **丢弃** |

这三个数是量出来的，不是猜的：z 直方图在 −0.15~+0.15 有一簇（地面 2751 点），
在 +1.05~+1.35 有另一大簇（吊架 6983 点），中间才是障碍。

---

## 四、四个模式

| mode | 行为 | 何时用 |
|---|---|---|
| `auto` | 有路走 DWA，DWA 连续失败 4 次切 VFH 3 秒 | **默认** |
| `astar` | 强制 A* + DWA | 地图质量好时 |
| `vfh` | 纯反应式，不建图不规划 | 没有里程计 / 地图不可信 |
| `manual` | 只过安全壳，速度外部给 | 游戏自己控 |

---

## 五、安全设计（这是最重要的一节）

### 三层闸，任何一层不过就停

1. **看门狗**：上层 0.6 s 没喂狗 → StopMove。
   防止"上层崩了但机器人还在走"。
2. **急停**：`nav.shell.estop()` 立即停并锁死，必须 `release_estop()` 才能再动。
3. **硬保护**（每 50 ms 检查一次）
   - 传感器不健康（断流 >800 ms / 点数 <200）→ 停
   - 前方走廊 < `min_front`（默认 0.45 m）→ 停
   - 倾角 > 18° → 停
   - 膝力矩 < 4 N·m（腿不承重）→ 停
   - 速度硬上限 0.50 m/s / 0.80 rad/s → 截断

### 绝不做的事

- **绝不发 Damp**。收尾只 StopMove。
  （2026-12-10 事故：702 起身成功后重跑脚本，第一行无条件 `SetFsmId(1)`，
  站立中的机器人 0 力矩拍在地上。见 `memory/MEMORY.md`）
- **绝不抬 `x_min` 去"避开"干扰物**。那是把安全功能关掉。
  （同日事故：`x_min` 从 0.40 抬到 0.55，0.31 m 的桌子被过滤，机器人撞上）
- **绝不在传感器不健康时放行**。"看不见"必须等同于"停"。
- **绝不认为 99.00 m 是路很空**。那一定是传感器故障。
- **绝不让闸"看起来有、实际是空的"**。倾角/膝力矩读不到时必须停，
  不能因为"读不到就不检查"而放行 —— 那和没有这道闸完全一样。

### 本体状态（倾角 / 膝力矩 / 电量）从哪来

不从 DDS 另开订阅，直接读 bridge 的 `GET /state`
（bridge 的 DDS 会话本身就是 700~1000 Hz 健康的，再开一套只增加冲突面）：

| 数据 | 来源字段 | 判据 |
|---|---|---|
| 倾角 | `imu.rpy` | `max(|roll|,|pitch|) > 18°` → 停 |
| 膝力矩 | `motors[3].tau` + `motors[9].tau` | 合计 `< 4 N·m` → 停（腿不承重） |
| 电量 | `battery.soc` | `< 40%` → 停 |
| 直立 | `imu.acc` | `|az| > max(|ax|,|ay|)`，比 FSM 可靠（702 完成后 FSM 仍报 702） |

**读不到本体状态 → `body_ok=False` → 停。** 这一条是专门为了堵上
"安全模块写好了但没接进链路"这个 2026-12-10 的真因。

---

## 六、自检

```bash
# 纯算法，不需要机器人
python -m nav.selfcheck --algo

# 安全壳：逐条制造违规，必须每条都被拦
python -m nav.selfcheck --safety

# 传感器（需要时迁主控台开着）
python -m nav.selfcheck --sensor

# 建图（需要机器人站着）
python -m nav.selfcheck --map

# 全链路 dry（不发运动指令）
python -m nav.selfcheck --full --dry

# 导演层（剧本状态机，用假 Navigator，不需要任何硬件）
python -m nav.test_reception
```

实测结果（2026-12-10）：

```
算法：A* 穿门 ✓  无路报错 ✓  VFH 减速转向 ✓  DWA 距离越近越慢 ✓  限速斜率 ✓
安全壳：10 道闸全部有效 ✓
  ✓ 前方 0.30m（<0.45）         → 拦
  ✓ 点云断流                    → 拦
  ✓ 倾角 25°（>18）             → 拦
  ✓ 膝力矩 1.2（<4，不承重）     → 拦
  ✓ 本体状态缺失（闸为空）        → 拦        ← 这条堵的是"闸看起来有、实际是空的"
  ✓ 电量 21%（<40）             → 拦
  ✓ 急停锁死 + 解除后可走
  ✓ 看门狗超时拦截
  ✓ 速度硬限幅（要 9.9 → 实发 0.50/0.80）
传感器：点云 3k~6k（障碍带）/ 8k~14k（原始），新鲜 <200 ms，雷达 9.7 万点/秒，
        里程计 51 Hz ✓
建图：已知 7.6k~8.7k 格 / 空闲占比 79%（健康）
全链路：主循环存活 ✓（心跳 ~70ms）  地图持续增长 ✓（7603 → 7747）
导演层：9 项状态机测试全过 ✓
```

---

## 六点五、上机前置体检（必跑）

```bash
python scripts/nav_probe_state.py
```

只读，不发任何指令。它回答四个问题：FSM 能不能走、腿在不在承重、
姿态歪不歪、有没有里程计。**任何一项不合格都不许实走。**

实测输出示例（2026-12-10 18:2x，机器人停在零力矩状态）：

```
  电量        23%  44.43 V  -1.98 A
  低层频率    410 Hz   mode_machine=5   电机 29 路
  IMU 加速度  x+0.18 y-1.31 z+9.80   → 直立
  膝力矩合计  0.4 N·m
  FSM         0  ZeroTorque 零力矩   ⛔ 不可走
  ✓ 308 帧 / 51.3 Hz   最后位置 (0.738, 0.536, 0.391)

  ⛔ 现在不能做实走验证：
     · 电量 23% < 40%，实走前先充
     · FSM=0 不是走跑模式（需 501/801）
     · 膝力矩 0.4 N·m 太低，腿没承重（会直接塌）
```

---

## 七、关键参数表

| 参数 | 默认 | 位置 | 说明 |
|---|---|---|---|
| `Z_GROUND` | 0.15 | `sensors.py` | 地面高度阈值 |
| `Z_CEIL` | 1.00 | `sensors.py` | 吊架/天花板阈值 |
| `res` | 0.05 | `GridMap` | 栅格分辨率 5 cm |
| `inflation` | 0.30 | `GridMap` | 膨胀半径（机身 0.25 + 余量） |
| `V_HARD_MAX` | 0.50 | `safety.py` | 速度硬上限 |
| `W_HARD_MAX` | 0.80 | `safety.py` | 角速度硬上限 |
| `min_front` | 0.45 | `SafetyShell` | 前方停止距离 |
| `max_tilt` | 18.0 | `SafetyShell` | 倾角上限 deg |
| `min_knee` | 4.0 | `SafetyShell` | 膝力矩下限 N·m |
| `min_soc` | 40.0 | `SafetyShell` | 电量下限 % |
| `wd_timeout` | 0.6 | `SafetyShell` | 看门狗超时 s |
| `lookahead` | 0.55 | `PurePursuit` | 前视距离 m |
| `ARRIVE_EPS` | 0.35 | `reception.py` | 导演层到站半径 m |

---

## 八、踩过的坑（别再踩）

### 1. Lock 非重入导致死锁 → 进程静默消失
`sensors.describe()` 持有 `self._lock` 时调用 `age_ms()`，而 `age_ms()` 也要拿同一把
**非重入** `Lock` → 死锁 → 进程挂住被 SIGTERM。表现像"C 层崩溃"，实际是纯 Python 死锁。
**规矩：持锁的函数里不要调其他也要拿同一把锁的方法。**

### 2. 只 integrate 不打空 → 地图 100% 是"占据"
8 秒建图得到 16103 个占据、**0 个空闲**，A* 认为到处都是墙。
必须调 `carve_free()` 沿射线打空。

### 3. 打空用 `t=k/n` 均分 → 放射状楔形条纹
不同长度射线密度不一致。改成按固定步长 `k*res` 沿射线前进。

### 4. 用 `percentile(z, 12)` 当地面阈值 → 自己把数据裁掉一圈
负 z 被整片砍掉，导致"仰角全为正"的假象。改成固定几何阈值 `z_ground=0.15`。

### 5. DWA 评分给 `-v*0.9` → 永远选 v=0
速度项奖励"停着"，机器人原地不动。改成 `progress_bonus = -2.2*v` + 静止弱惩罚。

### 6. 转身时用 `front()` 判停 → 正常转身被误拦
原地转不位移，正前方的桌子一直贴着脸。转身要看**全向最小半径** `min_radius()`。

### 7. ⛔ 安全闸"写了但没接" —— 这是最危险的一类
`controller.py` 里 `_tilt()` / `_knee()` 一度是 `return None`，
`safety.command()` 拿到 `None` 的解释是"不检查"。
于是**倾角 >18° 停、膝力矩 <4 停这两道闸从来没生效过**，
而 `--safety` 自检又不会报错（因为"不检查"也表现为不拦）。

修法有两层：
1. 把数据真的接上（现在走 bridge `/state`）
2. **加 `body_ok` 判据**：读不到就停，不允许"读不到=不检查"
3. 自检里主动**制造违规**逐条打，而不是只验"能放行" ——
   只验放行的话，一个彻底失效的安全壳也是 100% 通过。

### 8. 把"没有 loop"当硬错误 → 单次剧本被判为坏剧本
`validate()` 原来没有 loop 就报错。但"跑一次就结束"（测试、单次引导）是正常写法。
改成 **错误/警告分离**：站点写错、动作不认识、loop 不在末尾是**错误**；
没有 loop 只是**警告**。这个区分不做，人就会以为剧本坏了。

### 9. ⛔⛔ 主循环第一轮就崩，而自检全绿
```python
v, w = self._react(t_pose > 0)     # _react 返回 3 个值
# ValueError: too many values to unpack (expected 2)
```
线程在**第一次迭代**就抛异常静默退出。但 `status()` 照样返回上一次的值，
所以 `--full` 的"传感器新鲜 ✓ 地图已建立 ✓"**两项全部通过**，
而实际上导航循环根本没在跑 —— 地图定格在 3787 格不动，`mode_now=none`。

**这个 bug 能被发现，靠的是"盯着地图格数看它有没有变"**，不是靠自检。
所以修完之后加了两条硬判据：

- `Navigator._loop` 每轮更新 `_beat`，`status()["alive"]` 由
  **线程存活 + 心跳 <1s** 共同判定
- 自检显式检查 `alive`，并**再等 2 秒看地图格数是否增长**

教训：**"状态正常"和"进程活着"是两件事。** 任何后台循环都必须有心跳。

### 10. ⛔ `blocked` 是单次锁存，进去就出不来
启动第一帧点云只有 170 点（<200），`healthy()` 返 False，`state` 被设成
`"blocked"`。之后每帧都健康、地图一直在长，但 **`state` 永远是 blocked**。
现场后果：界面一直红着，人要不停忽略它 —— 那真断流时也就没人信了。

修法：健康恢复后**必须显式退出 blocked**，并把 `n_blocked` 当计数而不是状态。

### 11. ⛔ 用"障碍带点数"当传感器健康判据 → 开阔处被判断流
`healthy()` 原来判 `_cloud_n >= 200`，而 `_cloud_n` 是**高度分层之后**的点数。
在开阔处（或正对空地）障碍带只剩 100 来个点，但原始点云仍有 2~3 千点、
age 只有几毫秒 —— 数据完全正常，却被判成"断流"，主循环每帧进 blocked。

**"过滤后的点数"和"传感器是否活着"是两回事：**

| 判据 | 该用什么 |
|---|---|
| 传感器活着吗 | **原始点数** `_cloud_n_raw` + 数据新鲜度 |
| 看得见多少障碍 | 障碍带点数 `_cloud_n`（风险判据，不是健康判据） |

修完实测：`healthy=False` 从 45/800 次降到 **0/630 次**。

### 12. `carve_free` 不节流 → 把主循环拖到 100ms+
单次 `carve_free` 实测 **18~88 ms**（O(点数×步数)，一次 1.2 万点），
而控制周期只有 50 ms。每帧建图 → 循环周期翻倍 → `age_ms` 上涨 → 连着触发上面的误判。

建图 10 Hz 对规划完全够用，加了节流 `_map_every=0.10`。

---

## 九、文件

| 文件 | 职责 |
|---|---|
| `sensors.py` | bridge HTTP 点云 + 雷达状态 + 本体状态（倾角/膝力矩/电量）+ DDS 里程计 + 高度分层 |
| `gridmap.py` | 占据栅格、log-odds 累加、射线打空、膨胀代价图 |
| `planner.py` | A*（8 邻域 + 不切角 + 视线拉直 + 平滑） |
| `local_avoid.py` | DWA / VFH / PurePursuit / SpeedLimit |
| `safety.py` | SafetyShell（三层闸 + 本体状态 + 电量）+ LocoL1（薄封装） |
| `controller.py` | Navigator：把上面全部串成循环 |
| `reception.py` | 任务层：剧本 / 站点 / 状态机（自动接待） |
| `run_reception.py` | 可执行入口：接 TTS / 动作库 / 视觉，跑剧本 |
| `script_example.json` | 剧本样例（改站点坐标就能用） |
| `test_reception.py` | 导演层离线自检（假 Navigator，9 项） |
| `selfcheck.py` | 五段自检（算法/安全壳/传感器/建图/全链路） |

工具脚本：

| 脚本 | 用途 |
|---|---|
| `scripts/nav_probe_state.py` | **上机前置体检**：FSM/承重/倾角/电量/里程计，只读 |
| `scripts/nav_map_probe.py` | 建图 N 秒，导出 PNG + 代价图 + 试规划 |
| `scripts/g1_measure_front.py` | 量前方障碍距离与形状 |
| `scripts/g1_scan_around.py` | 全方位扫描找最空方向 |
| `scripts/g1_turn.py` | 原地转身（yaw 闭环） |

---

## 十、上机顺序（严格按这个来）

```bash
# 0. 体检：不合格就停在这里
python scripts/nav_probe_state.py

# 1. 无硬件部分（任何时候都能跑）
python -m nav.selfcheck --algo --safety
python -m nav.test_reception
python -m nav.run_reception --check

# 2. 只读传感器（机器人可以躺着，只要时迁在线）
python -m nav.selfcheck --sensor
python -m nav.selfcheck --map

# 3. 空跑全链路（dry，不发速度）
python -m nav.selfcheck --full --dry
python -m nav.run_reception --dry

# 4. 第一次真走：单点、近距离、有人守
python -m nav.run_reception --live --loop-n 2   # 只跑 2 秒就退

# 5. 加入语音 / 动作（必须分开验证过再叠）
python -m nav.run_reception --live --voice
python -m nav.run_reception --live --voice --pose
```