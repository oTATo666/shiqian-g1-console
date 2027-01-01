# 接待模式（G1 校园接待者）

> 目标：机器人**自己站起来 → 自己走到接待点 → 打招呼 → 听人说话 → 摆动作 → 打小票 → 接待下一位**。
> 不用吊架，不用架起来。

---

## 一、先说结论：为什么之前"只能吊在架子上"

| | 之前（MocapLive 全关节 / pipeline lowlevel） | 现在（接待模式） |
|---|---|---|
| 控制通道 | `rt/lowcmd` 写 29 个关节 | `LocoClient` RPC + `rt/arm_sdk` 写腰+双臂 |
| 腿的平衡 | **没有**。我们一接管，内置运控就被释放，腿变成"两根断电的杆子" | 宇树固件里的 RL 步态策略一直跑着，我们完全不碰腿 |
| 有没有 PID/神经网络 | 只有关节位置环（kp/kd），**没有平衡回路** | 平衡是**机器人自带神经网络策略**，出厂就烧在固件里 |
| 能不能下地 | 不能，必摔 | 能站、能走 |

一句话：**G1 的走路和平衡不该由我们写**。宇树已经在机器里放了训练好的策略，
我们通过官方 RPC 命令它"站起来""往前走"，动作只在**上半身**叠加。
这就是"机器人做动作还能自稳定"的真正原理——不是我们的动作稳，是**腿压根没被我们动过**。

`rt/arm_sdk` 的混合公式（固件内部）：

```
执行角度 = 内置运控角度 × (1 − w) + 我们的目标 × w      # w 放在 motor_cmd[29].q
```

---

## 二、上机顺序（顺序错会摔）

```
0. 机器人放平地上，周围 1.5 m 清空，遥控器在手（L2+B 随时阻尼）
1. 开机 → 确认是「ai 运控模式」（蓝灯常亮）。若在调试模式（黄灯），按 L2+B 再 L2+A 回主运控
2. python -m pipeline.reception check          # 只读：模式/倾角/电压/使能电机
3. python -m pipeline.reception stand          # 站起来
4. python -m pipeline.reception pose heart     # 单个动作试水（kp_scale 默认 0.8）
5. python -m pipeline.reception serve          # 完整接待
```

第一次务必：

- `pose` 阶段用 `--kp-scale 0.5`，看手臂跟不跟、有没有抖；
- 走路先用 `walk 0.1 0 0 1`（0.1 m/s 走 1 秒 = 10 cm）；
- **人站在侧面半步远**，手放在急停上（Ctrl-C 会在 0.15 s 内把上半身交还运控）。

---

## 三、命令清单

```bash
python -m pipeline.reception build            # 重新解算动作库（改 poses.py 后）
python -m pipeline.reception poses            # 列出动作 + 峰值角速度 + 断言结果
python -m pipeline.reception preview          # 渲染每个动作的"最像"一帧 → output/poses/*.png
python -m pipeline.reception check           # 连接 + 体检，不动
python -m pipeline.reception stand            # 起身（--kind squat|lie）
python -m pipeline.reception walk 0.15 0 0 2  # vx vy wz 秒（开环，按速度×时间）
python -m pipeline.reception walk --meters 2  # 走 2 米（有里程计就闭环，负=后退）
python -m pipeline.reception turn --deg 90    # 原地左转 90°（有里程计就闭环）
python -m pipeline.reception pose wave heart  # 连做几个动作（--hold 2 保持）
python -m pipeline.reception follow --cam 0    # 跟着人走（视觉闭环，--dry-run 不发指令）
python -m pipeline.reception verify xx.g1motion  # 上机前验证：限位/角速度/平衡/出图
python -m pipeline.reception.teleop_zmq --record 欢迎_01 --to-console  # L3 化身 + 录制 + 进主控台
python -m pipeline.reception.record --convert xxx_36col.csv --to-console  # 已有录像转动作模组
python -m pipeline.reception serve            # 完整接待（--no-walk 原地；--say 预置台词空跑）
```

所有命令加 `--dry-run` 就不连机器人，只打印将要下发的指令——**改流程先用它验证**。

---

## 四、动作库是怎么做出来的（为什么不会把手甩到背后）

不是手写角度，是三层验证：

1. **写"手该到哪"**：`poses.py` 里每个关键帧只写左右手在骨盆坐标系的位置（米）。
2. **IK 反解**：`kin.solve_pose()` 用 MuJoCo + scipy 解出 17 个上半身关节角，
   限位用 `pipeline/g1_model.py` 的 URDF 实测值（留 3° 余量）。
3. **双重校验**：
   - 几何断言：举手必须 `手.z > 肩.z + 0.25`；比心必须两手间距 < 16 cm；指路必须 `右手.x > 0.40`
   - 渲染图：`preview` 把每个动作"最像"的一帧渲出来，人眼过一遍

当前 15 个动作全部通过：`rest / wave / heart / open_arms / raise_hand / bow / point / handshake / clap / welcome`
+ 进阶 5 个：`fist_bow(抱拳作揖) / victory(比耶) / stretch(伸展) / present(引导) / dance(摇摆舞)`。

---

## 五、语音与意图

```
说话 → Listener（manual 打字 / sapi Windows 离线识别 / whisper 本地模型）
     → match() 关键词打分 → (动作, 回复, 小票标签)
     → TTS（机器人自己的喇叭，失败自动退回电脑 SAPI）+ 动作并行
```

> G1 的麦克风阵列**没有**开放 ASR 接口（SDK 里只注册了 API ID 没实现方法），
> 所以"听"放在电脑侧做。现场最稳的是 `manual`（运维打字/按数字），
> 其次是 `sapi`（需要系统装中文识别器），`whisper` 最准但要 `pip install faster-whisper sounddevice`。

意图表在 `nlu.py: INTENTS`，加一句新话术只要往 `keys` 里加词。

---

## 六、小票

`receipt.py` 四种模式，`config.json` 里改 `printer_mode`：

| 模式 | 说明 |
|---|---|
| `file` | 只写 `output/receipts/*.txt`（默认，没打印机也能验收流程） |
| `windows` | 走 Windows 打印队列（`Out-Printer`），普通票据机即可 |
| `escpos` | 直发 ESC/POS：网口 `tcp:192.168.x.x:9100`，USB 需 `pip install pywin32` |
| `serial` | 串口 ESC/POS，需 `pip install pyserial` |

打印失败不会中断流程，小票一定落盘，可以手动补打。

---

## 七、出问题怎么查

| 现象 | 原因 | 处理 |
|---|---|---|
| `check` 显示"调试模式" | 有人在遥控器按了 L2+R2 | L2+B 阻尼 → L2+A 回主运控；不行就重启（开机默认 ai） |
| `stand` 超时 | 地面软/滑、有人扶、或该用 `--kind lie` | 换硬地面；躺着的用 lie |
| 手臂不动，电机有电流 | 不在 ai 模式，`arm_sdk` 被忽略 | 同上，回 ai 模式 |
| 手臂抖 | `kp_scale` 太大 | `--kp-scale 0.5` |
| 走到一半停 | 检查失败（倾角>25° 或电压<48V） | 换电池；看日志里的具体原因 |
| 说话没声音 | 机器人 TTS 服务未起 | 会自动退回电脑 SAPI，检查电脑音量 |

---

## 八、还差什么（和方案文档对齐）

| 项 | 状态 |
|---|---|
| 站起来 / 走过去 / 打招呼 / 听 / 动作 / 小票 | ✅ 本条链路已通（空跑可验收） |
| 动作库（10 基础 + 5 进阶） | ✅ 15 个，几何+渲染双验证 |
| **跟着人走**（视觉闭环） | ✅ 代码就绪，等实机联调（`follow`） |
| **姿势验证器** | ✅ `verify`：限位/角速度/可播率/平衡/拼图 |
| 语音识别 | ⚠ 依赖电脑侧；`sapi` 需系统中文识别器，`whisper` 需装包 |
| 打印机 | ⚠ 代码就绪，等硬件型号确认 |
| 剪影抓拍 + 打印照片 | ❌ 未做（需要摄像头 + 热敏照片打印） |
| 导航到"任意点位" | ⚠ 现在是按时间开环走固定路线（`walk_route`），没有定位/避障 |
| 整身动作（跳舞/出腿） | ❌ 要上 wbc_fsm / GRIT，见 `SOLUTION.md` |
