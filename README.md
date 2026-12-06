# 取块机构

Reactor70 通过 CAN1 控制六台 M2006/C610 和两台 J4310。`catch_block` 定义八轴调试参数和应用入口，`catch_block_driver` 执行 CAN 收发、M2006 ADRC 控制和 J4310 俯仰速度规划。

| 组 | 左轴字段 / CAN ID / 默认方向 | 右轴字段 / CAN ID / 默认方向 |
| --- | --- | --- |
| 升降 | `left_lift` / 1 / −1 | `right_lift` / 4 / +1 |
| 开合 | `left_clamp` / 2 / −1 | `right_clamp` / 5 / +1 |
| 输送 | `left_feed` / 3 / −1 | `right_feed` / 6 / +1 |
| 俯仰 | `left_pitch` / 7 / +1 | `right_pitch` / 8 / −1 |

左右以站在机器人后方、朝取块方向时为准。机构正方向为滑车上升、夹爪夹紧、向下输送、长臂向内。J4310 的反馈 ID 为 `0x17` 和 `0x18`。

## M2006 ADRC 参数

在 `CatchBlock::Start()` 中按电机名称和 CAN ID 修改该轴的配置，重新编译、下载后生效。每台电机的参数独立，ADRC 只在启动时配置。升降、开合和输送轴都用 `ConfigADRC().AsPosC()…Apply()`。

左、右升降轴分别用 `left_lift_gravity_a` 和 `right_lift_gravity_a` 配置向上的重力前馈电流，单位为 A。左轴试调值为 `1.8f`。右轴上升和下降的实测平均电流约为 +2.75 A 和 +1.00 A，试用 `1.8f` 后使能时出现抖动，当前回到 `0.0f`。前馈按各轴的 `direction` 换算电机电流符号，与 ADRC 输出合计后受该轴总电流限幅。

## J4310 俯仰速度规划

达妙驱动器在位置速度模式下闭环跟踪目标角。在 `CatchBlock::Start()` 中设置起步斜率、巡航速度和开始减速的剩余角度，初值分别为 `3 rad/s²`、`0.90 rad/s` 和 `0.30 rad`。进入减速区后，速度上限按剩余角度的平方根下降。Watch 中的 `speed_rad_s` 对规划结果封顶。每轴每 10 ms 更新一次，左右 CAN 发送时隙相隔 5 ms。

## Keil Watch

展开 `CatchBlock::debug`。全部电机上电默认失能。

- **全部使能**：将 `disable_all` 写为 `0`，再将它上方的 `enable_all` 写为 `1`。八轴各自按当前目标运行，`enable_all` 随即清零。`disable_all` 为 `1` 时优先保持全部失能。
- **全部失能**：程序保持运行时，将 `disable_all` 写为 `1`，八轴保持失能，单轴使能标志清零，成组使能请求回到 `-1`。将 `disable_all` 写回 `0` 后，需要重新提交使能。J4310 按各自的 CAN 时隙发送失能帧。

- **单轴使能**：各轴的 `motor.enable_flag` 填 `1` 使能、`0` 失能。
- **方向**：各轴的 `motor.direction` 填 `+1` 或 `-1`。该符号作用于目标值和位置或转速反馈。
- **M2006 升降**：写 `position` 设置上电零点起算的绝对目标，读 `position_code` 查看实测位置。单位是转子编码值，每圈 8192 code。
- **M2006 开合**：直接把有符号的步进填入 `position`。例如填 `256` 夹紧一步，填 `-256` 张开一步。固件从该轴实测位置计算目标并将 `position` 清零，位置环继续跟踪刚提交的目标。`position_code` 用于观察反馈，Keil 的十六进制显示不影响十进制输入。
- **M2006 输送**：写 `left_feed.position` 或 `right_feed.position`，从对应轴的实测位置走一次相对步进，单位为转子 code，符号按机构方向。固件收到后清零。读 `position_code` 和 `speed_rpm` 查看实测位置和转速。
- **M2006 电流**：`current_a` 来自 C610 电调反馈，保留反馈字的符号。
- **J4310**：写 `pos_vel.target_rad` 和 `pos_vel.speed_rad_s` 设置目标角和速度上限，读 `rad` 查看实测俯仰角。J4310 的位置速度帧无电流指令，普通 CAN 反馈也无电流字段。

### 左右开合轴调零

程序运行时，在 Keil Watch 将 `CatchBlock::debug.send_to_both.clamp.set_zero` 写为 `1`。标志初始为 `0`，固件接收请求后自动清回 `0`，并清除两侧待执行的开合步进。已使能且在线的开合轴各自从当前位置向全开端回零，失能的轴等到使能且在线后再回零。两侧到达各自的全开原点后，分别查看 `left_clamp.position_code` 和 `right_clamp.position_code` 确认读数接近零。

### 左右开合轴自动夹紧

1. 在 Keil Watch 中给 `CatchBlock::debug.enable_both.clamp` 写 `1`，等两轴归零，再把物块放在取块位置。
2. 给 `CatchBlock::debug.send_to_both.clamp.grip` 写 `1`，固件接收后自动清零。已使能且归零的轴各自闭合，连续 10 拍（约 50 ms）满足 `|z3| > 4500 rad/s²` 后，按 2.5 A 保夹。可观察两侧 `current_a` 以及 `left_grip.z3_rad_s2`、`right_grip.z3_rad_s2`。
3. 停止输出用原有的 `enable_both.clamp = 0`，张开用原有的 `set_zero = 1`。

单侧自动闭合上限为 110 mm（366410 转子 code），由各轴全开零点起算。到达上限时，该侧结束探测或保夹。夹紧阈值和保夹电流为 `catch_block.cpp` 中的实机试调值，保夹电流受开合轴 3 A 限幅。

### 标定 J4310 零点

支撑好机构并让对应俯仰轴失能，保持程序运行。把输出轴摆到机械基准，确认 `rad` 随轴转动更新，再将 `left_pitch.set_zero` 或 `right_pitch.set_zero` 写为 `1`。固件收到后清除请求，驱动器反馈失能且 CAN 邮箱可用时发送一次设零帧，并等待至少 30 ms 再给该轴发指令。标志清零表示请求已处理，设零结果看同一位置的 `rad` 是否接近零。

设零后目标角按新的零点解释。确认读数后，如需使能时回到该基准，将对应轴的 `pos_vel.target_rad` 设为 `0`，需要作为上电默认值时在 `catch_block.cpp` 的调试变量初始化处修改。设零入口只调用 `SetZeroPosi()`，掉电后读数需实机确认。

### 同时给左右两轴设置目标

展开 `CatchBlock::debug.send_to_both`，改写该组的位置或速度字段即可下发。输送组的 `position` 是单次步进，固件收到后清零，可以再次写入相同的步进。其余位置和速度组字段保留最后填写的数值，数值变化时才更新两侧目标。

| 双轴组 | 目标字段 |
| --- | --- |
| 左右升降 | `send_to_both.lift.position`，单位转子 code，绝对位置 |
| 左右开合 | `send_to_both.clamp.position`，单位转子 code，带符号的相对步进 |
| 左右输送 | `send_to_both.feed.position`，单位转子 code，带符号的相对步进 |
| 左右俯仰 | `send_to_both.pitch.pos_vel.target_rad` 和 `pos_vel.speed_rad_s` |

俯仰组的角度和速度分别下发。只改 `target_rad` 时使用各轴已有的速度上限。需要同时设置速度时，可以先填 `speed_rad_s` 再填角度。

例如，写 `send_to_both.clamp.position = 256`，已使能的左右轴分别从各自的实测位置夹紧一步。如果还要再夹紧 `256`，先写 `0`，再写 `256`。开合步进填 `0` 不会发起移动。双轴使能通过下方的 `enable_both` 提交。升降试动前先对齐机械基准并支撑机构。

### 同时使能或失能

在 `CatchBlock::debug.enable_both` 下选择 `lift`、`clamp`、`feed` 或 `pitch`。写 `1` 使能两轴，写 `0` 失能两轴。执行后该指令回到 `-1`，实际请求状态可在两台各自的 `motor.enable_flag` 查看。逐轴调试仍直接写该轴的 `motor.enable_flag`。

### 动作组 1

左右升降轴在最低点上电，俯仰轴使用已标定的零点。程序运行时，在 Keil Watch 将 `CatchBlock::debug.command` 从 `0` 改为 `1`，动作组执行一次，`command` 保持为 `1`。完成后先改回 `0`，再写 `1` 可重跑。

框架的 `StateCore` 任务通过 `Action_of_Dege()` 调用动作组。动作组顺序执行，等待期间 `App` 继续更新俯仰，`Control` 继续更新 M2006 闭环。

动作组写入 `enable_all = 1`，等 2 秒后写入 `send_to_both.clamp.grip = 1`，再等 1 秒写入 `send_to_both.lift.position = 490000`。下发抬升目标后等 2 秒，将升降目标写为 `0`，再等 2 秒触发 `send_to_both.clamp.set_zero`，让开合轴回到原点。调试时可用 `disable_all = 1` 总失能。

### 动作组 2

在 Keil Watch 将 `CatchBlock::debug.command` 从 `0` 改为 `2` 触发一次。重跑时先写回 `0`，再写 `2`。

动作组先将两侧俯仰的 `target_rad` 设为 `0.65 rad`，再写 `enable_all = 1`，立即延时 1.5 秒。随后写 `send_to_both.clamp.grip = 1` 并延时 2 秒，再写 `send_to_both.feed.position = 500000`，下发左右输送轴的相对步进后结束。运行期间可用 `disable_all = 1` 总失能。

### 动作组 3

在 Keil Watch 将 `CatchBlock::debug.command` 从 `0` 改为 `3` 触发一次。使能前将左右俯仰轴的 `target_rad` 都设为 `0.5 rad`。使能后等 1.5 秒，写入 `send_to_both.clamp.position = 70000`，让左右开合轴各走一次相对闭合步进，单位为转子 code。再等 2 秒写入 `send_to_both.feed.position = 500000` 后结束。开合轴处于自动保夹时，驱动优先执行保夹。

后续新增控制逻辑前，先说明逻辑内容和用途，征得许可后再实现。
