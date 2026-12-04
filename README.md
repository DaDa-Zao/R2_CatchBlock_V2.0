# 取块机构

Reactor70 通过 CAN1 控制六台 M2006/C610 和两台 J4310。`catch_block` 定义八轴调试参数和应用入口，`catch_block_driver` 执行 CAN 收发和 ADRC 控制。

| 组 | 左轴字段 / CAN ID / 默认方向 | 右轴字段 / CAN ID / 默认方向 |
| --- | --- | --- |
| 升降 | `left_lift` / 1 / −1 | `right_lift` / 4 / +1 |
| 开合 | `left_clamp` / 2 / −1 | `right_clamp` / 5 / +1 |
| 输送 | `left_feed` / 3 / −1 | `right_feed` / 6 / +1 |
| 俯仰 | `left_pitch` / 7 / +1 | `right_pitch` / 8 / −1 |

左右以站在机器人后方、朝取块方向时为准。机构正方向为滑车上升、夹爪夹紧、向下输送、长臂向内。J4310 的反馈 ID 为 `0x17` 和 `0x18`。

## ADRC 参数

在 `CatchBlock::Start()` 中按电机名称和 CAN ID 修改该轴的配置，重新编译、下载后生效。每台电机的参数独立，ADRC 只在启动时配置。输送轴用 `ConfigADRC().AsSpeedC()…Apply()`，升降和开合用 `AsPosC()`。

## Keil Watch

展开 `CatchBlock::debug`。全部电机上电默认失能。

- **全部失能**：程序保持运行时，将 `disable_all` 写为 `1`，八轴保持失能，单轴使能标志清零，成组使能请求回到 `-1`。将 `disable_all` 写回 `0` 后，需要重新提交使能。J4310 按各自的 CAN 时隙发送失能帧。

- **单轴使能**：各轴的 `motor.enable_flag` 填 `1` 使能、`0` 失能。
- **方向**：各轴的 `motor.direction` 填 `+1` 或 `-1`。该符号作用于目标值和位置或转速反馈。
- **M2006 升降**：写 `position` 设置上电零点起算的绝对目标，读 `position_code` 查看实测位置。单位是转子编码值，每圈 8192 code。
- **M2006 开合**：直接把有符号的步进填入 `position`。例如填 `256` 夹紧一步，填 `-256` 张开一步。固件从该轴实测位置计算目标并将 `position` 清零，位置环继续跟踪刚提交的目标。`position_code` 用于观察反馈，Keil 的十六进制显示不影响十进制输入。
- **M2006 输送**：写 `left_feed.target_rpm` 和 `right_feed.target_rpm` 设置转子目标转速，读各轴的 `speed_rpm` 查看实测转速。两者单位均为减速前的 rpm，符号按机构方向。默认轨迹转速和 `SetSpd()` 的目标上限均为 10000 rpm。
- **M2006 电流**：`current_a` 来自 C610 电调反馈，保留反馈字的符号。
- **J4310**：写 `pos_vel.target_rad` 和 `pos_vel.speed_rad_s` 设置目标角和速度上限，读 `rad` 查看实测俯仰角。J4310 的位置速度帧无电流指令，普通 CAN 反馈也无电流字段。

### 标定 J4310 零点

支撑好机构并让对应俯仰轴失能，保持程序运行。把输出轴摆到机械基准，确认 `rad` 随轴转动更新，再将 `left_pitch.set_zero` 或 `right_pitch.set_zero` 写为 `1`。固件收到后清除请求，驱动器反馈失能且 CAN 邮箱可用时发送一次设零帧，并等待至少 30 ms 再给该轴发指令。标志清零表示请求已处理，设零结果看同一位置的 `rad` 是否接近零。

设零后目标角按新的零点解释。确认读数后，如需使能时回到该基准，将对应轴的 `pos_vel.target_rad` 设为 `0`，需要作为上电默认值时在 `catch_block.cpp` 的调试变量初始化处修改。设零入口只调用 `SetZeroPosi()`，掉电后读数需实机确认。

### 同时给左右两轴设置目标

展开 `CatchBlock::debug.send_to_both`。先填该组的目标字段，最后将同组的 `submit` 写成 `1`。固件一次更新左右两个目标，然后将 `submit` 清零。

| 双轴组 | 目标字段 |
| --- | --- |
| 左右升降 | `send_to_both.lift.position`，单位转子 code，绝对位置 |
| 左右开合 | `send_to_both.clamp.position`，单位转子 code，带符号的相对步进 |
| 左右输送 | `send_to_both.feed.target_rpm`，单位转子 rpm |
| 左右俯仰 | `send_to_both.pitch.pos_vel.target_rad` 和 `pos_vel.speed_rad_s` |

例如，写 `send_to_both.clamp.position = 256`，再写 `send_to_both.clamp.submit = 1`，已使能的左右轴分别从各自的实测位置夹紧一步。再次提交同一目标只需重新写 `submit = 1`。双轴使能通过下方的 `enable_both` 提交。升降试动前先对齐机械基准并支撑机构。

### 同时使能或失能

在 `CatchBlock::debug.enable_both` 下选择 `lift`、`clamp`、`feed` 或 `pitch`。写 `1` 使能两轴，写 `0` 失能两轴。执行后该指令回到 `-1`，实际请求状态可在两台各自的 `motor.enable_flag` 查看。逐轴调试仍直接写该轴的 `motor.enable_flag`。

左右俯仰收到同一次目标提交，CAN 帧按时隙相隔 5 ms。升降、开合和俯仰的内部轨迹规划速度上限初值为 1000 rpm。默认观测器带宽为 42 Hz，控制器带宽为 9.6 Hz。

J4310 每轴以 10 ms 更新 ESO。当前库使用显式欧拉法，42 Hz 下离散观测器不稳定，实机调试时保持俯仰失能。

后续新增控制逻辑前，先说明逻辑内容和用途，征得许可后再实现。
