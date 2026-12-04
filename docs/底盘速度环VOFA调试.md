# 底盘速度环与 VOFA+ 调试

本版本提供左右轮独立位置式 PI，控制周期 10 ms，测速采用 10 ms 实时采样，按实测微秒间隔计算；电机采用 MG370（1:34，GMR 500 线编码器），M2 左、M1 右。调试串口 USART1（PA9 TX / PA10 RX）使用 P3 第 2 脚 TX、第 3 脚 RX、第 4 脚 GND（第 5 脚为 +5 V），115200 8N1、FireWater。舵机由 `App/bsp/servo.{c,h}` 通过 TIM7 时分复用 50 Hz 输出：PE9 云台（1000 μs 俯瞰夹取 / 1300 μs 搜集物料）、PE11 夹爪（1750 μs 打开 / 2300 μs 闭合）。编码器基准为 68000 counts/输出轴转，轮径为 65 mm（轮周长约 204.2 mm，1 count 约 0.003 mm）。

每次控制周期按 `本次 10 ms 增量 × 60 / (68000 × 实测间隔秒)` 计算原始 RPM（1 count 约 0.088 RPM），再对左右轮分别应用一阶低通：`反馈 += α × (本次 RPM - 反馈)`，其中 `α = 单步间隔 / (10 ms + 单步间隔)`。时间常数为 10 ms，正常 10 ms 步长下 α 为 0.5；上电初值为 0，停车和重新启动期间持续更新。速度环及 VOFA+ 使用滤波后的反馈，原始编码器增量和累计值保持原始计数。若后续改动窗口宽度或滤波常数，需复核速度环响应。

## 初次配置

1. 使用 VOFA+ 串口数据源连接 USART1（P3），选择 FireWater。命令使用 Str 模式并以换行结束。
2. 左右轮 PI 参数固定在 `App/control/wheel_speed.h`：Kp 12、Ki 20、PWM 限幅 800‰、斜坡 250 RPM/s。不再提供在线修改接口，调整参数需改源码后重新编译。
3. 波形初始关闭，发送 `vofa on left` 开启左轮视图；`vofa on right` 或 `vofa on both` 切换视图。`vofa period 20`、`50`、`100` 设置上报周期。

| 按钮 | 命令 |
| --- | --- |
| 左轮目标 | `speed target left <RPM>` |
| 右轮目标 | `speed target right <RPM>` |
| 双轮目标 | `speed target <左RPM> <右RPM>` |
| 停车 | `speed stop` |
| 状态 | `speed get` |
| 波形开关 | `vofa on left` / `vofa on right` / `vofa on both` / `vofa off` |

滑块可直接使用未绑定命令的默认格式：把滑块名称设为 `speed target left` 或 `speed target right`，VOFA+ 会发送 `speed target left:20`，固件会先把冒号转换成空格再解析。滑块范围和步长按调试需要设置，目标范围为 −235～235 RPM。

## 运行与状态

发送 `speed target left 10` 或拖动 `speed target left` 滑块到 10，目标在下一个控制周期生效并直接运行。目标持续保持，串口断开后仍按最后的目标运行；发送 `speed stop` 或 `motor stop` 立即停车并清目标，也可将目标设为零按斜坡减速后停车。偶发周期抖动仅限幅步长并计数告警，100 ms 电机守护超限后下一控制拍自动自恢复，不再永久锁死输出。开环运动完成或停车后可切入速度控制。

`speed get` 回读目标、参考、速度、误差、P/I、未限幅输出、实际 PWM、饱和标志、停止原因、周期、波形丢弃数及抖动/守护恢复计数（`timing_warns`、`guard_trips`、`motor_err`）。速度控制期间拒绝开环运动命令；停车后可使用原有 `motor` 开环命令。

## 波形通道

单轮 9 通道：时间 ms、有效目标 RPM、滤波反馈 RPM、误差 RPM、实际 PWM ‰、Kp、Ki、Kd=0、原始编码器增量。原始增量为最近一个约 10 ms 控制周期的计数，反馈 RPM 由该 10 ms 增量实时计算并经 τ=10 ms 一阶低通滤波。

双轮 9 通道：时间 ms、左目标 RPM、左反馈 RPM、左 PWM ‰、右目标 RPM、右反馈 RPM、右 PWM ‰、实际控制周期 ms、故障码。VOFA+ 可按此顺序重命名通道；10 ms 周期内 1 count 约对应 0.088 RPM。波形上报周期与测速更新周期独立。

## 状态与验证

2026-12-04 切换 MG370（GMR 500 线、1:34）后，在 `firmware_fork` 中完成速度环整定（Kp 12、Ki 20、限幅 −800～800‰、斜坡 250 RPM/s、极限 ±235 RPM、10 ms 实时测速 + τ=10 ms 低通）并合入主工程。零速短路制动静止判据按 68000 counts/rev 缩放为单拍 ≤34 counts、100 ms 累计 ≤68 counts（最长 500 ms 保护释放），并新增 `wheel_io_brake_stop()` 支持双轮同步主动电制动；复位时保持双轮关闭。历史验收记录见[实车验收记录](validation/2026-11-19-chassis-field-acceptance.md)。
