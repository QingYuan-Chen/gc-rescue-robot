# 工创赛智能救援机器人

STM32H750 与 MaixCAM Pro 救援机器人。当前驱动板采用 TB67H450，配 MG370 直流减速电机（1:34，GMR 500 线编码器，四倍频 68000 counts/输出轴转），左轮 M2、右轮 M1，编码器增量和累计以车体前进为正。

## 当前能力

- 上电保持电机关闭；USART1（PA9/PA10，P3）提供限时开环命令及 VOFA FireWater 观测。
- 命令占空比范围 ±800‰，单次 10～2000 ms；支持显式停车、到期停机与高可用自恢复保护（周期抖动限幅告警、100 ms 电机守护临时断电自恢复、串口与 IMU 断链自动重试，无应用层永久锁死）。
- 左编码器 TIM5，右编码器 TIM3；10 ms 双轮速度 PI（10 ms 实时测速，一阶低通 τ=10 ms，Kp 12、Ki 20），目标范围 ±235 RPM、PWM 限幅 ±800‰、斜坡 250 RPM/s，支持双轮同步短路电制动 `wheel_io_brake_stop()`；参数固定在源码中，不提供在线整定。
- 差速层：`chassis vw`（上限 800 mm/s、180°/s）、原地定角转向 `chassis turn`、锁定航向直行 `chassis straight`（含到期/到距保向平滑减速 500 mm/s²、低速防单轮过零与双轮同步电制动停稳）；轮径 65 mm、轮距 156 mm，支持 `turn get` / `hold get` 回读参数。
- HWT101 陀螺仪使用 USART3 PD8/PD9 接收（230400 8N1，200 Hz 档实测 250 Hz 零误码），提供连续航向和角速度；USART1 `imu get` 可查看原始数据和 `heading` 状态。
- 云台与夹爪舵机驱动（`App/bsp/servo.{c,h}`）：TIM7 时分复用输出 50 Hz 双路舵机脉冲；云台 PE9（Servo1）支持俯瞰夹取（1000 μs）/ 搜集物料（1300 μs），夹爪 PE11（Servo2）支持打开（1750 μs）/ 闭合（2300 μs）；复位保持低电平，标定阶段支持通过 PC2（SW4，消抖 25 ms，`App/bsp/gimbal_key.{c,h}` 与 `App/runtime/gimbal_switch.{c,h}`）在俯瞰（1000 μs）与搜集（1300 μs）间切换云台俯仰，USART1 `servo get` 可查询状态。
- 视觉串口通信与 MCU 侧地面解算：UART5（PB13 TX / PB12 RX，CN4，115200 8N1）对接 MaixCAM Pro（Stage 6 YOLO11n 七类模型，v1 二进制协议），已实机打通；MCU 侧 [vision_geo.c](firmware/stm32/App/perception/vision_geo.c) 已固化 `640×480` 内参及双档地面单应矩阵 `H_P0 (1300 μs，LOOCV 二维 RMS 3.20 mm)` / `H_P1 (1000 μs，LOOCV 二维 RMS 1.88 mm)`，按本地云台档位自动切换矩阵，对检测框底边中点执行 6 步迭代去畸变并输出车体系 `(x_mm, y_mm)` 与方位角；USART1 `vision get / stat / cfg` 可查看解算坐标与链路统计，协议详见[视觉串口通信协议](docs/MaixCAM与STM32串口通信协议.md)。
- OLED 模式与目标坐标显示（`App/bsp/soft_i2c.{c,h}`、`App/bsp/ssd1306.{c,h}`、`App/runtime/mode_ui.{c,h}`）：软件模拟 I²C（PE0 SCL / PE1 SDA，接 CN5）驱动 128×64 SSD1306 OLED（自动探测 `0x3C` / `0x3D`，完整 5×7 ASCII 四行差量刷新），同屏显示队伍模式、云台档位、主目标类别/有效性、MCU 解算车体系坐标 `X/Y (mm)` 及参考像素/方位角；PC1（SW1）消抖 25 ms 在 `BLUE` 与 `RED` 间切换，断屏按 250 ms 自动重连；USART1 `mode get` 可查询状态。

接线、调试命令与测试记录见 [M1/M2 联调记录](docs/validation/2026-11-10-m1-m2-uart8.md)、[电机接口说明](docs/基础电机与编码器接口.md)、[速度环 VOFA+ 调试](docs/底盘速度环VOFA调试.md)、[差速与转向环调试](docs/底盘差速与转向环调试.md)、[陀螺仪接入说明](docs/JY901P陀螺仪接入.md)和[实车验收记录](docs/validation/2026-11-19-chassis-field-acceptance.md)。

后续实施顺序、接口与验收条件见[转向环与识别夹取实施规划](docs/转向环与识别夹取实施规划.md)。

## 构建与测试

在 `firmware/stm32/` 下运行 `cmake --build --preset stm32-debug` 或 `stm32-release`。历史按键测试说明见[测试记录](docs/validation/2026-11-11-gripper-key-test.md)。

`rescue.ioc` 已同步资源分配；完整 CubeMX 重生成和故障关闭瞬态仍待验证。底盘、航向与夹爪的实车验收结果见[验收记录](docs/validation/2026-11-19-chassis-field-acceptance.md)，以功能验收结项，不做量化精度补测，下一阶段推进 P3 视觉处理。历史资料保存在 `docs/validation/` 和 Git 历史中。
