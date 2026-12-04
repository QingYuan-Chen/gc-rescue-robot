#ifndef ROBOT_WHEEL_CONFIG_H
#define ROBOT_WHEEL_CONFIG_H

/* 当前时钟树的 APB1/APB2 定时器时钟均为 240 MHz：240 MHz / 12 / 1000 = 20 kHz。 */
#define WHEEL_PWM_PRESCALER 11U
#define WHEEL_PWM_PERIOD 1000U
#define WHEEL_SAMPLE_PERIOD_MS 10U

/* MG370 GMR 500 线编码器在 1:34 减速比下分辨率达 68000 counts/rev，
 * 10 ms 单周期 1 count 仅约 0.088 RPM，采用 10 ms 实时测速并配 τ=10 ms 一阶低通。 */
#define WHEEL_SPEED_SAMPLE_PERIOD_MS 10U
#define WHEEL_SPEED_FILTER_TAU_US 10000.0f

/* MG370 在 ±800‰ 占空比下的实测稳态转速上限，左右轮统一使用，单位 RPM。 */
#define WHEEL_TARGET_MIN_RPM (-235.0f)
#define WHEEL_TARGET_MAX_RPM 235.0f

/* TIM3/TIM5 硬件滤波系数 10（240 MHz 下约 0.33 us），远小于 300 RPM 时 85 kHz 脉冲半周期（5.9 us）。 */
#define WHEEL_ENCODER_FILTER 10U

/* MG370 GMR 编码器四倍频基准：500 ppr × 4 倍频 × 34 减速比 = 68000 counts/输出轴转。 */
#define WHEEL_ENCODER_COUNTS_PER_REV 68000.0f

/* 零速短路制动阶段的静止判据（单位 count）：
 * 68000 counts/rev 下 34 counts 约 0.10 mm（与旧 1980 counts/rev 的 1 count 等效），
 * 100 ms 内累计不超过 68 counts（约 0.20 mm）即判停稳释放，防齿轮背隙导致制动卡滞；
 * 同时设 500 ms 最长制动保护上限，防止编码器异常时长期短路制动。 */
#define WHEEL_BRAKE_QUIET_STEP_COUNTS 34U
#define WHEEL_BRAKE_QUIET_TOTAL_COUNTS 68U
#define WHEEL_BRAKE_MAX_US 500000U

/* 开环与速度环统一占空比上限 ±800‰；MG370 堵转电流 6.2 A 高于驱动板 3.3 A 限流，严禁硬堵。 */
#define WHEEL_COMMAND_MAX_DUTY 800
#define WHEEL_COMMAND_MAX_DURATION_MS 2000U

/* 满足 TB67H450 的待机进入上限 1.5 ms 和退出上限 30 us；由周期任务推进。 */
#define WHEEL_STANDBY_MIN_MS 2U
#define WHEEL_WAKE_MIN_MS 1U

/* 速度环控制与测速步长限幅（微秒），防调度偶发抖动引起积分发散或除零。 */
#define WHEEL_CONTROL_DT_MIN_US 1000U
#define WHEEL_CONTROL_DT_MAX_US 20000U
#define WHEEL_SPEED_DT_MAX_US 100000U

/* TIM6 电机守护超时（毫秒）：超限仅临时切断输出，控制任务恢复即自动重连。 */
#define MOTOR_GUARD_TIMEOUT_MS 100U

#endif
