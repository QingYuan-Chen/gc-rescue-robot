#ifndef ROBOT_CHASSIS_CONFIG_H
#define ROBOT_CHASSIS_CONFIG_H

/* 多个模块共用的底盘几何与命令范围。 */
#define CHASSIS_WHEEL_DIAMETER_MM 65.0f
#define CHASSIS_TRACK_WIDTH_MM 220.0f
#define CHASSIS_COMMAND_MIN_MS 10U
#define CHASSIS_COMMAND_MAX_MS 3000U

/* 原地转向环默认整定参数（VOFA 在线修改仅存 RAM，复位恢复此处初值）。
 * 转向环关闭积分，靠制动曲线避免超调；BRAKE 必须不大于 ACCEL，0 表示退回线性 P。 */
#define CHASSIS_TURN_KP 2.0f
#define CHASSIS_TURN_KD 0.0f
#define CHASSIS_TURN_BRAKE_DPS2 100.0f
#define CHASSIS_TURN_FILTER_MS 20.0f
#define CHASSIS_TURN_WMAX_DPS 90.0f
#define CHASSIS_TURN_ACCEL_DPS2 180.0f
#define CHASSIS_TURN_TOL_DEG 2.0f
#define CHASSIS_TURN_RATE_TOL_DPS 5.0f
#define CHASSIS_TURN_SETTLE_MS 100U
#define CHASSIS_TURN_TIMEOUT_MS 5000U

/* 直行保向环默认整定参数（VOFA 在线修改仅存 RAM，复位恢复此处初值）。
 * 用弱积分消除两轮速度差带来的稳态偏角；D 项与制动曲线保留接口，当前均为 0。 */
#define CHASSIS_HOLD_KP 1.0f
#define CHASSIS_HOLD_KD 0.0f
#define CHASSIS_HOLD_KI 0.1f
#define CHASSIS_HOLD_FILTER_MS 20.0f
#define CHASSIS_HOLD_WMAX_DPS 30.0f
#define CHASSIS_HOLD_ACCEL_DPS2 120.0f
#define CHASSIS_HOLD_BRAKE_DPS2 0.0f
#define CHASSIS_HOLD_TOL_DEG 3.0f
#define CHASSIS_HOLD_RATE_TOL_DPS 10.0f
#define CHASSIS_HOLD_IZONE_DEG 5.0f
#define CHASSIS_HOLD_ILIMIT_DPS 5.0f
#define CHASSIS_HOLD_SETTLE_MS 100U
/* 直行保向积分冻结条件：起步延时内或线速度低于阈值时不积分。 */
#define CHASSIS_HOLD_I_MIN_V_MM_S 30.0f
#define CHASSIS_HOLD_I_DELAY_MS 300U

/* IMU 航向容错门限：单帧超限按毛刺过滤；超过 STALE 降级保持，超过 TIMEOUT 判失联。 */
#define CHASSIS_IMU_STALE_MS 50U
#define CHASSIS_IMU_TIMEOUT_MS 250U
#define CHASSIS_IMU_MAX_DELTA_RAD 0.5f

#endif
