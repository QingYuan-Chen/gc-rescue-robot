#ifndef ROBOT_CHASSIS_CONFIG_H
#define ROBOT_CHASSIS_CONFIG_H

/* 多个模块共用的底盘几何与命令范围（MG370 实车标定基线：编码器+IMU 联合实测有效轮距 178.3 mm）。 */
#define CHASSIS_WHEEL_DIAMETER_MM 66.3f
#define CHASSIS_TRACK_WIDTH_MM 178.3f
#define CHASSIS_COMMAND_MIN_MS 10U
#define CHASSIS_COMMAND_MAX_MS 5000U
#define CHASSIS_MAX_LINEAR_SPEED_MM_S 800.0f
#define CHASSIS_MAX_VW_OMEGA_DPS 180.0f
/* 带里程或定时直行收尾的平滑减速度（mm/s²），低于速度环斜坡 250 RPM/s 对应的 851 mm/s² 防打滑。 */
#define CHASSIS_STRAIGHT_DECEL_MM_S2 260.0f
/* 直行保向减速收尾切入双轮同步电制动的低速门限（mm/s）与最长减速超时（ms）。 */
#define CHASSIS_STRAIGHT_STOP_V_MM_S 20.0f
#define CHASSIS_STRAIGHT_STOP_TIMEOUT_MS 2000U
/* 满速冲推命令安全上限：必须指定有限触发里程，严禁无里程限制狂奔。 */
#define CHASSIS_PUSH_MAX_SPEED_MM_S 600.0f
#define CHASSIS_PUSH_MAX_DISTANCE_MM 1500.0f

/* 原地转向环默认整定参数（按 B: 230→156 mm 等效放大 1.474×，wmax 贴紧 200°/s 校验上限）。
 * 转向环关闭积分，靠制动曲线避免超调；BRAKE 必须不大于 ACCEL，0 表示退回线性 P。 */
#define CHASSIS_TURN_KP 5.51f
#define CHASSIS_TURN_KD 0.0f
#define CHASSIS_TURN_BRAKE_DPS2 265.0f
#define CHASSIS_TURN_FILTER_MS 10.0f
#define CHASSIS_TURN_WMAX_DPS 200.0f
#define CHASSIS_TURN_ACCEL_DPS2 470.0f
#define CHASSIS_TURN_TOL_DEG 1.5f
#define CHASSIS_TURN_RATE_TOL_DPS 5.0f
#define CHASSIS_TURN_SETTLE_MS 100U
#define CHASSIS_TURN_TIMEOUT_MS 5000U

/* 直行保向环默认整定参数（按 B: 230→156 mm 等效放大 1.474×，VOFA 在线修改仅存 RAM）。
 * 用弱积分消除两轮速度差带来的稳态偏角；D 项与制动曲线保留接口，当前均为 0。 */
#define CHASSIS_HOLD_KP 2.65f
#define CHASSIS_HOLD_KD 0.0f
#define CHASSIS_HOLD_KI 0.80f
#define CHASSIS_HOLD_FILTER_MS 10.0f
#define CHASSIS_HOLD_WMAX_DPS 65.0f
#define CHASSIS_HOLD_ACCEL_DPS2 300.0f
#define CHASSIS_HOLD_BRAKE_DPS2 0.0f
#define CHASSIS_HOLD_TOL_DEG 3.0f
#define CHASSIS_HOLD_RATE_TOL_DPS 10.0f
#define CHASSIS_HOLD_IZONE_DEG 5.0f
#define CHASSIS_HOLD_ILIMIT_DPS 7.5f
#define CHASSIS_HOLD_SETTLE_MS 100U
/* 直行保向积分冻结条件：起步延时内或线速度低于阈值时不积分。 */
#define CHASSIS_HOLD_I_MIN_V_MM_S 30.0f
#define CHASSIS_HOLD_I_DELAY_MS 300U

/* IMU 航向容错门限：单帧超限按毛刺过滤；超过 STALE 降级保持，超过 TIMEOUT 判失联。 */
#define CHASSIS_IMU_STALE_MS 50U
#define CHASSIS_IMU_TIMEOUT_MS 250U
#define CHASSIS_IMU_MAX_DELTA_RAD 0.5f

#endif
