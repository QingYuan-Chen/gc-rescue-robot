#ifndef ROBOT_MISSION_CONFIG_H
#define ROBOT_MISSION_CONFIG_H

/* M2～M6 共用任务速度、P0 重叠带落点与安全哨兵门限。 */

/* P0 锁点高速直冲速度及允许调试范围（mm/s）。 */
#define MISSION_V_APPROACH_MM_S 500.0f
#define MISSION_V_APPROACH_MIN_MM_S 150.0f
#define MISSION_V_APPROACH_MAX_MM_S 600.0f

/* P0/P1 视场重叠带留量（mm）：M2 实测取 265 mm 抵消高速制动过冲，停稳落点集中在 200～240 mm 目标区。 */
#define MISSION_APPROACH_OVERLAP_X_MM 265.0f
/* 剩余行程不超过该值视为已在重叠带内，不再启动二次直冲。 */
#define MISSION_APPROACH_MIN_DRIVE_MM 30.0f
/* 航向偏角小于该死区时跳过原地转向，直接直冲。 */
#define MISSION_APPROACH_TURN_DEADBAND_DEG 2.0f

/* P0 静止中值锁点帧数、锁点总超时与停稳等待超时（ms）。 */
#define MISSION_APPROACH_LOCK_FRAMES 3U
#define MISSION_APPROACH_LOCK_TIMEOUT_MS 1500U
#define MISSION_APPROACH_WAIT_STOP_TIMEOUT_MS 800U

/* 三道安全哨兵门限（mm / 帧数）：
 * 1) 蓝块走廊：前向 rem + 120 mm、横向半宽 150 mm；
 * 2) 对方基地底边前向距 < 480 mm 或底边贴边立即急停；
 * 3) 剩余 > 320 mm 时跟踪锁点目标，连续 2 帧跳变 > 120 mm 或连续 5 帧丢失立即急停。 */
#define MISSION_APPROACH_CORRIDOR_EXTRA_X_MM 120.0f
#define MISSION_APPROACH_CORRIDOR_HALF_Y_MM 150.0f
#define MISSION_APPROACH_OPP_BASE_MIN_X_MM 480.0f
#define MISSION_APPROACH_SENTINEL_MIN_REM_MM 320.0f
#define MISSION_APPROACH_JUMP_MAX_MM 120.0f
#define MISSION_APPROACH_MAX_MISS_FRAMES 5U
#define MISSION_APPROACH_MAX_JUMP_FRAMES 2U

#endif
