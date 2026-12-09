#ifndef ROBOT_CHASSIS_H
#define ROBOT_CHASSIS_H

#include "control/heading_control.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    CHASSIS_IDLE = 0,
    CHASSIS_VW,
    CHASSIS_TURN,
    CHASSIS_STRAIGHT,
    CHASSIS_PUSH
} chassis_mode_t;

/* 底盘单次运动结束原因（供任务层解码，替代魔法数字）。 */
typedef enum
{
    CHASSIS_STOP_NONE = 0U,
    CHASSIS_STOP_DONE = 1U,    /* 到距 / 到角 / 到期正常完成 */
    CHASSIS_STOP_TIMEOUT = 2U, /* 转向或保护超时 */
    CHASSIS_STOP_FAULT = 3U,   /* IMU/驱动/底盘故障 */
    CHASSIS_STOP_ABORTED = 4U  /* 显式 stop / brake_stop 中止 */
} chassis_stop_reason_t;

typedef heading_control_config_t chassis_turn_config_t;
typedef heading_control_config_t chassis_hold_config_t;

typedef struct
{
    chassis_mode_t mode;
    float v_mm_s;
    float omega_deg_s;
    float left_rpm;
    float right_rpm;
    float target_yaw_deg;
    float yaw_deg;
    float yaw_error_deg;
    float yaw_rate_dps;
    float i_dps;
    float distance_mm;
    float distance_target_mm;
    uint32_t remaining_ms;
    bool saturated;
    bool imu_valid;
    bool settled;
    uint8_t stop_reason;
} chassis_status_t;

typedef struct
{
    bool valid;
    bool brake_triggered;
    bool settled;
    float cmd_v_mm_s;
    float target_trigger_mm;
    float trigger_actual_mm;
    float slide_mm;
    float total_mm;
} chassis_push_metrics_t;

void chassis_init(void);
bool chassis_start_vw(float v_mm_s, float omega_deg_s, uint32_t duration_ms);
bool chassis_start_turn(float relative_deg);
bool chassis_start_straight(float v_mm_s, uint32_t duration_ms, float distance_mm);
/* 满速保向冲推：允许从 IDLE 或 STRAIGHT 无缝切入，不提前缓减速，
 * 到达 trigger_distance_mm 瞬间在 100 Hz 周期内直调 wheel_io_brake_stop()。 */
bool chassis_start_push(float v_mm_s, uint32_t duration_ms, float trigger_distance_mm);
void chassis_stop(void);
/* 安全哨兵或任务急停：调用双高主动短路电制动停稳，避免高速双低滑行。 */
void chassis_brake_stop(void);
void chassis_step(uint32_t now_ms);
void chassis_get_status(chassis_status_t *status);
void chassis_get_push_metrics(chassis_push_metrics_t *out);

bool chassis_set_turn_config(const chassis_turn_config_t *config);
bool chassis_set_hold_config(const chassis_hold_config_t *config);
void chassis_get_turn_config(chassis_turn_config_t *config);
void chassis_get_hold_config(chassis_hold_config_t *config);

#endif
