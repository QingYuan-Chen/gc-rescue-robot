#ifndef ROBOT_MOTION_HISTORY_H
#define ROBOT_MOTION_HISTORY_H

#include "perception/vision_obs.h"
#include "runtime/chassis.h"
#include "runtime/heading.h"
#include "runtime/wheel_io.h"

#include <stdbool.h>
#include <stdint.h>

/* 100 Hz 采样下的 500 ms 相对运动环缓冲，仅用于视觉帧延迟补偿与匀速门控。 */
#define MOTION_HISTORY_CAPACITY 50U
#define MOTION_HISTORY_MAX_AGE_MS 500U

typedef struct
{
    uint32_t sample_count;
    uint32_t last_sample_ms;
    float v_meas_mm_s;
    float omega_meas_dps;
    bool cruise_steady;
    bool stall_detected;
    uint32_t stall_duration_ms;
    bool base_yaw_valid;
    float base_yaw_rad;
    float base_yaw_last_corr_deg;
    uint32_t base_yaw_updated_ms;
} motion_history_status_t;

void motion_history_init(void);
void motion_history_step(uint32_t hal_ms, const wheel_io_status_t *wheel,
                         const heading_status_t *heading, const chassis_status_t *chassis);

/* 按实际 target_count 动态估算串口线上延迟并反推采图时刻（ms）。 */
uint32_t motion_history_estimate_capture_ms(uint32_t now_ms, const vision_snapshot_t *snap);

/* 将 capture_ms 时刻车体坐标 (x_cap, y_cap) 补偿至 now_ms 时刻车体系。 */
bool motion_history_compensate_point(uint32_t capture_ms, uint32_t now_ms,
                                     float x_cap_mm, float y_cap_mm,
                                     float *out_x_now_mm, float *out_y_now_mm);

/* 仅做转角补偿：用于旋转扫描早停时把采图方位角折算到当前车头。 */
bool motion_history_compensate_bearing(uint32_t capture_ms, uint32_t now_ms,
                                       float bearing_cap_deg, float *out_bearing_now_deg);

bool motion_history_is_cruise_steady(void);
/* 查询当前行进堵转标志（仅在 STRAIGHT/VW 且 |v_cmd|>60 mm/s 持续受阻 >=350 ms 置位）。 */
bool motion_history_is_stalled(void);
/* 查询 capture_ms 曝光时刻（而非当前时刻）底盘是否处于静止或匀速稳态，供反俯仰门控使用。 */
bool motion_history_was_steady_at(uint32_t capture_ms);
/* 读取 100 Hz 积分维护的短时局部里程位姿（仅用于短时失败点坐标换算，不建全局地图）。 */
bool motion_history_get_local_pose(float *out_x_mm, float *out_y_mm, float *out_yaw_rad);
void motion_history_set_base_yaw_anchor(float yaw_rad, uint32_t now_ms);
bool motion_history_get_base_yaw_anchor(float *out_yaw_rad, float *out_last_corr_deg,
                                        uint32_t *out_updated_ms);
void motion_history_clear_base_yaw_anchor(void);
void motion_history_get_status(motion_history_status_t *out);

#endif
