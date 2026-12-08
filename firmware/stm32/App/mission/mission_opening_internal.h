#ifndef ROBOT_MISSION_OPENING_INTERNAL_H
#define ROBOT_MISSION_OPENING_INTERNAL_H

/* 包内私有头文件：仅限 App/mission/mission_opening*.c 包含，严禁外部模块引用。 */

#include "bsp/servo.h"
#include "config/chassis_config.h"
#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "config/vision_config.h"
#include "mission/mission_common.h"
#include "mission/mission_opening.h"
#include "mission/mission_select.h"
#include "perception/vision_geo.h"
#include "perception/vision_obs.h"
#include "runtime/chassis.h"
#include "runtime/heading.h"
#include "runtime/motion_history.h"
#include "runtime/wheel_io.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    mission_opening_config_t cfg;
    mission_opening_status_t status;
    uint32_t start_ms;
    uint32_t bump_clear_ms;
    mission_frame_tracker_t frame;
    mission_wheel_wait_t wheel_wait;
    uint32_t last_vw_ms;
    bool starting;
    bool abort_requested;

    uint8_t confirm_hits;
    uint8_t confirm_misses;
    bool confirm_after_align;
    bool scan_spinning;
    uint32_t scan_spin_start_ms;
    float scan_start_yaw_rad;
    uint8_t scan_align_cycles;
    uint8_t scan_hits;
    float align_bearing_deg;
    bool align_has_abs_yaw;
    float align_target_yaw_rad;
    bool align_turn_started;

    bool retry_back_started;
    bool retry_back_to_deliver;
    bool retry_need_close_after_back;
} mission_opening_ctx_t;

/* 仅由 robot_task 单线程读写，静态复用以避免栈帧膨胀。 */
typedef struct
{
    vision_snapshot_t snap;
    vision_base_nav_t nav;
    mission_select_result_t sel;
    chassis_status_t chassis;
    heading_status_t heading;
    wheel_io_status_t wheel;
} mission_opening_work_t;

extern mission_opening_ctx_t opening_ctx;
extern mission_opening_work_t opening_work;

/* 核心编排原语（定义于 mission_opening.c） */
void opening_publish_finish(mission_opening_result_t res, uint32_t now_ms);
bool opening_require_wheels_released(uint32_t now_ms);
void opening_start_approach_first(uint32_t now_ms);

/* 越带早停与观察点扫描对准（定义于 mission_opening_scan.c） */
void opening_enter_obs_scan(uint32_t now_ms);
void opening_step_depart_bumps(uint32_t now_ms);
void opening_step_to_center(uint32_t now_ms);
void opening_step_wait_obs_stop(uint32_t now_ms);
void opening_step_obs_confirm(uint32_t now_ms);
void opening_step_obs_scan(uint32_t now_ms);
void opening_step_scan_align(uint32_t now_ms);

#endif
