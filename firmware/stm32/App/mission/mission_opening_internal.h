#ifndef ROBOT_MISSION_OPENING_INTERNAL_H
#define ROBOT_MISSION_OPENING_INTERNAL_H

/* 包内私有头文件：仅限 App/mission/mission_opening*.c 包含，严禁外部模块引用。 */

#include "bsp/servo.h"
#include "config/chassis_config.h"
#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "config/vision_config.h"
#include "mission/approach_p0.h"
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
    mission_spin_scan_t spin_scan;
    mission_align_turn_t align_turn;
    mission_retry_back_t retry_back;
    bool starting;
    bool abort_requested;

    uint8_t confirm_hits;
    uint8_t confirm_misses;
    uint8_t scan_hits;
    approach_p0_target_hint_t pending_hint;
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
void opening_set_state(mission_opening_state_t state, uint32_t now_ms);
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
