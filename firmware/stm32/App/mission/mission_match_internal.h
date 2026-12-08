#ifndef ROBOT_MISSION_MATCH_INTERNAL_H
#define ROBOT_MISSION_MATCH_INTERNAL_H

/* 包内私有头文件：仅限 App/mission/mission_match*.c 包含，严禁外部模块引用。 */

#include "bsp/servo.h"
#include "config/chassis_config.h"
#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "config/vision_config.h"
#include "mission/approach_p0.h"
#include "mission/capture_p1.h"
#include "mission/mission_common.h"
#include "mission/mission_deliver.h"
#include "mission/mission_match.h"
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

typedef enum
{
    MATCH_SUB_PHASE_WAIT_TURN = 0U,
    MATCH_SUB_PHASE_TURNING,
    MATCH_SUB_PHASE_WAIT_DRIVE,
    MATCH_SUB_PHASE_DRIVING,
    MATCH_SUB_PHASE_WAIT_END
} match_sub_phase_t;

typedef struct
{
    bool active;
    uint8_t class_id;
    uint8_t fail_count;
    float odom_x_mm;
    float odom_y_mm;
    uint32_t expire_ms;
} match_fail_spot_t;

typedef struct
{
    mission_match_config_t cfg;
    mission_match_status_t status;
    mission_match_result_t pending_result;
    uint32_t start_ms;
    bool starting;
    bool abort_requested;

    mission_frame_tracker_t frame;
    mission_wheel_wait_t wheel_wait;
    uint32_t last_vw_ms;

    /* 观察与扫描对准状态 */
    uint8_t confirm_hits;
    uint8_t confirm_misses;
    uint8_t confirm_last_class_id;
    float confirm_last_bearing_deg;
    bool confirm_after_align;
    bool scan_spinning;
    uint32_t scan_spin_start_ms;
    uint8_t scan_hits;
    uint8_t scan_last_class_id;
    float scan_last_bearing_deg;
    uint8_t scan_align_cycles;
    float align_bearing_deg;
    bool align_has_abs_yaw;
    float align_target_yaw_rad;
    bool align_turn_started;
    bool align_then_scan;

    /* 当前趟选块与载荷状态 */
    uint8_t target_class_id;
    uint8_t target_capture_mask;
    approach_p0_target_hint_t pending_hint;
    uint8_t consec_pick_fails;
    match_fail_spot_t fail_spots[MISSION_UNLOCKED_FAIL_SPOT_CAP];
    capture_p1_load_t pending_load;
    mission_deliver_profile_t pending_profile;
    uint8_t deliver_retries;

    /* 重试倒车状态 */
    bool retry_back_started;
    bool retry_back_to_deliver;
    bool retry_need_close_after_back;

    /* 安全换位与堵转脱困子状态 */
    match_sub_phase_t repos_phase;
    uint8_t repos_cycle;
    bool repos_has_abs_yaw;
    float repos_target_yaw_rad;
    float repos_rel_turn_deg;

    match_sub_phase_t unstick_phase;
    bool unstick_holding_load;
    uint8_t consec_unsticks;
    uint8_t consec_mixed_rejects;
    int8_t unstick_turn_sign;
} mission_match_ctx_t;

/* 仅由 robot_task 单线程读写，静态复用以避免栈帧膨胀。 */
typedef struct
{
    vision_snapshot_t snap;
    vision_base_nav_t nav;
    mission_select_unlocked_result_t sel;
    chassis_status_t chassis;
    heading_status_t heading;
    wheel_io_status_t wheel;
} mission_match_work_t;

extern mission_match_ctx_t match_ctx;
extern mission_match_work_t match_work;

/* 核心编排原语（定义于 mission_match.c） */
void match_enter_finish(mission_match_result_t res, uint32_t now_ms);
bool match_require_wheels_released(uint32_t now_ms);
void match_build_select_opts(uint32_t now_ms, mission_select_unlocked_opts_t *out_opts);
void match_record_class_failure(uint8_t class_id);
void match_record_spot_failure(uint8_t class_id, float body_x_mm, float body_y_mm, uint32_t now_ms);
void match_start_approach_unlocked(uint32_t now_ms);
void match_restart_opening_preserve_anchor(uint32_t now_ms);
void match_start_deliver_pending(uint32_t now_ms);

/* 扫描、换位与堵转脱困（定义于 mission_match_scan.c） */
void match_enter_obs_confirm(bool after_align, uint32_t now_ms);
void match_enter_scan_field(uint32_t now_ms);
void match_enter_avoid_turn(float turn_deg, uint32_t now_ms);
void match_enter_reposition(uint32_t now_ms);
void match_enter_unstick(bool holding_load, uint32_t now_ms);
void match_step_obs_confirm(uint32_t now_ms);
void match_step_scan_field(uint32_t now_ms);
void match_step_scan_align(uint32_t now_ms);
void match_step_reposition(uint32_t now_ms);
void match_step_unstick(uint32_t now_ms);

#endif
