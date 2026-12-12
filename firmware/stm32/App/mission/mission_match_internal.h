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
    bool active;
    bool from_ring_center;
    uint8_t class_mask;
    uint8_t member_count;
    float local_x_mm[2];
    float local_y_mm[2];
    float approach_yaw_rad;
    float car_x_mm;
    float car_y_mm;
    uint32_t expire_ms;
} match_conflict_cluster_t;

typedef struct
{
    bool active;
    float target_yaw_rad;
    float range_mm;
} match_skip_wide_t;

typedef struct
{
    bool valid;
    bool has_abs_yaw;
    bool from_wide_orange;
    mission_pick_kind_t kind;
    uint8_t class_a;
    uint8_t class_b;
    uint8_t capture_mask;
    float abs_yaw_rad;
    float bearing_now_deg;
    float range_mm;
    float utility;
} match_scan_cand_t;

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
    mission_spin_scan_t spin_scan;
    mission_align_turn_t align_turn;
    mission_retry_back_t retry_back;

    /* 观察与扫描计数及单目标确认/挑战者等待状态 */
    uint8_t confirm_hits;
    uint8_t confirm_misses;
    uint8_t confirm_cand_misses;
    bool confirm_has_cand;
    mission_pick_kind_t confirm_kind;
    uint8_t confirm_class_a;
    uint8_t confirm_class_b;
    float confirm_bearing_deg;
    float confirm_range_mm;
    uint32_t confirm_first_ms;

    uint8_t scan_hits;
    match_scan_cand_t scan_pri;
    match_scan_cand_t scan_chl;
    bool scan_chl_active;
    bool scan_chl_used;
    uint32_t scan_chl_start_ms;

    /* 当前观察点内已证伪的宽橙方向屏蔽（换位/抓完/新场清空，最多 2 条） */
    match_skip_wide_t skip_wides[MISSION_UNLOCKED_SKIP_WIDE_CAP];
    uint8_t skip_wide_next;

    /* 当前趟选块与载荷状态 */
    uint8_t target_class_id;
    uint8_t target_capture_mask;
    approach_p0_target_hint_t pending_hint;
    uint8_t consec_pick_fails;
    match_fail_spot_t fail_spots[MISSION_UNLOCKED_FAIL_SPOT_CAP];
    match_conflict_cluster_t conflict_clusters[MISSION_UNLOCKED_CONFLICT_CLUSTER_CAP];
    capture_p1_load_t pending_load;
    mission_deliver_profile_t pending_profile;
    uint8_t deliver_retries;

    /* 安全换位与堵转脱困子状态 */
    match_sub_phase_t repos_phase;
    uint8_t repos_cycle;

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
void match_set_state(mission_match_state_t state, uint32_t now_ms);
void match_enter_finish(mission_match_result_t res, uint32_t now_ms);
bool match_require_wheels_released(uint32_t now_ms);
void match_build_select_opts(uint32_t now_ms, mission_select_unlocked_opts_t *out_opts);
void match_clear_skip_wides(void);
void match_record_skip_wide(float target_yaw_rad, float range_mm);
void match_record_spot_failure(uint8_t class_id, float body_x_mm, float body_y_mm, uint32_t now_ms);
void match_record_spot_failure_local(uint8_t class_id, float odom_x_mm, float odom_y_mm,
                                     uint32_t now_ms);
void match_record_conflict_cluster(const capture_p1_conflict_evidence_t *ev, uint32_t now_ms);
void match_start_approach_unlocked(uint32_t now_ms);
void match_restart_opening_preserve_anchor(uint32_t now_ms);
void match_start_deliver_pending(uint32_t now_ms);

/* 扫描、换位与堵转脱困（定义于 mission_match_scan.c） */
void match_enter_obs_confirm(uint32_t now_ms);
void match_enter_scan_field(uint32_t now_ms);
void match_enter_reposition(uint32_t now_ms);
void match_enter_unstick(bool holding_load, uint32_t now_ms);
void match_step_obs_confirm(uint32_t now_ms);
void match_step_scan_field(uint32_t now_ms);
void match_step_scan_align(uint32_t now_ms);
void match_step_reposition(uint32_t now_ms);
void match_step_unstick(uint32_t now_ms);

#endif
