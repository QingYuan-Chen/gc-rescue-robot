#ifndef ROBOT_MISSION_DELIVER_INTERNAL_H
#define ROBOT_MISSION_DELIVER_INTERNAL_H

/* 包内私有头文件：仅限 App/mission/mission_deliver*.c 包含，严禁外部模块引用。 */

#include "bsp/servo.h"
#include "config/chassis_config.h"
#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "config/vision_config.h"
#include "mission/mission_common.h"
#include "mission/mission_deliver.h"
#include "perception/vision_geo.h"
#include "perception/vision_obs.h"
#include "runtime/chassis.h"
#include "runtime/heading.h"
#include "runtime/motion_history.h"
#include "runtime/wheel_io.h"

#include <stdbool.h>
#include <stdint.h>

#define DELIVER_CLOSE_TIMEOUT_MS 1000U
#define DELIVER_OPEN_TIMEOUT_MS 1000U
#define DELIVER_DRIVE_TIMEOUT_MS 3000U

typedef struct
{
    mission_deliver_status_t status;
    mission_deliver_config_t cfg;
    mission_deliver_result_t pending_result;
    bool abort_requested;
    uint32_t start_ms;

    mission_frame_tracker_t frame;
    mission_wheel_wait_t wheel_wait;

    /* H1 搜索与回巢状态 */
    bool scan_spinning;
    bool scan_wait_release;
    uint32_t scan_dwell_start_ms;
    uint32_t last_vw_ms;
    uint8_t scan_hit_frames;
    float scan_bearing_deg;
    bool scan_has_abs_yaw;
    float scan_target_yaw_rad;
    bool search_align_started;
    float approach_last_omega;
    float approach_last_v;
    uint8_t approach_lost_frames;

    /* H2 隔板对齐与三步平移状态 */
    bool align_moving;
    bool align_wait_brake_release;
    bool align_cruise_restarting;
    bool align_has_lock;
    bool align_stopping_for_shift;
    bool align_stopping_for_square;
    bool align_stopping_for_skew;
    bool align_stopping_for_recover;
    bool square_turn_started;
    float square_target_yaw_rad;
    float align_x_ref_mm;
    float align_y_mm;
    uint8_t align_samples;
    uint8_t align_write_idx;
    uint8_t align_miss_frames;
    uint8_t divider_recoveries;
    uint8_t anchor_confirm_frames;
    float align_xref_buf[MISSION_DELIVER_ALIGN_FRAMES];
    float align_y_buf[MISSION_DELIVER_ALIGN_FRAMES];
    bool align_r_valid_buf[MISSION_DELIVER_ALIGN_FRAMES];
    float align_r_buf[MISSION_DELIVER_ALIGN_FRAMES];
    bool shift_backup_only;
    bool shift_is_flank;
    bool shift_has_abs_yaw;
    float shift_target_yaw_rad;
    float shift_restore_yaw_rad;
    bool shift_recovery_to_scan;
    bool shift_turn_started;
    float shift_turn_deg;
    float shift_drive_mm;
    float shift_restore_deg;

    /* H4 倒车复核与补推隔板遮挡先验上界 */
    uint8_t verify_samples;
    float last_reverse_moved_mm;
    bool repush_bound_active;
    float repush_x_upper_mm;
    bool turn_away_started;
} mission_deliver_ctx_t;

/* 仅由 robot_task 在 mission_deliver_step() 单线程中复用，避免撑爆控制任务栈。 */
typedef struct
{
    vision_snapshot_t snap;
    vision_base_nav_t nav;
    vision_drop_verify_t drop;
    chassis_status_t chassis;
    wheel_io_status_t wheel;
    heading_status_t heading;
} mission_deliver_work_t;

extern mission_deliver_ctx_t deliver_ctx;
extern mission_deliver_work_t deliver_work;

/* 核心公共与规则查询（定义于 mission_deliver.c） */
void deliver_publish_finish(mission_deliver_result_t result, uint32_t now_ms);
bool deliver_require_wheels_released(uint32_t now_ms);
void deliver_trigger_abort_brake(mission_deliver_result_t result, uint32_t now_ms);
bool deliver_vision_link_lost_or_fault(uint32_t now_ms);
float deliver_estimate_post_reverse_divider_x_mm(void);
vision_base_side_t deliver_profile_slot_side(mission_deliver_profile_t profile, bool team_is_red);
float deliver_profile_slot_y_offset(const mission_deliver_config_t *cfg,
                                    mission_deliver_profile_t profile);
uint8_t deliver_profile_verify_mask(mission_deliver_profile_t profile, bool first_trip);

/* H1 搜寻基地与分级减速回巢（定义于 mission_deliver_search.c） */
void deliver_enter_search_scan(uint32_t now_ms);
void deliver_try_update_base_yaw_anchor(const vision_base_nav_t *nav, uint32_t capture_ms,
                                        uint32_t now_ms, bool is_approach_window);
void deliver_step_prepare(uint32_t now_ms);
void deliver_step_search_anchor_turn(uint32_t now_ms);
void deliver_step_search_scan(uint32_t now_ms);
void deliver_step_search_align(uint32_t now_ms);
void deliver_step_return_approach(uint32_t now_ms);

/* H2 贴地隔板对齐、FOV 安全转正与侧移自愈（定义于 mission_deliver_align.c） */
void deliver_enter_align_or_square(bool start_cruise_now, bool currently_moving, uint32_t now_ms);
bool deliver_try_enter_align_fov_safe(float dx_now_mm, float dy_now_mm, bool currently_moving,
                                      uint32_t now_ms);
void deliver_start_shift(float x_div_now_mm, float e_y_mm, uint32_t now_ms);
void deliver_step_square_turn(uint32_t now_ms);
void deliver_step_align_divider(uint32_t now_ms);
void deliver_step_shift_turn(uint32_t now_ms);
void deliver_step_shift_drive(uint32_t now_ms);
void deliver_step_shift_restore(uint32_t now_ms);

/* H3/H4 满速冲推、释放复核、补推与退场（定义于 mission_deliver_push.c） */
void deliver_start_push(float x_div_now_mm, uint32_t now_ms);
void deliver_step_pushing(uint32_t now_ms);
void deliver_step_push_wait_stop(uint32_t now_ms);
void deliver_step_release_open(uint32_t now_ms);
void deliver_step_reverse_back(uint32_t now_ms);
void deliver_step_wait_rev_stop(uint32_t now_ms);
void deliver_step_verify_drop(uint32_t now_ms);
void deliver_step_repush_close(uint32_t now_ms);
void deliver_step_turn_away(uint32_t now_ms);
void deliver_step_wait_abort_stop(uint32_t now_ms);

#endif
