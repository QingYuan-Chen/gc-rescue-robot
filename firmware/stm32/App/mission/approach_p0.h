#ifndef ROBOT_APPROACH_P0_H
#define ROBOT_APPROACH_P0_H

#include "mission/mission_select.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    APPROACH_P0_IDLE = 0U,
    APPROACH_P0_LOCKING,   /* 等停稳与切档稳定，静止连采 3 帧新 seq 取中值锁点 */
    APPROACH_P0_TURNING,   /* |θ| > 2° 时调 chassis_start_turn(θ) 以 200°/s 转正 */
    APPROACH_P0_DRIVING,   /* chassis_start_straight(v, timeout, S) + 25 FPS 三道哨兵 */
    APPROACH_P0_WAIT_STOP  /* 等待 wheel_io_is_stopped() 确认彻底停稳 */
} approach_p0_state_t;

typedef enum
{
    APPROACH_P0_RES_NONE = 0U,
    APPROACH_P0_RES_OK,
    APPROACH_P0_RES_ABORTED,
    APPROACH_P0_RES_BLUE_HAZARD,
    APPROACH_P0_RES_OPP_BASE,
    APPROACH_P0_RES_TARGET_LOST,
    APPROACH_P0_RES_LOCK_TIMEOUT,
    APPROACH_P0_RES_CHASSIS_ERR
} approach_p0_result_t;

/* 扫描命中后传递给 P0 锁点的目标锚定提示（避免重复选块与目标跳变）。 */
typedef struct
{
    bool valid;
    uint8_t class_id;
    uint8_t pair_class_id; /* 单块为 0xFF，天然双收记录第二成员类别 */
    uint8_t capture_mask;
    mission_pick_kind_t pick_kind;
    bool has_abs_yaw;
    float target_yaw_rad;
    float expected_range_mm;
    bool from_wide_orange; /* 旋转扫描仅因 145~175 mm 宽橙触发的停车核宽提示 */
} approach_p0_target_hint_t;

typedef struct
{
    approach_p0_state_t state;
    approach_p0_result_t result;
    uint8_t class_mask;
    uint8_t locked_class_id;
    uint8_t capture_mask;
    mission_pick_kind_t pick_kind;
    bool team_is_red;
    float cruise_v_mm_s;
    uint8_t lock_samples;
    float locked_x_mm;
    float locked_y_mm;
    bool has_lock_local;
    uint8_t lock_member_count;
    uint8_t lock_member_class[2];
    float lock_local_x_mm[2];
    float lock_local_y_mm[2];
    float lock_range_mm;
    bool wide_orange_rejected;
    bool mid_hop_used;
    float planned_turn_deg;
    float planned_drive_mm;
    float remaining_mm;
    uint8_t miss_frames;
    uint8_t jump_frames;
    uint32_t state_enter_ms;
    uint32_t elapsed_ms;
} approach_p0_status_t;

typedef void (*approach_p0_opts_refresh_fn_t)(uint32_t now_ms,
                                              mission_select_unlocked_opts_t *out_opts);

void approach_p0_init(void);
void approach_p0_set_opts_refresh_cb(approach_p0_opts_refresh_fn_t cb);

/* 启动 P0 锁点高速直冲：强制屏蔽蓝块掩码，若云台不在 P0 则自动切换并等待稳定。 */
bool approach_p0_start(uint8_t class_mask, float v_mm_s, bool team_is_red, uint32_t now_ms);

/* 启动首趟严格模式 P0 直冲：锁点期强制复用 mission_select_first_trip_green_hint() 定向隔离与两段式蓝块过滤。 */
bool approach_p0_start_first_trip(float v_mm_s, bool team_is_red, uint32_t now_ms);
bool approach_p0_start_first_trip_hint(const approach_p0_target_hint_t *hint, float v_mm_s,
                                       bool team_is_red, uint32_t now_ms);

/* 启动 M6 解锁后效用模式 P0 直冲：锁点期复用 mission_select_unlocked_target()，行进启用两段式阶梯蓝块走廊。 */
bool approach_p0_start_unlocked(const mission_select_unlocked_opts_t *opts, float v_mm_s,
                                bool team_is_red, uint32_t now_ms);

/* 携带扫描目标 Hint 启动 M6 解锁态 P0 直冲：优先锚定同一目标不重选跳变，目标消失时自动回退效用选块。 */
bool approach_p0_start_unlocked_hint(const mission_select_unlocked_opts_t *opts,
                                     const approach_p0_target_hint_t *hint,
                                     float v_mm_s, bool team_is_red, uint32_t now_ms);

/* 立即中止当前逼近任务，运动中触发双高主动电制动急停。 */
void approach_p0_abort(void);

/* 在 100 Hz 控制主循环中调用，位于 motion_history_step 之后、chassis_step 之前。 */
void approach_p0_step(uint32_t now_ms);

bool approach_p0_is_active(void);
void approach_p0_get_status(approach_p0_status_t *out);

const char *approach_p0_state_name(approach_p0_state_t state);
const char *approach_p0_result_name(approach_p0_result_t result);

#endif
