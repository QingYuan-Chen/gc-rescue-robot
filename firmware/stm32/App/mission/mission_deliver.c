#include "mission_deliver.h"

#include "bsp/servo.h"
#include "config/chassis_config.h"
#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "config/vision_config.h"
#include "mission/approach_p0.h"
#include "mission/capture_p1.h"
#include "perception/vision_geo.h"
#include "perception/vision_obs.h"
#include "runtime/chassis.h"
#include "runtime/heading.h"
#include "runtime/motion_history.h"
#include "runtime/wheel_io.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define DELIVER_PI 3.14159265358979323846f
#define DELIVER_RAD_TO_DEG (180.0f / DELIVER_PI)
#define DELIVER_DEG_TO_RAD (DELIVER_PI / 180.0f)
#define DELIVER_PREPARE_TIMEOUT_MS 1500U
#define DELIVER_CLOSE_TIMEOUT_MS 1000U
#define DELIVER_OPEN_TIMEOUT_MS 1000U
#define DELIVER_VW_CMD_MS 500U
#define DELIVER_VW_REFRESH_MS 100U
#define DELIVER_SCAN_DWELL_MS 220U
#define DELIVER_SCAN_HIT_FRAMES 2U
#define DELIVER_ANCHOR_TURN_DEADBAND_DEG 8.0f
#define DELIVER_ALIGN_DEADBAND_DEG 5.0f
#define DELIVER_APPROACH_LOST_FRAMES 12U
#define DELIVER_DIVIDER_LOST_FRAMES 22U
#define DELIVER_ALIGN_CRUISE_MS 4000U
#define DELIVER_DRIVE_TIMEOUT_MS 3000U
#define DELIVER_PUSH_TIMEOUT_MS 2500U
#define DELIVER_BACKUP_SHIFT_MM 180.0f
#define DELIVER_SHIFT_MIN_MM 30.0f
#define DELIVER_SHIFT_MAX_MM 380.0f
#define DELIVER_FLANK_MAX_DRIVE_MM 550.0f

typedef struct
{
    mission_deliver_status_t status;
    mission_deliver_config_t cfg;
    mission_deliver_result_t pending_result;
    bool abort_requested;
    uint32_t start_ms;

    bool has_last_frame;
    uint8_t last_session_id;
    uint16_t last_seq;

    /* 通用运动停稳等待状态 */
    bool waiting_stop;
    uint32_t stop_wait_ms;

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

typedef enum
{
    WHEEL_REL_WAITING = 0U,
    WHEEL_REL_READY,
    WHEEL_REL_TIMEOUT
} wheel_release_state_t;

static mission_deliver_ctx_t ctx;

/* 以下工作缓存仅由 robot_task 在 mission_deliver_step() 单线程中复用，避免撑爆控制任务栈。 */
static vision_snapshot_t work_snap;
static vision_base_nav_t work_nav;
static vision_drop_verify_t work_drop;
static chassis_status_t work_chassis;
static wheel_io_status_t work_wheel;
static heading_status_t work_heading;

static mission_deliver_config_t default_config(void)
{
    return (mission_deliver_config_t){
        .v_push_mm_s = {
            MISSION_V_PUSH_SUPPLY_MM_S,
            MISSION_V_PUSH_PYRAMID_MM_S,
            MISSION_V_PUSH_CASUALTY_MM_S
        },
        .d_brake_mm = {
            MISSION_DELIVER_DBRAKE_SUPPLY_MM,
            MISSION_DELIVER_DBRAKE_PYRAMID_MM,
            MISSION_DELIVER_DBRAKE_CASUALTY_MM
        },
        .y_supply_mm = MISSION_BASE_Y_SUPPLY_MM,
        .y_casualty_mm = MISSION_BASE_Y_CASUALTY_MM,
        .x_push_start_mm = MISSION_DELIVER_X_PUSH_START_MM,
        .x_stop_offset_mm = MISSION_DELIVER_X_STOP_OFFSET_MM,
        .repush_extra_mm = MISSION_DELIVER_REPUSH_EXTRA_OFFSET_MM,
        .residual_extra_x_mm = MISSION_DELIVER_RESIDUAL_EXTRA_X_MM,
        .wheel_safe_mm = MISSION_DELIVER_WHEEL_SAFE_MM
    };
}

static bool config_valid(const mission_deliver_config_t *c)
{
    if (c == NULL)
    {
        return false;
    }
    for (unsigned i = 0U; i < 3U; i++)
    {
        if (!isfinite(c->v_push_mm_s[i]) || c->v_push_mm_s[i] < 150.0f ||
            c->v_push_mm_s[i] > CHASSIS_PUSH_MAX_SPEED_MM_S)
        {
            return false;
        }
        if (!isfinite(c->d_brake_mm[i]) || c->d_brake_mm[i] < 0.0f || c->d_brake_mm[i] > 200.0f)
        {
            return false;
        }
    }
    if (!isfinite(c->y_supply_mm) || c->y_supply_mm < 50.0f || c->y_supply_mm > 260.0f ||
        !isfinite(c->y_casualty_mm) || c->y_casualty_mm < 50.0f || c->y_casualty_mm > 260.0f ||
        !isfinite(c->x_push_start_mm) || c->x_push_start_mm < 320.0f ||
        c->x_push_start_mm > 750.0f ||
        !isfinite(c->x_stop_offset_mm) || c->x_stop_offset_mm < 60.0f ||
        c->x_stop_offset_mm > 260.0f ||
        !isfinite(c->repush_extra_mm) || c->repush_extra_mm < 0.0f ||
        c->repush_extra_mm > 120.0f ||
        !isfinite(c->residual_extra_x_mm) || c->residual_extra_x_mm < -60.0f ||
        c->residual_extra_x_mm > 30.0f ||
        !isfinite(c->wheel_safe_mm) || c->wheel_safe_mm < 40.0f || c->wheel_safe_mm > 200.0f)
    {
        return false;
    }
    return true;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

static void commit_repush_bound_forward(float moved_mm)
{
    if (ctx.repush_bound_active && isfinite(moved_mm) && moved_mm > 0.0f)
    {
        ctx.repush_x_upper_mm = clampf(ctx.repush_x_upper_mm - moved_mm, 180.0f, 900.0f);
    }
}

static float wrap_deg_180(float deg)
{
    while (deg > 180.0f) { deg -= 360.0f; }
    while (deg < -180.0f) { deg += 360.0f; }
    return deg;
}

static float median3f(float a, float b, float c)
{
    if (a > b) { const float t = a; a = b; b = t; }
    if (b > c) { const float t = b; b = c; c = t; }
    if (a > b) { b = a; }
    return b;
}

static bool is_settled_at(uint32_t changed_ms, uint32_t wait_ms, uint32_t query_ms, uint32_t now_ms)
{
    if ((uint32_t)(now_ms - changed_ms) >= 60000U)
    {
        return true;
    }
    return (int32_t)(query_ms - changed_ms) >= (int32_t)wait_ms;
}

static wheel_release_state_t wait_wheels_released(uint32_t now_ms)
{
    chassis_get_status(&work_chassis);
    if (work_chassis.mode != CHASSIS_IDLE)
    {
        return WHEEL_REL_WAITING;
    }
    wheel_io_get_status(&work_wheel);
    if (wheel_io_is_stopped() && work_wheel.stopped && !work_wheel.stop_pending &&
        !work_wheel.session_claimed && work_wheel.motor.phase_left == MOTOR_OFF &&
        work_wheel.motor.phase_right == MOTOR_OFF)
    {
        ctx.waiting_stop = false;
        return WHEEL_REL_READY;
    }
    if (!ctx.waiting_stop)
    {
        ctx.waiting_stop = true;
        ctx.stop_wait_ms = now_ms;
        return WHEEL_REL_WAITING;
    }
    if ((uint32_t)(now_ms - ctx.stop_wait_ms) >= MISSION_DELIVER_WAIT_STOP_TIMEOUT_MS)
    {
        ctx.waiting_stop = false;
        chassis_stop();
        return WHEEL_REL_TIMEOUT;
    }
    return WHEEL_REL_WAITING;
}

static float estimate_post_reverse_divider_x_mm(void)
{
    const float guard_offset = MISSION_DELIVER_RAMP_WIDTH_MM + ctx.cfg.wheel_safe_mm;
    const float prev_stop_offset =
        (ctx.cfg.x_stop_offset_mm > guard_offset) ? ctx.cfg.x_stop_offset_mm : guard_offset;
    const float rev_mm = (ctx.last_reverse_moved_mm > 20.0f) ? ctx.last_reverse_moved_mm
                                                             : MISSION_DELIVER_REVERSE_MM;
    return prev_stop_offset + rev_mm;
}

static vision_base_side_t profile_slot_side(mission_deliver_profile_t profile, bool team_is_red)
{
    const vision_base_side_t supply_side =
        team_is_red ? VISION_BASE_RED_SUPPLY_SIDE : VISION_BASE_BLUE_SUPPLY_SIDE;
    if (profile == DELIVER_PROFILE_CASUALTY)
    {
        return (supply_side == VISION_BASE_SIDE_LEFT) ? VISION_BASE_SIDE_RIGHT
                                                      : VISION_BASE_SIDE_LEFT;
    }
    return supply_side;
}

static float profile_slot_y_offset(const mission_deliver_config_t *cfg,
                                   mission_deliver_profile_t profile)
{
    return (profile == DELIVER_PROFILE_CASUALTY) ? cfg->y_casualty_mm : cfg->y_supply_mm;
}

static uint8_t profile_verify_mask(mission_deliver_profile_t profile, bool first_trip)
{
    if (first_trip)
    {
        return VISION_MASK_GREEN_ONLY;
    }
    if (profile == DELIVER_PROFILE_CASUALTY)
    {
        return VISION_MASK_ORANGE_ONLY;
    }
    return (uint8_t)(VISION_MASK_GREEN_ONLY | VISION_MASK_PYRAMID_ONLY);
}

static void sync_last_frame(uint32_t now_ms)
{
    vision_obs_get_snapshot(now_ms, &work_snap);
    if (work_snap.link_state == VISION_LINK_OK_TARGETS ||
        work_snap.link_state == VISION_LINK_OK_EMPTY)
    {
        ctx.has_last_frame = true;
        ctx.last_session_id = work_snap.session_id;
        ctx.last_seq = work_snap.seq;
    }
}

static bool poll_settled_p0_frame(uint32_t now_ms, const servo_status_t *servo,
                                  uint32_t gripper_wait_ms, bool allow_empty,
                                  uint32_t *out_capture_ms)
{
    if (servo == NULL || servo->gimbal_pose != SERVO_GIMBAL_SEARCH)
    {
        return false;
    }
    vision_obs_get_snapshot(now_ms, &work_snap);
    if (!work_snap.fresh)
    {
        return false;
    }
    if (work_snap.link_state != VISION_LINK_OK_TARGETS &&
        !(allow_empty && work_snap.link_state == VISION_LINK_OK_EMPTY))
    {
        return false;
    }
    const uint32_t capture_ms = motion_history_estimate_capture_ms(now_ms, &work_snap);
    if (!is_settled_at(servo->gimbal_changed_ms, VISION_GIMBAL_SETTLE_MS, capture_ms, now_ms) ||
        !is_settled_at(servo->gripper_changed_ms, gripper_wait_ms, capture_ms, now_ms))
    {
        return false;
    }
    if (ctx.has_last_frame && work_snap.session_id == ctx.last_session_id &&
        work_snap.seq == ctx.last_seq)
    {
        return false;
    }
    ctx.has_last_frame = true;
    ctx.last_session_id = work_snap.session_id;
    ctx.last_seq = work_snap.seq;
    if (out_capture_ms != NULL)
    {
        *out_capture_ms = capture_ms;
    }
    return true;
}

static void publish_finish(mission_deliver_result_t result, uint32_t now_ms)
{
    taskENTER_CRITICAL();
    ctx.status.state = DELIVER_IDLE;
    ctx.status.result = result;
    ctx.status.elapsed_ms = now_ms - ctx.start_ms;
    ctx.pending_result = DELIVER_RES_NONE;
    ctx.abort_requested = false;
    ctx.waiting_stop = false;
    taskEXIT_CRITICAL();
}

static bool require_wheels_released(uint32_t now_ms)
{
    const wheel_release_state_t rel = wait_wheels_released(now_ms);
    if (rel == WHEEL_REL_READY)
    {
        return true;
    }
    if (rel == WHEEL_REL_TIMEOUT)
    {
        publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
    }
    return false;
}

static void trigger_abort_brake(mission_deliver_result_t result, uint32_t now_ms)
{
    chassis_brake_stop();
    taskENTER_CRITICAL();
    ctx.status.state = DELIVER_WAIT_ABORT_STOP;
    ctx.status.state_enter_ms = now_ms;
    ctx.pending_result = result;
    ctx.abort_requested = false;
    ctx.waiting_stop = false;
    taskEXIT_CRITICAL();
}

static bool vision_link_lost_or_fault(uint32_t now_ms)
{
    vision_obs_get_snapshot(now_ms, &work_snap);
    return vision_obs_is_stale_or_fault(&work_snap, VISION_FRAME_TIMEOUT_MS);
}

static void enter_search_scan(uint32_t now_ms)
{
    sync_last_frame(now_ms);
    taskENTER_CRITICAL();
    ctx.status.state = DELIVER_SEARCH_SCAN;
    ctx.status.state_enter_ms = now_ms;
    ctx.scan_spinning = false;
    ctx.scan_wait_release = true;
    ctx.scan_dwell_start_ms = now_ms;
    ctx.scan_hit_frames = 0U;
    ctx.scan_bearing_deg = 0.0f;
    ctx.scan_has_abs_yaw = false;
    ctx.scan_target_yaw_rad = 0.0f;
    ctx.waiting_stop = false;
    taskEXIT_CRITICAL();
}

static void enter_return_approach(uint32_t now_ms)
{
    sync_last_frame(now_ms);
    taskENTER_CRITICAL();
    ctx.status.state = DELIVER_RETURN_APPROACH;
    ctx.status.state_enter_ms = now_ms;
    ctx.approach_last_v = MISSION_V_TRAVEL_MM_S;
    ctx.approach_last_omega = 0.0f;
    ctx.approach_lost_frames = 0U;
    ctx.last_vw_ms = now_ms - DELIVER_VW_REFRESH_MS;
    ctx.waiting_stop = false;
    taskEXIT_CRITICAL();
}

static void enter_align_divider(bool start_cruise_now, uint32_t now_ms)
{
    bool moving = false;
    if (start_cruise_now)
    {
        if (!chassis_start_straight(MISSION_V_ALIGN_MM_S, DELIVER_ALIGN_CRUISE_MS, 0.0f))
        {
            trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        moving = true;
    }

    sync_last_frame(now_ms);
    taskENTER_CRITICAL();
    ctx.status.state = DELIVER_ALIGN_DIVIDER;
    ctx.status.state_enter_ms = now_ms;
    ctx.align_moving = moving;
    ctx.align_wait_brake_release = false;
    ctx.align_cruise_restarting = false;
    ctx.align_has_lock = false;
    ctx.align_stopping_for_shift = false;
    ctx.align_stopping_for_square = false;
    ctx.align_stopping_for_skew = false;
    ctx.align_stopping_for_recover = false;
    ctx.align_samples = 0U;
    ctx.align_write_idx = 0U;
    ctx.align_miss_frames = 0U;
    ctx.anchor_confirm_frames = 0U;
    memset(ctx.align_r_valid_buf, 0, sizeof(ctx.align_r_valid_buf));
    ctx.waiting_stop = false;
    taskEXIT_CRITICAL();
}

/* 切入隔板对齐前优先执行“正对基地”校验：若已有 yaw_own_base 且当前航向偏差 > 3.5°，
 * 先刹停并以 200°/s 原地转正到基地法线方向，避免斜向切入隔板与紫色斜坡。 */
static void enter_align_or_square(bool start_cruise_now, bool currently_moving, uint32_t now_ms)
{
    float anchor_yaw = 0.0f;
    heading_get_status(&work_heading);
    if (work_heading.valid && motion_history_get_base_yaw_anchor(&anchor_yaw, NULL, NULL))
    {
        const float delta_deg =
            wrap_deg_180((anchor_yaw - work_heading.yaw_rad) * DELIVER_RAD_TO_DEG);
        if (fabsf(delta_deg) > MISSION_DELIVER_ANCHOR_BEARING_DEG)
        {
            if (currently_moving)
            {
                chassis_brake_stop();
            }
            taskENTER_CRITICAL();
            ctx.status.state = DELIVER_SQUARE_TURN;
            ctx.status.state_enter_ms = now_ms;
            ctx.square_turn_started = false;
            ctx.square_target_yaw_rad = anchor_yaw;
            ctx.waiting_stop = false;
            taskEXIT_CRITICAL();
            return;
        }
    }
    if (!start_cruise_now && currently_moving)
    {
        /* 行进态（如 CHASSIS_VW 360~600 mm/s）切静止对齐必须先电制动刹停并等底盘彻底释放，
         * 避免 CHASSIS_VW 继续滑跑污染 3 帧中值或触发 chassis_start_push 拒收。 */
        chassis_brake_stop();
        enter_align_divider(false, now_ms);
        taskENTER_CRITICAL();
        ctx.align_wait_brake_release = true;
        taskEXIT_CRITICAL();
        return;
    }
    enter_align_divider(start_cruise_now, now_ms);
}

static void start_skew_orbit_sequence(float x_div_now_mm, float rel_pos, uint32_t now_ms)
{
    ctx.status.skew_retries++;
    ctx.shift_backup_only = false;
    ctx.shift_is_flank = false;
    ctx.shift_has_abs_yaw = false;
    ctx.shift_recovery_to_scan = false;
    ctx.shift_turn_started = true;

    /* 无锚点时 r 严重偏离 0.50（r>0.70 在 +Y 侧看偏右，需向 -Y 绕正；r<0.30 反之）。 */
    const float sign_to_normal = (rel_pos > 0.50f) ? -1.0f : 1.0f;
    const float out_deg = (x_div_now_mm < 560.0f) ? 90.0f : 70.0f;
    const float back_deg = out_deg + 15.0f;
    const float drive_mm = clampf(x_div_now_mm * 0.35f, 160.0f, 240.0f);

    ctx.shift_turn_deg = sign_to_normal * out_deg;
    ctx.shift_drive_mm = drive_mm;
    ctx.shift_restore_deg = -sign_to_normal * back_deg;

    if (!chassis_start_turn(ctx.shift_turn_deg))
    {
        trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }

    taskENTER_CRITICAL();
    ctx.status.state = DELIVER_SHIFT_TURN;
    ctx.status.state_enter_ms = now_ms;
    ctx.waiting_stop = false;
    taskEXIT_CRITICAL();
}

/* 极端侧翼先横移再转正：复用 SHIFT 三步状态，转至平行基地墙 (yaw_own_base ± 90°) 横移到半区正前方再转正，
 * 避免近距大侧偏直接转回 yaw_own_base 把隔板甩出 P0 水平视野。 */
static void start_flank_traverse_sequence(float anchor_yaw_rad, float cur_yaw_rad,
                                          float y_perp_mm, bool currently_moving, uint32_t now_ms)
{
    const vision_base_side_t slot_side =
        profile_slot_side(ctx.status.profile, ctx.status.team_is_red);
    const float y_off = profile_slot_y_offset(&ctx.cfg, ctx.status.profile);
    const float e_y_slot = (slot_side == VISION_BASE_SIDE_LEFT) ? (y_perp_mm + y_off)
                                                                : (y_perp_mm - y_off);
    if (fabsf(e_y_slot) < MISSION_DELIVER_Y_TOL_MM)
    {
        enter_align_or_square(false, currently_moving, now_ms);
        return;
    }

    const float sign = (e_y_slot >= 0.0f) ? 1.0f : -1.0f;
    const float parallel_yaw_rad = anchor_yaw_rad + sign * (0.5f * DELIVER_PI);
    const float turn_1_deg = wrap_deg_180((parallel_yaw_rad - cur_yaw_rad) * DELIVER_RAD_TO_DEG);
    const float drive_mm =
        clampf(fabsf(e_y_slot), DELIVER_SHIFT_MIN_MM, DELIVER_FLANK_MAX_DRIVE_MM);

    if (currently_moving)
    {
        chassis_brake_stop();
    }

    taskENTER_CRITICAL();
    ctx.shift_backup_only = false;
    ctx.shift_is_flank = true;
    ctx.shift_has_abs_yaw = true;
    ctx.shift_target_yaw_rad = parallel_yaw_rad;
    ctx.shift_restore_yaw_rad = anchor_yaw_rad;
    ctx.shift_recovery_to_scan = false;
    ctx.shift_turn_started = false;
    ctx.shift_turn_deg = turn_1_deg;
    ctx.shift_drive_mm = drive_mm;
    ctx.shift_restore_deg = -sign * 90.0f;
    ctx.status.state = DELIVER_SHIFT_TURN;
    ctx.status.state_enter_ms = now_ms;
    ctx.waiting_stop = false;
    taskEXIT_CRITICAL();
}

/* 基于 yaw_own_base 的 FOV 安全转正门控：在决定切入 SQUARE_TURN 前校验转正后隔板是否仍在 P0 视野内。
 * 返回 true 表示已切出当前状态；返回 false 表示大侧偏且尚有前向空间，应继续减速斜向收拢。 */
static bool try_enter_align_fov_safe(float dx_now_mm, float dy_now_mm, bool currently_moving,
                                     uint32_t now_ms)
{
    float anchor_yaw = 0.0f;
    heading_get_status(&work_heading);
    const bool has_anchor =
        work_heading.valid && motion_history_get_base_yaw_anchor(&anchor_yaw, NULL, NULL);

    if (!has_anchor)
    {
        if (dx_now_mm <= MISSION_DELIVER_ALIGN_ENTER_X_MM)
        {
            enter_align_or_square(false, currently_moving, now_ms);
            return true;
        }
        return false;
    }

    const float theta_rad =
        wrap_deg_180((work_heading.yaw_rad - anchor_yaw) * DELIVER_RAD_TO_DEG) * DELIVER_DEG_TO_RAD;
    const float c = cosf(theta_rad);
    const float s = sinf(theta_rad);
    const float x_perp = dx_now_mm * c - dy_now_mm * s;
    const float y_perp = dx_now_mm * s + dy_now_mm * c;

    if (dx_now_mm > MISSION_DELIVER_ALIGN_ENTER_X_MM && x_perp > MISSION_DELIVER_ALIGN_ENTER_X_MM)
    {
        return false;
    }

    const float x_eff = (x_perp > 200.0f) ? x_perp : 200.0f;
    const float y_fov_safe = MISSION_DELIVER_SQUARE_FOV_RATIO * x_eff;
    if (fabsf(y_perp) <= y_fov_safe)
    {
        enter_align_or_square(false, currently_moving, now_ms);
        return true;
    }

    if (x_perp <= MISSION_DELIVER_FLANK_TRAVERSE_X_MM)
    {
        start_flank_traverse_sequence(anchor_yaw, work_heading.yaw_rad, y_perp, currently_moving,
                                      now_ms);
        return true;
    }

    return false;
}

/* 丢隔板自愈：倒车 280 mm 撑宽 P0 水平视野，随后重进扫描或静止重读确认。 */
static void start_divider_recovery_backup(uint32_t now_ms)
{
    ctx.divider_recoveries++;
    ctx.shift_backup_only = true;
    ctx.shift_is_flank = false;
    ctx.shift_has_abs_yaw = false;
    ctx.shift_recovery_to_scan = !ctx.status.skip_search;
    ctx.shift_turn_started = true;
    ctx.shift_turn_deg = 0.0f;
    ctx.shift_drive_mm = MISSION_DELIVER_RECOVER_BACK_MM;
    ctx.shift_restore_deg = 0.0f;

    if (!chassis_start_straight(-MISSION_V_REVERSE_MM_S, DELIVER_DRIVE_TIMEOUT_MS,
                                MISSION_DELIVER_RECOVER_BACK_MM))
    {
        trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    taskENTER_CRITICAL();
    ctx.status.state = DELIVER_SHIFT_DRIVE;
    ctx.status.state_enter_ms = now_ms;
    ctx.waiting_stop = false;
    taskEXIT_CRITICAL();
}

static bool has_opp_base_hazard(const vision_base_nav_t *nav)
{
    if (nav == NULL || !nav->opp_base_seen)
    {
        return false;
    }
    return nav->opp_base_bottom_clipped ||
           (nav->opp_base_dist_valid &&
            nav->opp_base_bottom_x_mm < MISSION_APPROACH_OPP_BASE_MIN_X_MM);
}

/* 两级门槛 + 隔板窄度斜视门控刷新 yaw_own_base 锚点：
 * 1) 首次冷启动建锚宽松（r∈[0.42,0.58]、|bearing|<=6°），已有锚点刷新严格（r∈[0.45,0.55]、|bearing|<=3.5°）；
 * 2) 仅当本方基地左右不贴边（divider_rel_valid）且隔板像素宽占比 <= 0.13（正对中轴窄条）时允许确认，
 *    阻断侧翼斜瞄隔板把斜角误锁成基地法线；
 * 3) RETURN_APPROACH 中远距黄金窗口（700~1250 mm、非急转 |omega|<=20°/s）提前建锚，避免进近后贴边死锁。 */
static void try_update_base_yaw_anchor(const vision_base_nav_t *nav, uint32_t capture_ms,
                                       uint32_t now_ms, bool is_approach_window)
{
    if (nav == NULL || nav->stage != VISION_BASE_STAGE_DIVIDER_GUIDED || !nav->divider_rel_valid)
    {
        ctx.anchor_confirm_frames = 0U;
        return;
    }

    if (is_approach_window)
    {
        if (nav->divider_x_mm < MISSION_DELIVER_ANCHOR_WIN_MIN_X_MM ||
            nav->divider_x_mm > MISSION_DELIVER_ANCHOR_WIN_MAX_X_MM)
        {
            ctx.anchor_confirm_frames = 0U;
            return;
        }
        motion_history_status_t mh;
        motion_history_get_status(&mh);
        if (fabsf(mh.omega_meas_dps) > MISSION_DELIVER_ANCHOR_MAX_OMEGA_DPS ||
            fabsf(ctx.approach_last_omega) > MISSION_DELIVER_ANCHOR_MAX_OMEGA_DPS)
        {
            ctx.anchor_confirm_frames = 0U;
            return;
        }
    }

    if (!isfinite(nav->divider_width_ratio) || nav->divider_width_ratio <= 0.0f ||
        nav->divider_width_ratio > MISSION_DELIVER_ANCHOR_DIV_W_RATIO_MAX)
    {
        ctx.anchor_confirm_frames = 0U;
        return;
    }

    const bool has_anchor = motion_history_get_base_yaw_anchor(NULL, NULL, NULL);
    const float rel_tol =
        has_anchor ? MISSION_DELIVER_ANCHOR_REL_TOL : MISSION_DELIVER_ANCHOR_COLD_REL_TOL;
    const float bearing_tol =
        has_anchor ? MISSION_DELIVER_ANCHOR_BEARING_DEG : MISSION_DELIVER_ANCHOR_COLD_BEARING_DEG;

    if (fabsf(nav->divider_rel_pos - 0.50f) > rel_tol ||
        fabsf(nav->divider_bearing_deg) > bearing_tol)
    {
        ctx.anchor_confirm_frames = 0U;
        return;
    }

    if (ctx.anchor_confirm_frames < MISSION_DELIVER_ANCHOR_CONFIRM_FRAMES)
    {
        ctx.anchor_confirm_frames++;
    }
    if (ctx.anchor_confirm_frames >= MISSION_DELIVER_ANCHOR_CONFIRM_FRAMES)
    {
        heading_get_status(&work_heading);
        if (work_heading.valid)
        {
            float bearing_now_deg = nav->divider_bearing_deg;
            (void)motion_history_compensate_bearing(capture_ms, now_ms, nav->divider_bearing_deg,
                                                    &bearing_now_deg);
            const float yaw_anchor_rad =
                work_heading.yaw_rad + bearing_now_deg * DELIVER_DEG_TO_RAD;
            motion_history_set_base_yaw_anchor(yaw_anchor_rad, now_ms);
        }
    }
}

static void start_shift_sequence(float x_div_now_mm, float e_y_mm, uint32_t now_ms);

static void start_push_sequence(float x_div_now_mm, uint32_t now_ms)
{
    const unsigned pidx = (unsigned)ctx.status.profile;
    const bool is_repush = (ctx.status.repush_count > 0U);
    float v_push = ctx.cfg.v_push_mm_s[pidx];
    float d_brake = ctx.cfg.d_brake_mm[pidx];
    float stop_offset = ctx.cfg.x_stop_offset_mm;

    if (is_repush)
    {
        /* 1) 补推采用闭爪外缘顶推，附加退让偏置防止深插卡爪，并封顶补推速度、按 v^2 折算滑行距。 */
        stop_offset += ctx.cfg.repush_extra_mm;
        if (v_push > MISSION_DELIVER_REPUSH_MAX_V_MM_S)
        {
            const float ratio = MISSION_DELIVER_REPUSH_MAX_V_MM_S / v_push;
            d_brake *= ratio * ratio;
            v_push = MISSION_DELIVER_REPUSH_MAX_V_MM_S;
        }
        /* 2) 补推入口二次校验世界固连先验上界，防残留块遮挡隔板底边导致测距虚大冲过头。 */
        if (ctx.repush_bound_active)
        {
            const float s_moved = ctx.align_moving ? fabsf(work_chassis.distance_mm) : 0.0f;
            const float x_upper_now = ctx.repush_x_upper_mm - s_moved;
            if (x_div_now_mm > x_upper_now)
            {
                x_div_now_mm = x_upper_now;
            }
        }
    }

    /* 理论停稳行程与防驱动轮卡入紫色围栏硬上限取较小值，再扣除该档位实测刹停滑行距。 */
    const float s_target = x_div_now_mm - stop_offset;
    const float s_wheel_guard =
        (x_div_now_mm - MISSION_DELIVER_RAMP_WIDTH_MM) - ctx.cfg.wheel_safe_mm;
    const float s_stop = (s_target < s_wheel_guard) ? s_target : s_wheel_guard;
    const float s_raw_trigger = s_stop - d_brake;
    if (s_raw_trigger < MISSION_DELIVER_PUSH_MIN_TRIG_MM)
    {
        /* 距基地已过近无法在硬停稳线内助跑：优先倒车留出助跑段，严禁向上强钳击穿 S_wheel_guard。 */
        if (ctx.status.shift_retries < MISSION_DELIVER_MAX_SHIFTS)
        {
            if (ctx.align_moving)
            {
                chassis_brake_stop();
                ctx.status.divider_x_mm = x_div_now_mm;
                ctx.status.lateral_err_mm = 0.0f;
                ctx.align_stopping_for_shift = true;
                ctx.waiting_stop = false;
            }
            else
            {
                start_shift_sequence(x_div_now_mm, 0.0f, now_ms);
            }
            return;
        }
        /* 退让配额耗尽且已贴近/越过硬停稳线时，绝不强行骑上紫色斜坡，直接停稳开爪释放并复核。 */
        if (s_raw_trigger <= 5.0f)
        {
            if (ctx.align_moving)
            {
                chassis_brake_stop();
                ctx.align_moving = false;
            }
            taskENTER_CRITICAL();
            ctx.status.state = DELIVER_PUSH_WAIT_STOP;
            ctx.status.state_enter_ms = now_ms;
            ctx.status.divider_x_mm = x_div_now_mm;
            ctx.status.planned_trigger_mm = 0.0f;
            ctx.repush_bound_active = false;
            ctx.waiting_stop = false;
            taskEXIT_CRITICAL();
            return;
        }
    }
    const float s_trigger = clampf(s_raw_trigger, 5.0f, MISSION_DELIVER_PUSH_MAX_TRIG_MM);

    if (!chassis_start_push(v_push, DELIVER_PUSH_TIMEOUT_MS, s_trigger))
    {
        trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }

    taskENTER_CRITICAL();
    ctx.status.state = DELIVER_PUSHING;
    ctx.status.state_enter_ms = now_ms;
    ctx.status.divider_x_mm = x_div_now_mm;
    ctx.status.planned_trigger_mm = s_trigger;
    ctx.repush_bound_active = false;
    ctx.waiting_stop = false;
    taskEXIT_CRITICAL();
}

static void start_shift_sequence(float x_div_now_mm, float e_y_mm, uint32_t now_ms)
{
    ctx.status.shift_retries++;
    ctx.shift_backup_only = false;
    ctx.shift_is_flank = false;
    ctx.shift_has_abs_yaw = false;
    ctx.shift_recovery_to_scan = false;
    ctx.shift_turn_started = true;

    if (x_div_now_mm < ctx.cfg.x_push_start_mm - 20.0f || fabsf(e_y_mm) < 1.0f)
    {
        /* 距隔板已过近，先倒车留出平移与重读空间。 */
        ctx.shift_backup_only = true;
        ctx.shift_turn_deg = 0.0f;
        ctx.shift_drive_mm = DELIVER_BACKUP_SHIFT_MM;
        ctx.shift_restore_deg = 0.0f;
        if (!chassis_start_straight(-MISSION_V_REVERSE_MM_S, DELIVER_DRIVE_TIMEOUT_MS,
                                    DELIVER_BACKUP_SHIFT_MM))
        {
            trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        taskENTER_CRITICAL();
        ctx.status.state = DELIVER_SHIFT_DRIVE;
        ctx.status.state_enter_ms = now_ms;
        ctx.waiting_stop = false;
        taskEXIT_CRITICAL();
        return;
    }

    const float dx_avail = clampf(x_div_now_mm - MISSION_DELIVER_ALIGN_RECHECK_X_MM, 0.0f, 220.0f);
    float theta_abs_deg = 90.0f;
    if (dx_avail >= 70.0f)
    {
        theta_abs_deg = clampf(atan2f(fabsf(e_y_mm), dx_avail) * DELIVER_RAD_TO_DEG, 30.0f, 85.0f);
    }
    const float sign = (e_y_mm >= 0.0f) ? 1.0f : -1.0f;
    const float theta_deg = sign * theta_abs_deg;
    const float sin_theta = sinf(theta_abs_deg * DELIVER_DEG_TO_RAD);
    const float drive_mm = clampf(fabsf(e_y_mm) / sin_theta, DELIVER_SHIFT_MIN_MM, DELIVER_SHIFT_MAX_MM);

    ctx.shift_turn_deg = theta_deg;
    ctx.shift_drive_mm = drive_mm;
    ctx.shift_restore_deg = -theta_deg;

    if (!chassis_start_turn(theta_deg))
    {
        trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }

    taskENTER_CRITICAL();
    ctx.status.state = DELIVER_SHIFT_TURN;
    ctx.status.state_enter_ms = now_ms;
    ctx.waiting_stop = false;
    taskEXIT_CRITICAL();
}

static void step_prepare(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >= DELIVER_PREPARE_TIMEOUT_MS)
    {
        publish_finish(DELIVER_RES_BASE_TIMEOUT, now_ms);
        return;
    }
    if (!wheel_io_is_stopped())
    {
        return;
    }

    servo_status_t servo;
    servo_get_status(&servo);
    if (servo.gimbal_pose != SERVO_GIMBAL_SEARCH ||
        !is_settled_at(servo.gimbal_changed_ms, VISION_GIMBAL_SETTLE_MS, now_ms, now_ms))
    {
        return;
    }
    if (servo.gripper_state != SERVO_GRIPPER_CLOSED ||
        !is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_CLOSE_MS, now_ms, now_ms))
    {
        return;
    }

    if (ctx.status.skip_search)
    {
        enter_align_or_square(false, false, now_ms);
        return;
    }

    /* 持有有效 yaw_own_base 锚点时，优先 200°/s 快转直面本方基地。 */
    float anchor_yaw = 0.0f;
    heading_get_status(&work_heading);
    if (work_heading.valid && motion_history_get_base_yaw_anchor(&anchor_yaw, NULL, NULL))
    {
        const float delta_deg = wrap_deg_180((anchor_yaw - work_heading.yaw_rad) * DELIVER_RAD_TO_DEG);
        if (fabsf(delta_deg) > DELIVER_ANCHOR_TURN_DEADBAND_DEG)
        {
            if (!chassis_start_turn(delta_deg))
            {
                publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
                return;
            }
            taskENTER_CRITICAL();
            ctx.status.state = DELIVER_SEARCH_ANCHOR_TURN;
            ctx.status.state_enter_ms = now_ms;
            ctx.waiting_stop = false;
            taskEXIT_CRITICAL();
            return;
        }
    }

    enter_search_scan(now_ms);
}

static void step_search_anchor_turn(uint32_t now_ms)
{
    chassis_get_status(&work_chassis);
    if (work_chassis.mode != CHASSIS_IDLE)
    {
        return;
    }
    if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
    {
        publish_finish(DELIVER_RES_ABORTED, now_ms);
        return;
    }
    if (work_chassis.stop_reason != 1U)
    {
        publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    if (!require_wheels_released(now_ms))
    {
        return;
    }
    enter_search_scan(now_ms);
}

static void step_search_scan(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >= MISSION_DELIVER_SEARCH_TIMEOUT_MS)
    {
        trigger_abort_brake(DELIVER_RES_BASE_TIMEOUT, now_ms);
        return;
    }

    if (!ctx.scan_spinning && ctx.scan_wait_release)
    {
        /* 若从高速回巢刹停切回扫描，必须先等底盘彻底停稳释放再计时静检与开转，防误报 CHASSIS_ERR。 */
        if (!require_wheels_released(now_ms))
        {
            return;
        }
        ctx.scan_wait_release = false;
        ctx.scan_dwell_start_ms = now_ms;
        sync_last_frame(now_ms);
    }

    if (ctx.scan_spinning)
    {
        chassis_get_status(&work_chassis);
        if (work_chassis.mode == CHASSIS_IDLE &&
            (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U))
        {
            publish_finish(DELIVER_RES_ABORTED, now_ms);
            return;
        }
        if ((uint32_t)(now_ms - ctx.last_vw_ms) >= DELIVER_VW_REFRESH_MS)
        {
            if (!chassis_start_vw(0.0f, MISSION_DELIVER_SCAN_OMEGA_DPS, DELIVER_VW_CMD_MS))
            {
                trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
                return;
            }
            ctx.last_vw_ms = now_ms;
        }
    }
    else if ((uint32_t)(now_ms - ctx.scan_dwell_start_ms) >= DELIVER_SCAN_DWELL_MS)
    {
        if (!chassis_start_vw(0.0f, MISSION_DELIVER_SCAN_OMEGA_DPS, DELIVER_VW_CMD_MS))
        {
            publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        ctx.scan_spinning = true;
        ctx.last_vw_ms = now_ms;
    }

    servo_status_t servo;
    servo_get_status(&servo);
    uint32_t capture_ms = 0U;
    if (!poll_settled_p0_frame(now_ms, &servo, MISSION_GRIPPER_CLOSE_MS, true, &capture_ms))
    {
        return;
    }

    vision_geo_eval_base_nav(&work_snap, &servo, now_ms, ctx.status.team_is_red,
                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &work_nav);
    if (!work_nav.own_base_seen)
    {
        ctx.scan_hit_frames = 0U;
        return;
    }

    /* 静止快检阶段若已直见近距贴地隔板，经 FOV 安全门控校验后再切正对/隔板对齐。 */
    if (!ctx.scan_spinning && work_nav.stage == VISION_BASE_STAGE_DIVIDER_GUIDED &&
        work_nav.divider_x_mm <= MISSION_DELIVER_ALIGN_ENTER_X_MM)
    {
        if (try_enter_align_fov_safe(work_nav.divider_x_mm, work_nav.divider_y_mm, false, now_ms))
        {
            return;
        }
    }

    float bearing_now = work_nav.own_base_bearing_deg;
    (void)motion_history_compensate_bearing(capture_ms, now_ms, work_nav.own_base_bearing_deg,
                                            &bearing_now);
    ctx.scan_bearing_deg = bearing_now;
    ctx.scan_hit_frames++;

    if (ctx.scan_hit_frames < DELIVER_SCAN_HIT_FRAMES)
    {
        return;
    }

    heading_get_status(&work_heading);
    const bool has_abs = work_heading.valid;
    const float abs_target =
        has_abs ? (work_heading.yaw_rad + bearing_now * DELIVER_DEG_TO_RAD) : 0.0f;

    if (ctx.scan_spinning)
    {
        chassis_brake_stop();
    }
    taskENTER_CRITICAL();
    ctx.status.state = DELIVER_SEARCH_ALIGN;
    ctx.status.state_enter_ms = now_ms;
    ctx.scan_has_abs_yaw = has_abs;
    ctx.scan_target_yaw_rad = abs_target;
    ctx.search_align_started = false;
    ctx.waiting_stop = false;
    taskEXIT_CRITICAL();
}

static void step_search_align(uint32_t now_ms)
{
    if (!ctx.search_align_started)
    {
        if (!require_wheels_released(now_ms))
        {
            return;
        }
        float turn_deg = ctx.scan_bearing_deg;
        if (ctx.scan_has_abs_yaw)
        {
            heading_get_status(&work_heading);
            if (work_heading.valid)
            {
                turn_deg = wrap_deg_180(
                    (ctx.scan_target_yaw_rad - work_heading.yaw_rad) * DELIVER_RAD_TO_DEG);
            }
        }
        if (fabsf(turn_deg) <= DELIVER_ALIGN_DEADBAND_DEG)
        {
            enter_return_approach(now_ms);
            return;
        }
        if (!chassis_start_turn(turn_deg))
        {
            publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        ctx.search_align_started = true;
        ctx.waiting_stop = false;
        return;
    }

    chassis_get_status(&work_chassis);
    if (work_chassis.mode != CHASSIS_IDLE)
    {
        return;
    }
    if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
    {
        publish_finish(DELIVER_RES_ABORTED, now_ms);
        return;
    }
    if (work_chassis.stop_reason != 1U)
    {
        publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    if (!require_wheels_released(now_ms))
    {
        return;
    }
    enter_return_approach(now_ms);
}

static void step_return_approach(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >= MISSION_DELIVER_APPROACH_TIMEOUT_MS)
    {
        trigger_abort_brake(DELIVER_RES_BASE_TIMEOUT, now_ms);
        return;
    }

    chassis_get_status(&work_chassis);
    if (work_chassis.mode == CHASSIS_IDLE &&
        (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U) &&
        (uint32_t)(now_ms - ctx.status.state_enter_ms) > 50U)
    {
        publish_finish(DELIVER_RES_ABORTED, now_ms);
        return;
    }

    /* 视觉断流、设备故障或持续收到过期帧时严禁继续盲刷 600 mm/s，立刻电制动停车。 */
    if (vision_link_lost_or_fault(now_ms))
    {
        trigger_abort_brake(DELIVER_RES_BASE_TIMEOUT, now_ms);
        return;
    }

    /* 仅在最新快照新鲜时允许续发 vw 运动命令；过期输入期间停止续期等待恢复或超时电制动。 */
    if (work_snap.fresh && (uint32_t)(now_ms - ctx.last_vw_ms) >= DELIVER_VW_REFRESH_MS)
    {
        if (!chassis_start_vw(ctx.approach_last_v, ctx.approach_last_omega, DELIVER_VW_CMD_MS))
        {
            trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        ctx.last_vw_ms = now_ms;
    }

    servo_status_t servo;
    servo_get_status(&servo);
    uint32_t capture_ms = 0U;
    if (!poll_settled_p0_frame(now_ms, &servo, MISSION_GRIPPER_CLOSE_MS, true, &capture_ms))
    {
        return;
    }

    /* 哨兵 1：蓝块走廊急停拦截。 */
    if (vision_geo_has_corridor_hazard(&work_snap, &servo, now_ms, VISION_MASK_BLUE_ONLY,
                                       VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
                                       MISSION_DELIVER_BLUE_CORRIDOR_X_MM,
                                       MISSION_DELIVER_BLUE_CORRIDOR_HALF_Y_MM, NULL))
    {
        trigger_abort_brake(DELIVER_RES_BLUE_HAZARD, now_ms);
        return;
    }

    vision_geo_eval_base_nav(&work_snap, &servo, now_ms, ctx.status.team_is_red,
                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &work_nav);

    /* 哨兵 2：对方基地禁区逼近急停。 */
    if (has_opp_base_hazard(&work_nav))
    {
        trigger_abort_brake(DELIVER_RES_OPP_BASE, now_ms);
        return;
    }

    if (!work_nav.own_base_seen)
    {
        ctx.approach_lost_frames++;
        if (ctx.approach_lost_frames >= DELIVER_APPROACH_LOST_FRAMES)
        {
            chassis_brake_stop();
            enter_search_scan(now_ms);
        }
        return;
    }
    ctx.approach_lost_frames = 0U;

    /* 检出归属本方基地框的贴地隔板：先在中远距黄金窗口建锚/刷新，再按 FOV 安全门控决定转正、继续收拢或先横移。 */
    float dx_now = 0.0f;
    bool has_divider_now = false;
    if (work_nav.stage == VISION_BASE_STAGE_DIVIDER_GUIDED)
    {
        try_update_base_yaw_anchor(&work_nav, capture_ms, now_ms, true);
        dx_now = work_nav.divider_x_mm;
        float dy_now = work_nav.divider_y_mm;
        (void)motion_history_compensate_point(capture_ms, now_ms, work_nav.divider_x_mm,
                                              work_nav.divider_y_mm, &dx_now, &dy_now);
        has_divider_now = true;
        if (try_enter_align_fov_safe(dx_now, dy_now, true, now_ms))
        {
            return;
        }
    }
    else
    {
        ctx.anchor_confirm_frames = 0U;
    }

    /* 远距本方基地框比例纠偏 + 近距分级降速：大基地框放大 (>=280 px / 贴边)、见近中距隔板或大方位偏角即降至 360 mm/s，防飞过头。 */
    const float raw_bearing =
        has_divider_now ? work_nav.divider_bearing_deg : work_nav.own_base_bearing_deg;
    float bearing = raw_bearing;
    (void)motion_history_compensate_bearing(capture_ms, now_ms, raw_bearing, &bearing);
    const float omega = clampf(MISSION_DELIVER_APPROACH_KP_DPS_PER_DEG * bearing,
                               -MISSION_DELIVER_APPROACH_MAX_OMEGA_DPS,
                               MISSION_DELIVER_APPROACH_MAX_OMEGA_DPS);
    const bool near_base =
        work_nav.own_base_lr_clipped ||
        work_nav.own_base_w_px >= MISSION_DELIVER_APPROACH_SLOW_BASE_W_PX ||
        (has_divider_now && dx_now <= MISSION_DELIVER_APPROACH_SLOW_X_MM);
    float v_cmd = MISSION_V_TRAVEL_MM_S;
    if (fabsf(bearing) > 25.0f)
    {
        v_cmd = 320.0f;
    }
    else if (near_base || fabsf(bearing) > MISSION_DELIVER_APPROACH_SLOW_BEARING_DEG)
    {
        v_cmd = MISSION_DELIVER_APPROACH_NEAR_V_MM_S;
    }
    ctx.approach_last_v = v_cmd;
    ctx.approach_last_omega = omega;
    if (chassis_start_vw(v_cmd, omega, DELIVER_VW_CMD_MS))
    {
        ctx.last_vw_ms = now_ms;
    }
}

static void step_square_turn(uint32_t now_ms)
{
    if (!ctx.square_turn_started)
    {
        if (!require_wheels_released(now_ms))
        {
            return;
        }
        heading_get_status(&work_heading);
        if (!work_heading.valid)
        {
            publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        const float delta_deg = wrap_deg_180(
            (ctx.square_target_yaw_rad - work_heading.yaw_rad) * DELIVER_RAD_TO_DEG);
        if (fabsf(delta_deg) <= MISSION_DELIVER_ANCHOR_BEARING_DEG)
        {
            enter_align_divider(false, now_ms);
            return;
        }
        if (!chassis_start_turn(delta_deg))
        {
            publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        ctx.square_turn_started = true;
        ctx.waiting_stop = false;
        return;
    }

    chassis_get_status(&work_chassis);
    if (work_chassis.mode != CHASSIS_IDLE)
    {
        return;
    }
    if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
    {
        publish_finish(DELIVER_RES_ABORTED, now_ms);
        return;
    }
    if (work_chassis.stop_reason != 1U)
    {
        publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    if (!require_wheels_released(now_ms))
    {
        return;
    }
    /* 转正停稳后一律先静止读 3 帧确认隔板在视野内且横偏合格，禁止盲目起跑。 */
    enter_align_divider(false, now_ms);
}

static void step_align_divider(uint32_t now_ms)
{
    /* 若已发起电制动等待释放（进入静态对齐前、或转正/绕正/平移/自愈前），必须优先完成释放交接，
     * 严禁被后方的超时分支抢先重复触发 chassis_brake_stop() 导致永久死锁和 H 桥长时短路制动。 */
    if (ctx.align_stopping_for_recover || ctx.align_stopping_for_square ||
        ctx.align_stopping_for_skew || ctx.align_stopping_for_shift ||
        ctx.align_wait_brake_release)
    {
        if (!require_wheels_released(now_ms))
        {
            return;
        }
        if (ctx.align_wait_brake_release)
        {
            ctx.align_wait_brake_release = false;
            ctx.status.state_enter_ms = now_ms;
            sync_last_frame(now_ms);
            return;
        }
        chassis_get_status(&work_chassis);
        commit_repush_bound_forward(fabsf(work_chassis.distance_mm));
        ctx.align_moving = false;
        if (ctx.align_stopping_for_recover)
        {
            ctx.align_stopping_for_recover = false;
            start_divider_recovery_backup(now_ms);
        }
        else if (ctx.align_stopping_for_square)
        {
            ctx.align_stopping_for_square = false;
            enter_align_or_square(false, false, now_ms);
        }
        else if (ctx.align_stopping_for_skew)
        {
            ctx.align_stopping_for_skew = false;
            start_skew_orbit_sequence(ctx.status.divider_x_mm, ctx.status.divider_rel_pos, now_ms);
        }
        else
        {
            ctx.align_stopping_for_shift = false;
            start_shift_sequence(ctx.status.divider_x_mm, ctx.status.lateral_err_mm, now_ms);
        }
        return;
    }

    if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >= MISSION_DELIVER_ALIGN_TIMEOUT_MS)
    {
        if (ctx.divider_recoveries < MISSION_DELIVER_MAX_DIV_RECOVERIES)
        {
            if (ctx.align_moving)
            {
                chassis_brake_stop();
                ctx.align_stopping_for_recover = true;
                ctx.waiting_stop = false;
            }
            else
            {
                start_divider_recovery_backup(now_ms);
            }
            return;
        }
        trigger_abort_brake(DELIVER_RES_DIVIDER_LOST, now_ms);
        return;
    }

    chassis_get_status(&work_chassis);
    if (ctx.align_moving)
    {
        if (vision_link_lost_or_fault(now_ms))
        {
            trigger_abort_brake(DELIVER_RES_DIVIDER_LOST, now_ms);
            return;
        }
        if (work_chassis.mode == CHASSIS_IDLE)
        {
            if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
            {
                publish_finish(DELIVER_RES_ABORTED, now_ms);
                return;
            }
            if (!ctx.align_cruise_restarting)
            {
                commit_repush_bound_forward(fabsf(work_chassis.distance_mm));
                ctx.align_cruise_restarting = true;
                ctx.waiting_stop = false;
            }
            if (!require_wheels_released(now_ms))
            {
                return;
            }
            ctx.align_cruise_restarting = false;
            if (!chassis_start_straight(MISSION_V_ALIGN_MM_S, DELIVER_ALIGN_CRUISE_MS, 0.0f))
            {
                publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
                return;
            }
            ctx.align_has_lock = false;
            ctx.align_samples = 0U;
            return;
        }

        /* 已有 3 帧稳态锁点且横偏合格（或已达最大平移上限）时，100 Hz 里程追踪在精确跨过 X_push_start 拍触发冲推。 */
        if (ctx.align_has_lock &&
            (fabsf(ctx.status.lateral_err_mm) <= MISSION_DELIVER_Y_TOL_MM ||
             ctx.status.shift_retries >= MISSION_DELIVER_MAX_SHIFTS))
        {
            const float x_div_est = ctx.align_x_ref_mm - fabsf(work_chassis.distance_mm);
            if (x_div_est <= ctx.cfg.x_push_start_mm)
            {
                start_push_sequence(x_div_est, now_ms);
                return;
            }
        }
    }

    servo_status_t servo;
    servo_get_status(&servo);
    uint32_t capture_ms = 0U;
    if (!poll_settled_p0_frame(now_ms, &servo, MISSION_GRIPPER_CLOSE_MS, true, &capture_ms))
    {
        return;
    }

    /* H2 蓝块走廊哨兵：冲推通道内见蓝块立刻急停，绝不把蓝块推入基地。 */
    const float blue_max_x =
        (ctx.align_has_lock && ctx.status.divider_x_mm > 100.0f)
            ? (ctx.status.divider_x_mm + 60.0f)
            : MISSION_DELIVER_BLUE_CORRIDOR_X_MM;
    if (vision_geo_has_corridor_hazard(&work_snap, &servo, now_ms, VISION_MASK_BLUE_ONLY,
                                       VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, blue_max_x,
                                       MISSION_DELIVER_PUSH_BLUE_HALF_Y_MM, NULL))
    {
        trigger_abort_brake(DELIVER_RES_BLUE_HAZARD, now_ms);
        return;
    }

    /* 反俯仰门控：仅在曝光时刻 capture_ms 处于静止或匀速稳态下采信贴地隔板坐标与 r 值，
     * 即使当前时刻车轮已停稳，也绝不采纳制动瞬间拍到的在途帧。 */
    if (!motion_history_was_steady_at(capture_ms))
    {
        return;
    }

    vision_geo_eval_base_nav(&work_snap, &servo, now_ms, ctx.status.team_is_red,
                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &work_nav);
    if (has_opp_base_hazard(&work_nav))
    {
        trigger_abort_brake(DELIVER_RES_OPP_BASE, now_ms);
        return;
    }

    if (work_nav.stage != VISION_BASE_STAGE_DIVIDER_GUIDED)
    {
        ctx.align_miss_frames++;
        if (ctx.align_miss_frames >= DELIVER_DIVIDER_LOST_FRAMES)
        {
            if (ctx.divider_recoveries < MISSION_DELIVER_MAX_DIV_RECOVERIES)
            {
                if (ctx.align_moving)
                {
                    chassis_brake_stop();
                    ctx.align_stopping_for_recover = true;
                    ctx.waiting_stop = false;
                }
                else
                {
                    start_divider_recovery_backup(now_ms);
                }
            }
            else
            {
                trigger_abort_brake(DELIVER_RES_DIVIDER_LOST, now_ms);
            }
        }
        return;
    }
    ctx.align_miss_frames = 0U;

    /* 正对基地开口（两级门槛 + 隔板窄度防斜视误锁，连续 2 帧）自动建锚/刷新 yaw_own_base。 */
    try_update_base_yaw_anchor(&work_nav, capture_ms, now_ms, false);

    /* 500 ms 延迟补偿：把 capture_ms 时刻的隔板地面坐标折算到 now_ms。 */
    float dx_now = work_nav.divider_x_mm;
    float dy_now = work_nav.divider_y_mm;
    (void)motion_history_compensate_point(capture_ms, now_ms, work_nav.divider_x_mm,
                                          work_nav.divider_y_mm, &dx_now, &dy_now);

    const float s_now = ctx.align_moving ? fabsf(work_chassis.distance_mm) : 0.0f;
    ctx.align_xref_buf[ctx.align_write_idx] = dx_now + s_now;
    ctx.align_y_buf[ctx.align_write_idx] = dy_now;
    ctx.align_r_valid_buf[ctx.align_write_idx] = work_nav.divider_rel_valid;
    ctx.align_r_buf[ctx.align_write_idx] = work_nav.divider_rel_pos;
    ctx.align_write_idx = (uint8_t)((ctx.align_write_idx + 1U) % MISSION_DELIVER_ALIGN_FRAMES);
    if (ctx.align_samples < MISSION_DELIVER_ALIGN_FRAMES)
    {
        ctx.align_samples++;
    }
    if (work_nav.divider_rel_valid)
    {
        ctx.status.divider_rel_pos = work_nav.divider_rel_pos;
    }
    if (ctx.align_samples < MISSION_DELIVER_ALIGN_FRAMES)
    {
        return;
    }

    float x_ref_med = median3f(ctx.align_xref_buf[0], ctx.align_xref_buf[1], ctx.align_xref_buf[2]);
    float x_div_now = x_ref_med - s_now;
    /* 补推期按世界固连先验上界钳位 x_div_now（自动随 s_now 递减），抵御残留块遮挡隔板底边。 */
    if (ctx.repush_bound_active)
    {
        const float x_upper_now = ctx.repush_x_upper_mm - s_now;
        if (x_div_now > x_upper_now)
        {
            x_div_now = x_upper_now;
            x_ref_med = ctx.repush_x_upper_mm;
        }
    }
    const float y_div_now = median3f(ctx.align_y_buf[0], ctx.align_y_buf[1], ctx.align_y_buf[2]);
    const bool r_all_valid =
        ctx.align_r_valid_buf[0] && ctx.align_r_valid_buf[1] && ctx.align_r_valid_buf[2];
    const float r_med = r_all_valid
                            ? median3f(ctx.align_r_buf[0], ctx.align_r_buf[1], ctx.align_r_buf[2])
                            : ctx.status.divider_rel_pos;

    /* 1) 对正基地保障 A：有 yaw_own_base 时若偏离 > 5°，先刹停转正，防止斜向对齐/顶坡。 */
    float anchor_yaw = 0.0f;
    heading_get_status(&work_heading);
    const bool has_anchor =
        work_heading.valid && motion_history_get_base_yaw_anchor(&anchor_yaw, NULL, NULL);
    if (has_anchor)
    {
        const float yaw_err_deg = fabsf(
            wrap_deg_180((anchor_yaw - work_heading.yaw_rad) * DELIVER_RAD_TO_DEG));
        if (yaw_err_deg > MISSION_DELIVER_SQUARE_RECHECK_DEG)
        {
            if (ctx.align_moving)
            {
                chassis_brake_stop();
                ctx.align_stopping_for_square = true;
                ctx.waiting_stop = false;
            }
            else
            {
                enter_align_or_square(false, false, now_ms);
            }
            return;
        }
    }
    /* 2) 对正基地保障 B：无 yaw_own_base 且 r 明显偏离 0.50（|r-0.50|>0.20）时先绕正再平移。 */
    else if (r_all_valid &&
             fabsf(r_med - 0.50f) > MISSION_DELIVER_SKEW_REL_MAX &&
             ctx.status.skew_retries < MISSION_DELIVER_MAX_SKEW_RETRIES)
    {
        taskENTER_CRITICAL();
        ctx.status.divider_x_mm = x_div_now;
        ctx.status.divider_y_mm = y_div_now;
        ctx.status.divider_rel_pos = r_med;
        taskEXIT_CRITICAL();
        if (ctx.align_moving)
        {
            chassis_brake_stop();
            ctx.align_stopping_for_skew = true;
            ctx.waiting_stop = false;
        }
        else
        {
            start_skew_orbit_sequence(x_div_now, r_med, now_ms);
        }
        return;
    }

    const vision_base_side_t slot_side =
        profile_slot_side(ctx.status.profile, ctx.status.team_is_red);
    const float y_off = profile_slot_y_offset(&ctx.cfg, ctx.status.profile);
    const float e_y = (slot_side == VISION_BASE_SIDE_LEFT) ? (y_div_now + y_off)
                                                           : (y_div_now - y_off);

    ctx.align_x_ref_mm = x_ref_med;
    ctx.align_y_mm = y_div_now;
    ctx.align_has_lock = true;

    taskENTER_CRITICAL();
    ctx.status.divider_x_mm = x_div_now;
    ctx.status.divider_y_mm = y_div_now;
    ctx.status.lateral_err_mm = e_y;
    taskEXIT_CRITICAL();

    /* 横偏超容差（|e_y| > 40 mm）：执行闭爪三步平移后静止重读确认。 */
    if (fabsf(e_y) > MISSION_DELIVER_Y_TOL_MM &&
        ctx.status.shift_retries < MISSION_DELIVER_MAX_SHIFTS)
    {
        if (ctx.align_moving)
        {
            chassis_brake_stop();
            ctx.align_stopping_for_shift = true;
            ctx.waiting_stop = false;
        }
        else
        {
            start_shift_sequence(x_div_now, e_y, now_ms);
        }
        return;
    }

    /* 横偏已合格（或已达最大平移次数）：若已到冲推起点直接冲推，否则启动 220 mm/s 匀速推进。 */
    if (x_div_now <= ctx.cfg.x_push_start_mm)
    {
        start_push_sequence(x_div_now, now_ms);
        return;
    }

    if (!ctx.align_moving)
    {
        if (!chassis_start_straight(MISSION_V_ALIGN_MM_S, DELIVER_ALIGN_CRUISE_MS, 0.0f))
        {
            publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        /* 从静止起跑时保留当前 3 帧静止锁定的 x_div_now 作为起点参考，防近距起步阶段丢帧漏触发。 */
        ctx.align_moving = true;
        ctx.align_x_ref_mm = x_div_now;
        ctx.align_has_lock = true;
        ctx.align_samples = 0U;
        ctx.align_write_idx = 0U;
    }
}

static void step_shift_turn(uint32_t now_ms)
{
    if (!ctx.shift_turn_started)
    {
        if (!require_wheels_released(now_ms))
        {
            return;
        }
        float turn_deg = ctx.shift_turn_deg;
        if (ctx.shift_has_abs_yaw)
        {
            heading_get_status(&work_heading);
            if (work_heading.valid)
            {
                turn_deg = wrap_deg_180(
                    (ctx.shift_target_yaw_rad - work_heading.yaw_rad) * DELIVER_RAD_TO_DEG);
            }
        }
        if (fabsf(turn_deg) <= 2.0f)
        {
            if (!chassis_start_straight(MISSION_DELIVER_SHIFT_V_MM_S, DELIVER_DRIVE_TIMEOUT_MS,
                                        ctx.shift_drive_mm))
            {
                publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
                return;
            }
            taskENTER_CRITICAL();
            ctx.status.state = DELIVER_SHIFT_DRIVE;
            ctx.status.state_enter_ms = now_ms;
            ctx.waiting_stop = false;
            taskEXIT_CRITICAL();
            return;
        }
        if (!chassis_start_turn(turn_deg))
        {
            publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        ctx.shift_turn_started = true;
        ctx.waiting_stop = false;
        return;
    }

    chassis_get_status(&work_chassis);
    if (work_chassis.mode != CHASSIS_IDLE)
    {
        return;
    }
    if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
    {
        publish_finish(DELIVER_RES_ABORTED, now_ms);
        return;
    }
    if (work_chassis.stop_reason != 1U)
    {
        publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    if (!require_wheels_released(now_ms))
    {
        return;
    }

    if (!chassis_start_straight(MISSION_DELIVER_SHIFT_V_MM_S, DELIVER_DRIVE_TIMEOUT_MS,
                                ctx.shift_drive_mm))
    {
        publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    taskENTER_CRITICAL();
    ctx.status.state = DELIVER_SHIFT_DRIVE;
    ctx.status.state_enter_ms = now_ms;
    ctx.waiting_stop = false;
    taskEXIT_CRITICAL();
}

static void step_shift_drive(uint32_t now_ms)
{
    chassis_get_status(&work_chassis);
    if (work_chassis.mode != CHASSIS_IDLE)
    {
        /* 前向侧翼横移/三步平移途中同样运行视觉失鲜监控与蓝块/对方基地哨兵，绝不盲行。 */
        if (!ctx.shift_backup_only)
        {
            if (vision_link_lost_or_fault(now_ms))
            {
                trigger_abort_brake(DELIVER_RES_DIVIDER_LOST, now_ms);
                return;
            }
            servo_status_t servo;
            servo_get_status(&servo);
            if (poll_settled_p0_frame(now_ms, &servo, MISSION_GRIPPER_CLOSE_MS, false, NULL))
            {
                if (vision_geo_has_corridor_hazard(&work_snap, &servo, now_ms, VISION_MASK_BLUE_ONLY,
                                                   VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
                                                   MISSION_DELIVER_BLUE_CORRIDOR_X_MM,
                                                   MISSION_DELIVER_BLUE_CORRIDOR_HALF_Y_MM, NULL))
                {
                    trigger_abort_brake(DELIVER_RES_BLUE_HAZARD, now_ms);
                    return;
                }
                vision_geo_eval_base_nav(&work_snap, &servo, now_ms, ctx.status.team_is_red,
                                         VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &work_nav);
                if (has_opp_base_hazard(&work_nav))
                {
                    trigger_abort_brake(DELIVER_RES_OPP_BASE, now_ms);
                    return;
                }
            }
        }
        return;
    }
    if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
    {
        publish_finish(DELIVER_RES_ABORTED, now_ms);
        return;
    }
    if (work_chassis.stop_reason != 1U)
    {
        publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    if (!require_wheels_released(now_ms))
    {
        return;
    }

    /* 补推期间若发生倒车或斜向平移，同步更新世界固连隔板距离先验上界；平行横移沿墙位移不改法向距。 */
    if (ctx.repush_bound_active)
    {
        const float moved = fabsf(work_chassis.distance_mm);
        if (ctx.shift_backup_only)
        {
            ctx.repush_x_upper_mm = clampf(ctx.repush_x_upper_mm + moved, 220.0f, 1100.0f);
        }
        else if (!ctx.shift_is_flank)
        {
            const float forward = moved * cosf(ctx.shift_turn_deg * DELIVER_DEG_TO_RAD);
            ctx.repush_x_upper_mm = clampf(ctx.repush_x_upper_mm - forward, 220.0f, 900.0f);
        }
    }

    if (ctx.shift_backup_only)
    {
        const bool to_scan = ctx.shift_recovery_to_scan;
        ctx.shift_recovery_to_scan = false;
        if (to_scan)
        {
            /* 回到全局搜索与回巢时清除旧局部上界，防 RETURN_APPROACH 前进后上界失步。 */
            ctx.repush_bound_active = false;
            enter_search_scan(now_ms);
        }
        else
        {
            enter_align_divider(false, now_ms);
        }
        return;
    }

    float restore_deg = ctx.shift_restore_deg;
    if (ctx.shift_has_abs_yaw)
    {
        heading_get_status(&work_heading);
        if (work_heading.valid)
        {
            restore_deg = wrap_deg_180(
                (ctx.shift_restore_yaw_rad - work_heading.yaw_rad) * DELIVER_RAD_TO_DEG);
        }
    }
    if (fabsf(restore_deg) <= 2.0f)
    {
        enter_align_divider(false, now_ms);
        return;
    }
    if (!chassis_start_turn(restore_deg))
    {
        publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    taskENTER_CRITICAL();
    ctx.status.state = DELIVER_SHIFT_RESTORE;
    ctx.status.state_enter_ms = now_ms;
    ctx.waiting_stop = false;
    taskEXIT_CRITICAL();
}

static void step_shift_restore(uint32_t now_ms)
{
    chassis_get_status(&work_chassis);
    if (work_chassis.mode != CHASSIS_IDLE)
    {
        return;
    }
    if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
    {
        publish_finish(DELIVER_RES_ABORTED, now_ms);
        return;
    }
    if (work_chassis.stop_reason != 1U)
    {
        publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    if (!require_wheels_released(now_ms))
    {
        return;
    }
    /* 三步平移回正停稳后，回到 ALIGN_DIVIDER 静止重读 3 帧确认。 */
    enter_align_divider(false, now_ms);
}

static void step_pushing(uint32_t now_ms)
{
    chassis_get_status(&work_chassis);
    if (work_chassis.mode != CHASSIS_IDLE)
    {
        return;
    }
    if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
    {
        publish_finish(DELIVER_RES_ABORTED, now_ms);
        return;
    }
    if (work_chassis.stop_reason != 1U && work_chassis.stop_reason != 2U)
    {
        trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }

    taskENTER_CRITICAL();
    ctx.status.state = DELIVER_PUSH_WAIT_STOP;
    ctx.status.state_enter_ms = now_ms;
    ctx.waiting_stop = false;
    taskEXIT_CRITICAL();
}

static void step_push_wait_stop(uint32_t now_ms)
{
    if (!require_wheels_released(now_ms))
    {
        return;
    }

    /* 等 chassis_step() 完成最终滑行距结算（最多 1 个 10 ms 拍），确保锁存完整 push_metrics 遥测。 */
    chassis_push_metrics_t metrics;
    chassis_get_push_metrics(&metrics);
    if (metrics.valid && !metrics.settled &&
        (uint32_t)(now_ms - ctx.status.state_enter_ms) < MISSION_DELIVER_WAIT_STOP_TIMEOUT_MS)
    {
        return;
    }

    /* 仅在双高主动电制动彻底停稳后锁存冲推遥测并松爪释放物块，严禁行进中提前张爪。 */
    (void)servo_set_gripper(SERVO_GRIPPER_OPEN);

    taskENTER_CRITICAL();
    ctx.status.push_metrics = metrics;
    ctx.status.state = DELIVER_RELEASE_OPEN;
    ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

static void step_release_open(uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);
    const bool settled =
        servo.gripper_state == SERVO_GRIPPER_OPEN &&
        is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_OPEN_MS, now_ms, now_ms);
    if (!settled && (uint32_t)(now_ms - ctx.status.state_enter_ms) < DELIVER_OPEN_TIMEOUT_MS)
    {
        return;
    }

    if (!chassis_start_straight(-MISSION_V_REVERSE_MM_S, DELIVER_DRIVE_TIMEOUT_MS,
                                MISSION_DELIVER_REVERSE_MM))
    {
        publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    taskENTER_CRITICAL();
    ctx.status.state = DELIVER_REVERSE_BACK;
    ctx.status.state_enter_ms = now_ms;
    ctx.waiting_stop = false;
    taskEXIT_CRITICAL();
}

static void step_reverse_back(uint32_t now_ms)
{
    chassis_get_status(&work_chassis);
    if (work_chassis.mode != CHASSIS_IDLE)
    {
        return;
    }
    if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
    {
        publish_finish(DELIVER_RES_ABORTED, now_ms);
        return;
    }
    if (work_chassis.stop_reason != 1U)
    {
        publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }

    ctx.last_reverse_moved_mm = fabsf(work_chassis.distance_mm);
    taskENTER_CRITICAL();
    ctx.status.state = DELIVER_WAIT_REV_STOP;
    ctx.status.state_enter_ms = now_ms;
    ctx.waiting_stop = false;
    taskEXIT_CRITICAL();
}

static void step_wait_rev_stop(uint32_t now_ms)
{
    if (!require_wheels_released(now_ms))
    {
        return;
    }

    sync_last_frame(now_ms);
    taskENTER_CRITICAL();
    ctx.status.state = DELIVER_VERIFY_DROP;
    ctx.status.state_enter_ms = now_ms;
    ctx.verify_samples = 0U;
    ctx.status.verify_in_slot_hits = 0U;
    ctx.status.verify_residual_hits = 0U;
    taskEXIT_CRITICAL();
}

static void start_turn_away_or_finish(uint32_t now_ms)
{
    /* 投递复核结束准备转身或返回前及时闭合夹爪；转身路径在 step_turn_away 中等闭爪到位再启动转向。 */
    (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
    if (!ctx.status.turn_away)
    {
        publish_finish(DELIVER_RES_OK, now_ms);
        return;
    }

    taskENTER_CRITICAL();
    ctx.status.state = DELIVER_TURN_AWAY;
    ctx.status.state_enter_ms = now_ms;
    ctx.turn_away_started = false;
    ctx.waiting_stop = false;
    taskEXIT_CRITICAL();
}

static void step_verify_drop(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >= MISSION_DELIVER_VERIFY_TIMEOUT_MS)
    {
        (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
        publish_finish(DELIVER_RES_VERIFY_FAILED, now_ms);
        return;
    }

    servo_status_t servo;
    servo_get_status(&servo);
    if (!poll_settled_p0_frame(now_ms, &servo, MISSION_GRIPPER_OPEN_MS, true, NULL))
    {
        return;
    }

    const vision_base_side_t slot_side =
        profile_slot_side(ctx.status.profile, ctx.status.team_is_red);
    const float y_off = profile_slot_y_offset(&ctx.cfg, ctx.status.profile);
    const uint8_t vmask = profile_verify_mask(ctx.status.profile, ctx.status.first_trip);
    const float fallback_div_x = estimate_post_reverse_divider_x_mm();

    vision_geo_eval_drop_verify(&work_snap, &servo, now_ms, ctx.status.team_is_red, slot_side,
                                y_off, ctx.cfg.residual_extra_x_mm,
                                MISSION_DELIVER_RESIDUAL_HALF_Y_MM,
                                MISSION_DELIVER_RAMP_HEIGHT_MM, fallback_div_x, vmask,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &work_drop);

    if (work_drop.residual_count > 0U)
    {
        ctx.status.verify_residual_hits++;
    }
    if (work_drop.in_slot_count > 0U)
    {
        ctx.status.verify_in_slot_hits++;
    }
    ctx.verify_samples++;

    if (ctx.verify_samples < MISSION_DELIVER_VERIFY_FRAMES)
    {
        return;
    }

    /* 1) 门口/30 mm 紫色围栏带有本趟类别残留：最多闭爪补推 1 次（仍严守 S_wheel_guard）。 */
    if (ctx.status.verify_residual_hits >= MISSION_DELIVER_VERIFY_MIN_HITS)
    {
        if (ctx.status.repush_count < MISSION_DELIVER_MAX_REPUSH)
        {
            (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
            taskENTER_CRITICAL();
            ctx.status.repush_count++;
            ctx.status.state = DELIVER_REPUSH_CLOSE;
            ctx.status.state_enter_ms = now_ms;
            taskEXIT_CRITICAL();
            return;
        }
        (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
        publish_finish(DELIVER_RES_VERIFY_FAILED, now_ms);
        return;
    }

    /* 2) 首趟硬校验：必须在目标物资半区内检出 green_cube（至少 2/3 帧）才置解锁标志。 */
    if (ctx.status.first_trip)
    {
        if (ctx.status.verify_in_slot_hits >= MISSION_DELIVER_VERIFY_MIN_HITS)
        {
            taskENTER_CRITICAL();
            ctx.status.first_trip_unlocked = true;
            taskEXIT_CRITICAL();
            start_turn_away_or_finish(now_ms);
        }
        else
        {
            (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
            publish_finish(DELIVER_RES_VERIFY_FAILED, now_ms);
        }
        return;
    }

    /* 3) 解锁后：门口与围栏带无残留即放行完成。 */
    start_turn_away_or_finish(now_ms);
}

static void step_repush_close(uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);
    const bool settled =
        servo.gripper_state == SERVO_GRIPPER_CLOSED &&
        is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_CLOSE_MS, now_ms, now_ms);
    if (!settled && (uint32_t)(now_ms - ctx.status.state_enter_ms) < DELIVER_CLOSE_TIMEOUT_MS)
    {
        return;
    }
    /* 依据首次推送停稳位置 + 实测倒车里程 + 25 mm 裕度锁定补推隔板距离先验上界，防短退虚估。 */
    ctx.repush_bound_active = true;
    ctx.repush_x_upper_mm =
        estimate_post_reverse_divider_x_mm() + MISSION_DELIVER_REPUSH_X_MARGIN_MM;

    enter_align_or_square(false, false, now_ms);
}

static void step_turn_away(uint32_t now_ms)
{
    if (!ctx.turn_away_started)
    {
        servo_status_t servo;
        servo_get_status(&servo);
        const bool grip_settled =
            servo.gripper_state == SERVO_GRIPPER_CLOSED &&
            is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_CLOSE_MS, now_ms, now_ms);
        if (!grip_settled)
        {
            if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >= DELIVER_CLOSE_TIMEOUT_MS)
            {
                publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            }
            return;
        }
        if (!require_wheels_released(now_ms))
        {
            return;
        }

        float delta_deg = 180.0f;
        float anchor_yaw = 0.0f;
        heading_get_status(&work_heading);
        if (work_heading.valid && motion_history_get_base_yaw_anchor(&anchor_yaw, NULL, NULL))
        {
            const float target_rad = anchor_yaw + DELIVER_PI;
            delta_deg = wrap_deg_180((target_rad - work_heading.yaw_rad) * DELIVER_RAD_TO_DEG);
        }
        if (fabsf(delta_deg) <= 2.0f)
        {
            publish_finish(DELIVER_RES_OK, now_ms);
            return;
        }
        if (!chassis_start_turn(delta_deg))
        {
            publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        ctx.turn_away_started = true;
        ctx.waiting_stop = false;
        return;
    }

    chassis_get_status(&work_chassis);
    if (work_chassis.mode != CHASSIS_IDLE)
    {
        return;
    }
    if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
    {
        publish_finish(DELIVER_RES_ABORTED, now_ms);
        return;
    }
    if (work_chassis.stop_reason != 1U)
    {
        publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    if (!require_wheels_released(now_ms))
    {
        return;
    }
    publish_finish(DELIVER_RES_OK, now_ms);
}

static void step_wait_abort_stop(uint32_t now_ms)
{
    if (wait_wheels_released(now_ms) == WHEEL_REL_WAITING)
    {
        return;
    }
    publish_finish(ctx.pending_result, now_ms);
}

void mission_deliver_init(void)
{
    taskENTER_CRITICAL();
    memset(&ctx, 0, sizeof(ctx));
    ctx.cfg = default_config();
    taskEXIT_CRITICAL();
}

bool mission_deliver_start(mission_deliver_profile_t profile, bool team_is_red, bool first_trip,
                           bool skip_search, bool turn_away, uint32_t now_ms)
{
    if ((unsigned)profile > (unsigned)DELIVER_PROFILE_CASUALTY)
    {
        return false;
    }
    if (first_trip && profile != DELIVER_PROFILE_SUPPLY)
    {
        return false;
    }
    if (!heading_valid() || approach_p0_is_active() || capture_p1_is_active())
    {
        return false;
    }

    chassis_status_t ch;
    chassis_get_status(&ch);
    if (ch.mode != CHASSIS_IDLE)
    {
        return false;
    }

    taskENTER_CRITICAL();
    if (ctx.status.state != DELIVER_IDLE)
    {
        taskEXIT_CRITICAL();
        return false;
    }
    const mission_deliver_config_t saved_cfg = ctx.cfg;
    memset(&ctx, 0, sizeof(ctx));
    ctx.cfg = saved_cfg;
    ctx.status.state = DELIVER_PREPARE;
    ctx.status.result = DELIVER_RES_NONE;
    ctx.status.profile = profile;
    ctx.status.team_is_red = team_is_red;
    ctx.status.first_trip = first_trip;
    ctx.status.skip_search = skip_search;
    ctx.status.turn_away = turn_away;
    ctx.status.state_enter_ms = now_ms;
    ctx.start_ms = now_ms;
    taskEXIT_CRITICAL();

    /* 切 P0 搜寻位并保持闭爪，等待稳态后进入 H1 搜索或 H2 对齐。 */
    servo_status_t servo;
    servo_get_status(&servo);
    if (servo.gimbal_pose != SERVO_GIMBAL_SEARCH)
    {
        (void)servo_set_gimbal(SERVO_GIMBAL_SEARCH);
    }
    if (servo.gripper_state != SERVO_GRIPPER_CLOSED)
    {
        (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
    }
    return true;
}

void mission_deliver_abort(void)
{
    bool need_brake = false;
    taskENTER_CRITICAL();
    if (ctx.status.state != DELIVER_IDLE)
    {
        ctx.pending_result = DELIVER_RES_ABORTED;
        ctx.abort_requested = true;
        need_brake = (ctx.status.state == DELIVER_SEARCH_ANCHOR_TURN ||
                      ctx.status.state == DELIVER_SEARCH_SCAN ||
                      ctx.status.state == DELIVER_SEARCH_ALIGN ||
                      ctx.status.state == DELIVER_RETURN_APPROACH ||
                      ctx.status.state == DELIVER_SQUARE_TURN ||
                      ctx.status.state == DELIVER_ALIGN_DIVIDER ||
                      ctx.status.state == DELIVER_SHIFT_TURN ||
                      ctx.status.state == DELIVER_SHIFT_DRIVE ||
                      ctx.status.state == DELIVER_SHIFT_RESTORE ||
                      ctx.status.state == DELIVER_PUSHING ||
                      ctx.status.state == DELIVER_REVERSE_BACK ||
                      ctx.status.state == DELIVER_TURN_AWAY);
    }
    taskEXIT_CRITICAL();

    if (need_brake)
    {
        chassis_brake_stop();
    }
}

void mission_deliver_step(uint32_t now_ms)
{
    taskENTER_CRITICAL();
    const mission_deliver_state_t state = ctx.status.state;
    const bool abort_req = ctx.abort_requested;
    if (state != DELIVER_IDLE)
    {
        ctx.status.elapsed_ms = now_ms - ctx.start_ms;
    }
    taskEXIT_CRITICAL();

    if (state == DELIVER_IDLE)
    {
        return;
    }

    if (abort_req)
    {
        const bool moving = (state == DELIVER_SEARCH_ANCHOR_TURN ||
                             state == DELIVER_SEARCH_SCAN ||
                             state == DELIVER_SEARCH_ALIGN ||
                             state == DELIVER_RETURN_APPROACH ||
                             state == DELIVER_SQUARE_TURN ||
                             state == DELIVER_ALIGN_DIVIDER ||
                             state == DELIVER_SHIFT_TURN ||
                             state == DELIVER_SHIFT_DRIVE ||
                             state == DELIVER_SHIFT_RESTORE ||
                             state == DELIVER_PUSHING ||
                             state == DELIVER_PUSH_WAIT_STOP ||
                             state == DELIVER_REVERSE_BACK ||
                             state == DELIVER_WAIT_REV_STOP ||
                             state == DELIVER_TURN_AWAY ||
                             state == DELIVER_WAIT_ABORT_STOP);
        if (moving)
        {
            chassis_brake_stop();
            taskENTER_CRITICAL();
            ctx.status.state = DELIVER_WAIT_ABORT_STOP;
            ctx.status.state_enter_ms = now_ms;
            ctx.pending_result = DELIVER_RES_ABORTED;
            ctx.abort_requested = false;
            ctx.waiting_stop = false;
            taskEXIT_CRITICAL();
        }
        else
        {
            publish_finish(DELIVER_RES_ABORTED, now_ms);
        }
        return;
    }

    switch (state)
    {
    case DELIVER_PREPARE:
        step_prepare(now_ms);
        break;
    case DELIVER_SEARCH_ANCHOR_TURN:
        step_search_anchor_turn(now_ms);
        break;
    case DELIVER_SEARCH_SCAN:
        step_search_scan(now_ms);
        break;
    case DELIVER_SEARCH_ALIGN:
        step_search_align(now_ms);
        break;
    case DELIVER_RETURN_APPROACH:
        step_return_approach(now_ms);
        break;
    case DELIVER_SQUARE_TURN:
        step_square_turn(now_ms);
        break;
    case DELIVER_ALIGN_DIVIDER:
        step_align_divider(now_ms);
        break;
    case DELIVER_SHIFT_TURN:
        step_shift_turn(now_ms);
        break;
    case DELIVER_SHIFT_DRIVE:
        step_shift_drive(now_ms);
        break;
    case DELIVER_SHIFT_RESTORE:
        step_shift_restore(now_ms);
        break;
    case DELIVER_PUSHING:
        step_pushing(now_ms);
        break;
    case DELIVER_PUSH_WAIT_STOP:
        step_push_wait_stop(now_ms);
        break;
    case DELIVER_RELEASE_OPEN:
        step_release_open(now_ms);
        break;
    case DELIVER_REVERSE_BACK:
        step_reverse_back(now_ms);
        break;
    case DELIVER_WAIT_REV_STOP:
        step_wait_rev_stop(now_ms);
        break;
    case DELIVER_VERIFY_DROP:
        step_verify_drop(now_ms);
        break;
    case DELIVER_REPUSH_CLOSE:
        step_repush_close(now_ms);
        break;
    case DELIVER_TURN_AWAY:
        step_turn_away(now_ms);
        break;
    case DELIVER_WAIT_ABORT_STOP:
        step_wait_abort_stop(now_ms);
        break;
    default:
        break;
    }
}

bool mission_deliver_is_active(void)
{
    taskENTER_CRITICAL();
    const bool active = (ctx.status.state != DELIVER_IDLE);
    taskEXIT_CRITICAL();
    return active;
}

void mission_deliver_get_status(mission_deliver_status_t *out)
{
    if (out == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *out = ctx.status;
    taskEXIT_CRITICAL();
}

void mission_deliver_get_config(mission_deliver_config_t *out)
{
    if (out == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *out = ctx.cfg;
    taskEXIT_CRITICAL();
}

bool mission_deliver_set_config(const mission_deliver_config_t *cfg)
{
    if (!config_valid(cfg))
    {
        return false;
    }
    taskENTER_CRITICAL();
    ctx.cfg = *cfg;
    taskEXIT_CRITICAL();
    return true;
}

const char *mission_deliver_profile_name(mission_deliver_profile_t profile)
{
    switch (profile)
    {
    case DELIVER_PROFILE_SUPPLY:
        return "SUPPLY";
    case DELIVER_PROFILE_PYRAMID:
        return "PYRAMID";
    case DELIVER_PROFILE_CASUALTY:
        return "CASUALTY";
    default:
        return "UNKNOWN";
    }
}

const char *mission_deliver_state_name(mission_deliver_state_t state)
{
    switch (state)
    {
    case DELIVER_IDLE:
        return "IDLE";
    case DELIVER_PREPARE:
        return "PREPARE";
    case DELIVER_SEARCH_ANCHOR_TURN:
        return "ANCHOR_TURN";
    case DELIVER_SEARCH_SCAN:
        return "SEARCH_SCAN";
    case DELIVER_SEARCH_ALIGN:
        return "SEARCH_ALIGN";
    case DELIVER_RETURN_APPROACH:
        return "RETURN_APP";
    case DELIVER_SQUARE_TURN:
        return "SQUARE_TURN";
    case DELIVER_ALIGN_DIVIDER:
        return "ALIGN_DIV";
    case DELIVER_SHIFT_TURN:
        return "SHIFT_TURN";
    case DELIVER_SHIFT_DRIVE:
        return "SHIFT_DRIVE";
    case DELIVER_SHIFT_RESTORE:
        return "SHIFT_REST";
    case DELIVER_PUSHING:
        return "PUSHING";
    case DELIVER_PUSH_WAIT_STOP:
        return "PUSH_STOP";
    case DELIVER_RELEASE_OPEN:
        return "REL_OPEN";
    case DELIVER_REVERSE_BACK:
        return "REV_BACK";
    case DELIVER_WAIT_REV_STOP:
        return "REV_STOP";
    case DELIVER_VERIFY_DROP:
        return "VERIFY_DROP";
    case DELIVER_REPUSH_CLOSE:
        return "REPUSH_CLS";
    case DELIVER_TURN_AWAY:
        return "TURN_AWAY";
    case DELIVER_WAIT_ABORT_STOP:
        return "ABORT_STOP";
    default:
        return "UNKNOWN";
    }
}

const char *mission_deliver_result_name(mission_deliver_result_t result)
{
    switch (result)
    {
    case DELIVER_RES_NONE:
        return "NONE";
    case DELIVER_RES_OK:
        return "OK";
    case DELIVER_RES_ABORTED:
        return "ABORTED";
    case DELIVER_RES_BLUE_HAZARD:
        return "BLUE_HAZARD";
    case DELIVER_RES_OPP_BASE:
        return "OPP_BASE";
    case DELIVER_RES_BASE_TIMEOUT:
        return "BASE_TIMEOUT";
    case DELIVER_RES_DIVIDER_LOST:
        return "DIVIDER_LOST";
    case DELIVER_RES_VERIFY_FAILED:
        return "VERIFY_FAILED";
    case DELIVER_RES_CHASSIS_ERR:
        return "CHASSIS_ERR";
    default:
        return "UNKNOWN";
    }
}
