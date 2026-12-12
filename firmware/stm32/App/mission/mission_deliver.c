#include "mission_deliver_internal.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

mission_deliver_ctx_t deliver_ctx;
mission_deliver_work_t deliver_work;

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
        .wheel_safe_mm = MISSION_DELIVER_WHEEL_SAFE_MM,
        .scan_omega_dps = MISSION_DELIVER_SCAN_OMEGA_DPS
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
        !isfinite(c->wheel_safe_mm) || c->wheel_safe_mm < 40.0f || c->wheel_safe_mm > 200.0f ||
        !isfinite(c->scan_omega_dps) || c->scan_omega_dps < 30.0f || c->scan_omega_dps > 130.0f)
    {
        return false;
    }
    return true;
}

float deliver_estimate_post_reverse_divider_x_mm(void)
{
    const float guard_offset = MISSION_DELIVER_RAMP_WIDTH_MM + deliver_ctx.cfg.wheel_safe_mm;
    const float prev_stop_offset = (deliver_ctx.cfg.x_stop_offset_mm > guard_offset)
                                       ? deliver_ctx.cfg.x_stop_offset_mm
                                       : guard_offset;
    const float rev_mm = (deliver_ctx.last_reverse_moved_mm > 20.0f)
                             ? deliver_ctx.last_reverse_moved_mm
                             : MISSION_DELIVER_REVERSE_MM;
    return prev_stop_offset + rev_mm;
}

vision_base_side_t deliver_profile_slot_side(mission_deliver_profile_t profile, bool team_is_red)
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

float deliver_profile_slot_y_offset(const mission_deliver_config_t *cfg,
                                    mission_deliver_profile_t profile)
{
    return (profile == DELIVER_PROFILE_CASUALTY) ? cfg->y_casualty_mm : cfg->y_supply_mm;
}

uint8_t deliver_profile_verify_mask(mission_deliver_profile_t profile, bool first_trip)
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

static bool deliver_state_is_moving(mission_deliver_state_t state, bool include_wait_states)
{
    switch (state)
    {
    case DELIVER_SEARCH_ANCHOR_TURN:
    case DELIVER_SEARCH_SCAN:
    case DELIVER_SEARCH_ALIGN:
    case DELIVER_RETURN_APPROACH:
    case DELIVER_SQUARE_TURN:
    case DELIVER_ALIGN_DIVIDER:
    case DELIVER_SHIFT_TURN:
    case DELIVER_SHIFT_DRIVE:
    case DELIVER_SHIFT_RESTORE:
    case DELIVER_PUSHING:
    case DELIVER_REVERSE_BACK:
    case DELIVER_TURN_AWAY:
        return true;
    case DELIVER_PUSH_WAIT_STOP:
    case DELIVER_WAIT_ABORT_STOP:
        return include_wait_states;
    default:
        return false;
    }
}

void deliver_enter_state(mission_deliver_state_t state, uint32_t now_ms)
{
    taskENTER_CRITICAL();
    deliver_ctx.status.state = state;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

void deliver_publish_finish(mission_deliver_result_t result, uint32_t now_ms)
{
    taskENTER_CRITICAL();
    deliver_ctx.status.state = DELIVER_IDLE;
    deliver_ctx.status.result = result;
    deliver_ctx.status.elapsed_ms = now_ms - deliver_ctx.start_ms;
    deliver_ctx.pending_result = DELIVER_RES_NONE;
    deliver_ctx.abort_requested = false;
    deliver_ctx.wheel_wait.waiting = false;
    mission_owner_release(MISSION_OWNER_DELIVER);
    taskEXIT_CRITICAL();
}

bool deliver_require_wheels_released(uint32_t now_ms)
{
    const mission_wheel_release_t rel =
        mission_wait_wheels_released(&deliver_ctx.wheel_wait, now_ms,
                                     MISSION_WAIT_STOP_TIMEOUT_MS,
                                     &deliver_work.chassis, &deliver_work.wheel);
    if (rel == MISSION_WHEEL_READY)
    {
        return true;
    }
    if (rel == MISSION_WHEEL_TIMEOUT)
    {
        deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
    }
    return false;
}

bool deliver_poll_motion_done(bool allow_timeout, uint32_t now_ms)
{
    chassis_get_status(&deliver_work.chassis);
    const mission_chassis_outcome_t outcome = mission_chassis_check_done(&deliver_work.chassis);
    if (outcome == MISSION_CHASSIS_RUNNING)
    {
        return false;
    }
    if (outcome == MISSION_CHASSIS_ABORTED)
    {
        deliver_publish_finish(DELIVER_RES_ABORTED, now_ms);
        return false;
    }
    if (outcome != MISSION_CHASSIS_DONE && !(allow_timeout && outcome == MISSION_CHASSIS_TIMEOUT))
    {
        deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return false;
    }
    return deliver_require_wheels_released(now_ms);
}

void deliver_trigger_abort_brake(mission_deliver_result_t result, uint32_t now_ms)
{
    chassis_brake_stop();
    taskENTER_CRITICAL();
    deliver_ctx.status.state = DELIVER_WAIT_ABORT_STOP;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.pending_result = result;
    deliver_ctx.abort_requested = false;
    deliver_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

bool deliver_wait_gripper_settled(servo_gripper_state_t req_state, uint32_t wait_ms,
                                  uint32_t timeout_ms, bool fail_on_timeout, uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);
    if (servo.gripper_state == req_state &&
        mission_is_settled_at(servo.gripper_changed_ms, wait_ms, now_ms, now_ms))
    {
        return true;
    }
    if ((uint32_t)(now_ms - deliver_ctx.status.state_enter_ms) >= timeout_ms)
    {
        if (fail_on_timeout)
        {
            deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            return false;
        }
        return true;
    }
    return false;
}

bool deliver_get_anchor_yaw_err_deg(float *out_anchor_yaw, float *out_delta_deg)
{
    float anchor_yaw = 0.0f;
    heading_get_status(&deliver_work.heading);
    if (!deliver_work.heading.valid ||
        !motion_history_get_base_yaw_anchor(&anchor_yaw, NULL, NULL))
    {
        return false;
    }
    if (out_anchor_yaw != NULL)
    {
        *out_anchor_yaw = anchor_yaw;
    }
    if (out_delta_deg != NULL)
    {
        *out_delta_deg =
            mission_wrap_deg_180((anchor_yaw - deliver_work.heading.yaw_rad) * MISSION_RAD_TO_DEG);
    }
    return true;
}

void deliver_turn_prepare(mission_deliver_state_t state, bool has_abs_yaw, bool require_heading,
                          float target_yaw_rad, float fallback_deg, float deadband_deg,
                          bool already_started, uint32_t now_ms)
{
    deliver_ctx.turn_plan = (deliver_turn_plan_t){
        .started = already_started,
        .has_abs_yaw = has_abs_yaw,
        .require_heading = require_heading,
        .target_yaw_rad = target_yaw_rad,
        .fallback_deg = fallback_deg,
        .deadband_deg = deadband_deg
    };
    deliver_enter_state(state, now_ms);
}

bool deliver_step_turn_plan(uint32_t now_ms)
{
    deliver_turn_plan_t *plan = &deliver_ctx.turn_plan;
    if (!plan->started)
    {
        if (!deliver_require_wheels_released(now_ms))
        {
            return false;
        }
        float turn_deg = plan->fallback_deg;
        if (plan->has_abs_yaw)
        {
            heading_get_status(&deliver_work.heading);
            if (!deliver_work.heading.valid)
            {
                if (plan->require_heading)
                {
                    deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
                    return false;
                }
            }
            else
            {
                turn_deg = mission_compute_turn_deg(true, plan->target_yaw_rad, plan->fallback_deg,
                                                    true, deliver_work.heading.yaw_rad);
            }
        }
        if (fabsf(turn_deg) <= plan->deadband_deg)
        {
            return true;
        }
        if (!chassis_start_turn(turn_deg))
        {
            deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            return false;
        }
        plan->started = true;
        return false;
    }
    return deliver_poll_motion_done(false, now_ms);
}

/* 复用单次快照完成新帧校验、蓝块走廊、可选反俯仰门控与对方基地拦截（消除同拍双拷贝与 3 处哨兵复制）。 */
bool deliver_poll_frame_and_guard(uint32_t now_ms, float blue_max_x_mm, float blue_half_y_mm,
                                  bool allow_empty, bool check_steady, bool eval_base,
                                  uint32_t *out_capture_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);
    if (servo.gimbal_pose != SERVO_GIMBAL_SEARCH || !deliver_work.snap.fresh)
    {
        return false;
    }
    if (deliver_work.snap.link_state != VISION_LINK_OK_TARGETS &&
        !(allow_empty && deliver_work.snap.link_state == VISION_LINK_OK_EMPTY))
    {
        return false;
    }
    const uint32_t capture_ms = motion_history_estimate_capture_ms(now_ms, &deliver_work.snap);
    if (!mission_is_settled_at(servo.gimbal_changed_ms, VISION_GIMBAL_SETTLE_MS, capture_ms,
                               now_ms) ||
        !mission_is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_CLOSE_MS, capture_ms,
                               now_ms))
    {
        return false;
    }
    if (!mission_frame_accept_new(&deliver_ctx.frame, &deliver_work.snap))
    {
        return false;
    }
    if (blue_max_x_mm > 0.0f && blue_half_y_mm > 0.0f &&
        vision_geo_has_corridor_hazard(&deliver_work.snap, &servo, now_ms, VISION_MASK_BLUE_ONLY,
                                       VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, blue_max_x_mm,
                                       blue_half_y_mm, NULL))
    {
        deliver_trigger_abort_brake(DELIVER_RES_BLUE_HAZARD, now_ms);
        return false;
    }
    if (check_steady && !motion_history_was_steady_at(capture_ms))
    {
        return false;
    }
    if (eval_base)
    {
        vision_geo_eval_base_nav(&deliver_work.snap, &servo, now_ms, deliver_ctx.status.team_is_red,
                                 VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &deliver_work.nav);
        if (mission_has_opp_base_hazard(&deliver_work.nav))
        {
            deliver_trigger_abort_brake(DELIVER_RES_OPP_BASE, now_ms);
            return false;
        }
    }
    if (out_capture_ms != NULL)
    {
        *out_capture_ms = capture_ms;
    }
    return true;
}

void deliver_repush_bound_init(float upper_mm)
{
    deliver_ctx.repush_bound_active = true;
    deliver_ctx.repush_x_upper_mm = upper_mm;
}

void deliver_repush_bound_advance(float moved_mm)
{
    if (deliver_ctx.repush_bound_active && isfinite(moved_mm) && moved_mm > 0.0f)
    {
        deliver_ctx.repush_x_upper_mm =
            mission_clampf(deliver_ctx.repush_x_upper_mm - moved_mm, 180.0f, 900.0f);
    }
}

void deliver_repush_bound_retreat(float backed_mm)
{
    if (deliver_ctx.repush_bound_active && isfinite(backed_mm) && backed_mm > 0.0f)
    {
        deliver_ctx.repush_x_upper_mm =
            mission_clampf(deliver_ctx.repush_x_upper_mm + backed_mm, 180.0f, 1100.0f);
    }
}

float deliver_repush_bound_clamp(float x_div_mm, float s_moved_mm, float *inout_x_ref_mm)
{
    if (!deliver_ctx.repush_bound_active)
    {
        return x_div_mm;
    }
    const float x_upper_now = deliver_ctx.repush_x_upper_mm - s_moved_mm;
    if (x_div_mm > x_upper_now)
    {
        if (inout_x_ref_mm != NULL)
        {
            *inout_x_ref_mm = deliver_ctx.repush_x_upper_mm;
        }
        return x_upper_now;
    }
    return x_div_mm;
}

void deliver_repush_bound_clear(void)
{
    deliver_ctx.repush_bound_active = false;
}

void mission_deliver_init(void)
{
    taskENTER_CRITICAL();
    memset(&deliver_ctx, 0, sizeof(deliver_ctx));
    deliver_ctx.cfg = default_config();
    mission_owner_release(MISSION_OWNER_DELIVER);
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
    if (!heading_valid())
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
    if (deliver_ctx.status.state != DELIVER_IDLE ||
        !mission_owner_try_acquire(MISSION_OWNER_DELIVER))
    {
        taskEXIT_CRITICAL();
        return false;
    }
    const mission_deliver_config_t saved_cfg = deliver_ctx.cfg;
    memset(&deliver_ctx, 0, sizeof(deliver_ctx));
    deliver_ctx.cfg = saved_cfg;
    deliver_ctx.status.state = DELIVER_PREPARE;
    deliver_ctx.status.result = DELIVER_RES_NONE;
    deliver_ctx.status.profile = profile;
    deliver_ctx.status.team_is_red = team_is_red;
    deliver_ctx.status.first_trip = first_trip;
    deliver_ctx.status.skip_search = skip_search;
    deliver_ctx.status.turn_away = turn_away;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.start_ms = now_ms;
    taskEXIT_CRITICAL();

    /* 切 P0 搜寻位并保持闭爪，等待稳态后进入 H1 搜索或 H2 对齐。 */
    mission_servo_prepare(SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    return true;
}

void mission_deliver_abort(void)
{
    bool need_brake = false;
    taskENTER_CRITICAL();
    if (deliver_ctx.status.state != DELIVER_IDLE)
    {
        deliver_ctx.pending_result = DELIVER_RES_ABORTED;
        deliver_ctx.abort_requested = true;
        need_brake = deliver_state_is_moving(deliver_ctx.status.state, false);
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
    const mission_deliver_state_t state = deliver_ctx.status.state;
    const bool abort_req = deliver_ctx.abort_requested;
    if (state != DELIVER_IDLE)
    {
        deliver_ctx.status.elapsed_ms = now_ms - deliver_ctx.start_ms;
    }
    taskEXIT_CRITICAL();

    if (state == DELIVER_IDLE)
    {
        return;
    }

    if (abort_req)
    {
        if (deliver_state_is_moving(state, true))
        {
            deliver_trigger_abort_brake(DELIVER_RES_ABORTED, now_ms);
        }
        else
        {
            deliver_publish_finish(DELIVER_RES_ABORTED, now_ms);
        }
        return;
    }

    switch (state)
    {
    case DELIVER_PREPARE:
        deliver_step_prepare(now_ms);
        break;
    case DELIVER_SEARCH_ANCHOR_TURN:
        deliver_step_search_anchor_turn(now_ms);
        break;
    case DELIVER_SEARCH_SCAN:
        deliver_step_search_scan(now_ms);
        break;
    case DELIVER_SEARCH_ALIGN:
        deliver_step_search_align(now_ms);
        break;
    case DELIVER_RETURN_APPROACH:
        deliver_step_return_approach(now_ms);
        break;
    case DELIVER_SQUARE_TURN:
        deliver_step_square_turn(now_ms);
        break;
    case DELIVER_ALIGN_DIVIDER:
        deliver_step_align_divider(now_ms);
        break;
    case DELIVER_SHIFT_TURN:
        deliver_step_shift_turn(now_ms);
        break;
    case DELIVER_SHIFT_DRIVE:
        deliver_step_shift_drive(now_ms);
        break;
    case DELIVER_SHIFT_RESTORE:
        deliver_step_shift_restore(now_ms);
        break;
    case DELIVER_PUSHING:
        deliver_step_pushing(now_ms);
        break;
    case DELIVER_PUSH_WAIT_STOP:
        deliver_step_push_wait_stop(now_ms);
        break;
    case DELIVER_RELEASE_OPEN:
        deliver_step_release_open(now_ms);
        break;
    case DELIVER_REVERSE_BACK:
        deliver_step_reverse_back(now_ms);
        break;
    case DELIVER_VERIFY_DROP:
        deliver_step_verify_drop(now_ms);
        break;
    case DELIVER_REPUSH_CLOSE:
        deliver_step_repush_close(now_ms);
        break;
    case DELIVER_TURN_AWAY:
        deliver_step_turn_away(now_ms);
        break;
    case DELIVER_WAIT_ABORT_STOP:
        deliver_step_wait_abort_stop(now_ms);
        break;
    default:
        break;
    }
}

bool mission_deliver_is_active(void)
{
    taskENTER_CRITICAL();
    const bool active = (deliver_ctx.status.state != DELIVER_IDLE);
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
    *out = deliver_ctx.status;
    taskEXIT_CRITICAL();
}

void mission_deliver_get_config(mission_deliver_config_t *out)
{
    if (out == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *out = deliver_ctx.cfg;
    taskEXIT_CRITICAL();
}

bool mission_deliver_set_config(const mission_deliver_config_t *cfg)
{
    if (!config_valid(cfg))
    {
        return false;
    }
    taskENTER_CRITICAL();
    deliver_ctx.cfg = *cfg;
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
