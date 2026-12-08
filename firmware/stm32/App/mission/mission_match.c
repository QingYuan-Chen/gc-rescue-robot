#include "mission_match_internal.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define MATCH_RETRY_BACK_MM 180.0f
#define MATCH_RETRY_DRIVE_TIMEOUT_MS 2500U
#define MATCH_MAX_DELIVER_RETRIES 2U

mission_match_ctx_t match_ctx;
mission_match_work_t match_work;

static mission_match_config_t default_config(void)
{
    return (mission_match_config_t){
        .match_duration_ms = MISSION_MATCH_DURATION_MS,
        .scan_omega_dps = MISSION_MATCH_SCAN_OMEGA_DPS,
        .repos_v_mm_s = MISSION_MATCH_REPOS_V_MM_S,
        .repos_dist_mm = MISSION_MATCH_REPOS_DIST_MM,
        .p_deliver_black = MISSION_UNLOCKED_P_DELIVER_BLACK,
        .stall_enable = true
    };
}

static bool config_valid(const mission_match_config_t *c)
{
    if (c == NULL)
    {
        return false;
    }
    return c->match_duration_ms >= MISSION_MATCH_DURATION_MIN_MS &&
           c->match_duration_ms <= MISSION_MATCH_DURATION_MAX_MS &&
           isfinite(c->scan_omega_dps) && c->scan_omega_dps >= 15.0f &&
           c->scan_omega_dps <= 90.0f &&
           isfinite(c->repos_v_mm_s) && c->repos_v_mm_s >= 150.0f &&
           c->repos_v_mm_s <= CHASSIS_MAX_LINEAR_SPEED_MM_S &&
           isfinite(c->repos_dist_mm) && c->repos_dist_mm >= 150.0f &&
           c->repos_dist_mm <= 900.0f &&
           isfinite(c->p_deliver_black) && c->p_deliver_black >= 0.2f &&
           c->p_deliver_black <= 1.0f;
}

static void publish_finish_idle(mission_match_result_t res, uint32_t now_ms)
{
    const uint32_t elapsed = now_ms - match_ctx.start_ms;
    const uint32_t rem = (elapsed < match_ctx.status.run_duration_ms)
                             ? (match_ctx.status.run_duration_ms - elapsed)
                             : 0U;
    taskENTER_CRITICAL();
    match_ctx.status.state = MATCH_IDLE;
    match_ctx.status.result = res;
    match_ctx.status.elapsed_ms = elapsed;
    match_ctx.status.remaining_ms = rem;
    match_ctx.pending_result = MATCH_RES_NONE;
    match_ctx.abort_requested = false;
    match_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

static void abort_all_sub_missions(void)
{
    mission_opening_abort();
    approach_p0_abort();
    capture_p1_abort();
    mission_deliver_abort();
}

void match_enter_finish(mission_match_result_t res, uint32_t now_ms)
{
    abort_all_sub_missions();
    chassis_get_status(&match_work.chassis);
    if (match_work.chassis.mode != CHASSIS_IDLE)
    {
        chassis_brake_stop();
    }
    taskENTER_CRITICAL();
    match_ctx.status.state = MATCH_FINISH;
    match_ctx.status.state_enter_ms = now_ms;
    match_ctx.pending_result = res;
    match_ctx.abort_requested = false;
    match_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

bool match_require_wheels_released(uint32_t now_ms)
{
    const mission_wheel_release_t rel =
        mission_wait_wheels_released(&match_ctx.wheel_wait, now_ms,
                                     MISSION_DELIVER_WAIT_STOP_TIMEOUT_MS,
                                     &match_work.chassis, &match_work.wheel);
    if (rel == MISSION_WHEEL_READY)
    {
        return true;
    }
    if (rel == MISSION_WHEEL_TIMEOUT)
    {
        match_enter_finish(MATCH_RES_FAULT, now_ms);
    }
    return false;
}

void match_build_select_opts(uint32_t now_ms, mission_select_unlocked_opts_t *out_opts)
{
    if (out_opts == NULL)
    {
        return;
    }
    memset(out_opts, 0, sizeof(*out_opts));
    out_opts->class_mask = VISION_MASK_SAFE_OBJECTS;
    out_opts->p_deliver_black = match_ctx.cfg.p_deliver_black;

    /* 按具体局部失败点过滤（15 s TTL），不再把单点失败连坐至全场地同类高分块。 */
    float px = 0.0f;
    float py = 0.0f;
    float pyaw = 0.0f;
    const bool has_pose = motion_history_get_local_pose(&px, &py, &pyaw);
    const float c = has_pose ? cosf(pyaw) : 1.0f;
    const float s = has_pose ? sinf(pyaw) : 0.0f;

    for (unsigned i = 0U; i < MISSION_UNLOCKED_FAIL_SPOT_CAP; i++)
    {
        match_fail_spot_t *sp = &match_ctx.fail_spots[i];
        if (!sp->active)
        {
            continue;
        }
        if ((int32_t)(now_ms - sp->expire_ms) >= 0)
        {
            sp->active = false;
            continue;
        }
        if (has_pose && out_opts->fail_spot_count < MISSION_UNLOCKED_FAIL_SPOT_CAP)
        {
            const float dx = sp->odom_x_mm - px;
            const float dy = sp->odom_y_mm - py;
            out_opts->fail_spots[out_opts->fail_spot_count++] = (mission_fail_spot_body_t){
                .class_id = sp->class_id,
                .fail_count = sp->fail_count,
                .x_mm = dx * c + dy * s,
                .y_mm = -dx * s + dy * c
            };
        }
    }

    if (match_ctx.status.remaining_ms <= MISSION_MATCH_ENDGAME_FILTER_MS)
    {
        float max_s = (float)match_ctx.status.remaining_ms * 0.001f - MISSION_MATCH_ENDGAME_MARGIN_S;
        if (max_s < 1.0f)
        {
            max_s = 1.0f;
        }
        out_opts->max_est_trip_s = max_s;
    }
}

void match_record_class_failure(uint8_t class_id)
{
    if (class_id < 4U && match_ctx.status.class_fail_count[class_id] < 255U)
    {
        taskENTER_CRITICAL();
        match_ctx.status.class_fail_count[class_id]++;
        taskEXIT_CRITICAL();
    }
}

void match_record_spot_failure(uint8_t class_id, float body_x_mm, float body_y_mm, uint32_t now_ms)
{
    match_record_class_failure(class_id);
    if (class_id >= 4U || !isfinite(body_x_mm) || !isfinite(body_y_mm) || body_x_mm <= 0.0f)
    {
        return;
    }
    float px = 0.0f;
    float py = 0.0f;
    float pyaw = 0.0f;
    if (!motion_history_get_local_pose(&px, &py, &pyaw))
    {
        return;
    }
    const float ox = px + body_x_mm * cosf(pyaw) - body_y_mm * sinf(pyaw);
    const float oy = py + body_x_mm * sinf(pyaw) + body_y_mm * cosf(pyaw);
    const float r2 = MISSION_UNLOCKED_FAIL_SPOT_RADIUS_MM * MISSION_UNLOCKED_FAIL_SPOT_RADIUS_MM;

    unsigned target_slot = MISSION_UNLOCKED_FAIL_SPOT_CAP;
    unsigned free_slot = MISSION_UNLOCKED_FAIL_SPOT_CAP;
    unsigned oldest_slot = 0U;
    for (unsigned i = 0U; i < MISSION_UNLOCKED_FAIL_SPOT_CAP; i++)
    {
        match_fail_spot_t *sp = &match_ctx.fail_spots[i];
        if (!sp->active || (int32_t)(now_ms - sp->expire_ms) >= 0)
        {
            sp->active = false;
            if (free_slot == MISSION_UNLOCKED_FAIL_SPOT_CAP)
            {
                free_slot = i;
            }
            continue;
        }
        if (sp->class_id == class_id)
        {
            const float dx = ox - sp->odom_x_mm;
            const float dy = oy - sp->odom_y_mm;
            if (dx * dx + dy * dy <= r2)
            {
                target_slot = i;
                break;
            }
        }
        if ((int32_t)(sp->expire_ms - match_ctx.fail_spots[oldest_slot].expire_ms) < 0)
        {
            oldest_slot = i;
        }
    }

    if (target_slot < MISSION_UNLOCKED_FAIL_SPOT_CAP)
    {
        match_fail_spot_t *sp = &match_ctx.fail_spots[target_slot];
        if (sp->fail_count < 255U)
        {
            sp->fail_count++;
        }
        sp->odom_x_mm = ox;
        sp->odom_y_mm = oy;
        sp->expire_ms = now_ms + MISSION_UNLOCKED_FAIL_SPOT_TTL_MS;
        return;
    }

    const unsigned slot = (free_slot < MISSION_UNLOCKED_FAIL_SPOT_CAP) ? free_slot : oldest_slot;
    match_ctx.fail_spots[slot] = (match_fail_spot_t){
        .active = true,
        .class_id = class_id,
        .fail_count = 1U,
        .odom_x_mm = ox,
        .odom_y_mm = oy,
        .expire_ms = now_ms + MISSION_UNLOCKED_FAIL_SPOT_TTL_MS
    };
}

void match_start_approach_unlocked(uint32_t now_ms)
{
    mission_select_unlocked_opts_t opts;
    match_build_select_opts(now_ms, &opts);
    const approach_p0_target_hint_t *hint =
        match_ctx.pending_hint.valid ? &match_ctx.pending_hint : NULL;
    if (!approach_p0_start_unlocked_hint(&opts, hint, MISSION_V_APPROACH_MM_S,
                                         match_ctx.status.team_is_red, now_ms))
    {
        match_enter_finish(MATCH_RES_FAULT, now_ms);
        return;
    }
    taskENTER_CRITICAL();
    match_ctx.status.state = MATCH_APPROACH;
    match_ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

void match_restart_opening_preserve_anchor(uint32_t now_ms)
{
    if (!mission_opening_start_preserve_anchor(match_ctx.status.team_is_red,
                                               match_ctx.status.corner, now_ms))
    {
        match_enter_finish(MATCH_RES_FAULT, now_ms);
        return;
    }
    taskENTER_CRITICAL();
    match_ctx.status.state = MATCH_OPENING;
    match_ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

void match_start_deliver_pending(uint32_t now_ms)
{
    const bool first_trip = !match_ctx.status.unlocked;
    if (!mission_deliver_start(match_ctx.pending_profile, match_ctx.status.team_is_red,
                               first_trip, false, true, now_ms))
    {
        match_enter_finish(MATCH_RES_FAULT, now_ms);
        return;
    }
    taskENTER_CRITICAL();
    match_ctx.status.state = MATCH_DELIVER;
    match_ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

static void enter_retry_back(bool to_deliver, bool close_after_back, uint32_t now_ms)
{
    match_ctx.retry_back_started = false;
    match_ctx.retry_back_to_deliver = to_deliver;
    match_ctx.retry_need_close_after_back = close_after_back;
    match_ctx.wheel_wait.waiting = false;
    match_ctx.scan_align_cycles = 0U;
    taskENTER_CRITICAL();
    match_ctx.status.state = MATCH_RETRY_BACK;
    match_ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

static bool stall_can_trigger_in_state(mission_match_state_t st, bool *out_holding_load)
{
    if (out_holding_load != NULL)
    {
        *out_holding_load = false;
    }
    if (st == MATCH_APPROACH)
    {
        approach_p0_status_t ap;
        approach_p0_get_status(&ap);
        return ap.state == APPROACH_P0_DRIVING;
    }
    if (st == MATCH_REPOSITION)
    {
        return match_ctx.repos_phase == MATCH_SUB_PHASE_DRIVING;
    }
    if (st == MATCH_DELIVER)
    {
        mission_deliver_status_t dl;
        mission_deliver_get_status(&dl);
        /* 严格排除 H3 冲推与 H4 倒车（倒车钩挂脱困留待 M7 专项处理）。 */
        const bool ok = (dl.state == DELIVER_RETURN_APPROACH ||
                         dl.state == DELIVER_ALIGN_DIVIDER ||
                         dl.state == DELIVER_SHIFT_DRIVE);
        if (ok && out_holding_load != NULL)
        {
            *out_holding_load = true;
        }
        return ok;
    }
    if (st == MATCH_OPENING)
    {
        mission_opening_status_t op;
        mission_opening_get_status(&op);
        if (op.state == OPENING_TO_CENTER)
        {
            return true;
        }
        if (op.state == OPENING_APPROACH)
        {
            approach_p0_status_t ap;
            approach_p0_get_status(&ap);
            return ap.state == APPROACH_P0_DRIVING;
        }
        if (op.state == OPENING_DELIVER)
        {
            mission_deliver_status_t dl;
            mission_deliver_get_status(&dl);
            const bool ok = (dl.state == DELIVER_RETURN_APPROACH ||
                             dl.state == DELIVER_ALIGN_DIVIDER ||
                             dl.state == DELIVER_SHIFT_DRIVE);
            if (ok && out_holding_load != NULL)
            {
                servo_status_t servo;
                servo_get_status(&servo);
                *out_holding_load = (servo.gripper_state == SERVO_GRIPPER_CLOSED);
            }
            return ok;
        }
    }
    return false;
}

static void step_opening(uint32_t now_ms)
{
    if (mission_opening_is_active())
    {
        return;
    }
    mission_opening_status_t op;
    mission_opening_get_status(&op);
    if (op.result == OPENING_RES_ABORTED)
    {
        match_enter_finish(MATCH_RES_ABORTED, now_ms);
        return;
    }
    if (op.result == OPENING_RES_UNLOCKED)
    {
        taskENTER_CRITICAL();
        match_ctx.status.unlocked = true;
        match_ctx.status.trips_done++;
        match_ctx.status.green_delivered++;
        match_ctx.status.est_score = (uint16_t)(match_ctx.status.est_score + 5U);
        memset(match_ctx.status.class_fail_count, 0, sizeof(match_ctx.status.class_fail_count));
        taskEXIT_CRITICAL();
        match_ctx.consec_unsticks = 0U;
        match_ctx.consec_mixed_rejects = 0U;
        match_ctx.consec_pick_fails = 0U;
        match_ctx.deliver_retries = 0U;
        match_ctx.repos_cycle = 0U;
        match_ctx.pending_hint.valid = false;
        match_enter_obs_confirm(false, now_ms);
        return;
    }

    if (match_ctx.status.remaining_ms > MISSION_MATCH_ENDGAME_FILTER_MS)
    {
        match_enter_reposition(now_ms);
    }
    else
    {
        match_enter_finish(MATCH_RES_TIME_UP, now_ms);
    }
}

static void step_approach(uint32_t now_ms)
{
    if (approach_p0_is_active())
    {
        return;
    }
    approach_p0_status_t ap;
    approach_p0_get_status(&ap);
    if (ap.result == APPROACH_P0_RES_ABORTED)
    {
        match_enter_finish(MATCH_RES_ABORTED, now_ms);
        return;
    }
    if (ap.result == APPROACH_P0_RES_OK)
    {
        match_ctx.target_class_id = ap.locked_class_id;
        match_ctx.target_capture_mask =
            (ap.capture_mask != 0U) ? ap.capture_mask : VISION_MASK_SAFE_OBJECTS;
        match_ctx.pending_hint.valid = false;
        taskENTER_CRITICAL();
        match_ctx.status.last_pick_kind = ap.pick_kind;
        taskEXIT_CRITICAL();

        if (!capture_p1_start(match_ctx.target_capture_mask, false, now_ms))
        {
            match_enter_finish(MATCH_RES_FAULT, now_ms);
            return;
        }
        taskENTER_CRITICAL();
        match_ctx.status.state = MATCH_CAPTURE;
        match_ctx.status.state_enter_ms = now_ms;
        taskEXIT_CRITICAL();
        return;
    }

    if (ap.locked_x_mm > 10.0f)
    {
        match_record_spot_failure(ap.locked_class_id, ap.locked_x_mm, ap.locked_y_mm, now_ms);
    }
    else if (match_ctx.pending_hint.valid && match_ctx.pending_hint.expected_range_mm > 10.0f)
    {
        float fx = match_ctx.pending_hint.expected_range_mm;
        float fy = 0.0f;
        if (match_ctx.pending_hint.has_abs_yaw)
        {
            heading_get_status(&match_work.heading);
            if (match_work.heading.valid)
            {
                const float rel = mission_wrap_pi(
                    match_ctx.pending_hint.target_yaw_rad - match_work.heading.yaw_rad);
                fx = match_ctx.pending_hint.expected_range_mm * cosf(rel);
                fy = match_ctx.pending_hint.expected_range_mm * sinf(rel);
            }
        }
        match_record_spot_failure(match_ctx.pending_hint.class_id, fx, fy, now_ms);
    }
    else
    {
        match_record_class_failure(ap.locked_class_id);
    }
    match_ctx.pending_hint.valid = false;
    match_ctx.consec_unsticks = 0U;
    match_ctx.consec_pick_fails++;
    if (match_ctx.consec_pick_fails >= 3U)
    {
        match_enter_reposition(now_ms);
    }
    else
    {
        /* 失败后优先就地快速观察当前视野，若有其他可用目标立即切换，避免无意义原地转圈。 */
        match_enter_obs_confirm(false, now_ms);
    }
}

static void step_capture(uint32_t now_ms)
{
    if (capture_p1_is_active())
    {
        return;
    }
    capture_p1_status_t cp;
    capture_p1_get_status(&cp);
    if (cp.result == CAPTURE_P1_RES_ABORTED)
    {
        match_enter_finish(MATCH_RES_ABORTED, now_ms);
        return;
    }

    if (cp.result == CAPTURE_P1_RES_OK &&
        (cp.load.type == CAPTURE_LOAD_SUPPLY || cp.load.type == CAPTURE_LOAD_CASUALTY))
    {
        mission_deliver_profile_t prof = DELIVER_PROFILE_SUPPLY;
        if (cp.load.type == CAPTURE_LOAD_CASUALTY)
        {
            prof = DELIVER_PROFILE_CASUALTY;
        }
        else if (cp.load.black_count > 0U)
        {
            prof = DELIVER_PROFILE_PYRAMID;
        }
        match_ctx.pending_load = cp.load;
        match_ctx.pending_profile = prof;
        match_ctx.deliver_retries = 0U;
        match_ctx.consec_pick_fails = 0U;
        match_ctx.consec_mixed_rejects = 0U;
        match_start_deliver_pending(now_ms);
        return;
    }

    const bool backed_out = (cp.result == CAPTURE_P1_RES_MIXED_REJECTED ||
                             cp.result == CAPTURE_P1_RES_BLUE_REJECTED);
    const float fail_x = backed_out
                             ? (MISSION_CAPTURE_REJECT_BACK_MM + MISSION_CAPTURE_RING_CX_MM)
                             : ((cp.locked_x_mm > 10.0f) ? cp.locked_x_mm : 150.0f);
    const float fail_y = backed_out ? 0.0f : cp.locked_y_mm;
    match_record_spot_failure(match_ctx.target_class_id, fail_x, fail_y, now_ms);
    match_ctx.pending_hint.valid = false;
    match_ctx.consec_pick_fails++;

    servo_status_t servo;
    servo_get_status(&servo);
    if (servo.gripper_state == SERVO_GRIPPER_OPEN)
    {
        /* 预检或进爪途中遇蓝块等未走完拒收倒车时，必须保持开爪倒车脱离后再闭爪观察/扫描。 */
        enter_retry_back(false, true, now_ms);
    }
    else if (match_ctx.consec_pick_fails >= 3U)
    {
        match_enter_reposition(now_ms);
    }
    else if (cp.result == CAPTURE_P1_RES_MIXED_REJECTED)
    {
        match_ctx.consec_mixed_rejects++;
        if (match_ctx.consec_mixed_rejects >= 2U)
        {
            match_enter_reposition(now_ms);
        }
        else
        {
            /* 混抓松爪倒车脱离后优先就地观察视野内其他可用目标（刚失败位置已按位降权）。 */
            match_enter_obs_confirm(false, now_ms);
        }
    }
    else
    {
        match_enter_obs_confirm(false, now_ms);
    }
}

static void step_deliver(uint32_t now_ms)
{
    if (mission_deliver_is_active())
    {
        return;
    }
    mission_deliver_status_t dl;
    mission_deliver_get_status(&dl);
    if (dl.result == DELIVER_RES_ABORTED)
    {
        match_enter_finish(MATCH_RES_ABORTED, now_ms);
        return;
    }
    if (dl.result == DELIVER_RES_OK && (match_ctx.status.unlocked || dl.first_trip_unlocked))
    {
        const uint16_t gain = (uint16_t)(match_ctx.pending_load.green_count * 5U +
                                         match_ctx.pending_load.black_count * 10U +
                                         match_ctx.pending_load.orange_count * 15U);
        taskENTER_CRITICAL();
        match_ctx.status.unlocked = true;
        match_ctx.status.trips_done++;
        match_ctx.status.green_delivered =
            (uint8_t)(match_ctx.status.green_delivered + match_ctx.pending_load.green_count);
        match_ctx.status.black_delivered =
            (uint8_t)(match_ctx.status.black_delivered + match_ctx.pending_load.black_count);
        match_ctx.status.orange_delivered =
            (uint8_t)(match_ctx.status.orange_delivered + match_ctx.pending_load.orange_count);
        match_ctx.status.est_score = (uint16_t)(match_ctx.status.est_score + gain);
        memset(match_ctx.status.class_fail_count, 0, sizeof(match_ctx.status.class_fail_count));
        taskEXIT_CRITICAL();

        match_ctx.consec_unsticks = 0U;
        match_ctx.consec_mixed_rejects = 0U;
        match_ctx.consec_pick_fails = 0U;
        match_ctx.deliver_retries = 0U;
        match_ctx.repos_cycle = 0U;
        match_ctx.pending_hint.valid = false;
        match_enter_obs_confirm(false, now_ms);
        return;
    }

    /* 若在开爪释放前失败且仍闭爪持有合法载荷，保持闭爪倒车脱离再重进投递，绝不原地弃货。 */
    servo_status_t servo;
    servo_get_status(&servo);
    const bool still_holding =
        (servo.gripper_state == SERVO_GRIPPER_CLOSED) &&
        (dl.result == DELIVER_RES_BASE_TIMEOUT || dl.result == DELIVER_RES_DIVIDER_LOST ||
         dl.result == DELIVER_RES_BLUE_HAZARD || dl.result == DELIVER_RES_OPP_BASE) &&
        (match_ctx.deliver_retries < MATCH_MAX_DELIVER_RETRIES);
    if (still_holding)
    {
        match_ctx.deliver_retries++;
        enter_retry_back(true, false, now_ms);
        return;
    }

    (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
    match_record_class_failure(match_ctx.target_class_id);
    if (!match_ctx.status.unlocked)
    {
        match_restart_opening_preserve_anchor(now_ms);
    }
    else if (dl.result == DELIVER_RES_VERIFY_FAILED)
    {
        /* 解锁后投递复核失败时小车正面向基地，直接安全换位背离基地并驶入场内，杜绝原地回扫门口残留块。 */
        match_enter_reposition(now_ms);
    }
    else
    {
        match_enter_scan_field(now_ms);
    }
}

static void step_retry_back(uint32_t now_ms)
{
    if (!match_ctx.retry_back_started)
    {
        if (!match_require_wheels_released(now_ms))
        {
            return;
        }
        if (!chassis_start_straight(-MISSION_V_REVERSE_MM_S, MATCH_RETRY_DRIVE_TIMEOUT_MS,
                                    MATCH_RETRY_BACK_MM))
        {
            match_enter_finish(MATCH_RES_FAULT, now_ms);
            return;
        }
        match_ctx.retry_back_started = true;
        match_ctx.wheel_wait.waiting = false;
        return;
    }

    chassis_get_status(&match_work.chassis);
    if (match_work.chassis.mode != CHASSIS_IDLE)
    {
        return;
    }
    if (match_work.chassis.stop_reason == 4U || match_work.chassis.stop_reason == 0U)
    {
        match_enter_finish(MATCH_RES_ABORTED, now_ms);
        return;
    }
    if (match_work.chassis.stop_reason != 1U ||
        fabsf(match_work.chassis.distance_mm) < MATCH_RETRY_BACK_MM * 0.7f)
    {
        match_enter_finish(MATCH_RES_FAULT, now_ms);
        return;
    }
    if (!match_require_wheels_released(now_ms))
    {
        return;
    }
    if (match_ctx.retry_need_close_after_back)
    {
        (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
        match_ctx.retry_need_close_after_back = false;
    }
    if (match_ctx.retry_back_to_deliver)
    {
        match_start_deliver_pending(now_ms);
    }
    else if (match_ctx.consec_pick_fails >= 3U)
    {
        match_enter_reposition(now_ms);
    }
    else
    {
        match_enter_obs_confirm(false, now_ms);
    }
}

static void step_finish(uint32_t now_ms)
{
    chassis_get_status(&match_work.chassis);
    if (match_work.chassis.mode != CHASSIS_IDLE)
    {
        chassis_brake_stop();
    }
    if (mission_opening_is_active() || mission_owner_current() != MISSION_OWNER_NONE)
    {
        return;
    }
    if (mission_wait_wheels_released(&match_ctx.wheel_wait, now_ms,
                                     MISSION_DELIVER_WAIT_STOP_TIMEOUT_MS,
                                     &match_work.chassis,
                                     &match_work.wheel) == MISSION_WHEEL_WAITING)
    {
        return;
    }
    chassis_stop();
    servo_disable_all();
    publish_finish_idle(match_ctx.pending_result, now_ms);
}

void mission_match_init(void)
{
    taskENTER_CRITICAL();
    memset(&match_ctx, 0, sizeof(match_ctx));
    match_ctx.cfg = default_config();
    match_ctx.unstick_turn_sign = 1;
    taskEXIT_CRITICAL();
}

bool mission_match_set_config(const mission_match_config_t *cfg)
{
    if (!config_valid(cfg))
    {
        return false;
    }
    taskENTER_CRITICAL();
    match_ctx.cfg = *cfg;
    taskEXIT_CRITICAL();
    return true;
}

void mission_match_get_config(mission_match_config_t *out)
{
    if (out == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *out = match_ctx.cfg;
    taskEXIT_CRITICAL();
}

bool mission_match_start(bool team_is_red, robot_start_corner_t corner, bool skip_bumps,
                         bool start_unlocked, uint32_t duration_ms, uint32_t now_ms)
{
    if ((unsigned)corner > (unsigned)ROBOT_CORNER_S4)
    {
        return false;
    }
    if (mission_opening_is_active() || mission_owner_current() != MISSION_OWNER_NONE)
    {
        return false;
    }

    heading_status_t heading;
    heading_get_status(&heading);
    if (!heading.valid)
    {
        return false;
    }
    chassis_status_t ch;
    chassis_get_status(&ch);
    if (ch.mode != CHASSIS_IDLE)
    {
        return false;
    }

    mission_match_config_t run_cfg;
    taskENTER_CRITICAL();
    if (match_ctx.status.state != MATCH_IDLE)
    {
        taskEXIT_CRITICAL();
        return false;
    }
    run_cfg = match_ctx.cfg;
    const uint32_t dur = (duration_ms == 0U) ? run_cfg.match_duration_ms : duration_ms;
    if (dur < MISSION_MATCH_DURATION_MIN_MS || dur > MISSION_MATCH_DURATION_MAX_MS)
    {
        taskEXIT_CRITICAL();
        return false;
    }
    memset(&match_ctx, 0, sizeof(match_ctx));
    match_ctx.cfg = run_cfg;
    match_ctx.unstick_turn_sign = 1;
    match_ctx.starting = true;
    match_ctx.start_ms = now_ms;
    match_ctx.status.state = start_unlocked ? MATCH_OBS_CONFIRM : MATCH_OPENING;
    match_ctx.status.result = MATCH_RES_NONE;
    match_ctx.status.team_is_red = team_is_red;
    match_ctx.status.corner = corner;
    match_ctx.status.skip_bumps = skip_bumps;
    match_ctx.status.unlocked = start_unlocked;
    match_ctx.status.run_duration_ms = dur;
    match_ctx.status.remaining_ms = dur;
    match_ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();

    if (!start_unlocked)
    {
        if (!mission_opening_start(team_is_red, corner, skip_bumps, now_ms))
        {
            taskENTER_CRITICAL();
            match_ctx.starting = false;
            taskEXIT_CRITICAL();
            publish_finish_idle(MATCH_RES_FAULT, now_ms);
            return false;
        }
    }
    else
    {
        float offset_deg = 0.0f;
        const robot_mode_t mode = team_is_red ? ROBOT_MODE_RED : ROBOT_MODE_BLUE;
        if (mode_ui_corner_anchor_offset_deg(mode, corner, &offset_deg))
        {
            const float anchor_rad =
                mission_wrap_pi(heading.yaw_rad + offset_deg * MISSION_DEG_TO_RAD);
            motion_history_set_base_yaw_anchor(anchor_rad, now_ms);
        }
        (void)servo_set_gimbal(SERVO_GIMBAL_SEARCH);
        (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
    }

    taskENTER_CRITICAL();
    match_ctx.starting = false;
    const bool aborted_during_start = match_ctx.abort_requested;
    taskEXIT_CRITICAL();
    if (aborted_during_start)
    {
        abort_all_sub_missions();
        chassis_brake_stop();
    }
    return true;
}

void mission_match_abort(void)
{
    bool was_active = false;
    taskENTER_CRITICAL();
    if (match_ctx.status.state != MATCH_IDLE)
    {
        match_ctx.abort_requested = true;
        match_ctx.pending_result = MATCH_RES_ABORTED;
        was_active = true;
    }
    taskEXIT_CRITICAL();

    if (was_active)
    {
        abort_all_sub_missions();
        chassis_brake_stop();
    }
}

void mission_match_step(uint32_t now_ms)
{
    taskENTER_CRITICAL();
    const mission_match_state_t st = match_ctx.status.state;
    const bool starting = match_ctx.starting;
    const bool abort_req = match_ctx.abort_requested;
    uint32_t rem_ms = 0U;
    if (st != MATCH_IDLE)
    {
        const uint32_t elapsed = now_ms - match_ctx.start_ms;
        rem_ms = (elapsed < match_ctx.status.run_duration_ms)
                     ? (match_ctx.status.run_duration_ms - elapsed)
                     : 0U;
        match_ctx.status.elapsed_ms = elapsed;
        match_ctx.status.remaining_ms = rem_ms;
    }
    taskEXIT_CRITICAL();

    if (st == MATCH_IDLE || starting)
    {
        return;
    }

    if (abort_req)
    {
        if (st != MATCH_FINISH)
        {
            match_enter_finish(MATCH_RES_ABORTED, now_ms);
        }
        step_finish(now_ms);
        return;
    }

    /* 整场硬停红线：T_rem <= 0.5 s 无条件收尾并关闭全部执行器。 */
    if (st != MATCH_FINISH && rem_ms <= MISSION_MATCH_ENDGAME_FINISH_MS)
    {
        match_enter_finish(MATCH_RES_TIME_UP, now_ms);
        return;
    }

    /* 残局空爪止损：剩余 <= 4.5 s 且空爪处于扫描/换位/对准阶段，直接收尾不启无望新趟。 */
    if (rem_ms <= MISSION_MATCH_ENDGAME_NO_NEW_MS &&
        (st == MATCH_OBS_CONFIRM || st == MATCH_SCAN_FIELD ||
         st == MATCH_SCAN_ALIGN || st == MATCH_REPOSITION))
    {
        match_enter_finish(MATCH_RES_TIME_UP, now_ms);
        return;
    }

    /* 行进堵转监测：在非冲推、非倒车、非脱困状态下触发自动倒车偏转脱离。 */
    bool holding_load = false;
    if (match_ctx.cfg.stall_enable && st != MATCH_UNSTICK && st != MATCH_FINISH &&
        motion_history_is_stalled() && stall_can_trigger_in_state(st, &holding_load))
    {
        abort_all_sub_missions();
        chassis_brake_stop();
        match_enter_unstick(holding_load, now_ms);
        return;
    }

    switch (st)
    {
    case MATCH_OPENING:
        step_opening(now_ms);
        break;
    case MATCH_OBS_CONFIRM:
        match_step_obs_confirm(now_ms);
        break;
    case MATCH_SCAN_FIELD:
        match_step_scan_field(now_ms);
        break;
    case MATCH_SCAN_ALIGN:
        match_step_scan_align(now_ms);
        break;
    case MATCH_REPOSITION:
        match_step_reposition(now_ms);
        break;
    case MATCH_APPROACH:
        step_approach(now_ms);
        break;
    case MATCH_CAPTURE:
        step_capture(now_ms);
        break;
    case MATCH_DELIVER:
        step_deliver(now_ms);
        break;
    case MATCH_RETRY_BACK:
        step_retry_back(now_ms);
        break;
    case MATCH_UNSTICK:
        match_step_unstick(now_ms);
        break;
    case MATCH_FINISH:
        step_finish(now_ms);
        break;
    case MATCH_IDLE:
    default:
        break;
    }
}

bool mission_match_is_active(void)
{
    taskENTER_CRITICAL();
    const bool active = (match_ctx.status.state != MATCH_IDLE);
    taskEXIT_CRITICAL();
    return active;
}

void mission_match_get_status(mission_match_status_t *out)
{
    if (out == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *out = match_ctx.status;
    taskEXIT_CRITICAL();
}

const char *mission_match_state_name(mission_match_state_t state)
{
    switch (state)
    {
    case MATCH_OPENING:
        return "OPENING";
    case MATCH_OBS_CONFIRM:
        return "OBS_CONF";
    case MATCH_SCAN_FIELD:
        return "SCAN_FLD";
    case MATCH_SCAN_ALIGN:
        return "SCAN_ALN";
    case MATCH_REPOSITION:
        return "REPOS";
    case MATCH_APPROACH:
        return "APPROACH";
    case MATCH_CAPTURE:
        return "CAPTURE";
    case MATCH_DELIVER:
        return "DELIVER";
    case MATCH_RETRY_BACK:
        return "RETRY_BK";
    case MATCH_UNSTICK:
        return "UNSTICK";
    case MATCH_FINISH:
        return "FINISH";
    case MATCH_IDLE:
    default:
        return "IDLE";
    }
}

const char *mission_match_result_name(mission_match_result_t result)
{
    switch (result)
    {
    case MATCH_RES_TIME_UP:
        return "TIME_UP";
    case MATCH_RES_ABORTED:
        return "ABORTED";
    case MATCH_RES_FAULT:
        return "FAULT";
    case MATCH_RES_NONE:
    default:
        return "NONE";
    }
}
