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
           c->scan_omega_dps <= 120.0f &&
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
    mission_supervisor_set(MISSION_SUP_MATCH, false);
    taskEXIT_CRITICAL();
}

static void abort_all_sub_missions(void)
{
    mission_opening_abort();
    approach_p0_abort();
    capture_p1_abort();
    mission_deliver_abort();
}

void match_set_state(mission_match_state_t state, uint32_t now_ms)
{
    taskENTER_CRITICAL();
    match_ctx.status.state = state;
    match_ctx.status.state_enter_ms = now_ms;
    match_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

void match_clear_skip_wides(void)
{
    memset(match_ctx.skip_wides, 0, sizeof(match_ctx.skip_wides));
    match_ctx.skip_wide_next = 0U;
}

void match_record_skip_wide(float target_yaw_rad, float range_mm)
{
    if (!isfinite(target_yaw_rad) || !isfinite(range_mm) || range_mm <= 0.0f)
    {
        return;
    }
    const uint8_t slot = (uint8_t)(match_ctx.skip_wide_next % MISSION_UNLOCKED_SKIP_WIDE_CAP);
    match_ctx.skip_wides[slot] = (match_skip_wide_t){
        .active = true,
        .target_yaw_rad = mission_wrap_pi(target_yaw_rad),
        .range_mm = range_mm
    };
    match_ctx.skip_wide_next = (uint8_t)((slot + 1U) % MISSION_UNLOCKED_SKIP_WIDE_CAP);
}

static void match_reset_trip_counters(void)
{
    match_ctx.consec_unsticks = 0U;
    match_ctx.consec_mixed_rejects = 0U;
    match_ctx.consec_pick_fails = 0U;
    match_ctx.deliver_retries = 0U;
    match_ctx.repos_cycle = 0U;
    match_ctx.pending_hint.valid = false;
    match_clear_skip_wides();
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
        mission_wait_wheels_released(&match_ctx.wheel_wait, now_ms, MISSION_WAIT_STOP_TIMEOUT_MS,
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

static uint8_t count_active_fail_spots(uint32_t now_ms)
{
    uint8_t active = 0U;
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
        active++;
    }
    return active;
}

static uint8_t count_active_conflict_clusters(uint32_t now_ms)
{
    uint8_t active = 0U;
    for (unsigned i = 0U; i < MISSION_UNLOCKED_CONFLICT_CLUSTER_CAP; i++)
    {
        match_conflict_cluster_t *cl = &match_ctx.conflict_clusters[i];
        if (!cl->active)
        {
            continue;
        }
        if ((int32_t)(now_ms - cl->expire_ms) >= 0)
        {
            cl->active = false;
            continue;
        }
        active++;
    }
    return active;
}

static bool conflict_cluster_unlocked_for_pose(const match_conflict_cluster_t *cl,
                                               float px, float py)
{
    const float disp_mm = hypotf(px - cl->car_x_mm, py - cl->car_y_mm);
    if (disp_mm < MISSION_UNLOCKED_CONFLICT_UNLOCK_DIST_MM)
    {
        return false;
    }
    float cx = cl->local_x_mm[0];
    float cy = cl->local_y_mm[0];
    if (cl->member_count == 2U)
    {
        cx = 0.5f * (cl->local_x_mm[0] + cl->local_x_mm[1]);
        cy = 0.5f * (cl->local_y_mm[0] + cl->local_y_mm[1]);
    }
    const float dx = cx - px;
    const float dy = cy - py;
    if (dx * dx + dy * dy < 1.0f)
    {
        return false;
    }
    const float new_yaw = atan2f(dy, dx);
    const float ang_diff_deg =
        fabsf(mission_wrap_pi(new_yaw - cl->approach_yaw_rad)) * MISSION_RAD_TO_DEG;
    return ang_diff_deg >= MISSION_UNLOCKED_CONFLICT_UNLOCK_ANGLE_DEG;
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

    capture_p1_ring_config_t rcfg;
    capture_p1_get_ring_config(&rcfg);
    out_opts->ring_geom = (mission_ring_geom_t){
        .ring_cx_mm = rcfg.ring_cx_mm,
        .ring_cy_mm = rcfg.ring_cy_mm,
        .ring_rx_mm = rcfg.ring_rx_mm,
        .ring_ry_mm = rcfg.ring_ry_mm,
        .blue_rx_mm = rcfg.blue_rx_mm,
        .blue_ry_mm = rcfg.blue_ry_mm
    };

    heading_get_status(&match_work.heading);
    if (match_work.heading.valid)
    {
        for (unsigned i = 0U; i < MISSION_UNLOCKED_SKIP_WIDE_CAP; i++)
        {
            if (!match_ctx.skip_wides[i].active)
            {
                continue;
            }
            const uint8_t idx = out_opts->skip_wide_count;
            if (idx >= MISSION_UNLOCKED_SKIP_WIDE_CAP)
            {
                break;
            }
            out_opts->skip_wide_bearing_deg[idx] = mission_wrap_deg_180(
                (match_ctx.skip_wides[i].target_yaw_rad - match_work.heading.yaw_rad) *
                MISSION_RAD_TO_DEG);
            out_opts->skip_wide_range_mm[idx] = match_ctx.skip_wides[i].range_mm;
            out_opts->skip_wide_count++;
        }
    }

    /* 按具体局部失败点过滤（15 s TTL），不再把单点失败连坐至全场地同类高分块。 */
    float px = 0.0f;
    float py = 0.0f;
    float pyaw = 0.0f;
    const bool has_pose = motion_history_get_local_pose(&px, &py, &pyaw);
    const float c = has_pose ? cosf(pyaw) : 1.0f;
    const float s = has_pose ? sinf(pyaw) : 0.0f;

    uint8_t active_spots = 0U;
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
        active_spots++;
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

    /* 独立 6 槽冲突簇冷却表（15 s 同向冷却；仅到期或净位移 >= 150 mm 且接近角变化 >= 30° 才解除，不做分离提前解锁）。 */
    uint8_t active_clusters = 0U;
    for (unsigned i = 0U; i < MISSION_UNLOCKED_CONFLICT_CLUSTER_CAP; i++)
    {
        match_conflict_cluster_t *cl = &match_ctx.conflict_clusters[i];
        if (!cl->active)
        {
            continue;
        }
        if ((int32_t)(now_ms - cl->expire_ms) >= 0)
        {
            cl->active = false;
            continue;
        }
        if (has_pose && conflict_cluster_unlocked_for_pose(cl, px, py))
        {
            continue;
        }
        active_clusters++;
        if (has_pose && out_opts->conflict_cluster_count < MISSION_UNLOCKED_CONFLICT_CLUSTER_CAP)
        {
            mission_conflict_cluster_body_t bc;
            memset(&bc, 0, sizeof(bc));
            bc.class_mask = cl->class_mask;
            bc.member_count = cl->member_count;
            for (uint8_t m = 0U; m < cl->member_count && m < 2U; m++)
            {
                const float dx = cl->local_x_mm[m] - px;
                const float dy = cl->local_y_mm[m] - py;
                bc.x_mm[m] = dx * c + dy * s;
                bc.y_mm[m] = -dx * s + dy * c;
            }
            out_opts->conflict_clusters[out_opts->conflict_cluster_count++] = bc;
        }
    }

    taskENTER_CRITICAL();
    match_ctx.status.active_fail_spots = active_spots;
    match_ctx.status.active_conflict_clusters = active_clusters;
    taskEXIT_CRITICAL();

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

void match_record_spot_failure_local(uint8_t class_id, float ox, float oy, uint32_t now_ms)
{
    if (class_id >= 4U || !isfinite(ox) || !isfinite(oy))
    {
        return;
    }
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
    }
    else
    {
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
    const uint8_t active_spots = count_active_fail_spots(now_ms);
    taskENTER_CRITICAL();
    match_ctx.status.active_fail_spots = active_spots;
    taskEXIT_CRITICAL();
}

void match_record_spot_failure(uint8_t class_id, float body_x_mm, float body_y_mm, uint32_t now_ms)
{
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
    match_record_spot_failure_local(class_id, ox, oy, now_ms);
}

void match_record_conflict_cluster(const capture_p1_conflict_evidence_t *ev, uint32_t now_ms)
{
    if (ev == NULL || !ev->valid || ev->member_count == 0U || ev->member_count > 2U)
    {
        return;
    }
    const float r2 = MISSION_UNLOCKED_CONFLICT_MATCH_RADIUS_MM *
                     MISSION_UNLOCKED_CONFLICT_MATCH_RADIUS_MM;
    unsigned target_slot = MISSION_UNLOCKED_CONFLICT_CLUSTER_CAP;
    unsigned free_slot = MISSION_UNLOCKED_CONFLICT_CLUSTER_CAP;
    unsigned oldest_slot = 0U;

    for (unsigned i = 0U; i < MISSION_UNLOCKED_CONFLICT_CLUSTER_CAP; i++)
    {
        match_conflict_cluster_t *cl = &match_ctx.conflict_clusters[i];
        if (!cl->active || (int32_t)(now_ms - cl->expire_ms) >= 0)
        {
            cl->active = false;
            if (free_slot == MISSION_UNLOCKED_CONFLICT_CLUSTER_CAP)
            {
                free_slot = i;
            }
            continue;
        }
        bool overlap = false;
        for (uint8_t a = 0U; a < ev->member_count && !overlap; a++)
        {
            for (uint8_t b = 0U; b < cl->member_count; b++)
            {
                const float dx = ev->local_x_mm[a] - cl->local_x_mm[b];
                const float dy = ev->local_y_mm[a] - cl->local_y_mm[b];
                if (dx * dx + dy * dy <= r2)
                {
                    overlap = true;
                    break;
                }
            }
        }
        if (overlap)
        {
            target_slot = i;
            break;
        }
        if ((int32_t)(cl->expire_ms - match_ctx.conflict_clusters[oldest_slot].expire_ms) < 0)
        {
            oldest_slot = i;
        }
    }

    const unsigned slot = (target_slot < MISSION_UNLOCKED_CONFLICT_CLUSTER_CAP)
                              ? target_slot
                              : ((free_slot < MISSION_UNLOCKED_CONFLICT_CLUSTER_CAP)
                                     ? free_slot
                                     : oldest_slot);
    match_ctx.conflict_clusters[slot] = (match_conflict_cluster_t){
        .active = true,
        .from_ring_center = ev->from_ring_center,
        .class_mask = ev->class_mask,
        .member_count = ev->member_count,
        .local_x_mm = {ev->local_x_mm[0], ev->local_x_mm[1]},
        .local_y_mm = {ev->local_y_mm[0], ev->local_y_mm[1]},
        .approach_yaw_rad = ev->approach_yaw_rad,
        .car_x_mm = ev->car_x_mm,
        .car_y_mm = ev->car_y_mm,
        .expire_ms = now_ms + MISSION_UNLOCKED_CONFLICT_TTL_MS
    };
    const uint8_t active_clusters = count_active_conflict_clusters(now_ms);
    taskENTER_CRITICAL();
    match_ctx.status.active_conflict_clusters = active_clusters;
    taskEXIT_CRITICAL();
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
    match_set_state(MATCH_APPROACH, now_ms);
}

void match_restart_opening_preserve_anchor(uint32_t now_ms)
{
    if (!mission_opening_start_preserve_anchor(match_ctx.status.team_is_red,
                                               match_ctx.status.corner, now_ms))
    {
        match_enter_finish(MATCH_RES_FAULT, now_ms);
        return;
    }
    match_set_state(MATCH_OPENING, now_ms);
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
    match_set_state(MATCH_DELIVER, now_ms);
}

static void enter_retry_back(bool to_deliver, bool close_after_back, uint32_t now_ms)
{
    mission_retry_back_init(&match_ctx.retry_back, to_deliver, close_after_back,
                            MATCH_RETRY_BACK_MM, MATCH_RETRY_DRIVE_TIMEOUT_MS);
    match_set_state(MATCH_RETRY_BACK, now_ms);
}

static bool approach_state_allows_stall(void)
{
    approach_p0_status_t ap;
    approach_p0_get_status(&ap);
    return ap.state == APPROACH_P0_DRIVING;
}

static bool deliver_state_allows_stall(void)
{
    mission_deliver_status_t dl;
    mission_deliver_get_status(&dl);
    /* 严格排除 H3 冲推与 H4 倒车（倒车钩挂脱困留待后续专项处理）。 */
    return dl.state == DELIVER_RETURN_APPROACH || dl.state == DELIVER_ALIGN_DIVIDER ||
           dl.state == DELIVER_SHIFT_DRIVE;
}

static bool stall_can_trigger_in_state(mission_match_state_t st, bool *out_holding_load)
{
    if (out_holding_load != NULL)
    {
        *out_holding_load = false;
    }
    if (st == MATCH_APPROACH)
    {
        return approach_state_allows_stall();
    }
    if (st == MATCH_REPOSITION)
    {
        return match_ctx.repos_phase == MATCH_SUB_PHASE_DRIVING;
    }
    if (st == MATCH_DELIVER)
    {
        const bool ok = deliver_state_allows_stall();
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
            return approach_state_allows_stall();
        }
        if (op.state == OPENING_DELIVER && deliver_state_allows_stall())
        {
            if (out_holding_load != NULL)
            {
                servo_status_t servo;
                servo_get_status(&servo);
                *out_holding_load = (servo.gripper_state == SERVO_GRIPPER_CLOSED);
            }
            return true;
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
        taskEXIT_CRITICAL();
        match_reset_trip_counters();
        match_enter_obs_confirm(now_ms);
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

        capture_p1_target_hint_t p1_hint;
        memset(&p1_hint, 0, sizeof(p1_hint));
        if (ap.has_lock_local && (ap.lock_member_count == 1U || ap.lock_member_count == 2U))
        {
            p1_hint.valid = true;
            p1_hint.member_count = ap.lock_member_count;
            p1_hint.class_ids[0] = ap.lock_member_class[0];
            p1_hint.class_ids[1] = ap.lock_member_class[1];
            p1_hint.local_x_mm[0] = ap.lock_local_x_mm[0];
            p1_hint.local_x_mm[1] = ap.lock_local_x_mm[1];
            p1_hint.local_y_mm[0] = ap.lock_local_y_mm[0];
            p1_hint.local_y_mm[1] = ap.lock_local_y_mm[1];
            p1_hint.lock_range_mm = ap.lock_range_mm;
        }
        if (!capture_p1_start_hint(match_ctx.target_capture_mask,
                                   p1_hint.valid ? &p1_hint : NULL, now_ms))
        {
            match_enter_finish(MATCH_RES_FAULT, now_ms);
            return;
        }
        match_set_state(MATCH_CAPTURE, now_ms);
        return;
    }

    if (ap.wide_orange_rejected)
    {
        if (match_ctx.pending_hint.valid && match_ctx.pending_hint.has_abs_yaw)
        {
            match_record_skip_wide(match_ctx.pending_hint.target_yaw_rad,
                                   match_ctx.pending_hint.expected_range_mm);
        }
    }
    else if (ap.has_lock_local && ap.lock_member_count >= 1U)
    {
        /* 使用 P0 静止锁点导出的局域坐标记账，消除行进失踪后把起跑车体坐标叠加到停车位姿的前漂误差。 */
        match_record_spot_failure_local(ap.locked_class_id, ap.lock_local_x_mm[0],
                                        ap.lock_local_y_mm[0], now_ms);
    }
    else if (ap.locked_x_mm > 10.0f)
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
        match_enter_obs_confirm(now_ms);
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

    /* 统一在开爪/已倒车分支之前完成失败记账与连续计数（确保每次拒收恰好记 1 次、至多倒车 1 次）。 */
    const bool is_mixed = (cp.result == CAPTURE_P1_RES_MIXED_REJECTED);
    capture_p1_ring_config_t rcfg;
    capture_p1_get_ring_config(&rcfg);
    const float fail_x = cp.reject_backed_out
                             ? (MISSION_CAPTURE_REJECT_BACK_MM + rcfg.ring_cx_mm)
                             : ((cp.locked_x_mm > 10.0f) ? cp.locked_x_mm : 150.0f);
    const float fail_y = cp.reject_backed_out ? rcfg.ring_cy_mm : cp.locked_y_mm;

    if (is_mixed)
    {
        if (cp.conflict_evidence.valid)
        {
            match_record_conflict_cluster(&cp.conflict_evidence, now_ms);
        }
        else
        {
            float px = 0.0f;
            float py = 0.0f;
            float pyaw = 0.0f;
            if (motion_history_get_local_pose(&px, &py, &pyaw))
            {
                const float c = cosf(pyaw);
                const float s = sinf(pyaw);
                const capture_p1_conflict_evidence_t fb = {
                    .valid = true,
                    .from_ring_center = cp.reject_backed_out,
                    .class_mask = (match_ctx.target_capture_mask != 0U)
                                      ? match_ctx.target_capture_mask
                                      : VISION_MASK_SAFE_OBJECTS,
                    .member_count = 1U,
                    .local_x_mm = {px + fail_x * c - fail_y * s, 0.0f},
                    .local_y_mm = {py + fail_x * s + fail_y * c, 0.0f},
                    .approach_yaw_rad = pyaw,
                    .car_x_mm = px,
                    .car_y_mm = py
                };
                match_record_conflict_cluster(&fb, now_ms);
            }
        }
        match_ctx.consec_mixed_rejects++;
    }
    else
    {
        match_record_spot_failure(match_ctx.target_class_id, fail_x, fail_y, now_ms);
        match_ctx.consec_mixed_rejects = 0U;
    }

    match_ctx.pending_hint.valid = false;
    match_ctx.consec_pick_fails++;

    servo_status_t servo;
    servo_get_status(&servo);
    if (servo.gripper_state == SERVO_GRIPPER_OPEN && !cp.reject_backed_out)
    {
        /* 仅当张爪阶段提前退出且 P1 尚未倒车时执行唯一一次开爪倒车脱离并闭爪，杜绝二次重复倒车。 */
        enter_retry_back(false, true, now_ms);
    }
    else if (match_ctx.consec_mixed_rejects >= 2U || match_ctx.consec_pick_fails >= 3U)
    {
        match_enter_reposition(now_ms);
    }
    else
    {
        match_enter_obs_confirm(now_ms);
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
        taskEXIT_CRITICAL();

        match_reset_trip_counters();
        match_enter_obs_confirm(now_ms);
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
    const mission_step_status_t st =
        mission_retry_back_step(&match_ctx.retry_back, &match_ctx.wheel_wait, now_ms,
                                &match_work.chassis, &match_work.wheel);
    if (st == MISSION_STEP_BUSY)
    {
        return;
    }
    if (st == MISSION_STEP_ABORTED)
    {
        match_enter_finish(MATCH_RES_ABORTED, now_ms);
        return;
    }
    if (st == MISSION_STEP_SHORT_OR_TIMEOUT)
    {
        /* 整场模式倒车受阻/欠距不终止 180 s 比赛：转入脱困序列自愈，后续便于无缝叠加倒车脱困。 */
        if (match_ctx.retry_back.close_after_back)
        {
            (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
            match_ctx.retry_back.close_after_back = false;
        }
        match_enter_unstick(match_ctx.retry_back.to_deliver, now_ms);
        return;
    }
    if (st != MISSION_STEP_DONE)
    {
        match_enter_finish(MATCH_RES_FAULT, now_ms);
        return;
    }
    if (match_ctx.retry_back.close_after_back)
    {
        (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
        match_ctx.retry_back.close_after_back = false;
    }
    if (match_ctx.retry_back.to_deliver)
    {
        match_start_deliver_pending(now_ms);
    }
    else if (match_ctx.consec_mixed_rejects >= 2U || match_ctx.consec_pick_fails >= 3U)
    {
        match_enter_reposition(now_ms);
    }
    else
    {
        match_enter_obs_confirm(now_ms);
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
    if (mission_wait_wheels_released(&match_ctx.wheel_wait, now_ms, MISSION_WAIT_STOP_TIMEOUT_MS,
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
    mission_supervisor_set(MISSION_SUP_MATCH, false);
    taskEXIT_CRITICAL();
    approach_p0_set_opts_refresh_cb(match_build_select_opts);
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
    mission_supervisor_set(MISSION_SUP_MATCH, true);
    taskEXIT_CRITICAL();
    approach_p0_set_opts_refresh_cb(match_build_select_opts);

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
        const bool has_off = mode_ui_corner_anchor_offset_deg(mode, corner, &offset_deg);
        /* 跳过首趟的直接解锁联调模式：指定 S1~S4 时按角位刷新锚点，AUTO 时保留外部已标定锚点。 */
        (void)mission_apply_yaw_anchor(has_off, offset_deg, heading.yaw_rad, false, now_ms, NULL);
        mission_servo_prepare(SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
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
