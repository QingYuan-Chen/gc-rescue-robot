#include "mission_match_internal.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stddef.h>

#define MATCH_CLOSE_TIMEOUT_MS 1000U
#define MATCH_REPOS_DRIVE_TIMEOUT_MS 3500U
#define MATCH_UNSTICK_DRIVE_TIMEOUT_MS 2000U
#define MATCH_SCAN_DIRECT_MIN_BEARING_DEG (-8.0f)
#define MATCH_SCAN_CHALLENGE_MIN_A_BEARING_DEG (-4.0f)
#define MATCH_SCAN_CHALLENGE_MIN_REM_MS 200U
/* 旋转扫描尾沿抑制门限：CCW 旋转时仅接受原始方位 >= -18° 的新候选，杜绝右侧障碍物滑出画面右沿引发假干净早停拉锯。 */
#define MATCH_SCAN_TRAILING_EDGE_DEG 18.0f
#define MATCH_REPOS_MIN_PROGRESS_MM 150.0f

static bool scan_bearing_in_acquire_window(float raw_bearing_deg, float scan_omega_dps)
{
    return (scan_omega_dps >= 0.0f) ? (raw_bearing_deg >= -MATCH_SCAN_TRAILING_EDGE_DEG)
                                    : (raw_bearing_deg <= MATCH_SCAN_TRAILING_EDGE_DEG);
}

static void save_pending_hint_cand(const match_scan_cand_t *cand)
{
    match_ctx.pending_hint = (approach_p0_target_hint_t){
        .valid = true,
        .class_id = cand->class_a,
        .pair_class_id = cand->class_b,
        .capture_mask = cand->capture_mask,
        .pick_kind = cand->kind,
        .has_abs_yaw = cand->has_abs_yaw,
        .target_yaw_rad = cand->abs_yaw_rad,
        .expected_range_mm = cand->range_mm,
        .from_wide_orange = cand->from_wide_orange
    };
}

static void enter_scan_align(float bearing_deg, bool has_abs_yaw, float target_yaw_rad,
                             uint32_t now_ms)
{
    mission_align_turn_init(&match_ctx.align_turn, has_abs_yaw, target_yaw_rad, bearing_deg,
                            MISSION_MATCH_ALIGN_DEADBAND_DEG);
    match_set_state(MATCH_SCAN_ALIGN, now_ms);
}

static void fill_scan_cand_from_fields(match_scan_cand_t *dst, mission_pick_kind_t kind,
                                       uint8_t locked_class_id, uint8_t member_count,
                                       const uint8_t member_class[2], uint8_t capture_mask,
                                       float bearing_deg, float range_mm, float utility,
                                       bool need_static_width_check, uint32_t capture_ms,
                                       uint32_t now_ms, const heading_status_t *h)
{
    float bearing_now = bearing_deg;
    (void)motion_history_compensate_bearing(capture_ms, now_ms, bearing_deg, &bearing_now);
    const bool has_abs = (h != NULL && h->valid);
    const float abs_yaw =
        has_abs ? mission_wrap_pi(h->yaw_rad + bearing_now * MISSION_DEG_TO_RAD) : 0.0f;
    *dst = (match_scan_cand_t){
        .valid = true,
        .has_abs_yaw = has_abs,
        .from_wide_orange = need_static_width_check,
        .kind = kind,
        .class_a = locked_class_id,
        .class_b = (member_count == 2U) ? member_class[1] : 0xFFU,
        .capture_mask = capture_mask,
        .abs_yaw_rad = abs_yaw,
        .bearing_now_deg = bearing_now,
        .range_mm = range_mm,
        .utility = utility
    };
}

static float predict_cand_capture_bearing_deg(const match_scan_cand_t *cand,
                                              const heading_status_t *h,
                                              uint32_t capture_ms, uint32_t now_ms)
{
    if (cand->has_abs_yaw && h != NULL && h->valid)
    {
        const float b_now =
            mission_wrap_deg_180((cand->abs_yaw_rad - h->yaw_rad) * MISSION_RAD_TO_DEG);
        float zero_comp = 0.0f;
        if (motion_history_compensate_bearing(capture_ms, now_ms, 0.0f, &zero_comp))
        {
            return mission_wrap_deg_180(b_now - zero_comp);
        }
        return b_now;
    }
    return cand->bearing_now_deg;
}

static void commit_scan_candidate(const match_scan_cand_t *cand, uint32_t now_ms)
{
    heading_get_status(&match_work.heading);
    const float bearing_now =
        (cand->has_abs_yaw && match_work.heading.valid)
            ? mission_wrap_deg_180(
                  (cand->abs_yaw_rad - match_work.heading.yaw_rad) * MISSION_RAD_TO_DEG)
            : cand->bearing_now_deg;

    match_ctx.target_class_id = cand->class_a;
    match_ctx.target_capture_mask = cand->capture_mask;
    taskENTER_CRITICAL();
    match_ctx.status.last_pick_kind = cand->kind;
    taskEXIT_CRITICAL();

    save_pending_hint_cand(cand);
    chassis_brake_stop();
    /* CCW 扫描中目标在 bearing >= -8° 时制动后仍稳留视场内，直接携 Hint 进 P0；
     * 偏右 (< -8°) 走一次 SCAN_ALIGN 拉回中轴再进 P0，避免制动惯性把目标甩出右边沿引发超时。 */
    if (bearing_now >= MATCH_SCAN_DIRECT_MIN_BEARING_DEG)
    {
        match_start_approach_unlocked(now_ms);
    }
    else
    {
        enter_scan_align(bearing_now, cand->has_abs_yaw, cand->abs_yaw_rad, now_ms);
    }
}

static void repos_brake_to_wait_end(bool need_brake)
{
    if (need_brake)
    {
        chassis_brake_stop();
    }
    if (fabsf(match_work.chassis.distance_mm) < MATCH_REPOS_MIN_PROGRESS_MM)
    {
        match_ctx.repos_cycle++;
    }
    match_ctx.repos_phase = MATCH_SUB_PHASE_WAIT_END;
}

void match_enter_obs_confirm(uint32_t now_ms)
{
    mission_servo_prepare(SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    mission_frame_sync(&match_ctx.frame, now_ms, &match_work.snap);
    match_ctx.confirm_hits = 0U;
    match_ctx.confirm_misses = 0U;
    match_ctx.confirm_cand_misses = 0U;
    match_ctx.confirm_has_cand = false;
    match_ctx.confirm_first_ms = 0U;
    match_set_state(MATCH_OBS_CONFIRM, now_ms);
}

void match_enter_scan_field(uint32_t now_ms)
{
    mission_servo_prepare(SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    mission_frame_sync(&match_ctx.frame, now_ms, &match_work.snap);
    match_ctx.scan_hits = 0U;
    match_ctx.scan_pri.valid = false;
    match_ctx.scan_chl.valid = false;
    match_ctx.scan_chl_active = false;
    match_ctx.scan_chl_used = false;
    match_ctx.scan_chl_start_ms = 0U;
    mission_spin_scan_reset(&match_ctx.spin_scan, now_ms);
    match_set_state(MATCH_SCAN_FIELD, now_ms);
}

void match_enter_reposition(uint32_t now_ms)
{
    static const float center_offsets_deg[5] = {0.0f, 45.0f, -45.0f, 90.0f, -90.0f};
    mission_servo_prepare(SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);

    float anchor_yaw = 0.0f;
    heading_get_status(&match_work.heading);
    const bool has_anchor =
        match_work.heading.valid && motion_history_get_base_yaw_anchor(&anchor_yaw, NULL, NULL);
    const float off_deg = center_offsets_deg[match_ctx.repos_cycle % 5U];
    match_ctx.repos_cycle++;
    const float target_yaw =
        has_anchor ? mission_wrap_pi(anchor_yaw + MISSION_PI + off_deg * MISSION_DEG_TO_RAD) : 0.0f;
    mission_align_turn_init(&match_ctx.align_turn, has_anchor, target_yaw, 75.0f,
                            MISSION_MATCH_ALIGN_DEADBAND_DEG);
    match_ctx.repos_phase = MATCH_SUB_PHASE_TURNING;
    match_ctx.consec_mixed_rejects = 0U;
    match_ctx.consec_pick_fails = 0U;
    match_ctx.pending_hint.valid = false;
    match_clear_skip_wides();

    taskENTER_CRITICAL();
    match_ctx.status.reposition_count++;
    match_ctx.status.state = MATCH_REPOSITION;
    match_ctx.status.state_enter_ms = now_ms;
    match_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

void match_enter_unstick(bool holding_load, uint32_t now_ms)
{
    match_ctx.unstick_holding_load = holding_load;
    match_ctx.unstick_phase = MATCH_SUB_PHASE_WAIT_DRIVE;
    match_ctx.consec_unsticks++;
    match_clear_skip_wides();
    taskENTER_CRITICAL();
    match_ctx.status.unstick_count++;
    match_ctx.status.state = MATCH_UNSTICK;
    match_ctx.status.state_enter_ms = now_ms;
    match_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

void match_step_obs_confirm(uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);
    if ((uint32_t)(now_ms - match_ctx.status.state_enter_ms) >=
        (MISSION_MATCH_CONFIRM_TIMEOUT_MS + MATCH_CLOSE_TIMEOUT_MS))
    {
        match_enter_scan_field(now_ms);
        return;
    }

    if (!mission_poll_settled_frame(&match_ctx.frame, now_ms, &servo, SERVO_GIMBAL_SEARCH,
                                    MISSION_GRIPPER_CLOSE_MS, true, &match_work.snap, NULL))
    {
        return;
    }

    if (match_ctx.confirm_has_cand &&
        (uint32_t)(now_ms - match_ctx.confirm_first_ms) > MISSION_MATCH_LOCK_SAMPLE_SPAN_MS)
    {
        match_ctx.confirm_has_cand = false;
        match_ctx.confirm_hits = 0U;
        match_ctx.confirm_cand_misses = 0U;
    }

    mission_select_unlocked_opts_t opts;
    match_build_select_opts(now_ms, &opts);
    opts.obs_mode = MISSION_SEL_OBS_STATIC;
    if (match_ctx.confirm_has_cand)
    {
        opts.primary_hint = (mission_select_target_hint_t){
            .valid = true,
            .pick_kind = match_ctx.confirm_kind,
            .class_a = match_ctx.confirm_class_a,
            .class_b = match_ctx.confirm_class_b,
            .exp_bearing_deg = match_ctx.confirm_bearing_deg,
            .exp_range_mm = match_ctx.confirm_range_mm
        };
    }

    const bool has_best =
        (match_work.snap.link_state == VISION_LINK_OK_TARGETS) &&
        mission_select_unlocked_target(&match_work.snap, &servo, now_ms,
                                       match_ctx.status.team_is_red,
                                       VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts,
                                       &match_work.sel);

    if (match_ctx.confirm_has_cand)
    {
        const mission_select_hint_status_t hst =
            (match_work.snap.link_state == VISION_LINK_OK_EMPTY)
                ? MISSION_HINT_MISSING
                : match_work.sel.primary_hint_status;
        if (hst == MISSION_HINT_OK && match_work.sel.primary_hint_cand.valid)
        {
            const mission_select_candidate_t *c = &match_work.sel.primary_hint_cand;
            match_ctx.confirm_hits++;
            match_ctx.confirm_misses = 0U;
            match_ctx.confirm_cand_misses = 0U;
            match_ctx.confirm_bearing_deg = c->geo.bearing_deg;
            match_ctx.confirm_range_mm = c->geo.range_mm;
            match_ctx.target_class_id = c->locked_class_id;
            match_ctx.target_capture_mask = c->capture_mask;
            taskENTER_CRITICAL();
            match_ctx.status.last_pick_kind = c->kind;
            taskEXIT_CRITICAL();

            if (match_ctx.confirm_hits >= MISSION_MATCH_CONFIRM_FRAMES)
            {
                heading_get_status(&match_work.heading);
                match_scan_cand_t cand;
                fill_scan_cand_from_fields(&cand, c->kind, c->locked_class_id, c->member_count,
                                           c->member_class, c->capture_mask, c->geo.bearing_deg,
                                           c->geo.range_mm, c->utility, c->need_static_width_check,
                                           now_ms, now_ms, &match_work.heading);
                save_pending_hint_cand(&cand);
                match_start_approach_unlocked(now_ms);
            }
            return;
        }
        if (hst == MISSION_HINT_MISSING)
        {
            /* 隔帧漏检容错 1 帧（A -> miss -> A），连续 2 帧缺失才释放原候选。 */
            match_ctx.confirm_cand_misses++;
            if (match_ctx.confirm_cand_misses < 2U)
            {
                return;
            }
        }
        match_ctx.confirm_has_cand = false;
        match_ctx.confirm_hits = 0U;
        match_ctx.confirm_cand_misses = 0U;
    }

    if (has_best)
    {
        match_ctx.confirm_has_cand = true;
        match_ctx.confirm_hits = 1U;
        match_ctx.confirm_misses = 0U;
        match_ctx.confirm_cand_misses = 0U;
        match_ctx.confirm_first_ms = now_ms;
        match_ctx.confirm_kind = match_work.sel.kind;
        match_ctx.confirm_class_a = match_work.sel.locked_class_id;
        match_ctx.confirm_class_b =
            (match_work.sel.member_count == 2U) ? match_work.sel.member_class[1] : 0xFFU;
        match_ctx.confirm_bearing_deg = match_work.sel.geo.bearing_deg;
        match_ctx.confirm_range_mm = match_work.sel.geo.range_mm;
        match_ctx.target_class_id = match_work.sel.locked_class_id;
        match_ctx.target_capture_mask = match_work.sel.capture_mask;
        taskENTER_CRITICAL();
        match_ctx.status.last_pick_kind = match_work.sel.kind;
        taskEXIT_CRITICAL();

        if (match_ctx.confirm_hits >= MISSION_MATCH_CONFIRM_FRAMES)
        {
            heading_get_status(&match_work.heading);
            match_scan_cand_t cand;
            fill_scan_cand_from_fields(&cand, match_work.sel.kind, match_work.sel.locked_class_id,
                                       match_work.sel.member_count, match_work.sel.member_class,
                                       match_work.sel.capture_mask, match_work.sel.geo.bearing_deg,
                                       match_work.sel.geo.range_mm, match_work.sel.utility,
                                       match_work.sel.need_static_width_check, now_ms, now_ms,
                                       &match_work.heading);
            save_pending_hint_cand(&cand);
            match_start_approach_unlocked(now_ms);
        }
        return;
    }

    match_ctx.confirm_hits = 0U;
    match_ctx.confirm_misses++;
    if (match_ctx.confirm_misses >= MISSION_MATCH_CONFIRM_MAX_MISSES)
    {
        match_enter_scan_field(now_ms);
    }
}

void match_step_scan_field(uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);

    const uint32_t scan_timeout_ms =
        mission_calc_spin_scan_timeout_ms(match_ctx.cfg.scan_omega_dps);
    const mission_spin_scan_state_t spin = mission_spin_scan_step(
        &match_ctx.spin_scan, &match_ctx.wheel_wait, &match_ctx.frame, &servo,
        match_ctx.cfg.scan_omega_dps, MATCH_CLOSE_TIMEOUT_MS + 1000U,
        scan_timeout_ms, now_ms, &match_work.chassis, &match_work.wheel,
        &match_work.heading, &match_work.snap);
    if (spin == MISSION_SPIN_WAIT_START)
    {
        return;
    }
    if (spin == MISSION_SPIN_COMPLETE)
    {
        taskENTER_CRITICAL();
        match_ctx.status.last_scan_end_reason = (uint8_t)match_ctx.spin_scan.end_reason;
        if (match_ctx.spin_scan.end_reason == MISSION_SPIN_END_FULL_360)
        {
            match_ctx.status.full_spin_count++;
        }
        taskEXIT_CRITICAL();
        /* IMU 转满 360° 或达到扫描超时仍无合法目标 -> 已电制动，切入安全换位杜绝原地空转。 */
        match_enter_reposition(now_ms);
        return;
    }
    if (spin == MISSION_SPIN_ABORTED)
    {
        match_enter_finish(MATCH_RES_ABORTED, now_ms);
        return;
    }
    if (spin != MISSION_SPIN_RUNNING)
    {
        match_enter_finish(MATCH_RES_FAULT, now_ms);
        return;
    }

    /* 高分挑战者等待窗口（固定 90 ms 上限）：超时未确认挑战者 B 时立即回退锁定已确认的 A。 */
    if (match_ctx.scan_chl_active &&
        (uint32_t)(now_ms - match_ctx.scan_chl_start_ms) >= MISSION_MATCH_SCAN_CHALLENGE_WAIT_MS)
    {
        match_ctx.scan_chl_active = false;
        commit_scan_candidate(&match_ctx.scan_pri, now_ms);
        return;
    }

    uint32_t capture_ms = 0U;
    if (!mission_poll_settled_frame(&match_ctx.frame, now_ms, &servo, SERVO_GIMBAL_SEARCH,
                                    MISSION_GRIPPER_CLOSE_MS, true, &match_work.snap, &capture_ms))
    {
        if (vision_obs_is_stale_or_fault(&match_work.snap, VISION_FRAME_TIMEOUT_MS))
        {
            match_ctx.spin_scan.vision_healthy = false;
        }
        return;
    }
    if (match_ctx.spin_scan.valid_frames < 65535U)
    {
        match_ctx.spin_scan.valid_frames++;
    }

    heading_get_status(&match_work.heading);
    mission_select_unlocked_opts_t opts;
    match_build_select_opts(now_ms, &opts);
    opts.obs_mode = MISSION_SEL_OBS_SPIN;
    if (match_ctx.scan_pri.valid)
    {
        opts.primary_hint = (mission_select_target_hint_t){
            .valid = true,
            .pick_kind = match_ctx.scan_pri.kind,
            .class_a = match_ctx.scan_pri.class_a,
            .class_b = match_ctx.scan_pri.class_b,
            .exp_bearing_deg = predict_cand_capture_bearing_deg(
                &match_ctx.scan_pri, &match_work.heading, capture_ms, now_ms),
            .exp_range_mm = match_ctx.scan_pri.range_mm
        };
    }
    if (match_ctx.scan_chl_active && match_ctx.scan_chl.valid)
    {
        opts.challenger_hint = (mission_select_target_hint_t){
            .valid = true,
            .pick_kind = match_ctx.scan_chl.kind,
            .class_a = match_ctx.scan_chl.class_a,
            .class_b = match_ctx.scan_chl.class_b,
            .exp_bearing_deg = predict_cand_capture_bearing_deg(
                &match_ctx.scan_chl, &match_work.heading, capture_ms, now_ms),
            .exp_range_mm = match_ctx.scan_chl.range_mm
        };
    }

    const bool sel_ok =
        (match_work.snap.link_state == VISION_LINK_OK_TARGETS) &&
        mission_select_unlocked_target(&match_work.snap, &servo, now_ms,
                                       match_ctx.status.team_is_red,
                                       VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts,
                                       &match_work.sel);
    const bool has_best =
        sel_ok && scan_bearing_in_acquire_window(match_work.sel.geo.bearing_deg,
                                                 match_ctx.cfg.scan_omega_dps);

    /* 分支 1：正处于高分挑战者 B 等待窗口（最多 1 帧，不向 C 链式延期）。 */
    if (match_ctx.scan_chl_active)
    {
        match_ctx.scan_chl_active = false;
        const mission_select_hint_status_t chl_st =
            (match_work.snap.link_state == VISION_LINK_OK_EMPTY)
                ? MISSION_HINT_MISSING
                : match_work.sel.challenger_hint_status;
        if (chl_st == MISSION_HINT_OK && match_work.sel.challenger_hint_cand.valid)
        {
            const mission_select_candidate_t *c = &match_work.sel.challenger_hint_cand;
            fill_scan_cand_from_fields(&match_ctx.scan_chl, c->kind, c->locked_class_id,
                                       c->member_count, c->member_class, c->capture_mask,
                                       c->geo.bearing_deg, c->geo.range_mm, c->utility,
                                       c->need_static_width_check, capture_ms, now_ms,
                                       &match_work.heading);
            commit_scan_candidate(&match_ctx.scan_chl, now_ms);
            return;
        }
        if (match_work.snap.link_state == VISION_LINK_OK_TARGETS &&
            match_work.sel.primary_hint_status == MISSION_HINT_OK &&
            match_work.sel.primary_hint_cand.valid)
        {
            const mission_select_candidate_t *c = &match_work.sel.primary_hint_cand;
            fill_scan_cand_from_fields(&match_ctx.scan_pri, c->kind, c->locked_class_id,
                                       c->member_count, c->member_class, c->capture_mask,
                                       c->geo.bearing_deg, c->geo.range_mm, c->utility,
                                       c->need_static_width_check, capture_ms, now_ms,
                                       &match_work.heading);
        }
        commit_scan_candidate(&match_ctx.scan_pri, now_ms);
        return;
    }

    /* 分支 2：已持有第 1 帧候选 A，检验同目标连续第 2 帧确认与高分挑战者 B。 */
    if (match_ctx.scan_pri.valid)
    {
        const mission_select_hint_status_t pri_st =
            (match_work.snap.link_state == VISION_LINK_OK_EMPTY)
                ? MISSION_HINT_MISSING
                : match_work.sel.primary_hint_status;
        if (pri_st == MISSION_HINT_OK && match_work.sel.primary_hint_cand.valid)
        {
            const mission_select_candidate_t *c = &match_work.sel.primary_hint_cand;
            fill_scan_cand_from_fields(&match_ctx.scan_pri, c->kind, c->locked_class_id,
                                       c->member_count, c->member_class, c->capture_mask,
                                       c->geo.bearing_deg, c->geo.range_mm, c->utility,
                                       c->need_static_width_check, capture_ms, now_ms,
                                       &match_work.heading);
            match_ctx.scan_hits++;
            match_ctx.target_class_id = match_ctx.scan_pri.class_a;
            match_ctx.target_capture_mask = match_ctx.scan_pri.capture_mask;
            taskENTER_CRITICAL();
            match_ctx.status.last_pick_kind = match_ctx.scan_pri.kind;
            taskEXIT_CRITICAL();

            if (match_ctx.scan_hits >= MISSION_MATCH_CONFIRM_FRAMES)
            {
                const bool best_is_pri =
                    has_best && (match_work.sel.kind == c->kind) &&
                    (match_work.sel.target_index == c->target_index) &&
                    (match_work.sel.pair_index == c->pair_index);
                const uint32_t spin_elapsed =
                    (uint32_t)(now_ms - match_ctx.spin_scan.spin_start_ms);
                const bool rem_ok = (spin_elapsed + MATCH_SCAN_CHALLENGE_MIN_REM_MS < scan_timeout_ms);
                if (!match_ctx.scan_chl_used && has_best && !best_is_pri &&
                    !match_work.sel.need_static_width_check &&
                    match_work.sel.utility >
                        (MISSION_MATCH_SCAN_CHALLENGE_RATIO * match_ctx.scan_pri.utility) &&
                    match_ctx.scan_pri.bearing_now_deg >= MATCH_SCAN_CHALLENGE_MIN_A_BEARING_DEG &&
                    rem_ok)
                {
                    fill_scan_cand_from_fields(&match_ctx.scan_chl, match_work.sel.kind,
                                               match_work.sel.locked_class_id,
                                               match_work.sel.member_count,
                                               match_work.sel.member_class,
                                               match_work.sel.capture_mask,
                                               match_work.sel.geo.bearing_deg,
                                               match_work.sel.geo.range_mm,
                                               match_work.sel.utility,
                                               match_work.sel.need_static_width_check,
                                               capture_ms, now_ms, &match_work.heading);
                    match_ctx.scan_chl_active = true;
                    match_ctx.scan_chl_used = true;
                    match_ctx.scan_chl_start_ms = now_ms;
                    return;
                }
                commit_scan_candidate(&match_ctx.scan_pri, now_ms);
            }
            return;
        }

        /* A -> B 或 A 消失/冲突：绝不沿用 A 的帧数直接锁定 B，重置从新候选第 1 帧重新计数。 */
        match_ctx.scan_pri.valid = false;
        match_ctx.scan_hits = 0U;
    }

    /* 分支 3：无前序候选，记录当前最优合法候选为第 1 帧。 */
    if (has_best)
    {
        fill_scan_cand_from_fields(&match_ctx.scan_pri, match_work.sel.kind,
                                   match_work.sel.locked_class_id,
                                   match_work.sel.member_count, match_work.sel.member_class,
                                   match_work.sel.capture_mask, match_work.sel.geo.bearing_deg,
                                   match_work.sel.geo.range_mm, match_work.sel.utility,
                                   match_work.sel.need_static_width_check, capture_ms, now_ms,
                                   &match_work.heading);
        match_ctx.scan_hits = 1U;
        match_ctx.target_class_id = match_ctx.scan_pri.class_a;
        match_ctx.target_capture_mask = match_ctx.scan_pri.capture_mask;
        taskENTER_CRITICAL();
        match_ctx.status.last_pick_kind = match_ctx.scan_pri.kind;
        taskEXIT_CRITICAL();
        if (match_ctx.scan_hits >= MISSION_MATCH_CONFIRM_FRAMES)
        {
            commit_scan_candidate(&match_ctx.scan_pri, now_ms);
        }
    }
    else
    {
        match_ctx.scan_hits = 0U;
    }
}

void match_step_scan_align(uint32_t now_ms)
{
    const mission_step_status_t st =
        mission_align_turn_step(&match_ctx.align_turn, &match_ctx.wheel_wait, now_ms,
                                &match_work.chassis, &match_work.wheel, &match_work.heading);
    if (st == MISSION_STEP_BUSY)
    {
        return;
    }
    if (st == MISSION_STEP_ABORTED)
    {
        match_enter_finish(MATCH_RES_ABORTED, now_ms);
        return;
    }
    if (st != MISSION_STEP_DONE)
    {
        match_enter_finish(MATCH_RES_FAULT, now_ms);
        return;
    }
    match_start_approach_unlocked(now_ms);
}

void match_step_reposition(uint32_t now_ms)
{
    if (match_ctx.repos_phase == MATCH_SUB_PHASE_TURNING)
    {
        const mission_step_status_t st =
            mission_align_turn_step(&match_ctx.align_turn, &match_ctx.wheel_wait, now_ms,
                                    &match_work.chassis, &match_work.wheel, &match_work.heading);
        if (st == MISSION_STEP_BUSY)
        {
            return;
        }
        if (st == MISSION_STEP_ABORTED)
        {
            match_enter_finish(MATCH_RES_ABORTED, now_ms);
            return;
        }
        if (st != MISSION_STEP_DONE)
        {
            match_enter_finish(MATCH_RES_FAULT, now_ms);
            return;
        }
        if (!chassis_start_straight(match_ctx.cfg.repos_v_mm_s, MATCH_REPOS_DRIVE_TIMEOUT_MS,
                                    match_ctx.cfg.repos_dist_mm))
        {
            match_enter_finish(MATCH_RES_FAULT, now_ms);
            return;
        }
        mission_frame_sync(&match_ctx.frame, now_ms, &match_work.snap);
        match_ctx.repos_phase = MATCH_SUB_PHASE_DRIVING;
        return;
    }

    if (match_ctx.repos_phase == MATCH_SUB_PHASE_DRIVING)
    {
        chassis_get_status(&match_work.chassis);
        const mission_chassis_outcome_t outcome = mission_chassis_check_done(&match_work.chassis);
        if (outcome != MISSION_CHASSIS_RUNNING)
        {
            if (outcome == MISSION_CHASSIS_ABORTED)
            {
                match_enter_finish(MATCH_RES_ABORTED, now_ms);
                return;
            }
            repos_brake_to_wait_end(false);
            return;
        }

        /* 换位行进中保持视觉健康、蓝块走廊、对方基地禁区（含延迟补偿）与前向近距防撞簇哨兵。 */
        vision_obs_get_snapshot(now_ms, &match_work.snap);
        if (vision_obs_is_stale_or_fault(&match_work.snap, VISION_FRAME_TIMEOUT_MS))
        {
            repos_brake_to_wait_end(true);
            return;
        }

        servo_status_t servo;
        servo_get_status(&servo);
        uint32_t capture_ms = 0U;
        if (!mission_poll_settled_frame(&match_ctx.frame, now_ms, &servo, SERVO_GIMBAL_SEARCH,
                                        MISSION_GRIPPER_CLOSE_MS, true, &match_work.snap,
                                        &capture_ms))
        {
            return;
        }

        float rem = match_ctx.cfg.repos_dist_mm - fabsf(match_work.chassis.distance_mm);
        if (rem < 0.0f)
        {
            rem = 0.0f;
        }
        if (vision_geo_has_corridor_hazard(&match_work.snap, &servo, now_ms, VISION_MASK_BLUE_ONLY,
                                           VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, rem + 140.0f,
                                           MISSION_VEHICLE_BODY_HALF_Y_MM, NULL))
        {
            repos_brake_to_wait_end(true);
            return;
        }

        vision_geo_eval_base_nav(&match_work.snap, &servo, now_ms, match_ctx.status.team_is_red,
                                 VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &match_work.nav);
        bool opp_hazard = mission_has_opp_base_hazard(&match_work.nav);
        if (!opp_hazard && match_work.nav.opp_base_seen && match_work.nav.opp_base_dist_valid)
        {
            float opp_x_now = match_work.nav.opp_base_bottom_x_mm;
            float opp_y_now = 0.0f;
            (void)motion_history_compensate_point(capture_ms, now_ms,
                                                  match_work.nav.opp_base_bottom_x_mm, 0.0f,
                                                  &opp_x_now, &opp_y_now);
            if (opp_x_now < MISSION_APPROACH_OPP_BASE_MIN_X_MM)
            {
                opp_hazard = true;
            }
        }
        if (opp_hazard)
        {
            repos_brake_to_wait_end(true);
            return;
        }

        float min_x = 0.0f;
        if (mission_select_has_forward_cluster(&match_work.snap, &servo, now_ms,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
                                               MISSION_MATCH_REPOS_STOP_X_MM + 100.0f,
                                               MISSION_MATCH_REPOS_CORRIDOR_Y_MM, &min_x))
        {
            float near_x = min_x;
            float near_y = 0.0f;
            (void)motion_history_compensate_point(capture_ms, now_ms, min_x, 0.0f, &near_x,
                                                  &near_y);
            if (near_x <= MISSION_MATCH_REPOS_STOP_X_MM)
            {
                repos_brake_to_wait_end(true);
            }
        }
        return;
    }

    if (!match_require_wheels_released(now_ms))
    {
        return;
    }
    if (!match_ctx.status.unlocked)
    {
        match_restart_opening_preserve_anchor(now_ms);
    }
    else
    {
        match_enter_obs_confirm(now_ms);
    }
}

void match_step_unstick(uint32_t now_ms)
{
    /* 阶段 1：等子任务全部退回 IDLE 且双轮彻底释轮后启动 300 mm/s 倒车 150 mm。 */
    if (match_ctx.unstick_phase == MATCH_SUB_PHASE_WAIT_DRIVE)
    {
        if (mission_opening_is_active() || mission_owner_current() != MISSION_OWNER_NONE)
        {
            return;
        }
        if (!match_require_wheels_released(now_ms))
        {
            return;
        }
        if (!chassis_start_straight(-MISSION_V_REVERSE_MM_S, MATCH_UNSTICK_DRIVE_TIMEOUT_MS,
                                    MISSION_UNSTICK_BACK_MM))
        {
            match_enter_finish(MATCH_RES_FAULT, now_ms);
            return;
        }
        match_ctx.unstick_phase = MATCH_SUB_PHASE_DRIVING;
        return;
    }

    if (match_ctx.unstick_phase == MATCH_SUB_PHASE_DRIVING)
    {
        chassis_get_status(&match_work.chassis);
        const mission_chassis_outcome_t outcome = mission_chassis_check_done(&match_work.chassis);
        if (outcome == MISSION_CHASSIS_RUNNING)
        {
            return;
        }
        if (outcome == MISSION_CHASSIS_ABORTED)
        {
            match_enter_finish(MATCH_RES_ABORTED, now_ms);
            return;
        }
        match_ctx.unstick_phase = MATCH_SUB_PHASE_WAIT_TURN;
        return;
    }

    if (match_ctx.unstick_phase == MATCH_SUB_PHASE_WAIT_TURN)
    {
        if (!match_require_wheels_released(now_ms))
        {
            return;
        }
        const float turn_deg = (float)match_ctx.unstick_turn_sign * MISSION_UNSTICK_TURN_DEG;
        match_ctx.unstick_turn_sign = (int8_t)(-match_ctx.unstick_turn_sign);
        if (!chassis_start_turn(turn_deg))
        {
            match_enter_finish(MATCH_RES_FAULT, now_ms);
            return;
        }
        match_ctx.unstick_phase = MATCH_SUB_PHASE_TURNING;
        return;
    }

    if (match_ctx.unstick_phase == MATCH_SUB_PHASE_TURNING)
    {
        chassis_get_status(&match_work.chassis);
        const mission_chassis_outcome_t outcome = mission_chassis_check_done(&match_work.chassis);
        if (outcome == MISSION_CHASSIS_RUNNING)
        {
            return;
        }
        if (outcome == MISSION_CHASSIS_ABORTED)
        {
            match_enter_finish(MATCH_RES_ABORTED, now_ms);
            return;
        }
        match_ctx.unstick_phase = MATCH_SUB_PHASE_WAIT_END;
        return;
    }

    if (!match_require_wheels_released(now_ms))
    {
        return;
    }

    if (match_ctx.unstick_holding_load)
    {
        if (match_ctx.consec_unsticks >= MISSION_UNSTICK_MAX_CONSEC)
        {
            match_ctx.consec_unsticks = 0U;
        }
        if (!match_ctx.status.unlocked)
        {
            /* 首趟闭爪持绿块脱困后继续由 deliver 送回并确认解锁，不丢失已抓单绿块。 */
            match_ctx.pending_profile = DELIVER_PROFILE_SUPPLY;
            match_ctx.pending_load = (capture_p1_load_t){
                .type = CAPTURE_LOAD_SUPPLY,
                .green_count = 1U
            };
        }
        match_start_deliver_pending(now_ms);
        return;
    }

    if (match_ctx.consec_unsticks >= MISSION_UNSTICK_MAX_CONSEC)
    {
        match_ctx.consec_unsticks = 0U;
        if (!match_ctx.status.unlocked)
        {
            match_restart_opening_preserve_anchor(now_ms);
        }
        else
        {
            /* 空爪连续脱困满 3 次：主动向场内安全换位脱离卡滞区域，而非原地继续扫。 */
            match_enter_reposition(now_ms);
        }
        return;
    }

    if (!match_ctx.status.unlocked)
    {
        match_restart_opening_preserve_anchor(now_ms);
    }
    else
    {
        match_enter_scan_field(now_ms);
    }
}
