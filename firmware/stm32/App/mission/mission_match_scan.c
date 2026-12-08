#include "mission_match_internal.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stddef.h>

#define MATCH_VW_CMD_MS 500U
#define MATCH_VW_REFRESH_MS 100U
#define MATCH_CLOSE_TIMEOUT_MS 1000U
#define MATCH_MAX_SCAN_CYCLES 2U
#define MATCH_REPOS_DRIVE_TIMEOUT_MS 3500U
#define MATCH_UNSTICK_DRIVE_TIMEOUT_MS 2000U
#define MATCH_SCAN_DIRECT_MIN_BEARING_DEG (-5.0f)
#define MATCH_REPOS_MIN_PROGRESS_MM 150.0f

static void save_pending_hint(const mission_select_unlocked_result_t *sel, bool has_abs_yaw,
                              float abs_yaw_rad)
{
    match_ctx.pending_hint = (approach_p0_target_hint_t){
        .valid = true,
        .class_id = sel->locked_class_id,
        .capture_mask = sel->capture_mask,
        .pick_kind = sel->kind,
        .has_abs_yaw = has_abs_yaw,
        .target_yaw_rad = abs_yaw_rad,
        .expected_range_mm = sel->geo.range_mm
    };
}

static void enter_scan_align(float bearing_deg, bool has_abs_yaw, float target_yaw_rad,
                             bool then_scan, uint32_t now_ms)
{
    match_ctx.align_bearing_deg = bearing_deg;
    match_ctx.align_has_abs_yaw = has_abs_yaw;
    match_ctx.align_target_yaw_rad = target_yaw_rad;
    match_ctx.align_turn_started = false;
    match_ctx.align_then_scan = then_scan;
    match_ctx.wheel_wait.waiting = false;
    taskENTER_CRITICAL();
    match_ctx.status.state = MATCH_SCAN_ALIGN;
    match_ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

void match_enter_avoid_turn(float turn_deg, uint32_t now_ms)
{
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
    enter_scan_align(turn_deg, false, 0.0f, true, now_ms);
}

void match_enter_obs_confirm(bool after_align, uint32_t now_ms)
{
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
    mission_frame_sync(&match_ctx.frame, now_ms, &match_work.snap);
    match_ctx.confirm_hits = 0U;
    match_ctx.confirm_misses = 0U;
    match_ctx.confirm_after_align = after_align;
    taskENTER_CRITICAL();
    match_ctx.status.state = MATCH_OBS_CONFIRM;
    match_ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

void match_enter_scan_field(uint32_t now_ms)
{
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
    mission_frame_sync(&match_ctx.frame, now_ms, &match_work.snap);
    match_ctx.scan_hits = 0U;
    match_ctx.scan_spinning = false;
    match_ctx.scan_spin_start_ms = now_ms;
    match_ctx.wheel_wait.waiting = false;
    taskENTER_CRITICAL();
    match_ctx.status.state = MATCH_SCAN_FIELD;
    match_ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

void match_enter_reposition(uint32_t now_ms)
{
    static const float center_offsets_deg[5] = {0.0f, 45.0f, -45.0f, 90.0f, -90.0f};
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

    float anchor_yaw = 0.0f;
    heading_get_status(&match_work.heading);
    const bool has_anchor =
        match_work.heading.valid && motion_history_get_base_yaw_anchor(&anchor_yaw, NULL, NULL);
    const float off_deg = center_offsets_deg[match_ctx.repos_cycle % 5U];
    match_ctx.repos_cycle++;
    match_ctx.repos_has_abs_yaw = has_anchor;
    match_ctx.repos_target_yaw_rad =
        has_anchor ? mission_wrap_pi(anchor_yaw + MISSION_PI + off_deg * MISSION_DEG_TO_RAD) : 0.0f;
    match_ctx.repos_rel_turn_deg = 75.0f;
    match_ctx.repos_phase = MATCH_SUB_PHASE_WAIT_TURN;
    match_ctx.scan_align_cycles = 0U;
    match_ctx.consec_mixed_rejects = 0U;
    match_ctx.consec_pick_fails = 0U;
    match_ctx.pending_hint.valid = false;
    match_ctx.wheel_wait.waiting = false;

    taskENTER_CRITICAL();
    match_ctx.status.reposition_count++;
    match_ctx.status.state = MATCH_REPOSITION;
    match_ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

void match_enter_unstick(bool holding_load, uint32_t now_ms)
{
    match_ctx.unstick_holding_load = holding_load;
    match_ctx.unstick_phase = MATCH_SUB_PHASE_WAIT_DRIVE;
    match_ctx.consec_unsticks++;
    match_ctx.wheel_wait.waiting = false;
    taskENTER_CRITICAL();
    match_ctx.status.unstick_count++;
    match_ctx.status.state = MATCH_UNSTICK;
    match_ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

void match_step_obs_confirm(uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);
    if ((uint32_t)(now_ms - match_ctx.status.state_enter_ms) >=
        (MISSION_MATCH_CONFIRM_TIMEOUT_MS + MATCH_CLOSE_TIMEOUT_MS))
    {
        if (match_ctx.confirm_after_align && match_ctx.scan_align_cycles >= MATCH_MAX_SCAN_CYCLES)
        {
            match_enter_reposition(now_ms);
            return;
        }
        match_enter_scan_field(now_ms);
        return;
    }

    if (!mission_poll_settled_frame(&match_ctx.frame, now_ms, &servo, SERVO_GIMBAL_SEARCH,
                                    MISSION_GRIPPER_CLOSE_MS, true, &match_work.snap, NULL))
    {
        return;
    }

    mission_select_unlocked_opts_t opts;
    match_build_select_opts(now_ms, &opts);
    if (mission_select_unlocked_target(&match_work.snap, &servo, now_ms,
                                       match_ctx.status.team_is_red,
                                       VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts,
                                       &match_work.sel))
    {
        /* 连续 2 帧存在任意合法目标即直接进 P0（第 2 帧切至更高分目标时不清空计数，消除双目标竞争犹豫）。 */
        match_ctx.confirm_hits++;
        match_ctx.confirm_misses = 0U;
        match_ctx.target_class_id = match_work.sel.locked_class_id;
        match_ctx.target_capture_mask = match_work.sel.capture_mask;
        taskENTER_CRITICAL();
        match_ctx.status.last_pick_kind = match_work.sel.kind;
        taskEXIT_CRITICAL();

        if (match_ctx.confirm_hits >= MISSION_MATCH_CONFIRM_FRAMES)
        {
            /* 静止视野内已连采 2 帧合法目标：保留最新高分目标 Hint 直接进 P0，由 P0 唯一一次精转后直冲。 */
            heading_get_status(&match_work.heading);
            const bool has_abs = match_work.heading.valid;
            const float abs_yaw =
                has_abs ? (match_work.heading.yaw_rad +
                           match_work.sel.geo.bearing_deg * MISSION_DEG_TO_RAD)
                        : 0.0f;
            save_pending_hint(&match_work.sel, has_abs, abs_yaw);
            match_start_approach_unlocked(now_ms);
        }
        return;
    }

    match_ctx.confirm_hits = 0U;
    match_ctx.confirm_misses++;
    if (match_ctx.confirm_misses >= MISSION_MATCH_CONFIRM_MAX_MISSES)
    {
        if (match_ctx.confirm_after_align && match_ctx.scan_align_cycles >= MATCH_MAX_SCAN_CYCLES)
        {
            match_enter_reposition(now_ms);
            return;
        }
        match_enter_scan_field(now_ms);
    }
}

void match_step_scan_field(uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);

    if (!match_ctx.scan_spinning)
    {
        if ((uint32_t)(now_ms - match_ctx.status.state_enter_ms) >= MATCH_CLOSE_TIMEOUT_MS + 1000U)
        {
            match_enter_finish(MATCH_RES_FAULT, now_ms);
            return;
        }
        if (!match_require_wheels_released(now_ms))
        {
            return;
        }
        if (servo.gimbal_pose != SERVO_GIMBAL_SEARCH ||
            !mission_is_settled_at(servo.gimbal_changed_ms, VISION_GIMBAL_SETTLE_MS, now_ms,
                                   now_ms) ||
            servo.gripper_state != SERVO_GRIPPER_CLOSED ||
            !mission_is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_CLOSE_MS, now_ms,
                                   now_ms))
        {
            return;
        }
        if (!chassis_start_vw(0.0f, match_ctx.cfg.scan_omega_dps, MATCH_VW_CMD_MS))
        {
            match_enter_finish(MATCH_RES_FAULT, now_ms);
            return;
        }
        heading_get_status(&match_work.heading);
        match_ctx.scan_start_yaw_rad = match_work.heading.yaw_rad;
        match_ctx.scan_spinning = true;
        match_ctx.scan_spin_start_ms = now_ms;
        match_ctx.last_vw_ms = now_ms;
        mission_frame_sync(&match_ctx.frame, now_ms, &match_work.snap);
        return;
    }

    /* IMU 转满 360° 或达到扫描超时仍无合法目标 -> 电制动后切入安全换位，杜绝原地空转两三圈。 */
    heading_get_status(&match_work.heading);
    if ((match_work.heading.valid &&
         fabsf(match_work.heading.yaw_rad - match_ctx.scan_start_yaw_rad) >= 2.0f * MISSION_PI) ||
        (uint32_t)(now_ms - match_ctx.scan_spin_start_ms) >= MISSION_MATCH_SCAN_TIMEOUT_MS)
    {
        chassis_brake_stop();
        match_enter_reposition(now_ms);
        return;
    }

    chassis_get_status(&match_work.chassis);
    if (match_work.chassis.mode == CHASSIS_IDLE &&
        (match_work.chassis.stop_reason == 4U || match_work.chassis.stop_reason == 0U) &&
        (uint32_t)(now_ms - match_ctx.scan_spin_start_ms) > 50U)
    {
        match_enter_finish(MATCH_RES_ABORTED, now_ms);
        return;
    }

    if ((uint32_t)(now_ms - match_ctx.last_vw_ms) >= MATCH_VW_REFRESH_MS)
    {
        if (!chassis_start_vw(0.0f, match_ctx.cfg.scan_omega_dps, MATCH_VW_CMD_MS))
        {
            chassis_brake_stop();
            match_enter_finish(MATCH_RES_FAULT, now_ms);
            return;
        }
        match_ctx.last_vw_ms = now_ms;
    }

    uint32_t capture_ms = 0U;
    if (!mission_poll_settled_frame(&match_ctx.frame, now_ms, &servo, SERVO_GIMBAL_SEARCH,
                                    MISSION_GRIPPER_CLOSE_MS, true, &match_work.snap, &capture_ms))
    {
        return;
    }

    mission_select_unlocked_opts_t opts;
    match_build_select_opts(now_ms, &opts);
    if (mission_select_unlocked_target(&match_work.snap, &servo, now_ms,
                                       match_ctx.status.team_is_red,
                                       VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts,
                                       &match_work.sel))
    {
        float bearing_now = match_work.sel.geo.bearing_deg;
        (void)motion_history_compensate_bearing(capture_ms, now_ms,
                                                match_work.sel.geo.bearing_deg, &bearing_now);
        /* 任意合法候选连续命中 2 帧即刹停（滤除单帧误检，同时允许第 2 帧切至更高分目标不清零计数）。 */
        match_ctx.scan_hits++;
        match_ctx.target_class_id = match_work.sel.locked_class_id;
        match_ctx.target_capture_mask = match_work.sel.capture_mask;
        taskENTER_CRITICAL();
        match_ctx.status.last_pick_kind = match_work.sel.kind;
        taskEXIT_CRITICAL();

        if (match_ctx.scan_hits >= MISSION_MATCH_CONFIRM_FRAMES)
        {
            heading_get_status(&match_work.heading);
            const bool has_abs = match_work.heading.valid;
            const float abs_yaw =
                has_abs ? (match_work.heading.yaw_rad + bearing_now * MISSION_DEG_TO_RAD) : 0.0f;
            save_pending_hint(&match_work.sel, has_abs, abs_yaw);
            match_ctx.scan_align_cycles++;
            chassis_brake_stop();
            /* CCW 扫描中目标在 bearing >= -5° 时制动后仍稳留视场内，直接携 Hint 进 P0；
             * 偏右 (< -5°) 走一次 SCAN_ALIGN 拉回中轴再进 P0，避免制动惯性把目标甩出右边沿引发超时。 */
            if (bearing_now >= MATCH_SCAN_DIRECT_MIN_BEARING_DEG)
            {
                match_start_approach_unlocked(now_ms);
            }
            else
            {
                enter_scan_align(bearing_now, has_abs, abs_yaw, false, now_ms);
            }
        }
    }
    else
    {
        match_ctx.scan_hits = 0U;
    }
}

void match_step_scan_align(uint32_t now_ms)
{
    if (!match_ctx.align_turn_started)
    {
        if (!match_require_wheels_released(now_ms))
        {
            return;
        }
        float turn_deg = match_ctx.align_bearing_deg;
        if (match_ctx.align_has_abs_yaw)
        {
            heading_get_status(&match_work.heading);
            if (match_work.heading.valid)
            {
                turn_deg = mission_wrap_deg_180(
                    (match_ctx.align_target_yaw_rad - match_work.heading.yaw_rad) *
                    MISSION_RAD_TO_DEG);
            }
        }
        if (fabsf(turn_deg) <= MISSION_MATCH_ALIGN_DEADBAND_DEG)
        {
            if (match_ctx.align_then_scan)
            {
                match_enter_scan_field(now_ms);
            }
            else
            {
                match_start_approach_unlocked(now_ms);
            }
            return;
        }
        if (!chassis_start_turn(turn_deg))
        {
            match_enter_finish(MATCH_RES_FAULT, now_ms);
            return;
        }
        match_ctx.align_turn_started = true;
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
    if (match_work.chassis.stop_reason != 1U)
    {
        match_enter_finish(MATCH_RES_FAULT, now_ms);
        return;
    }
    if (!match_require_wheels_released(now_ms))
    {
        return;
    }
    if (match_ctx.align_then_scan)
    {
        match_enter_scan_field(now_ms);
    }
    else
    {
        match_start_approach_unlocked(now_ms);
    }
}

void match_step_reposition(uint32_t now_ms)
{
    if (match_ctx.repos_phase == MATCH_SUB_PHASE_WAIT_TURN)
    {
        if (!match_require_wheels_released(now_ms))
        {
            return;
        }
        float turn_deg = match_ctx.repos_rel_turn_deg;
        if (match_ctx.repos_has_abs_yaw)
        {
            heading_get_status(&match_work.heading);
            if (match_work.heading.valid)
            {
                turn_deg = mission_wrap_deg_180(
                    (match_ctx.repos_target_yaw_rad - match_work.heading.yaw_rad) *
                    MISSION_RAD_TO_DEG);
            }
        }
        if (fabsf(turn_deg) <= MISSION_MATCH_ALIGN_DEADBAND_DEG)
        {
            match_ctx.repos_phase = MATCH_SUB_PHASE_WAIT_DRIVE;
            return;
        }
        if (!chassis_start_turn(turn_deg))
        {
            match_enter_finish(MATCH_RES_FAULT, now_ms);
            return;
        }
        match_ctx.repos_phase = MATCH_SUB_PHASE_TURNING;
        match_ctx.wheel_wait.waiting = false;
        return;
    }

    if (match_ctx.repos_phase == MATCH_SUB_PHASE_TURNING)
    {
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
        if (match_work.chassis.stop_reason != 1U)
        {
            match_enter_finish(MATCH_RES_FAULT, now_ms);
            return;
        }
        match_ctx.repos_phase = MATCH_SUB_PHASE_WAIT_DRIVE;
        return;
    }

    if (match_ctx.repos_phase == MATCH_SUB_PHASE_WAIT_DRIVE)
    {
        if (!match_require_wheels_released(now_ms))
        {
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
        match_ctx.wheel_wait.waiting = false;
        return;
    }

    if (match_ctx.repos_phase == MATCH_SUB_PHASE_DRIVING)
    {
        chassis_get_status(&match_work.chassis);
        if (match_work.chassis.mode == CHASSIS_IDLE)
        {
            if (match_work.chassis.stop_reason == 4U || match_work.chassis.stop_reason == 0U)
            {
                match_enter_finish(MATCH_RES_ABORTED, now_ms);
                return;
            }
            if (fabsf(match_work.chassis.distance_mm) < MATCH_REPOS_MIN_PROGRESS_MM)
            {
                match_ctx.repos_cycle++;
            }
            match_ctx.repos_phase = MATCH_SUB_PHASE_WAIT_END;
            return;
        }

        /* 换位行进中保持视觉健康、蓝块走廊、对方基地禁区与前向近距防撞簇哨兵。 */
        vision_obs_get_snapshot(now_ms, &match_work.snap);
        if (vision_obs_is_stale_or_fault(&match_work.snap, VISION_FRAME_TIMEOUT_MS))
        {
            chassis_brake_stop();
            if (fabsf(match_work.chassis.distance_mm) < MATCH_REPOS_MIN_PROGRESS_MM)
            {
                match_ctx.repos_cycle++;
            }
            match_ctx.repos_phase = MATCH_SUB_PHASE_WAIT_END;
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
        if (rem < 0.0f) { rem = 0.0f; }
        if (vision_geo_has_corridor_hazard(&match_work.snap, &servo, now_ms, VISION_MASK_BLUE_ONLY,
                                           VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, rem + 140.0f,
                                           MISSION_VEHICLE_BODY_HALF_Y_MM, NULL))
        {
            chassis_brake_stop();
            if (fabsf(match_work.chassis.distance_mm) < MATCH_REPOS_MIN_PROGRESS_MM)
            {
                match_ctx.repos_cycle++;
            }
            match_ctx.repos_phase = MATCH_SUB_PHASE_WAIT_END;
            return;
        }

        vision_geo_eval_base_nav(&match_work.snap, &servo, now_ms, match_ctx.status.team_is_red,
                                 VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &match_work.nav);
        if (mission_has_opp_base_hazard(&match_work.nav))
        {
            chassis_brake_stop();
            if (fabsf(match_work.chassis.distance_mm) < MATCH_REPOS_MIN_PROGRESS_MM)
            {
                match_ctx.repos_cycle++;
            }
            match_ctx.repos_phase = MATCH_SUB_PHASE_WAIT_END;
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
                chassis_brake_stop();
                if (fabsf(match_work.chassis.distance_mm) < MATCH_REPOS_MIN_PROGRESS_MM)
                {
                    match_ctx.repos_cycle++;
                }
                match_ctx.repos_phase = MATCH_SUB_PHASE_WAIT_END;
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
        match_enter_obs_confirm(false, now_ms);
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
        match_ctx.wheel_wait.waiting = false;
        return;
    }

    if (match_ctx.unstick_phase == MATCH_SUB_PHASE_DRIVING)
    {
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
        match_ctx.unstick_phase = MATCH_SUB_PHASE_WAIT_TURN;
        match_ctx.wheel_wait.waiting = false;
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
        match_ctx.wheel_wait.waiting = false;
        return;
    }

    if (match_ctx.unstick_phase == MATCH_SUB_PHASE_TURNING)
    {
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
        match_ctx.unstick_phase = MATCH_SUB_PHASE_WAIT_END;
        match_ctx.wheel_wait.waiting = false;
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
        match_record_class_failure(match_ctx.target_class_id);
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
