#include "mission_opening_internal.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stddef.h>

#define OPENING_CONFIRM_TIMEOUT_MS 1200U
#define OPENING_CONFIRM_MAX_MISSES 4U
#define OPENING_CLOSE_TIMEOUT_MS 1000U
#define OPENING_MAX_SCAN_CYCLES 4U

static void enter_obs_confirm(bool after_align, uint32_t now_ms)
{
    /* 全程保持闭爪搜寻与对准（仅在 M3 P1 抓块和 M4 基地释放时张爪），防物块卡入爪臂近车身间隙。 */
    mission_servo_prepare(SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    mission_frame_sync(&opening_ctx.frame, now_ms, &opening_work.snap);
    opening_ctx.confirm_hits = 0U;
    opening_ctx.confirm_misses = 0U;
    opening_ctx.confirm_after_align = after_align;
    opening_set_state(OPENING_OBS_CONFIRM, now_ms);
}

static void enter_scan_align(float bearing_deg, bool has_abs_yaw, float target_yaw_rad,
                             uint32_t now_ms)
{
    mission_align_turn_init(&opening_ctx.align_turn, has_abs_yaw, target_yaw_rad, bearing_deg,
                            MISSION_FIRST_ALIGN_DEADBAND_DEG);
    opening_set_state(OPENING_SCAN_ALIGN, now_ms);
}

void opening_enter_obs_scan(uint32_t now_ms)
{
    mission_servo_prepare(SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    mission_frame_sync(&opening_ctx.frame, now_ms, &opening_work.snap);
    opening_ctx.scan_hits = 0U;
    mission_spin_scan_reset(&opening_ctx.spin_scan, now_ms);
    /* 先在 opening_step_obs_scan 中等底盘彻底释放且 P0 + 闭爪稳态后再启动 45°/s 扫描，消除切档盲区与 CHASSIS_ERR。 */
    opening_set_state(OPENING_OBS_SCAN, now_ms);
}

static bool handle_drive_idle_to_obs(uint32_t now_ms)
{
    const mission_chassis_outcome_t outcome = mission_chassis_check_done(&opening_work.chassis);
    if (outcome == MISSION_CHASSIS_RUNNING)
    {
        return false;
    }
    if (outcome == MISSION_CHASSIS_ABORTED)
    {
        opening_publish_finish(OPENING_RES_ABORTED, now_ms);
        return true;
    }
    if (outcome != MISSION_CHASSIS_DONE)
    {
        opening_publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
        return true;
    }
    opening_set_state(OPENING_WAIT_OBS_STOP, now_ms);
    return true;
}

static void early_stop_to_obs(bool set_trigger_x, float trigger_x_mm, uint32_t now_ms)
{
    chassis_brake_stop();
    taskENTER_CRITICAL();
    opening_ctx.status.obs_early_stopped = true;
    if (set_trigger_x)
    {
        opening_ctx.status.obs_trigger_x_mm = trigger_x_mm;
    }
    opening_ctx.status.state = OPENING_WAIT_OBS_STOP;
    opening_ctx.status.state_enter_ms = now_ms;
    opening_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

void opening_step_depart_bumps(uint32_t now_ms)
{
    chassis_get_status(&opening_work.chassis);
    const float moved = fabsf(opening_work.chassis.distance_mm);
    opening_ctx.status.obs_stop_dist_mm = moved;

    if (handle_drive_idle_to_obs(now_ms))
    {
        return;
    }

    /* 越过减速带距离门槛后，锁存 bump_clear_ms 并无缝切入 TO_CENTER 启用前向早停哨兵。 */
    if (moved >= opening_ctx.cfg.bump_clear_mm)
    {
        opening_ctx.bump_clear_ms = now_ms;
        mission_frame_sync(&opening_ctx.frame, now_ms, &opening_work.snap);
        opening_set_state(OPENING_TO_CENTER, now_ms);
    }
}

void opening_step_to_center(uint32_t now_ms)
{
    chassis_get_status(&opening_work.chassis);
    opening_ctx.status.obs_stop_dist_mm = fabsf(opening_work.chassis.distance_mm);

    if (handle_drive_idle_to_obs(now_ms))
    {
        return;
    }

    /* 视觉断流、设备故障或持续收到过期帧时绝不以 600 mm/s 盲冲中心，立即主动电制动停车。 */
    vision_obs_get_snapshot(now_ms, &opening_work.snap);
    if (vision_obs_is_stale_or_fault(&opening_work.snap, VISION_FRAME_TIMEOUT_MS))
    {
        early_stop_to_obs(false, 0.0f, now_ms);
        return;
    }

    servo_status_t servo;
    servo_get_status(&servo);
    uint32_t capture_ms = 0U;
    if (!mission_poll_settled_frame(&opening_ctx.frame, now_ms, &servo, SERVO_GIMBAL_SEARCH, 0U,
                                    true, &opening_work.snap, &capture_ms))
    {
        return;
    }
    /* 剔除曝光时刻仍在减速带上的旧帧，避免过带俯仰瞬态引起误早停。 */
    if ((int32_t)(capture_ms - opening_ctx.bump_clear_ms) < 0)
    {
        return;
    }

    /* 哨兵 1：防误冲进对方安全区禁区（叠加 600 mm/s 运动延迟补偿）。 */
    vision_geo_eval_base_nav(&opening_work.snap, &servo, now_ms, opening_ctx.status.team_is_red,
                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opening_work.nav);
    bool opp_hazard = mission_has_opp_base_hazard(&opening_work.nav);
    float opp_x_now = opening_work.nav.opp_base_bottom_x_mm;
    if (!opp_hazard && opening_work.nav.opp_base_seen && opening_work.nav.opp_base_dist_valid)
    {
        float opp_y_now = 0.0f;
        (void)motion_history_compensate_point(capture_ms, now_ms,
                                              opening_work.nav.opp_base_bottom_x_mm, 0.0f,
                                              &opp_x_now, &opp_y_now);
        if (opp_x_now < MISSION_APPROACH_OPP_BASE_MIN_X_MM)
        {
            opp_hazard = true;
        }
    }
    if (opp_hazard)
    {
        early_stop_to_obs(true, opp_x_now, now_ms);
        return;
    }

    /* 哨兵 2：前方走廊发现中心方阵或散落物块进入早停距（含运动延迟补偿），立刻电制动停稳转入观察点。 */
    float nearest_x = 0.0f;
    if (mission_select_has_forward_cluster(&opening_work.snap, &servo, now_ms,
                                           VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
                                           opening_ctx.cfg.obs_stop_x_mm + 120.0f,
                                           opening_ctx.cfg.obs_corridor_y_mm, &nearest_x))
    {
        float near_x_now = nearest_x;
        float near_y_now = 0.0f;
        (void)motion_history_compensate_point(capture_ms, now_ms, nearest_x, 0.0f, &near_x_now,
                                              &near_y_now);
        if (near_x_now <= opening_ctx.cfg.obs_stop_x_mm)
        {
            early_stop_to_obs(true, near_x_now, now_ms);
        }
    }
}

void opening_step_wait_obs_stop(uint32_t now_ms)
{
    if (!opening_require_wheels_released(now_ms))
    {
        return;
    }
    /* M7 侧向破簇插槽预留在此处：M5/M6 默认保持闭爪直接进入中心观察点严格首趟选块。 */
    enter_obs_confirm(false, now_ms);
}

void opening_step_obs_confirm(uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);
    if ((uint32_t)(now_ms - opening_ctx.status.state_enter_ms) >=
        (OPENING_CONFIRM_TIMEOUT_MS + OPENING_CLOSE_TIMEOUT_MS))
    {
        if (opening_ctx.confirm_after_align &&
            opening_ctx.scan_align_cycles >= OPENING_MAX_SCAN_CYCLES)
        {
            opening_publish_finish(OPENING_RES_NO_GREEN, now_ms);
            return;
        }
        opening_enter_obs_scan(now_ms);
        return;
    }

    if (!mission_poll_settled_frame(&opening_ctx.frame, now_ms, &servo, SERVO_GIMBAL_SEARCH,
                                    MISSION_GRIPPER_CLOSE_MS, true, &opening_work.snap, NULL))
    {
        return;
    }

    if (mission_select_first_trip_green(&opening_work.snap, &servo, now_ms,
                                        opening_ctx.status.team_is_red,
                                        VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opening_work.sel))
    {
        opening_ctx.confirm_hits++;
        opening_ctx.confirm_misses = 0U;
        if (opening_ctx.confirm_hits >= MISSION_FIRST_CONFIRM_FRAMES)
        {
            /* 若选中的孤立绿块明显偏离中轴，先原地转正再交给首趟严格版 approach_p0。 */
            if (!opening_ctx.confirm_after_align &&
                fabsf(opening_work.sel.geo.bearing_deg) > MISSION_FIRST_ALIGN_DEADBAND_DEG)
            {
                heading_get_status(&opening_work.heading);
                const bool has_abs = opening_work.heading.valid;
                const float abs_yaw =
                    has_abs ? (opening_work.heading.yaw_rad +
                               opening_work.sel.geo.bearing_deg * MISSION_DEG_TO_RAD)
                            : 0.0f;
                enter_scan_align(opening_work.sel.geo.bearing_deg, has_abs, abs_yaw, now_ms);
            }
            else
            {
                opening_start_approach_first(now_ms);
            }
        }
        return;
    }

    opening_ctx.confirm_hits = 0U;
    opening_ctx.confirm_misses++;
    if (opening_ctx.confirm_misses >= OPENING_CONFIRM_MAX_MISSES)
    {
        if (opening_ctx.confirm_after_align &&
            opening_ctx.scan_align_cycles >= OPENING_MAX_SCAN_CYCLES)
        {
            opening_publish_finish(OPENING_RES_NO_GREEN, now_ms);
            return;
        }
        opening_enter_obs_scan(now_ms);
    }
}

void opening_step_obs_scan(uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);

    const mission_spin_scan_state_t spin = mission_spin_scan_step(
        &opening_ctx.spin_scan, &opening_ctx.wheel_wait, &opening_ctx.frame, &servo,
        MISSION_FIRST_SCAN_OMEGA_DPS, OPENING_CLOSE_TIMEOUT_MS + 1000U,
        MISSION_FIRST_SCAN_TIMEOUT_MS, now_ms, &opening_work.chassis, &opening_work.wheel,
        &opening_work.heading, &opening_work.snap);
    if (spin == MISSION_SPIN_WAIT_START)
    {
        return;
    }
    if (spin == MISSION_SPIN_COMPLETE)
    {
        opening_publish_finish(OPENING_RES_NO_GREEN, now_ms);
        return;
    }
    if (spin == MISSION_SPIN_ABORTED)
    {
        opening_publish_finish(OPENING_RES_ABORTED, now_ms);
        return;
    }
    if (spin != MISSION_SPIN_RUNNING)
    {
        opening_publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
        return;
    }

    uint32_t capture_ms = 0U;
    if (!mission_poll_settled_frame(&opening_ctx.frame, now_ms, &servo, SERVO_GIMBAL_SEARCH,
                                    MISSION_GRIPPER_CLOSE_MS, true, &opening_work.snap,
                                    &capture_ms))
    {
        return;
    }

    if (mission_select_first_trip_green(&opening_work.snap, &servo, now_ms,
                                        opening_ctx.status.team_is_red,
                                        VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opening_work.sel))
    {
        opening_ctx.scan_hits++;
        if (opening_ctx.scan_hits >= MISSION_FIRST_CONFIRM_FRAMES)
        {
            float bearing_now = opening_work.sel.geo.bearing_deg;
            (void)motion_history_compensate_bearing(capture_ms, now_ms,
                                                    opening_work.sel.geo.bearing_deg,
                                                    &bearing_now);
            heading_get_status(&opening_work.heading);
            const bool has_abs = opening_work.heading.valid;
            const float abs_yaw =
                has_abs ? (opening_work.heading.yaw_rad + bearing_now * MISSION_DEG_TO_RAD) : 0.0f;
            opening_ctx.scan_align_cycles++;
            chassis_brake_stop();
            enter_scan_align(bearing_now, has_abs, abs_yaw, now_ms);
        }
    }
    else
    {
        opening_ctx.scan_hits = 0U;
    }
}

void opening_step_scan_align(uint32_t now_ms)
{
    const mission_step_status_t st =
        mission_align_turn_step(&opening_ctx.align_turn, &opening_ctx.wheel_wait, now_ms,
                                &opening_work.chassis, &opening_work.wheel, &opening_work.heading);
    if (st == MISSION_STEP_BUSY)
    {
        return;
    }
    if (st == MISSION_STEP_ABORTED)
    {
        opening_publish_finish(OPENING_RES_ABORTED, now_ms);
        return;
    }
    if (st != MISSION_STEP_DONE)
    {
        opening_publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
        return;
    }
    enter_obs_confirm(true, now_ms);
}
