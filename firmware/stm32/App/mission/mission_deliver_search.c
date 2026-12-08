#include "mission_deliver_internal.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stddef.h>

#define DELIVER_PREPARE_TIMEOUT_MS 1500U
#define DELIVER_VW_CMD_MS 500U
#define DELIVER_VW_REFRESH_MS 100U
#define DELIVER_SCAN_DWELL_MS 220U
#define DELIVER_SCAN_HIT_FRAMES 2U
#define DELIVER_ANCHOR_TURN_DEADBAND_DEG 8.0f
#define DELIVER_ALIGN_DEADBAND_DEG 5.0f
#define DELIVER_APPROACH_LOST_FRAMES 12U

static void enter_return_approach(uint32_t now_ms)
{
    mission_frame_sync(&deliver_ctx.frame, now_ms, &deliver_work.snap);
    taskENTER_CRITICAL();
    deliver_ctx.status.state = DELIVER_RETURN_APPROACH;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.approach_last_v = MISSION_V_TRAVEL_MM_S;
    deliver_ctx.approach_last_omega = 0.0f;
    deliver_ctx.approach_lost_frames = 0U;
    deliver_ctx.last_vw_ms = now_ms - DELIVER_VW_REFRESH_MS;
    deliver_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

void deliver_enter_search_scan(uint32_t now_ms)
{
    mission_frame_sync(&deliver_ctx.frame, now_ms, &deliver_work.snap);
    taskENTER_CRITICAL();
    deliver_ctx.status.state = DELIVER_SEARCH_SCAN;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.scan_spinning = false;
    deliver_ctx.scan_wait_release = true;
    deliver_ctx.scan_dwell_start_ms = now_ms;
    deliver_ctx.scan_hit_frames = 0U;
    deliver_ctx.scan_bearing_deg = 0.0f;
    deliver_ctx.scan_has_abs_yaw = false;
    deliver_ctx.scan_target_yaw_rad = 0.0f;
    deliver_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

/* 两级门槛 + 锚点保护门控刷新 yaw_own_base 锚点：
 * 1) 已有有效锚点（如 S1..S4 出发角先验或已建基准）时：
 *    - RETURN_APPROACH 运动回巢期间绝不覆写锚点（实测斜视 25°~30° 时 r 仍可近 0.50、宽占比 <0.13）；
 *    - 仅在 ALIGN_DIVIDER 稳态且当前车身已贴近旧锚点（<=5°）、单次偏差 <=3°、且距上次刷新 >=1000 ms 时，
 *      按 0.25 权重低通微调，阻断多帧连续小步把法线拉偏；
 * 2) 无锚点冷启动（AUTO）：要求更严隔板窄度（<=0.11）、居中（±0.06）与方位（<=5°），减少斜视误锁。 */
void deliver_try_update_base_yaw_anchor(const vision_base_nav_t *nav, uint32_t capture_ms,
                                        uint32_t now_ms, bool is_approach_window)
{
    if (nav == NULL || nav->stage != VISION_BASE_STAGE_DIVIDER_GUIDED || !nav->divider_rel_valid)
    {
        deliver_ctx.anchor_confirm_frames = 0U;
        return;
    }

    float prior_yaw = 0.0f;
    uint32_t prior_updated_ms = 0U;
    const bool has_anchor =
        motion_history_get_base_yaw_anchor(&prior_yaw, NULL, &prior_updated_ms);

    /* 已有有效基地法线锚点时，禁止在 RETURN_APPROACH 斜向回巢途中修改锚点。 */
    if (has_anchor && is_approach_window)
    {
        deliver_ctx.anchor_confirm_frames = 0U;
        return;
    }

    if (is_approach_window)
    {
        if (nav->divider_x_mm < MISSION_DELIVER_ANCHOR_WIN_MIN_X_MM ||
            nav->divider_x_mm > MISSION_DELIVER_ANCHOR_WIN_MAX_X_MM)
        {
            deliver_ctx.anchor_confirm_frames = 0U;
            return;
        }
        motion_history_status_t mh;
        motion_history_get_status(&mh);
        if (fabsf(mh.omega_meas_dps) > MISSION_DELIVER_ANCHOR_MAX_OMEGA_DPS ||
            fabsf(deliver_ctx.approach_last_omega) > MISSION_DELIVER_ANCHOR_MAX_OMEGA_DPS)
        {
            deliver_ctx.anchor_confirm_frames = 0U;
            return;
        }
    }

    const float div_w_max = has_anchor ? MISSION_DELIVER_ANCHOR_DIV_W_RATIO_MAX
                                       : MISSION_DELIVER_ANCHOR_COLD_DIV_W_RATIO_MAX;
    if (!isfinite(nav->divider_width_ratio) || nav->divider_width_ratio <= 0.0f ||
        nav->divider_width_ratio > div_w_max)
    {
        deliver_ctx.anchor_confirm_frames = 0U;
        return;
    }

    const float rel_tol =
        has_anchor ? MISSION_DELIVER_ANCHOR_REL_TOL : MISSION_DELIVER_ANCHOR_COLD_REL_TOL;
    const float bearing_tol =
        has_anchor ? MISSION_DELIVER_ANCHOR_BEARING_DEG : MISSION_DELIVER_ANCHOR_COLD_BEARING_DEG;

    if (fabsf(nav->divider_rel_pos - 0.50f) > rel_tol ||
        fabsf(nav->divider_bearing_deg) > bearing_tol)
    {
        deliver_ctx.anchor_confirm_frames = 0U;
        return;
    }

    if (deliver_ctx.anchor_confirm_frames < MISSION_DELIVER_ANCHOR_CONFIRM_FRAMES)
    {
        deliver_ctx.anchor_confirm_frames++;
    }
    if (deliver_ctx.anchor_confirm_frames >= MISSION_DELIVER_ANCHOR_CONFIRM_FRAMES)
    {
        heading_get_status(&deliver_work.heading);
        if (deliver_work.heading.valid)
        {
            float bearing_now_deg = nav->divider_bearing_deg;
            (void)motion_history_compensate_bearing(capture_ms, now_ms, nav->divider_bearing_deg,
                                                    &bearing_now_deg);
            const float yaw_cand_rad =
                deliver_work.heading.yaw_rad + bearing_now_deg * MISSION_DEG_TO_RAD;
            if (!has_anchor)
            {
                motion_history_set_base_yaw_anchor(yaw_cand_rad, now_ms);
            }
            else
            {
                const float body_err_deg = fabsf(mission_wrap_deg_180(
                    (deliver_work.heading.yaw_rad - prior_yaw) * MISSION_RAD_TO_DEG));
                const float diff_rad = mission_wrap_pi(yaw_cand_rad - prior_yaw);
                const float diff_deg = fabsf(diff_rad * MISSION_RAD_TO_DEG);
                if (body_err_deg <= MISSION_DELIVER_SQUARE_RECHECK_DEG &&
                    diff_deg <= MISSION_DELIVER_ANCHOR_TRIM_MAX_DEG &&
                    (uint32_t)(now_ms - prior_updated_ms) >= MISSION_DELIVER_ANCHOR_TRIM_MIN_MS)
                {
                    const float trimmed =
                        mission_wrap_pi(prior_yaw + MISSION_DELIVER_ANCHOR_TRIM_GAIN * diff_rad);
                    motion_history_set_base_yaw_anchor(trimmed, now_ms);
                }
            }
        }
    }
}

void deliver_step_prepare(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - deliver_ctx.status.state_enter_ms) >= DELIVER_PREPARE_TIMEOUT_MS)
    {
        deliver_publish_finish(DELIVER_RES_BASE_TIMEOUT, now_ms);
        return;
    }
    if (!wheel_io_is_stopped())
    {
        return;
    }

    servo_status_t servo;
    servo_get_status(&servo);
    if (servo.gimbal_pose != SERVO_GIMBAL_SEARCH ||
        !mission_is_settled_at(servo.gimbal_changed_ms, VISION_GIMBAL_SETTLE_MS, now_ms, now_ms))
    {
        return;
    }
    if (servo.gripper_state != SERVO_GRIPPER_CLOSED ||
        !mission_is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_CLOSE_MS, now_ms, now_ms))
    {
        return;
    }

    if (deliver_ctx.status.skip_search)
    {
        deliver_enter_align_or_square(false, false, now_ms);
        return;
    }

    /* 持有有效 yaw_own_base 锚点时，优先 200°/s 快转直面本方基地。 */
    float anchor_yaw = 0.0f;
    heading_get_status(&deliver_work.heading);
    if (deliver_work.heading.valid && motion_history_get_base_yaw_anchor(&anchor_yaw, NULL, NULL))
    {
        const float delta_deg =
            mission_wrap_deg_180((anchor_yaw - deliver_work.heading.yaw_rad) * MISSION_RAD_TO_DEG);
        if (fabsf(delta_deg) > DELIVER_ANCHOR_TURN_DEADBAND_DEG)
        {
            if (!chassis_start_turn(delta_deg))
            {
                deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
                return;
            }
            taskENTER_CRITICAL();
            deliver_ctx.status.state = DELIVER_SEARCH_ANCHOR_TURN;
            deliver_ctx.status.state_enter_ms = now_ms;
            deliver_ctx.wheel_wait.waiting = false;
            taskEXIT_CRITICAL();
            return;
        }
    }

    deliver_enter_search_scan(now_ms);
}

void deliver_step_search_anchor_turn(uint32_t now_ms)
{
    chassis_get_status(&deliver_work.chassis);
    if (deliver_work.chassis.mode != CHASSIS_IDLE)
    {
        return;
    }
    if (deliver_work.chassis.stop_reason == 4U || deliver_work.chassis.stop_reason == 0U)
    {
        deliver_publish_finish(DELIVER_RES_ABORTED, now_ms);
        return;
    }
    if (deliver_work.chassis.stop_reason != 1U)
    {
        deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    if (!deliver_require_wheels_released(now_ms))
    {
        return;
    }
    deliver_enter_search_scan(now_ms);
}

void deliver_step_search_scan(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - deliver_ctx.status.state_enter_ms) >= MISSION_DELIVER_SEARCH_TIMEOUT_MS)
    {
        deliver_trigger_abort_brake(DELIVER_RES_BASE_TIMEOUT, now_ms);
        return;
    }

    if (!deliver_ctx.scan_spinning && deliver_ctx.scan_wait_release)
    {
        /* 若从高速回巢刹停切回扫描，必须先等底盘彻底停稳释放再计时静检与开转，防误报 CHASSIS_ERR。 */
        if (!deliver_require_wheels_released(now_ms))
        {
            return;
        }
        deliver_ctx.scan_wait_release = false;
        deliver_ctx.scan_dwell_start_ms = now_ms;
        mission_frame_sync(&deliver_ctx.frame, now_ms, &deliver_work.snap);
    }

    if (deliver_ctx.scan_spinning)
    {
        chassis_get_status(&deliver_work.chassis);
        if (deliver_work.chassis.mode == CHASSIS_IDLE &&
            (deliver_work.chassis.stop_reason == 4U || deliver_work.chassis.stop_reason == 0U))
        {
            deliver_publish_finish(DELIVER_RES_ABORTED, now_ms);
            return;
        }
        if ((uint32_t)(now_ms - deliver_ctx.last_vw_ms) >= DELIVER_VW_REFRESH_MS)
        {
            if (!chassis_start_vw(0.0f, MISSION_DELIVER_SCAN_OMEGA_DPS, DELIVER_VW_CMD_MS))
            {
                deliver_trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
                return;
            }
            deliver_ctx.last_vw_ms = now_ms;
        }
    }
    else if ((uint32_t)(now_ms - deliver_ctx.scan_dwell_start_ms) >= DELIVER_SCAN_DWELL_MS)
    {
        if (!chassis_start_vw(0.0f, MISSION_DELIVER_SCAN_OMEGA_DPS, DELIVER_VW_CMD_MS))
        {
            deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        deliver_ctx.scan_spinning = true;
        deliver_ctx.last_vw_ms = now_ms;
    }

    servo_status_t servo;
    servo_get_status(&servo);
    uint32_t capture_ms = 0U;
    if (!mission_poll_settled_frame(&deliver_ctx.frame, now_ms, &servo, SERVO_GIMBAL_SEARCH,
                                    MISSION_GRIPPER_CLOSE_MS, true, &deliver_work.snap,
                                    &capture_ms))
    {
        return;
    }

    vision_geo_eval_base_nav(&deliver_work.snap, &servo, now_ms, deliver_ctx.status.team_is_red,
                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &deliver_work.nav);
    if (!deliver_work.nav.own_base_seen)
    {
        deliver_ctx.scan_hit_frames = 0U;
        return;
    }

    /* 静止快检阶段若已直见近距贴地隔板，经 FOV 安全门控校验后再切正对/隔板对齐。 */
    if (!deliver_ctx.scan_spinning && deliver_work.nav.stage == VISION_BASE_STAGE_DIVIDER_GUIDED &&
        deliver_work.nav.divider_x_mm <= MISSION_DELIVER_ALIGN_ENTER_X_MM)
    {
        if (deliver_try_enter_align_fov_safe(deliver_work.nav.divider_x_mm,
                                             deliver_work.nav.divider_y_mm, false, now_ms))
        {
            return;
        }
    }

    float bearing_now = deliver_work.nav.own_base_bearing_deg;
    (void)motion_history_compensate_bearing(capture_ms, now_ms,
                                            deliver_work.nav.own_base_bearing_deg, &bearing_now);
    deliver_ctx.scan_bearing_deg = bearing_now;
    deliver_ctx.scan_hit_frames++;

    if (deliver_ctx.scan_hit_frames < DELIVER_SCAN_HIT_FRAMES)
    {
        return;
    }

    heading_get_status(&deliver_work.heading);
    const bool has_abs = deliver_work.heading.valid;
    const float abs_target =
        has_abs ? (deliver_work.heading.yaw_rad + bearing_now * MISSION_DEG_TO_RAD) : 0.0f;

    if (deliver_ctx.scan_spinning)
    {
        chassis_brake_stop();
    }
    taskENTER_CRITICAL();
    deliver_ctx.status.state = DELIVER_SEARCH_ALIGN;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.scan_has_abs_yaw = has_abs;
    deliver_ctx.scan_target_yaw_rad = abs_target;
    deliver_ctx.search_align_started = false;
    deliver_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

void deliver_step_search_align(uint32_t now_ms)
{
    if (!deliver_ctx.search_align_started)
    {
        if (!deliver_require_wheels_released(now_ms))
        {
            return;
        }
        float turn_deg = deliver_ctx.scan_bearing_deg;
        if (deliver_ctx.scan_has_abs_yaw)
        {
            heading_get_status(&deliver_work.heading);
            if (deliver_work.heading.valid)
            {
                turn_deg = mission_wrap_deg_180(
                    (deliver_ctx.scan_target_yaw_rad - deliver_work.heading.yaw_rad) *
                    MISSION_RAD_TO_DEG);
            }
        }
        if (fabsf(turn_deg) <= DELIVER_ALIGN_DEADBAND_DEG)
        {
            enter_return_approach(now_ms);
            return;
        }
        if (!chassis_start_turn(turn_deg))
        {
            deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        deliver_ctx.search_align_started = true;
        deliver_ctx.wheel_wait.waiting = false;
        return;
    }

    chassis_get_status(&deliver_work.chassis);
    if (deliver_work.chassis.mode != CHASSIS_IDLE)
    {
        return;
    }
    if (deliver_work.chassis.stop_reason == 4U || deliver_work.chassis.stop_reason == 0U)
    {
        deliver_publish_finish(DELIVER_RES_ABORTED, now_ms);
        return;
    }
    if (deliver_work.chassis.stop_reason != 1U)
    {
        deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    if (!deliver_require_wheels_released(now_ms))
    {
        return;
    }
    enter_return_approach(now_ms);
}

void deliver_step_return_approach(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - deliver_ctx.status.state_enter_ms) >=
        MISSION_DELIVER_APPROACH_TIMEOUT_MS)
    {
        deliver_trigger_abort_brake(DELIVER_RES_BASE_TIMEOUT, now_ms);
        return;
    }

    chassis_get_status(&deliver_work.chassis);
    if (deliver_work.chassis.mode == CHASSIS_IDLE &&
        (deliver_work.chassis.stop_reason == 4U || deliver_work.chassis.stop_reason == 0U) &&
        (uint32_t)(now_ms - deliver_ctx.status.state_enter_ms) > 50U)
    {
        deliver_publish_finish(DELIVER_RES_ABORTED, now_ms);
        return;
    }

    /* 视觉断流、设备故障或持续收到过期帧时严禁继续盲刷 600 mm/s，立刻电制动停车。 */
    if (deliver_vision_link_lost_or_fault(now_ms))
    {
        deliver_trigger_abort_brake(DELIVER_RES_BASE_TIMEOUT, now_ms);
        return;
    }

    /* 仅在最新快照新鲜时允许续发 vw 运动命令；过期输入期间停止续期等待恢复或超时电制动。 */
    if (deliver_work.snap.fresh &&
        (uint32_t)(now_ms - deliver_ctx.last_vw_ms) >= DELIVER_VW_REFRESH_MS)
    {
        if (!chassis_start_vw(deliver_ctx.approach_last_v, deliver_ctx.approach_last_omega,
                              DELIVER_VW_CMD_MS))
        {
            deliver_trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        deliver_ctx.last_vw_ms = now_ms;
    }

    servo_status_t servo;
    servo_get_status(&servo);
    uint32_t capture_ms = 0U;
    if (!mission_poll_settled_frame(&deliver_ctx.frame, now_ms, &servo, SERVO_GIMBAL_SEARCH,
                                    MISSION_GRIPPER_CLOSE_MS, true, &deliver_work.snap,
                                    &capture_ms))
    {
        return;
    }

    /* 哨兵 1：蓝块走廊急停拦截。 */
    if (vision_geo_has_corridor_hazard(&deliver_work.snap, &servo, now_ms, VISION_MASK_BLUE_ONLY,
                                       VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
                                       MISSION_DELIVER_BLUE_CORRIDOR_X_MM,
                                       MISSION_DELIVER_BLUE_CORRIDOR_HALF_Y_MM, NULL))
    {
        deliver_trigger_abort_brake(DELIVER_RES_BLUE_HAZARD, now_ms);
        return;
    }

    vision_geo_eval_base_nav(&deliver_work.snap, &servo, now_ms, deliver_ctx.status.team_is_red,
                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &deliver_work.nav);

    /* 哨兵 2：对方基地禁区逼近急停。 */
    if (mission_has_opp_base_hazard(&deliver_work.nav))
    {
        deliver_trigger_abort_brake(DELIVER_RES_OPP_BASE, now_ms);
        return;
    }

    if (!deliver_work.nav.own_base_seen)
    {
        deliver_ctx.approach_lost_frames++;
        if (deliver_ctx.approach_lost_frames >= DELIVER_APPROACH_LOST_FRAMES)
        {
            chassis_brake_stop();
            deliver_enter_search_scan(now_ms);
        }
        return;
    }
    deliver_ctx.approach_lost_frames = 0U;

    /* 检出归属本方基地框的贴地隔板：先在中远距黄金窗口建锚/刷新，再按 FOV 安全门控决定转正、继续收拢或先横移。 */
    float dx_now = 0.0f;
    bool has_divider_now = false;
    if (deliver_work.nav.stage == VISION_BASE_STAGE_DIVIDER_GUIDED)
    {
        deliver_try_update_base_yaw_anchor(&deliver_work.nav, capture_ms, now_ms, true);
        dx_now = deliver_work.nav.divider_x_mm;
        float dy_now = deliver_work.nav.divider_y_mm;
        (void)motion_history_compensate_point(capture_ms, now_ms, deliver_work.nav.divider_x_mm,
                                              deliver_work.nav.divider_y_mm, &dx_now, &dy_now);
        has_divider_now = true;
        if (deliver_try_enter_align_fov_safe(dx_now, dy_now, true, now_ms))
        {
            return;
        }
    }
    else
    {
        deliver_ctx.anchor_confirm_frames = 0U;
    }

    /* 远距本方基地框比例纠偏 + 近距分级降速：大基地框放大 (>=280 px / 贴边)、见近中距隔板或大方位偏角即降至 360 mm/s，防飞过头。 */
    const float raw_bearing = has_divider_now ? deliver_work.nav.divider_bearing_deg
                                              : deliver_work.nav.own_base_bearing_deg;
    float bearing = raw_bearing;
    (void)motion_history_compensate_bearing(capture_ms, now_ms, raw_bearing, &bearing);
    const float omega = mission_clampf(MISSION_DELIVER_APPROACH_KP_DPS_PER_DEG * bearing,
                                       -MISSION_DELIVER_APPROACH_MAX_OMEGA_DPS,
                                       MISSION_DELIVER_APPROACH_MAX_OMEGA_DPS);
    const bool near_base =
        deliver_work.nav.own_base_lr_clipped ||
        deliver_work.nav.own_base_w_px >= MISSION_DELIVER_APPROACH_SLOW_BASE_W_PX ||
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
    deliver_ctx.approach_last_v = v_cmd;
    deliver_ctx.approach_last_omega = omega;
    if (chassis_start_vw(v_cmd, omega, DELIVER_VW_CMD_MS))
    {
        deliver_ctx.last_vw_ms = now_ms;
    }
}
