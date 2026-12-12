#include "mission_deliver_internal.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stddef.h>

#define DELIVER_PREPARE_TIMEOUT_MS 1500U
#define DELIVER_VW_CMD_MS 500U
#define DELIVER_VW_REFRESH_MS 100U
#define DELIVER_SCAN_DWELL_MS 120U
#define DELIVER_SCAN_DWELL_MAX_MISSES 2U
#define DELIVER_SCAN_HIT_FRAMES 2U
#define DELIVER_ANCHOR_TURN_DEADBAND_DEG 8.0f
#define DELIVER_ALIGN_DEADBAND_DEG 5.0f
#define DELIVER_APPROACH_LOST_FRAMES 12U

static void enter_return_approach(float init_v_mm_s, float init_omega_dps, uint32_t now_ms)
{
    mission_frame_sync(&deliver_ctx.frame, now_ms, &deliver_work.snap);
    deliver_ctx.approach_last_v = init_v_mm_s;
    deliver_ctx.approach_last_omega = init_omega_dps;
    deliver_ctx.approach_lost_frames = 0U;
    deliver_ctx.last_vw_ms = now_ms - DELIVER_VW_REFRESH_MS;
    deliver_enter_state(DELIVER_RETURN_APPROACH, now_ms);
}

/* 基于出发区先验锚点与目标半区计算返航导引偏角（左正右负，度）：
 * - 已见贴地隔板：在基地法线系内按有界前瞻指向目标半区前置点 (X_stage, y_slot)，
 *   并按隔板当前方位硬钳在 ±19° 视野保护带内，确保平滑消偏且绝不丢失隔板；
 * - 远距未见隔板：当基地框未裁切时按 0.25*w_px/fx 叠加目标半区偏置，提前切向目标半区。 */
static float compute_slot_guidance_err_deg(const vision_base_nav_t *nav, uint32_t capture_ms,
                                           uint32_t now_ms, bool has_divider_now, float dx_now_mm,
                                           float dy_now_mm, float *out_x_dist_mm)
{
    const vision_base_side_t slot_side =
        deliver_profile_slot_side(deliver_ctx.status.profile, deliver_ctx.status.team_is_red);
    const float y_off =
        deliver_profile_slot_y_offset(&deliver_ctx.cfg, deliver_ctx.status.profile);

    if (has_divider_now)
    {
        const float div_b_body_deg = atan2f(dy_now_mm, dx_now_mm) * MISSION_RAD_TO_DEG;
        float anchor_yaw = 0.0f;
        if (deliver_get_anchor_yaw_err_deg(&anchor_yaw, NULL))
        {
            const float theta_cur_rad =
                mission_wrap_pi(deliver_work.heading.yaw_rad - anchor_yaw);
            const float theta_cur_deg = theta_cur_rad * MISSION_RAD_TO_DEG;
            const float c = cosf(theta_cur_rad);
            const float s = sinf(theta_cur_rad);
            const float x_perp = dx_now_mm * c - dy_now_mm * s;
            const float y_perp = dx_now_mm * s + dy_now_mm * c;
            if (out_x_dist_mm != NULL)
            {
                *out_x_dist_mm = x_perp;
            }
            const float e_y =
                (slot_side == VISION_BASE_SIDE_LEFT) ? (y_perp + y_off) : (y_perp - y_off);
            const float lookahead = mission_clampf(x_perp - MISSION_DELIVER_STAGE_X_MM,
                                                   MISSION_DELIVER_LOOKAHEAD_MIN_MM,
                                                   MISSION_DELIVER_LOOKAHEAD_MAX_MM);
            float theta_des_deg = atan2f(e_y, lookahead) * MISSION_RAD_TO_DEG;
            theta_des_deg = mission_clampf(theta_des_deg,
                                           -MISSION_DELIVER_GUIDANCE_MAX_HEADING_DEG,
                                           MISSION_DELIVER_GUIDANCE_MAX_HEADING_DEG);
            const float div_b_base_deg = theta_cur_deg + div_b_body_deg;
            theta_des_deg =
                mission_clampf(theta_des_deg,
                               div_b_base_deg - MISSION_DELIVER_DIVIDER_FOV_GUARD_DEG,
                               div_b_base_deg + MISSION_DELIVER_DIVIDER_FOV_GUARD_DEG);
            return mission_wrap_deg_180(theta_des_deg - theta_cur_deg);
        }

        if (out_x_dist_mm != NULL)
        {
            *out_x_dist_mm = dx_now_mm;
        }
        const float slot_y =
            (slot_side == VISION_BASE_SIDE_LEFT) ? (dy_now_mm + y_off) : (dy_now_mm - y_off);
        const float x_safe = (dx_now_mm > 100.0f) ? dx_now_mm : 100.0f;
        const float raw_err = atan2f(slot_y, x_safe) * MISSION_RAD_TO_DEG;
        return mission_clampf(raw_err, div_b_body_deg - MISSION_DELIVER_DIVIDER_FOV_GUARD_DEG,
                              div_b_body_deg + MISSION_DELIVER_DIVIDER_FOV_GUARD_DEG);
    }

    if (out_x_dist_mm != NULL)
    {
        *out_x_dist_mm = 0.0f;
    }
    float base_b = nav->own_base_bearing_deg;
    (void)motion_history_compensate_bearing(capture_ms, now_ms, nav->own_base_bearing_deg,
                                            &base_b);
    if (!nav->own_base_lr_clipped && nav->own_base_w_px > 0U)
    {
        const float bias_mag =
            mission_clampf(0.25f * ((float)nav->own_base_w_px / VISION_CALIB_FX) *
                               MISSION_RAD_TO_DEG,
                           0.0f, MISSION_DELIVER_COARSE_SLOT_BIAS_MAX_DEG);
        base_b += (slot_side == VISION_BASE_SIDE_LEFT) ? bias_mag : -bias_mag;
    }
    return base_b;
}

static void compute_approach_vw(const vision_base_nav_t *nav, bool has_divider_now,
                                float x_dist_mm, float steer_err_deg, float *out_v_mm_s,
                                float *out_omega_dps)
{
    const float omega = mission_clampf(MISSION_DELIVER_APPROACH_KP_DPS_PER_DEG * steer_err_deg,
                                       -MISSION_DELIVER_APPROACH_MAX_OMEGA_DPS,
                                       MISSION_DELIVER_APPROACH_MAX_OMEGA_DPS);
    const bool near_base =
        has_divider_now
            ? (nav->own_base_lr_clipped || x_dist_mm <= MISSION_DELIVER_APPROACH_SLOW_X_MM)
            : (nav->own_base_lr_clipped ||
               nav->own_base_w_px >= MISSION_DELIVER_APPROACH_SLOW_BASE_W_PX);
    float v_cmd = MISSION_V_TRAVEL_MM_S;
    if (fabsf(steer_err_deg) > 25.0f)
    {
        v_cmd = 320.0f;
    }
    else if (near_base || fabsf(steer_err_deg) > MISSION_DELIVER_APPROACH_SLOW_BEARING_DEG)
    {
        v_cmd = MISSION_DELIVER_APPROACH_NEAR_V_MM_S;
    }
    *out_v_mm_s = v_cmd;
    *out_omega_dps = omega;
}

void deliver_enter_search_scan(uint32_t now_ms)
{
    mission_frame_sync(&deliver_ctx.frame, now_ms, &deliver_work.snap);
    deliver_ctx.scan_spinning = false;
    deliver_ctx.scan_wait_release = true;
    deliver_ctx.scan_dwell_start_ms = now_ms;
    deliver_ctx.scan_hit_frames = 0U;
    deliver_ctx.scan_dwell_misses = 0U;
    deliver_enter_state(DELIVER_SEARCH_SCAN, now_ms);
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
    if (servo.gripper_state != SERVO_GRIPPER_CLOSED ||
        !mission_is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_CLOSE_MS, now_ms, now_ms))
    {
        return;
    }

    /* 持有有效出发区锚点且需大角转向时，无需空等云台抬头 400 ms，纯 IMU 转身与抬头并行节省周期。 */
    if (!deliver_ctx.status.skip_search)
    {
        float delta_deg = 0.0f;
        if (deliver_get_anchor_yaw_err_deg(NULL, &delta_deg) &&
            fabsf(delta_deg) > DELIVER_ANCHOR_TURN_DEADBAND_DEG)
        {
            if (!chassis_start_turn(delta_deg))
            {
                deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
                return;
            }
            deliver_turn_prepare(DELIVER_SEARCH_ANCHOR_TURN, false, false, 0.0f, delta_deg,
                                 DELIVER_ANCHOR_TURN_DEADBAND_DEG, true, now_ms);
            return;
        }
    }

    if (!mission_servo_is_settled(&servo, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED,
                                  MISSION_GRIPPER_CLOSE_MS, now_ms))
    {
        return;
    }

    if (deliver_ctx.status.skip_search)
    {
        deliver_enter_align_or_square(false, now_ms);
        return;
    }

    deliver_enter_search_scan(now_ms);
}

void deliver_step_search_anchor_turn(uint32_t now_ms)
{
    if (deliver_step_turn_plan(now_ms))
    {
        deliver_enter_search_scan(now_ms);
    }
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
        deliver_ctx.scan_dwell_misses = 0U;
        mission_frame_sync(&deliver_ctx.frame, now_ms, &deliver_work.snap);
    }

    if (deliver_ctx.scan_spinning)
    {
        chassis_get_status(&deliver_work.chassis);
        if (mission_chassis_check_done(&deliver_work.chassis) == MISSION_CHASSIS_ABORTED)
        {
            deliver_publish_finish(DELIVER_RES_ABORTED, now_ms);
            return;
        }
        if ((uint32_t)(now_ms - deliver_ctx.last_vw_ms) >= DELIVER_VW_REFRESH_MS)
        {
            if (!chassis_start_vw(0.0f, deliver_ctx.cfg.scan_omega_dps, DELIVER_VW_CMD_MS))
            {
                deliver_trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
                return;
            }
            deliver_ctx.last_vw_ms = now_ms;
        }
    }
    else if ((uint32_t)(now_ms - deliver_ctx.scan_dwell_start_ms) >= DELIVER_SCAN_DWELL_MS)
    {
        if (!chassis_start_vw(0.0f, deliver_ctx.cfg.scan_omega_dps, DELIVER_VW_CMD_MS))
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
        if (!deliver_ctx.scan_spinning)
        {
            deliver_ctx.scan_dwell_misses++;
            if (deliver_ctx.scan_dwell_misses >= DELIVER_SCAN_DWELL_MAX_MISSES)
            {
                if (!chassis_start_vw(0.0f, deliver_ctx.cfg.scan_omega_dps, DELIVER_VW_CMD_MS))
                {
                    deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
                    return;
                }
                deliver_ctx.scan_spinning = true;
                deliver_ctx.last_vw_ms = now_ms;
            }
        }
        return;
    }
    deliver_ctx.scan_dwell_misses = 0U;

    /* 静止快检阶段若已直见近距贴地隔板或处于极端侧翼，经 FOV 安全门控校验后直接切对齐/侧翼横移。 */
    float dx_now = 0.0f;
    float dy_now = 0.0f;
    bool has_divider_now = false;
    if (deliver_work.nav.stage == VISION_BASE_STAGE_DIVIDER_GUIDED)
    {
        dx_now = deliver_work.nav.divider_x_mm;
        dy_now = deliver_work.nav.divider_y_mm;
        (void)motion_history_compensate_point(capture_ms, now_ms, deliver_work.nav.divider_x_mm,
                                              deliver_work.nav.divider_y_mm, &dx_now, &dy_now);
        has_divider_now = true;
        if (!deliver_ctx.scan_spinning &&
            deliver_try_enter_align_fov_safe(dx_now, dy_now, false, now_ms))
        {
            return;
        }
    }

    deliver_ctx.scan_hit_frames++;
    if (deliver_ctx.scan_hit_frames < DELIVER_SCAN_HIT_FRAMES)
    {
        return;
    }

    float x_dist_now = 0.0f;
    const float steer_err_deg = compute_slot_guidance_err_deg(
        &deliver_work.nav, capture_ms, now_ms, has_divider_now, dx_now, dy_now, &x_dist_now);

    /* 静止确认本方基地且半区导引偏角不大时，直接进入连续 vw 回半区，跳过多余的原地对正中心。 */
    if (!deliver_ctx.scan_spinning &&
        fabsf(steer_err_deg) <= MISSION_DELIVER_SEARCH_DIRECT_BEARING_DEG)
    {
        float init_v = MISSION_V_TRAVEL_MM_S;
        float init_omega = 0.0f;
        compute_approach_vw(&deliver_work.nav, has_divider_now, x_dist_now, steer_err_deg, &init_v,
                            &init_omega);
        enter_return_approach(init_v, init_omega, now_ms);
        return;
    }

    heading_get_status(&deliver_work.heading);
    const bool has_abs = deliver_work.heading.valid;
    const float abs_target =
        has_abs ? (deliver_work.heading.yaw_rad + steer_err_deg * MISSION_DEG_TO_RAD) : 0.0f;
    const float align_deadband = deliver_ctx.scan_spinning
                                     ? MISSION_DELIVER_SEARCH_DIRECT_BEARING_DEG
                                     : DELIVER_ALIGN_DEADBAND_DEG;

    if (deliver_ctx.scan_spinning)
    {
        chassis_brake_stop();
    }
    deliver_turn_prepare(DELIVER_SEARCH_ALIGN, has_abs, false, abs_target, steer_err_deg,
                         align_deadband, false, now_ms);
}

void deliver_step_search_align(uint32_t now_ms)
{
    if (deliver_step_turn_plan(now_ms))
    {
        enter_return_approach(MISSION_V_TRAVEL_MM_S, 0.0f, now_ms);
    }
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
    if (mission_chassis_check_done(&deliver_work.chassis) == MISSION_CHASSIS_ABORTED &&
        (uint32_t)(now_ms - deliver_ctx.status.state_enter_ms) > 50U)
    {
        deliver_publish_finish(DELIVER_RES_ABORTED, now_ms);
        return;
    }

    /* 单次快照读取：视觉断流/故障立即急停，同时复用于下方续发 vw 与安全哨兵，避免同拍双拷贝。 */
    vision_obs_get_snapshot(now_ms, &deliver_work.snap);
    if (vision_obs_is_stale_or_fault(&deliver_work.snap, VISION_FRAME_TIMEOUT_MS))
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

    uint32_t capture_ms = 0U;
    if (!deliver_poll_frame_and_guard(now_ms, MISSION_DELIVER_BLUE_CORRIDOR_X_MM,
                                      MISSION_DELIVER_BLUE_CORRIDOR_HALF_Y_MM, true, false, true,
                                      &capture_ms))
    {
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

    /* 检出归属本方基地框的贴地隔板：延迟补偿后先判定是否切对齐/侧翼横移，否则连续导引回目标半区前置点。 */
    float dx_now = 0.0f;
    float dy_now = 0.0f;
    bool has_divider_now = false;
    if (deliver_work.nav.stage == VISION_BASE_STAGE_DIVIDER_GUIDED)
    {
        dx_now = deliver_work.nav.divider_x_mm;
        dy_now = deliver_work.nav.divider_y_mm;
        (void)motion_history_compensate_point(capture_ms, now_ms, deliver_work.nav.divider_x_mm,
                                              deliver_work.nav.divider_y_mm, &dx_now, &dy_now);
        has_divider_now = true;
        if (deliver_try_enter_align_fov_safe(dx_now, dy_now, true, now_ms))
        {
            return;
        }
    }

    /* 起推前置点连续 vw 导引 + 分级降速：见隔板时以 x_perp 精确判近距，未见隔板时以基地框宽判近距。 */
    float x_dist_now = 0.0f;
    const float steer_err_deg = compute_slot_guidance_err_deg(
        &deliver_work.nav, capture_ms, now_ms, has_divider_now, dx_now, dy_now, &x_dist_now);
    float v_cmd = MISSION_V_TRAVEL_MM_S;
    float omega = 0.0f;
    compute_approach_vw(&deliver_work.nav, has_divider_now, x_dist_now, steer_err_deg, &v_cmd,
                        &omega);
    deliver_ctx.approach_last_v = v_cmd;
    deliver_ctx.approach_last_omega = omega;
    if (chassis_start_vw(v_cmd, omega, DELIVER_VW_CMD_MS))
    {
        deliver_ctx.last_vw_ms = now_ms;
    }
}
