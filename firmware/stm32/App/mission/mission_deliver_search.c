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

static void enter_return_approach(uint32_t now_ms)
{
    mission_frame_sync(&deliver_ctx.frame, now_ms, &deliver_work.snap);
    deliver_ctx.approach_last_v = MISSION_V_TRAVEL_MM_S;
    deliver_ctx.approach_last_omega = 0.0f;
    deliver_ctx.approach_lost_frames = 0U;
    deliver_ctx.last_vw_ms = now_ms - DELIVER_VW_REFRESH_MS;
    deliver_enter_state(DELIVER_RETURN_APPROACH, now_ms);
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

    /* 持有有效 yaw_own_base 锚点时，优先 200°/s 快转直面本方基地。 */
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
    deliver_turn_prepare(DELIVER_SEARCH_ALIGN, has_abs, false, abs_target, bearing_now,
                         DELIVER_ALIGN_DEADBAND_DEG, false, now_ms);
}

void deliver_step_search_align(uint32_t now_ms)
{
    if (deliver_step_turn_plan(now_ms))
    {
        enter_return_approach(now_ms);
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
