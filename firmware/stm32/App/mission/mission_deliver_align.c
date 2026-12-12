#include "mission_deliver_internal.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define DELIVER_DIVIDER_LOST_FRAMES 22U
#define DELIVER_ALIGN_CRUISE_MS 4000U
#define DELIVER_BACKUP_SHIFT_MM 180.0f
#define DELIVER_SHIFT_MIN_MM 30.0f
#define DELIVER_SHIFT_MAX_MM 380.0f
#define DELIVER_FLANK_MAX_DRIVE_MM 550.0f
#define DELIVER_SHIFT_TURN_DEADBAND_DEG 2.0f

static void enter_align_divider(bool wait_brake_release, uint32_t now_ms)
{
    mission_frame_sync(&deliver_ctx.frame, now_ms, &deliver_work.snap);
    deliver_ctx.align_moving = false;
    deliver_ctx.align_cruise_restarting = false;
    deliver_ctx.align_has_lock = false;
    deliver_ctx.align_brake_action =
        wait_brake_release ? ALIGN_BRAKE_RELEASE_ONLY : ALIGN_BRAKE_NONE;
    deliver_ctx.align_samples = 0U;
    deliver_ctx.align_write_idx = 0U;
    deliver_ctx.align_miss_frames = 0U;
    deliver_enter_state(DELIVER_ALIGN_DIVIDER, now_ms);
}

static void start_backup_drive(float dist_mm, bool to_scan, uint32_t now_ms)
{
    deliver_ctx.shift_backup_only = true;
    deliver_ctx.shift_has_abs_yaw = false;
    deliver_ctx.shift_recovery_to_scan = to_scan;
    deliver_ctx.shift_turn_deg = 0.0f;
    deliver_ctx.shift_drive_mm = dist_mm;
    deliver_ctx.shift_restore_deg = 0.0f;
    if (!chassis_start_straight(-MISSION_V_REVERSE_MM_S, DELIVER_DRIVE_TIMEOUT_MS, dist_mm))
    {
        deliver_trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    deliver_enter_state(DELIVER_SHIFT_DRIVE, now_ms);
}

static void start_divider_recovery_backup(uint32_t now_ms)
{
    deliver_ctx.divider_recoveries++;
    deliver_ctx.status.shift_retries = 0U;
    start_backup_drive(MISSION_DELIVER_RECOVER_BACK_MM, !deliver_ctx.status.skip_search, now_ms);
}

static void start_near_backup(uint32_t now_ms)
{
    deliver_ctx.status.shift_retries++;
    start_backup_drive(DELIVER_BACKUP_SHIFT_MM, false, now_ms);
}

/* 统一调度三步平移 / 侧翼横移（所有入口统一走 deliver_step_turn_plan 释轮启转）。 */
static void start_shift_sequence(bool has_abs_yaw, float target_yaw_rad, float restore_yaw_rad,
                                 float turn_deg, float drive_mm, float restore_deg,
                                 bool currently_moving, uint32_t now_ms)
{
    if (currently_moving)
    {
        chassis_brake_stop();
    }
    deliver_ctx.shift_backup_only = false;
    deliver_ctx.shift_has_abs_yaw = has_abs_yaw;
    deliver_ctx.shift_restore_yaw_rad = restore_yaw_rad;
    deliver_ctx.shift_recovery_to_scan = false;
    deliver_ctx.shift_turn_deg = turn_deg;
    deliver_ctx.shift_drive_mm = drive_mm;
    deliver_ctx.shift_restore_deg = restore_deg;
    deliver_turn_prepare(DELIVER_SHIFT_TURN, has_abs_yaw, false, target_yaw_rad, turn_deg,
                         DELIVER_SHIFT_TURN_DEADBAND_DEG, false, now_ms);
}

/* 极端侧翼先横移再转正：转至平行基地墙 (yaw_own_base ± 90°) 横移到半区正前方再转正。 */
static void start_flank_traverse_sequence(float anchor_yaw_rad, float cur_yaw_rad,
                                          float y_perp_mm, bool currently_moving, uint32_t now_ms)
{
    const vision_base_side_t slot_side =
        deliver_profile_slot_side(deliver_ctx.status.profile, deliver_ctx.status.team_is_red);
    const float y_off =
        deliver_profile_slot_y_offset(&deliver_ctx.cfg, deliver_ctx.status.profile);
    const float e_y_slot =
        (slot_side == VISION_BASE_SIDE_LEFT) ? (y_perp_mm + y_off) : (y_perp_mm - y_off);
    if (fabsf(e_y_slot) < MISSION_DELIVER_Y_TOL_MM)
    {
        deliver_enter_align_or_square(currently_moving, now_ms);
        return;
    }

    const float sign = (e_y_slot >= 0.0f) ? 1.0f : -1.0f;
    const float parallel_yaw_rad = anchor_yaw_rad + sign * (0.5f * MISSION_PI);
    const float turn_1_deg =
        mission_wrap_deg_180((parallel_yaw_rad - cur_yaw_rad) * MISSION_RAD_TO_DEG);
    const float drive_mm =
        mission_clampf(fabsf(e_y_slot), DELIVER_SHIFT_MIN_MM, DELIVER_FLANK_MAX_DRIVE_MM);
    start_shift_sequence(true, parallel_yaw_rad, anchor_yaw_rad, turn_1_deg, drive_mm,
                         -sign * 90.0f, currently_moving, now_ms);
}

static void start_lateral_shift(float x_div_now_mm, float e_y_mm, uint32_t now_ms)
{
    if (x_div_now_mm < deliver_ctx.cfg.x_push_start_mm - 20.0f)
    {
        start_near_backup(now_ms);
        return;
    }

    deliver_ctx.status.shift_retries++;
    const float dx_avail =
        mission_clampf(x_div_now_mm - MISSION_DELIVER_ALIGN_RECHECK_X_MM, 0.0f, 220.0f);
    float theta_abs_deg = 90.0f;
    if (dx_avail >= 70.0f)
    {
        theta_abs_deg =
            mission_clampf(atan2f(fabsf(e_y_mm), dx_avail) * MISSION_RAD_TO_DEG, 30.0f, 85.0f);
    }
    const float sign = (e_y_mm >= 0.0f) ? 1.0f : -1.0f;
    const float theta_deg = sign * theta_abs_deg;
    const float sin_theta = sinf(theta_abs_deg * MISSION_DEG_TO_RAD);
    const float drive_mm =
        mission_clampf(fabsf(e_y_mm) / sin_theta, DELIVER_SHIFT_MIN_MM, DELIVER_SHIFT_MAX_MM);

    float anchor_yaw = 0.0f;
    const bool has_anchor = deliver_get_anchor_yaw_err_deg(&anchor_yaw, NULL);
    const float target_yaw =
        has_anchor ? mission_wrap_pi(anchor_yaw + theta_deg * MISSION_DEG_TO_RAD) : 0.0f;
    start_shift_sequence(has_anchor, target_yaw, anchor_yaw, theta_deg, drive_mm, -theta_deg,
                         false, now_ms);
}

static void dispatch_align_action(deliver_align_brake_action_t action, uint32_t now_ms)
{
    switch (action)
    {
    case ALIGN_BRAKE_TO_RECOVER:
        start_divider_recovery_backup(now_ms);
        break;
    case ALIGN_BRAKE_TO_SQUARE:
        deliver_enter_align_or_square(false, now_ms);
        break;
    case ALIGN_BRAKE_TO_BACKUP:
        start_near_backup(now_ms);
        break;
    case ALIGN_BRAKE_TO_SHIFT:
        start_lateral_shift(deliver_ctx.status.divider_x_mm, deliver_ctx.status.lateral_err_mm,
                            now_ms);
        break;
    default:
        break;
    }
}

static void align_stop_and_then(deliver_align_brake_action_t action, uint32_t now_ms)
{
    if (deliver_ctx.align_moving)
    {
        chassis_brake_stop();
        deliver_ctx.align_brake_action = action;
        deliver_ctx.wheel_wait.waiting = false;
    }
    else
    {
        dispatch_align_action(action, now_ms);
    }
}

static void recover_alignment(uint32_t now_ms)
{
    deliver_ctx.align_has_lock = false;
    if (deliver_ctx.divider_recoveries >= MISSION_DELIVER_MAX_DIV_RECOVERIES)
    {
        deliver_trigger_abort_brake(DELIVER_RES_DIVIDER_LOST, now_ms);
        return;
    }
    align_stop_and_then(ALIGN_BRAKE_TO_RECOVER, now_ms);
}

/* 切入隔板对齐前优先执行“正对基地”校验：若已有出发区 yaw_own_base 且当前航向偏差 > 3.5°，
 * 先刹停并以 200°/s 原地转正到基地法线方向，避免斜向切入隔板与紫色斜坡。 */
void deliver_enter_align_or_square(bool currently_moving, uint32_t now_ms)
{
    float anchor_yaw = 0.0f;
    float delta_deg = 0.0f;
    if (deliver_get_anchor_yaw_err_deg(&anchor_yaw, &delta_deg) &&
        fabsf(delta_deg) > MISSION_DELIVER_SQUARE_TURN_DEADBAND_DEG)
    {
        if (currently_moving)
        {
            chassis_brake_stop();
        }
        deliver_turn_prepare(DELIVER_SQUARE_TURN, true, true, anchor_yaw, delta_deg,
                             MISSION_DELIVER_SQUARE_TURN_DEADBAND_DEG, false, now_ms);
        return;
    }
    if (currently_moving)
    {
        /* 行进态切静止对齐必须先电制动刹停并等底盘彻底释放，避免滑跑污染 3 帧中值。 */
        chassis_brake_stop();
        enter_align_divider(true, now_ms);
        return;
    }
    enter_align_divider(false, now_ms);
}

void deliver_align_request_backup(float x_div_now_mm, uint32_t now_ms)
{
    deliver_ctx.status.divider_x_mm = x_div_now_mm;
    align_stop_and_then(ALIGN_BRAKE_TO_BACKUP, now_ms);
}

/* 基于 yaw_own_base 的 FOV 安全转正门控：校验转正后隔板是否仍在 P0 视野内。 */
bool deliver_try_enter_align_fov_safe(float dx_now_mm, float dy_now_mm, bool currently_moving,
                                      uint32_t now_ms)
{
    float anchor_yaw = 0.0f;
    if (!deliver_get_anchor_yaw_err_deg(&anchor_yaw, NULL))
    {
        if (dx_now_mm <= MISSION_DELIVER_ALIGN_ENTER_X_MM)
        {
            deliver_enter_align_or_square(currently_moving, now_ms);
            return true;
        }
        return false;
    }

    const float theta_rad =
        mission_wrap_deg_180((deliver_work.heading.yaw_rad - anchor_yaw) * MISSION_RAD_TO_DEG) *
        MISSION_DEG_TO_RAD;
    const float c = cosf(theta_rad);
    const float s = sinf(theta_rad);
    const float x_perp = dx_now_mm * c - dy_now_mm * s;
    const float y_perp = dx_now_mm * s + dy_now_mm * c;

    const float x_eff = (x_perp > 200.0f) ? x_perp : 200.0f;
    const bool fov_ok_after_square =
        (fabsf(y_perp) <= MISSION_DELIVER_SQUARE_FOV_RATIO * x_eff);

    /* 极端侧翼（转正后隔板将出 P0 视野）：在 760 mm 内直接切平行侧翼横移至目标半区正前，不等到 640 mm。 */
    if (!fov_ok_after_square && x_perp <= MISSION_DELIVER_FLANK_TRAVERSE_X_MM)
    {
        start_flank_traverse_sequence(anchor_yaw, deliver_work.heading.yaw_rad, y_perp,
                                      currently_moving, now_ms);
        return true;
    }

    if (x_perp > MISSION_DELIVER_ALIGN_ENTER_X_MM)
    {
        return false;
    }

    if (fov_ok_after_square)
    {
        deliver_enter_align_or_square(currently_moving, now_ms);
        return true;
    }
    return false;
}

void deliver_step_square_turn(uint32_t now_ms)
{
    if (deliver_step_turn_plan(now_ms))
    {
        /* 转正停稳后一律先静止读 3 帧确认隔板在视野内且横偏合格，禁止盲目起跑。 */
        enter_align_divider(false, now_ms);
    }
}

void deliver_step_align_divider(uint32_t now_ms)
{
    /* 若已发起电制动等待释放，必须优先完成释放交接，防超时分支抢先重复触发电制动死锁。 */
    if (deliver_ctx.align_brake_action != ALIGN_BRAKE_NONE)
    {
        if (!deliver_require_wheels_released(now_ms))
        {
            return;
        }
        const deliver_align_brake_action_t action = deliver_ctx.align_brake_action;
        deliver_ctx.align_brake_action = ALIGN_BRAKE_NONE;
        if (action == ALIGN_BRAKE_RELEASE_ONLY)
        {
            deliver_ctx.status.state_enter_ms = now_ms;
            mission_frame_sync(&deliver_ctx.frame, now_ms, &deliver_work.snap);
            return;
        }
        chassis_get_status(&deliver_work.chassis);
        deliver_repush_bound_advance(fabsf(deliver_work.chassis.distance_mm));
        deliver_ctx.align_moving = false;
        dispatch_align_action(action, now_ms);
        return;
    }

    if ((uint32_t)(now_ms - deliver_ctx.status.state_enter_ms) >= MISSION_DELIVER_ALIGN_TIMEOUT_MS)
    {
        recover_alignment(now_ms);
        return;
    }

    /* 单次快照读取：行进态优先检查视觉断流/故障，并在下方复用给哨兵与隔板提取。 */
    vision_obs_get_snapshot(now_ms, &deliver_work.snap);
    chassis_get_status(&deliver_work.chassis);
    if (deliver_ctx.align_moving)
    {
        if (vision_obs_is_stale_or_fault(&deliver_work.snap, VISION_FRAME_TIMEOUT_MS))
        {
            deliver_trigger_abort_brake(DELIVER_RES_DIVIDER_LOST, now_ms);
            return;
        }
        const mission_chassis_outcome_t outcome = mission_chassis_check_done(&deliver_work.chassis);
        if (outcome != MISSION_CHASSIS_RUNNING)
        {
            if (outcome == MISSION_CHASSIS_ABORTED)
            {
                deliver_publish_finish(DELIVER_RES_ABORTED, now_ms);
                return;
            }
            if (!deliver_ctx.align_cruise_restarting)
            {
                deliver_repush_bound_advance(fabsf(deliver_work.chassis.distance_mm));
                deliver_ctx.align_cruise_restarting = true;
                deliver_ctx.wheel_wait.waiting = false;
            }
            if (!deliver_require_wheels_released(now_ms))
            {
                return;
            }
            deliver_ctx.align_cruise_restarting = false;
            if (!chassis_start_straight(MISSION_V_ALIGN_MM_S, DELIVER_ALIGN_CRUISE_MS, 0.0f))
            {
                deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
                return;
            }
            deliver_ctx.align_has_lock = false;
            deliver_ctx.align_samples = 0U;
            return;
        }

        /* 已有 3 帧稳态锁点且横偏合格时，100 Hz 里程追踪在精确跨过 X_push_start 拍触发冲推。 */
        if (deliver_ctx.align_has_lock &&
            fabsf(deliver_ctx.status.lateral_err_mm) <= MISSION_DELIVER_Y_TOL_MM)
        {
            const float x_div_est =
                deliver_ctx.align_x_ref_mm - fabsf(deliver_work.chassis.distance_mm);
            if (x_div_est <= deliver_ctx.cfg.x_push_start_mm)
            {
                deliver_start_push(x_div_est, now_ms);
                return;
            }
        }
    }

    const float blue_max_x =
        (deliver_ctx.align_has_lock && deliver_ctx.status.divider_x_mm > 100.0f)
            ? (deliver_ctx.status.divider_x_mm + 60.0f)
            : MISSION_DELIVER_BLUE_CORRIDOR_X_MM;
    uint32_t capture_ms = 0U;
    if (!deliver_poll_frame_and_guard(now_ms, blue_max_x, MISSION_DELIVER_PUSH_BLUE_HALF_Y_MM, true,
                                      true, true, &capture_ms))
    {
        return;
    }

    if (deliver_work.nav.stage != VISION_BASE_STAGE_DIVIDER_GUIDED)
    {
        deliver_ctx.align_miss_frames++;
        if (deliver_ctx.align_miss_frames >= DELIVER_DIVIDER_LOST_FRAMES)
        {
            recover_alignment(now_ms);
        }
        return;
    }
    deliver_ctx.align_miss_frames = 0U;

    float dx_now = deliver_work.nav.divider_x_mm;
    float dy_now = deliver_work.nav.divider_y_mm;
    (void)motion_history_compensate_point(capture_ms, now_ms, deliver_work.nav.divider_x_mm,
                                          deliver_work.nav.divider_y_mm, &dx_now, &dy_now);

    const float s_now = deliver_ctx.align_moving ? fabsf(deliver_work.chassis.distance_mm) : 0.0f;
    const uint8_t widx = deliver_ctx.align_write_idx;
    deliver_ctx.align_xref_buf[widx] = dx_now + s_now;
    deliver_ctx.align_y_buf[widx] = dy_now;
    deliver_ctx.align_write_idx = (uint8_t)((widx + 1U) % MISSION_DELIVER_ALIGN_FRAMES);
    if (deliver_ctx.align_samples < MISSION_DELIVER_ALIGN_FRAMES)
    {
        deliver_ctx.align_samples++;
    }
    if (deliver_work.nav.divider_rel_valid)
    {
        deliver_ctx.status.divider_rel_pos = deliver_work.nav.divider_rel_pos;
    }
    if (deliver_ctx.align_samples < MISSION_DELIVER_ALIGN_FRAMES)
    {
        return;
    }

    float x_ref_med = mission_median3f(deliver_ctx.align_xref_buf[0], deliver_ctx.align_xref_buf[1],
                                       deliver_ctx.align_xref_buf[2]);
    const float x_div_now = deliver_repush_bound_clamp(x_ref_med - s_now, s_now, &x_ref_med);
    const float y_div_now = mission_median3f(deliver_ctx.align_y_buf[0], deliver_ctx.align_y_buf[1],
                                             deliver_ctx.align_y_buf[2]);

    /* 对正基地保障：与起推口统一 3.5° 航向门限，避免 3.5°~5° 巡航到起点才被临门拦回。 */
    float yaw_delta_deg = 0.0f;
    if (deliver_get_anchor_yaw_err_deg(NULL, &yaw_delta_deg) &&
        fabsf(yaw_delta_deg) > MISSION_DELIVER_SQUARE_TURN_DEADBAND_DEG)
    {
        align_stop_and_then(ALIGN_BRAKE_TO_SQUARE, now_ms);
        return;
    }

    const vision_base_side_t slot_side =
        deliver_profile_slot_side(deliver_ctx.status.profile, deliver_ctx.status.team_is_red);
    const float y_off =
        deliver_profile_slot_y_offset(&deliver_ctx.cfg, deliver_ctx.status.profile);
    const float e_y =
        (slot_side == VISION_BASE_SIDE_LEFT) ? (y_div_now + y_off) : (y_div_now - y_off);

    deliver_ctx.align_x_ref_mm = x_ref_med;
    deliver_ctx.align_has_lock = true;

    taskENTER_CRITICAL();
    deliver_ctx.status.divider_x_mm = x_div_now;
    deliver_ctx.status.divider_y_mm = y_div_now;
    deliver_ctx.status.lateral_err_mm = e_y;
    taskEXIT_CRITICAL();

    /* 横偏超容差（|e_y| > 40 mm）：执行闭爪三步平移；平移配额耗尽仍超偏则倒车自愈。 */
    if (fabsf(e_y) > MISSION_DELIVER_Y_TOL_MM)
    {
        deliver_ctx.align_has_lock = false;
        if (deliver_ctx.status.shift_retries >= MISSION_DELIVER_MAX_SHIFTS)
        {
            recover_alignment(now_ms);
            return;
        }
        align_stop_and_then(ALIGN_BRAKE_TO_SHIFT, now_ms);
        return;
    }

    /* 横偏已合格：若已到冲推起点直接冲推，否则启动 220 mm/s 匀速推进。 */
    if (x_div_now <= deliver_ctx.cfg.x_push_start_mm)
    {
        deliver_start_push(x_div_now, now_ms);
        return;
    }

    if (!deliver_ctx.align_moving)
    {
        if (!chassis_start_straight(MISSION_V_ALIGN_MM_S, DELIVER_ALIGN_CRUISE_MS, 0.0f))
        {
            deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        deliver_ctx.align_moving = true;
        deliver_ctx.align_x_ref_mm = x_div_now;
        deliver_ctx.align_has_lock = true;
        deliver_ctx.align_samples = 0U;
        deliver_ctx.align_write_idx = 0U;
    }
}

void deliver_step_shift_turn(uint32_t now_ms)
{
    if (!deliver_step_turn_plan(now_ms))
    {
        return;
    }
    if (!chassis_start_straight(MISSION_DELIVER_SHIFT_V_MM_S, DELIVER_DRIVE_TIMEOUT_MS,
                                deliver_ctx.shift_drive_mm))
    {
        deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    deliver_enter_state(DELIVER_SHIFT_DRIVE, now_ms);
}

void deliver_step_shift_drive(uint32_t now_ms)
{
    chassis_get_status(&deliver_work.chassis);
    if (deliver_work.chassis.mode != CHASSIS_IDLE)
    {
        /* 前向侧翼横移/三步平移途中同样运行视觉失鲜监控与蓝块/对方基地哨兵，绝不盲行。 */
        if (!deliver_ctx.shift_backup_only)
        {
            vision_obs_get_snapshot(now_ms, &deliver_work.snap);
            if (vision_obs_is_stale_or_fault(&deliver_work.snap, VISION_FRAME_TIMEOUT_MS))
            {
                deliver_trigger_abort_brake(DELIVER_RES_DIVIDER_LOST, now_ms);
                return;
            }
            (void)deliver_poll_frame_and_guard(now_ms, MISSION_DELIVER_BLUE_CORRIDOR_X_MM,
                                               MISSION_DELIVER_BLUE_CORRIDOR_HALF_Y_MM, false,
                                               false, true, NULL);
        }
        return;
    }
    if (!deliver_poll_motion_done(false, now_ms))
    {
        return;
    }

    const float moved = fabsf(deliver_work.chassis.distance_mm);
    if (deliver_ctx.shift_backup_only)
    {
        deliver_repush_bound_retreat(moved);
        const bool to_scan = deliver_ctx.shift_recovery_to_scan;
        deliver_ctx.shift_recovery_to_scan = false;
        if (to_scan)
        {
            deliver_repush_bound_clear();
            deliver_enter_search_scan(now_ms);
        }
        else
        {
            enter_align_divider(false, now_ms);
        }
        return;
    }

    deliver_repush_bound_advance(moved * cosf(deliver_ctx.shift_turn_deg * MISSION_DEG_TO_RAD));
    deliver_turn_prepare(DELIVER_SHIFT_RESTORE, deliver_ctx.shift_has_abs_yaw, false,
                         deliver_ctx.shift_restore_yaw_rad, deliver_ctx.shift_restore_deg,
                         DELIVER_SHIFT_TURN_DEADBAND_DEG, false, now_ms);
    if (deliver_step_turn_plan(now_ms))
    {
        enter_align_divider(false, now_ms);
    }
}

void deliver_step_shift_restore(uint32_t now_ms)
{
    if (deliver_step_turn_plan(now_ms))
    {
        /* 三步平移回正停稳后，回到 ALIGN_DIVIDER 静止重读 3 帧确认。 */
        enter_align_divider(false, now_ms);
    }
}
