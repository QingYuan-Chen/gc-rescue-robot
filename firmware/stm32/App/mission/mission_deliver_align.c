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

static void commit_repush_bound_forward(float moved_mm)
{
    if (deliver_ctx.repush_bound_active && isfinite(moved_mm) && moved_mm > 0.0f)
    {
        deliver_ctx.repush_x_upper_mm =
            mission_clampf(deliver_ctx.repush_x_upper_mm - moved_mm, 180.0f, 900.0f);
    }
}

static void enter_align_divider(bool start_cruise_now, uint32_t now_ms)
{
    bool moving = false;
    if (start_cruise_now)
    {
        if (!chassis_start_straight(MISSION_V_ALIGN_MM_S, DELIVER_ALIGN_CRUISE_MS, 0.0f))
        {
            deliver_trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        moving = true;
    }

    mission_frame_sync(&deliver_ctx.frame, now_ms, &deliver_work.snap);
    taskENTER_CRITICAL();
    deliver_ctx.status.state = DELIVER_ALIGN_DIVIDER;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.align_moving = moving;
    deliver_ctx.align_wait_brake_release = false;
    deliver_ctx.align_cruise_restarting = false;
    deliver_ctx.align_has_lock = false;
    deliver_ctx.align_stopping_for_shift = false;
    deliver_ctx.align_stopping_for_square = false;
    deliver_ctx.align_stopping_for_skew = false;
    deliver_ctx.align_stopping_for_recover = false;
    deliver_ctx.align_samples = 0U;
    deliver_ctx.align_write_idx = 0U;
    deliver_ctx.align_miss_frames = 0U;
    deliver_ctx.anchor_confirm_frames = 0U;
    memset(deliver_ctx.align_r_valid_buf, 0, sizeof(deliver_ctx.align_r_valid_buf));
    deliver_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

/* 切入隔板对齐前优先执行“正对基地”校验：若已有 yaw_own_base 且当前航向偏差 > 3.5°，
 * 先刹停并以 200°/s 原地转正到基地法线方向，避免斜向切入隔板与紫色斜坡。 */
void deliver_enter_align_or_square(bool start_cruise_now, bool currently_moving, uint32_t now_ms)
{
    float anchor_yaw = 0.0f;
    heading_get_status(&deliver_work.heading);
    if (deliver_work.heading.valid && motion_history_get_base_yaw_anchor(&anchor_yaw, NULL, NULL))
    {
        const float delta_deg =
            mission_wrap_deg_180((anchor_yaw - deliver_work.heading.yaw_rad) * MISSION_RAD_TO_DEG);
        if (fabsf(delta_deg) > MISSION_DELIVER_ANCHOR_BEARING_DEG)
        {
            if (currently_moving)
            {
                chassis_brake_stop();
            }
            taskENTER_CRITICAL();
            deliver_ctx.status.state = DELIVER_SQUARE_TURN;
            deliver_ctx.status.state_enter_ms = now_ms;
            deliver_ctx.square_turn_started = false;
            deliver_ctx.square_target_yaw_rad = anchor_yaw;
            deliver_ctx.wheel_wait.waiting = false;
            taskEXIT_CRITICAL();
            return;
        }
    }
    if (!start_cruise_now && currently_moving)
    {
        /* 行进态（如 CHASSIS_VW 360~600 mm/s）切静止对齐必须先电制动刹停并等底盘彻底释放，
         * 避免 CHASSIS_VW 继续滑跑污染 3 帧中值或触发 chassis_start_push 拒收。 */
        chassis_brake_stop();
        enter_align_divider(false, now_ms);
        taskENTER_CRITICAL();
        deliver_ctx.align_wait_brake_release = true;
        taskEXIT_CRITICAL();
        return;
    }
    enter_align_divider(start_cruise_now, now_ms);
}

static void start_skew_orbit_sequence(float x_div_now_mm, float rel_pos, uint32_t now_ms)
{
    deliver_ctx.status.skew_retries++;
    deliver_ctx.shift_backup_only = false;
    deliver_ctx.shift_is_flank = false;
    deliver_ctx.shift_has_abs_yaw = false;
    deliver_ctx.shift_recovery_to_scan = false;
    deliver_ctx.shift_turn_started = true;

    /* 无锚点时 r 严重偏离 0.50（r>0.70 在 +Y 侧看偏右，需向 -Y 绕正；r<0.30 反之）。 */
    const float sign_to_normal = (rel_pos > 0.50f) ? -1.0f : 1.0f;
    const float out_deg = (x_div_now_mm < 560.0f) ? 90.0f : 70.0f;
    const float back_deg = out_deg + 15.0f;
    const float drive_mm = mission_clampf(x_div_now_mm * 0.35f, 160.0f, 240.0f);

    deliver_ctx.shift_turn_deg = sign_to_normal * out_deg;
    deliver_ctx.shift_drive_mm = drive_mm;
    deliver_ctx.shift_restore_deg = -sign_to_normal * back_deg;

    if (!chassis_start_turn(deliver_ctx.shift_turn_deg))
    {
        deliver_trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }

    taskENTER_CRITICAL();
    deliver_ctx.status.state = DELIVER_SHIFT_TURN;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

/* 极端侧翼先横移再转正：复用 SHIFT 三步状态，转至平行基地墙 (yaw_own_base ± 90°) 横移到半区正前方再转正，
 * 避免近距大侧偏直接转回 yaw_own_base 把隔板甩出 P0 水平视野。 */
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
        deliver_enter_align_or_square(false, currently_moving, now_ms);
        return;
    }

    const float sign = (e_y_slot >= 0.0f) ? 1.0f : -1.0f;
    const float parallel_yaw_rad = anchor_yaw_rad + sign * (0.5f * MISSION_PI);
    const float turn_1_deg =
        mission_wrap_deg_180((parallel_yaw_rad - cur_yaw_rad) * MISSION_RAD_TO_DEG);
    const float drive_mm =
        mission_clampf(fabsf(e_y_slot), DELIVER_SHIFT_MIN_MM, DELIVER_FLANK_MAX_DRIVE_MM);

    if (currently_moving)
    {
        chassis_brake_stop();
    }

    taskENTER_CRITICAL();
    deliver_ctx.shift_backup_only = false;
    deliver_ctx.shift_is_flank = true;
    deliver_ctx.shift_has_abs_yaw = true;
    deliver_ctx.shift_target_yaw_rad = parallel_yaw_rad;
    deliver_ctx.shift_restore_yaw_rad = anchor_yaw_rad;
    deliver_ctx.shift_recovery_to_scan = false;
    deliver_ctx.shift_turn_started = false;
    deliver_ctx.shift_turn_deg = turn_1_deg;
    deliver_ctx.shift_drive_mm = drive_mm;
    deliver_ctx.shift_restore_deg = -sign * 90.0f;
    deliver_ctx.status.state = DELIVER_SHIFT_TURN;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

/* 基于 yaw_own_base 的 FOV 安全转正门控：在决定切入 SQUARE_TURN 前校验转正后隔板是否仍在 P0 视野内。
 * 返回 true 表示已切出当前状态；返回 false 表示大侧偏且尚有前向空间，应继续减速斜向收拢。 */
bool deliver_try_enter_align_fov_safe(float dx_now_mm, float dy_now_mm, bool currently_moving,
                                      uint32_t now_ms)
{
    float anchor_yaw = 0.0f;
    heading_get_status(&deliver_work.heading);
    const bool has_anchor =
        deliver_work.heading.valid && motion_history_get_base_yaw_anchor(&anchor_yaw, NULL, NULL);

    if (!has_anchor)
    {
        if (dx_now_mm <= MISSION_DELIVER_ALIGN_ENTER_X_MM)
        {
            deliver_enter_align_or_square(false, currently_moving, now_ms);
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

    if (dx_now_mm > MISSION_DELIVER_ALIGN_ENTER_X_MM && x_perp > MISSION_DELIVER_ALIGN_ENTER_X_MM)
    {
        return false;
    }

    const float x_eff = (x_perp > 200.0f) ? x_perp : 200.0f;
    const float y_fov_safe = MISSION_DELIVER_SQUARE_FOV_RATIO * x_eff;
    if (fabsf(y_perp) <= y_fov_safe)
    {
        deliver_enter_align_or_square(false, currently_moving, now_ms);
        return true;
    }

    if (x_perp <= MISSION_DELIVER_FLANK_TRAVERSE_X_MM)
    {
        start_flank_traverse_sequence(anchor_yaw, deliver_work.heading.yaw_rad, y_perp,
                                      currently_moving, now_ms);
        return true;
    }

    return false;
}

/* 丢隔板自愈：倒车 280 mm 撑宽 P0 水平视野，随后重进扫描或静止重读确认。 */
static void start_divider_recovery_backup(uint32_t now_ms)
{
    deliver_ctx.divider_recoveries++;
    deliver_ctx.status.shift_retries = 0U;
    deliver_ctx.shift_backup_only = true;
    deliver_ctx.shift_is_flank = false;
    deliver_ctx.shift_has_abs_yaw = false;
    deliver_ctx.shift_recovery_to_scan = !deliver_ctx.status.skip_search;
    deliver_ctx.shift_turn_started = true;
    deliver_ctx.shift_turn_deg = 0.0f;
    deliver_ctx.shift_drive_mm = MISSION_DELIVER_RECOVER_BACK_MM;
    deliver_ctx.shift_restore_deg = 0.0f;

    if (!chassis_start_straight(-MISSION_V_REVERSE_MM_S, DELIVER_DRIVE_TIMEOUT_MS,
                                MISSION_DELIVER_RECOVER_BACK_MM))
    {
        deliver_trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    taskENTER_CRITICAL();
    deliver_ctx.status.state = DELIVER_SHIFT_DRIVE;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

static void recover_alignment(uint32_t now_ms)
{
    deliver_ctx.align_has_lock = false;
    if (deliver_ctx.divider_recoveries >= MISSION_DELIVER_MAX_DIV_RECOVERIES)
    {
        deliver_trigger_abort_brake(DELIVER_RES_DIVIDER_LOST, now_ms);
        return;
    }
    if (deliver_ctx.align_moving)
    {
        chassis_brake_stop();
        deliver_ctx.align_stopping_for_recover = true;
        deliver_ctx.wheel_wait.waiting = false;
    }
    else
    {
        start_divider_recovery_backup(now_ms);
    }
}

void deliver_start_shift(float x_div_now_mm, float e_y_mm, uint32_t now_ms)
{
    deliver_ctx.status.shift_retries++;
    deliver_ctx.shift_backup_only = false;
    deliver_ctx.shift_is_flank = false;
    deliver_ctx.shift_has_abs_yaw = false;
    deliver_ctx.shift_recovery_to_scan = false;
    deliver_ctx.shift_turn_started = true;

    if (x_div_now_mm < deliver_ctx.cfg.x_push_start_mm - 20.0f || fabsf(e_y_mm) < 1.0f)
    {
        /* 距隔板已过近，先倒车留出平移与重读空间。 */
        deliver_ctx.shift_backup_only = true;
        deliver_ctx.shift_turn_deg = 0.0f;
        deliver_ctx.shift_drive_mm = DELIVER_BACKUP_SHIFT_MM;
        deliver_ctx.shift_restore_deg = 0.0f;
        if (!chassis_start_straight(-MISSION_V_REVERSE_MM_S, DELIVER_DRIVE_TIMEOUT_MS,
                                    DELIVER_BACKUP_SHIFT_MM))
        {
            deliver_trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        taskENTER_CRITICAL();
        deliver_ctx.status.state = DELIVER_SHIFT_DRIVE;
        deliver_ctx.status.state_enter_ms = now_ms;
        deliver_ctx.wheel_wait.waiting = false;
        taskEXIT_CRITICAL();
        return;
    }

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

    float turn_cmd_deg = theta_deg;
    float anchor_yaw = 0.0f;
    heading_get_status(&deliver_work.heading);
    if (deliver_work.heading.valid && motion_history_get_base_yaw_anchor(&anchor_yaw, NULL, NULL))
    {
        /* 持有基地法线锚点时全程锁绝对航向，确保三步平移回正精准对齐 anchor_yaw 不累积误差。 */
        const float target_yaw = mission_wrap_pi(anchor_yaw + theta_deg * MISSION_DEG_TO_RAD);
        deliver_ctx.shift_has_abs_yaw = true;
        deliver_ctx.shift_target_yaw_rad = target_yaw;
        deliver_ctx.shift_restore_yaw_rad = anchor_yaw;
        turn_cmd_deg =
            mission_wrap_deg_180((target_yaw - deliver_work.heading.yaw_rad) * MISSION_RAD_TO_DEG);
    }

    deliver_ctx.shift_turn_deg = theta_deg;
    deliver_ctx.shift_drive_mm = drive_mm;
    deliver_ctx.shift_restore_deg = -theta_deg;

    if (fabsf(turn_cmd_deg) <= 2.0f)
    {
        if (!chassis_start_straight(MISSION_DELIVER_SHIFT_V_MM_S, DELIVER_DRIVE_TIMEOUT_MS,
                                    drive_mm))
        {
            deliver_trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        taskENTER_CRITICAL();
        deliver_ctx.status.state = DELIVER_SHIFT_DRIVE;
        deliver_ctx.status.state_enter_ms = now_ms;
        deliver_ctx.wheel_wait.waiting = false;
        taskEXIT_CRITICAL();
        return;
    }
    if (!chassis_start_turn(turn_cmd_deg))
    {
        deliver_trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }

    taskENTER_CRITICAL();
    deliver_ctx.status.state = DELIVER_SHIFT_TURN;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

void deliver_step_square_turn(uint32_t now_ms)
{
    if (!deliver_ctx.square_turn_started)
    {
        if (!deliver_require_wheels_released(now_ms))
        {
            return;
        }
        heading_get_status(&deliver_work.heading);
        if (!deliver_work.heading.valid)
        {
            deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        const float delta_deg = mission_wrap_deg_180(
            (deliver_ctx.square_target_yaw_rad - deliver_work.heading.yaw_rad) *
            MISSION_RAD_TO_DEG);
        if (fabsf(delta_deg) <= MISSION_DELIVER_ANCHOR_BEARING_DEG)
        {
            enter_align_divider(false, now_ms);
            return;
        }
        if (!chassis_start_turn(delta_deg))
        {
            deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        deliver_ctx.square_turn_started = true;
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
    /* 转正停稳后一律先静止读 3 帧确认隔板在视野内且横偏合格，禁止盲目起跑。 */
    enter_align_divider(false, now_ms);
}

void deliver_step_align_divider(uint32_t now_ms)
{
    /* 若已发起电制动等待释放（进入静态对齐前、或转正/绕正/平移/自愈前），必须优先完成释放交接，
     * 严禁被后方的超时分支抢先重复触发 chassis_brake_stop() 导致永久死锁和 H 桥长时短路制动。 */
    if (deliver_ctx.align_stopping_for_recover || deliver_ctx.align_stopping_for_square ||
        deliver_ctx.align_stopping_for_skew || deliver_ctx.align_stopping_for_shift ||
        deliver_ctx.align_wait_brake_release)
    {
        if (!deliver_require_wheels_released(now_ms))
        {
            return;
        }
        if (deliver_ctx.align_wait_brake_release)
        {
            deliver_ctx.align_wait_brake_release = false;
            deliver_ctx.status.state_enter_ms = now_ms;
            mission_frame_sync(&deliver_ctx.frame, now_ms, &deliver_work.snap);
            return;
        }
        chassis_get_status(&deliver_work.chassis);
        commit_repush_bound_forward(fabsf(deliver_work.chassis.distance_mm));
        deliver_ctx.align_moving = false;
        if (deliver_ctx.align_stopping_for_recover)
        {
            deliver_ctx.align_stopping_for_recover = false;
            start_divider_recovery_backup(now_ms);
        }
        else if (deliver_ctx.align_stopping_for_square)
        {
            deliver_ctx.align_stopping_for_square = false;
            deliver_enter_align_or_square(false, false, now_ms);
        }
        else if (deliver_ctx.align_stopping_for_skew)
        {
            deliver_ctx.align_stopping_for_skew = false;
            start_skew_orbit_sequence(deliver_ctx.status.divider_x_mm,
                                      deliver_ctx.status.divider_rel_pos, now_ms);
        }
        else
        {
            deliver_ctx.align_stopping_for_shift = false;
            deliver_start_shift(deliver_ctx.status.divider_x_mm,
                                deliver_ctx.status.lateral_err_mm, now_ms);
        }
        return;
    }

    if ((uint32_t)(now_ms - deliver_ctx.status.state_enter_ms) >= MISSION_DELIVER_ALIGN_TIMEOUT_MS)
    {
        recover_alignment(now_ms);
        return;
    }

    chassis_get_status(&deliver_work.chassis);
    if (deliver_ctx.align_moving)
    {
        if (deliver_vision_link_lost_or_fault(now_ms))
        {
            deliver_trigger_abort_brake(DELIVER_RES_DIVIDER_LOST, now_ms);
            return;
        }
        if (deliver_work.chassis.mode == CHASSIS_IDLE)
        {
            if (deliver_work.chassis.stop_reason == 4U || deliver_work.chassis.stop_reason == 0U)
            {
                deliver_publish_finish(DELIVER_RES_ABORTED, now_ms);
                return;
            }
            if (!deliver_ctx.align_cruise_restarting)
            {
                commit_repush_bound_forward(fabsf(deliver_work.chassis.distance_mm));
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

        /* 已有 3 帧稳态锁点且横偏合格时，100 Hz 里程追踪在精确跨过 X_push_start 拍触发冲推（绝不超偏硬推）。 */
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

    servo_status_t servo;
    servo_get_status(&servo);
    uint32_t capture_ms = 0U;
    if (!mission_poll_settled_frame(&deliver_ctx.frame, now_ms, &servo, SERVO_GIMBAL_SEARCH,
                                    MISSION_GRIPPER_CLOSE_MS, true, &deliver_work.snap,
                                    &capture_ms))
    {
        return;
    }

    /* H2 蓝块走廊哨兵：冲推通道内见蓝块立刻急停，绝不把蓝块推入基地。 */
    const float blue_max_x =
        (deliver_ctx.align_has_lock && deliver_ctx.status.divider_x_mm > 100.0f)
            ? (deliver_ctx.status.divider_x_mm + 60.0f)
            : MISSION_DELIVER_BLUE_CORRIDOR_X_MM;
    if (vision_geo_has_corridor_hazard(&deliver_work.snap, &servo, now_ms, VISION_MASK_BLUE_ONLY,
                                       VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, blue_max_x,
                                       MISSION_DELIVER_PUSH_BLUE_HALF_Y_MM, NULL))
    {
        deliver_trigger_abort_brake(DELIVER_RES_BLUE_HAZARD, now_ms);
        return;
    }

    /* 反俯仰门控：仅在曝光时刻 capture_ms 处于静止或匀速稳态下采信贴地隔板坐标与 r 值，
     * 即使当前时刻车轮已停稳，也绝不采纳制动瞬间拍到的在途帧。 */
    if (!motion_history_was_steady_at(capture_ms))
    {
        return;
    }

    vision_geo_eval_base_nav(&deliver_work.snap, &servo, now_ms, deliver_ctx.status.team_is_red,
                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &deliver_work.nav);
    if (mission_has_opp_base_hazard(&deliver_work.nav))
    {
        deliver_trigger_abort_brake(DELIVER_RES_OPP_BASE, now_ms);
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

    /* 正对基地开口（两级门槛 + 隔板窄度防斜视误锁，连续 2 帧）自动建锚/刷新 yaw_own_base。 */
    deliver_try_update_base_yaw_anchor(&deliver_work.nav, capture_ms, now_ms, false);

    /* 500 ms 延迟补偿：把 capture_ms 时刻的隔板地面坐标折算到 now_ms。 */
    float dx_now = deliver_work.nav.divider_x_mm;
    float dy_now = deliver_work.nav.divider_y_mm;
    (void)motion_history_compensate_point(capture_ms, now_ms, deliver_work.nav.divider_x_mm,
                                          deliver_work.nav.divider_y_mm, &dx_now, &dy_now);

    const float s_now = deliver_ctx.align_moving ? fabsf(deliver_work.chassis.distance_mm) : 0.0f;
    deliver_ctx.align_xref_buf[deliver_ctx.align_write_idx] = dx_now + s_now;
    deliver_ctx.align_y_buf[deliver_ctx.align_write_idx] = dy_now;
    deliver_ctx.align_r_valid_buf[deliver_ctx.align_write_idx] = deliver_work.nav.divider_rel_valid;
    deliver_ctx.align_r_buf[deliver_ctx.align_write_idx] = deliver_work.nav.divider_rel_pos;
    deliver_ctx.align_write_idx =
        (uint8_t)((deliver_ctx.align_write_idx + 1U) % MISSION_DELIVER_ALIGN_FRAMES);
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
    float x_div_now = x_ref_med - s_now;
    /* 补推期按世界固连先验上界钳位 x_div_now（自动随 s_now 递减），抵御残留块遮挡隔板底边。 */
    if (deliver_ctx.repush_bound_active)
    {
        const float x_upper_now = deliver_ctx.repush_x_upper_mm - s_now;
        if (x_div_now > x_upper_now)
        {
            x_div_now = x_upper_now;
            x_ref_med = deliver_ctx.repush_x_upper_mm;
        }
    }
    const float y_div_now = mission_median3f(deliver_ctx.align_y_buf[0], deliver_ctx.align_y_buf[1],
                                             deliver_ctx.align_y_buf[2]);
    const bool r_all_valid = deliver_ctx.align_r_valid_buf[0] && deliver_ctx.align_r_valid_buf[1] &&
                             deliver_ctx.align_r_valid_buf[2];
    const float r_med = r_all_valid
                            ? mission_median3f(deliver_ctx.align_r_buf[0],
                                               deliver_ctx.align_r_buf[1],
                                               deliver_ctx.align_r_buf[2])
                            : deliver_ctx.status.divider_rel_pos;

    /* 1) 对正基地保障 A：有 yaw_own_base 时若偏离 > 5°，先刹停转正，防止斜向对齐/顶坡。 */
    float anchor_yaw = 0.0f;
    heading_get_status(&deliver_work.heading);
    const bool has_anchor =
        deliver_work.heading.valid && motion_history_get_base_yaw_anchor(&anchor_yaw, NULL, NULL);
    if (has_anchor)
    {
        const float yaw_err_deg = fabsf(mission_wrap_deg_180(
            (anchor_yaw - deliver_work.heading.yaw_rad) * MISSION_RAD_TO_DEG));
        if (yaw_err_deg > MISSION_DELIVER_SQUARE_RECHECK_DEG)
        {
            if (deliver_ctx.align_moving)
            {
                chassis_brake_stop();
                deliver_ctx.align_stopping_for_square = true;
                deliver_ctx.wheel_wait.waiting = false;
            }
            else
            {
                deliver_enter_align_or_square(false, false, now_ms);
            }
            return;
        }
    }
    /* 2) 对正基地保障 B：无 yaw_own_base 且 r 明显偏离 0.50 或隔板明显拉宽斜视时先绕正再平移。 */
    else if (r_all_valid &&
             (fabsf(r_med - 0.50f) > MISSION_DELIVER_SKEW_REL_MAX ||
              (deliver_work.nav.divider_width_ratio > MISSION_DELIVER_ANCHOR_DIV_W_RATIO_MAX &&
               fabsf(r_med - 0.50f) > MISSION_DELIVER_ANCHOR_REL_TOL)) &&
             deliver_ctx.status.skew_retries < MISSION_DELIVER_MAX_SKEW_RETRIES)
    {
        taskENTER_CRITICAL();
        deliver_ctx.status.divider_x_mm = x_div_now;
        deliver_ctx.status.divider_y_mm = y_div_now;
        deliver_ctx.status.divider_rel_pos = r_med;
        taskEXIT_CRITICAL();
        if (deliver_ctx.align_moving)
        {
            chassis_brake_stop();
            deliver_ctx.align_stopping_for_skew = true;
            deliver_ctx.wheel_wait.waiting = false;
        }
        else
        {
            start_skew_orbit_sequence(x_div_now, r_med, now_ms);
        }
        return;
    }

    const vision_base_side_t slot_side =
        deliver_profile_slot_side(deliver_ctx.status.profile, deliver_ctx.status.team_is_red);
    const float y_off =
        deliver_profile_slot_y_offset(&deliver_ctx.cfg, deliver_ctx.status.profile);
    const float e_y =
        (slot_side == VISION_BASE_SIDE_LEFT) ? (y_div_now + y_off) : (y_div_now - y_off);

    deliver_ctx.align_x_ref_mm = x_ref_med;
    deliver_ctx.align_y_mm = y_div_now;
    deliver_ctx.align_has_lock = true;

    taskENTER_CRITICAL();
    deliver_ctx.status.divider_x_mm = x_div_now;
    deliver_ctx.status.divider_y_mm = y_div_now;
    deliver_ctx.status.lateral_err_mm = e_y;
    taskEXIT_CRITICAL();

    /* 横偏超容差（|e_y| > 40 mm）：执行闭爪三步平移后静止重读确认；平移次数耗尽仍超偏则倒车自愈，绝不歪推。 */
    if (fabsf(e_y) > MISSION_DELIVER_Y_TOL_MM)
    {
        deliver_ctx.align_has_lock = false;
        if (deliver_ctx.status.shift_retries >= MISSION_DELIVER_MAX_SHIFTS)
        {
            recover_alignment(now_ms);
            return;
        }
        if (deliver_ctx.align_moving)
        {
            chassis_brake_stop();
            deliver_ctx.align_stopping_for_shift = true;
            deliver_ctx.wheel_wait.waiting = false;
        }
        else
        {
            deliver_start_shift(x_div_now, e_y, now_ms);
        }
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
        /* 从静止起跑时保留当前 3 帧静止锁定的 x_div_now 作为起点参考，防近距起步阶段丢帧漏触发。 */
        deliver_ctx.align_moving = true;
        deliver_ctx.align_x_ref_mm = x_div_now;
        deliver_ctx.align_has_lock = true;
        deliver_ctx.align_samples = 0U;
        deliver_ctx.align_write_idx = 0U;
    }
}

void deliver_step_shift_turn(uint32_t now_ms)
{
    if (!deliver_ctx.shift_turn_started)
    {
        if (!deliver_require_wheels_released(now_ms))
        {
            return;
        }
        float turn_deg = deliver_ctx.shift_turn_deg;
        if (deliver_ctx.shift_has_abs_yaw)
        {
            heading_get_status(&deliver_work.heading);
            if (deliver_work.heading.valid)
            {
                turn_deg = mission_wrap_deg_180(
                    (deliver_ctx.shift_target_yaw_rad - deliver_work.heading.yaw_rad) *
                    MISSION_RAD_TO_DEG);
            }
        }
        if (fabsf(turn_deg) <= 2.0f)
        {
            if (!chassis_start_straight(MISSION_DELIVER_SHIFT_V_MM_S, DELIVER_DRIVE_TIMEOUT_MS,
                                        deliver_ctx.shift_drive_mm))
            {
                deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
                return;
            }
            taskENTER_CRITICAL();
            deliver_ctx.status.state = DELIVER_SHIFT_DRIVE;
            deliver_ctx.status.state_enter_ms = now_ms;
            deliver_ctx.wheel_wait.waiting = false;
            taskEXIT_CRITICAL();
            return;
        }
        if (!chassis_start_turn(turn_deg))
        {
            deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        deliver_ctx.shift_turn_started = true;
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

    if (!chassis_start_straight(MISSION_DELIVER_SHIFT_V_MM_S, DELIVER_DRIVE_TIMEOUT_MS,
                                deliver_ctx.shift_drive_mm))
    {
        deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    taskENTER_CRITICAL();
    deliver_ctx.status.state = DELIVER_SHIFT_DRIVE;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

void deliver_step_shift_drive(uint32_t now_ms)
{
    chassis_get_status(&deliver_work.chassis);
    if (deliver_work.chassis.mode != CHASSIS_IDLE)
    {
        /* 前向侧翼横移/三步平移途中同样运行视觉失鲜监控与蓝块/对方基地哨兵，绝不盲行。 */
        if (!deliver_ctx.shift_backup_only)
        {
            if (deliver_vision_link_lost_or_fault(now_ms))
            {
                deliver_trigger_abort_brake(DELIVER_RES_DIVIDER_LOST, now_ms);
                return;
            }
            servo_status_t servo;
            servo_get_status(&servo);
            if (mission_poll_settled_frame(&deliver_ctx.frame, now_ms, &servo, SERVO_GIMBAL_SEARCH,
                                           MISSION_GRIPPER_CLOSE_MS, false, &deliver_work.snap,
                                           NULL))
            {
                if (vision_geo_has_corridor_hazard(&deliver_work.snap, &servo, now_ms,
                                                   VISION_MASK_BLUE_ONLY,
                                                   VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
                                                   MISSION_DELIVER_BLUE_CORRIDOR_X_MM,
                                                   MISSION_DELIVER_BLUE_CORRIDOR_HALF_Y_MM, NULL))
                {
                    deliver_trigger_abort_brake(DELIVER_RES_BLUE_HAZARD, now_ms);
                    return;
                }
                vision_geo_eval_base_nav(&deliver_work.snap, &servo, now_ms,
                                         deliver_ctx.status.team_is_red,
                                         VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &deliver_work.nav);
                if (mission_has_opp_base_hazard(&deliver_work.nav))
                {
                    deliver_trigger_abort_brake(DELIVER_RES_OPP_BASE, now_ms);
                    return;
                }
            }
        }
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

    /* 补推期间若发生倒车或斜向平移，同步更新世界固连隔板距离先验上界；平行横移沿墙位移不改法向距。 */
    if (deliver_ctx.repush_bound_active)
    {
        const float moved = fabsf(deliver_work.chassis.distance_mm);
        if (deliver_ctx.shift_backup_only)
        {
            deliver_ctx.repush_x_upper_mm =
                mission_clampf(deliver_ctx.repush_x_upper_mm + moved, 220.0f, 1100.0f);
        }
        else if (!deliver_ctx.shift_is_flank)
        {
            const float forward = moved * cosf(deliver_ctx.shift_turn_deg * MISSION_DEG_TO_RAD);
            deliver_ctx.repush_x_upper_mm =
                mission_clampf(deliver_ctx.repush_x_upper_mm - forward, 220.0f, 900.0f);
        }
    }

    if (deliver_ctx.shift_backup_only)
    {
        const bool to_scan = deliver_ctx.shift_recovery_to_scan;
        deliver_ctx.shift_recovery_to_scan = false;
        if (to_scan)
        {
            /* 回到全局搜索与回巢时清除旧局部上界，防 RETURN_APPROACH 前进后上界失步。 */
            deliver_ctx.repush_bound_active = false;
            deliver_enter_search_scan(now_ms);
        }
        else
        {
            enter_align_divider(false, now_ms);
        }
        return;
    }

    float restore_deg = deliver_ctx.shift_restore_deg;
    if (deliver_ctx.shift_has_abs_yaw)
    {
        heading_get_status(&deliver_work.heading);
        if (deliver_work.heading.valid)
        {
            restore_deg = mission_wrap_deg_180(
                (deliver_ctx.shift_restore_yaw_rad - deliver_work.heading.yaw_rad) *
                MISSION_RAD_TO_DEG);
        }
    }
    if (fabsf(restore_deg) <= 2.0f)
    {
        enter_align_divider(false, now_ms);
        return;
    }
    if (!chassis_start_turn(restore_deg))
    {
        deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    taskENTER_CRITICAL();
    deliver_ctx.status.state = DELIVER_SHIFT_RESTORE;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

void deliver_step_shift_restore(uint32_t now_ms)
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
    /* 三步平移回正停稳后，回到 ALIGN_DIVIDER 静止重读 3 帧确认。 */
    enter_align_divider(false, now_ms);
}
