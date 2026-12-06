#include "mission_opening_internal.h"

#include "mission/approach_p0.h"
#include "mission/capture_p1.h"
#include "mission/mission_deliver.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define OPENING_RETRY_BACK_MM 180.0f
#define OPENING_RETRY_DRIVE_TIMEOUT_MS 2500U

mission_opening_ctx_t opening_ctx;
mission_opening_work_t opening_work;

static mission_opening_config_t default_config(void)
{
    return (mission_opening_config_t){
        .v_bump_mm_s = MISSION_OPENING_V_MM_S,
        .bump_clear_mm = MISSION_OPENING_BUMP_CLEAR_MM,
        .obs_dist_mm = MISSION_OPENING_DIST_MM,
        .obs_stop_x_mm = MISSION_OPENING_OBS_STOP_X_MM,
        .obs_corridor_y_mm = MISSION_OPENING_OBS_CORRIDOR_Y_MM
    };
}

/* 梯形/三角形加减速行程估时（含 700 ms 越带阻力与余量），同时用于配置组合校验与直行超时计算。 */
static uint32_t calc_raw_opening_drive_timeout_ms(float v_mm_s, float dist_mm)
{
    const float a_acc = 850.0f;
    const float a_dec = CHASSIS_STRAIGHT_DECEL_MM_S2;
    const float inv_a_sum = (1.0f / a_acc) + (1.0f / a_dec);
    const float ramp_dist = 0.5f * v_mm_s * v_mm_s * inv_a_sum;
    float travel_s;
    if (dist_mm >= ramp_dist)
    {
        travel_s = (dist_mm / v_mm_s) + 0.5f * v_mm_s * inv_a_sum;
    }
    else
    {
        travel_s = sqrtf(2.0f * dist_mm * inv_a_sum);
    }
    return (uint32_t)(travel_s * 1000.0f + 0.5f) + 700U;
}

static bool config_valid(const mission_opening_config_t *c)
{
    if (c == NULL)
    {
        return false;
    }
    const bool bounds_ok =
        isfinite(c->v_bump_mm_s) && c->v_bump_mm_s >= 150.0f &&
        c->v_bump_mm_s <= CHASSIS_MAX_LINEAR_SPEED_MM_S &&
        isfinite(c->bump_clear_mm) && c->bump_clear_mm >= 150.0f &&
        c->bump_clear_mm <= 1200.0f &&
        isfinite(c->obs_dist_mm) && c->obs_dist_mm >= 300.0f &&
        c->obs_dist_mm <= 1800.0f &&
        (c->bump_clear_mm + 50.0f) <= c->obs_dist_mm &&
        isfinite(c->obs_stop_x_mm) && c->obs_stop_x_mm >= 260.0f &&
        c->obs_stop_x_mm <= 900.0f &&
        isfinite(c->obs_corridor_y_mm) && c->obs_corridor_y_mm >= 80.0f &&
        c->obs_corridor_y_mm <= 400.0f;
    if (!bounds_ok)
    {
        return false;
    }
    return calc_raw_opening_drive_timeout_ms(c->v_bump_mm_s, c->obs_dist_mm) <=
           CHASSIS_COMMAND_MAX_MS;
}

static uint32_t calc_opening_drive_timeout_ms(float v_mm_s, float dist_mm)
{
    uint32_t timeout_ms = calc_raw_opening_drive_timeout_ms(v_mm_s, dist_mm);
    if (timeout_ms < MISSION_OPENING_DRIVE_TIMEOUT_MS)
    {
        timeout_ms = MISSION_OPENING_DRIVE_TIMEOUT_MS;
    }
    if (timeout_ms > CHASSIS_COMMAND_MAX_MS)
    {
        timeout_ms = CHASSIS_COMMAND_MAX_MS;
    }
    return timeout_ms;
}

void opening_publish_finish(mission_opening_result_t res, uint32_t now_ms)
{
    taskENTER_CRITICAL();
    opening_ctx.status.state = OPENING_IDLE;
    opening_ctx.status.result = res;
    opening_ctx.status.elapsed_ms = now_ms - opening_ctx.start_ms;
    opening_ctx.abort_requested = false;
    opening_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

bool opening_require_wheels_released(uint32_t now_ms)
{
    const mission_wheel_release_t rel =
        mission_wait_wheels_released(&opening_ctx.wheel_wait, now_ms,
                                     MISSION_DELIVER_WAIT_STOP_TIMEOUT_MS,
                                     &opening_work.chassis, &opening_work.wheel);
    if (rel == MISSION_WHEEL_READY)
    {
        return true;
    }
    if (rel == MISSION_WHEEL_TIMEOUT)
    {
        opening_publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
    }
    return false;
}

void opening_start_approach_first(uint32_t now_ms)
{
    /* 首趟严格模式：交接给 approach_p0 后锁点期仍复用 mission_select_first_trip_green() 过滤。 */
    if (!approach_p0_start_first_trip(MISSION_V_APPROACH_MM_S, opening_ctx.status.team_is_red,
                                      now_ms))
    {
        opening_publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
        return;
    }
    taskENTER_CRITICAL();
    opening_ctx.status.state = OPENING_APPROACH;
    opening_ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

static void enter_retry_back(bool to_deliver, bool close_after_back, uint32_t now_ms)
{
    opening_ctx.retry_back_started = false;
    opening_ctx.retry_back_to_deliver = to_deliver;
    opening_ctx.retry_need_close_after_back = close_after_back;
    opening_ctx.wheel_wait.waiting = false;
    opening_ctx.scan_align_cycles = 0U;
    taskENTER_CRITICAL();
    opening_ctx.status.state = OPENING_RETRY_BACK;
    opening_ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

static void retry_or_fail_first_trip(bool need_backup, bool to_deliver, bool close_after_back,
                                     uint32_t now_ms)
{
    if (opening_ctx.status.retries < MISSION_FIRST_MAX_RETRIES)
    {
        taskENTER_CRITICAL();
        opening_ctx.status.retries++;
        taskEXIT_CRITICAL();
        opening_ctx.scan_align_cycles = 0U;
        if (need_backup)
        {
            enter_retry_back(to_deliver, close_after_back, now_ms);
        }
        else
        {
            opening_enter_obs_scan(now_ms);
        }
        return;
    }
    (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
    opening_publish_finish(OPENING_RES_FAILED, now_ms);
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
        opening_publish_finish(OPENING_RES_ABORTED, now_ms);
        return;
    }
    if (ap.result == APPROACH_P0_RES_OK)
    {
        if (!capture_p1_start(VISION_MASK_GREEN_ONLY, true, now_ms))
        {
            opening_publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
            return;
        }
        taskENTER_CRITICAL();
        opening_ctx.status.state = OPENING_CAPTURE;
        opening_ctx.status.state_enter_ms = now_ms;
        taskEXIT_CRITICAL();
        return;
    }
    retry_or_fail_first_trip(false, false, false, now_ms);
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
        opening_publish_finish(OPENING_RES_ABORTED, now_ms);
        return;
    }
    const bool strict_single_green =
        cp.result == CAPTURE_P1_RES_OK &&
        cp.load.type == CAPTURE_LOAD_SUPPLY &&
        cp.load.green_count == 1U &&
        cp.load.black_count == 0U &&
        cp.load.orange_count == 0U &&
        cp.load.blue_count == 0U;
    if (strict_single_green)
    {
        if (!mission_deliver_start(DELIVER_PROFILE_SUPPLY, opening_ctx.status.team_is_red, true,
                                   false, true, now_ms))
        {
            opening_publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
            return;
        }
        taskENTER_CRITICAL();
        opening_ctx.status.state = OPENING_DELIVER;
        opening_ctx.status.state_enter_ms = now_ms;
        taskEXIT_CRITICAL();
        return;
    }
    /* 若 capture_p1 未走完倒车拒收（如 PRE_SCAN/FINAL_DRIVE 遇蓝块时夹爪仍张开），先保持开爪倒车脱离，
     * 停稳后再闭爪进入扫描，严禁就地闭爪夹到蓝块或张爪原地旋转扫飞物块。 */
    servo_status_t servo;
    servo_get_status(&servo);
    const bool still_open = (servo.gripper_state == SERVO_GRIPPER_OPEN);
    retry_or_fail_first_trip(still_open, false, still_open, now_ms);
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
        opening_publish_finish(OPENING_RES_ABORTED, now_ms);
        return;
    }
    if (dl.result == DELIVER_RES_OK && dl.first_trip_unlocked)
    {
        taskENTER_CRITICAL();
        opening_ctx.status.unlocked = true;
        taskEXIT_CRITICAL();
        opening_publish_finish(OPENING_RES_UNLOCKED, now_ms);
        return;
    }
    /* 若投递失败在开爪释放之前（仍闭爪持有合法单绿块），保持闭爪先倒车脱离再重进投递，绝不原地丢块。 */
    servo_status_t servo;
    servo_get_status(&servo);
    const bool still_holding =
        (servo.gripper_state == SERVO_GRIPPER_CLOSED) &&
        (dl.result == DELIVER_RES_BASE_TIMEOUT || dl.result == DELIVER_RES_DIVIDER_LOST ||
         dl.result == DELIVER_RES_BLUE_HAZARD || dl.result == DELIVER_RES_OPP_BASE);
    if (still_holding)
    {
        retry_or_fail_first_trip(true, true, false, now_ms);
        return;
    }
    retry_or_fail_first_trip(false, false, true, now_ms);
}

static void step_retry_back(uint32_t now_ms)
{
    if (!opening_ctx.retry_back_started)
    {
        if (!opening_require_wheels_released(now_ms))
        {
            return;
        }
        if (!chassis_start_straight(-MISSION_V_REVERSE_MM_S, OPENING_RETRY_DRIVE_TIMEOUT_MS,
                                    OPENING_RETRY_BACK_MM))
        {
            opening_publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
            return;
        }
        opening_ctx.retry_back_started = true;
        opening_ctx.wheel_wait.waiting = false;
        return;
    }

    chassis_get_status(&opening_work.chassis);
    if (opening_work.chassis.mode != CHASSIS_IDLE)
    {
        return;
    }
    if (opening_work.chassis.stop_reason == 4U || opening_work.chassis.stop_reason == 0U)
    {
        opening_publish_finish(OPENING_RES_ABORTED, now_ms);
        return;
    }
    /* 倒车退避超时（如轮子卡滞 stop_reason=2）或未达到安全脱离里程时严禁闭爪进扫描，立即报故障中止。 */
    if (opening_work.chassis.stop_reason != 1U ||
        fabsf(opening_work.chassis.distance_mm) < OPENING_RETRY_BACK_MM * 0.7f)
    {
        opening_publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
        return;
    }
    if (!opening_require_wheels_released(now_ms))
    {
        return;
    }
    if (opening_ctx.retry_need_close_after_back)
    {
        (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
        opening_ctx.retry_need_close_after_back = false;
    }
    if (opening_ctx.retry_back_to_deliver)
    {
        if (!mission_deliver_start(DELIVER_PROFILE_SUPPLY, opening_ctx.status.team_is_red, true,
                                   false, true, now_ms))
        {
            opening_publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
            return;
        }
        taskENTER_CRITICAL();
        opening_ctx.status.state = OPENING_DELIVER;
        opening_ctx.status.state_enter_ms = now_ms;
        taskEXIT_CRITICAL();
        return;
    }
    opening_enter_obs_scan(now_ms);
}

void mission_opening_init(void)
{
    taskENTER_CRITICAL();
    memset(&opening_ctx, 0, sizeof(opening_ctx));
    opening_ctx.cfg = default_config();
    taskEXIT_CRITICAL();
}

bool mission_opening_set_config(const mission_opening_config_t *cfg)
{
    if (!config_valid(cfg))
    {
        return false;
    }
    taskENTER_CRITICAL();
    opening_ctx.cfg = *cfg;
    taskEXIT_CRITICAL();
    return true;
}

void mission_opening_get_config(mission_opening_config_t *out)
{
    if (out == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *out = opening_ctx.cfg;
    taskEXIT_CRITICAL();
}

static bool start_internal(bool team_is_red, robot_start_corner_t corner, bool skip_bumps,
                           bool preserve_anchor, uint32_t now_ms)
{
    if ((unsigned)corner > (unsigned)ROBOT_CORNER_S4)
    {
        return false;
    }
    if (mission_owner_current() != MISSION_OWNER_NONE)
    {
        return false;
    }
    /* 使用局部快照避免跨任务踩踏 robot_task 专用静态缓存，并校验底盘空闲防劫持手动运动。 */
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

    mission_opening_config_t run_cfg;
    taskENTER_CRITICAL();
    if (opening_ctx.status.state != OPENING_IDLE)
    {
        taskEXIT_CRITICAL();
        return false;
    }
    run_cfg = opening_ctx.cfg;
    memset(&opening_ctx, 0, sizeof(opening_ctx));
    opening_ctx.cfg = run_cfg;
    opening_ctx.starting = true;
    opening_ctx.status.state = skip_bumps ? OPENING_WAIT_OBS_STOP : OPENING_DEPART_BUMPS;
    opening_ctx.status.team_is_red = team_is_red;
    opening_ctx.status.corner = corner;
    opening_ctx.status.skip_bumps = skip_bumps;
    opening_ctx.status.state_enter_ms = now_ms;
    opening_ctx.start_ms = now_ms;
    taskEXIT_CRITICAL();

    if (!skip_bumps)
    {
        const uint32_t drive_timeout_ms =
            calc_opening_drive_timeout_ms(run_cfg.v_bump_mm_s, run_cfg.obs_dist_mm);
        if (!chassis_start_straight(run_cfg.v_bump_mm_s, drive_timeout_ms, run_cfg.obs_dist_mm))
        {
            taskENTER_CRITICAL();
            opening_ctx.starting = false;
            taskEXIT_CRITICAL();
            opening_publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
            return false;
        }
    }

    if (!preserve_anchor)
    {
        /* 发车确认生效瞬间锁存标准地图 S1~S4 先验锚点（严禁上电锁存）；AUTO 模式清旧锚走冷启动视觉建锚。 */
        float offset_deg = 0.0f;
        const robot_mode_t mode = team_is_red ? ROBOT_MODE_RED : ROBOT_MODE_BLUE;
        if (mode_ui_corner_anchor_offset_deg(mode, corner, &offset_deg))
        {
            const float anchor_rad = mission_wrap_pi(heading.yaw_rad + offset_deg * MISSION_DEG_TO_RAD);
            motion_history_set_base_yaw_anchor(anchor_rad, now_ms);
            taskENTER_CRITICAL();
            opening_ctx.status.anchor_locked_at_launch = true;
            opening_ctx.status.launch_anchor_deg = anchor_rad * MISSION_RAD_TO_DEG;
            taskEXIT_CRITICAL();
        }
        else
        {
            motion_history_clear_base_yaw_anchor();
        }
    }

    /* 并行切 P0 搜寻位并全程保持闭爪（仅在 M3 P1 抓取和 M4 基地释放时张爪）。 */
    (void)servo_set_gimbal(SERVO_GIMBAL_SEARCH);
    (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);

    taskENTER_CRITICAL();
    opening_ctx.starting = false;
    const bool aborted_during_start = opening_ctx.abort_requested;
    taskEXIT_CRITICAL();
    if (aborted_during_start)
    {
        chassis_brake_stop();
    }
    return true;
}

bool mission_opening_start(bool team_is_red, robot_start_corner_t corner, bool skip_bumps,
                           uint32_t now_ms)
{
    return start_internal(team_is_red, corner, skip_bumps, false, now_ms);
}

bool mission_opening_start_preserve_anchor(bool team_is_red, robot_start_corner_t corner,
                                           uint32_t now_ms)
{
    return start_internal(team_is_red, corner, true, true, now_ms);
}

void mission_opening_abort(void)
{
    bool need_brake = false;
    taskENTER_CRITICAL();
    if (opening_ctx.status.state != OPENING_IDLE)
    {
        opening_ctx.abort_requested = true;
        need_brake = (opening_ctx.status.state == OPENING_DEPART_BUMPS ||
                      opening_ctx.status.state == OPENING_TO_CENTER ||
                      opening_ctx.status.state == OPENING_WAIT_OBS_STOP ||
                      opening_ctx.status.state == OPENING_OBS_SCAN ||
                      opening_ctx.status.state == OPENING_SCAN_ALIGN ||
                      opening_ctx.status.state == OPENING_RETRY_BACK);
    }
    taskEXIT_CRITICAL();

    approach_p0_abort();
    capture_p1_abort();
    mission_deliver_abort();
    if (need_brake)
    {
        chassis_brake_stop();
    }
}

void mission_opening_step(uint32_t now_ms)
{
    taskENTER_CRITICAL();
    const mission_opening_state_t st = opening_ctx.status.state;
    const bool starting = opening_ctx.starting;
    const bool abort_req = opening_ctx.abort_requested;
    if (st != OPENING_IDLE)
    {
        opening_ctx.status.elapsed_ms = now_ms - opening_ctx.start_ms;
    }
    taskEXIT_CRITICAL();

    if (st == OPENING_IDLE || starting)
    {
        return;
    }

    if (abort_req)
    {
        chassis_get_status(&opening_work.chassis);
        if (opening_work.chassis.mode != CHASSIS_IDLE)
        {
            chassis_brake_stop();
        }
        if (mission_owner_current() != MISSION_OWNER_NONE)
        {
            return;
        }
        if (mission_wait_wheels_released(&opening_ctx.wheel_wait, now_ms,
                                         MISSION_DELIVER_WAIT_STOP_TIMEOUT_MS,
                                         &opening_work.chassis,
                                         &opening_work.wheel) != MISSION_WHEEL_WAITING)
        {
            opening_publish_finish(OPENING_RES_ABORTED, now_ms);
        }
        return;
    }

    switch (st)
    {
    case OPENING_DEPART_BUMPS:
        opening_step_depart_bumps(now_ms);
        break;
    case OPENING_TO_CENTER:
        opening_step_to_center(now_ms);
        break;
    case OPENING_WAIT_OBS_STOP:
        opening_step_wait_obs_stop(now_ms);
        break;
    case OPENING_OBS_CONFIRM:
        opening_step_obs_confirm(now_ms);
        break;
    case OPENING_OBS_SCAN:
        opening_step_obs_scan(now_ms);
        break;
    case OPENING_SCAN_ALIGN:
        opening_step_scan_align(now_ms);
        break;
    case OPENING_APPROACH:
        step_approach(now_ms);
        break;
    case OPENING_CAPTURE:
        step_capture(now_ms);
        break;
    case OPENING_DELIVER:
        step_deliver(now_ms);
        break;
    case OPENING_RETRY_BACK:
        step_retry_back(now_ms);
        break;
    case OPENING_IDLE:
    default:
        break;
    }
}

bool mission_opening_is_active(void)
{
    taskENTER_CRITICAL();
    const bool active = (opening_ctx.status.state != OPENING_IDLE);
    taskEXIT_CRITICAL();
    return active;
}

void mission_opening_get_status(mission_opening_status_t *out)
{
    if (out == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *out = opening_ctx.status;
    taskEXIT_CRITICAL();
}

const char *mission_opening_state_name(mission_opening_state_t state)
{
    switch (state)
    {
    case OPENING_DEPART_BUMPS:
        return "DEPART_BUMPS";
    case OPENING_TO_CENTER:
        return "TO_CENTER";
    case OPENING_WAIT_OBS_STOP:
        return "WAIT_OBS";
    case OPENING_OBS_CONFIRM:
        return "OBS_CONFIRM";
    case OPENING_OBS_SCAN:
        return "OBS_SCAN";
    case OPENING_SCAN_ALIGN:
        return "SCAN_ALIGN";
    case OPENING_APPROACH:
        return "APPROACH";
    case OPENING_CAPTURE:
        return "CAPTURE";
    case OPENING_DELIVER:
        return "DELIVER";
    case OPENING_RETRY_BACK:
        return "RETRY_BACK";
    case OPENING_IDLE:
    default:
        return "IDLE";
    }
}

const char *mission_opening_result_name(mission_opening_result_t result)
{
    switch (result)
    {
    case OPENING_RES_UNLOCKED:
        return "UNLOCKED";
    case OPENING_RES_ABORTED:
        return "ABORTED";
    case OPENING_RES_NO_GREEN:
        return "NO_GREEN";
    case OPENING_RES_FAILED:
        return "FAILED";
    case OPENING_RES_CHASSIS_ERR:
        return "CHASSIS_ERR";
    case OPENING_RES_NONE:
    default:
        return "NONE";
    }
}
