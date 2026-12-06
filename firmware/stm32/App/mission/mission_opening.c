#include "mission_opening.h"

#include "bsp/servo.h"
#include "config/chassis_config.h"
#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "config/vision_config.h"
#include "mission/approach_p0.h"
#include "mission/capture_p1.h"
#include "mission/mission_deliver.h"
#include "mission/mission_select.h"
#include "perception/vision_geo.h"
#include "perception/vision_obs.h"
#include "runtime/chassis.h"
#include "runtime/heading.h"
#include "runtime/motion_history.h"
#include "runtime/wheel_io.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define OPENING_PI 3.14159265358979323846f
#define OPENING_RAD_TO_DEG (180.0f / OPENING_PI)
#define OPENING_DEG_TO_RAD (OPENING_PI / 180.0f)
#define OPENING_VW_CMD_MS 500U
#define OPENING_VW_REFRESH_MS 100U
#define OPENING_CONFIRM_TIMEOUT_MS 1200U
#define OPENING_CONFIRM_MAX_MISSES 4U
#define OPENING_CLOSE_TIMEOUT_MS 1000U
#define OPENING_RETRY_BACK_MM 180.0f
#define OPENING_RETRY_DRIVE_TIMEOUT_MS 2500U
#define OPENING_MAX_SCAN_CYCLES 4U

typedef struct
{
    mission_opening_config_t cfg;
    mission_opening_status_t status;
    uint32_t start_ms;
    uint32_t bump_clear_ms;
    uint16_t last_session_id;
    uint16_t last_seq;
    bool has_last_frame;
    bool waiting_stop;
    uint32_t stop_wait_ms;
    uint32_t last_vw_ms;
    bool starting;
    bool abort_requested;

    uint8_t confirm_hits;
    uint8_t confirm_misses;
    bool confirm_after_align;
    bool scan_spinning;
    uint32_t scan_spin_start_ms;
    uint8_t scan_align_cycles;
    uint8_t scan_hits;
    float align_bearing_deg;
    bool align_has_abs_yaw;
    float align_target_yaw_rad;
    bool align_turn_started;

    bool retry_back_started;
    bool retry_back_to_deliver;
    bool retry_need_close_after_back;
} mission_opening_ctx_t;

static mission_opening_ctx_t ctx;

/* 仅由 robot_task 单线程读写，静态复用以避免栈帧膨胀。 */
static vision_snapshot_t work_snap;
static vision_base_nav_t work_nav;
static mission_select_result_t work_sel;
static chassis_status_t work_chassis;
static heading_status_t work_heading;
static wheel_io_status_t work_wheel;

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

static float wrap_deg_180(float deg)
{
    while (deg > 180.0f) { deg -= 360.0f; }
    while (deg < -180.0f) { deg += 360.0f; }
    return deg;
}

static float wrap_pi(float rad)
{
    while (rad > OPENING_PI)
    {
        rad -= 2.0f * OPENING_PI;
    }
    while (rad < -OPENING_PI)
    {
        rad += 2.0f * OPENING_PI;
    }
    return rad;
}

static bool is_settled_at(uint32_t changed_ms, uint32_t wait_ms, uint32_t query_ms, uint32_t now_ms)
{
    if ((uint32_t)(now_ms - changed_ms) >= 60000U)
    {
        return true;
    }
    const int32_t dt = (int32_t)(query_ms - changed_ms);
    return dt >= (int32_t)wait_ms;
}

typedef enum
{
    WHEEL_REL_WAITING = 0U,
    WHEEL_REL_READY,
    WHEEL_REL_TIMEOUT
} wheel_release_state_t;

static wheel_release_state_t wait_wheels_released(uint32_t now_ms)
{
    chassis_get_status(&work_chassis);
    if (work_chassis.mode != CHASSIS_IDLE)
    {
        return WHEEL_REL_WAITING;
    }
    wheel_io_get_status(&work_wheel);
    if (wheel_io_is_stopped() && work_wheel.stopped && !work_wheel.stop_pending &&
        !work_wheel.session_claimed && work_wheel.motor.phase_left == MOTOR_OFF &&
        work_wheel.motor.phase_right == MOTOR_OFF)
    {
        ctx.waiting_stop = false;
        return WHEEL_REL_READY;
    }
    if (!ctx.waiting_stop)
    {
        ctx.waiting_stop = true;
        ctx.stop_wait_ms = now_ms;
        return WHEEL_REL_WAITING;
    }
    if ((uint32_t)(now_ms - ctx.stop_wait_ms) >= MISSION_DELIVER_WAIT_STOP_TIMEOUT_MS)
    {
        ctx.waiting_stop = false;
        chassis_stop();
        return WHEEL_REL_TIMEOUT;
    }
    return WHEEL_REL_WAITING;
}

static void sync_last_frame(uint32_t now_ms)
{
    vision_obs_get_snapshot(now_ms, &work_snap);
    if (work_snap.link_state == VISION_LINK_OK_TARGETS ||
        work_snap.link_state == VISION_LINK_OK_EMPTY)
    {
        ctx.has_last_frame = true;
        ctx.last_session_id = work_snap.session_id;
        ctx.last_seq = work_snap.seq;
    }
}

static bool poll_settled_p0_frame(uint32_t now_ms, const servo_status_t *servo,
                                  uint32_t grip_wait_ms, bool allow_empty,
                                  uint32_t *out_capture_ms)
{
    if (servo == NULL || servo->gimbal_pose != SERVO_GIMBAL_SEARCH)
    {
        return false;
    }
    vision_obs_get_snapshot(now_ms, &work_snap);
    if (!work_snap.fresh)
    {
        return false;
    }
    if (work_snap.link_state != VISION_LINK_OK_TARGETS &&
        !(allow_empty && work_snap.link_state == VISION_LINK_OK_EMPTY))
    {
        return false;
    }
    const uint32_t capture_ms = motion_history_estimate_capture_ms(now_ms, &work_snap);
    if (!is_settled_at(servo->gimbal_changed_ms, VISION_GIMBAL_SETTLE_MS, capture_ms, now_ms) ||
        !is_settled_at(servo->gripper_changed_ms, grip_wait_ms, capture_ms, now_ms))
    {
        return false;
    }
    if (ctx.has_last_frame && work_snap.session_id == ctx.last_session_id &&
        work_snap.seq == ctx.last_seq)
    {
        return false;
    }
    ctx.has_last_frame = true;
    ctx.last_session_id = work_snap.session_id;
    ctx.last_seq = work_snap.seq;
    if (out_capture_ms != NULL)
    {
        *out_capture_ms = capture_ms;
    }
    return true;
}

static bool has_opp_base_hazard(const vision_base_nav_t *nav)
{
    if (nav == NULL || !nav->opp_base_seen)
    {
        return false;
    }
    return nav->opp_base_bottom_clipped ||
           (nav->opp_base_dist_valid &&
            nav->opp_base_bottom_x_mm < MISSION_APPROACH_OPP_BASE_MIN_X_MM);
}

static void publish_finish(mission_opening_result_t res, uint32_t now_ms)
{
    taskENTER_CRITICAL();
    ctx.status.state = OPENING_IDLE;
    ctx.status.result = res;
    ctx.status.elapsed_ms = now_ms - ctx.start_ms;
    ctx.abort_requested = false;
    taskEXIT_CRITICAL();
}

static bool require_wheels_released(uint32_t now_ms)
{
    const wheel_release_state_t rel = wait_wheels_released(now_ms);
    if (rel == WHEEL_REL_READY)
    {
        return true;
    }
    if (rel == WHEEL_REL_TIMEOUT)
    {
        publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
    }
    return false;
}

static void enter_obs_confirm(bool after_align, uint32_t now_ms)
{
    /* 全程保持闭爪搜寻与对准（仅在 M3 P1 抓块和 M4 基地释放时张爪），防物块卡入爪臂近车身间隙。 */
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
    sync_last_frame(now_ms);
    ctx.confirm_hits = 0U;
    ctx.confirm_misses = 0U;
    ctx.confirm_after_align = after_align;

    taskENTER_CRITICAL();
    ctx.status.state = OPENING_OBS_CONFIRM;
    ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

static void enter_obs_scan(uint32_t now_ms)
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
    sync_last_frame(now_ms);
    ctx.scan_hits = 0U;
    ctx.scan_spinning = false;
    ctx.scan_spin_start_ms = now_ms;
    ctx.waiting_stop = false;

    /* 先在 step_obs_scan 中等底盘彻底释放且 P0 + 闭爪稳态后再启动 35°/s 扫描，消除切档盲区与 CHASSIS_ERR。 */
    taskENTER_CRITICAL();
    ctx.status.state = OPENING_OBS_SCAN;
    ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

static void enter_scan_align(float bearing_deg, bool has_abs_yaw, float target_yaw_rad,
                             uint32_t now_ms)
{
    ctx.align_bearing_deg = bearing_deg;
    ctx.align_has_abs_yaw = has_abs_yaw;
    ctx.align_target_yaw_rad = target_yaw_rad;
    ctx.align_turn_started = false;
    ctx.waiting_stop = false;
    taskENTER_CRITICAL();
    ctx.status.state = OPENING_SCAN_ALIGN;
    ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

static void start_approach_first(uint32_t now_ms)
{
    /* 首趟严格模式：交接给 approach_p0 后锁点期仍复用 mission_select_first_trip_green() 过滤。 */
    if (!approach_p0_start_first_trip(MISSION_V_APPROACH_MM_S, ctx.status.team_is_red, now_ms))
    {
        publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
        return;
    }
    taskENTER_CRITICAL();
    ctx.status.state = OPENING_APPROACH;
    ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

static void enter_retry_back(bool to_deliver, bool close_after_back, uint32_t now_ms)
{
    ctx.retry_back_started = false;
    ctx.retry_back_to_deliver = to_deliver;
    ctx.retry_need_close_after_back = close_after_back;
    ctx.waiting_stop = false;
    ctx.scan_align_cycles = 0U;
    taskENTER_CRITICAL();
    ctx.status.state = OPENING_RETRY_BACK;
    ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

static void retry_or_fail_first_trip(bool need_backup, bool to_deliver, bool close_after_back,
                                     uint32_t now_ms)
{
    if (ctx.status.retries < MISSION_FIRST_MAX_RETRIES)
    {
        taskENTER_CRITICAL();
        ctx.status.retries++;
        taskEXIT_CRITICAL();
        ctx.scan_align_cycles = 0U;
        if (need_backup)
        {
            enter_retry_back(to_deliver, close_after_back, now_ms);
        }
        else
        {
            enter_obs_scan(now_ms);
        }
        return;
    }
    (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
    publish_finish(OPENING_RES_FAILED, now_ms);
}

static void step_depart_bumps(uint32_t now_ms)
{
    chassis_get_status(&work_chassis);
    const float moved = fabsf(work_chassis.distance_mm);
    ctx.status.obs_stop_dist_mm = moved;

    if (work_chassis.mode == CHASSIS_IDLE)
    {
        if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
        {
            publish_finish(OPENING_RES_ABORTED, now_ms);
            return;
        }
        if (work_chassis.stop_reason != 1U)
        {
            publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
            return;
        }
        taskENTER_CRITICAL();
        ctx.status.state = OPENING_WAIT_OBS_STOP;
        ctx.status.state_enter_ms = now_ms;
        taskEXIT_CRITICAL();
        return;
    }

    /* 越过减速带距离门槛后，锁存 bump_clear_ms 并无缝切入 TO_CENTER 启用前向早停哨兵。 */
    if (moved >= ctx.cfg.bump_clear_mm)
    {
        ctx.bump_clear_ms = now_ms;
        sync_last_frame(now_ms);
        taskENTER_CRITICAL();
        ctx.status.state = OPENING_TO_CENTER;
        ctx.status.state_enter_ms = now_ms;
        taskEXIT_CRITICAL();
    }
}

static void step_to_center(uint32_t now_ms)
{
    chassis_get_status(&work_chassis);
    ctx.status.obs_stop_dist_mm = fabsf(work_chassis.distance_mm);

    if (work_chassis.mode == CHASSIS_IDLE)
    {
        if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
        {
            publish_finish(OPENING_RES_ABORTED, now_ms);
            return;
        }
        if (work_chassis.stop_reason != 1U)
        {
            publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
            return;
        }
        taskENTER_CRITICAL();
        ctx.status.state = OPENING_WAIT_OBS_STOP;
        ctx.status.state_enter_ms = now_ms;
        taskEXIT_CRITICAL();
        return;
    }

    /* 视觉断流、设备故障或持续收到过期帧时绝不以 600 mm/s 盲冲中心，立即主动电制动停车。 */
    vision_obs_get_snapshot(now_ms, &work_snap);
    if (vision_obs_is_stale_or_fault(&work_snap, VISION_FRAME_TIMEOUT_MS))
    {
        chassis_brake_stop();
        taskENTER_CRITICAL();
        ctx.status.obs_early_stopped = true;
        ctx.status.state = OPENING_WAIT_OBS_STOP;
        ctx.status.state_enter_ms = now_ms;
        taskEXIT_CRITICAL();
        return;
    }

    servo_status_t servo;
    servo_get_status(&servo);
    uint32_t capture_ms = 0U;
    if (!poll_settled_p0_frame(now_ms, &servo, 0U, true, &capture_ms))
    {
        return;
    }
    /* 剔除曝光时刻仍在减速带上的旧帧，避免过带俯仰瞬态引起误早停。 */
    if ((int32_t)(capture_ms - ctx.bump_clear_ms) < 0)
    {
        return;
    }

    /* 哨兵 1：防误冲进对方安全区禁区（叠加 600 mm/s 运动延迟补偿）。 */
    vision_geo_eval_base_nav(&work_snap, &servo, now_ms, ctx.status.team_is_red,
                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &work_nav);
    bool opp_hazard = has_opp_base_hazard(&work_nav);
    float opp_x_now = work_nav.opp_base_bottom_x_mm;
    if (!opp_hazard && work_nav.opp_base_seen && work_nav.opp_base_dist_valid)
    {
        float opp_y_now = 0.0f;
        (void)motion_history_compensate_point(capture_ms, now_ms, work_nav.opp_base_bottom_x_mm,
                                              0.0f, &opp_x_now, &opp_y_now);
        if (opp_x_now < MISSION_APPROACH_OPP_BASE_MIN_X_MM)
        {
            opp_hazard = true;
        }
    }
    if (opp_hazard)
    {
        chassis_brake_stop();
        taskENTER_CRITICAL();
        ctx.status.obs_early_stopped = true;
        ctx.status.obs_trigger_x_mm = opp_x_now;
        ctx.status.state = OPENING_WAIT_OBS_STOP;
        ctx.status.state_enter_ms = now_ms;
        taskEXIT_CRITICAL();
        return;
    }

    /* 哨兵 2：前方走廊发现中心方阵或散落物块进入早停距（含运动延迟补偿），立刻电制动停稳转入观察点。 */
    float nearest_x = 0.0f;
    if (mission_select_has_forward_cluster(&work_snap, &servo, now_ms,
                                           VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
                                           ctx.cfg.obs_stop_x_mm + 120.0f,
                                           ctx.cfg.obs_corridor_y_mm, &nearest_x))
    {
        float near_x_now = nearest_x;
        float near_y_now = 0.0f;
        (void)motion_history_compensate_point(capture_ms, now_ms, nearest_x, 0.0f,
                                              &near_x_now, &near_y_now);
        if (near_x_now <= ctx.cfg.obs_stop_x_mm)
        {
            chassis_brake_stop();
            taskENTER_CRITICAL();
            ctx.status.obs_early_stopped = true;
            ctx.status.obs_trigger_x_mm = near_x_now;
            ctx.status.state = OPENING_WAIT_OBS_STOP;
            ctx.status.state_enter_ms = now_ms;
            taskEXIT_CRITICAL();
        }
    }
}

static void step_wait_obs_stop(uint32_t now_ms)
{
    if (!require_wheels_released(now_ms))
    {
        return;
    }
    /* M7 侧向破簇插槽预留在此处：M5/M6 默认保持闭爪直接进入中心观察点严格首趟选块。 */
    enter_obs_confirm(false, now_ms);
}

static void step_obs_confirm(uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);
    if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >=
        (OPENING_CONFIRM_TIMEOUT_MS + OPENING_CLOSE_TIMEOUT_MS))
    {
        if (ctx.confirm_after_align && ctx.scan_align_cycles >= OPENING_MAX_SCAN_CYCLES)
        {
            publish_finish(OPENING_RES_NO_GREEN, now_ms);
            return;
        }
        enter_obs_scan(now_ms);
        return;
    }

    if (!poll_settled_p0_frame(now_ms, &servo, MISSION_GRIPPER_CLOSE_MS, true, NULL))
    {
        return;
    }

    if (mission_select_first_trip_green(&work_snap, &servo, now_ms, ctx.status.team_is_red,
                                        VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &work_sel))
    {
        ctx.confirm_hits++;
        ctx.confirm_misses = 0U;
        if (ctx.confirm_hits >= MISSION_FIRST_CONFIRM_FRAMES)
        {
            /* 若选中的孤立绿块明显偏离中轴，先原地转正再交给首趟严格版 approach_p0。 */
            if (!ctx.confirm_after_align &&
                fabsf(work_sel.geo.bearing_deg) > MISSION_FIRST_ALIGN_DEADBAND_DEG)
            {
                heading_get_status(&work_heading);
                const bool has_abs = work_heading.valid;
                const float abs_yaw =
                    has_abs ? (work_heading.yaw_rad + work_sel.geo.bearing_deg * OPENING_DEG_TO_RAD)
                            : 0.0f;
                enter_scan_align(work_sel.geo.bearing_deg, has_abs, abs_yaw, now_ms);
            }
            else
            {
                start_approach_first(now_ms);
            }
        }
        return;
    }

    ctx.confirm_hits = 0U;
    ctx.confirm_misses++;
    if (ctx.confirm_misses >= OPENING_CONFIRM_MAX_MISSES)
    {
        if (ctx.confirm_after_align && ctx.scan_align_cycles >= OPENING_MAX_SCAN_CYCLES)
        {
            publish_finish(OPENING_RES_NO_GREEN, now_ms);
            return;
        }
        enter_obs_scan(now_ms);
    }
}

static void step_obs_scan(uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);

    if (!ctx.scan_spinning)
    {
        if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >= OPENING_CLOSE_TIMEOUT_MS + 1000U)
        {
            publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
            return;
        }
        if (!require_wheels_released(now_ms))
        {
            return;
        }
        if (servo.gimbal_pose != SERVO_GIMBAL_SEARCH ||
            !is_settled_at(servo.gimbal_changed_ms, VISION_GIMBAL_SETTLE_MS, now_ms, now_ms) ||
            servo.gripper_state != SERVO_GRIPPER_CLOSED ||
            !is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_CLOSE_MS, now_ms, now_ms))
        {
            return;
        }
        if (!chassis_start_vw(0.0f, MISSION_FIRST_SCAN_OMEGA_DPS, OPENING_VW_CMD_MS))
        {
            publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
            return;
        }
        ctx.scan_spinning = true;
        ctx.scan_spin_start_ms = now_ms;
        ctx.last_vw_ms = now_ms;
        sync_last_frame(now_ms);
        return;
    }

    if ((uint32_t)(now_ms - ctx.scan_spin_start_ms) >= MISSION_FIRST_SCAN_TIMEOUT_MS)
    {
        chassis_brake_stop();
        publish_finish(OPENING_RES_NO_GREEN, now_ms);
        return;
    }

    chassis_get_status(&work_chassis);
    if (work_chassis.mode == CHASSIS_IDLE &&
        (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U) &&
        (uint32_t)(now_ms - ctx.scan_spin_start_ms) > 50U)
    {
        publish_finish(OPENING_RES_ABORTED, now_ms);
        return;
    }

    if ((uint32_t)(now_ms - ctx.last_vw_ms) >= OPENING_VW_REFRESH_MS)
    {
        if (!chassis_start_vw(0.0f, MISSION_FIRST_SCAN_OMEGA_DPS, OPENING_VW_CMD_MS))
        {
            chassis_brake_stop();
            publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
            return;
        }
        ctx.last_vw_ms = now_ms;
    }

    uint32_t capture_ms = 0U;
    if (!poll_settled_p0_frame(now_ms, &servo, MISSION_GRIPPER_CLOSE_MS, true, &capture_ms))
    {
        return;
    }

    if (mission_select_first_trip_green(&work_snap, &servo, now_ms, ctx.status.team_is_red,
                                        VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &work_sel))
    {
        ctx.scan_hits++;
        if (ctx.scan_hits >= MISSION_FIRST_CONFIRM_FRAMES)
        {
            float bearing_now = work_sel.geo.bearing_deg;
            (void)motion_history_compensate_bearing(capture_ms, now_ms, work_sel.geo.bearing_deg,
                                                    &bearing_now);
            heading_get_status(&work_heading);
            const bool has_abs = work_heading.valid;
            const float abs_yaw =
                has_abs ? (work_heading.yaw_rad + bearing_now * OPENING_DEG_TO_RAD) : 0.0f;
            ctx.scan_align_cycles++;
            chassis_brake_stop();
            enter_scan_align(bearing_now, has_abs, abs_yaw, now_ms);
        }
    }
    else
    {
        ctx.scan_hits = 0U;
    }
}

static void step_scan_align(uint32_t now_ms)
{
    if (!ctx.align_turn_started)
    {
        if (!require_wheels_released(now_ms))
        {
            return;
        }
        float turn_deg = ctx.align_bearing_deg;
        if (ctx.align_has_abs_yaw)
        {
            heading_get_status(&work_heading);
            if (work_heading.valid)
            {
                turn_deg = wrap_deg_180(
                    (ctx.align_target_yaw_rad - work_heading.yaw_rad) * OPENING_RAD_TO_DEG);
            }
        }
        if (fabsf(turn_deg) <= MISSION_FIRST_ALIGN_DEADBAND_DEG)
        {
            enter_obs_confirm(true, now_ms);
            return;
        }
        if (!chassis_start_turn(turn_deg))
        {
            publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
            return;
        }
        ctx.align_turn_started = true;
        return;
    }

    chassis_get_status(&work_chassis);
    if (work_chassis.mode != CHASSIS_IDLE)
    {
        return;
    }
    if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
    {
        publish_finish(OPENING_RES_ABORTED, now_ms);
        return;
    }
    if (work_chassis.stop_reason != 1U)
    {
        publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
        return;
    }
    if (!require_wheels_released(now_ms))
    {
        return;
    }
    enter_obs_confirm(true, now_ms);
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
        publish_finish(OPENING_RES_ABORTED, now_ms);
        return;
    }
    if (ap.result == APPROACH_P0_RES_OK)
    {
        if (!capture_p1_start(VISION_MASK_GREEN_ONLY, true, now_ms))
        {
            publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
            return;
        }
        taskENTER_CRITICAL();
        ctx.status.state = OPENING_CAPTURE;
        ctx.status.state_enter_ms = now_ms;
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
        publish_finish(OPENING_RES_ABORTED, now_ms);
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
        if (!mission_deliver_start(DELIVER_PROFILE_SUPPLY, ctx.status.team_is_red, true, false,
                                   true, now_ms))
        {
            publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
            return;
        }
        taskENTER_CRITICAL();
        ctx.status.state = OPENING_DELIVER;
        ctx.status.state_enter_ms = now_ms;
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
        publish_finish(OPENING_RES_ABORTED, now_ms);
        return;
    }
    if (dl.result == DELIVER_RES_OK && dl.first_trip_unlocked)
    {
        taskENTER_CRITICAL();
        ctx.status.unlocked = true;
        taskEXIT_CRITICAL();
        publish_finish(OPENING_RES_UNLOCKED, now_ms);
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
    if (!ctx.retry_back_started)
    {
        if (!require_wheels_released(now_ms))
        {
            return;
        }
        if (!chassis_start_straight(-MISSION_V_REVERSE_MM_S, OPENING_RETRY_DRIVE_TIMEOUT_MS,
                                    OPENING_RETRY_BACK_MM))
        {
            publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
            return;
        }
        ctx.retry_back_started = true;
        ctx.waiting_stop = false;
        return;
    }

    chassis_get_status(&work_chassis);
    if (work_chassis.mode != CHASSIS_IDLE)
    {
        return;
    }
    if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
    {
        publish_finish(OPENING_RES_ABORTED, now_ms);
        return;
    }
    /* 倒车退避超时（如轮子卡滞 stop_reason=2）或未达到安全脱离里程时严禁闭爪进扫描，立即报故障中止。 */
    if (work_chassis.stop_reason != 1U ||
        fabsf(work_chassis.distance_mm) < OPENING_RETRY_BACK_MM * 0.7f)
    {
        publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
        return;
    }
    if (!require_wheels_released(now_ms))
    {
        return;
    }
    if (ctx.retry_need_close_after_back)
    {
        (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
        ctx.retry_need_close_after_back = false;
    }
    if (ctx.retry_back_to_deliver)
    {
        if (!mission_deliver_start(DELIVER_PROFILE_SUPPLY, ctx.status.team_is_red, true, false,
                                   true, now_ms))
        {
            publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
            return;
        }
        taskENTER_CRITICAL();
        ctx.status.state = OPENING_DELIVER;
        ctx.status.state_enter_ms = now_ms;
        taskEXIT_CRITICAL();
        return;
    }
    enter_obs_scan(now_ms);
}

void mission_opening_init(void)
{
    taskENTER_CRITICAL();
    memset(&ctx, 0, sizeof(ctx));
    ctx.cfg = default_config();
    taskEXIT_CRITICAL();
}

bool mission_opening_set_config(const mission_opening_config_t *cfg)
{
    if (!config_valid(cfg))
    {
        return false;
    }
    taskENTER_CRITICAL();
    ctx.cfg = *cfg;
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
    *out = ctx.cfg;
    taskEXIT_CRITICAL();
}

bool mission_opening_start(bool team_is_red, robot_start_corner_t corner, bool skip_bumps,
                           uint32_t now_ms)
{
    if ((unsigned)corner > (unsigned)ROBOT_CORNER_S4)
    {
        return false;
    }
    if (approach_p0_is_active() || capture_p1_is_active() || mission_deliver_is_active())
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
    if (ctx.status.state != OPENING_IDLE)
    {
        taskEXIT_CRITICAL();
        return false;
    }
    run_cfg = ctx.cfg;
    memset(&ctx, 0, sizeof(ctx));
    ctx.cfg = run_cfg;
    ctx.starting = true;
    ctx.status.state = skip_bumps ? OPENING_WAIT_OBS_STOP : OPENING_DEPART_BUMPS;
    ctx.status.team_is_red = team_is_red;
    ctx.status.corner = corner;
    ctx.status.skip_bumps = skip_bumps;
    ctx.status.state_enter_ms = now_ms;
    ctx.start_ms = now_ms;
    taskEXIT_CRITICAL();

    if (!skip_bumps)
    {
        const uint32_t drive_timeout_ms =
            calc_opening_drive_timeout_ms(run_cfg.v_bump_mm_s, run_cfg.obs_dist_mm);
        if (!chassis_start_straight(run_cfg.v_bump_mm_s, drive_timeout_ms, run_cfg.obs_dist_mm))
        {
            taskENTER_CRITICAL();
            ctx.starting = false;
            taskEXIT_CRITICAL();
            publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
            return false;
        }
    }

    /* 发车确认生效瞬间锁存标准地图 S1~S4 先验锚点（严禁上电锁存）；AUTO 模式清旧锚走冷启动视觉建锚。 */
    float offset_deg = 0.0f;
    const robot_mode_t mode = team_is_red ? ROBOT_MODE_RED : ROBOT_MODE_BLUE;
    if (mode_ui_corner_anchor_offset_deg(mode, corner, &offset_deg))
    {
        const float anchor_rad = wrap_pi(heading.yaw_rad + offset_deg * OPENING_DEG_TO_RAD);
        motion_history_set_base_yaw_anchor(anchor_rad, now_ms);
        taskENTER_CRITICAL();
        ctx.status.anchor_locked_at_launch = true;
        ctx.status.launch_anchor_deg = anchor_rad * OPENING_RAD_TO_DEG;
        taskEXIT_CRITICAL();
    }
    else
    {
        motion_history_clear_base_yaw_anchor();
    }

    /* 并行切 P0 搜寻位并全程保持闭爪（仅在 M3 P1 抓取和 M4 基地释放时张爪）。 */
    (void)servo_set_gimbal(SERVO_GIMBAL_SEARCH);
    (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);

    taskENTER_CRITICAL();
    ctx.starting = false;
    const bool aborted_during_start = ctx.abort_requested;
    taskEXIT_CRITICAL();
    if (aborted_during_start)
    {
        chassis_brake_stop();
    }
    return true;
}

void mission_opening_abort(void)
{
    bool need_brake = false;
    taskENTER_CRITICAL();
    if (ctx.status.state != OPENING_IDLE)
    {
        ctx.abort_requested = true;
        need_brake = (ctx.status.state == OPENING_DEPART_BUMPS ||
                      ctx.status.state == OPENING_TO_CENTER ||
                      ctx.status.state == OPENING_WAIT_OBS_STOP ||
                      ctx.status.state == OPENING_OBS_SCAN ||
                      ctx.status.state == OPENING_SCAN_ALIGN ||
                      ctx.status.state == OPENING_RETRY_BACK);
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
    const mission_opening_state_t st = ctx.status.state;
    const bool starting = ctx.starting;
    const bool abort_req = ctx.abort_requested;
    if (st != OPENING_IDLE)
    {
        ctx.status.elapsed_ms = now_ms - ctx.start_ms;
    }
    taskEXIT_CRITICAL();

    if (st == OPENING_IDLE || starting)
    {
        return;
    }

    if (abort_req)
    {
        chassis_get_status(&work_chassis);
        if (work_chassis.mode != CHASSIS_IDLE)
        {
            chassis_brake_stop();
        }
        if (approach_p0_is_active() || capture_p1_is_active() || mission_deliver_is_active())
        {
            return;
        }
        if (wait_wheels_released(now_ms) != WHEEL_REL_WAITING)
        {
            publish_finish(OPENING_RES_ABORTED, now_ms);
        }
        return;
    }

    switch (st)
    {
    case OPENING_DEPART_BUMPS:
        step_depart_bumps(now_ms);
        break;
    case OPENING_TO_CENTER:
        step_to_center(now_ms);
        break;
    case OPENING_WAIT_OBS_STOP:
        step_wait_obs_stop(now_ms);
        break;
    case OPENING_OBS_CONFIRM:
        step_obs_confirm(now_ms);
        break;
    case OPENING_OBS_SCAN:
        step_obs_scan(now_ms);
        break;
    case OPENING_SCAN_ALIGN:
        step_scan_align(now_ms);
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
    const bool active = (ctx.status.state != OPENING_IDLE);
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
    *out = ctx.status;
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
