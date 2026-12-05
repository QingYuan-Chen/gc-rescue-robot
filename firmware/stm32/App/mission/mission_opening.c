#include "mission_opening.h"

#include "bsp/servo.h"
#include "config/chassis_config.h"
#include "config/mission_config.h"
#include "config/vision_calib_config.h"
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
#define OPENING_OPEN_TIMEOUT_MS 1000U

typedef struct
{
    mission_opening_config_t cfg;
    mission_opening_status_t status;
    uint32_t start_ms;
    uint16_t last_session_id;
    uint16_t last_seq;
    bool has_last_frame;
    bool waiting_stop;
    uint32_t stop_wait_ms;
    uint32_t last_vw_ms;
    bool abort_requested;

    uint8_t confirm_hits;
    uint8_t confirm_misses;
    bool confirm_after_align;
    uint8_t scan_hits;
    float align_bearing_deg;
    bool align_turn_started;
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

static bool config_valid(const mission_opening_config_t *c)
{
    if (c == NULL)
    {
        return false;
    }
    return isfinite(c->v_bump_mm_s) && c->v_bump_mm_s >= 150.0f &&
           c->v_bump_mm_s <= CHASSIS_MAX_LINEAR_SPEED_MM_S &&
           isfinite(c->bump_clear_mm) && c->bump_clear_mm >= 150.0f &&
           c->bump_clear_mm <= 1200.0f &&
           isfinite(c->obs_dist_mm) && c->obs_dist_mm >= 300.0f &&
           c->obs_dist_mm <= 1800.0f &&
           isfinite(c->obs_stop_x_mm) && c->obs_stop_x_mm >= 260.0f &&
           c->obs_stop_x_mm <= 900.0f &&
           isfinite(c->obs_corridor_y_mm) && c->obs_corridor_y_mm >= 80.0f &&
           c->obs_corridor_y_mm <= 400.0f;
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

static bool wheels_fully_released(uint32_t now_ms)
{
    chassis_get_status(&work_chassis);
    if (work_chassis.mode != CHASSIS_IDLE)
    {
        return false;
    }
    wheel_io_get_status(&work_wheel);
    if (work_wheel.stopped && !work_wheel.stop_pending && !work_wheel.session_claimed &&
        work_wheel.motor.phase_left == MOTOR_OFF && work_wheel.motor.phase_right == MOTOR_OFF)
    {
        ctx.waiting_stop = false;
        return true;
    }
    if (!ctx.waiting_stop)
    {
        ctx.waiting_stop = true;
        ctx.stop_wait_ms = now_ms;
        return false;
    }
    if ((uint32_t)(now_ms - ctx.stop_wait_ms) >= MISSION_DELIVER_WAIT_STOP_TIMEOUT_MS)
    {
        ctx.waiting_stop = false;
        return true;
    }
    return false;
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

static void enter_obs_confirm(bool after_align, uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);
    if (servo.gimbal_pose != SERVO_GIMBAL_SEARCH)
    {
        (void)servo_set_gimbal(SERVO_GIMBAL_SEARCH);
    }
    if (servo.gripper_state != SERVO_GRIPPER_OPEN)
    {
        (void)servo_set_gripper(SERVO_GRIPPER_OPEN);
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
    if (servo.gripper_state != SERVO_GRIPPER_OPEN)
    {
        (void)servo_set_gripper(SERVO_GRIPPER_OPEN);
    }
    sync_last_frame(now_ms);
    ctx.scan_hits = 0U;

    if (!chassis_start_vw(0.0f, MISSION_FIRST_SCAN_OMEGA_DPS, OPENING_VW_CMD_MS))
    {
        publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
        return;
    }
    ctx.last_vw_ms = now_ms;

    taskENTER_CRITICAL();
    ctx.status.state = OPENING_OBS_SCAN;
    ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

static void enter_scan_align(float bearing_deg, uint32_t now_ms)
{
    ctx.align_bearing_deg = bearing_deg;
    ctx.align_turn_started = false;
    taskENTER_CRITICAL();
    ctx.status.state = OPENING_SCAN_ALIGN;
    ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

static void start_approach_first(uint32_t now_ms)
{
    if (!approach_p0_start(VISION_MASK_GREEN_ONLY, MISSION_V_APPROACH_MM_S,
                           ctx.status.team_is_red, now_ms))
    {
        publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
        return;
    }
    taskENTER_CRITICAL();
    ctx.status.state = OPENING_APPROACH;
    ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

static void retry_or_fail_first_trip(uint32_t now_ms)
{
    if (ctx.status.retries < MISSION_FIRST_MAX_RETRIES)
    {
        taskENTER_CRITICAL();
        ctx.status.retries++;
        taskEXIT_CRITICAL();
        enter_obs_scan(now_ms);
        return;
    }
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

    /* 越过减速带距离门槛后，不停车无缝切入 TO_CENTER 启用前向早停哨兵。 */
    if (moved >= ctx.cfg.bump_clear_mm)
    {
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

    servo_status_t servo;
    servo_get_status(&servo);
    if (!poll_settled_p0_frame(now_ms, &servo, 0U, true, NULL))
    {
        return;
    }

    /* 哨兵 1：防误冲进对方安全区禁区。 */
    vision_geo_eval_base_nav(&work_snap, &servo, now_ms, ctx.status.team_is_red,
                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &work_nav);
    if (has_opp_base_hazard(&work_nav))
    {
        chassis_brake_stop();
        taskENTER_CRITICAL();
        ctx.status.obs_early_stopped = true;
        ctx.status.obs_trigger_x_mm = work_nav.opp_base_bottom_x_mm;
        ctx.status.state = OPENING_WAIT_OBS_STOP;
        ctx.status.state_enter_ms = now_ms;
        taskEXIT_CRITICAL();
        return;
    }

    /* 哨兵 2：前方走廊发现中心方阵或散落物块进入早停距，立刻电制动停稳转入观察点。 */
    float nearest_x = 0.0f;
    if (mission_select_has_forward_cluster(&work_snap, &servo, now_ms,
                                           VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
                                           ctx.cfg.obs_stop_x_mm, ctx.cfg.obs_corridor_y_mm,
                                           &nearest_x))
    {
        chassis_brake_stop();
        taskENTER_CRITICAL();
        ctx.status.obs_early_stopped = true;
        ctx.status.obs_trigger_x_mm = nearest_x;
        ctx.status.state = OPENING_WAIT_OBS_STOP;
        ctx.status.state_enter_ms = now_ms;
        taskEXIT_CRITICAL();
    }
}

static void step_wait_obs_stop(uint32_t now_ms)
{
    if (!wheels_fully_released(now_ms))
    {
        return;
    }
    /* M7 侧向破簇插槽预留在此处：M5/M6 默认直接进入中心观察点严格首趟选块。 */
    enter_obs_confirm(false, now_ms);
}

static void step_obs_confirm(uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);
    if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >=
        (OPENING_CONFIRM_TIMEOUT_MS + OPENING_OPEN_TIMEOUT_MS))
    {
        enter_obs_scan(now_ms);
        return;
    }

    if (!poll_settled_p0_frame(now_ms, &servo, MISSION_GRIPPER_OPEN_MS, true, NULL))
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
            /* 若选中的孤立绿块明显偏离中轴，先原地转正再交给 approach_p0，避免抓错更近的非孤立绿块。 */
            if (!ctx.confirm_after_align &&
                fabsf(work_sel.geo.bearing_deg) > MISSION_FIRST_ALIGN_DEADBAND_DEG)
            {
                enter_scan_align(work_sel.geo.bearing_deg, now_ms);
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
        enter_obs_scan(now_ms);
    }
}

static void step_obs_scan(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >= MISSION_FIRST_SCAN_TIMEOUT_MS)
    {
        chassis_brake_stop();
        publish_finish(OPENING_RES_NO_GREEN, now_ms);
        return;
    }

    chassis_get_status(&work_chassis);
    if (work_chassis.mode == CHASSIS_IDLE &&
        (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U) &&
        (uint32_t)(now_ms - ctx.status.state_enter_ms) > 50U)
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

    servo_status_t servo;
    servo_get_status(&servo);
    uint32_t capture_ms = 0U;
    if (!poll_settled_p0_frame(now_ms, &servo, MISSION_GRIPPER_OPEN_MS, true, &capture_ms))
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
            chassis_brake_stop();
            enter_scan_align(bearing_now, now_ms);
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
        if (!wheels_fully_released(now_ms))
        {
            return;
        }
        if (fabsf(ctx.align_bearing_deg) <= MISSION_FIRST_ALIGN_DEADBAND_DEG)
        {
            enter_obs_confirm(true, now_ms);
            return;
        }
        if (!chassis_start_turn(ctx.align_bearing_deg))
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
    if (!wheels_fully_released(now_ms))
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
    retry_or_fail_first_trip(now_ms);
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
    retry_or_fail_first_trip(now_ms);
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
    retry_or_fail_first_trip(now_ms);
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
    heading_get_status(&work_heading);
    if (!work_heading.valid)
    {
        return false;
    }

    taskENTER_CRITICAL();
    if (ctx.status.state != OPENING_IDLE)
    {
        taskEXIT_CRITICAL();
        return false;
    }
    const mission_opening_config_t saved_cfg = ctx.cfg;
    memset(&ctx, 0, sizeof(ctx));
    ctx.cfg = saved_cfg;
    ctx.status.team_is_red = team_is_red;
    ctx.status.corner = corner;
    ctx.status.skip_bumps = skip_bumps;
    ctx.status.state_enter_ms = now_ms;
    ctx.start_ms = now_ms;
    taskEXIT_CRITICAL();

    /* 发车生效瞬间锁存标准地图 S1~S4 先验锚点（严禁上电锁存）；AUTO 模式清旧锚走冷启动视觉建锚。 */
    float offset_deg = 0.0f;
    const robot_mode_t mode = team_is_red ? ROBOT_MODE_RED : ROBOT_MODE_BLUE;
    if (mode_ui_corner_anchor_offset_deg(mode, corner, &offset_deg))
    {
        const float anchor_rad = wrap_pi(work_heading.yaw_rad + offset_deg * OPENING_DEG_TO_RAD);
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

    /* 并行切 P0 搜寻位：正常开局保持闭爪零延时全速 600 mm/s 过带直冲；nobump 模式张爪原地进入观察点。 */
    (void)servo_set_gimbal(SERVO_GIMBAL_SEARCH);
    if (skip_bumps)
    {
        (void)servo_set_gripper(SERVO_GRIPPER_OPEN);
        taskENTER_CRITICAL();
        ctx.status.state = OPENING_WAIT_OBS_STOP;
        ctx.status.state_enter_ms = now_ms;
        taskEXIT_CRITICAL();
        return true;
    }

    (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
    if (!chassis_start_straight(ctx.cfg.v_bump_mm_s, MISSION_OPENING_DRIVE_TIMEOUT_MS,
                                ctx.cfg.obs_dist_mm))
    {
        publish_finish(OPENING_RES_CHASSIS_ERR, now_ms);
        return false;
    }
    taskENTER_CRITICAL();
    ctx.status.state = OPENING_DEPART_BUMPS;
    ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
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
                      ctx.status.state == OPENING_OBS_SCAN ||
                      ctx.status.state == OPENING_SCAN_ALIGN);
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
    const bool abort_req = ctx.abort_requested;
    if (st != OPENING_IDLE)
    {
        ctx.status.elapsed_ms = now_ms - ctx.start_ms;
    }
    taskEXIT_CRITICAL();

    if (st == OPENING_IDLE)
    {
        return;
    }

    if (abort_req)
    {
        if (approach_p0_is_active() || capture_p1_is_active() || mission_deliver_is_active())
        {
            return;
        }
        if (wheels_fully_released(now_ms))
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
