#include "mission_common.h"

#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "runtime/motion_history.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stddef.h>

#define MISSION_SPIN_VW_CMD_MS 500U
#define MISSION_SPIN_VW_REFRESH_MS 100U
#define MISSION_SPIN_ABORT_DEBOUNCE_MS 50U

static mission_owner_t active_owner = MISSION_OWNER_NONE;
static uint8_t active_supervisors;

float mission_clampf(float v, float lo, float hi)
{
    if (v < lo)
    {
        return lo;
    }
    if (v > hi)
    {
        return hi;
    }
    return v;
}

float mission_wrap_deg_180(float deg)
{
    while (deg > 180.0f)
    {
        deg -= 360.0f;
    }
    while (deg < -180.0f)
    {
        deg += 360.0f;
    }
    return deg;
}

float mission_wrap_pi(float rad)
{
    while (rad > MISSION_PI)
    {
        rad -= 2.0f * MISSION_PI;
    }
    while (rad < -MISSION_PI)
    {
        rad += 2.0f * MISSION_PI;
    }
    return rad;
}

float mission_median3f(float a, float b, float c)
{
    if (a > b)
    {
        const float t = a;
        a = b;
        b = t;
    }
    if (b > c)
    {
        const float t = b;
        b = c;
        c = t;
    }
    if (a > b)
    {
        b = a;
    }
    return b;
}

bool mission_is_settled_at(uint32_t changed_ms, uint32_t wait_ms,
                           uint32_t query_ms, uint32_t now_ms)
{
    /* 若距切换已超 60 s 则必然已稳；否则用有符号差确保 query_ms 不早于切换前。 */
    if ((uint32_t)(now_ms - changed_ms) >= 60000U)
    {
        return true;
    }
    return (int32_t)(query_ms - changed_ms) >= (int32_t)wait_ms;
}

bool mission_is_captured_after(uint32_t capture_ms, uint32_t ref_ms, uint32_t now_ms)
{
    if ((uint32_t)(now_ms - ref_ms) >= 60000U)
    {
        return true;
    }
    return (int32_t)(capture_ms - ref_ms) >= 0;
}

void mission_frame_sync(mission_frame_tracker_t *tracker, uint32_t now_ms,
                        vision_snapshot_t *scratch_snap)
{
    if (tracker == NULL || scratch_snap == NULL)
    {
        return;
    }
    vision_obs_get_snapshot(now_ms, scratch_snap);
    if (scratch_snap->link_state == VISION_LINK_OK_TARGETS ||
        scratch_snap->link_state == VISION_LINK_OK_EMPTY)
    {
        tracker->has_last = true;
        tracker->last_session_id = scratch_snap->session_id;
        tracker->last_seq = scratch_snap->seq;
    }
}

bool mission_frame_accept_new(mission_frame_tracker_t *tracker,
                              const vision_snapshot_t *snap)
{
    if (tracker == NULL || snap == NULL)
    {
        return false;
    }
    if (tracker->has_last && snap->session_id == tracker->last_session_id &&
        snap->seq == tracker->last_seq)
    {
        return false;
    }
    tracker->has_last = true;
    tracker->last_session_id = snap->session_id;
    tracker->last_seq = snap->seq;
    return true;
}

bool mission_poll_settled_frame(mission_frame_tracker_t *tracker, uint32_t now_ms,
                                const servo_status_t *servo, servo_gimbal_pose_t req_pose,
                                uint32_t grip_wait_ms, bool allow_empty,
                                vision_snapshot_t *out_snap, uint32_t *out_capture_ms)
{
    if (tracker == NULL || servo == NULL || out_snap == NULL ||
        servo->gimbal_pose != req_pose)
    {
        return false;
    }
    vision_obs_get_snapshot(now_ms, out_snap);
    if (!out_snap->fresh)
    {
        return false;
    }
    if (out_snap->link_state != VISION_LINK_OK_TARGETS &&
        !(allow_empty && out_snap->link_state == VISION_LINK_OK_EMPTY))
    {
        return false;
    }
    const uint32_t capture_ms = motion_history_estimate_capture_ms(now_ms, out_snap);
    if (!mission_is_settled_at(servo->gimbal_changed_ms, VISION_GIMBAL_SETTLE_MS,
                               capture_ms, now_ms) ||
        !mission_is_settled_at(servo->gripper_changed_ms, grip_wait_ms,
                               capture_ms, now_ms))
    {
        return false;
    }
    if (!mission_frame_accept_new(tracker, out_snap))
    {
        return false;
    }
    if (out_capture_ms != NULL)
    {
        *out_capture_ms = capture_ms;
    }
    return true;
}

mission_chassis_outcome_t mission_chassis_check_done(const chassis_status_t *ch)
{
    if (ch == NULL)
    {
        return MISSION_CHASSIS_FAULT;
    }
    if (ch->mode != CHASSIS_IDLE)
    {
        return MISSION_CHASSIS_RUNNING;
    }
    switch (ch->stop_reason)
    {
    case CHASSIS_STOP_DONE:
        return MISSION_CHASSIS_DONE;
    case CHASSIS_STOP_TIMEOUT:
        return MISSION_CHASSIS_TIMEOUT;
    case CHASSIS_STOP_NONE:
    case CHASSIS_STOP_ABORTED:
        return MISSION_CHASSIS_ABORTED;
    case CHASSIS_STOP_FAULT:
    default:
        return MISSION_CHASSIS_FAULT;
    }
}

bool mission_servo_is_settled(const servo_status_t *servo, servo_gimbal_pose_t req_gimbal,
                              servo_gripper_state_t req_gripper, uint32_t grip_wait_ms,
                              uint32_t now_ms)
{
    if (servo == NULL)
    {
        return false;
    }
    return servo->gimbal_pose == req_gimbal &&
           mission_is_settled_at(servo->gimbal_changed_ms, VISION_GIMBAL_SETTLE_MS, now_ms,
                                 now_ms) &&
           servo->gripper_state == req_gripper &&
           mission_is_settled_at(servo->gripper_changed_ms, grip_wait_ms, now_ms, now_ms);
}

float mission_compute_turn_deg(bool has_abs_yaw, float target_yaw_rad, float fallback_rel_deg,
                               bool heading_valid, float heading_yaw_rad)
{
    if (has_abs_yaw && heading_valid)
    {
        return mission_wrap_deg_180((target_yaw_rad - heading_yaw_rad) * MISSION_RAD_TO_DEG);
    }
    return fallback_rel_deg;
}

bool mission_apply_yaw_anchor(bool has_offset, float offset_deg, float yaw_rad,
                              bool clear_if_none, uint32_t now_ms, float *out_anchor_deg)
{
    if (has_offset)
    {
        const float anchor_rad = mission_wrap_pi(yaw_rad + offset_deg * MISSION_DEG_TO_RAD);
        motion_history_set_base_yaw_anchor(anchor_rad, now_ms);
        if (out_anchor_deg != NULL)
        {
            *out_anchor_deg = anchor_rad * MISSION_RAD_TO_DEG;
        }
        return true;
    }
    if (clear_if_none)
    {
        motion_history_clear_base_yaw_anchor();
    }
    return false;
}

mission_wheel_release_t mission_wait_wheels_released(mission_wheel_wait_t *wait,
                                                     uint32_t now_ms, uint32_t timeout_ms,
                                                     chassis_status_t *scratch_ch,
                                                     wheel_io_status_t *scratch_wheel)
{
    if (wait == NULL || scratch_ch == NULL || scratch_wheel == NULL)
    {
        return MISSION_WHEEL_TIMEOUT;
    }
    chassis_get_status(scratch_ch);
    if (scratch_ch->mode != CHASSIS_IDLE)
    {
        wait->waiting = false;
        return MISSION_WHEEL_WAITING;
    }
    wheel_io_get_status(scratch_wheel);
    if (wheel_io_is_stopped() && scratch_wheel->stopped && !scratch_wheel->stop_pending &&
        !scratch_wheel->session_claimed && scratch_wheel->motor.phase_left == MOTOR_OFF &&
        scratch_wheel->motor.phase_right == MOTOR_OFF)
    {
        wait->waiting = false;
        return MISSION_WHEEL_READY;
    }
    if (!wait->waiting)
    {
        wait->waiting = true;
        wait->start_ms = now_ms;
        return MISSION_WHEEL_WAITING;
    }
    if ((uint32_t)(now_ms - wait->start_ms) >= timeout_ms)
    {
        wait->waiting = false;
        chassis_stop();
        return MISSION_WHEEL_TIMEOUT;
    }
    return MISSION_WHEEL_WAITING;
}

bool mission_has_opp_base_hazard(const vision_base_nav_t *nav)
{
    if (nav == NULL || !nav->opp_base_seen)
    {
        return false;
    }
    return nav->opp_base_bottom_clipped ||
           (nav->opp_base_dist_valid &&
            nav->opp_base_bottom_x_mm < MISSION_APPROACH_OPP_BASE_MIN_X_MM);
}

uint32_t mission_calc_spin_scan_timeout_ms(float omega_dps)
{
    const float w = fabsf(omega_dps);
    if (!isfinite(w) || w < 15.0f)
    {
        return 25000U;
    }
    return (uint32_t)(360000.0f / w + 0.5f) + MISSION_SCAN_TIMEOUT_EXTRA_MS;
}

void mission_spin_scan_reset(mission_spin_scan_t *scan, uint32_t now_ms)
{
    if (scan == NULL)
    {
        return;
    }
    *scan = (mission_spin_scan_t){
        .spinning = false,
        .enter_ms = now_ms,
        .spin_start_ms = now_ms,
        .last_vw_ms = now_ms,
        .start_yaw_rad = 0.0f,
        .end_reason = MISSION_SPIN_END_NONE,
        .heading_always_valid = true,
        .vision_healthy = true,
        .valid_frames = 0U
    };
}

mission_spin_scan_state_t mission_spin_scan_step(
    mission_spin_scan_t *scan, mission_wheel_wait_t *wheel_wait, mission_frame_tracker_t *frame,
    const servo_status_t *servo, float omega_dps, uint32_t prep_timeout_ms,
    uint32_t scan_timeout_ms, uint32_t now_ms, chassis_status_t *scratch_ch,
    wheel_io_status_t *scratch_wheel, heading_status_t *scratch_heading,
    vision_snapshot_t *scratch_snap)
{
    if (scan == NULL || wheel_wait == NULL || frame == NULL || servo == NULL ||
        scratch_ch == NULL || scratch_wheel == NULL || scratch_heading == NULL ||
        scratch_snap == NULL)
    {
        return MISSION_SPIN_ERROR;
    }

    if (!scan->spinning)
    {
        if ((uint32_t)(now_ms - scan->enter_ms) >= prep_timeout_ms)
        {
            return MISSION_SPIN_ERROR;
        }
        const mission_wheel_release_t rel =
            mission_wait_wheels_released(wheel_wait, now_ms, MISSION_WAIT_STOP_TIMEOUT_MS,
                                         scratch_ch, scratch_wheel);
        if (rel == MISSION_WHEEL_TIMEOUT)
        {
            return MISSION_SPIN_ERROR;
        }
        if (rel != MISSION_WHEEL_READY)
        {
            return MISSION_SPIN_WAIT_START;
        }
        if (!mission_servo_is_settled(servo, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED,
                                      MISSION_GRIPPER_CLOSE_MS, now_ms))
        {
            return MISSION_SPIN_WAIT_START;
        }
        if (!chassis_start_vw(0.0f, omega_dps, MISSION_SPIN_VW_CMD_MS))
        {
            return MISSION_SPIN_ERROR;
        }
        heading_get_status(scratch_heading);
        scan->start_yaw_rad = scratch_heading->yaw_rad;
        scan->heading_always_valid = scratch_heading->valid;
        scan->vision_healthy = true;
        scan->valid_frames = 0U;
        scan->end_reason = MISSION_SPIN_END_NONE;
        scan->spinning = true;
        scan->spin_start_ms = now_ms;
        scan->last_vw_ms = now_ms;
        mission_frame_sync(frame, now_ms, scratch_snap);
        return MISSION_SPIN_WAIT_START;
    }

    heading_get_status(scratch_heading);
    if (!scratch_heading->valid)
    {
        scan->heading_always_valid = false;
    }
    const bool full_360 =
        scratch_heading->valid && scan->heading_always_valid &&
        fabsf(scratch_heading->yaw_rad - scan->start_yaw_rad) >= 2.0f * MISSION_PI;
    const bool timed_out = (uint32_t)(now_ms - scan->spin_start_ms) >= scan_timeout_ms;
    if (full_360 || timed_out)
    {
        scan->end_reason = full_360 ? MISSION_SPIN_END_FULL_360 : MISSION_SPIN_END_TIMEOUT;
        chassis_brake_stop();
        return MISSION_SPIN_COMPLETE;
    }

    chassis_get_status(scratch_ch);
    if (mission_chassis_check_done(scratch_ch) == MISSION_CHASSIS_ABORTED &&
        (uint32_t)(now_ms - scan->spin_start_ms) > MISSION_SPIN_ABORT_DEBOUNCE_MS)
    {
        return MISSION_SPIN_ABORTED;
    }

    if ((uint32_t)(now_ms - scan->last_vw_ms) >= MISSION_SPIN_VW_REFRESH_MS)
    {
        if (!chassis_start_vw(0.0f, omega_dps, MISSION_SPIN_VW_CMD_MS))
        {
            chassis_brake_stop();
            return MISSION_SPIN_ERROR;
        }
        scan->last_vw_ms = now_ms;
    }
    return MISSION_SPIN_RUNNING;
}

void mission_align_turn_init(mission_align_turn_t *turn, bool has_abs_yaw, float target_yaw_rad,
                             float fallback_deg, float deadband_deg)
{
    if (turn == NULL)
    {
        return;
    }
    *turn = (mission_align_turn_t){
        .started = false,
        .has_abs_yaw = has_abs_yaw,
        .target_yaw_rad = target_yaw_rad,
        .fallback_deg = fallback_deg,
        .deadband_deg = deadband_deg
    };
}

mission_step_status_t mission_align_turn_step(mission_align_turn_t *turn,
                                              mission_wheel_wait_t *wheel_wait, uint32_t now_ms,
                                              chassis_status_t *scratch_ch,
                                              wheel_io_status_t *scratch_wheel,
                                              heading_status_t *scratch_heading)
{
    if (turn == NULL || wheel_wait == NULL || scratch_ch == NULL || scratch_wheel == NULL ||
        scratch_heading == NULL)
    {
        return MISSION_STEP_ERROR;
    }
    if (!turn->started)
    {
        const mission_wheel_release_t rel =
            mission_wait_wheels_released(wheel_wait, now_ms, MISSION_WAIT_STOP_TIMEOUT_MS,
                                         scratch_ch, scratch_wheel);
        if (rel == MISSION_WHEEL_TIMEOUT)
        {
            return MISSION_STEP_ERROR;
        }
        if (rel != MISSION_WHEEL_READY)
        {
            return MISSION_STEP_BUSY;
        }
        float turn_deg = turn->fallback_deg;
        if (turn->has_abs_yaw)
        {
            heading_get_status(scratch_heading);
            turn_deg = mission_compute_turn_deg(true, turn->target_yaw_rad, turn->fallback_deg,
                                                scratch_heading->valid, scratch_heading->yaw_rad);
        }
        if (fabsf(turn_deg) <= turn->deadband_deg)
        {
            return MISSION_STEP_DONE;
        }
        if (!chassis_start_turn(turn_deg))
        {
            return MISSION_STEP_ERROR;
        }
        turn->started = true;
        return MISSION_STEP_BUSY;
    }

    chassis_get_status(scratch_ch);
    const mission_chassis_outcome_t outcome = mission_chassis_check_done(scratch_ch);
    if (outcome == MISSION_CHASSIS_RUNNING)
    {
        return MISSION_STEP_BUSY;
    }
    if (outcome == MISSION_CHASSIS_ABORTED)
    {
        return MISSION_STEP_ABORTED;
    }
    if (outcome != MISSION_CHASSIS_DONE)
    {
        return MISSION_STEP_ERROR;
    }
    const mission_wheel_release_t rel =
        mission_wait_wheels_released(wheel_wait, now_ms, MISSION_WAIT_STOP_TIMEOUT_MS,
                                     scratch_ch, scratch_wheel);
    if (rel == MISSION_WHEEL_TIMEOUT)
    {
        return MISSION_STEP_ERROR;
    }
    return (rel == MISSION_WHEEL_READY) ? MISSION_STEP_DONE : MISSION_STEP_BUSY;
}

void mission_retry_back_init(mission_retry_back_t *rb, bool to_deliver, bool close_after_back,
                             float dist_mm, uint32_t timeout_ms)
{
    if (rb == NULL)
    {
        return;
    }
    *rb = (mission_retry_back_t){
        .started = false,
        .to_deliver = to_deliver,
        .close_after_back = close_after_back,
        .dist_mm = dist_mm,
        .timeout_ms = timeout_ms
    };
}

mission_step_status_t mission_retry_back_step(mission_retry_back_t *rb,
                                              mission_wheel_wait_t *wheel_wait, uint32_t now_ms,
                                              chassis_status_t *scratch_ch,
                                              wheel_io_status_t *scratch_wheel)
{
    if (rb == NULL || wheel_wait == NULL || scratch_ch == NULL || scratch_wheel == NULL)
    {
        return MISSION_STEP_ERROR;
    }
    if (!rb->started)
    {
        const mission_wheel_release_t rel =
            mission_wait_wheels_released(wheel_wait, now_ms, MISSION_WAIT_STOP_TIMEOUT_MS,
                                         scratch_ch, scratch_wheel);
        if (rel == MISSION_WHEEL_TIMEOUT)
        {
            return MISSION_STEP_ERROR;
        }
        if (rel != MISSION_WHEEL_READY)
        {
            return MISSION_STEP_BUSY;
        }
        if (!chassis_start_straight(-MISSION_V_REVERSE_MM_S, rb->timeout_ms, rb->dist_mm))
        {
            return MISSION_STEP_ERROR;
        }
        rb->started = true;
        return MISSION_STEP_BUSY;
    }

    chassis_get_status(scratch_ch);
    const mission_chassis_outcome_t outcome = mission_chassis_check_done(scratch_ch);
    if (outcome == MISSION_CHASSIS_RUNNING)
    {
        return MISSION_STEP_BUSY;
    }
    if (outcome == MISSION_CHASSIS_ABORTED)
    {
        return MISSION_STEP_ABORTED;
    }
    if (outcome != MISSION_CHASSIS_DONE || fabsf(scratch_ch->distance_mm) < rb->dist_mm * 0.7f)
    {
        return MISSION_STEP_SHORT_OR_TIMEOUT;
    }
    const mission_wheel_release_t rel =
        mission_wait_wheels_released(wheel_wait, now_ms, MISSION_WAIT_STOP_TIMEOUT_MS,
                                     scratch_ch, scratch_wheel);
    if (rel == MISSION_WHEEL_TIMEOUT)
    {
        return MISSION_STEP_ERROR;
    }
    return (rel == MISSION_WHEEL_READY) ? MISSION_STEP_DONE : MISSION_STEP_BUSY;
}

bool mission_owner_try_acquire(mission_owner_t owner)
{
    if (owner == MISSION_OWNER_NONE)
    {
        return false;
    }
    bool acquired = false;
    taskENTER_CRITICAL();
    if (active_owner == MISSION_OWNER_NONE)
    {
        active_owner = owner;
        acquired = true;
    }
    taskEXIT_CRITICAL();
    return acquired;
}

void mission_owner_release(mission_owner_t owner)
{
    if (owner == MISSION_OWNER_NONE)
    {
        return;
    }
    taskENTER_CRITICAL();
    if (active_owner == owner)
    {
        active_owner = MISSION_OWNER_NONE;
    }
    taskEXIT_CRITICAL();
}

mission_owner_t mission_owner_current(void)
{
    taskENTER_CRITICAL();
    const mission_owner_t cur = active_owner;
    taskEXIT_CRITICAL();
    return cur;
}

void mission_supervisor_set(uint8_t bit, bool active)
{
    taskENTER_CRITICAL();
    if (active)
    {
        active_supervisors = (uint8_t)(active_supervisors | bit);
    }
    else
    {
        active_supervisors = (uint8_t)(active_supervisors & (uint8_t)(~bit));
    }
    taskEXIT_CRITICAL();
}

bool mission_supervisor_is_active(void)
{
    taskENTER_CRITICAL();
    const bool active = (active_supervisors != 0U);
    taskEXIT_CRITICAL();
    return active;
}
