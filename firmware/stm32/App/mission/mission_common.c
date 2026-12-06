#include "mission_common.h"

#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "runtime/motion_history.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stddef.h>

static mission_owner_t active_owner = MISSION_OWNER_NONE;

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
