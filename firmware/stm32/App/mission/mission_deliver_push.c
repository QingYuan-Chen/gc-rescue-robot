#include "mission_deliver_internal.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stddef.h>

#define DELIVER_PUSH_TIMEOUT_MS 2500U

static void start_turn_away_or_finish(uint32_t now_ms)
{
    /* 投递复核结束准备转身或返回前及时闭合夹爪；转身路径在 deliver_step_turn_away 中等闭爪到位再启动转向。 */
    (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
    if (!deliver_ctx.status.turn_away)
    {
        deliver_publish_finish(DELIVER_RES_OK, now_ms);
        return;
    }

    taskENTER_CRITICAL();
    deliver_ctx.status.state = DELIVER_TURN_AWAY;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.turn_away_started = false;
    deliver_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

void deliver_start_push(float x_div_now_mm, uint32_t now_ms)
{
    /* 起推瞬间二次核验 IMU 对正：持有有效基地法线锚点时若偏角超 3.5°，先转正再推，杜绝斜推。 */
    float anchor_yaw = 0.0f;
    heading_get_status(&deliver_work.heading);
    if (deliver_work.heading.valid && motion_history_get_base_yaw_anchor(&anchor_yaw, NULL, NULL))
    {
        const float yaw_err_deg = fabsf(mission_wrap_deg_180(
            (anchor_yaw - deliver_work.heading.yaw_rad) * MISSION_RAD_TO_DEG));
        if (yaw_err_deg > MISSION_DELIVER_ANCHOR_BEARING_DEG)
        {
            deliver_enter_align_or_square(false, deliver_ctx.align_moving, now_ms);
            return;
        }
    }

    const unsigned pidx = (unsigned)deliver_ctx.status.profile;
    const bool is_repush = (deliver_ctx.status.repush_count > 0U);
    float v_push = deliver_ctx.cfg.v_push_mm_s[pidx];
    float d_brake = deliver_ctx.cfg.d_brake_mm[pidx];
    float stop_offset = deliver_ctx.cfg.x_stop_offset_mm;

    if (is_repush)
    {
        /* 1) 补推采用闭爪外缘顶推，附加退让偏置防止深插卡爪，并封顶补推速度、按 v^2 折算滑行距。 */
        stop_offset += deliver_ctx.cfg.repush_extra_mm;
        if (v_push > MISSION_DELIVER_REPUSH_MAX_V_MM_S)
        {
            const float ratio = MISSION_DELIVER_REPUSH_MAX_V_MM_S / v_push;
            d_brake *= ratio * ratio;
            v_push = MISSION_DELIVER_REPUSH_MAX_V_MM_S;
        }
        /* 2) 补推入口二次校验世界固连先验上界，防残留块遮挡隔板底边导致测距虚大冲过头。 */
        if (deliver_ctx.repush_bound_active)
        {
            const float s_moved =
                deliver_ctx.align_moving ? fabsf(deliver_work.chassis.distance_mm) : 0.0f;
            const float x_upper_now = deliver_ctx.repush_x_upper_mm - s_moved;
            if (x_div_now_mm > x_upper_now)
            {
                x_div_now_mm = x_upper_now;
            }
        }
    }

    /* 理论停稳行程与防驱动轮卡入紫色围栏硬上限取较小值，再扣除该档位实测刹停滑行距。 */
    const float s_target = x_div_now_mm - stop_offset;
    const float s_wheel_guard =
        (x_div_now_mm - MISSION_DELIVER_RAMP_WIDTH_MM) - deliver_ctx.cfg.wheel_safe_mm;
    const float s_stop = (s_target < s_wheel_guard) ? s_target : s_wheel_guard;
    const float s_raw_trigger = s_stop - d_brake;
    if (s_raw_trigger < MISSION_DELIVER_PUSH_MIN_TRIG_MM)
    {
        /* 距基地已过近无法在硬停稳线内助跑：优先倒车留出助跑段，严禁向上强钳击穿 S_wheel_guard。 */
        if (deliver_ctx.status.shift_retries < MISSION_DELIVER_MAX_SHIFTS)
        {
            if (deliver_ctx.align_moving)
            {
                chassis_brake_stop();
                deliver_ctx.status.divider_x_mm = x_div_now_mm;
                deliver_ctx.status.lateral_err_mm = 0.0f;
                deliver_ctx.align_stopping_for_shift = true;
                deliver_ctx.wheel_wait.waiting = false;
            }
            else
            {
                deliver_start_shift(x_div_now_mm, 0.0f, now_ms);
            }
            return;
        }
        /* 退让配额耗尽且已贴近/越过硬停稳线时，绝不强行骑上紫色斜坡，直接停稳开爪释放并复核。 */
        if (s_raw_trigger <= 5.0f)
        {
            if (deliver_ctx.align_moving)
            {
                chassis_brake_stop();
                deliver_ctx.align_moving = false;
            }
            taskENTER_CRITICAL();
            deliver_ctx.status.state = DELIVER_PUSH_WAIT_STOP;
            deliver_ctx.status.state_enter_ms = now_ms;
            deliver_ctx.status.divider_x_mm = x_div_now_mm;
            deliver_ctx.status.planned_trigger_mm = 0.0f;
            deliver_ctx.repush_bound_active = false;
            deliver_ctx.wheel_wait.waiting = false;
            taskEXIT_CRITICAL();
            return;
        }
    }
    const float s_trigger = mission_clampf(s_raw_trigger, 5.0f, MISSION_DELIVER_PUSH_MAX_TRIG_MM);

    if (!chassis_start_push(v_push, DELIVER_PUSH_TIMEOUT_MS, s_trigger))
    {
        deliver_trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }

    taskENTER_CRITICAL();
    deliver_ctx.status.state = DELIVER_PUSHING;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.status.divider_x_mm = x_div_now_mm;
    deliver_ctx.status.planned_trigger_mm = s_trigger;
    deliver_ctx.repush_bound_active = false;
    deliver_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

void deliver_step_pushing(uint32_t now_ms)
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
    if (deliver_work.chassis.stop_reason != 1U && deliver_work.chassis.stop_reason != 2U)
    {
        deliver_trigger_abort_brake(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }

    taskENTER_CRITICAL();
    deliver_ctx.status.state = DELIVER_PUSH_WAIT_STOP;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

void deliver_step_push_wait_stop(uint32_t now_ms)
{
    if (!deliver_require_wheels_released(now_ms))
    {
        return;
    }

    /* 等 chassis_step() 完成最终滑行距结算（最多 1 个 10 ms 拍），确保锁存完整 push_metrics 遥测。 */
    chassis_push_metrics_t metrics;
    chassis_get_push_metrics(&metrics);
    if (metrics.valid && !metrics.settled &&
        (uint32_t)(now_ms - deliver_ctx.status.state_enter_ms) <
            MISSION_DELIVER_WAIT_STOP_TIMEOUT_MS)
    {
        return;
    }

    /* 仅在双高主动电制动彻底停稳后锁存冲推遥测并松爪释放物块，严禁行进中提前张爪。 */
    (void)servo_set_gripper(SERVO_GRIPPER_OPEN);

    taskENTER_CRITICAL();
    deliver_ctx.status.push_metrics = metrics;
    deliver_ctx.status.state = DELIVER_RELEASE_OPEN;
    deliver_ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

void deliver_step_release_open(uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);
    const bool settled =
        servo.gripper_state == SERVO_GRIPPER_OPEN &&
        mission_is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_OPEN_MS, now_ms, now_ms);
    if (!settled && (uint32_t)(now_ms - deliver_ctx.status.state_enter_ms) < DELIVER_OPEN_TIMEOUT_MS)
    {
        return;
    }

    if (!chassis_start_straight(-MISSION_V_REVERSE_MM_S, DELIVER_DRIVE_TIMEOUT_MS,
                                MISSION_DELIVER_REVERSE_MM))
    {
        deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
        return;
    }
    taskENTER_CRITICAL();
    deliver_ctx.status.state = DELIVER_REVERSE_BACK;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

void deliver_step_reverse_back(uint32_t now_ms)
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

    deliver_ctx.last_reverse_moved_mm = fabsf(deliver_work.chassis.distance_mm);
    taskENTER_CRITICAL();
    deliver_ctx.status.state = DELIVER_WAIT_REV_STOP;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.wheel_wait.waiting = false;
    taskEXIT_CRITICAL();
}

void deliver_step_wait_rev_stop(uint32_t now_ms)
{
    if (!deliver_require_wheels_released(now_ms))
    {
        return;
    }

    mission_frame_sync(&deliver_ctx.frame, now_ms, &deliver_work.snap);
    taskENTER_CRITICAL();
    deliver_ctx.status.state = DELIVER_VERIFY_DROP;
    deliver_ctx.status.state_enter_ms = now_ms;
    deliver_ctx.verify_samples = 0U;
    deliver_ctx.status.verify_in_slot_hits = 0U;
    deliver_ctx.status.verify_residual_hits = 0U;
    taskEXIT_CRITICAL();
}

void deliver_step_verify_drop(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - deliver_ctx.status.state_enter_ms) >= MISSION_DELIVER_VERIFY_TIMEOUT_MS)
    {
        (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
        deliver_publish_finish(DELIVER_RES_VERIFY_FAILED, now_ms);
        return;
    }

    servo_status_t servo;
    servo_get_status(&servo);
    uint32_t capture_ms = 0U;
    if (!mission_poll_settled_frame(&deliver_ctx.frame, now_ms, &servo, SERVO_GIMBAL_SEARCH,
                                    MISSION_GRIPPER_OPEN_MS, true, &deliver_work.snap,
                                    &capture_ms) ||
        (int32_t)(capture_ms - deliver_ctx.status.state_enter_ms) < 0)
    {
        return;
    }

    const vision_base_side_t slot_side =
        deliver_profile_slot_side(deliver_ctx.status.profile, deliver_ctx.status.team_is_red);
    const float y_off =
        deliver_profile_slot_y_offset(&deliver_ctx.cfg, deliver_ctx.status.profile);
    const uint8_t vmask =
        deliver_profile_verify_mask(deliver_ctx.status.profile, deliver_ctx.status.first_trip);
    const float fallback_div_x = deliver_estimate_post_reverse_divider_x_mm();

    float yaw_from_base = 0.0f;
    float base_yaw = 0.0f;
    heading_get_status(&deliver_work.heading);
    if (deliver_work.heading.valid && motion_history_get_base_yaw_anchor(&base_yaw, NULL, NULL))
    {
        yaw_from_base = mission_wrap_pi(deliver_work.heading.yaw_rad - base_yaw);
    }

    vision_geo_eval_drop_verify(&deliver_work.snap, &servo, now_ms, deliver_ctx.status.team_is_red,
                                slot_side, y_off, deliver_ctx.cfg.residual_extra_x_mm,
                                MISSION_DELIVER_RESIDUAL_HALF_Y_MM, MISSION_DELIVER_RAMP_HEIGHT_MM,
                                fallback_div_x, yaw_from_base, vmask,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &deliver_work.drop);

    if (deliver_work.drop.residual_count > 0U)
    {
        deliver_ctx.status.verify_residual_hits++;
    }
    if (deliver_work.drop.in_slot_count > 0U)
    {
        deliver_ctx.status.verify_in_slot_hits++;
    }
    /* 首趟短暂遮挡隔板且无门口残留的帧不消耗 3 帧计票窗口，等待有效隔板观察。 */
    if (deliver_ctx.status.first_trip && !deliver_work.drop.divider_valid &&
        deliver_work.drop.residual_count == 0U)
    {
        return;
    }
    deliver_ctx.verify_samples++;

    if (deliver_ctx.verify_samples < MISSION_DELIVER_VERIFY_FRAMES)
    {
        return;
    }

    /* 1) 门口/30 mm 紫色围栏带有本趟类别残留：最多闭爪补推 1 次（仍严守 S_wheel_guard）。 */
    if (deliver_ctx.status.verify_residual_hits >= MISSION_DELIVER_VERIFY_MIN_HITS)
    {
        if (deliver_ctx.status.repush_count < MISSION_DELIVER_MAX_REPUSH)
        {
            (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
            taskENTER_CRITICAL();
            deliver_ctx.status.repush_count++;
            deliver_ctx.status.state = DELIVER_REPUSH_CLOSE;
            deliver_ctx.status.state_enter_ms = now_ms;
            taskEXIT_CRITICAL();
            return;
        }
        (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
        deliver_publish_finish(DELIVER_RES_VERIFY_FAILED, now_ms);
        return;
    }

    /* 2) 首趟硬校验：必须在目标物资半区内检出 green_cube（至少 2/3 帧）才置解锁标志。 */
    if (deliver_ctx.status.first_trip)
    {
        if (deliver_ctx.status.verify_in_slot_hits >= MISSION_DELIVER_VERIFY_MIN_HITS)
        {
            taskENTER_CRITICAL();
            deliver_ctx.status.first_trip_unlocked = true;
            taskEXIT_CRITICAL();
            start_turn_away_or_finish(now_ms);
        }
        else
        {
            (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
            deliver_publish_finish(DELIVER_RES_VERIFY_FAILED, now_ms);
        }
        return;
    }

    /* 3) 解锁后：门口与围栏带无残留即放行完成。 */
    start_turn_away_or_finish(now_ms);
}

void deliver_step_repush_close(uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);
    const bool settled =
        servo.gripper_state == SERVO_GRIPPER_CLOSED &&
        mission_is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_CLOSE_MS, now_ms, now_ms);
    if (!settled &&
        (uint32_t)(now_ms - deliver_ctx.status.state_enter_ms) < DELIVER_CLOSE_TIMEOUT_MS)
    {
        return;
    }
    /* 依据首次推送停稳位置 + 实测倒车里程 + 25 mm 裕度锁定补推隔板距离先验上界，防短退虚估。 */
    deliver_ctx.repush_bound_active = true;
    deliver_ctx.repush_x_upper_mm =
        deliver_estimate_post_reverse_divider_x_mm() + MISSION_DELIVER_REPUSH_X_MARGIN_MM;

    deliver_enter_align_or_square(false, false, now_ms);
}

void deliver_step_turn_away(uint32_t now_ms)
{
    if (!deliver_ctx.turn_away_started)
    {
        servo_status_t servo;
        servo_get_status(&servo);
        const bool grip_settled =
            servo.gripper_state == SERVO_GRIPPER_CLOSED &&
            mission_is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_CLOSE_MS, now_ms,
                                  now_ms);
        if (!grip_settled)
        {
            if ((uint32_t)(now_ms - deliver_ctx.status.state_enter_ms) >= DELIVER_CLOSE_TIMEOUT_MS)
            {
                deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            }
            return;
        }
        if (!deliver_require_wheels_released(now_ms))
        {
            return;
        }

        float delta_deg = 180.0f;
        float anchor_yaw = 0.0f;
        heading_get_status(&deliver_work.heading);
        if (deliver_work.heading.valid &&
            motion_history_get_base_yaw_anchor(&anchor_yaw, NULL, NULL))
        {
            const float target_rad = anchor_yaw + MISSION_PI;
            delta_deg = mission_wrap_deg_180((target_rad - deliver_work.heading.yaw_rad) *
                                             MISSION_RAD_TO_DEG);
        }
        if (fabsf(delta_deg) <= 2.0f)
        {
            deliver_publish_finish(DELIVER_RES_OK, now_ms);
            return;
        }
        if (!chassis_start_turn(delta_deg))
        {
            deliver_publish_finish(DELIVER_RES_CHASSIS_ERR, now_ms);
            return;
        }
        deliver_ctx.turn_away_started = true;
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
    deliver_publish_finish(DELIVER_RES_OK, now_ms);
}

void deliver_step_wait_abort_stop(uint32_t now_ms)
{
    if (mission_wait_wheels_released(&deliver_ctx.wheel_wait, now_ms,
                                     MISSION_DELIVER_WAIT_STOP_TIMEOUT_MS, &deliver_work.chassis,
                                     &deliver_work.wheel) == MISSION_WHEEL_WAITING)
    {
        return;
    }
    deliver_publish_finish(deliver_ctx.pending_result, now_ms);
}
