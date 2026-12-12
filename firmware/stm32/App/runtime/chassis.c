#include "chassis.h"

#include "config/chassis_config.h"
#include "config/wheel_config.h"
#include "control/chassis_kinematics.h"
#include "runtime/heading.h"
#include "runtime/wheel_io.h"

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

#include <math.h>

#define CHASSIS_PI 3.14159265358979323846f
#define CHASSIS_DEG_TO_RAD (CHASSIS_PI / 180.0f)
#define CHASSIS_RAD_TO_DEG (180.0f / CHASSIS_PI)

static chassis_status_t status;
static chassis_turn_config_t turn_config;
static chassis_hold_config_t hold_config;
static heading_control_t turn_control;
static heading_control_t hold_control;
static uint32_t started_ms, last_update_ms, duration_ms, stop_started_ms;
static int64_t distance_start_left, distance_start_right;
static float straight_target_v_mm_s, straight_stop_v_mm_s;
static bool straight_stopping;
static bool straight_timed_out;
static chassis_push_metrics_t push_metrics;
static int64_t push_start_left, push_start_right;
static bool push_tracking;

static chassis_turn_config_t default_turn_config(void)
{
    /* 原地转向默认参数来自 chassis_config.h；转向环关闭积分，积分字段仅保留合法占位。 */
    return (chassis_turn_config_t){.kp = CHASSIS_TURN_KP,
                                   .kd = CHASSIS_TURN_KD,
                                   .ki = 0.0f,
                                   .filter_ms = CHASSIS_TURN_FILTER_MS,
                                   .wmax_dps = CHASSIS_TURN_WMAX_DPS,
                                   .accel_dps2 = CHASSIS_TURN_ACCEL_DPS2,
                                   .tol_deg = CHASSIS_TURN_TOL_DEG,
                                   .rate_tol_dps = CHASSIS_TURN_RATE_TOL_DPS,
                                   .izone_deg = 5.0f,
                                   .ilimit_dps = 0.0f,
                                   .brake_dps2 = CHASSIS_TURN_BRAKE_DPS2,
                                   .settle_ms = CHASSIS_TURN_SETTLE_MS};
}

static chassis_hold_config_t default_hold_config(void)
{
    /* 直行保向默认参数来自 chassis_config.h。 */
    return (chassis_hold_config_t){.kp = CHASSIS_HOLD_KP,
                                   .kd = CHASSIS_HOLD_KD,
                                   .ki = CHASSIS_HOLD_KI,
                                   .filter_ms = CHASSIS_HOLD_FILTER_MS,
                                   .wmax_dps = CHASSIS_HOLD_WMAX_DPS,
                                   .accel_dps2 = CHASSIS_HOLD_ACCEL_DPS2,
                                   .tol_deg = CHASSIS_HOLD_TOL_DEG,
                                   .rate_tol_dps = CHASSIS_HOLD_RATE_TOL_DPS,
                                   .izone_deg = CHASSIS_HOLD_IZONE_DEG,
                                   .ilimit_dps = CHASSIS_HOLD_ILIMIT_DPS,
                                   .brake_dps2 = CHASSIS_HOLD_BRAKE_DPS2,
                                   .settle_ms = CHASSIS_HOLD_SETTLE_MS};
}

/* 防无符号时间差下溢：当主循环开头采样的 tick 早于本拍内 chassis_start_* 的 started_ms 1 ms 时，按 0 ms 处理避免瞬时误超时。 */
static uint32_t elapsed_ms_safe(uint32_t now_ms, uint32_t ref_ms)
{
    const int32_t diff = (int32_t)(now_ms - ref_ms);
    return (diff > 0) ? (uint32_t)diff : 0U;
}

static void reset_straight_stop_state(void)
{
    straight_stopping = false;
    straight_timed_out = false;
    stop_started_ms = 0U;
    straight_target_v_mm_s = 0.0f;
    straight_stop_v_mm_s = 0.0f;
}

static void finish_motion(chassis_stop_reason_t reason, bool use_brake)
{
    if (use_brake)
    {
        wheel_io_brake_stop();
    }
    else
    {
        wheel_io_stop();
    }
    reset_straight_stop_state();
    status.mode = CHASSIS_IDLE;
    status.v_mm_s = 0.0f;
    status.omega_deg_s = 0.0f;
    status.remaining_ms = 0U;
    status.stop_reason = (uint8_t)reason;
}

static void begin_straight_stop(uint32_t now_ms)
{
    wheel_io_status_t wheel;
    wheel_io_get_status(&wheel);
    const float mm_per_rpm = CHASSIS_PI * CHASSIS_WHEEL_DIAMETER_MM / 60.0f;
    float current_v =
        0.5f * (wheel.speed[0].effective_rpm + wheel.speed[1].effective_rpm) * mm_per_rpm;
    const float target_v = straight_target_v_mm_s;
    if (target_v > 0.0f)
    {
        if (current_v < 0.0f) { current_v = 0.0f; }
        if (current_v > target_v) { current_v = target_v; }
    }
    else if (target_v < 0.0f)
    {
        if (current_v > 0.0f) { current_v = 0.0f; }
        if (current_v < target_v) { current_v = target_v; }
    }
    else
    {
        current_v = 0.0f;
    }
    straight_stopping = true;
    stop_started_ms = now_ms;
    straight_stop_v_mm_s = current_v;
}

static void update_heading_status(const heading_status_t *heading)
{
    status.yaw_deg = heading->yaw_rad * CHASSIS_RAD_TO_DEG;
    status.yaw_error_deg = (status.target_yaw_deg - status.yaw_deg);
    status.yaw_rate_dps = heading->yaw_rate_rad_s * CHASSIS_RAD_TO_DEG;
    status.imu_valid = heading->valid;
}

static void update_push_metrics(void)
{
    if (!push_tracking)
    {
        return;
    }
    wheel_io_status_t wheel;
    wheel_io_get_status(&wheel);
    const int64_t counts = ((wheel.encoder.total_left - push_start_left) +
                            (wheel.encoder.total_right - push_start_right)) / 2;
    const float total_mm = fabsf((float)counts * (CHASSIS_PI * CHASSIS_WHEEL_DIAMETER_MM) /
                                 WHEEL_ENCODER_COUNTS_PER_REV);
    taskENTER_CRITICAL();
    push_metrics.total_mm = total_mm;
    if (push_metrics.brake_triggered)
    {
        float slide = total_mm - push_metrics.trigger_actual_mm;
        if (slide < 0.0f) { slide = 0.0f; }
        push_metrics.slide_mm = slide;
    }
    if (status.mode == CHASSIS_IDLE && wheel.stopped)
    {
        push_metrics.settled = true;
        push_tracking = false;
    }
    taskEXIT_CRITICAL();
}

static void update_distance(void)
{
    wheel_io_status_t wheel;
    wheel_io_get_status(&wheel);
    const int64_t counts = ((wheel.encoder.total_left - distance_start_left) +
                            (wheel.encoder.total_right - distance_start_right)) / 2;
    status.distance_mm = (float)counts * (CHASSIS_PI * CHASSIS_WHEEL_DIAMETER_MM) /
                         WHEEL_ENCODER_COUNTS_PER_REV;
}

static bool update_targets(float v_mm_s, float omega_deg_s)
{
    chassis_wheel_targets_t targets;
    chassis_kinematics(v_mm_s, omega_deg_s * CHASSIS_DEG_TO_RAD, &targets);
    if (!wheel_io_chassis_set(targets.left_rpm, targets.right_rpm)) { return false; }
    status.left_rpm = targets.left_rpm;
    status.right_rpm = targets.right_rpm;
    status.saturated = targets.saturated;
    return true;
}

static void update_turn_status(const heading_status_t *heading, float omega_deg_s)
{
    status.target_yaw_deg = turn_control.target_rad * CHASSIS_RAD_TO_DEG;
    update_heading_status(heading);
    status.omega_deg_s = omega_deg_s;
    status.settled = turn_control.settled;
}

/* 直行与满速冲推共用保向闭环与低速防单轮过零限幅（调用方需处于临界区）。 */
static void step_heading_hold_locked(float v_cmd, const heading_status_t *heading, uint32_t now_ms)
{
    float omega = 0.0f;
    if (heading->valid && heading->fresh)
    {
        /* 起步延时内或线速度低于阈值时冻结积分。 */
        const bool integral_allowed = fabsf(v_cmd) >= CHASSIS_HOLD_I_MIN_V_MM_S &&
                                      (now_ms - started_ms) >= CHASSIS_HOLD_I_DELAY_MS;
        omega = heading_control_step(&hold_control, &hold_config, heading->yaw_rad,
                                     heading->yaw_rate_rad_s, integral_allowed, now_ms);
    }
    /* 低速收尾按当前线速度限幅纠偏角速度，防止内侧轮反向过零提前进入单轮制动甩偏。 */
    const float max_omega_for_v =
        (0.85f * fabsf(v_cmd) / (CHASSIS_TRACK_WIDTH_MM * 0.5f)) * CHASSIS_RAD_TO_DEG;
    if (omega > max_omega_for_v) { omega = max_omega_for_v; }
    else if (omega < -max_omega_for_v) { omega = -max_omega_for_v; }
    /* IMU 丢帧或失联时不掐停直行，降级为 ω=0 双轮等速闭环，恢复后无缝接管。 */
    (void)update_targets(v_cmd, omega);
    update_heading_status(heading);
    status.v_mm_s = v_cmd;
    status.omega_deg_s = omega;
    status.i_dps = hold_control.integral_dps;
    status.settled = hold_control.settled;
}

static void stop_active_motion(bool use_brake)
{
    taskENTER_CRITICAL();
    if (status.mode != CHASSIS_IDLE)
    {
        if (status.mode == CHASSIS_PUSH && !push_metrics.brake_triggered)
        {
            push_metrics.trigger_actual_mm = fabsf(status.distance_mm);
            push_metrics.brake_triggered = true;
        }
        finish_motion(CHASSIS_STOP_ABORTED, use_brake);
    }
    else if (use_brake)
    {
        wheel_io_brake_stop();
    }
    taskEXIT_CRITICAL();
}

void chassis_init(void)
{
    status = (chassis_status_t){0};
    turn_config = default_turn_config();
    hold_config = default_hold_config();
    heading_control_init(&turn_control);
    heading_control_init(&hold_control);
    started_ms = last_update_ms = duration_ms = 0U;
    distance_start_left = distance_start_right = 0;
    push_metrics = (chassis_push_metrics_t){0};
    push_start_left = push_start_right = 0;
    push_tracking = false;
    reset_straight_stop_state();
}

bool chassis_start_vw(float v_mm_s, float omega_deg_s, uint32_t duration_ms_arg)
{
    /* 命令上限来自 chassis_config.h。 */
    if (!isfinite(v_mm_s) || !isfinite(omega_deg_s) ||
        fabsf(v_mm_s) > CHASSIS_MAX_LINEAR_SPEED_MM_S ||
        fabsf(omega_deg_s) > CHASSIS_MAX_VW_OMEGA_DPS ||
        duration_ms_arg < CHASSIS_COMMAND_MIN_MS ||
        duration_ms_arg > CHASSIS_COMMAND_MAX_MS)
    {
        return false;
    }
    chassis_wheel_targets_t targets;
    chassis_kinematics(v_mm_s, omega_deg_s * CHASSIS_DEG_TO_RAD, &targets);

    taskENTER_CRITICAL();
    if (!wheel_io_chassis_set(targets.left_rpm, targets.right_rpm))
    {
        taskEXIT_CRITICAL();
        return false;
    }
    started_ms = last_update_ms = osKernelGetTickCount();
    duration_ms = duration_ms_arg;
    push_tracking = false;
    reset_straight_stop_state();
    status = (chassis_status_t){.mode = CHASSIS_VW,
                                .v_mm_s = v_mm_s,
                                .omega_deg_s = omega_deg_s,
                                .left_rpm = targets.left_rpm,
                                .right_rpm = targets.right_rpm,
                                .remaining_ms = duration_ms,
                                .saturated = targets.saturated};
    taskEXIT_CRITICAL();
    return true;
}

bool chassis_start_turn(float relative_deg)
{
    /* 转向角度上限 360°。 */
    if (!isfinite(relative_deg) || fabsf(relative_deg) < 0.1f ||
        fabsf(relative_deg) > 360.0f)
    {
        return false;
    }
    heading_status_t heading;
    heading_get_status(&heading);
    if (!heading.valid) { return false; }

    chassis_wheel_targets_t targets;
    chassis_kinematics(0.0f, 0.0f, &targets);
    const float target_rad = heading.yaw_rad + relative_deg * CHASSIS_DEG_TO_RAD;

    taskENTER_CRITICAL();
    if (!wheel_io_chassis_set(targets.left_rpm, targets.right_rpm))
    {
        taskEXIT_CRITICAL();
        return false;
    }
    const uint32_t now_ms = osKernelGetTickCount();
    started_ms = last_update_ms = now_ms;
    duration_ms = CHASSIS_TURN_TIMEOUT_MS;
    push_tracking = false;
    reset_straight_stop_state();
    heading_control_start(&turn_control, target_rad, now_ms);
    status = (chassis_status_t){.mode = CHASSIS_TURN,
                                .left_rpm = targets.left_rpm,
                                .right_rpm = targets.right_rpm,
                                .target_yaw_deg = target_rad * CHASSIS_RAD_TO_DEG,
                                .remaining_ms = duration_ms,
                                .saturated = targets.saturated};
    update_turn_status(&heading, 0.0f);
    taskEXIT_CRITICAL();
    return true;
}

bool chassis_start_straight(float v_mm_s, uint32_t duration_ms_arg, float distance_mm)
{
    /* 直行线速度上限来自 chassis_config.h，可选里程上限 10000 mm。 */
    if (!isfinite(v_mm_s) || fabsf(v_mm_s) > CHASSIS_MAX_LINEAR_SPEED_MM_S ||
        duration_ms_arg < CHASSIS_COMMAND_MIN_MS ||
        duration_ms_arg > CHASSIS_COMMAND_MAX_MS || !isfinite(distance_mm) ||
        distance_mm < 0.0f || distance_mm > 10000.0f)
    {
        return false;
    }
    heading_status_t heading;
    heading_get_status(&heading);
    if (!heading.valid) { return false; }

    wheel_io_status_t wheel;
    wheel_io_get_status(&wheel);
    chassis_wheel_targets_t targets;
    chassis_kinematics(v_mm_s, 0.0f, &targets);

    taskENTER_CRITICAL();
    if (!wheel_io_chassis_set(targets.left_rpm, targets.right_rpm))
    {
        taskEXIT_CRITICAL();
        return false;
    }
    const uint32_t now_ms = osKernelGetTickCount();
    started_ms = last_update_ms = now_ms;
    duration_ms = duration_ms_arg;
    push_tracking = false;
    reset_straight_stop_state();
    straight_target_v_mm_s = v_mm_s;
    heading_control_start(&hold_control, heading.yaw_rad, now_ms);
    distance_start_left = wheel.encoder.total_left;
    distance_start_right = wheel.encoder.total_right;
    status = (chassis_status_t){.mode = CHASSIS_STRAIGHT,
                                .v_mm_s = v_mm_s,
                                .left_rpm = targets.left_rpm,
                                .right_rpm = targets.right_rpm,
                                .target_yaw_deg = heading.yaw_rad * CHASSIS_RAD_TO_DEG,
                                .distance_target_mm = distance_mm,
                                .remaining_ms = duration_ms,
                                .saturated = targets.saturated};
    update_heading_status(&heading);
    taskEXIT_CRITICAL();
    return true;
}

bool chassis_start_push(float v_mm_s, uint32_t duration_ms_arg, float trigger_distance_mm)
{
    /* 满速冲推必须指定正向速度与有限触发里程，严禁无里程限制狂奔。 */
    if (!isfinite(v_mm_s) || v_mm_s <= 0.0f || v_mm_s > CHASSIS_PUSH_MAX_SPEED_MM_S ||
        duration_ms_arg < CHASSIS_COMMAND_MIN_MS ||
        duration_ms_arg > CHASSIS_COMMAND_MAX_MS || !isfinite(trigger_distance_mm) ||
        trigger_distance_mm <= 0.0f || trigger_distance_mm > CHASSIS_PUSH_MAX_DISTANCE_MM)
    {
        return false;
    }
    heading_status_t heading;
    heading_get_status(&heading);
    if (!heading.valid) { return false; }

    wheel_io_status_t wheel;
    wheel_io_get_status(&wheel);
    chassis_wheel_targets_t targets;
    chassis_kinematics(v_mm_s, 0.0f, &targets);

    taskENTER_CRITICAL();
    /* 仅允许从空闲或直行巡航（如 H2 V_ALIGN 220 mm/s）无缝切入满速冲推。 */
    if (status.mode != CHASSIS_IDLE && status.mode != CHASSIS_STRAIGHT)
    {
        taskEXIT_CRITICAL();
        return false;
    }
    if (!wheel_io_chassis_set(targets.left_rpm, targets.right_rpm))
    {
        taskEXIT_CRITICAL();
        return false;
    }
    const uint32_t now_ms = osKernelGetTickCount();
    started_ms = last_update_ms = now_ms;
    duration_ms = duration_ms_arg;
    reset_straight_stop_state();
    straight_target_v_mm_s = v_mm_s;
    heading_control_start(&hold_control, heading.yaw_rad, now_ms);
    distance_start_left = wheel.encoder.total_left;
    distance_start_right = wheel.encoder.total_right;
    push_start_left = distance_start_left;
    push_start_right = distance_start_right;
    push_tracking = true;
    push_metrics = (chassis_push_metrics_t){.valid = true,
                                            .brake_triggered = false,
                                            .settled = false,
                                            .cmd_v_mm_s = v_mm_s,
                                            .target_trigger_mm = trigger_distance_mm};
    status = (chassis_status_t){.mode = CHASSIS_PUSH,
                                .v_mm_s = v_mm_s,
                                .left_rpm = targets.left_rpm,
                                .right_rpm = targets.right_rpm,
                                .target_yaw_deg = heading.yaw_rad * CHASSIS_RAD_TO_DEG,
                                .distance_target_mm = trigger_distance_mm,
                                .remaining_ms = duration_ms,
                                .saturated = targets.saturated};
    update_heading_status(&heading);
    taskEXIT_CRITICAL();
    return true;
}

void chassis_stop(void)
{
    stop_active_motion(false);
}

void chassis_brake_stop(void)
{
    stop_active_motion(true);
}

void chassis_step(uint32_t now_ms)
{
    taskENTER_CRITICAL();
    const chassis_mode_t mode = status.mode;
    taskEXIT_CRITICAL();

    if (mode == CHASSIS_IDLE)
    {
        update_push_metrics();
        return;
    }
    if (!wheel_io_chassis_claimed())
    {
        taskENTER_CRITICAL();
        reset_straight_stop_state();
        status = (chassis_status_t){0};
        taskEXIT_CRITICAL();
        update_push_metrics();
        return;
    }

    /* 满速冲推在 100 Hz (10 ms) 满频检查触发里程，将制动触发抖动较 20 ms 周期减半。 */
    if (mode == CHASSIS_PUSH)
    {
        bool push_ended = false;
        taskENTER_CRITICAL();
        if (status.mode == CHASSIS_PUSH)
        {
            update_distance();
            const uint32_t push_elapsed = elapsed_ms_safe(now_ms, started_ms);
            if (fabsf(status.distance_mm) >= status.distance_target_mm)
            {
                push_metrics.trigger_actual_mm = fabsf(status.distance_mm);
                push_metrics.brake_triggered = true;
                finish_motion(CHASSIS_STOP_DONE, true);
                push_ended = true;
            }
            else if (push_elapsed >= duration_ms)
            {
                push_metrics.trigger_actual_mm = fabsf(status.distance_mm);
                push_metrics.brake_triggered = true;
                finish_motion(CHASSIS_STOP_TIMEOUT, true);
                push_ended = true;
            }
            else
            {
                status.remaining_ms = duration_ms - push_elapsed;
            }
        }
        else
        {
            push_ended = true;
        }
        taskEXIT_CRITICAL();
        update_push_metrics();
        if (push_ended)
        {
            return;
        }
    }

    uint32_t dt_ms = 0U;
    chassis_mode_t active_mode = CHASSIS_IDLE;
    bool need_heading = false;
    taskENTER_CRITICAL();
    active_mode = status.mode;
    if (active_mode == CHASSIS_IDLE)
    {
        taskEXIT_CRITICAL();
        return;
    }
    if (active_mode != CHASSIS_PUSH)
    {
        const uint32_t elapsed = elapsed_ms_safe(now_ms, started_ms);
        if (elapsed >= duration_ms)
        {
            if (active_mode == CHASSIS_STRAIGHT)
            {
                if (!straight_stopping)
                {
                    straight_timed_out = (status.distance_target_mm > 0.0f);
                    begin_straight_stop(now_ms);
                }
            }
            else
            {
                finish_motion(active_mode == CHASSIS_TURN ? CHASSIS_STOP_TIMEOUT : CHASSIS_STOP_DONE,
                              false);
                taskEXIT_CRITICAL();
                return;
            }
        }
        status.remaining_ms = elapsed < duration_ms ? duration_ms - elapsed : 0U;
    }
    /* 底盘控制周期 20 ms。 */
    dt_ms = elapsed_ms_safe(now_ms, last_update_ms);
    if (dt_ms < 20U)
    {
        taskEXIT_CRITICAL();
        return;
    }
    last_update_ms = now_ms;

    if (active_mode == CHASSIS_VW)
    {
        (void)update_targets(status.v_mm_s, status.omega_deg_s);
        taskEXIT_CRITICAL();
        return;
    }
    need_heading = true;
    taskEXIT_CRITICAL();

    heading_status_t heading;
    if (need_heading)
    {
        heading_get_status(&heading);
    }

    taskENTER_CRITICAL();
    active_mode = status.mode;
    if (active_mode == CHASSIS_TURN)
    {
        if (!heading.valid)
        {
            finish_motion(CHASSIS_STOP_FAULT, false);
            taskEXIT_CRITICAL();
            return;
        }
        if (!heading.fresh)
        {
            /* 短时丢帧宽限期内暂停角速度并等待恢复，避免颠簸误掐停转向。 */
            (void)update_targets(0.0f, 0.0f);
            update_turn_status(&heading, 0.0f);
            taskEXIT_CRITICAL();
            return;
        }
        const float omega = heading_control_step(&turn_control, &turn_config, heading.yaw_rad,
                                                 heading.yaw_rate_rad_s, false, now_ms);
        (void)update_targets(0.0f, omega);
        update_turn_status(&heading, omega);
        if (turn_control.settled)
        {
            finish_motion(CHASSIS_STOP_DONE, false);
        }
        taskEXIT_CRITICAL();
        return;
    }

    if (active_mode == CHASSIS_STRAIGHT)
    {
        update_distance();
        float v_cmd = straight_target_v_mm_s;
        if (straight_stopping)
        {
            const chassis_stop_reason_t stop_code =
                straight_timed_out ? CHASSIS_STOP_TIMEOUT : CHASSIS_STOP_DONE;
            if (elapsed_ms_safe(now_ms, stop_started_ms) >= CHASSIS_STRAIGHT_STOP_TIMEOUT_MS)
            {
                finish_motion(stop_code, true);
                taskEXIT_CRITICAL();
                return;
            }
            const float clamped_dt_ms = dt_ms > 100U ? 100.0f : (float)dt_ms;
            const float step_v = CHASSIS_STRAIGHT_DECEL_MM_S2 * clamped_dt_ms * 0.001f;
            if (fabsf(straight_stop_v_mm_s) <= step_v)
            {
                straight_stop_v_mm_s = 0.0f;
            }
            else if (straight_stop_v_mm_s > 0.0f)
            {
                straight_stop_v_mm_s -= step_v;
            }
            else
            {
                straight_stop_v_mm_s += step_v;
            }
            if (fabsf(straight_stop_v_mm_s) <= CHASSIS_STRAIGHT_STOP_V_MM_S)
            {
                finish_motion(stop_code, true);
                taskEXIT_CRITICAL();
                return;
            }
            v_cmd = straight_stop_v_mm_s;
        }
        else if (status.distance_target_mm > 0.0f)
        {
            const float remaining = status.distance_target_mm - fabsf(status.distance_mm);
            if (remaining <= 0.0f)
            {
                finish_motion(CHASSIS_STOP_DONE, true);
                taskEXIT_CRITICAL();
                return;
            }
            /* 带里程时按配置减速度提前减速，避免末端过冲。 */
            const float allowed = sqrtf(2.0f * CHASSIS_STRAIGHT_DECEL_MM_S2 * remaining);
            if (fabsf(v_cmd) > allowed) { v_cmd = v_cmd > 0.0f ? allowed : -allowed; }
        }
        step_heading_hold_locked(v_cmd, &heading, now_ms);
        taskEXIT_CRITICAL();
        return;
    }

    if (active_mode == CHASSIS_PUSH)
    {
        step_heading_hold_locked(straight_target_v_mm_s, &heading, now_ms);
    }
    taskEXIT_CRITICAL();
}

void chassis_get_status(chassis_status_t *out)
{
    taskENTER_CRITICAL();
    *out = status;
    taskEXIT_CRITICAL();
}

void chassis_get_push_metrics(chassis_push_metrics_t *out)
{
    if (out == NULL) { return; }
    taskENTER_CRITICAL();
    *out = push_metrics;
    taskEXIT_CRITICAL();
}

bool chassis_set_turn_config(const chassis_turn_config_t *config)
{
    if (!heading_control_config_valid(config)) { return false; }
    taskENTER_CRITICAL();
    /* 禁止在底盘运行期间热改转向环参数，避免扰动在用控制环路。 */
    if (status.mode != CHASSIS_IDLE)
    {
        taskEXIT_CRITICAL();
        return false;
    }
    turn_config = *config;
    taskEXIT_CRITICAL();
    return true;
}

bool chassis_set_hold_config(const chassis_hold_config_t *config)
{
    if (!heading_control_config_valid(config)) { return false; }
    taskENTER_CRITICAL();
    /* 禁止在底盘运行期间热改保向环参数，避免扰动在用控制环路。 */
    if (status.mode != CHASSIS_IDLE)
    {
        taskEXIT_CRITICAL();
        return false;
    }
    hold_config = *config;
    taskEXIT_CRITICAL();
    return true;
}

void chassis_get_turn_config(chassis_turn_config_t *config)
{
    taskENTER_CRITICAL();
    *config = turn_config;
    taskEXIT_CRITICAL();
}

void chassis_get_hold_config(chassis_hold_config_t *config)
{
    taskENTER_CRITICAL();
    *config = hold_config;
    taskEXIT_CRITICAL();
}
