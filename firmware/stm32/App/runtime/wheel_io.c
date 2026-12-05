#include "wheel_io.h"

#include "bsp/time_us.h"
#include "config/wheel_config.h"
#include "main.h"

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

#include <math.h>
#include <string.h>



_Static_assert(WHEEL_SPEED_SAMPLE_PERIOD_MS % WHEEL_SAMPLE_PERIOD_MS == 0U,
               "Speed sampling period must be a multiple of the control period");
_Static_assert(WHEEL_SPEED_SAMPLE_PERIOD_MS >= WHEEL_SAMPLE_PERIOD_MS,
               "Speed sampling period must be at least one control period");

#define WHEEL_SPEED_WINDOW_SLOTS (WHEEL_SPEED_SAMPLE_PERIOD_MS / WHEEL_SAMPLE_PERIOD_MS)
#define WHEEL_STOP_QUIET_US 100000U

static uint32_t clamp_u32(uint32_t value, uint32_t low, uint32_t high)
{
    if (value < low) { return low; }
    if (value > high) { return high; }
    return value;
}

typedef struct
{
    int16_t left, right;
    uint32_t issued_ms, duration_ms;
} drive_request_t;

static drive_request_t request;
static bool stop_pending, brake_stop_pending, session_claimed, speed_target_pending;
static uint32_t previous_ms, previous_us;
static int32_t speed_window_counts[2][WHEEL_SPEED_WINDOW_SLOTS];
static uint32_t speed_window_dt_us[WHEEL_SPEED_WINDOW_SLOTS];
static int32_t speed_window_sum[2];
static uint32_t speed_window_dt_sum;
static uint8_t speed_window_index;
static float measured_rpm[2];
static float pending_targets[2];
static wheel_speed_t controllers[2];
static float targets[2];
static float chassis_targets[2];
static bool chassis_claimed;
static uint32_t stop_quiet_us;
static uint32_t stop_quiet_counts[2];
static bool stop_quiet_latched;
static wheel_io_status_t published;

static void reset_stop_quiet_locked(void)
{
    stop_quiet_us = 0U;
    stop_quiet_counts[0] = 0U;
    stop_quiet_counts[1] = 0U;
    stop_quiet_latched = false;
    published.stopped = false;
}

static bool compute_is_stopped_locked(void)
{
    return published.ready && published.stopped && !stop_pending && !brake_stop_pending &&
           !session_claimed && !chassis_claimed && !speed_target_pending;
}

bool wheel_io_init(uint32_t now_ms)
{
    request = (drive_request_t){0};
    published = (wheel_io_status_t){0};
    stop_pending = brake_stop_pending = session_claimed = speed_target_pending = false;
    chassis_claimed = false;
    chassis_targets[0] = chassis_targets[1] = 0.0f;
    pending_targets[0] = pending_targets[1] = 0.0f;
    targets[0] = targets[1] = 0.0f;
    for (unsigned i = 0; i < 2U; i++)
    {
        wheel_speed_reset(&controllers[i]);
    }
    previous_ms = now_ms;
    previous_us = time_us_now();
    motor_init(now_ms);
    if (!encoder_init()) { return false; }
    memset(speed_window_counts, 0, sizeof(speed_window_counts));
    memset(speed_window_dt_us, 0, sizeof(speed_window_dt_us));
    speed_window_sum[0] = speed_window_sum[1] = 0;
    speed_window_dt_sum = 0U;
    speed_window_index = 0U;
    measured_rpm[0] = measured_rpm[1] = 0.0f;
    stop_quiet_us = 0U;
    stop_quiet_counts[0] = stop_quiet_counts[1] = 0U;
    stop_quiet_latched = false;
    published.ready = true;
    return true;
}

bool wheel_io_request(int16_t left, int16_t right, uint32_t duration_ms)
{
    if (left < -WHEEL_COMMAND_MAX_DUTY || left > WHEEL_COMMAND_MAX_DUTY ||
        right < -WHEEL_COMMAND_MAX_DUTY || right > WHEEL_COMMAND_MAX_DUTY ||
        duration_ms < WHEEL_SAMPLE_PERIOD_MS || duration_ms > WHEEL_COMMAND_MAX_DURATION_MS)
    {
        return false;
    }
    taskENTER_CRITICAL();
    const bool accepted = published.ready && !stop_pending && !brake_stop_pending &&
                          !session_claimed && !chassis_claimed;
    if (accepted)
    {
        request = (drive_request_t){left, right, osKernelGetTickCount(), duration_ms};
        if (left != 0 || right != 0)
        {
            reset_stop_quiet_locked();
        }
    }
    taskEXIT_CRITICAL();
    return accepted;
}

void wheel_io_stop(void)
{
    taskENTER_CRITICAL();
    request = (drive_request_t){0};
    stop_pending = true;
    brake_stop_pending = false;
    chassis_claimed = false;
    chassis_targets[0] = chassis_targets[1] = 0.0f;
    speed_target_pending = false;
    taskEXIT_CRITICAL();
}

void wheel_io_brake_stop(void)
{
    taskENTER_CRITICAL();
    request = (drive_request_t){0};
    stop_pending = false;
    brake_stop_pending = true;
    session_claimed = true;
    chassis_claimed = false;
    chassis_targets[0] = chassis_targets[1] = 0.0f;
    speed_target_pending = false;
    taskEXIT_CRITICAL();
}

bool wheel_io_speed_target(float left_rpm, float right_rpm)
{
    if (!isfinite(left_rpm) || !isfinite(right_rpm) ||
        left_rpm < WHEEL_TARGET_MIN_RPM || left_rpm > WHEEL_TARGET_MAX_RPM ||
        right_rpm < WHEEL_TARGET_MIN_RPM || right_rpm > WHEEL_TARGET_MAX_RPM)
    {
        return false;
    }
    taskENTER_CRITICAL();
    bool accepted = published.ready && !stop_pending && !brake_stop_pending &&
                    !chassis_claimed && !speed_target_pending;
    const uint32_t age = osKernelGetTickCount() - request.issued_ms;
    accepted = accepted && (session_claimed ||
               (age >= request.duration_ms && published.remaining_ms == 0U &&
                published.motor.phase_left == MOTOR_OFF &&
                published.motor.phase_right == MOTOR_OFF));
    if (accepted)
    {
        pending_targets[0] = left_rpm;
        pending_targets[1] = right_rpm;
        speed_target_pending = true;
        if (left_rpm != 0.0f || right_rpm != 0.0f)
        {
            session_claimed = true;
            reset_stop_quiet_locked();
        }
    }
    taskEXIT_CRITICAL();
    return accepted;
}

bool wheel_io_chassis_set(float left_rpm, float right_rpm)
{
    taskENTER_CRITICAL();
    bool accepted = published.ready && !stop_pending && !brake_stop_pending;
    if (!chassis_claimed)
    {
        const uint32_t age = osKernelGetTickCount() - request.issued_ms;
        accepted = accepted && !session_claimed && !speed_target_pending &&
                   age >= request.duration_ms && published.remaining_ms == 0U &&
                   published.motor.phase_left == MOTOR_OFF &&
                   published.motor.phase_right == MOTOR_OFF;
    }
    if (accepted)
    {
        chassis_claimed = true;
        chassis_targets[0] = left_rpm;
        chassis_targets[1] = right_rpm;
        if (left_rpm != 0.0f || right_rpm != 0.0f)
        {
            reset_stop_quiet_locked();
        }
    }
    taskEXIT_CRITICAL();
    return accepted;
}

bool wheel_io_chassis_claimed(void)
{
    taskENTER_CRITICAL();
    const bool claimed = chassis_claimed;
    taskEXIT_CRITICAL();
    return claimed;
}

static void clear_motion_state(wheel_io_status_t *next, bool clear_request)
{
    targets[0] = targets[1] = 0.0f;
    wheel_speed_reset(&controllers[0]);
    wheel_speed_reset(&controllers[1]);
    next->speed_running = false;
    next->remaining_ms = 0U;
    next->requested_left = next->requested_right = 0;
    next->session = false;
    next->selected = 0U;
    taskENTER_CRITICAL();
    session_claimed = false;
    chassis_claimed = false;
    chassis_targets[0] = chassis_targets[1] = 0.0f;
    if (clear_request) { request = (drive_request_t){0}; }
    speed_target_pending = false;
    taskEXIT_CRITICAL();
}

void wheel_io_step(uint32_t now_ms, bool delay_error)
{
    const uint32_t sample_us = time_us_now();
    const uint32_t dt_us = sample_us - previous_us;
    previous_us = sample_us;
    wheel_io_status_t next = published;
    next.sample_ms = now_ms;
    next.interval_ms = now_ms - previous_ms;
    previous_ms = now_ms;
    next.dt_us = dt_us;
    /* 偶发周期抖动仅限幅步长并计数告警，绝不永久锁死电机输出。 */
    if (delay_error || next.interval_ms > 2U * WHEEL_SAMPLE_PERIOD_MS ||
        dt_us < WHEEL_CONTROL_DT_MIN_US || dt_us > WHEEL_CONTROL_DT_MAX_US)
    {
        next.timing_warn_count++;
    }
    const uint32_t control_dt_us =
        clamp_u32(dt_us, WHEEL_CONTROL_DT_MIN_US, WHEEL_CONTROL_DT_MAX_US);
    const uint32_t speed_dt_us =
        clamp_u32(dt_us, WHEEL_CONTROL_DT_MIN_US, WHEEL_SPEED_DT_MAX_US);

    encoder_sample(&next.encoder);
    /* 按配置窗口宽度滚动统计编码器增量；10 ms 窗口即单周期实时测速。 */
    speed_window_dt_sum -= speed_window_dt_us[speed_window_index];
    speed_window_sum[0] -= speed_window_counts[0][speed_window_index];
    speed_window_sum[1] -= speed_window_counts[1][speed_window_index];
    speed_window_dt_us[speed_window_index] = speed_dt_us;
    speed_window_counts[0][speed_window_index] = next.encoder.delta_left;
    speed_window_counts[1][speed_window_index] = next.encoder.delta_right;
    speed_window_dt_sum += speed_dt_us;
    speed_window_sum[0] += next.encoder.delta_left;
    speed_window_sum[1] += next.encoder.delta_right;
    speed_window_index = (uint8_t)((speed_window_index + 1U) % WHEEL_SPEED_WINDOW_SLOTS);
    /* 一阶低通按限幅后的单步间隔计算系数，保证物理时间常数稳定为 TAU。 */
    const float alpha = (float)control_dt_us / (WHEEL_SPEED_FILTER_TAU_US + (float)control_dt_us);
    for (unsigned i = 0; i < 2U; i++)
    {
        const float raw_rpm = wheel_speed_measure_rpm(speed_window_sum[i], speed_window_dt_sum);
        measured_rpm[i] += alpha * (raw_rpm - measured_rpm[i]);
    }

    taskENTER_CRITICAL();
    const bool guard_recovered = motor_guard_recover(now_ms);
    next.guard_trip_count = motor_guard_trip_count();
    bool stopped = stop_pending;
    const bool brake_stop = !stopped && brake_stop_pending;
    stop_pending = false;
    brake_stop_pending = false;
    const drive_request_t command = request;
    const bool has_target = !stopped && !brake_stop && speed_target_pending;
    float new_targets[2] = {0.0f, 0.0f};
    if (has_target)
    {
        speed_target_pending = false;
        new_targets[0] = pending_targets[0];
        new_targets[1] = pending_targets[1];
    }
    taskEXIT_CRITICAL();

    next.fault = false;
    if (guard_recovered)
    {
        /* 守护临时切断后清零速度环状态，下一拍经唤醒时序平滑恢复输出。 */
        wheel_speed_reset(&controllers[0]);
        wheel_speed_reset(&controllers[1]);
    }
    if (stopped)
    {
        clear_motion_state(&next, false);
        next.stop_reason = 4U;
    }
    else if (brake_stop)
    {
        /* 双轮同步切入零速短路电制动，避免双低高阻滑行导致停机甩偏。 */
        targets[0] = targets[1] = 0.0f;
        wheel_speed_enter_brake(&controllers[0]);
        wheel_speed_enter_brake(&controllers[1]);
        next.selected = 3U;
        next.session = true;
        next.speed_running = true;
        next.remaining_ms = 0U;
        next.stop_reason = 1U;
    }
    else if (has_target)
    {
        /* 目标归零时保持 session，由速度环按斜坡减速后再释放占用。 */
        targets[0] = new_targets[0];
        targets[1] = new_targets[1];
        if (targets[0] != 0.0f || targets[1] != 0.0f)
        {
            next.session = true;
            next.speed_running = true;
            next.stop_reason = 0U;
            if (targets[0] != 0.0f) { next.selected |= 1U; }
            if (targets[1] != 0.0f) { next.selected |= 2U; }
        }
    }

    if (!stopped && chassis_claimed)
    {
        targets[0] = chassis_targets[0];
        targets[1] = chassis_targets[1];
        next.selected = 3U;
        next.session = true;
        next.speed_running = true;
        next.stop_reason = 0U;
    }

    bool brakes[2] = {false, false};
    if (!stopped && next.session && next.speed_running)
    {
        const int32_t delta[2] = {next.encoder.delta_left, next.encoder.delta_right};
        for (unsigned i = 0; i < 2U; i++)
        {
            if (next.selected & (1U << i))
            {
                wheel_speed_step(&controllers[i], targets[i], measured_rpm[i], delta[i],
                                 control_dt_us);
            }
            brakes[i] = controllers[i].phase != WHEEL_SPEED_OFF;
        }
        next.requested_left = controllers[0].requested;
        next.requested_right = controllers[1].requested;
        if (!chassis_claimed && targets[0] == 0.0f && targets[1] == 0.0f &&
            controllers[0].phase == WHEEL_SPEED_OFF && controllers[1].phase == WHEEL_SPEED_OFF)
        {
            next.speed_running = false;
            next.session = false;
            next.selected = 0U;
            taskENTER_CRITICAL();
            session_claimed = false;
            taskEXIT_CRITICAL();
        }
    }
    else if (!stopped && !next.session && !chassis_claimed)
    {
        const uint32_t age = now_ms - command.issued_ms;
        const bool active = age < command.duration_ms;
        next.remaining_ms = active ? command.duration_ms - age : 0U;
        next.requested_left = active ? command.left : 0;
        next.requested_right = active ? command.right : 0;
    }
    else
    {
        next.requested_left = next.requested_right = 0;
        next.remaining_ms = 0U;
    }

    taskENTER_CRITICAL();
    if (next.requested_left || next.requested_right || brakes[0] || brakes[1])
    {
        motor_guard_begin(HAL_GetTick());
    }
    const bool ok = next.session && next.speed_running
                        ? motor_update_with_brake(next.requested_left, next.requested_right,
                                                  brakes[0], brakes[1], now_ms)
                        : motor_update(next.requested_left, next.requested_right, now_ms);
    motor_get_status(&next.motor);
    taskEXIT_CRITICAL();

    if (!ok)
    {
        /* 输出驱动偶发失败时不锁死整车，仅重置控制器并在后续周期自动重试。 */
        next.motor_error_count++;
        wheel_speed_reset(&controllers[0]);
        wheel_speed_reset(&controllers[1]);
    }
    else if (next.speed_running)
    {
        wheel_speed_feedback_output(&controllers[0], next.motor.applied_left, control_dt_us);
        wheel_speed_feedback_output(&controllers[1], next.motor.applied_right, control_dt_us);
    }

    for (unsigned i = 0; i < 2U; i++)
    {
        if (!next.speed_running || !(next.selected & (1U << i)))
        {
            controllers[i].feedback_rpm = measured_rpm[i];
        }
    }
    next.speed[0] = controllers[0];
    next.speed[1] = controllers[1];
    next.target_rpm[0] = targets[0];
    next.target_rpm[1] = targets[1];

    /* 维护独立于电制动阶段的真实静止窗口：无主动驱动且双轮连续 100 ms 静止才置位 stopped。 */
    const bool active_drive =
        next.requested_left != 0 || next.requested_right != 0 ||
        next.motor.applied_left != 0 || next.motor.applied_right != 0 ||
        (next.session && (targets[0] != 0.0f || targets[1] != 0.0f));
    const bool motor_or_brake_active =
        (next.session && next.speed_running) ||
        next.motor.phase_left != MOTOR_OFF || next.motor.phase_right != MOTOR_OFF;
    const uint32_t mag_left = next.encoder.delta_left < 0
                                  ? (uint32_t)(-(int64_t)next.encoder.delta_left)
                                  : (uint32_t)next.encoder.delta_left;
    const uint32_t mag_right = next.encoder.delta_right < 0
                                   ? (uint32_t)(-(int64_t)next.encoder.delta_right)
                                   : (uint32_t)next.encoder.delta_right;
    taskENTER_CRITICAL();
    if (active_drive ||
        mag_left > WHEEL_BRAKE_QUIET_STEP_COUNTS ||
        mag_right > WHEEL_BRAKE_QUIET_STEP_COUNTS ||
        stop_quiet_counts[0] + mag_left > WHEEL_BRAKE_QUIET_TOTAL_COUNTS ||
        stop_quiet_counts[1] + mag_right > WHEEL_BRAKE_QUIET_TOTAL_COUNTS)
    {
        stop_quiet_us = 0U;
        stop_quiet_counts[0] = 0U;
        stop_quiet_counts[1] = 0U;
        stop_quiet_latched = false;
    }
    else
    {
        stop_quiet_counts[0] += mag_left;
        stop_quiet_counts[1] += mag_right;
        stop_quiet_us += control_dt_us;
        if (stop_quiet_us >= WHEEL_STOP_QUIET_US)
        {
            stop_quiet_latched = true;
            /* 进入下一轮 100 ms 滚动检验，既维持已停稳态又能及时检出持续低速蠕动。 */
            stop_quiet_us = 0U;
            stop_quiet_counts[0] = 0U;
            stop_quiet_counts[1] = 0U;
        }
    }
    next.stopped = stop_quiet_latched && !active_drive && !motor_or_brake_active;
    published = next;
    taskEXIT_CRITICAL();
}

bool wheel_io_is_stopped(void)
{
    taskENTER_CRITICAL();
    const bool is_stopped = compute_is_stopped_locked();
    taskEXIT_CRITICAL();
    return is_stopped;
}

void wheel_io_get_status(wheel_io_status_t *status)
{
    taskENTER_CRITICAL();
    *status = published;
    status->session_claimed = session_claimed;
    status->stop_pending = stop_pending;
    status->guard_trip_count = motor_guard_trip_count();
    status->stopped = compute_is_stopped_locked();
    taskEXIT_CRITICAL();
}
