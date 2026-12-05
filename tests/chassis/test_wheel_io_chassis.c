#include "runtime/wheel_io.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint32_t ticks, micros;
static unsigned critical;
static motor_status_t motor;
static bool tripped;
static uint32_t guard_trips;
static int32_t mock_delta_left, mock_delta_right;

void test_enter(void) { critical++; }
void test_exit(void) { assert(critical != 0U); critical--; }
uint32_t HAL_GetTick(void) { return ticks; }
uint32_t osKernelGetTickCount(void) { return ticks; }
uint32_t time_us_now(void) { return micros; }
bool encoder_init(void) { return true; }
void encoder_sample(encoder_sample_t *sample)
{
    *sample = (encoder_sample_t){.delta_left = mock_delta_left,
                                 .delta_right = mock_delta_right};
}
void motor_init(uint32_t now)
{
    (void)now;
    memset(&motor, 0, sizeof(motor));
    tripped = false;
    guard_trips = 0U;
}
void motor_stop(uint32_t now) { (void)now; memset(&motor, 0, sizeof(motor)); }
bool motor_guard_fault(void) { return tripped; }
bool motor_guard_recover(uint32_t now)
{
    if (!tripped) { return false; }
    motor_stop(now);
    tripped = false;
    return true;
}
uint32_t motor_guard_trip_count(void) { return guard_trips; }
void motor_guard_begin(uint32_t now) { (void)now; }
void motor_force_outputs_low(void) { memset(&motor, 0, sizeof(motor)); }
bool motor_update_with_brake(int16_t left, int16_t right, bool brake_left, bool brake_right,
                             uint32_t now)
{
    (void)now;
    motor.applied_left = left;
    motor.applied_right = right;
    motor.phase_left = left || brake_left ? MOTOR_RUNNING : MOTOR_OFF;
    motor.phase_right = right || brake_right ? MOTOR_RUNNING : MOTOR_OFF;
    return true;
}
bool motor_update(int16_t left, int16_t right, uint32_t now)
{
    return motor_update_with_brake(left, right, false, false, now);
}
void motor_get_status(motor_status_t *status) { *status = motor; }

static void step(void)
{
    ticks += 10U;
    micros += 10000U;
    wheel_io_step(ticks, false);
}

int main(void)
{
    assert(wheel_io_init(0U));
    assert(wheel_io_chassis_set(10.0f, 10.0f));
    step();
    assert(wheel_io_chassis_claimed());
    wheel_io_status_t status;
    wheel_io_get_status(&status);
    assert(status.session && status.motor.phase_left == MOTOR_RUNNING);
    assert(status.motor.applied_left > 0);

    assert(!wheel_io_speed_target(5.0f, 0.0f));
    assert(!wheel_io_speed_target(300.0f, 0.0f));
    assert(!wheel_io_request(50, 50, 100U));

    wheel_io_stop();
    step();
    assert(!wheel_io_chassis_claimed());
    wheel_io_get_status(&status);
    assert(status.motor.phase_left == MOTOR_OFF && status.motor.phase_right == MOTOR_OFF);

    /* 停车后可以切入闭环速度目标。 */
    assert(wheel_io_speed_target(5.0f, 5.0f));
    step();
    wheel_io_get_status(&status);
    assert(status.session && status.speed_running);
    assert(status.motor.applied_left > 0);
    wheel_io_stop();
    step();

    assert(wheel_io_request(50, 50, 100U));
    step();
    wheel_io_get_status(&status);
    assert(status.motor.applied_left == 50);

    /* MG370 68000 counts/rev 下 10 ms 实时测速 + τ=10 ms 低通（α=0.5）。 */
    wheel_io_stop();
    step();
    assert(wheel_io_init(ticks));
    mock_delta_left = 1133;   /* 113300 counts/s ≈ +99.97 RPM */
    mock_delta_right = -1133; /* -113300 counts/s ≈ -99.97 RPM */
    step();
    wheel_io_get_status(&status);
    const float rpm_step1 = status.speed[0].feedback_rpm;
    assert(rpm_step1 > 45.0f && rpm_step1 < 55.0f);
    assert(fabsf(status.speed[1].feedback_rpm + rpm_step1) < 1e-4f);

    step();
    wheel_io_get_status(&status);
    assert(status.speed[0].feedback_rpm > rpm_step1);

    for (unsigned i = 0U; i < 20U; i++)
    {
        step();
    }
    wheel_io_get_status(&status);
    const float expected_rpm = 1133.0f * 60000000.0f / (68000.0f * 10000.0f);
    assert(fabsf(status.speed[0].feedback_rpm - expected_rpm) < 0.05f);
    assert(fabsf(status.speed[1].feedback_rpm + expected_rpm) < 0.05f);

    /* 停止脉冲后滤波转速平滑回零。 */
    mock_delta_left = 0;
    mock_delta_right = 0;
    for (unsigned i = 0U; i < 25U; i++)
    {
        step();
    }
    wheel_io_get_status(&status);
    assert(fabsf(status.speed[0].feedback_rpm) < 0.05f);
    assert(fabsf(status.speed[1].feedback_rpm) < 0.05f);

    /* 双轮同步电制动：允许 GMR 微弱背隙（5 counts/拍，10 拍累计 50 <= 68），100 ms 后自动释放。 */
    assert(wheel_io_chassis_set(60.0f, 60.0f));
    step();
    wheel_io_brake_stop();
    mock_delta_left = 5;
    mock_delta_right = 5;
    step();
    wheel_io_get_status(&status);
    assert(status.speed[0].phase == WHEEL_SPEED_BRAKE &&
           status.speed[1].phase == WHEEL_SPEED_BRAKE);
    assert(status.motor.applied_left == 0 && status.motor.applied_right == 0);
    for (unsigned i = 0U; i < 10U; i++)
    {
        step();
    }
    wheel_io_get_status(&status);
    assert(status.speed[0].phase == WHEEL_SPEED_OFF && status.speed[1].phase == WHEEL_SPEED_OFF);
    assert(status.motor.phase_left == MOTOR_OFF && status.motor.phase_right == MOTOR_OFF);

    /* 制动最长保护上限（500 ms）：即使脉冲持续大于阈值也能安全退出制动。 */
    wheel_io_brake_stop();
    mock_delta_left = 40;
    mock_delta_right = 40;
    for (unsigned i = 0U; i < 55U; i++)
    {
        step();
    }
    wheel_io_get_status(&status);
    assert(status.speed[0].phase == WHEEL_SPEED_OFF && status.speed[1].phase == WHEEL_SPEED_OFF);
    /* 超时释放制动但车轮仍在滚动（delta=40 > 34），stopped 必须保持 false。 */
    assert(!wheel_io_is_stopped() && !status.stopped);

    /* 车轮真正停稳满 100 ms（10 拍 delta=0）后，wheel_io_is_stopped() 置 true。 */
    mock_delta_left = 0;
    mock_delta_right = 0;
    for (unsigned i = 0U; i < 9U; i++)
    {
        step();
        assert(!wheel_io_is_stopped());
    }
    step();
    wheel_io_get_status(&status);
    assert(wheel_io_is_stopped() && status.stopped);

    /* 外力轻推车轮（单拍 delta=40 > 34）立即清除 stopped，需再静止 100 ms 才恢复。 */
    mock_delta_left = 40;
    step();
    assert(!wheel_io_is_stopped());
    mock_delta_left = 0;
    for (unsigned i = 0U; i < 10U; i++)
    {
        step();
    }
    assert(wheel_io_is_stopped());

    /* 持续低速蠕动（10 counts/拍，7 拍累计 70 > 68）会打断停稳态且不会误判停稳。 */
    mock_delta_left = 10;
    mock_delta_right = 10;
    for (unsigned i = 0U; i < 12U; i++)
    {
        step();
    }
    assert(!wheel_io_is_stopped());
    mock_delta_left = 0;
    mock_delta_right = 0;
    for (unsigned i = 0U; i < 10U; i++)
    {
        step();
    }
    assert(wheel_io_is_stopped());

    /* 周期抖动（delay_error / dt_us=35000）仅限幅并计数，绝不永久锁死 fault。 */
    assert(wheel_io_chassis_set(20.0f, 20.0f));
    /* 下发非零驱动请求瞬间立即清零 stopped，无需等到下一拍 step。 */
    assert(!wheel_io_is_stopped());
    ticks += 35U;
    micros += 35000U;
    wheel_io_step(ticks, true);
    wheel_io_get_status(&status);
    assert(!status.fault && status.timing_warn_count == 1U);
    assert(wheel_io_chassis_claimed() && status.motor.applied_left > 0);

    /* 电机守护临时触发后，下一拍自动自恢复并继续响应驱动，不再永久锁死。 */
    tripped = true;
    guard_trips++;
    step();
    wheel_io_get_status(&status);
    assert(!tripped && !status.fault && status.guard_trip_count == 1U);
    assert(wheel_io_chassis_claimed() && status.motor.applied_left > 0);

    wheel_io_stop();
    step();
    assert(wheel_io_request(50, 50, 100U));
    step();
    wheel_io_get_status(&status);
    assert(!status.fault && status.motor.applied_left == 50);

    assert(critical == 0U);
    puts("PASS: wheel_io chassis claim, sliding-window speed, jitter and guard recovery");
    return 0;
}
