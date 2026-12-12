#include "runtime/chassis.h"
#include "runtime/heading.h"
#include "runtime/wheel_io.h"

#include "FreeRTOS.h"
#include "task.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint32_t tick;
static unsigned critical;
static bool claimed;
static bool braked;
static bool busy;
static bool preempt_on_outer_exit;
static float left_rpm, right_rpm;
static heading_status_t heading;
static wheel_io_status_t wheel;

void test_enter(void) { critical++; }
void test_exit(void)
{
    assert(critical != 0U);
    critical--;
    if (critical == 0U && preempt_on_outer_exit)
    {
        preempt_on_outer_exit = false;
        chassis_step(tick);
    }
}
uint32_t osKernelGetTickCount(void) { return tick; }
bool wheel_io_chassis_set(float left, float right)
{
    taskENTER_CRITICAL();
    if (busy && !claimed)
    {
        taskEXIT_CRITICAL();
        return false;
    }
    claimed = true;
    left_rpm = left;
    right_rpm = right;
    taskEXIT_CRITICAL();
    return true;
}
bool wheel_io_chassis_claimed(void) { return claimed; }
void wheel_io_stop(void) { claimed = false; }
void wheel_io_brake_stop(void)
{
    claimed = false;
    braked = true;
}
void wheel_io_get_status(wheel_io_status_t *status) { *status = wheel; }
void heading_get_status(heading_status_t *status) { *status = heading; }

int main(void)
{
    chassis_init();
    chassis_turn_config_t turn_cfg;
    chassis_hold_config_t hold_cfg;
    chassis_get_turn_config(&turn_cfg);
    chassis_get_hold_config(&hold_cfg);
    assert(heading_control_config_valid(&turn_cfg));
    assert(heading_control_config_valid(&hold_cfg));
    tick = 0U;
    memset(&wheel, 0, sizeof(wheel));
    heading = (heading_status_t){.valid = true, .fresh = true};
    assert(chassis_start_vw(100.0f, 0.0f, 100U));
    assert(claimed);
    assert(left_rpm > 28.5f && left_rpm < 29.5f);
    assert(fabsf(left_rpm - right_rpm) < 0.01f);

    chassis_status_t status;
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_VW && status.remaining_ms == 100U);

    tick = 20U;
    chassis_step(tick);
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_VW && status.remaining_ms == 80U);

    tick = 100U;
    chassis_step(tick);
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_IDLE && !claimed);

    assert(chassis_start_vw(600.0f, 180.0f, 200U));
    chassis_get_status(&status);
    assert(status.saturated);
    assert(fabsf(status.right_rpm - 235.0f) < 0.1f);
    chassis_stop();
    assert(!claimed);

    tick = 300U;
    assert(chassis_start_turn(90.0f));
    assert(claimed);
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_TURN);
    assert(fabsf(status.target_yaw_deg - 90.0f) < 0.1f);
    tick = 320U;
    chassis_step(tick);
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_TURN);
    assert(status.omega_deg_s > 0.0f);

    tick = 400U;
    assert(chassis_start_straight(100.0f, 200U, 500.0f));
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_STRAIGHT);
    assert(fabsf(status.distance_target_mm - 500.0f) < 0.1f);
    tick = 420U;
    chassis_step(tick);
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_STRAIGHT);
    assert(status.left_rpm > 0.0f);
    chassis_stop();
    assert(!claimed);

    /* 直行保向：起步 300 ms 内冻结积分，之后偏差进入积分。 */
    tick = 500U;
    heading.yaw_rad = 0.0f;
    heading.yaw_rate_rad_s = 0.0f;
    assert(chassis_start_straight(100.0f, 2000U, 0.0f));
    heading.yaw_rad = -0.0174533f; /* 偏 1°，误差进入积分区间 */
    tick = 600U;
    chassis_step(tick);
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_STRAIGHT);
    assert(status.i_dps == 0.0f);

    tick = 820U;
    chassis_step(tick);
    chassis_get_status(&status);
    assert(status.i_dps > 0.0f);
    chassis_stop();

    /* 线速度低于 30 mm/s 时冻结积分。 */
    tick = 900U;
    heading.yaw_rad = 0.0f;
    assert(chassis_start_straight(20.0f, 2000U, 0.0f));
    heading.yaw_rad = -0.0174533f;
    tick = 1300U;
    chassis_step(tick);
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_STRAIGHT);
    assert(status.i_dps == 0.0f);
    chassis_stop();

    /* 模拟 wheel_io_chassis_set 退出临界区后立即被高优先级任务抢占，不应误用旧计时判超时。 */
    tick = 20000U;
    preempt_on_outer_exit = true;
    assert(chassis_start_turn(90.0f));
    assert(!preempt_on_outer_exit);
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_TURN && claimed && status.stop_reason == 0U);
    assert(status.remaining_ms == 5000U);

    preempt_on_outer_exit = true;
    chassis_stop();
    assert(!preempt_on_outer_exit);
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_IDLE && !claimed && status.stop_reason == 4U);

    busy = true;
    assert(!chassis_start_vw(100.0f, 0.0f, 100U));
    chassis_get_status(&status);
    assert(status.stop_reason == 4U);
    assert(!chassis_start_vw(900.0f, 0.0f, 100U));
    assert(chassis_start_vw(100.0f, 0.0f, 5U) == false);

    /* 直行中 IMU 丢帧或失联：不掐停，降级为 ω=0 双轮等速闭环，恢复后无缝接管纠偏。 */
    busy = false;
    tick = 30000U;
    heading = (heading_status_t){.valid = true, .fresh = true, .yaw_rad = 0.0f};
    assert(chassis_start_straight(150.0f, 2000U, 0.0f));
    heading.fresh = false;
    heading.valid = false;
    heading.yaw_rad = -0.1f;
    tick = 30040U;
    chassis_step(tick);
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_STRAIGHT && claimed);
    assert(fabsf(status.omega_deg_s) < 1e-4f);
    assert(fabsf(status.left_rpm - status.right_rpm) < 1e-3f && status.left_rpm > 0.0f);

    heading.valid = true;
    heading.fresh = true;
    tick = 30080U;
    chassis_step(tick);
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_STRAIGHT && status.omega_deg_s > 0.0f);
    chassis_stop();

    /* 转向中短时丢帧宽限期（valid=true, fresh=false）暂停角速度但不掐停；彻底失联才停车。 */
    tick = 40000U;
    heading = (heading_status_t){.valid = true, .fresh = true, .yaw_rad = 0.0f};
    assert(chassis_start_turn(90.0f));
    heading.fresh = false;
    tick = 40040U;
    chassis_step(tick);
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_TURN && claimed && fabsf(status.omega_deg_s) < 1e-4f);

    heading.valid = false;
    tick = 40080U;
    chassis_step(tick);
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_IDLE && !claimed && status.stop_reason == 3U);

    /* 定时直行到期后进入保向平滑减速，低速段限幅纠偏角速度防单轮过零，最终同步电制动停稳。 */
    tick = 50000U;
    braked = false;
    heading = (heading_status_t){.valid = true, .fresh = true, .yaw_rad = 0.0f};
    wheel.speed[0].effective_rpm = 88.0f;
    wheel.speed[1].effective_rpm = 88.0f;
    assert(chassis_start_straight(300.0f, 500U, 0.0f));
    tick = 50500U;
    heading.yaw_rad = -0.087266f; /* 5° 航向偏角 */
    chassis_step(tick);
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_STRAIGHT && !braked);
    assert(status.left_rpm > 0.0f && status.right_rpm > 0.0f);
    for (unsigned i = 0U; i < 80U && !braked; i++)
    {
        tick += 20U;
        chassis_step(tick);
        chassis_get_status(&status);
        if (status.mode == CHASSIS_STRAIGHT)
        {
            assert(status.left_rpm > 0.0f && status.right_rpm > 0.0f);
        }
    }
    assert(braked && status.mode == CHASSIS_IDLE && status.stop_reason == 1U);

    /* 放宽后的 5000 ms 超时上限 + 主动电制动急停 chassis_brake_stop() 验证。 */
    tick = 60000U;
    braked = false;
    assert(chassis_start_straight(500.0f, 4500U, 1200.0f));
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_STRAIGHT && status.remaining_ms == 4500U);
    chassis_brake_stop();
    chassis_get_status(&status);
    assert(braked && !claimed && status.mode == CHASSIS_IDLE && status.stop_reason == 4U);

    /* 空闲态调用 chassis_brake_stop() 也应安全触发底层电制动而不改写模式。 */
    braked = false;
    chassis_brake_stop();
    assert(braked);

    /* M3 满速冲推 chassis_start_push()：校验参数拒收、从 STRAIGHT 无缝切入、不提前缓减速、
     * 10 ms 周期精确触发双高电制动，以及自动统计 trigger/slide/total 滑行距。 */
    tick = 70000U;
    braked = false;
    assert(!chassis_start_push(0.0f, 2000U, 300.0f));
    assert(!chassis_start_push(700.0f, 2000U, 300.0f));
    assert(!chassis_start_push(380.0f, 2000U, 0.0f));
    assert(!chassis_start_push(380.0f, 2000U, 1600.0f));

    /* 先以 V_ALIGN=220 mm/s 巡航，再不停车直接切入 380 mm/s 满速冲推 350 mm。 */
    const double cpm = 68000.0 / (3.14159265358979323846 * 66.3);
    wheel.encoder.total_left = 100000;
    wheel.encoder.total_right = 100000;
    wheel.stopped = false;
    heading = (heading_status_t){.valid = true, .fresh = true, .yaw_rad = 0.0f};
    assert(chassis_start_straight(220.0f, 2000U, 0.0f));
    assert(chassis_start_push(380.0f, 2000U, 350.0f));
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_PUSH && fabsf(status.v_mm_s - 380.0f) < 0.1f);

    /* 推到 340 mm（仅剩 10 mm）：20 ms 拍仍保持满速 380 mm/s（绝不提前缓减速）。 */
    wheel.encoder.total_left = 100000 + (int64_t)llround(340.0 * cpm);
    wheel.encoder.total_right = 100000 + (int64_t)llround(340.0 * cpm);
    tick = 70020U;
    chassis_step(tick);
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_PUSH && !braked && fabsf(status.v_mm_s - 380.0f) < 0.1f);

    /* 仅过 10 ms（未满 20 ms 航向拍）里程达到 351 mm：100 Hz 立即触发双高电制动！ */
    wheel.encoder.total_left = 100000 + (int64_t)llround(351.0 * cpm);
    wheel.encoder.total_right = 100000 + (int64_t)llround(351.0 * cpm);
    tick = 70030U;
    chassis_step(tick);
    chassis_get_status(&status);
    assert(braked && !claimed && status.mode == CHASSIS_IDLE && status.stop_reason == 1U);

    /* 模拟电制动滑行 54 mm 后停稳（total=405 mm），核对 push_metrics 实测滑行距。 */
    wheel.encoder.total_left = 100000 + (int64_t)llround(405.0 * cpm);
    wheel.encoder.total_right = 100000 + (int64_t)llround(405.0 * cpm);
    wheel.stopped = true;
    tick = 70130U;
    chassis_step(tick);
    chassis_push_metrics_t pm;
    chassis_get_push_metrics(&pm);
    assert(pm.valid && pm.brake_triggered && pm.settled);
    assert(fabsf(pm.trigger_actual_mm - 351.0f) < 0.5f);
    assert(fabsf(pm.slide_mm - 54.0f) < 0.5f);
    assert(fabsf(pm.total_mm - 405.0f) < 0.5f);

    /* 带目标里程直行卡滞超时（未到达 target_mm）：减速停稳后应报 stop_reason=2（超时）而非 1（正常到达）。 */
    tick = 80000U;
    braked = false;
    wheel.speed[0].effective_rpm = 40.0f;
    wheel.speed[1].effective_rpm = 40.0f;
    assert(chassis_start_straight(300.0f, 500U, 800.0f));
    tick = 80500U;
    chassis_step(tick);
    for (unsigned i = 0U; i < 80U && !braked; i++)
    {
        tick += 20U;
        chassis_step(tick);
    }
    chassis_get_status(&status);
    assert(braked && status.mode == CHASSIS_IDLE && status.stop_reason == 2U);

    /* P1-8 回归：底盘运动中禁止热改转向/保向环参数，空闲态恢复可写。 */
    tick = 90000U;
    heading = (heading_status_t){.valid = true, .fresh = true, .yaw_rad = 0.0f};
    chassis_turn_config_t tc_orig, tc_new, tc_chk;
    chassis_hold_config_t hc_orig, hc_new, hc_chk;
    chassis_get_turn_config(&tc_orig);
    chassis_get_hold_config(&hc_orig);
    tc_new = tc_orig;
    tc_new.kp = 4.2f;
    hc_new = hc_orig;
    hc_new.kp = 1.8f;
    assert(chassis_start_turn(45.0f));
    assert(!chassis_set_turn_config(&tc_new));
    assert(!chassis_set_hold_config(&hc_new));
    chassis_get_turn_config(&tc_chk);
    chassis_get_hold_config(&hc_chk);
    assert(fabsf(tc_chk.kp - tc_orig.kp) < 1e-4f && fabsf(hc_chk.kp - hc_orig.kp) < 1e-4f);
    chassis_stop();
    assert(chassis_set_turn_config(&tc_new));
    assert(chassis_set_hold_config(&hc_new));
    assert(chassis_set_turn_config(&tc_orig));
    assert(chassis_set_hold_config(&hc_orig));

    /* 实机回归：同拍内 chassis_start_turn() 跨过 1 ms 节拍导致 started_ms = tick + 1 时，
     * chassis_step(tick) 绝不得发生无符号下溢并瞬时误判 CHASSIS_STOP_TIMEOUT。 */
    tick = 95001U;
    heading = (heading_status_t){.valid = true, .fresh = true, .yaw_rad = 0.0f};
    assert(chassis_start_turn(15.0f));
    chassis_step(95000U); /* 早于 started_ms 1 ms */
    chassis_get_status(&status);
    assert(status.mode == CHASSIS_TURN && status.stop_reason == CHASSIS_STOP_NONE);
    chassis_stop();

    assert(critical == 0U);
    puts("PASS: chassis vw claim, expiry, saturation, imu fallback and rejection");
    return 0;
}
