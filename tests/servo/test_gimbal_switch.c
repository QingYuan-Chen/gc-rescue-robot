#include "bsp/servo.h"
#include "runtime/gimbal_switch.h"

#include <assert.h>
#include <stdio.h>

static unsigned critical;
static servo_status_t stub_servo;
static bool fail_next_set;

void test_enter(void) { critical++; }
void test_exit(void) { assert(critical != 0U); critical--; }

void servo_get_status(servo_status_t *status)
{
    assert(status != NULL);
    *status = stub_servo;
}

bool servo_set_gimbal(servo_gimbal_pose_t pose)
{
    if (fail_next_set)
    {
        fail_next_set = false;
        return false;
    }
    switch (pose)
    {
    case SERVO_GIMBAL_OFF:
        stub_servo.gimbal_pulse_us = 0U;
        break;
    case SERVO_GIMBAL_OVERLOOK:
        stub_servo.gimbal_pulse_us = SERVO_GIMBAL_OVERLOOK_US;
        break;
    case SERVO_GIMBAL_SEARCH:
        stub_servo.gimbal_pulse_us = SERVO_GIMBAL_SEARCH_US;
        break;
    default:
        return false;
    }
    stub_servo.gimbal_pose = pose;
    stub_servo.running = (stub_servo.gimbal_pulse_us != 0U || stub_servo.gripper_pulse_us != 0U);
    return true;
}

int main(void)
{
    /* 上电复位后保持关闭且夹爪状态不受影响；若上电时 PC2 已被按住，则松开前不误触发。 */
    stub_servo = (servo_status_t){
        .gimbal_pose = SERVO_GIMBAL_OFF,
        .gripper_state = SERVO_GRIPPER_OPEN,
        .gimbal_pulse_us = 0U,
        .gripper_pulse_us = SERVO_GRIPPER_OPEN_US,
        .running = true,
    };

    uint32_t now_ms = 100U;
    gimbal_switch_init(now_ms, true);

    now_ms += 40U;
    assert(!gimbal_switch_step(now_ms, true));
    assert(stub_servo.gimbal_pose == SERVO_GIMBAL_OFF);
    assert(gimbal_switch_count() == 0U);

    /* 松开并完成 25 ms 消抖后仍不切换。 */
    now_ms += 10U;
    assert(!gimbal_switch_step(now_ms, false));
    now_ms += 25U;
    assert(!gimbal_switch_step(now_ms, false));
    assert(stub_servo.gimbal_pose == SERVO_GIMBAL_OFF);
    assert(gimbal_switch_count() == 0U);

    /* 15 ms 短毛刺不应触发。 */
    now_ms += 10U;
    assert(!gimbal_switch_step(now_ms, true));
    now_ms += 15U;
    assert(!gimbal_switch_step(now_ms, true));
    now_ms += 5U;
    assert(!gimbal_switch_step(now_ms, false));
    assert(stub_servo.gimbal_pose == SERVO_GIMBAL_OFF);
    assert(gimbal_switch_count() == 0U);

    /* 首次有效按下：OFF -> OVERLOOK（1000 μs），长按 200 ms 只触发一次且不改动夹爪。 */
    now_ms += 30U;
    assert(!gimbal_switch_step(now_ms, false));
    now_ms += 10U;
    assert(!gimbal_switch_step(now_ms, true));
    now_ms += 25U;
    assert(gimbal_switch_step(now_ms, true));
    assert(stub_servo.gimbal_pose == SERVO_GIMBAL_OVERLOOK);
    assert(stub_servo.gimbal_pulse_us == SERVO_GIMBAL_OVERLOOK_US);
    assert(stub_servo.gripper_state == SERVO_GRIPPER_OPEN);
    assert(gimbal_switch_count() == 1U);

    now_ms += 200U;
    assert(!gimbal_switch_step(now_ms, true));
    assert(stub_servo.gimbal_pose == SERVO_GIMBAL_OVERLOOK);
    assert(gimbal_switch_count() == 1U);

    /* 第二次有效按下：OVERLOOK（1000 μs）-> SEARCH（1300 μs）。 */
    now_ms += 10U;
    assert(!gimbal_switch_step(now_ms, false));
    now_ms += 25U;
    assert(!gimbal_switch_step(now_ms, false));
    now_ms += 10U;
    assert(!gimbal_switch_step(now_ms, true));
    now_ms += 25U;
    assert(gimbal_switch_step(now_ms, true));
    assert(stub_servo.gimbal_pose == SERVO_GIMBAL_SEARCH);
    assert(stub_servo.gimbal_pulse_us == SERVO_GIMBAL_SEARCH_US);
    assert(gimbal_switch_count() == 2U);

    /* 第三次有效按下：SEARCH（1300 μs）-> OVERLOOK（1000 μs）。 */
    now_ms += 10U;
    assert(!gimbal_switch_step(now_ms, false));
    now_ms += 25U;
    assert(!gimbal_switch_step(now_ms, false));
    now_ms += 10U;
    assert(!gimbal_switch_step(now_ms, true));
    now_ms += 25U;
    assert(gimbal_switch_step(now_ms, true));
    assert(stub_servo.gimbal_pose == SERVO_GIMBAL_OVERLOOK);
    assert(gimbal_switch_count() == 3U);

    /* 外部代码把云台改为 SEARCH 后，下次 PC2 依据当前实际状态直接切回 OVERLOOK。 */
    assert(servo_set_gimbal(SERVO_GIMBAL_SEARCH));
    now_ms += 10U;
    assert(!gimbal_switch_step(now_ms, false));
    now_ms += 25U;
    assert(!gimbal_switch_step(now_ms, false));
    now_ms += 10U;
    assert(!gimbal_switch_step(now_ms, true));
    now_ms += 25U;
    assert(gimbal_switch_step(now_ms, true));
    assert(stub_servo.gimbal_pose == SERVO_GIMBAL_OVERLOOK);
    assert(gimbal_switch_count() == 4U);

    /* 写入失败时不递增计数。 */
    now_ms += 10U;
    assert(!gimbal_switch_step(now_ms, false));
    now_ms += 25U;
    assert(!gimbal_switch_step(now_ms, false));
    fail_next_set = true;
    now_ms += 10U;
    assert(!gimbal_switch_step(now_ms, true));
    now_ms += 25U;
    assert(!gimbal_switch_step(now_ms, true));
    assert(stub_servo.gimbal_pose == SERVO_GIMBAL_OVERLOOK);
    assert(gimbal_switch_count() == 4U);

    /* 验证 32 位 tick 回绕场景下消抖计时仍然准确。 */
    gimbal_switch_init(0xFFFFFFE0U, false);
    assert(!gimbal_switch_step(0xFFFFFFF0U, true));
    assert(!gimbal_switch_step(0x00000000U, true));
    assert(gimbal_switch_step(0x0000000AU, true));
    assert(stub_servo.gimbal_pose == SERVO_GIMBAL_SEARCH);
    assert(gimbal_switch_count() == 1U);

    assert(critical == 0U);
    puts("PASS: gimbal PC2 switch debounce, boot hold ignore, pose toggle and tick wrap");
    return 0;
}
