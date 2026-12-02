#include "gimbal_switch.h"

#include "bsp/servo.h"

#include "FreeRTOS.h"
#include "task.h"

static bool candidate_pressed;
static bool stable_pressed;
static uint32_t key_changed_ms;
static uint32_t switch_count;

void gimbal_switch_init(uint32_t now_ms, bool key_pressed)
{
    taskENTER_CRITICAL();
    candidate_pressed = key_pressed;
    stable_pressed = key_pressed;
    key_changed_ms = now_ms;
    switch_count = 0U;
    taskEXIT_CRITICAL();
}

bool gimbal_switch_step(uint32_t now_ms, bool key_pressed)
{
    if (key_pressed != candidate_pressed)
    {
        candidate_pressed = key_pressed;
        key_changed_ms = now_ms;
    }

    if (candidate_pressed == stable_pressed ||
        now_ms - key_changed_ms < GIMBAL_SWITCH_DEBOUNCE_MS)
    {
        return false;
    }

    stable_pressed = candidate_pressed;
    if (!stable_pressed)
    {
        return false;
    }

    servo_status_t status;
    servo_get_status(&status);
    /* 首次按下从关闭进入俯瞰夹取（1000 μs），后续在俯瞰（1000 μs）与搜集（1300 μs）间切换。 */
    const servo_gimbal_pose_t next_pose =
        (status.gimbal_pose == SERVO_GIMBAL_OVERLOOK) ? SERVO_GIMBAL_SEARCH
                                                      : SERVO_GIMBAL_OVERLOOK;
    if (!servo_set_gimbal(next_pose))
    {
        return false;
    }

    taskENTER_CRITICAL();
    switch_count++;
    taskEXIT_CRITICAL();
    return true;
}

uint32_t gimbal_switch_count(void)
{
    taskENTER_CRITICAL();
    const uint32_t count = switch_count;
    taskEXIT_CRITICAL();
    return count;
}
