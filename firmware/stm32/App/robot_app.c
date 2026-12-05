#include "robot_app.h"

#include "debug/capture_commands.h"
#include "debug/deliver_commands.h"
#include "mission/approach_p0.h"
#include "mission/capture_p1.h"
#include "mission/mission_deliver.h"
#include "runtime/chassis.h"
#include "runtime/gimbal_switch.h"
#include "runtime/heading.h"
#include "runtime/motion_history.h"
#include "runtime/runtime_monitor.h"
#include "bsp/gimbal_key.h"
#include "bsp/imu.h"
#include "bsp/servo.h"
#include "bsp/motor.h"
#include "bsp/qspi_flash.h"
#include "runtime/wheel_io.h"
#include "config/wheel_config.h"
#include "main.h"

#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"

/* 仅由 robot_task 单线程读写，静态复用以避免常驻任务栈帧。 */
static wheel_io_status_t wheel_snap;
static heading_status_t heading_snap;
static chassis_status_t chassis_snap;

void robot_app_run(void)
{
    /* FreeRTOS 启动入口已校验 1 kHz tick，此处 ms 与 tick 一一对应。 */
    uint32_t next_tick = osKernelGetTickCount();
    runtime_monitor_init(WHEEL_SAMPLE_PERIOD_MS);
    heading_init();
    (void)qspi_flash_init();
    (void)imu_start();
    chassis_init();
    motion_history_init();
    approach_p0_init();
    capture_p1_init();
    mission_deliver_init();
    capture_commands_init();
    deliver_commands_init();
    servo_init();
    gimbal_key_init();
    /* 外设初始化偶发失败时保持输出关闭并周期重试，不进入死循环锁死整车。 */
    while (!wheel_io_init(next_tick))
    {
        osDelay(100U);
        next_tick = osKernelGetTickCount();
    }
    gimbal_switch_init(HAL_GetTick(), gimbal_key_pressed());
    for (;;)
    {
        /* 按绝对时刻推进，避免把每轮处理耗时叠加进采样周期。 */
        next_tick += WHEEL_SAMPLE_PERIOD_MS;
        const bool delayed = osDelayUntil(next_tick) != osOK;
        const uint32_t tick = osKernelGetTickCount();
        if (delayed)
        {
            next_tick = tick;
        }
        const uint32_t hal_ms = HAL_GetTick();
        imu_poll_recover(hal_ms);
        if (!approach_p0_is_active() && !capture_p1_is_active() &&
            !mission_deliver_is_active() && !capture_commands_auto_active() &&
            !deliver_commands_auto_active())
        {
            (void)gimbal_switch_step(hal_ms, gimbal_key_pressed());
        }
        /* 所有正常电机输出均由该任务执行；无有效命令时保持双低。 */
        wheel_io_step(tick, delayed);
        heading_update(hal_ms);
        wheel_io_get_status(&wheel_snap);
        heading_get_status(&heading_snap);
        chassis_get_status(&chassis_snap);
        motion_history_step(hal_ms, &wheel_snap, &heading_snap, &chassis_snap);
        approach_p0_step(hal_ms);
        capture_p1_step(hal_ms);
        mission_deliver_step(hal_ms);
        capture_commands_step(hal_ms);
        deliver_commands_step(hal_ms);
        chassis_step(tick);
        runtime_monitor_sample(tick, delayed);
        taskENTER_CRITICAL();
        motor_guard_complete(HAL_GetTick());
        taskEXIT_CRITICAL();
    }
}
