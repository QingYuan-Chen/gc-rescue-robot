#include "robot_app.h"

#include "bsp/gimbal_key.h"
#include "bsp/imu.h"
#include "bsp/mode_key.h"
#include "bsp/motor.h"
#include "bsp/qspi_flash.h"
#include "bsp/servo.h"
#include "config/wheel_config.h"
#include "debug/capture_commands.h"
#include "debug/deliver_commands.h"
#include "main.h"
#include "mission/approach_p0.h"
#include "mission/capture_p1.h"
#include "mission/mission_deliver.h"
#include "mission/mission_match.h"
#include "mission/mission_opening.h"
#include "perception/vision_obs.h"
#include "runtime/chassis.h"
#include "runtime/heading.h"
#include "runtime/mode_ui.h"
#include "runtime/motion_history.h"
#include "runtime/runtime_monitor.h"
#include "runtime/wheel_io.h"

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

#define ROBOT_APP_RAD_TO_DEG 57.2957795f
#define ROBOT_IWDG_PRESCALER_DIV32 3U
#define ROBOT_IWDG_RELOAD_500MS 500U
#define ROBOT_IWDG_SYNC_TIMEOUT_MS 50U

/* 仅由 robot_task 单线程读写，静态复用以避免常驻任务栈帧。 */
static wheel_io_status_t wheel_snap;
static heading_status_t heading_snap;
static chassis_status_t chassis_snap;
static vision_snapshot_t vision_snap;
static mode_ui_run_info_t ui_run_info;
static uint32_t pc2_gimbal_switches;

static void iwdg_start_500ms(void)
{
    /* 调试器暂停核心时冻结 IWDG1，避免断点单步调试误触发硬件复位。 */
    DBGMCU->APB4FZ1 |= DBGMCU_APB4FZ1_DBG_IWDG1;
    /* RM0433 44.3.2：先写 0xCCCC 自动启振 LSI 并启动看门狗，再解锁写分频/重载并等待同步。 */
    IWDG1->KR = 0x0000CCCCU;
    IWDG1->KR = 0x00005555U;
    IWDG1->PR = ROBOT_IWDG_PRESCALER_DIV32;
    IWDG1->RLR = ROBOT_IWDG_RELOAD_500MS;
    const uint32_t t0 = HAL_GetTick();
    while ((IWDG1->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U)
    {
        if ((uint32_t)(HAL_GetTick() - t0) >= ROBOT_IWDG_SYNC_TIMEOUT_MS)
        {
            break;
        }
    }
    IWDG1->KR = 0x0000AAAAU;
}

static void iwdg_feed(void)
{
    IWDG1->KR = 0x0000AAAAU;
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    Error_Handler();
}

uint32_t robot_app_pc2_gimbal_switches(void)
{
    taskENTER_CRITICAL();
    const uint32_t count = pc2_gimbal_switches;
    taskEXIT_CRITICAL();
    return count;
}

static void toggle_debug_gimbal(void)
{
    servo_status_t servo;
    servo_get_status(&servo);
    const servo_gimbal_pose_t next =
        (servo.gimbal_pose == SERVO_GIMBAL_OVERLOOK) ? SERVO_GIMBAL_SEARCH : SERVO_GIMBAL_OVERLOOK;
    if (servo_set_gimbal(next))
    {
        taskENTER_CRITICAL();
        pc2_gimbal_switches++;
        taskEXIT_CRITICAL();
    }
}

static bool any_mission_active(void)
{
    return mission_match_is_active() || mission_opening_is_active() || approach_p0_is_active() ||
           capture_p1_is_active() || mission_deliver_is_active() ||
           capture_commands_auto_active() || deliver_commands_auto_active();
}

static const char *active_mission_state_name(void)
{
    if (mission_deliver_is_active())
    {
        mission_deliver_status_t st;
        mission_deliver_get_status(&st);
        return mission_deliver_state_name(st.state);
    }
    if (capture_p1_is_active())
    {
        capture_p1_status_t st;
        capture_p1_get_status(&st);
        return capture_p1_state_name(st.state);
    }
    if (approach_p0_is_active())
    {
        approach_p0_status_t st;
        approach_p0_get_status(&st);
        return approach_p0_state_name(st.state);
    }
    if (mission_opening_is_active())
    {
        mission_opening_status_t st;
        mission_opening_get_status(&st);
        return mission_opening_state_name(st.state);
    }
    if (mission_match_is_active())
    {
        mission_match_status_t st;
        mission_match_get_status(&st);
        return mission_match_state_name(st.state);
    }
    return "IDLE";
}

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
    mission_opening_init();
    mission_match_init();
    capture_commands_init();
    deliver_commands_init();
    servo_init();
    mode_key_init();
    gimbal_key_init();
    /* 外设初始化偶发失败时保持输出关闭并周期重试，不进入死循环锁死整车。 */
    while (!wheel_io_init(next_tick))
    {
        osDelay(100U);
        next_tick = osKernelGetTickCount();
    }
    mode_ui_keys_init(HAL_GetTick(), mode_key_pressed(), gimbal_key_pressed());
    /* 进入 100 Hz 控制主循环前启用 ~500 ms 硬件独立看门狗，任务卡死或锁死时强制复位拉低驱动。 */
    iwdg_start_500ms();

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

        /* 所有正常电机输出均由该任务执行；无有效命令时保持双低。 */
        wheel_io_step(tick, delayed);
        heading_update(hal_ms);
        wheel_io_get_status(&wheel_snap);
        heading_get_status(&heading_snap);
        chassis_get_status(&chassis_snap);
        motion_history_step(hal_ms, &wheel_snap, &heading_snap, &chassis_snap);

        /* 100 Hz 统一采样 PC1/PC2 双键：只要存在任意任务或电机/底盘活动，任一键按下沿无条件急停。 */
        vision_obs_get_snapshot(hal_ms, &vision_snap);
        const bool vis_ok = (vision_snap.link_state == VISION_LINK_OK_TARGETS ||
                             vision_snap.link_state == VISION_LINK_OK_EMPTY);
        const bool self_check_ok = heading_snap.valid && vis_ok;
        const bool wheel_active =
            wheel_snap.session || wheel_snap.session_claimed || wheel_snap.remaining_ms > 0U ||
            wheel_snap.speed_running || wheel_snap.motor.phase_left != MOTOR_OFF ||
            wheel_snap.motor.phase_right != MOTOR_OFF;
        const bool motion_active =
            any_mission_active() || chassis_snap.mode != CHASSIS_IDLE || wheel_active;
        const mode_ui_event_t ui_evt =
            mode_ui_poll_keys_ex(hal_ms, mode_key_pressed(), gimbal_key_pressed(),
                                 self_check_ok, motion_active);

        if (ui_evt == MODE_UI_EVT_LAUNCH)
        {
            const bool team_is_red = (mode_ui_get_mode() == ROBOT_MODE_RED);
            const robot_start_corner_t corner = mode_ui_get_corner();
            if (any_mission_active() ||
                !mission_match_start(team_is_red, corner, false, false, 0U, hal_ms))
            {
                mode_ui_set_running(false);
            }
        }
        else if (ui_evt == MODE_UI_EVT_ESTOP)
        {
            capture_commands_abort();
            deliver_commands_abort();
            mission_match_abort();
            mission_opening_abort();
            approach_p0_abort();
            capture_p1_abort();
            mission_deliver_abort();
            chassis_brake_stop();
        }
        else if (ui_evt == MODE_UI_EVT_GIMBAL_TOGGLE && !motion_active)
        {
            toggle_debug_gimbal();
        }

        approach_p0_step(hal_ms);
        capture_p1_step(hal_ms);
        mission_deliver_step(hal_ms);
        mission_opening_step(hal_ms);
        mission_match_step(hal_ms);
        capture_commands_step(hal_ms);
        deliver_commands_step(hal_ms);
        chassis_step(tick);

        const bool busy = any_mission_active();
        const robot_ui_state_t ui_state = mode_ui_get_ui_state();
        if (busy && ui_state != ROBOT_UI_RUNNING)
        {
            mode_ui_set_running(true);
        }
        else if (!busy && ui_state == ROBOT_UI_RUNNING)
        {
            mode_ui_set_running(false);
        }

        float anc_rad = 0.0f;
        const bool anc_ok = motion_history_get_base_yaw_anchor(&anc_rad, NULL, NULL);
        mission_opening_status_t open_st;
        mission_opening_get_status(&open_st);
        mission_match_status_t match_st;
        mission_match_get_status(&match_st);
        const bool match_active = (match_st.state != MATCH_IDLE);
        ui_run_info = (mode_ui_run_info_t){
            .imu_valid = heading_snap.valid,
            .vision_ok = vis_ok,
            .anchor_valid = anc_ok,
            .unlocked = match_active ? match_st.unlocked : open_st.unlocked,
            .match_active = match_active,
            .retries = open_st.retries,
            .trips = match_st.trips_done,
            .remaining_s = (uint16_t)((match_st.remaining_ms + 999U) / 1000U),
            .est_score = match_st.est_score,
            .anchor_deg = anc_rad * ROBOT_APP_RAD_TO_DEG,
            .yaw_deg = heading_snap.yaw_rad * ROBOT_APP_RAD_TO_DEG,
            .state_name = active_mission_state_name()
        };
        mode_ui_update_run_info(&ui_run_info);

        runtime_monitor_sample(tick, delayed);
        taskENTER_CRITICAL();
        motor_guard_complete(HAL_GetTick());
        taskEXIT_CRITICAL();
        iwdg_feed();
    }
}
