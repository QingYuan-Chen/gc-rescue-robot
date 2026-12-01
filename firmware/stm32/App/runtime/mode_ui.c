#include "mode_ui.h"

#include "bsp/mode_key.h"
#include "bsp/soft_i2c.h"
#include "bsp/ssd1306.h"
#include "config/oled_config.h"

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

static mode_ui_status_t status;
static bool candidate_pressed;
static bool stable_pressed;
static uint32_t key_changed_ms;
static uint32_t display_attempt_ms;

const char *mode_ui_mode_text(robot_mode_t mode)
{
    return mode == ROBOT_MODE_RED ? "MODE:RED" : "MODE:BLUE";
}

void mode_ui_init(uint32_t now_ms, bool key_pressed)
{
    taskENTER_CRITICAL();
    status = (mode_ui_status_t){.mode = ROBOT_MODE_BLUE};
    candidate_pressed = key_pressed;
    stable_pressed = key_pressed;
    key_changed_ms = now_ms;
    taskEXIT_CRITICAL();

    const bool ready = ssd1306_init(mode_ui_mode_text(ROBOT_MODE_BLUE));
    const uint8_t address = ready ? ssd1306_address() : 0U;

    taskENTER_CRITICAL();
    status.display_ready = ready;
    status.i2c_address = address;
    if (!ready)
    {
        status.write_error_count++;
    }
    display_attempt_ms = now_ms;
    taskEXIT_CRITICAL();
}

void mode_ui_step(uint32_t now_ms, bool key_pressed)
{
    if (key_pressed != candidate_pressed)
    {
        candidate_pressed = key_pressed;
        key_changed_ms = now_ms;
    }

    bool toggled = false;
    robot_mode_t next_mode = status.mode;
    if (candidate_pressed != stable_pressed && now_ms - key_changed_ms >= OLED_KEY_DEBOUNCE_MS)
    {
        stable_pressed = candidate_pressed;
        if (stable_pressed)
        {
            next_mode = (status.mode == ROBOT_MODE_RED) ? ROBOT_MODE_BLUE : ROBOT_MODE_RED;
            taskENTER_CRITICAL();
            status.mode = next_mode;
            status.switch_count++;
            taskEXIT_CRITICAL();
            toggled = true;
        }
    }

    if (toggled && status.display_ready)
    {
        if (!ssd1306_show_text(mode_ui_mode_text(next_mode)))
        {
            taskENTER_CRITICAL();
            status.display_ready = false;
            status.i2c_address = 0U;
            status.write_error_count++;
            display_attempt_ms = now_ms;
            taskEXIT_CRITICAL();
        }
    }

    if (!status.display_ready && now_ms - display_attempt_ms >= OLED_RETRY_MS)
    {
        /* 读取最新模式后重试初始化，断屏或重插后可自动同步当前状态。 */
        const robot_mode_t current_mode = mode_ui_get_mode();
        const bool ready = ssd1306_init(mode_ui_mode_text(current_mode));
        const uint8_t address = ready ? ssd1306_address() : 0U;

        taskENTER_CRITICAL();
        status.display_ready = ready;
        status.i2c_address = address;
        if (!ready)
        {
            status.write_error_count++;
        }
        display_attempt_ms = now_ms;
        taskEXIT_CRITICAL();
    }
}

void mode_ui_task_run(void)
{
    mode_key_init();
    soft_i2c_init();
    osDelay(OLED_POWER_UP_MS);
    mode_ui_init(HAL_GetTick(), mode_key_pressed());

    for (;;)
    {
        osDelay(OLED_TASK_POLL_MS);
        mode_ui_step(HAL_GetTick(), mode_key_pressed());
    }
}

robot_mode_t mode_ui_get_mode(void)
{
    taskENTER_CRITICAL();
    const robot_mode_t mode = status.mode;
    taskEXIT_CRITICAL();
    return mode;
}

void mode_ui_get_status(mode_ui_status_t *out)
{
    if (out == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *out = status;
    taskEXIT_CRITICAL();
}
