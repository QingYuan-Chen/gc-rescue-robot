#ifndef ROBOT_MODE_UI_H
#define ROBOT_MODE_UI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MODE_UI_LINE_COUNT 4U

typedef enum
{
    ROBOT_MODE_BLUE = 0,
    ROBOT_MODE_RED = 1
} robot_mode_t;

typedef struct
{
    robot_mode_t mode;
    bool display_ready;
    uint8_t i2c_address;
    uint32_t switch_count;
    uint32_t write_error_count;
} mode_ui_status_t;

/* 初始化状态机并尝试首屏显示；now_ms 使用 HAL_GetTick() 时基。 */
void mode_ui_init(uint32_t now_ms, bool key_pressed);

/* 单步推进 PC1 按键消抖、模式切换、视觉解算坐标刷新与 OLED 断线重连。 */
void mode_ui_step(uint32_t now_ms, bool key_pressed);

/* FreeRTOS oled_task 入口：初始化 I2C/按键并按固定周期轮询刷新。 */
void mode_ui_task_run(void);

/* 返回当前生效的队伍模式（BLUE / RED），供状态查询与后续任务层读取。 */
robot_mode_t mode_ui_get_mode(void);
const char *mode_ui_mode_text(robot_mode_t mode);
void mode_ui_get_status(mode_ui_status_t *status);

/* 读取当前 OLED 第 line_index（0..3）行已格式化的显示内容（供主机测试与诊断核对）。 */
void mode_ui_get_line(uint8_t line_index, char *out, size_t capacity);

#endif
