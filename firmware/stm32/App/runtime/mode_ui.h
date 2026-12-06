#ifndef ROBOT_MODE_UI_H
#define ROBOT_MODE_UI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MODE_UI_LINE_COUNT 4U
#define MODE_UI_LONG_PRESS_MS 800U

typedef enum
{
    ROBOT_MODE_BLUE = 0,
    ROBOT_MODE_RED = 1
} robot_mode_t;

typedef enum
{
    ROBOT_CORNER_AUTO = 0,
    ROBOT_CORNER_S1 = 1,
    ROBOT_CORNER_S2 = 2,
    ROBOT_CORNER_S3 = 3,
    ROBOT_CORNER_S4 = 4
} robot_start_corner_t;

typedef enum
{
    ROBOT_UI_CONFIG = 0,
    ROBOT_UI_ARMED = 1,
    ROBOT_UI_RUNNING = 2
} robot_ui_state_t;

typedef enum
{
    MODE_UI_EVT_NONE = 0,
    MODE_UI_EVT_LAUNCH,
    MODE_UI_EVT_ESTOP,
    MODE_UI_EVT_GIMBAL_TOGGLE
} mode_ui_event_t;

typedef struct
{
    robot_mode_t mode;
    robot_start_corner_t corner;
    robot_ui_state_t ui_state;
    bool display_ready;
    uint8_t i2c_address;
    uint32_t switch_count;
    uint32_t write_error_count;
} mode_ui_status_t;

typedef struct
{
    bool imu_valid;
    bool vision_ok;
    bool anchor_valid;
    bool unlocked;
    bool match_active;
    uint8_t retries;
    uint8_t trips;
    uint16_t remaining_s;
    uint16_t est_score;
    float anchor_deg;
    float yaw_deg;
    const char *state_name;
} mode_ui_run_info_t;

/* 初始化 OLED 显示状态并尝试首屏绘制；now_ms 使用 HAL_GetTick() 时基。 */
void mode_ui_init(uint32_t now_ms, bool pc1_pressed);

/* 初始化 PC1/PC2 双键消抖状态（由 robot_task 100 Hz 唯一采样，防止跨任务抢占）。 */
void mode_ui_keys_init(uint32_t now_ms, bool pc1_pressed, bool pc2_pressed);

/* 在 100 Hz 控制循环中轮询 PC1/PC2 双键消抖、长短按及待发/发车/急停状态转移：
 * - RUNNING 或 motion_active 为真（含 CLI 启动底盘/任务）：PC1/PC2 任一键按下沿立即触发 MODE_UI_EVT_ESTOP；
 * - CONFIG（静止）：PC1 短按切队色、长按 800 ms 自检通过入 ARMED；PC2 短按切出发角、长按 800 ms 切云台；
 * - ARMED（静止）：PC1 按下撤防回 CONFIG；PC2 按下沿 25 ms 消抖即触发 MODE_UI_EVT_LAUNCH。 */
mode_ui_event_t mode_ui_poll_keys_ex(uint32_t now_ms, bool pc1_pressed, bool pc2_pressed,
                                     bool self_check_ok, bool motion_active);
mode_ui_event_t mode_ui_poll_keys(uint32_t now_ms, bool pc1_pressed, bool pc2_pressed,
                                  bool self_check_ok);

/* OLED 纯刷屏刷新（由 oled_task 周期调用，只读共享状态不写执行器）。 */
void mode_ui_render_step(uint32_t now_ms);

/* 兼容单键主机调用：按 PC1 消抖并刷新一次 OLED。 */
void mode_ui_step(uint32_t now_ms, bool pc1_pressed);

/* FreeRTOS oled_task 入口：初始化 I2C 与 OLED 并按固定周期刷屏。 */
void mode_ui_task_run(void);

/* 推送控制层运行遥测供 OLED 渲染（由 robot_task 调用，解耦显示与任务模块依赖）。 */
void mode_ui_update_run_info(const mode_ui_run_info_t *info);
void mode_ui_set_corner(robot_start_corner_t corner);
void mode_ui_set_running(bool running);

robot_mode_t mode_ui_get_mode(void);
robot_start_corner_t mode_ui_get_corner(void);
robot_ui_state_t mode_ui_get_ui_state(void);

/* 按规则图 6 标准地图计算 45° 对角线发车时本方基地法线相对起跑航向偏角（左转为正，度）。
 * corner == ROBOT_CORNER_AUTO 时返回 false（不写先验锚点，走冷启动视觉建锚）。 */
bool mode_ui_corner_anchor_offset_deg(robot_mode_t mode, robot_start_corner_t corner,
                                      float *out_deg);

const char *mode_ui_mode_text(robot_mode_t mode);
const char *mode_ui_corner_name(robot_start_corner_t corner);
const char *mode_ui_state_name(robot_ui_state_t state);
void mode_ui_get_status(mode_ui_status_t *status);

/* 读取当前 OLED 第 line_index（0..3）行已格式化的显示内容（供主机测试与诊断核对）。 */
void mode_ui_get_line(uint8_t line_index, char *out, size_t capacity);

#endif
