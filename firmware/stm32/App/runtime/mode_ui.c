#include "mode_ui.h"

#include "bsp/servo.h"
#include "bsp/soft_i2c.h"
#include "bsp/ssd1306.h"
#include "config/oled_config.h"

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

#include <stdio.h>
#include <string.h>

#define MODE_UI_LINE_CAPACITY (SSD1306_LINE_CHARS + 1U)
#define MODE_UI_ARM_REJECT_MS 1200U

/* 四行分别落在页 0 / 2 / 4 / 6，兼顾双色屏黄蓝分区与行间距可读性。 */
static const uint8_t line_pages[MODE_UI_LINE_COUNT] = {0U, 2U, 4U, 6U};

/* 规则图 6 标准地图 45° 对角发车偏角单一查表：[0=BLUE, 1=RED][0..3 = S1..S4]。 */
static const int16_t corner_anchor_offsets[2][4] = {
    {-45, 45, -135, 135},
    {135, -135, 45, -45}
};

typedef struct
{
    bool candidate;
    bool stable;
    uint32_t changed_ms;
    uint32_t press_ms;
    bool long_fired;
    bool ignore_release;
} key_debounce_t;

static mode_ui_status_t status;
static mode_ui_run_info_t run_info;
static key_debounce_t key_pc1;
static key_debounce_t key_pc2;
static bool ui_dirty;
static uint32_t arm_reject_until_ms;
static uint32_t display_attempt_ms;
static uint32_t last_refresh_ms;
static bool has_refreshed;

/* 仅由 oled_task（或主机测试单线程）访问，静态复用以大幅降低任务栈占用。 */
static char displayed_lines[MODE_UI_LINE_COUNT][MODE_UI_LINE_CAPACITY];
static char pending_lines[MODE_UI_LINE_COUNT][MODE_UI_LINE_CAPACITY];

static long clamp_deg_display(float deg)
{
    long v = (deg >= 0.0f) ? (long)(deg + 0.5f) : (long)(deg - 0.5f);
    if (v > 999L)
    {
        v = 999L;
    }
    if (v < -999L)
    {
        v = -999L;
    }
    return v;
}

static const char *gimbal_short_text(servo_gimbal_pose_t pose)
{
    switch (pose)
    {
    case SERVO_GIMBAL_SEARCH:
        return "P0";
    case SERVO_GIMBAL_OVERLOOK:
        return "P1";
    default:
        return "OF";
    }
}

bool mode_ui_corner_anchor_offset_deg(robot_mode_t mode, robot_start_corner_t corner,
                                      float *out_deg)
{
    if (corner < ROBOT_CORNER_S1 || corner > ROBOT_CORNER_S4)
    {
        return false;
    }
    const unsigned m_idx = (mode == ROBOT_MODE_RED) ? 1U : 0U;
    const unsigned c_idx = (unsigned)corner - 1U;
    if (out_deg != NULL)
    {
        *out_deg = (float)corner_anchor_offsets[m_idx][c_idx];
    }
    return true;
}

const char *mode_ui_corner_name(robot_start_corner_t corner)
{
    switch (corner)
    {
    case ROBOT_CORNER_S1:
        return "S1";
    case ROBOT_CORNER_S2:
        return "S2";
    case ROBOT_CORNER_S3:
        return "S3";
    case ROBOT_CORNER_S4:
        return "S4";
    case ROBOT_CORNER_AUTO:
    default:
        return "AUTO";
    }
}

const char *mode_ui_state_name(robot_ui_state_t state)
{
    switch (state)
    {
    case ROBOT_UI_ARMED:
        return "ARMED";
    case ROBOT_UI_RUNNING:
        return "RUN";
    case ROBOT_UI_CONFIG:
    default:
        return "CFG";
    }
}

static void format_corner_tag(robot_mode_t mode, robot_start_corner_t corner,
                              char *out, size_t capacity)
{
    float off_deg = 0.0f;
    if (mode_ui_corner_anchor_offset_deg(mode, corner, &off_deg))
    {
        snprintf(out, capacity, "%s%+ld", mode_ui_corner_name(corner), clamp_deg_display(off_deg));
    }
    else
    {
        snprintf(out, capacity, "AUTO");
    }
}

static void format_config_screen(robot_mode_t mode, robot_start_corner_t corner,
                                 const mode_ui_run_info_t *info, bool arm_rejected,
                                 char out_lines[MODE_UI_LINE_COUNT][MODE_UI_LINE_CAPACITY])
{
    servo_status_t servo;
    servo_get_status(&servo);
    char ctag[10];
    format_corner_tag(mode, corner, ctag, sizeof(ctag));

    snprintf(out_lines[0], MODE_UI_LINE_CAPACITY, "%s %s %s",
             (mode == ROBOT_MODE_RED) ? "RED" : "BLU", ctag,
             gimbal_short_text(servo.gimbal_pose));
    snprintf(out_lines[1], MODE_UI_LINE_CAPACITY, "IMU:%s VIS:%s",
             info->imu_valid ? "OK " : "BAD", info->vision_ok ? "OK " : "BAD");
    if (servo.gimbal_pose == SERVO_GIMBAL_OFF)
    {
        snprintf(out_lines[2], MODE_UI_LINE_CAPACITY, "HOLD PC2 -> P1/P0");
    }
    else if (info->anchor_valid)
    {
        snprintf(out_lines[2], MODE_UI_LINE_CAPACITY, "ANC:%+ld Y:%+ldd",
                 clamp_deg_display(info->anchor_deg), clamp_deg_display(info->yaw_deg));
    }
    else
    {
        snprintf(out_lines[2], MODE_UI_LINE_CAPACITY, "ANC:--  Y:%+ldd",
                 clamp_deg_display(info->yaw_deg));
    }
    snprintf(out_lines[3], MODE_UI_LINE_CAPACITY,
             "%s", arm_rejected ? "CHK IMU/VIS FAIL!" : "HOLD PC1 -> ARM");
}

static void format_armed_screen(robot_mode_t mode, robot_start_corner_t corner,
                                const mode_ui_run_info_t *info,
                                char out_lines[MODE_UI_LINE_COUNT][MODE_UI_LINE_CAPACITY])
{
    char ctag[10];
    format_corner_tag(mode, corner, ctag, sizeof(ctag));
    snprintf(out_lines[0], MODE_UI_LINE_CAPACITY, "ARM %s %s",
             (mode == ROBOT_MODE_RED) ? "RED" : "BLU", ctag);
    snprintf(out_lines[1], MODE_UI_LINE_CAPACITY, "IMU:%s VIS:%s",
             info->imu_valid ? "OK " : "BAD", info->vision_ok ? "OK " : "BAD");
    snprintf(out_lines[2], MODE_UI_LINE_CAPACITY, "YAW:%+ldd LOCK@GO",
             clamp_deg_display(info->yaw_deg));
    snprintf(out_lines[3], MODE_UI_LINE_CAPACITY, "PC2:GO   PC1:BACK");
}

static void format_running_screen(robot_mode_t mode, robot_start_corner_t corner,
                                  const mode_ui_run_info_t *info,
                                  char out_lines[MODE_UI_LINE_COUNT][MODE_UI_LINE_CAPACITY])
{
    if (info->match_active)
    {
        const unsigned rem_s = (info->remaining_s > 999U) ? 999U : (unsigned)info->remaining_s;
        const unsigned trips = (info->trips > 99U) ? 99U : (unsigned)info->trips;
        const unsigned score = (info->est_score > 999U) ? 999U : (unsigned)info->est_score;
        snprintf(out_lines[0], MODE_UI_LINE_CAPACITY, "RUN %3us U:%u T:%u",
                 rem_s, info->unlocked ? 1U : 0U, trips);
        snprintf(out_lines[1], MODE_UI_LINE_CAPACITY, "%.11s S:%u",
                 (info->state_name != NULL) ? info->state_name : "ACTIVE", score);
    }
    else
    {
        const unsigned retries = (info->retries > 9U) ? 9U : (unsigned)info->retries;
        snprintf(out_lines[0], MODE_UI_LINE_CAPACITY, "RUN %s %s U:%u R:%u",
                 (mode == ROBOT_MODE_RED) ? "RED" : "BLU", mode_ui_corner_name(corner),
                 info->unlocked ? 1U : 0U, retries);
        snprintf(out_lines[1], MODE_UI_LINE_CAPACITY, "ST:%.15s",
                 (info->state_name != NULL) ? info->state_name : "ACTIVE");
    }
    if (info->anchor_valid)
    {
        snprintf(out_lines[2], MODE_UI_LINE_CAPACITY, "ANC:%+ld Y:%+ldd",
                 clamp_deg_display(info->anchor_deg), clamp_deg_display(info->yaw_deg));
    }
    else
    {
        snprintf(out_lines[2], MODE_UI_LINE_CAPACITY, "ANC:--  Y:%+ldd",
                 clamp_deg_display(info->yaw_deg));
    }
    snprintf(out_lines[3], MODE_UI_LINE_CAPACITY, "ANY KEY -> E-STOP");
}

static void format_screen(uint32_t now_ms, char out_lines[MODE_UI_LINE_COUNT][MODE_UI_LINE_CAPACITY])
{
    taskENTER_CRITICAL();
    const robot_mode_t mode = status.mode;
    const robot_start_corner_t corner = status.corner;
    const robot_ui_state_t ui_state = status.ui_state;
    const mode_ui_run_info_t info = run_info;
    const bool arm_rejected =
        (arm_reject_until_ms != 0U) && ((int32_t)(arm_reject_until_ms - now_ms) > 0);
    taskEXIT_CRITICAL();

    if (ui_state == ROBOT_UI_ARMED)
    {
        format_armed_screen(mode, corner, &info, out_lines);
    }
    else if (ui_state == ROBOT_UI_RUNNING)
    {
        format_running_screen(mode, corner, &info, out_lines);
    }
    else
    {
        format_config_screen(mode, corner, &info, arm_rejected, out_lines);
    }
}

static bool flush_lines(uint32_t now_ms, bool force_all)
{
    for (uint8_t i = 0U; i < MODE_UI_LINE_COUNT; i++)
    {
        if (!force_all && strcmp(pending_lines[i], displayed_lines[i]) == 0)
        {
            continue;
        }
        if (!ssd1306_show_line(line_pages[i], pending_lines[i]))
        {
            taskENTER_CRITICAL();
            status.display_ready = false;
            status.i2c_address = 0U;
            status.write_error_count++;
            display_attempt_ms = now_ms;
            taskEXIT_CRITICAL();
            return false;
        }
        taskENTER_CRITICAL();
        memcpy(displayed_lines[i], pending_lines[i], MODE_UI_LINE_CAPACITY);
        taskEXIT_CRITICAL();
    }
    last_refresh_ms = now_ms;
    has_refreshed = true;
    return true;
}

static void init_display_and_draw(uint32_t now_ms)
{
    format_screen(now_ms, pending_lines);
    const bool ready = ssd1306_init(NULL);
    const uint8_t address = ready ? ssd1306_address() : 0U;

    taskENTER_CRITICAL();
    status.display_ready = ready;
    status.i2c_address = ready ? address : 0U;
    if (!ready)
    {
        status.write_error_count++;
    }
    display_attempt_ms = now_ms;
    taskEXIT_CRITICAL();

    if (ready)
    {
        (void)flush_lines(now_ms, true);
    }
}

static void key_init(key_debounce_t *k, uint32_t now_ms, bool pressed)
{
    k->candidate = pressed;
    k->stable = pressed;
    k->changed_ms = now_ms;
    k->press_ms = now_ms;
    k->long_fired = pressed;
    k->ignore_release = pressed;
}

static void key_update(key_debounce_t *k, uint32_t now_ms, bool pressed,
                       bool *pressed_edge, bool *released_short, bool *long_edge)
{
    *pressed_edge = false;
    *released_short = false;
    *long_edge = false;

    if (pressed != k->candidate)
    {
        k->candidate = pressed;
        k->changed_ms = now_ms;
    }
    if (k->candidate != k->stable && (uint32_t)(now_ms - k->changed_ms) >= OLED_KEY_DEBOUNCE_MS)
    {
        k->stable = k->candidate;
        if (k->stable)
        {
            k->press_ms = now_ms;
            k->long_fired = false;
            k->ignore_release = false;
            *pressed_edge = true;
        }
        else
        {
            if (!k->long_fired && !k->ignore_release)
            {
                *released_short = true;
            }
            k->long_fired = false;
            k->ignore_release = false;
        }
    }
    else if (k->stable && !k->long_fired && !k->ignore_release &&
             (uint32_t)(now_ms - k->press_ms) >= MODE_UI_LONG_PRESS_MS)
    {
        k->long_fired = true;
        *long_edge = true;
    }
}

void mode_ui_keys_init(uint32_t now_ms, bool pc1_pressed, bool pc2_pressed)
{
    taskENTER_CRITICAL();
    key_init(&key_pc1, now_ms, pc1_pressed);
    key_init(&key_pc2, now_ms, pc2_pressed);
    taskEXIT_CRITICAL();
}

void mode_ui_display_init(uint32_t now_ms)
{
    taskENTER_CRITICAL();
    ui_dirty = false;
    arm_reject_until_ms = 0U;
    has_refreshed = false;
    memset(displayed_lines, 0, sizeof(displayed_lines));
    taskEXIT_CRITICAL();
    init_display_and_draw(now_ms);
}

mode_ui_event_t mode_ui_poll_keys_ex(uint32_t now_ms, bool pc1_pressed, bool pc2_pressed,
                                     bool self_check_ok, bool motion_active)
{
    mode_ui_event_t evt = MODE_UI_EVT_NONE;
    bool p1_dn = false, p1_short = false, p1_long = false;
    bool p2_dn = false, p2_short = false, p2_long = false;

    taskENTER_CRITICAL();
    key_update(&key_pc1, now_ms, pc1_pressed, &p1_dn, &p1_short, &p1_long);
    key_update(&key_pc2, now_ms, pc2_pressed, &p2_dn, &p2_short, &p2_long);

    if (status.ui_state == ROBOT_UI_RUNNING || motion_active)
    {
        /* 运行态或存在任意活动任务/底盘运动（含 CLI 启动）时，任一键按下沿无条件立即急停。 */
        if (p1_dn || p2_dn)
        {
            status.ui_state = ROBOT_UI_CONFIG;
            key_pc1.ignore_release = key_pc1.stable;
            key_pc2.ignore_release = key_pc2.stable;
            ui_dirty = true;
            evt = MODE_UI_EVT_ESTOP;
        }
    }
    else if (status.ui_state == ROBOT_UI_ARMED)
    {
        /* 待发态 PC2 按下沿 25 ms 消抖即瞬时发车；PC1 按下撤防回配置态。 */
        if (p2_dn)
        {
            status.ui_state = ROBOT_UI_RUNNING;
            key_pc2.ignore_release = true;
            ui_dirty = true;
            evt = MODE_UI_EVT_LAUNCH;
        }
        else if (p1_dn)
        {
            status.ui_state = ROBOT_UI_CONFIG;
            key_pc1.ignore_release = true;
            ui_dirty = true;
        }
    }
    else
    {
        /* 配置态：PC1 短按切队色、长按 800 ms 武装；PC2 短按切出发角、长按切调试云台。 */
        if (p1_long)
        {
            if (self_check_ok)
            {
                status.ui_state = ROBOT_UI_ARMED;
                arm_reject_until_ms = 0U;
            }
            else
            {
                arm_reject_until_ms = now_ms + MODE_UI_ARM_REJECT_MS;
            }
            ui_dirty = true;
        }
        else if (p1_short)
        {
            status.mode = (status.mode == ROBOT_MODE_RED) ? ROBOT_MODE_BLUE : ROBOT_MODE_RED;
            status.switch_count++;
            ui_dirty = true;
        }

        if (p2_long && status.ui_state == ROBOT_UI_CONFIG)
        {
            evt = MODE_UI_EVT_GIMBAL_TOGGLE;
            ui_dirty = true;
        }
        else if (p2_short && status.ui_state == ROBOT_UI_CONFIG)
        {
            status.corner = (robot_start_corner_t)(((unsigned)status.corner + 1U) % 5U);
            ui_dirty = true;
        }
    }
    taskEXIT_CRITICAL();
    return evt;
}

void mode_ui_render_step(uint32_t now_ms)
{
    taskENTER_CRITICAL();
    const bool ready = status.display_ready;
    const bool dirty = ui_dirty;
    ui_dirty = false;
    const uint32_t attempt_ms = display_attempt_ms;
    taskEXIT_CRITICAL();

    if (ready)
    {
        if (dirty || !has_refreshed ||
            (uint32_t)(now_ms - last_refresh_ms) >= OLED_TELEMETRY_REFRESH_MS)
        {
            format_screen(now_ms, pending_lines);
            (void)flush_lines(now_ms, false);
        }
    }
    else if ((uint32_t)(now_ms - attempt_ms) >= OLED_RETRY_MS)
    {
        init_display_and_draw(now_ms);
    }
}

void mode_ui_task_run(void)
{
    soft_i2c_init();
    osDelay(OLED_POWER_UP_MS);
    mode_ui_display_init(HAL_GetTick());

    for (;;)
    {
        osDelay(OLED_TASK_POLL_MS);
        mode_ui_render_step(HAL_GetTick());
    }
}

void mode_ui_update_run_info(const mode_ui_run_info_t *info)
{
    if (info == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    run_info = *info;
    taskEXIT_CRITICAL();
}

void mode_ui_set_corner(robot_start_corner_t corner)
{
    if ((unsigned)corner > (unsigned)ROBOT_CORNER_S4)
    {
        return;
    }
    taskENTER_CRITICAL();
    status.corner = corner;
    ui_dirty = true;
    taskEXIT_CRITICAL();
}

void mode_ui_set_running(bool running)
{
    taskENTER_CRITICAL();
    if (running)
    {
        status.ui_state = ROBOT_UI_RUNNING;
    }
    else if (status.ui_state == ROBOT_UI_RUNNING)
    {
        status.ui_state = ROBOT_UI_CONFIG;
    }
    ui_dirty = true;
    taskEXIT_CRITICAL();
}

robot_mode_t mode_ui_get_mode(void)
{
    taskENTER_CRITICAL();
    const robot_mode_t mode = status.mode;
    taskEXIT_CRITICAL();
    return mode;
}

robot_start_corner_t mode_ui_get_corner(void)
{
    taskENTER_CRITICAL();
    const robot_start_corner_t corner = status.corner;
    taskEXIT_CRITICAL();
    return corner;
}

robot_ui_state_t mode_ui_get_ui_state(void)
{
    taskENTER_CRITICAL();
    const robot_ui_state_t s = status.ui_state;
    taskEXIT_CRITICAL();
    return s;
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

void mode_ui_get_line(uint8_t line_index, char *out, size_t capacity)
{
    if (out == NULL || capacity == 0U || line_index >= MODE_UI_LINE_COUNT)
    {
        return;
    }
    taskENTER_CRITICAL();
    snprintf(out, capacity, "%s", displayed_lines[line_index]);
    taskEXIT_CRITICAL();
}
