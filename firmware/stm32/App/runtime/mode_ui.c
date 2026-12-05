#include "mode_ui.h"

#include "bsp/mode_key.h"
#include "bsp/servo.h"
#include "bsp/soft_i2c.h"
#include "bsp/ssd1306.h"
#include "config/oled_config.h"
#include "config/vision_calib_config.h"
#include "perception/vision_geo.h"
#include "perception/vision_obs.h"

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"

#include <stdio.h>
#include <string.h>

#define MODE_UI_LINE_CAPACITY (SSD1306_LINE_CHARS + 1U)

/* 四行分别落在页 0 / 2 / 4 / 6，兼顾双色屏黄蓝分区与行间距可读性。 */
static const uint8_t line_pages[MODE_UI_LINE_COUNT] = {0U, 2U, 4U, 6U};

static mode_ui_status_t status;
static bool candidate_pressed;
static bool stable_pressed;
static uint32_t key_changed_ms;
static uint32_t display_attempt_ms;
static uint32_t last_refresh_ms;
static bool has_refreshed;

/* 仅由 oled_task（或主机测试单线程）访问，静态复用以大幅降低任务栈占用。 */
static vision_snapshot_t ui_vision_snap;
static vision_geo_primary_t ui_primary;
static vision_base_nav_t ui_base_nav;
static char displayed_lines[MODE_UI_LINE_COUNT][MODE_UI_LINE_CAPACITY];
static char pending_lines[MODE_UI_LINE_COUNT][MODE_UI_LINE_CAPACITY];

static long round_to_long(float value)
{
    return (value >= 0.0f) ? (long)(value + 0.5f) : (long)(value - 0.5f);
}

static const char *gimbal_short_text(servo_gimbal_pose_t pose)
{
    switch (pose)
    {
    case SERVO_GIMBAL_SEARCH:
        return "P0:1300";
    case SERVO_GIMBAL_OVERLOOK:
        return "P1:1000";
    default:
        return "GIM:OFF";
    }
}

static long clamp_mm_display(float value)
{
    long v = round_to_long(value);
    if (v > 9999L) { v = 9999L; }
    if (v < -9999L) { v = -9999L; }
    return v;
}

static void split_deg10(float deg, char *sign_out, unsigned *int_out, unsigned *frac_out)
{
    const long deg10 = round_to_long(deg * 10.0f);
    *sign_out = (deg10 < 0L) ? '-' : '+';
    const long abs_deg10 = (deg10 < 0L) ? -deg10 : deg10;
    *int_out = (abs_deg10 / 10L > 99L) ? 99U : (unsigned)(abs_deg10 / 10L);
    *frac_out = (unsigned)(abs_deg10 % 10L);
}

static void format_screen(uint32_t now_ms, robot_mode_t mode,
                          char out_lines[MODE_UI_LINE_COUNT][MODE_UI_LINE_CAPACITY])
{
    servo_status_t servo;
    servo_get_status(&servo);
    vision_obs_get_snapshot(now_ms, &ui_vision_snap);

    const bool team_is_red = (mode == ROBOT_MODE_RED);
    const bool has_primary = vision_geo_select_primary(
        &ui_vision_snap, &servo, now_ms, VISION_MASK_ALL_OBJECTS,
        VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &ui_primary);
    const bool settling = (ui_primary.geo.status == VISION_GEO_ERR_SETTLING);

    memset(&ui_base_nav, 0, sizeof(ui_base_nav));
    if (!has_primary && !ui_primary.has_rejected && !settling)
    {
        vision_geo_eval_base_nav(&ui_vision_snap, &servo, now_ms, team_is_red,
                                 VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &ui_base_nav);
    }

    const char *mode_short = team_is_red ? "RED " : "BLUE";
    const char *pose_short = gimbal_short_text(servo.gimbal_pose);
    const unsigned age_ms =
        (ui_vision_snap.obs_age_ms > 999U) ? 999U : (unsigned)ui_vision_snap.obs_age_ms;

    /* 第 0 行（页 0）：队伍模式 + 云台档位 + 稳定/目标数/链路状态。 */
    if (settling)
    {
        snprintf(out_lines[0], MODE_UI_LINE_CAPACITY, "%s %s STL ", mode_short, pose_short);
    }
    else if (ui_vision_snap.link_state == VISION_LINK_OK_TARGETS ||
             ui_vision_snap.link_state == VISION_LINK_OK_EMPTY)
    {
        snprintf(out_lines[0], MODE_UI_LINE_CAPACITY, "%s %s N:%02u",
                 mode_short, pose_short, (unsigned)ui_vision_snap.detection.target_count);
    }
    else if (ui_vision_snap.link_state == VISION_LINK_NEVER_SEEN)
    {
        snprintf(out_lines[0], MODE_UI_LINE_CAPACITY, "%s %s WAIT", mode_short, pose_short);
    }
    else if (ui_vision_snap.link_state == VISION_LINK_TIMEOUT)
    {
        snprintf(out_lines[0], MODE_UI_LINE_CAPACITY, "%s %s LOST", mode_short, pose_short);
    }
    else
    {
        snprintf(out_lines[0], MODE_UI_LINE_CAPACITY, "%s %s ERR ", mode_short, pose_short);
    }

    /* 云台切档稳定期：屏蔽半路帧并提示等待稳定。 */
    if (settling)
    {
        snprintf(out_lines[1], MODE_UI_LINE_CAPACITY, "GIMBAL SETTLING");
        snprintf(out_lines[2], MODE_UI_LINE_CAPACITY, "WAIT SERVO %ums",
                 (unsigned)VISION_GIMBAL_SETTLE_MS);
        snprintf(out_lines[3], MODE_UI_LINE_CAPACITY, "AGE:%ums", age_ms);
        return;
    }

    /* 仅检测到本方基地/贴地隔板（无有效/被拒物块）时，直接显示基地引导与 r 值。 */
    if (!has_primary && !ui_primary.has_rejected && ui_base_nav.own_base_seen)
    {
        char b_sign = '+';
        unsigned b_int = 0U, b_frac = 0U;
        split_deg10(ui_base_nav.own_base_bearing_deg, &b_sign, &b_int, &b_frac);

        if (ui_base_nav.stage == VISION_BASE_STAGE_DIVIDER_GUIDED)
        {
            if (ui_base_nav.divider_rel_valid)
            {
                unsigned r_pct = (unsigned)round_to_long(ui_base_nav.divider_rel_pos * 100.0f);
                if (r_pct > 100U) { r_pct = 100U; }
                snprintf(out_lines[1], MODE_UI_LINE_CAPACITY, "DIV %s r=%u.%02u",
                         vision_geo_status_name(ui_base_nav.divider_geo_status),
                         r_pct / 100U, r_pct % 100U);
            }
            else
            {
                snprintf(out_lines[1], MODE_UI_LINE_CAPACITY, "DIV %s LR_CLIP",
                         vision_geo_status_name(ui_base_nav.divider_geo_status));
            }
            snprintf(out_lines[2], MODE_UI_LINE_CAPACITY, "X:%+ldmm Y:%+ldmm",
                     clamp_mm_display(ui_base_nav.divider_x_mm),
                     clamp_mm_display(ui_base_nav.divider_y_mm));
            char d_sign = '+';
            unsigned d_int = 0U, d_frac = 0U;
            split_deg10(ui_base_nav.divider_bearing_deg, &d_sign, &d_int, &d_frac);
            snprintf(out_lines[3], MODE_UI_LINE_CAPACITY, "B:%c%u.%ud D:%c%u.%ud",
                     b_sign, b_int, b_frac, d_sign, d_int, d_frac);
        }
        else
        {
            snprintf(out_lines[1], MODE_UI_LINE_CAPACITY, "OWN BASE COARSE");
            snprintf(out_lines[2], MODE_UI_LINE_CAPACITY, "BASE ANG:%c%u.%ud",
                     b_sign, b_int, b_frac);
            if (ui_base_nav.opp_base_seen)
            {
                char o_sign = '+';
                unsigned o_int = 0U, o_frac = 0U;
                split_deg10(ui_base_nav.opp_base_bearing_deg, &o_sign, &o_int, &o_frac);
                snprintf(out_lines[3], MODE_UI_LINE_CAPACITY, "OPP ANG:%c%u.%ud",
                         o_sign, o_int, o_frac);
            }
            else
            {
                snprintf(out_lines[3], MODE_UI_LINE_CAPACITY, "SEARCH DIVIDER");
            }
        }
        return;
    }

    const bool show_target = has_primary || ui_primary.has_rejected;

    /* 第 1 行（页 2）：主目标类别、置信度与几何有效性。 */
    if (show_target)
    {
        const unsigned conf_pct = (unsigned)((ui_primary.target.score_permille + 5U) / 10U);
        snprintf(out_lines[1], MODE_UI_LINE_CAPACITY, "%-6s %3u%% %s",
                 vision_geo_class_short_name(ui_primary.target.class_id), conf_pct,
                 vision_geo_status_name(ui_primary.geo.status));
    }
    else if (ui_vision_snap.link_state == VISION_LINK_NEVER_SEEN)
    {
        snprintf(out_lines[1], MODE_UI_LINE_CAPACITY, "VISION: NO LINK");
    }
    else if (ui_vision_snap.link_state == VISION_LINK_TIMEOUT)
    {
        snprintf(out_lines[1], MODE_UI_LINE_CAPACITY, "VISION: TIMEOUT");
    }
    else if (ui_vision_snap.link_state == VISION_LINK_DEVICE_FAULT)
    {
        snprintf(out_lines[1], MODE_UI_LINE_CAPACITY, "VISION: DEV FAULT");
    }
    else
    {
        snprintf(out_lines[1], MODE_UI_LINE_CAPACITY, "NO TARGET");
    }

    /* 第 2 行（页 4）：MCU 解算后的车体系真实地面坐标 (X, Y) mm。 */
    if (has_primary && vision_geo_is_valid(ui_primary.geo.status))
    {
        snprintf(out_lines[2], MODE_UI_LINE_CAPACITY, "X:%+ldmm Y:%+ldmm",
                 clamp_mm_display(ui_primary.geo.x_mm), clamp_mm_display(ui_primary.geo.y_mm));
    }
    else if (servo.gimbal_pose == SERVO_GIMBAL_OFF)
    {
        snprintf(out_lines[2], MODE_UI_LINE_CAPACITY, "PRESS PC2 -> P1/P0");
    }
    else
    {
        snprintf(out_lines[2], MODE_UI_LINE_CAPACITY, "X:----mm Y:----mm");
    }

    /* 第 3 行（页 6）：底边参考像素与方位角（或无目标时的链路/年龄诊断）。 */
    const unsigned u_px =
        (ui_primary.geo.contact_u_px > 999U) ? 999U : (unsigned)ui_primary.geo.contact_u_px;
    const unsigned v_px =
        (ui_primary.geo.contact_v_px > 999U) ? 999U : (unsigned)ui_primary.geo.contact_v_px;
    if (has_primary && vision_geo_is_valid(ui_primary.geo.status))
    {
        char sign = '+';
        unsigned deg_int = 0U, deg_frac = 0U;
        split_deg10(ui_primary.geo.bearing_deg, &sign, &deg_int, &deg_frac);
        snprintf(out_lines[3], MODE_UI_LINE_CAPACITY, "UV:%u,%u A:%c%u.%ud",
                 u_px, v_px, sign, deg_int, deg_frac);
    }
    else if (show_target)
    {
        snprintf(out_lines[3], MODE_UI_LINE_CAPACITY, "UV:%u,%u AGE:%ums",
                 u_px, v_px, age_ms);
    }
    else if (ui_vision_snap.link_state == VISION_LINK_OK_EMPTY)
    {
        snprintf(out_lines[3], MODE_UI_LINE_CAPACITY, "AGE:%ums EMPTY", age_ms);
    }
    else if (ui_vision_snap.link_state == VISION_LINK_NEVER_SEEN)
    {
        snprintf(out_lines[3], MODE_UI_LINE_CAPACITY, "WAIT UART5 115200");
    }
    else if (ui_vision_snap.link_state == VISION_LINK_TIMEOUT)
    {
        snprintf(out_lines[3], MODE_UI_LINE_CAPACITY, "UART5 RX TIMEOUT");
    }
    else
    {
        snprintf(out_lines[3], MODE_UI_LINE_CAPACITY, "CHECK MAIXCAM");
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

static void init_display_and_draw(uint32_t now_ms, robot_mode_t mode)
{
    format_screen(now_ms, mode, pending_lines);
    bool ready = ssd1306_init(NULL);
    const uint8_t address = ready ? ssd1306_address() : 0U;

    if (ready)
    {
        for (uint8_t i = 0U; i < MODE_UI_LINE_COUNT; i++)
        {
            if (!ssd1306_show_line(line_pages[i], pending_lines[i]))
            {
                ready = false;
                break;
            }
        }
    }

    taskENTER_CRITICAL();
    status.display_ready = ready;
    status.i2c_address = ready ? address : 0U;
    if (ready)
    {
        memcpy(displayed_lines, pending_lines, sizeof(displayed_lines));
        last_refresh_ms = now_ms;
        has_refreshed = true;
    }
    else
    {
        status.write_error_count++;
    }
    display_attempt_ms = now_ms;
    taskEXIT_CRITICAL();
}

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
    has_refreshed = false;
    memset(displayed_lines, 0, sizeof(displayed_lines));
    taskEXIT_CRITICAL();

    init_display_and_draw(now_ms, ROBOT_MODE_BLUE);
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

    if (status.display_ready)
    {
        if (toggled || !has_refreshed || now_ms - last_refresh_ms >= OLED_TELEMETRY_REFRESH_MS)
        {
            format_screen(now_ms, next_mode, pending_lines);
            (void)flush_lines(now_ms, false);
        }
    }

    if (!status.display_ready && now_ms - display_attempt_ms >= OLED_RETRY_MS)
    {
        /* 断屏或重插后自动重连，并同步刷新当前模式、档位与最新视觉解算坐标。 */
        const robot_mode_t current_mode = mode_ui_get_mode();
        init_display_and_draw(now_ms, current_mode);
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

void mode_ui_get_line(uint8_t line_index, char *out, size_t capacity)
{
    if (out == NULL || capacity == 0U || line_index >= MODE_UI_LINE_COUNT)
    {
        return;
    }
    taskENTER_CRITICAL();
    strncpy(out, displayed_lines[line_index], capacity - 1U);
    out[capacity - 1U] = '\0';
    taskEXIT_CRITICAL();
}
