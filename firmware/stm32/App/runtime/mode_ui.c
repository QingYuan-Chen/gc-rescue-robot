#include "mode_ui.h"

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
#define MODE_UI_ARM_REJECT_MS 1200U

/* 四行分别落在页 0 / 2 / 4 / 6，兼顾双色屏黄蓝分区与行间距可读性。 */
static const uint8_t line_pages[MODE_UI_LINE_COUNT] = {0U, 2U, 4U, 6U};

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
        return "P0";
    case SERVO_GIMBAL_OVERLOOK:
        return "P1";
    default:
        return "OF";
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

bool mode_ui_corner_anchor_offset_deg(robot_mode_t mode, robot_start_corner_t corner,
                                      float *out_deg)
{
    float deg = 0.0f;
    const bool is_red = (mode == ROBOT_MODE_RED);
    switch (corner)
    {
    case ROBOT_CORNER_S1:
        deg = is_red ? 135.0f : -45.0f;
        break;
    case ROBOT_CORNER_S2:
        deg = is_red ? -135.0f : 45.0f;
        break;
    case ROBOT_CORNER_S3:
        deg = is_red ? 45.0f : -135.0f;
        break;
    case ROBOT_CORNER_S4:
        deg = is_red ? -45.0f : 135.0f;
        break;
    case ROBOT_CORNER_AUTO:
    default:
        return false;
    }
    if (out_deg != NULL)
    {
        *out_deg = deg;
    }
    return true;
}

const char *mode_ui_mode_text(robot_mode_t mode)
{
    return mode == ROBOT_MODE_RED ? "MODE:RED" : "MODE:BLUE";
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

static const char *corner_tag_text(robot_mode_t mode, robot_start_corner_t corner)
{
    const bool is_red = (mode == ROBOT_MODE_RED);
    switch (corner)
    {
    case ROBOT_CORNER_S1:
        return is_red ? "S1+135" : "S1-45";
    case ROBOT_CORNER_S2:
        return is_red ? "S2-135" : "S2+45";
    case ROBOT_CORNER_S3:
        return is_red ? "S3+45" : "S3-135";
    case ROBOT_CORNER_S4:
        return is_red ? "S4-45" : "S4+135";
    case ROBOT_CORNER_AUTO:
    default:
        return "AUTO";
    }
}

static long clamp_deg_display(float deg)
{
    long v = round_to_long(deg);
    if (v > 999L) { v = 999L; }
    if (v < -999L) { v = -999L; }
    return v;
}

static void format_armed_screen(robot_mode_t mode, robot_start_corner_t corner,
                                const mode_ui_run_info_t *info,
                                char out_lines[MODE_UI_LINE_COUNT][MODE_UI_LINE_CAPACITY])
{
    const char *ctag = corner_tag_text(mode, corner);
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

static void format_config_screen(uint32_t now_ms, robot_mode_t mode, robot_start_corner_t corner,
                                 bool arm_rejected,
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

    const char *mode_short = team_is_red ? "RED" : "BLU";
    const char *pose_short = gimbal_short_text(servo.gimbal_pose);
    const char *ctag = corner_tag_text(mode, corner);
    const unsigned age_ms =
        (ui_vision_snap.obs_age_ms > 999U) ? 999U : (unsigned)ui_vision_snap.obs_age_ms;
    const unsigned n_tgts =
        (ui_vision_snap.detection.target_count > 99U)
            ? 99U
            : (unsigned)ui_vision_snap.detection.target_count;

    /* 第 0 行（页 0）：队色 + 出发角（含标准图偏角）+ 云台档位 + 链路/目标数。 */
    if (settling)
    {
        snprintf(out_lines[0], MODE_UI_LINE_CAPACITY, "%s %s %s STL", mode_short, ctag, pose_short);
    }
    else if (ui_vision_snap.link_state == VISION_LINK_OK_TARGETS ||
             ui_vision_snap.link_state == VISION_LINK_OK_EMPTY)
    {
        snprintf(out_lines[0], MODE_UI_LINE_CAPACITY, "%s %s %s N%02u",
                 mode_short, ctag, pose_short, n_tgts);
    }
    else if (ui_vision_snap.link_state == VISION_LINK_NEVER_SEEN)
    {
        snprintf(out_lines[0], MODE_UI_LINE_CAPACITY, "%s %s %s WAIT",
                 mode_short, ctag, pose_short);
    }
    else if (ui_vision_snap.link_state == VISION_LINK_TIMEOUT)
    {
        snprintf(out_lines[0], MODE_UI_LINE_CAPACITY, "%s %s %s LOST",
                 mode_short, ctag, pose_short);
    }
    else
    {
        snprintf(out_lines[0], MODE_UI_LINE_CAPACITY, "%s %s %s ERR",
                 mode_short, ctag, pose_short);
    }

    if (settling)
    {
        snprintf(out_lines[1], MODE_UI_LINE_CAPACITY, "GIMBAL SETTLING");
        snprintf(out_lines[2], MODE_UI_LINE_CAPACITY, "WAIT SERVO %ums",
                 (unsigned)VISION_GIMBAL_SETTLE_MS);
        snprintf(out_lines[3], MODE_UI_LINE_CAPACITY,
                 arm_rejected ? "CHK IMU/VIS FAIL!" : "AGE:%ums", age_ms);
        return;
    }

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
            if (arm_rejected)
            {
                snprintf(out_lines[3], MODE_UI_LINE_CAPACITY, "CHK IMU/VIS FAIL!");
            }
            else
            {
                char d_sign = '+';
                unsigned d_int = 0U, d_frac = 0U;
                split_deg10(ui_base_nav.divider_bearing_deg, &d_sign, &d_int, &d_frac);
                snprintf(out_lines[3], MODE_UI_LINE_CAPACITY, "B:%c%u.%ud D:%c%u.%ud",
                         b_sign, b_int, b_frac, d_sign, d_int, d_frac);
            }
        }
        else
        {
            snprintf(out_lines[1], MODE_UI_LINE_CAPACITY, "OWN BASE COARSE");
            snprintf(out_lines[2], MODE_UI_LINE_CAPACITY, "BASE ANG:%c%u.%ud",
                     b_sign, b_int, b_frac);
            if (arm_rejected)
            {
                snprintf(out_lines[3], MODE_UI_LINE_CAPACITY, "CHK IMU/VIS FAIL!");
            }
            else if (ui_base_nav.opp_base_seen)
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

    if (has_primary && vision_geo_is_valid(ui_primary.geo.status))
    {
        snprintf(out_lines[2], MODE_UI_LINE_CAPACITY, "X:%+ldmm Y:%+ldmm",
                 clamp_mm_display(ui_primary.geo.x_mm), clamp_mm_display(ui_primary.geo.y_mm));
    }
    else if (servo.gimbal_pose == SERVO_GIMBAL_OFF)
    {
        snprintf(out_lines[2], MODE_UI_LINE_CAPACITY, "HOLD PC2 -> P1/P0");
    }
    else
    {
        snprintf(out_lines[2], MODE_UI_LINE_CAPACITY, "X:----mm Y:----mm");
    }

    if (arm_rejected)
    {
        snprintf(out_lines[3], MODE_UI_LINE_CAPACITY, "CHK IMU/VIS FAIL!");
        return;
    }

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
        snprintf(out_lines[3], MODE_UI_LINE_CAPACITY, "HOLD PC1 -> ARM");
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
        format_config_screen(now_ms, mode, corner, arm_rejected, out_lines);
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

void mode_ui_init(uint32_t now_ms, bool pc1_pressed)
{
    taskENTER_CRITICAL();
    status = (mode_ui_status_t){
        .mode = ROBOT_MODE_BLUE,
        .corner = ROBOT_CORNER_AUTO,
        .ui_state = ROBOT_UI_CONFIG
    };
    memset(&run_info, 0, sizeof(run_info));
    key_init(&key_pc1, now_ms, pc1_pressed);
    key_init(&key_pc2, now_ms, false);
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

mode_ui_event_t mode_ui_poll_keys(uint32_t now_ms, bool pc1_pressed, bool pc2_pressed,
                                  bool self_check_ok)
{
    return mode_ui_poll_keys_ex(now_ms, pc1_pressed, pc2_pressed, self_check_ok, false);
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

void mode_ui_step(uint32_t now_ms, bool pc1_pressed)
{
    (void)mode_ui_poll_keys(now_ms, pc1_pressed, false, false);
    mode_ui_render_step(now_ms);
}

void mode_ui_task_run(void)
{
    soft_i2c_init();
    osDelay(OLED_POWER_UP_MS);
    init_display_and_draw(HAL_GetTick());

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
    strncpy(out, displayed_lines[line_index], capacity - 1U);
    out[capacity - 1U] = '\0';
    taskEXIT_CRITICAL();
}
