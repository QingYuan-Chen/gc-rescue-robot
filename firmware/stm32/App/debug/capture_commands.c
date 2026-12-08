#include "capture_commands.h"

#include "config/mission_config.h"
#include "debug/cli_parse.h"
#include "debug/deliver_commands.h"
#include "mission/approach_p0.h"
#include "mission/capture_p1.h"
#include "mission/mission_deliver.h"
#include "perception/vision_geo.h"
#include "runtime/mode_ui.h"

#include "FreeRTOS.h"
#include "task.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef enum
{
    CAPTURE_AUTO_IDLE = 0U,
    CAPTURE_AUTO_STARTING,
    CAPTURE_AUTO_APPROACHING,
    CAPTURE_AUTO_CAPTURING
} capture_auto_state_t;

static capture_auto_state_t auto_state;
static uint8_t auto_mask;
static bool auto_first_trip;

static long round_l(float value)
{
    return (value >= 0.0f) ? (long)(value + 0.5f) : (long)(value - 0.5f);
}

static bool parse_float(const char *text, float *out)
{
    return cli_parse_float(text, out);
}

static bool parse_target_mask(const char *name, uint8_t *out_mask)
{
    if (name == NULL || out_mask == NULL)
    {
        return false;
    }
    if (strcmp(name, "safe") == 0)
    {
        *out_mask = VISION_MASK_SAFE_OBJECTS;
        return true;
    }
    if (strcmp(name, "green") == 0)
    {
        *out_mask = VISION_MASK_GREEN_ONLY;
        return true;
    }
    if (strcmp(name, "orange") == 0)
    {
        *out_mask = VISION_MASK_ORANGE_ONLY;
        return true;
    }
    if (strcmp(name, "black") == 0)
    {
        *out_mask = VISION_MASK_PYRAMID_ONLY;
        return true;
    }
    return false;
}

static bool parse_trip_flag(const char *text, bool *out_first)
{
    if (text == NULL || out_first == NULL)
    {
        return false;
    }
    if (strcmp(text, "first") == 0)
    {
        *out_first = true;
        return true;
    }
    if (strcmp(text, "unlock") == 0)
    {
        *out_first = false;
        return true;
    }
    return false;
}

static const char *auto_state_name(capture_auto_state_t st)
{
    switch (st)
    {
    case CAPTURE_AUTO_STARTING:
    case CAPTURE_AUTO_APPROACHING:
        return "APPROACH";
    case CAPTURE_AUTO_CAPTURING:
        return "CAPTURE";
    default:
        return "IDLE";
    }
}

static void report_capture(char *response, size_t capacity)
{
    capture_p1_status_t st;
    capture_p1_get_status(&st);
    taskENTER_CRITICAL();
    const capture_auto_state_t a_st = auto_state;
    taskEXIT_CRITICAL();

    snprintf(response, capacity,
             "OK capture state=%s res=%s auto=%s first=%u mask=0x%02X cls=%u "
             "x=%ld y=%ld drive=%ld rem=%ld align=%u load=%s g=%u k=%u o=%u b=%u ms=%lu\r\n",
             capture_p1_state_name(st.state),
             capture_p1_result_name(st.result),
             auto_state_name(a_st),
             st.first_trip ? 1U : 0U,
             (unsigned)st.class_mask,
             (unsigned)st.locked_class_id,
             round_l(st.locked_x_mm),
             round_l(st.locked_y_mm),
             round_l(st.planned_drive_mm),
             round_l(st.remaining_mm),
             (unsigned)st.align_retries,
             capture_p1_load_name(st.load.type),
             (unsigned)st.load.green_count,
             (unsigned)st.load.black_count,
             (unsigned)st.load.orange_count,
             (unsigned)st.load.blue_count,
             (unsigned long)st.elapsed_ms);
}

static void report_ring_config(char *response, size_t capacity)
{
    capture_p1_ring_config_t c;
    capture_p1_get_ring_config(&c);
    snprintf(response, capacity,
             "OK capture cfg ring_cx=%ld ring_cy=%ld ring_rx=%ld ring_ry=%ld "
             "blue_rx=%ld blue_ry=%ld\r\n",
             round_l(c.ring_cx_mm), round_l(c.ring_cy_mm),
             round_l(c.ring_rx_mm), round_l(c.ring_ry_mm),
             round_l(c.blue_rx_mm), round_l(c.blue_ry_mm));
}

static bool execute_set(const char *param, const char *val_str, char *response, size_t capacity)
{
    float val = 0.0f;
    if (param == NULL || val_str == NULL || !parse_float(val_str, &val))
    {
        snprintf(response, capacity,
                 "ERR capture set; params: ring_cx|ring_cy|ring_rx|ring_ry|blue_rx|blue_ry <mm>\r\n");
        return true;
    }
    capture_p1_ring_config_t c;
    capture_p1_get_ring_config(&c);
    if (strcmp(param, "ring_cx") == 0) { c.ring_cx_mm = val; }
    else if (strcmp(param, "ring_cy") == 0) { c.ring_cy_mm = val; }
    else if (strcmp(param, "ring_rx") == 0) { c.ring_rx_mm = val; }
    else if (strcmp(param, "ring_ry") == 0) { c.ring_ry_mm = val; }
    else if (strcmp(param, "blue_rx") == 0) { c.blue_rx_mm = val; }
    else if (strcmp(param, "blue_ry") == 0) { c.blue_ry_mm = val; }
    else
    {
        snprintf(response, capacity, "ERR unknown capture param\r\n");
        return true;
    }
    if (!capture_p1_set_ring_config(&c))
    {
        snprintf(response, capacity, "ERR capture set value out of safe range\r\n");
        return true;
    }
    report_ring_config(response, capacity);
    return true;
}

void capture_commands_init(void)
{
    taskENTER_CRITICAL();
    auto_state = CAPTURE_AUTO_IDLE;
    auto_mask = 0U;
    auto_first_trip = false;
    taskEXIT_CRITICAL();
}

void capture_commands_abort(void)
{
    taskENTER_CRITICAL();
    auto_state = CAPTURE_AUTO_IDLE;
    taskEXIT_CRITICAL();
}

bool capture_commands_auto_active(void)
{
    taskENTER_CRITICAL();
    const bool active = (auto_state != CAPTURE_AUTO_IDLE);
    taskEXIT_CRITICAL();
    return active;
}

void capture_commands_step(uint32_t now_ms)
{
    taskENTER_CRITICAL();
    const capture_auto_state_t st = auto_state;
    const uint8_t mask = auto_mask;
    const bool first_trip = auto_first_trip;
    taskEXIT_CRITICAL();

    if (st == CAPTURE_AUTO_IDLE || st == CAPTURE_AUTO_STARTING)
    {
        return;
    }

    if (st == CAPTURE_AUTO_APPROACHING)
    {
        if (approach_p0_is_active())
        {
            return;
        }
        approach_p0_status_t app;
        approach_p0_get_status(&app);
        if (app.result == APPROACH_P0_RES_OK && capture_p1_start(mask, first_trip, now_ms))
        {
            taskENTER_CRITICAL();
            if (auto_state == CAPTURE_AUTO_APPROACHING)
            {
                auto_state = CAPTURE_AUTO_CAPTURING;
            }
            taskEXIT_CRITICAL();
        }
        else
        {
            taskENTER_CRITICAL();
            auto_state = CAPTURE_AUTO_IDLE;
            taskEXIT_CRITICAL();
        }
        return;
    }

    if (st == CAPTURE_AUTO_CAPTURING && !capture_p1_is_active())
    {
        taskENTER_CRITICAL();
        auto_state = CAPTURE_AUTO_IDLE;
        taskEXIT_CRITICAL();
    }
}

bool capture_commands_execute(char *line, uint32_t now_ms, char *response, size_t capacity)
{
    if (line == NULL || response == NULL || capacity == 0U)
    {
        return false;
    }
    if (strcmp(line, "capture") != 0 && strncmp(line, "capture ", 8U) != 0)
    {
        return false;
    }

    char *save = NULL;
    char *root = strtok_r(line, " \t", &save);
    (void)root;
    char *action = strtok_r(NULL, " \t", &save);
    char *arg1 = strtok_r(NULL, " \t", &save);
    char *arg2 = strtok_r(NULL, " \t", &save);
    char *arg3 = strtok_r(NULL, " \t", &save);
    char *extra = strtok_r(NULL, " \t", &save);

    if (action != NULL && strcmp(action, "get") == 0 && arg1 == NULL)
    {
        report_capture(response, capacity);
        return true;
    }

    if (action != NULL && strcmp(action, "cfg") == 0 && arg1 == NULL)
    {
        report_ring_config(response, capacity);
        return true;
    }

    if (action != NULL && strcmp(action, "set") == 0 && arg3 == NULL)
    {
        return execute_set(arg1, arg2, response, capacity);
    }

    if (action != NULL && strcmp(action, "stop") == 0 && arg1 == NULL)
    {
        capture_commands_abort();
        approach_p0_abort();
        capture_p1_abort();
        snprintf(response, capacity, "OK capture stop\r\n");
        return true;
    }

    if (action != NULL && strcmp(action, "start") == 0 && arg3 == NULL)
    {
        uint8_t mask = VISION_MASK_SAFE_OBJECTS;
        bool first_trip = false;
        if (arg1 != NULL)
        {
            if (parse_trip_flag(arg1, &first_trip) && arg2 == NULL)
            {
                if (first_trip) { mask = VISION_MASK_GREEN_ONLY; }
            }
            else if (parse_target_mask(arg1, &mask))
            {
                if (arg2 != NULL && !parse_trip_flag(arg2, &first_trip))
                {
                    snprintf(response, capacity,
                             "ERR capture start; use: capture start [safe|green|orange|black] [first|unlock]\r\n");
                    return true;
                }
            }
            else
            {
                snprintf(response, capacity,
                         "ERR capture start; use: capture start [safe|green|orange|black] [first|unlock]\r\n");
                return true;
            }
        }
        if (first_trip && mask != VISION_MASK_GREEN_ONLY)
        {
            snprintf(response, capacity, "ERR capture start first trip requires green mask\r\n");
            return true;
        }
        if (!capture_p1_start(mask, first_trip, now_ms))
        {
            snprintf(response, capacity, "ERR capture start rejected (busy/imu/arg)\r\n");
            return true;
        }
        snprintf(response, capacity, "OK capture start mask=0x%02X first=%u\r\n",
                 (unsigned)mask, first_trip ? 1U : 0U);
        return true;
    }

    if (action != NULL && strcmp(action, "auto") == 0 && extra == NULL)
    {
        uint8_t mask = VISION_MASK_SAFE_OBJECTS;
        float v_mm_s = MISSION_V_APPROACH_MM_S;
        bool first_trip = false;

        if (arg1 != NULL)
        {
            if (parse_trip_flag(arg1, &first_trip) && arg2 == NULL)
            {
                if (first_trip) { mask = VISION_MASK_GREEN_ONLY; }
            }
            else if (parse_target_mask(arg1, &mask))
            {
                if (arg2 != NULL)
                {
                    if (parse_trip_flag(arg2, &first_trip) && arg3 == NULL)
                    {
                    }
                    else if (parse_float(arg2, &v_mm_s))
                    {
                        if (arg3 != NULL && !parse_trip_flag(arg3, &first_trip))
                        {
                            snprintf(response, capacity,
                                     "ERR capture auto; use: capture auto [safe|green|orange|black] [v_mm_s] [first|unlock]\r\n");
                            return true;
                        }
                    }
                    else
                    {
                        snprintf(response, capacity,
                                 "ERR capture auto; use: capture auto [safe|green|orange|black] [v_mm_s] [first|unlock]\r\n");
                        return true;
                    }
                }
            }
            else
            {
                snprintf(response, capacity,
                         "ERR capture auto; use: capture auto [safe|green|orange|black] [v_mm_s] [first|unlock]\r\n");
                return true;
            }
        }

        if (first_trip && mask != VISION_MASK_GREEN_ONLY)
        {
            snprintf(response, capacity, "ERR capture auto first trip requires green mask\r\n");
            return true;
        }
        if (deliver_commands_auto_active() || capture_p1_is_active() || mission_deliver_is_active())
        {
            snprintf(response, capacity, "ERR capture auto rejected (busy)\r\n");
            return true;
        }

        /* 先以 STARTING 占位再启动子状态机，防止 debug_task 被 robot_task 抢占产生竞态或漏急停。 */
        taskENTER_CRITICAL();
        if (auto_state != CAPTURE_AUTO_IDLE)
        {
            taskEXIT_CRITICAL();
            snprintf(response, capacity, "ERR capture auto rejected (busy)\r\n");
            return true;
        }
        auto_mask = mask;
        auto_first_trip = first_trip;
        auto_state = CAPTURE_AUTO_STARTING;
        taskEXIT_CRITICAL();

        const bool team_is_red = (mode_ui_get_mode() == ROBOT_MODE_RED);
        if (!approach_p0_start(mask, v_mm_s, team_is_red, now_ms))
        {
            capture_commands_abort();
            snprintf(response, capacity, "ERR capture auto rejected (busy/imu/range)\r\n");
            return true;
        }

        bool aborted = false;
        taskENTER_CRITICAL();
        if (auto_state == CAPTURE_AUTO_STARTING)
        {
            auto_state = CAPTURE_AUTO_APPROACHING;
        }
        else
        {
            aborted = true;
        }
        taskEXIT_CRITICAL();
        if (aborted)
        {
            approach_p0_abort();
            snprintf(response, capacity, "ERR capture auto aborted\r\n");
            return true;
        }

        snprintf(response, capacity,
                 "OK capture auto mask=0x%02X v=%ld first=%u team=%s\r\n",
                 (unsigned)mask, round_l(v_mm_s), first_trip ? 1U : 0U,
                 team_is_red ? "RED" : "BLUE");
        return true;
    }

    snprintf(response, capacity,
             "ERR unknown capture command; use: capture start [safe|green|orange|black] [first|unlock] | "
             "capture auto [safe|green|orange|black] [v_mm_s] [first|unlock] | "
             "capture stop | capture get | capture cfg | capture set <param> <mm>\r\n");
    return true;
}
