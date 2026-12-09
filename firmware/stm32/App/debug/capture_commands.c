#include "capture_commands.h"

#include "config/mission_config.h"
#include "mission/approach_p0.h"
#include "mission/capture_p1.h"
#include "mission/mission_common.h"
#include "mission/mission_deliver.h"
#include "perception/vision_geo.h"
#include "debug/cli_parse.h"
#include "runtime/mode_ui.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdio.h>
#include <string.h>

typedef enum
{
    CHAIN_AUTO_IDLE = 0U,
    CHAIN_AUTO_STARTING,
    CHAIN_AUTO_APPROACHING,
    CHAIN_AUTO_CAPTURING,
    CHAIN_AUTO_DELIVERING
} chain_auto_state_t;

static chain_auto_state_t chain_state;
static bool chain_with_deliver;
static uint8_t chain_mask;
static bool chain_first_trip;
static bool chain_team_is_red;
static bool chain_turn_away;

const char *capture_commands_chain_state_name(bool for_deliver)
{
    taskENTER_CRITICAL();
    const chain_auto_state_t st = chain_state;
    const bool is_del = chain_with_deliver;
    taskEXIT_CRITICAL();

    if (st == CHAIN_AUTO_IDLE || is_del != for_deliver)
    {
        return "IDLE";
    }
    switch (st)
    {
    case CHAIN_AUTO_STARTING:
    case CHAIN_AUTO_APPROACHING:
        return "APPROACH";
    case CHAIN_AUTO_CAPTURING:
        return "CAPTURE";
    case CHAIN_AUTO_DELIVERING:
        return "DELIVER";
    default:
        return "IDLE";
    }
}

static void report_capture(char *response, size_t capacity)
{
    capture_p1_status_t st;
    capture_p1_get_status(&st);

    snprintf(response, capacity,
             "OK capture state=%s res=%s auto=%s first=%u mask=0x%02X cls=%u "
             "x=%ld y=%ld drive=%ld rem=%ld align=%u load=%s g=%u k=%u o=%u b=%u ms=%lu\r\n",
             capture_p1_state_name(st.state),
             capture_p1_result_name(st.result),
             capture_commands_chain_state_name(false),
             st.first_trip ? 1U : 0U,
             (unsigned)st.class_mask,
             (unsigned)st.locked_class_id,
             cli_round_l(st.locked_x_mm),
             cli_round_l(st.locked_y_mm),
             cli_round_l(st.planned_drive_mm),
             cli_round_l(st.remaining_mm),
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
             cli_round_l(c.ring_cx_mm), cli_round_l(c.ring_cy_mm),
             cli_round_l(c.ring_rx_mm), cli_round_l(c.ring_ry_mm),
             cli_round_l(c.blue_rx_mm), cli_round_l(c.blue_ry_mm));
}

static bool execute_set(const char *param, const char *val_str, const char *extra,
                        char *response, size_t capacity)
{
    float val = 0.0f;
    if (param == NULL || val_str == NULL || extra != NULL || !cli_parse_float(val_str, &val))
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
    chain_state = CHAIN_AUTO_IDLE;
    chain_with_deliver = false;
    chain_mask = 0U;
    chain_first_trip = false;
    chain_team_is_red = true;
    chain_turn_away = false;
    taskEXIT_CRITICAL();
}

void capture_commands_abort(void)
{
    taskENTER_CRITICAL();
    chain_state = CHAIN_AUTO_IDLE;
    taskEXIT_CRITICAL();
}

bool capture_commands_auto_active(void)
{
    taskENTER_CRITICAL();
    const bool active = (chain_state != CHAIN_AUTO_IDLE && !chain_with_deliver);
    taskEXIT_CRITICAL();
    return active;
}

bool capture_commands_deliver_auto_active(void)
{
    taskENTER_CRITICAL();
    const bool active = (chain_state != CHAIN_AUTO_IDLE && chain_with_deliver);
    taskEXIT_CRITICAL();
    return active;
}

capture_chain_start_res_t capture_commands_start_chain(uint8_t mask, float v_mm_s, bool first_trip,
                                                       bool chain_deliver, bool team_is_red,
                                                       bool turn_away, uint32_t now_ms)
{
    if (mission_supervisor_is_active() || mission_owner_current() != MISSION_OWNER_NONE ||
        capture_p1_is_active() || mission_deliver_is_active())
    {
        return CAPTURE_CHAIN_START_BUSY;
    }

    /* 先以 STARTING 占位再启动子状态机，防止 debug_task 被 robot_task 抢占产生竞态或漏急停。 */
    taskENTER_CRITICAL();
    if (chain_state != CHAIN_AUTO_IDLE)
    {
        taskEXIT_CRITICAL();
        return CAPTURE_CHAIN_START_BUSY;
    }
    chain_with_deliver = chain_deliver;
    chain_mask = mask;
    chain_first_trip = first_trip;
    chain_team_is_red = team_is_red;
    chain_turn_away = turn_away;
    chain_state = CHAIN_AUTO_STARTING;
    taskEXIT_CRITICAL();

    /* 首趟联调必须走 approach_p0_start_first_trip() 启用严格隔离单绿过滤。 */
    const bool started = first_trip
                             ? approach_p0_start_first_trip(v_mm_s, team_is_red, now_ms)
                             : approach_p0_start(mask, v_mm_s, team_is_red, now_ms);
    if (!started)
    {
        capture_commands_abort();
        return CAPTURE_CHAIN_START_REJECTED;
    }

    bool aborted = false;
    taskENTER_CRITICAL();
    if (chain_state == CHAIN_AUTO_STARTING)
    {
        chain_state = CHAIN_AUTO_APPROACHING;
    }
    else
    {
        aborted = true;
    }
    taskEXIT_CRITICAL();
    if (aborted)
    {
        approach_p0_abort();
        return CAPTURE_CHAIN_START_ABORTED;
    }
    return CAPTURE_CHAIN_START_OK;
}

static void step_chain(bool for_deliver, uint32_t now_ms)
{
    taskENTER_CRITICAL();
    const chain_auto_state_t st = chain_state;
    const bool is_del = chain_with_deliver;
    const uint8_t mask = chain_mask;
    const bool first_trip = chain_first_trip;
    const bool team_is_red = chain_team_is_red;
    const bool turn_away = chain_turn_away;
    taskEXIT_CRITICAL();

    if (st == CHAIN_AUTO_IDLE || st == CHAIN_AUTO_STARTING || is_del != for_deliver)
    {
        return;
    }

    if (st == CHAIN_AUTO_APPROACHING)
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
            if (chain_state == CHAIN_AUTO_APPROACHING)
            {
                chain_state = CHAIN_AUTO_CAPTURING;
            }
            taskEXIT_CRITICAL();
        }
        else
        {
            capture_commands_abort();
        }
        return;
    }

    if (st == CHAIN_AUTO_CAPTURING)
    {
        if (capture_p1_is_active())
        {
            return;
        }
        if (!is_del)
        {
            capture_commands_abort();
            return;
        }
        capture_p1_status_t cap;
        capture_p1_get_status(&cap);
        if (cap.result == CAPTURE_P1_RES_OK && cap.load.type != CAPTURE_LOAD_NONE)
        {
            mission_deliver_profile_t prof = DELIVER_PROFILE_SUPPLY;
            if (cap.load.type == CAPTURE_LOAD_CASUALTY)
            {
                prof = DELIVER_PROFILE_CASUALTY;
            }
            else if (cap.load.black_count > 0U)
            {
                prof = DELIVER_PROFILE_PYRAMID;
            }
            if (mission_deliver_start(prof, team_is_red, first_trip, false, turn_away, now_ms))
            {
                taskENTER_CRITICAL();
                if (chain_state == CHAIN_AUTO_CAPTURING)
                {
                    chain_state = CHAIN_AUTO_DELIVERING;
                }
                taskEXIT_CRITICAL();
                return;
            }
        }
        capture_commands_abort();
        return;
    }

    if (st == CHAIN_AUTO_DELIVERING && !mission_deliver_is_active())
    {
        capture_commands_abort();
    }
}

void capture_commands_step(uint32_t now_ms)
{
    step_chain(false, now_ms);
}

void capture_commands_step_deliver(uint32_t now_ms)
{
    step_chain(true, now_ms);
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

    if (action != NULL && strcmp(action, "set") == 0)
    {
        return execute_set(arg1, arg2, arg3, response, capacity);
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
        bool has_mask = false;
        bool has_trip = false;
        char *args[2] = {arg1, arg2};
        for (unsigned i = 0U; i < 2U && args[i] != NULL; i++)
        {
            if (!has_mask && cli_parse_target_mask(args[i], &mask))
            {
                has_mask = true;
            }
            else if (!has_trip && cli_parse_trip_flag(args[i], &first_trip))
            {
                has_trip = true;
            }
            else
            {
                snprintf(response, capacity,
                         "ERR capture start; use: capture start [safe|green|orange|black] [first|unlock]\r\n");
                return true;
            }
        }
        if (first_trip && !has_mask)
        {
            mask = VISION_MASK_GREEN_ONLY;
        }
        if (first_trip && mask != VISION_MASK_GREEN_ONLY)
        {
            snprintf(response, capacity, "ERR capture start first trip requires green mask\r\n");
            return true;
        }
        if (mission_supervisor_is_active() || capture_commands_auto_active() ||
            capture_commands_deliver_auto_active())
        {
            snprintf(response, capacity, "ERR capture start rejected (busy)\r\n");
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
        bool has_mask = false;
        bool has_v = false;
        bool has_trip = false;
        char *args[3] = {arg1, arg2, arg3};

        for (unsigned i = 0U; i < 3U && args[i] != NULL; i++)
        {
            if (!has_mask && cli_parse_target_mask(args[i], &mask))
            {
                has_mask = true;
            }
            else if (!has_v && cli_parse_float(args[i], &v_mm_s))
            {
                has_v = true;
            }
            else if (!has_trip && cli_parse_trip_flag(args[i], &first_trip))
            {
                has_trip = true;
            }
            else
            {
                snprintf(response, capacity,
                         "ERR capture auto; use: capture auto [safe|green|orange|black] [v_mm_s] [first|unlock]\r\n");
                return true;
            }
        }
        if (first_trip && !has_mask)
        {
            mask = VISION_MASK_GREEN_ONLY;
        }
        if (first_trip && mask != VISION_MASK_GREEN_ONLY)
        {
            snprintf(response, capacity, "ERR capture auto first trip requires green mask\r\n");
            return true;
        }

        const bool team_is_red = (mode_ui_get_mode() == ROBOT_MODE_RED);
        const capture_chain_start_res_t res = capture_commands_start_chain(
            mask, v_mm_s, first_trip, false, team_is_red, false, now_ms);
        if (res == CAPTURE_CHAIN_START_BUSY)
        {
            snprintf(response, capacity, "ERR capture auto rejected (busy)\r\n");
            return true;
        }
        if (res == CAPTURE_CHAIN_START_REJECTED)
        {
            snprintf(response, capacity, "ERR capture auto rejected (busy/imu/range)\r\n");
            return true;
        }
        if (res == CAPTURE_CHAIN_START_ABORTED)
        {
            snprintf(response, capacity, "ERR capture auto aborted\r\n");
            return true;
        }

        snprintf(response, capacity,
                 "OK capture auto mask=0x%02X v=%ld first=%u team=%s\r\n",
                 (unsigned)mask, cli_round_l(v_mm_s), first_trip ? 1U : 0U,
                 team_is_red ? "RED" : "BLUE");
        return true;
    }

    snprintf(response, capacity,
             "ERR unknown capture command; use: capture start [safe|green|orange|black] [first|unlock] | "
             "capture auto [safe|green|orange|black] [v_mm_s] [first|unlock] | "
             "capture stop | capture get | capture cfg | capture set <param> <mm>\r\n");
    return true;
}
