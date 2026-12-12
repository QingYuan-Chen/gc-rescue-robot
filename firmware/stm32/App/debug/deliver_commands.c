#include "deliver_commands.h"

#include "config/mission_config.h"
#include "debug/capture_commands.h"
#include "mission/approach_p0.h"
#include "mission/capture_p1.h"
#include "mission/mission_common.h"
#include "mission/mission_deliver.h"
#include "perception/vision_geo.h"
#include "debug/cli_parse.h"
#include "runtime/heading.h"
#include "runtime/mode_ui.h"
#include "runtime/motion_history.h"

#include <stdio.h>
#include <string.h>

#define DELIVER_CMD_RAD_TO_DEG 57.2957795f

static bool parse_profile(const char *name, mission_deliver_profile_t *out)
{
    if (name == NULL || out == NULL)
    {
        return false;
    }
    if (strcmp(name, "supply") == 0 || strcmp(name, "green") == 0)
    {
        *out = DELIVER_PROFILE_SUPPLY;
        return true;
    }
    if (strcmp(name, "pyramid") == 0 || strcmp(name, "black") == 0)
    {
        *out = DELIVER_PROFILE_PYRAMID;
        return true;
    }
    if (strcmp(name, "casualty") == 0 || strcmp(name, "orange") == 0)
    {
        *out = DELIVER_PROFILE_CASUALTY;
        return true;
    }
    return false;
}

static bool parse_turn_flag(const char *text, bool *out_turn)
{
    if (text == NULL || out_turn == NULL)
    {
        return false;
    }
    if (strcmp(text, "turn") == 0 || strcmp(text, "turn180") == 0)
    {
        *out_turn = true;
        return true;
    }
    if (strcmp(text, "noturn") == 0)
    {
        *out_turn = false;
        return true;
    }
    return false;
}

static void report_deliver(char *response, size_t capacity)
{
    mission_deliver_status_t st;
    mission_deliver_get_status(&st);
    float anchor_rad = 0.0f;
    const bool anchor_ok = motion_history_get_base_yaw_anchor(&anchor_rad, NULL, NULL);

    snprintf(response, capacity,
             "OK deliver state=%s res=%s auto=%s prof=%s first=%u unl=%u repush=%u shift=%u skew=%u "
             "div=%ld,%ld ey=%ld r=%ld trig=%ld act=%ld slide=%ld tot=%ld "
             "in=%u resid=%u anc=%u:%ld ms=%lu\r\n",
             mission_deliver_state_name(st.state),
             mission_deliver_result_name(st.result),
             capture_commands_chain_state_name(true),
             mission_deliver_profile_name(st.profile),
             st.first_trip ? 1U : 0U,
             st.first_trip_unlocked ? 1U : 0U,
             (unsigned)st.repush_count,
             (unsigned)st.shift_retries,
             (unsigned)st.skew_retries,
             cli_round_l(st.divider_x_mm),
             cli_round_l(st.divider_y_mm),
             cli_round_l(st.lateral_err_mm),
             cli_round_l(st.divider_rel_pos * 100.0f),
             cli_round_l(st.planned_trigger_mm),
             cli_round_l(st.push_metrics.trigger_actual_mm),
             cli_round_l(st.push_metrics.slide_mm),
             cli_round_l(st.push_metrics.total_mm),
             (unsigned)st.verify_in_slot_hits,
             (unsigned)st.verify_residual_hits,
             anchor_ok ? 1U : 0U,
             cli_round_l(anchor_rad * DELIVER_CMD_RAD_TO_DEG),
             (unsigned long)st.elapsed_ms);
}

static void report_config(char *response, size_t capacity)
{
    mission_deliver_config_t c;
    mission_deliver_get_config(&c);
    snprintf(response, capacity,
             "OK deliver cfg v=%ld/%ld/%ld d=%ld/%ld/%ld y_sup=%ld y_cas=%ld "
             "x_start=%ld x_stop=%ld repush_extra=%ld resid_x=%ld wheel_safe=%ld scan_w=%ld\r\n",
             cli_round_l(c.v_push_mm_s[0]), cli_round_l(c.v_push_mm_s[1]),
             cli_round_l(c.v_push_mm_s[2]), cli_round_l(c.d_brake_mm[0]),
             cli_round_l(c.d_brake_mm[1]), cli_round_l(c.d_brake_mm[2]),
             cli_round_l(c.y_supply_mm), cli_round_l(c.y_casualty_mm),
             cli_round_l(c.x_push_start_mm), cli_round_l(c.x_stop_offset_mm),
             cli_round_l(c.repush_extra_mm), cli_round_l(c.residual_extra_x_mm),
             cli_round_l(c.wheel_safe_mm), cli_round_l(c.scan_omega_dps));
}

void deliver_commands_init(void)
{
    capture_commands_init();
}

void deliver_commands_abort(void)
{
    capture_commands_abort();
}

bool deliver_commands_auto_active(void)
{
    return capture_commands_deliver_auto_active();
}

void deliver_commands_step(uint32_t now_ms)
{
    capture_commands_step_deliver(now_ms);
}

static bool execute_start_or_push(bool skip_search, char *arg1, char *arg2, char *arg3,
                                  char *extra, uint32_t now_ms, char *response, size_t capacity)
{
    if (extra != NULL)
    {
        snprintf(response, capacity,
                 "ERR deliver %s; use: deliver %s [supply|pyramid|casualty] [first|unlock] [turn|noturn]\r\n",
                 skip_search ? "push" : "start", skip_search ? "push" : "start");
        return true;
    }

    mission_deliver_profile_t prof = DELIVER_PROFILE_SUPPLY;
    bool first_trip = false;
    bool turn_away = false;
    char *args[3] = {arg1, arg2, arg3};
    bool has_prof = false;
    bool has_trip = false;
    bool has_turn = false;

    for (unsigned i = 0U; i < 3U && args[i] != NULL; i++)
    {
        if (!has_prof && parse_profile(args[i], &prof))
        {
            has_prof = true;
        }
        else if (!has_trip && cli_parse_trip_flag(args[i], &first_trip))
        {
            has_trip = true;
        }
        else if (!has_turn && parse_turn_flag(args[i], &turn_away))
        {
            has_turn = true;
        }
        else
        {
            snprintf(response, capacity,
                     "ERR deliver %s; use: deliver %s [supply|pyramid|casualty] [first|unlock] [turn|noturn]\r\n",
                     skip_search ? "push" : "start", skip_search ? "push" : "start");
            return true;
        }
    }

    if (first_trip && prof != DELIVER_PROFILE_SUPPLY)
    {
        snprintf(response, capacity, "ERR deliver first trip requires supply profile\r\n");
        return true;
    }
    if (mission_supervisor_is_active() || deliver_commands_auto_active() ||
        capture_commands_auto_active())
    {
        snprintf(response, capacity, "ERR deliver rejected (auto busy)\r\n");
        return true;
    }

    const bool team_is_red = (mode_ui_get_mode() == ROBOT_MODE_RED);
    if (!mission_deliver_start(prof, team_is_red, first_trip, skip_search, turn_away, now_ms))
    {
        snprintf(response, capacity, "ERR deliver rejected (busy/imu/arg)\r\n");
        return true;
    }
    snprintf(response, capacity, "OK deliver %s prof=%s team=%s first=%u turn=%u\r\n",
             skip_search ? "push" : "start",
             mission_deliver_profile_name(prof),
             team_is_red ? "RED" : "BLUE",
             first_trip ? 1U : 0U,
             turn_away ? 1U : 0U);
    return true;
}

static bool execute_set(const char *param, const char *val_str, const char *extra,
                        char *response, size_t capacity)
{
    float val = 0.0f;
    if (param == NULL || val_str == NULL || extra != NULL || !cli_parse_float(val_str, &val))
    {
        snprintf(response, capacity,
                 "ERR deliver set; params: v_supply|v_pyramid|v_casualty|d_supply|d_pyramid|"
                 "d_casualty|y_supply|y_casualty|x_start|x_stop|repush_extra|resid_x|wheel_safe|scan_w <val>\r\n");
        return true;
    }

    mission_deliver_config_t c;
    mission_deliver_get_config(&c);
    if (strcmp(param, "v_supply") == 0) { c.v_push_mm_s[0] = val; }
    else if (strcmp(param, "v_pyramid") == 0) { c.v_push_mm_s[1] = val; }
    else if (strcmp(param, "v_casualty") == 0) { c.v_push_mm_s[2] = val; }
    else if (strcmp(param, "d_supply") == 0) { c.d_brake_mm[0] = val; }
    else if (strcmp(param, "d_pyramid") == 0) { c.d_brake_mm[1] = val; }
    else if (strcmp(param, "d_casualty") == 0) { c.d_brake_mm[2] = val; }
    else if (strcmp(param, "y_supply") == 0) { c.y_supply_mm = val; }
    else if (strcmp(param, "y_casualty") == 0) { c.y_casualty_mm = val; }
    else if (strcmp(param, "x_start") == 0) { c.x_push_start_mm = val; }
    else if (strcmp(param, "x_stop") == 0) { c.x_stop_offset_mm = val; }
    else if (strcmp(param, "repush_extra") == 0) { c.repush_extra_mm = val; }
    else if (strcmp(param, "resid_x") == 0) { c.residual_extra_x_mm = val; }
    else if (strcmp(param, "wheel_safe") == 0) { c.wheel_safe_mm = val; }
    else if (strcmp(param, "scan_w") == 0) { c.scan_omega_dps = val; }
    else
    {
        snprintf(response, capacity, "ERR unknown deliver param\r\n");
        return true;
    }

    if (!mission_deliver_set_config(&c))
    {
        snprintf(response, capacity, "ERR deliver set value out of safe range\r\n");
        return true;
    }
    report_config(response, capacity);
    return true;
}

bool deliver_commands_execute(char *line, uint32_t now_ms, char *response, size_t capacity)
{
    if (line == NULL || response == NULL || capacity == 0U)
    {
        return false;
    }
    if (strcmp(line, "deliver") != 0 && strncmp(line, "deliver ", 8U) != 0)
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
    char *arg4 = strtok_r(NULL, " \t", &save);
    char *extra = strtok_r(NULL, " \t", &save);

    if (action != NULL && strcmp(action, "get") == 0 && arg1 == NULL)
    {
        report_deliver(response, capacity);
        return true;
    }

    if (action != NULL && strcmp(action, "cfg") == 0 && arg1 == NULL)
    {
        report_config(response, capacity);
        return true;
    }

    if (action != NULL && strcmp(action, "set") == 0)
    {
        return execute_set(arg1, arg2, arg3, response, capacity);
    }

    if (action != NULL && strcmp(action, "anchor") == 0 && arg2 == NULL)
    {
        if (arg1 == NULL)
        {
            heading_status_t h;
            heading_get_status(&h);
            if (!h.valid)
            {
                snprintf(response, capacity, "ERR deliver anchor (heading invalid)\r\n");
                return true;
            }
            motion_history_set_base_yaw_anchor(h.yaw_rad, now_ms);
            snprintf(response, capacity, "OK deliver anchor set yaw=%ld\r\n",
                     cli_round_l(h.yaw_rad * DELIVER_CMD_RAD_TO_DEG));
            return true;
        }
        if (strcmp(arg1, "clear") == 0)
        {
            motion_history_clear_base_yaw_anchor();
            snprintf(response, capacity, "OK deliver anchor cleared\r\n");
            return true;
        }
        snprintf(response, capacity, "ERR deliver anchor; use: deliver anchor [clear]\r\n");
        return true;
    }

    if (action != NULL && strcmp(action, "stop") == 0 && arg1 == NULL)
    {
        deliver_commands_abort();
        approach_p0_abort();
        capture_p1_abort();
        mission_deliver_abort();
        snprintf(response, capacity, "OK deliver stop\r\n");
        return true;
    }

    if (action != NULL && strcmp(action, "start") == 0)
    {
        return execute_start_or_push(false, arg1, arg2, arg3, arg4, now_ms, response, capacity);
    }

    if (action != NULL && strcmp(action, "push") == 0)
    {
        return execute_start_or_push(true, arg1, arg2, arg3, arg4, now_ms, response, capacity);
    }

    if (action != NULL && strcmp(action, "auto") == 0 && extra == NULL)
    {
        uint8_t mask = VISION_MASK_SAFE_OBJECTS;
        float v_mm_s = MISSION_V_APPROACH_MM_S;
        bool first_trip = false;
        bool turn_away = false;
        bool has_mask = false;
        bool has_v = false;
        bool has_trip = false;
        bool has_turn = false;
        char *args[4] = {arg1, arg2, arg3, arg4};

        for (unsigned i = 0U; i < 4U && args[i] != NULL; i++)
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
            else if (!has_turn && parse_turn_flag(args[i], &turn_away))
            {
                has_turn = true;
            }
            else
            {
                snprintf(response, capacity,
                         "ERR deliver auto; use: deliver auto [safe|green|orange|black] [v] [first|unlock] [turn|noturn]\r\n");
                return true;
            }
        }
        if (first_trip && !has_mask)
        {
            mask = VISION_MASK_GREEN_ONLY;
        }
        if (first_trip && mask != VISION_MASK_GREEN_ONLY)
        {
            snprintf(response, capacity, "ERR deliver auto first trip requires green mask\r\n");
            return true;
        }

        const bool team_is_red = (mode_ui_get_mode() == ROBOT_MODE_RED);
        const capture_chain_start_res_t res = capture_commands_start_chain(
            mask, v_mm_s, first_trip, true, team_is_red, turn_away, now_ms);
        if (res == CAPTURE_CHAIN_START_BUSY)
        {
            snprintf(response, capacity, "ERR deliver auto rejected (busy)\r\n");
            return true;
        }
        if (res == CAPTURE_CHAIN_START_REJECTED)
        {
            snprintf(response, capacity, "ERR deliver auto rejected (busy/imu/range)\r\n");
            return true;
        }
        if (res == CAPTURE_CHAIN_START_ABORTED)
        {
            snprintf(response, capacity, "ERR deliver auto aborted\r\n");
            return true;
        }

        snprintf(response, capacity,
                 "OK deliver auto mask=0x%02X v=%ld first=%u turn=%u team=%s\r\n",
                 (unsigned)mask, cli_round_l(v_mm_s), first_trip ? 1U : 0U,
                 turn_away ? 1U : 0U, team_is_red ? "RED" : "BLUE");
        return true;
    }

    snprintf(response, capacity,
             "ERR unknown deliver command; use: deliver start/push/auto/stop/get/cfg/set/anchor\r\n");
    return true;
}
