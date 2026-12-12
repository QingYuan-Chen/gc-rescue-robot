#include "mission_commands.h"

#include "debug/capture_commands.h"
#include "debug/cli_parse.h"
#include "debug/deliver_commands.h"
#include "mission/approach_p0.h"
#include "mission/capture_p1.h"
#include "mission/mission_deliver.h"
#include "mission/mission_match.h"
#include "mission/mission_opening.h"
#include "runtime/chassis.h"
#include "runtime/mode_ui.h"
#include "runtime/motion_history.h"

#include <stdio.h>
#include <string.h>

#define MISSION_CMD_RAD_TO_DEG 57.2957795f

bool mission_commands_any_active(void)
{
    return mission_match_is_active() || mission_opening_is_active() || approach_p0_is_active() ||
           capture_p1_is_active() || mission_deliver_is_active() ||
           capture_commands_auto_active() || deliver_commands_auto_active();
}

void mission_commands_abort_all(void)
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

static bool parse_corner(const char *arg, robot_start_corner_t *out)
{
    if (arg == NULL || out == NULL)
    {
        return false;
    }
    if (strcmp(arg, "auto") == 0) { *out = ROBOT_CORNER_AUTO; return true; }
    if (strcmp(arg, "s1") == 0 || strcmp(arg, "1") == 0) { *out = ROBOT_CORNER_S1; return true; }
    if (strcmp(arg, "s2") == 0 || strcmp(arg, "2") == 0) { *out = ROBOT_CORNER_S2; return true; }
    if (strcmp(arg, "s3") == 0 || strcmp(arg, "3") == 0) { *out = ROBOT_CORNER_S3; return true; }
    if (strcmp(arg, "s4") == 0 || strcmp(arg, "4") == 0) { *out = ROBOT_CORNER_S4; return true; }
    return false;
}

static void report_status(char *response, size_t capacity)
{
    mission_opening_status_t st;
    mission_opening_get_status(&st);
    float anc_rad = 0.0f;
    const bool anc_ok = motion_history_get_base_yaw_anchor(&anc_rad, NULL, NULL);

    snprintf(response, capacity,
             "OK mission state=%s res=%s team=%s corner=%s skip=%u "
             "anc=%u:%ld l_anc=%u early=%u dist=%ld trig=%ld unl=%u ret=%u ms=%lu\r\n",
             mission_opening_state_name(st.state),
             mission_opening_result_name(st.result),
             st.team_is_red ? "RED" : "BLUE",
             mode_ui_corner_name(st.corner),
             st.skip_bumps ? 1U : 0U,
             anc_ok ? 1U : 0U,
             cli_round_l(anc_rad * MISSION_CMD_RAD_TO_DEG),
             st.anchor_locked_at_launch ? 1U : 0U,
             st.obs_early_stopped ? 1U : 0U,
             cli_round_l(st.obs_stop_dist_mm),
             cli_round_l(st.obs_trigger_x_mm),
             st.unlocked ? 1U : 0U,
             (unsigned)st.retries,
             (unsigned long)st.elapsed_ms);
}

static void report_match_stat(char *response, size_t capacity)
{
    mission_match_status_t st;
    mission_match_get_status(&st);
    const unsigned long rem_s = (unsigned long)((st.remaining_ms + 999U) / 1000U);
    snprintf(response, capacity,
             "OK match state=%s res=%s team=%s corner=%s unl=%u rem_s=%lu trips=%u score=%u "
             "g=%u k=%u o=%u repos=%u unst=%u pick=%s fspots=%u\r\n",
             mission_match_state_name(st.state),
             mission_match_result_name(st.result),
             st.team_is_red ? "RED" : "BLUE",
             mode_ui_corner_name(st.corner),
             st.unlocked ? 1U : 0U,
             rem_s,
             (unsigned)st.trips_done,
             (unsigned)st.est_score,
             (unsigned)st.green_delivered,
             (unsigned)st.black_delivered,
             (unsigned)st.orange_delivered,
             (unsigned)st.reposition_count,
             (unsigned)st.unstick_count,
             mission_pick_kind_name(st.last_pick_kind),
             (unsigned)st.active_fail_spots);
}

static void report_match_config(char *response, size_t capacity)
{
    mission_match_config_t c;
    mission_match_get_config(&c);
    snprintf(response, capacity,
             "OK mission match cfg match_s=%lu scan_w=%ld repos_v=%ld repos_mm=%ld "
             "p_black=%ld%% stall=%u\r\n",
             (unsigned long)(c.match_duration_ms / 1000U),
             cli_round_l(c.scan_omega_dps),
             cli_round_l(c.repos_v_mm_s),
             cli_round_l(c.repos_dist_mm),
             cli_round_l(c.p_deliver_black * 100.0f),
             c.stall_enable ? 1U : 0U);
}

static bool execute_match_set(const char *param, const char *val_str, const char *extra,
                              char *response, size_t capacity)
{
    float val = 0.0f;
    if (param == NULL || val_str == NULL || extra != NULL || !cli_parse_float(val_str, &val))
    {
        snprintf(response, capacity,
                 "ERR mission match set; params: match_s|scan_w|repos_v|repos_mm|p_black|stall <val>\r\n");
        return true;
    }

    mission_match_config_t c;
    mission_match_get_config(&c);
    if (strcmp(param, "match_s") == 0)
    {
        if (val < 20.0f || val > 300.0f)
        {
            snprintf(response, capacity, "ERR match_s must be 20..300\r\n");
            return true;
        }
        c.match_duration_ms = (uint32_t)(val * 1000.0f + 0.5f);
    }
    else if (strcmp(param, "scan_w") == 0) { c.scan_omega_dps = val; }
    else if (strcmp(param, "repos_v") == 0) { c.repos_v_mm_s = val; }
    else if (strcmp(param, "repos_mm") == 0) { c.repos_dist_mm = val; }
    else if (strcmp(param, "p_black") == 0) { c.p_deliver_black = val; }
    else if (strcmp(param, "stall") == 0) { c.stall_enable = (val >= 0.5f); }
    else
    {
        snprintf(response, capacity, "ERR unknown mission match param\r\n");
        return true;
    }

    if (!mission_match_set_config(&c))
    {
        snprintf(response, capacity, "ERR mission match set value out of safe range\r\n");
        return true;
    }
    report_match_config(response, capacity);
    return true;
}

static void report_config(char *response, size_t capacity)
{
    mission_opening_config_t c;
    mission_opening_get_config(&c);
    snprintf(response, capacity,
             "OK mission cfg v_bump=%ld bump_clear=%ld obs_dist=%ld obs_stop=%ld obs_y=%ld scan_w=%ld\r\n",
             cli_round_l(c.v_bump_mm_s), cli_round_l(c.bump_clear_mm), cli_round_l(c.obs_dist_mm),
             cli_round_l(c.obs_stop_x_mm), cli_round_l(c.obs_corridor_y_mm),
             cli_round_l(c.scan_omega_dps));
}

static bool execute_set(const char *param, const char *val_str, const char *extra,
                        char *response, size_t capacity)
{
    float val = 0.0f;
    if (param == NULL || val_str == NULL || extra != NULL || !cli_parse_float(val_str, &val))
    {
        snprintf(response, capacity,
                 "ERR mission set; params: v_bump|bump_clear|obs_dist|obs_stop|obs_y|scan_w <val>\r\n");
        return true;
    }

    mission_opening_config_t c;
    mission_opening_get_config(&c);
    if (strcmp(param, "v_bump") == 0) { c.v_bump_mm_s = val; }
    else if (strcmp(param, "bump_clear") == 0) { c.bump_clear_mm = val; }
    else if (strcmp(param, "obs_dist") == 0) { c.obs_dist_mm = val; }
    else if (strcmp(param, "obs_stop") == 0) { c.obs_stop_x_mm = val; }
    else if (strcmp(param, "obs_y") == 0) { c.obs_corridor_y_mm = val; }
    else if (strcmp(param, "scan_w") == 0) { c.scan_omega_dps = val; }
    else
    {
        snprintf(response, capacity, "ERR unknown mission param\r\n");
        return true;
    }

    if (!mission_opening_set_config(&c))
    {
        snprintf(response, capacity, "ERR mission set value out of safe range\r\n");
        return true;
    }
    report_config(response, capacity);
    return true;
}

bool mission_commands_execute(char *line, uint32_t now_ms, char *response, size_t capacity)
{
    if (line == NULL || response == NULL || capacity == 0U)
    {
        return false;
    }
    if (strcmp(line, "mission") != 0 && strncmp(line, "mission ", 8U) != 0)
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
    char *arg5 = strtok_r(NULL, " \t", &save);

    if (action != NULL && strcmp(action, "get") == 0 && arg1 == NULL)
    {
        report_status(response, capacity);
        return true;
    }

    if (action != NULL && strcmp(action, "stat") == 0 && arg1 == NULL)
    {
        report_match_stat(response, capacity);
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

    if (action != NULL && strcmp(action, "match") == 0)
    {
        if (arg1 != NULL && strcmp(arg1, "cfg") == 0 && arg2 == NULL)
        {
            report_match_config(response, capacity);
            return true;
        }
        if (arg1 != NULL && strcmp(arg1, "set") == 0)
        {
            return execute_match_set(arg2, arg3, arg4, response, capacity);
        }
        snprintf(response, capacity, "ERR mission match; use: mission match cfg|set <param> <val>\r\n");
        return true;
    }

    if (action != NULL && strcmp(action, "corner") == 0 && arg2 == NULL)
    {
        robot_start_corner_t corner = ROBOT_CORNER_AUTO;
        if (!parse_corner(arg1, &corner))
        {
            snprintf(response, capacity, "ERR mission corner; use: auto|s1|s2|s3|s4\r\n");
            return true;
        }
        mode_ui_set_corner(corner);
        const robot_mode_t mode = mode_ui_get_mode();
        float off_deg = 0.0f;
        const bool has_off = mode_ui_corner_anchor_offset_deg(mode, corner, &off_deg);
        snprintf(response, capacity, "OK mission corner=%s team=%s off=%ld\r\n",
                 mode_ui_corner_name(corner), (mode == ROBOT_MODE_RED) ? "RED" : "BLUE",
                 has_off ? cli_round_l(off_deg) : 0L);
        return true;
    }

    if (action != NULL && strcmp(action, "stop") == 0 && arg1 == NULL)
    {
        mission_commands_abort_all();
        mode_ui_set_running(false);
        snprintf(response, capacity, "OK mission stop\r\n");
        return true;
    }

    if (action != NULL && strcmp(action, "run") == 0 && arg5 == NULL)
    {
        robot_start_corner_t corner = mode_ui_get_corner();
        bool has_corner = false;
        bool skip_bumps = false;
        bool start_unlocked = false;
        uint32_t duration_ms = 0U;
        char *args[4] = {arg1, arg2, arg3, arg4};

        for (unsigned i = 0U; i < 4U && args[i] != NULL; i++)
        {
            float sec = 0.0f;
            if (!has_corner && parse_corner(args[i], &corner))
            {
                has_corner = true;
            }
            else if (!skip_bumps && strcmp(args[i], "nobump") == 0)
            {
                skip_bumps = true;
            }
            else if (!start_unlocked && strcmp(args[i], "unlocked") == 0)
            {
                start_unlocked = true;
            }
            else if (duration_ms == 0U && cli_parse_float(args[i], &sec) &&
                     sec >= 20.0f && sec <= 300.0f)
            {
                duration_ms = (uint32_t)(sec * 1000.0f + 0.5f);
            }
            else
            {
                snprintf(response, capacity,
                         "ERR mission run; use: mission run [auto|s1..s4] [nobump] [unlocked] [sec]\r\n");
                return true;
            }
        }

        if (mission_commands_any_active())
        {
            snprintf(response, capacity, "ERR mission run rejected (busy)\r\n");
            return true;
        }
        if (has_corner)
        {
            mode_ui_set_corner(corner);
        }
        const bool team_is_red = (mode_ui_get_mode() == ROBOT_MODE_RED);
        if (!mission_match_start(team_is_red, corner, skip_bumps, start_unlocked, duration_ms,
                                 now_ms))
        {
            snprintf(response, capacity, "ERR mission run rejected (busy/imu)\r\n");
            return true;
        }
        mode_ui_set_running(true);
        mission_match_status_t st;
        mission_match_get_status(&st);
        snprintf(response, capacity,
                 "OK mission run team=%s corner=%s skip=%u unl=%u dur_s=%lu\r\n",
                 team_is_red ? "RED" : "BLUE", mode_ui_corner_name(corner),
                 skip_bumps ? 1U : 0U, start_unlocked ? 1U : 0U,
                 (unsigned long)(st.run_duration_ms / 1000U));
        return true;
    }

    if (action != NULL && strcmp(action, "first") == 0 && arg3 == NULL)
    {
        robot_start_corner_t corner = mode_ui_get_corner();
        bool has_corner = false;
        bool skip_bumps = false;
        char *args[2] = {arg1, arg2};

        for (unsigned i = 0U; i < 2U && args[i] != NULL; i++)
        {
            if (!has_corner && parse_corner(args[i], &corner))
            {
                has_corner = true;
            }
            else if (!skip_bumps && strcmp(args[i], "nobump") == 0)
            {
                skip_bumps = true;
            }
            else
            {
                snprintf(response, capacity,
                         "ERR mission first; use: mission first [auto|s1|s2|s3|s4] [nobump]\r\n");
                return true;
            }
        }

        if (mission_commands_any_active())
        {
            snprintf(response, capacity, "ERR mission first rejected (busy)\r\n");
            return true;
        }

        if (has_corner)
        {
            mode_ui_set_corner(corner);
        }
        const bool team_is_red = (mode_ui_get_mode() == ROBOT_MODE_RED);
        if (!mission_opening_start(team_is_red, corner, skip_bumps, now_ms))
        {
            snprintf(response, capacity, "ERR mission first rejected (busy/imu)\r\n");
            return true;
        }
        mode_ui_set_running(true);
        snprintf(response, capacity, "OK mission first team=%s corner=%s skip=%u\r\n",
                 team_is_red ? "RED" : "BLUE", mode_ui_corner_name(corner),
                 skip_bumps ? 1U : 0U);
        return true;
    }

    snprintf(response, capacity,
             "ERR unknown mission command; use: mission run/first/stat/corner/stop/get/cfg/set/match\r\n");
    return true;
}
