#include "approach_commands.h"

#include "config/mission_config.h"
#include "mission/approach_p0.h"
#include "perception/vision_geo.h"
#include "runtime/mode_ui.h"
#include "runtime/motion_history.h"
#include "runtime/wheel_io.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define APPROACH_CMD_RAD_TO_MDEG (180000.0f / 3.14159265358979323846f)

static long round_l(float value)
{
    return (value >= 0.0f) ? (long)(value + 0.5f) : (long)(value - 0.5f);
}

static bool parse_float(const char *text, float *out)
{
    if (text == NULL || *text == '\0' || out == NULL)
    {
        return false;
    }
    char *end = NULL;
    errno = 0;
    const float value = strtof(text, &end);
    if (errno != 0 || end == text || *end != '\0' || !isfinite(value))
    {
        return false;
    }
    *out = value;
    return true;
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

static void format_deg10(float deg, char *sign_out, long *int_out, long *frac_out)
{
    const long deg10 = round_l(deg * 10.0f);
    *sign_out = (deg10 < 0L) ? '-' : '+';
    const long abs_deg10 = (deg10 < 0L) ? -deg10 : deg10;
    *int_out = abs_deg10 / 10L;
    *frac_out = abs_deg10 % 10L;
}

static void report_approach(char *response, size_t capacity)
{
    approach_p0_status_t st;
    approach_p0_get_status(&st);
    char t_sign = '+';
    long t_int = 0L;
    long t_frac = 0L;
    format_deg10(st.planned_turn_deg, &t_sign, &t_int, &t_frac);

    snprintf(response, capacity,
             "OK approach state=%s res=%s mask=0x%02X cls=%u team=%s lock=%u "
             "x=%ld y=%ld turn=%c%ld.%ld drive=%ld rem=%ld v=%ld miss=%u jump=%u ms=%lu\r\n",
             approach_p0_state_name(st.state),
             approach_p0_result_name(st.result),
             (unsigned)st.class_mask,
             (unsigned)st.locked_class_id,
             st.team_is_red ? "RED" : "BLUE",
             (unsigned)st.lock_samples,
             round_l(st.locked_x_mm),
             round_l(st.locked_y_mm),
             t_sign, t_int, t_frac,
             round_l(st.planned_drive_mm),
             round_l(st.remaining_mm),
             round_l(st.cruise_v_mm_s),
             (unsigned)st.miss_frames,
             (unsigned)st.jump_frames,
             (unsigned long)st.elapsed_ms);
}

static void report_motion(char *response, size_t capacity)
{
    motion_history_status_t mh;
    motion_history_get_status(&mh);
    const bool stopped = wheel_io_is_stopped();

    snprintf(response, capacity,
             "OK motion stopped=%u steady=%u v=%ld w=%ld samples=%lu "
             "base_yaw_v=%u base_yaw_mdeg=%ld corr_mdeg=%ld\r\n",
             stopped ? 1U : 0U,
             mh.cruise_steady ? 1U : 0U,
             round_l(mh.v_meas_mm_s),
             round_l(mh.omega_meas_dps),
             (unsigned long)mh.sample_count,
             mh.base_yaw_valid ? 1U : 0U,
             round_l(mh.base_yaw_rad * APPROACH_CMD_RAD_TO_MDEG),
             round_l(mh.base_yaw_last_corr_deg * 1000.0f));
}

bool approach_commands_execute(char *line, uint32_t now_ms, char *response, size_t capacity)
{
    if (line == NULL || response == NULL || capacity == 0U)
    {
        return false;
    }

    const bool is_approach = (strcmp(line, "approach") == 0 || strncmp(line, "approach ", 9U) == 0);
    const bool is_motion = (strcmp(line, "motion") == 0 || strncmp(line, "motion ", 7U) == 0);
    if (!is_approach && !is_motion)
    {
        return false;
    }

    char *save = NULL;
    char *root = strtok_r(line, " \t", &save);
    (void)root;
    char *action = strtok_r(NULL, " \t", &save);
    char *arg1 = strtok_r(NULL, " \t", &save);
    char *arg2 = strtok_r(NULL, " \t", &save);
    char *extra = strtok_r(NULL, " \t", &save);

    if (is_motion)
    {
        if (action != NULL && strcmp(action, "get") == 0 && arg1 == NULL)
        {
            report_motion(response, capacity);
            return true;
        }
        snprintf(response, capacity, "ERR unknown motion command; use: motion get\r\n");
        return true;
    }

    if (action != NULL && strcmp(action, "get") == 0 && arg1 == NULL)
    {
        report_approach(response, capacity);
        return true;
    }

    if (action != NULL && strcmp(action, "stop") == 0 && arg1 == NULL)
    {
        approach_p0_abort();
        snprintf(response, capacity, "OK approach stop\r\n");
        return true;
    }

    if (action != NULL && strcmp(action, "start") == 0 && extra == NULL)
    {
        uint8_t mask = VISION_MASK_SAFE_OBJECTS;
        float v_mm_s = MISSION_V_APPROACH_MM_S;
        if (arg1 != NULL)
        {
            if (!parse_target_mask(arg1, &mask))
            {
                snprintf(response, capacity,
                         "ERR approach start; use: approach start [safe|green|orange|black] [v_mm_s]\r\n");
                return true;
            }
            if (arg2 != NULL && !parse_float(arg2, &v_mm_s))
            {
                snprintf(response, capacity,
                         "ERR approach start invalid speed; range %ld..%ld\r\n",
                         (long)MISSION_V_APPROACH_MIN_MM_S, (long)MISSION_V_APPROACH_MAX_MM_S);
                return true;
            }
        }
        const bool team_is_red = (mode_ui_get_mode() == ROBOT_MODE_RED);
        if (!approach_p0_start(mask, v_mm_s, team_is_red, now_ms))
        {
            snprintf(response, capacity, "ERR approach start rejected (busy/imu/range)\r\n");
            return true;
        }
        snprintf(response, capacity,
                 "OK approach start mask=0x%02X v=%ld team=%s\r\n",
                 (unsigned)mask, round_l(v_mm_s), team_is_red ? "RED" : "BLUE");
        return true;
    }

    snprintf(response, capacity,
             "ERR unknown approach command; use: approach start [safe|green|orange|black] [v_mm_s] | approach stop | approach get\r\n");
    return true;
}
