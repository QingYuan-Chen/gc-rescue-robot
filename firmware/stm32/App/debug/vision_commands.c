#include "vision_commands.h"

#include "bsp/servo.h"
#include "bsp/vision_uart.h"
#include "config/vision_calib_config.h"
#include "mission/approach_p0.h"
#include "perception/vision_geo.h"
#include "perception/vision_obs.h"
#include "protocol/vision_protocol.h"
#include "runtime/mode_ui.h"
#include "runtime/motion_history.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VISION_STREAM_DEFAULT_PERIOD_MS 100U
#define VISION_STREAM_MIN_PERIOD_MS 40U
#define VISION_STREAM_MAX_PERIOD_MS 2000U

/* 仅由 debug_task（或宿主机单线程测试）访问，静态复用以降低调试任务栈占用。 */
static vision_snapshot_t cmd_snap;
static vision_geo_primary_t cmd_primary;
static vision_base_nav_t cmd_base_nav;
static bool stream_enabled;
static bool stream_has_sent;
static uint32_t stream_period_ms = VISION_STREAM_DEFAULT_PERIOD_MS;
static uint32_t stream_last_ms;

static const char *pose_short_name(servo_gimbal_pose_t pose)
{
    if (pose == SERVO_GIMBAL_SEARCH) { return "P0"; }
    if (pose == SERVO_GIMBAL_OVERLOOK) { return "P1"; }
    return "OFF";
}

static bool parse_u32(const char *text, int base, uint32_t max_value, uint32_t *out)
{
    if (text == NULL || *text == '\0' || text[0] == '-' || text[0] == '+')
    {
        return false;
    }
    char *end = NULL;
    errno = 0;
    const unsigned long val = strtoul(text, &end, base);
    if (errno != 0 || end == text || *end != '\0' || val > max_value)
    {
        return false;
    }
    *out = (uint32_t)val;
    return true;
}

static long round_mm(float value)
{
    return (value >= 0.0f) ? (long)(value + 0.5f) : (long)(value - 0.5f);
}

static void format_deg10(float deg, char *sign_out, long *int_out, long *frac_out)
{
    const long deg10 = (deg >= 0.0f) ? (long)(deg * 10.0f + 0.5f) : (long)(deg * 10.0f - 0.5f);
    *sign_out = (deg10 < 0L) ? '-' : '+';
    const long abs_deg10 = (deg10 < 0L) ? -deg10 : deg10;
    *int_out = abs_deg10 / 10L;
    *frac_out = abs_deg10 % 10L;
}

static void emit_vision_get(uint32_t now_ms, vision_commands_emit_t emit)
{
    servo_status_t servo;
    vision_obs_get_snapshot(now_ms, &cmd_snap);
    servo_get_status(&servo);
    const bool settling = vision_geo_is_settling(&servo, now_ms);

    char line_buf[256];
    snprintf(line_buf, sizeof(line_buf),
             "OK vision state=%s fresh=%u trunc=%u session=%u seq=%u age_ms=%lu "
             "rx_elapsed_ms=%lu model=%u pose=%u settling=%u dev_status=%u img=%ux%u count=%u\r\n",
             vision_link_state_name(cmd_snap.link_state),
             cmd_snap.fresh ? 1U : 0U,
             cmd_snap.truncated ? 1U : 0U,
             (unsigned)cmd_snap.session_id,
             (unsigned)cmd_snap.seq,
             (unsigned long)cmd_snap.obs_age_ms,
             (unsigned long)cmd_snap.rx_elapsed_ms,
             (unsigned)cmd_snap.detection.model_ver,
             (unsigned)cmd_snap.detection.pose_id,
             settling ? 1U : 0U,
             (unsigned)cmd_snap.detection.status,
             (unsigned)cmd_snap.detection.img_w,
             (unsigned)cmd_snap.detection.img_h,
             (unsigned)cmd_snap.detection.target_count);
    emit(line_buf);

    if (cmd_snap.link_state != VISION_LINK_OK_TARGETS)
    {
        return;
    }
    for (uint8_t i = 0U; i < cmd_snap.detection.target_count; i++)
    {
        const vision_target_t *t = &cmd_snap.detection.targets[i];
        vision_geo_point_t geo;
        vision_geo_status_t geo_st = VISION_GEO_ERR_SETTLING;
        if (!settling)
        {
            geo_st = vision_geo_project_target(
                servo.gimbal_pose, cmd_snap.detection.img_w, cmd_snap.detection.img_h, t, &geo);
        }
        else
        {
            memset(&geo, 0, sizeof(geo));
            geo.status = VISION_GEO_ERR_SETTLING;
        }
        if (vision_geo_is_valid(geo_st))
        {
            char sign = '+';
            long d_int = 0L, d_frac = 0L;
            format_deg10(geo.bearing_deg, &sign, &d_int, &d_frac);
            snprintf(line_buf, sizeof(line_buf),
                     "OK vision tgt[%u] cls=%u(%s) score=%u cx=%u cy=%u w=%u h=%u tid=%u "
                     "geo=%s x_mm=%ld y_mm=%ld ang=%c%ld.%ld gw_mm=%ld\r\n",
                     (unsigned)i,
                     (unsigned)t->class_id,
                     vision_class_name(t->class_id),
                     (unsigned)t->score_permille,
                     (unsigned)t->cx,
                     (unsigned)t->cy,
                     (unsigned)t->w,
                     (unsigned)t->h,
                     (unsigned)t->track_id,
                     vision_geo_status_name(geo_st),
                     round_mm(geo.x_mm),
                     round_mm(geo.y_mm),
                     sign,
                     d_int,
                     d_frac,
                     round_mm(geo.ground_width_mm));
        }
        else if (geo_st == VISION_GEO_ERR_MERGED_BOX)
        {
            snprintf(line_buf, sizeof(line_buf),
                     "OK vision tgt[%u] cls=%u(%s) score=%u cx=%u cy=%u w=%u h=%u tid=%u "
                     "geo=%s gw_mm=%ld\r\n",
                     (unsigned)i,
                     (unsigned)t->class_id,
                     vision_class_name(t->class_id),
                     (unsigned)t->score_permille,
                     (unsigned)t->cx,
                     (unsigned)t->cy,
                     (unsigned)t->w,
                     (unsigned)t->h,
                     (unsigned)t->track_id,
                     vision_geo_status_name(geo_st),
                     round_mm(geo.ground_width_mm));
        }
        else
        {
            snprintf(line_buf, sizeof(line_buf),
                     "OK vision tgt[%u] cls=%u(%s) score=%u cx=%u cy=%u w=%u h=%u tid=%u "
                     "geo=%s\r\n",
                     (unsigned)i,
                     (unsigned)t->class_id,
                     vision_class_name(t->class_id),
                     (unsigned)t->score_permille,
                     (unsigned)t->cx,
                     (unsigned)t->cy,
                     (unsigned)t->w,
                     (unsigned)t->h,
                     (unsigned)t->track_id,
                     vision_geo_status_name(geo_st));
        }
        emit(line_buf);
    }
}

static void emit_vision_base(uint32_t now_ms, bool team_is_red, vision_commands_emit_t emit)
{
    servo_status_t servo;
    vision_obs_get_snapshot(now_ms, &cmd_snap);
    servo_get_status(&servo);

    vision_geo_eval_base_nav(&cmd_snap, &servo, now_ms, team_is_red,
                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &cmd_base_nav);

    char o_sign = '+', p_sign = '+', d_sign = '+';
    long o_int = 0L, o_frac = 0L, p_int = 0L, p_frac = 0L, d_int = 0L, d_frac = 0L;
    format_deg10(cmd_base_nav.own_base_bearing_deg, &o_sign, &o_int, &o_frac);
    format_deg10(cmd_base_nav.opp_base_bearing_deg, &p_sign, &p_int, &p_frac);
    format_deg10(cmd_base_nav.divider_bearing_deg, &d_sign, &d_int, &d_frac);

    const long r_milli = (long)(cmd_base_nav.divider_rel_pos * 1000.0f + 0.5f);
    char line_buf[256];
    snprintf(line_buf, sizeof(line_buf),
             "OK vision base team=%s stage=%s settling=%u own=%u own_ang=%c%ld.%ld lr_clip=%u "
             "opp=%u opp_ang=%c%ld.%ld opp_d=%u opp_x=%ld opp_bclip=%u "
             "div=%u div_geo=%s div_x=%ld div_y=%ld div_ang=%c%ld.%ld r_v=%u r=%ld.%03ld\r\n",
             team_is_red ? "RED" : "BLUE",
             vision_geo_base_stage_name(cmd_base_nav.stage),
             cmd_base_nav.settling ? 1U : 0U,
             cmd_base_nav.own_base_seen ? 1U : 0U,
             o_sign, o_int, o_frac,
             cmd_base_nav.own_base_lr_clipped ? 1U : 0U,
             cmd_base_nav.opp_base_seen ? 1U : 0U,
             p_sign, p_int, p_frac,
             cmd_base_nav.opp_base_dist_valid ? 1U : 0U,
             round_mm(cmd_base_nav.opp_base_bottom_x_mm),
             cmd_base_nav.opp_base_bottom_clipped ? 1U : 0U,
             cmd_base_nav.divider_seen ? 1U : 0U,
             vision_geo_status_name(cmd_base_nav.divider_geo_status),
             round_mm(cmd_base_nav.divider_x_mm),
             round_mm(cmd_base_nav.divider_y_mm),
             d_sign, d_int, d_frac,
             cmd_base_nav.divider_rel_valid ? 1U : 0U,
             r_milli / 1000L,
             r_milli % 1000L);
    emit(line_buf);

    if (cmd_base_nav.stage == VISION_BASE_STAGE_DIVIDER_GUIDED)
    {
        const vision_base_side_t sup_side =
            team_is_red ? VISION_BASE_RED_SUPPLY_SIDE : VISION_BASE_BLUE_SUPPLY_SIDE;
        const vision_base_side_t cas_side =
            (sup_side == VISION_BASE_SIDE_LEFT) ? VISION_BASE_SIDE_RIGHT : VISION_BASE_SIDE_LEFT;
        float sx = 0.0f, sy = 0.0f, cx = 0.0f, cy = 0.0f;
        if (vision_geo_calc_base_slot_target(&cmd_base_nav, sup_side,
                                             VISION_BASE_SLOT_Y_SUPPLY_MM, &sx, &sy) &&
            vision_geo_calc_base_slot_target(&cmd_base_nav, cas_side,
                                             VISION_BASE_SLOT_Y_CASUALTY_MM, &cx, &cy))
        {
            snprintf(line_buf, sizeof(line_buf),
                     "OK vision base slot supply=(%ld,%ld) casualty=(%ld,%ld)\r\n",
                     round_mm(sx), round_mm(sy), round_mm(cx), round_mm(cy));
            emit(line_buf);
        }
    }
}

static void emit_vision_stat(uint32_t now_ms, vision_commands_emit_t emit)
{
    vision_stats_t stats;
    vision_uart_status_t uart;
    vision_obs_get_stats(&stats);
    vision_uart_get_status(&uart);

    char line_buf[224];
    snprintf(line_buf, sizeof(line_buf),
             "OK vision stat det=%lu empty=%lu fault=%lu hello=%lu ack=%lu "
             "drop=%lu dup=%lu stale=%lu reboot=%lu\r\n",
             (unsigned long)stats.valid_det_frames,
             (unsigned long)stats.empty_frames,
             (unsigned long)stats.device_fault_frames,
             (unsigned long)stats.hello_frames,
             (unsigned long)stats.ack_frames,
             (unsigned long)stats.dropped_frames,
             (unsigned long)stats.dup_frames,
             (unsigned long)stats.stale_frames,
             (unsigned long)stats.session_reboots);
    emit(line_buf);

    snprintf(line_buf, sizeof(line_buf),
             "OK vision err ver=%lu type=%lu len=%lu crc=%lu sem=%lu "
             "rx_bytes=%lu ovf=%lu uart_err=%lu tx=%lu tx_err=%lu rx_on=%u stack_free=%lu\r\n",
             (unsigned long)stats.version_errors,
             (unsigned long)stats.msg_type_errors,
             (unsigned long)stats.length_errors,
             (unsigned long)stats.crc_errors,
             (unsigned long)stats.semantic_errors,
             (unsigned long)uart.rx_bytes,
             (unsigned long)uart.rx_overflow_count,
             (unsigned long)uart.rx_error_count,
             (unsigned long)uart.tx_frames,
             (unsigned long)uart.tx_error_count,
             uart.receiving ? 1U : 0U,
             (unsigned long)uart.task_stack_free_bytes);
    emit(line_buf);

    if (stats.has_hello)
    {
        const int32_t hello_dt = (int32_t)(now_ms - stats.hello_rx_ms);
        const uint32_t hello_age_ms = (hello_dt < 0) ? 0U : (uint32_t)hello_dt;
        snprintf(line_buf, sizeof(line_buf),
                 "OK vision hello model=%u classes=%u max_tgt=%u calib=%u "
                 "img=%ux%u uptime_ms=%lu age_ms=%lu\r\n",
                 (unsigned)stats.last_hello.model_ver,
                 (unsigned)stats.last_hello.num_classes,
                 (unsigned)stats.last_hello.max_targets,
                 (unsigned)stats.last_hello.calib_ver,
                 (unsigned)stats.last_hello.img_w,
                 (unsigned)stats.last_hello.img_h,
                 (unsigned long)stats.last_hello.uptime_ms,
                 (unsigned long)hello_age_ms);
        emit(line_buf);
    }

    if (stats.has_ack)
    {
        const int32_t ack_dt = (int32_t)(now_ms - stats.ack_rx_ms);
        const uint32_t ack_age_ms = (ack_dt < 0) ? 0U : (uint32_t)ack_dt;
        snprintf(line_buf, sizeof(line_buf),
                 "OK vision ack seq=%u type=0x%02X res=%u age_ms=%lu\r\n",
                 (unsigned)stats.last_ack.acked_seq,
                 (unsigned)stats.last_ack.acked_type,
                 (unsigned)stats.last_ack.result_code,
                 (unsigned long)ack_age_ms);
        emit(line_buf);
    }
}

bool vision_commands_execute(char *line, uint32_t now_ms, vision_commands_emit_t emit)
{
    if (line == NULL || emit == NULL)
    {
        return false;
    }
    if (strcmp(line, "vision") != 0 && strncmp(line, "vision ", 7U) != 0)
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
        emit_vision_get(now_ms, emit);
        return true;
    }

    if (action != NULL && strcmp(action, "base") == 0 && arg2 == NULL)
    {
        bool team_is_red = (mode_ui_get_mode() == ROBOT_MODE_RED);
        if (arg1 != NULL)
        {
            if (strcmp(arg1, "red") == 0)
            {
                team_is_red = true;
            }
            else if (strcmp(arg1, "blue") == 0)
            {
                team_is_red = false;
            }
            else
            {
                emit("ERR vision base; use: vision base [red|blue]\r\n");
                return true;
            }
        }
        emit_vision_base(now_ms, team_is_red, emit);
        return true;
    }

    if (action != NULL && strcmp(action, "stream") == 0 && arg3 == NULL)
    {
        char line_buf[96];
        if (arg1 == NULL)
        {
            snprintf(line_buf, sizeof(line_buf), "OK vision stream on=%u period_ms=%lu\r\n",
                     stream_enabled ? 1U : 0U, (unsigned long)stream_period_ms);
            emit(line_buf);
            return true;
        }
        if (strcmp(arg1, "off") == 0 && arg2 == NULL)
        {
            stream_enabled = false;
            stream_has_sent = false;
            emit("OK vision stream off\r\n");
            return true;
        }
        if (strcmp(arg1, "on") == 0)
        {
            uint32_t period = VISION_STREAM_DEFAULT_PERIOD_MS;
            if (arg2 != NULL &&
                (!parse_u32(arg2, 10, VISION_STREAM_MAX_PERIOD_MS, &period) ||
                 period < VISION_STREAM_MIN_PERIOD_MS))
            {
                emit("ERR vision stream; use: vision stream on [40..2000] | off\r\n");
                return true;
            }
            stream_period_ms = period;
            stream_enabled = true;
            stream_has_sent = false;
            stream_last_ms = now_ms;
            snprintf(line_buf, sizeof(line_buf), "OK vision stream on period_ms=%lu\r\n",
                     (unsigned long)stream_period_ms);
            emit(line_buf);
            return true;
        }
        emit("ERR vision stream; use: vision stream on [40..2000] | off\r\n");
        return true;
    }

    if (action != NULL && strcmp(action, "stat") == 0 && arg1 == NULL)
    {
        emit_vision_stat(now_ms, emit);
        return true;
    }

    if (action != NULL && strcmp(action, "cfg") == 0 &&
        arg1 != NULL && arg2 != NULL && arg3 != NULL && extra == NULL)
    {
        uint32_t pose_id = 0U;
        uint32_t class_mask = 0U;
        uint32_t conf_permille = 0U;
        uint32_t hud_enable = 0U;
        if (!parse_u32(arg1, 10, VISION_POSE_CLOSEUP, &pose_id) ||
            !parse_u32(arg2, 16, VISION_ALL_CLASSES_MASK, &class_mask) ||
            !parse_u32(arg3, 10, 999U, &conf_permille) ||
            (arg4 != NULL && !parse_u32(arg4, 10, 1U, &hud_enable)))
        {
            emit("ERR vision cfg; use: vision cfg <pose 0..2> <mask_hex 0..7F> <conf 0..999> [hud 0|1]\r\n");
            return true;
        }

        vision_set_config_t cfg = {
            .pose_id = (uint8_t)pose_id,
            .class_mask = (uint8_t)class_mask,
            .conf_permille = (uint16_t)conf_permille,
            .opt_flags = 0U
        };
        if (arg4 != NULL)
        {
            cfg.opt_flags = (uint8_t)(VISION_OPT_FLAG_HUD_UPDATE |
                                      (hud_enable != 0U ? VISION_OPT_FLAG_HUD_ENABLE : 0U));
        }

        if (!vision_uart_send_config(&cfg, true))
        {
            emit("ERR vision cfg send failed\r\n");
            return true;
        }

        char line_buf[128];
        snprintf(line_buf, sizeof(line_buf),
                 "OK vision cfg sent pose=%lu mask=0x%02lX conf=%lu opt=0x%02X\r\n",
                 (unsigned long)pose_id,
                 (unsigned long)class_mask,
                 (unsigned long)conf_permille,
                 (unsigned)cfg.opt_flags);
        emit(line_buf);
        return true;
    }

    emit("ERR unknown vision command; use: vision get | vision base [red|blue] | "
         "vision stream on [ms]|off | vision stat | vision cfg <pose> <mask_hex> <conf> [hud]\r\n");
    return true;
}

bool vision_commands_stream_due(uint32_t now_ms, char *out, size_t capacity)
{
    if (!stream_enabled || out == NULL || capacity == 0U)
    {
        return false;
    }
    if (stream_has_sent && (uint32_t)(now_ms - stream_last_ms) < stream_period_ms)
    {
        return false;
    }
    stream_last_ms = now_ms;
    stream_has_sent = true;

    servo_status_t servo;
    approach_p0_status_t app;
    vision_obs_get_snapshot(now_ms, &cmd_snap);
    servo_get_status(&servo);
    approach_p0_get_status(&app);

    const char *pose = pose_short_name(servo.gimbal_pose);
    const char *app_st = approach_p0_state_name(app.state);
    const bool has_primary = vision_geo_select_primary(
        &cmd_snap, &servo, now_ms, VISION_MASK_ALL_OBJECTS,
        VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &cmd_primary);

    if (cmd_primary.geo.status == VISION_GEO_ERR_SETTLING)
    {
        snprintf(out, capacity, "VIS t=%lu %s geo=SETTL app=%s/%s\r\n",
                 (unsigned long)now_ms, pose, app_st, approach_p0_result_name(app.result));
        return true;
    }

    if (has_primary)
    {
        char a_sign = '+';
        long a_int = 0L, a_frac = 0L;
        format_deg10(cmd_primary.geo.bearing_deg, &a_sign, &a_int, &a_frac);
        const unsigned pct = (unsigned)((cmd_primary.target.score_permille + 5U) / 10U);
        const uint32_t t_cap = motion_history_estimate_capture_ms(now_ms, &cmd_snap);
        float cx = 0.0f, cy = 0.0f;
        if (motion_history_compensate_point(t_cap, now_ms, cmd_primary.geo.x_mm,
                                            cmd_primary.geo.y_mm, &cx, &cy))
        {
            snprintf(out, capacity,
                     "VIS t=%lu s=%u %s %s(%u%%) %s x=%ld y=%ld r=%ld a=%c%ld.%ld gw=%ld "
                     "cx=%ld cy=%ld app=%s rem=%ld\r\n",
                     (unsigned long)now_ms, (unsigned)cmd_snap.seq, pose,
                     vision_geo_class_short_name(cmd_primary.target.class_id), pct,
                     vision_geo_status_name(cmd_primary.geo.status),
                     round_mm(cmd_primary.geo.x_mm), round_mm(cmd_primary.geo.y_mm),
                     round_mm(cmd_primary.geo.range_mm), a_sign, a_int, a_frac,
                     round_mm(cmd_primary.geo.ground_width_mm),
                     round_mm(cx), round_mm(cy), app_st, round_mm(app.remaining_mm));
        }
        else
        {
            snprintf(out, capacity,
                     "VIS t=%lu s=%u %s %s(%u%%) %s x=%ld y=%ld r=%ld a=%c%ld.%ld gw=%ld "
                     "app=%s rem=%ld\r\n",
                     (unsigned long)now_ms, (unsigned)cmd_snap.seq, pose,
                     vision_geo_class_short_name(cmd_primary.target.class_id), pct,
                     vision_geo_status_name(cmd_primary.geo.status),
                     round_mm(cmd_primary.geo.x_mm), round_mm(cmd_primary.geo.y_mm),
                     round_mm(cmd_primary.geo.range_mm), a_sign, a_int, a_frac,
                     round_mm(cmd_primary.geo.ground_width_mm),
                     app_st, round_mm(app.remaining_mm));
        }
        return true;
    }

    if (cmd_primary.has_rejected)
    {
        const unsigned pct = (unsigned)((cmd_primary.target.score_permille + 5U) / 10U);
        snprintf(out, capacity,
                 "VIS t=%lu s=%u %s %s(%u%%) %s gw=%ld app=%s rem=%ld\r\n",
                 (unsigned long)now_ms, (unsigned)cmd_snap.seq, pose,
                 vision_geo_class_short_name(cmd_primary.target.class_id), pct,
                 vision_geo_status_name(cmd_primary.geo.status),
                 round_mm(cmd_primary.geo.ground_width_mm), app_st, round_mm(app.remaining_mm));
        return true;
    }

    const bool team_is_red = (mode_ui_get_mode() == ROBOT_MODE_RED);
    vision_geo_eval_base_nav(&cmd_snap, &servo, now_ms, team_is_red,
                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &cmd_base_nav);
    if (cmd_base_nav.own_base_seen)
    {
        char o_sign = '+';
        long o_int = 0L, o_frac = 0L;
        format_deg10(cmd_base_nav.own_base_bearing_deg, &o_sign, &o_int, &o_frac);
        if (cmd_base_nav.stage == VISION_BASE_STAGE_DIVIDER_GUIDED)
        {
            const long r_pct = round_mm(cmd_base_nav.divider_rel_pos * 100.0f);
            snprintf(out, capacity,
                     "VIS t=%lu s=%u %s DIV %s x=%ld y=%ld r=%ld.%02ld own_a=%c%ld.%ld app=%s\r\n",
                     (unsigned long)now_ms, (unsigned)cmd_snap.seq, pose,
                     vision_geo_status_name(cmd_base_nav.divider_geo_status),
                     round_mm(cmd_base_nav.divider_x_mm), round_mm(cmd_base_nav.divider_y_mm),
                     r_pct / 100L, (r_pct < 0L ? -r_pct : r_pct) % 100L,
                     o_sign, o_int, o_frac, app_st);
        }
        else
        {
            snprintf(out, capacity,
                     "VIS t=%lu s=%u %s OWN_BASE own_a=%c%ld.%ld opp=%u opp_x=%ld app=%s\r\n",
                     (unsigned long)now_ms, (unsigned)cmd_snap.seq, pose,
                     o_sign, o_int, o_frac, cmd_base_nav.opp_base_seen ? 1U : 0U,
                     round_mm(cmd_base_nav.opp_base_bottom_x_mm), app_st);
        }
        return true;
    }

    snprintf(out, capacity, "VIS t=%lu s=%u %s state=%s n=%u app=%s/%s\r\n",
             (unsigned long)now_ms, (unsigned)cmd_snap.seq, pose,
             vision_link_state_name(cmd_snap.link_state),
             (unsigned)cmd_snap.detection.target_count,
             app_st, approach_p0_result_name(app.result));
    return true;
}
