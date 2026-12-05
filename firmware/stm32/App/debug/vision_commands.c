#include "vision_commands.h"

#include "bsp/servo.h"
#include "bsp/vision_uart.h"
#include "config/vision_calib_config.h"
#include "perception/vision_geo.h"
#include "perception/vision_obs.h"
#include "protocol/vision_protocol.h"
#include "runtime/mode_ui.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
    vision_snapshot_t snap;
    servo_status_t servo;
    vision_obs_get_snapshot(now_ms, &snap);
    servo_get_status(&servo);
    const bool settling = vision_geo_is_settling(&servo, now_ms);

    char line_buf[256];
    snprintf(line_buf, sizeof(line_buf),
             "OK vision state=%s fresh=%u trunc=%u session=%u seq=%u age_ms=%lu "
             "rx_elapsed_ms=%lu model=%u pose=%u settling=%u dev_status=%u img=%ux%u count=%u\r\n",
             vision_link_state_name(snap.link_state),
             snap.fresh ? 1U : 0U,
             snap.truncated ? 1U : 0U,
             (unsigned)snap.session_id,
             (unsigned)snap.seq,
             (unsigned long)snap.obs_age_ms,
             (unsigned long)snap.rx_elapsed_ms,
             (unsigned)snap.detection.model_ver,
             (unsigned)snap.detection.pose_id,
             settling ? 1U : 0U,
             (unsigned)snap.detection.status,
             (unsigned)snap.detection.img_w,
             (unsigned)snap.detection.img_h,
             (unsigned)snap.detection.target_count);
    emit(line_buf);

    if (snap.link_state != VISION_LINK_OK_TARGETS)
    {
        return;
    }
    for (uint8_t i = 0U; i < snap.detection.target_count; i++)
    {
        const vision_target_t *t = &snap.detection.targets[i];
        vision_geo_point_t geo;
        vision_geo_status_t geo_st = VISION_GEO_ERR_SETTLING;
        if (!settling)
        {
            geo_st = vision_geo_project_target(
                servo.gimbal_pose, snap.detection.img_w, snap.detection.img_h, t, &geo);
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
    vision_snapshot_t snap;
    servo_status_t servo;
    vision_obs_get_snapshot(now_ms, &snap);
    servo_get_status(&servo);

    vision_base_nav_t nav;
    vision_geo_eval_base_nav(&snap, &servo, now_ms, team_is_red,
                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &nav);

    char o_sign = '+', p_sign = '+', d_sign = '+';
    long o_int = 0L, o_frac = 0L, p_int = 0L, p_frac = 0L, d_int = 0L, d_frac = 0L;
    format_deg10(nav.own_base_bearing_deg, &o_sign, &o_int, &o_frac);
    format_deg10(nav.opp_base_bearing_deg, &p_sign, &p_int, &p_frac);
    format_deg10(nav.divider_bearing_deg, &d_sign, &d_int, &d_frac);

    const long r_milli = (long)(nav.divider_rel_pos * 1000.0f + 0.5f);
    char line_buf[256];
    snprintf(line_buf, sizeof(line_buf),
             "OK vision base team=%s stage=%s settling=%u own=%u own_ang=%c%ld.%ld lr_clip=%u "
             "opp=%u opp_ang=%c%ld.%ld opp_d=%u opp_x=%ld opp_bclip=%u "
             "div=%u div_geo=%s div_x=%ld div_y=%ld div_ang=%c%ld.%ld r_v=%u r=%ld.%03ld\r\n",
             team_is_red ? "RED" : "BLUE",
             vision_geo_base_stage_name(nav.stage),
             nav.settling ? 1U : 0U,
             nav.own_base_seen ? 1U : 0U,
             o_sign, o_int, o_frac,
             nav.own_base_lr_clipped ? 1U : 0U,
             nav.opp_base_seen ? 1U : 0U,
             p_sign, p_int, p_frac,
             nav.opp_base_dist_valid ? 1U : 0U,
             round_mm(nav.opp_base_bottom_x_mm),
             nav.opp_base_bottom_clipped ? 1U : 0U,
             nav.divider_seen ? 1U : 0U,
             vision_geo_status_name(nav.divider_geo_status),
             round_mm(nav.divider_x_mm),
             round_mm(nav.divider_y_mm),
             d_sign, d_int, d_frac,
             nav.divider_rel_valid ? 1U : 0U,
             r_milli / 1000L,
             r_milli % 1000L);
    emit(line_buf);

    if (nav.stage == VISION_BASE_STAGE_DIVIDER_GUIDED)
    {
        const vision_base_side_t sup_side =
            team_is_red ? VISION_BASE_RED_SUPPLY_SIDE : VISION_BASE_BLUE_SUPPLY_SIDE;
        const vision_base_side_t cas_side =
            (sup_side == VISION_BASE_SIDE_LEFT) ? VISION_BASE_SIDE_RIGHT : VISION_BASE_SIDE_LEFT;
        float sx = 0.0f, sy = 0.0f, cx = 0.0f, cy = 0.0f;
        if (vision_geo_calc_base_slot_target(&nav, sup_side, VISION_BASE_SLOT_Y_SUPPLY_MM, &sx, &sy) &&
            vision_geo_calc_base_slot_target(&nav, cas_side, VISION_BASE_SLOT_Y_CASUALTY_MM, &cx, &cy))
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
                 (unsigned long)(now_ms - stats.hello_rx_ms));
        emit(line_buf);
    }

    if (stats.has_ack)
    {
        snprintf(line_buf, sizeof(line_buf),
                 "OK vision ack seq=%u type=0x%02X res=%u age_ms=%lu\r\n",
                 (unsigned)stats.last_ack.acked_seq,
                 (unsigned)stats.last_ack.acked_type,
                 (unsigned)stats.last_ack.result_code,
                 (unsigned long)(now_ms - stats.ack_rx_ms));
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

    emit("ERR unknown vision command; use: vision get | vision base [red|blue] | vision stat | vision cfg <pose> <mask_hex> <conf> [hud]\r\n");
    return true;
}
