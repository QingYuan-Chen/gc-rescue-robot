#include "vision_commands.h"

#include "bsp/servo.h"
#include "bsp/vision_uart.h"
#include "perception/vision_geo.h"
#include "perception/vision_obs.h"
#include "protocol/vision_protocol.h"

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

static void emit_vision_get(uint32_t now_ms, vision_commands_emit_t emit)
{
    vision_snapshot_t snap;
    vision_obs_get_snapshot(now_ms, &snap);

    char line_buf[224];
    snprintf(line_buf, sizeof(line_buf),
             "OK vision state=%s fresh=%u trunc=%u session=%u seq=%u age_ms=%lu "
             "rx_elapsed_ms=%lu model=%u pose=%u dev_status=%u img=%ux%u count=%u\r\n",
             vision_link_state_name(snap.link_state),
             snap.fresh ? 1U : 0U,
             snap.truncated ? 1U : 0U,
             (unsigned)snap.session_id,
             (unsigned)snap.seq,
             (unsigned long)snap.obs_age_ms,
             (unsigned long)snap.rx_elapsed_ms,
             (unsigned)snap.detection.model_ver,
             (unsigned)snap.detection.pose_id,
             (unsigned)snap.detection.status,
             (unsigned)snap.detection.img_w,
             (unsigned)snap.detection.img_h,
             (unsigned)snap.detection.target_count);
    emit(line_buf);

    if (snap.link_state != VISION_LINK_OK_TARGETS)
    {
        return;
    }
    servo_status_t servo;
    servo_get_status(&servo);
    for (uint8_t i = 0U; i < snap.detection.target_count; i++)
    {
        const vision_target_t *t = &snap.detection.targets[i];
        vision_geo_point_t geo;
        const vision_geo_status_t geo_st = vision_geo_project_target(
            servo.gimbal_pose, snap.detection.img_w, snap.detection.img_h, t, &geo);
        if (vision_geo_is_valid(geo_st))
        {
            const long x_mm = (geo.x_mm >= 0.0f) ? (long)(geo.x_mm + 0.5f) : (long)(geo.x_mm - 0.5f);
            const long y_mm = (geo.y_mm >= 0.0f) ? (long)(geo.y_mm + 0.5f) : (long)(geo.y_mm - 0.5f);
            const long deg10 = (geo.bearing_deg >= 0.0f)
                                   ? (long)(geo.bearing_deg * 10.0f + 0.5f)
                                   : (long)(geo.bearing_deg * 10.0f - 0.5f);
            const char sign = (deg10 < 0L) ? '-' : '+';
            const long abs_deg10 = (deg10 < 0L) ? -deg10 : deg10;
            snprintf(line_buf, sizeof(line_buf),
                     "OK vision tgt[%u] cls=%u(%s) score=%u cx=%u cy=%u w=%u h=%u tid=%u "
                     "geo=%s x_mm=%ld y_mm=%ld ang=%c%ld.%ld\r\n",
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
                     x_mm,
                     y_mm,
                     sign,
                     abs_deg10 / 10L,
                     abs_deg10 % 10L);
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

    emit("ERR unknown vision command; use: vision get | vision stat | vision cfg <pose> <mask_hex> <conf> [hud]\r\n");
    return true;
}
