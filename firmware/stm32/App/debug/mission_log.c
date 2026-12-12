#include "mission_log.h"

#include "debug/cli_parse.h"
#include "runtime/motion_history.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdio.h>
#include <string.h>

_Static_assert(sizeof(mission_log_entry_t) == 32U, "mission_log_entry_t must be 32 bytes");

#define LOG_RAD_TO_DEG 57.2957795f

/* 各模块 flags 位定义 */
#define LOG_UI_FLAG_EVENT (1U << 0)
#define LOG_UI_FLAG_RED (1U << 1)
#define LOG_UI_FLAG_IMU (1U << 2)
#define LOG_UI_FLAG_VIS (1U << 3)

#define LOG_MATCH_FLAG_RED (1U << 0)
#define LOG_MATCH_FLAG_UNLOCKED (1U << 1)
#define LOG_MATCH_SCAN_SHIFT 2U

#define LOG_OPEN_FLAG_RED (1U << 0)
#define LOG_OPEN_FLAG_SKIP (1U << 1)
#define LOG_OPEN_FLAG_EARLY (1U << 2)
#define LOG_OPEN_FLAG_UNLOCKED (1U << 3)
#define LOG_OPEN_FLAG_ANC_LOCK (1U << 4)
#define LOG_OPEN_FLAG_ANC_OK (1U << 5)

#define LOG_APP_FLAG_MID_HOP (1U << 0)
#define LOG_APP_FLAG_WIDE_REJ (1U << 1)

#define LOG_CAP_FLAG_FIRST (1U << 0)
#define LOG_CAP_FLAG_BACKED_OUT (1U << 3)
#define LOG_CAP_STAGE_SHIFT 4U

#define LOG_DEL_FLAG_FIRST (1U << 0)
#define LOG_DEL_FLAG_UNLOCKED (1U << 1)
#define LOG_DEL_FLAG_ANC_OK (1U << 2)
#define LOG_DEL_FLAG_PUSH_PHASE (1U << 3)

typedef struct
{
    bool initialized;
    uint8_t prev_state[MISSION_LOG_MOD_COUNT];
    uint8_t prev_result[MISSION_LOG_MOD_COUNT];
    uint32_t enter_ms[MISSION_LOG_MOD_COUNT];
} log_observer_t;

/* 静态分配于 .bss（8 KB 环形缓冲），避免占用高实时控制任务或调试任务栈。 */
static mission_log_entry_t log_ring[MISSION_LOG_CAPACITY];
static uint32_t log_total_written;
static uint32_t log_stream_next_seq = 1U;
static uint32_t log_stream_dropped;
static bool log_stream_enabled;
static uint8_t log_filter_mask = MISSION_LOG_MASK_ALL;
static log_observer_t log_obs;
static mission_log_snapshot_t poll_snap;

static int16_t clamp_i16(float value)
{
    const long v = cli_round_l(value);
    if (v > 32767L)
    {
        return 32767;
    }
    if (v < -32768L)
    {
        return -32768;
    }
    return (int16_t)v;
}

static uint8_t clamp_u4(uint8_t value)
{
    return (value > 15U) ? 15U : value;
}

static uint16_t clamp_u5(uint8_t value)
{
    return (value > 31U) ? 31U : (uint16_t)value;
}

static void push_entry(mission_log_entry_t *entry)
{
    taskENTER_CRITICAL();
    const uint32_t seq = ++log_total_written;
    entry->seq = seq;
    log_ring[(seq - 1U) % MISSION_LOG_CAPACITY] = *entry;
    taskEXIT_CRITICAL();
}

static uint32_t oldest_valid_seq_locked(void)
{
    if (log_total_written == 0U)
    {
        return 1U;
    }
    return (log_total_written > MISSION_LOG_CAPACITY)
               ? (log_total_written - MISSION_LOG_CAPACITY + 1U)
               : 1U;
}

static bool deliver_is_push_phase(mission_deliver_state_t st)
{
    return st == DELIVER_PUSHING || st == DELIVER_PUSH_WAIT_STOP ||
           st == DELIVER_RELEASE_OPEN || st == DELIVER_REVERSE_BACK ||
           st == DELIVER_VERIFY_DROP || st == DELIVER_REPUSH_CLOSE ||
           st == DELIVER_TURN_AWAY;
}

static const char *scan_end_name(uint8_t reason)
{
    switch (reason)
    {
    case 1U:
        return "360";
    case 2U:
        return "TMO";
    default:
        return "NONE";
    }
}

static const char *cap_reject_stage_name(uint8_t stage)
{
    switch ((capture_p1_reject_stage_t)stage)
    {
    case CAPTURE_P1_REJECT_PRE_SCAN:
        return "PRE";
    case CAPTURE_P1_REJECT_FINAL_DRIVE:
        return "DRV";
    case CAPTURE_P1_REJECT_POST_VERIFY:
        return "POST";
    default:
        return "NONE";
    }
}

static const char *ui_event_name(mode_ui_event_t evt)
{
    switch (evt)
    {
    case MODE_UI_EVT_LAUNCH:
        return "LAUNCH";
    case MODE_UI_EVT_ESTOP:
        return "ESTOP";
    case MODE_UI_EVT_GIMBAL_TOGGLE:
        return "GIMBAL";
    default:
        return "NONE";
    }
}

static bool parse_mod_filter(const char *text, uint8_t *out_mask)
{
    if (text == NULL || out_mask == NULL)
    {
        return false;
    }
    if (strcmp(text, "all") == 0)
    {
        *out_mask = MISSION_LOG_MASK_ALL;
        return true;
    }
    if (strcmp(text, "ui") == 0)
    {
        *out_mask = MISSION_LOG_BIT(MISSION_LOG_MOD_UI);
        return true;
    }
    if (strcmp(text, "match") == 0)
    {
        *out_mask = MISSION_LOG_BIT(MISSION_LOG_MOD_MATCH);
        return true;
    }
    if (strcmp(text, "open") == 0 || strcmp(text, "opening") == 0)
    {
        *out_mask = MISSION_LOG_BIT(MISSION_LOG_MOD_OPENING);
        return true;
    }
    if (strcmp(text, "app") == 0 || strcmp(text, "approach") == 0)
    {
        *out_mask = MISSION_LOG_BIT(MISSION_LOG_MOD_APPROACH);
        return true;
    }
    if (strcmp(text, "cap") == 0 || strcmp(text, "capture") == 0)
    {
        *out_mask = MISSION_LOG_BIT(MISSION_LOG_MOD_CAPTURE);
        return true;
    }
    if (strcmp(text, "del") == 0 || strcmp(text, "deliver") == 0)
    {
        *out_mask = MISSION_LOG_BIT(MISSION_LOG_MOD_DELIVER);
        return true;
    }
    return false;
}

static void record_ui_transition(uint32_t now_ms, uint32_t dwell_ms, uint8_t old_st,
                                 const mission_log_snapshot_t *s)
{
    mission_log_entry_t e;
    memset(&e, 0, sizeof(e));
    e.ts_ms = now_ms;
    e.dwell_ms = dwell_ms;
    e.mod = MISSION_LOG_MOD_UI;
    e.old_state = old_st;
    e.new_state = (uint8_t)s->ui.ui_state;
    e.flags = (uint8_t)((s->ui.mode == ROBOT_MODE_RED ? LOG_UI_FLAG_RED : 0U) |
                        (s->imu_valid ? LOG_UI_FLAG_IMU : 0U) |
                        (s->vision_ok ? LOG_UI_FLAG_VIS : 0U));
    e.u8[0] = (uint8_t)s->ui.corner;
    e.v[0] = clamp_i16(s->yaw_deg);
    push_entry(&e);
}

static void record_match_transition(uint32_t now_ms, uint32_t dwell_ms, uint8_t old_st,
                                    const mission_log_snapshot_t *s)
{
    mission_log_entry_t e;
    memset(&e, 0, sizeof(e));
    e.ts_ms = now_ms;
    e.dwell_ms = dwell_ms;
    e.mod = MISSION_LOG_MOD_MATCH;
    e.old_state = old_st;
    e.new_state = (uint8_t)s->match.state;
    e.result = (uint8_t)s->match.result;
    const uint8_t scan_bits = (uint8_t)(((unsigned)s->match.last_scan_end_reason & 0x03U)
                                        << LOG_MATCH_SCAN_SHIFT);
    e.flags = (uint8_t)((s->match.team_is_red ? LOG_MATCH_FLAG_RED : 0U) |
                        (s->match.unlocked ? LOG_MATCH_FLAG_UNLOCKED : 0U) |
                        scan_bits);
    e.u8[0] = (uint8_t)s->match.last_pick_kind;
    e.u8[1] = s->match.reposition_count;
    e.u8[2] = s->match.unstick_count;
    const uint32_t rem_s = (s->match.remaining_ms + 999U) / 1000U;
    e.v[0] = (rem_s > 32767U) ? 32767 : (int16_t)rem_s;
    e.v[1] = (int16_t)s->match.trips_done;
    e.v[2] = (s->match.est_score > 32767U) ? 32767 : (int16_t)s->match.est_score;
    e.v[3] = clamp_i16(s->yaw_deg);
    const uint16_t packed_spots =
        (uint16_t)(((uint16_t)(s->match.active_conflict_clusters & 0x0FU) << 8) |
                   (uint16_t)(s->match.active_fail_spots & 0xFFU));
    e.v[4] = (int16_t)packed_spots;
    const uint16_t packed_gko =
        (uint16_t)((clamp_u5(s->match.green_delivered) << 10) |
                   (clamp_u5(s->match.black_delivered) << 5) |
                   clamp_u5(s->match.orange_delivered));
    e.v[5] = (int16_t)packed_gko;
    push_entry(&e);
}

static void record_opening_transition(uint32_t now_ms, uint32_t dwell_ms, uint8_t old_st,
                                      const mission_log_snapshot_t *s)
{
    mission_log_entry_t e;
    memset(&e, 0, sizeof(e));
    e.ts_ms = now_ms;
    e.dwell_ms = dwell_ms;
    e.mod = MISSION_LOG_MOD_OPENING;
    e.old_state = old_st;
    e.new_state = (uint8_t)s->opening.state;
    e.result = (uint8_t)s->opening.result;
    e.flags = (uint8_t)((s->opening.team_is_red ? LOG_OPEN_FLAG_RED : 0U) |
                        (s->opening.skip_bumps ? LOG_OPEN_FLAG_SKIP : 0U) |
                        (s->opening.obs_early_stopped ? LOG_OPEN_FLAG_EARLY : 0U) |
                        (s->opening.unlocked ? LOG_OPEN_FLAG_UNLOCKED : 0U) |
                        (s->opening.anchor_locked_at_launch ? LOG_OPEN_FLAG_ANC_LOCK : 0U) |
                        (s->anchor_valid ? LOG_OPEN_FLAG_ANC_OK : 0U));
    e.u8[0] = (uint8_t)s->opening.corner;
    e.u8[1] = s->opening.retries;
    e.v[0] = clamp_i16(s->opening.obs_stop_dist_mm);
    e.v[1] = clamp_i16(s->opening.obs_trigger_x_mm);
    e.v[2] = clamp_i16(s->anchor_deg);
    e.v[3] = clamp_i16(s->yaw_deg);
    push_entry(&e);
}

static void record_approach_transition(uint32_t now_ms, uint32_t dwell_ms, uint8_t old_st,
                                       const mission_log_snapshot_t *s)
{
    mission_log_entry_t e;
    memset(&e, 0, sizeof(e));
    e.ts_ms = now_ms;
    e.dwell_ms = dwell_ms;
    e.mod = MISSION_LOG_MOD_APPROACH;
    e.old_state = old_st;
    e.new_state = (uint8_t)s->approach.state;
    e.result = (uint8_t)s->approach.result;
    e.flags = (uint8_t)((s->approach.mid_hop_used ? LOG_APP_FLAG_MID_HOP : 0U) |
                        (s->approach.wide_orange_rejected ? LOG_APP_FLAG_WIDE_REJ : 0U));
    e.u8[0] = s->approach.class_mask;
    e.u8[1] = s->approach.locked_class_id;
    e.u8[2] = (uint8_t)((clamp_u4(s->approach.miss_frames) << 4) |
                        clamp_u4(s->approach.jump_frames));
    e.v[0] = clamp_i16(s->approach.locked_x_mm);
    e.v[1] = clamp_i16(s->approach.locked_y_mm);
    e.v[2] = clamp_i16(s->approach.planned_turn_deg * 10.0f);
    e.v[3] = clamp_i16(s->approach.planned_drive_mm);
    e.v[4] = clamp_i16(s->approach.remaining_mm);
    e.v[5] = clamp_i16(s->approach.cruise_v_mm_s);
    push_entry(&e);
}

static void record_capture_transition(uint32_t now_ms, uint32_t dwell_ms, uint8_t old_st,
                                      const mission_log_snapshot_t *s)
{
    mission_log_entry_t e;
    memset(&e, 0, sizeof(e));
    e.ts_ms = now_ms;
    e.dwell_ms = dwell_ms;
    e.mod = MISSION_LOG_MOD_CAPTURE;
    e.old_state = old_st;
    e.new_state = (uint8_t)s->capture.state;
    e.result = (uint8_t)s->capture.result;
    const uint8_t load_bits = (uint8_t)(((unsigned)s->capture.load.type & 0x03U) << 1);
    const uint8_t stage_bits =
        (uint8_t)(((unsigned)s->capture.reject_stage & 0x03U) << LOG_CAP_STAGE_SHIFT);
    e.flags = (uint8_t)((s->capture.first_trip ? LOG_CAP_FLAG_FIRST : 0U) | load_bits |
                        (s->capture.reject_backed_out ? LOG_CAP_FLAG_BACKED_OUT : 0U) |
                        stage_bits);
    e.u8[0] = s->capture.class_mask;
    e.u8[1] = s->capture.locked_class_id;
    e.u8[2] = s->capture.align_retries;
    e.v[0] = clamp_i16(s->capture.locked_x_mm);
    e.v[1] = clamp_i16(s->capture.locked_y_mm);
    e.v[2] = clamp_i16(s->capture.planned_drive_mm);
    e.v[3] = clamp_i16(s->capture.remaining_mm);
    const uint16_t packed_load =
        (uint16_t)((clamp_u4(s->capture.load.green_count) << 12) |
                   (clamp_u4(s->capture.load.black_count) << 8) |
                   (clamp_u4(s->capture.load.orange_count) << 4) |
                   clamp_u4(s->capture.load.blue_count));
    e.v[4] = (int16_t)packed_load;
    e.v[5] = clamp_i16(s->yaw_deg);
    push_entry(&e);
}

static void record_deliver_transition(uint32_t now_ms, uint32_t dwell_ms, uint8_t old_st,
                                      const mission_log_snapshot_t *s)
{
    mission_log_entry_t e;
    memset(&e, 0, sizeof(e));
    e.ts_ms = now_ms;
    e.dwell_ms = dwell_ms;
    e.mod = MISSION_LOG_MOD_DELIVER;
    e.old_state = old_st;
    e.new_state = (uint8_t)s->deliver.state;
    e.result = (uint8_t)s->deliver.result;
    const bool push_phase =
        (s->deliver.state == DELIVER_IDLE) ||
        deliver_is_push_phase(s->deliver.state) ||
        deliver_is_push_phase((mission_deliver_state_t)old_st);
    const uint8_t prof_bits = (uint8_t)(((unsigned)s->deliver.profile & 0x03U) << 4);
    e.flags = (uint8_t)((s->deliver.first_trip ? LOG_DEL_FLAG_FIRST : 0U) |
                        (s->deliver.first_trip_unlocked ? LOG_DEL_FLAG_UNLOCKED : 0U) |
                        (s->anchor_valid ? LOG_DEL_FLAG_ANC_OK : 0U) |
                        (push_phase ? LOG_DEL_FLAG_PUSH_PHASE : 0U) |
                        prof_bits);
    e.u8[0] = (uint8_t)((clamp_u4(s->deliver.shift_retries) << 4) |
                        clamp_u4(s->deliver.skew_retries));
    e.u8[1] = s->deliver.repush_count;
    e.u8[2] = (uint8_t)((clamp_u4(s->deliver.verify_in_slot_hits) << 4) |
                        clamp_u4(s->deliver.verify_residual_hits));
    if (push_phase)
    {
        e.v[0] = clamp_i16(s->deliver.planned_trigger_mm);
        e.v[1] = clamp_i16(s->deliver.push_metrics.trigger_actual_mm);
        e.v[2] = clamp_i16(s->deliver.push_metrics.slide_mm);
        e.v[3] = clamp_i16(s->deliver.push_metrics.total_mm);
        e.v[4] = clamp_i16(s->deliver.divider_x_mm);
        e.v[5] = clamp_i16(s->deliver.lateral_err_mm);
    }
    else
    {
        e.v[0] = clamp_i16(s->deliver.divider_x_mm);
        e.v[1] = clamp_i16(s->deliver.divider_y_mm);
        e.v[2] = clamp_i16(s->deliver.lateral_err_mm);
        e.v[3] = clamp_i16(s->deliver.divider_rel_pos * 100.0f);
        e.v[4] = clamp_i16(s->yaw_deg);
        e.v[5] = clamp_i16(s->anchor_deg);
    }
    push_entry(&e);
}

void mission_log_init(void)
{
    taskENTER_CRITICAL();
    memset(log_ring, 0, sizeof(log_ring));
    memset(&log_obs, 0, sizeof(log_obs));
    log_total_written = 0U;
    log_stream_next_seq = 1U;
    log_stream_dropped = 0U;
    log_stream_enabled = false;
    log_filter_mask = MISSION_LOG_MASK_ALL;
    taskEXIT_CRITICAL();
}

void mission_log_record_ui_event(uint32_t now_ms, mode_ui_event_t evt, bool imu_valid,
                                 bool vision_ok, float yaw_deg)
{
    if (evt == MODE_UI_EVT_NONE)
    {
        return;
    }
    mode_ui_status_t ui;
    mode_ui_get_status(&ui);
    mission_log_entry_t e;
    memset(&e, 0, sizeof(e));
    e.ts_ms = now_ms;
    e.dwell_ms = log_obs.initialized ? (now_ms - log_obs.enter_ms[MISSION_LOG_MOD_UI]) : 0U;
    e.mod = MISSION_LOG_MOD_UI;
    e.old_state = (uint8_t)ui.ui_state;
    e.new_state = (uint8_t)evt;
    e.flags = (uint8_t)(LOG_UI_FLAG_EVENT |
                        (ui.mode == ROBOT_MODE_RED ? LOG_UI_FLAG_RED : 0U) |
                        (imu_valid ? LOG_UI_FLAG_IMU : 0U) |
                        (vision_ok ? LOG_UI_FLAG_VIS : 0U));
    e.u8[0] = (uint8_t)ui.corner;
    e.v[0] = clamp_i16(yaw_deg);
    push_entry(&e);
}

void mission_log_poll_snapshot(uint32_t now_ms, const mission_log_snapshot_t *snap)
{
    if (snap == NULL)
    {
        return;
    }

    const uint8_t cur_st[MISSION_LOG_MOD_COUNT] = {
        (uint8_t)snap->ui.ui_state,
        (uint8_t)snap->match.state,
        (uint8_t)snap->opening.state,
        (uint8_t)snap->approach.state,
        (uint8_t)snap->capture.state,
        (uint8_t)snap->deliver.state
    };
    const uint8_t cur_res[MISSION_LOG_MOD_COUNT] = {
        0U,
        (uint8_t)snap->match.result,
        (uint8_t)snap->opening.result,
        (uint8_t)snap->approach.result,
        (uint8_t)snap->capture.result,
        (uint8_t)snap->deliver.result
    };

    if (!log_obs.initialized)
    {
        for (unsigned m = 0U; m < MISSION_LOG_MOD_COUNT; m++)
        {
            log_obs.prev_state[m] = cur_st[m];
            log_obs.prev_result[m] = cur_res[m];
            log_obs.enter_ms[m] = now_ms;
        }
        log_obs.initialized = true;
        return;
    }

    for (unsigned m = 0U; m < MISSION_LOG_MOD_COUNT; m++)
    {
        const bool state_changed = (cur_st[m] != log_obs.prev_state[m]);
        const bool idle_res_changed =
            (m != MISSION_LOG_MOD_UI) && (cur_st[m] == 0U) &&
            (cur_res[m] != log_obs.prev_result[m]) && (cur_res[m] != 0U);
        if (!state_changed && !idle_res_changed)
        {
            continue;
        }
        const uint8_t old_st = log_obs.prev_state[m];
        const uint32_t dwell_ms = now_ms - log_obs.enter_ms[m];
        log_obs.prev_state[m] = cur_st[m];
        log_obs.prev_result[m] = cur_res[m];
        log_obs.enter_ms[m] = now_ms;

        switch ((mission_log_mod_t)m)
        {
        case MISSION_LOG_MOD_UI:
            record_ui_transition(now_ms, dwell_ms, old_st, snap);
            break;
        case MISSION_LOG_MOD_MATCH:
            record_match_transition(now_ms, dwell_ms, old_st, snap);
            break;
        case MISSION_LOG_MOD_OPENING:
            record_opening_transition(now_ms, dwell_ms, old_st, snap);
            break;
        case MISSION_LOG_MOD_APPROACH:
            record_approach_transition(now_ms, dwell_ms, old_st, snap);
            break;
        case MISSION_LOG_MOD_CAPTURE:
            record_capture_transition(now_ms, dwell_ms, old_st, snap);
            break;
        case MISSION_LOG_MOD_DELIVER:
            record_deliver_transition(now_ms, dwell_ms, old_st, snap);
            break;
        default:
            break;
        }
    }
}

void mission_log_poll(uint32_t now_ms, bool imu_valid, bool vision_ok, float yaw_deg)
{
    mode_ui_get_status(&poll_snap.ui);
    mission_match_get_status(&poll_snap.match);
    mission_opening_get_status(&poll_snap.opening);
    approach_p0_get_status(&poll_snap.approach);
    capture_p1_get_status(&poll_snap.capture);
    mission_deliver_get_status(&poll_snap.deliver);
    float anc_rad = 0.0f;
    poll_snap.anchor_valid = motion_history_get_base_yaw_anchor(&anc_rad, NULL, NULL);
    poll_snap.anchor_deg = anc_rad * LOG_RAD_TO_DEG;
    poll_snap.imu_valid = imu_valid;
    poll_snap.vision_ok = vision_ok;
    poll_snap.yaw_deg = yaw_deg;
    mission_log_poll_snapshot(now_ms, &poll_snap);
}

void mission_log_format_entry(const mission_log_entry_t *e, char *out, size_t capacity)
{
    if (e == NULL || out == NULL || capacity == 0U)
    {
        return;
    }

    switch ((mission_log_mod_t)e->mod)
    {
    case MISSION_LOG_MOD_UI:
        if ((e->flags & LOG_UI_FLAG_EVENT) != 0U)
        {
            snprintf(out, capacity,
                     "LOG #%04lu t=%lu +%lums UI EVT=%s st=%s team=%s corner=%s yaw=%+dd\r\n",
                     (unsigned long)e->seq, (unsigned long)e->ts_ms, (unsigned long)e->dwell_ms,
                     ui_event_name((mode_ui_event_t)e->new_state),
                     mode_ui_state_name((robot_ui_state_t)e->old_state),
                     (e->flags & LOG_UI_FLAG_RED) != 0U ? "RED" : "BLU",
                     mode_ui_corner_name((robot_start_corner_t)e->u8[0]), (int)e->v[0]);
        }
        else
        {
            snprintf(out, capacity,
                     "LOG #%04lu t=%lu +%lums UI %s->%s team=%s corner=%s imu=%u vis=%u yaw=%+dd\r\n",
                     (unsigned long)e->seq, (unsigned long)e->ts_ms, (unsigned long)e->dwell_ms,
                     mode_ui_state_name((robot_ui_state_t)e->old_state),
                     mode_ui_state_name((robot_ui_state_t)e->new_state),
                     (e->flags & LOG_UI_FLAG_RED) != 0U ? "RED" : "BLU",
                     mode_ui_corner_name((robot_start_corner_t)e->u8[0]),
                     (e->flags & LOG_UI_FLAG_IMU) != 0U ? 1U : 0U,
                     (e->flags & LOG_UI_FLAG_VIS) != 0U ? 1U : 0U, (int)e->v[0]);
        }
        break;

    case MISSION_LOG_MOD_MATCH:
        if ((mission_match_state_t)e->new_state == MATCH_IDLE)
        {
            const uint16_t gko = (uint16_t)e->v[5];
            snprintf(out, capacity,
                     "LOG #%04lu t=%lu +%lums MATCH %s->IDLE res=%s rem=%ds trips=%d score=%d "
                     "g=%u k=%u o=%u\r\n",
                     (unsigned long)e->seq, (unsigned long)e->ts_ms, (unsigned long)e->dwell_ms,
                     mission_match_state_name((mission_match_state_t)e->old_state),
                     mission_match_result_name((mission_match_result_t)e->result),
                     (int)e->v[0], (int)e->v[1], (int)e->v[2],
                     (unsigned)((gko >> 10) & 0x1FU), (unsigned)((gko >> 5) & 0x1FU),
                     (unsigned)(gko & 0x1FU));
        }
        else
        {
            const uint16_t pspots = (uint16_t)e->v[4];
            const unsigned fsp = (unsigned)(pspots & 0xFFU);
            const unsigned ccl = (unsigned)((pspots >> 8) & 0x0FU);
            const uint8_t scan_r = (uint8_t)((e->flags >> LOG_MATCH_SCAN_SHIFT) & 0x03U);
            snprintf(out, capacity,
                     "LOG #%04lu t=%lu +%lums MATCH %s->%s rem=%ds unl=%u trips=%d score=%d "
                     "pick=%s repos=%u unst=%u fsp=%u ccl=%u scan=%s yaw=%+dd\r\n",
                     (unsigned long)e->seq, (unsigned long)e->ts_ms, (unsigned long)e->dwell_ms,
                     mission_match_state_name((mission_match_state_t)e->old_state),
                     mission_match_state_name((mission_match_state_t)e->new_state),
                     (int)e->v[0], (e->flags & LOG_MATCH_FLAG_UNLOCKED) != 0U ? 1U : 0U,
                     (int)e->v[1], (int)e->v[2],
                     mission_pick_kind_name((mission_pick_kind_t)e->u8[0]),
                     (unsigned)e->u8[1], (unsigned)e->u8[2], fsp, ccl,
                     scan_end_name(scan_r), (int)e->v[3]);
        }
        break;

    case MISSION_LOG_MOD_OPENING:
        if ((mission_opening_state_t)e->new_state == OPENING_IDLE)
        {
            snprintf(out, capacity,
                     "LOG #%04lu t=%lu +%lums OPEN %s->IDLE res=%s unl=%u ret=%u dist=%d "
                     "early=%u\r\n",
                     (unsigned long)e->seq, (unsigned long)e->ts_ms, (unsigned long)e->dwell_ms,
                     mission_opening_state_name((mission_opening_state_t)e->old_state),
                     mission_opening_result_name((mission_opening_result_t)e->result),
                     (e->flags & LOG_OPEN_FLAG_UNLOCKED) != 0U ? 1U : 0U,
                     (unsigned)e->u8[1], (int)e->v[0],
                     (e->flags & LOG_OPEN_FLAG_EARLY) != 0U ? 1U : 0U);
        }
        else
        {
            snprintf(out, capacity,
                     "LOG #%04lu t=%lu +%lums OPEN %s->%s corner=%s dist=%d early=%u trig=%d "
                     "ret=%u anc=%u:%+dd yaw=%+dd\r\n",
                     (unsigned long)e->seq, (unsigned long)e->ts_ms, (unsigned long)e->dwell_ms,
                     mission_opening_state_name((mission_opening_state_t)e->old_state),
                     mission_opening_state_name((mission_opening_state_t)e->new_state),
                     mode_ui_corner_name((robot_start_corner_t)e->u8[0]),
                     (int)e->v[0], (e->flags & LOG_OPEN_FLAG_EARLY) != 0U ? 1U : 0U,
                     (int)e->v[1], (unsigned)e->u8[1],
                     (e->flags & LOG_OPEN_FLAG_ANC_OK) != 0U ? 1U : 0U,
                     (int)e->v[2], (int)e->v[3]);
        }
        break;

    case MISSION_LOG_MOD_APPROACH:
    {
        const int t10 = (int)e->v[2];
        const char t_sign = (t10 < 0) ? '-' : '+';
        const int abs_t10 = (t10 < 0) ? -t10 : t10;
        const unsigned miss = (unsigned)((e->u8[2] >> 4) & 0x0FU);
        const unsigned jump = (unsigned)(e->u8[2] & 0x0FU);
        if ((approach_p0_state_t)e->new_state == APPROACH_P0_IDLE)
        {
            snprintf(out, capacity,
                     "LOG #%04lu t=%lu +%lums APP %s->IDLE res=%s cls=%u x=%d y=%d rem=%d "
                     "miss=%u jump=%u hop=%u\r\n",
                     (unsigned long)e->seq, (unsigned long)e->ts_ms, (unsigned long)e->dwell_ms,
                     approach_p0_state_name((approach_p0_state_t)e->old_state),
                     approach_p0_result_name((approach_p0_result_t)e->result),
                     (unsigned)e->u8[1], (int)e->v[0], (int)e->v[1], (int)e->v[4], miss, jump,
                     (e->flags & LOG_APP_FLAG_MID_HOP) != 0U ? 1U : 0U);
        }
        else
        {
            snprintf(out, capacity,
                     "LOG #%04lu t=%lu +%lums APP %s->%s mask=0x%02X cls=%u x=%d y=%d "
                     "turn=%c%d.%dd drv=%d rem=%d v=%d\r\n",
                     (unsigned long)e->seq, (unsigned long)e->ts_ms, (unsigned long)e->dwell_ms,
                     approach_p0_state_name((approach_p0_state_t)e->old_state),
                     approach_p0_state_name((approach_p0_state_t)e->new_state),
                     (unsigned)e->u8[0], (unsigned)e->u8[1], (int)e->v[0], (int)e->v[1],
                     t_sign, abs_t10 / 10, abs_t10 % 10,
                     (int)e->v[3], (int)e->v[4], (int)e->v[5]);
        }
        break;
    }

    case MISSION_LOG_MOD_CAPTURE:
    {
        const capture_p1_load_type_t ltype =
            (capture_p1_load_type_t)((e->flags >> 1) & 0x03U);
        const uint16_t pload = (uint16_t)e->v[4];
        const unsigned gc = (unsigned)((pload >> 12) & 0x0FU);
        const unsigned kc = (unsigned)((pload >> 8) & 0x0FU);
        const unsigned oc = (unsigned)((pload >> 4) & 0x0FU);
        const unsigned bc = (unsigned)(pload & 0x0FU);
        if ((capture_p1_state_t)e->new_state == CAPTURE_P1_IDLE)
        {
            const uint8_t stg = (uint8_t)((e->flags >> LOG_CAP_STAGE_SHIFT) & 0x03U);
            snprintf(out, capacity,
                     "LOG #%04lu t=%lu +%lums CAP %s->IDLE res=%s load=%s(g%u,k%u,o%u,b%u) "
                     "x=%d y=%d aln=%u stg=%s bk=%u\r\n",
                     (unsigned long)e->seq, (unsigned long)e->ts_ms, (unsigned long)e->dwell_ms,
                     capture_p1_state_name((capture_p1_state_t)e->old_state),
                     capture_p1_result_name((capture_p1_result_t)e->result),
                     capture_p1_load_name(ltype), gc, kc, oc, bc,
                     (int)e->v[0], (int)e->v[1], (unsigned)e->u8[2],
                     cap_reject_stage_name(stg),
                     (e->flags & LOG_CAP_FLAG_BACKED_OUT) != 0U ? 1U : 0U);
        }
        else
        {
            snprintf(out, capacity,
                     "LOG #%04lu t=%lu +%lums CAP %s->%s cls=%u first=%u x=%d y=%d drv=%d "
                     "rem=%d aln=%u load=%s(g%u,k%u,o%u,b%u)\r\n",
                     (unsigned long)e->seq, (unsigned long)e->ts_ms, (unsigned long)e->dwell_ms,
                     capture_p1_state_name((capture_p1_state_t)e->old_state),
                     capture_p1_state_name((capture_p1_state_t)e->new_state),
                     (unsigned)e->u8[1], (e->flags & LOG_CAP_FLAG_FIRST) != 0U ? 1U : 0U,
                     (int)e->v[0], (int)e->v[1], (int)e->v[2], (int)e->v[3],
                     (unsigned)e->u8[2], capture_p1_load_name(ltype), gc, kc, oc, bc);
        }
        break;
    }

    case MISSION_LOG_MOD_DELIVER:
    {
        const mission_deliver_profile_t prof =
            (mission_deliver_profile_t)((e->flags >> 4) & 0x03U);
        const unsigned shift = (unsigned)((e->u8[0] >> 4) & 0x0FU);
        const unsigned skew = (unsigned)(e->u8[0] & 0x0FU);
        const unsigned in_hits = (unsigned)((e->u8[2] >> 4) & 0x0FU);
        const unsigned resid_hits = (unsigned)(e->u8[2] & 0x0FU);
        if ((mission_deliver_state_t)e->new_state == DELIVER_IDLE)
        {
            snprintf(out, capacity,
                     "LOG #%04lu t=%lu +%lums DEL %s->IDLE res=%s prof=%s unl=%u rep=%u "
                     "sh=%u sk=%u act=%d sld=%d tot=%d in=%u rsd=%u\r\n",
                     (unsigned long)e->seq, (unsigned long)e->ts_ms, (unsigned long)e->dwell_ms,
                     mission_deliver_state_name((mission_deliver_state_t)e->old_state),
                     mission_deliver_result_name((mission_deliver_result_t)e->result),
                     mission_deliver_profile_name(prof),
                     (e->flags & LOG_DEL_FLAG_UNLOCKED) != 0U ? 1U : 0U,
                     (unsigned)e->u8[1], shift, skew,
                     (int)e->v[1], (int)e->v[2], (int)e->v[3], in_hits, resid_hits);
        }
        else if ((e->flags & LOG_DEL_FLAG_PUSH_PHASE) != 0U)
        {
            snprintf(out, capacity,
                     "LOG #%04lu t=%lu +%lums DEL %s->%s prof=%s trig=%d act=%d sld=%d tot=%d "
                     "dx=%d ey=%d in=%u rsd=%u rep=%u\r\n",
                     (unsigned long)e->seq, (unsigned long)e->ts_ms, (unsigned long)e->dwell_ms,
                     mission_deliver_state_name((mission_deliver_state_t)e->old_state),
                     mission_deliver_state_name((mission_deliver_state_t)e->new_state),
                     mission_deliver_profile_name(prof),
                     (int)e->v[0], (int)e->v[1], (int)e->v[2], (int)e->v[3],
                     (int)e->v[4], (int)e->v[5], in_hits, resid_hits, (unsigned)e->u8[1]);
        }
        else
        {
            snprintf(out, capacity,
                     "LOG #%04lu t=%lu +%lums DEL %s->%s prof=%s div=%d,%d ey=%d r=%d "
                     "sh=%u sk=%u yaw=%+dd anc=%u:%+dd\r\n",
                     (unsigned long)e->seq, (unsigned long)e->ts_ms, (unsigned long)e->dwell_ms,
                     mission_deliver_state_name((mission_deliver_state_t)e->old_state),
                     mission_deliver_state_name((mission_deliver_state_t)e->new_state),
                     mission_deliver_profile_name(prof),
                     (int)e->v[0], (int)e->v[1], (int)e->v[2], (int)e->v[3],
                     shift, skew, (int)e->v[4],
                     (e->flags & LOG_DEL_FLAG_ANC_OK) != 0U ? 1U : 0U, (int)e->v[5]);
        }
        break;
    }

    default:
        snprintf(out, capacity, "LOG #%04lu t=%lu UNKNOWN mod=%u\r\n",
                 (unsigned long)e->seq, (unsigned long)e->ts_ms, (unsigned)e->mod);
        break;
    }
}

bool mission_log_stream_peek(char *out, size_t capacity, uint32_t *out_seq)
{
    if (out == NULL || capacity == 0U || out_seq == NULL)
    {
        return false;
    }

    mission_log_entry_t entry;
    bool found = false;

    taskENTER_CRITICAL();
    if (log_stream_enabled && log_total_written > 0U && log_stream_next_seq <= log_total_written)
    {
        const uint32_t oldest = oldest_valid_seq_locked();
        if (log_stream_next_seq < oldest)
        {
            log_stream_dropped += (oldest - log_stream_next_seq);
            log_stream_next_seq = oldest;
        }
        while (log_stream_next_seq <= log_total_written)
        {
            const mission_log_entry_t *slot =
                &log_ring[(log_stream_next_seq - 1U) % MISSION_LOG_CAPACITY];
            if (slot->mod < MISSION_LOG_MOD_COUNT &&
                (log_filter_mask & MISSION_LOG_BIT(slot->mod)) != 0U)
            {
                entry = *slot;
                found = true;
                break;
            }
            log_stream_next_seq++;
        }
    }
    taskEXIT_CRITICAL();

    if (!found)
    {
        return false;
    }
    mission_log_format_entry(&entry, out, capacity);
    *out_seq = entry.seq;
    return true;
}

void mission_log_stream_commit(uint32_t seq)
{
    taskENTER_CRITICAL();
    if (log_stream_next_seq == seq)
    {
        log_stream_next_seq = seq + 1U;
    }
    taskEXIT_CRITICAL();
}

void mission_log_get_stats(mission_log_stats_t *out)
{
    if (out == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    const uint32_t total = log_total_written;
    out->total_written = total;
    out->buffered = (total > MISSION_LOG_CAPACITY) ? MISSION_LOG_CAPACITY : total;
    out->overwritten = (total > MISSION_LOG_CAPACITY) ? (total - MISSION_LOG_CAPACITY) : 0U;
    out->stream_dropped = log_stream_dropped;
    out->stream_enabled = log_stream_enabled;
    out->filter_mask = log_filter_mask;
    taskEXIT_CRITICAL();
}

static void emit_stats(mission_log_emit_t emit)
{
    mission_log_stats_t st;
    mission_log_get_stats(&st);
    char buf[128];
    snprintf(buf, sizeof(buf),
             "OK log total=%lu buffered=%lu/%u over=%lu stream=%u sdrop=%lu mask=0x%02X\r\n",
             (unsigned long)st.total_written, (unsigned long)st.buffered,
             (unsigned)MISSION_LOG_CAPACITY, (unsigned long)st.overwritten,
             st.stream_enabled ? 1U : 0U, (unsigned long)st.stream_dropped,
             (unsigned)st.filter_mask);
    emit(buf);
}

static void emit_dump(uint32_t max_count, uint8_t mod_mask, mission_log_emit_t emit)
{
    uint32_t start_seq = 1U;
    uint32_t end_seq = 0U;
    uint32_t total = 0U;
    uint32_t over = 0U;

    /* 第一趟短临界区：倒序找出最近 max_count 条匹配项的起始 seq，零额外缓冲开销。 */
    taskENTER_CRITICAL();
    total = log_total_written;
    if (total > 0U)
    {
        const uint32_t oldest = oldest_valid_seq_locked();
        over = (total > MISSION_LOG_CAPACITY) ? (total - MISSION_LOG_CAPACITY) : 0U;
        end_seq = total;
        start_seq = total + 1U;
        uint32_t matched = 0U;
        for (uint32_t s = total; s >= oldest; s--)
        {
            const mission_log_entry_t *slot = &log_ring[(s - 1U) % MISSION_LOG_CAPACITY];
            if (slot->mod < MISSION_LOG_MOD_COUNT &&
                (mod_mask & MISSION_LOG_BIT(slot->mod)) != 0U)
            {
                start_seq = s;
                matched++;
                if (matched >= max_count)
                {
                    break;
                }
            }
            if (s == oldest)
            {
                break;
            }
        }
    }
    taskEXIT_CRITICAL();

    uint32_t emitted = 0U;
    char line_buf[MISSION_LOG_LINE_MAX];
    for (uint32_t s = start_seq; s <= end_seq; s++)
    {
        mission_log_entry_t entry;
        bool valid = false;
        taskENTER_CRITICAL();
        if (log_total_written >= s && s >= oldest_valid_seq_locked())
        {
            const mission_log_entry_t *slot = &log_ring[(s - 1U) % MISSION_LOG_CAPACITY];
            if (slot->seq == s && slot->mod < MISSION_LOG_MOD_COUNT &&
                (mod_mask & MISSION_LOG_BIT(slot->mod)) != 0U)
            {
                entry = *slot;
                valid = true;
            }
        }
        taskEXIT_CRITICAL();
        if (valid)
        {
            mission_log_format_entry(&entry, line_buf, sizeof(line_buf));
            emit(line_buf);
            emitted++;
        }
    }

    snprintf(line_buf, sizeof(line_buf), "OK log dump count=%lu total=%lu over=%lu\r\n",
             (unsigned long)emitted, (unsigned long)total, (unsigned long)over);
    emit(line_buf);
}

bool mission_log_commands_execute(char *line, mission_log_emit_t emit)
{
    if (line == NULL || emit == NULL)
    {
        return false;
    }
    if (strcmp(line, "log") != 0 && strncmp(line, "log ", 4U) != 0)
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

    if (action != NULL && (strcmp(action, "get") == 0 || strcmp(action, "stat") == 0) &&
        arg1 == NULL)
    {
        emit_stats(emit);
        return true;
    }

    if (action != NULL && strcmp(action, "clear") == 0 && arg1 == NULL)
    {
        taskENTER_CRITICAL();
        log_total_written = 0U;
        log_stream_next_seq = 1U;
        log_stream_dropped = 0U;
        taskEXIT_CRITICAL();
        emit("OK log cleared\r\n");
        return true;
    }

    if (action != NULL && strcmp(action, "stream") == 0 && arg2 == NULL)
    {
        if (arg1 == NULL)
        {
            emit_stats(emit);
            return true;
        }
        if (strcmp(arg1, "on") == 0)
        {
            taskENTER_CRITICAL();
            log_stream_enabled = true;
            log_stream_next_seq = log_total_written + 1U;
            taskEXIT_CRITICAL();
            emit("OK log stream on\r\n");
            return true;
        }
        if (strcmp(arg1, "off") == 0)
        {
            taskENTER_CRITICAL();
            log_stream_enabled = false;
            taskEXIT_CRITICAL();
            emit("OK log stream off\r\n");
            return true;
        }
        emit("ERR log stream; use: log stream [on|off]\r\n");
        return true;
    }

    if (action != NULL && strcmp(action, "mask") == 0 && arg1 != NULL && arg2 == NULL)
    {
        uint8_t mask = 0U;
        uint32_t hex_val = 0U;
        if (parse_mod_filter(arg1, &mask))
        {
        }
        else if (cli_parse_u32(arg1, 16, MISSION_LOG_MASK_ALL, &hex_val) && hex_val != 0U)
        {
            mask = (uint8_t)hex_val;
        }
        else
        {
            emit("ERR log mask; use: log mask <all|ui|match|open|app|cap|del|01..3F>\r\n");
            return true;
        }
        taskENTER_CRITICAL();
        log_filter_mask = mask;
        taskEXIT_CRITICAL();
        emit_stats(emit);
        return true;
    }

    if (action != NULL && strcmp(action, "dump") == 0 && extra == NULL)
    {
        uint32_t count = MISSION_LOG_CAPACITY;
        uint8_t mask = 0U;
        bool has_count = false;
        bool has_mask = false;
        char *args[2] = {arg1, arg2};

        for (unsigned i = 0U; i < 2U && args[i] != NULL; i++)
        {
            uint32_t n = 0U;
            uint8_t m = 0U;
            if (!has_count && cli_parse_u32(args[i], 10, MISSION_LOG_CAPACITY, &n) && n > 0U)
            {
                count = n;
                has_count = true;
            }
            else if (!has_mask && parse_mod_filter(args[i], &m))
            {
                mask = m;
                has_mask = true;
            }
            else
            {
                emit("ERR log dump; use: log dump [1..256] [all|ui|match|open|app|cap|del]\r\n");
                return true;
            }
        }
        if (!has_mask)
        {
            taskENTER_CRITICAL();
            mask = log_filter_mask;
            taskEXIT_CRITICAL();
        }
        emit_dump(count, mask, emit);
        return true;
    }

    emit("ERR unknown log command; use: log get | log dump [n] [mod] | "
         "log stream [on|off] | log mask <mod|hex> | log clear\r\n");
    return true;
}
