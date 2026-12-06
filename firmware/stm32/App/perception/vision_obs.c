#include "vision_obs.h"

#include "config/vision_config.h"

#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

typedef struct
{
    bool has_session;
    uint8_t session_id;
    uint16_t last_seq;
    uint32_t last_rx_ms;
    bool has_det;
    bool has_fresh_det;
    uint8_t det_flags;
    uint8_t det_session_id;
    uint16_t det_seq;
    uint32_t det_rx_ms;
    uint32_t last_fresh_rx_ms;
    vision_detection_t det;
    vision_stats_t stats;
} vision_obs_state_t;

static vision_obs_state_t state;

static void clear_det_cache_locked(void)
{
    state.has_det = false;
    state.has_fresh_det = false;
    state.det_flags = 0U;
    state.det_session_id = 0U;
    state.det_seq = 0U;
    state.det_rx_ms = 0U;
    state.last_fresh_rx_ms = 0U;
}

void vision_obs_init(void)
{
    taskENTER_CRITICAL();
    memset(&state, 0, sizeof(state));
    taskEXIT_CRITICAL();
}

static bool accept_sequence_locked(uint32_t rx_ms, const vision_frame_t *frame)
{
    const uint8_t session_id = frame->session_id;
    const uint16_t seq = frame->seq;
    if (!state.has_session)
    {
        state.has_session = true;
        state.session_id = session_id;
        state.last_seq = seq;
        state.last_rx_ms = rx_ms;
        return true;
    }

    if (session_id != state.session_id)
    {
        /* 会话号变更表示对端已重启，清空旧会话检测缓存、重置序号窗口并等待新会话首个检测帧。 */
        state.stats.session_reboots++;
        state.session_id = session_id;
        state.last_seq = seq;
        state.last_rx_ms = rx_ms;
        clear_det_cache_locked();
        return true;
    }

    const int32_t silence_dt = (int32_t)(rx_ms - state.last_rx_ms);
    const bool hello_reboot =
        (frame->msg_type == VISION_MSG_HELLO && state.stats.has_hello &&
         frame->payload.hello.uptime_ms < state.stats.last_hello.uptime_ms);
    const int16_t delta = (int16_t)(seq - state.last_seq);
    if (hello_reboot || (delta <= 0 && silence_dt > (int32_t)VISION_FRAME_TIMEOUT_MS))
    {
        /* 同 session_id 重启或超断流窗口后的序号重置，同步清空旧检测缓存避免误复旧帧。 */
        state.stats.session_reboots++;
        state.last_seq = seq;
        state.last_rx_ms = rx_ms;
        clear_det_cache_locked();
        return true;
    }

    if (delta == 0)
    {
        state.stats.dup_frames++;
        return false;
    }
    if (delta < 0)
    {
        state.stats.stale_frames++;
        return false;
    }
    if (delta > 1)
    {
        state.stats.dropped_frames += (uint32_t)(delta - 1);
    }
    state.last_seq = seq;
    state.last_rx_ms = rx_ms;
    return true;
}

bool vision_obs_on_frame(uint32_t rx_ms, const vision_frame_t *frame)
{
    if (frame == NULL)
    {
        return false;
    }

    bool accepted = false;
    taskENTER_CRITICAL();
    if (accept_sequence_locked(rx_ms, frame))
    {
        accepted = true;
        if (frame->msg_type == VISION_MSG_HELLO)
        {
            state.stats.hello_frames++;
            state.stats.has_hello = true;
            state.stats.hello_rx_ms = rx_ms;
            state.stats.last_hello = frame->payload.hello;
        }
        else if (frame->msg_type == VISION_MSG_ACK)
        {
            state.stats.ack_frames++;
            state.stats.has_ack = true;
            state.stats.ack_rx_ms = rx_ms;
            state.stats.last_ack = frame->payload.ack;
        }
        else if (frame->msg_type == VISION_MSG_DETECTION)
        {
            state.has_det = true;
            state.det_flags = frame->flags;
            state.det_session_id = frame->session_id;
            state.det_seq = frame->seq;
            state.det_rx_ms = rx_ms;
            state.det = frame->payload.detection;
            state.stats.valid_det_frames++;
            if (state.det.status != VISION_STATUS_OK)
            {
                state.stats.device_fault_frames++;
            }
            else
            {
                if (state.det.target_count == 0U)
                {
                    state.stats.empty_frames++;
                }
                if ((uint32_t)state.det.age_ms + VISION_UART_WIRE_DELAY_MS <= VISION_OBS_MAX_AGE_MS)
                {
                    state.has_fresh_det = true;
                    state.last_fresh_rx_ms = rx_ms;
                }
            }
        }
    }
    taskEXIT_CRITICAL();
    return accepted;
}

void vision_obs_on_parse_error(vision_parse_status_t error)
{
    taskENTER_CRITICAL();
    switch (error)
    {
    case VISION_PARSE_ERR_VERSION:
        state.stats.version_errors++;
        break;
    case VISION_PARSE_ERR_MSG_TYPE:
        state.stats.msg_type_errors++;
        break;
    case VISION_PARSE_ERR_LENGTH:
        state.stats.length_errors++;
        break;
    case VISION_PARSE_ERR_CRC:
        state.stats.crc_errors++;
        break;
    case VISION_PARSE_ERR_SEMANTIC:
        state.stats.semantic_errors++;
        break;
    case VISION_PARSE_NONE:
    case VISION_PARSE_OK:
    default:
        break;
    }
    taskEXIT_CRITICAL();
}

void vision_obs_get_snapshot(uint32_t now_ms, vision_snapshot_t *out)
{
    if (out == NULL)
    {
        return;
    }

    bool has_det = false;
    bool has_fresh_det = false;
    uint8_t flags = 0U;
    uint8_t session_id = 0U;
    uint16_t seq = 0U;
    uint32_t rx_ms = 0U;
    uint32_t last_fresh_rx_ms = 0U;
    vision_detection_t det;

    taskENTER_CRITICAL();
    has_det = state.has_det;
    has_fresh_det = state.has_fresh_det;
    last_fresh_rx_ms = state.last_fresh_rx_ms;
    if (has_det)
    {
        flags = state.det_flags;
        session_id = state.det_session_id;
        seq = state.det_seq;
        rx_ms = state.det_rx_ms;
        det = state.det;
    }
    taskEXIT_CRITICAL();

    memset(out, 0, sizeof(*out));
    out->fresh_elapsed_ms = UINT32_MAX;
    if (!has_det)
    {
        out->link_state = VISION_LINK_NEVER_SEEN;
        out->fresh = false;
        return;
    }

    const int32_t rx_dt = (int32_t)(now_ms - rx_ms);
    const uint32_t rx_elapsed_ms = (rx_dt < 0) ? 0U : (uint32_t)rx_dt;
    const uint32_t base_age_ms = (uint32_t)det.age_ms + VISION_UART_WIRE_DELAY_MS;
    const uint32_t obs_age_ms = (rx_elapsed_ms > UINT32_MAX - base_age_ms)
                                    ? UINT32_MAX
                                    : (base_age_ms + rx_elapsed_ms);
    if (has_fresh_det)
    {
        const int32_t fresh_dt = (int32_t)(now_ms - last_fresh_rx_ms);
        out->fresh_elapsed_ms = (fresh_dt < 0) ? 0U : (uint32_t)fresh_dt;
    }

    out->truncated = (flags & VISION_FLAG_TRUNCATED) != 0U;
    out->session_id = session_id;
    out->seq = seq;
    out->rx_ms = rx_ms;
    out->rx_elapsed_ms = rx_elapsed_ms;
    out->obs_age_ms = obs_age_ms;
    out->detection = det;

    if (rx_elapsed_ms > VISION_FRAME_TIMEOUT_MS)
    {
        out->link_state = VISION_LINK_TIMEOUT;
        out->fresh = false;
    }
    else if (det.status != VISION_STATUS_OK)
    {
        out->link_state = VISION_LINK_DEVICE_FAULT;
        out->fresh = false;
    }
    else if (det.target_count == 0U)
    {
        out->link_state = VISION_LINK_OK_EMPTY;
        out->fresh = obs_age_ms <= VISION_OBS_MAX_AGE_MS;
    }
    else
    {
        out->link_state = VISION_LINK_OK_TARGETS;
        out->fresh = obs_age_ms <= VISION_OBS_MAX_AGE_MS;
    }
}

void vision_obs_get_stats(vision_stats_t *out)
{
    if (out == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *out = state.stats;
    taskEXIT_CRITICAL();
}

bool vision_obs_is_stale_or_fault(const vision_snapshot_t *snap, uint32_t max_stale_ms)
{
    if (snap == NULL)
    {
        return true;
    }
    if (snap->link_state == VISION_LINK_NEVER_SEEN ||
        snap->link_state == VISION_LINK_TIMEOUT ||
        snap->link_state == VISION_LINK_DEVICE_FAULT)
    {
        return true;
    }
    if (snap->fresh)
    {
        return false;
    }
    return snap->fresh_elapsed_ms >= max_stale_ms;
}

const char *vision_link_state_name(vision_link_state_t link_state)
{
    switch (link_state)
    {
    case VISION_LINK_NEVER_SEEN:
        return "NEVER_SEEN";
    case VISION_LINK_TIMEOUT:
        return "TIMEOUT";
    case VISION_LINK_DEVICE_FAULT:
        return "DEVICE_FAULT";
    case VISION_LINK_OK_EMPTY:
        return "EMPTY";
    case VISION_LINK_OK_TARGETS:
        return "TARGETS";
    default:
        return "UNKNOWN";
    }
}
