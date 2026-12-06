#ifndef ROBOT_VISION_OBS_H
#define ROBOT_VISION_OBS_H

#include "protocol/vision_protocol.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    VISION_LINK_NEVER_SEEN = 0U,
    VISION_LINK_TIMEOUT = 1U,
    VISION_LINK_DEVICE_FAULT = 2U,
    VISION_LINK_OK_EMPTY = 3U,
    VISION_LINK_OK_TARGETS = 4U
} vision_link_state_t;

typedef struct
{
    vision_link_state_t link_state;
    bool fresh;
    bool truncated;
    uint8_t session_id;
    uint16_t seq;
    uint32_t rx_ms;
    uint32_t rx_elapsed_ms;
    uint32_t obs_age_ms;
    uint32_t fresh_elapsed_ms;
    vision_detection_t detection;
} vision_snapshot_t;

typedef struct
{
    uint32_t valid_det_frames;
    uint32_t empty_frames;
    uint32_t device_fault_frames;
    uint32_t hello_frames;
    uint32_t ack_frames;
    uint32_t dropped_frames;
    uint32_t dup_frames;
    uint32_t stale_frames;
    uint32_t session_reboots;
    uint32_t version_errors;
    uint32_t msg_type_errors;
    uint32_t length_errors;
    uint32_t crc_errors;
    uint32_t semantic_errors;
    bool has_hello;
    uint32_t hello_rx_ms;
    vision_hello_t last_hello;
    bool has_ack;
    uint32_t ack_rx_ms;
    vision_ack_t last_ack;
} vision_stats_t;

void vision_obs_init(void);

/* 提交一帧通过 CRC 与语义校验的帧；若因重帧/旧帧被拒绝返回 false。 */
bool vision_obs_on_frame(uint32_t rx_ms, const vision_frame_t *frame);
void vision_obs_on_parse_error(vision_parse_status_t error);

void vision_obs_get_snapshot(uint32_t now_ms, vision_snapshot_t *out);
void vision_obs_get_stats(vision_stats_t *out);

/* 判定快照是否处于未建链、断流、相机故障或持续超过 max_stale_ms 未收到新鲜有效帧。 */
bool vision_obs_is_stale_or_fault(const vision_snapshot_t *snap, uint32_t max_stale_ms);

const char *vision_link_state_name(vision_link_state_t state);

#endif
