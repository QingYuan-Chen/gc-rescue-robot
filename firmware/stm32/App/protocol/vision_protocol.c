#include "vision_protocol.h"

#include <string.h>

static uint16_t read_u16_le(const uint8_t *buf)
{
    return (uint16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8U));
}

static uint32_t read_u32_le(const uint8_t *buf)
{
    return (uint32_t)buf[0] | ((uint32_t)buf[1] << 8U) |
           ((uint32_t)buf[2] << 16U) | ((uint32_t)buf[3] << 24U);
}

static void write_u16_le(uint8_t *buf, uint16_t value)
{
    buf[0] = (uint8_t)(value & 0xFFU);
    buf[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

static void write_u32_le(uint8_t *buf, uint32_t value)
{
    buf[0] = (uint8_t)(value & 0xFFU);
    buf[1] = (uint8_t)((value >> 8U) & 0xFFU);
    buf[2] = (uint8_t)((value >> 16U) & 0xFFU);
    buf[3] = (uint8_t)((value >> 24U) & 0xFFU);
}

static bool is_valid_msg_type(uint8_t msg_type)
{
    return msg_type == VISION_MSG_HELLO || msg_type == VISION_MSG_DETECTION ||
           msg_type == VISION_MSG_SET_CONFIG || msg_type == VISION_MSG_ACK;
}

uint16_t vision_crc16_ccitt(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < length; i++)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8U);
        for (unsigned bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((crc << 1U) ^ 0x1021U);
            }
            else
            {
                crc = (uint16_t)(crc << 1U);
            }
        }
    }
    return crc;
}

void vision_parser_init(vision_parser_t *parser)
{
    if (parser == NULL)
    {
        return;
    }
    memset(parser, 0, sizeof(*parser));
}

void vision_parser_reset(vision_parser_t *parser)
{
    if (parser == NULL)
    {
        return;
    }
    parser->length = 0U;
    parser->expected_total = 0U;
}

static void resync_after_error(vision_parser_t *parser)
{
    /* 从偏移 1 起滑动寻找下一个 0xAA，防止噪声假帧头吞掉紧邻的真实帧头。 */
    uint16_t len = parser->length;
    while (len > 1U)
    {
        uint16_t next = 1U;
        while (next < len && parser->buffer[next] != VISION_MAGIC0)
        {
            next++;
        }
        if (next >= len)
        {
            parser->length = 0U;
            parser->expected_total = 0U;
            return;
        }
        len = (uint16_t)(len - next);
        memmove(parser->buffer, &parser->buffer[next], len);

        if (len == 1U)
        {
            parser->length = 1U;
            parser->expected_total = 0U;
            return;
        }
        if (parser->buffer[1] != VISION_MAGIC1)
        {
            continue;
        }
        if (len < VISION_HEADER_SIZE)
        {
            parser->length = len;
            parser->expected_total = 0U;
            return;
        }

        const uint8_t version = parser->buffer[2];
        const uint8_t msg_type = parser->buffer[3];
        const uint16_t payload_len = read_u16_le(&parser->buffer[8]);
        if (version == VISION_PROTO_VERSION && is_valid_msg_type(msg_type) &&
            payload_len <= VISION_MAX_PAYLOAD_LEN)
        {
            const uint16_t expected =
                (uint16_t)(VISION_HEADER_SIZE + payload_len + VISION_CRC_SIZE);
            if (len < expected)
            {
                parser->length = len;
                parser->expected_total = expected;
                return;
            }
        }
    }

    parser->length = 0U;
    parser->expected_total = 0U;
}

static bool decode_payload(uint8_t msg_type, const uint8_t *payload, uint16_t payload_len,
                           vision_frame_t *out_frame)
{
    if (msg_type == VISION_MSG_HELLO)
    {
        if (payload_len != VISION_HELLO_PAYLOAD_SIZE)
        {
            return false;
        }
        vision_hello_t *hello = &out_frame->payload.hello;
        hello->model_ver = payload[0];
        hello->num_classes = payload[1];
        hello->max_targets = payload[2];
        hello->calib_ver = payload[3];
        hello->img_w = read_u16_le(&payload[4]);
        hello->img_h = read_u16_le(&payload[6]);
        hello->uptime_ms = read_u32_le(&payload[8]);
        return hello->img_w != 0U && hello->img_h != 0U &&
               hello->num_classes != 0U && hello->max_targets != 0U;
    }

    if (msg_type == VISION_MSG_DETECTION)
    {
        if (payload_len < VISION_DETECTION_HEADER_SIZE)
        {
            return false;
        }
        vision_detection_t *det = &out_frame->payload.detection;
        det->capture_ms = read_u32_le(&payload[0]);
        det->age_ms = read_u16_le(&payload[4]);
        det->img_w = read_u16_le(&payload[6]);
        det->img_h = read_u16_le(&payload[8]);
        det->model_ver = payload[10];
        det->pose_id = payload[11];
        det->status = payload[12];
        det->target_count = payload[13];
        det->reserved = read_u16_le(&payload[14]);

        if (det->img_w == 0U || det->img_h == 0U || det->target_count > VISION_MAX_TARGETS)
        {
            return false;
        }
        const uint16_t expected_len =
            (uint16_t)(VISION_DETECTION_HEADER_SIZE +
                       (uint16_t)det->target_count * VISION_TARGET_ENTRY_SIZE);
        if (payload_len != expected_len)
        {
            return false;
        }

        for (uint8_t i = 0U; i < det->target_count; i++)
        {
            const uint8_t *entry =
                &payload[VISION_DETECTION_HEADER_SIZE + (size_t)i * VISION_TARGET_ENTRY_SIZE];
            vision_target_t *tgt = &det->targets[i];
            tgt->class_id = entry[0];
            tgt->track_id = entry[1];
            tgt->score_permille = read_u16_le(&entry[2]);
            tgt->cx = read_u16_le(&entry[4]);
            tgt->cy = read_u16_le(&entry[6]);
            tgt->w = read_u16_le(&entry[8]);
            tgt->h = read_u16_le(&entry[10]);

            if (tgt->class_id >= VISION_CLASS_COUNT || tgt->score_permille > 1000U ||
                tgt->cx >= det->img_w || tgt->cy >= det->img_h ||
                tgt->w == 0U || tgt->w > det->img_w ||
                tgt->h == 0U || tgt->h > det->img_h)
            {
                return false;
            }
        }
        return true;
    }

    if (msg_type == VISION_MSG_SET_CONFIG)
    {
        if (payload_len != VISION_SET_CONFIG_PAYLOAD_SIZE)
        {
            return false;
        }
        vision_set_config_t *cfg = &out_frame->payload.set_config;
        cfg->pose_id = payload[0];
        cfg->class_mask = payload[1];
        cfg->conf_permille = read_u16_le(&payload[2]);
        cfg->opt_flags = payload[4];
        return cfg->pose_id <= VISION_POSE_CLOSEUP &&
               cfg->class_mask <= VISION_ALL_CLASSES_MASK &&
               cfg->conf_permille <= 1000U;
    }

    if (msg_type == VISION_MSG_ACK)
    {
        if (payload_len != VISION_ACK_PAYLOAD_SIZE)
        {
            return false;
        }
        vision_ack_t *ack = &out_frame->payload.ack;
        ack->acked_seq = read_u16_le(&payload[0]);
        ack->acked_type = payload[2];
        ack->result_code = payload[3];
        return true;
    }

    return false;
}

vision_parse_status_t vision_parser_feed(vision_parser_t *parser, uint8_t byte,
                                         vision_frame_t *out_frame)
{
    if (parser == NULL || out_frame == NULL)
    {
        return VISION_PARSE_NONE;
    }

    if (parser->length == 0U)
    {
        if (byte == VISION_MAGIC0)
        {
            parser->buffer[0] = byte;
            parser->length = 1U;
        }
        return VISION_PARSE_NONE;
    }

    if (parser->length == 1U)
    {
        if (byte == VISION_MAGIC1)
        {
            parser->buffer[1] = byte;
            parser->length = 2U;
        }
        else if (byte == VISION_MAGIC0)
        {
            parser->buffer[0] = VISION_MAGIC0;
            parser->length = 1U;
        }
        else
        {
            parser->length = 0U;
        }
        return VISION_PARSE_NONE;
    }

    if (parser->length >= VISION_MAX_WIRE_FRAME)
    {
        vision_parser_reset(parser);
        return VISION_PARSE_ERR_LENGTH;
    }

    parser->buffer[parser->length++] = byte;

    if (parser->length == VISION_HEADER_SIZE)
    {
        const uint8_t version = parser->buffer[2];
        const uint8_t msg_type = parser->buffer[3];
        const uint16_t payload_len = read_u16_le(&parser->buffer[8]);

        if (version != VISION_PROTO_VERSION)
        {
            resync_after_error(parser);
            return VISION_PARSE_ERR_VERSION;
        }
        if (!is_valid_msg_type(msg_type))
        {
            resync_after_error(parser);
            return VISION_PARSE_ERR_MSG_TYPE;
        }
        if (payload_len > VISION_MAX_PAYLOAD_LEN)
        {
            resync_after_error(parser);
            return VISION_PARSE_ERR_LENGTH;
        }
        parser->expected_total =
            (uint16_t)(VISION_HEADER_SIZE + payload_len + VISION_CRC_SIZE);
        return VISION_PARSE_NONE;
    }

    if (parser->length < VISION_HEADER_SIZE || parser->length < parser->expected_total)
    {
        return VISION_PARSE_NONE;
    }

    const uint16_t body_len = (uint16_t)(parser->expected_total - 2U - VISION_CRC_SIZE);
    const uint16_t calc_crc = vision_crc16_ccitt(&parser->buffer[2], body_len);
    const uint16_t rx_crc = read_u16_le(&parser->buffer[parser->expected_total - VISION_CRC_SIZE]);
    if (calc_crc != rx_crc)
    {
        resync_after_error(parser);
        return VISION_PARSE_ERR_CRC;
    }

    const uint8_t version = parser->buffer[2];
    const uint8_t msg_type = parser->buffer[3];
    const uint8_t flags = parser->buffer[4];
    const uint8_t session_id = parser->buffer[5];
    const uint16_t seq = read_u16_le(&parser->buffer[6]);
    const uint16_t payload_len = read_u16_le(&parser->buffer[8]);

    memset(out_frame, 0, sizeof(*out_frame));
    out_frame->version = version;
    out_frame->msg_type = msg_type;
    out_frame->flags = flags;
    out_frame->session_id = session_id;
    out_frame->seq = seq;

    const bool ok = decode_payload(msg_type, &parser->buffer[VISION_HEADER_SIZE],
                                   payload_len, out_frame);
    vision_parser_reset(parser);
    return ok ? VISION_PARSE_OK : VISION_PARSE_ERR_SEMANTIC;
}

static size_t finalize_frame(uint8_t msg_type, uint8_t session_id, uint16_t seq, uint8_t flags,
                             uint16_t payload_len, uint8_t *out_buf, size_t capacity)
{
    const size_t total = (size_t)VISION_HEADER_SIZE + (size_t)payload_len + VISION_CRC_SIZE;
    if (out_buf == NULL || payload_len > VISION_MAX_PAYLOAD_LEN || capacity < total)
    {
        return 0U;
    }

    out_buf[0] = VISION_MAGIC0;
    out_buf[1] = VISION_MAGIC1;
    out_buf[2] = VISION_PROTO_VERSION;
    out_buf[3] = msg_type;
    out_buf[4] = flags;
    out_buf[5] = session_id;
    write_u16_le(&out_buf[6], seq);
    write_u16_le(&out_buf[8], payload_len);

    const uint16_t crc = vision_crc16_ccitt(&out_buf[2], (size_t)(8U + payload_len));
    write_u16_le(&out_buf[VISION_HEADER_SIZE + payload_len], crc);
    return total;
}

size_t vision_encode_hello(uint8_t session_id, uint16_t seq, uint8_t flags,
                           const vision_hello_t *hello, uint8_t *out_buf, size_t capacity)
{
    const size_t total = VISION_HEADER_SIZE + VISION_HELLO_PAYLOAD_SIZE + VISION_CRC_SIZE;
    if (hello == NULL || out_buf == NULL || capacity < total ||
        hello->img_w == 0U || hello->img_h == 0U ||
        hello->num_classes == 0U || hello->max_targets == 0U)
    {
        return 0U;
    }

    uint8_t *p = &out_buf[VISION_HEADER_SIZE];
    p[0] = hello->model_ver;
    p[1] = hello->num_classes;
    p[2] = hello->max_targets;
    p[3] = hello->calib_ver;
    write_u16_le(&p[4], hello->img_w);
    write_u16_le(&p[6], hello->img_h);
    write_u32_le(&p[8], hello->uptime_ms);

    return finalize_frame(VISION_MSG_HELLO, session_id, seq, flags,
                          VISION_HELLO_PAYLOAD_SIZE, out_buf, capacity);
}

size_t vision_encode_detection(uint8_t session_id, uint16_t seq, uint8_t flags,
                               const vision_detection_t *det, uint8_t *out_buf, size_t capacity)
{
    if (det == NULL || out_buf == NULL ||
        det->img_w == 0U || det->img_h == 0U || det->target_count > VISION_MAX_TARGETS)
    {
        return 0U;
    }

    const uint16_t payload_len =
        (uint16_t)(VISION_DETECTION_HEADER_SIZE +
                   (uint16_t)det->target_count * VISION_TARGET_ENTRY_SIZE);
    const size_t total = (size_t)VISION_HEADER_SIZE + payload_len + VISION_CRC_SIZE;
    if (capacity < total)
    {
        return 0U;
    }

    uint8_t *p = &out_buf[VISION_HEADER_SIZE];
    write_u32_le(&p[0], det->capture_ms);
    write_u16_le(&p[4], det->age_ms);
    write_u16_le(&p[6], det->img_w);
    write_u16_le(&p[8], det->img_h);
    p[10] = det->model_ver;
    p[11] = det->pose_id;
    p[12] = det->status;
    p[13] = det->target_count;
    write_u16_le(&p[14], det->reserved);

    for (uint8_t i = 0U; i < det->target_count; i++)
    {
        const vision_target_t *tgt = &det->targets[i];
        if (tgt->class_id >= VISION_CLASS_COUNT || tgt->score_permille > 1000U ||
            tgt->cx >= det->img_w || tgt->cy >= det->img_h ||
            tgt->w == 0U || tgt->w > det->img_w ||
            tgt->h == 0U || tgt->h > det->img_h)
        {
            return 0U;
        }
        uint8_t *entry = &p[VISION_DETECTION_HEADER_SIZE + (size_t)i * VISION_TARGET_ENTRY_SIZE];
        entry[0] = tgt->class_id;
        entry[1] = tgt->track_id;
        write_u16_le(&entry[2], tgt->score_permille);
        write_u16_le(&entry[4], tgt->cx);
        write_u16_le(&entry[6], tgt->cy);
        write_u16_le(&entry[8], tgt->w);
        write_u16_le(&entry[10], tgt->h);
    }

    return finalize_frame(VISION_MSG_DETECTION, session_id, seq, flags,
                          payload_len, out_buf, capacity);
}

size_t vision_encode_set_config(uint8_t session_id, uint16_t seq, uint8_t flags,
                                const vision_set_config_t *cfg, uint8_t *out_buf, size_t capacity)
{
    const size_t total = VISION_HEADER_SIZE + VISION_SET_CONFIG_PAYLOAD_SIZE + VISION_CRC_SIZE;
    if (cfg == NULL || out_buf == NULL || capacity < total ||
        cfg->pose_id > VISION_POSE_CLOSEUP || cfg->class_mask > VISION_ALL_CLASSES_MASK ||
        cfg->conf_permille > 1000U)
    {
        return 0U;
    }

    uint8_t *p = &out_buf[VISION_HEADER_SIZE];
    p[0] = cfg->pose_id;
    p[1] = cfg->class_mask;
    write_u16_le(&p[2], cfg->conf_permille);
    p[4] = cfg->opt_flags;
    p[5] = 0U;
    p[6] = 0U;
    p[7] = 0U;

    return finalize_frame(VISION_MSG_SET_CONFIG, session_id, seq, flags,
                          VISION_SET_CONFIG_PAYLOAD_SIZE, out_buf, capacity);
}

size_t vision_encode_ack(uint8_t session_id, uint16_t seq, uint8_t flags,
                         const vision_ack_t *ack, uint8_t *out_buf, size_t capacity)
{
    const size_t total = VISION_HEADER_SIZE + VISION_ACK_PAYLOAD_SIZE + VISION_CRC_SIZE;
    if (ack == NULL || out_buf == NULL || capacity < total)
    {
        return 0U;
    }

    uint8_t *p = &out_buf[VISION_HEADER_SIZE];
    write_u16_le(&p[0], ack->acked_seq);
    p[2] = ack->acked_type;
    p[3] = ack->result_code;

    return finalize_frame(VISION_MSG_ACK, session_id, seq, flags,
                          VISION_ACK_PAYLOAD_SIZE, out_buf, capacity);
}

const char *vision_class_name(uint8_t class_id)
{
    static const char *const names[VISION_CLASS_COUNT] = {
        "green_cube",
        "blue_cube",
        "orange_cube",
        "black_pyramid",
        "red_base",
        "blue_base",
        "base_divider"
    };
    if (class_id >= VISION_CLASS_COUNT)
    {
        return "unknown";
    }
    return names[class_id];
}
