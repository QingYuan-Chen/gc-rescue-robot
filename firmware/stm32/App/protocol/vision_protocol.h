#ifndef ROBOT_VISION_PROTOCOL_H
#define ROBOT_VISION_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 协议版本与帧尺寸常量（与 MaixCAM protocol.py 严格一致）。 */
#define VISION_MAGIC0 0xAAU
#define VISION_MAGIC1 0x55U
#define VISION_PROTO_VERSION 1U

#define VISION_HEADER_SIZE 10U
#define VISION_CRC_SIZE 2U
#define VISION_MAX_TARGETS 24U
#define VISION_DETECTION_HEADER_SIZE 16U
#define VISION_TARGET_ENTRY_SIZE 12U
#define VISION_MAX_PAYLOAD_LEN 320U
#define VISION_MAX_WIRE_FRAME (VISION_HEADER_SIZE + VISION_MAX_PAYLOAD_LEN + VISION_CRC_SIZE)

#define VISION_HELLO_PAYLOAD_SIZE 12U
#define VISION_SET_CONFIG_PAYLOAD_SIZE 8U
#define VISION_ACK_PAYLOAD_SIZE 4U

/* 帧级标志位（flags）。 */
#define VISION_FLAG_NONE 0x00U
#define VISION_FLAG_NEED_ACK 0x01U
#define VISION_FLAG_TRUNCATED 0x02U

/* 配置帧可选标志位（opt_flags）。 */
#define VISION_OPT_FLAG_HUD_UPDATE 0x01U
#define VISION_OPT_FLAG_HUD_ENABLE 0x02U

/* 全部 7 类掩码（bit0..bit6）。 */
#define VISION_ALL_CLASSES_MASK 0x7FU
#define VISION_MODEL_VER_STAGE6_YOLO11N 6U

typedef enum
{
    VISION_MSG_HELLO = 0x01U,
    VISION_MSG_DETECTION = 0x02U,
    VISION_MSG_SET_CONFIG = 0x10U,
    VISION_MSG_ACK = 0x11U
} vision_msg_type_t;

typedef enum
{
    VISION_CLASS_GREEN_CUBE = 0U,
    VISION_CLASS_BLUE_CUBE = 1U,
    VISION_CLASS_ORANGE_CUBE = 2U,
    VISION_CLASS_BLACK_PYRAMID = 3U,
    VISION_CLASS_RED_BASE = 4U,
    VISION_CLASS_BLUE_BASE = 5U,
    VISION_CLASS_BASE_DIVIDER = 6U,
    VISION_CLASS_COUNT = 7U
} vision_class_id_t;

typedef enum
{
    VISION_POSE_UNKNOWN = 0U,
    VISION_POSE_SEARCH = 1U,
    VISION_POSE_CLOSEUP = 2U
} vision_pose_id_t;

typedef enum
{
    VISION_STATUS_OK = 0U,
    VISION_STATUS_CAMERA_ERR = 1U,
    VISION_STATUS_INFER_ERR = 2U,
    VISION_STATUS_NOT_READY = 3U
} vision_device_status_t;

typedef enum
{
    VISION_ACK_OK = 0U,
    VISION_ACK_INVALID_ARG = 1U
} vision_ack_result_t;

typedef enum
{
    VISION_PARSE_NONE = 0,
    VISION_PARSE_OK,
    VISION_PARSE_ERR_VERSION,
    VISION_PARSE_ERR_MSG_TYPE,
    VISION_PARSE_ERR_LENGTH,
    VISION_PARSE_ERR_CRC,
    VISION_PARSE_ERR_SEMANTIC
} vision_parse_status_t;

typedef struct
{
    uint8_t class_id;
    uint8_t track_id;
    uint16_t score_permille;
    uint16_t cx;
    uint16_t cy;
    uint16_t w;
    uint16_t h;
} vision_target_t;

typedef struct
{
    uint8_t model_ver;
    uint8_t num_classes;
    uint8_t max_targets;
    uint8_t calib_ver;
    uint16_t img_w;
    uint16_t img_h;
    uint32_t uptime_ms;
} vision_hello_t;

typedef struct
{
    uint32_t capture_ms;
    uint16_t age_ms;
    uint16_t img_w;
    uint16_t img_h;
    uint8_t model_ver;
    uint8_t pose_id;
    uint8_t status;
    uint8_t target_count;
    uint16_t reserved;
    vision_target_t targets[VISION_MAX_TARGETS];
} vision_detection_t;

typedef struct
{
    uint8_t pose_id;
    uint8_t class_mask;
    uint16_t conf_permille;
    uint8_t opt_flags;
} vision_set_config_t;

typedef struct
{
    uint16_t acked_seq;
    uint8_t acked_type;
    uint8_t result_code;
} vision_ack_t;

typedef struct
{
    uint8_t version;
    uint8_t msg_type;
    uint8_t flags;
    uint8_t session_id;
    uint16_t seq;
    union
    {
        vision_hello_t hello;
        vision_detection_t detection;
        vision_set_config_t set_config;
        vision_ack_t ack;
    } payload;
} vision_frame_t;

typedef struct
{
    uint8_t buffer[VISION_MAX_WIRE_FRAME];
    uint16_t length;
    uint16_t expected_total;
} vision_parser_t;

/* CRC-16/CCITT-FALSE：poly=0x1021, init=0xFFFF, 无反转, 无异或。 */
uint16_t vision_crc16_ccitt(const uint8_t *data, size_t length);

void vision_parser_init(vision_parser_t *parser);
void vision_parser_reset(vision_parser_t *parser);

/* 逐字节流式解析；返回 VISION_PARSE_OK 时 out_frame 有效。 */
vision_parse_status_t vision_parser_feed(vision_parser_t *parser, uint8_t byte,
                                         vision_frame_t *out_frame);

/* 在 feed 返回非 NONE 状态（尤其是错误重同步）后继续吐出缓冲中已到达的完整内嵌帧。 */
vision_parse_status_t vision_parser_drain(vision_parser_t *parser, vision_frame_t *out_frame);

/* 帧编码函数（返回写入字节数；参数非法或容量不足返回 0）。 */
size_t vision_encode_hello(uint8_t session_id, uint16_t seq, uint8_t flags,
                           const vision_hello_t *hello, uint8_t *out_buf, size_t capacity);
size_t vision_encode_detection(uint8_t session_id, uint16_t seq, uint8_t flags,
                               const vision_detection_t *det, uint8_t *out_buf, size_t capacity);
size_t vision_encode_set_config(uint8_t session_id, uint16_t seq, uint8_t flags,
                                const vision_set_config_t *cfg, uint8_t *out_buf, size_t capacity);
size_t vision_encode_ack(uint8_t session_id, uint16_t seq, uint8_t flags,
                         const vision_ack_t *ack, uint8_t *out_buf, size_t capacity);

const char *vision_class_name(uint8_t class_id);

#endif
