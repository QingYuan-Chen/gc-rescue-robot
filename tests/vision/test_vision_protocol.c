#include "protocol/vision_protocol.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static vision_parse_status_t feed_stream(vision_parser_t *parser, const uint8_t *data, size_t len,
                                         vision_frame_t *out_frame, unsigned *ok_count,
                                         unsigned *err_count)
{
    vision_parse_status_t last = VISION_PARSE_NONE;
    for (size_t i = 0U; i < len; i++)
    {
        vision_parse_status_t st = vision_parser_feed(parser, data[i], out_frame);
        while (st != VISION_PARSE_NONE)
        {
            if (st == VISION_PARSE_OK)
            {
                (*ok_count)++;
                last = st;
            }
            else
            {
                (*err_count)++;
                last = st;
            }
            st = vision_parser_drain(parser, out_frame);
        }
    }
    return last;
}

static void test_crc16_known_vector(void)
{
    const uint8_t sample[] = "123456789";
    assert(vision_crc16_ccitt(sample, 9U) == 0x29B1U);
}

static void test_golden_vectors(void)
{
    /* 与 Python protocol.py 完全一致的 Golden 向量 A（单目标 40B）与 B（零目标 28B）。 */
    static const uint8_t golden_one[40] = {
        0xAAU, 0x55U, 0x01U, 0x02U, 0x00U, 0x42U, 0x01U, 0x00U, 0x1CU, 0x00U,
        0x10U, 0x27U, 0x00U, 0x00U, 0x20U, 0x00U, 0x80U, 0x02U, 0xE0U, 0x01U,
        0x06U, 0x01U, 0x00U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U, 0xB1U, 0x03U,
        0x40U, 0x01U, 0x04U, 0x01U, 0x40U, 0x00U, 0x3AU, 0x00U, 0x00U, 0xA8U
    };
    static const uint8_t golden_zero[28] = {
        0xAAU, 0x55U, 0x01U, 0x02U, 0x00U, 0x42U, 0x02U, 0x00U, 0x10U, 0x00U,
        0x38U, 0x27U, 0x00U, 0x00U, 0x1CU, 0x00U, 0x80U, 0x02U, 0xE0U, 0x01U,
        0x06U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U, 0x32U, 0x56U
    };

    vision_parser_t parser;
    vision_frame_t frame;
    vision_parser_init(&parser);

    unsigned ok = 0U, err = 0U;
    assert(feed_stream(&parser, golden_one, sizeof(golden_one), &frame, &ok, &err) == VISION_PARSE_OK);
    assert(ok == 1U && err == 0U);
    assert(frame.msg_type == VISION_MSG_DETECTION);
    assert(frame.session_id == 0x42U && frame.seq == 1U);
    assert(frame.payload.detection.capture_ms == 10000U);
    assert(frame.payload.detection.age_ms == 32U);
    assert(frame.payload.detection.img_w == 640U && frame.payload.detection.img_h == 480U);
    assert(frame.payload.detection.target_count == 1U);
    assert(frame.payload.detection.targets[0].class_id == VISION_CLASS_GREEN_CUBE);
    assert(frame.payload.detection.targets[0].score_permille == 945U);
    assert(frame.payload.detection.targets[0].cx == 320U);
    assert(frame.payload.detection.targets[0].cy == 260U);
    assert(frame.payload.detection.targets[0].w == 64U);
    assert(frame.payload.detection.targets[0].h == 58U);

    uint8_t reencoded[VISION_MAX_WIRE_FRAME];
    const size_t enc_len = vision_encode_detection(0x42U, 1U, VISION_FLAG_NONE,
                                                   &frame.payload.detection,
                                                   reencoded, sizeof(reencoded));
    assert(enc_len == sizeof(golden_one));
    assert(memcmp(reencoded, golden_one, sizeof(golden_one)) == 0);

    ok = 0U;
    err = 0U;
    assert(feed_stream(&parser, golden_zero, sizeof(golden_zero), &frame, &ok, &err) == VISION_PARSE_OK);
    assert(ok == 1U && err == 0U);
    assert(frame.seq == 2U && frame.payload.detection.target_count == 0U);
}

static void test_max_24_targets_and_resync(void)
{
    vision_detection_t det;
    memset(&det, 0, sizeof(det));
    det.capture_ms = 54321U;
    det.age_ms = 41U;
    det.img_w = 640U;
    det.img_h = 480U;
    det.model_ver = VISION_MODEL_VER_STAGE6_YOLO11N;
    det.pose_id = VISION_POSE_CLOSEUP;
    det.status = VISION_STATUS_OK;
    det.target_count = VISION_MAX_TARGETS;
    for (uint8_t i = 0U; i < VISION_MAX_TARGETS; i++)
    {
        det.targets[i].class_id = (uint8_t)(i % VISION_CLASS_COUNT);
        det.targets[i].track_id = (uint8_t)(i + 1U);
        det.targets[i].score_permille = (uint16_t)(990U - i * 10U);
        det.targets[i].cx = (uint16_t)(20U + i * 24U);
        det.targets[i].cy = (uint16_t)(30U + i * 15U);
        det.targets[i].w = 32U;
        det.targets[i].h = 28U;
    }

    uint8_t wire[VISION_MAX_WIRE_FRAME];
    const size_t wire_len = vision_encode_detection(0x19U, 65535U, VISION_FLAG_TRUNCATED,
                                                    &det, wire, sizeof(wire));
    assert(wire_len == 316U);

    /* 构造前导噪声 + 假帧头（坏版本）紧跟真实 24 目标帧，验证滑动重同步不丢真帧。 */
    uint8_t noisy[400];
    size_t pos = 0U;
    noisy[pos++] = 0x12U;
    noisy[pos++] = 0xAAU;
    noisy[pos++] = 0xAAU;
    noisy[pos++] = 0x55U;
    noisy[pos++] = 0x99U; /* 坏版本 */
    noisy[pos++] = 0x02U;
    noisy[pos++] = 0x00U;
    noisy[pos++] = 0x00U;
    memcpy(&noisy[pos], wire, wire_len);
    pos += wire_len;

    vision_parser_t parser;
    vision_frame_t frame;
    vision_parser_init(&parser);
    unsigned ok = 0U, err = 0U;
    assert(feed_stream(&parser, noisy, pos, &frame, &ok, &err) == VISION_PARSE_OK);
    assert(ok == 1U && err == 1U);
    assert(frame.seq == 65535U);
    assert((frame.flags & VISION_FLAG_TRUNCATED) != 0U);
    assert(frame.payload.detection.target_count == 24U);
    assert(frame.payload.detection.targets[23].track_id == 24U);
    assert(frame.payload.detection.targets[23].cx == 20U + 23U * 24U);

    /* 假帧头（合法版本/类型但声明 payload_len=64）后紧跟两帧完整真实帧：坏 CRC 重同步必须完整吐出两帧且不丢包。 */
    vision_detection_t det_small;
    memset(&det_small, 0, sizeof(det_small));
    det_small.img_w = 640U;
    det_small.img_h = 480U;
    det_small.model_ver = 6U;
    det_small.pose_id = VISION_POSE_SEARCH;
    det_small.status = VISION_STATUS_OK;
    det_small.target_count = 0U;

    uint8_t real1[64], real2[64];
    const size_t r1_len = vision_encode_detection(0x42U, 101U, 0U, &det_small, real1, sizeof(real1));
    const size_t r2_len = vision_encode_detection(0x42U, 102U, 0U, &det_small, real2, sizeof(real2));
    assert(r1_len == 28U && r2_len == 28U);

    uint8_t embedded[128];
    size_t epos = 0U;
    /* 10 B 假帧头声明 payload_len=64（总长 76 B > 10 + 28 + 28 = 66 B，再补 10 B 尾噪）。 */
    const uint8_t fake_hdr[10] = {0xAAU, 0x55U, 0x01U, 0x02U, 0x00U, 0x00U, 0x00U, 0x00U, 0x40U, 0x00U};
    memcpy(&embedded[epos], fake_hdr, sizeof(fake_hdr));
    epos += sizeof(fake_hdr);
    memcpy(&embedded[epos], real1, r1_len);
    epos += r1_len;
    memcpy(&embedded[epos], real2, r2_len);
    epos += r2_len;
    for (unsigned k = 0U; k < 10U; k++) { embedded[epos++] = 0x33U; }

    vision_parser_init(&parser);
    uint16_t got_seqs[4] = {0};
    unsigned got_n = 0U;
    unsigned emb_errs = 0U;
    for (size_t i = 0U; i < epos; i++)
    {
        vision_parse_status_t st = vision_parser_feed(&parser, embedded[i], &frame);
        while (st != VISION_PARSE_NONE)
        {
            if (st == VISION_PARSE_OK)
            {
                assert(got_n < 4U);
                got_seqs[got_n++] = frame.seq;
            }
            else
            {
                emb_errs++;
            }
            st = vision_parser_drain(&parser, &frame);
        }
    }
    assert(emb_errs == 1U && got_n == 2U && got_seqs[0] == 101U && got_seqs[1] == 102U);
}

static void test_error_rejections(void)
{
    vision_parser_t parser;
    vision_frame_t frame;
    vision_parser_init(&parser);

    /* 坏 CRC 拒绝。 */
    vision_hello_t hello = {
        .model_ver = 6U, .num_classes = 7U, .max_targets = 24U,
        .calib_ver = 0U, .img_w = 640U, .img_h = 480U, .uptime_ms = 1234U
    };
    uint8_t buf[64];
    const size_t len = vision_encode_hello(0x05U, 10U, VISION_FLAG_NONE, &hello, buf, sizeof(buf));
    assert(len == 24U);
    buf[len - 1U] ^= 0x01U;
    unsigned ok = 0U, err = 0U;
    assert(feed_stream(&parser, buf, len, &frame, &ok, &err) == VISION_PARSE_ERR_CRC);
    assert(ok == 0U && err == 1U);

    /* 越界长度拒绝（payload_len = 321 > 320）。 */
    const uint8_t bad_len[10] = {0xAAU, 0x55U, 0x01U, 0x02U, 0x00U, 0x05U, 0x01U, 0x00U, 0x41U, 0x01U};
    ok = 0U;
    err = 0U;
    assert(feed_stream(&parser, bad_len, sizeof(bad_len), &frame, &ok, &err) == VISION_PARSE_ERR_LENGTH);

    /* 合法 CRC 但目标像素坐标越界（cx = 640 >= img_w）拒绝。 */
    vision_detection_t det;
    memset(&det, 0, sizeof(det));
    det.img_w = 640U;
    det.img_h = 480U;
    det.target_count = 1U;
    det.targets[0] = (vision_target_t){.class_id = 0U, .score_permille = 500U, .cx = 10U, .cy = 10U, .w = 10U, .h = 10U};
    const size_t dlen = vision_encode_detection(0x05U, 11U, 0U, &det, buf, sizeof(buf));
    assert(dlen == 40U);
    /* 篡改 cx 为 640 (0x0280) 并重算 CRC，应触发语义错误而非 CRC 错误。 */
    buf[10U + 16U + 4U] = 0x80U;
    buf[10U + 16U + 5U] = 0x02U;
    const uint16_t crc = vision_crc16_ccitt(&buf[2], dlen - 4U);
    buf[dlen - 2U] = (uint8_t)(crc & 0xFFU);
    buf[dlen - 1U] = (uint8_t)((crc >> 8U) & 0xFFU);
    ok = 0U;
    err = 0U;
    assert(feed_stream(&parser, buf, dlen, &frame, &ok, &err) == VISION_PARSE_ERR_SEMANTIC);

    /* SET_CONFIG 与 ACK 编解码回环。 */
    const vision_set_config_t cfg = {
        .pose_id = VISION_POSE_SEARCH,
        .class_mask = 0x0FU,
        .conf_permille = 400U,
        .opt_flags = VISION_OPT_FLAG_HUD_UPDATE | VISION_OPT_FLAG_HUD_ENABLE
    };
    const size_t clen = vision_encode_set_config(0x80U, 7U, VISION_FLAG_NEED_ACK, &cfg, buf, sizeof(buf));
    assert(clen == 20U);
    ok = 0U;
    err = 0U;
    assert(feed_stream(&parser, buf, clen, &frame, &ok, &err) == VISION_PARSE_OK);
    assert(frame.msg_type == VISION_MSG_SET_CONFIG);
    assert(frame.payload.set_config.pose_id == VISION_POSE_SEARCH);
    assert(frame.payload.set_config.class_mask == 0x0FU);
    assert(frame.payload.set_config.conf_permille == 400U);

    const vision_ack_t ack = {.acked_seq = 7U, .acked_type = VISION_MSG_SET_CONFIG, .result_code = VISION_ACK_OK};
    const size_t alen = vision_encode_ack(0x42U, 99U, 0U, &ack, buf, sizeof(buf));
    assert(alen == 16U);
    ok = 0U;
    err = 0U;
    assert(feed_stream(&parser, buf, alen, &frame, &ok, &err) == VISION_PARSE_OK);
    assert(frame.msg_type == VISION_MSG_ACK && frame.payload.ack.acked_seq == 7U);
}

int main(void)
{
    test_crc16_known_vector();
    test_golden_vectors();
    test_max_24_targets_and_resync();
    test_error_rejections();
    assert(strcmp(vision_class_name(0U), "green_cube") == 0);
    assert(strcmp(vision_class_name(6U), "base_divider") == 0);
    assert(strcmp(vision_class_name(7U), "unknown") == 0);
    puts("PASS: vision protocol CRC16, golden vectors, 24 targets, resync and rejections");
    return 0;
}
