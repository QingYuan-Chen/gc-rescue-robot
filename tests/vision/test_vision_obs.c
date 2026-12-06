#include "config/vision_config.h"
#include "perception/vision_obs.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static unsigned critical;

void test_enter(void) { critical++; }
void test_exit(void) { assert(critical != 0U); critical--; }

static vision_frame_t make_det_frame(uint8_t session_id, uint16_t seq, uint16_t age_ms,
                                     uint8_t status, uint8_t target_count)
{
    vision_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.version = VISION_PROTO_VERSION;
    frame.msg_type = VISION_MSG_DETECTION;
    frame.session_id = session_id;
    frame.seq = seq;
    frame.payload.detection.age_ms = age_ms;
    frame.payload.detection.img_w = 640U;
    frame.payload.detection.img_h = 480U;
    frame.payload.detection.model_ver = VISION_MODEL_VER_STAGE6_YOLO11N;
    frame.payload.detection.pose_id = VISION_POSE_SEARCH;
    frame.payload.detection.status = status;
    frame.payload.detection.target_count = target_count;
    for (uint8_t i = 0U; i < target_count; i++)
    {
        frame.payload.detection.targets[i] = (vision_target_t){
            .class_id = (uint8_t)(i % VISION_CLASS_COUNT),
            .score_permille = 800U,
            .cx = 320U,
            .cy = 240U,
            .w = 40U,
            .h = 40U
        };
    }
    return frame;
}

int main(void)
{
    vision_obs_init();

    /* 初始状态必须为 NEVER_SEEN 且 fresh=false。 */
    vision_snapshot_t snap;
    vision_obs_get_snapshot(100U, &snap);
    assert(snap.link_state == VISION_LINK_NEVER_SEEN);
    assert(!snap.fresh);

    /* 收到有效双目标帧。 */
    vision_frame_t f1 = make_det_frame(0x10U, 65534U, 35U, VISION_STATUS_OK, 2U);
    assert(vision_obs_on_frame(1000U, &f1));
    vision_obs_get_snapshot(1020U, &snap);
    assert(snap.link_state == VISION_LINK_OK_TARGETS);
    assert(snap.fresh);
    assert(snap.obs_age_ms == 35U + VISION_UART_WIRE_DELAY_MS + 20U);
    assert(snap.detection.target_count == 2U);

    /* 重复帧与旧帧必须被拒绝。 */
    assert(!vision_obs_on_frame(1030U, &f1));
    vision_frame_t f_old = make_det_frame(0x10U, 65533U, 30U, VISION_STATUS_OK, 1U);
    assert(!vision_obs_on_frame(1035U, &f_old));

    /* 序号跨 65535 -> 0 回绕并跳 1 帧（65534 -> 0，丢 65535）。 */
    vision_frame_t f_wrap = make_det_frame(0x10U, 0U, 25U, VISION_STATUS_OK, 0U);
    assert(vision_obs_on_frame(1060U, &f_wrap));
    vision_obs_get_snapshot(1070U, &snap);
    assert(snap.link_state == VISION_LINK_OK_EMPTY);
    assert(snap.fresh);

    /* 观测年龄超 300ms 变为不新鲜，超 500ms 变为 TIMEOUT。 */
    vision_obs_get_snapshot(1400U, &snap);
    assert(snap.link_state == VISION_LINK_OK_EMPTY);
    assert(!snap.fresh);
    vision_obs_get_snapshot(1600U, &snap);
    assert(snap.link_state == VISION_LINK_TIMEOUT);
    assert(!snap.fresh);

    /* MaixCAM 重启（session_id 变化）自动重置序号窗口并计数。 */
    vision_frame_t f_reboot = make_det_frame(0x22U, 0U, 10U, VISION_STATUS_CAMERA_ERR, 0U);
    assert(vision_obs_on_frame(0xFFFFFFF0U, &f_reboot));
    /* 同时验证 uint32_t tick 跨 0xFFFFFFFF 回绕的年龄计算。 */
    vision_obs_get_snapshot(0x00000010U, &snap);
    assert(snap.link_state == VISION_LINK_DEVICE_FAULT);
    assert(!snap.fresh);
    assert(snap.rx_elapsed_ms == 0x20U);

    vision_obs_on_parse_error(VISION_PARSE_ERR_CRC);
    vision_obs_on_parse_error(VISION_PARSE_ERR_SEMANTIC);

    vision_stats_t stats;
    vision_obs_get_stats(&stats);
    assert(stats.valid_det_frames == 3U);
    assert(stats.empty_frames == 1U);
    assert(stats.device_fault_frames == 1U);
    assert(stats.dup_frames == 1U);
    assert(stats.stale_frames == 1U);
    assert(stats.dropped_frames == 1U);
    assert(stats.session_reboots == 1U);
    assert(stats.crc_errors == 1U);
    assert(stats.semantic_errors == 1U);

    /* 跨任务抢占致 now_ms < rx_ms 时不得下溢为 TIMEOUT；同 session_id 超断流窗口后 seq 归零应自动重同步。 */
    vision_frame_t f_now = make_det_frame(0x33U, 100U, 20U, VISION_STATUS_OK, 1U);
    assert(vision_obs_on_frame(2000U, &f_now));
    vision_obs_get_snapshot(1998U, &snap);
    assert(snap.link_state == VISION_LINK_OK_TARGETS && snap.fresh && snap.rx_elapsed_ms == 0U);

    vision_frame_t f_same_sid_reboot = make_det_frame(0x33U, 0U, 15U, VISION_STATUS_OK, 1U);
    assert(vision_obs_on_frame(2600U, &f_same_sid_reboot));
    vision_obs_get_snapshot(2610U, &snap);
    assert(snap.link_state == VISION_LINK_OK_TARGETS && snap.fresh && snap.seq == 0U);

    /* P1-10 回归：会话 16 收到检测帧后收到会话 17 HELLO，必须清空旧会话缓存等待新会话首个检测帧。 */
    vision_frame_t f_s16 = make_det_frame(16U, 10U, 20U, VISION_STATUS_OK, 1U);
    assert(vision_obs_on_frame(3000U, &f_s16));
    vision_obs_get_snapshot(3020U, &snap);
    assert(snap.link_state == VISION_LINK_OK_TARGETS && snap.fresh && snap.session_id == 16U);

    vision_frame_t f_s17_hello;
    memset(&f_s17_hello, 0, sizeof(f_s17_hello));
    f_s17_hello.version = VISION_PROTO_VERSION;
    f_s17_hello.msg_type = VISION_MSG_HELLO;
    f_s17_hello.session_id = 17U;
    f_s17_hello.seq = 0U;
    f_s17_hello.payload.hello.uptime_ms = 50U;
    assert(vision_obs_on_frame(3040U, &f_s17_hello));
    vision_obs_get_snapshot(3050U, &snap);
    assert(snap.link_state == VISION_LINK_NEVER_SEEN && !snap.fresh);
    assert(vision_obs_is_stale_or_fault(&snap, VISION_FRAME_TIMEOUT_MS));

    vision_frame_t f_s17_det = make_det_frame(17U, 1U, 20U, VISION_STATUS_OK, 1U);
    assert(vision_obs_on_frame(3080U, &f_s17_det));
    vision_obs_get_snapshot(3090U, &snap);
    assert(snap.link_state == VISION_LINK_OK_TARGETS && snap.fresh && snap.session_id == 17U);
    assert(!vision_obs_is_stale_or_fault(&snap, VISION_FRAME_TIMEOUT_MS));

    /* 同 session_id 下 HELLO.uptime_ms 回退同样清空旧检测缓存。 */
    f_s17_hello.seq = 2U;
    f_s17_hello.payload.hello.uptime_ms = 10U;
    assert(vision_obs_on_frame(3100U, &f_s17_hello));
    vision_obs_get_snapshot(3110U, &snap);
    assert(snap.link_state == VISION_LINK_NEVER_SEEN && !snap.fresh);

    /* P0-3 回归：持续收到 age_ms=350 的过期帧时 fresh_elapsed_ms 持续累积，超过门限判为失鲜故障；
     * 新鲜空帧仍刷新新鲜时标并判为非故障。 */
    vision_frame_t f_ok = make_det_frame(18U, 1U, 20U, VISION_STATUS_OK, 1U);
    assert(vision_obs_on_frame(4000U, &f_ok));
    for (uint16_t k = 1U; k <= 15U; k++)
    {
        vision_frame_t f_stale = make_det_frame(18U, (uint16_t)(1U + k), 350U, VISION_STATUS_OK, 1U);
        assert(vision_obs_on_frame(4000U + (uint32_t)k * 40U, &f_stale));
    }
    vision_obs_get_snapshot(4520U, &snap);
    assert(snap.link_state == VISION_LINK_OK_TARGETS && !snap.fresh);
    assert(snap.fresh_elapsed_ms == 520U);
    assert(vision_obs_is_stale_or_fault(&snap, VISION_FRAME_TIMEOUT_MS));

    vision_frame_t f_empty_fresh = make_det_frame(18U, 20U, 20U, VISION_STATUS_OK, 0U);
    assert(vision_obs_on_frame(4600U, &f_empty_fresh));
    vision_obs_get_snapshot(4620U, &snap);
    assert(snap.link_state == VISION_LINK_OK_EMPTY && snap.fresh);
    assert(!vision_obs_is_stale_or_fault(&snap, VISION_FRAME_TIMEOUT_MS));

    assert(critical == 0U);

    puts("PASS: vision observation snapshot, seq wrap, reboot, fault and timeout");
    return 0;
}
