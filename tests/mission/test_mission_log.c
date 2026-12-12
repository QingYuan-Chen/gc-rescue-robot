#include "debug/mission_log.h"
#include "runtime/motion_history.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static unsigned critical_depth;
static mode_ui_status_t stub_ui;
static mission_match_status_t stub_match;
static mission_opening_status_t stub_opening;
static approach_p0_status_t stub_approach;
static capture_p1_status_t stub_capture;
static mission_deliver_status_t stub_deliver;
static bool stub_anchor_valid;
static float stub_anchor_rad;

static char emit_buf[32768];
static size_t emit_len;
static unsigned emit_lines;

void test_enter(void) { critical_depth++; }
void test_exit(void)
{
    assert(critical_depth != 0U);
    critical_depth--;
}

void mode_ui_get_status(mode_ui_status_t *status) { *status = stub_ui; }
void mission_match_get_status(mission_match_status_t *out) { *out = stub_match; }
void mission_opening_get_status(mission_opening_status_t *out) { *out = stub_opening; }
void approach_p0_get_status(approach_p0_status_t *out) { *out = stub_approach; }
void capture_p1_get_status(capture_p1_status_t *out) { *out = stub_capture; }
void mission_deliver_get_status(mission_deliver_status_t *out) { *out = stub_deliver; }

bool motion_history_get_base_yaw_anchor(float *out_yaw_rad, float *out_last_corr_deg,
                                        uint32_t *out_updated_ms)
{
    if (out_last_corr_deg != NULL) { *out_last_corr_deg = 0.0f; }
    if (out_updated_ms != NULL) { *out_updated_ms = 0U; }
    if (!stub_anchor_valid)
    {
        return false;
    }
    if (out_yaw_rad != NULL)
    {
        *out_yaw_rad = stub_anchor_rad;
    }
    return true;
}

const char *mode_ui_state_name(robot_ui_state_t s)
{
    switch (s)
    {
    case ROBOT_UI_ARMED: return "ARMED";
    case ROBOT_UI_RUNNING: return "RUN";
    default: return "CFG";
    }
}

const char *mode_ui_corner_name(robot_start_corner_t c)
{
    switch (c)
    {
    case ROBOT_CORNER_S1: return "S1";
    case ROBOT_CORNER_S2: return "S2";
    case ROBOT_CORNER_S3: return "S3";
    case ROBOT_CORNER_S4: return "S4";
    default: return "AUTO";
    }
}

const char *mission_match_state_name(mission_match_state_t s)
{
    switch (s)
    {
    case MATCH_OPENING: return "OPENING";
    case MATCH_OBS_CONFIRM: return "OBS_CONF";
    case MATCH_SCAN_FIELD: return "SCAN_FLD";
    case MATCH_APPROACH: return "APPROACH";
    case MATCH_CAPTURE: return "CAPTURE";
    case MATCH_DELIVER: return "DELIVER";
    case MATCH_UNSTICK: return "UNSTICK";
    case MATCH_FINISH: return "FINISH";
    default: return "IDLE";
    }
}

const char *mission_match_result_name(mission_match_result_t r)
{
    switch (r)
    {
    case MATCH_RES_TIME_UP: return "TIME_UP";
    case MATCH_RES_ABORTED: return "ABORTED";
    case MATCH_RES_FAULT: return "FAULT";
    default: return "NONE";
    }
}

const char *mission_pick_kind_name(mission_pick_kind_t k)
{
    switch (k)
    {
    case MISSION_PICK_ORANGE_SINGLE: return "O1";
    case MISSION_PICK_GREEN_GREEN: return "G2";
    case MISSION_PICK_GREEN_BLACK: return "GK";
    case MISSION_PICK_BLACK_BLACK: return "K2";
    case MISSION_PICK_BLACK_SINGLE: return "K1";
    case MISSION_PICK_GREEN_SINGLE: return "G1";
    default: return "NONE";
    }
}

const char *mission_opening_state_name(mission_opening_state_t s)
{
    switch (s)
    {
    case OPENING_DEPART_BUMPS: return "DEPART_BUMPS";
    case OPENING_TO_CENTER: return "TO_CENTER";
    case OPENING_WAIT_OBS_STOP: return "WAIT_OBS";
    case OPENING_DELIVER: return "DELIVER";
    default: return "IDLE";
    }
}

const char *mission_opening_result_name(mission_opening_result_t r)
{
    switch (r)
    {
    case OPENING_RES_UNLOCKED: return "UNLOCKED";
    case OPENING_RES_ABORTED: return "ABORTED";
    case OPENING_RES_CHASSIS_ERR: return "CHASSIS_ERR";
    default: return "NONE";
    }
}

const char *approach_p0_state_name(approach_p0_state_t s)
{
    switch (s)
    {
    case APPROACH_P0_LOCKING: return "LOCKING";
    case APPROACH_P0_TURNING: return "TURNING";
    case APPROACH_P0_DRIVING: return "DRIVING";
    case APPROACH_P0_WAIT_STOP: return "WAIT_STOP";
    default: return "IDLE";
    }
}

const char *approach_p0_result_name(approach_p0_result_t r)
{
    switch (r)
    {
    case APPROACH_P0_RES_OK: return "OK";
    case APPROACH_P0_RES_BLUE_HAZARD: return "BLUE_HAZARD";
    case APPROACH_P0_RES_LOCK_TIMEOUT: return "LOCK_TIMEOUT";
    default: return "NONE";
    }
}

const char *capture_p1_state_name(capture_p1_state_t s)
{
    switch (s)
    {
    case CAPTURE_P1_OPEN_WAIT: return "OPEN_WAIT";
    case CAPTURE_P1_PRE_SCAN: return "PRE_SCAN";
    case CAPTURE_P1_FINAL_DRIVE: return "FINAL_DRIVE";
    case CAPTURE_P1_POST_VERIFY: return "POST_VERIFY";
    case CAPTURE_P1_REJECT_OPEN: return "REJECT_OPEN";
    default: return "IDLE";
    }
}

const char *capture_p1_result_name(capture_p1_result_t r)
{
    switch (r)
    {
    case CAPTURE_P1_RES_OK: return "OK";
    case CAPTURE_P1_RES_MIXED_REJECTED: return "MIXED_REJECTED";
    case CAPTURE_P1_RES_FIRST_TRIP_INVALID: return "FIRST_TRIP_INVALID";
    default: return "NONE";
    }
}

const char *capture_p1_load_name(capture_p1_load_type_t t)
{
    switch (t)
    {
    case CAPTURE_LOAD_SUPPLY: return "SUPPLY";
    case CAPTURE_LOAD_CASUALTY: return "CASUALTY";
    default: return "NONE";
    }
}

const char *mission_deliver_profile_name(mission_deliver_profile_t p)
{
    switch (p)
    {
    case DELIVER_PROFILE_PYRAMID: return "PYRAMID";
    case DELIVER_PROFILE_CASUALTY: return "CASUALTY";
    default: return "SUPPLY";
    }
}

const char *mission_deliver_state_name(mission_deliver_state_t s)
{
    switch (s)
    {
    case DELIVER_PREPARE: return "PREPARE";
    case DELIVER_ALIGN_DIVIDER: return "ALIGN_DIV";
    case DELIVER_SHIFT_TURN: return "SHIFT_TURN";
    case DELIVER_PUSHING: return "PUSHING";
    case DELIVER_PUSH_WAIT_STOP: return "PUSH_STOP";
    case DELIVER_VERIFY_DROP: return "VERIFY_DROP";
    case DELIVER_TURN_AWAY: return "TURN_AWAY";
    default: return "IDLE";
    }
}

const char *mission_deliver_result_name(mission_deliver_result_t r)
{
    switch (r)
    {
    case DELIVER_RES_OK: return "OK";
    case DELIVER_RES_VERIFY_FAILED: return "VERIFY_FAILED";
    case DELIVER_RES_BLUE_HAZARD: return "BLUE_HAZARD";
    default: return "NONE";
    }
}

static void reset_emit(void)
{
    emit_buf[0] = '\0';
    emit_len = 0U;
    emit_lines = 0U;
}

static void capture_emit(const char *text)
{
    const size_t n = strlen(text);
    assert(n < MISSION_LOG_LINE_MAX);
    if (emit_len + n < sizeof(emit_buf))
    {
        memcpy(emit_buf + emit_len, text, n + 1U);
        emit_len += n;
    }
    emit_lines++;
}

static void exec_cmd(const char *cmd)
{
    char buf[96];
    snprintf(buf, sizeof(buf), "%s", cmd);
    reset_emit();
    assert(mission_log_commands_execute(buf, capture_emit));
}

static void reset_all(void)
{
    memset(&stub_ui, 0, sizeof(stub_ui));
    memset(&stub_match, 0, sizeof(stub_match));
    memset(&stub_opening, 0, sizeof(stub_opening));
    memset(&stub_approach, 0, sizeof(stub_approach));
    memset(&stub_capture, 0, sizeof(stub_capture));
    memset(&stub_deliver, 0, sizeof(stub_deliver));
    stub_anchor_valid = false;
    stub_anchor_rad = 0.0f;
    mission_log_init();
}

static void test_six_modules_and_formatting(void)
{
    reset_all();
    stub_ui.mode = ROBOT_MODE_RED;
    stub_ui.corner = ROBOT_CORNER_S1;
    stub_ui.ui_state = ROBOT_UI_CONFIG;

    /* 1. 首次采样仅建立基线，不产生无意义的 IDLE->IDLE 记录；实时流默认关闭。 */
    mission_log_poll(1000U, true, true, 2.0f);
    mission_log_stats_t st;
    mission_log_get_stats(&st);
    assert(st.total_written == 0U && !st.stream_enabled && st.filter_mask == MISSION_LOG_MASK_ALL);

    /* 同态再采样不产生重复记录。 */
    mission_log_poll(1050U, true, true, 2.0f);
    mission_log_get_stats(&st);
    assert(st.total_written == 0U);

    /* 2. UI 武装 + 按键 LAUNCH + 运行态切换。 */
    stub_ui.ui_state = ROBOT_UI_ARMED;
    mission_log_poll(1500U, true, true, 2.0f);
    stub_ui.ui_state = ROBOT_UI_RUNNING;
    mission_log_record_ui_event(1750U, MODE_UI_EVT_LAUNCH, true, true, 2.0f);
    mission_log_poll(1750U, true, true, 2.0f);

    /* 3. MATCH & OPEN 启动与状态跳变。 */
    stub_anchor_valid = true;
    stub_anchor_rad = 135.0f / 57.2957795f;
    stub_match.state = MATCH_OPENING;
    stub_match.remaining_ms = 180000U;
    stub_opening.state = OPENING_DEPART_BUMPS;
    stub_opening.corner = ROBOT_CORNER_S1;
    mission_log_poll(1760U, true, true, 2.0f);

    stub_opening.state = OPENING_TO_CENTER;
    stub_opening.obs_stop_dist_mm = 512.0f;
    mission_log_poll(2560U, true, true, 3.0f);

    /* 4. APP 锁点 -> 转向 -> 结束 OK。 */
    stub_approach.state = APPROACH_P0_LOCKING;
    stub_approach.class_mask = 0x01U;
    stub_approach.cruise_v_mm_s = 500.0f;
    mission_log_poll(3000U, true, true, 3.0f);

    stub_approach.state = APPROACH_P0_TURNING;
    stub_approach.locked_class_id = 0U;
    stub_approach.locked_x_mm = 740.0f;
    stub_approach.locked_y_mm = -62.0f;
    stub_approach.planned_turn_deg = -4.8f;
    stub_approach.planned_drive_mm = 475.0f;
    mission_log_poll(3220U, true, true, 3.0f);

    stub_approach.state = APPROACH_P0_IDLE;
    stub_approach.result = APPROACH_P0_RES_OK;
    stub_approach.remaining_mm = 11.0f;
    mission_log_poll(4600U, true, true, 1.0f);

    /* 5. CAP 进爪复检 -> 混抓拒收。 */
    stub_capture.state = CAPTURE_P1_POST_VERIFY;
    stub_capture.first_trip = false;
    stub_capture.locked_x_mm = 212.0f;
    stub_capture.locked_y_mm = -14.0f;
    stub_capture.planned_drive_mm = 93.0f;
    stub_capture.align_retries = 1U;
    stub_capture.load = (capture_p1_load_t){
        .type = CAPTURE_LOAD_NONE, .green_count = 1U, .orange_count = 1U
    };
    mission_log_poll(5000U, true, true, 1.0f);

    stub_capture.state = CAPTURE_P1_IDLE;
    stub_capture.result = CAPTURE_P1_RES_MIXED_REJECTED;
    mission_log_poll(5360U, true, true, 1.0f);

    /* 6. DEL 对齐平移段 + 冲推复核段 + 完成回 IDLE。 */
    stub_deliver.state = DELIVER_ALIGN_DIVIDER;
    stub_deliver.profile = DELIVER_PROFILE_CASUALTY;
    stub_deliver.divider_x_mm = 530.0f;
    stub_deliver.divider_y_mm = -112.0f;
    stub_deliver.lateral_err_mm = 43.0f;
    stub_deliver.divider_rel_pos = 0.48f;
    stub_deliver.shift_retries = 1U;
    mission_log_poll(6000U, true, true, 1.0f);

    stub_deliver.state = DELIVER_PUSHING;
    stub_deliver.planned_trigger_mm = 275.0f;
    mission_log_poll(7200U, true, true, 0.0f);

    stub_deliver.state = DELIVER_IDLE;
    stub_deliver.result = DELIVER_RES_VERIFY_FAILED;
    stub_deliver.repush_count = 1U;
    stub_deliver.push_metrics = (chassis_push_metrics_t){
        .valid = true, .trigger_actual_mm = 278.0f, .slide_mm = 76.0f, .total_mm = 354.0f
    };
    stub_deliver.verify_in_slot_hits = 1U;
    stub_deliver.verify_residual_hits = 2U;
    mission_log_poll(8100U, true, true, 0.0f);

    /* 7. MATCH 收尾回 IDLE。 */
    stub_match.state = MATCH_IDLE;
    stub_match.result = MATCH_RES_TIME_UP;
    stub_match.remaining_ms = 0U;
    stub_match.trips_done = 5U;
    stub_match.est_score = 45U;
    stub_match.green_delivered = 2U;
    stub_match.black_delivered = 1U;
    stub_match.orange_delivered = 2U;
    mission_log_poll(9000U, true, true, 0.0f);

    exec_cmd("log dump");
    assert(strstr(emit_buf, "UI CFG->ARMED team=RED corner=S1 imu=1 vis=1 yaw=+2d") != NULL);
    assert(strstr(emit_buf, "UI EVT=LAUNCH st=RUN team=RED corner=S1 yaw=+2d") != NULL);
    assert(strstr(emit_buf, "OPEN DEPART_BUMPS->TO_CENTER") != NULL);
    assert(strstr(emit_buf, "+800ms OPEN DEPART_BUMPS->TO_CENTER") != NULL);
    assert(strstr(emit_buf, "APP LOCKING->TURNING mask=0x01 cls=0 x=740 y=-62 turn=-4.8d drv=475") != NULL);
    assert(strstr(emit_buf, "APP TURNING->IDLE res=OK") != NULL);
    assert(strstr(emit_buf, "CAP POST_VERIFY->IDLE res=MIXED_REJECTED load=NONE(g1,k0,o1,b0)") != NULL);
    assert(strstr(emit_buf, "DEL IDLE->ALIGN_DIV prof=CASUALTY div=530,-112 ey=43 r=48 sh=1") != NULL);
    assert(strstr(emit_buf, "DEL PUSHING->IDLE res=VERIFY_FAILED prof=CASUALTY") != NULL);
    assert(strstr(emit_buf, "act=278 sld=76 tot=354 in=1 rsd=2") != NULL);
    assert(strstr(emit_buf, "MATCH OPENING->IDLE res=TIME_UP rem=0s trips=5 score=45 g=2 k=1 o=2") != NULL);

    /* 模块过滤导出与条数限制（支持 count/mod 任意顺序）。 */
    exec_cmd("log dump del 2");
    assert(emit_lines == 3U); /* 2 条日志 + 1 条 OK 汇总 */
    assert(strstr(emit_buf, "DEL ALIGN_DIV->PUSHING") != NULL);
    assert(strstr(emit_buf, "DEL PUSHING->IDLE") != NULL);
    assert(strstr(emit_buf, "OK log dump count=2") != NULL);

    exec_cmd("log dump 1 cap");
    assert(emit_lines == 2U);
    assert(strstr(emit_buf, "CAP POST_VERIFY->IDLE") != NULL);
}

static void test_ring_overwrite_and_stream_peek_commit(void)
{
    reset_all();
    mission_log_poll(100U, true, true, 0.0f);

    /* 1. 实时流默认关闭：有新状态跳变也不吐流。 */
    stub_approach.state = APPROACH_P0_LOCKING;
    mission_log_poll(200U, true, true, 0.0f);
    char line[MISSION_LOG_LINE_MAX];
    uint32_t seq = 0U;
    assert(!mission_log_stream_peek(line, sizeof(line), &seq));

    /* 2. 开启实时流：自动对齐到最新序号，不回吐历史第 #0001 条。 */
    exec_cmd("log stream on");
    assert(strstr(emit_buf, "OK log stream on") != NULL);
    assert(!mission_log_stream_peek(line, sizeof(line), &seq));

    /* 3. 新事件写入后：peek 不 commit 时重复返回同一条（模拟串口忙重试防丢行）；commit 后推进。 */
    stub_approach.state = APPROACH_P0_TURNING;
    mission_log_poll(300U, true, true, 0.0f);
    stub_approach.state = APPROACH_P0_DRIVING;
    mission_log_poll(400U, true, true, 0.0f);

    assert(mission_log_stream_peek(line, sizeof(line), &seq));
    assert(seq == 2U && strstr(line, "#0002") != NULL);
    /* 未 commit 再 peek，仍返回 #0002。 */
    uint32_t seq_retry = 0U;
    assert(mission_log_stream_peek(line, sizeof(line), &seq_retry));
    assert(seq_retry == 2U);
    mission_log_stream_commit(seq_retry);

    assert(mission_log_stream_peek(line, sizeof(line), &seq));
    assert(seq == 3U && strstr(line, "#0003") != NULL);
    mission_log_stream_commit(seq);
    assert(!mission_log_stream_peek(line, sizeof(line), &seq));

    /* 4. 连续写入 300 条新事件（超出 256 环形容量）：验证覆写计数与滞后实时流自动追赶 sdrop。 */
    uint32_t t = 500U;
    for (unsigned i = 0U; i < 300U; i++)
    {
        stub_approach.state = (i % 2U == 0U) ? APPROACH_P0_WAIT_STOP : APPROACH_P0_DRIVING;
        t += 10U;
        mission_log_poll(t, true, true, 0.0f);
    }
    mission_log_stats_t st;
    mission_log_get_stats(&st);
    assert(st.total_written == 303U);
    assert(st.buffered == MISSION_LOG_CAPACITY);
    assert(st.overwritten == 303U - MISSION_LOG_CAPACITY);

    /* 最旧有效序号 = 303 - 256 + 1 = 48；原 stream_next_seq=4，应自动跳过 44 条并从 #0048 开始。 */
    assert(mission_log_stream_peek(line, sizeof(line), &seq));
    assert(seq == 48U);
    mission_log_get_stats(&st);
    assert(st.stream_dropped == 44U);

    /* 5. CLI 错误处理、mask 过滤与 clear 清空（保留观测基线不产生假跳变）。 */
    exec_cmd("log mask del");
    assert(strstr(emit_buf, "mask=0x20") != NULL);
    assert(!mission_log_stream_peek(line, sizeof(line), &seq));

    exec_cmd("log mask 0xFF");
    assert(strstr(emit_buf, "ERR log mask") != NULL);
    exec_cmd("log dump 999");
    assert(strstr(emit_buf, "ERR log dump") != NULL);
    exec_cmd("log stream invalid");
    assert(strstr(emit_buf, "ERR log stream") != NULL);

    exec_cmd("log clear");
    assert(strstr(emit_buf, "OK log cleared") != NULL);
    mission_log_get_stats(&st);
    assert(st.total_written == 0U && st.buffered == 0U && st.overwritten == 0U &&
           st.stream_dropped == 0U);
    /* 清空后以相同状态继续轮询不应产生假跳变。 */
    mission_log_poll(t + 10U, true, true, 0.0f);
    mission_log_get_stats(&st);
    assert(st.total_written == 0U);
}

static void test_max_formatted_line_length_safety(void)
{
    /* 最极限负数/大数/最长枚举名组合也必须严格小于 debug_uart sample_buffer (192 B)。 */
    mission_log_entry_t e;
    memset(&e, 0, sizeof(e));
    e.seq = 999999U;
    e.ts_ms = 99999999U;
    e.dwell_ms = 999999U;
    e.mod = MISSION_LOG_MOD_DELIVER;
    e.old_state = (uint8_t)DELIVER_VERIFY_DROP;
    e.new_state = (uint8_t)DELIVER_IDLE;
    e.result = (uint8_t)DELIVER_RES_VERIFY_FAILED;
    e.flags = (uint8_t)(((unsigned)DELIVER_PROFILE_CASUALTY << 4) | 0x0FU);
    e.u8[0] = 0xFFU;
    e.u8[1] = 255U;
    e.u8[2] = 0xFFU;
    for (unsigned i = 0U; i < 6U; i++) { e.v[i] = -32768; }

    char out[256];
    mission_log_format_entry(&e, out, sizeof(out));
    assert(strlen(out) < MISSION_LOG_LINE_MAX);
}

static void test_batch3_extended_log_fields(void)
{
    assert(sizeof(mission_log_entry_t) == 32U);
    mission_log_init();
    exec_cmd("log stream on");
    mission_log_snapshot_t snap;
    memset(&snap, 0, sizeof(snap));
    mission_log_poll_snapshot(100U, &snap);

    /* MATCH: active_conflict_clusters + last_scan_end_reason=FULL_360 */
    snap.match.state = MATCH_REPOSITION;
    snap.match.unlocked = true;
    snap.match.active_fail_spots = 2U;
    snap.match.active_conflict_clusters = 3U;
    snap.match.last_scan_end_reason = 1U;
    /* APPROACH: mid_hop_used=true */
    snap.approach.state = APPROACH_P0_IDLE;
    snap.approach.result = APPROACH_P0_RES_OK;
    snap.approach.mid_hop_used = true;
    /* CAPTURE: reject_stage=POST_VERIFY + reject_backed_out=true */
    snap.capture.state = CAPTURE_P1_IDLE;
    snap.capture.result = CAPTURE_P1_RES_MIXED_REJECTED;
    snap.capture.reject_stage = CAPTURE_P1_REJECT_POST_VERIFY;
    snap.capture.reject_backed_out = true;
    mission_log_poll_snapshot(200U, &snap);

    char line[MISSION_LOG_LINE_MAX];
    uint32_t seq = 0U;
    bool saw_match = false;
    bool saw_app = false;
    bool saw_cap = false;
    while (mission_log_stream_peek(line, sizeof(line), &seq))
    {
        if (strstr(line, "MATCH ") != NULL && strstr(line, "fsp=2 ccl=3 scan=360") != NULL)
        {
            saw_match = true;
        }
        if (strstr(line, "APP ") != NULL && strstr(line, "hop=1") != NULL)
        {
            saw_app = true;
        }
        if (strstr(line, "CAP ") != NULL && strstr(line, "stg=POST bk=1") != NULL)
        {
            saw_cap = true;
        }
        assert(strlen(line) < MISSION_LOG_LINE_MAX);
        mission_log_stream_commit(seq);
    }
    assert(saw_match && saw_app && saw_cap);
}

int main(void)
{
    test_six_modules_and_formatting();
    test_ring_overwrite_and_stream_peek_commit();
    test_max_formatted_line_length_safety();
    test_batch3_extended_log_fields();
    assert(critical_depth == 0U);
    puts("PASS: mission_log (6-module observer, 32B ring overwrite, peek/commit stream, CLI & length bound)");
    return 0;
}
