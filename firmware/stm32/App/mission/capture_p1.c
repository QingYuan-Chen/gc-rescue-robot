#include "capture_p1.h"

#include "bsp/servo.h"
#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "config/vision_config.h"
#include "mission/capture_p1_guard.h"
#include "mission/mission_common.h"
#include "mission/mission_select.h"
#include "perception/vision_geo.h"
#include "perception/vision_obs.h"
#include "runtime/chassis.h"
#include "runtime/heading.h"
#include "runtime/motion_history.h"
#include "runtime/wheel_io.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define CAPTURE_PRE_JUMP_MAX_MM 60.0f
#define CAPTURE_DRIVE_TIMEOUT_MS 2500U
#define CAPTURE_CLOSE_TIMEOUT_MS 1000U
#define CAPTURE_OPEN_TIMEOUT_MS 1000U
#define CAPTURE_SAME_OBJ_TOL_MM 18.0f
#define CAPTURE_DRIVE_SAME_OBJ_TOL_MM 35.0f

typedef struct
{
    capture_p1_status_t status;
    capture_p1_result_t pending_result;
    capture_p1_target_hint_t hint;
    bool hint_active;
    uint8_t hint_pair_miss_idx;
    uint8_t hint_pair_miss_count;
    bool saw_moving_before_pre;
    bool has_pre_stopped_gate;
    uint32_t pre_stopped_ms;
    bool abort_requested;
    bool wait_stop_abort;
    bool reject_need_back;
    bool align_waiting_stop;
    uint32_t align_stop_ms;
    uint32_t start_ms;
    mission_frame_tracker_t frame;
    float scan_x[MISSION_CAPTURE_PRE_FRAMES];
    float scan_y[MISSION_CAPTURE_PRE_FRAMES];
    uint8_t vote_green;
    uint8_t vote_black;
    uint8_t vote_orange;
    uint8_t vote_blue;
    uint8_t verify_green[MISSION_CAPTURE_VERIFY_FRAMES];
    uint8_t verify_black[MISSION_CAPTURE_VERIFY_FRAMES];
    uint8_t verify_orange[MISSION_CAPTURE_VERIFY_FRAMES];
    uint8_t blue_hit_frames;
    uint8_t pre_blue_hits;
    uint8_t pre_sweep_blue_hits;
    uint8_t pre_comp_hits;
    uint8_t drive_blue_hits;
    uint8_t drive_comp_hits;
} capture_p1_ctx_t;

static capture_p1_ring_config_t ring_cfg = {
    .ring_cx_mm = MISSION_CAPTURE_RING_CX_MM,
    .ring_cy_mm = MISSION_CAPTURE_RING_CY_MM,
    .ring_rx_mm = MISSION_CAPTURE_RING_RX_MM,
    .ring_ry_mm = MISSION_CAPTURE_RING_RY_MM,
    .blue_rx_mm = MISSION_CAPTURE_BLUE_RING_RX_MM,
    .blue_ry_mm = MISSION_CAPTURE_BLUE_RING_RY_MM
};

static capture_p1_ring_config_t default_ring_config(void)
{
    return (capture_p1_ring_config_t){
        .ring_cx_mm = MISSION_CAPTURE_RING_CX_MM,
        .ring_cy_mm = MISSION_CAPTURE_RING_CY_MM,
        .ring_rx_mm = MISSION_CAPTURE_RING_RX_MM,
        .ring_ry_mm = MISSION_CAPTURE_RING_RY_MM,
        .blue_rx_mm = MISSION_CAPTURE_BLUE_RING_RX_MM,
        .blue_ry_mm = MISSION_CAPTURE_BLUE_RING_RY_MM
    };
}

static bool ring_config_valid(const capture_p1_ring_config_t *c)
{
    if (c == NULL)
    {
        return false;
    }
    return isfinite(c->ring_cx_mm) && c->ring_cx_mm >= 80.0f && c->ring_cx_mm <= 160.0f &&
           isfinite(c->ring_cy_mm) && c->ring_cy_mm >= -30.0f && c->ring_cy_mm <= 30.0f &&
           isfinite(c->ring_rx_mm) && c->ring_rx_mm >= 15.0f && c->ring_rx_mm <= 70.0f &&
           isfinite(c->ring_ry_mm) && c->ring_ry_mm >= 25.0f && c->ring_ry_mm <= 80.0f &&
           isfinite(c->blue_rx_mm) && c->blue_rx_mm >= 15.0f && c->blue_rx_mm <= 70.0f &&
           isfinite(c->blue_ry_mm) && c->blue_ry_mm >= 25.0f && c->blue_ry_mm <= 80.0f &&
           (c->ring_cx_mm - c->blue_rx_mm) >= 40.0f &&
           (c->ring_cx_mm - c->ring_rx_mm) >= 40.0f;
}

static bool classify_unlocked_load(uint8_t g, uint8_t k, uint8_t o, capture_p1_load_t *out_load)
{
    if (o == 1U && g == 0U && k == 0U)
    {
        *out_load = (capture_p1_load_t){
            .type = CAPTURE_LOAD_CASUALTY,
            .orange_count = 1U
        };
        return true;
    }
    if (o == 0U && (uint8_t)(g + k) >= 1U && (uint8_t)(g + k) <= 2U)
    {
        *out_load = (capture_p1_load_t){
            .type = CAPTURE_LOAD_SUPPLY,
            .green_count = g,
            .black_count = k
        };
        return true;
    }
    return false;
}

static uint8_t median3_u8(uint8_t a, uint8_t b, uint8_t c)
{
    if (a > b) { const uint8_t t = a; a = b; b = t; }
    if (b > c) { const uint8_t t = b; b = c; c = t; }
    if (a > b) { const uint8_t t = a; a = b; b = t; }
    return b;
}

static capture_p1_ctx_t ctx;

/* 按 P0 静止终锁局域坐标交接至 P1 静止预检：
 * - 单块按类别与距离插值椭圆门限匹配；
 * - 天然双收按最小总误差 1-to-1 配对（i != j）并输出双块中点，连续 2 帧缺失同一成员而另一成员稳定时降级为单块；
 * - 里程计位姿无效时返回 pose_err=true，由调用方明确以 SCAN_TIMEOUT 退出而不退化为盲抓最近块。 */
static bool select_hinted_pre_target(const vision_snapshot_t *snap, const servo_status_t *servo,
                                     uint8_t class_mask, uint8_t *cls_out, float *x_out,
                                     float *y_out, bool *pose_err_out)
{
    *pose_err_out = false;
    float px = 0.0f;
    float py = 0.0f;
    float pyaw = 0.0f;
    if (!motion_history_get_local_pose(&px, &py, &pyaw))
    {
        *pose_err_out = true;
        return false;
    }

    const float c = cosf(pyaw);
    const float s = sinf(pyaw);
    float pred_x[2] = {0.0f, 0.0f};
    float pred_y[2] = {0.0f, 0.0f};
    const uint8_t mcount = ctx.hint.member_count;
    for (uint8_t m = 0U; m < mcount && m < 2U; m++)
    {
        const float dx = ctx.hint.local_x_mm[m] - px;
        const float dy = ctx.hint.local_y_mm[m] - py;
        pred_x[m] = dx * c + dy * s;
        pred_y[m] = -dx * s + dy * c;
    }

    const float t_interp = mission_clampf((ctx.hint.lock_range_mm - 600.0f) / 400.0f, 0.0f, 1.0f);
    const float gate_ax = 55.0f + 20.0f * t_interp;
    const float gate_ay = 45.0f + 3.0f * t_interp;

    const uint8_t count = snap->detection.target_count <= VISION_MAX_TARGETS
                              ? snap->detection.target_count
                              : VISION_MAX_TARGETS;
    uint8_t valid_n = 0U;
    uint8_t valid_cls[VISION_MAX_TARGETS];
    float valid_x[VISION_MAX_TARGETS];
    float valid_y[VISION_MAX_TARGETS];

    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *t = &snap->detection.targets[i];
        if (t->class_id > VISION_CLASS_BLACK_PYRAMID ||
            t->score_permille < VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE ||
            t->w == 0U || t->h == 0U)
        {
            continue;
        }
        const uint8_t bit = (uint8_t)(1U << t->class_id);
        if ((class_mask & bit) == 0U)
        {
            continue;
        }
        vision_geo_point_t pt;
        const vision_geo_status_t st = mission_select_project_unlocked_object(
            servo->gimbal_pose, snap->detection.img_w, snap->detection.img_h, t, &pt);
        if (!vision_geo_is_valid(st) || pt.x_mm < MISSION_CAPTURE_X_MIN_MM ||
            pt.x_mm > MISSION_CAPTURE_X_MAX_MM)
        {
            continue;
        }
        valid_cls[valid_n] = t->class_id;
        valid_x[valid_n] = pt.x_mm;
        valid_y[valid_n] = pt.y_mm;
        valid_n++;
    }

    if (mcount == 1U)
    {
        bool found = false;
        float best_e2 = 1.0e9f;
        uint8_t best_k = 0U;
        for (uint8_t k = 0U; k < valid_n; k++)
        {
            if (valid_cls[k] != ctx.hint.class_ids[0])
            {
                continue;
            }
            const float ex = (valid_x[k] - pred_x[0]) / gate_ax;
            const float ey = (valid_y[k] - pred_y[0]) / gate_ay;
            const float e2 = ex * ex + ey * ey;
            if (e2 <= 1.0f && (!found || e2 < best_e2))
            {
                found = true;
                best_e2 = e2;
                best_k = k;
            }
        }
        if (!found)
        {
            return false;
        }
        *cls_out = valid_cls[best_k];
        *x_out = valid_x[best_k];
        *y_out = valid_y[best_k];
        return true;
    }

    /* 2 成员天然双收：优先寻找最小总误差的 1-to-1 配对 (i != j)。 */
    bool pair_found = false;
    float best_pair_e2 = 1.0e9f;
    uint8_t best_i = 0U;
    uint8_t best_j = 0U;
    for (uint8_t i = 0U; i < valid_n; i++)
    {
        if (valid_cls[i] != ctx.hint.class_ids[0])
        {
            continue;
        }
        const float ex0 = (valid_x[i] - pred_x[0]) / gate_ax;
        const float ey0 = (valid_y[i] - pred_y[0]) / gate_ay;
        const float e2_0 = ex0 * ex0 + ey0 * ey0;
        if (e2_0 > 1.0f)
        {
            continue;
        }
        for (uint8_t j = 0U; j < valid_n; j++)
        {
            if (j == i || valid_cls[j] != ctx.hint.class_ids[1])
            {
                continue;
            }
            const float ex1 = (valid_x[j] - pred_x[1]) / gate_ax;
            const float ey1 = (valid_y[j] - pred_y[1]) / gate_ay;
            const float e2_1 = ex1 * ex1 + ey1 * ey1;
            if (e2_1 > 1.0f)
            {
                continue;
            }
            const float tot = e2_0 + e2_1;
            if (!pair_found || tot < best_pair_e2)
            {
                pair_found = true;
                best_pair_e2 = tot;
                best_i = i;
                best_j = j;
            }
        }
    }
    if (pair_found)
    {
        ctx.hint_pair_miss_idx = 0xFFU;
        ctx.hint_pair_miss_count = 0U;
        *cls_out = ctx.hint.class_ids[0];
        *x_out = 0.5f * (valid_x[best_i] + valid_x[best_j]);
        *y_out = 0.5f * (valid_y[best_i] + valid_y[best_j]);
        return true;
    }

    /* 未形成完整双收配对：检查是否仅单成员稳定命中，连续 2 帧缺同一成员才降级为单块并重跑预检。 */
    bool m_found[2] = {false, false};
    float m_e2[2] = {1.0e9f, 1.0e9f};
    uint8_t m_k[2] = {0U, 0U};
    for (uint8_t m = 0U; m < 2U; m++)
    {
        for (uint8_t k = 0U; k < valid_n; k++)
        {
            if (valid_cls[k] != ctx.hint.class_ids[m])
            {
                continue;
            }
            const float ex = (valid_x[k] - pred_x[m]) / gate_ax;
            const float ey = (valid_y[k] - pred_y[m]) / gate_ay;
            const float e2 = ex * ex + ey * ey;
            if (e2 <= 1.0f && (!m_found[m] || e2 < m_e2[m]))
            {
                m_found[m] = true;
                m_e2[m] = e2;
                m_k[m] = k;
            }
        }
    }
    if (m_found[0] && m_found[1] && m_k[0] == m_k[1])
    {
        if (m_e2[0] <= m_e2[1])
        {
            m_found[1] = false;
        }
        else
        {
            m_found[0] = false;
        }
    }
    if (m_found[0] != m_found[1])
    {
        const uint8_t ok_m = m_found[0] ? 0U : 1U;
        const uint8_t miss_m = (uint8_t)(1U - ok_m);
        if (ctx.hint_pair_miss_idx == miss_m)
        {
            ctx.hint_pair_miss_count++;
        }
        else
        {
            ctx.hint_pair_miss_idx = miss_m;
            ctx.hint_pair_miss_count = 1U;
        }
        if (ctx.hint_pair_miss_count >= 2U)
        {
            ctx.hint.member_count = 1U;
            ctx.hint.class_ids[0] = ctx.hint.class_ids[ok_m];
            ctx.hint.local_x_mm[0] = ctx.hint.local_x_mm[ok_m];
            ctx.hint.local_y_mm[0] = ctx.hint.local_y_mm[ok_m];
            ctx.status.scan_samples = 0U;
            ctx.pre_blue_hits = 0U;
            ctx.pre_sweep_blue_hits = 0U;
            ctx.pre_comp_hits = 0U;
            ctx.hint_pair_miss_idx = 0xFFU;
            ctx.hint_pair_miss_count = 0U;
            *cls_out = valid_cls[m_k[ok_m]];
            *x_out = valid_x[m_k[ok_m]];
            *y_out = valid_y[m_k[ok_m]];
            return true;
        }
        return false;
    }

    ctx.hint_pair_miss_idx = 0xFFU;
    ctx.hint_pair_miss_count = 0U;
    return false;
}

/* 解锁态 P1 预检：优先锚定距离参考点 (ref_x, ref_y) 最近的合法目标，避免视野边缘他块抢占清零样本。 */
static bool select_unlocked_pre_target(const vision_snapshot_t *snap, const servo_status_t *servo,
                                       uint8_t class_mask, float ref_x_mm, float ref_y_mm,
                                       uint8_t *cls_out, float *x_out, float *y_out)
{
    const uint8_t count = snap->detection.target_count <= VISION_MAX_TARGETS
                              ? snap->detection.target_count
                              : VISION_MAX_TARGETS;
    bool found = false;
    float best_d2 = 1.0e9f;

    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *t = &snap->detection.targets[i];
        if (t->class_id > VISION_CLASS_BLACK_PYRAMID ||
            t->score_permille < VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE ||
            t->w == 0U || t->h == 0U)
        {
            continue;
        }
        const uint8_t bit = (uint8_t)(1U << t->class_id);
        if ((class_mask & bit) == 0U)
        {
            continue;
        }
        vision_geo_point_t pt;
        const vision_geo_status_t st = mission_select_project_unlocked_object(
            servo->gimbal_pose, snap->detection.img_w, snap->detection.img_h, t, &pt);
        if (!vision_geo_is_valid(st) || pt.x_mm < MISSION_CAPTURE_X_MIN_MM ||
            pt.x_mm > MISSION_CAPTURE_X_MAX_MM)
        {
            continue;
        }
        const float dx = pt.x_mm - ref_x_mm;
        const float dy = pt.y_mm - ref_y_mm;
        const float d2 = dx * dx + dy * dy;
        if (!found || d2 < best_d2)
        {
            found = true;
            best_d2 = d2;
            *cls_out = t->class_id;
            *x_out = pt.x_mm;
            *y_out = pt.y_mm;
        }
    }
    return found;
}

/* 以下工作缓存仅由 robot_task 在 capture_p1_step() 调用链中单线程访问，
 * 静态分配避免 vision_snapshot_t 等大结构体撑爆控制任务栈；
 * 跨任务入口 capture_p1_start() / abort() / get_status() 严禁访问这些缓存。 */
static vision_snapshot_t work_snap;
static vision_geo_primary_t work_primary;
static chassis_status_t work_chassis;

static void latch_open_conflict_evidence(const capture_p1_companion_hit_t *hit,
                                         capture_p1_reject_stage_t stage)
{
    capture_p1_conflict_evidence_t ev;
    memset(&ev, 0, sizeof(ev));
    float px = 0.0f;
    float py = 0.0f;
    float pyaw = 0.0f;
    if (hit != NULL && hit->valid && hit->member_count >= 1U && hit->member_count <= 2U &&
        motion_history_get_local_pose(&px, &py, &pyaw))
    {
        const float c = cosf(pyaw);
        const float s = sinf(pyaw);
        ev.valid = true;
        ev.from_ring_center = false;
        ev.class_mask = hit->class_mask;
        ev.member_count = hit->member_count;
        ev.approach_yaw_rad = pyaw;
        ev.car_x_mm = px;
        ev.car_y_mm = py;
        for (uint8_t i = 0U; i < hit->member_count; i++)
        {
            ev.local_x_mm[i] = px + hit->body_x_mm[i] * c - hit->body_y_mm[i] * s;
            ev.local_y_mm[i] = py + hit->body_x_mm[i] * s + hit->body_y_mm[i] * c;
        }
    }
    taskENTER_CRITICAL();
    ctx.status.reject_stage = stage;
    ctx.status.reject_backed_out = false;
    ctx.status.conflict_evidence = ev;
    taskEXIT_CRITICAL();
}

static void latch_closed_conflict_evidence(const capture_p1_ring_config_t *rcfg,
                                           uint8_t class_mask)
{
    capture_p1_conflict_evidence_t ev;
    memset(&ev, 0, sizeof(ev));
    float px = 0.0f;
    float py = 0.0f;
    float pyaw = 0.0f;
    if (rcfg != NULL && motion_history_get_local_pose(&px, &py, &pyaw))
    {
        const float c = cosf(pyaw);
        const float s = sinf(pyaw);
        ev.valid = true;
        ev.from_ring_center = true;
        ev.class_mask = class_mask;
        ev.member_count = 1U;
        ev.local_x_mm[0] = px + rcfg->ring_cx_mm * c - rcfg->ring_cy_mm * s;
        ev.local_y_mm[0] = py + rcfg->ring_cx_mm * s + rcfg->ring_cy_mm * c;
        ev.approach_yaw_rad = pyaw;
        ev.car_x_mm = px;
        ev.car_y_mm = py;
    }
    taskENTER_CRITICAL();
    ctx.status.reject_stage = CAPTURE_P1_REJECT_POST_VERIFY;
    ctx.status.reject_backed_out = false;
    ctx.status.conflict_evidence = ev;
    taskEXIT_CRITICAL();
}

static void publish_finish(capture_p1_result_t result, uint32_t now_ms)
{
    taskENTER_CRITICAL();
    ctx.status.state = CAPTURE_P1_IDLE;
    ctx.status.result = result;
    ctx.status.elapsed_ms = now_ms - ctx.start_ms;
    ctx.pending_result = CAPTURE_P1_RES_NONE;
    ctx.abort_requested = false;
    ctx.wait_stop_abort = false;
    ctx.reject_need_back = false;
    ctx.align_waiting_stop = false;
    mission_owner_release(MISSION_OWNER_CAPTURE);
    taskEXIT_CRITICAL();
}

static void start_reject_sequence(capture_p1_result_t result, bool need_back, uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);
    if (servo.gripper_state != SERVO_GRIPPER_OPEN)
    {
        (void)servo_set_gripper(SERVO_GRIPPER_OPEN);
    }

    taskENTER_CRITICAL();
    ctx.status.state = CAPTURE_P1_REJECT_OPEN;
    ctx.status.state_enter_ms = now_ms;
    /* 仅将载荷类型置 NONE，保留触发拒收时的 g/k/o/b 诊断计数供 capture get 排查。 */
    ctx.status.load.type = CAPTURE_LOAD_NONE;
    ctx.pending_result = result;
    ctx.reject_need_back = need_back;
    taskEXIT_CRITICAL();
}

static void enter_closing(uint32_t now_ms)
{
    (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
    taskENTER_CRITICAL();
    ctx.status.state = CAPTURE_P1_CLOSING;
    ctx.status.state_enter_ms = now_ms;
    ctx.status.remaining_mm = 0.0f;
    taskEXIT_CRITICAL();
}

static void step_open_wait(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >= MISSION_CAPTURE_SCAN_TIMEOUT_MS)
    {
        publish_finish(CAPTURE_P1_RES_SCAN_TIMEOUT, now_ms);
        return;
    }
    if (!wheel_io_is_stopped())
    {
        ctx.saw_moving_before_pre = true;
        return;
    }
    if (ctx.saw_moving_before_pre)
    {
        ctx.saw_moving_before_pre = false;
        ctx.has_pre_stopped_gate = true;
        ctx.pre_stopped_ms = now_ms;
    }

    servo_status_t servo;
    servo_get_status(&servo);
    if (servo.gimbal_pose != SERVO_GIMBAL_OVERLOOK || vision_geo_is_settling(&servo, now_ms))
    {
        return;
    }
    if (servo.gripper_state != SERVO_GRIPPER_OPEN ||
        !mission_is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_OPEN_MS, now_ms, now_ms))
    {
        return;
    }

    mission_frame_sync(&ctx.frame, now_ms, &work_snap);
    taskENTER_CRITICAL();
    ctx.status.state = CAPTURE_P1_PRE_SCAN;
    ctx.status.state_enter_ms = now_ms;
    ctx.status.scan_samples = 0U;
    taskEXIT_CRITICAL();
}

static void step_pre_scan(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >= MISSION_CAPTURE_SCAN_TIMEOUT_MS)
    {
        publish_finish(CAPTURE_P1_RES_SCAN_TIMEOUT, now_ms);
        return;
    }
    if (!wheel_io_is_stopped())
    {
        ctx.saw_moving_before_pre = true;
        return;
    }
    if (ctx.saw_moving_before_pre)
    {
        ctx.saw_moving_before_pre = false;
        ctx.has_pre_stopped_gate = true;
        ctx.pre_stopped_ms = now_ms;
    }

    servo_status_t servo;
    servo_get_status(&servo);
    if (servo.gimbal_pose != SERVO_GIMBAL_OVERLOOK || vision_geo_is_settling(&servo, now_ms))
    {
        return;
    }

    vision_obs_get_snapshot(now_ms, &work_snap);
    if (!work_snap.fresh || work_snap.link_state != VISION_LINK_OK_TARGETS)
    {
        return;
    }
    const uint32_t capture_ms = motion_history_estimate_capture_ms(now_ms, &work_snap);
    if (!mission_is_settled_at(servo.gimbal_changed_ms, VISION_GIMBAL_SETTLE_MS, capture_ms, now_ms) ||
        !mission_is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_OPEN_MS, capture_ms, now_ms))
    {
        return;
    }
    if (ctx.has_pre_stopped_gate &&
        !mission_is_captured_after(capture_ms, ctx.pre_stopped_ms, now_ms))
    {
        return;
    }
    if (!mission_frame_accept_new(&ctx.frame, &work_snap))
    {
        return;
    }

    capture_p1_ring_config_t rcfg;
    capture_p1_get_ring_config(&rcfg);
    capture_p1_policy_t pol;
    capture_p1_build_policy(ctx.status.first_trip, &rcfg, &pol);

    /* P1 近距环前蓝块拦截：首趟 1 帧即停；解锁态收窄至张开爪尖 150 mm / 半宽 50 mm 并做 2 帧防抖。 */
    if (capture_p1_has_blue_hazard(&work_snap, &servo, pol.pre_blue_max_x_mm, 0.0f, &rcfg,
                                   ctx.status.first_trip))
    {
        ctx.pre_blue_hits++;
        if (ctx.pre_blue_hits >= pol.guard_hits)
        {
            ctx.status.reject_stage = CAPTURE_P1_REJECT_PRE_SCAN;
            ctx.status.reject_backed_out = false;
            publish_finish(CAPTURE_P1_RES_BLUE_HAZARD, now_ms);
        }
        return;
    }
    ctx.pre_blue_hits = 0U;

    uint8_t cand_cls = 0U;
    float cand_x = 0.0f;
    float cand_y = 0.0f;
    if (ctx.status.first_trip)
    {
        vision_geo_select_primary(&work_snap, &servo, now_ms, ctx.status.class_mask,
                                  VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &work_primary);
        if (!work_primary.has_target ||
            work_primary.geo.x_mm < MISSION_CAPTURE_X_MIN_MM ||
            work_primary.geo.x_mm > MISSION_CAPTURE_X_MAX_MM)
        {
            return;
        }
        cand_cls = work_primary.target.class_id;
        cand_x = work_primary.geo.x_mm;
        cand_y = work_primary.geo.y_mm;
    }
    else if (ctx.hint_active)
    {
        bool pose_err = false;
        if (!select_hinted_pre_target(&work_snap, &servo, ctx.status.class_mask,
                                      &cand_cls, &cand_x, &cand_y, &pose_err))
        {
            if (pose_err)
            {
                publish_finish(CAPTURE_P1_RES_SCAN_TIMEOUT, now_ms);
            }
            return;
        }
    }
    else
    {
        const float ref_x = (ctx.status.scan_samples > 0U)
                                ? ctx.scan_x[ctx.status.scan_samples - 1U]
                                : MISSION_CAPTURE_X_TARGET_MM;
        const float ref_y = (ctx.status.scan_samples > 0U)
                                ? ctx.scan_y[ctx.status.scan_samples - 1U]
                                : 0.0f;
        if (!select_unlocked_pre_target(&work_snap, &servo, ctx.status.class_mask,
                                        ref_x, ref_y, &cand_cls, &cand_x, &cand_y))
        {
            return;
        }
    }

    if (ctx.status.scan_samples > 0U)
    {
        const uint8_t prev = (uint8_t)(ctx.status.scan_samples - 1U);
        const float jump = hypotf(cand_x - ctx.scan_x[prev], cand_y - ctx.scan_y[prev]);
        if (cand_cls != ctx.status.locked_class_id || jump > CAPTURE_PRE_JUMP_MAX_MM)
        {
            ctx.status.scan_samples = 0U;
        }
    }

    const uint8_t idx = ctx.status.scan_samples;
    ctx.scan_x[idx] = cand_x;
    ctx.scan_y[idx] = cand_y;
    ctx.status.locked_class_id = cand_cls;
    ctx.status.scan_samples = (uint8_t)(idx + 1U);

    const uint8_t req_pre_frames = pol.req_pre_frames;
    if (ctx.status.scan_samples < req_pre_frames)
    {
        return;
    }

    const float x_p1 = (req_pre_frames == 2U)
                           ? (0.5f * (ctx.scan_x[0] + ctx.scan_x[1]))
                           : mission_median3f(ctx.scan_x[0], ctx.scan_x[1], ctx.scan_x[2]);
    const float y_p1 = (req_pre_frames == 2U)
                           ? (0.5f * (ctx.scan_y[0] + ctx.scan_y[1]))
                           : mission_median3f(ctx.scan_y[0], ctx.scan_y[1], ctx.scan_y[2]);

    /* 完整进爪通道安全检查：首趟 1 帧严控；解锁态对齐张爪 150 mm + 蓝块 50 mm / 伴生跨度 48 mm 并启用 2 帧防抖。 */
    float s_plan_check = x_p1 - MISSION_CAPTURE_X_TARGET_MM;
    if (s_plan_check < 0.0f) { s_plan_check = 0.0f; }
    if (s_plan_check > MISSION_CAPTURE_DRIVE_MAX_MM) { s_plan_check = MISSION_CAPTURE_DRIVE_MAX_MM; }
    if (capture_p1_has_blue_hazard(&work_snap, &servo, s_plan_check + pol.sweep_blue_base_x_mm,
                                   y_p1, &rcfg, ctx.status.first_trip))
    {
        ctx.pre_sweep_blue_hits++;
        if (ctx.pre_sweep_blue_hits >= pol.guard_hits)
        {
            ctx.status.reject_stage = CAPTURE_P1_REJECT_PRE_SCAN;
            ctx.status.reject_backed_out = false;
            publish_finish(CAPTURE_P1_RES_BLUE_HAZARD, now_ms);
        }
        else
        {
            ctx.status.scan_samples = (uint8_t)(req_pre_frames - 1U);
        }
        return;
    }
    ctx.pre_sweep_blue_hits = 0U;

    capture_p1_companion_hit_t pre_comp_hit;
    if (capture_p1_has_companion_hazard_ex(&work_snap, &servo, x_p1, y_p1, s_plan_check,
                                           ctx.status.locked_class_id, &rcfg, ctx.status.first_trip,
                                           CAPTURE_SAME_OBJ_TOL_MM, false, 0U, now_ms,
                                           &pre_comp_hit))
    {
        ctx.pre_comp_hits++;
        if (ctx.pre_comp_hits >= pol.guard_hits)
        {
            latch_open_conflict_evidence(&pre_comp_hit, CAPTURE_P1_REJECT_PRE_SCAN);
            publish_finish(ctx.status.first_trip ? CAPTURE_P1_RES_FIRST_TRIP_INVALID
                                                 : CAPTURE_P1_RES_MIXED_REJECTED,
                           now_ms);
        }
        else
        {
            ctx.status.scan_samples = (uint8_t)(req_pre_frames - 1U);
        }
        return;
    }
    ctx.pre_comp_hits = 0U;

    taskENTER_CRITICAL();
    ctx.status.locked_x_mm = x_p1;
    ctx.status.locked_y_mm = y_p1;
    taskEXIT_CRITICAL();

    /* 横向超容差（|y| > 40 mm）：最多执行 1 次小角原地微调后重读 3 帧。 */
    if (fabsf(y_p1) > MISSION_CAPTURE_Y_TOL_MM)
    {
        const float turn_deg = atan2f(y_p1, x_p1) * MISSION_RAD_TO_DEG;
        if (ctx.status.align_retries >= MISSION_CAPTURE_MAX_ALIGN_RETRIES ||
            fabsf(turn_deg) <= MISSION_CAPTURE_ALIGN_DEADBAND_DEG)
        {
            publish_finish(CAPTURE_P1_RES_SCAN_TIMEOUT, now_ms);
            return;
        }
        if (!chassis_start_turn(turn_deg))
        {
            publish_finish(CAPTURE_P1_RES_CHASSIS_ERR, now_ms);
            return;
        }
        taskENTER_CRITICAL();
        ctx.status.align_retries++;
        ctx.status.state = CAPTURE_P1_ALIGN_TURN;
        ctx.status.state_enter_ms = now_ms;
        ctx.align_waiting_stop = false;
        taskEXIT_CRITICAL();
        return;
    }

    float s_final = x_p1 - MISSION_CAPTURE_X_TARGET_MM;
    if (s_final < 0.0f) { s_final = 0.0f; }
    if (s_final > MISSION_CAPTURE_DRIVE_MAX_MM) { s_final = MISSION_CAPTURE_DRIVE_MAX_MM; }

    taskENTER_CRITICAL();
    ctx.status.planned_drive_mm = s_final;
    ctx.status.remaining_mm = s_final;
    taskEXIT_CRITICAL();

    if (s_final <= MISSION_CAPTURE_DRIVE_MIN_MM)
    {
        enter_closing(now_ms);
        return;
    }

    if (!chassis_start_straight(MISSION_V_FINAL_MM_S, CAPTURE_DRIVE_TIMEOUT_MS, s_final))
    {
        publish_finish(CAPTURE_P1_RES_CHASSIS_ERR, now_ms);
        return;
    }

    mission_frame_sync(&ctx.frame, now_ms, &work_snap);
    taskENTER_CRITICAL();
    ctx.status.state = CAPTURE_P1_FINAL_DRIVE;
    ctx.status.state_enter_ms = now_ms;
    ctx.drive_blue_hits = 0U;
    ctx.drive_comp_hits = 0U;
    taskEXIT_CRITICAL();
}

static void step_align_turn(uint32_t now_ms)
{
    chassis_get_status(&work_chassis);
    const mission_chassis_outcome_t outcome = mission_chassis_check_done(&work_chassis);
    if (outcome == MISSION_CHASSIS_RUNNING)
    {
        return;
    }
    if (outcome == MISSION_CHASSIS_ABORTED)
    {
        publish_finish(CAPTURE_P1_RES_ABORTED, now_ms);
        return;
    }
    if (outcome != MISSION_CHASSIS_DONE)
    {
        publish_finish(CAPTURE_P1_RES_CHASSIS_ERR, now_ms);
        return;
    }

    if (!ctx.align_waiting_stop)
    {
        ctx.align_waiting_stop = true;
        ctx.align_stop_ms = now_ms;
    }
    if (!wheel_io_is_stopped())
    {
        if ((uint32_t)(now_ms - ctx.align_stop_ms) >= MISSION_CAPTURE_WAIT_STOP_TIMEOUT_MS)
        {
            chassis_stop();
            publish_finish(CAPTURE_P1_RES_CHASSIS_ERR, now_ms);
        }
        return;
    }

    mission_frame_sync(&ctx.frame, now_ms, &work_snap);
    taskENTER_CRITICAL();
    ctx.status.state = CAPTURE_P1_PRE_SCAN;
    ctx.status.state_enter_ms = now_ms;
    ctx.status.scan_samples = 0U;
    ctx.pre_blue_hits = 0U;
    ctx.pre_sweep_blue_hits = 0U;
    ctx.pre_comp_hits = 0U;
    ctx.hint_pair_miss_idx = 0xFFU;
    ctx.hint_pair_miss_count = 0U;
    ctx.has_pre_stopped_gate = true;
    ctx.pre_stopped_ms = now_ms;
    ctx.align_waiting_stop = false;
    taskEXIT_CRITICAL();
}

static void step_final_drive(uint32_t now_ms)
{
    chassis_get_status(&work_chassis);
    float rem = ctx.status.planned_drive_mm - fabsf(work_chassis.distance_mm);
    if (rem < 0.0f) { rem = 0.0f; }
    taskENTER_CRITICAL();
    ctx.status.remaining_mm = rem;
    taskEXIT_CRITICAL();

    /* 进爪全程监控视觉健康：收到相机故障、断流或持续过期帧必须先电制动并中止，绝不盲走完闭爪。 */
    vision_obs_get_snapshot(now_ms, &work_snap);
    if (vision_obs_is_stale_or_fault(&work_snap, VISION_OBS_MAX_AGE_MS))
    {
        chassis_brake_stop();
        taskENTER_CRITICAL();
        ctx.status.state = CAPTURE_P1_WAIT_STOP;
        ctx.status.state_enter_ms = now_ms;
        ctx.wait_stop_abort = true;
        ctx.pending_result = CAPTURE_P1_RES_SCAN_TIMEOUT;
        taskEXIT_CRITICAL();
        return;
    }

    const mission_chassis_outcome_t outcome = mission_chassis_check_done(&work_chassis);
    if (outcome != MISSION_CHASSIS_RUNNING)
    {
        if (outcome == MISSION_CHASSIS_DONE)
        {
            taskENTER_CRITICAL();
            ctx.status.state = CAPTURE_P1_WAIT_STOP;
            ctx.status.state_enter_ms = now_ms;
            ctx.status.remaining_mm = 0.0f;
            ctx.wait_stop_abort = false;
            taskEXIT_CRITICAL();
        }
        else if (outcome == MISSION_CHASSIS_ABORTED)
        {
            publish_finish(CAPTURE_P1_RES_ABORTED, now_ms);
        }
        else
        {
            taskENTER_CRITICAL();
            ctx.status.state = CAPTURE_P1_WAIT_STOP;
            ctx.status.state_enter_ms = now_ms;
            ctx.wait_stop_abort = true;
            ctx.pending_result = CAPTURE_P1_RES_CHASSIS_ERR;
            taskEXIT_CRITICAL();
        }
        return;
    }

    /* 短距进爪途中持续运行 P1 蓝块急停哨兵与首趟/橙块动态伴生块复查。 */
    servo_status_t servo;
    servo_get_status(&servo);
    if (!work_snap.fresh)
    {
        return;
    }
    if (work_snap.link_state != VISION_LINK_OK_TARGETS)
    {
        if (work_snap.link_state == VISION_LINK_OK_EMPTY)
        {
            (void)mission_frame_accept_new(&ctx.frame, &work_snap);
        }
        return;
    }
    if (!mission_frame_accept_new(&ctx.frame, &work_snap))
    {
        return;
    }

    capture_p1_ring_config_t rcfg;
    capture_p1_get_ring_config(&rcfg);
    capture_p1_policy_t pol;
    capture_p1_build_policy(ctx.status.first_trip, &rcfg, &pol);

    /* 短距进爪途中 P1 蓝块急停哨兵：首趟 1 帧即刹；解锁态对齐张爪 150 mm + 50 mm 半宽并启用 2 帧防抖。 */
    const float drv_blue_x = rem + pol.sweep_blue_base_x_mm + pol.drive_blue_extra_x_mm;
    if (capture_p1_has_blue_hazard(&work_snap, &servo, drv_blue_x, 0.0f, &rcfg,
                                   ctx.status.first_trip))
    {
        ctx.drive_blue_hits++;
        if (ctx.drive_blue_hits >= pol.guard_hits)
        {
            chassis_brake_stop();
            taskENTER_CRITICAL();
            ctx.status.reject_stage = CAPTURE_P1_REJECT_FINAL_DRIVE;
            ctx.status.reject_backed_out = false;
            ctx.status.state = CAPTURE_P1_WAIT_STOP;
            ctx.status.state_enter_ms = now_ms;
            ctx.wait_stop_abort = true;
            ctx.pending_result = CAPTURE_P1_RES_BLUE_HAZARD;
            taskEXIT_CRITICAL();
        }
        return;
    }
    ctx.drive_blue_hits = 0U;

    /* 首趟及橙块进爪途中动态复查伴生块：解锁态同样要求连中 2 帧才急停，避免单帧抖动误放弃。 */
    const uint32_t capture_ms = motion_history_estimate_capture_ms(now_ms, &work_snap);
    const float drv_s_plan = rem + pol.drive_comp_extra_x_mm;
    capture_p1_companion_hit_t drv_comp_hit;
    if (capture_p1_has_companion_hazard_ex(&work_snap, &servo, rem + MISSION_CAPTURE_X_TARGET_MM,
                                           ctx.status.locked_y_mm, drv_s_plan,
                                           ctx.status.locked_class_id, &rcfg, ctx.status.first_trip,
                                           CAPTURE_DRIVE_SAME_OBJ_TOL_MM, true,
                                           capture_ms, now_ms, &drv_comp_hit))
    {
        ctx.drive_comp_hits++;
        if (ctx.drive_comp_hits >= pol.guard_hits)
        {
            latch_open_conflict_evidence(&drv_comp_hit, CAPTURE_P1_REJECT_FINAL_DRIVE);
            chassis_brake_stop();
            taskENTER_CRITICAL();
            ctx.status.state = CAPTURE_P1_WAIT_STOP;
            ctx.status.state_enter_ms = now_ms;
            ctx.wait_stop_abort = true;
            ctx.pending_result = ctx.status.first_trip ? CAPTURE_P1_RES_FIRST_TRIP_INVALID
                                                       : CAPTURE_P1_RES_MIXED_REJECTED;
            taskEXIT_CRITICAL();
        }
    }
    else
    {
        ctx.drive_comp_hits = 0U;
    }
}

static void step_wait_stop(uint32_t now_ms)
{
    if (!wheel_io_is_stopped())
    {
        if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >= MISSION_CAPTURE_WAIT_STOP_TIMEOUT_MS)
        {
            chassis_stop();
            publish_finish(ctx.wait_stop_abort ? ctx.pending_result : CAPTURE_P1_RES_CHASSIS_ERR,
                           now_ms);
        }
        return;
    }
    if (ctx.wait_stop_abort)
    {
        publish_finish(ctx.pending_result, now_ms);
        return;
    }

    /* 进爪停稳即将闭爪前二次核验视觉健康与新鲜度，防最后一次有效观测之后突发故障/过期仍盲闭爪。 */
    vision_obs_get_snapshot(now_ms, &work_snap);
    if (vision_obs_is_stale_or_fault(&work_snap, VISION_OBS_MAX_AGE_MS))
    {
        publish_finish(CAPTURE_P1_RES_SCAN_TIMEOUT, now_ms);
        return;
    }
    if (!work_snap.fresh)
    {
        if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >= MISSION_CAPTURE_WAIT_STOP_TIMEOUT_MS)
        {
            publish_finish(CAPTURE_P1_RES_SCAN_TIMEOUT, now_ms);
        }
        return;
    }
    enter_closing(now_ms);
}

static void step_closing(uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);
    const bool settled =
        servo.gripper_state == SERVO_GRIPPER_CLOSED &&
        mission_is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_CLOSE_MS, now_ms, now_ms);
    if (!settled && (uint32_t)(now_ms - ctx.status.state_enter_ms) < CAPTURE_CLOSE_TIMEOUT_MS)
    {
        return;
    }

    mission_frame_sync(&ctx.frame, now_ms, &work_snap);
    taskENTER_CRITICAL();
    ctx.status.state = CAPTURE_P1_POST_VERIFY;
    ctx.status.state_enter_ms = now_ms;
    ctx.status.verify_samples = 0U;
    ctx.vote_green = 0U;
    ctx.vote_black = 0U;
    ctx.vote_orange = 0U;
    ctx.vote_blue = 0U;
    memset(ctx.verify_green, 0, sizeof(ctx.verify_green));
    memset(ctx.verify_black, 0, sizeof(ctx.verify_black));
    memset(ctx.verify_orange, 0, sizeof(ctx.verify_orange));
    ctx.blue_hit_frames = 0U;
    taskEXIT_CRITICAL();
}

static void step_post_verify(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >= MISSION_CAPTURE_SCAN_TIMEOUT_MS)
    {
        taskENTER_CRITICAL();
        ctx.status.load = (capture_p1_load_t){
            .type = CAPTURE_LOAD_NONE,
            .green_count = ctx.vote_green,
            .black_count = ctx.vote_black,
            .orange_count = ctx.vote_orange,
            .blue_count = ctx.vote_blue
        };
        taskEXIT_CRITICAL();
        /* 闭爪复检超时但夹爪刚刚闭合，无法排除已扫入未确认物块，必须松爪并倒车 180 mm 脱离。 */
        ctx.status.reject_stage = CAPTURE_P1_REJECT_POST_VERIFY;
        ctx.status.reject_backed_out = false;
        start_reject_sequence(CAPTURE_P1_RES_SCAN_TIMEOUT, true, now_ms);
        return;
    }

    servo_status_t servo;
    servo_get_status(&servo);
    vision_obs_get_snapshot(now_ms, &work_snap);
    if (!work_snap.fresh ||
        (work_snap.link_state != VISION_LINK_OK_TARGETS &&
         work_snap.link_state != VISION_LINK_OK_EMPTY))
    {
        return;
    }
    /* 扣除视觉管道延迟（推理+线上传输+曝光半宽），确保复检帧全部拍在夹爪彻底闭稳之后。 */
    const uint32_t capture_ms = motion_history_estimate_capture_ms(now_ms, &work_snap);
    if (!mission_is_settled_at(servo.gimbal_changed_ms, VISION_GIMBAL_SETTLE_MS, capture_ms, now_ms) ||
        !mission_is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_CLOSE_MS, capture_ms, now_ms))
    {
        return;
    }
    if (!mission_frame_accept_new(&ctx.frame, &work_snap))
    {
        return;
    }

    capture_p1_ring_config_t rcfg;
    capture_p1_get_ring_config(&rcfg);
    capture_p1_ring_counts_t frame_counts;
    capture_p1_count_ring_frame(&work_snap, &servo, &rcfg, &frame_counts);

    const uint8_t sidx = ctx.status.verify_samples;
    ctx.verify_green[sidx] = frame_counts.green;
    ctx.verify_black[sidx] = frame_counts.black;
    ctx.verify_orange[sidx] = frame_counts.orange;
    if (frame_counts.green > ctx.vote_green) { ctx.vote_green = frame_counts.green; }
    if (frame_counts.black > ctx.vote_black) { ctx.vote_black = frame_counts.black; }
    if (frame_counts.orange > ctx.vote_orange) { ctx.vote_orange = frame_counts.orange; }
    if (frame_counts.blue > 0U)
    {
        ctx.blue_hit_frames++;
        if (frame_counts.blue > ctx.vote_blue) { ctx.vote_blue = frame_counts.blue; }
    }
    ctx.status.verify_samples++;

    /* 解锁态保留前 2 帧均见蓝立即快拒；有效载荷一律采满 3 帧，避免半遮挡异类块仅在第 3 帧露出时被 2 帧快通放走。 */
    if (!ctx.status.first_trip && ctx.status.verify_samples == 2U)
    {
        if (ctx.blue_hit_frames >= MISSION_CAPTURE_BLUE_VERIFY_HITS)
        {
            taskENTER_CRITICAL();
            ctx.status.load = (capture_p1_load_t){
                .type = CAPTURE_LOAD_NONE,
                .green_count = ctx.vote_green,
                .black_count = ctx.vote_black,
                .orange_count = ctx.vote_orange,
                .blue_count = ctx.vote_blue
            };
            ctx.status.reject_stage = CAPTURE_P1_REJECT_POST_VERIFY;
            ctx.status.reject_backed_out = false;
            taskEXIT_CRITICAL();
            start_reject_sequence(CAPTURE_P1_RES_BLUE_REJECTED, true, now_ms);
        }
        return;
    }

    if (ctx.status.verify_samples < MISSION_CAPTURE_VERIFY_FRAMES)
    {
        return;
    }

    /* 绿块计数统一采用 3 帧中位数消除单帧反光抖裂误松爪；首趟黑/橙异类仍取 3 帧最大值保持一票否决。 */
    const uint8_t g = median3_u8(ctx.verify_green[0], ctx.verify_green[1], ctx.verify_green[2]);
    const uint8_t k = ctx.status.first_trip
                          ? ctx.vote_black
                          : median3_u8(ctx.verify_black[0], ctx.verify_black[1], ctx.verify_black[2]);
    const uint8_t o = ctx.status.first_trip
                          ? ctx.vote_orange
                          : median3_u8(ctx.verify_orange[0], ctx.verify_orange[1], ctx.verify_orange[2]);
    const uint8_t b = ctx.vote_blue;
    const uint8_t total = (uint8_t)(g + k + o);

    /* 闭爪复检蓝块防抖：3 帧中至少 2 帧环内见有效蓝块才判 BLUE_REJECTED 并松爪倒车脱离。 */
    if (ctx.blue_hit_frames >= MISSION_CAPTURE_BLUE_VERIFY_HITS)
    {
        taskENTER_CRITICAL();
        ctx.status.load = (capture_p1_load_t){
            .type = CAPTURE_LOAD_NONE,
            .green_count = g,
            .black_count = k,
            .orange_count = o,
            .blue_count = b
        };
        ctx.status.reject_stage = CAPTURE_P1_REJECT_POST_VERIFY;
        ctx.status.reject_backed_out = false;
        taskEXIT_CRITICAL();
        start_reject_sequence(CAPTURE_P1_RES_BLUE_REJECTED, true, now_ms);
        return;
    }

    /* 解锁态跨类混夹一票否决：3 帧复检中只要任一帧检出橙块且任一帧检出绿/黑（含警戒椭圆半遮挡放宽），
     * 即便因遮挡导致中位数为 0，也必须立即松爪倒车脱离，绝不把混夹载荷送往伤员区。 */
    if (!ctx.status.first_trip && ctx.vote_orange > 0U &&
        (ctx.vote_green > 0U || ctx.vote_black > 0U))
    {
        uint8_t cmask = 0U;
        if (ctx.vote_green > 0U) { cmask |= VISION_MASK_GREEN_ONLY; }
        if (ctx.vote_black > 0U) { cmask |= VISION_MASK_PYRAMID_ONLY; }
        if (ctx.vote_orange > 0U) { cmask |= VISION_MASK_ORANGE_ONLY; }
        latch_closed_conflict_evidence(&rcfg, cmask);
        taskENTER_CRITICAL();
        ctx.status.load = (capture_p1_load_t){
            .type = CAPTURE_LOAD_NONE,
            .green_count = ctx.vote_green,
            .black_count = ctx.vote_black,
            .orange_count = ctx.vote_orange,
            .blue_count = b
        };
        taskEXIT_CRITICAL();
        start_reject_sequence(CAPTURE_P1_RES_MIXED_REJECTED, true, now_ms);
        return;
    }

    if (total == 0U)
    {
        taskENTER_CRITICAL();
        ctx.status.load = (capture_p1_load_t){
            .type = CAPTURE_LOAD_NONE,
            .blue_count = b
        };
        ctx.status.reject_stage = CAPTURE_P1_REJECT_POST_VERIFY;
        ctx.status.reject_backed_out = false;
        taskEXIT_CRITICAL();
        start_reject_sequence(CAPTURE_P1_RES_EMPTY, false, now_ms);
        return;
    }

    if (ctx.status.first_trip)
    {
        if (g == 1U && k == 0U && o == 0U)
        {
            taskENTER_CRITICAL();
            ctx.status.load = (capture_p1_load_t){
                .type = CAPTURE_LOAD_SUPPLY,
                .green_count = 1U
            };
            taskEXIT_CRITICAL();
            publish_finish(CAPTURE_P1_RES_OK, now_ms);
        }
        else
        {
            taskENTER_CRITICAL();
            ctx.status.load = (capture_p1_load_t){
                .type = CAPTURE_LOAD_NONE,
                .green_count = g,
                .black_count = k,
                .orange_count = o,
                .blue_count = b
            };
            ctx.status.reject_stage = CAPTURE_P1_REJECT_POST_VERIFY;
            ctx.status.reject_backed_out = false;
            taskEXIT_CRITICAL();
            start_reject_sequence(CAPTURE_P1_RES_FIRST_TRIP_INVALID, true, now_ms);
        }
        return;
    }

    capture_p1_load_t final_load;
    if (classify_unlocked_load(g, k, o, &final_load))
    {
        taskENTER_CRITICAL();
        ctx.status.load = final_load;
        taskEXIT_CRITICAL();
        publish_finish(CAPTURE_P1_RES_OK, now_ms);
        return;
    }

    uint8_t cmask = 0U;
    if (g > 0U) { cmask |= VISION_MASK_GREEN_ONLY; }
    if (k > 0U) { cmask |= VISION_MASK_PYRAMID_ONLY; }
    if (o > 0U) { cmask |= VISION_MASK_ORANGE_ONLY; }
    latch_closed_conflict_evidence(&rcfg, cmask);
    taskENTER_CRITICAL();
    ctx.status.load = (capture_p1_load_t){
        .type = CAPTURE_LOAD_NONE,
        .green_count = g,
        .black_count = k,
        .orange_count = o,
        .blue_count = b
    };
    taskEXIT_CRITICAL();
    start_reject_sequence(CAPTURE_P1_RES_MIXED_REJECTED, true, now_ms);
}

static void step_reject_open(uint32_t now_ms)
{
    servo_status_t servo;
    servo_get_status(&servo);
    const bool settled =
        servo.gripper_state == SERVO_GRIPPER_OPEN &&
        mission_is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_OPEN_MS, now_ms, now_ms);
    if (!settled && (uint32_t)(now_ms - ctx.status.state_enter_ms) < CAPTURE_OPEN_TIMEOUT_MS)
    {
        return;
    }

    if (!ctx.reject_need_back)
    {
        /* 确认空爪无需倒车：结束前及时闭爪，避免后续移动/转向时张爪夹卡散落物块。 */
        (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
        publish_finish(ctx.pending_result, now_ms);
        return;
    }

    if (!chassis_start_straight(-MISSION_V_REVERSE_MM_S, CAPTURE_DRIVE_TIMEOUT_MS,
                                MISSION_CAPTURE_REJECT_BACK_MM))
    {
        publish_finish(CAPTURE_P1_RES_CHASSIS_ERR, now_ms);
        return;
    }

    taskENTER_CRITICAL();
    ctx.status.state = CAPTURE_P1_REJECT_BACK;
    ctx.status.state_enter_ms = now_ms;
    ctx.status.remaining_mm = MISSION_CAPTURE_REJECT_BACK_MM;
    taskEXIT_CRITICAL();
}

static void step_reject_back(uint32_t now_ms)
{
    chassis_get_status(&work_chassis);
    float rem = MISSION_CAPTURE_REJECT_BACK_MM - fabsf(work_chassis.distance_mm);
    if (rem < 0.0f) { rem = 0.0f; }
    taskENTER_CRITICAL();
    ctx.status.remaining_mm = rem;
    taskEXIT_CRITICAL();

    const mission_chassis_outcome_t outcome = mission_chassis_check_done(&work_chassis);
    if (outcome == MISSION_CHASSIS_RUNNING)
    {
        return;
    }
    if (outcome == MISSION_CHASSIS_ABORTED)
    {
        publish_finish(CAPTURE_P1_RES_ABORTED, now_ms);
        return;
    }
    if (outcome != MISSION_CHASSIS_DONE)
    {
        publish_finish(CAPTURE_P1_RES_CHASSIS_ERR, now_ms);
        return;
    }

    taskENTER_CRITICAL();
    ctx.status.state = CAPTURE_P1_WAIT_REJECT_STOP;
    ctx.status.state_enter_ms = now_ms;
    ctx.status.remaining_mm = 0.0f;
    taskEXIT_CRITICAL();
}

static void step_wait_reject_stop(uint32_t now_ms)
{
    if (!wheel_io_is_stopped())
    {
        if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >= MISSION_CAPTURE_WAIT_STOP_TIMEOUT_MS)
        {
            chassis_stop();
            publish_finish(CAPTURE_P1_RES_CHASSIS_ERR, now_ms);
        }
        return;
    }
    /* 已倒车 180 mm 脱离拒收物块并停稳：及时闭合夹爪并显式标记已倒车，防止上层二次重复倒车。 */
    (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
    taskENTER_CRITICAL();
    ctx.status.reject_backed_out = true;
    taskEXIT_CRITICAL();
    publish_finish(ctx.pending_result, now_ms);
}

void capture_p1_init(void)
{
    taskENTER_CRITICAL();
    memset(&ctx, 0, sizeof(ctx));
    ring_cfg = default_ring_config();
    mission_owner_release(MISSION_OWNER_CAPTURE);
    taskEXIT_CRITICAL();
}

void capture_p1_get_ring_config(capture_p1_ring_config_t *out)
{
    if (out == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *out = ring_cfg;
    taskEXIT_CRITICAL();
}

bool capture_p1_set_ring_config(const capture_p1_ring_config_t *cfg)
{
    if (!ring_config_valid(cfg))
    {
        return false;
    }
    taskENTER_CRITICAL();
    ring_cfg = *cfg;
    taskEXIT_CRITICAL();
    return true;
}

static bool capture_start_internal(uint8_t class_mask, bool first_trip,
                                   const capture_p1_target_hint_t *hint, uint32_t now_ms)
{
    /* 安全硬约束：强制屏蔽蓝块；首趟仅允许单绿块掩码。 */
    if ((class_mask & VISION_MASK_BLUE_ONLY) != 0U ||
        (class_mask & VISION_MASK_SAFE_OBJECTS) == 0U ||
        (class_mask & ~VISION_MASK_SAFE_OBJECTS) != 0U)
    {
        return false;
    }
    if (first_trip && class_mask != VISION_MASK_GREEN_ONLY)
    {
        return false;
    }
    if (!heading_valid())
    {
        return false;
    }

    chassis_status_t ch;
    chassis_get_status(&ch);
    if (ch.mode != CHASSIS_IDLE)
    {
        return false;
    }

    taskENTER_CRITICAL();
    if (ctx.status.state != CAPTURE_P1_IDLE ||
        !mission_owner_try_acquire(MISSION_OWNER_CAPTURE))
    {
        taskEXIT_CRITICAL();
        return false;
    }
    memset(&ctx, 0, sizeof(ctx));
    ctx.hint_pair_miss_idx = 0xFFU;
    if (!first_trip && hint != NULL && hint->valid &&
        (hint->member_count == 1U || hint->member_count == 2U))
    {
        ctx.hint = *hint;
        ctx.hint_active = true;
    }
    ctx.status.state = CAPTURE_P1_OPEN_WAIT;
    ctx.status.result = CAPTURE_P1_RES_NONE;
    ctx.status.class_mask = class_mask;
    ctx.status.first_trip = first_trip;
    ctx.status.state_enter_ms = now_ms;
    ctx.start_ms = now_ms;
    taskEXIT_CRITICAL();

    /* 切 P1 俯瞰档并确保张爪，等待机械稳定后开始静止预检。 */
    servo_status_t servo;
    servo_get_status(&servo);
    if (servo.gimbal_pose != SERVO_GIMBAL_OVERLOOK)
    {
        (void)servo_set_gimbal(SERVO_GIMBAL_OVERLOOK);
    }
    if (servo.gripper_state != SERVO_GRIPPER_OPEN)
    {
        (void)servo_set_gripper(SERVO_GRIPPER_OPEN);
    }
    return true;
}

bool capture_p1_start(uint8_t class_mask, bool first_trip, uint32_t now_ms)
{
    return capture_start_internal(class_mask, first_trip, NULL, now_ms);
}

bool capture_p1_start_hint(uint8_t class_mask, const capture_p1_target_hint_t *hint,
                           uint32_t now_ms)
{
    return capture_start_internal(class_mask, false, hint, now_ms);
}

void capture_p1_abort(void)
{
    bool need_brake = false;
    taskENTER_CRITICAL();
    if (ctx.status.state != CAPTURE_P1_IDLE)
    {
        ctx.pending_result = CAPTURE_P1_RES_ABORTED;
        ctx.abort_requested = true;
        need_brake = (ctx.status.state == CAPTURE_P1_ALIGN_TURN ||
                      ctx.status.state == CAPTURE_P1_FINAL_DRIVE ||
                      ctx.status.state == CAPTURE_P1_REJECT_BACK);
    }
    taskEXIT_CRITICAL();

    if (need_brake)
    {
        chassis_brake_stop();
    }
}

void capture_p1_step(uint32_t now_ms)
{
    taskENTER_CRITICAL();
    const capture_p1_state_t state = ctx.status.state;
    const bool abort_req = ctx.abort_requested;
    if (state != CAPTURE_P1_IDLE)
    {
        ctx.status.elapsed_ms = now_ms - ctx.start_ms;
    }
    taskEXIT_CRITICAL();

    if (state == CAPTURE_P1_IDLE)
    {
        return;
    }

    if (abort_req)
    {
        const bool moving = (state == CAPTURE_P1_ALIGN_TURN ||
                             state == CAPTURE_P1_FINAL_DRIVE ||
                             state == CAPTURE_P1_REJECT_BACK);
        if (moving)
        {
            chassis_brake_stop();
            taskENTER_CRITICAL();
            ctx.status.state = CAPTURE_P1_WAIT_STOP;
            ctx.status.state_enter_ms = now_ms;
            ctx.wait_stop_abort = true;
            ctx.pending_result = CAPTURE_P1_RES_ABORTED;
            ctx.abort_requested = false;
            taskEXIT_CRITICAL();
        }
        else if (state == CAPTURE_P1_WAIT_STOP || state == CAPTURE_P1_WAIT_REJECT_STOP)
        {
            taskENTER_CRITICAL();
            ctx.wait_stop_abort = true;
            ctx.pending_result = CAPTURE_P1_RES_ABORTED;
            ctx.abort_requested = false;
            taskEXIT_CRITICAL();
        }
        else
        {
            publish_finish(CAPTURE_P1_RES_ABORTED, now_ms);
        }
        return;
    }

    switch (state)
    {
    case CAPTURE_P1_OPEN_WAIT:
        step_open_wait(now_ms);
        break;
    case CAPTURE_P1_PRE_SCAN:
        step_pre_scan(now_ms);
        break;
    case CAPTURE_P1_ALIGN_TURN:
        step_align_turn(now_ms);
        break;
    case CAPTURE_P1_FINAL_DRIVE:
        step_final_drive(now_ms);
        break;
    case CAPTURE_P1_WAIT_STOP:
        step_wait_stop(now_ms);
        break;
    case CAPTURE_P1_CLOSING:
        step_closing(now_ms);
        break;
    case CAPTURE_P1_POST_VERIFY:
        step_post_verify(now_ms);
        break;
    case CAPTURE_P1_REJECT_OPEN:
        step_reject_open(now_ms);
        break;
    case CAPTURE_P1_REJECT_BACK:
        step_reject_back(now_ms);
        break;
    case CAPTURE_P1_WAIT_REJECT_STOP:
        step_wait_reject_stop(now_ms);
        break;
    default:
        break;
    }
}

bool capture_p1_is_active(void)
{
    taskENTER_CRITICAL();
    const bool active = (ctx.status.state != CAPTURE_P1_IDLE);
    taskEXIT_CRITICAL();
    return active;
}

void capture_p1_get_status(capture_p1_status_t *out)
{
    if (out == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *out = ctx.status;
    taskEXIT_CRITICAL();
}

const char *capture_p1_state_name(capture_p1_state_t state)
{
    switch (state)
    {
    case CAPTURE_P1_IDLE:
        return "IDLE";
    case CAPTURE_P1_OPEN_WAIT:
        return "OPEN_WAIT";
    case CAPTURE_P1_PRE_SCAN:
        return "PRE_SCAN";
    case CAPTURE_P1_ALIGN_TURN:
        return "ALIGN_TURN";
    case CAPTURE_P1_FINAL_DRIVE:
        return "FINAL_DRIVE";
    case CAPTURE_P1_WAIT_STOP:
        return "WAIT_STOP";
    case CAPTURE_P1_CLOSING:
        return "CLOSING";
    case CAPTURE_P1_POST_VERIFY:
        return "POST_VERIFY";
    case CAPTURE_P1_REJECT_OPEN:
        return "REJECT_OPEN";
    case CAPTURE_P1_REJECT_BACK:
        return "REJECT_BACK";
    case CAPTURE_P1_WAIT_REJECT_STOP:
        return "WAIT_REJECT";
    default:
        return "UNKNOWN";
    }
}

const char *capture_p1_result_name(capture_p1_result_t result)
{
    switch (result)
    {
    case CAPTURE_P1_RES_NONE:
        return "NONE";
    case CAPTURE_P1_RES_OK:
        return "OK";
    case CAPTURE_P1_RES_ABORTED:
        return "ABORTED";
    case CAPTURE_P1_RES_EMPTY:
        return "EMPTY";
    case CAPTURE_P1_RES_BLUE_HAZARD:
        return "BLUE_HAZARD";
    case CAPTURE_P1_RES_BLUE_REJECTED:
        return "BLUE_REJECTED";
    case CAPTURE_P1_RES_FIRST_TRIP_INVALID:
        return "FIRST_INVALID";
    case CAPTURE_P1_RES_MIXED_REJECTED:
        return "MIXED_REJECTED";
    case CAPTURE_P1_RES_SCAN_TIMEOUT:
        return "SCAN_TIMEOUT";
    case CAPTURE_P1_RES_CHASSIS_ERR:
        return "CHASSIS_ERR";
    default:
        return "UNKNOWN";
    }
}

const char *capture_p1_load_name(capture_p1_load_type_t type)
{
    switch (type)
    {
    case CAPTURE_LOAD_NONE:
        return "NONE";
    case CAPTURE_LOAD_SUPPLY:
        return "SUPPLY";
    case CAPTURE_LOAD_CASUALTY:
        return "CASUALTY";
    default:
        return "UNKNOWN";
    }
}
