#include "approach_p0.h"

#include "bsp/servo.h"
#include "config/chassis_config.h"
#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "config/vision_config.h"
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

#define APPROACH_DRIVE_MIN_TIMEOUT_MS 500U
#define APPROACH_DRIVE_EXTRA_TIMEOUT_MS 1200U
#define APPROACH_TURN_RELEASE_TIMEOUT_MS 300U

typedef struct
{
    approach_p0_status_t status;
    approach_p0_result_t pending_result;
    bool abort_requested;
    bool first_trip;
    bool unlocked_mode;
    mission_select_unlocked_opts_t unlocked_opts;
    approach_p0_target_hint_t hint;
    bool turn_waiting_release;
    bool saw_moving_before_lock;
    bool has_lock_stopped_gate;
    uint32_t lock_stopped_ms;
    bool has_lock_first_frame;
    uint32_t lock_first_frame_ms;
    uint32_t lock_sample_start_ms;
    uint8_t lock_misses;
    bool lock_switched_once;
    bool two_hop_pending;
    bool lock_need_mid_hop;
    float planned_stop_x_mm;
    uint32_t turn_release_ms;
    uint32_t start_ms;
    mission_frame_tracker_t frame;
    float lock_x[MISSION_APPROACH_LOCK_FRAMES];
    float lock_y[MISSION_APPROACH_LOCK_FRAMES];
    uint8_t lock_member_count;
    uint8_t lock_member_class[2];
    float lock_member_x[MISSION_APPROACH_LOCK_FRAMES][2];
    float lock_member_y[MISSION_APPROACH_LOCK_FRAMES][2];
} approach_p0_ctx_t;

static approach_p0_ctx_t ctx;
static approach_p0_opts_refresh_fn_t opts_refresh_cb = NULL;

/* 以下工作缓存仅由 robot_task 在 approach_p0_step() 调用链中单线程访问，
 * 静态分配避免大结构体（尤其 vision_snapshot_t）撑爆控制任务栈；
 * 跨任务入口 approach_p0_start() / abort() 禁止访问这些缓存。 */
static vision_snapshot_t work_snap;
static vision_geo_primary_t work_primary;
static mission_select_result_t work_first_sel;
static mission_select_unlocked_result_t work_unlocked_sel;
static vision_base_nav_t work_base_nav;
static wheel_io_status_t work_wheel;
static chassis_status_t work_chassis;
static heading_status_t work_heading;

static void publish_finish(approach_p0_result_t result, uint32_t now_ms)
{
    taskENTER_CRITICAL();
    ctx.status.state = APPROACH_P0_IDLE;
    ctx.status.result = result;
    ctx.status.elapsed_ms = now_ms - ctx.start_ms;
    ctx.pending_result = APPROACH_P0_RES_NONE;
    ctx.abort_requested = false;
    ctx.turn_waiting_release = false;
    mission_owner_release(MISSION_OWNER_APPROACH);
    taskEXIT_CRITICAL();
}

static void enter_wait_stop(approach_p0_result_t result, uint32_t now_ms)
{
    taskENTER_CRITICAL();
    ctx.status.state = APPROACH_P0_WAIT_STOP;
    ctx.status.state_enter_ms = now_ms;
    ctx.status.elapsed_ms = now_ms - ctx.start_ms;
    ctx.pending_result = result;
    ctx.abort_requested = false;
    ctx.turn_waiting_release = false;
    taskEXIT_CRITICAL();
}

static void trigger_brake_and_wait(approach_p0_result_t result, uint32_t now_ms)
{
    chassis_brake_stop();
    enter_wait_stop(result, now_ms);
}

typedef struct
{
    uint32_t capture_ms;
    uint32_t now_ms;
} approach_comp_ctx_t;

static bool approach_compensate_pt(void *user_ctx, float x_in_mm, float y_in_mm,
                                   float *out_x_mm, float *out_y_mm)
{
    const approach_comp_ctx_t *c = (const approach_comp_ctx_t *)user_ctx;
    return motion_history_compensate_point(c->capture_ms, c->now_ms, x_in_mm, y_in_mm,
                                           out_x_mm, out_y_mm);
}

/* 统一 P0 预检与行进态蓝块走廊检测：手动默认单段 125 mm 走廊，首趟（+35 mm）与解锁态（+25 mm）共用两段式阶梯走廊，
 * 行进态传入 compensate=true 扣除视觉运动延迟，彻底收口静/动断层。 */
static bool check_approach_blue_hazard(const vision_snapshot_t *snap, const servo_status_t *servo,
                                       uint32_t now_ms, float ray_angle_rad, float dist_mm,
                                       bool two_stage, float margin_mm, bool compensate,
                                       uint32_t capture_ms)
{
    if (snap == NULL || !snap->fresh)
    {
        return false;
    }
    approach_comp_ctx_t comp_ctx = {.capture_ms = capture_ms, .now_ms = now_ms};
    vision_geo_corridor_query_t q = {
        .hazard_class_mask = VISION_MASK_BLUE_ONLY,
        .min_score_permille = VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
        .ray_angle_rad = ray_angle_rad,
        .transform_fn = compensate ? approach_compensate_pt : NULL,
        .transform_ctx = compensate ? &comp_ctx : NULL
    };
    if (two_stage)
    {
        q.body_max_x_mm = dist_mm + MISSION_VEHICLE_SHOVEL_X_MM + margin_mm;
        q.body_half_y_mm = MISSION_VEHICLE_BODY_HALF_Y_MM;
        q.claw_max_x_mm = dist_mm + MISSION_VEHICLE_CLAW_CLOSED_X_MM + margin_mm;
        q.claw_half_y_mm = MISSION_VEHICLE_CLAW_CLOSED_HALF_Y_MM;
        q.bottom_clip_min_x_mm = 260.0f;
    }
    else
    {
        q.body_max_x_mm = dist_mm;
        q.body_half_y_mm = MISSION_APPROACH_CORRIDOR_HALF_Y_MM;
        q.claw_max_x_mm = 0.0f;
        q.claw_half_y_mm = 0.0f;
        q.bottom_clip_min_x_mm = VISION_GEO_MAX_X_MM;
    }
    return vision_geo_has_corridor_hazard_ex(snap, servo, now_ms, &q, NULL);
}

static void build_unlocked_primary_hint(const approach_p0_target_hint_t *hint,
                                        mission_select_target_hint_t *out)
{
    memset(out, 0, sizeof(*out));
    out->class_b = 0xFFU;
    if (hint == NULL || !hint->valid)
    {
        return;
    }

    float exp_bearing_deg = 0.0f;
    if (hint->has_abs_yaw)
    {
        heading_get_status(&work_heading);
        if (work_heading.valid)
        {
            exp_bearing_deg = mission_wrap_deg_180(
                (hint->target_yaw_rad - work_heading.yaw_rad) * MISSION_RAD_TO_DEG);
        }
    }

    uint8_t class_b = 0xFFU;
    if (hint->pick_kind == MISSION_PICK_GREEN_GREEN)
    {
        class_b = VISION_CLASS_GREEN_CUBE;
    }
    else if (hint->pick_kind == MISSION_PICK_BLACK_BLACK)
    {
        class_b = VISION_CLASS_BLACK_PYRAMID;
    }
    else if (hint->pick_kind == MISSION_PICK_GREEN_BLACK)
    {
        class_b = (hint->class_id == VISION_CLASS_GREEN_CUBE) ? VISION_CLASS_BLACK_PYRAMID
                                                              : VISION_CLASS_GREEN_CUBE;
    }

    out->valid = true;
    out->pick_kind = hint->pick_kind;
    out->class_a = hint->class_id;
    out->class_b = class_b;
    out->exp_bearing_deg = exp_bearing_deg;
    out->exp_range_mm = hint->expected_range_mm;
}

static void record_lock_local_pose(uint8_t member_count, const uint8_t cls[2],
                                   const float mx[2], const float my[2], float range_mm)
{
    float px = 0.0f;
    float py = 0.0f;
    float pyaw = 0.0f;
    if (member_count == 0U || member_count > 2U ||
        !motion_history_get_local_pose(&px, &py, &pyaw))
    {
        taskENTER_CRITICAL();
        ctx.status.has_lock_local = false;
        ctx.status.lock_member_count = 0U;
        ctx.status.lock_range_mm = range_mm;
        taskEXIT_CRITICAL();
        return;
    }

    const float c = cosf(pyaw);
    const float s = sinf(pyaw);
    float lx[2] = {0.0f, 0.0f};
    float ly[2] = {0.0f, 0.0f};
    uint8_t lc[2] = {0xFFU, 0xFFU};
    for (uint8_t i = 0U; i < member_count; i++)
    {
        lc[i] = cls[i];
        lx[i] = px + mx[i] * c - my[i] * s;
        ly[i] = py + mx[i] * s + my[i] * c;
    }

    taskENTER_CRITICAL();
    ctx.status.has_lock_local = true;
    ctx.status.lock_member_count = member_count;
    ctx.status.lock_member_class[0] = lc[0];
    ctx.status.lock_member_class[1] = lc[1];
    ctx.status.lock_local_x_mm[0] = lx[0];
    ctx.status.lock_local_x_mm[1] = lx[1];
    ctx.status.lock_local_y_mm[0] = ly[0];
    ctx.status.lock_local_y_mm[1] = ly[1];
    ctx.status.lock_range_mm = range_mm;
    taskEXIT_CRITICAL();
}

static bool has_opp_base_hazard(const vision_snapshot_t *snap, const servo_status_t *servo,
                                uint32_t now_ms, bool team_is_red)
{
    vision_geo_eval_base_nav(snap, servo, now_ms, team_is_red,
                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &work_base_nav);
    return mission_has_opp_base_hazard(&work_base_nav);
}

static void start_drive_phase(uint32_t now_ms)
{
    const float drive_mm = ctx.status.planned_drive_mm;
    const float v_mm_s = ctx.status.cruise_v_mm_s;
    const float cruise_ms = (drive_mm * 1000.0f) / v_mm_s;
    const float decel_ms = (v_mm_s * 1000.0f) / CHASSIS_STRAIGHT_DECEL_MM_S2;
    uint32_t timeout_ms = (uint32_t)(cruise_ms + decel_ms) + APPROACH_DRIVE_EXTRA_TIMEOUT_MS;
    if (timeout_ms < APPROACH_DRIVE_MIN_TIMEOUT_MS)
    {
        timeout_ms = APPROACH_DRIVE_MIN_TIMEOUT_MS;
    }
    if (timeout_ms > CHASSIS_COMMAND_MAX_MS)
    {
        timeout_ms = CHASSIS_COMMAND_MAX_MS;
    }

    if (!chassis_start_straight(v_mm_s, timeout_ms, drive_mm))
    {
        publish_finish(APPROACH_P0_RES_CHASSIS_ERR, now_ms);
        return;
    }

    mission_frame_sync(&ctx.frame, now_ms, &work_snap);
    taskENTER_CRITICAL();
    ctx.status.state = APPROACH_P0_DRIVING;
    ctx.status.state_enter_ms = now_ms;
    ctx.status.remaining_mm = drive_mm;
    ctx.status.miss_frames = 0U;
    ctx.status.jump_frames = 0U;
    ctx.turn_waiting_release = false;
    taskEXIT_CRITICAL();
}

static void step_locking(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >= MISSION_APPROACH_LOCK_TIMEOUT_MS)
    {
        publish_finish(APPROACH_P0_RES_LOCK_TIMEOUT, now_ms);
        return;
    }
    if (ctx.unlocked_mode && ctx.has_lock_first_frame &&
        (uint32_t)(now_ms - ctx.lock_first_frame_ms) >= MISSION_MATCH_LOCK_STATIC_WINDOW_MS)
    {
        publish_finish(APPROACH_P0_RES_LOCK_TIMEOUT, now_ms);
        return;
    }

    if (!wheel_io_is_stopped())
    {
        ctx.saw_moving_before_lock = true;
        return;
    }
    if (ctx.saw_moving_before_lock)
    {
        ctx.saw_moving_before_lock = false;
        ctx.has_lock_stopped_gate = true;
        ctx.lock_stopped_ms = now_ms;
        mission_frame_sync(&ctx.frame, now_ms, &work_snap);
    }

    servo_status_t servo;
    servo_get_status(&servo);
    if (servo.gimbal_pose != SERVO_GIMBAL_SEARCH || vision_geo_is_settling(&servo, now_ms))
    {
        return;
    }

    vision_obs_get_snapshot(now_ms, &work_snap);
    const bool link_ok = ctx.unlocked_mode
                             ? (work_snap.link_state == VISION_LINK_OK_TARGETS ||
                                work_snap.link_state == VISION_LINK_OK_EMPTY)
                             : (work_snap.link_state == VISION_LINK_OK_TARGETS);
    if (!work_snap.fresh || !link_ok)
    {
        return;
    }
    const uint32_t capture_ms = motion_history_estimate_capture_ms(now_ms, &work_snap);
    if (!mission_is_settled_at(servo.gimbal_changed_ms, VISION_GIMBAL_SETTLE_MS, capture_ms, now_ms))
    {
        return;
    }
    if (ctx.has_lock_stopped_gate &&
        !mission_is_captured_after(capture_ms, ctx.lock_stopped_ms, now_ms))
    {
        return;
    }
    if (!mission_frame_accept_new(&ctx.frame, &work_snap))
    {
        return;
    }

    uint8_t cand_class_id = 0U;
    float cand_x_mm = 0.0f;
    float cand_y_mm = 0.0f;
    uint8_t cand_member_count = 1U;
    uint8_t cand_member_class[2] = {0xFFU, 0xFFU};
    float cand_member_x[2] = {0.0f, 0.0f};
    float cand_member_y[2] = {0.0f, 0.0f};

    if (ctx.first_trip)
    {
        /* 首趟模式锁点强制复用首趟定向隔离单绿过滤；携有效 Hint 时优先锚定同一合法单绿，绝不绕过安全过滤。 */
        float exp_bearing_deg = 0.0f;
        if (ctx.hint.valid && ctx.hint.has_abs_yaw)
        {
            heading_get_status(&work_heading);
            if (work_heading.valid)
            {
                exp_bearing_deg = mission_wrap_deg_180(
                    (ctx.hint.target_yaw_rad - work_heading.yaw_rad) * MISSION_RAD_TO_DEG);
            }
        }
        if (!mission_select_first_trip_green_hint(&work_snap, &servo, now_ms,
                                                  ctx.status.team_is_red,
                                                  VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
                                                  ctx.hint.valid, exp_bearing_deg,
                                                  ctx.hint.expected_range_mm, &work_first_sel))
        {
            return;
        }
        cand_class_id = work_first_sel.target.class_id;
        cand_x_mm = work_first_sel.geo.x_mm;
        cand_y_mm = work_first_sel.geo.y_mm;
        cand_member_class[0] = cand_class_id;
        cand_member_x[0] = cand_x_mm;
        cand_member_y[0] = cand_y_mm;
        ctx.status.capture_mask = VISION_MASK_GREEN_ONLY;
        ctx.status.pick_kind = MISSION_PICK_GREEN_SINGLE;
    }
    else if (ctx.unlocked_mode)
    {
        if (!ctx.has_lock_first_frame)
        {
            ctx.has_lock_first_frame = true;
            ctx.lock_first_frame_ms = now_ms;
        }
        if (ctx.status.lock_samples > 0U &&
            (uint32_t)(now_ms - ctx.lock_sample_start_ms) > MISSION_MATCH_LOCK_SAMPLE_SPAN_MS)
        {
            ctx.status.lock_samples = 0U;
        }

        if (opts_refresh_cb != NULL)
        {
            const uint8_t saved_mask = ctx.status.class_mask;
            opts_refresh_cb(now_ms, &ctx.unlocked_opts);
            if (saved_mask != 0U)
            {
                ctx.unlocked_opts.class_mask = saved_mask;
            }
        }
        ctx.unlocked_opts.obs_mode = MISSION_SEL_OBS_STATIC;
        ctx.unlocked_opts.challenger_hint.valid = false;
        build_unlocked_primary_hint(&ctx.hint, &ctx.unlocked_opts.primary_hint);

        const bool has_best =
            (work_snap.link_state == VISION_LINK_OK_TARGETS) &&
            mission_select_unlocked_target(&work_snap, &servo, now_ms, ctx.status.team_is_red,
                                           VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
                                           &ctx.unlocked_opts, &work_unlocked_sel);

        const mission_select_candidate_t *picked_cand = NULL;
        bool use_best = false;

        if (ctx.hint.valid)
        {
            const mission_select_hint_status_t hst =
                (work_snap.link_state == VISION_LINK_OK_EMPTY)
                    ? MISSION_HINT_MISSING
                    : work_unlocked_sel.primary_hint_status;
            if (hst == MISSION_HINT_OK && work_unlocked_sel.primary_hint_cand.valid)
            {
                picked_cand = &work_unlocked_sel.primary_hint_cand;
                ctx.lock_misses = 0U;
            }
            else if (hst == MISSION_HINT_CONFLICT)
            {
                if (ctx.hint.from_wide_orange && work_unlocked_sel.rejected_wide_orange > 0U)
                {
                    ctx.status.wide_orange_rejected = true;
                }
                ctx.status.lock_samples = 0U;
                if (!ctx.lock_switched_once && has_best)
                {
                    ctx.lock_switched_once = true;
                    ctx.hint.valid = false;
                    ctx.lock_misses = 0U;
                    use_best = true;
                }
                else
                {
                    ctx.lock_misses++;
                    if ((ctx.status.wide_orange_rejected && ctx.lock_misses >= 2U) ||
                        ctx.lock_misses >= 3U)
                    {
                        /* 连续 3 帧确认 Hint 冲突且视野内无其他合法替代目标，立即提前结束避免干等满 600 ms。 */
                        publish_finish(APPROACH_P0_RES_LOCK_TIMEOUT, now_ms);
                    }
                    return;
                }
            }
            else
            {
                /* 隔帧漏检保留 1 帧容错，连续 2 帧缺失才允许单次切换至同视野最优合法候选。 */
                ctx.lock_misses++;
                if (ctx.lock_misses < 2U)
                {
                    return;
                }
                ctx.status.lock_samples = 0U;
                if (!ctx.lock_switched_once && has_best)
                {
                    ctx.lock_switched_once = true;
                    ctx.hint.valid = false;
                    ctx.lock_misses = 0U;
                    use_best = true;
                }
                else
                {
                    return;
                }
            }
        }
        else
        {
            if (!has_best)
            {
                ctx.lock_misses++;
                if (ctx.lock_misses >= 2U)
                {
                    ctx.status.lock_samples = 0U;
                }
                return;
            }
            ctx.lock_misses = 0U;
            use_best = true;
        }

        if (picked_cand != NULL)
        {
            cand_class_id = picked_cand->locked_class_id;
            cand_x_mm = picked_cand->geo.x_mm;
            cand_y_mm = picked_cand->geo.y_mm;
            cand_member_count = picked_cand->member_count;
            cand_member_class[0] = picked_cand->member_class[0];
            cand_member_class[1] = picked_cand->member_class[1];
            cand_member_x[0] = picked_cand->member_x_mm[0];
            cand_member_x[1] = picked_cand->member_x_mm[1];
            cand_member_y[0] = picked_cand->member_y_mm[0];
            cand_member_y[1] = picked_cand->member_y_mm[1];
            ctx.status.capture_mask = picked_cand->capture_mask;
            ctx.status.pick_kind = picked_cand->kind;
            ctx.lock_need_mid_hop = picked_cand->need_mid_hop;
        }
        else if (use_best)
        {
            cand_class_id = work_unlocked_sel.locked_class_id;
            cand_x_mm = work_unlocked_sel.geo.x_mm;
            cand_y_mm = work_unlocked_sel.geo.y_mm;
            cand_member_count = work_unlocked_sel.member_count;
            cand_member_class[0] = work_unlocked_sel.member_class[0];
            cand_member_class[1] = work_unlocked_sel.member_class[1];
            cand_member_x[0] = work_unlocked_sel.member_x_mm[0];
            cand_member_x[1] = work_unlocked_sel.member_x_mm[1];
            cand_member_y[0] = work_unlocked_sel.member_y_mm[0];
            cand_member_y[1] = work_unlocked_sel.member_y_mm[1];
            ctx.status.capture_mask = work_unlocked_sel.capture_mask;
            ctx.status.pick_kind = work_unlocked_sel.kind;
            ctx.lock_need_mid_hop = work_unlocked_sel.need_mid_hop;
        }
        else
        {
            return;
        }
    }
    else
    {
        vision_geo_select_primary(&work_snap, &servo, now_ms, ctx.status.class_mask,
                                  VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &work_primary);
        if (!work_primary.has_target)
        {
            return;
        }
        cand_class_id = work_primary.target.class_id;
        cand_x_mm = work_primary.geo.x_mm;
        cand_y_mm = work_primary.geo.y_mm;
        cand_member_class[0] = cand_class_id;
        cand_member_x[0] = cand_x_mm;
        cand_member_y[0] = cand_y_mm;
        ctx.status.capture_mask = ctx.status.class_mask;
        ctx.status.pick_kind = MISSION_PICK_NONE;
    }

    /* 若连采期间目标类别、成员数或空间位置剧烈跳变，清空前序样本重新连采，避免不同物块混求中值。 */
    if (ctx.status.lock_samples > 0U)
    {
        const uint8_t prev = (uint8_t)(ctx.status.lock_samples - 1U);
        const float jump = hypotf(cand_x_mm - ctx.lock_x[prev],
                                  cand_y_mm - ctx.lock_y[prev]);
        if (cand_class_id != ctx.status.locked_class_id ||
            cand_member_count != ctx.lock_member_count ||
            jump > MISSION_APPROACH_JUMP_MAX_MM)
        {
            ctx.status.lock_samples = 0U;
        }
        else if (cand_member_count == 2U)
        {
            const bool direct_cls = (cand_member_class[0] == ctx.lock_member_class[0] &&
                                     cand_member_class[1] == ctx.lock_member_class[1]);
            const bool swap_cls = (cand_member_class[0] == ctx.lock_member_class[1] &&
                                   cand_member_class[1] == ctx.lock_member_class[0]);
            if (!direct_cls && !swap_cls)
            {
                ctx.status.lock_samples = 0U;
            }
            else if (swap_cls)
            {
                const float d_direct =
                    hypotf(cand_member_x[0] - ctx.lock_member_x[prev][0],
                           cand_member_y[0] - ctx.lock_member_y[prev][0]) +
                    hypotf(cand_member_x[1] - ctx.lock_member_x[prev][1],
                           cand_member_y[1] - ctx.lock_member_y[prev][1]);
                const float d_swap =
                    hypotf(cand_member_x[0] - ctx.lock_member_x[prev][1],
                           cand_member_y[0] - ctx.lock_member_y[prev][1]) +
                    hypotf(cand_member_x[1] - ctx.lock_member_x[prev][0],
                           cand_member_y[1] - ctx.lock_member_y[prev][0]);
                if (!direct_cls || d_swap < d_direct)
                {
                    const uint8_t tc = cand_member_class[0];
                    const float tx = cand_member_x[0];
                    const float ty = cand_member_y[0];
                    cand_member_class[0] = cand_member_class[1];
                    cand_member_x[0] = cand_member_x[1];
                    cand_member_y[0] = cand_member_y[1];
                    cand_member_class[1] = tc;
                    cand_member_x[1] = tx;
                    cand_member_y[1] = ty;
                }
            }
        }
    }

    const uint8_t idx = ctx.status.lock_samples;
    if (idx == 0U)
    {
        ctx.lock_sample_start_ms = now_ms;
        ctx.lock_member_count = cand_member_count;
        ctx.lock_member_class[0] = cand_member_class[0];
        ctx.lock_member_class[1] = cand_member_class[1];
    }
    ctx.lock_x[idx] = cand_x_mm;
    ctx.lock_y[idx] = cand_y_mm;
    ctx.lock_member_x[idx][0] = cand_member_x[0];
    ctx.lock_member_x[idx][1] = cand_member_x[1];
    ctx.lock_member_y[idx][0] = cand_member_y[0];
    ctx.lock_member_y[idx][1] = cand_member_y[1];
    ctx.status.locked_class_id = cand_class_id;
    ctx.status.lock_samples = (uint8_t)(idx + 1U);

    const uint8_t req_frames =
        ctx.unlocked_mode
            ? MISSION_APPROACH_LOCK_FRAMES_UNLOCKED
            : (ctx.first_trip ? MISSION_APPROACH_LOCK_FRAMES_FIRST : MISSION_APPROACH_LOCK_FRAMES);
    if (ctx.status.lock_samples < req_frames)
    {
        return;
    }

    const float x0 = (req_frames == 2U)
                         ? (0.5f * (ctx.lock_x[0] + ctx.lock_x[1]))
                         : mission_median3f(ctx.lock_x[0], ctx.lock_x[1], ctx.lock_x[2]);
    const float y0 = (req_frames == 2U)
                         ? (0.5f * (ctx.lock_y[0] + ctx.lock_y[1]))
                         : mission_median3f(ctx.lock_y[0], ctx.lock_y[1], ctx.lock_y[2]);
    float final_mx[2] = {x0, 0.0f};
    float final_my[2] = {y0, 0.0f};
    for (uint8_t m = 0U; m < ctx.lock_member_count && m < 2U; m++)
    {
        final_mx[m] = (req_frames == 2U)
                          ? (0.5f * (ctx.lock_member_x[0][m] + ctx.lock_member_x[1][m]))
                          : mission_median3f(ctx.lock_member_x[0][m], ctx.lock_member_x[1][m],
                                             ctx.lock_member_x[2][m]);
        final_my[m] = (req_frames == 2U)
                          ? (0.5f * (ctx.lock_member_y[0][m] + ctx.lock_member_y[1][m]))
                          : mission_median3f(ctx.lock_member_y[0][m], ctx.lock_member_y[1][m],
                                             ctx.lock_member_y[2][m]);
    }
    const float r0 = hypotf(x0, y0);
    const float turn_rad = atan2f(y0, x0);
    const float turn_deg = turn_rad * MISSION_RAD_TO_DEG;
    const bool two_stage = (ctx.unlocked_mode || ctx.first_trip);
    float raw_drive_mm = r0 - MISSION_APPROACH_OVERLAP_X_MM;
    const bool need_mid_hop =
        ctx.unlocked_mode && ctx.lock_need_mid_hop && r0 > VISION_GEO_FINE_MAX_X_MM;
    if (two_stage && !ctx.two_hop_pending &&
        (raw_drive_mm > MISSION_APPROACH_TWO_HOP_TRIG_MM || need_mid_hop))
    {
        /* 远距（> 1350 mm 或 COARSE 附近存在非蓝邻块）采用两跳：首跳先抵近至 600 mm 精测带重锁。 */
        raw_drive_mm = r0 - MISSION_APPROACH_HOP_STOP_X_MM;
        if (raw_drive_mm > 1350.0f)
        {
            raw_drive_mm = 1350.0f;
        }
        ctx.two_hop_pending = true;
        ctx.status.mid_hop_used = true;
    }
    else
    {
        ctx.two_hop_pending = false;
    }
    ctx.lock_need_mid_hop = false;
    const float drive_mm = (raw_drive_mm > 0.0f) ? raw_drive_mm : 0.0f;
    ctx.planned_stop_x_mm = r0 - drive_mm;

    taskENTER_CRITICAL();
    ctx.status.locked_x_mm = x0;
    ctx.status.locked_y_mm = y0;
    ctx.status.planned_turn_deg = turn_deg;
    ctx.status.planned_drive_mm = drive_mm;
    ctx.status.remaining_mm = drive_mm;
    taskEXIT_CRITICAL();
    record_lock_local_pose(ctx.lock_member_count, ctx.lock_member_class, final_mx, final_my, r0);

    /* 启动前安全预检：|θ| <= 2° 按车头 0° 轴检查，与选块实际直行方向完全一致。 */
    if (drive_mm > MISSION_APPROACH_MIN_DRIVE_MM ||
        fabsf(turn_deg) > MISSION_APPROACH_TURN_DEADBAND_DEG)
    {
        const float ray_rad =
            (fabsf(turn_deg) > MISSION_APPROACH_TURN_DEADBAND_DEG) ? turn_rad : 0.0f;
        const float pre_dist =
            two_stage ? drive_mm : (drive_mm + MISSION_APPROACH_OVERLAP_X_MM + 40.0f);
        const float margin_mm = ctx.unlocked_mode ? MISSION_CORRIDOR_UNLOCKED_MARGIN_MM
                                                  : MISSION_FIRST_CORRIDOR_MARGIN_MM;
        if (check_approach_blue_hazard(&work_snap, &servo, now_ms, ray_rad, pre_dist,
                                       two_stage, margin_mm, false, 0U))
        {
            publish_finish(APPROACH_P0_RES_BLUE_HAZARD, now_ms);
            return;
        }
        if (has_opp_base_hazard(&work_snap, &servo, now_ms, ctx.status.team_is_red))
        {
            publish_finish(APPROACH_P0_RES_OPP_BASE, now_ms);
            return;
        }
    }

    if (fabsf(turn_deg) > MISSION_APPROACH_TURN_DEADBAND_DEG)
    {
        if (!chassis_start_turn(turn_deg))
        {
            publish_finish(APPROACH_P0_RES_CHASSIS_ERR, now_ms);
            return;
        }
        taskENTER_CRITICAL();
        ctx.status.state = APPROACH_P0_TURNING;
        ctx.status.state_enter_ms = now_ms;
        ctx.turn_waiting_release = false;
        taskEXIT_CRITICAL();
        return;
    }

    if (drive_mm <= MISSION_APPROACH_MIN_DRIVE_MM)
    {
        publish_finish(APPROACH_P0_RES_OK, now_ms);
        return;
    }

    start_drive_phase(now_ms);
}

static void step_turning(uint32_t now_ms)
{
    chassis_get_status(&work_chassis);
    const mission_chassis_outcome_t outcome = mission_chassis_check_done(&work_chassis);
    if (outcome == MISSION_CHASSIS_RUNNING)
    {
        return;
    }
    if (outcome == MISSION_CHASSIS_ABORTED)
    {
        publish_finish(APPROACH_P0_RES_ABORTED, now_ms);
        return;
    }
    if (outcome != MISSION_CHASSIS_DONE)
    {
        publish_finish(APPROACH_P0_RES_CHASSIS_ERR, now_ms);
        return;
    }

    if (ctx.status.planned_drive_mm <= MISSION_APPROACH_MIN_DRIVE_MM)
    {
        enter_wait_stop(APPROACH_P0_RES_OK, now_ms);
        return;
    }

    /* chassis 转向收尾调用 wheel_io_stop() 后，需等下一控制拍清掉 stop_pending 再接管直行。 */
    wheel_io_get_status(&work_wheel);
    if (work_wheel.stop_pending || work_wheel.session_claimed ||
        work_wheel.motor.phase_left != MOTOR_OFF || work_wheel.motor.phase_right != MOTOR_OFF)
    {
        if (!ctx.turn_waiting_release)
        {
            ctx.turn_waiting_release = true;
            ctx.turn_release_ms = now_ms;
        }
        else if ((uint32_t)(now_ms - ctx.turn_release_ms) >= APPROACH_TURN_RELEASE_TIMEOUT_MS)
        {
            publish_finish(APPROACH_P0_RES_CHASSIS_ERR, now_ms);
        }
        return;
    }

    start_drive_phase(now_ms);
}

static void step_driving(uint32_t now_ms)
{
    chassis_get_status(&work_chassis);

    float rem = ctx.status.planned_drive_mm - fabsf(work_chassis.distance_mm);
    if (rem < 0.0f)
    {
        rem = 0.0f;
    }
    taskENTER_CRITICAL();
    ctx.status.remaining_mm = rem;
    taskEXIT_CRITICAL();

    const mission_chassis_outcome_t outcome = mission_chassis_check_done(&work_chassis);
    if (outcome != MISSION_CHASSIS_RUNNING)
    {
        if (outcome == MISSION_CHASSIS_DONE)
        {
            taskENTER_CRITICAL();
            ctx.status.remaining_mm = 0.0f;
            taskEXIT_CRITICAL();
            enter_wait_stop(APPROACH_P0_RES_OK, now_ms);
        }
        else if (outcome == MISSION_CHASSIS_ABORTED)
        {
            publish_finish(APPROACH_P0_RES_ABORTED, now_ms);
        }
        else
        {
            enter_wait_stop(APPROACH_P0_RES_CHASSIS_ERR, now_ms);
        }
        return;
    }

    servo_status_t servo;
    servo_get_status(&servo);
    if (vision_geo_is_settling(&servo, now_ms))
    {
        return;
    }

    vision_obs_get_snapshot(now_ms, &work_snap);
    /* 视觉断流、设备故障或持续收到过期帧时绝不盲冲，立即主动电制动停车。 */
    if (vision_obs_is_stale_or_fault(&work_snap, VISION_FRAME_TIMEOUT_MS))
    {
        trigger_brake_and_wait(APPROACH_P0_RES_TARGET_LOST, now_ms);
        return;
    }
    if (!work_snap.fresh ||
        (work_snap.link_state != VISION_LINK_OK_TARGETS &&
         work_snap.link_state != VISION_LINK_OK_EMPTY))
    {
        return;
    }
    const uint32_t capture_ms = motion_history_estimate_capture_ms(now_ms, &work_snap);
    if (!mission_is_settled_at(servo.gimbal_changed_ms, VISION_GIMBAL_SETTLE_MS, capture_ms, now_ms))
    {
        return;
    }
    if (!mission_frame_accept_new(&ctx.frame, &work_snap))
    {
        return;
    }

    /* 哨兵 1：蓝块走廊侵入（手动保持 125 mm 单段；首趟 +35 mm / 解锁 +25 mm 均先扣除视觉运动延迟并用两段式包络）。 */
    const bool two_stage = (ctx.unlocked_mode || ctx.first_trip);
    const float margin_mm = ctx.unlocked_mode ? MISSION_CORRIDOR_UNLOCKED_MARGIN_MM
                                              : MISSION_FIRST_CORRIDOR_MARGIN_MM;
    const float drv_dist =
        two_stage ? rem : (rem + MISSION_APPROACH_OVERLAP_X_MM + 60.0f);
    if (check_approach_blue_hazard(&work_snap, &servo, now_ms, 0.0f, drv_dist,
                                   two_stage, margin_mm, two_stage, capture_ms))
    {
        trigger_brake_and_wait(APPROACH_P0_RES_BLUE_HAZARD, now_ms);
        return;
    }

    /* 哨兵 2：对方基地近距逼近或底边贴边。 */
    if (has_opp_base_hazard(&work_snap, &servo, now_ms, ctx.status.team_is_red))
    {
        trigger_brake_and_wait(APPROACH_P0_RES_OPP_BASE, now_ms);
        return;
    }

    /* 哨兵 3：目标被撞飞/消失（仅在剩余距离 > 320 mm 时启用，避免出 P0 近端底边误报）。 */
    if (rem <= MISSION_APPROACH_SENTINEL_MIN_REM_MM)
    {
        ctx.status.miss_frames = 0U;
        ctx.status.jump_frames = 0U;
        return;
    }

    const float stop_x = (ctx.planned_stop_x_mm > 10.0f) ? ctx.planned_stop_x_mm
                                                         : MISSION_APPROACH_OVERLAP_X_MM;
    const float exp_x = rem + stop_x;
    const float exp_y = 0.0f;
    const uint8_t count = work_snap.detection.target_count <= VISION_MAX_TARGETS
                              ? work_snap.detection.target_count
                              : VISION_MAX_TARGETS;
    const float max_v = (work_snap.detection.img_h > 0U) ? (float)(work_snap.detection.img_h - 1U)
                                                         : 0.0f;

    bool matched = false;
    bool found_same_class = false;
    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *tgt = &work_snap.detection.targets[i];
        const bool cls_match =
            ctx.unlocked_mode && ctx.status.capture_mask != 0U
                ? (tgt->class_id <= VISION_CLASS_BLACK_PYRAMID &&
                   ((uint8_t)(1U << tgt->class_id) & ctx.status.capture_mask) != 0U)
                : (tgt->class_id == ctx.status.locked_class_id);
        if (!cls_match ||
            tgt->score_permille < VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE)
        {
            continue;
        }
        vision_geo_point_t pt;
        vision_geo_status_t pt_st;
        if (ctx.unlocked_mode)
        {
            /* 解锁态高速行进用裸底边投影跟踪，避免加速模糊或紧贴双块被 MERGED_BOX 误判丢点急刹。 */
            float v_bot = (float)tgt->cy + 0.5f * (float)tgt->h;
            if (v_bot > max_v) { v_bot = max_v; }
            pt_st = vision_geo_project_pixel(servo.gimbal_pose, work_snap.detection.img_w,
                                             work_snap.detection.img_h, (float)tgt->cx, v_bot, &pt);
        }
        else
        {
            pt_st = vision_geo_project_target(servo.gimbal_pose, work_snap.detection.img_w,
                                              work_snap.detection.img_h, tgt, &pt);
        }
        if (!vision_geo_is_valid(pt_st))
        {
            continue;
        }

        float x_now = pt.x_mm;
        float y_now = pt.y_mm;
        (void)motion_history_compensate_point(capture_ms, now_ms, pt.x_mm, pt.y_mm,
                                              &x_now, &y_now);
        found_same_class = true;
        if (hypotf(x_now - exp_x, y_now - exp_y) <= MISSION_APPROACH_JUMP_MAX_MM)
        {
            matched = true;
            break;
        }
    }

    if (matched)
    {
        ctx.status.miss_frames = 0U;
        ctx.status.jump_frames = 0U;
    }
    else if (found_same_class)
    {
        ctx.status.jump_frames++;
        ctx.status.miss_frames++;
    }
    else
    {
        ctx.status.jump_frames = 0U;
        ctx.status.miss_frames++;
    }

    const uint8_t max_jumps = ctx.unlocked_mode ? MISSION_APPROACH_MAX_JUMP_FRAMES_UNLOCKED
                                                : MISSION_APPROACH_MAX_JUMP_FRAMES;
    if (ctx.status.jump_frames >= max_jumps ||
        ctx.status.miss_frames >= MISSION_APPROACH_MAX_MISS_FRAMES)
    {
        trigger_brake_and_wait(APPROACH_P0_RES_TARGET_LOST, now_ms);
    }
}

static void step_wait_stop(uint32_t now_ms)
{
    if (wheel_io_is_stopped())
    {
        if (ctx.pending_result == APPROACH_P0_RES_OK && ctx.two_hop_pending)
        {
            /* 远距首跳已平稳停入精测带：无缝重进静止锁点完成第二跳短冲，不退出重扫。 */
            ctx.two_hop_pending = false;
            ctx.hint = (approach_p0_target_hint_t){
                .valid = true,
                .class_id = ctx.status.locked_class_id,
                .pair_class_id =
                    (ctx.lock_member_count == 2U) ? ctx.lock_member_class[1] : 0xFFU,
                .capture_mask = ctx.status.capture_mask,
                .pick_kind = ctx.status.pick_kind,
                .has_abs_yaw = false,
                .target_yaw_rad = 0.0f,
                .expected_range_mm = ctx.planned_stop_x_mm,
                .from_wide_orange = false
            };
            heading_get_status(&work_heading);
            if (work_heading.valid)
            {
                ctx.hint.has_abs_yaw = true;
                ctx.hint.target_yaw_rad = work_heading.yaw_rad;
            }
            ctx.has_lock_stopped_gate = true;
            ctx.lock_stopped_ms = now_ms;
            ctx.has_lock_first_frame = false;
            ctx.lock_misses = 0U;
            ctx.lock_switched_once = false;
            ctx.lock_sample_start_ms = 0U;
            mission_frame_sync(&ctx.frame, now_ms, &work_snap);
            taskENTER_CRITICAL();
            ctx.status.state = APPROACH_P0_LOCKING;
            ctx.status.state_enter_ms = now_ms;
            ctx.status.lock_samples = 0U;
            ctx.status.remaining_mm = 0.0f;
            ctx.pending_result = APPROACH_P0_RES_NONE;
            taskEXIT_CRITICAL();
            return;
        }
        publish_finish(ctx.pending_result, now_ms);
        return;
    }
    if ((uint32_t)(now_ms - ctx.status.state_enter_ms) >= MISSION_APPROACH_WAIT_STOP_TIMEOUT_MS)
    {
        chassis_stop();
        const approach_p0_result_t res =
            (ctx.pending_result == APPROACH_P0_RES_OK) ? APPROACH_P0_RES_CHASSIS_ERR
                                                       : ctx.pending_result;
        publish_finish(res, now_ms);
    }
}

void approach_p0_init(void)
{
    taskENTER_CRITICAL();
    memset(&ctx, 0, sizeof(ctx));
    opts_refresh_cb = NULL;
    mission_owner_release(MISSION_OWNER_APPROACH);
    taskEXIT_CRITICAL();
}

void approach_p0_set_opts_refresh_cb(approach_p0_opts_refresh_fn_t cb)
{
    taskENTER_CRITICAL();
    opts_refresh_cb = cb;
    taskEXIT_CRITICAL();
}

static bool start_internal(uint8_t class_mask, float v_mm_s, bool team_is_red, bool first_trip,
                           bool unlocked_mode, const mission_select_unlocked_opts_t *unlocked_opts,
                           const approach_p0_target_hint_t *hint, uint32_t now_ms)
{
    /* 安全硬约束：强制屏蔽蓝块，并拒绝非法掩码或超限速度。 */
    if ((class_mask & VISION_MASK_BLUE_ONLY) != 0U ||
        (class_mask & VISION_MASK_SAFE_OBJECTS) == 0U ||
        (class_mask & ~VISION_MASK_SAFE_OBJECTS) != 0U)
    {
        return false;
    }
    if (!isfinite(v_mm_s) || v_mm_s < MISSION_V_APPROACH_MIN_MM_S ||
        v_mm_s > MISSION_V_APPROACH_MAX_MM_S)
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
    if (ctx.status.state != APPROACH_P0_IDLE ||
        !mission_owner_try_acquire(MISSION_OWNER_APPROACH))
    {
        taskEXIT_CRITICAL();
        return false;
    }
    memset(&ctx, 0, sizeof(ctx));
    ctx.first_trip = first_trip;
    ctx.unlocked_mode = unlocked_mode;
    if (unlocked_mode && unlocked_opts != NULL)
    {
        ctx.unlocked_opts = *unlocked_opts;
    }
    if ((unlocked_mode || first_trip) && hint != NULL && hint->valid)
    {
        ctx.hint = *hint;
    }
    ctx.unlocked_opts.class_mask = class_mask;
    ctx.status.state = APPROACH_P0_LOCKING;
    ctx.status.result = APPROACH_P0_RES_NONE;
    ctx.status.class_mask = class_mask;
    ctx.status.capture_mask = class_mask;
    ctx.status.team_is_red = team_is_red;
    ctx.status.cruise_v_mm_s = v_mm_s;
    ctx.status.state_enter_ms = now_ms;
    ctx.start_ms = now_ms;
    taskEXIT_CRITICAL();

    /* 确保云台位于 P0 搜寻位；若发生切档，servo 时间戳自动触发 400 ms 稳定丢帧。 */
    servo_status_t servo;
    servo_get_status(&servo);
    if (servo.gimbal_pose != SERVO_GIMBAL_SEARCH)
    {
        servo_set_gimbal(SERVO_GIMBAL_SEARCH);
    }
    return true;
}

bool approach_p0_start(uint8_t class_mask, float v_mm_s, bool team_is_red, uint32_t now_ms)
{
    return start_internal(class_mask, v_mm_s, team_is_red, false, false, NULL, NULL, now_ms);
}

bool approach_p0_start_first_trip(float v_mm_s, bool team_is_red, uint32_t now_ms)
{
    return approach_p0_start_first_trip_hint(NULL, v_mm_s, team_is_red, now_ms);
}

bool approach_p0_start_first_trip_hint(const approach_p0_target_hint_t *hint, float v_mm_s,
                                       bool team_is_red, uint32_t now_ms)
{
    return start_internal(VISION_MASK_GREEN_ONLY, v_mm_s, team_is_red, true, false, NULL, hint,
                          now_ms);
}

bool approach_p0_start_unlocked(const mission_select_unlocked_opts_t *opts, float v_mm_s,
                                bool team_is_red, uint32_t now_ms)
{
    return approach_p0_start_unlocked_hint(opts, NULL, v_mm_s, team_is_red, now_ms);
}

bool approach_p0_start_unlocked_hint(const mission_select_unlocked_opts_t *opts,
                                     const approach_p0_target_hint_t *hint,
                                     float v_mm_s, bool team_is_red, uint32_t now_ms)
{
    const uint8_t mask = (opts != NULL && opts->class_mask != 0U)
                             ? (uint8_t)(opts->class_mask & VISION_MASK_SAFE_OBJECTS)
                             : VISION_MASK_SAFE_OBJECTS;
    return start_internal(mask, v_mm_s, team_is_red, false, true, opts, hint, now_ms);
}

void approach_p0_abort(void)
{
    bool need_brake = false;
    taskENTER_CRITICAL();
    if (ctx.status.state != APPROACH_P0_IDLE)
    {
        ctx.pending_result = APPROACH_P0_RES_ABORTED;
        ctx.abort_requested = true;
        need_brake = (ctx.status.state == APPROACH_P0_TURNING ||
                      ctx.status.state == APPROACH_P0_DRIVING);
    }
    taskEXIT_CRITICAL();

    if (need_brake)
    {
        chassis_brake_stop();
    }
}

void approach_p0_step(uint32_t now_ms)
{
    taskENTER_CRITICAL();
    const approach_p0_state_t state = ctx.status.state;
    const bool abort_req = ctx.abort_requested;
    if (state != APPROACH_P0_IDLE)
    {
        ctx.status.elapsed_ms = now_ms - ctx.start_ms;
    }
    taskEXIT_CRITICAL();

    if (state == APPROACH_P0_IDLE)
    {
        return;
    }

    if (abort_req)
    {
        if (state == APPROACH_P0_LOCKING)
        {
            publish_finish(APPROACH_P0_RES_ABORTED, now_ms);
        }
        else if (state != APPROACH_P0_WAIT_STOP)
        {
            chassis_brake_stop();
            enter_wait_stop(APPROACH_P0_RES_ABORTED, now_ms);
        }
        else
        {
            taskENTER_CRITICAL();
            ctx.abort_requested = false;
            taskEXIT_CRITICAL();
        }
        return;
    }

    switch (state)
    {
    case APPROACH_P0_LOCKING:
        step_locking(now_ms);
        break;
    case APPROACH_P0_TURNING:
        step_turning(now_ms);
        break;
    case APPROACH_P0_DRIVING:
        step_driving(now_ms);
        break;
    case APPROACH_P0_WAIT_STOP:
        step_wait_stop(now_ms);
        break;
    default:
        break;
    }
}

bool approach_p0_is_active(void)
{
    taskENTER_CRITICAL();
    const bool active = (ctx.status.state != APPROACH_P0_IDLE);
    taskEXIT_CRITICAL();
    return active;
}

void approach_p0_get_status(approach_p0_status_t *out)
{
    if (out == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *out = ctx.status;
    taskEXIT_CRITICAL();
}

const char *approach_p0_state_name(approach_p0_state_t state)
{
    switch (state)
    {
    case APPROACH_P0_IDLE:
        return "IDLE";
    case APPROACH_P0_LOCKING:
        return "LOCKING";
    case APPROACH_P0_TURNING:
        return "TURNING";
    case APPROACH_P0_DRIVING:
        return "DRIVING";
    case APPROACH_P0_WAIT_STOP:
        return "WAIT_STOP";
    default:
        return "UNKNOWN";
    }
}

const char *approach_p0_result_name(approach_p0_result_t result)
{
    switch (result)
    {
    case APPROACH_P0_RES_NONE:
        return "NONE";
    case APPROACH_P0_RES_OK:
        return "OK";
    case APPROACH_P0_RES_ABORTED:
        return "ABORTED";
    case APPROACH_P0_RES_BLUE_HAZARD:
        return "BLUE_HAZARD";
    case APPROACH_P0_RES_OPP_BASE:
        return "OPP_BASE";
    case APPROACH_P0_RES_TARGET_LOST:
        return "TARGET_LOST";
    case APPROACH_P0_RES_LOCK_TIMEOUT:
        return "LOCK_TIMEOUT";
    case APPROACH_P0_RES_CHASSIS_ERR:
        return "CHASSIS_ERR";
    default:
        return "UNKNOWN";
    }
}
