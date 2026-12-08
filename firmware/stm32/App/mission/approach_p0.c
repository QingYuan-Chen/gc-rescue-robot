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
#define APPROACH_HINT_MAX_BEARING_ERR_DEG 18.0f
#define APPROACH_HINT_MAX_RANGE_ERR_MM 220.0f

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
    bool two_hop_pending;
    float planned_stop_x_mm;
    uint32_t turn_release_ms;
    uint32_t start_ms;
    mission_frame_tracker_t frame;
    float lock_x[MISSION_APPROACH_LOCK_FRAMES];
    float lock_y[MISSION_APPROACH_LOCK_FRAMES];
} approach_p0_ctx_t;

static approach_p0_ctx_t ctx;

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

/* 锁点阶段在转向之前，沿目标射线方向检查规划走廊内是否存在蓝块（跳过合并框剔除防漏报）。 */
static bool has_ray_blue_hazard(const vision_snapshot_t *snap, const servo_status_t *servo,
                                uint32_t now_ms, float ray_angle_rad, float max_x_mm,
                                float half_width_y_mm)
{
    if (snap == NULL || servo == NULL || !snap->fresh ||
        snap->link_state != VISION_LINK_OK_TARGETS ||
        vision_geo_is_settling(servo, now_ms))
    {
        return false;
    }

    const uint16_t img_w = snap->detection.img_w;
    const uint16_t img_h = snap->detection.img_h;
    if (img_w == 0U || img_h == 0U)
    {
        return false;
    }

    const float c = cosf(ray_angle_rad);
    const float s = sinf(ray_angle_rad);
    const uint8_t count = snap->detection.target_count <= VISION_MAX_TARGETS
                              ? snap->detection.target_count
                              : VISION_MAX_TARGETS;

    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *tgt = &snap->detection.targets[i];
        if (tgt->class_id != VISION_CLASS_BLUE_CUBE ||
            tgt->score_permille < VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE)
        {
            continue;
        }
        const float max_u = (float)(img_w - 1U);
        float v_bot = (float)tgt->cy + 0.5f * (float)tgt->h;
        const bool bottom_clipped = (v_bot >= (float)img_h - 4.0f);
        if (v_bot > (float)(img_h - 1U))
        {
            v_bot = (float)(img_h - 1U);
        }

        /* 投影底边左角、中点、右角并旋至规划直冲走廊坐标系，按二维折线段求交防止边角漏检。 */
        float u_l = (float)tgt->cx - 0.5f * (float)tgt->w;
        float u_r = (float)tgt->cx + 0.5f * (float)tgt->w;
        if (u_l < 0.0f) { u_l = 0.0f; }
        if (u_r > max_u) { u_r = max_u; }
        const float sample_u[3] = {u_l, (float)tgt->cx, u_r};
        float rx[3];
        float ry[3];
        uint8_t n_pts = 0U;
        for (uint8_t k = 0U; k < 3U; k++)
        {
            vision_geo_point_t pt;
            const vision_geo_status_t st =
                vision_geo_project_pixel(servo->gimbal_pose, img_w, img_h, sample_u[k], v_bot, &pt);
            if (vision_geo_is_valid(st) && pt.x_mm > 0.0f)
            {
                rx[n_pts] = pt.x_mm * c + pt.y_mm * s;
                ry[n_pts] = -pt.x_mm * s + pt.y_mm * c;
                n_pts++;
            }
        }
        const float eff_max_x =
            (bottom_clipped && max_x_mm < VISION_GEO_MAX_X_MM) ? VISION_GEO_MAX_X_MM : max_x_mm;
        if (n_pts == 1U)
        {
            if (rx[0] > 0.0f && rx[0] <= eff_max_x && fabsf(ry[0]) <= half_width_y_mm)
            {
                return true;
            }
        }
        else
        {
            for (uint8_t k = 0U; k + 1U < n_pts; k++)
            {
                if (vision_geo_segment_hits_corridor(rx[k], ry[k], rx[k + 1U], ry[k + 1U],
                                                     eff_max_x, half_width_y_mm, NULL, NULL))
                {
                    return true;
                }
            }
        }
    }
    return false;
}

/* 解锁态两段式阶梯蓝块走廊检测（选块/P0预检/P0行进共用整车停稳包络：前铲 112 mm + 闭爪 68 mm + 25 mm；
 * 行进态先按 motion_history_compensate_point() 扣除视觉运动延迟，彻底消除 55 mm 静/动走廊断层）。 */
static bool has_two_stage_blue_hazard(const vision_snapshot_t *snap, const servo_status_t *servo,
                                      uint32_t now_ms, float ray_angle_rad,
                                      float body_max_x_mm, float claw_max_x_mm,
                                      bool compensate, uint32_t capture_ms)
{
    if (snap == NULL || servo == NULL || !snap->fresh ||
        snap->link_state != VISION_LINK_OK_TARGETS ||
        vision_geo_is_settling(servo, now_ms))
    {
        return false;
    }

    const uint16_t img_w = snap->detection.img_w;
    const uint16_t img_h = snap->detection.img_h;
    if (img_w == 0U || img_h == 0U)
    {
        return false;
    }

    const float c = cosf(ray_angle_rad);
    const float s = sinf(ray_angle_rad);
    const uint8_t count = snap->detection.target_count <= VISION_MAX_TARGETS
                              ? snap->detection.target_count
                              : VISION_MAX_TARGETS;

    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *tgt = &snap->detection.targets[i];
        if (tgt->class_id != VISION_CLASS_BLUE_CUBE ||
            tgt->score_permille < VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE)
        {
            continue;
        }
        const float max_u = (float)(img_w - 1U);
        float v_bot = (float)tgt->cy + 0.5f * (float)tgt->h;
        const bool bottom_clipped = (v_bot >= (float)img_h - 4.0f);
        if (v_bot > (float)(img_h - 1U))
        {
            v_bot = (float)(img_h - 1U);
        }

        float u_l = (float)tgt->cx - 0.5f * (float)tgt->w;
        float u_r = (float)tgt->cx + 0.5f * (float)tgt->w;
        if (u_l < 0.0f) { u_l = 0.0f; }
        if (u_r > max_u) { u_r = max_u; }
        const float sample_u[3] = {u_l, (float)tgt->cx, u_r};
        float rx[3];
        float ry[3];
        uint8_t n_pts = 0U;
        for (uint8_t k = 0U; k < 3U; k++)
        {
            vision_geo_point_t pt;
            const vision_geo_status_t st =
                vision_geo_project_pixel(servo->gimbal_pose, img_w, img_h, sample_u[k], v_bot, &pt);
            if (vision_geo_is_valid(st) && pt.x_mm > 0.0f)
            {
                float px = pt.x_mm;
                float py = pt.y_mm;
                if (compensate)
                {
                    (void)motion_history_compensate_point(capture_ms, now_ms, pt.x_mm, pt.y_mm,
                                                          &px, &py);
                }
                rx[n_pts] = px * c + py * s;
                ry[n_pts] = -px * s + py * c;
                n_pts++;
            }
        }
        /* 底边贴边代表蓝块极近（x≈160..240 mm），仅保证纳入 [0, 260 mm] 近端通道检查，不再拉爆至 2500 mm。 */
        const float eff_body_max =
            (bottom_clipped && body_max_x_mm < 260.0f) ? 260.0f : body_max_x_mm;
        const float eff_claw_max =
            (bottom_clipped && claw_max_x_mm < 260.0f) ? 260.0f : claw_max_x_mm;
        if (n_pts == 1U)
        {
            if (mission_segment_hits_two_stage_corridor(rx[0], ry[0], rx[0], ry[0],
                                                        eff_body_max, MISSION_VEHICLE_BODY_HALF_Y_MM,
                                                        eff_claw_max,
                                                        MISSION_VEHICLE_CLAW_CLOSED_HALF_Y_MM))
            {
                return true;
            }
        }
        else
        {
            for (uint8_t k = 0U; k + 1U < n_pts; k++)
            {
                if (mission_segment_hits_two_stage_corridor(rx[k], ry[k], rx[k + 1U], ry[k + 1U],
                                                            eff_body_max,
                                                            MISSION_VEHICLE_BODY_HALF_Y_MM,
                                                            eff_claw_max,
                                                            MISSION_VEHICLE_CLAW_CLOSED_HALF_Y_MM))
                {
                    return true;
                }
            }
        }
    }
    return false;
}

static bool point_in_any_base_box(const vision_snapshot_t *snap, uint8_t count, bool team_is_red,
                                  int32_t cx, int32_t bot)
{
    const uint8_t own_cls = team_is_red ? VISION_CLASS_RED_BASE : VISION_CLASS_BLUE_BASE;
    const uint8_t opp_cls = team_is_red ? VISION_CLASS_BLUE_BASE : VISION_CLASS_RED_BASE;
    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *t = &snap->detection.targets[i];
        if ((t->class_id != own_cls && t->class_id != opp_cls) ||
            t->score_permille < VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE ||
            t->w == 0U || t->h == 0U)
        {
            continue;
        }
        int32_t l = (int32_t)t->cx - (int32_t)(t->w / 2U);
        int32_t r = l + (int32_t)t->w;
        int32_t top = (int32_t)t->cy - (int32_t)(t->h / 2U);
        int32_t b = top + (int32_t)t->h;
        if (t->class_id == opp_cls)
        {
            const int32_t pw = ((int32_t)t->w * (int32_t)MISSION_OPENING_OPP_BASE_EXP_PCT + 50) / 100;
            const int32_t ph = ((int32_t)t->h * (int32_t)MISSION_OPENING_OPP_BASE_EXP_PCT + 50) / 100;
            l -= pw;
            r += pw;
            top -= ph;
            b += ph;
        }
        else
        {
            const int32_t pw = ((int32_t)t->w * (int32_t)MISSION_OPENING_OWN_BASE_EXP_X_PCT + 50) / 100;
            const int32_t pb = ((int32_t)t->h * (int32_t)MISSION_OPENING_OWN_BASE_EXP_BOT_PCT + 50) / 100;
            l -= pw;
            r += pw;
            b += pb;
        }
        if (cx >= l && cx <= r && bot >= top && bot <= b)
        {
            return true;
        }
    }
    return false;
}

/* 按扫描传递的目标 Hint 在当前帧中优先锚定同一目标，消除重复选块与跨块跳变。 */
static bool match_hinted_target(const vision_snapshot_t *snap, const servo_status_t *servo,
                                uint32_t now_ms, bool team_is_red,
                                const approach_p0_target_hint_t *hint,
                                uint8_t *cls_out, float *x_out, float *y_out)
{
    if (snap == NULL || servo == NULL || hint == NULL || !hint->valid)
    {
        return false;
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

    const bool is_pair_hint = (hint->pick_kind == MISSION_PICK_GREEN_GREEN ||
                               hint->pick_kind == MISSION_PICK_GREEN_BLACK ||
                               hint->pick_kind == MISSION_PICK_BLACK_BLACK);
    if (is_pair_hint &&
        mission_select_unlocked_target(snap, servo, now_ms, team_is_red,
                                       VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
                                       &ctx.unlocked_opts, &work_unlocked_sel))
    {
        const float b_err = fabsf(work_unlocked_sel.geo.bearing_deg - exp_bearing_deg);
        const float r_err = fabsf(work_unlocked_sel.geo.range_mm - hint->expected_range_mm);
        if ((work_unlocked_sel.kind == hint->pick_kind ||
             work_unlocked_sel.locked_class_id == hint->class_id) &&
            b_err <= APPROACH_HINT_MAX_BEARING_ERR_DEG &&
            r_err <= APPROACH_HINT_MAX_RANGE_ERR_MM)
        {
            *cls_out = work_unlocked_sel.locked_class_id;
            *x_out = work_unlocked_sel.geo.x_mm;
            *y_out = work_unlocked_sel.geo.y_mm;
            return true;
        }
    }

    const uint8_t count = snap->detection.target_count <= VISION_MAX_TARGETS
                              ? snap->detection.target_count
                              : VISION_MAX_TARGETS;
    const uint8_t mask = (hint->capture_mask != 0U)
                             ? (uint8_t)(hint->capture_mask & VISION_MASK_SAFE_OBJECTS)
                             : VISION_MASK_SAFE_OBJECTS;
    bool found = false;
    float best_cost = 1.0e9f;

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
        if ((mask & bit) == 0U)
        {
            continue;
        }
        const int32_t bot = (int32_t)t->cy + (int32_t)(t->h / 2U);
        if (point_in_any_base_box(snap, count, team_is_red, (int32_t)t->cx, bot))
        {
            continue;
        }
        vision_geo_point_t pt;
        const vision_geo_status_t st = mission_select_project_unlocked_object(
            servo->gimbal_pose, snap->detection.img_w, snap->detection.img_h, t, &pt);
        if (!vision_geo_is_valid(st) || pt.x_mm <= 0.0f || pt.x_mm > MISSION_UNLOCKED_MAX_X_MM)
        {
            continue;
        }
        const float b_err = fabsf(pt.bearing_deg - exp_bearing_deg);
        const float r_err = fabsf(pt.range_mm - hint->expected_range_mm);
        if (b_err > APPROACH_HINT_MAX_BEARING_ERR_DEG || r_err > APPROACH_HINT_MAX_RANGE_ERR_MM)
        {
            continue;
        }
        const float cls_pen = (t->class_id == hint->class_id) ? 0.0f : 40.0f;
        const float cost = r_err + 8.0f * b_err + cls_pen;
        if (!found || cost < best_cost)
        {
            found = true;
            best_cost = cost;
            *cls_out = t->class_id;
            *x_out = pt.x_mm;
            *y_out = pt.y_mm;
        }
    }
    return found;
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

    if (!wheel_io_is_stopped())
    {
        ctx.saw_moving_before_lock = true;
        return;
    }
    if (ctx.saw_moving_before_lock)
    {
        ctx.saw_moving_before_lock = false;
        mission_frame_sync(&ctx.frame, now_ms, &work_snap);
    }

    servo_status_t servo;
    servo_get_status(&servo);
    if (servo.gimbal_pose != SERVO_GIMBAL_SEARCH || vision_geo_is_settling(&servo, now_ms))
    {
        return;
    }

    vision_obs_get_snapshot(now_ms, &work_snap);
    if (!work_snap.fresh || work_snap.link_state != VISION_LINK_OK_TARGETS)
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

    uint8_t cand_class_id = 0U;
    float cand_x_mm = 0.0f;
    float cand_y_mm = 0.0f;
    if (ctx.first_trip)
    {
        /* 首趟模式锁点强制复用首趟孤立单绿块过滤，防止视野内更近的非孤立/禁区绿块夺权。 */
        if (!mission_select_first_trip_green(&work_snap, &servo, now_ms, ctx.status.team_is_red,
                                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
                                             &work_first_sel))
        {
            return;
        }
        cand_class_id = work_first_sel.target.class_id;
        cand_x_mm = work_first_sel.geo.x_mm;
        cand_y_mm = work_first_sel.geo.y_mm;
        ctx.status.capture_mask = VISION_MASK_GREEN_ONLY;
        ctx.status.pick_kind = MISSION_PICK_GREEN_SINGLE;
    }
    else if (ctx.unlocked_mode)
    {
        /* M6 解锁后：优先按扫描 Hint 直接锚定同一目标不跳变；目标消失时自动回退效用选块。 */
        if (ctx.hint.valid &&
            match_hinted_target(&work_snap, &servo, now_ms, ctx.status.team_is_red, &ctx.hint,
                                &cand_class_id, &cand_x_mm, &cand_y_mm))
        {
            ctx.status.capture_mask = (ctx.hint.capture_mask != 0U)
                                          ? ctx.hint.capture_mask
                                          : VISION_MASK_SAFE_OBJECTS;
            ctx.status.pick_kind = ctx.hint.pick_kind;
        }
        else if (mission_select_unlocked_target(&work_snap, &servo, now_ms, ctx.status.team_is_red,
                                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
                                                &ctx.unlocked_opts, &work_unlocked_sel))
        {
            cand_class_id = work_unlocked_sel.locked_class_id;
            cand_x_mm = work_unlocked_sel.geo.x_mm;
            cand_y_mm = work_unlocked_sel.geo.y_mm;
            ctx.status.capture_mask = work_unlocked_sel.capture_mask;
            ctx.status.pick_kind = work_unlocked_sel.kind;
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
        ctx.status.capture_mask = ctx.status.class_mask;
        ctx.status.pick_kind = MISSION_PICK_NONE;
    }

    /* 若连采期间目标类别或空间位置剧烈跳变，清空前序样本重新连采，避免不同物块混求中值。 */
    if (ctx.status.lock_samples > 0U)
    {
        const uint8_t prev = (uint8_t)(ctx.status.lock_samples - 1U);
        const float jump = hypotf(cand_x_mm - ctx.lock_x[prev],
                                  cand_y_mm - ctx.lock_y[prev]);
        if (cand_class_id != ctx.status.locked_class_id ||
            jump > MISSION_APPROACH_JUMP_MAX_MM)
        {
            ctx.status.lock_samples = 0U;
        }
    }

    const uint8_t idx = ctx.status.lock_samples;
    ctx.lock_x[idx] = cand_x_mm;
    ctx.lock_y[idx] = cand_y_mm;
    ctx.status.locked_class_id = cand_class_id;
    ctx.status.lock_samples = (uint8_t)(idx + 1U);

    const uint8_t req_frames = ctx.unlocked_mode ? MISSION_APPROACH_LOCK_FRAMES_UNLOCKED
                                                 : MISSION_APPROACH_LOCK_FRAMES;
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
    const float r0 = hypotf(x0, y0);
    const float turn_rad = atan2f(y0, x0);
    const float turn_deg = turn_rad * MISSION_RAD_TO_DEG;
    float raw_drive_mm = r0 - MISSION_APPROACH_OVERLAP_X_MM;
    if (ctx.unlocked_mode && !ctx.two_hop_pending &&
        raw_drive_mm > MISSION_APPROACH_TWO_HOP_TRIG_MM)
    {
        /* 远距（> 1350 mm）采用两跳：首跳先抵近至 600 mm 精测带（单跳 <= 1350 mm，稳低于 5000 ms 上限），再自动重锁短冲。 */
        raw_drive_mm = r0 - MISSION_APPROACH_HOP_STOP_X_MM;
        if (raw_drive_mm > 1350.0f)
        {
            raw_drive_mm = 1350.0f;
        }
        ctx.two_hop_pending = true;
    }
    else
    {
        ctx.two_hop_pending = false;
    }
    const float drive_mm = (raw_drive_mm > 0.0f) ? raw_drive_mm : 0.0f;
    ctx.planned_stop_x_mm = r0 - drive_mm;

    taskENTER_CRITICAL();
    ctx.status.locked_x_mm = x0;
    ctx.status.locked_y_mm = y0;
    ctx.status.planned_turn_deg = turn_deg;
    ctx.status.planned_drive_mm = drive_mm;
    ctx.status.remaining_mm = drive_mm;
    taskEXIT_CRITICAL();

    /* 启动前安全预检：首趟维持 125 mm 单段严控；解锁态与选块/行进共用两段式阶梯走廊（+25 mm）。 */
    if (drive_mm > MISSION_APPROACH_MIN_DRIVE_MM ||
        fabsf(turn_deg) > MISSION_APPROACH_TURN_DEADBAND_DEG)
    {
        bool blue_hazard = false;
        if (ctx.unlocked_mode)
        {
            const float body_max_x =
                drive_mm + MISSION_VEHICLE_SHOVEL_X_MM + MISSION_CORRIDOR_UNLOCKED_MARGIN_MM;
            const float claw_max_x =
                drive_mm + MISSION_VEHICLE_CLAW_CLOSED_X_MM + MISSION_CORRIDOR_UNLOCKED_MARGIN_MM;
            blue_hazard = has_two_stage_blue_hazard(&work_snap, &servo, now_ms, turn_rad,
                                                    body_max_x, claw_max_x, false, 0U);
        }
        else
        {
            const float max_x = drive_mm + MISSION_APPROACH_OVERLAP_X_MM + 40.0f;
            blue_hazard =
                (fabsf(turn_deg) <= MISSION_APPROACH_TURN_DEADBAND_DEG)
                    ? vision_geo_has_corridor_hazard(&work_snap, &servo, now_ms, VISION_MASK_BLUE_ONLY,
                                                     VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
                                                     max_x, MISSION_APPROACH_CORRIDOR_HALF_Y_MM, NULL)
                    : has_ray_blue_hazard(&work_snap, &servo, now_ms, turn_rad, max_x,
                                          MISSION_APPROACH_CORRIDOR_HALF_Y_MM);
        }
        if (blue_hazard)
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
    if (work_chassis.mode != CHASSIS_IDLE)
    {
        return;
    }

    if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
    {
        publish_finish(APPROACH_P0_RES_ABORTED, now_ms);
        return;
    }
    if (work_chassis.stop_reason != 1U)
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

    if (work_chassis.mode == CHASSIS_IDLE)
    {
        if (work_chassis.stop_reason == 1U)
        {
            taskENTER_CRITICAL();
            ctx.status.remaining_mm = 0.0f;
            taskEXIT_CRITICAL();
            enter_wait_stop(APPROACH_P0_RES_OK, now_ms);
        }
        else if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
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

    /* 哨兵 1：蓝块走廊侵入（首趟保持 125 mm 单段严控；解锁态先扣除视觉运动延迟，再用与选块完全一致的 +25 mm 两段式包络）。 */
    bool drive_blue_hazard = false;
    if (ctx.unlocked_mode)
    {
        const float body_max_x =
            rem + MISSION_VEHICLE_SHOVEL_X_MM + MISSION_CORRIDOR_UNLOCKED_MARGIN_MM;
        const float claw_max_x =
            rem + MISSION_VEHICLE_CLAW_CLOSED_X_MM + MISSION_CORRIDOR_UNLOCKED_MARGIN_MM;
        drive_blue_hazard = has_two_stage_blue_hazard(&work_snap, &servo, now_ms, 0.0f,
                                                      body_max_x, claw_max_x, true, capture_ms);
    }
    else
    {
        const float corridor_max_x = rem + MISSION_APPROACH_OVERLAP_X_MM + 60.0f;
        drive_blue_hazard = vision_geo_has_corridor_hazard(
            &work_snap, &servo, now_ms, VISION_MASK_BLUE_ONLY,
            VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, corridor_max_x,
            MISSION_APPROACH_CORRIDOR_HALF_Y_MM, NULL);
    }
    if (drive_blue_hazard)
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
                .capture_mask = ctx.status.capture_mask,
                .pick_kind = ctx.status.pick_kind,
                .has_abs_yaw = false,
                .target_yaw_rad = 0.0f,
                .expected_range_mm = ctx.planned_stop_x_mm
            };
            heading_get_status(&work_heading);
            if (work_heading.valid)
            {
                ctx.hint.has_abs_yaw = true;
                ctx.hint.target_yaw_rad = work_heading.yaw_rad;
            }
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
    mission_owner_release(MISSION_OWNER_APPROACH);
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
    if (unlocked_mode && hint != NULL && hint->valid)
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
    return start_internal(VISION_MASK_GREEN_ONLY, v_mm_s, team_is_red, true, false, NULL, NULL, now_ms);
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
