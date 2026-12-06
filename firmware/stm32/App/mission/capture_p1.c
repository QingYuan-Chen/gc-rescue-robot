#include "capture_p1.h"

#include "bsp/servo.h"
#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "config/vision_config.h"
#include "mission/approach_p0.h"
#include "mission/mission_deliver.h"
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

#define CAPTURE_PI 3.14159265358979323846f
#define CAPTURE_RAD_TO_DEG (180.0f / CAPTURE_PI)
#define CAPTURE_PRE_JUMP_MAX_MM 60.0f
#define CAPTURE_DRIVE_TIMEOUT_MS 2000U
#define CAPTURE_CLOSE_TIMEOUT_MS 1000U
#define CAPTURE_OPEN_TIMEOUT_MS 1000U
#define CAPTURE_SAME_OBJ_TOL_MM 18.0f
#define CAPTURE_DRIVE_SAME_OBJ_TOL_MM 35.0f

typedef struct
{
    capture_p1_status_t status;
    capture_p1_result_t pending_result;
    bool abort_requested;
    bool wait_stop_abort;
    bool reject_need_back;
    bool align_waiting_stop;
    uint32_t align_stop_ms;
    uint32_t start_ms;
    bool has_last_frame;
    uint8_t last_session_id;
    uint16_t last_seq;
    float scan_x[MISSION_CAPTURE_PRE_FRAMES];
    float scan_y[MISSION_CAPTURE_PRE_FRAMES];
    uint8_t vote_green;
    uint8_t vote_black;
    uint8_t vote_orange;
    uint8_t vote_blue;
    uint8_t blue_hit_frames;
} capture_p1_ctx_t;

static capture_p1_ctx_t ctx;

/* 以下工作缓存仅由 robot_task 在 capture_p1_step() 调用链中单线程访问，
 * 静态分配避免 vision_snapshot_t 等大结构体撑爆控制任务栈；
 * 跨任务入口 capture_p1_start() / abort() / get_status() 严禁访问这些缓存。 */
static vision_snapshot_t work_snap;
static vision_geo_primary_t work_primary;
static chassis_status_t work_chassis;

static float median3f(float a, float b, float c)
{
    if (a > b)
    {
        const float t = a;
        a = b;
        b = t;
    }
    if (b > c)
    {
        const float t = b;
        b = c;
        c = t;
    }
    if (a > b)
    {
        b = a;
    }
    return b;
}

static bool is_settled_at(uint32_t changed_ms, uint32_t wait_ms, uint32_t query_ms, uint32_t now_ms)
{
    /* 若距切换已超 60 s 则必然已稳；否则用有符号差确保 query_ms 不早于切换前。 */
    if ((uint32_t)(now_ms - changed_ms) >= 60000U)
    {
        return true;
    }
    return (int32_t)(query_ms - changed_ms) >= (int32_t)wait_ms;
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
    taskEXIT_CRITICAL();
}

static void sync_last_frame(uint32_t now_ms)
{
    vision_obs_get_snapshot(now_ms, &work_snap);
    if (work_snap.link_state == VISION_LINK_OK_TARGETS ||
        work_snap.link_state == VISION_LINK_OK_EMPTY)
    {
        ctx.has_last_frame = true;
        ctx.last_session_id = work_snap.session_id;
        ctx.last_seq = work_snap.seq;
    }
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

static float object_min_width_mm(uint8_t class_id)
{
    if (class_id == VISION_CLASS_ORANGE_CUBE)
    {
        return VISION_GEO_ORANGE_MIN_W_MM;
    }
    if (class_id == VISION_CLASS_BLACK_PYRAMID)
    {
        return VISION_GEO_PYRAMID_MIN_W_MM;
    }
    return VISION_GEO_CUBE_MIN_W_MM;
}

static float object_max_width_mm(uint8_t class_id)
{
    if (class_id == VISION_CLASS_ORANGE_CUBE)
    {
        return VISION_GEO_ORANGE_MAX_W_MM;
    }
    if (class_id == VISION_CLASS_BLACK_PYRAMID)
    {
        return VISION_GEO_PYRAMID_MAX_W_MM;
    }
    return VISION_GEO_CUBE_MAX_W_MM;
}

static float bbox_iou(const vision_target_t *a, const vision_target_t *b)
{
    if (a == NULL || b == NULL || a->w == 0U || a->h == 0U || b->w == 0U || b->h == 0U)
    {
        return 0.0f;
    }
    const float ax1 = (float)a->cx - 0.5f * (float)a->w;
    const float ay1 = (float)a->cy - 0.5f * (float)a->h;
    const float ax2 = ax1 + (float)a->w;
    const float ay2 = ay1 + (float)a->h;

    const float bx1 = (float)b->cx - 0.5f * (float)b->w;
    const float by1 = (float)b->cy - 0.5f * (float)b->h;
    const float bx2 = bx1 + (float)b->w;
    const float by2 = by1 + (float)b->h;

    const float ix1 = (ax1 > bx1) ? ax1 : bx1;
    const float iy1 = (ay1 > by1) ? ay1 : by1;
    const float ix2 = (ax2 < bx2) ? ax2 : bx2;
    const float iy2 = (ay2 < by2) ? ay2 : by2;
    if (ix2 <= ix1 || iy2 <= iy1)
    {
        return 0.0f;
    }

    const float inter = (ix2 - ix1) * (iy2 - iy1);
    const float uni = (float)a->w * (float)a->h + (float)b->w * (float)b->h - inter;
    if (uni <= 0.0f)
    {
        return 0.0f;
    }
    return inter / uni;
}

/* 抑制 YOLO 按类 NMS 在同一绿/橙/黑物块阴影上叠加的低分蓝块鬼影框（真实并排蓝块 IoU 极低不会被抑制）。 */
static bool is_overlapping_non_blue_ghost(const vision_snapshot_t *snap, uint8_t count,
                                          uint8_t blue_idx)
{
    const vision_target_t *blue = &snap->detection.targets[blue_idx];
    const uint32_t min_other_score =
        (uint32_t)blue->score_permille + MISSION_CAPTURE_BLUE_SUPPRESS_MARGIN_PERMILLE;
    for (uint8_t j = 0U; j < count; j++)
    {
        if (j == blue_idx)
        {
            continue;
        }
        const vision_target_t *other = &snap->detection.targets[j];
        if (other->class_id > VISION_CLASS_BLACK_PYRAMID ||
            other->class_id == VISION_CLASS_BLUE_CUBE ||
            other->score_permille < VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE)
        {
            continue;
        }
        if ((uint32_t)other->score_permille >= min_other_score &&
            bbox_iou(blue, other) >= MISSION_CAPTURE_BLUE_OVERLAP_IOU)
        {
            return true;
        }
    }
    return false;
}

/* 将 P1 目标框底边中点直接投影至地面（跳过合并框剔除并钳位贴底边，防漏检危险块/多块）。 */
static bool project_p1_raw_contact(const vision_target_t *tgt, uint16_t img_w, uint16_t img_h,
                                   servo_gimbal_pose_t pose, vision_geo_point_t *out_pt,
                                   bool *out_gw_valid, float *out_gw_mm)
{
    if (tgt == NULL || out_pt == NULL || img_w == 0U || img_h == 0U)
    {
        return false;
    }
    const float u = (float)tgt->cx;
    float v_bot = (float)tgt->cy + 0.5f * (float)tgt->h;
    if (v_bot > (float)(img_h - 1U))
    {
        v_bot = (float)(img_h - 1U);
    }
    const vision_geo_status_t st = vision_geo_project_pixel(pose, img_w, img_h, u, v_bot, out_pt);
    if (!vision_geo_is_valid(st))
    {
        return false;
    }

    if (out_gw_valid != NULL && out_gw_mm != NULL)
    {
        *out_gw_valid = false;
        *out_gw_mm = 0.0f;
        float u_l = (float)tgt->cx - 0.5f * (float)tgt->w;
        float u_r = (float)tgt->cx + 0.5f * (float)tgt->w;
        if (u_l < 0.0f) { u_l = 0.0f; }
        if (u_r > (float)(img_w - 1U)) { u_r = (float)(img_w - 1U); }
        vision_geo_point_t pt_l;
        vision_geo_point_t pt_r;
        if (vision_geo_is_valid(vision_geo_project_pixel(pose, img_w, img_h, u_l, v_bot, &pt_l)) &&
            vision_geo_is_valid(vision_geo_project_pixel(pose, img_w, img_h, u_r, v_bot, &pt_r)))
        {
            *out_gw_mm = hypotf(pt_r.x_mm - pt_l.x_mm, pt_r.y_mm - pt_l.y_mm);
            *out_gw_valid = isfinite(*out_gw_mm);
        }
    }
    return true;
}

/* 检查 P1 捕获扫掠区及外扩 35 mm 内是否存在任何蓝块（跳过合并框剔除防漏报；可选同步检查偏移目标 ref_y_mm 旁）。 */
static bool has_p1_blue_hazard(const vision_snapshot_t *snap, const servo_status_t *servo,
                               float max_x_mm, float ref_y_mm)
{
    if (snap == NULL || servo == NULL || !snap->fresh ||
        snap->link_state != VISION_LINK_OK_TARGETS)
    {
        return false;
    }
    const float max_abs_y = MISSION_CAPTURE_RING_Y_MAX_MM + MISSION_CAPTURE_BLUE_MARGIN_MM;
    const uint8_t count = snap->detection.target_count <= VISION_MAX_TARGETS
                              ? snap->detection.target_count
                              : VISION_MAX_TARGETS;
    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *tgt = &snap->detection.targets[i];
        if (tgt->class_id != VISION_CLASS_BLUE_CUBE ||
            tgt->score_permille < VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE ||
            tgt->w < MISSION_CAPTURE_POST_MIN_BOX_PX ||
            tgt->h < MISSION_CAPTURE_POST_MIN_BOX_PX)
        {
            continue;
        }
        if (is_overlapping_non_blue_ghost(snap, count, i))
        {
            continue;
        }
        vision_geo_point_t pt;
        bool gw_valid = false;
        float gw_mm = 0.0f;
        if (!project_p1_raw_contact(tgt, snap->detection.img_w, snap->detection.img_h,
                                    servo->gimbal_pose, &pt, &gw_valid, &gw_mm))
        {
            continue;
        }
        if (!gw_valid || gw_mm < VISION_GEO_CUBE_MIN_W_MM)
        {
            continue;
        }
        if (pt.x_mm >= MISSION_CAPTURE_RING_X_MIN_MM &&
            pt.x_mm <= max_x_mm + MISSION_CAPTURE_BLUE_MARGIN_MM &&
            (fabsf(pt.y_mm) <= max_abs_y || fabsf(pt.y_mm - ref_y_mm) <= max_abs_y))
        {
            return true;
        }
    }
    return false;
}

/* 预检与进爪动态伴生块拦截：首趟防扫入第二块，橙块防扫入伴生他类块或第二橙块。
 * 最多排除 1 个符合单块宽度且最接近主目标预期位置的同类框作为主目标自身，其余落入扫掠通道的框或超宽合并框一律拦停。 */
static bool has_companion_hazard(const vision_snapshot_t *snap, const servo_status_t *servo,
                                 float target_x_mm, float target_y_mm, float s_plan_mm,
                                 uint8_t target_class_id, bool first_trip, float same_obj_tol_mm,
                                 bool compensate, uint32_t capture_ms, uint32_t now_ms)
{
    if (!first_trip && target_class_id != VISION_CLASS_ORANGE_CUBE)
    {
        return false;
    }
    const uint8_t count = snap->detection.target_count <= VISION_MAX_TARGETS
                              ? snap->detection.target_count
                              : VISION_MAX_TARGETS;
    float s_plan = s_plan_mm;
    if (s_plan < 0.0f) { s_plan = 0.0f; }
    if (s_plan > MISSION_CAPTURE_DRIVE_MAX_MM + 20.0f) { s_plan = MISSION_CAPTURE_DRIVE_MAX_MM + 20.0f; }
    const float sweep_max_x = s_plan + MISSION_CAPTURE_RING_X_MAX_MM + MISSION_CAPTURE_BLUE_MARGIN_MM;

    int16_t self_idx = -1;
    float best_self_dist = same_obj_tol_mm;
    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *tgt = &snap->detection.targets[i];
        if (tgt->class_id != target_class_id ||
            tgt->score_permille < VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE)
        {
            continue;
        }
        vision_geo_point_t pt;
        bool gw_valid = false;
        float gw_mm = 0.0f;
        if (!project_p1_raw_contact(tgt, snap->detection.img_w, snap->detection.img_h,
                                    servo->gimbal_pose, &pt, &gw_valid, &gw_mm) ||
            !gw_valid || gw_mm < object_min_width_mm(tgt->class_id) ||
            gw_mm > object_max_width_mm(tgt->class_id))
        {
            continue;
        }
        float px = pt.x_mm;
        float py = pt.y_mm;
        if (compensate)
        {
            (void)motion_history_compensate_point(capture_ms, now_ms, pt.x_mm, pt.y_mm, &px, &py);
        }
        const float dist = hypotf(px - target_x_mm, py - target_y_mm);
        if (dist <= best_self_dist)
        {
            best_self_dist = dist;
            self_idx = (int16_t)i;
        }
    }

    for (uint8_t i = 0U; i < count; i++)
    {
        if ((int16_t)i == self_idx)
        {
            continue;
        }
        const vision_target_t *tgt = &snap->detection.targets[i];
        if (tgt->class_id > VISION_CLASS_BLACK_PYRAMID ||
            tgt->score_permille < VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE)
        {
            continue;
        }
        vision_geo_point_t pt;
        bool gw_valid = false;
        float gw_mm = 0.0f;
        if (!project_p1_raw_contact(tgt, snap->detection.img_w, snap->detection.img_h,
                                    servo->gimbal_pose, &pt, &gw_valid, &gw_mm))
        {
            continue;
        }
        if (!gw_valid || gw_mm < object_min_width_mm(tgt->class_id))
        {
            continue;
        }
        float px = pt.x_mm;
        float py = pt.y_mm;
        if (compensate)
        {
            (void)motion_history_compensate_point(capture_ms, now_ms, pt.x_mm, pt.y_mm, &px, &py);
        }
        if (px >= MISSION_CAPTURE_RING_X_MIN_MM &&
            px <= sweep_max_x &&
            (fabsf(py - target_y_mm) <= MISSION_CAPTURE_COMPANION_HALF_Y_MM ||
             fabsf(py) <= MISSION_CAPTURE_COMPANION_HALF_Y_MM))
        {
            return true;
        }
    }
    return false;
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
        return;
    }

    servo_status_t servo;
    servo_get_status(&servo);
    if (servo.gimbal_pose != SERVO_GIMBAL_OVERLOOK || vision_geo_is_settling(&servo, now_ms))
    {
        return;
    }
    if (servo.gripper_state != SERVO_GRIPPER_OPEN ||
        !is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_OPEN_MS, now_ms, now_ms))
    {
        return;
    }

    sync_last_frame(now_ms);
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
        return;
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
    if (!is_settled_at(servo.gimbal_changed_ms, VISION_GIMBAL_SETTLE_MS, capture_ms, now_ms) ||
        !is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_OPEN_MS, capture_ms, now_ms))
    {
        return;
    }
    if (ctx.has_last_frame && work_snap.session_id == ctx.last_session_id &&
        work_snap.seq == ctx.last_seq)
    {
        return;
    }
    ctx.has_last_frame = true;
    ctx.last_session_id = work_snap.session_id;
    ctx.last_seq = work_snap.seq;

    /* P1 近距环前蓝块优先拦截：覆盖完整闭环前沿（RING_X_MAX=185 + 35 mm），发现蓝块落入即刻停手。 */
    if (has_p1_blue_hazard(&work_snap, &servo, MISSION_CAPTURE_RING_X_MAX_MM, 0.0f))
    {
        publish_finish(CAPTURE_P1_RES_BLUE_HAZARD, now_ms);
        return;
    }

    vision_geo_select_primary(&work_snap, &servo, now_ms, ctx.status.class_mask,
                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &work_primary);
    if (!work_primary.has_target ||
        work_primary.geo.x_mm < MISSION_CAPTURE_X_MIN_MM ||
        work_primary.geo.x_mm > MISSION_CAPTURE_X_MAX_MM)
    {
        return;
    }

    if (ctx.status.scan_samples > 0U)
    {
        const uint8_t prev = (uint8_t)(ctx.status.scan_samples - 1U);
        const float jump = hypotf(work_primary.geo.x_mm - ctx.scan_x[prev],
                                  work_primary.geo.y_mm - ctx.scan_y[prev]);
        if (work_primary.target.class_id != ctx.status.locked_class_id ||
            jump > CAPTURE_PRE_JUMP_MAX_MM)
        {
            ctx.status.scan_samples = 0U;
        }
    }

    const uint8_t idx = ctx.status.scan_samples;
    ctx.scan_x[idx] = work_primary.geo.x_mm;
    ctx.scan_y[idx] = work_primary.geo.y_mm;
    ctx.status.locked_class_id = work_primary.target.class_id;
    ctx.status.scan_samples = (uint8_t)(idx + 1U);

    if (ctx.status.scan_samples < MISSION_CAPTURE_PRE_FRAMES)
    {
        return;
    }

    const float x_p1 = median3f(ctx.scan_x[0], ctx.scan_x[1], ctx.scan_x[2]);
    const float y_p1 = median3f(ctx.scan_y[0], ctx.scan_y[1], ctx.scan_y[2]);

    /* 完整进爪通道（覆盖闭环前缘 s_plan + 185 + 35 mm 及偏心转向扫掠侧）蓝块与伴生安全检查。 */
    float s_plan_check = x_p1 - MISSION_CAPTURE_X_TARGET_MM;
    if (s_plan_check < 0.0f) { s_plan_check = 0.0f; }
    if (s_plan_check > MISSION_CAPTURE_DRIVE_MAX_MM) { s_plan_check = MISSION_CAPTURE_DRIVE_MAX_MM; }
    if (has_p1_blue_hazard(&work_snap, &servo, s_plan_check + MISSION_CAPTURE_RING_X_MAX_MM, y_p1))
    {
        publish_finish(CAPTURE_P1_RES_BLUE_HAZARD, now_ms);
        return;
    }
    if (has_companion_hazard(&work_snap, &servo, x_p1, y_p1, s_plan_check,
                             ctx.status.locked_class_id, ctx.status.first_trip,
                             CAPTURE_SAME_OBJ_TOL_MM, false, 0U, now_ms))
    {
        publish_finish(ctx.status.first_trip ? CAPTURE_P1_RES_FIRST_TRIP_INVALID
                                             : CAPTURE_P1_RES_MIXED_REJECTED,
                       now_ms);
        return;
    }

    taskENTER_CRITICAL();
    ctx.status.locked_x_mm = x_p1;
    ctx.status.locked_y_mm = y_p1;
    taskEXIT_CRITICAL();

    /* 横向超容差（|y| > 40 mm）：最多执行 1 次小角原地微调后重读 3 帧。 */
    if (fabsf(y_p1) > MISSION_CAPTURE_Y_TOL_MM)
    {
        const float turn_deg = atan2f(y_p1, x_p1) * CAPTURE_RAD_TO_DEG;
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

    sync_last_frame(now_ms);
    taskENTER_CRITICAL();
    ctx.status.state = CAPTURE_P1_FINAL_DRIVE;
    ctx.status.state_enter_ms = now_ms;
    taskEXIT_CRITICAL();
}

static void step_align_turn(uint32_t now_ms)
{
    chassis_get_status(&work_chassis);
    if (work_chassis.mode != CHASSIS_IDLE)
    {
        return;
    }
    if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
    {
        publish_finish(CAPTURE_P1_RES_ABORTED, now_ms);
        return;
    }
    if (work_chassis.stop_reason != 1U)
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

    sync_last_frame(now_ms);
    taskENTER_CRITICAL();
    ctx.status.state = CAPTURE_P1_PRE_SCAN;
    ctx.status.state_enter_ms = now_ms;
    ctx.status.scan_samples = 0U;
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

    if (work_chassis.mode == CHASSIS_IDLE)
    {
        if (work_chassis.stop_reason == 1U)
        {
            taskENTER_CRITICAL();
            ctx.status.state = CAPTURE_P1_WAIT_STOP;
            ctx.status.state_enter_ms = now_ms;
            ctx.status.remaining_mm = 0.0f;
            ctx.wait_stop_abort = false;
            taskEXIT_CRITICAL();
        }
        else if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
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
            ctx.has_last_frame = true;
            ctx.last_session_id = work_snap.session_id;
            ctx.last_seq = work_snap.seq;
        }
        return;
    }
    if (ctx.has_last_frame && work_snap.session_id == ctx.last_session_id &&
        work_snap.seq == ctx.last_seq)
    {
        return;
    }
    ctx.has_last_frame = true;
    ctx.last_session_id = work_snap.session_id;
    ctx.last_seq = work_snap.seq;

    /* 短距进爪途中覆盖完整闭环前缘 + 20 mm 管道延迟裕量的蓝块急停哨兵。 */
    if (has_p1_blue_hazard(&work_snap, &servo, rem + MISSION_CAPTURE_RING_X_MAX_MM + 20.0f, 0.0f))
    {
        chassis_brake_stop();
        taskENTER_CRITICAL();
        ctx.status.state = CAPTURE_P1_WAIT_STOP;
        ctx.status.state_enter_ms = now_ms;
        ctx.wait_stop_abort = true;
        ctx.pending_result = CAPTURE_P1_RES_BLUE_HAZARD;
        taskEXIT_CRITICAL();
        return;
    }

    /* 首趟及橙块进爪途中动态复查伴生块：防止预检后滚入或解除遮挡的伴生块被一起扫入夹环。 */
    const uint32_t capture_ms = motion_history_estimate_capture_ms(now_ms, &work_snap);
    if (has_companion_hazard(&work_snap, &servo, rem + MISSION_CAPTURE_X_TARGET_MM,
                             ctx.status.locked_y_mm, rem + 20.0f, ctx.status.locked_class_id,
                             ctx.status.first_trip, CAPTURE_DRIVE_SAME_OBJ_TOL_MM, true,
                             capture_ms, now_ms))
    {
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
        is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_CLOSE_MS, now_ms, now_ms);
    if (!settled && (uint32_t)(now_ms - ctx.status.state_enter_ms) < CAPTURE_CLOSE_TIMEOUT_MS)
    {
        return;
    }

    sync_last_frame(now_ms);
    taskENTER_CRITICAL();
    ctx.status.state = CAPTURE_P1_POST_VERIFY;
    ctx.status.state_enter_ms = now_ms;
    ctx.status.verify_samples = 0U;
    ctx.vote_green = 0U;
    ctx.vote_black = 0U;
    ctx.vote_orange = 0U;
    ctx.vote_blue = 0U;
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
    if (!is_settled_at(servo.gimbal_changed_ms, VISION_GIMBAL_SETTLE_MS, capture_ms, now_ms) ||
        !is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_CLOSE_MS, capture_ms, now_ms))
    {
        return;
    }
    if (ctx.has_last_frame && work_snap.session_id == ctx.last_session_id &&
        work_snap.seq == ctx.last_seq)
    {
        return;
    }
    ctx.has_last_frame = true;
    ctx.last_session_id = work_snap.session_id;
    ctx.last_seq = work_snap.seq;

    uint8_t fg = 0U;
    uint8_t fk = 0U;
    uint8_t fo = 0U;
    uint8_t fb = 0U;

    const uint8_t count = work_snap.detection.target_count <= VISION_MAX_TARGETS
                              ? work_snap.detection.target_count
                              : VISION_MAX_TARGETS;
    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *tgt = &work_snap.detection.targets[i];
        if (tgt->class_id > VISION_CLASS_BLACK_PYRAMID ||
            tgt->w < MISSION_CAPTURE_POST_MIN_BOX_PX ||
            tgt->h < MISSION_CAPTURE_POST_MIN_BOX_PX)
        {
            continue;
        }
        if (tgt->class_id == VISION_CLASS_BLUE_CUBE)
        {
            if (tgt->score_permille < MISSION_CAPTURE_POST_BLUE_MIN_SCORE_PERMILLE ||
                is_overlapping_non_blue_ghost(&work_snap, count, i))
            {
                continue;
            }
        }
        else if (tgt->score_permille < VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE)
        {
            continue;
        }
        vision_geo_point_t pt;
        bool gw_valid = false;
        float gw_mm = 0.0f;
        if (!project_p1_raw_contact(tgt, work_snap.detection.img_w, work_snap.detection.img_h,
                                    servo.gimbal_pose, &pt, &gw_valid, &gw_mm))
        {
            continue;
        }
        if (!gw_valid || gw_mm < object_min_width_mm(tgt->class_id))
        {
            continue;
        }
        if (pt.x_mm < MISSION_CAPTURE_RING_X_MIN_MM ||
            pt.x_mm > MISSION_CAPTURE_RING_X_MAX_MM ||
            fabsf(pt.y_mm) > MISSION_CAPTURE_RING_Y_MAX_MM)
        {
            continue;
        }

        if (tgt->class_id == VISION_CLASS_BLUE_CUBE)
        {
            fb++;
        }
        else if (tgt->class_id == VISION_CLASS_GREEN_CUBE)
        {
            /* 环内双绿块紧贴被合为一个超宽框时按 2 块计，防首趟多块漏判。 */
            fg = (uint8_t)(fg + ((gw_mm > VISION_GEO_CUBE_MAX_W_MM) ? 2U : 1U));
        }
        else if (tgt->class_id == VISION_CLASS_BLACK_PYRAMID)
        {
            fk = (uint8_t)(fk + ((gw_mm > VISION_GEO_PYRAMID_MAX_W_MM) ? 2U : 1U));
        }
        else if (tgt->class_id == VISION_CLASS_ORANGE_CUBE)
        {
            fo = (uint8_t)(fo + ((gw_mm > VISION_GEO_ORANGE_MAX_W_MM) ? 2U : 1U));
        }
    }

    if (fg > ctx.vote_green) { ctx.vote_green = fg; }
    if (fk > ctx.vote_black) { ctx.vote_black = fk; }
    if (fo > ctx.vote_orange) { ctx.vote_orange = fo; }
    if (fb > 0U)
    {
        ctx.blue_hit_frames++;
        if (fb > ctx.vote_blue) { ctx.vote_blue = fb; }
    }
    ctx.status.verify_samples++;

    if (ctx.status.verify_samples < MISSION_CAPTURE_VERIFY_FRAMES)
    {
        return;
    }

    const uint8_t g = ctx.vote_green;
    const uint8_t k = ctx.vote_black;
    const uint8_t o = ctx.vote_orange;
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
        taskEXIT_CRITICAL();
        start_reject_sequence(CAPTURE_P1_RES_BLUE_REJECTED, true, now_ms);
        return;
    }

    if (total == 0U)
    {
        taskENTER_CRITICAL();
        ctx.status.load = (capture_p1_load_t){
            .type = CAPTURE_LOAD_NONE,
            .blue_count = b
        };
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
            taskEXIT_CRITICAL();
            start_reject_sequence(CAPTURE_P1_RES_FIRST_TRIP_INVALID, true, now_ms);
        }
        return;
    }

    if (o == 1U && g == 0U && k == 0U)
    {
        taskENTER_CRITICAL();
        ctx.status.load = (capture_p1_load_t){
            .type = CAPTURE_LOAD_CASUALTY,
            .orange_count = 1U
        };
        taskEXIT_CRITICAL();
        publish_finish(CAPTURE_P1_RES_OK, now_ms);
        return;
    }

    if (o == 0U && (uint8_t)(g + k) >= 1U && (uint8_t)(g + k) <= 2U)
    {
        taskENTER_CRITICAL();
        ctx.status.load = (capture_p1_load_t){
            .type = CAPTURE_LOAD_SUPPLY,
            .green_count = g,
            .black_count = k
        };
        taskEXIT_CRITICAL();
        publish_finish(CAPTURE_P1_RES_OK, now_ms);
        return;
    }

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
        is_settled_at(servo.gripper_changed_ms, MISSION_GRIPPER_OPEN_MS, now_ms, now_ms);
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

    if (work_chassis.mode != CHASSIS_IDLE)
    {
        return;
    }
    if (work_chassis.stop_reason == 4U || work_chassis.stop_reason == 0U)
    {
        publish_finish(CAPTURE_P1_RES_ABORTED, now_ms);
        return;
    }
    if (work_chassis.stop_reason != 1U)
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
    /* 已倒车 180 mm 脱离拒收物块并停稳：及时闭合夹爪，保持行进/扫描期全程闭爪。 */
    (void)servo_set_gripper(SERVO_GRIPPER_CLOSED);
    publish_finish(ctx.pending_result, now_ms);
}

void capture_p1_init(void)
{
    taskENTER_CRITICAL();
    memset(&ctx, 0, sizeof(ctx));
    taskEXIT_CRITICAL();
}

bool capture_p1_start(uint8_t class_mask, bool first_trip, uint32_t now_ms)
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
    if (!heading_valid() || approach_p0_is_active() || mission_deliver_is_active())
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
    if (ctx.status.state != CAPTURE_P1_IDLE)
    {
        taskEXIT_CRITICAL();
        return false;
    }
    memset(&ctx, 0, sizeof(ctx));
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
