#include "mission_select.h"

#include "config/mission_config.h"
#include "config/vision_calib_config.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

typedef struct
{
    bool valid;
    int32_t l;
    int32_t r;
    int32_t t;
    int32_t b;
} base_box_rect_t;

bool mission_segment_hits_two_stage_corridor(float ax, float ay, float bx, float by,
                                             float body_max_x_mm, float body_half_y_mm,
                                             float claw_max_x_mm, float claw_half_y_mm)
{
    return vision_geo_segment_hits_two_stage_corridor(ax, ay, bx, by, body_max_x_mm, body_half_y_mm,
                                                      claw_max_x_mm, claw_half_y_mm, NULL, NULL);
}

static mission_ring_geom_t resolve_ring_geom(const mission_select_unlocked_opts_t *opts)
{
    mission_ring_geom_t g = {
        .ring_cx_mm = MISSION_CAPTURE_RING_CX_MM,
        .ring_cy_mm = MISSION_CAPTURE_RING_CY_MM,
        .ring_rx_mm = MISSION_CAPTURE_RING_RX_MM,
        .ring_ry_mm = MISSION_CAPTURE_RING_RY_MM,
        .blue_rx_mm = MISSION_CAPTURE_BLUE_RING_RX_MM,
        .blue_ry_mm = MISSION_CAPTURE_BLUE_RING_RY_MM
    };
    if (opts != NULL && opts->ring_geom.ring_cx_mm >= 80.0f && opts->ring_geom.ring_rx_mm >= 15.0f &&
        opts->ring_geom.ring_ry_mm >= 25.0f)
    {
        g = opts->ring_geom;
    }
    return g;
}

vision_geo_status_t mission_select_project_unlocked_object(servo_gimbal_pose_t gimbal_pose,
                                                           uint16_t img_w, uint16_t img_h,
                                                           const vision_target_t *target,
                                                           vision_geo_point_t *out)
{
    static const vision_geo_box_limit_t cube_lim = {
        MISSION_UNLOCKED_CUBE_MIN_W_MM, MISSION_UNLOCKED_CUBE_MAX_W_MM, 0.40f, 4.50f
    };
    static const vision_geo_box_limit_t pyr_lim = {
        MISSION_UNLOCKED_PYRAMID_MIN_W_MM, MISSION_UNLOCKED_PYRAMID_MAX_W_MM, 0.40f, 3.50f
    };
    static const vision_geo_box_limit_t orange_lim = {
        MISSION_UNLOCKED_ORANGE_MIN_W_MM, MISSION_UNLOCKED_ORANGE_MAX_W_MM, 0.30f, 5.50f
    };

    if (out == NULL || target == NULL)
    {
        return VISION_GEO_ERR_NOT_CALIBRATED;
    }
    const vision_geo_box_limit_t *lim = NULL;
    if (target->class_id == VISION_CLASS_GREEN_CUBE) { lim = &cube_lim; }
    else if (target->class_id == VISION_CLASS_BLACK_PYRAMID) { lim = &pyr_lim; }
    else if (target->class_id == VISION_CLASS_ORANGE_CUBE) { lim = &orange_lim; }
    return vision_geo_project_target_with_limits(gimbal_pose, img_w, img_h, target, lim, out);
}

/* 按局部失败点表评估目标权值（同类且距失败点 <= 140 mm：1 次乘 0.30 让位，>=2 次跳过）。 */
static float eval_fail_spot_weight(const mission_select_unlocked_opts_t *opts, uint8_t cls_a,
                                   uint8_t cls_b, float x_mm, float y_mm, bool *out_skip)
{
    if (out_skip != NULL)
    {
        *out_skip = false;
    }
    if (opts == NULL || opts->fail_spot_count == 0U)
    {
        return 1.0f;
    }
    const uint8_t n = (opts->fail_spot_count <= MISSION_UNLOCKED_FAIL_SPOT_CAP)
                          ? opts->fail_spot_count
                          : MISSION_UNLOCKED_FAIL_SPOT_CAP;
    const float r2 = MISSION_UNLOCKED_FAIL_SPOT_RADIUS_MM * MISSION_UNLOCKED_FAIL_SPOT_RADIUS_MM;
    uint8_t max_fails = 0U;
    for (uint8_t i = 0U; i < n; i++)
    {
        const mission_fail_spot_body_t *sp = &opts->fail_spots[i];
        if (sp->fail_count == 0U)
        {
            continue;
        }
        const bool cls_match = (sp->class_id == cls_a) ||
                               (cls_b != 0xFFU && sp->class_id == cls_b);
        if (!cls_match)
        {
            continue;
        }
        const float dx = x_mm - sp->x_mm;
        const float dy = y_mm - sp->y_mm;
        if (dx * dx + dy * dy <= r2 && sp->fail_count > max_fails)
        {
            max_fails = sp->fail_count;
        }
    }
    if (max_fails >= 2U)
    {
        if (out_skip != NULL)
        {
            *out_skip = true;
        }
        return 0.0f;
    }
    if (max_fails == 1U)
    {
        return MISSION_UNLOCKED_FAIL_ONCE_WEIGHT;
    }
    return 1.0f;
}

static bool is_object_class(uint8_t class_id)
{
    return class_id == VISION_CLASS_GREEN_CUBE || class_id == VISION_CLASS_BLUE_CUBE ||
           class_id == VISION_CLASS_ORANGE_CUBE || class_id == VISION_CLASS_BLACK_PYRAMID;
}

static bool point_in_rect(int32_t x, int32_t y, const base_box_rect_t *rect)
{
    return rect->valid && x >= rect->l && x <= rect->r && y >= rect->t && y <= rect->b;
}

static void find_base_rects(const vision_snapshot_t *snap, uint8_t count, bool team_is_red,
                            uint16_t min_score_permille, base_box_rect_t *own_rect,
                            base_box_rect_t *opp_rect)
{
    memset(own_rect, 0, sizeof(*own_rect));
    memset(opp_rect, 0, sizeof(*opp_rect));

    const uint8_t own_cls = team_is_red ? VISION_CLASS_RED_BASE : VISION_CLASS_BLUE_BASE;
    const uint8_t opp_cls = team_is_red ? VISION_CLASS_BLUE_BASE : VISION_CLASS_RED_BASE;
    uint32_t own_area = 0U;
    uint32_t opp_area = 0U;
    const vision_target_t *own_best = NULL;
    const vision_target_t *opp_best = NULL;

    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *t = &snap->detection.targets[i];
        if (t->score_permille < min_score_permille || t->w == 0U || t->h == 0U)
        {
            continue;
        }
        const uint32_t area = (uint32_t)t->w * (uint32_t)t->h;
        if (t->class_id == own_cls && area > own_area)
        {
            own_area = area;
            own_best = t;
        }
        else if (t->class_id == opp_cls && area > opp_area)
        {
            opp_area = area;
            opp_best = t;
        }
    }

    if (own_best != NULL)
    {
        /* 本方安全区左右 +8%、底边向下 +12% 外扩，覆盖基地前缘紫坡带防回扫误抓门口残留块。 */
        const int32_t pad_w =
            ((int32_t)own_best->w * (int32_t)MISSION_OPENING_OWN_BASE_EXP_X_PCT + 50) / 100;
        const int32_t pad_bot =
            ((int32_t)own_best->h * (int32_t)MISSION_OPENING_OWN_BASE_EXP_BOT_PCT + 50) / 100;
        const int32_t l = (int32_t)own_best->cx - (int32_t)(own_best->w / 2U);
        const int32_t t = (int32_t)own_best->cy - (int32_t)(own_best->h / 2U);
        own_rect->valid = true;
        own_rect->l = l - pad_w;
        own_rect->r = l + (int32_t)own_best->w + pad_w;
        own_rect->t = t;
        own_rect->b = t + (int32_t)own_best->h + pad_bot;
    }

    if (opp_best != NULL)
    {
        /* 对方安全区外扩 15% 缓冲区，严防靠近或碰触对方围栏与区内物块。 */
        const int32_t pad_w =
            ((int32_t)opp_best->w * (int32_t)MISSION_OPENING_OPP_BASE_EXP_PCT + 50) / 100;
        const int32_t pad_h =
            ((int32_t)opp_best->h * (int32_t)MISSION_OPENING_OPP_BASE_EXP_PCT + 50) / 100;
        const int32_t l = (int32_t)opp_best->cx - (int32_t)(opp_best->w / 2U);
        const int32_t t = (int32_t)opp_best->cy - (int32_t)(opp_best->h / 2U);
        opp_rect->valid = true;
        opp_rect->l = l - pad_w;
        opp_rect->r = l + (int32_t)opp_best->w + pad_w;
        opp_rect->t = t - pad_h;
        opp_rect->b = t + (int32_t)opp_best->h + pad_h;
    }
}

typedef struct
{
    float ux;
    float uy;
    float s0_mm;
    float s1_mm;
    float y1_mm;
    float sweep_x_min_mm;
    float sweep_x_max_mm;
    float p0_claw_max_x_mm;
    float p1_body_max_x_mm;
    float open_claw_max_x_mm;
    float ring_cx_mm;
    float ring_cy_mm;
    float hop_s0_mm;
} target_ray_plan_t;

static bool build_target_ray_plan(float tx, float ty, float rear_x_mm, target_ray_plan_t *out)
{
    const float range = hypotf(tx, ty);
    if (range < 1.0f || out == NULL)
    {
        return false;
    }
    float s0 = range - MISSION_APPROACH_OVERLAP_X_MM;
    if (s0 < 0.0f)
    {
        s0 = 0.0f;
    }
    const float x1 = range - s0;
    float s1 = x1 - MISSION_CAPTURE_X_TARGET_MM;
    if (s1 < 0.0f)
    {
        s1 = 0.0f;
    }
    if (s1 > MISSION_CAPTURE_DRIVE_MAX_MM)
    {
        s1 = MISSION_CAPTURE_DRIVE_MAX_MM;
    }
    *out = (target_ray_plan_t){
        .ux = tx / range,
        .uy = ty / range,
        .s0_mm = s0,
        .s1_mm = s1,
        .y1_mm = 0.0f,
        .sweep_x_min_mm = s0 + MISSION_CAPTURE_RING_X_MIN_MM,
        .sweep_x_max_mm = s0 + s1 + rear_x_mm
    };
    return true;
}

/* 解锁态三段式规划：|θ| <= 2° 按车头 +X 直行并保留横偏 y1，|θ| > 2° 按目标方向射线直行。 */
static bool build_unlocked_ray_plan(float tx, float ty, const mission_ring_geom_t *ring,
                                    target_ray_plan_t *out)
{
    const float range = hypotf(tx, ty);
    if (range < 1.0f || ring == NULL || out == NULL)
    {
        return false;
    }
    const float rad_to_deg = 180.0f / 3.14159265358979323846f;
    const float bearing_deg = atan2f(ty, tx) * rad_to_deg;
    float ux = 1.0f;
    float uy = 0.0f;
    float y1 = ty;
    if (fabsf(bearing_deg) > MISSION_APPROACH_TURN_DEADBAND_DEG)
    {
        ux = tx / range;
        uy = ty / range;
        y1 = 0.0f;
    }

    float d0 = range - MISSION_APPROACH_OVERLAP_X_MM;
    if (d0 < 0.0f) { d0 = 0.0f; }
    const float s0 = (d0 > MISSION_APPROACH_MIN_DRIVE_MM) ? d0 : 0.0f;

    const float x_along = tx * ux + ty * uy;
    const float x1 = x_along - s0;
    float d1 = x1 - MISSION_CAPTURE_X_TARGET_MM;
    if (d1 < 0.0f) { d1 = 0.0f; }
    if (d1 > MISSION_CAPTURE_DRIVE_MAX_MM) { d1 = MISSION_CAPTURE_DRIVE_MAX_MM; }
    const float s1 = (d1 > MISSION_CAPTURE_DRIVE_MIN_MM) ? d1 : 0.0f;

    float open_claw_max_x = s0 + s1 + MISSION_VEHICLE_CLAW_OPEN_X_MM;
    const float closed_claw_max_x = s0 + MISSION_VEHICLE_CLAW_CLOSED_X_MM;
    if (closed_claw_max_x > open_claw_max_x)
    {
        open_claw_max_x = closed_claw_max_x;
    }

    float hop_s0 = range - MISSION_APPROACH_HOP_STOP_X_MM;
    if (hop_s0 < 0.0f) { hop_s0 = 0.0f; }
    if (hop_s0 > 1350.0f) { hop_s0 = 1350.0f; }

    *out = (target_ray_plan_t){
        .ux = ux,
        .uy = uy,
        .s0_mm = s0,
        .s1_mm = s1,
        .y1_mm = y1,
        .sweep_x_min_mm = s0 + MISSION_CAPTURE_RING_X_MIN_MM,
        .sweep_x_max_mm = s0 + s1 + MISSION_CAPTURE_UNLOCKED_SWEEP_X_MM,
        .p0_claw_max_x_mm = closed_claw_max_x,
        .p1_body_max_x_mm = s0 + s1 + MISSION_VEHICLE_SHOVEL_X_MM,
        .open_claw_max_x_mm = open_claw_max_x,
        .ring_cx_mm = s0 + s1 + ring->ring_cx_mm,
        .ring_cy_mm = ring->ring_cy_mm,
        .hop_s0_mm = hop_s0
    };
    return true;
}

static bool point_in_ellipse(float x_mm, float y_mm, float cx_mm, float cy_mm,
                             float rx_mm, float ry_mm)
{
    if (rx_mm <= 1.0f || ry_mm <= 1.0f)
    {
        return false;
    }
    const float dx = (x_mm - cx_mm) / rx_mm;
    const float dy = (y_mm - cy_mm) / ry_mm;
    return (dx * dx + dy * dy) <= 1.0f;
}

static uint8_t estimate_supply_pieces(uint8_t class_id, float gw_mm)
{
    if (class_id == VISION_CLASS_GREEN_CUBE)
    {
        return (gw_mm > VISION_GEO_CUBE_MAX_W_MM) ? 2U : 1U;
    }
    if (class_id == VISION_CLASS_BLACK_PYRAMID)
    {
        return (gw_mm > VISION_GEO_PYRAMID_MAX_W_MM) ? 2U : 1U;
    }
    return 0U;
}

static bool segment_hits_x_band_centered(float ax, float ay, float bx, float by,
                                         float min_x_mm, float max_x_mm,
                                         float center_y_mm, float half_y_mm)
{
    const float len = max_x_mm - min_x_mm;
    if (len <= 0.0f || half_y_mm <= 0.0f)
    {
        return false;
    }
    return vision_geo_segment_hits_corridor(ax - min_x_mm, ay - center_y_mm,
                                            bx - min_x_mm, by - center_y_mm,
                                            len, half_y_mm, NULL, NULL);
}

static bool segment_hits_x_band(float ax, float ay, float bx, float by,
                                float min_x_mm, float max_x_mm, float half_y_mm)
{
    const float len = max_x_mm - min_x_mm;
    if (len <= 0.0f || half_y_mm <= 0.0f)
    {
        return false;
    }
    return vision_geo_segment_hits_corridor(ax - min_x_mm, ay, bx - min_x_mm, by, len, half_y_mm,
                                            NULL, NULL);
}

/* 计算点 (px, py) 到线段 (ax, ay)-(bx, by) 的最短距离平方，避免宽合并簇仅测中心漏检边缘紧贴块。 */
static float point_to_segment_dist_sq(float px, float py, float ax, float ay, float bx, float by)
{
    const float abx = bx - ax;
    const float aby = by - ay;
    const float ab_len_sq = abx * abx + aby * aby;
    if (ab_len_sq < 1.0e-3f)
    {
        const float dx = px - ax;
        const float dy = py - ay;
        return dx * dx + dy * dy;
    }
    float t = ((px - ax) * abx + (py - ay) * aby) / ab_len_sq;
    if (t < 0.0f) { t = 0.0f; }
    else if (t > 1.0f) { t = 1.0f; }
    const float qx = ax + t * abx;
    const float qy = ay + t * aby;
    const float dx = px - qx;
    const float dy = py - qy;
    return dx * dx + dy * dy;
}

static bool project_obj_span_full(const vision_snapshot_t *snap, const servo_status_t *servo,
                                  const vision_target_t *t, float *cx, float *cy,
                                  float *lx, float *ly, float *rx, float *ry, float *gw_mm)
{
    vision_geo_span_t span;
    if (!vision_geo_project_target_span(servo->gimbal_pose, snap->detection.img_w,
                                        snap->detection.img_h, t, &span))
    {
        return false;
    }
    if (cx != NULL) { *cx = span.mid.x_mm; }
    if (cy != NULL) { *cy = span.mid.y_mm; }
    *lx = span.has_edges ? span.left.x_mm : span.mid.x_mm;
    *ly = span.has_edges ? span.left.y_mm : span.mid.y_mm;
    *rx = span.has_edges ? span.right.x_mm : span.mid.x_mm;
    *ry = span.has_edges ? span.right.y_mm : span.mid.y_mm;
    if (gw_mm != NULL)
    {
        *gw_mm = span.gw_valid ? span.gw_mm : 0.0f;
    }
    return true;
}

static bool project_obj_span_xy(const vision_snapshot_t *snap, const servo_status_t *servo,
                                const vision_target_t *t, float *cx, float *cy,
                                float *lx, float *ly, float *rx, float *ry)
{
    return project_obj_span_full(snap, servo, t, cx, cy, lx, ly, rx, ry, NULL);
}

bool mission_select_first_trip_green_hint(const vision_snapshot_t *snap,
                                          const servo_status_t *servo, uint32_t now_ms,
                                          bool team_is_red, uint16_t min_score_permille,
                                          bool has_hint, float exp_bearing_deg,
                                          float exp_range_mm, mission_select_result_t *out)
{
    if (out == NULL)
    {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->reason = MISSION_SELECT_ERR_NO_LINK;

    if (servo == NULL || servo->gimbal_pose == SERVO_GIMBAL_OFF)
    {
        return false;
    }
    if (vision_geo_is_settling(servo, now_ms))
    {
        out->reason = MISSION_SELECT_ERR_SETTLING;
        return false;
    }
    if (snap == NULL || snap->link_state != VISION_LINK_OK_TARGETS ||
        snap->detection.target_count == 0U ||
        snap->detection.img_w != VISION_CALIB_IMG_W ||
        snap->detection.img_h != VISION_CALIB_IMG_H)
    {
        return false;
    }

    const uint8_t count = (snap->detection.target_count <= VISION_MAX_TARGETS)
                              ? snap->detection.target_count
                              : (uint8_t)VISION_MAX_TARGETS;

    base_box_rect_t own_rect;
    base_box_rect_t opp_rect;
    find_base_rects(snap, count, team_is_red, min_score_permille, &own_rect, &opp_rect);

    /* 预投影本帧全部有效物块及其底边左右角（跳过合并框剔除，确保合并簇边缘与任意蓝块均参与隔离和走廊拦截）。 */
    bool obj_ok[VISION_MAX_TARGETS];
    float obj_lx[VISION_MAX_TARGETS];
    float obj_ly[VISION_MAX_TARGETS];
    float obj_rx[VISION_MAX_TARGETS];
    float obj_ry[VISION_MAX_TARGETS];
    for (uint8_t i = 0U; i < count; i++)
    {
        obj_ok[i] = false;
        obj_lx[i] = obj_ly[i] = obj_rx[i] = obj_ry[i] = 0.0f;
        const vision_target_t *t = &snap->detection.targets[i];
        if (!is_object_class(t->class_id) || t->score_permille < min_score_permille ||
            t->w == 0U || t->h == 0U)
        {
            continue;
        }
        if (project_obj_span_xy(snap, servo, t, NULL, NULL,
                                &obj_lx[i], &obj_ly[i], &obj_rx[i], &obj_ry[i]))
        {
            obj_ok[i] = true;
        }
    }

    const bool use_hint = has_hint && isfinite(exp_bearing_deg) && isfinite(exp_range_mm) &&
                          exp_range_mm > 1.0f;
    bool matched_hint = false;
    float best_hint_cost = 1.0e9f;
    float best_cost = 1.0e9f;
    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *cand = &snap->detection.targets[i];
        if (cand->class_id != VISION_CLASS_GREEN_CUBE ||
            cand->score_permille < min_score_permille || cand->w == 0U || cand->h == 0U)
        {
            continue;
        }
        out->total_green_seen++;

        /* 1) 候选单绿块自身必须通过贴边裁切与单块接地宽度校验（严禁选合并宽框）。 */
        vision_geo_point_t cand_pt;
        const vision_geo_status_t st = vision_geo_project_target(
            servo->gimbal_pose, snap->detection.img_w, snap->detection.img_h, cand, &cand_pt);
        if (!vision_geo_is_valid(st) || cand_pt.x_mm <= 0.0f ||
            cand_pt.x_mm > MISSION_FIRST_MAX_X_MM)
        {
            continue;
        }

        /* 2) 基地禁区剔除：按物块接地底边中点 (cx, bot) 判别是否落在本方基地内或对方基地外扩 15% 缓冲区内，
         *    避免远处基地墙面投影重叠近处物块上半身造成误剔除。 */
        const int32_t cx = (int32_t)cand->cx;
        const int32_t bot = (int32_t)cand->cy + (int32_t)(cand->h / 2U);
        if (point_in_rect(cx, bot, &own_rect) || point_in_rect(cx, bot, &opp_rect))
        {
            out->rejected_base_zone++;
            continue;
        }

        /* 3) 定向进爪隔离与两段式蓝块走廊硬闸门（统一 P0 接近与 P1 进爪包络，不再用 100 mm 各向同性圆误杀侧旁块）。 */
        target_ray_plan_t plan;
        if (!build_target_ray_plan(cand_pt.x_mm, cand_pt.y_mm, MISSION_FIRST_ISO_REAR_X_MM, &plan))
        {
            continue;
        }
        const float blue_body_x =
            plan.s0_mm + plan.s1_mm + MISSION_VEHICLE_SHOVEL_X_MM + MISSION_FIRST_CORRIDOR_MARGIN_MM;
        const float blue_claw_x =
            plan.s0_mm + MISSION_VEHICLE_CLAW_CLOSED_X_MM + MISSION_FIRST_CORRIDOR_MARGIN_MM;
        const float p0_claw_x = plan.s0_mm + MISSION_VEHICLE_CLAW_CLOSED_X_MM + 10.0f;
        const bool check_p0_path = (plan.s0_mm > MISSION_APPROACH_MIN_DRIVE_MM);

        bool blue_blocked = false;
        bool iso_blocked = false;
        const float blue_r2 = MISSION_FIRST_BLUE_RADIUS_MM * MISSION_FIRST_BLUE_RADIUS_MM;

        for (uint8_t j = 0U; j < count; j++)
        {
            if (j == i || !obj_ok[j])
            {
                continue;
            }
            const vision_target_t *other = &snap->detection.targets[j];
            const float ax = obj_lx[j] * plan.ux + obj_ly[j] * plan.uy;
            const float ay = -obj_lx[j] * plan.uy + obj_ly[j] * plan.ux;
            const float bx = obj_rx[j] * plan.ux + obj_ry[j] * plan.uy;
            const float by = -obj_rx[j] * plan.uy + obj_ry[j] * plan.ux;

            if (other->class_id == VISION_CLASS_BLUE_CUBE)
            {
                const float d2 = point_to_segment_dist_sq(cand_pt.x_mm, cand_pt.y_mm, obj_lx[j],
                                                          obj_ly[j], obj_rx[j], obj_ry[j]);
                if (d2 < blue_r2 ||
                    mission_segment_hits_two_stage_corridor(
                        ax, ay, bx, by, blue_body_x, MISSION_VEHICLE_BODY_HALF_Y_MM,
                        blue_claw_x, MISSION_VEHICLE_CLAW_CLOSED_HALF_Y_MM) ||
                    segment_hits_x_band(ax, ay, bx, by, plan.sweep_x_min_mm, plan.sweep_x_max_mm,
                                        MISSION_FIRST_BLUE_SWEEP_HALF_Y_MM))
                {
                    blue_blocked = true;
                    break;
                }
            }
            else if ((check_p0_path &&
                      vision_geo_segment_hits_corridor(ax, ay, bx, by, p0_claw_x,
                                                       MISSION_VEHICLE_CLAW_CLOSED_HALF_Y_MM,
                                                       NULL, NULL)) ||
                     segment_hits_x_band(ax, ay, bx, by, plan.sweep_x_min_mm, plan.sweep_x_max_mm,
                                         MISSION_FIRST_ISO_HALF_Y_MM))
            {
                iso_blocked = true;
            }
        }

        if (blue_blocked)
        {
            out->rejected_blue++;
            continue;
        }
        if (iso_blocked)
        {
            out->rejected_isolation++;
            continue;
        }

        if (use_hint)
        {
            const float b_err = fabsf(cand_pt.bearing_deg - exp_bearing_deg);
            const float r_err = fabsf(cand_pt.range_mm - exp_range_mm);
            if (b_err <= 18.0f && r_err <= 220.0f)
            {
                const float hcost = r_err + 8.0f * b_err;
                if (!matched_hint || hcost < best_hint_cost)
                {
                    matched_hint = true;
                    best_hint_cost = hcost;
                    out->has_target = true;
                    out->target_index = i;
                    out->target = *cand;
                    out->geo = cand_pt;
                }
                continue;
            }
        }

        if (!matched_hint)
        {
            const float cost = cand_pt.range_mm + VISION_GEO_COST_Y_WEIGHT * fabsf(cand_pt.y_mm);
            if (!out->has_target || cost < best_cost)
            {
                best_cost = cost;
                out->has_target = true;
                out->target_index = i;
                out->target = *cand;
                out->geo = cand_pt;
            }
        }
    }

    if (out->has_target)
    {
        out->reason = MISSION_SELECT_OK;
        return true;
    }
    if (out->rejected_blue > 0U)
    {
        out->reason = MISSION_SELECT_ERR_REJECTED_BLUE;
    }
    else if (out->rejected_isolation > 0U)
    {
        out->reason = MISSION_SELECT_ERR_REJECTED_ISOLATION;
    }
    else if (out->rejected_base_zone > 0U)
    {
        out->reason = MISSION_SELECT_ERR_REJECTED_BASE_ZONE;
    }
    else
    {
        out->reason = MISSION_SELECT_ERR_NO_CANDIDATE;
    }
    return false;
}

bool mission_select_first_trip_green(const vision_snapshot_t *snap, const servo_status_t *servo,
                                     uint32_t now_ms, bool team_is_red,
                                     uint16_t min_score_permille, mission_select_result_t *out)
{
    return mission_select_first_trip_green_hint(snap, servo, now_ms, team_is_red,
                                                min_score_permille, false, 0.0f, 0.0f, out);
}

bool mission_select_has_forward_cluster(const vision_snapshot_t *snap, const servo_status_t *servo,
                                        uint32_t now_ms, uint16_t min_score_permille,
                                        float max_x_mm, float half_y_mm, float *out_min_x_mm)
{
    if (servo == NULL || servo->gimbal_pose == SERVO_GIMBAL_OFF ||
        vision_geo_is_settling(servo, now_ms) ||
        snap == NULL || snap->link_state != VISION_LINK_OK_TARGETS ||
        snap->detection.target_count == 0U ||
        !isfinite(max_x_mm) || max_x_mm <= 0.0f ||
        !isfinite(half_y_mm) || half_y_mm <= 0.0f)
    {
        return false;
    }

    const uint8_t count = (snap->detection.target_count <= VISION_MAX_TARGETS)
                              ? snap->detection.target_count
                              : (uint8_t)VISION_MAX_TARGETS;
    bool found = false;
    float min_x = max_x_mm;

    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *t = &snap->detection.targets[i];
        if (!is_object_class(t->class_id) || t->score_permille < min_score_permille ||
            t->w == 0U || t->h == 0U)
        {
            continue;
        }
        float px = 0.0f, py = 0.0f, lx = 0.0f, ly = 0.0f, rx = 0.0f, ry = 0.0f;
        if (project_obj_span_xy(snap, servo, t, &px, &py, &lx, &ly, &rx, &ry) &&
            px > 0.0f && px <= max_x_mm)
        {
            float y_min = py;
            float y_max = py;
            if (ly < y_min) { y_min = ly; }
            if (ly > y_max) { y_max = ly; }
            if (ry < y_min) { y_min = ry; }
            if (ry > y_max) { y_max = ry; }
            if (y_min <= half_y_mm && y_max >= -half_y_mm)
            {
                if (!found || px < min_x)
                {
                    found = true;
                    min_x = px;
                }
            }
        }
    }

    if (found && out_min_x_mm != NULL)
    {
        *out_min_x_mm = min_x;
    }
    return found;
}

static bool is_supply_class(uint8_t class_id)
{
    return class_id == VISION_CLASS_GREEN_CUBE || class_id == VISION_CLASS_BLACK_PYRAMID;
}

static uint8_t class_to_mask(uint8_t class_id)
{
    if (class_id > VISION_CLASS_BLACK_PYRAMID)
    {
        return 0U;
    }
    return (uint8_t)(1U << class_id);
}

static float estimate_trip_s(float range_mm, float bearing_deg)
{
    return (fabsf(bearing_deg) / 200.0f) + (range_mm / 500.0f) + MISSION_UNLOCKED_BASE_TRIP_S;
}

typedef enum
{
    CAND_PATH_OK = 0U,
    CAND_PATH_BLUE,
    CAND_PATH_BLOCKED,
    CAND_PATH_MIXED,
    CAND_PATH_CAPACITY
} cand_path_verdict_t;

typedef struct
{
    bool ok[VISION_MAX_TARGETS];
    float mx[VISION_MAX_TARGETS];
    float my[VISION_MAX_TARGETS];
    float lx[VISION_MAX_TARGETS];
    float ly[VISION_MAX_TARGETS];
    float rx[VISION_MAX_TARGETS];
    float ry[VISION_MAX_TARGETS];
    float gw[VISION_MAX_TARGETS];
} frame_obj_spans_t;

static bool candidate_hits_conflict_cluster(const mission_select_unlocked_opts_t *opts,
                                            uint8_t member_count, const uint8_t cls[2],
                                            const float mx[2], const float my[2])
{
    if (opts == NULL || opts->conflict_cluster_count == 0U || member_count == 0U)
    {
        return false;
    }
    const uint8_t n = (opts->conflict_cluster_count <= MISSION_UNLOCKED_CONFLICT_CLUSTER_CAP)
                          ? opts->conflict_cluster_count
                          : (uint8_t)MISSION_UNLOCKED_CONFLICT_CLUSTER_CAP;
    const float r2 = MISSION_UNLOCKED_CONFLICT_MATCH_RADIUS_MM *
                     MISSION_UNLOCKED_CONFLICT_MATCH_RADIUS_MM;
    for (uint8_t c = 0U; c < n; c++)
    {
        const mission_conflict_cluster_body_t *cl = &opts->conflict_clusters[c];
        const uint8_t pcnt = (cl->member_count <= 2U) ? cl->member_count : 2U;
        for (uint8_t m = 0U; m < member_count && m < 2U; m++)
        {
            const uint8_t mbit = class_to_mask(cls[m]);
            if (cl->class_mask != 0U && (cl->class_mask & mbit) == 0U)
            {
                continue;
            }
            for (uint8_t p = 0U; p < pcnt; p++)
            {
                const float dx = mx[m] - cl->x_mm[p];
                const float dy = my[m] - cl->y_mm[p];
                if (dx * dx + dy * dy <= r2)
                {
                    return true;
                }
            }
        }
    }
    return false;
}

static bool is_better_unlocked_cand(bool has_cur, bool cur_wide, float cur_util,
                                    bool cand_wide, float cand_util)
{
    if (!has_cur)
    {
        return true;
    }
    if (cur_wide != cand_wide)
    {
        return !cand_wide;
    }
    return cand_util > cur_util;
}

static bool hint_matches_classes(const mission_select_target_hint_t *hint, bool is_pair,
                                 mission_pick_kind_t kind, uint8_t cls_a, uint8_t cls_b)
{
    if (hint == NULL || !hint->valid)
    {
        return false;
    }
    const bool hint_is_pair = (hint->pick_kind == MISSION_PICK_GREEN_GREEN ||
                               hint->pick_kind == MISSION_PICK_GREEN_BLACK ||
                               hint->pick_kind == MISSION_PICK_BLACK_BLACK);
    if (hint_is_pair)
    {
        if (!is_pair)
        {
            return false;
        }
        return kind == hint->pick_kind ||
               ((cls_a == hint->class_a && cls_b == hint->class_b) ||
                (cls_a == hint->class_b && cls_b == hint->class_a));
    }
    if (is_pair)
    {
        return false;
    }
    return cls_a == hint->class_a;
}

static bool hint_geom_cost(const mission_select_target_hint_t *hint, float bearing_deg,
                           float range_mm, float *out_cost)
{
    if (hint == NULL || !hint->valid || !isfinite(hint->exp_bearing_deg) ||
        !isfinite(hint->exp_range_mm) || hint->exp_range_mm <= 1.0f)
    {
        return false;
    }
    float b_diff = bearing_deg - hint->exp_bearing_deg;
    while (b_diff > 180.0f) { b_diff -= 360.0f; }
    while (b_diff < -180.0f) { b_diff += 360.0f; }
    const float b_err = fabsf(b_diff);
    const float r_err = fabsf(range_mm - hint->exp_range_mm);
    if (b_err > 18.0f || r_err > 220.0f)
    {
        return false;
    }
    *out_cost = r_err + 8.0f * b_err;
    return true;
}

static void hint_record_ok(const mission_select_target_hint_t *hint,
                           const mission_select_candidate_t *cand,
                           mission_select_hint_status_t *status,
                           mission_select_candidate_t *best_cand, float *best_cost)
{
    if (hint == NULL || !hint->valid || cand == NULL)
    {
        return;
    }
    const bool is_pair = (cand->member_count == 2U);
    if (!hint_matches_classes(hint, is_pair, cand->kind, cand->member_class[0],
                              is_pair ? cand->member_class[1] : 0xFFU))
    {
        return;
    }
    float cost = 0.0f;
    if (!hint_geom_cost(hint, cand->geo.bearing_deg, cand->geo.range_mm, &cost))
    {
        return;
    }
    if (*status != MISSION_HINT_OK || cost < *best_cost)
    {
        *status = MISSION_HINT_OK;
        *best_cand = *cand;
        *best_cost = cost;
    }
}

static void hint_record_conflict(const mission_select_target_hint_t *hint, bool is_pair,
                                 mission_pick_kind_t kind, uint8_t cls_a, uint8_t cls_b,
                                 float bearing_deg, float range_mm,
                                 mission_select_hint_status_t *status)
{
    if (hint == NULL || !hint->valid || *status == MISSION_HINT_OK)
    {
        return;
    }
    if (!hint_matches_classes(hint, is_pair, kind, cls_a, cls_b))
    {
        return;
    }
    float cost = 0.0f;
    if (hint_geom_cost(hint, bearing_deg, range_mm, &cost))
    {
        *status = MISSION_HINT_CONFLICT;
    }
}

static bool should_skip_wide_orange(const mission_select_unlocked_opts_t *opts,
                                    float bearing_deg, float range_mm)
{
    if (opts == NULL || opts->skip_wide_count == 0U)
    {
        return false;
    }
    const uint8_t n = (opts->skip_wide_count <= MISSION_UNLOCKED_SKIP_WIDE_CAP)
                          ? opts->skip_wide_count
                          : MISSION_UNLOCKED_SKIP_WIDE_CAP;
    for (uint8_t i = 0U; i < n; i++)
    {
        float bd = bearing_deg - opts->skip_wide_bearing_deg[i];
        while (bd > 180.0f) { bd -= 360.0f; }
        while (bd < -180.0f) { bd += 360.0f; }
        if (fabsf(bd) <= 15.0f && fabsf(range_mm - opts->skip_wide_range_mm[i]) <= 200.0f)
        {
            return true;
        }
    }
    return false;
}

/* 解锁态统一路径与载荷核验（蓝块全程严控；非蓝块仅硬拒正前异类/超载顶推与抓口实混夹，外侧前铲邻块改软降权以保障密集场效率）。 */
static cand_path_verdict_t eval_unlocked_candidate_path(
    const vision_snapshot_t *snap, uint8_t count, const frame_obj_spans_t *objs,
    const mission_ring_geom_t *ring, uint8_t self_a, uint8_t self_b,
    bool is_orange_cand, uint8_t self_supply_pieces, float tx, float ty,
    float mem_ax, float mem_ay, float mem_bx, float mem_by,
    bool *out_near_blue, bool *out_need_mid_hop, bool *out_crowded)
{
    *out_near_blue = false;
    *out_need_mid_hop = false;
    *out_crowded = false;

    target_ray_plan_t plan;
    if (!build_unlocked_ray_plan(tx, ty, ring, &plan))
    {
        return CAND_PATH_BLOCKED;
    }

    const float range = hypotf(tx, ty);
    const bool is_coarse = (tx > VISION_GEO_FINE_MAX_X_MM);
    const float blue_near_r2 =
        MISSION_UNLOCKED_BLUE_NEAR_RADIUS_MM * MISSION_UNLOCKED_BLUE_NEAR_RADIUS_MM;
    const float coarse_nb_r2 =
        MISSION_UNLOCKED_COARSE_NEIGHBOR_RADIUS_MM * MISSION_UNLOCKED_COARSE_NEIGHBOR_RADIUS_MM;

    /* 1) 蓝块全程严控 + 统计 COARSE 附近是否存在紧密非蓝邻块。 */
    const float blue_body_max_x = plan.p1_body_max_x_mm + MISSION_CORRIDOR_UNLOCKED_MARGIN_MM;
    const float blue_p0_claw_max_x = plan.p0_claw_max_x_mm + MISSION_CORRIDOR_UNLOCKED_MARGIN_MM;
    const float blue_open_max_x = plan.open_claw_max_x_mm;
    const float blue_sweep_max_x = plan.sweep_x_max_mm + MISSION_CORRIDOR_UNLOCKED_MARGIN_MM;
    const bool has_y1 = (fabsf(plan.y1_mm) > 1.0f);

    bool coarse_has_neighbor = false;
    for (uint8_t k = 0U; k < count; k++)
    {
        if (k == self_a || k == self_b || !objs->ok[k])
        {
            continue;
        }
        const uint8_t cls_k = snap->detection.targets[k].class_id;
        const float d2_a = point_to_segment_dist_sq(mem_ax, mem_ay, objs->lx[k], objs->ly[k],
                                                    objs->rx[k], objs->ry[k]);
        const float d2_b = (self_b != 0xFFU)
                               ? point_to_segment_dist_sq(mem_bx, mem_by, objs->lx[k], objs->ly[k],
                                                          objs->rx[k], objs->ry[k])
                               : d2_a;
        const float d2_min = (d2_a < d2_b) ? d2_a : d2_b;

        if (cls_k == VISION_CLASS_BLUE_CUBE)
        {
            const float ax = objs->lx[k] * plan.ux + objs->ly[k] * plan.uy;
            const float ay = -objs->lx[k] * plan.uy + objs->ly[k] * plan.ux;
            const float bx = objs->rx[k] * plan.ux + objs->ry[k] * plan.uy;
            const float by = -objs->rx[k] * plan.uy + objs->ry[k] * plan.ux;

            /* 蓝块保守静态外包络：全行程前铲 ±112、P0 闭爪 ±68、CAD 张爪/进爪 ±110 与 y1 偏移带 ±50。 */
            if (vision_geo_segment_hits_corridor(ax, ay, bx, by, blue_body_max_x,
                                                 MISSION_VEHICLE_BODY_HALF_Y_MM, NULL, NULL) ||
                (plan.s0_mm > 0.0f &&
                 vision_geo_segment_hits_corridor(ax, ay, bx, by, blue_p0_claw_max_x,
                                                  MISSION_VEHICLE_CLAW_CLOSED_HALF_Y_MM, NULL,
                                                  NULL)) ||
                segment_hits_x_band_centered(ax, ay, bx, by, plan.s0_mm, blue_open_max_x, 0.0f,
                                             MISSION_VEHICLE_CLAW_OPEN_OUTER_HALF_Y_MM) ||
                (has_y1 &&
                 segment_hits_x_band_centered(ax, ay, bx, by, plan.sweep_x_min_mm, blue_sweep_max_x,
                                              plan.y1_mm, MISSION_CAPTURE_UNLOCKED_BLUE_HALF_Y_MM)))
            {
                return CAND_PATH_BLUE;
            }
            if (d2_min < blue_near_r2)
            {
                *out_near_blue = true;
            }
        }
        else if (is_coarse && d2_min < coarse_nb_r2)
        {
            coarse_has_neighbor = true;
        }
    }

    const bool will_two_hop =
        is_coarse &&
        (coarse_has_neighbor ||
         (range - MISSION_APPROACH_OVERLAP_X_MM) > MISSION_APPROACH_TWO_HOP_TRIG_MM);
    *out_need_mid_hop = (is_coarse && coarse_has_neighbor);

    /* 2) 非蓝块分层放宽：
     *    - 仅对正前窄通道（|my| <= 50 mm 且位于目标之前）会造成顶推混夹的异类块硬拒；
     *    - 前铲外侧旁观块（50..112 mm）只做软降权（×0.60）不硬杀，避免密集场连续空转 360°；
     *    - FINE 区用实测抓口伴生带（±40 mm）与标准闭爪主环中心判定，不再把闭爪复检外扩警戒框前移到选块阶段。 */
    const float nonblue_body_max_x =
        will_two_hop ? (plan.hop_s0_mm + MISSION_VEHICLE_SHOVEL_X_MM) : plan.p1_body_max_x_mm;
    const float nonblue_claw_max_x =
        will_two_hop ? (plan.hop_s0_mm + MISSION_VEHICLE_CLAW_CLOSED_X_MM) : plan.p0_claw_max_x_mm;
    const bool check_nonblue_claw = will_two_hop ? (plan.hop_s0_mm > 0.0f) : (plan.s0_mm > 0.0f);

    uint8_t total_supply = self_supply_pieces;
    bool hit_path_block = false;
    bool hit_mixed = false;
    bool hit_capacity = false;

    for (uint8_t k = 0U; k < count; k++)
    {
        if (k == self_a || k == self_b || !objs->ok[k])
        {
            continue;
        }
        const uint8_t cls_k = snap->detection.targets[k].class_id;
        if (cls_k == VISION_CLASS_BLUE_CUBE)
        {
            continue;
        }
        const float mx = objs->mx[k] * plan.ux + objs->my[k] * plan.uy;
        const float my = -objs->mx[k] * plan.uy + objs->my[k] * plan.ux;
        const float ax = objs->lx[k] * plan.ux + objs->ly[k] * plan.uy;
        const float ay = -objs->lx[k] * plan.uy + objs->ly[k] * plan.ux;
        const float bx = objs->rx[k] * plan.ux + objs->ry[k] * plan.uy;
        const float by = -objs->rx[k] * plan.uy + objs->ry[k] * plan.ux;

        const bool hetero = is_orange_cand || (cls_k == VISION_CLASS_ORANGE_CUBE);
        const bool in_front_center =
            check_nonblue_claw && mx > 0.0f && mx <= nonblue_claw_max_x &&
            fabsf(my) <= MISSION_UNLOCKED_NONBLUE_FRONT_HALF_Y_MM;
        if (in_front_center)
        {
            if (hetero)
            {
                hit_path_block = true;
                continue;
            }
            if (is_supply_class(cls_k))
            {
                const uint8_t add = estimate_supply_pieces(cls_k, objs->gw[k]);
                total_supply = (uint8_t)(total_supply + add);
                if (total_supply >= 3U)
                {
                    hit_capacity = true;
                    continue;
                }
                *out_crowded = true;
                continue;
            }
        }
        if (vision_geo_segment_hits_corridor(ax, ay, bx, by, nonblue_body_max_x,
                                             MISSION_VEHICLE_BODY_HALF_Y_MM, NULL, NULL) ||
            (check_nonblue_claw &&
             vision_geo_segment_hits_corridor(ax, ay, bx, by, nonblue_claw_max_x,
                                              MISSION_VEHICLE_CLAW_CLOSED_HALF_Y_MM, NULL, NULL)))
        {
            *out_crowded = true;
        }

        if (is_coarse)
        {
            continue;
        }

        const bool in_comp =
            segment_hits_x_band_centered(ax, ay, bx, by, plan.sweep_x_min_mm, plan.sweep_x_max_mm,
                                         0.0f, MISSION_CAPTURE_UNLOCKED_COMPANION_HALF_Y_MM) ||
            (has_y1 &&
             segment_hits_x_band_centered(ax, ay, bx, by, plan.sweep_x_min_mm, plan.sweep_x_max_mm,
                                          plan.y1_mm,
                                          MISSION_CAPTURE_UNLOCKED_COMPANION_HALF_Y_MM));
        const bool in_ring =
            point_in_ellipse(mx, my, plan.ring_cx_mm, plan.ring_cy_mm,
                             ring->ring_rx_mm, ring->ring_ry_mm);

        if (hetero)
        {
            /* 单橙禁止混入任何绿/黑物资或第二块橙块；物资路径双向防橙块混夹。 */
            if (in_comp || in_ring)
            {
                hit_mixed = true;
            }
        }
        else if (is_supply_class(cls_k) && (in_comp || in_ring))
        {
            const uint8_t add = estimate_supply_pieces(cls_k, objs->gw[k]);
            total_supply = (uint8_t)(total_supply + add);
            if (total_supply >= 3U)
            {
                hit_capacity = true;
            }
        }
    }

    if (hit_mixed)
    {
        return CAND_PATH_MIXED;
    }
    if (hit_capacity)
    {
        return CAND_PATH_CAPACITY;
    }
    if (hit_path_block)
    {
        return CAND_PATH_BLOCKED;
    }
    return CAND_PATH_OK;
}

bool mission_select_unlocked_target(const vision_snapshot_t *snap, const servo_status_t *servo,
                                    uint32_t now_ms, bool team_is_red,
                                    uint16_t min_score_permille,
                                    const mission_select_unlocked_opts_t *opts,
                                    mission_select_unlocked_result_t *out)
{
    if (out == NULL)
    {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->pair_index = 0xFFU;
    out->reason = MISSION_SELECT_ERR_NO_LINK;

    if (servo == NULL || servo->gimbal_pose == SERVO_GIMBAL_OFF)
    {
        return false;
    }
    if (vision_geo_is_settling(servo, now_ms))
    {
        out->reason = MISSION_SELECT_ERR_SETTLING;
        return false;
    }
    if (snap == NULL || snap->link_state != VISION_LINK_OK_TARGETS ||
        snap->detection.target_count == 0U ||
        snap->detection.img_w != VISION_CALIB_IMG_W ||
        snap->detection.img_h != VISION_CALIB_IMG_H)
    {
        return false;
    }

    uint8_t allow_mask = VISION_MASK_SAFE_OBJECTS;
    if (opts != NULL && opts->class_mask != 0U)
    {
        allow_mask = (uint8_t)(opts->class_mask & VISION_MASK_SAFE_OBJECTS);
    }
    if (allow_mask == 0U)
    {
        out->reason = MISSION_SELECT_ERR_NO_CANDIDATE;
        return false;
    }

    float p_black = MISSION_UNLOCKED_P_DELIVER_BLACK;
    if (opts != NULL && isfinite(opts->p_deliver_black) &&
        opts->p_deliver_black >= 0.2f && opts->p_deliver_black <= 1.0f)
    {
        p_black = opts->p_deliver_black;
    }
    const float max_trip_s =
        (opts != NULL && isfinite(opts->max_est_trip_s) && opts->max_est_trip_s > 0.0f)
            ? opts->max_est_trip_s
            : 0.0f;
    const mission_select_obs_mode_t obs_mode =
        (opts != NULL) ? opts->obs_mode : MISSION_SEL_OBS_STATIC;
    const mission_ring_geom_t ring = resolve_ring_geom(opts);
    const mission_select_target_hint_t *pri_hint =
        (opts != NULL && opts->primary_hint.valid) ? &opts->primary_hint : NULL;
    const mission_select_target_hint_t *chl_hint =
        (opts != NULL && opts->challenger_hint.valid) ? &opts->challenger_hint : NULL;
    if (pri_hint != NULL) { out->primary_hint_status = MISSION_HINT_MISSING; }
    if (chl_hint != NULL) { out->challenger_hint_status = MISSION_HINT_MISSING; }
    float pri_best_cost = 1.0e9f;
    float chl_best_cost = 1.0e9f;

    const uint8_t count = (snap->detection.target_count <= VISION_MAX_TARGETS)
                              ? snap->detection.target_count
                              : (uint8_t)VISION_MAX_TARGETS;

    base_box_rect_t own_rect;
    base_box_rect_t opp_rect;
    find_base_rects(snap, count, team_is_red, min_score_permille, &own_rect, &opp_rect);

    /* 若对方基地已逼近 < 480 mm 或底边贴边，预筛朝向对方基地 ±35° 内的目标，避免选块转向后被 P0 OPP_BASE 秒拒。 */
    vision_base_nav_t base_nav;
    vision_geo_eval_base_nav(snap, servo, now_ms, team_is_red, min_score_permille, &base_nav);
    const bool opp_near =
        base_nav.opp_base_seen &&
        (base_nav.opp_base_bottom_clipped ||
         (base_nav.opp_base_dist_valid &&
          base_nav.opp_base_bottom_x_mm < MISSION_APPROACH_OPP_BASE_MIN_X_MM));

    frame_obj_spans_t objs;
    memset(&objs, 0, sizeof(objs));
    bool cand_ok[VISION_MAX_TARGETS];
    bool cand_wide_orange[VISION_MAX_TARGETS];
    vision_geo_point_t cand_pt[VISION_MAX_TARGETS];

    for (uint8_t i = 0U; i < count; i++)
    {
        cand_ok[i] = false;
        cand_wide_orange[i] = false;
        const vision_target_t *t = &snap->detection.targets[i];
        if (!is_object_class(t->class_id) || t->score_permille < min_score_permille ||
            t->w == 0U || t->h == 0U)
        {
            continue;
        }
        if (project_obj_span_full(snap, servo, t, &objs.mx[i], &objs.my[i],
                                  &objs.lx[i], &objs.ly[i], &objs.rx[i], &objs.ry[i],
                                  &objs.gw[i]))
        {
            objs.ok[i] = true;
        }

        if ((allow_mask & class_to_mask(t->class_id)) == 0U)
        {
            continue;
        }
        out->total_candidates++;

        vision_geo_point_t gpt;
        const vision_geo_status_t st = mission_select_project_unlocked_object(
            servo->gimbal_pose, snap->detection.img_w, snap->detection.img_h, t, &gpt);
        if (!vision_geo_is_valid(st) || gpt.x_mm <= 0.0f || gpt.x_mm > MISSION_UNLOCKED_MAX_X_MM)
        {
            if (st == VISION_GEO_ERR_MERGED_BOX && t->class_id == VISION_CLASS_ORANGE_CUBE)
            {
                out->rejected_wide_orange++;
            }
            continue;
        }
        const int32_t cx = (int32_t)t->cx;
        const int32_t bot = (int32_t)t->cy + (int32_t)(t->h / 2U);
        if (point_in_rect(cx, bot, &own_rect) || point_in_rect(cx, bot, &opp_rect) ||
            (opp_near && fabsf(gpt.bearing_deg - base_nav.opp_base_bearing_deg) <= 35.0f))
        {
            out->rejected_base_zone++;
            continue;
        }
        if (t->class_id == VISION_CLASS_ORANGE_CUBE &&
            gpt.ground_width_mm > VISION_GEO_ORANGE_MAX_W_MM)
        {
            if (obs_mode != MISSION_SEL_OBS_SPIN ||
                should_skip_wide_orange(opts, gpt.bearing_deg, gpt.range_mm))
            {
                out->rejected_wide_orange++;
                hint_record_conflict(pri_hint, false, MISSION_PICK_ORANGE_SINGLE, t->class_id,
                                     0xFFU, gpt.bearing_deg, gpt.range_mm,
                                     &out->primary_hint_status);
                hint_record_conflict(chl_hint, false, MISSION_PICK_ORANGE_SINGLE, t->class_id,
                                     0xFFU, gpt.bearing_deg, gpt.range_mm,
                                     &out->challenger_hint_status);
                continue;
            }
            cand_wide_orange[i] = true;
        }
        cand_ok[i] = true;
        cand_pt[i] = gpt;
    }

    /* 1. 评估全部合法单块候选（三段式路径/混夹/容量硬筛 + 邻蓝 0.90 软降权 + 局部失败点降权 + 同遍历 Hint 复验）。 */
    for (uint8_t i = 0U; i < count; i++)
    {
        if (!cand_ok[i])
        {
            continue;
        }
        const vision_target_t *cand = &snap->detection.targets[i];
        const vision_geo_point_t *pt = &cand_pt[i];
        const bool is_orange = (cand->class_id == VISION_CLASS_ORANGE_CUBE);
        mission_pick_kind_t kind = MISSION_PICK_GREEN_SINGLE;
        float v_eff = 5.0f;
        uint8_t cap_mask = (uint8_t)(VISION_MASK_GREEN_ONLY | VISION_MASK_PYRAMID_ONLY);
        if (is_orange)
        {
            kind = MISSION_PICK_ORANGE_SINGLE;
            v_eff = 15.0f;
            cap_mask = VISION_MASK_ORANGE_ONLY;
        }
        else if (cand->class_id == VISION_CLASS_BLACK_PYRAMID)
        {
            kind = MISSION_PICK_BLACK_SINGLE;
            v_eff = 10.0f * p_black;
        }

        const uint8_t single_cls[2] = {cand->class_id, 0xFFU};
        const float single_mx[2] = {pt->x_mm, 0.0f};
        const float single_my[2] = {pt->y_mm, 0.0f};
        if (candidate_hits_conflict_cluster(opts, 1U, single_cls, single_mx, single_my))
        {
            out->rejected_conflict++;
            hint_record_conflict(pri_hint, false, kind, cand->class_id, 0xFFU, pt->bearing_deg,
                                 pt->range_mm, &out->primary_hint_status);
            hint_record_conflict(chl_hint, false, kind, cand->class_id, 0xFFU, pt->bearing_deg,
                                 pt->range_mm, &out->challenger_hint_status);
            continue;
        }

        bool spot_skip = false;
        const float spot_w =
            eval_fail_spot_weight(opts, cand->class_id, 0xFFU, pt->x_mm, pt->y_mm, &spot_skip);
        if (spot_skip)
        {
            out->rejected_fail_spot++;
            hint_record_conflict(pri_hint, false, kind, cand->class_id, 0xFFU, pt->bearing_deg,
                                 pt->range_mm, &out->primary_hint_status);
            hint_record_conflict(chl_hint, false, kind, cand->class_id, 0xFFU, pt->bearing_deg,
                                 pt->range_mm, &out->challenger_hint_status);
            continue;
        }

        const float t_est = estimate_trip_s(pt->range_mm, pt->bearing_deg);
        if (max_trip_s > 0.0f && t_est > max_trip_s)
        {
            out->rejected_time++;
            hint_record_conflict(pri_hint, false, kind, cand->class_id, 0xFFU, pt->bearing_deg,
                                 pt->range_mm, &out->primary_hint_status);
            hint_record_conflict(chl_hint, false, kind, cand->class_id, 0xFFU, pt->bearing_deg,
                                 pt->range_mm, &out->challenger_hint_status);
            continue;
        }

        const uint8_t self_pieces = is_orange ? 0U : estimate_supply_pieces(cand->class_id,
                                                                            pt->ground_width_mm);
        bool near_blue = false;
        bool need_mid_hop = false;
        bool crowded = false;
        const cand_path_verdict_t verdict = eval_unlocked_candidate_path(
            snap, count, &objs, &ring, i, 0xFFU, is_orange, self_pieces, pt->x_mm, pt->y_mm,
            pt->x_mm, pt->y_mm, pt->x_mm, pt->y_mm, &near_blue, &need_mid_hop, &crowded);
        if (verdict != CAND_PATH_OK)
        {
            if (verdict == CAND_PATH_BLUE) { out->rejected_blue++; }
            else if (verdict == CAND_PATH_MIXED) { out->rejected_mixed++; }
            else if (verdict == CAND_PATH_CAPACITY) { out->rejected_capacity++; }
            else { out->rejected_path++; }
            hint_record_conflict(pri_hint, false, kind, cand->class_id, 0xFFU, pt->bearing_deg,
                                 pt->range_mm, &out->primary_hint_status);
            hint_record_conflict(chl_hint, false, kind, cand->class_id, 0xFFU, pt->bearing_deg,
                                 pt->range_mm, &out->challenger_hint_status);
            continue;
        }

        float util = (v_eff / t_est) * spot_w;
        if (near_blue)
        {
            util *= MISSION_UNLOCKED_BLUE_NEAR_WEIGHT;
        }
        if (crowded)
        {
            util *= MISSION_UNLOCKED_PATH_CROWD_WEIGHT;
        }

        const mission_select_candidate_t cand_rec = {
            .valid = true,
            .near_blue = near_blue,
            .need_mid_hop = need_mid_hop,
            .need_static_width_check = cand_wide_orange[i],
            .kind = kind,
            .target_index = i,
            .pair_index = 0xFFU,
            .locked_class_id = cand->class_id,
            .capture_mask = cap_mask,
            .member_count = 1U,
            .member_class = {cand->class_id, 0xFFU},
            .member_x_mm = {pt->x_mm, 0.0f},
            .member_y_mm = {pt->y_mm, 0.0f},
            .geo = *pt,
            .v_eff = v_eff,
            .t_est_s = t_est,
            .utility = util
        };
        hint_record_ok(pri_hint, &cand_rec, &out->primary_hint_status, &out->primary_hint_cand,
                       &pri_best_cost);
        hint_record_ok(chl_hint, &cand_rec, &out->challenger_hint_status,
                       &out->challenger_hint_cand, &chl_best_cost);

        if (is_better_unlocked_cand(out->has_target, out->need_static_width_check, out->utility,
                                    cand_wide_orange[i], util))
        {
            out->has_target = true;
            out->near_blue = near_blue;
            out->need_mid_hop = need_mid_hop;
            out->need_static_width_check = cand_wide_orange[i];
            out->kind = kind;
            out->target_index = i;
            out->pair_index = 0xFFU;
            out->locked_class_id = cand->class_id;
            out->capture_mask = cap_mask;
            out->member_count = 1U;
            out->member_class[0] = cand->class_id;
            out->member_class[1] = 0xFFU;
            out->member_x_mm[0] = pt->x_mm;
            out->member_y_mm[0] = pt->y_mm;
            out->member_x_mm[1] = 0.0f;
            out->member_y_mm[1] = 0.0f;
            out->geo = *pt;
            out->v_eff = v_eff;
            out->t_est_s = t_est;
            out->utility = util;
        }
    }

    /* 2. 枚举天然双物资候选（中心距 <= 75 mm 且沿进爪轴中心纵差 <= 20 mm，确保总纵深 <= 60 mm 机械内径）。 */
    const float pair_max_d2 = MISSION_UNLOCKED_PAIR_MAX_DIST_MM * MISSION_UNLOCKED_PAIR_MAX_DIST_MM;
    const float rad_to_deg = 180.0f / 3.14159265358979323846f;

    for (uint8_t i = 0U; i < count; i++)
    {
        if (!cand_ok[i] || !is_supply_class(snap->detection.targets[i].class_id))
        {
            continue;
        }
        for (uint8_t j = (uint8_t)(i + 1U); j < count; j++)
        {
            if (!cand_ok[j] || !is_supply_class(snap->detection.targets[j].class_id))
            {
                continue;
            }
            const float dx = cand_pt[i].x_mm - cand_pt[j].x_mm;
            const float dy = cand_pt[i].y_mm - cand_pt[j].y_mm;
            if (dx * dx + dy * dy > pair_max_d2)
            {
                continue;
            }

            const float mx = 0.5f * (cand_pt[i].x_mm + cand_pt[j].x_mm);
            const float my = 0.5f * (cand_pt[i].y_mm + cand_pt[j].y_mm);
            const float range_mm = hypotf(mx, my);
            if (range_mm < 1.0f)
            {
                continue;
            }
            const float bearing_deg = atan2f(my, mx) * rad_to_deg;

            /* 沿实际进爪轴核对两块中心纵差：40 mm 方块总纵深 = 40 + |ΔX_along| <= 60 mm 机械内径。 */
            const bool use_ray = (fabsf(bearing_deg) > MISSION_APPROACH_TURN_DEADBAND_DEG);
            const float ux = use_ray ? (mx / range_mm) : 1.0f;
            const float uy = use_ray ? (my / range_mm) : 0.0f;
            const float pair_along = fabsf(dx * ux + dy * uy);
            const float pair_perp = fabsf(-dx * uy + dy * ux);
            const uint8_t ci = snap->detection.targets[i].class_id;
            const uint8_t cj = snap->detection.targets[j].class_id;
            mission_pick_kind_t kind = MISSION_PICK_GREEN_GREEN;
            float v_eff = 10.0f;
            uint8_t lock_cls = VISION_CLASS_GREEN_CUBE;

            if (ci == VISION_CLASS_BLACK_PYRAMID && cj == VISION_CLASS_BLACK_PYRAMID)
            {
                kind = MISSION_PICK_BLACK_BLACK;
                v_eff = 20.0f * p_black;
                lock_cls = VISION_CLASS_BLACK_PYRAMID;
            }
            else if (ci != cj)
            {
                kind = MISSION_PICK_GREEN_BLACK;
                v_eff = 15.0f * MISSION_UNLOCKED_P_DELIVER_GB;
                lock_cls = VISION_CLASS_BLACK_PYRAMID;
            }

            if (pair_along > MISSION_UNLOCKED_PAIR_MAX_ALONG_MM)
            {
                hint_record_conflict(pri_hint, true, kind, ci, cj, bearing_deg, range_mm,
                                     &out->primary_hint_status);
                hint_record_conflict(chl_hint, true, kind, ci, cj, bearing_deg, range_mm,
                                     &out->challenger_hint_status);
                continue;
            }

            const uint8_t pair_pieces = (uint8_t)(
                estimate_supply_pieces(ci, cand_pt[i].ground_width_mm) +
                estimate_supply_pieces(cj, cand_pt[j].ground_width_mm));
            if (pair_pieces >= 3U)
            {
                hint_record_conflict(pri_hint, true, kind, ci, cj, bearing_deg, range_mm,
                                     &out->primary_hint_status);
                hint_record_conflict(chl_hint, true, kind, ci, cj, bearing_deg, range_mm,
                                     &out->challenger_hint_status);
                continue;
            }

            const uint8_t pair_cls[2] = {ci, cj};
            const float pair_mx[2] = {cand_pt[i].x_mm, cand_pt[j].x_mm};
            const float pair_my[2] = {cand_pt[i].y_mm, cand_pt[j].y_mm};
            if (candidate_hits_conflict_cluster(opts, 2U, pair_cls, pair_mx, pair_my))
            {
                out->rejected_conflict++;
                hint_record_conflict(pri_hint, true, kind, ci, cj, bearing_deg, range_mm,
                                     &out->primary_hint_status);
                hint_record_conflict(chl_hint, true, kind, ci, cj, bearing_deg, range_mm,
                                     &out->challenger_hint_status);
                continue;
            }

            bool spot_skip = false;
            const float spot_w = eval_fail_spot_weight(opts, ci, cj, mx, my, &spot_skip);
            if (spot_skip)
            {
                hint_record_conflict(pri_hint, true, kind, ci, cj, bearing_deg, range_mm,
                                     &out->primary_hint_status);
                hint_record_conflict(chl_hint, true, kind, ci, cj, bearing_deg, range_mm,
                                     &out->challenger_hint_status);
                continue;
            }

            bool near_blue = false;
            bool need_mid_hop = false;
            bool crowded = false;
            const cand_path_verdict_t verdict = eval_unlocked_candidate_path(
                snap, count, &objs, &ring, i, j, false, pair_pieces, mx, my,
                cand_pt[i].x_mm, cand_pt[i].y_mm, cand_pt[j].x_mm, cand_pt[j].y_mm,
                &near_blue, &need_mid_hop, &crowded);
            if (verdict != CAND_PATH_OK)
            {
                hint_record_conflict(pri_hint, true, kind, ci, cj, bearing_deg, range_mm,
                                     &out->primary_hint_status);
                hint_record_conflict(chl_hint, true, kind, ci, cj, bearing_deg, range_mm,
                                     &out->challenger_hint_status);
                continue;
            }

            const float t_est = estimate_trip_s(range_mm, bearing_deg);
            if (max_trip_s > 0.0f && t_est > max_trip_s)
            {
                hint_record_conflict(pri_hint, true, kind, ci, cj, bearing_deg, range_mm,
                                     &out->primary_hint_status);
                hint_record_conflict(chl_hint, true, kind, ci, cj, bearing_deg, range_mm,
                                     &out->challenger_hint_status);
                continue;
            }

            float util = (v_eff / t_est) * spot_w;
            if (pair_perp > pair_along)
            {
                util *= MISSION_UNLOCKED_PAIR_SIDE_BONUS;
            }
            if (near_blue)
            {
                util *= MISSION_UNLOCKED_BLUE_NEAR_WEIGHT;
            }
            if (crowded)
            {
                util *= MISSION_UNLOCKED_PATH_CROWD_WEIGHT;
            }
            const vision_geo_point_t pair_geo = {
                .status = (mx <= 800.0f) ? VISION_GEO_OK_FINE : VISION_GEO_OK_COARSE,
                .x_mm = mx,
                .y_mm = my,
                .range_mm = range_mm,
                .bearing_deg = bearing_deg,
                .ground_width_mm = 0.0f
            };
            const mission_select_candidate_t cand_rec = {
                .valid = true,
                .near_blue = near_blue,
                .need_mid_hop = need_mid_hop,
                .need_static_width_check = false,
                .kind = kind,
                .target_index = i,
                .pair_index = j,
                .locked_class_id = lock_cls,
                .capture_mask = (uint8_t)(VISION_MASK_GREEN_ONLY | VISION_MASK_PYRAMID_ONLY),
                .member_count = 2U,
                .member_class = {ci, cj},
                .member_x_mm = {cand_pt[i].x_mm, cand_pt[j].x_mm},
                .member_y_mm = {cand_pt[i].y_mm, cand_pt[j].y_mm},
                .geo = pair_geo,
                .v_eff = v_eff,
                .t_est_s = t_est,
                .utility = util
            };
            hint_record_ok(pri_hint, &cand_rec, &out->primary_hint_status, &out->primary_hint_cand,
                           &pri_best_cost);
            hint_record_ok(chl_hint, &cand_rec, &out->challenger_hint_status,
                           &out->challenger_hint_cand, &chl_best_cost);

            if (is_better_unlocked_cand(out->has_target, out->need_static_width_check, out->utility,
                                        false, util))
            {
                out->has_target = true;
                out->near_blue = near_blue;
                out->need_mid_hop = need_mid_hop;
                out->need_static_width_check = false;
                out->kind = kind;
                out->target_index = i;
                out->pair_index = j;
                out->locked_class_id = lock_cls;
                out->capture_mask = (uint8_t)(VISION_MASK_GREEN_ONLY | VISION_MASK_PYRAMID_ONLY);
                out->member_count = 2U;
                out->member_class[0] = ci;
                out->member_class[1] = cj;
                out->member_x_mm[0] = cand_pt[i].x_mm;
                out->member_y_mm[0] = cand_pt[i].y_mm;
                out->member_x_mm[1] = cand_pt[j].x_mm;
                out->member_y_mm[1] = cand_pt[j].y_mm;
                out->geo = pair_geo;
                out->v_eff = v_eff;
                out->t_est_s = t_est;
                out->utility = util;
            }
        }
    }

    if (out->has_target)
    {
        out->reason = MISSION_SELECT_OK;
        return true;
    }
    if (out->rejected_time > 0U)
    {
        out->reason = MISSION_SELECT_ERR_REJECTED_TIME;
    }
    else if (out->rejected_conflict > 0U)
    {
        out->reason = MISSION_SELECT_ERR_REJECTED_CONFLICT;
    }
    else if (out->rejected_fail_spot > 0U)
    {
        out->reason = MISSION_SELECT_ERR_REJECTED_FAIL_SPOT;
    }
    else if (out->rejected_blue > 0U)
    {
        out->reason = MISSION_SELECT_ERR_REJECTED_BLUE;
    }
    else if (out->rejected_mixed > 0U)
    {
        out->reason = MISSION_SELECT_ERR_REJECTED_MIXED;
    }
    else if (out->rejected_capacity > 0U)
    {
        out->reason = MISSION_SELECT_ERR_REJECTED_CAPACITY;
    }
    else if (out->rejected_path > 0U)
    {
        out->reason = MISSION_SELECT_ERR_REJECTED_PATH;
    }
    else if (out->rejected_wide_orange > 0U)
    {
        out->reason = MISSION_SELECT_ERR_REJECTED_WIDE_ORANGE;
    }
    else if (out->rejected_base_zone > 0U)
    {
        out->reason = MISSION_SELECT_ERR_REJECTED_BASE_ZONE;
    }
    else
    {
        out->reason = MISSION_SELECT_ERR_NO_CANDIDATE;
    }
    return false;
}

const char *mission_pick_kind_name(mission_pick_kind_t kind)
{
    switch (kind)
    {
    case MISSION_PICK_GREEN_SINGLE:
        return "G1";
    case MISSION_PICK_BLACK_SINGLE:
        return "K1";
    case MISSION_PICK_ORANGE_SINGLE:
        return "O1";
    case MISSION_PICK_GREEN_GREEN:
        return "G2";
    case MISSION_PICK_GREEN_BLACK:
        return "GK";
    case MISSION_PICK_BLACK_BLACK:
        return "K2";
    case MISSION_PICK_NONE:
    default:
        return "NONE";
    }
}
