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
    if (body_max_x_mm > 0.0f &&
        vision_geo_segment_hits_corridor(ax, ay, bx, by, body_max_x_mm, body_half_y_mm, NULL, NULL))
    {
        return true;
    }
    const float claw_start_x = (body_max_x_mm > 0.0f) ? body_max_x_mm : 0.0f;
    const float claw_len = claw_max_x_mm - claw_start_x;
    if (claw_len > 0.0f &&
        vision_geo_segment_hits_corridor(ax - claw_start_x, ay, bx - claw_start_x, by,
                                         claw_len, claw_half_y_mm, NULL, NULL))
    {
        return true;
    }
    return false;
}

/* 将蓝块底边线段旋至车体->目标射线系，按整车两段式阶梯走廊（前铲 112 + 闭合爪 68）判别是否明显挡路。 */
static bool blue_blocks_two_stage_ray(float tx, float ty, float blx, float bly,
                                      float brx, float bry, float margin_mm)
{
    const float range = hypotf(tx, ty);
    if (range < 1.0f)
    {
        return false;
    }
    const float ux = tx / range;
    const float uy = ty / range;
    const float ax = blx * ux + bly * uy;
    const float ay = -blx * uy + bly * ux;
    const float bx = brx * ux + bry * uy;
    const float by = -brx * uy + bry * ux;

    float s_drive = range - MISSION_APPROACH_OVERLAP_X_MM;
    if (s_drive < 0.0f)
    {
        s_drive = 0.0f;
    }
    const float body_max_x = s_drive + MISSION_VEHICLE_SHOVEL_X_MM + margin_mm;
    const float claw_max_x = s_drive + MISSION_VEHICLE_CLAW_CLOSED_X_MM + margin_mm;
    return mission_segment_hits_two_stage_corridor(ax, ay, bx, by, body_max_x,
                                                   MISSION_VEHICLE_BODY_HALF_Y_MM, claw_max_x,
                                                   MISSION_VEHICLE_CLAW_CLOSED_HALF_Y_MM);
}

vision_geo_status_t mission_select_project_unlocked_object(servo_gimbal_pose_t gimbal_pose,
                                                           uint16_t img_w, uint16_t img_h,
                                                           const vision_target_t *target,
                                                           vision_geo_point_t *out)
{
    if (out == NULL || target == NULL)
    {
        return VISION_GEO_ERR_NOT_CALIBRATED;
    }
    if (target->class_id != VISION_CLASS_GREEN_CUBE &&
        target->class_id != VISION_CLASS_ORANGE_CUBE &&
        target->class_id != VISION_CLASS_BLACK_PYRAMID)
    {
        return vision_geo_project_target(gimbal_pose, img_w, img_h, target, out);
    }

    const int32_t left = (int32_t)target->cx - (int32_t)(target->w / 2U);
    const int32_t right = left + (int32_t)target->w;
    const int32_t top = (int32_t)target->cy - (int32_t)(target->h / 2U);
    const int32_t bottom = top + (int32_t)target->h;

    memset(out, 0, sizeof(*out));
    if (img_w != VISION_CALIB_IMG_W || img_h != VISION_CALIB_IMG_H)
    {
        out->status = VISION_GEO_ERR_NOT_CALIBRATED;
        return out->status;
    }
    if (target->w == 0U || target->h == 0U ||
        left <= (int32_t)VISION_GEO_BORDER_MARGIN_PX ||
        right >= (int32_t)img_w - (int32_t)VISION_GEO_BORDER_MARGIN_PX ||
        bottom >= (int32_t)img_h - (int32_t)VISION_GEO_BORDER_MARGIN_PX)
    {
        out->status = VISION_GEO_ERR_BORDER_CLIPPED;
        return out->status;
    }

    const float max_v = (float)(img_h - 1U);
    float v_px = (float)target->cy + 0.5f * (float)target->h;
    if (v_px > max_v)
    {
        v_px = max_v;
    }
    const vision_geo_status_t st =
        vision_geo_project_pixel(gimbal_pose, img_w, img_h, (float)target->cx, v_px, out);
    if (!vision_geo_is_valid(st))
    {
        return st;
    }

    vision_geo_point_t pt_l;
    vision_geo_point_t pt_r;
    const float u_l = (float)target->cx - 0.5f * (float)target->w;
    const float u_r = (float)target->cx + 0.5f * (float)target->w;
    if (!vision_geo_is_valid(vision_geo_project_pixel(gimbal_pose, img_w, img_h, u_l, v_px, &pt_l)) ||
        !vision_geo_is_valid(vision_geo_project_pixel(gimbal_pose, img_w, img_h, u_r, v_px, &pt_r)))
    {
        out->status = VISION_GEO_ERR_MERGED_BOX;
        return out->status;
    }
    const float gw_mm = hypotf(pt_r.x_mm - pt_l.x_mm, pt_r.y_mm - pt_l.y_mm);
    const float ar = (float)target->w / (float)target->h;
    const bool top_clipped = (top <= 4);
    float min_w = MISSION_UNLOCKED_CUBE_MIN_W_MM;
    float max_w = MISSION_UNLOCKED_CUBE_MAX_W_MM;
    float min_ar = 0.40f;
    float max_ar = 4.50f;
    if (target->class_id == VISION_CLASS_BLACK_PYRAMID)
    {
        min_w = MISSION_UNLOCKED_PYRAMID_MIN_W_MM;
        max_w = MISSION_UNLOCKED_PYRAMID_MAX_W_MM;
        max_ar = 3.50f;
    }
    else if (target->class_id == VISION_CLASS_ORANGE_CUBE)
    {
        min_w = MISSION_UNLOCKED_ORANGE_MIN_W_MM;
        max_w = MISSION_UNLOCKED_ORANGE_MAX_W_MM;
        min_ar = 0.30f;
        max_ar = 5.50f;
    }
    out->ground_width_mm = gw_mm;
    if (!isfinite(gw_mm) || gw_mm < min_w || gw_mm > max_w ||
        ar < min_ar || (!top_clipped && ar > max_ar))
    {
        out->status = VISION_GEO_ERR_MERGED_BOX;
        return out->status;
    }
    return out->status;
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

/* 判断点 (bx, by) 是否落在原点 (0,0) 至目标 (tx, ty) 的前向接近走廊内（半宽 half_w_mm，目标背后延展 extra_behind_mm）。 */
static bool point_in_approach_corridor(float tx, float ty, float bx, float by, float half_w_mm,
                                       float extra_behind_mm)
{
    const float len_sq = tx * tx + ty * ty;
    if (len_sq < 1.0f)
    {
        return false;
    }
    const float len = sqrtf(len_sq);
    const float ux = tx / len;
    const float uy = ty / len;
    const float along = bx * ux + by * uy;
    if (along < 0.0f || along > len + extra_behind_mm)
    {
        return false;
    }
    const float perp = fabsf(-bx * uy + by * ux);
    return perp <= half_w_mm;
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

static bool project_bottom_raw(const vision_snapshot_t *snap, const servo_status_t *servo,
                               const vision_target_t *t, vision_geo_point_t *out)
{
    const float max_v = (snap->detection.img_h > 0U) ? (float)(snap->detection.img_h - 1U) : 0.0f;
    float v_bot = (float)t->cy + 0.5f * (float)t->h;
    if (v_bot > max_v)
    {
        v_bot = max_v;
    }
    return vision_geo_is_valid(vision_geo_project_pixel(
        servo->gimbal_pose, snap->detection.img_w, snap->detection.img_h,
        (float)t->cx, v_bot, out));
}

static void project_bottom_span(const vision_snapshot_t *snap, const servo_status_t *servo,
                                const vision_target_t *t, const vision_geo_point_t *center_pt,
                                float *lx, float *ly, float *rx, float *ry)
{
    *lx = center_pt->x_mm;
    *ly = center_pt->y_mm;
    *rx = center_pt->x_mm;
    *ry = center_pt->y_mm;
    if (snap->detection.img_w == 0U || snap->detection.img_h == 0U)
    {
        return;
    }
    const float max_u = (float)(snap->detection.img_w - 1U);
    const float max_v = (float)(snap->detection.img_h - 1U);
    float v_bot = (float)t->cy + 0.5f * (float)t->h;
    if (v_bot > max_v) { v_bot = max_v; }
    float u_l = (float)t->cx - 0.5f * (float)t->w;
    float u_r = (float)t->cx + 0.5f * (float)t->w;
    if (u_l < 0.0f) { u_l = 0.0f; }
    if (u_l > max_u) { u_l = max_u; }
    if (u_r < 0.0f) { u_r = 0.0f; }
    if (u_r > max_u) { u_r = max_u; }

    vision_geo_point_t pt_l;
    vision_geo_point_t pt_r;
    if (vision_geo_is_valid(vision_geo_project_pixel(
            servo->gimbal_pose, snap->detection.img_w, snap->detection.img_h, u_l, v_bot, &pt_l)))
    {
        *lx = pt_l.x_mm;
        *ly = pt_l.y_mm;
    }
    if (vision_geo_is_valid(vision_geo_project_pixel(
            servo->gimbal_pose, snap->detection.img_w, snap->detection.img_h, u_r, v_bot, &pt_r)))
    {
        *rx = pt_r.x_mm;
        *ry = pt_r.y_mm;
    }
}

bool mission_select_first_trip_green(const vision_snapshot_t *snap, const servo_status_t *servo,
                                     uint32_t now_ms, bool team_is_red,
                                     uint16_t min_score_permille, mission_select_result_t *out)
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
    float obj_x[VISION_MAX_TARGETS];
    float obj_y[VISION_MAX_TARGETS];
    float obj_lx[VISION_MAX_TARGETS];
    float obj_ly[VISION_MAX_TARGETS];
    float obj_rx[VISION_MAX_TARGETS];
    float obj_ry[VISION_MAX_TARGETS];
    for (uint8_t i = 0U; i < count; i++)
    {
        obj_ok[i] = false;
        obj_x[i] = obj_y[i] = obj_lx[i] = obj_ly[i] = obj_rx[i] = obj_ry[i] = 0.0f;
        const vision_target_t *t = &snap->detection.targets[i];
        if (!is_object_class(t->class_id) || t->score_permille < min_score_permille ||
            t->w == 0U || t->h == 0U)
        {
            continue;
        }
        vision_geo_point_t pt;
        if (project_bottom_raw(snap, servo, t, &pt))
        {
            obj_ok[i] = true;
            obj_x[i] = pt.x_mm;
            obj_y[i] = pt.y_mm;
            project_bottom_span(snap, servo, t, &pt, &obj_lx[i], &obj_ly[i], &obj_rx[i],
                                &obj_ry[i]);
        }
    }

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

        /* 3) 邻域隔离与蓝块走廊硬闸门。 */
        bool blue_blocked = false;
        bool iso_blocked = false;
        const float iso_r2 = MISSION_FIRST_ISO_RADIUS_MM * MISSION_FIRST_ISO_RADIUS_MM;
        const float blue_r2 = MISSION_FIRST_BLUE_RADIUS_MM * MISSION_FIRST_BLUE_RADIUS_MM;

        for (uint8_t j = 0U; j < count; j++)
        {
            if (j == i || !obj_ok[j])
            {
                continue;
            }
            const vision_target_t *other = &snap->detection.targets[j];
            const float d2 = point_to_segment_dist_sq(cand_pt.x_mm, cand_pt.y_mm, obj_lx[j],
                                                      obj_ly[j], obj_rx[j], obj_ry[j]);

            if (other->class_id == VISION_CLASS_BLUE_CUBE)
            {
                if (d2 < blue_r2 ||
                    point_in_approach_corridor(cand_pt.x_mm, cand_pt.y_mm, obj_x[j], obj_y[j],
                                               MISSION_FIRST_BLUE_CORRIDOR_Y_MM, 60.0f) ||
                    point_in_approach_corridor(cand_pt.x_mm, cand_pt.y_mm, obj_lx[j], obj_ly[j],
                                               MISSION_FIRST_BLUE_CORRIDOR_Y_MM, 60.0f) ||
                    point_in_approach_corridor(cand_pt.x_mm, cand_pt.y_mm, obj_rx[j], obj_ry[j],
                                               MISSION_FIRST_BLUE_CORRIDOR_Y_MM, 60.0f))
                {
                    blue_blocked = true;
                    break;
                }
            }
            else if (d2 < iso_r2)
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
        vision_geo_point_t pt;
        if (project_bottom_raw(snap, servo, t, &pt) && pt.x_mm > 0.0f && pt.x_mm <= max_x_mm)
        {
            float lx = pt.x_mm, ly = pt.y_mm, rx = pt.x_mm, ry = pt.y_mm;
            project_bottom_span(snap, servo, t, &pt, &lx, &ly, &rx, &ry);
            float y_min = pt.y_mm;
            float y_max = pt.y_mm;
            if (ly < y_min) { y_min = ly; }
            if (ly > y_max) { y_max = ly; }
            if (ry < y_min) { y_min = ry; }
            if (ry > y_max) { y_max = ry; }
            if (y_min <= half_y_mm && y_max >= -half_y_mm)
            {
                if (!found || pt.x_mm < min_x)
                {
                    found = true;
                    min_x = pt.x_mm;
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

static float retry_weight(uint8_t fails)
{
    if (fails == 0U) { return 1.0f; }
    if (fails == 1U) { return 0.8f; }
    if (fails == 2U) { return 0.6f; }
    return 0.4f;
}

static float estimate_trip_s(float range_mm, float bearing_deg)
{
    return (fabsf(bearing_deg) / 200.0f) + (range_mm / 500.0f) + MISSION_UNLOCKED_BASE_TRIP_S;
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

    bool obj_ok[VISION_MAX_TARGETS];
    float obj_lx[VISION_MAX_TARGETS];
    float obj_ly[VISION_MAX_TARGETS];
    float obj_rx[VISION_MAX_TARGETS];
    float obj_ry[VISION_MAX_TARGETS];
    bool cand_ok[VISION_MAX_TARGETS];
    vision_geo_point_t cand_pt[VISION_MAX_TARGETS];

    for (uint8_t i = 0U; i < count; i++)
    {
        obj_ok[i] = false;
        cand_ok[i] = false;
        obj_lx[i] = obj_ly[i] = obj_rx[i] = obj_ry[i] = 0.0f;
        const vision_target_t *t = &snap->detection.targets[i];
        if (!is_object_class(t->class_id) || t->score_permille < min_score_permille ||
            t->w == 0U || t->h == 0U)
        {
            continue;
        }
        vision_geo_point_t pt;
        if (project_bottom_raw(snap, servo, t, &pt))
        {
            obj_ok[i] = true;
            project_bottom_span(snap, servo, t, &pt, &obj_lx[i], &obj_ly[i], &obj_rx[i],
                                &obj_ry[i]);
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
        cand_ok[i] = true;
        cand_pt[i] = gpt;
    }

    const float blue_near_r2 =
        MISSION_UNLOCKED_BLUE_NEAR_RADIUS_MM * MISSION_UNLOCKED_BLUE_NEAR_RADIUS_MM;
    const float mix_near_r2 =
        MISSION_UNLOCKED_MIX_NEAR_RADIUS_MM * MISSION_UNLOCKED_MIX_NEAR_RADIUS_MM;

    /* 1. 评估全部合法单块候选（邻近蓝块改为软降权 0.90，仅两段式走廊真挡路硬淘汰；按位失败点局部惩罚）。 */
    for (uint8_t i = 0U; i < count; i++)
    {
        if (!cand_ok[i])
        {
            continue;
        }
        const vision_target_t *cand = &snap->detection.targets[i];
        const vision_geo_point_t *pt = &cand_pt[i];
        bool spot_skip = false;
        const float spot_w =
            eval_fail_spot_weight(opts, cand->class_id, 0xFFU, pt->x_mm, pt->y_mm, &spot_skip);
        if (spot_skip)
        {
            out->rejected_fail_spot++;
            continue;
        }

        bool blue_blocked = false;
        bool near_blue = false;
        bool near_mix = false;

        for (uint8_t j = 0U; j < count; j++)
        {
            if (j == i || !obj_ok[j])
            {
                continue;
            }
            const vision_target_t *other = &snap->detection.targets[j];
            const float d2 = point_to_segment_dist_sq(pt->x_mm, pt->y_mm, obj_lx[j], obj_ly[j],
                                                      obj_rx[j], obj_ry[j]);
            if (other->class_id == VISION_CLASS_BLUE_CUBE)
            {
                if (blue_blocks_two_stage_ray(pt->x_mm, pt->y_mm, obj_lx[j], obj_ly[j],
                                              obj_rx[j], obj_ry[j],
                                              MISSION_CORRIDOR_UNLOCKED_MARGIN_MM))
                {
                    blue_blocked = true;
                    break;
                }
                if (d2 < blue_near_r2)
                {
                    near_blue = true;
                }
            }
            else if ((cand->class_id == VISION_CLASS_ORANGE_CUBE ||
                      other->class_id == VISION_CLASS_ORANGE_CUBE) && d2 < mix_near_r2)
            {
                near_mix = true;
            }
        }

        if (blue_blocked)
        {
            out->rejected_blue++;
            continue;
        }

        const float t_est = estimate_trip_s(pt->range_mm, pt->bearing_deg);
        if (max_trip_s > 0.0f && t_est > max_trip_s)
        {
            out->rejected_time++;
            continue;
        }

        mission_pick_kind_t kind = MISSION_PICK_GREEN_SINGLE;
        float v_eff = 5.0f;
        uint8_t cap_mask = (uint8_t)(VISION_MASK_GREEN_ONLY | VISION_MASK_PYRAMID_ONLY);
        if (cand->class_id == VISION_CLASS_ORANGE_CUBE)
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

        const uint8_t fails = (opts != NULL) ? opts->class_fail_count[cand->class_id] : 0U;
        float util = (v_eff / t_est) * retry_weight(fails) * spot_w;
        if (near_blue)
        {
            util *= MISSION_UNLOCKED_BLUE_NEAR_WEIGHT;
        }
        if (near_mix)
        {
            util *= MISSION_UNLOCKED_MIX_NEAR_WEIGHT;
        }
        if (!out->has_target || util > out->utility)
        {
            out->has_target = true;
            out->near_blue = near_blue;
            out->kind = kind;
            out->target_index = i;
            out->pair_index = 0xFFU;
            out->locked_class_id = cand->class_id;
            out->capture_mask = cap_mask;
            out->geo = *pt;
            out->v_eff = v_eff;
            out->t_est_s = t_est;
            out->utility = util;
        }
    }

    /* 2. 枚举天然双物资候选（中心距 <= 75 mm，横向并排乘 1.05；与单块共享两段式走廊与蓝块/橙块软降权）。 */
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
            const uint8_t ci = snap->detection.targets[i].class_id;
            const uint8_t cj = snap->detection.targets[j].class_id;
            bool spot_skip = false;
            const float spot_w = eval_fail_spot_weight(opts, ci, cj, mx, my, &spot_skip);
            if (spot_skip)
            {
                continue;
            }

            bool hazard = false;
            bool near_blue = false;
            bool near_mix = false;
            for (uint8_t k = 0U; k < count; k++)
            {
                if (k == i || k == j || !obj_ok[k])
                {
                    continue;
                }
                const uint8_t cls_k = snap->detection.targets[k].class_id;
                if (cls_k != VISION_CLASS_BLUE_CUBE && cls_k != VISION_CLASS_ORANGE_CUBE)
                {
                    continue;
                }
                const float d2_i = point_to_segment_dist_sq(cand_pt[i].x_mm, cand_pt[i].y_mm,
                                                            obj_lx[k], obj_ly[k], obj_rx[k],
                                                            obj_ry[k]);
                const float d2_j = point_to_segment_dist_sq(cand_pt[j].x_mm, cand_pt[j].y_mm,
                                                            obj_lx[k], obj_ly[k], obj_rx[k],
                                                            obj_ry[k]);
                if (cls_k == VISION_CLASS_BLUE_CUBE)
                {
                    if (blue_blocks_two_stage_ray(mx, my, obj_lx[k], obj_ly[k], obj_rx[k],
                                                  obj_ry[k], MISSION_CORRIDOR_UNLOCKED_MARGIN_MM))
                    {
                        hazard = true;
                        break;
                    }
                    if (d2_i < blue_near_r2 || d2_j < blue_near_r2)
                    {
                        near_blue = true;
                    }
                }
                else if (d2_i < mix_near_r2 || d2_j < mix_near_r2)
                {
                    near_mix = true;
                }
            }
            if (hazard)
            {
                continue;
            }

            const float range_mm = hypotf(mx, my);
            const float bearing_deg = atan2f(my, mx) * rad_to_deg;
            const float t_est = estimate_trip_s(range_mm, bearing_deg);
            if (max_trip_s > 0.0f && t_est > max_trip_s)
            {
                continue;
            }

            mission_pick_kind_t kind = MISSION_PICK_GREEN_GREEN;
            float v_eff = 10.0f;
            uint8_t lock_cls = VISION_CLASS_GREEN_CUBE;
            float w_retry = retry_weight((opts != NULL) ? opts->class_fail_count[VISION_CLASS_GREEN_CUBE] : 0U);

            if (ci == VISION_CLASS_BLACK_PYRAMID && cj == VISION_CLASS_BLACK_PYRAMID)
            {
                kind = MISSION_PICK_BLACK_BLACK;
                v_eff = 20.0f * p_black;
                lock_cls = VISION_CLASS_BLACK_PYRAMID;
                w_retry = retry_weight((opts != NULL) ? opts->class_fail_count[VISION_CLASS_BLACK_PYRAMID] : 0U);
            }
            else if (ci != cj)
            {
                kind = MISSION_PICK_GREEN_BLACK;
                v_eff = 15.0f * MISSION_UNLOCKED_P_DELIVER_GB;
                lock_cls = VISION_CLASS_BLACK_PYRAMID;
                const float wg = retry_weight((opts != NULL) ? opts->class_fail_count[VISION_CLASS_GREEN_CUBE] : 0U);
                const float wk = retry_weight((opts != NULL) ? opts->class_fail_count[VISION_CLASS_BLACK_PYRAMID] : 0U);
                w_retry = (wg < wk) ? wg : wk;
            }

            float util = (v_eff / t_est) * w_retry * spot_w;
            if (range_mm >= 1.0f)
            {
                const float ux = mx / range_mm;
                const float uy = my / range_mm;
                const float pair_along = fabsf(dx * ux + dy * uy);
                const float pair_perp = fabsf(-dx * uy + dy * ux);
                if (pair_perp > pair_along)
                {
                    util *= MISSION_UNLOCKED_PAIR_SIDE_BONUS;
                }
            }
            if (near_blue)
            {
                util *= MISSION_UNLOCKED_BLUE_NEAR_WEIGHT;
            }
            if (near_mix)
            {
                util *= MISSION_UNLOCKED_MIX_NEAR_WEIGHT;
            }
            if (!out->has_target || util > out->utility)
            {
                out->has_target = true;
                out->near_blue = near_blue;
                out->kind = kind;
                out->target_index = i;
                out->pair_index = j;
                out->locked_class_id = lock_cls;
                out->capture_mask = (uint8_t)(VISION_MASK_GREEN_ONLY | VISION_MASK_PYRAMID_ONLY);
                out->geo = (vision_geo_point_t){
                    .status = (mx <= 800.0f) ? VISION_GEO_OK_FINE : VISION_GEO_OK_COARSE,
                    .x_mm = mx,
                    .y_mm = my,
                    .range_mm = range_mm,
                    .bearing_deg = bearing_deg,
                    .ground_width_mm = 0.0f
                };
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
    else if (out->rejected_fail_spot > 0U)
    {
        out->reason = MISSION_SELECT_ERR_REJECTED_FAIL_SPOT;
    }
    else if (out->rejected_blue > 0U)
    {
        out->reason = MISSION_SELECT_ERR_REJECTED_BLUE;
    }
    else if (out->rejected_orange_iso > 0U)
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
