#include "capture_p1_guard.h"

#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "runtime/motion_history.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static float object_min_width_mm(uint8_t class_id, bool first_trip)
{
    if (class_id == VISION_CLASS_ORANGE_CUBE)
    {
        return first_trip ? VISION_GEO_ORANGE_MIN_W_MM : MISSION_UNLOCKED_ORANGE_MIN_W_MM;
    }
    if (class_id == VISION_CLASS_BLACK_PYRAMID)
    {
        return first_trip ? VISION_GEO_PYRAMID_MIN_W_MM : MISSION_UNLOCKED_PYRAMID_MIN_W_MM;
    }
    return first_trip ? VISION_GEO_CUBE_MIN_W_MM : MISSION_UNLOCKED_CUBE_MIN_W_MM;
}

static float object_max_width_mm(uint8_t class_id, bool first_trip)
{
    if (class_id == VISION_CLASS_ORANGE_CUBE)
    {
        /* 双橙块并排可达 ~160 mm，自目标排重保留 135 mm 上限以免把合并双橙误当单块放行。 */
        return VISION_GEO_ORANGE_MAX_W_MM;
    }
    if (class_id == VISION_CLASS_BLACK_PYRAMID)
    {
        return first_trip ? VISION_GEO_PYRAMID_MAX_W_MM : MISSION_UNLOCKED_PYRAMID_MAX_W_MM;
    }
    return first_trip ? VISION_GEO_CUBE_MAX_W_MM : MISSION_UNLOCKED_CUBE_MAX_W_MM;
}

static bool intervals_overlap(float a_min, float a_max, float b_min, float b_max)
{
    return a_min <= b_max && a_max >= b_min;
}

float capture_p1_bbox_iou(const vision_target_t *a, const vision_target_t *b)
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

bool capture_p1_is_blue_ghost(const vision_snapshot_t *snap, uint8_t count,
                              uint8_t blue_idx)
{
    if (snap == NULL || blue_idx >= count)
    {
        return false;
    }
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
            capture_p1_bbox_iou(blue, other) >= MISSION_CAPTURE_BLUE_OVERLAP_IOU)
        {
            return true;
        }
    }
    return false;
}

static capture_p1_ring_config_t resolve_ring_cfg(const capture_p1_ring_config_t *ring_cfg)
{
    if (ring_cfg != NULL)
    {
        return *ring_cfg;
    }
    return (capture_p1_ring_config_t){
        .ring_cx_mm = MISSION_CAPTURE_RING_CX_MM,
        .ring_cy_mm = MISSION_CAPTURE_RING_CY_MM,
        .ring_rx_mm = MISSION_CAPTURE_RING_RX_MM,
        .ring_ry_mm = MISSION_CAPTURE_RING_RY_MM,
        .blue_rx_mm = MISSION_CAPTURE_BLUE_RING_RX_MM,
        .blue_ry_mm = MISSION_CAPTURE_BLUE_RING_RY_MM
    };
}

void capture_p1_build_policy(bool first_trip, const capture_p1_ring_config_t *ring_cfg,
                             capture_p1_policy_t *out)
{
    if (out == NULL)
    {
        return;
    }
    const capture_p1_ring_config_t cfg = resolve_ring_cfg(ring_cfg);
    if (first_trip)
    {
        *out = (capture_p1_policy_t){
            .req_pre_frames = MISSION_CAPTURE_PRE_FRAMES_FIRST,
            .guard_hits = MISSION_CAPTURE_FIRST_GUARD_HITS,
            .pre_blue_max_x_mm = cfg.ring_cx_mm + cfg.blue_rx_mm,
            .sweep_blue_base_x_mm = cfg.ring_cx_mm + cfg.blue_rx_mm,
            .drive_blue_extra_x_mm = 20.0f,
            .drive_comp_extra_x_mm = 20.0f,
            .blue_half_y_mm = MISSION_CAPTURE_FIRST_BLUE_HALF_Y_MM,
            .blue_x_margin_mm = MISSION_CAPTURE_BLUE_MARGIN_MM,
            .comp_half_y_mm = MISSION_CAPTURE_COMPANION_HALF_Y_MM,
            .comp_sweep_base_x_mm = cfg.ring_cx_mm + cfg.ring_rx_mm + MISSION_CAPTURE_BLUE_MARGIN_MM
        };
    }
    else
    {
        *out = (capture_p1_policy_t){
            .req_pre_frames = MISSION_CAPTURE_PRE_FRAMES_UNLOCKED,
            .guard_hits = MISSION_CAPTURE_UNLOCKED_GUARD_HITS,
            .pre_blue_max_x_mm = MISSION_CAPTURE_UNLOCKED_SWEEP_X_MM,
            .sweep_blue_base_x_mm = MISSION_CAPTURE_UNLOCKED_SWEEP_X_MM,
            .drive_blue_extra_x_mm = 0.0f,
            .drive_comp_extra_x_mm = 0.0f,
            .blue_half_y_mm = MISSION_CAPTURE_UNLOCKED_BLUE_HALF_Y_MM,
            .blue_x_margin_mm = 0.0f,
            .comp_half_y_mm = MISSION_CAPTURE_UNLOCKED_COMPANION_HALF_Y_MM,
            .comp_sweep_base_x_mm = MISSION_CAPTURE_UNLOCKED_SWEEP_X_MM
        };
    }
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

static bool span_hits_ellipse(const vision_geo_span_t *span,
                              float cx_mm, float cy_mm, float rx_mm, float ry_mm)
{
    if (point_in_ellipse(span->mid.x_mm, span->mid.y_mm, cx_mm, cy_mm, rx_mm, ry_mm))
    {
        return true;
    }
    if (!span->has_edges)
    {
        return false;
    }
    return point_in_ellipse(span->left.x_mm, span->left.y_mm, cx_mm, cy_mm, rx_mm, ry_mm) ||
           point_in_ellipse(span->right.x_mm, span->right.y_mm, cx_mm, cy_mm, rx_mm, ry_mm);
}

bool capture_p1_has_blue_hazard(const vision_snapshot_t *snap, const servo_status_t *servo,
                                float max_x_mm, float ref_y_mm,
                                const capture_p1_ring_config_t *ring_cfg, bool first_trip)
{
    if (snap == NULL || servo == NULL || !snap->fresh ||
        snap->link_state != VISION_LINK_OK_TARGETS)
    {
        return false;
    }
    const capture_p1_ring_config_t cfg = resolve_ring_cfg(ring_cfg);
    capture_p1_policy_t pol;
    capture_p1_build_policy(first_trip, &cfg, &pol);
    const float x_upper = max_x_mm + pol.blue_x_margin_mm;
    const float y_center = first_trip ? 0.0f : cfg.ring_cy_mm;
    const float open_half_y = first_trip ? pol.blue_half_y_mm : MISSION_VEHICLE_CLAW_OPEN_OUTER_HALF_Y_MM;
    float s_plan_est = max_x_mm - pol.sweep_blue_base_x_mm;
    if (s_plan_est < 0.0f) { s_plan_est = 0.0f; }
    const float shovel_max_x = s_plan_est + MISSION_VEHICLE_SHOVEL_X_MM + pol.blue_x_margin_mm;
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
        if (capture_p1_is_blue_ghost(snap, count, i))
        {
            continue;
        }
        vision_geo_span_t span;
        if (!vision_geo_project_target_span(servo->gimbal_pose, snap->detection.img_w,
                                            snap->detection.img_h, tgt, &span) ||
            !span.gw_valid || span.gw_mm < VISION_GEO_CUBE_MIN_W_MM)
        {
            continue;
        }
        float x_min = span.mid.x_mm;
        float x_max = span.mid.x_mm;
        float y_min = span.mid.y_mm;
        float y_max = span.mid.y_mm;
        if (span.has_edges)
        {
            if (span.left.x_mm < x_min) { x_min = span.left.x_mm; }
            if (span.left.x_mm > x_max) { x_max = span.left.x_mm; }
            if (span.right.x_mm < x_min) { x_min = span.right.x_mm; }
            if (span.right.x_mm > x_max) { x_max = span.right.x_mm; }
            if (span.left.y_mm < y_min) { y_min = span.left.y_mm; }
            if (span.left.y_mm > y_max) { y_max = span.left.y_mm; }
            if (span.right.y_mm < y_min) { y_min = span.right.y_mm; }
            if (span.right.y_mm > y_max) { y_max = span.right.y_mm; }
        }
        /* 同步覆盖张爪外包络（解锁态 CAD 110 mm）、目标线与进爪前铲 ±112 mm 蓝块风险。 */
        if (intervals_overlap(x_min, x_max, MISSION_CAPTURE_RING_X_MIN_MM, x_upper) &&
            (intervals_overlap(y_min, y_max, y_center - open_half_y, y_center + open_half_y) ||
             intervals_overlap(y_min, y_max, ref_y_mm - pol.blue_half_y_mm,
                               ref_y_mm + pol.blue_half_y_mm)))
        {
            return true;
        }
        if (s_plan_est > 0.0f &&
            intervals_overlap(x_min, x_max, MISSION_CAPTURE_RING_X_MIN_MM, shovel_max_x) &&
            intervals_overlap(y_min, y_max, -MISSION_VEHICLE_BODY_HALF_Y_MM,
                              MISSION_VEHICLE_BODY_HALF_Y_MM))
        {
            return true;
        }
    }
    return false;
}

bool capture_p1_has_companion_hazard_ex(const vision_snapshot_t *snap, const servo_status_t *servo,
                                        float target_x_mm, float target_y_mm, float s_plan_mm,
                                        uint8_t target_class_id,
                                        const capture_p1_ring_config_t *ring_cfg, bool first_trip,
                                        float same_obj_tol_mm, bool compensate,
                                        uint32_t capture_ms, uint32_t now_ms,
                                        capture_p1_companion_hit_t *out_hit)
{
    if (out_hit != NULL)
    {
        memset(out_hit, 0, sizeof(*out_hit));
    }
    if (snap == NULL || servo == NULL)
    {
        return false;
    }
    const capture_p1_ring_config_t cfg = resolve_ring_cfg(ring_cfg);
    capture_p1_policy_t pol;
    capture_p1_build_policy(first_trip, &cfg, &pol);
    const uint8_t count = snap->detection.target_count <= VISION_MAX_TARGETS
                              ? snap->detection.target_count
                              : VISION_MAX_TARGETS;
    float s_plan = s_plan_mm;
    if (s_plan < 0.0f) { s_plan = 0.0f; }
    if (s_plan > MISSION_CAPTURE_DRIVE_MAX_MM + 20.0f) { s_plan = MISSION_CAPTURE_DRIVE_MAX_MM + 20.0f; }
    const float sweep_max_x = s_plan + pol.comp_sweep_base_x_mm;

    /* 最多排除 1 个符合单块宽度且最接近主目标预期位置的同类框作为主目标自身。 */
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
        vision_geo_span_t span;
        if (!vision_geo_project_target_span(servo->gimbal_pose, snap->detection.img_w,
                                            snap->detection.img_h, tgt, &span) ||
            !span.gw_valid || span.gw_mm < object_min_width_mm(tgt->class_id, first_trip) ||
            span.gw_mm > object_max_width_mm(tgt->class_id, first_trip))
        {
            continue;
        }
        float px = span.mid.x_mm;
        float py = span.mid.y_mm;
        if (compensate)
        {
            (void)motion_history_compensate_point(capture_ms, now_ms, span.mid.x_mm, span.mid.y_mm,
                                                  &px, &py);
        }
        const float dist = hypotf(px - target_x_mm, py - target_y_mm);
        if (dist <= best_self_dist)
        {
            best_self_dist = dist;
            self_idx = (int16_t)i;
        }
    }

    const float half_y = pol.comp_half_y_mm;
    const bool check_supply_cap = (!first_trip && target_class_id != VISION_CLASS_ORANGE_CUBE);
    uint8_t sweep_supply_pieces = 0U;
    uint8_t sweep_supply_mask = (target_class_id <= VISION_CLASS_BLACK_PYRAMID)
                                    ? (uint8_t)(1U << target_class_id)
                                    : 0U;

    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *tgt = &snap->detection.targets[i];
        if (tgt->class_id > VISION_CLASS_BLACK_PYRAMID ||
            tgt->score_permille < VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE)
        {
            continue;
        }
        if (!first_trip && tgt->class_id == VISION_CLASS_BLUE_CUBE)
        {
            /* 蓝块由专用蓝块哨兵拦截。 */
            continue;
        }
        const bool is_supply_obj = (tgt->class_id == VISION_CLASS_GREEN_CUBE ||
                                    tgt->class_id == VISION_CLASS_BLACK_PYRAMID);
        /* 物资容量统计需包含主目标自身（兼顾单收、双收与宽合并框）；其余异类/首趟检测跳过主目标自身。 */
        if ((int16_t)i == self_idx && !(check_supply_cap && is_supply_obj))
        {
            continue;
        }

        vision_geo_span_t span;
        if (!vision_geo_project_target_span(servo->gimbal_pose, snap->detection.img_w,
                                            snap->detection.img_h, tgt, &span))
        {
            continue;
        }
        if (!span.gw_valid || span.gw_mm < object_min_width_mm(tgt->class_id, first_trip))
        {
            continue;
        }
        float pts_x[3];
        float pts_y[3];
        uint8_t npts = 1U;
        pts_x[0] = span.mid.x_mm;
        pts_y[0] = span.mid.y_mm;
        if (span.has_edges)
        {
            pts_x[1] = span.left.x_mm;
            pts_y[1] = span.left.y_mm;
            pts_x[2] = span.right.x_mm;
            pts_y[2] = span.right.y_mm;
            npts = 3U;
        }
        float x_min = 1.0e9f;
        float x_max = -1.0e9f;
        float y_min = 1.0e9f;
        float y_max = -1.0e9f;
        float mid_x = span.mid.x_mm;
        float mid_y = span.mid.y_mm;
        for (uint8_t k = 0U; k < npts; k++)
        {
            float px = pts_x[k];
            float py = pts_y[k];
            if (compensate)
            {
                (void)motion_history_compensate_point(capture_ms, now_ms, pts_x[k], pts_y[k],
                                                      &px, &py);
            }
            if (k == 0U)
            {
                mid_x = px;
                mid_y = py;
            }
            if (px < x_min) { x_min = px; }
            if (px > x_max) { x_max = px; }
            if (py < y_min) { y_min = py; }
            if (py > y_max) { y_max = py; }
        }
        if (intervals_overlap(x_min, x_max, MISSION_CAPTURE_RING_X_MIN_MM, sweep_max_x) &&
            (intervals_overlap(y_min, y_max, -half_y, half_y) ||
             intervals_overlap(y_min, y_max, target_y_mm - half_y, target_y_mm + half_y)))
        {
            if (check_supply_cap && is_supply_obj)
            {
                const float single_max_w = (tgt->class_id == VISION_CLASS_GREEN_CUBE)
                                               ? VISION_GEO_CUBE_MAX_W_MM
                                               : VISION_GEO_PYRAMID_MAX_W_MM;
                const uint8_t add = (span.gw_mm > single_max_w) ? 2U : 1U;
                sweep_supply_pieces = (uint8_t)(sweep_supply_pieces + add);
                sweep_supply_mask = (uint8_t)(sweep_supply_mask | (uint8_t)(1U << tgt->class_id));
                if (sweep_supply_pieces >= 3U)
                {
                    if (out_hit != NULL)
                    {
                        out_hit->valid = true;
                        out_hit->class_mask = sweep_supply_mask;
                        out_hit->member_count = 2U;
                        out_hit->body_x_mm[0] = target_x_mm;
                        out_hit->body_y_mm[0] = target_y_mm;
                        out_hit->body_x_mm[1] = mid_x;
                        out_hit->body_y_mm[1] = mid_y;
                    }
                    return true;
                }
            }
            else
            {
                if (out_hit != NULL)
                {
                    uint8_t cmask = (target_class_id <= VISION_CLASS_BLACK_PYRAMID)
                                        ? (uint8_t)(1U << target_class_id)
                                        : 0U;
                    cmask = (uint8_t)(cmask | (uint8_t)(1U << tgt->class_id));
                    out_hit->valid = true;
                    out_hit->class_mask = cmask;
                    out_hit->member_count = 2U;
                    out_hit->body_x_mm[0] = target_x_mm;
                    out_hit->body_y_mm[0] = target_y_mm;
                    out_hit->body_x_mm[1] = mid_x;
                    out_hit->body_y_mm[1] = mid_y;
                }
                return true;
            }
        }
    }
    return false;
}

bool capture_p1_has_companion_hazard(const vision_snapshot_t *snap, const servo_status_t *servo,
                                     float target_x_mm, float target_y_mm, float s_plan_mm,
                                     uint8_t target_class_id,
                                     const capture_p1_ring_config_t *ring_cfg, bool first_trip,
                                     float same_obj_tol_mm, bool compensate,
                                     uint32_t capture_ms, uint32_t now_ms)
{
    return capture_p1_has_companion_hazard_ex(snap, servo, target_x_mm, target_y_mm, s_plan_mm,
                                              target_class_id, ring_cfg, first_trip,
                                              same_obj_tol_mm, compensate, capture_ms, now_ms,
                                              NULL);
}

void capture_p1_count_ring_frame(const vision_snapshot_t *snap, const servo_status_t *servo,
                                 const capture_p1_ring_config_t *ring_cfg,
                                 capture_p1_ring_counts_t *out)
{
    if (out == NULL)
    {
        return;
    }
    memset(out, 0, sizeof(*out));
    if (snap == NULL || servo == NULL)
    {
        return;
    }

    const capture_p1_ring_config_t cfg = resolve_ring_cfg(ring_cfg);
    const uint8_t count = snap->detection.target_count <= VISION_MAX_TARGETS
                              ? snap->detection.target_count
                              : VISION_MAX_TARGETS;

    /* 第一遍：按主载荷紧凑椭圆与蓝块椭圆统计环内明确载荷（橙长块兼顾底边三点穿环）。 */
    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *tgt = &snap->detection.targets[i];
        if (tgt->class_id > VISION_CLASS_BLACK_PYRAMID ||
            tgt->w < MISSION_CAPTURE_POST_MIN_BOX_PX ||
            tgt->h < MISSION_CAPTURE_POST_MIN_BOX_PX)
        {
            continue;
        }
        if (tgt->class_id == VISION_CLASS_BLUE_CUBE)
        {
            if (tgt->score_permille < MISSION_CAPTURE_POST_BLUE_MIN_SCORE_PERMILLE ||
                capture_p1_is_blue_ghost(snap, count, i))
            {
                continue;
            }
        }
        else if (tgt->score_permille < VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE)
        {
            continue;
        }
        vision_geo_span_t span;
        if (!vision_geo_project_target_span(servo->gimbal_pose, snap->detection.img_w,
                                            snap->detection.img_h, tgt, &span))
        {
            continue;
        }
        if (!span.gw_valid || span.gw_mm < object_min_width_mm(tgt->class_id, true))
        {
            continue;
        }
        const float rx = (tgt->class_id == VISION_CLASS_BLUE_CUBE) ? cfg.blue_rx_mm : cfg.ring_rx_mm;
        const float ry = (tgt->class_id == VISION_CLASS_BLUE_CUBE) ? cfg.blue_ry_mm : cfg.ring_ry_mm;
        const bool in_ring =
            (tgt->class_id == VISION_CLASS_ORANGE_CUBE)
                ? span_hits_ellipse(&span, cfg.ring_cx_mm, cfg.ring_cy_mm, rx, ry)
                : point_in_ellipse(span.mid.x_mm, span.mid.y_mm, cfg.ring_cx_mm, cfg.ring_cy_mm,
                                   rx, ry);
        if (!in_ring)
        {
            continue;
        }

        if (tgt->class_id == VISION_CLASS_BLUE_CUBE)
        {
            out->blue++;
        }
        else if (tgt->class_id == VISION_CLASS_GREEN_CUBE)
        {
            /* 环内双绿块紧贴被合为一个超宽框时按 2 块计，防首趟多块漏判。 */
            out->green = (uint8_t)(out->green + ((span.gw_mm > VISION_GEO_CUBE_MAX_W_MM) ? 2U : 1U));
        }
        else if (tgt->class_id == VISION_CLASS_BLACK_PYRAMID)
        {
            out->black = (uint8_t)(out->black + ((span.gw_mm > VISION_GEO_PYRAMID_MAX_W_MM) ? 2U : 1U));
        }
        else if (tgt->class_id == VISION_CLASS_ORANGE_CUBE)
        {
            out->orange = (uint8_t)(out->orange + ((span.gw_mm > VISION_GEO_ORANGE_MAX_W_MM) ? 2U : 1U));
        }
    }

    /* 第二遍（异类混夹警戒椭圆）：仅当环内已确认单侧类别时，以放大椭圆+半遮挡低门槛复扫对侧异类，
     * 专防撑爪微张前凸、伤员竖夹旁挤绿块及高块半遮挡低分窄框漏判。 */
    const bool scan_supply_mix = (out->orange > 0U && out->green == 0U && out->black == 0U);
    const bool scan_orange_mix = ((out->green > 0U || out->black > 0U) && out->orange == 0U);
    if (!scan_supply_mix && !scan_orange_mix)
    {
        return;
    }

    const float mix_rx = cfg.ring_rx_mm + MISSION_CAPTURE_MIX_RX_EXTRA_MM;
    const float mix_ry = cfg.ring_ry_mm + MISSION_CAPTURE_MIX_RY_EXTRA_MM;
    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *tgt = &snap->detection.targets[i];
        if (tgt->w < MISSION_CAPTURE_MIX_MIN_BOX_PX ||
            tgt->h < MISSION_CAPTURE_MIX_MIN_BOX_PX ||
            tgt->score_permille < MISSION_CAPTURE_MIX_MIN_SCORE_PERMILLE)
        {
            continue;
        }
        if (scan_supply_mix)
        {
            if (tgt->class_id != VISION_CLASS_GREEN_CUBE &&
                tgt->class_id != VISION_CLASS_BLACK_PYRAMID)
            {
                continue;
            }
        }
        else
        {
            if (tgt->class_id != VISION_CLASS_ORANGE_CUBE)
            {
                continue;
            }
        }
        vision_geo_span_t span;
        if (!vision_geo_project_target_span(servo->gimbal_pose, snap->detection.img_w,
                                            snap->detection.img_h, tgt, &span))
        {
            continue;
        }
        const float min_w = (tgt->class_id == VISION_CLASS_ORANGE_CUBE)
                                ? MISSION_CAPTURE_MIX_ORANGE_MIN_W_MM
                                : MISSION_CAPTURE_MIX_MIN_W_MM;
        if (!span.gw_valid || span.gw_mm < min_w)
        {
            continue;
        }
        if (!span_hits_ellipse(&span, cfg.ring_cx_mm, cfg.ring_cy_mm, mix_rx, mix_ry))
        {
            continue;
        }
        if (tgt->class_id == VISION_CLASS_GREEN_CUBE)
        {
            out->green++;
        }
        else if (tgt->class_id == VISION_CLASS_BLACK_PYRAMID)
        {
            out->black++;
        }
        else if (tgt->class_id == VISION_CLASS_ORANGE_CUBE)
        {
            out->orange++;
        }
    }
}
