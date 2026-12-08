#include "vision_geo.h"

#include "config/vision_calib_config.h"

#include <math.h>
#include <string.h>

#define VISION_RAD_TO_DEG 57.2957795f

typedef struct
{
    float cam_x_mm;
    float cam_y_mm;
    float cam_z_mm;
    float h[3][3];
} vision_pose_calib_t;

typedef struct
{
    float min_w_mm;
    float max_w_mm;
    float min_ar;
    float max_ar;
} vision_box_limits_t;

static const vision_pose_calib_t p0_search_calib = {
    .cam_x_mm = VISION_CALIB_P0_CAM_X_MM,
    .cam_y_mm = VISION_CALIB_P0_CAM_Y_MM,
    .cam_z_mm = VISION_CALIB_P0_CAM_Z_MM,
    .h = {
        {VISION_CALIB_H_P0_00, VISION_CALIB_H_P0_01, VISION_CALIB_H_P0_02},
        {VISION_CALIB_H_P0_10, VISION_CALIB_H_P0_11, VISION_CALIB_H_P0_12},
        {VISION_CALIB_H_P0_20, VISION_CALIB_H_P0_21, VISION_CALIB_H_P0_22},
    },
};

static const vision_pose_calib_t p1_overlook_calib = {
    .cam_x_mm = VISION_CALIB_P1_CAM_X_MM,
    .cam_y_mm = VISION_CALIB_P1_CAM_Y_MM,
    .cam_z_mm = VISION_CALIB_P1_CAM_Z_MM,
    .h = {
        {VISION_CALIB_H_P1_00, VISION_CALIB_H_P1_01, VISION_CALIB_H_P1_02},
        {VISION_CALIB_H_P1_10, VISION_CALIB_H_P1_11, VISION_CALIB_H_P1_12},
        {VISION_CALIB_H_P1_20, VISION_CALIB_H_P1_21, VISION_CALIB_H_P1_22},
    },
};

/* 四类物块的物理接地宽与宽松像素宽高比门限；基地与隔板类（4..6）不经过此合并框拦截。 */
static const vision_box_limits_t object_box_limits[4] = {
    {VISION_GEO_CUBE_MIN_W_MM, VISION_GEO_CUBE_MAX_W_MM, VISION_GEO_CUBE_MIN_AR,
     VISION_GEO_CUBE_MAX_AR},
    {VISION_GEO_CUBE_MIN_W_MM, VISION_GEO_CUBE_MAX_W_MM, VISION_GEO_CUBE_MIN_AR,
     VISION_GEO_CUBE_MAX_AR},
    {VISION_GEO_ORANGE_MIN_W_MM, VISION_GEO_ORANGE_MAX_W_MM, VISION_GEO_ORANGE_MIN_AR,
     VISION_GEO_ORANGE_MAX_AR},
    {VISION_GEO_PYRAMID_MIN_W_MM, VISION_GEO_PYRAMID_MAX_W_MM, VISION_GEO_PYRAMID_MIN_AR,
     VISION_GEO_PYRAMID_MAX_AR},
};

static const vision_pose_calib_t *get_pose_calib(servo_gimbal_pose_t gimbal_pose)
{
    if (gimbal_pose == SERVO_GIMBAL_SEARCH)
    {
        return &p0_search_calib;
    }
    if (gimbal_pose == SERVO_GIMBAL_OVERLOOK)
    {
        return &p1_overlook_calib;
    }
    return NULL;
}

static bool is_object_class(uint8_t class_id)
{
    return class_id <= VISION_CLASS_BLACK_PYRAMID;
}

static bool undistort_to_normalized(float u_px, float v_px, float *out_xn, float *out_yn)
{
    const float xd = (u_px - VISION_CALIB_CX) / VISION_CALIB_FX;
    const float yd = (v_px - VISION_CALIB_CY) / VISION_CALIB_FY;
    float x = xd;
    float y = yd;

    for (uint8_t i = 0U; i < VISION_CALIB_UNDISTORT_ITERS; i++)
    {
        const float r2 = x * x + y * y;
        const float rad = 1.0f + r2 * (VISION_CALIB_K1 + r2 * VISION_CALIB_K2);
        if (!isfinite(rad) || fabsf(rad) < 0.1f)
        {
            return false;
        }
        const float dx = 2.0f * VISION_CALIB_P1 * x * y + VISION_CALIB_P2 * (r2 + 2.0f * x * x);
        const float dy = VISION_CALIB_P1 * (r2 + 2.0f * y * y) + 2.0f * VISION_CALIB_P2 * x * y;
        x = (xd - dx) / rad;
        y = (yd - dy) / rad;
    }

    if (!isfinite(x) || !isfinite(y))
    {
        return false;
    }
    *out_xn = x;
    *out_yn = y;
    return true;
}

static uint16_t clamp_u16(float value, uint16_t max_val)
{
    if (!isfinite(value) || value <= 0.0f)
    {
        return 0U;
    }
    const float rounded = value + 0.5f;
    if (rounded >= (float)max_val)
    {
        return max_val;
    }
    return (uint16_t)rounded;
}

static float clamp_f(float value, float low, float high)
{
    if (value < low)
    {
        return low;
    }
    if (value > high)
    {
        return high;
    }
    return value;
}

static bool compute_pixel_bearing_deg(float u_px, float v_px, float *out_deg)
{
    float xn = 0.0f;
    float yn = 0.0f;
    if (!undistort_to_normalized(u_px, v_px, &xn, &yn))
    {
        return false;
    }
    /* 像素向右为正，车体方位角向左为正，故水平去畸变方位角取 -atan2(x_n, 1)。 */
    *out_deg = -atan2f(xn, 1.0f) * VISION_RAD_TO_DEG;
    return isfinite(*out_deg);
}

bool vision_geo_is_settling(const servo_status_t *servo, uint32_t now_ms)
{
    if (servo == NULL || servo->gimbal_pose == SERVO_GIMBAL_OFF)
    {
        return false;
    }
    const int32_t dt = (int32_t)(now_ms - servo->gimbal_changed_ms);
    if (dt < 0)
    {
        /* 查询时刻早于切档时刻（60 s 窗口内）仍视为未稳态，防无符号下溢误放行。 */
        return (uint32_t)(servo->gimbal_changed_ms - now_ms) <= 60000U;
    }
    return (uint32_t)dt < VISION_GIMBAL_SETTLE_MS;
}

vision_geo_status_t vision_geo_project_pixel(servo_gimbal_pose_t gimbal_pose, uint16_t img_w,
                                             uint16_t img_h, float u_px, float v_px,
                                             vision_geo_point_t *out)
{
    if (out == NULL)
    {
        return VISION_GEO_ERR_NOT_CALIBRATED;
    }

    memset(out, 0, sizeof(*out));
    out->contact_u_px = clamp_u16(u_px, (img_w > 0U) ? (uint16_t)(img_w - 1U) : 0U);
    out->contact_v_px = clamp_u16(v_px, (img_h > 0U) ? (uint16_t)(img_h - 1U) : 0U);

    const vision_pose_calib_t *calib = get_pose_calib(gimbal_pose);
    if (calib == NULL || img_w != VISION_CALIB_IMG_W || img_h != VISION_CALIB_IMG_H)
    {
        out->status = VISION_GEO_ERR_NOT_CALIBRATED;
        return out->status;
    }

    float xn = 0.0f;
    float yn = 0.0f;
    if (!undistort_to_normalized(u_px, v_px, &xn, &yn))
    {
        out->status = VISION_GEO_ERR_ABOVE_HORIZON;
        return out->status;
    }

    const float denom = calib->h[2][0] * xn + calib->h[2][1] * yn + calib->h[2][2];
    if (!isfinite(denom) || denom <= VISION_GEO_MIN_DENOM)
    {
        out->status = VISION_GEO_ERR_ABOVE_HORIZON;
        return out->status;
    }

    const float x_mm = (calib->h[0][0] * xn + calib->h[0][1] * yn + calib->h[0][2]) / denom;
    const float y_mm = (calib->h[1][0] * xn + calib->h[1][1] * yn + calib->h[1][2]) / denom;
    if (!isfinite(x_mm) || !isfinite(y_mm) ||
        x_mm < VISION_GEO_MIN_X_MM || x_mm > VISION_GEO_MAX_X_MM ||
        fabsf(y_mm) > VISION_GEO_MAX_ABS_Y_MM)
    {
        out->status = VISION_GEO_ERR_ABOVE_HORIZON;
        return out->status;
    }

    out->x_mm = x_mm;
    out->y_mm = y_mm;
    out->range_mm = sqrtf(x_mm * x_mm + y_mm * y_mm);
    out->bearing_deg = atan2f(y_mm, x_mm) * VISION_RAD_TO_DEG;
    out->status = (x_mm <= VISION_GEO_FINE_MAX_X_MM) ? VISION_GEO_OK_FINE : VISION_GEO_OK_COARSE;
    return out->status;
}

vision_geo_status_t vision_geo_project_target(servo_gimbal_pose_t gimbal_pose, uint16_t img_w,
                                              uint16_t img_h, const vision_target_t *target,
                                              vision_geo_point_t *out)
{
    if (out == NULL || target == NULL)
    {
        return VISION_GEO_ERR_NOT_CALIBRATED;
    }

    const int32_t left = (int32_t)target->cx - (int32_t)(target->w / 2U);
    const int32_t right = left + (int32_t)target->w;
    const int32_t top = (int32_t)target->cy - (int32_t)(target->h / 2U);
    const int32_t bottom = top + (int32_t)target->h;

    const float u_px = (float)target->cx;
    const float max_v = (img_h > 0U) ? (float)(img_h - 1U) : 0.0f;
    float v_px = (float)target->cy + 0.5f * (float)target->h;
    if (v_px > max_v)
    {
        v_px = max_v;
    }

    memset(out, 0, sizeof(*out));
    out->contact_u_px = clamp_u16(u_px, (img_w > 0U) ? (uint16_t)(img_w - 1U) : 0U);
    out->contact_v_px = clamp_u16(v_px, (img_h > 0U) ? (uint16_t)(img_h - 1U) : 0U);

    const vision_pose_calib_t *calib = get_pose_calib(gimbal_pose);
    if (calib == NULL || img_w != VISION_CALIB_IMG_W || img_h != VISION_CALIB_IMG_H)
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

    const vision_geo_status_t st =
        vision_geo_project_pixel(gimbal_pose, img_w, img_h, u_px, v_px, out);
    if (!vision_geo_is_valid(st))
    {
        return st;
    }

    if (is_object_class(target->class_id))
    {
        /* 对底边左右角分别地面投影，得到跨距离/双档位的真实物理接地宽度，拦截双块合并宽框。 */
        vision_geo_point_t pt_left;
        vision_geo_point_t pt_right;
        const float u_left = (float)target->cx - 0.5f * (float)target->w;
        const float u_right = (float)target->cx + 0.5f * (float)target->w;
        const vision_geo_status_t st_l =
            vision_geo_project_pixel(gimbal_pose, img_w, img_h, u_left, v_px, &pt_left);
        const vision_geo_status_t st_r =
            vision_geo_project_pixel(gimbal_pose, img_w, img_h, u_right, v_px, &pt_right);
        if (!vision_geo_is_valid(st_l) || !vision_geo_is_valid(st_r))
        {
            out->status = VISION_GEO_ERR_MERGED_BOX;
            return out->status;
        }
        const float dx = pt_right.x_mm - pt_left.x_mm;
        const float dy = pt_right.y_mm - pt_left.y_mm;
        const float gw_mm = sqrtf(dx * dx + dy * dy);
        const float ar = (float)target->w / (float)target->h;
        const bool top_clipped = (top <= 4);
        const vision_box_limits_t *lim = &object_box_limits[target->class_id];
        out->ground_width_mm = gw_mm;
        /* P1 远端 250 mm 交接带单块顶部可能触及画面上沿导致 h 被截短、w/h 虚高；此时仍严格卡物理接地宽 gw_mm。 */
        if (!isfinite(gw_mm) || gw_mm < lim->min_w_mm || gw_mm > lim->max_w_mm ||
            ar < lim->min_ar || (!top_clipped && ar > lim->max_ar))
        {
            out->status = VISION_GEO_ERR_MERGED_BOX;
            return out->status;
        }
    }
    return out->status;
}

bool vision_geo_select_primary(const vision_snapshot_t *snap, const servo_status_t *servo,
                               uint32_t now_ms, uint8_t allowed_class_mask,
                               uint16_t min_score_permille, vision_geo_primary_t *out)
{
    if (out == NULL)
    {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->geo.status = VISION_GEO_ERR_NOT_CALIBRATED;

    if (servo == NULL || servo->gimbal_pose == SERVO_GIMBAL_OFF)
    {
        return false;
    }
    if (vision_geo_is_settling(servo, now_ms))
    {
        out->geo.status = VISION_GEO_ERR_SETTLING;
        return false;
    }
    if (snap == NULL || snap->link_state != VISION_LINK_OK_TARGETS ||
        snap->detection.target_count == 0U)
    {
        return false;
    }

    const uint8_t count = (snap->detection.target_count <= VISION_MAX_TARGETS)
                              ? snap->detection.target_count
                              : (uint8_t)VISION_MAX_TARGETS;

    bool found_valid = false;
    float best_cost = 0.0f;
    uint8_t best_idx = 0U;
    vision_geo_point_t best_geo;
    memset(&best_geo, 0, sizeof(best_geo));

    bool found_rejected = false;
    uint8_t rej_idx = 0U;
    vision_geo_point_t rej_geo;
    memset(&rej_geo, 0, sizeof(rej_geo));

    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *t = &snap->detection.targets[i];
        if (t->class_id >= VISION_CLASS_COUNT)
        {
            continue;
        }
        if ((allowed_class_mask & (uint8_t)(1U << t->class_id)) == 0U)
        {
            continue;
        }
        if (t->score_permille < min_score_permille)
        {
            continue;
        }

        vision_geo_point_t geo;
        const vision_geo_status_t st = vision_geo_project_target(
            servo->gimbal_pose, snap->detection.img_w, snap->detection.img_h, t, &geo);
        if (vision_geo_is_valid(st))
        {
            const float cost = geo.range_mm + VISION_GEO_COST_Y_WEIGHT * fabsf(geo.y_mm);
            if (!found_valid || cost < best_cost)
            {
                found_valid = true;
                best_cost = cost;
                best_idx = i;
                best_geo = geo;
            }
        }
        else if (!found_rejected)
        {
            found_rejected = true;
            rej_idx = i;
            rej_geo = geo;
        }
    }

    if (found_valid)
    {
        out->has_target = true;
        out->target_index = best_idx;
        out->target = snap->detection.targets[best_idx];
        out->geo = best_geo;
        return true;
    }

    if (found_rejected)
    {
        out->has_rejected = true;
        out->target_index = rej_idx;
        out->target = snap->detection.targets[rej_idx];
        out->geo = rej_geo;
    }
    return false;
}

void vision_geo_eval_base_nav(const vision_snapshot_t *snap, const servo_status_t *servo,
                              uint32_t now_ms, bool team_is_red, uint16_t min_score_permille,
                              vision_base_nav_t *out)
{
    if (out == NULL)
    {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->stage = VISION_BASE_STAGE_NONE;
    out->divider_geo_status = VISION_GEO_ERR_NOT_CALIBRATED;

    if (servo == NULL || servo->gimbal_pose == SERVO_GIMBAL_OFF)
    {
        return;
    }
    if (vision_geo_is_settling(servo, now_ms))
    {
        out->settling = true;
        out->divider_geo_status = VISION_GEO_ERR_SETTLING;
        return;
    }
    if (snap == NULL || snap->link_state != VISION_LINK_OK_TARGETS ||
        snap->detection.target_count == 0U ||
        snap->detection.img_w != VISION_CALIB_IMG_W ||
        snap->detection.img_h != VISION_CALIB_IMG_H)
    {
        return;
    }

    const uint8_t own_cls = team_is_red ? VISION_CLASS_RED_BASE : VISION_CLASS_BLUE_BASE;
    const uint8_t opp_cls = team_is_red ? VISION_CLASS_BLUE_BASE : VISION_CLASS_RED_BASE;
    const uint8_t count = (snap->detection.target_count <= VISION_MAX_TARGETS)
                              ? snap->detection.target_count
                              : (uint8_t)VISION_MAX_TARGETS;

    const vision_target_t *own_best = NULL;
    uint32_t own_area = 0U;
    const vision_target_t *opp_best = NULL;
    uint32_t opp_area = 0U;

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

    if (opp_best != NULL)
    {
        float opp_deg = 0.0f;
        if (compute_pixel_bearing_deg((float)opp_best->cx, (float)opp_best->cy, &opp_deg))
        {
            out->opp_base_seen = true;
            out->opp_base_bearing_deg = opp_deg;
            const int32_t opp_top = (int32_t)opp_best->cy - (int32_t)(opp_best->h / 2U);
            const int32_t opp_bot = opp_top + (int32_t)opp_best->h;
            if (opp_bot >= (int32_t)snap->detection.img_h - (int32_t)VISION_GEO_BORDER_MARGIN_PX)
            {
                out->opp_base_bottom_clipped = true;
            }
            else
            {
                vision_geo_point_t opp_pt;
                const vision_geo_status_t st = vision_geo_project_pixel(
                    servo->gimbal_pose, snap->detection.img_w, snap->detection.img_h,
                    (float)opp_best->cx, (float)opp_bot, &opp_pt);
                if (vision_geo_is_valid(st))
                {
                    out->opp_base_dist_valid = true;
                    out->opp_base_bottom_x_mm = opp_pt.x_mm;
                }
            }
        }
    }

    if (own_best == NULL)
    {
        return;
    }

    float own_deg = 0.0f;
    if (!compute_pixel_bearing_deg((float)own_best->cx, (float)own_best->cy, &own_deg))
    {
        return;
    }

    const int32_t base_l = (int32_t)own_best->cx - (int32_t)(own_best->w / 2U);
    const int32_t base_r = base_l + (int32_t)own_best->w;
    const int32_t base_t = (int32_t)own_best->cy - (int32_t)(own_best->h / 2U);
    const int32_t base_b = base_t + (int32_t)own_best->h;

    out->own_base_seen = true;
    out->own_base_w_px = own_best->w;
    out->own_base_bearing_deg = own_deg;
    out->own_base_lr_clipped =
        (base_l <= (int32_t)VISION_GEO_BORDER_MARGIN_PX) ||
        (base_r >= (int32_t)snap->detection.img_w - (int32_t)VISION_GEO_BORDER_MARGIN_PX);
    out->stage = VISION_BASE_STAGE_COARSE_DIR;

    /* 仅认落在本方颜色基地框内的贴地 base_divider，防认错对方基地隔板。 */
    const vision_target_t *div_best = NULL;
    uint16_t div_best_score = 0U;
    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *t = &snap->detection.targets[i];
        if (t->class_id != VISION_CLASS_BASE_DIVIDER || t->score_permille < min_score_permille ||
            t->w == 0U || t->h == 0U)
        {
            continue;
        }
        const int32_t div_u = (int32_t)t->cx;
        const int32_t div_v_mid = (int32_t)t->cy;
        const int32_t div_v_bot = div_v_mid - (int32_t)(t->h / 2U) + (int32_t)t->h;
        const bool in_x = (div_u >= base_l) && (div_u <= base_r);
        const bool in_y = ((div_v_mid >= base_t) && (div_v_mid <= base_b)) ||
                          ((div_v_bot >= base_t) && (div_v_bot <= base_b));
        if (in_x && in_y && t->score_permille >= div_best_score)
        {
            div_best_score = t->score_permille;
            div_best = t;
        }
    }

    if (div_best == NULL)
    {
        return;
    }

    out->divider_seen = true;
    if (!out->own_base_lr_clipped && own_best->w > 0U)
    {
        const float rel = ((float)div_best->cx - (float)base_l) / (float)own_best->w;
        out->divider_rel_pos = clamp_f(rel, 0.0f, 1.0f);
        out->divider_width_ratio = (float)div_best->w / (float)own_best->w;
        out->divider_rel_valid = true;
    }

    vision_geo_point_t div_pt;
    const vision_geo_status_t div_st = vision_geo_project_target(
        servo->gimbal_pose, snap->detection.img_w, snap->detection.img_h, div_best, &div_pt);
    out->divider_geo_status = div_st;
    if (vision_geo_is_valid(div_st))
    {
        out->stage = VISION_BASE_STAGE_DIVIDER_GUIDED;
        out->divider_x_mm = div_pt.x_mm;
        out->divider_y_mm = div_pt.y_mm;
        out->divider_bearing_deg = div_pt.bearing_deg;
    }
}

bool vision_geo_calc_base_slot_target(const vision_base_nav_t *nav, vision_base_side_t side,
                                      float y_offset_mm, float *out_x_mm, float *out_y_mm)
{
    if (nav == NULL || out_x_mm == NULL || out_y_mm == NULL ||
        nav->stage != VISION_BASE_STAGE_DIVIDER_GUIDED ||
        !vision_geo_is_valid(nav->divider_geo_status) ||
        !isfinite(y_offset_mm) || y_offset_mm < 0.0f)
    {
        return false;
    }
    *out_x_mm = nav->divider_x_mm;
    *out_y_mm = (side == VISION_BASE_SIDE_LEFT) ? (nav->divider_y_mm + y_offset_mm)
                                                : (nav->divider_y_mm - y_offset_mm);
    return true;
}

static bool clip_liang_barsky(float p, float q, float *t0, float *t1)
{
    if (p == 0.0f)
    {
        return q >= 0.0f;
    }
    const float r = q / p;
    if (p < 0.0f)
    {
        if (r > *t1) { return false; }
        if (r > *t0) { *t0 = r; }
    }
    else
    {
        if (r < *t0) { return false; }
        if (r < *t1) { *t1 = r; }
    }
    return true;
}

bool vision_geo_segment_hits_corridor(float x0, float y0, float x1, float y1, float max_x_mm,
                                      float half_y_mm, float *out_hit_x, float *out_hit_y)
{
    if (!isfinite(x0) || !isfinite(y0) || !isfinite(x1) || !isfinite(y1) ||
        !isfinite(max_x_mm) || max_x_mm <= 0.0f || !isfinite(half_y_mm) || half_y_mm <= 0.0f)
    {
        return false;
    }
    const float dx = x1 - x0;
    const float dy = y1 - y0;
    float t0 = 0.0f;
    float t1 = 1.0f;
    if (!clip_liang_barsky(-dx, x0, &t0, &t1) ||
        !clip_liang_barsky(dx, max_x_mm - x0, &t0, &t1) ||
        !clip_liang_barsky(-dy, y0 + half_y_mm, &t0, &t1) ||
        !clip_liang_barsky(dy, half_y_mm - y0, &t0, &t1) ||
        t0 > t1)
    {
        return false;
    }
    const float t_near = (dx >= 0.0f) ? t0 : t1;
    if (out_hit_x != NULL)
    {
        *out_hit_x = x0 + t_near * dx;
    }
    if (out_hit_y != NULL)
    {
        *out_hit_y = y0 + t_near * dy;
    }
    return true;
}

static void record_corridor_hit(float hx, float hy, uint16_t u_px, uint16_t v_px, bool *found,
                                vision_geo_point_t *nearest)
{
    if (!*found || hx < nearest->x_mm)
    {
        *found = true;
        memset(nearest, 0, sizeof(*nearest));
        nearest->status = (hx <= VISION_GEO_FINE_MAX_X_MM) ? VISION_GEO_OK_FINE : VISION_GEO_OK_COARSE;
        nearest->contact_u_px = u_px;
        nearest->contact_v_px = v_px;
        nearest->x_mm = hx;
        nearest->y_mm = hy;
        nearest->range_mm = sqrtf(hx * hx + hy * hy);
        nearest->bearing_deg = atan2f(hy, hx) * VISION_RAD_TO_DEG;
    }
}

bool vision_geo_has_corridor_hazard(const vision_snapshot_t *snap, const servo_status_t *servo,
                                    uint32_t now_ms, uint8_t hazard_class_mask,
                                    uint16_t min_score_permille, float max_x_mm,
                                    float half_width_y_mm, vision_geo_point_t *out_nearest)
{
    if (servo == NULL || servo->gimbal_pose == SERVO_GIMBAL_OFF ||
        vision_geo_is_settling(servo, now_ms) ||
        snap == NULL || snap->link_state != VISION_LINK_OK_TARGETS ||
        snap->detection.target_count == 0U ||
        !isfinite(max_x_mm) || max_x_mm <= 0.0f ||
        !isfinite(half_width_y_mm) || half_width_y_mm <= 0.0f)
    {
        return false;
    }

    const uint8_t count = (snap->detection.target_count <= VISION_MAX_TARGETS)
                              ? snap->detection.target_count
                              : (uint8_t)VISION_MAX_TARGETS;
    bool found = false;
    vision_geo_point_t nearest;
    memset(&nearest, 0, sizeof(nearest));

    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *t = &snap->detection.targets[i];
        if (t->class_id >= VISION_CLASS_COUNT ||
            (hazard_class_mask & (uint8_t)(1U << t->class_id)) == 0U ||
            t->score_permille < min_score_permille || t->w == 0U || t->h == 0U)
        {
            continue;
        }

        const int32_t top = (int32_t)t->cy - (int32_t)(t->h / 2U);
        const int32_t bot = top + (int32_t)t->h;
        const bool bottom_clipped = (bot >= (int32_t)snap->detection.img_h - 4);
        const float max_v = (snap->detection.img_h > 0U) ? (float)(snap->detection.img_h - 1U) : 0.0f;
        const float max_u = (snap->detection.img_w > 0U) ? (float)(snap->detection.img_w - 1U) : 0.0f;
        float v_px = (float)bot;
        if (v_px > max_v)
        {
            v_px = max_v;
        }

        /* 投影底边左角、中点、右角，并以二维折线段与走廊矩形精确求交，消除偏航/宽框边角漏检。 */
        const float sample_u[3] = {
            clamp_f((float)t->cx - 0.5f * (float)t->w, 0.0f, max_u),
            clamp_f((float)t->cx, 0.0f, max_u),
            clamp_f((float)t->cx + 0.5f * (float)t->w, 0.0f, max_u)
        };
        vision_geo_point_t pts[3];
        uint8_t n_pts = 0U;
        for (uint8_t k = 0U; k < 3U; k++)
        {
            vision_geo_point_t p;
            if (vision_geo_is_valid(vision_geo_project_pixel(
                    servo->gimbal_pose, snap->detection.img_w, snap->detection.img_h,
                    sample_u[k], v_px, &p)) &&
                p.x_mm > 0.0f)
            {
                pts[n_pts++] = p;
            }
        }
        if (n_pts == 0U)
        {
            continue;
        }

        const float eff_max_x =
            (bottom_clipped && max_x_mm < VISION_GEO_MAX_X_MM) ? VISION_GEO_MAX_X_MM : max_x_mm;
        const uint16_t contact_v = clamp_u16(v_px, (snap->detection.img_h > 0U)
                                                       ? (uint16_t)(snap->detection.img_h - 1U)
                                                       : 0U);
        if (n_pts == 1U)
        {
            if (pts[0].x_mm <= eff_max_x && fabsf(pts[0].y_mm) <= half_width_y_mm)
            {
                record_corridor_hit(pts[0].x_mm, pts[0].y_mm, pts[0].contact_u_px, contact_v,
                                    &found, &nearest);
            }
        }
        else
        {
            for (uint8_t k = 0U; k + 1U < n_pts; k++)
            {
                float hx = 0.0f;
                float hy = 0.0f;
                if (vision_geo_segment_hits_corridor(pts[k].x_mm, pts[k].y_mm,
                                                     pts[k + 1U].x_mm, pts[k + 1U].y_mm,
                                                     eff_max_x, half_width_y_mm, &hx, &hy))
                {
                    record_corridor_hit(hx, hy, t->cx, contact_v, &found, &nearest);
                }
            }
        }
    }

    if (found && out_nearest != NULL)
    {
        *out_nearest = nearest;
    }
    return found;
}

void vision_geo_eval_drop_verify(const vision_snapshot_t *snap, const servo_status_t *servo,
                                 uint32_t now_ms, bool team_is_red, vision_base_side_t slot_side,
                                 float slot_y_offset_mm, float residual_extra_x_mm,
                                 float residual_half_y_mm, float ramp_height_mm,
                                 float fallback_divider_x_mm, float yaw_from_base_rad,
                                 uint8_t target_class_mask,
                                 uint16_t min_score_permille, vision_drop_verify_t *out)
{
    if (out == NULL)
    {
        return;
    }
    memset(out, 0, sizeof(*out));

    const vision_pose_calib_t *calib = (servo != NULL) ? get_pose_calib(servo->gimbal_pose) : NULL;
    if (calib == NULL || vision_geo_is_settling(servo, now_ms) ||
        snap == NULL || snap->link_state != VISION_LINK_OK_TARGETS ||
        snap->detection.target_count == 0U ||
        snap->detection.img_w != VISION_CALIB_IMG_W ||
        snap->detection.img_h != VISION_CALIB_IMG_H ||
        !isfinite(slot_y_offset_mm) || slot_y_offset_mm < 0.0f ||
        !isfinite(residual_extra_x_mm) ||
        !isfinite(residual_half_y_mm) || residual_half_y_mm <= 0.0f ||
        !isfinite(ramp_height_mm) || ramp_height_mm < 0.0f)
    {
        return;
    }

    const float eff_ramp_h = clamp_f(ramp_height_mm, 0.0f, 0.5f * calib->cam_z_mm);
    const float ramp_scale = 1.0f - (eff_ramp_h / calib->cam_z_mm);
    const float fb_div_x =
        (isfinite(fallback_divider_x_mm) && fallback_divider_x_mm > 0.0f) ? fallback_divider_x_mm
                                                                          : 530.0f;

    const uint8_t own_cls = team_is_red ? VISION_CLASS_RED_BASE : VISION_CLASS_BLUE_BASE;
    const uint8_t count = (snap->detection.target_count <= VISION_MAX_TARGETS)
                              ? snap->detection.target_count
                              : (uint8_t)VISION_MAX_TARGETS;

    const vision_target_t *own_best = NULL;
    uint32_t own_area = 0U;
    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *t = &snap->detection.targets[i];
        if (t->class_id != own_cls || t->score_permille < min_score_permille ||
            t->w == 0U || t->h == 0U)
        {
            continue;
        }
        const uint32_t area = (uint32_t)t->w * (uint32_t)t->h;
        if (area > own_area)
        {
            own_area = area;
            own_best = t;
        }
    }

    int32_t base_l = 0, base_r = 0, base_t = 0, base_b = 0;
    const vision_target_t *div_best = NULL;
    if (own_best != NULL)
    {
        out->own_base_seen = true;
        base_l = (int32_t)own_best->cx - (int32_t)(own_best->w / 2U);
        base_r = base_l + (int32_t)own_best->w;
        base_t = (int32_t)own_best->cy - (int32_t)(own_best->h / 2U);
        base_b = base_t + (int32_t)own_best->h;

        uint16_t div_best_score = 0U;
        for (uint8_t i = 0U; i < count; i++)
        {
            const vision_target_t *t = &snap->detection.targets[i];
            if (t->class_id != VISION_CLASS_BASE_DIVIDER || t->score_permille < min_score_permille ||
                t->w == 0U || t->h == 0U)
            {
                continue;
            }
            const int32_t div_u = (int32_t)t->cx;
            const int32_t div_v_mid = (int32_t)t->cy;
            const int32_t div_v_bot = div_v_mid - (int32_t)(t->h / 2U) + (int32_t)t->h;
            const bool in_x = (div_u >= base_l) && (div_u <= base_r);
            const bool in_y = ((div_v_mid >= base_t) && (div_v_mid <= base_b)) ||
                              ((div_v_bot >= base_t) && (div_v_bot <= base_b));
            if (in_x && in_y && t->score_permille >= div_best_score)
            {
                div_best_score = t->score_permille;
                div_best = t;
            }
        }
    }

    if (div_best != NULL)
    {
        vision_geo_point_t div_pt;
        const vision_geo_status_t div_st = vision_geo_project_target(
            servo->gimbal_pose, snap->detection.img_w, snap->detection.img_h, div_best, &div_pt);
        if (vision_geo_is_valid(div_st))
        {
            out->divider_valid = true;
            out->divider_x_mm = div_pt.x_mm;
            out->divider_y_mm = div_pt.y_mm;
        }
    }

    const float yaw_rel = isfinite(yaw_from_base_rad) ? yaw_from_base_rad : 0.0f;
    const float cos_b = cosf(yaw_rel);
    const float sin_b = sinf(yaw_rel);
    const float slot_lat_mm =
        (slot_side == VISION_BASE_SIDE_LEFT) ? slot_y_offset_mm : -slot_y_offset_mm;
    const float max_v = (float)(snap->detection.img_h - 1U);

    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *t = &snap->detection.targets[i];
        if (!is_object_class(t->class_id) ||
            (target_class_mask & (uint8_t)(1U << t->class_id)) == 0U ||
            t->score_permille < min_score_permille || t->w == 0U || t->h == 0U)
        {
            continue;
        }

        float v_bot = (float)t->cy + 0.5f * (float)t->h;
        if (v_bot > max_v)
        {
            v_bot = max_v;
        }
        vision_geo_point_t pt;
        const bool pt_ok = vision_geo_is_valid(vision_geo_project_pixel(
            servo->gimbal_pose, snap->detection.img_w, snap->detection.img_h,
            (float)t->cx, v_bot, &pt));
        if (!pt_ok)
        {
            /* 接地投影失效时采取 fail-closed，绝不凭像素框直接计为入区。 */
            continue;
        }

        /* 按光心高度将射线反算至 Z = eff_ramp_h 斜坡平面，并将相对隔板位移旋回基地法向系，
         * 消除车身微斜角引入的 ∓155·sin(theta) 门口残留误判。 */
        const float x_on_ramp = calib->cam_x_mm + (pt.x_mm - calib->cam_x_mm) * ramp_scale;
        const float y_on_ramp = calib->cam_y_mm + (pt.y_mm - calib->cam_y_mm) * ramp_scale;
        const float dx_div = x_on_ramp - out->divider_x_mm;
        const float dy_div = y_on_ramp - out->divider_y_mm;
        const float depth_base = dx_div * cos_b - dy_div * sin_b;
        const float lat_base = dx_div * sin_b + dy_div * cos_b;

        /* 1) 门口/30 mm 紫色斜坡残留判定（跳过合并框剔除防两块卡坡漏报）：
         *    隔板不可用时按本趟实际倒车距离估算的 fb_div_x 动态覆盖斜坡区。 */
        bool is_residual = false;
        if (out->divider_valid)
        {
            if (depth_base <= residual_extra_x_mm &&
                fabsf(lat_base - slot_lat_mm) <= residual_half_y_mm)
            {
                is_residual = true;
            }
        }
        else if (x_on_ramp <= fb_div_x + residual_extra_x_mm + 15.0f &&
                 fabsf(y_on_ramp) <= residual_half_y_mm + 20.0f)
        {
            is_residual = true;
        }
        if (is_residual)
        {
            out->residual_count++;
            continue;
        }

        /* 2) 本方基地目标半区入区确认：必须具备有效隔板投影与有效目标投影（fail-closed），
         *    且底边中点在目标半区内、同时基地法向深度越过与残留判定一致的边界 residual_extra_x_mm，
         *    确保负 resid_x 调宽时无“既不补推也不入区”的死区。 */
        if (out->own_base_seen && div_best != NULL && out->divider_valid)
        {
            const int32_t cx = (int32_t)t->cx;
            const int32_t bot_i = (int32_t)v_bot;
            const bool in_base = (cx >= base_l) && (cx <= base_r) &&
                                 (bot_i >= base_t) && (bot_i <= base_b);
            const bool on_side = (slot_side == VISION_BASE_SIDE_LEFT)
                                     ? (lat_base > 0.0f)
                                     : (lat_base < 0.0f);
            if (in_base && on_side && depth_base > residual_extra_x_mm)
            {
                out->in_slot_count++;
            }
        }
    }
}

bool vision_geo_is_valid(vision_geo_status_t status)
{
    return status == VISION_GEO_OK_FINE || status == VISION_GEO_OK_COARSE;
}

const char *vision_geo_status_name(vision_geo_status_t status)
{
    switch (status)
    {
    case VISION_GEO_OK_FINE:
        return "FINE";
    case VISION_GEO_OK_COARSE:
        return "COARSE";
    case VISION_GEO_ERR_NOT_CALIBRATED:
        return "UNCAL";
    case VISION_GEO_ERR_BORDER_CLIPPED:
        return "CLIP";
    case VISION_GEO_ERR_ABOVE_HORIZON:
        return "HORIZ";
    case VISION_GEO_ERR_SETTLING:
        return "SETTL";
    case VISION_GEO_ERR_MERGED_BOX:
        return "MERGED";
    default:
        return "ERR";
    }
}

const char *vision_geo_base_stage_name(vision_base_stage_t stage)
{
    switch (stage)
    {
    case VISION_BASE_STAGE_COARSE_DIR:
        return "COARSE";
    case VISION_BASE_STAGE_DIVIDER_GUIDED:
        return "DIVIDER";
    case VISION_BASE_STAGE_NONE:
    default:
        return "NONE";
    }
}

const char *vision_geo_class_short_name(uint8_t class_id)
{
    switch (class_id)
    {
    case VISION_CLASS_GREEN_CUBE:
        return "G_CUBE";
    case VISION_CLASS_BLUE_CUBE:
        return "B_CUBE";
    case VISION_CLASS_ORANGE_CUBE:
        return "O_CUBE";
    case VISION_CLASS_BLACK_PYRAMID:
        return "B_PYR";
    case VISION_CLASS_RED_BASE:
        return "R_BASE";
    case VISION_CLASS_BLUE_BASE:
        return "B_BASE";
    case VISION_CLASS_BASE_DIVIDER:
        return "DIV";
    default:
        return "UNK";
    }
}
