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
        own_rect->valid = true;
        own_rect->l = (int32_t)own_best->cx - (int32_t)(own_best->w / 2U);
        own_rect->r = own_rect->l + (int32_t)own_best->w;
        own_rect->t = (int32_t)own_best->cy - (int32_t)(own_best->h / 2U);
        own_rect->b = own_rect->t + (int32_t)own_best->h;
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

/* 判断点 (bx, by) 是否落在原点 (0,0) 至目标 (tx, ty) 的前向接近走廊内（半宽 half_w_mm）。 */
static bool point_in_approach_corridor(float tx, float ty, float bx, float by, float half_w_mm)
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
    if (along < 0.0f || along > len + 60.0f)
    {
        return false;
    }
    const float perp = fabsf(-bx * uy + by * ux);
    return perp <= half_w_mm;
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

    /* 预投影本帧全部有效物块（跳过合并框剔除，确保合并簇与任意蓝块均参与隔离和走廊拦截）。 */
    bool obj_ok[VISION_MAX_TARGETS];
    float obj_x[VISION_MAX_TARGETS];
    float obj_y[VISION_MAX_TARGETS];
    for (uint8_t i = 0U; i < count; i++)
    {
        obj_ok[i] = false;
        obj_x[i] = 0.0f;
        obj_y[i] = 0.0f;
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
            const float dx = obj_x[j] - cand_pt.x_mm;
            const float dy = obj_y[j] - cand_pt.y_mm;
            const float d2 = dx * dx + dy * dy;

            if (other->class_id == VISION_CLASS_BLUE_CUBE)
            {
                if (d2 < blue_r2 ||
                    point_in_approach_corridor(cand_pt.x_mm, cand_pt.y_mm, obj_x[j], obj_y[j],
                                               MISSION_FIRST_BLUE_CORRIDOR_Y_MM))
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
        if (project_bottom_raw(snap, servo, t, &pt) &&
            pt.x_mm > 0.0f && pt.x_mm <= max_x_mm && fabsf(pt.y_mm) <= half_y_mm)
        {
            if (!found || pt.x_mm < min_x)
            {
                found = true;
                min_x = pt.x_mm;
            }
        }
    }

    if (found && out_min_x_mm != NULL)
    {
        *out_min_x_mm = min_x;
    }
    return found;
}
