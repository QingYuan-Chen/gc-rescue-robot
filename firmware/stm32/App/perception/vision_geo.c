#include "vision_geo.h"

#include "config/vision_calib_config.h"

#include <math.h>
#include <string.h>

#define VISION_RAD_TO_DEG 57.2957795f

typedef struct
{
    float h[3][3];
    float cam_x_mm;
    float cam_y_mm;
} vision_pose_calib_t;

static const vision_pose_calib_t p0_search_calib = {
    .h = {
        {VISION_CALIB_H_P0_00, VISION_CALIB_H_P0_01, VISION_CALIB_H_P0_02},
        {VISION_CALIB_H_P0_10, VISION_CALIB_H_P0_11, VISION_CALIB_H_P0_12},
        {VISION_CALIB_H_P0_20, VISION_CALIB_H_P0_21, VISION_CALIB_H_P0_22},
    },
    .cam_x_mm = VISION_CALIB_P0_CAM_X_MM,
    .cam_y_mm = VISION_CALIB_P0_CAM_Y_MM,
};

static const vision_pose_calib_t p1_overlook_calib = {
    .h = {
        {VISION_CALIB_H_P1_00, VISION_CALIB_H_P1_01, VISION_CALIB_H_P1_02},
        {VISION_CALIB_H_P1_10, VISION_CALIB_H_P1_11, VISION_CALIB_H_P1_12},
        {VISION_CALIB_H_P1_20, VISION_CALIB_H_P1_21, VISION_CALIB_H_P1_22},
    },
    .cam_x_mm = VISION_CALIB_P1_CAM_X_MM,
    .cam_y_mm = VISION_CALIB_P1_CAM_Y_MM,
};

/* 各类别沿相机-地面视线方向的接地半边长补偿 δ_class（单位 mm）；
 * 首版标定验真阶段保持 0.0f，直接输出框底边中点真实地面投影以便对照直尺实测补偿量。 */
static const float class_delta_mm[VISION_CLASS_COUNT] = {
    0.0f, /* 0: green_cube */
    0.0f, /* 1: blue_cube */
    0.0f, /* 2: orange_cube */
    0.0f, /* 3: black_pyramid */
    0.0f, /* 4: red_base */
    0.0f, /* 5: blue_base */
    0.0f  /* 6: base_divider */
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

    if (left <= (int32_t)VISION_GEO_BORDER_MARGIN_PX ||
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

    const float delta_mm =
        (target->class_id < VISION_CLASS_COUNT) ? class_delta_mm[target->class_id] : 0.0f;
    if (delta_mm != 0.0f)
    {
        const float dx = out->x_mm - calib->cam_x_mm;
        const float dy = out->y_mm - calib->cam_y_mm;
        const float dist = sqrtf(dx * dx + dy * dy);
        if (dist > 1.0f)
        {
            out->x_mm += (dx / dist) * delta_mm;
            out->y_mm += (dy / dist) * delta_mm;
            out->range_mm = sqrtf(out->x_mm * out->x_mm + out->y_mm * out->y_mm);
            out->bearing_deg = atan2f(out->y_mm, out->x_mm) * VISION_RAD_TO_DEG;
            out->status = (out->x_mm <= VISION_GEO_FINE_MAX_X_MM) ? VISION_GEO_OK_FINE
                                                                  : VISION_GEO_OK_COARSE;
        }
    }
    return out->status;
}

bool vision_geo_select_primary(const vision_snapshot_t *snap, servo_gimbal_pose_t gimbal_pose,
                               vision_geo_primary_t *out)
{
    if (out == NULL)
    {
        return false;
    }
    memset(out, 0, sizeof(*out));

    if (snap == NULL || snap->link_state != VISION_LINK_OK_TARGETS ||
        snap->detection.target_count == 0U)
    {
        return false;
    }

    int best_rank = -1;
    uint8_t best_idx = 0U;
    vision_geo_point_t best_geo;
    memset(&best_geo, 0, sizeof(best_geo));

    const uint8_t count = (snap->detection.target_count <= VISION_MAX_TARGETS)
                              ? snap->detection.target_count
                              : (uint8_t)VISION_MAX_TARGETS;
    for (uint8_t i = 0U; i < count; i++)
    {
        const vision_target_t *t = &snap->detection.targets[i];
        vision_geo_point_t geo;
        const vision_geo_status_t st = vision_geo_project_target(
            gimbal_pose, snap->detection.img_w, snap->detection.img_h, t, &geo);
        const bool obj = is_object_class(t->class_id);
        const bool valid = vision_geo_is_valid(st);
        const int rank = (obj ? 2 : 0) + (valid ? 1 : 0);
        if (rank > best_rank)
        {
            best_rank = rank;
            best_idx = i;
            best_geo = geo;
            if (rank == 3)
            {
                break;
            }
        }
    }

    if (best_rank < 0)
    {
        return false;
    }

    out->has_target = true;
    out->target_index = best_idx;
    out->target = snap->detection.targets[best_idx];
    out->geo = best_geo;
    return true;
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
    default:
        return "ERR";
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
